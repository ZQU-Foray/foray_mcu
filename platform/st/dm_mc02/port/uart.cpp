// hal::uart 在 DM-MC02 上的实现，由迁移期的 uart.c 改写，收发逻辑不变。
// 端口表的下标就是 board.hpp 里对象的编号（port::uart::Port）。接收：DMA 接收到空闲（ReceiveToIdle），每次空闲或满缓冲时
// 把收到的字节放进软件队列（SPSC：中断写、任务读），然后重新开始接收。
// 覆盖 HAL 弱符号 HAL_UART_TxCpltCallback、HAL_UARTEx_RxEventCallback、HAL_UART_ErrorCallback：usart.h 带进
// HAL 头，定义因此是 C 链接（规则 16）。
#include "hal/uart.hpp"

#include "board.hpp"
#include "hal/os/critical_section.hpp"
#include "port.hpp"
#include "usart.h" // huart1、huart2、huart3、huart5、huart10；带进 stm32h7xx_hal.h
#include "utils/concurrency/spsc_queue.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace
{

constexpr std::uint32_t CACHE_LINE_SIZE{32U};
constexpr std::uint16_t RECEIVE_DMA_CAPACITY{64U};
constexpr std::size_t RECEIVE_QUEUE_CAPACITY{256U};
constexpr std::size_t TRANSMIT_DMA_CAPACITY{hal::uart::MAX_WRITE_LENGTH};
static_assert(RECEIVE_DMA_CAPACITY % CACHE_LINE_SIZE == 0U && TRANSMIT_DMA_CAPACITY % CACHE_LINE_SIZE == 0U,
              "DMA 缓冲区按缓存行对齐");

__attribute__((section(".dma_buffer"),
               aligned(CACHE_LINE_SIZE))) std::uint8_t g_uart5_receive_buffer[RECEIVE_DMA_CAPACITY];
__attribute__((section(".dma_buffer"),
               aligned(CACHE_LINE_SIZE))) std::uint8_t g_uart10_receive_buffer[RECEIVE_DMA_CAPACITY];
__attribute__((section(".dma_buffer"),
               aligned(CACHE_LINE_SIZE))) std::uint8_t g_uart10_transmit_buffer[TRANSMIT_DMA_CAPACITY];
__attribute__((section(".dma_buffer"),
               aligned(CACHE_LINE_SIZE))) std::uint8_t g_uart1_receive_buffer[RECEIVE_DMA_CAPACITY];
__attribute__((section(".dma_buffer"),
               aligned(CACHE_LINE_SIZE))) std::uint8_t g_uart1_transmit_buffer[TRANSMIT_DMA_CAPACITY];
__attribute__((section(".dma_buffer"),
               aligned(CACHE_LINE_SIZE))) std::uint8_t g_uart2_receive_buffer[RECEIVE_DMA_CAPACITY];
__attribute__((section(".dma_buffer"),
               aligned(CACHE_LINE_SIZE))) std::uint8_t g_uart2_transmit_buffer[TRANSMIT_DMA_CAPACITY];
__attribute__((section(".dma_buffer"),
               aligned(CACHE_LINE_SIZE))) std::uint8_t g_uart3_receive_buffer[RECEIVE_DMA_CAPACITY];
__attribute__((section(".dma_buffer"),
               aligned(CACHE_LINE_SIZE))) std::uint8_t g_uart3_transmit_buffer[TRANSMIT_DMA_CAPACITY];

struct Mapping
{
    UART_HandleTypeDef *handle;
    std::uint8_t *receive_buffer;
    std::uint8_t *transmit_buffer; // 为空：只能接收
};

struct PortState
{
    concurrency::SpscQueue<std::uint8_t, RECEIVE_QUEUE_CAPACITY> receive_queue{};
    hal::uart::Statistics statistics{}; // 中断里写；任务在临界区内读
    port::Notifier receive_notification{};
    port::Notifier write_notification{};
    std::uint32_t transmit_length{0U}; // 以下只在临界区内或框架中断里读写
    bool transmit_active{false};
    bool receiving{false};
};

// 顺序与 board.hpp 一致
const std::array MAPPINGS{
    Mapping{&huart5, g_uart5_receive_buffer, nullptr},                    // UART_SBUS：只接了 RX
    Mapping{&huart10, g_uart10_receive_buffer, g_uart10_transmit_buffer}, // UART_10
    Mapping{&huart1, g_uart1_receive_buffer, g_uart1_transmit_buffer},    // UART_METER
    Mapping{&huart2, g_uart2_receive_buffer, g_uart2_transmit_buffer},    // UART_LINK（RS485）
    Mapping{&huart3, g_uart3_receive_buffer, g_uart3_transmit_buffer},    // UART_IMU_LINK（RS485）
};
static_assert(std::tuple_size_v<decltype(MAPPINGS)> == board::UART_COUNT, "表长必须与 board.hpp 一致");

std::array<PortState, board::UART_COUNT> g_ports{};

int index_of(const UART_HandleTypeDef *handle) noexcept
{
    for (std::size_t index = 0U; index < MAPPINGS.size(); ++index)
    {
        if (MAPPINGS[index].handle == handle)
        {
            return static_cast<int>(index);
        }
    }
    return -1;
}

bool data_cache_enabled() noexcept
{
    return (SCB->CCR & SCB_CCR_DC_Msk) != 0U;
}

bool is_receiving(const Mapping &mapping) noexcept
{
    const UART_HandleTypeDef *const handle = mapping.handle;
    return handle->hdmarx != nullptr && handle->RxState == HAL_UART_STATE_BUSY_RX &&
           handle->ReceptionType == HAL_UART_RECEPTION_TOIDLE &&
           HAL_DMA_GetState(handle->hdmarx) == HAL_DMA_STATE_BUSY && (handle->Instance->CR3 & USART_CR3_DMAR) != 0U;
}

bool start_receive(const Mapping &mapping) noexcept
{
    UART_HandleTypeDef *const handle = mapping.handle;
    if (handle->hdmarx == nullptr || handle->RxState != HAL_UART_STATE_READY ||
        HAL_DMA_GetState(handle->hdmarx) != HAL_DMA_STATE_READY)
    {
        return false;
    }
    if (data_cache_enabled())
    {
        SCB_CleanInvalidateDCache_by_Addr(mapping.receive_buffer, RECEIVE_DMA_CAPACITY);
    }
    // 接收停着的时候对端可能还在发（比如本板刚复位、另一块板照常发帧）：没有硬件 FIFO，接收寄存器满了再来一个
    // 字节就置上溢出标志。HAL 先启动 DMA、开错误中断，最后才置 DMAR；带着上溢出标志开中断，错误中断就在这两步
    // 之间进来，HAL 当作非 DMA 接收直接调错误回调，那时 DMA 还在忙，重新开接收失败，HAL 随后照样置上 DMAR，
    // 端口从此收不到数据（上电时 init_uart() 因此失败）。所以先清错误标志、丢掉已收到的数据，并在临界区里
    // 开始接收：屏蔽期间约 1 µs，1 Mbps 下两个字节要 20 µs，等不到上溢出。
    const hal::os::CriticalSection guard;
    __HAL_UART_CLEAR_FLAG(handle, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
    __HAL_UART_SEND_REQ(handle, UART_RXDATA_FLUSH_REQUEST);
    if (HAL_UARTEx_ReceiveToIdle_DMA(handle, mapping.receive_buffer, RECEIVE_DMA_CAPACITY) != HAL_OK)
    {
        return false;
    }
    __HAL_DMA_DISABLE_IT(handle->hdmarx, DMA_IT_HT); // 只在空闲或满缓冲时通知，不要半满中断
    return is_receiving(mapping);
}

// 接收 DMA 改用直接模式（不经 FIFO），覆盖 CubeMX 的设置。FIFO 模式下，空闲事件时 HAL 在 UART 中断里用阻塞的
// HAL_DMA_Abort 停接收流，偶尔等不到流的 EN 清零；中断里 HAL 节拍不走，超时永不触发，整块板卡死在 UART 中断里
// （USART2 两板互发 1 Mbps 时约五分之一的上电复现）。直接模式下每个字节立刻写进内存，停流不用等 FIFO。
bool use_direct_receive(const Mapping &mapping) noexcept
{
    DMA_HandleTypeDef *const dma = mapping.handle->hdmarx;
    if (dma == nullptr || dma->Init.FIFOMode == DMA_FIFOMODE_DISABLE)
    {
        return true;
    }
    dma->Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    return HAL_DMA_Init(dma) == HAL_OK;
}

// 接收出错后重新开始；失败则端口停止接收
void restart_receive(PortState &port, const Mapping &mapping) noexcept
{
    if (!is_receiving(mapping) && !start_receive(mapping))
    {
        ++port.statistics.restart_failure_count;
        port.receiving = false;
    }
}

} // namespace

bool port::init_uart() noexcept
{
    for (std::size_t index = 0U; index < MAPPINGS.size(); ++index)
    {
        PortState &port = g_ports[index];
        port.receiving = true; // 先置位：接收一开始中断就可能进来
        if (!use_direct_receive(MAPPINGS[index]) || !start_receive(MAPPINGS[index]))
        {
            port.receiving = false;
            return false;
        }
    }
    return true;
}

namespace port::uart
{

using hal::uart::MAX_WRITE_LENGTH;
using hal::uart::Statistics;
using hal::uart::WriteResult;
namespace os = hal::os;

bool Port::is_ready() const noexcept
{
    return index_ < MAPPINGS.size() && g_ports[index_].receiving && is_receiving(MAPPINGS[index_]);
}

std::size_t Port::read(std::uint8_t *data, std::size_t capacity) noexcept
{
    if (index_ >= MAPPINGS.size() || data == nullptr)
    {
        return 0U;
    }
    PortState &state = g_ports[index_];
    if (!state.receiving)
    {
        // 上一次出错后没恢复：在任务里重开接收（中断里不能阻塞等 DMA 停）
        const Mapping &mapping = MAPPINGS[index_];
        if (!start_receive(mapping) && mapping.handle->RxState != HAL_UART_STATE_READY)
        {
            (void)HAL_UART_AbortReceive(mapping.handle);
            (void)start_receive(mapping);
        }
        if (!is_receiving(mapping))
        {
            return 0U;
        }
        state.receiving = true;
    }
    return state.receive_queue.pop(data, capacity);
}

WriteResult Port::write(const std::uint8_t *data, std::size_t length) noexcept
{
    if (index_ >= MAPPINGS.size() || data == nullptr || length == 0U || length > MAX_WRITE_LENGTH)
    {
        return WriteResult::INVALID_ARGUMENT;
    }
    const Mapping &mapping = MAPPINGS[index_];
    if (mapping.transmit_buffer == nullptr || mapping.handle->hdmatx == nullptr)
    {
        return WriteResult::UNSUPPORTED;
    }
    PortState &state = g_ports[index_];
    if (!state.receiving)
    {
        return WriteResult::NOT_READY;
    }

    const os::CriticalSection guard;
    if (state.transmit_active || mapping.handle->gState != HAL_UART_STATE_READY ||
        HAL_DMA_GetState(mapping.handle->hdmatx) != HAL_DMA_STATE_READY)
    {
        return WriteResult::BUSY;
    }
    std::memcpy(mapping.transmit_buffer, data, length);
    if (data_cache_enabled())
    {
        const auto aligned = static_cast<std::int32_t>((length + CACHE_LINE_SIZE - 1U) & ~(CACHE_LINE_SIZE - 1U));
        SCB_CleanDCache_by_Addr(mapping.transmit_buffer, aligned);
    }
    state.transmit_length = static_cast<std::uint32_t>(length);
    state.transmit_active = true;
    if (HAL_UART_Transmit_DMA(mapping.handle, mapping.transmit_buffer, static_cast<std::uint16_t>(length)) != HAL_OK)
    {
        state.transmit_active = false;
        state.transmit_length = 0U;
        ++state.statistics.transmit_failure_count;
        return WriteResult::ERROR;
    }
    return WriteResult::STARTED;
}

bool Port::set_receive_notification(hal::Callback callback, void *context) noexcept
{
    if (index_ >= MAPPINGS.size())
    {
        return false;
    }
    g_ports[index_].receive_notification.set(callback, context);
    return true;
}

bool Port::set_write_notification(hal::Callback callback, void *context) noexcept
{
    if (index_ >= MAPPINGS.size())
    {
        return false;
    }
    g_ports[index_].write_notification.set(callback, context);
    return true;
}

Statistics Port::statistics() const noexcept
{
    if (index_ >= MAPPINGS.size())
    {
        return Statistics{};
    }
    const os::CriticalSection guard;
    return g_ports[index_].statistics;
}

} // namespace port::uart

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *handle)
{
    const int index = index_of(handle);
    if (index < 0)
    {
        return;
    }
    PortState &port = g_ports[static_cast<std::size_t>(index)];
    if (!port.transmit_active)
    {
        return;
    }
    port.statistics.transmitted_byte_count += port.transmit_length;
    port.transmit_length = 0U;
    port.transmit_active = false;
    port.write_notification.fire();
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *handle, std::uint16_t size)
{
    const int index = index_of(handle);
    if (index < 0)
    {
        return;
    }
    PortState &port = g_ports[static_cast<std::size_t>(index)];
    const Mapping &mapping = MAPPINGS[static_cast<std::size_t>(index)];
    if (!port.receiving || HAL_UARTEx_GetRxEventType(handle) == HAL_UART_RXEVENT_HT)
    {
        return;
    }

    bool received = false;
    if (size > 0U && size <= RECEIVE_DMA_CAPACITY)
    {
        if (data_cache_enabled())
        {
            SCB_InvalidateDCache_by_Addr(mapping.receive_buffer, RECEIVE_DMA_CAPACITY);
        }
        const std::size_t accepted = port.receive_queue.push(mapping.receive_buffer, size);
        port.statistics.received_byte_count += size;
        port.statistics.dropped_byte_count += static_cast<std::uint32_t>(size - accepted);
        received = true;
    }
    else
    {
        ++port.statistics.error_event_count;
    }

    restart_receive(port, mapping);
    if (received)
    {
        port.receive_notification.fire();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *handle)
{
    const int index = index_of(handle);
    if (index < 0)
    {
        return;
    }
    PortState &port = g_ports[static_cast<std::size_t>(index)];
    if (!port.receiving)
    {
        return;
    }
    ++port.statistics.error_event_count;
    bool write_failed = false;
    if (port.transmit_active)
    {
        port.transmit_length = 0U;
        port.transmit_active = false;
        ++port.statistics.transmit_failure_count;
        write_failed = true;
    }
    restart_receive(port, MAPPINGS[static_cast<std::size_t>(index)]);
    if (write_failed)
    {
        port.write_notification.fire();
    }
}

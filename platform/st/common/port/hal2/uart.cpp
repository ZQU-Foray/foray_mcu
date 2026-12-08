// hal::uart 的 HAL2 共用实现（port::uart::Port）。端口表是 board_map.hpp 的 UART_PORTS。
// 接收：生成代码把接收 DMA 配成循环模式，开始后一直不停。线路空闲、半满、满三种事件都只做一件事：读 DMA 的
// 当前位置，把上次位置之后的字节放进软件队列（SPSC：中断写、任务读）。不用 HAL 给的字节数：串口中断与 DMA 中断
// 同优先级，两个一起挂起时先后不定，按各自的字节数算会重复。
// 覆盖 HAL 弱符号 HAL_UART_RxCpltCallback、HAL_UART_RxHalfCpltCallback、HAL_UART_TxCpltCallback、
// HAL_UART_ErrorCallback：board_map.hpp 带进 HAL 头，定义因此是 C 链接（规则 16）。
#include "hal/uart.hpp"

#include "board_map.hpp"
#include "hal/os/critical_section.hpp"
#include "notifier.hpp"
#include "port.hpp"
#include "utils/concurrency/spsc_queue.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace
{

using port::map::UART_PORTS;

// 2 Mbps 下 128 字节是 640 µs，半满事件 320 µs 一次：中断被屏蔽的时间远小于它，位置不会绕过一整圈
constexpr std::uint32_t RECEIVE_DMA_CAPACITY{128U};
constexpr std::size_t RECEIVE_QUEUE_CAPACITY{512U};
static_assert(RECEIVE_QUEUE_CAPACITY >= 2U * RECEIVE_DMA_CAPACITY);

struct PortState
{
    concurrency::SpscQueue<std::uint8_t, RECEIVE_QUEUE_CAPACITY> receive_queue{};
    hal::uart::Statistics statistics{}; // 中断里写；任务在临界区内读
    port::Notifier receive_notification{};
    port::Notifier write_notification{};
    std::array<std::uint8_t, RECEIVE_DMA_CAPACITY> receive_buffer{}; // 没有 D-cache，DMA 缓冲放普通内存
    std::array<std::uint8_t, hal::uart::MAX_WRITE_LENGTH> transmit_buffer{};
    std::uint32_t receive_position{0U}; // 以下只在临界区内或框架中断里读写
    std::uint32_t transmit_length{0U};
    bool transmit_active{false};
    bool receiving{false};
};

std::array<PortState, UART_PORTS.size()> g_ports{};

int index_of(const hal_uart_handle_t *handle) noexcept
{
    for (std::size_t index = 0U; index < UART_PORTS.size(); ++index)
    {
        if (UART_PORTS[index].handle() == handle)
        {
            return static_cast<int>(index);
        }
    }
    return -1;
}

USART_TypeDef *registers(const hal_uart_handle_t *handle) noexcept
{
    return reinterpret_cast<USART_TypeDef *>(static_cast<std::uintptr_t>(handle->instance));
}

bool is_receiving(const hal_uart_handle_t *handle) noexcept
{
    return handle->hdma_rx != nullptr && handle->rx_state == HAL_UART_RX_STATE_ACTIVE &&
           HAL_DMA_GetState(handle->hdma_rx) == HAL_DMA_STATE_ACTIVE &&
           LL_USART_IsEnabledDMAReq_RX(registers(handle)) != 0U;
}

// HAL 不检查句柄是否空闲（USE_HAL_CHECK_PROCESS_STATE 为 0），这里自己查
bool start_receive(std::size_t index) noexcept
{
    hal_uart_handle_t *const handle = UART_PORTS[index].handle();
    PortState &state = g_ports[index];
    if (handle->hdma_rx == nullptr || handle->hdma_rx->xfer_mode != HAL_DMA_XFER_MODE_LINKEDLIST_CIRCULAR ||
        handle->rx_state != HAL_UART_RX_STATE_IDLE || HAL_DMA_GetState(handle->hdma_rx) != HAL_DMA_STATE_IDLE)
    {
        return false;
    }
    // 接收停着的时候对端可能还在发，先清掉留下的错误标志与数据，免得一开始就进错误中断。
    // 生成代码开了接收超时：按空闲接收时 HAL 把超时当错误、停掉接收，所以关掉它，超时标志也要清
    const hal::os::CriticalSection guard;
    if (HAL_UART_DisableReceiverTimeout(handle) != HAL_OK)
    {
        return false;
    }
    LL_USART_ClearFlag(registers(handle),
                       LL_USART_ICR_ORECF | LL_USART_ICR_NECF | LL_USART_ICR_PECF | LL_USART_ICR_FECF |
                           LL_USART_ICR_RTOCF);
    LL_USART_RequestRxDataFlush(registers(handle));
    state.receive_position = 0U;
    return HAL_UART_ReceiveToIdle_DMA(handle, state.receive_buffer.data(), RECEIVE_DMA_CAPACITY) == HAL_OK;
}

// 中断里：把上次位置到 DMA 当前位置之间的字节放进软件队列
void drain(const hal_uart_handle_t *handle) noexcept
{
    const int index = index_of(handle);
    if (index < 0)
    {
        return;
    }
    PortState &state = g_ports[static_cast<std::size_t>(index)];
    if (!state.receiving)
    {
        return;
    }
    // 一圈刚结束、还没装入下一圈时剩余数是 0，位置按 0 算
    const std::uint32_t remaining = LL_DMA_GetBlkDataLength(
        reinterpret_cast<DMA_Channel_TypeDef *>(static_cast<std::uintptr_t>(handle->hdma_rx->instance)));
    const std::uint32_t position = (RECEIVE_DMA_CAPACITY - remaining) % RECEIVE_DMA_CAPACITY;
    bool received = false;
    while (state.receive_position != position)
    {
        const std::uint32_t end = position > state.receive_position ? position : RECEIVE_DMA_CAPACITY;
        const std::uint32_t length = end - state.receive_position;
        const std::size_t accepted =
            state.receive_queue.push(state.receive_buffer.data() + state.receive_position, length);
        state.statistics.received_byte_count += length;
        state.statistics.dropped_byte_count += static_cast<std::uint32_t>(length - accepted);
        state.receive_position = end % RECEIVE_DMA_CAPACITY;
        received = true;
    }
    if (received)
    {
        state.receive_notification.fire();
    }
}

} // namespace

bool port::init_uart() noexcept
{
    for (std::size_t index = 0U; index < UART_PORTS.size(); ++index)
    {
        g_ports[index].receiving = true; // 先置位：接收一开始中断就可能进来
        if (!start_receive(index))
        {
            g_ports[index].receiving = false;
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
    return index_ < UART_PORTS.size() && g_ports[index_].receiving && is_receiving(UART_PORTS[index_].handle());
}

std::size_t Port::read(std::uint8_t *data, std::size_t capacity) noexcept
{
    if (index_ >= UART_PORTS.size() || data == nullptr)
    {
        return 0U;
    }
    PortState &state = g_ports[index_];
    if (!state.receiving)
    {
        // 上一次出错后没恢复：在任务里停干净再重开（中断里不能阻塞等 DMA 停）
        (void)HAL_UART_AbortReceive(UART_PORTS[index_].handle());
        state.receiving = true; // 先置位：接收一开始中断就可能进来
        if (!start_receive(index_))
        {
            state.receiving = false;
            return 0U;
        }
    }
    return state.receive_queue.pop(data, capacity);
}

WriteResult Port::write(const std::uint8_t *data, std::size_t length) noexcept
{
    if (index_ >= UART_PORTS.size() || data == nullptr || length == 0U || length > MAX_WRITE_LENGTH)
    {
        return WriteResult::INVALID_ARGUMENT;
    }
    hal_uart_handle_t *const handle = UART_PORTS[index_].handle();
    if (!UART_PORTS[index_].transmit || handle->hdma_tx == nullptr)
    {
        return WriteResult::UNSUPPORTED;
    }
    PortState &state = g_ports[index_];
    if (!state.receiving)
    {
        return WriteResult::NOT_READY;
    }

    const os::CriticalSection guard;
    if (state.transmit_active || handle->tx_state != HAL_UART_TX_STATE_IDLE ||
        HAL_DMA_GetState(handle->hdma_tx) != HAL_DMA_STATE_IDLE)
    {
        return WriteResult::BUSY;
    }
    std::memcpy(state.transmit_buffer.data(), data, length);
    state.transmit_length = static_cast<std::uint32_t>(length);
    state.transmit_active = true;
    if (HAL_UART_Transmit_DMA(handle, state.transmit_buffer.data(), state.transmit_length) != HAL_OK)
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
    if (index_ >= UART_PORTS.size())
    {
        return false;
    }
    g_ports[index_].receive_notification.set(callback, context);
    return true;
}

bool Port::set_write_notification(hal::Callback callback, void *context) noexcept
{
    if (index_ >= UART_PORTS.size())
    {
        return false;
    }
    g_ports[index_].write_notification.set(callback, context);
    return true;
}

Statistics Port::statistics() const noexcept
{
    if (index_ >= UART_PORTS.size())
    {
        return Statistics{};
    }
    const os::CriticalSection guard;
    return g_ports[index_].statistics;
}

} // namespace port::uart

void HAL_UART_RxCpltCallback(hal_uart_handle_t *handle, std::uint32_t size, hal_uart_rx_event_types_t event)
{
    static_cast<void>(size); // 位置以 DMA 的剩余数为准，见文件开头
    static_cast<void>(event);
    drain(handle);
}

void HAL_UART_RxHalfCpltCallback(hal_uart_handle_t *handle)
{
    drain(handle);
}

void HAL_UART_TxCpltCallback(hal_uart_handle_t *handle)
{
    const int index = index_of(handle);
    if (index < 0)
    {
        return;
    }
    PortState &state = g_ports[static_cast<std::size_t>(index)];
    if (!state.transmit_active)
    {
        return;
    }
    state.statistics.transmitted_byte_count += state.transmit_length;
    state.transmit_length = 0U;
    state.transmit_active = false;
    state.write_notification.fire();
}

// 接收出错时 HAL 已经停掉接收 DMA，缓冲里还没取走的字节属于坏帧，不要了；发送不受影响。
// 发送 DMA 出错时 HAL 把发送状态置为空闲，据此区分
void HAL_UART_ErrorCallback(hal_uart_handle_t *handle)
{
    const int index = index_of(handle);
    if (index < 0)
    {
        return;
    }
    PortState &state = g_ports[static_cast<std::size_t>(index)];
    if (!state.receiving)
    {
        return;
    }
    ++state.statistics.error_event_count;
    const bool write_failed = state.transmit_active && handle->tx_state == HAL_UART_TX_STATE_IDLE;
    if (write_failed)
    {
        state.transmit_length = 0U;
        state.transmit_active = false;
        ++state.statistics.transmit_failure_count;
    }
    if (!is_receiving(handle) && !start_receive(static_cast<std::size_t>(index)))
    {
        ++state.statistics.restart_failure_count;
        state.receiving = false; // 下一次 read() 在任务里重开
    }
    if (write_failed)
    {
        state.write_notification.fire();
    }
}

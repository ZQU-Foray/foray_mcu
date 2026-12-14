// hal::spi 的 HAL2 共用实现（port::spi::Device），事务与出错恢复的做法同 DM-MC02 的 spi.cpp，没有 D-cache 维护。
// 总线表与设备表是 board_map.hpp 的 SPI_BUSES、SPI_DEVICES；同一条总线上的设备共用一份总线状态。
// 覆盖 HAL 弱符号 HAL_SPI_TxCpltCallback、HAL_SPI_TxRxCpltCallback、HAL_SPI_ErrorCallback：board_map.hpp 带进 HAL 头，
// 定义因此是 C 链接（规则 16）。
//
// 异步事务（DMA）：发送数据先拷进 DMA 缓冲区，调用方的缓冲区返回前就能复用。全双工要等 SPI 传输结束（TxRxCplt）
// 与 TX DMA 结束两件事都发生才算完成：两个中断同优先级，一起挂起时先后不定，TX DMA 还没收尾就开始下一次会出错。
// HAL 不检查句柄是否空闲（USE_HAL_CHECK_PROCESS_STATE 为 0），由 acquire() 查。
#include "hal/spi.hpp"

#include "board_map.hpp"
#include "hal/os/critical_section.hpp"
#include "port.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace
{

using port::map::SPI_BUSES;
using port::map::SPI_DEVICES;
using Result = hal::spi::Result;

constexpr std::size_t ASYNC_CAPACITY{hal::spi::MAX_ASYNC_LENGTH};
constexpr std::size_t BLOCKING_MAX_LENGTH{0xFFFFU}; // 硬件的传输长度是 16 位

struct BusState
{
    std::array<std::uint8_t, ASYNC_CAPACITY> transmit_buffer{};
    std::array<std::uint8_t, ASYNC_CAPACITY> receive_buffer{};
    // 以下只在临界区内或框架中断里读写
    bool busy{false};
    bool active{false}; // 有异步事务
    bool spi_completed{false};
    bool transmit_dma_completed{false};
    bool transfer{false};
    std::uint8_t device{0U};
    std::uint8_t *receive_data{nullptr};
    std::uint32_t length{0U};
    hal::Callback callback{nullptr};
    void *context{nullptr};
};

std::array<BusState, SPI_BUSES.size()> g_buses{};
std::array<std::atomic<Result>, SPI_DEVICES.size()> g_results{};
bool g_initialized{false};

int bus_index_of(const hal_spi_handle_t *handle) noexcept
{
    for (std::size_t index = 0U; index < SPI_BUSES.size(); ++index)
    {
        if (SPI_BUSES[index].handle() == handle)
        {
            return static_cast<int>(index);
        }
    }
    return -1;
}

void select(const port::map::SpiDevice &device) noexcept
{
    HAL_GPIO_WritePin(device.chip_select_port, device.chip_select_mask, HAL_GPIO_PIN_RESET);
}

void deselect(const port::map::SpiDevice &device) noexcept
{
    HAL_GPIO_WritePin(device.chip_select_port, device.chip_select_mask, HAL_GPIO_PIN_SET);
}

Result map_status(hal_status_t status) noexcept
{
    switch (status)
    {
    case HAL_OK:
        return Result::COMPLETED;
    case HAL_BUSY:
        return Result::BUSY;
    case HAL_TIMEOUT:
        return Result::TIMEOUT;
    default:
        return Result::ERROR;
    }
}

bool dma_idle(const hal_dma_handle_t *dma) noexcept
{
    return dma != nullptr && HAL_DMA_GetState(dma) == HAL_DMA_STATE_IDLE;
}

bool dma_idle(std::size_t bus) noexcept
{
    const hal_spi_handle_t *const handle = SPI_BUSES[bus].handle();
    return dma_idle(handle->hdma_tx) && (!SPI_BUSES[bus].receive || dma_idle(handle->hdma_rx));
}

// 单次传输、按字节搬运。字节宽度不对时 HAL 的全双工函数不启动传输却返回成功，所以启动时先查
bool dma_configured(hal_dma_handle_t *dma) noexcept
{
    if (!dma_idle(dma) || dma->xfer_mode != HAL_DMA_XFER_MODE_DIRECT)
    {
        return false;
    }
    hal_dma_direct_xfer_config_t config{};
    HAL_DMA_GetConfigDirectXfer(dma, &config);
    return config.src_data_width == HAL_DMA_SRC_DATA_WIDTH_BYTE &&
           config.dest_data_width == HAL_DMA_DEST_DATA_WIDTH_BYTE;
}

// ---- 总线占用 ----

void release(BusState &bus) noexcept
{
    const hal::os::CriticalSection guard;
    bus.busy = false;
}

// 占住设备所在的总线；成功返回 COMPLETED
Result acquire(std::uint8_t index) noexcept
{
    if (index >= SPI_DEVICES.size())
    {
        return Result::INVALID_ARGUMENT;
    }
    if (!g_initialized)
    {
        return Result::NOT_READY;
    }
    const std::size_t bus_index = SPI_DEVICES[index].bus;
    BusState &bus = g_buses[bus_index];
    {
        const hal::os::CriticalSection guard;
        if (bus.busy)
        {
            return Result::BUSY;
        }
        bus.busy = true;
    }
    const hal_spi_state_t state = HAL_SPI_GetState(SPI_BUSES[bus_index].handle());
    if (state == HAL_SPI_STATE_IDLE && dma_idle(bus_index))
    {
        return Result::COMPLETED;
    }
    release(bus);
    const bool unusable = state == HAL_SPI_STATE_RESET || state == HAL_SPI_STATE_INIT || state == HAL_SPI_STATE_FAULT;
    return unusable ? Result::NOT_READY : Result::BUSY;
}

// ---- 异步事务的结束（框架中断里） ----

void reset_async(BusState &bus) noexcept
{
    bus.active = false;
    bus.spi_completed = false;
    bus.transmit_dma_completed = false;
    bus.transfer = false;
    bus.receive_data = nullptr;
    bus.length = 0U;
    bus.callback = nullptr;
    bus.context = nullptr;
}

void finalize(BusState &bus, Result result) noexcept
{
    std::uint8_t device = 0U;
    hal::Callback callback = nullptr;
    void *context = nullptr;
    std::uint8_t *receive_data = nullptr;
    std::uint32_t length = 0U;
    {
        const hal::os::CriticalSection guard;
        if (!bus.active)
        {
            return;
        }
        device = bus.device;
        callback = bus.callback;
        context = bus.context;
        receive_data = bus.receive_data; // 只发送的事务为空
        length = bus.length;
        reset_async(bus);
    }

    deselect(SPI_DEVICES[device]);
    if (result == Result::COMPLETED && receive_data != nullptr)
    {
        std::memcpy(receive_data, bus.receive_buffer.data(), length);
    }
    g_results[device].store(result, std::memory_order_release);
    release(bus);
    if (callback != nullptr)
    {
        callback(context);
    }
}

void try_finalize_transfer(BusState &bus) noexcept
{
    if (bus.active && bus.transfer && bus.spi_completed && bus.transmit_dma_completed)
    {
        finalize(bus, Result::COMPLETED);
    }
}

// 全双工时 HAL 不关心 TX DMA 何时结束，这里接管它的完成回调
void on_transmit_dma_complete(hal_dma_handle_t *dma) noexcept
{
    const int index = bus_index_of(static_cast<const hal_spi_handle_t *>(dma->p_parent));
    if (index < 0)
    {
        return;
    }
    BusState &bus = g_buses[static_cast<std::size_t>(index)];
    if (bus.active && bus.transfer)
    {
        bus.transmit_dma_completed = true;
        try_finalize_transfer(bus);
    }
}

bool dma_settled(const hal_dma_handle_t *dma) noexcept
{
    if (dma == nullptr)
    {
        return true;
    }
    const hal_dma_state_t state = HAL_DMA_GetState(dma);
    return state != HAL_DMA_STATE_ACTIVE && state != HAL_DMA_STATE_ABORT;
}

// 出错后要等两个 DMA 通道都停下才算结束，否则下一次事务会撞上还在跑的通道
void complete_error_if_settled(const hal_spi_handle_t *handle) noexcept
{
    const int index = bus_index_of(handle);
    if (index >= 0 && dma_settled(handle->hdma_tx) && dma_settled(handle->hdma_rx))
    {
        finalize(g_buses[static_cast<std::size_t>(index)], Result::ERROR);
    }
}

void on_dma_aborted_after_error(hal_dma_handle_t *dma) noexcept
{
    complete_error_if_settled(static_cast<const hal_spi_handle_t *>(dma->p_parent));
}

void abort_active_dma(hal_dma_handle_t *dma) noexcept
{
    if (dma != nullptr && HAL_DMA_GetState(dma) == HAL_DMA_STATE_ACTIVE)
    {
        dma->p_xfer_abort_cb = on_dma_aborted_after_error;
        // 返回错误表示通道其实已经停了，HAL 已把状态置为空闲，不会再有回调
        (void)HAL_DMA_Abort_IT(dma);
    }
}

// ---- 事务的开始（任务里） ----

Result start_async(std::uint8_t index,
                   const std::uint8_t *transmit_data,
                   std::uint8_t *receive_data,
                   std::size_t length,
                   bool transfer,
                   hal::Callback callback,
                   void *context) noexcept
{
    if (transmit_data == nullptr || (transfer && receive_data == nullptr) || length == 0U || length > ASYNC_CAPACITY)
    {
        return Result::INVALID_ARGUMENT;
    }
    const Result acquired = acquire(index);
    if (acquired != Result::COMPLETED)
    {
        return acquired;
    }
    const port::map::SpiDevice &device = SPI_DEVICES[index];
    BusState &bus = g_buses[device.bus];
    if (transfer && !SPI_BUSES[device.bus].receive)
    {
        release(bus);
        return Result::UNSUPPORTED;
    }
    hal_spi_handle_t *const handle = SPI_BUSES[device.bus].handle();
    std::memcpy(bus.transmit_buffer.data(), transmit_data, length);

    hal_status_t status = HAL_OK;
    {
        // DMA 完成中断在临界区结束之前进不来，所以先把事务状态写好再启动 DMA
        const hal::os::CriticalSection guard;
        bus.spi_completed = false;
        bus.transmit_dma_completed = false;
        bus.transfer = transfer;
        bus.device = index;
        bus.receive_data = receive_data;
        bus.length = static_cast<std::uint32_t>(length);
        bus.callback = callback;
        bus.context = context;
        g_results[index].store(Result::BUSY, std::memory_order_relaxed);
        bus.active = true;

        select(device);
        if (transfer)
        {
            status =
                HAL_SPI_TransmitReceive_DMA(handle, bus.transmit_buffer.data(), bus.receive_buffer.data(), bus.length);
            if (status == HAL_OK)
            {
                handle->hdma_tx->p_xfer_cplt_cb = on_transmit_dma_complete;
            }
        }
        else
        {
            status = HAL_SPI_Transmit_DMA(handle, bus.transmit_buffer.data(), bus.length);
        }
        if (status != HAL_OK)
        {
            reset_async(bus);
            g_results[index].store(map_status(status), std::memory_order_relaxed);
        }
    }

    if (status == HAL_OK)
    {
        return Result::STARTED;
    }
    deselect(device);
    release(bus);
    return map_status(status);
}

Result blocking(std::uint8_t index,
                const std::uint8_t *transmit_data,
                std::uint8_t *receive_data,
                std::size_t length,
                hal::os::Microseconds timeout,
                bool transfer) noexcept
{
    if (transmit_data == nullptr || (transfer && receive_data == nullptr) || length == 0U ||
        length > BLOCKING_MAX_LENGTH)
    {
        return Result::INVALID_ARGUMENT;
    }
    const Result acquired = acquire(index);
    if (acquired != Result::COMPLETED)
    {
        return acquired;
    }
    const port::map::SpiDevice &device = SPI_DEVICES[index];
    BusState &bus = g_buses[device.bus];
    if (transfer && !SPI_BUSES[device.bus].receive)
    {
        release(bus);
        return Result::UNSUPPORTED;
    }
    hal_spi_handle_t *const handle = SPI_BUSES[device.bus].handle();

    // HAL 的超时以 ms 计：向上取整
    const std::uint32_t timeout_ms = timeout / hal::os::MICROSECONDS_PER_MILLISECOND +
                                     (timeout % hal::os::MICROSECONDS_PER_MILLISECOND != 0U ? 1U : 0U);
    const auto count = static_cast<std::uint32_t>(length);
    select(device);
    const hal_status_t status = transfer
                                    ? HAL_SPI_TransmitReceive(handle, transmit_data, receive_data, count, timeout_ms)
                                    : HAL_SPI_Transmit(handle, transmit_data, count, timeout_ms);
    deselect(device);
    release(bus);
    return map_status(status);
}

} // namespace

bool port::init_spi() noexcept
{
    g_initialized = false;
    for (std::size_t index = 0U; index < SPI_BUSES.size(); ++index)
    {
        const hal_spi_handle_t *const handle = SPI_BUSES[index].handle();
        g_buses[index].busy = false;
        reset_async(g_buses[index]);
        if (HAL_SPI_GetState(handle) != HAL_SPI_STATE_IDLE || !dma_configured(handle->hdma_tx) ||
            (SPI_BUSES[index].receive && !dma_configured(handle->hdma_rx)))
        {
            return false;
        }
    }
    for (std::size_t index = 0U; index < SPI_DEVICES.size(); ++index)
    {
        g_results[index].store(Result::NOT_READY, std::memory_order_relaxed);
        deselect(SPI_DEVICES[index]);
    }
    g_initialized = true;
    return true;
}

namespace port::spi
{

bool Device::is_ready() const noexcept
{
    if (!g_initialized || index_ >= SPI_DEVICES.size())
    {
        return false;
    }
    const std::size_t bus = SPI_DEVICES[index_].bus;
    return !g_buses[bus].busy && HAL_SPI_GetState(SPI_BUSES[bus].handle()) == HAL_SPI_STATE_IDLE && dma_idle(bus);
}

Result Device::transmit(const std::uint8_t *data, std::size_t length, hal::os::Microseconds timeout) noexcept
{
    return blocking(index_, data, nullptr, length, timeout, false);
}

Result Device::transfer(const std::uint8_t *transmit_data,
                        std::uint8_t *receive_data,
                        std::size_t length,
                        hal::os::Microseconds timeout) noexcept
{
    return blocking(index_, transmit_data, receive_data, length, timeout, true);
}

Result
Device::start_transmit(const std::uint8_t *data, std::size_t length, hal::Callback callback, void *context) noexcept
{
    return start_async(index_, data, nullptr, length, false, callback, context);
}

Result Device::start_transfer(const std::uint8_t *transmit_data,
                              std::uint8_t *receive_data,
                              std::size_t length,
                              hal::Callback callback,
                              void *context) noexcept
{
    return start_async(index_, transmit_data, receive_data, length, true, callback, context);
}

Result Device::async_result() const noexcept
{
    if (index_ >= SPI_DEVICES.size())
    {
        return Result::INVALID_ARGUMENT;
    }
    if (!g_initialized)
    {
        return Result::NOT_READY;
    }
    return g_results[index_].load(std::memory_order_acquire);
}

} // namespace port::spi

void HAL_SPI_TxCpltCallback(hal_spi_handle_t *handle)
{
    const int index = bus_index_of(handle);
    if (index >= 0)
    {
        // 只发送的事务在这里结束；全双工不该走到这里
        BusState &bus = g_buses[static_cast<std::size_t>(index)];
        finalize(bus, bus.transfer ? Result::ERROR : Result::COMPLETED);
    }
}

void HAL_SPI_TxRxCpltCallback(hal_spi_handle_t *handle)
{
    const int index = bus_index_of(handle);
    if (index >= 0)
    {
        BusState &bus = g_buses[static_cast<std::size_t>(index)];
        bus.spi_completed = true; // 开始新事务时清零
        try_finalize_transfer(bus);
    }
}

// 传输结束时若发现错误，HAL 先调这里、再照常调完成回调：事务已经以 ERROR 结束，后一个回调不起作用
void HAL_SPI_ErrorCallback(hal_spi_handle_t *handle)
{
    abort_active_dma(handle->hdma_tx);
    abort_active_dma(handle->hdma_rx);
    complete_error_if_settled(handle);
}

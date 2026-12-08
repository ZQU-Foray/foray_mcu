// hal::can 的 HAL2 共用实现（port::can::Bus）：FDCAN 按 Classic CAN 工作，总线表是 board_map.hpp 的 CAN_BUSES。
// 过滤器由生成代码配置：标准帧进 FIFO0，扩展帧进 FIFO1，远程帧拒收。两个 FIFO 的中断走同一条中断线，
// 都把帧排进这条总线的软件队列（SPSC：中断写、接收方读）。硬件 FIFO 各只有 3 帧，靠中断及时搬走。
// 覆盖 HAL 弱符号 HAL_FDCAN_RxFifo0Callback、HAL_FDCAN_RxFifo1Callback、HAL_FDCAN_ErrorCallback：
// board_map.hpp 带进 HAL 头，定义因此是 C 链接（规则 16）。
#include "hal/can.hpp"

#include "board_map.hpp"
#include "hal/os/clock.hpp"
#include "hal/os/critical_section.hpp"
#include "notifier.hpp"
#include "port.hpp"
#include "utils/concurrency/spsc_queue.hpp"

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>

namespace
{

using port::map::CAN_BUSES;

constexpr std::size_t RECEIVE_QUEUE_CAPACITY{128U}; // 帧；1 Mbps 下约 15 ms 的满载流量
constexpr std::uint32_t ISR_DRAIN_LIMIT{8U};        // 一次回调最多搬运的帧数
constexpr std::size_t HARDWARE_DATA_CAPACITY{64U};  // FDCAN 报文 RAM 一个元素的数据区
constexpr std::uint32_t STANDARD_IDENTIFIER_MAX{0x7FFU};
constexpr std::uint32_t EXTENDED_IDENTIFIER_MAX{0x1FFFFFFFU};

struct BusState
{
    concurrency::SpscQueue<hal::can::Frame, RECEIVE_QUEUE_CAPACITY> receive_queue{};
    hal::can::Statistics statistics{}; // 只在中断里写；任务在临界区内读
    port::Notifier receive_notification{};
    bool receiver_claimed{false}; // 只在临界区内读写
};

std::array<BusState, CAN_BUSES.size()> g_buses{};
bool g_ready{false};

BusState *bus_of(const hal_fdcan_handle_t *handle) noexcept
{
    for (std::size_t index = 0U; index < CAN_BUSES.size(); ++index)
    {
        if (CAN_BUSES[index].handle() == handle)
        {
            return &g_buses[index];
        }
    }
    return nullptr;
}

bool is_bus_off(const hal_fdcan_handle_t *handle) noexcept
{
    hal_fdcan_protocol_status_t status{};
    return HAL_FDCAN_GetProtocolStatus(handle, &status) != HAL_OK || status.bus_off == HAL_FDCAN_BUS_OFF_FLAG_SET;
}

bool is_supported(const hal_fdcan_rx_header_t &header) noexcept
{
    return header.b.frame_type == HAL_FDCAN_FRAME_DATA && header.b.frame_format == HAL_FDCAN_HEADER_FRAME_FORMAT_CAN &&
           header.b.data_length <= HAL_FDCAN_DATA_LEN_CAN_FDCAN_8_BYTE;
}

// 中断里：把一个 FIFO 里的帧搬进软件队列。队列满或格式不支持的帧丢弃并计数。
void drain(BusState &bus, const hal_fdcan_handle_t *handle, hal_fdcan_rx_location_t fifo) noexcept
{
    for (std::uint32_t drained = 0U; drained < ISR_DRAIN_LIMIT; ++drained)
    {
        std::uint32_t fill_level = 0U;
        HAL_FDCAN_GetRxFifoFillLevel(handle, fifo, &fill_level);
        if (fill_level == 0U)
        {
            return;
        }
        // HAL 按 DLC 拷数据。经典帧的 DLC 可以是 9–15（数据仍是 8 字节），HAL 会按 CAN FD 的长度拷出 12–64 字节，
        // 所以先收进一个元素大小的缓冲，不能直接写 8 字节的 frame.data
        std::array<std::uint8_t, HARDWARE_DATA_CAPACITY> data; // 不清零：只用 HAL 写过的部分
        hal_fdcan_rx_header_t header{};
        if (HAL_FDCAN_GetReceivedMessage(handle, fifo, &header, data.data()) != HAL_OK)
        {
            ++bus.statistics.rx_dropped_count;
            return;
        }
        if (!is_supported(header))
        {
            ++bus.statistics.rx_dropped_count;
            continue;
        }
        hal::can::Frame frame{};
        frame.identifier = header.b.identifier;
        frame.identifier_type = header.b.identifier_type == HAL_FDCAN_ID_STANDARD ? hal::can::IdentifierType::STANDARD
                                                                                  : hal::can::IdentifierType::EXTENDED;
        frame.length = static_cast<std::uint8_t>(header.b.data_length); // 不超过 8 时就是字节数
        std::copy_n(data.begin(), frame.length, frame.data.begin());
        frame.received_us = hal::os::now_us();
        if (!bus.receive_queue.push(frame))
        {
            ++bus.statistics.rx_dropped_count;
        }
    }
}

void on_receive(const hal_fdcan_handle_t *handle, hal_fdcan_rx_location_t fifo, bool lost) noexcept
{
    BusState *const bus = bus_of(handle);
    if (bus == nullptr)
    {
        return;
    }
    if (lost)
    {
        ++bus->statistics.rx_hardware_loss_event_count;
    }
    drain(*bus, handle, fifo);
    bus->receive_notification.fire();
}

} // namespace

bool port::init_can() noexcept
{
    g_ready = false;
    for (std::size_t started = 0U; started < CAN_BUSES.size(); ++started)
    {
        hal_fdcan_handle_t *const handle = CAN_BUSES[started].handle();
        // 新消息与 Bus-Off 中断由生成代码打开，这里补上消息丢失中断
        if (HAL_FDCAN_GetState(handle) != HAL_FDCAN_STATE_IDLE ||
            HAL_FDCAN_EnableInterrupts(handle, HAL_FDCAN_IT_RX_FIFO_0_MSG_LOST | HAL_FDCAN_IT_RX_FIFO_1_MSG_LOST) !=
                HAL_OK ||
            HAL_FDCAN_Start(handle) != HAL_OK)
        {
            for (std::size_t index = 0U; index < started; ++index)
            {
                (void)HAL_FDCAN_Stop(CAN_BUSES[index].handle());
            }
            return false;
        }
    }
    g_ready = true;
    return true;
}

namespace port::can
{

using hal::can::Frame;
using hal::can::IdentifierType;
using hal::can::MAX_DATA_LENGTH;
using hal::can::ReceiveResult;
using hal::can::SendResult;
using hal::can::Statistics;
namespace os = hal::os;

bool Bus::is_ready() const noexcept
{
    return g_ready && index_ < CAN_BUSES.size() && !is_bus_off(CAN_BUSES[index_].handle());
}

bool Bus::claim_receiver() noexcept
{
    if (index_ >= CAN_BUSES.size())
    {
        return false;
    }
    const os::CriticalSection guard;
    BusState &bus = g_buses[index_];
    if (bus.receiver_claimed)
    {
        return false;
    }
    bus.receiver_claimed = true;
    return true;
}

SendResult Bus::send(const Frame &frame) noexcept
{
    const bool standard = frame.identifier_type == IdentifierType::STANDARD;
    if (index_ >= CAN_BUSES.size() || frame.length > MAX_DATA_LENGTH ||
        frame.identifier > (standard ? STANDARD_IDENTIFIER_MAX : EXTENDED_IDENTIFIER_MAX))
    {
        return SendResult::INVALID_ARGUMENT;
    }
    if (!g_ready)
    {
        return SendResult::NOT_READY;
    }
    hal_fdcan_handle_t *const handle = CAN_BUSES[index_].handle();
    if (is_bus_off(handle))
    {
        return SendResult::BUS_OFF;
    }

    hal_fdcan_tx_header_t header{}; // 其余字段为 0：数据帧、经典格式、不切换波特率、不记发送事件
    header.b.identifier = frame.identifier;
    header.b.identifier_type = standard ? HAL_FDCAN_ID_STANDARD : HAL_FDCAN_ID_EXTENDED;
    header.b.data_length = static_cast<hal_fdcan_data_length_code_t>(frame.length);

    // 查空位与写入硬件队列之间不能被别的发送方插入：多个任务可能向同一条总线发送
    const os::CriticalSection guard;
    if (HAL_FDCAN_GetTxFifoFreeLevel(handle) == HAL_FDCAN_TX_FIFO_FREE_LEVEL_0)
    {
        return SendResult::QUEUE_FULL;
    }
    return HAL_FDCAN_ReqTransmitMsgFromFIFOQ(handle, &header, frame.data.data()) == HAL_OK ? SendResult::QUEUED
                                                                                           : SendResult::ERROR;
}

ReceiveResult Bus::receive(Frame &frame) noexcept
{
    if (index_ >= CAN_BUSES.size())
    {
        return ReceiveResult::INVALID_ARGUMENT;
    }
    if (g_buses[index_].receive_queue.pop(frame))
    {
        return ReceiveResult::RECEIVED;
    }
    if (!g_ready)
    {
        return ReceiveResult::NOT_READY;
    }
    return is_bus_off(CAN_BUSES[index_].handle()) ? ReceiveResult::BUS_OFF : ReceiveResult::EMPTY;
}

bool Bus::set_receive_notification(hal::Callback callback, void *context) noexcept
{
    if (index_ >= CAN_BUSES.size())
    {
        return false;
    }
    g_buses[index_].receive_notification.set(callback, context);
    return true;
}

Statistics Bus::statistics() const noexcept
{
    if (index_ >= CAN_BUSES.size())
    {
        return Statistics{};
    }
    const os::CriticalSection guard; // 计数在中断里写，三个一起读才一致
    return g_buses[index_].statistics;
}

} // namespace port::can

void HAL_FDCAN_RxFifo0Callback(hal_fdcan_handle_t *handle, std::uint32_t interrupts)
{
    on_receive(handle, HAL_FDCAN_RX_FIFO_0, (interrupts & HAL_FDCAN_IT_RX_FIFO_0_MSG_LOST) != 0U);
}

void HAL_FDCAN_RxFifo1Callback(hal_fdcan_handle_t *handle, std::uint32_t interrupts)
{
    on_receive(handle, HAL_FDCAN_RX_FIFO_1, (interrupts & HAL_FDCAN_IT_RX_FIFO_1_MSG_LOST) != 0U);
}

// 只开了 Bus-Off 一种错误中断。进入与离开 Bus-Off 都会触发，只处理进入
void HAL_FDCAN_ErrorCallback(hal_fdcan_handle_t *handle)
{
    BusState *const bus = bus_of(handle);
    if (bus == nullptr || !is_bus_off(handle))
    {
        return;
    }
    ++bus->statistics.bus_off_count;
    // 硬件在 Bus-Off 时停止收发；恢复后控制器等满 128 × 11 个隐性位再重新加入总线
    (void)HAL_FDCAN_Recover(handle);
}

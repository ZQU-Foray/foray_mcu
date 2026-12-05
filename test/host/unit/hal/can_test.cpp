// hal::can 契约在 platform/mock 上的语义：驱动的宿主测试以它为准。
#include "hal/can.hpp"
#include "mock_hal.hpp"

#include <array>
#include <cassert>
#include <cstdint>

namespace
{

struct Wakeup
{
    hal::can::Bus &bus;
    std::uint32_t calls{0U};
    bool frame_was_queued{false};
};

// 接收通知：在帧入队之后调用，回调里就能 receive() 到
void on_receive(void *context) noexcept
{
    auto &wakeup = *static_cast<Wakeup *>(context);
    ++wakeup.calls;
    hal::can::Frame frame{};
    wakeup.frame_was_queued = wakeup.bus.receive(frame) == hal::can::ReceiveResult::RECEIVED;
}

hal::can::Frame make_frame(std::uint32_t identifier, hal::can::IdentifierType type, std::uint8_t length)
{
    hal::can::Frame frame{};
    frame.identifier = identifier;
    frame.identifier_type = type;
    frame.length = length;
    frame.data[0] = 0x5AU;
    return frame;
}

} // namespace

int main()
{
    mock::can::Bus can;
    hal::can::Bus &bus = can; // 经接口调用
    assert(bus.is_ready());

    // 接收方只能占用一次
    assert(bus.claim_receiver());
    assert(!bus.claim_receiver());

    // 发送：参数检查先于状态检查
    using Type = hal::can::IdentifierType;
    assert(bus.send(make_frame(0x7FFU, Type::STANDARD, 8U)) == hal::can::SendResult::QUEUED);
    assert(bus.send(make_frame(0x800U, Type::STANDARD, 8U)) == hal::can::SendResult::INVALID_ARGUMENT);
    assert(bus.send(make_frame(0x1FFFFFFFU, Type::EXTENDED, 0U)) == hal::can::SendResult::QUEUED);
    assert(bus.send(make_frame(0x20000000U, Type::EXTENDED, 0U)) == hal::can::SendResult::INVALID_ARGUMENT);
    assert(bus.send(make_frame(0x100U, Type::STANDARD, 9U)) == hal::can::SendResult::INVALID_ARGUMENT);
    assert(can.sent_count() == 2U);
    hal::can::Frame frame{};
    assert(can.pop_sent(frame) && frame.identifier == 0x7FFU && frame.data[0] == 0x5AU);
    assert(can.pop_sent(frame) && frame.identifier_type == Type::EXTENDED);
    assert(!can.pop_sent(frame));

    // 接收：空、收到、通知在入队之后
    assert(bus.receive(frame) == hal::can::ReceiveResult::EMPTY);
    Wakeup wakeup{bus};
    assert(bus.set_receive_notification(on_receive, &wakeup));
    assert(can.inject(0x201U, {1, 2, 3, 4, 5, 6, 7, 8}));
    assert(wakeup.calls == 1U && wakeup.frame_was_queued);
    assert(bus.set_receive_notification(nullptr, nullptr));
    assert(can.inject(0x202U, {}));
    assert(wakeup.calls == 1U);
    assert(bus.receive(frame) == hal::can::ReceiveResult::RECEIVED && frame.identifier == 0x202U);

    // 软件队列满：丢弃并计数
    for (std::size_t index = 0U; index < mock::can::QUEUE_CAPACITY; ++index)
    {
        assert(can.inject(0x300U, {}));
    }
    assert(!can.inject(0x301U, {}));
    assert(bus.statistics().rx_dropped_count == 1U);
    while (bus.receive(frame) == hal::can::ReceiveResult::RECEIVED)
    {
    }

    // Bus-Off 与未启动
    can.set_bus_off(true);
    assert(!bus.is_ready());
    assert(bus.send(make_frame(0x100U, Type::STANDARD, 1U)) == hal::can::SendResult::BUS_OFF);
    assert(bus.receive(frame) == hal::can::ReceiveResult::BUS_OFF);
    can.set_bus_off(false);
    can.set_ready(false);
    assert(bus.send(make_frame(0x100U, Type::STANDARD, 1U)) == hal::can::SendResult::NOT_READY);
    assert(bus.receive(frame) == hal::can::ReceiveResult::NOT_READY);
    can.set_ready(true);

    // 强制发送结果（如硬件队列满）：帧不进发送记录
    can.set_send_result(hal::can::SendResult::QUEUE_FULL);
    assert(bus.send(make_frame(0x100U, Type::STANDARD, 1U)) == hal::can::SendResult::QUEUE_FULL);
    assert(can.sent_count() == 0U);

    return 0;
}

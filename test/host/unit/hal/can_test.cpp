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
    hal::can::Bus bus;
    std::uint32_t calls{0U};
    bool frame_was_queued{false};
};

// 接收通知：在帧入队之后调用，回调里就能 receive() 到
void on_receive(void *context) noexcept
{
    auto &wakeup = *static_cast<Wakeup *>(context);
    ++wakeup.calls;
    hal::can::Frame frame{};
    wakeup.frame_was_queued = hal::can::receive(wakeup.bus, frame) == hal::can::ReceiveResult::RECEIVED;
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
    mock::can::reset();
    const hal::can::Bus bus{2U};
    static_assert(sizeof(hal::can::Bus) == 1U);
    assert(hal::can::is_ready(bus));

    // 接收方只能占用一次；无效编号占用失败
    assert(hal::can::claim_receiver(bus));
    assert(!hal::can::claim_receiver(bus));
    assert(!hal::can::claim_receiver(hal::can::Bus{mock::can::BUS_COUNT}));

    // 发送：参数检查先于状态检查
    using Type = hal::can::IdentifierType;
    assert(hal::can::send(bus, make_frame(0x7FFU, Type::STANDARD, 8U)) == hal::can::SendResult::QUEUED);
    assert(hal::can::send(bus, make_frame(0x800U, Type::STANDARD, 8U)) == hal::can::SendResult::INVALID_ARGUMENT);
    assert(hal::can::send(bus, make_frame(0x1FFFFFFFU, Type::EXTENDED, 0U)) == hal::can::SendResult::QUEUED);
    assert(hal::can::send(bus, make_frame(0x20000000U, Type::EXTENDED, 0U)) == hal::can::SendResult::INVALID_ARGUMENT);
    assert(hal::can::send(bus, make_frame(0x100U, Type::STANDARD, 9U)) == hal::can::SendResult::INVALID_ARGUMENT);
    assert(mock::can::sent_count(2U) == 2U);
    hal::can::Frame frame{};
    assert(mock::can::pop_sent(2U, frame) && frame.identifier == 0x7FFU && frame.data[0] == 0x5AU);
    assert(mock::can::pop_sent(2U, frame) && frame.identifier_type == Type::EXTENDED);
    assert(!mock::can::pop_sent(2U, frame));

    // 接收：空、收到、通知在入队之后
    assert(hal::can::receive(bus, frame) == hal::can::ReceiveResult::EMPTY);
    Wakeup wakeup{bus};
    assert(hal::can::set_receive_notification(bus, on_receive, &wakeup));
    assert(mock::can::inject(2U, 0x201U, {1, 2, 3, 4, 5, 6, 7, 8}));
    assert(wakeup.calls == 1U && wakeup.frame_was_queued);
    assert(hal::can::set_receive_notification(bus, nullptr, nullptr));
    assert(mock::can::inject(2U, 0x202U, {}));
    assert(wakeup.calls == 1U);
    assert(hal::can::receive(bus, frame) == hal::can::ReceiveResult::RECEIVED && frame.identifier == 0x202U);

    // 软件队列满：丢弃并计数
    for (std::size_t index = 0U; index < mock::can::QUEUE_CAPACITY; ++index)
    {
        assert(mock::can::inject(2U, 0x300U, {}));
    }
    assert(!mock::can::inject(2U, 0x301U, {}));
    assert(hal::can::statistics(bus).rx_dropped_count == 1U);
    while (hal::can::receive(bus, frame) == hal::can::ReceiveResult::RECEIVED)
    {
    }

    // Bus-Off 与未启动
    mock::can::set_bus_off(2U, true);
    assert(!hal::can::is_ready(bus));
    assert(hal::can::send(bus, make_frame(0x100U, Type::STANDARD, 1U)) == hal::can::SendResult::BUS_OFF);
    assert(hal::can::receive(bus, frame) == hal::can::ReceiveResult::BUS_OFF);
    mock::can::set_bus_off(2U, false);
    mock::can::set_ready(2U, false);
    assert(hal::can::send(bus, make_frame(0x100U, Type::STANDARD, 1U)) == hal::can::SendResult::NOT_READY);
    assert(hal::can::receive(bus, frame) == hal::can::ReceiveResult::NOT_READY);
    mock::can::set_ready(2U, true);

    // 强制发送结果（如硬件队列满）：帧不进发送记录
    mock::can::set_send_result(2U, hal::can::SendResult::QUEUE_FULL);
    assert(hal::can::send(bus, make_frame(0x100U, Type::STANDARD, 1U)) == hal::can::SendResult::QUEUE_FULL);
    assert(mock::can::sent_count(2U) == 0U);

    // 无效编号
    const hal::can::Bus invalid{mock::can::BUS_COUNT};
    assert(!hal::can::is_ready(invalid));
    assert(hal::can::send(invalid, make_frame(0x100U, Type::STANDARD, 1U)) == hal::can::SendResult::INVALID_ARGUMENT);
    assert(hal::can::receive(invalid, frame) == hal::can::ReceiveResult::INVALID_ARGUMENT);
    assert(!hal::can::set_receive_notification(invalid, on_receive, &wakeup));
    assert(hal::can::statistics(invalid).bus_off_count == 0U);
    return 0;
}

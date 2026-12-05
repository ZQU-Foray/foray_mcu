// hal::can 的宿主替身（mock::can::Bus）。参数检查、结果优先级与 DM-MC02 的 port 一致。
#include "hal/can.hpp"
#include "hal/os/clock.hpp"
#include "mock_hal.hpp"

#include <mutex>

namespace
{

constexpr std::uint32_t STANDARD_IDENTIFIER_MAX{0x7FFU};
constexpr std::uint32_t EXTENDED_IDENTIFIER_MAX{0x1FFFFFFFU};

} // namespace

namespace mock::can
{

using hal::can::Frame;
using hal::can::IdentifierType;
using hal::can::ReceiveResult;
using hal::can::SendResult;
using hal::can::Statistics;

bool Bus::is_ready() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return ready_ && !bus_off_;
}

bool Bus::claim_receiver() noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (receiver_claimed_)
    {
        return false;
    }
    receiver_claimed_ = true;
    return true;
}

SendResult Bus::send(const Frame &frame) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    const bool standard = frame.identifier_type == IdentifierType::STANDARD;
    if (frame.length > hal::can::MAX_DATA_LENGTH ||
        frame.identifier > (standard ? STANDARD_IDENTIFIER_MAX : EXTENDED_IDENTIFIER_MAX))
    {
        return SendResult::INVALID_ARGUMENT;
    }
    if (!ready_)
    {
        return SendResult::NOT_READY;
    }
    if (bus_off_)
    {
        return SendResult::BUS_OFF;
    }
    if (send_result_ != SendResult::QUEUED)
    {
        return send_result_;
    }
    if (sent_.size() >= QUEUE_CAPACITY)
    {
        sent_.pop_front(); // 记录只保留最近的帧
    }
    sent_.push_back(frame);
    last_sent_ = frame;
    has_last_sent_ = true;
    return SendResult::QUEUED;
}

ReceiveResult Bus::receive(Frame &frame) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (!received_.empty())
    {
        frame = received_.front();
        received_.pop_front();
        return ReceiveResult::RECEIVED;
    }
    if (!ready_)
    {
        return ReceiveResult::NOT_READY;
    }
    return bus_off_ ? ReceiveResult::BUS_OFF : ReceiveResult::EMPTY;
}

bool Bus::set_receive_notification(hal::Callback callback, void *context) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    notification_ = callback;
    context_ = context;
    return true;
}

Statistics Bus::statistics() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return statistics_;
}

void Bus::set_ready(bool ready) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    ready_ = ready;
}

void Bus::set_bus_off(bool bus_off) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    bus_off_ = bus_off;
}

void Bus::set_send_result(SendResult result) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    send_result_ = result;
}

bool Bus::inject(const Frame &frame) noexcept
{
    // 与 port 一样，入队时写接收时刻（模拟时刻）
    Frame stamped = frame;
    stamped.received_us = hal::os::now_us();
    hal::Callback notification = nullptr;
    void *context = nullptr;
    {
        const std::lock_guard<std::mutex> lock{mutex_};
        if (received_.size() >= QUEUE_CAPACITY)
        {
            ++statistics_.rx_dropped_count;
            return false;
        }
        received_.push_back(stamped);
        notification = notification_;
        context = context_;
    }
    if (notification != nullptr)
    {
        notification(context); // 与 port 一样在帧入队之后通知；在锁外调用，回调可以再调用这条总线
    }
    return true;
}

bool Bus::inject(std::uint32_t identifier, const std::array<std::uint8_t, 8> &data) noexcept
{
    Frame frame{};
    frame.identifier = identifier;
    frame.identifier_type = IdentifierType::STANDARD;
    frame.length = 8U;
    frame.data = data;
    return inject(frame);
}

std::size_t Bus::sent_count() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return sent_.size();
}

bool Bus::pop_sent(Frame &frame) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (sent_.empty())
    {
        return false;
    }
    frame = sent_.front();
    sent_.pop_front();
    return true;
}

bool Bus::last_sent(Frame &frame) const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (!has_last_sent_)
    {
        return false;
    }
    frame = last_sent_;
    return true;
}

void Bus::set_statistics(const Statistics &statistics) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    statistics_ = statistics;
}

} // namespace mock::can

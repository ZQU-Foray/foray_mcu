// hal::can 的宿主替身。参数检查、结果优先级与 DM-MC02 的 port 一致。
#include "hal/can.hpp"
#include "hal/handle_access.hpp"
#include "hal/os/clock.hpp"
#include "mock_hal.hpp"

#include <array>
#include <deque>
#include <mutex>

namespace
{

constexpr std::uint32_t STANDARD_IDENTIFIER_MAX{0x7FFU};
constexpr std::uint32_t EXTENDED_IDENTIFIER_MAX{0x1FFFFFFFU};

struct BusState
{
    bool ready{true};
    bool bus_off{false};
    bool receiver_claimed{false};
    hal::can::SendResult send_result{hal::can::SendResult::QUEUED};
    std::deque<hal::can::Frame> received{};
    std::deque<hal::can::Frame> sent{};
    bool has_last_sent{false};
    hal::can::Frame last_sent{};
    hal::can::Statistics statistics{};
    hal::Callback notification{nullptr};
    void *context{nullptr};
};

std::mutex g_mutex;
std::array<BusState, mock::can::BUS_COUNT> g_buses{};

} // namespace

namespace hal::can
{

bool is_ready(Bus bus) noexcept
{
    const std::uint8_t index = HandleAccess::index(bus);
    const std::lock_guard<std::mutex> lock{g_mutex};
    return index < g_buses.size() && g_buses[index].ready && !g_buses[index].bus_off;
}

bool claim_receiver(Bus bus) noexcept
{
    const std::uint8_t index = HandleAccess::index(bus);
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (index >= g_buses.size() || g_buses[index].receiver_claimed)
    {
        return false;
    }
    g_buses[index].receiver_claimed = true;
    return true;
}

SendResult send(Bus bus, const Frame &frame) noexcept
{
    const std::uint8_t index = HandleAccess::index(bus);
    const std::lock_guard<std::mutex> lock{g_mutex};
    const bool standard = frame.identifier_type == IdentifierType::STANDARD;
    if (index >= g_buses.size() || frame.length > MAX_DATA_LENGTH ||
        frame.identifier > (standard ? STANDARD_IDENTIFIER_MAX : EXTENDED_IDENTIFIER_MAX))
    {
        return SendResult::INVALID_ARGUMENT;
    }
    BusState &state = g_buses[index];
    if (!state.ready)
    {
        return SendResult::NOT_READY;
    }
    if (state.bus_off)
    {
        return SendResult::BUS_OFF;
    }
    if (state.send_result != SendResult::QUEUED)
    {
        return state.send_result;
    }
    if (state.sent.size() >= mock::can::QUEUE_CAPACITY)
    {
        state.sent.pop_front(); // 记录只保留最近的帧
    }
    state.sent.push_back(frame);
    state.last_sent = frame;
    state.has_last_sent = true;
    return SendResult::QUEUED;
}

ReceiveResult receive(Bus bus, Frame &frame) noexcept
{
    const std::uint8_t index = HandleAccess::index(bus);
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (index >= g_buses.size())
    {
        return ReceiveResult::INVALID_ARGUMENT;
    }
    BusState &state = g_buses[index];
    if (!state.received.empty())
    {
        frame = state.received.front();
        state.received.pop_front();
        return ReceiveResult::RECEIVED;
    }
    if (!state.ready)
    {
        return ReceiveResult::NOT_READY;
    }
    return state.bus_off ? ReceiveResult::BUS_OFF : ReceiveResult::EMPTY;
}

bool set_receive_notification(Bus bus, Callback callback, void *context) noexcept
{
    const std::uint8_t index = HandleAccess::index(bus);
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (index >= g_buses.size())
    {
        return false;
    }
    g_buses[index].notification = callback;
    g_buses[index].context = context;
    return true;
}

Statistics statistics(Bus bus) noexcept
{
    const std::uint8_t index = HandleAccess::index(bus);
    const std::lock_guard<std::mutex> lock{g_mutex};
    return index < g_buses.size() ? g_buses[index].statistics : Statistics{};
}

} // namespace hal::can

namespace mock::can
{

void reset() noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    for (BusState &bus : g_buses)
    {
        bus = BusState{};
    }
}

void set_ready(std::uint8_t bus, bool ready) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (bus < g_buses.size())
    {
        g_buses[bus].ready = ready;
    }
}

void set_bus_off(std::uint8_t bus, bool bus_off) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (bus < g_buses.size())
    {
        g_buses[bus].bus_off = bus_off;
    }
}

void set_send_result(std::uint8_t bus, hal::can::SendResult result) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (bus < g_buses.size())
    {
        g_buses[bus].send_result = result;
    }
}

bool inject(std::uint8_t bus, const hal::can::Frame &frame) noexcept
{
    // 与 port 一样，入队时写接收时刻（模拟时刻）
    hal::can::Frame stamped = frame;
    stamped.received_us = hal::os::now_us();
    hal::Callback notification = nullptr;
    void *context = nullptr;
    {
        const std::lock_guard<std::mutex> lock{g_mutex};
        if (bus >= g_buses.size())
        {
            return false;
        }
        BusState &target = g_buses[bus];
        if (target.received.size() >= QUEUE_CAPACITY)
        {
            ++target.statistics.rx_dropped_count;
            return false;
        }
        target.received.push_back(stamped);
        notification = target.notification;
        context = target.context;
    }
    if (notification != nullptr)
    {
        notification(context); // 与 port 一样在帧入队之后通知；在锁外调用，回调可以再调用 hal::can
    }
    return true;
}

bool inject(std::uint8_t bus, std::uint32_t identifier, const std::array<std::uint8_t, 8> &data) noexcept
{
    hal::can::Frame frame{};
    frame.identifier = identifier;
    frame.identifier_type = hal::can::IdentifierType::STANDARD;
    frame.length = 8U;
    frame.data = data;
    return inject(bus, frame);
}

std::size_t sent_count(std::uint8_t bus) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    return bus < g_buses.size() ? g_buses[bus].sent.size() : 0U;
}

bool pop_sent(std::uint8_t bus, hal::can::Frame &frame) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (bus >= g_buses.size() || g_buses[bus].sent.empty())
    {
        return false;
    }
    frame = g_buses[bus].sent.front();
    g_buses[bus].sent.pop_front();
    return true;
}

bool last_sent(std::uint8_t bus, hal::can::Frame &frame) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (bus >= g_buses.size() || !g_buses[bus].has_last_sent)
    {
        return false;
    }
    frame = g_buses[bus].last_sent;
    return true;
}

void set_statistics(std::uint8_t bus, const hal::can::Statistics &statistics) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (bus < g_buses.size())
    {
        g_buses[bus].statistics = statistics;
    }
}

} // namespace mock::can

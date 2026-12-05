#include "power_meter/power_meter.hpp"

namespace power_meter
{

bool PowerMeter::init(const Config &config) noexcept
{
    if (config.port == nullptr)
    {
        return false;
    }
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        const std::uint8_t channel = config.parameters.channel_of_wheel[index];
        if (channel == UNUSED_CHANNEL)
        {
            continue;
        }
        if (channel >= protocol::PowerMeterFrameParser::MAX_CHANNELS)
        {
            return false;
        }
        for (std::size_t other = 0U; other < index; ++other)
        {
            if (config.parameters.channel_of_wheel[other] == channel)
            {
                return false; // 两路映到同一个通道
            }
        }
    }
    publisher_ = topics::power::measurement.claim_publisher();
    if (!publisher_)
    {
        return false;
    }
    port_ = config.port;
    parameters_ = config.parameters;
    parser_.reset();
    report_ = Report{};
    return true;
}

void PowerMeter::step(const hal::os::Microseconds now) noexcept
{
    if (port_ == nullptr)
    {
        return; // 还没有 init()
    }
    std::array<std::uint8_t, 64> buffer{};
    for (std::size_t length = port_->read(buffer.data(), buffer.size()); length > 0U;
         length = port_->read(buffer.data(), buffer.size()))
    {
        parser_.push(buffer.data(), length);
        protocol::PowerMeterFrameParser::Frame frame{};
        while (parser_.pop(frame))
        {
            handle_frame(frame, now);
        }
    }

    const protocol::PowerMeterFrameParser::Statistics &statistics = parser_.statistics();
    report_.received_bytes = statistics.received_bytes;
    report_.rejected = statistics.rejected_crc + statistics.rejected_length;
    report_.discarded_bytes = statistics.discarded_bytes;
    report_.overflow_bytes = statistics.overflow_bytes;
}

void PowerMeter::handle_frame(const protocol::PowerMeterFrameParser::Frame &frame,
                              const hal::os::Microseconds now) noexcept
{
    topics::power::Measurement message{};
    message.flags = frame.flags;
    message.timestamp_us = now;
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        const std::uint8_t channel_index = parameters_.channel_of_wheel[index];
        if (channel_index == UNUSED_CHANNEL || channel_index >= frame.count)
        {
            continue;
        }
        const protocol::PowerMeterFrameParser::Channel &channel = frame.channels[channel_index];
        if (!channel.valid)
        {
            continue;
        }
        message.wheels[index].power_w = channel.power_w;
        message.wheels[index].voltage_v = channel.voltage_v;
        message.wheels[index].current_a = channel.current_a;
        message.valid_mask = static_cast<std::uint8_t>(message.valid_mask | (1U << index));
        message.total_power_w += channel.power_w;
    }
    publisher_.publish(message);
    report_.last_flags = frame.flags;
    report_.last_count = frame.count;
    report_.last_valid_mask = message.valid_mask;
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        report_.last_power_w[index] = message.wheels[index].power_w;
        report_.last_voltage_v[index] = message.wheels[index].voltage_v;
        report_.last_current_a[index] = message.wheels[index].current_a;
    }
    report_.has_frame = true;
    ++report_.frames;
}

} // namespace power_meter

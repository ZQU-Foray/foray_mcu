#include "remote/remote.hpp"

#include "utils/math/basic_math.hpp"

#include <array>
#include <cmath>
#include <cstddef>

namespace remote
{

namespace
{

/** 摇杆原始值 → [−1, 1]：扣中位、按两端量程、按方向、按死区。 */
float normalize(const Remote::Stick &stick, std::uint16_t raw) noexcept
{
    if (stick.channel == NO_CHANNEL || !(stick.maximum_raw > stick.minimum_raw) ||
        !(stick.center_raw >= stick.minimum_raw) || !(stick.center_raw <= stick.maximum_raw))
    {
        return 0.0F;
    }
    const float center = static_cast<float>(stick.center_raw);
    const float value = static_cast<float>(raw);
    float normalized = 0.0F;
    if (value >= center)
    {
        const float span = static_cast<float>(stick.maximum_raw) - center;
        normalized = span > 0.0F ? (value - center) / span : 0.0F;
    }
    else
    {
        const float span = center - static_cast<float>(stick.minimum_raw);
        normalized = span > 0.0F ? (value - center) / span : 0.0F; // 负数
    }
    normalized = math::limit(normalized, -1.0F, 1.0F);
    if (stick.inverted)
    {
        normalized = -normalized;
    }
    const float deadband = math::limit(stick.deadband, 0.0F, 0.99F);
    if (std::fabs(normalized) <= deadband)
    {
        return 0.0F;
    }
    // 死区之外重新拉伸到 [−1, 1]，满量程仍然是 ±1
    const float magnitude = (std::fabs(normalized) - deadband) / (1.0F - deadband);
    return normalized > 0.0F ? magnitude : -magnitude;
}

/** 拨杆原始值 → 档位：低于下门限、高于上门限，之间是 MIDDLE。 */
topics::SwitchPosition switch_position(const Remote::Switch &sw, std::uint16_t raw) noexcept
{
    if (sw.channel == NO_CHANNEL)
    {
        return topics::SwitchPosition::NONE;
    }
    if (raw < sw.lower_raw)
    {
        return sw.low_position;
    }
    if (raw > sw.upper_raw)
    {
        return sw.high_position;
    }
    return topics::SwitchPosition::MIDDLE;
}

bool parameters_valid(const Remote::Parameters &parameters) noexcept
{
    for (const Remote::Stick &stick : parameters.sticks)
    {
        if (stick.channel != NO_CHANNEL &&
            (stick.channel >= protocol::SbusParser::CHANNEL_COUNT || stick.maximum_raw < stick.minimum_raw ||
             stick.center_raw < stick.minimum_raw || stick.center_raw > stick.maximum_raw ||
             !std::isfinite(stick.deadband) || stick.deadband < 0.0F || stick.deadband >= 1.0F))
        {
            return false;
        }
    }
    for (const Remote::Switch &sw : parameters.switches)
    {
        if (sw.channel != NO_CHANNEL &&
            (sw.channel >= protocol::SbusParser::CHANNEL_COUNT || sw.lower_raw > sw.upper_raw ||
             sw.low_position == topics::SwitchPosition::NONE || sw.high_position == topics::SwitchPosition::NONE))
        {
            return false;
        }
    }
    if (parameters.lost_burst_frames > Remote::MAXIMUM_LOST_BURST_FRAMES ||
        (parameters.lost_burst_frames != 0U && parameters.lost_burst_window_us == 0U))
    {
        return false;
    }
    return parameters.frame_timeout_us != 0U && parameters.minimum_valid_raw <= parameters.maximum_valid_raw;
}

/** 用到的通道都在合理范围里。 */
bool channels_in_range(const Remote::Parameters &parameters, const protocol::SbusParser::Frame &frame) noexcept
{
    const auto in_range = [&](std::uint8_t channel) noexcept
    {
        if (channel == NO_CHANNEL)
        {
            return true;
        }
        const std::uint16_t raw = frame.channels[channel];
        return raw >= parameters.minimum_valid_raw && raw <= parameters.maximum_valid_raw;
    };
    for (const Remote::Stick &stick : parameters.sticks)
    {
        if (!in_range(stick.channel))
        {
            return false;
        }
    }
    for (const Remote::Switch &sw : parameters.switches)
    {
        if (!in_range(sw.channel))
        {
            return false;
        }
    }
    return true;
}

} // namespace

bool Remote::init(const Parameters &parameters) noexcept
{
    if (!parameters_valid(parameters))
    {
        return false;
    }
    parameters_ = parameters;
    parser_.reset();
    report_ = Report{};
    frame_fresh_.reset();
    normal_fresh_.reset();
    lost_burst_.reset();
    lost_next_ = 0U;
    lost_recorded_ = 0U;
    failsafe_ = false;
    input_publisher_ = topics::remote::input.claim_publisher();
    return static_cast<bool>(input_publisher_);
}

void Remote::note_lost_frame(hal::os::Microseconds now) noexcept
{
    lost_stamps_[lost_next_] = now;
    lost_next_ = (lost_next_ + 1U) % MAXIMUM_LOST_BURST_FRAMES;
    lost_recorded_ = lost_recorded_ < MAXIMUM_LOST_BURST_FRAMES ? lost_recorded_ + 1U : lost_recorded_;
    const std::size_t needed = parameters_.lost_burst_frames;
    if (lost_recorded_ < needed)
    {
        return;
    }
    const std::size_t oldest = (lost_next_ + MAXIMUM_LOST_BURST_FRAMES - needed) % MAXIMUM_LOST_BURST_FRAMES;
    if (now - lost_stamps_[oldest] < parameters_.lost_burst_window_us)
    {
        if (!lost_burst_.fresh(parameters_.lost_burst_window_us, now))
        {
            ++report_.lost_bursts;
        }
        lost_burst_.mark(now);
    }
}

void Remote::step(hal::os::Microseconds now) noexcept
{
    std::array<std::uint8_t, 64> buffer{};
    protocol::SbusParser::Frame frame{};
    bool received = false;
    std::size_t length = port_.read(buffer.data(), buffer.size());
    if (length == 0U)
    {
        parser_.mark_gap(); // 一轮没有字节：线路空过，下一个字节是帧头
    }
    for (; length > 0U; length = port_.read(buffer.data(), buffer.size()))
    {
        report_.bytes += static_cast<std::uint32_t>(length);
        const std::size_t frames = parser_.input(buffer.data(), length, frame);
        if (frames > 0U)
        {
            report_.frames += static_cast<std::uint32_t>(frames);
            received = true;
            if (frame.failsafe)
            {
                ++report_.failsafe;
            }
            else if (frame.frame_lost)
            {
                ++report_.frame_lost;
            }
        }
    }
    report_.rejected = parser_.get_statistics().rejected_frame_count;
    report_.port_ready = port_.is_ready();

    // 最新一帧丢帧也过了窗口：环里的都不算了（每轮都清，环里留下的时刻差不会大到回绕）
    if (lost_recorded_ > 0U)
    {
        const std::size_t newest = (lost_next_ + MAXIMUM_LOST_BURST_FRAMES - 1U) % MAXIMUM_LOST_BURST_FRAMES;
        if (now - lost_stamps_[newest] >= parameters_.lost_burst_window_us)
        {
            lost_recorded_ = 0U;
        }
    }
    if (received)
    {
        frame_fresh_.mark(now);
        failsafe_ = frame.failsafe;
        if (frame.frame_lost && !frame.failsafe && parameters_.lost_burst_frames != 0U)
        {
            note_lost_frame(now);
        }
        const bool in_range = channels_in_range(parameters_, frame);
        if (!frame.failsafe && !frame.frame_lost && !in_range)
        {
            ++report_.out_of_range;
        }
        if (!frame.failsafe && !frame.frame_lost && in_range)
        {
            // 只有正常帧才更新摇杆与拨杆：失控保护帧里的值是预设的，丢帧标志的帧里是接收机重复的旧值
            normal_fresh_.mark(now);
            for (std::size_t index = 0U; index < topics::STICK_COUNT; ++index)
            {
                const std::uint8_t channel = parameters_.sticks[index].channel;
                report_.sticks[index] =
                    channel == NO_CHANNEL ? 0.0F : normalize(parameters_.sticks[index], frame.channels[channel]);
            }
            for (std::size_t index = 0U; index < topics::SWITCH_COUNT; ++index)
            {
                const std::uint8_t channel = parameters_.switches[index].channel;
                report_.switches[index] = channel == NO_CHANNEL
                                              ? topics::SwitchPosition::NONE
                                              : switch_position(parameters_.switches[index], frame.channels[channel]);
            }
        }
    }

    // 两个都每轮锁存：断更多久都不会因为时刻回绕又算新鲜
    report_.fresh = frame_fresh_.update(parameters_.frame_timeout_us, now);
    // 遥控器关机后，接收机先连发约 1 s 丢帧标志、重复最后的值，才置失控保护：按正常帧判超时，不等失控保护
    const bool normal_fresh = normal_fresh_.update(parameters_.frame_timeout_us, now);
    const bool lost_burst = lost_burst_.update(parameters_.lost_burst_window_us, now);
    report_.connected = report_.fresh && !failsafe_ && normal_fresh && !lost_burst;

    topics::OperatorInput input{};
    input.sticks = report_.sticks;
    input.switches = report_.switches;
    input.has_remote = true;
    input.has_keyboard_mouse = false;
    input.connected = report_.connected;
    input.timestamp_us = normal_fresh_.stamp();
    input_publisher_.publish(input);
}

} // namespace remote

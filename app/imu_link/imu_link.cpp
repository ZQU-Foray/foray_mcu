#include "imu_link/imu_link.hpp"

#include <algorithm>

namespace imu_link
{
namespace
{
using Parser = protocol::BoardLinkFrameParser;
using protocol::ImuLinkCheck;
using protocol::ImuLinkState;

// 只在初始化时算一次。每行一个带符号的 1，转置后是头系 → 模块系。
math::Quaternion inverse_mounting(const estimate::AxisMapping &mapping) noexcept
{
    float r[3][3]{};
    for (std::size_t i = 0; i < 3; ++i)
    {
        r[mapping.source[i]][i] = static_cast<float>(mapping.sign[i]);
    }
    const float trace = r[0][0] + r[1][1] + r[2][2];
    math::Quaternion q{1.0F + trace, r[2][1] - r[1][2], r[0][2] - r[2][0], r[1][0] - r[0][1]};
    if (trace == -1.0F)
    {
        // 正好转 180° 时 w 为零，R + I 的任一非零列都沿旋转轴。
        const std::size_t col = r[0][0] != -1.0F ? 0U : (r[1][1] != -1.0F ? 1U : 2U);
        r[col][col] += 1.0F;
        q = {0.0F, r[0][col], r[1][col], r[2][col]};
    }
    (void)math::normalize(q);
    return q;
}

} // namespace

bool ImuLink::init(const Config &config) noexcept
{
    const auto &params = config.parameters;
    if (config.port == nullptr || !estimate::is_valid_axis_mapping(params.mounting) || params.link_timeout_us == 0U ||
        params.baud_rate == 0U || publisher_)
    {
        return false;
    }
    publisher_ = topics::imu::head_attitude.claim_publisher();
    if (!publisher_)
    {
        return false;
    }
    config_ = config;
    head_to_module_ = inverse_mounting(params.mounting);
    constexpr auto FRAME_SIZE = Parser::HEADER_SIZE + protocol::IMU_LINK_ATTITUDE_SIZE + Parser::CRC_SIZE;
    transmission_us_ = FRAME_SIZE * 10U * hal::os::MICROSECONDS_PER_SECOND / params.baud_rate;
    return true;
}

void ImuLink::step(hal::os::Microseconds now) noexcept
{
    std::array<std::uint8_t, 64> buffer{};
    protocol::ImuLinkAttitude latest{};
    bool updated = false;
    for (unsigned i = 0; i < 8U; ++i)
    {
        const std::size_t length = config_.port->read(buffer.data(), buffer.size());
        if (length == 0U)
        {
            break;
        }
        // 帧层只容纳两帧，上一轮可能还剩一帧缺最后一个字节。
        for (std::size_t offset = 0; offset < length; offset += Parser::MAX_FRAME_SIZE)
        {
            parser_.push(buffer.data() + offset, std::min(length - offset, Parser::MAX_FRAME_SIZE));
            Parser::Frame frame{};
            while (parser_.pop(frame))
            {
                if (receive(frame, now, latest))
                {
                    updated = true;
                }
            }
        }
    }
    report_.port_ready = config_.port->is_ready();
    report_.frame_statistics = parser_.statistics();
    if (updated)
    {
        publish(latest, now);
    }
    else if (report_.connected &&
             hal::os::has_elapsed(report_.last_attitude_us, config_.parameters.link_timeout_us, now))
    {
        report_.connected = false;
        // 模块可能重启过，序号从头开始：下一帧合格姿态作为新的起点。
        has_sample_ = false;
        publisher_.publish(topics::imu::Attitude{});
    }
}

bool ImuLink::receive(const Parser::Frame &frame, hal::os::Microseconds now, protocol::ImuLinkAttitude &latest) noexcept
{
    if (frame.type == protocol::IMU_LINK_TYPE_STATUS)
    {
        const auto check = protocol::decode_imu_link_status(frame, report_.last_status);
        ++report_.checks[static_cast<std::size_t>(check)];
        if (check == ImuLinkCheck::OK)
        {
            ++report_.status_frames;
        }
        return false;
    }
    protocol::ImuLinkAttitude value{};
    const auto check = protocol::decode_imu_link_attitude(frame, value);
    ++report_.checks[static_cast<std::size_t>(check)];
    if (check != ImuLinkCheck::OK)
    {
        return false;
    }
    if (has_sample_)
    {
        const auto delta = static_cast<std::int32_t>(value.sample_index - report_.last_sample_index);
        if (delta <= 0)
        {
            ++report_.duplicates;
            return false;
        }
        report_.lost += static_cast<std::uint32_t>(delta - 1);
    }
    has_sample_ = true;
    report_.connected = true;
    report_.last_sample_index = value.sample_index;
    report_.last_attitude_us = now;
    report_.last_state = value.state;
    report_.last_flags = value.flags;
    ++report_.attitude_frames;
    latest = value;
    return true;
}

void ImuLink::publish(const protocol::ImuLinkAttitude &value, hal::os::Microseconds now) noexcept
{
    const auto &q = value.quaternion;
    auto rotation = math::multiply({q[0], q[1], q[2], q[3]}, head_to_module_);
    (void)math::normalize(rotation);
    const auto &rate = value.gyro_rad_per_sec;
    const float module[3]{rate[0], rate[1], rate[2]};
    float head[3]{};
    estimate::map_sensor_vector_to_body(config_.parameters.mounting, module, head);

    topics::imu::Attitude message{};
    message.quaternion = {rotation.w, rotation.x, rotation.y, rotation.z};
    message.gyro_rad_per_sec = {head[0], head[1], head[2]};
    // 用本轮的 now 近似最后一个字节到达的时刻。
    message.timestamp_us = now - transmission_us_ - value.age_us;
    message.valid = value.state == ImuLinkState::SETTLING || value.state == ImuLinkState::READY;
    if (value.state == ImuLinkState::READY)
    {
        const auto &flags = value.flags;
        // 消息检查已排除在用的 IMU 同时报故障。
        const bool ready = flags.bmi088_used && flags.icm_used && !flags.temperature_unsettled;
        message.state = ready ? topics::imu::State::READY : topics::imu::State::DEGRADED;
    }
    else
    {
        message.state = topics::imu::State::SETTLING;
    }
    publisher_.publish(message);
}
} // namespace imu_link

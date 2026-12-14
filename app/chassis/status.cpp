#include "chassis/status.hpp"

namespace chassis
{

bool Status::init(const Config &config) noexcept
{
    initialized_ = false;
    for (const device::Joint *joint : config.wheels)
    {
        if (joint == nullptr)
        {
            return false;
        }
    }
    if (config.steer_count > MAX_STEERS)
    {
        return false;
    }
    for (std::size_t index = 0U; index < MAX_STEERS; ++index)
    {
        // 个数以内的都要给；个数以外还给了，多半是个数写错了
        if ((config.steers[index] != nullptr) != (index < config.steer_count))
        {
            return false;
        }
    }
    if (config.chassis == nullptr)
    {
        return false;
    }
    config_ = config;
    referee_connected_ = false;
    has_measurement_ = false;
    measurement_received_us_ = 0U;
    attitude_message_ = topics::imu::Attitude{};
    has_attitude_ = false;
    attitude_received_us_ = 0U;
    report_ = Report{};
    publisher_ = topics::chassis::state.claim_publisher();
    if (!publisher_)
    {
        return false;
    }
    initialized_ = true;
    return true;
}

void Status::step(hal::os::Microseconds now) noexcept
{
    if (!initialized_)
    {
        return;
    }
    topics::referee::Link link{};
    if (link_.update(link))
    {
        referee_connected_ = link.connected;
    }
    topics::power::Measurement measurement{};
    if (measurement_.update(measurement))
    {
        has_measurement_ = true;
        measurement_received_us_ = now;
    }
    topics::imu::Attitude attitude{};
    if (attitude_.update(attitude))
    {
        attitude_message_ = attitude;
        has_attitude_ = true;
        attitude_received_us_ = now;
    }
    // IMU 可用：有效、不是上电标定窗口、新鲜；不可用时 wz 退回里程计
    const bool imu_usable = has_attitude_ && attitude_message_.valid &&
                            attitude_message_.state != topics::imu::State::SETTLING &&
                            !hal::os::has_elapsed(attitude_received_us_, IMU_TIMEOUT_US, now);

    bool inhibited = false;
    std::uint8_t fault = 0U;
    for (std::size_t index = 0U; index < MAX_WHEELS; ++index)
    {
        const device::Joint &joint = *config_.wheels[index];
        inhibited = inhibited || joint.inhibited();
        if (!joint.state().online || joint.state().fault)
        {
            fault = static_cast<std::uint8_t>(fault | (1U << (topics::chassis::WHEEL_FAULT_SHIFT + index)));
        }
    }
    for (std::size_t index = 0U; index < config_.steer_count; ++index)
    {
        const device::Joint &joint = *config_.steers[index];
        inhibited = inhibited || joint.inhibited();
        if (!joint.state().online || joint.state().fault)
        {
            fault = static_cast<std::uint8_t>(fault | (1U << (topics::chassis::STEER_FAULT_SHIFT + index)));
        }
    }

    // 手动模式协议里没有：发 DISABLED；其余原样转
    topics::chassis::Phase phase = topics::chassis::Phase::DISABLED;
    if (config_.chassis->phase == Phase::ALIGN)
    {
        phase = topics::chassis::Phase::ALIGN;
    }
    else if (config_.chassis->phase == Phase::RUN)
    {
        phase = topics::chassis::Phase::RUN;
    }

    topics::chassis::State message{};
    message.phase = phase;
    message.gate_locked = inhibited;
    message.referee_online = referee_connected_;
    message.power_meter_online =
        has_measurement_ && !hal::os::has_elapsed(measurement_received_us_, POWER_METER_TIMEOUT_US, now);
    message.power_limited = false;
    message.joint_fault = fault;
    message.vx = config_.chassis->odometry.vx;
    message.vy = config_.chassis->odometry.vy;
    message.wz = imu_usable ? attitude_message_.gyro_rad_per_sec[2] : config_.chassis->odometry.wz;
    message.timestamp_us = now;
    publisher_.publish(message);
    report_.last = message;
    report_.wz_from_imu = imu_usable;
    ++report_.published;
}

} // namespace chassis

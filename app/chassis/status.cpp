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
    for (const device::Joint *joint : config.steers)
    {
        if (joint == nullptr)
        {
            return false;
        }
    }
    config_ = config;
    referee_connected_ = false;
    has_measurement_ = false;
    measurement_received_us_ = 0U;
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

    bool inhibited = false;
    std::uint8_t fault = 0U;
    for (std::size_t index = 0U; index < Chassis::WHEEL_COUNT; ++index)
    {
        const device::Joint &joint = *config_.wheels[index];
        inhibited = inhibited || joint.inhibited();
        if (!joint.state().online || joint.state().fault)
        {
            fault = static_cast<std::uint8_t>(fault | (1U << (topics::chassis::WHEEL_FAULT_SHIFT + index)));
        }
    }
    for (std::size_t index = 0U; index < Chassis::STEER_COUNT; ++index)
    {
        const device::Joint &joint = *config_.steers[index];
        inhibited = inhibited || joint.inhibited();
        if (!joint.state().online || joint.state().fault)
        {
            fault = static_cast<std::uint8_t>(fault | (1U << (topics::chassis::STEER_FAULT_SHIFT + index)));
        }
    }

    topics::chassis::State message{};
    message.phase = topics::chassis::Phase::DISABLED;
    message.gate_locked = inhibited;
    message.referee_online = referee_connected_;
    message.power_meter_online =
        has_measurement_ && !hal::os::has_elapsed(measurement_received_us_, POWER_METER_TIMEOUT_US, now);
    message.power_limited = false;
    message.joint_fault = fault;
    message.vx = 0.0F;
    message.vy = 0.0F;
    message.wz = 0.0F;
    message.timestamp_us = now;
    publisher_.publish(message);
    report_.last = message;
    ++report_.published;
}

} // namespace chassis

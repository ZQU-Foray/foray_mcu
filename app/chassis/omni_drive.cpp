#include "chassis/omni_drive.hpp"

#include <cmath>

namespace chassis
{

namespace
{

kinematics::Omni::Config omni_config(const OmniDrive::Parameters &parameters) noexcept
{
    kinematics::Omni::Config config{};
    config.wheels = parameters.wheels;
    config.maximum_wheel_speed_mps = parameters.maximum_wheel_speed_mps;
    return config;
}

} // namespace

bool OmniDrive::parameters_valid(const Parameters &parameters) noexcept
{
    kinematics::Omni omni;
    return omni.init(omni_config(parameters)) && std::isfinite(parameters.wheel_radius_m) &&
           parameters.wheel_radius_m > 0.0F && CommandShaper::parameters_valid(CommandShaper::from(parameters));
}

bool OmniDrive::init(const Parameters &parameters) noexcept
{
    initialized_ = retune(parameters);
    reset();
    return initialized_;
}

bool OmniDrive::retune(const Parameters &parameters) noexcept
{
    if (!parameters_valid(parameters) || !omni_.init(omni_config(parameters)))
    {
        return false;
    }
    parameters_ = parameters;
    shaper_.configure(CommandShaper::from(parameters));
    return true;
}

void OmniDrive::reset() noexcept
{
    shaper_.reset();
}

bool OmniDrive::update(const Input &input,
                       const std::array<float, STEER_COUNT> &,
                       const bool aligning,
                       const float dt,
                       Output &output) noexcept
{
    if (!initialized_)
    {
        return false;
    }
    CommandShaper::Result shaped{};
    std::array<float, WHEEL_COUNT> wheel_speed_mps{};
    if (!shaper_.shape(input, aligning, dt, shaped) || !omni_.inverse(shaped.command, wheel_speed_mps))
    {
        return false;
    }

    // 成功才提交斜坡、填输出
    shaper_.commit(shaped);

    Output result{};
    result.yaw_joint_rad = shaped.yaw_joint_rad;
    result.target = shaped.target;
    result.command = shaped.command;
    if (!aligning)
    {
        for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
        {
            result.wheel_rad_per_second[index] = wheel_speed_mps[index] / parameters_.wheel_radius_m;
        }
    }
    output = result;
    return true;
}

bool OmniDrive::odometry(const std::array<float, WHEEL_COUNT> &wheel_rad_per_second,
                         const std::array<float, STEER_COUNT> &,
                         kinematics::ChassisVelocity &velocity) const noexcept
{
    if (!initialized_)
    {
        return false;
    }
    std::array<float, WHEEL_COUNT> wheel_speed_mps{};
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        wheel_speed_mps[index] = wheel_rad_per_second[index] * parameters_.wheel_radius_m;
    }
    return omni_.forward(wheel_speed_mps, velocity);
}

} // namespace chassis

#include "chassis/swerve_drive.hpp"

#include <cmath>

namespace chassis
{

namespace
{

constexpr float HALF_PI{1.57079632679F};

} // namespace

bool SwerveDrive::parameters_valid(const Parameters &parameters) noexcept
{
    kinematics::Swerve swerve;
    if (!swerve.init(swerve_config(parameters)))
    {
        return false;
    }
    return std::isfinite(parameters.wheel_radius_m) && parameters.wheel_radius_m > 0.0F &&
           CommandShaper::parameters_valid(CommandShaper::from(parameters));
}

bool SwerveDrive::vehicle_valid(const VehicleParameters &parameters) noexcept
{
    return std::isfinite(parameters.align_tolerance_rad) && parameters.align_tolerance_rad > 0.0F &&
           parameters.align_tolerance_rad <= HALF_PI && std::isfinite(parameters.steer_rate_feedforward) &&
           parameters.steer_rate_feedforward >= 0.0F && parameters.steer_rate_feedforward <= 2.0F &&
           parameters.align_timeout_us <= 5000000U;
}

kinematics::Swerve::Config SwerveDrive::swerve_config(const Parameters &parameters) noexcept
{
    kinematics::Swerve::Config config{};
    config.modules = parameters.modules;
    config.maximum_wheel_speed_mps = parameters.maximum_wheel_speed_mps;
    config.standstill_speed_mps = parameters.standstill_speed_mps;
    return config;
}

bool SwerveDrive::init(const Parameters &parameters) noexcept
{
    initialized_ = false;
    if (!parameters_valid(parameters) || !swerve_.init(swerve_config(parameters)))
    {
        return false;
    }
    parameters_ = parameters;
    shaper_.configure(CommandShaper::from(parameters));
    reset();
    initialized_ = true;
    return true;
}

bool SwerveDrive::retune(const Parameters &parameters) noexcept
{
    if (!parameters_valid(parameters) || !swerve_.init(swerve_config(parameters)))
    {
        return false;
    }
    // 同一套几何与限值重新装进逆解；斜坡保留，免得调参把正在加的车速打断
    parameters_ = parameters;
    shaper_.configure(CommandShaper::from(parameters));
    return true;
}

void SwerveDrive::reset() noexcept
{
    shaper_.reset();
}

bool SwerveDrive::update(const Input &input,
                         const std::array<float, MODULE_COUNT> &reference_steer_rad,
                         const bool aligning,
                         const float dt,
                         Output &output) noexcept
{
    if (!initialized_)
    {
        return false;
    }
    for (const float steer : reference_steer_rad)
    {
        if (!std::isfinite(steer))
        {
            return false;
        }
    }
    CommandShaper::Result shaped{};
    if (!shaper_.shape(input, aligning, dt, shaped))
    {
        return false;
    }

    std::array<kinematics::ModuleState, MODULE_COUNT> modules{};
    if (!swerve_.inverse(shaped.command, reference_steer_rad, modules))
    {
        return false;
    }

    // 成功才提交斜坡、填输出
    shaper_.commit(shaped);

    Output result{};
    result.yaw_joint_rad = shaped.yaw_joint_rad;
    result.target = shaped.target;
    result.command = shaped.command;
    for (std::size_t index = 0U; index < MODULE_COUNT; ++index)
    {
        result.modules[index] = modules[index];
        if (aligning)
        {
            // 对位时轮不出力：舵角照用逆解结果，轮速给 0
            result.modules[index].wheel_speed_mps = 0.0F;
            result.wheel_rad_per_second[index] = 0.0F;
        }
        else
        {
            result.wheel_rad_per_second[index] = modules[index].wheel_speed_mps / parameters_.wheel_radius_m;
        }
    }
    output = result;
    return true;
}

bool SwerveDrive::odometry(const std::array<float, MODULE_COUNT> &wheel_rad_per_second,
                           const std::array<float, MODULE_COUNT> &steer_rad,
                           kinematics::ChassisVelocity &velocity) const noexcept
{
    if (!initialized_)
    {
        return false;
    }
    std::array<kinematics::ModuleState, MODULE_COUNT> modules{};
    for (std::size_t index = 0U; index < MODULE_COUNT; ++index)
    {
        modules[index].wheel_speed_mps = wheel_rad_per_second[index] * parameters_.wheel_radius_m;
        modules[index].steer_rad = steer_rad[index];
    }
    return swerve_.forward(modules, velocity);
}

} // namespace chassis

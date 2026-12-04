#include "chassis/drive.hpp"

#include "utils/math/basic_math.hpp"

#include <cmath>

namespace chassis
{

namespace
{

bool positive(float value) noexcept
{
    return std::isfinite(value) && value > 0.0F;
}

bool non_negative(float value) noexcept
{
    return std::isfinite(value) && value >= 0.0F;
}

} // namespace

bool Drive::parameters_valid(const Parameters &parameters) noexcept
{
    kinematics::Swerve swerve;
    if (!swerve.init(swerve_config(parameters)))
    {
        return false;
    }
    if (!positive(parameters.wheel_radius_m) || !positive(parameters.maximum_speed_mps) ||
        !positive(parameters.maximum_rate_rad_per_second) || !positive(parameters.acceleration_mps2) ||
        !positive(parameters.angular_acceleration_rad_per_second2))
    {
        return false;
    }
    return non_negative(parameters.follow_kp) && non_negative(parameters.follow_kd);
}

kinematics::Swerve::Config Drive::swerve_config(const Parameters &parameters) noexcept
{
    kinematics::Swerve::Config config{};
    config.modules = parameters.modules;
    config.maximum_wheel_speed_mps = parameters.maximum_wheel_speed_mps;
    config.standstill_speed_mps = parameters.standstill_speed_mps;
    return config;
}

bool Drive::init(const Parameters &parameters) noexcept
{
    initialized_ = false;
    if (!parameters_valid(parameters) || !swerve_.init(swerve_config(parameters)))
    {
        return false;
    }
    parameters_ = parameters;
    reset();
    initialized_ = true;
    return true;
}

bool Drive::retune(const Parameters &parameters) noexcept
{
    if (!parameters_valid(parameters) || !swerve_.init(swerve_config(parameters)))
    {
        return false;
    }
    // 同一套几何与限值重新装进逆解；斜坡保留，免得调参把正在加的车速打断
    parameters_ = parameters;
    return true;
}

void Drive::reset() noexcept
{
    ramp_vx_ = 0.0F;
    ramp_vy_ = 0.0F;
    ramp_wz_ = 0.0F;
}

bool Drive::update(const Input &input,
                   const std::array<float, MODULE_COUNT> &reference_steer_rad,
                   const bool aligning,
                   const float dt,
                   Output &output) noexcept
{
    if (!initialized_ || !std::isfinite(dt) || dt <= 0.0F)
    {
        return false;
    }
    if (!std::isfinite(input.vx) || !std::isfinite(input.vy) || !std::isfinite(input.wz) ||
        !std::isfinite(input.yaw_joint_rad) || !std::isfinite(input.yaw_joint_rate))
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
    if (input.mode != topics::command::ChassisMode::FOLLOW && input.mode != topics::command::ChassisMode::SPIN &&
        input.mode != topics::command::ChassisMode::FREE)
    {
        return false;
    }

    // θ 按 θ̇ 外推到用的时刻，最多推 extrapolation_limit_us：链路与任务的延迟是已知的小量
    const hal::os::Microseconds age =
        input.age_us < parameters_.extrapolation_limit_us ? input.age_us : parameters_.extrapolation_limit_us;
    const float yaw = math::wrap_pi(input.yaw_joint_rad + input.yaw_joint_rate * static_cast<float>(age) * 1.0e-6F);

    // 云台系的平移目标：合速度超了就等比缩小
    float target_vx = input.vx;
    float target_vy = input.vy;
    const float speed = std::hypot(target_vx, target_vy);
    if (speed > parameters_.maximum_speed_mps)
    {
        const float scale = parameters_.maximum_speed_mps / speed;
        target_vx *= scale;
        target_vy *= scale;
    }

    float target_wz = 0.0F;
    if (input.mode == topics::command::ChassisMode::FOLLOW)
    {
        target_wz = parameters_.follow_kp * yaw + parameters_.follow_kd * input.yaw_joint_rate;
    }
    else
    {
        target_wz = input.wz;
    }
    target_wz =
        math::limit(target_wz, -parameters_.maximum_rate_rad_per_second, parameters_.maximum_rate_rad_per_second);

    // 交给逆解的速度：对位时直接用目标，运行时在云台系里走加速度斜坡
    float command_vx = 0.0F;
    float command_vy = 0.0F;
    float command_wz = 0.0F;
    if (aligning)
    {
        command_vx = target_vx;
        command_vy = target_vy;
        command_wz = target_wz;
    }
    else
    {
        float delta_x = target_vx - ramp_vx_;
        float delta_y = target_vy - ramp_vy_;
        const float distance = std::hypot(delta_x, delta_y);
        const float step = parameters_.acceleration_mps2 * dt;
        if (distance > step)
        {
            const float scale = step / distance;
            delta_x *= scale;
            delta_y *= scale;
        }
        command_vx = ramp_vx_ + delta_x;
        command_vy = ramp_vy_ + delta_y;
        command_wz = ramp_wz_ + math::limit(target_wz - ramp_wz_,
                                            -parameters_.angular_acceleration_rad_per_second2 * dt,
                                            parameters_.angular_acceleration_rad_per_second2 * dt);
    }

    const float cosine = std::cos(yaw);
    const float sine = std::sin(yaw);
    kinematics::ChassisVelocity target{};
    target.vx = cosine * target_vx - sine * target_vy;
    target.vy = sine * target_vx + cosine * target_vy;
    target.wz = target_wz;
    kinematics::ChassisVelocity command{};
    command.vx = cosine * command_vx - sine * command_vy;
    command.vy = sine * command_vx + cosine * command_vy;
    command.wz = command_wz;

    std::array<kinematics::ModuleState, MODULE_COUNT> modules{};
    if (!swerve_.inverse(command, reference_steer_rad, modules))
    {
        return false;
    }

    // 成功才提交：写回斜坡（对位时清零），填输出
    ramp_vx_ = aligning ? 0.0F : command_vx;
    ramp_vy_ = aligning ? 0.0F : command_vy;
    ramp_wz_ = aligning ? 0.0F : command_wz;

    Output result{};
    result.yaw_joint_rad = yaw;
    result.target = target;
    result.command = command;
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

bool Drive::odometry(const std::array<float, MODULE_COUNT> &wheel_rad_per_second,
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

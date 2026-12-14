#include "chassis/command_shaper.hpp"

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

bool CommandShaper::parameters_valid(const Parameters &parameters) noexcept
{
    return positive(parameters.maximum_speed_mps) && positive(parameters.maximum_rate_rad_per_second) &&
           positive(parameters.acceleration_mps2) && positive(parameters.angular_acceleration_rad_per_second2) &&
           non_negative(parameters.follow_kp) && non_negative(parameters.follow_kd);
}

void CommandShaper::configure(const Parameters &parameters) noexcept
{
    parameters_ = parameters;
}

void CommandShaper::reset() noexcept
{
    ramp_ = kinematics::ChassisVelocity{};
}

bool CommandShaper::shape(const DriveInput &input, const bool aligning, const float dt, Result &result) const noexcept
{
    if (!std::isfinite(dt) || dt <= 0.0F)
    {
        return false;
    }
    if (!std::isfinite(input.vx) || !std::isfinite(input.vy) || !std::isfinite(input.wz) ||
        !std::isfinite(input.yaw_joint_rad) || !std::isfinite(input.yaw_joint_rate))
    {
        return false;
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
        float delta_x = target_vx - ramp_.vx;
        float delta_y = target_vy - ramp_.vy;
        const float distance = std::hypot(delta_x, delta_y);
        const float step = parameters_.acceleration_mps2 * dt;
        if (distance > step)
        {
            const float scale = step / distance;
            delta_x *= scale;
            delta_y *= scale;
        }
        command_vx = ramp_.vx + delta_x;
        command_vy = ramp_.vy + delta_y;
        command_wz = ramp_.wz + math::limit(target_wz - ramp_.wz,
                                            -parameters_.angular_acceleration_rad_per_second2 * dt,
                                            parameters_.angular_acceleration_rad_per_second2 * dt);
    }

    const float cosine = std::cos(yaw);
    const float sine = std::sin(yaw);
    Result shaped{};
    shaped.yaw_joint_rad = yaw;
    shaped.target.vx = cosine * target_vx - sine * target_vy;
    shaped.target.vy = sine * target_vx + cosine * target_vy;
    shaped.target.wz = target_wz;
    shaped.command.vx = cosine * command_vx - sine * command_vy;
    shaped.command.vy = sine * command_vx + cosine * command_vy;
    shaped.command.wz = command_wz;
    if (!aligning)
    {
        // 对位时斜坡留在 0：从 RUN 的第一拍起步
        shaped.ramp.vx = command_vx;
        shaped.ramp.vy = command_vy;
        shaped.ramp.wz = command_wz;
    }
    result = shaped;
    return true;
}

void CommandShaper::commit(const Result &result) noexcept
{
    ramp_ = result.ramp;
}

} // namespace chassis

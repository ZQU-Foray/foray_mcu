#include "gimbal/yaw_split.hpp"

#include "utils/math/basic_math.hpp"

#include <algorithm>
#include <cmath>

namespace gimbal
{

namespace
{

using topics::command::ChassisMode;

bool positive(float value) noexcept
{
    return std::isfinite(value) && value > 0.0F;
}

} // namespace

float stopping_speed(float distance, float acceleration, float dt) noexcept
{
    const float step = acceleration * dt;
    return step * (std::sqrt(0.25F + 2.0F * std::fabs(distance) / (step * dt)) - 0.5F);
}

RangeApproach approach_range(const float previous,
                             const float wanted,
                             const float rate,
                             const float minimum,
                             const float maximum,
                             const float deceleration,
                             const float dt) noexcept
{
    RangeApproach result{wanted, rate, false};
    const float step = wanted - previous;
    if (step == 0.0F && rate == 0.0F)
    {
        return result;
    }
    // 往哪个端点走：看这一拍的位移，没有位移就看前馈
    const float direction = step != 0.0F ? (step > 0.0F ? 1.0F : -1.0F) : (rate > 0.0F ? 1.0F : -1.0F);
    const float end = direction > 0.0F ? maximum : minimum;
    const float distance = std::max((end - previous) * direction, 0.0F);
    const float allowed = stopping_speed(distance, deceleration, dt);
    if (step * direction > allowed * dt)
    {
        result.angle_rad = previous + direction * allowed * dt;
        result.braked = true;
    }
    if (rate * direction > allowed)
    {
        result.rate = direction * allowed;
        result.braked = true;
    }
    return result;
}

bool YawSplit::init(const Parameters &parameters) noexcept
{
    const Parameters &p = parameters;
    if (!positive(p.follow_window_rad) || p.follow_window_rad > math::PI || !positive(p.big_yaw_rate_rad_per_second) ||
        !positive(p.big_yaw_acceleration_rad_per_second2) || !positive(p.big_yaw_resync_rad) ||
        p.big_yaw_resync_rad > math::PI)
    {
        return false;
    }
    parameters_ = parameters;
    reset(0.0F);
    return true;
}

void YawSplit::reset(float big_yaw_rad) noexcept
{
    follow_bound_rad_ = math::PI;
    following_ = false;
    big_reference_rad_ = std::isfinite(big_yaw_rad) ? big_yaw_rad : 0.0F;
    big_reference_rate_ = 0.0F;
}

void YawSplit::step_big_yaw(const Input &input, float dt, Output &output) noexcept
{
    const Parameters &p = parameters_;

    // ---- 失步：目标与测量差太多就从测量值重新开始，否则会以最大力矩去追累计的圈数 ----
    if (std::fabs(big_reference_rad_ - input.big_yaw_rad) > p.big_yaw_resync_rad)
    {
        big_reference_rad_ = input.big_yaw_rad;
        big_reference_rate_ = input.big_yaw_rate;
    }

    // ---- 跟随窗口：只收不放 ----
    const float theta = math::wrap_pi(input.big_yaw_rad);
    if (input.chassis == ChassisMode::FOLLOW)
    {
        // 不能比 θ 本身、大 yaw 目标曲线现在的位置、曲线现在开始刹车能停下的位置更紧（刚退出小陀螺时曲线还在转；
        // 往窗口里走时电机可能跑在曲线前面，只看 θ 会把窗口收到曲线里面）
        const float position = math::wrap_pi(big_reference_rad_);
        const float stop = position + big_reference_rate_ * std::fabs(big_reference_rate_) /
                                          (2.0F * p.big_yaw_acceleration_rad_per_second2);
        const float current = std::max({std::fabs(theta), std::fabs(position), std::fabs(stop)});
        follow_bound_rad_ = following_ ? std::max(p.follow_window_rad, std::min(follow_bound_rad_, current))
                                       : std::max(p.follow_window_rad, current);
        following_ = true;
    }
    else
    {
        follow_bound_rad_ = math::PI;
        following_ = false;
    }

    // ---- 大 yaw：期望朝向钳到跟随窗口，目标展开到测量值附近 ----
    const float bound = std::min(follow_bound_rad_, std::max(input.limit_rad, 0.0F));
    const float theta_target = std::min(std::max(input.heading_rad, -bound), bound);
    const bool big_clamped = theta_target != input.heading_rad;
    // 曲线朝 θ* 走：剩余距离能刹住的速度加上目标本身的角速度，再按最大速度、最大加速度限制
    const float goal = big_reference_rad_ + math::wrap_pi(theta_target - math::wrap_pi(big_reference_rad_));
    const float goal_rate = big_clamped ? 0.0F : input.relative_rate;
    const float distance = goal - big_reference_rad_;
    const float braking = stopping_speed(distance, p.big_yaw_acceleration_rad_per_second2, dt);
    const float maximum = p.big_yaw_rate_rad_per_second;
    float desired = std::min(std::max(goal_rate + (distance >= 0.0F ? braking : -braking), -maximum), maximum);
    if (bound < math::PI)
    {
        // 往外转时速度不能超过"到允许范围边缘还刹得住"的速度：瞄准还在往外走时也提前刹车
        const float position = math::wrap_pi(big_reference_rad_);
        const float accel = p.big_yaw_acceleration_rad_per_second2;
        desired = std::min(desired, stopping_speed(std::max(bound - position, 0.0F), accel, dt));
        desired = std::max(desired, -stopping_speed(std::max(bound + position, 0.0F), accel, dt));
    }
    const float change = p.big_yaw_acceleration_rad_per_second2 * dt;
    big_reference_rate_ += std::min(std::max(desired - big_reference_rate_, -change), change);
    big_reference_rad_ += big_reference_rate_ * dt;
    // 冲过目标（只会在最后一拍），或已经在一拍加速度走的距离以内，就停在目标上
    const float remaining = goal - big_reference_rad_;
    const bool crossed = (distance >= 0.0F) != (remaining >= 0.0F);
    const bool arrived = std::fabs(remaining) <= change * dt && std::fabs(big_reference_rate_) <= change;
    if ((crossed || arrived) && std::fabs(goal_rate) < 1e-6F)
    {
        big_reference_rad_ = goal;
        big_reference_rate_ = 0.0F;
    }
    output.big_yaw_rad = big_reference_rad_;
    output.big_yaw_rate = big_reference_rate_;
    output.follow_bound_rad = bound;
}

void YawSplit::small_yaw(const Input &input, float minimum_rad, float maximum_rad, Output &output) noexcept
{
    const float wanted = math::wrap_pi(input.heading_rad - input.big_yaw_rad);
    const float result = std::min(std::max(wanted, minimum_rad), maximum_rad);
    output.small_yaw_rad = result;
    output.small_yaw_rate = result != wanted ? 0.0F : input.relative_rate - input.big_yaw_rate;
}

} // namespace gimbal

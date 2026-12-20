#include "gimbal/fold_posture.hpp"

#include "utils/math/basic_math.hpp"

#include <algorithm>
#include <cmath>

namespace gimbal
{

namespace
{

using topics::command::ChassisMode;

bool finite(float value) noexcept
{
    return std::isfinite(value);
}

bool positive(float value) noexcept
{
    return std::isfinite(value) && value > 0.0F;
}

bool valid(const FoldPosture::Range &range) noexcept
{
    return finite(range.minimum_rad) && finite(range.maximum_rad) && range.minimum_rad < range.maximum_rad;
}

bool contains(const FoldPosture::Range &range, float value) noexcept
{
    return value >= range.minimum_rad && value <= range.maximum_rad;
}

/**
 * 离目标还有 distance、每拍速度最多变 acceleration·dt 时，这一拍最多能有多大速度还能恰好停在目标上
 * （离散时间的刹车速度；连续时间的 √(2a·d) 在最后几拍会冲过头）。
 */
float stopping_speed(float distance, float acceleration, float dt) noexcept
{
    const float step = acceleration * dt;
    return step * (std::sqrt(0.25F + 2.0F * std::fabs(distance) / (step * dt)) - 0.5F);
}

/** 钳到范围内；被钳住时 clamped 置 true。 */
float clamp_to(const FoldPosture::Range &range, float value, bool &clamped) noexcept
{
    const float result = std::min(std::max(value, range.minimum_rad), range.maximum_rad);
    clamped = result != value;
    return result;
}

} // namespace

bool FoldPosture::init(const Parameters &parameters) noexcept
{
    const Parameters &p = parameters;
    if (!finite(p.stowed_motor_rad) || !finite(p.deployed_motor_rad) || p.stowed_motor_rad == p.deployed_motor_rad ||
        !positive(p.fold_rate_rad_per_second) || !positive(p.fold_acceleration_rad_per_second2) ||
        !positive(p.settle_tolerance_rad) || !finite(p.settle_time_s) || p.settle_time_s < 0.0F ||
        !positive(p.follow_window_rad) || p.follow_window_rad > math::PI || !positive(p.spin_stop_rate) ||
        !positive(p.big_yaw_rate_rad_per_second) || !positive(p.big_yaw_acceleration_rad_per_second2) ||
        !positive(p.big_yaw_resync_rad) || p.big_yaw_resync_rad > math::PI || !finite(p.transition_barrel_pitch_rad))
    {
        return false;
    }
    // 小 yaw 要能回中
    if (!valid(p.small_yaw_stowed) || !valid(p.small_yaw_deployed) || !valid(p.pitch_stowed) ||
        !valid(p.pitch_deployed) || !contains(p.small_yaw_stowed, 0.0F) || !contains(p.small_yaw_deployed, 0.0F))
    {
        return false;
    }
    kinematics::FourBar four_bar{};
    float stowed_fold = 0.0F;
    float deployed_fold = 0.0F;
    float ratio = 0.0F;
    // 两种形态都要在四连杆的工作段里
    if (!four_bar.init(p.four_bar) || !four_bar.output(p.stowed_motor_rad, stowed_fold, ratio) ||
        !four_bar.output(p.deployed_motor_rad, deployed_fold, ratio))
    {
        return false;
    }
    // 过渡时 pitch 关节 = 过渡俯仰 − 折叠角，随折叠角单调走：两端在各自形态的 pitch 范围里，中间就在两者之间
    if (!contains(p.pitch_stowed, p.transition_barrel_pitch_rad - stowed_fold) ||
        !contains(p.pitch_deployed, p.transition_barrel_pitch_rad - deployed_fold))
    {
        return false;
    }
    four_bar_ = four_bar;
    parameters_ = parameters;
    initialized_ = true;
    has_reset_ = false;
    return true;
}

void FoldPosture::reset(const Measurement &measurement) noexcept
{
    if (!initialized_)
    {
        return;
    }
    const float motor = measurement.angle_rad[FOLD_MOTOR];
    const float near = 2.0F * parameters_.settle_tolerance_rad;
    profile_rate_ = 0.0F;
    settle_elapsed_s_ = 0.0F;
    follow_bound_rad_ = math::PI;
    following_ = false;
    big_reference_rad_ = finite(measurement.angle_rad[BIG_YAW]) ? measurement.angle_rad[BIG_YAW] : 0.0F;
    big_reference_rate_ = 0.0F;
    float fold = 0.0F;
    float ratio = 0.0F;
    if (finite(motor) && four_bar_.output(motor, fold, ratio))
    {
        last_fold_rad_ = fold;
        last_ratio_ = ratio;
    }
    if (finite(motor) && std::fabs(motor - parameters_.deployed_motor_rad) <= near)
    {
        fold_ = Fold::DEPLOYED;
        stage_ = Stage::IDLE;
        profile_angle_ = parameters_.deployed_motor_rad;
    }
    else if (finite(motor) && std::fabs(motor - parameters_.stowed_motor_rad) <= near)
    {
        fold_ = Fold::STOWED;
        stage_ = Stage::IDLE;
        profile_angle_ = parameters_.stowed_motor_rad;
    }
    else
    {
        // 停在中间（例如过渡中掉电）：从当前位置走一次收起
        fold_ = Fold::STOWING;
        stage_ = Stage::PREPARE;
        profile_angle_ = finite(motor) ? motor : parameters_.stowed_motor_rad;
    }
    has_reset_ = true;
}

float FoldPosture::goal_motor() const noexcept
{
    const bool deploying = fold_ == Fold::DEPLOYING || fold_ == Fold::DEPLOYED;
    return deploying ? parameters_.deployed_motor_rad : parameters_.stowed_motor_rad;
}

FoldPosture::Range FoldPosture::pitch_range() const noexcept
{
    return fold_ == Fold::DEPLOYED ? parameters_.pitch_deployed : parameters_.pitch_stowed;
}

FoldPosture::Range FoldPosture::small_yaw_range() const noexcept
{
    return fold_ == Fold::DEPLOYED ? parameters_.small_yaw_deployed : parameters_.small_yaw_stowed;
}

void FoldPosture::start_transition(const Fold fold) noexcept
{
    const Fold previous = fold_;
    fold_ = fold;
    settle_elapsed_s_ = 0.0F;
    if (previous == Fold::DEPLOYED)
    {
        // 离开展开位：底盘可能还在小陀螺，先等它停
        stage_ = Stage::WAIT_SPIN;
    }
    else if (previous == Fold::STOWED)
    {
        stage_ = Stage::PREPARE;
    }
    else if (stage_ == Stage::SETTLE)
    {
        // 过渡中途掉头：曲线从当前位置继续，只是换了终点
        stage_ = Stage::MOVE;
    }
}

void FoldPosture::advance_profile(const float goal, const float dt) noexcept
{
    const float acceleration = parameters_.fold_acceleration_rad_per_second2;
    const float distance = goal - profile_angle_;
    // 按剩余距离能刹住的速度与最大速度取小，速度的变化受最大加速度限制
    const float stopping = stopping_speed(distance, acceleration, dt);
    const float speed = std::min(parameters_.fold_rate_rad_per_second, stopping);
    const float desired = distance >= 0.0F ? speed : -speed;
    const float change = std::min(std::max(desired - profile_rate_, -acceleration * dt), acceleration * dt);
    profile_rate_ += change;
    const float advance = profile_rate_ * dt;
    if ((distance >= 0.0F && advance >= distance) || (distance <= 0.0F && advance <= distance))
    {
        profile_angle_ = goal;
        profile_rate_ = 0.0F;
    }
    else
    {
        profile_angle_ += advance;
    }
}

bool FoldPosture::step(const Request &request, const Measurement &measurement, const float dt, Output &output) noexcept
{
    if (!initialized_ || !positive(dt))
    {
        return false;
    }
    if (!finite(request.yaw_rad) || !finite(request.pitch_rad) || !finite(request.yaw_rate) ||
        !finite(request.pitch_rate) || !finite(measurement.chassis_yaw_rad) || !finite(measurement.chassis_yaw_rate))
    {
        return false;
    }
    for (std::size_t joint = 0U; joint < JOINT_COUNT; ++joint)
    {
        if (!finite(measurement.angle_rad[joint]) || !finite(measurement.rate[joint]))
        {
            return false;
        }
    }
    if (!has_reset_)
    {
        reset(measurement);
    }
    const Parameters &p = parameters_;

    // 折叠角：死点附近正解失败时沿用上一拍
    float fold = 0.0F;
    float ratio = 0.0F;
    if (four_bar_.output(measurement.angle_rad[FOLD_MOTOR], fold, ratio))
    {
        last_fold_rad_ = fold;
        last_ratio_ = ratio;
    }
    fold = last_fold_rad_;
    ratio = last_ratio_;

    // ---- 折叠状态机：请求 ----
    switch (fold_)
    {
    case Fold::STOWED:
        if (request.deploy)
        {
            start_transition(Fold::DEPLOYING);
        }
        break;
    case Fold::DEPLOYED:
        if (!request.deploy)
        {
            start_transition(Fold::STOWING);
        }
        break;
    case Fold::DEPLOYING:
        if (!request.deploy)
        {
            if (stage_ == Stage::PREPARE)
            {
                // 折叠电机还没动：曲线还在收起位就直接回到收起，否则（上电时停在中间）照常收起
                const bool at_stowed = profile_angle_ == p.stowed_motor_rad;
                fold_ = at_stowed ? Fold::STOWED : Fold::STOWING;
                stage_ = at_stowed ? Stage::IDLE : Stage::PREPARE;
            }
            else
            {
                start_transition(Fold::STOWING);
            }
        }
        break;
    case Fold::STOWING:
        if (request.deploy)
        {
            if (stage_ == Stage::WAIT_SPIN || stage_ == Stage::PREPARE)
            {
                // 还没离开展开位（上电判为收起中的除外）
                const bool at_deployed = profile_angle_ == p.deployed_motor_rad;
                fold_ = at_deployed ? Fold::DEPLOYED : Fold::DEPLOYING;
                stage_ = at_deployed ? Stage::IDLE : Stage::PREPARE;
            }
            else
            {
                start_transition(Fold::DEPLOYING);
            }
        }
        break;
    }

    // ---- 过渡的推进 ----
    switch (stage_)
    {
    case Stage::IDLE:
        break;
    case Stage::WAIT_SPIN:
        if (std::fabs(measurement.chassis_yaw_rate) < p.spin_stop_rate)
        {
            stage_ = Stage::PREPARE;
        }
        break;
    case Stage::PREPARE:
        if (std::fabs(measurement.angle_rad[SMALL_YAW]) <= p.settle_tolerance_rad &&
            std::fabs(measurement.angle_rad[PITCH] - (p.transition_barrel_pitch_rad - fold)) <= p.settle_tolerance_rad)
        {
            stage_ = Stage::MOVE;
        }
        break;
    case Stage::MOVE:
        advance_profile(goal_motor(), dt);
        if (profile_angle_ == goal_motor())
        {
            stage_ = Stage::SETTLE;
            settle_elapsed_s_ = 0.0F;
        }
        break;
    case Stage::SETTLE:
        if (std::fabs(measurement.angle_rad[FOLD_MOTOR] - goal_motor()) <= p.settle_tolerance_rad)
        {
            settle_elapsed_s_ += dt;
        }
        else
        {
            settle_elapsed_s_ = 0.0F;
        }
        if (settle_elapsed_s_ >= p.settle_time_s)
        {
            fold_ = fold_ == Fold::DEPLOYING ? Fold::DEPLOYED : Fold::STOWED;
            stage_ = Stage::IDLE;
        }
        break;
    }

    // ---- 底盘模式：小陀螺只在展开锁止后批准 ----
    ChassisMode chassis = request.chassis;
    if (chassis == ChassisMode::SPIN && !(fold_ == Fold::DEPLOYED && stage_ == Stage::IDLE && request.deploy))
    {
        chassis = ChassisMode::FOLLOW;
    }

    // ---- 大 yaw 失步：目标与测量差太多（电机掉电重上、编码器重新计圈、被拦住后松开）就从测量值重新开始，
    //      否则会以最大力矩去追累计的圈数 ----
    if (std::fabs(big_reference_rad_ - measurement.angle_rad[BIG_YAW]) > p.big_yaw_resync_rad)
    {
        big_reference_rad_ = measurement.angle_rad[BIG_YAW];
        big_reference_rate_ = measurement.rate[BIG_YAW];
    }

    // ---- 跟随窗口：只收不放 ----
    const float theta = math::wrap_pi(measurement.angle_rad[BIG_YAW]);
    if (chassis == ChassisMode::FOLLOW)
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

    const bool aiming = stage_ == Stage::IDLE || stage_ == Stage::WAIT_SPIN;
    const float relative_rate = request.yaw_rate - measurement.chassis_yaw_rate;

    // ---- 大 yaw：期望朝向钳到跟随窗口，目标展开到测量值附近 ----
    const float heading = math::wrap_pi(request.yaw_rad - measurement.chassis_yaw_rad);
    const float bound = follow_bound_rad_;
    const float theta_target = std::min(std::max(heading, -bound), bound);
    const bool big_clamped = theta_target != heading;
    // 曲线朝 θ* 走：剩余距离能刹住的速度加上目标本身的角速度，再按最大速度、最大加速度限制
    const float goal = big_reference_rad_ + math::wrap_pi(theta_target - math::wrap_pi(big_reference_rad_));
    const float goal_rate = big_clamped ? 0.0F : relative_rate;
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
    output.joints[BIG_YAW].angle_rad = big_reference_rad_;
    output.joints[BIG_YAW].rate = big_reference_rate_;

    // ---- 小 yaw：补大 yaw 没到的部分 ----
    if (aiming)
    {
        bool clamped = false;
        const float wanted = math::wrap_pi(heading - measurement.angle_rad[BIG_YAW]);
        output.joints[SMALL_YAW].angle_rad = clamp_to(small_yaw_range(), wanted, clamped);
        output.joints[SMALL_YAW].rate = clamped ? 0.0F : relative_rate - measurement.rate[BIG_YAW];
    }
    else
    {
        output.joints[SMALL_YAW] = Target{0.0F, 0.0F};
    }

    // ---- 折叠电机 ----
    if (stage_ == Stage::IDLE)
    {
        // 不在过渡：停在当前形态的目标上（WAIT_SPIN 还没离开展开位，曲线本来就停在展开位）
        profile_angle_ = fold_ == Fold::DEPLOYED ? p.deployed_motor_rad : p.stowed_motor_rad;
        profile_rate_ = 0.0F;
    }
    output.joints[FOLD_MOTOR].angle_rad = profile_angle_;
    output.joints[FOLD_MOTOR].rate = stage_ == Stage::MOVE ? profile_rate_ : 0.0F;

    // ---- pitch：枪管俯仰减去折叠角 ----
    if (aiming)
    {
        bool clamped = false;
        output.joints[PITCH].angle_rad = clamp_to(pitch_range(), request.pitch_rad - fold, clamped);
        output.joints[PITCH].rate = clamped ? 0.0F : request.pitch_rate - ratio * measurement.rate[FOLD_MOTOR];
    }
    else
    {
        // 过渡：枪管相对底盘保持过渡俯仰，pitch 随折叠反着转（不这样的话折叠抬起时枪管跟着低头，会扫到车体前部）
        output.joints[PITCH] = Target{p.transition_barrel_pitch_rad - fold, -ratio * measurement.rate[FOLD_MOTOR]};
    }

    output.fold = fold_;
    output.stage = stage_;
    output.chassis = chassis;
    output.yaw_joint_rad = theta;
    output.yaw_joint_rate = measurement.rate[BIG_YAW];
    output.fold_rad = fold;
    output.fold_ratio = ratio;
    output.follow_bound_rad = follow_bound_rad_;
    output.aiming = aiming;
    return true;
}

} // namespace gimbal

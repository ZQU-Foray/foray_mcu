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
        !positive(p.spin_stop_rate) || !finite(p.transition_barrel_pitch_rad) || !finite(p.deployed_limit_motor_rad) ||
        !positive(p.transition_tracking_tolerance_rad) || !finite(p.transition_tracking_time_s) ||
        p.transition_tracking_time_s < 0.0F || !positive(p.fold_stall_time_s) || !positive(p.settle_timeout_s))
    {
        return false;
    }
    // 展开侧的界限要在展开位往死点那一侧（与收起位相反）
    if ((p.deployed_limit_motor_rad - p.deployed_motor_rad) * (p.deployed_motor_rad - p.stowed_motor_rad) <= 0.0F)
    {
        return false;
    }
    YawSplit yaw{};
    if (!yaw.init(YawSplit::Parameters{p.follow_window_rad,
                                       p.big_yaw_rate_rad_per_second,
                                       p.big_yaw_acceleration_rad_per_second2,
                                       p.big_yaw_resync_rad}))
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
    stowed_fold_rad_ = stowed_fold;
    yaw_ = yaw;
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
    settle_total_s_ = 0.0F;
    fold_stalled_ = false;
    fold_stall_elapsed_s_ = 0.0F;
    paused_ = false;
    tracking_elapsed_s_ = 0.0F;
    // 停在展开位附近只表示"从这里接着保持"，锁止要按实测重新确认（见 update_lock）
    locked_ = false;
    lock_elapsed_s_ = 0.0F;
    unlock_elapsed_s_ = 0.0F;
    awaiting_lock_ = false;
    awaiting_lock_elapsed_s_ = 0.0F;
    steer_ = false;
    steer_elapsed_s_ = 0.0F;
    yaw_.reset(measurement.angle_rad[BIG_YAW]);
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

bool FoldPosture::at_deployed(const float motor_rad) const noexcept
{
    if (!initialized_ || !finite(motor_rad))
    {
        return false;
    }
    const Parameters &p = parameters_;
    // 沿"收起 → 展开"的方向量：正值是越过展开位、朝死点
    const float direction = p.deployed_motor_rad > p.stowed_motor_rad ? 1.0F : -1.0F;
    const float beyond = (motor_rad - p.deployed_motor_rad) * direction;
    const float limit = (p.deployed_limit_motor_rad - p.deployed_motor_rad) * direction;
    const float tolerance = p.settle_tolerance_rad;
    return beyond >= -tolerance && beyond <= std::min(tolerance, limit);
}

bool FoldPosture::leaving_deployed(const float motor_rad) const noexcept
{
    if (!initialized_ || !finite(motor_rad))
    {
        return true;
    }
    const Parameters &p = parameters_;
    const float direction = p.deployed_motor_rad > p.stowed_motor_rad ? 1.0F : -1.0F;
    const float beyond = (motor_rad - p.deployed_motor_rad) * direction;
    const float limit = (p.deployed_limit_motor_rad - p.deployed_motor_rad) * direction;
    return beyond < -2.0F * p.settle_tolerance_rad || beyond > limit;
}

void FoldPosture::update_lock(const float motor, const float dt) noexcept
{
    if (fold_ != Fold::DEPLOYED || stage_ != Stage::IDLE)
    {
        locked_ = false;
        unlock_elapsed_s_ = 0.0F;
        lock_ = Lock::NOT_DEPLOYED;
        awaiting_lock_ = false;
        // 展开的到位保持期间就按锁止的确认窗口连续计时，出窗口清零：保持完成时已经待够的直接锁止，
        // 在到位容差以内却越过展开侧界限的那段不算
        const bool settling = fold_ == Fold::DEPLOYING && stage_ == Stage::SETTLE;
        lock_elapsed_s_ = settling && at_deployed(motor) ? lock_elapsed_s_ + dt : 0.0F;
        return;
    }
    const Parameters &p = parameters_;
    const bool confirming_window = at_deployed(motor);
    if (locked_)
    {
        // 一般的跟踪误差不撤销；在撤销区里累计，回到确认窗口才清零，夹在中间时计时停着
        if (leaving_deployed(motor))
        {
            unlock_elapsed_s_ += dt;
        }
        else if (confirming_window)
        {
            unlock_elapsed_s_ = 0.0F;
        }
        if (unlock_elapsed_s_ >= p.settle_time_s)
        {
            locked_ = false;
            lock_elapsed_s_ = 0.0F;
            unlock_elapsed_s_ = 0.0F;
        }
    }
    else
    {
        lock_elapsed_s_ = confirming_window ? lock_elapsed_s_ + dt : 0.0F;
        if (lock_elapsed_s_ >= p.settle_time_s)
        {
            locked_ = true;
            unlock_elapsed_s_ = 0.0F;
        }
    }
    if (!locked_)
    {
        lock_ = Lock::CONFIRMING;
    }
    else
    {
        lock_ = unlock_elapsed_s_ > 0.0F ? Lock::DEVIATING : Lock::LOCKED;
    }
    // 刚展开完成到首次锁止：最长等 settle_timeout_s，锁止过一次或超时就不再等
    if (awaiting_lock_)
    {
        awaiting_lock_elapsed_s_ += dt;
        if (locked_ || awaiting_lock_elapsed_s_ >= p.settle_timeout_s)
        {
            awaiting_lock_ = false;
        }
    }
}

void FoldPosture::update_steer(const Measurement &measurement, const float dt) noexcept
{
    if (fold_ != Fold::STOWED || stage_ != Stage::IDLE)
    {
        steer_ = false;
        steer_elapsed_s_ = 0.0F;
        return;
    }
    const Parameters &p = parameters_;
    const float big_yaw = std::fabs(math::wrap_pi(measurement.angle_rad[BIG_YAW]));
    const float small_yaw = std::fabs(measurement.angle_rad[SMALL_YAW]);
    // 许可：两个都在零位容差以内保持够时间；撤销：任一超出跟踪容差持续够时间。夹在两者之间时维持现状
    const bool change =
        steer_ ? big_yaw > p.transition_tracking_tolerance_rad || small_yaw > p.transition_tracking_tolerance_rad
               : big_yaw <= p.settle_tolerance_rad && small_yaw <= p.settle_tolerance_rad;
    steer_elapsed_s_ = change ? steer_elapsed_s_ + dt : 0.0F;
    const float required = steer_ ? p.transition_tracking_time_s : p.settle_time_s;
    if (change && steer_elapsed_s_ >= required)
    {
        steer_ = !steer_;
        steer_elapsed_s_ = 0.0F;
    }
}

void FoldPosture::start_transition(const Fold fold) noexcept
{
    const Fold previous = fold_;
    fold_ = fold;
    settle_elapsed_s_ = 0.0F;
    settle_total_s_ = 0.0F;
    // 掉头：从卡住的位置往另一头走
    fold_stalled_ = false;
    fold_stall_elapsed_s_ = 0.0F;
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

void FoldPosture::stall_fold(const float motor_rad) noexcept
{
    fold_stalled_ = true;
    fold_stall_elapsed_s_ = 0.0F;
    profile_angle_ = motor_rad;
    profile_rate_ = 0.0F;
    paused_ = false;
    tracking_elapsed_s_ = 0.0F;
    ++fold_stall_count_;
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
        // 大小 yaw 回到零位、枪管到过渡俯仰、底盘停转，才动折叠电机
        if (std::fabs(math::wrap_pi(measurement.angle_rad[BIG_YAW])) <= p.settle_tolerance_rad &&
            std::fabs(measurement.angle_rad[SMALL_YAW]) <= p.settle_tolerance_rad &&
            std::fabs(measurement.angle_rad[PITCH] - (p.transition_barrel_pitch_rad - fold)) <=
                p.settle_tolerance_rad &&
            std::fabs(measurement.chassis_yaw_rate) < p.spin_stop_rate)
        {
            stage_ = Stage::MOVE;
        }
        break;
    case Stage::MOVE:
    {
        if (fold_stalled_)
        {
            profile_rate_ = 0.0F;
            break;
        }
        // 折叠电机自己跟不上曲线：判为卡住，曲线停在电机当时的位置
        const bool lagging =
            std::fabs(measurement.angle_rad[FOLD_MOTOR] - profile_angle_) > p.transition_tracking_tolerance_rad;
        fold_stall_elapsed_s_ = lagging ? fold_stall_elapsed_s_ + dt : 0.0F;
        if (fold_stall_elapsed_s_ >= p.fold_stall_time_s)
        {
            stall_fold(measurement.angle_rad[FOLD_MOTOR]);
            break;
        }
        // pitch（目标是枪管保持过渡俯仰）或大小 yaw（目标回中）跟不上、底盘被外力带着转：曲线停在当前位置，好了再走
        const float pitch_error = std::fabs(measurement.angle_rad[PITCH] - (p.transition_barrel_pitch_rad - fold));
        const float big_yaw_error = std::fabs(math::wrap_pi(measurement.angle_rad[BIG_YAW]));
        const float small_yaw_error = std::fabs(measurement.angle_rad[SMALL_YAW]);
        const bool off = pitch_error > p.transition_tracking_tolerance_rad ||
                         big_yaw_error > p.transition_tracking_tolerance_rad ||
                         small_yaw_error > p.transition_tracking_tolerance_rad ||
                         std::fabs(measurement.chassis_yaw_rate) >= p.spin_stop_rate;
        tracking_elapsed_s_ = off != paused_ ? tracking_elapsed_s_ + dt : 0.0F;
        if (tracking_elapsed_s_ >= p.transition_tracking_time_s)
        {
            paused_ = off;
            tracking_elapsed_s_ = 0.0F;
        }
        if (paused_)
        {
            profile_rate_ = 0.0F;
            break;
        }
        advance_profile(goal_motor(), dt);
        if (profile_angle_ == goal_motor())
        {
            stage_ = Stage::SETTLE;
            settle_elapsed_s_ = 0.0F;
            settle_total_s_ = 0.0F;
        }
        break;
    }
    case Stage::SETTLE:
        if (fold_stalled_)
        {
            break;
        }
        settle_total_s_ += dt;
        if (settle_total_s_ >= p.settle_timeout_s)
        {
            // 到位保持一直完成不了（卡在半路、顶着撞块）：不再顶着
            stall_fold(measurement.angle_rad[FOLD_MOTOR]);
            break;
        }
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
            // 锁止计时在到位保持期间已按确认窗口连续累计（update_lock），这里不预置
            locked_ = false;
            unlock_elapsed_s_ = 0.0F;
            awaiting_lock_ = fold_ == Fold::DEPLOYED;
            awaiting_lock_elapsed_s_ = 0.0F;
        }
        break;
    }
    update_lock(measurement.angle_rad[FOLD_MOTOR], dt);
    update_steer(measurement, dt);
    if (stage_ != Stage::MOVE)
    {
        paused_ = false;
        tracking_elapsed_s_ = 0.0F;
    }

    // ---- 底盘模式：小陀螺只在展开锁止后批准 ----
    ChassisMode chassis = request.chassis;
    if (chassis == ChassisMode::SPIN && !(locked_ && request.deploy))
    {
        chassis = ChassisMode::FOLLOW;
    }

    // 只在折叠停在展开位时瞄准：展开、空闲，或请求了收起、还在等底盘停转
    const bool aiming = (stage_ == Stage::IDLE && fold_ == Fold::DEPLOYED) || stage_ == Stage::WAIT_SPIN;

    // ---- 大小 yaw：不瞄准时（过渡、收纳）期望朝向取零位，大 yaw 经目标曲线限速回中 ----
    const YawSplit::Input yaw_input{chassis,
                                    aiming ? math::wrap_pi(request.yaw_rad - measurement.chassis_yaw_rad) : 0.0F,
                                    aiming ? request.yaw_rate - measurement.chassis_yaw_rate : 0.0F,
                                    measurement.angle_rad[BIG_YAW],
                                    measurement.rate[BIG_YAW]};
    YawSplit::Output yaw_output{};
    yaw_.step_big_yaw(yaw_input, dt, yaw_output);
    output.joints[BIG_YAW] = Target{yaw_output.big_yaw_rad, yaw_output.big_yaw_rate};
    if (aiming)
    {
        YawSplit::small_yaw(yaw_input, p.small_yaw_deployed.minimum_rad, p.small_yaw_deployed.maximum_rad, yaw_output);
        output.joints[SMALL_YAW] = Target{yaw_output.small_yaw_rad, yaw_output.small_yaw_rate};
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

    // ---- pitch：只在展开锁止时跟瞄准（枪管俯仰减去折叠角），其余时候锁着 ----
    const bool pitch_free = locked_ && request.deploy;
    if (pitch_free)
    {
        bool clamped = false;
        output.joints[PITCH].angle_rad = clamp_to(p.pitch_deployed, request.pitch_rad - fold, clamped);
        output.joints[PITCH].rate = clamped ? 0.0F : request.pitch_rate - ratio * measurement.rate[FOLD_MOTOR];
    }
    else if (fold_ == Fold::STOWED && stage_ == Stage::IDLE)
    {
        // 收起：停在承托位（按名义收起位的折叠角算，不随测量抖）
        output.joints[PITCH] = Target{p.transition_barrel_pitch_rad - stowed_fold_rad_, 0.0F};
    }
    else
    {
        // 折叠变化中、展开还没锁止：枪管相对底盘保持过渡俯仰，pitch 随折叠反着转
        // （不这样的话折叠抬起时枪管跟着低头，会扫到车体前部）
        output.joints[PITCH] = Target{p.transition_barrel_pitch_rad - fold, -ratio * measurement.rate[FOLD_MOTOR]};
    }

    output.fold = fold_;
    output.stage = stage_;
    output.chassis = chassis;
    output.yaw_joint_rad = math::wrap_pi(measurement.angle_rad[BIG_YAW]);
    output.yaw_joint_rate = measurement.rate[BIG_YAW];
    output.fold_rad = fold;
    output.fold_ratio = ratio;
    output.follow_bound_rad = yaw_output.follow_bound_rad;
    output.aiming = aiming;
    output.pitch_free = pitch_free;
    output.transition_paused = paused_;
    output.fold_stalled = fold_stalled_;
    output.fold_stall_count = fold_stall_count_;
    output.locked = locked_;
    output.awaiting_lock = awaiting_lock_;
    output.lock = lock_;
    output.steer_permitted = steer_;
    return true;
}

} // namespace gimbal

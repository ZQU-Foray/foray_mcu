#include "chassis/chassis.hpp"

#include "utils/math/basic_math.hpp"

#include <cmath>

namespace chassis
{

namespace
{

bool gains_valid(const Gains &gains, float maximum_output) noexcept
{
    return std::isfinite(gains.kp) && std::isfinite(gains.ki) && std::isfinite(gains.kd) &&
           std::isfinite(gains.integral_limit) && std::isfinite(gains.output_limit) && gains.kp >= 0.0F &&
           gains.ki >= 0.0F && gains.kd >= 0.0F && gains.integral_limit >= 0.0F && gains.output_limit > 0.0F &&
           gains.output_limit <= maximum_output;
}

} // namespace

template <typename DriveType>
bool BasicChassis<DriveType>::init(const Config &config) noexcept
{
    initialized_ = false;
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        if (config.wheels[index] == nullptr)
        {
            return false;
        }
        joints_[index] = config.wheels[index];
    }
    if constexpr (HAS_STEER)
    {
        for (std::size_t index = 0U; index < STEER_COUNT; ++index)
        {
            if (config.steers[index] == nullptr)
            {
                return false;
            }
            joints_[WHEEL_COUNT + index] = config.steers[index];
        }
    }
    if (!parameters_valid(config.parameters) || !init_pids(config.parameters) || !tune_observers(config.parameters) ||
        !drive_.init(config.parameters.tunable.drive))
    {
        return false;
    }
    wheels_ = config.wheels;
    steers_ = config.steers;
    active_ = config.parameters;
    parameters_.init(config.parameters.tunable);
    capture_.init(config.capture_buffer, config.capture_capacity);
    command_ = Command{};
    applied_ = Command{};
    limit_ = Limit{};
    torque_limit_newton_meter_ = limit_.torque_limit_newton_meter;
    report_ = Report{};
    axes_ = {};
    applied_sequence_ = 0U;
    applied_mode_ = {};
    for (estimate::Eso<2> &observer : steer_eso_)
    {
        observer.reset();
    }
    steer_input_ = {};
    steer_disturbance_ = {};
    for (estimate::Eso<1> &observer : wheel_eso_)
    {
        observer.reset();
    }
    wheel_input_ = {};
    capture_vx_ = 0.0F;
    capture_vy_ = 0.0F;
    capture_wz_ = 0.0F;
    command_message_ = topics::command::Chassis{};
    command_fresh_.reset();
    phase_ = Phase::DISABLED;
    steer_reference_ = {};
    steer_reference_valid_ = false;
    rearm_required_ = false;
    arm_sequence_ = 0U;
    has_arm_sequence_ = false;
    rearm_baseline_ = 0U;
    rearm_baseline_known_ = false;
    joint_fault_seen_ = ~0U;
    manual_stamp_us_ = 0U;
    align_start_us_ = 0U;
    vehicle_ = VehicleReport{};
    last_step_us_ = 0U;
    initialized_ = true;
    return true;
}

template <typename DriveType>
void BasicChassis<DriveType>::step(const hal::os::Microseconds now) noexcept
{
    if (!initialized_)
    {
        return;
    }

    const std::int32_t delta = static_cast<std::int32_t>(now - last_step_us_);
    const float dt =
        (delta > 0 && delta < 10000) ? static_cast<float>(delta) * 1.0e-6F : active_.tunable.default_dt_seconds;
    last_step_us_ = now;

    (void)apply_parameters();
    (void)apply_limit();
    report_.torque_limit_newton_meter = torque_limit_newton_meter_;

    // 手动指令：sequence 变了就整条检查、合格才生效（调试器写）
    if (command_.sequence != applied_sequence_)
    {
        applied_sequence_ = command_.sequence;
        if (command_valid(command_))
        {
            applied_ = command_;
            manual_stamp_us_ = now;
            report_.applied_sequence = command_.sequence;
            for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
            {
                if (applied_.mode[index] != applied_mode_[index])
                {
                    reset_loops(index);
                    applied_mode_[index] = applied_.mode[index];
                }
            }
        }
        else
        {
            applied_ = Command{};
            ++report_.rejected_count;
            disable_joints();
        }
    }

    // 整车指令：收下就是这一拍的输入，新鲜度按收到的时刻算
    topics::command::Chassis message{};
    if (command_sub_.update(message))
    {
        command_message_ = message;
        command_fresh_.mark(now);
        vehicle_.mode = message.mode;
        ++vehicle_.commands;
    }
    // 每轮锁存：过期过的指令，断更多久都不会因为时刻回绕又算新鲜
    (void)command_fresh_.update(active_.tunable.vehicle.command_timeout_us, now);
    topics::safety::Stop stop_message{};
    if (stop_sub_.update(stop_message))
    {
        arm_sequence_ = stop_message.arm_sequence;
        has_arm_sequence_ = true;
    }

    // 每个关节的测量：反馈计数与这一份反馈的物理量，出力在下面按模式算
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        device::Joint &joint = *joints_[index];
        const device::JointState &state = joint.state();
        AxisReport &axis = report_.axes[index];

        if (state.stamp_us != axes_[index].last_stamp_us)
        {
            axes_[index].last_stamp_us = state.stamp_us;
            ++axes_[index].feedback_count;
        }
        axis.feedback_count = axes_[index].feedback_count;
        axis.position_rad = state.position_rad;
        axis.velocity_rad_per_second = state.velocity_rad_per_second;
        axis.torque_newton_meter = state.torque_newton_meter;
        axis.temperature_celsius = state.temperature_celsius;
        axis.online = state.online;
        axis.feedback_valid = state.feedback_valid;
        axis.enabled = state.enabled;
        axis.output_newton_meter = 0.0F;
        axis.disturbance = 0.0F;
    }

    // 关节新出现掉线或出错（按关节看）。仲裁可能先因为大 yaw 不可信发了 DISABLED，轮紧跟着掉线时底盘已经不在出力，
    // 所以不管当时在不在出力都记下
    const std::uint32_t fault_mask = joint_fault_mask();
    const bool new_fault = (fault_mask & ~joint_fault_seen_) != 0U;
    joint_fault_seen_ = fault_mask;

    // 手动指令作废：安全门锁住（解锁后不让旧指令接着跑）、关节新出现故障（恢复后不让旧指令接着跑）、
    // 要动的关节反馈无效（写给已经掉线的关节，恢复后也不让它接着跑；没接的关节只要不让它动就不挡），
    // 或者调试器停写超过租期
    if (applied_.enable != 0U && (joint_inhibited() || new_fault || (fault_mask & manual_active_mask()) != 0U ||
                                  (active_.manual_lease_us != 0U && now - manual_stamp_us_ >= active_.manual_lease_us)))
    {
        // 调试器那份的 enable 也清掉：只把 sequence 加 1 续租的调试器不会让它复活，要重新写 enable = 1
        command_.enable = 0U;
        applied_ = Command{};
        ++report_.manual_revoked_count;
    }

    // 整车模式：故障消失后要操作手重新确认
    if (new_fault)
    {
        require_rearm();
    }

    // 手动优先：调试器写的 enable 为 1 时整车模式让路
    if (applied_.enable != 0U)
    {
        manual_step(dt);
    }
    else
    {
        vehicle_step(now, dt);
    }

    update_odometry();
    report_.phase = phase_;
    report_.vehicle = vehicle_;
    record(now);
}

template <typename DriveType>
void BasicChassis<DriveType>::request_command(const Command &command) noexcept
{
    command_ = command;
}

template <typename DriveType>
void BasicChassis<DriveType>::manual_step(const float dt) noexcept
{
    if (phase_ != Phase::MANUAL)
    {
        // 刚进手动：复位全部 PID；从 ALIGN/RUN 进来的记下原因
        for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
        {
            reset_loops(index);
        }
        if (phase_ == Phase::ALIGN || phase_ == Phase::RUN)
        {
            vehicle_.stop_reason = DisableReason::MANUAL;
        }
        phase_ = Phase::MANUAL;
    }
    vehicle_.reason = DisableReason::MANUAL;
    capture_vx_ = 0.0F;
    capture_vy_ = 0.0F;
    capture_wz_ = 0.0F;

    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        device::Joint &joint = *joints_[index];
        const device::JointState &state = joint.state();
        AxisReport &axis = report_.axes[index];

        axis.mode = static_cast<Mode>(applied_.mode[index]);
        axis.target = applied_.target[index];
        axis.output_newton_meter = 0.0F;

        if (!state.feedback_valid || !state.online)
        {
            axis.status = AxisStatus::FEEDBACK_INVALID;
            reset_loops(index);
            (void)joint.set_torque(0.0F);
            continue;
        }
        if (!state.enabled && !joint.enable())
        {
            axis.status = AxisStatus::UNAVAILABLE;
            continue;
        }
        axis.enabled = state.enabled;

        axis.status = AxisStatus::ACTIVE;
        const float output = axis_output(index, static_cast<Mode>(applied_.mode[index]), applied_.target[index], dt);
        axis.output_newton_meter = output;
        if (!joint.set_torque(output))
        {
            axis.status = AxisStatus::OUTPUT_FAILED;
        }
    }
}

template <typename DriveType>
void BasicChassis<DriveType>::vehicle_step(const hal::os::Microseconds now, const float dt) noexcept
{
    // 刚离开手动：先撤销全部出力，这一拍接着按整车模式的判断走
    if (phase_ == Phase::MANUAL)
    {
        device::disable_all(joints_.data(), JOINT_COUNT);
        phase_ = Phase::DISABLED;
    }
    capture_vx_ = 0.0F;
    capture_vy_ = 0.0F;
    capture_wz_ = 0.0F;

    vehicle_.command_age_us = command_fresh_.ever() ? command_fresh_.age(now) : 0U;
    if (rearm_required_ && has_arm_sequence_)
    {
        if (!rearm_baseline_known_)
        {
            rearm_baseline_ = arm_sequence_;
            rearm_baseline_known_ = true;
        }
        else if (arm_sequence_ != rearm_baseline_)
        {
            rearm_required_ = false; // 操作手停够再拨上过一次（arm_sequence 只在这时变）
        }
    }
    const DisableReason blocked = blocked_reason(now);
    if (blocked != DisableReason::NONE)
    {
        stop(blocked);
        return;
    }
    if (rearm_required_)
    {
        stop(DisableReason::REARM_REQUIRED);
        return;
    }

    // 要从 DISABLED 进 ALIGN：斜坡清零，舵参考用实测角初始化，之后一律用上一拍的目标
    const bool entering = phase_ == Phase::DISABLED;
    if (entering)
    {
        drive_.reset();
        if constexpr (HAS_STEER)
        {
            for (std::size_t index = 0U; index < STEER_COUNT; ++index)
            {
                steer_reference_[index] = math::wrap_pi(steers_[index]->state().position_rad);
            }
        }
        steer_reference_valid_ = false;
    }

    DriveInput input{};
    input.mode = command_message_.mode;
    input.vx = command_message_.vx;
    input.vy = command_message_.vy;
    input.wz = command_message_.wz;
    input.yaw_joint_rad = command_message_.yaw_joint_rad;
    input.yaw_joint_rate = command_message_.yaw_joint_rate;
    // 指令里的时刻是链路任务的，可能比本轮的 now 晚：有符号差，负的按 0
    const std::int32_t age = static_cast<std::int32_t>(now - command_message_.timestamp_us);
    input.age_us = age > 0 ? static_cast<hal::os::Microseconds>(age) : 0U;

    typename Drive::Output output{};
    // 先换算、后使能：指令换算不了时，关节不会每拍被使能一下又撤销
    if (!drive_.update(input, steer_reference_, entering || phase_ == Phase::ALIGN, dt, output))
    {
        ++vehicle_.drive_failures;
        stop(DisableReason::DRIVE_FAILED);
        return;
    }

    if (entering)
    {
        if (!device::enable_all(joints_.data(), JOINT_COUNT))
        {
            stop(DisableReason::ENABLE_FAILED);
            return;
        }
        for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
        {
            reset_loops(index);
        }
        phase_ = Phase::ALIGN;
        align_start_us_ = now;
        ++vehicle_.enable_count;
    }

    std::array<float, STEER_COUNT> steer_target{};
    if constexpr (HAS_STEER)
    {
        for (std::size_t index = 0U; index < STEER_COUNT; ++index)
        {
            steer_target[index] = math::wrap_pi(output.modules[index].steer_rad);
            const float measured = math::wrap_pi(steers_[index]->state().position_rad);
            vehicle_.steer_error_rad[index] = math::wrap_pi(steer_target[index] - measured);
        }
    }

    if (phase_ == Phase::ALIGN)
    {
        // 没有舵就不用对位：使能这一拍的轮速目标是 0，接着就进 RUN
        bool aligned = true;
        if constexpr (HAS_STEER)
        {
            for (const float error : vehicle_.steer_error_rad)
            {
                aligned = aligned && std::fabs(error) <= active_.tunable.vehicle.align_tolerance_rad;
            }
            const hal::os::Microseconds timeout = active_.tunable.vehicle.align_timeout_us;
            if (!aligned && timeout != 0U && hal::os::has_elapsed(align_start_us_, timeout, now))
            {
                aligned = true;
                ++vehicle_.align_timeouts;
            }
        }
        if (aligned)
        {
            phase_ = Phase::RUN;
            vehicle_.align_duration_us = now - align_start_us_;
        }
    }

    bool failed = false;
    if constexpr (HAS_STEER)
    {
        for (std::size_t index = 0U; index < STEER_COUNT; ++index)
        {
            const std::size_t joint_index = WHEEL_COUNT + index;
            // 舵速前馈：一拍要转的目标差太大就当跳变，不给前馈（免得冲一下）
            float feedforward = 0.0F;
            if (steer_reference_valid_)
            {
                const float difference = math::wrap_pi(steer_target[index] - steer_reference_[index]);
                if (std::fabs(difference) <= active_.maximum_speed_rad_per_second[joint_index] * dt)
                {
                    feedforward = active_.tunable.vehicle.steer_rate_feedforward * difference / dt;
                }
            }
            AxisReport &axis = report_.axes[joint_index];
            axis.mode = Mode::POSITION;
            axis.target = steer_target[index];
            axis.status = AxisStatus::ACTIVE;
            const float torque =
                steer_output(joint_index, steer_target[index], vehicle_.steer_error_rad[index], feedforward, dt);
            axis.output_newton_meter = torque;
            if (!steers_[index]->set_torque(torque))
            {
                failed = true;
            }
        }
    }
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        AxisReport &axis = report_.axes[index];
        axis.mode = Mode::SPEED;
        axis.status = AxisStatus::ACTIVE;
        float torque = 0.0F;
        float target = 0.0F;
        if (phase_ == Phase::ALIGN)
        {
            // 对位时轮不出力；进 RUN 那一拍轮速环从测量开始
            reset_loops(index);
        }
        else
        {
            target = output.wheel_rad_per_second[index];
            if constexpr (HAS_STEER)
            {
                // 舵没转到位时少推歪：轮速目标乘 max(0, cos 舵误差)
                const float cosine = std::cos(vehicle_.steer_error_rad[index]);
                target *= cosine > 0.0F ? cosine : 0.0F;
            }
            torque = axis_output(index, Mode::SPEED, target, dt);
        }
        axis.target = target;
        axis.output_newton_meter = torque;
        if (!wheels_[index]->set_torque(torque))
        {
            failed = true;
        }
    }

    steer_reference_ = steer_target;
    steer_reference_valid_ = true;

    vehicle_.mode = command_message_.mode;
    vehicle_.yaw_joint_rad = output.yaw_joint_rad;
    vehicle_.target = output.target;
    vehicle_.command = output.command;
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        vehicle_.wheel_rad_per_second[index] = output.wheel_rad_per_second[index];
    }
    vehicle_.reason = DisableReason::NONE;
    capture_vx_ = output.command.vx;
    capture_vy_ = output.command.vy;
    capture_wz_ = output.command.wz;

    if (failed)
    {
        stop(DisableReason::OUTPUT_FAILED);
    }
}

template <typename DriveType>
DisableReason BasicChassis<DriveType>::blocked_reason(const hal::os::Microseconds now) const noexcept
{
    if (active_.tunable.vehicle.enabled == 0U)
    {
        return DisableReason::VEHICLE_OFF;
    }
    if (!command_fresh_.ever())
    {
        return DisableReason::NO_COMMAND;
    }
    if (!command_fresh_.fresh(active_.tunable.vehicle.command_timeout_us, now))
    {
        return DisableReason::COMMAND_TIMEOUT;
    }
    if (command_message_.mode == topics::command::ChassisMode::DISABLED)
    {
        return DisableReason::COMMAND_DISABLED;
    }
    if (joint_inhibited())
    {
        return DisableReason::GATE_LOCKED;
    }
    if (joint_faulted())
    {
        return DisableReason::JOINT_FAULT;
    }
    for (const device::Joint *joint : joints_)
    {
        if (!joint->available())
        {
            return DisableReason::JOINT_UNAVAILABLE;
        }
    }
    return DisableReason::NONE;
}

template <typename DriveType>
void BasicChassis<DriveType>::require_rearm() noexcept
{
    if (!rearm_required_)
    {
        rearm_required_ = true;
        rearm_baseline_ = arm_sequence_;
        rearm_baseline_known_ = has_arm_sequence_;
    }
}

template <typename DriveType>
bool BasicChassis<DriveType>::joint_faulted() const noexcept
{
    return joint_fault_mask() != 0U;
}

template <typename DriveType>
std::uint32_t BasicChassis<DriveType>::joint_fault_mask() const noexcept
{
    static_assert(JOINT_COUNT <= 32U, "按位记关节故障");
    std::uint32_t mask{0U};
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        const device::JointState &state = joints_[index]->state();
        if (!state.online || !state.feedback_valid || state.fault)
        {
            mask |= 1U << index;
        }
    }
    return mask;
}

template <typename DriveType>
std::uint32_t BasicChassis<DriveType>::manual_active_mask() const noexcept
{
    // 力矩模式、目标 0 的关节不用动；转速、位置模式要闭环，目标 0 也要反馈
    std::uint32_t mask{0U};
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        if (applied_.mode[index] != static_cast<std::uint32_t>(Mode::TORQUE) || applied_.target[index] != 0.0F)
        {
            mask |= 1U << index;
        }
    }
    return mask;
}

template <typename DriveType>
bool BasicChassis<DriveType>::joint_inhibited() const noexcept
{
    for (const device::Joint *joint : joints_)
    {
        if (joint->inhibited())
        {
            return true;
        }
    }
    return false;
}

template <typename DriveType>
void BasicChassis<DriveType>::stop(const DisableReason reason) noexcept
{
    if (phase_ == Phase::ALIGN || phase_ == Phase::RUN)
    {
        vehicle_.stop_reason = reason;
        // 出力中自己出的故障：故障消失后不自己恢复。指令、安全门那几类由仲裁与安全门管重新确认
        const bool self_fault = reason == DisableReason::JOINT_FAULT || reason == DisableReason::JOINT_UNAVAILABLE ||
                                reason == DisableReason::DRIVE_FAILED || reason == DisableReason::OUTPUT_FAILED;
        if (self_fault)
        {
            require_rearm();
        }
    }
    phase_ = Phase::DISABLED;
    disable_joints();
    drive_.reset();
    steer_reference_valid_ = false;
    vehicle_.reason = reason;
    // 不出力时，报告里不留上一拍的整车量
    vehicle_.yaw_joint_rad = 0.0F;
    vehicle_.target = kinematics::ChassisVelocity{};
    vehicle_.command = kinematics::ChassisVelocity{};
    vehicle_.steer_error_rad = {};
    vehicle_.wheel_rad_per_second = {};
    capture_vx_ = 0.0F;
    capture_vy_ = 0.0F;
    capture_wz_ = 0.0F;
    for (AxisReport &axis : report_.axes)
    {
        axis.status = AxisStatus::DISABLED;
    }
}

template <typename DriveType>
void BasicChassis<DriveType>::update_odometry() noexcept
{
    bool valid = true;
    for (const device::Joint *joint : joints_)
    {
        valid = valid && joint->state().feedback_valid;
    }
    kinematics::ChassisVelocity odometry{};
    if (valid)
    {
        std::array<float, WHEEL_COUNT> wheel_rates{};
        std::array<float, STEER_COUNT> steer_angles{};
        for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
        {
            wheel_rates[index] = wheels_[index]->state().velocity_rad_per_second;
        }
        if constexpr (HAS_STEER)
        {
            for (std::size_t index = 0U; index < STEER_COUNT; ++index)
            {
                steer_angles[index] = math::wrap_pi(steers_[index]->state().position_rad);
            }
        }
        if (!drive_.odometry(wheel_rates, steer_angles, odometry))
        {
            odometry = kinematics::ChassisVelocity{};
        }
    }
    report_.odometry = odometry;
}

template <typename DriveType>
bool BasicChassis<DriveType>::request_limit(const float torque_limit_newton_meter) noexcept
{
    limit_.torque_limit_newton_meter = torque_limit_newton_meter;
    ++limit_.sequence;
    return apply_limit();
}

template <typename DriveType>
bool BasicChassis<DriveType>::parameters_valid(const Parameters &parameters) const noexcept
{
    if (!std::isfinite(parameters.tunable.default_dt_seconds) || parameters.tunable.default_dt_seconds <= 0.0F ||
        parameters.tunable.default_dt_seconds >= 1.0F)
    {
        return false;
    }
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        if (!std::isfinite(parameters.maximum_torque_newton_meter[index]) ||
            parameters.maximum_torque_newton_meter[index] <= 0.0F ||
            !std::isfinite(parameters.maximum_speed_rad_per_second[index]) ||
            parameters.maximum_speed_rad_per_second[index] <= 0.0F ||
            !gains_valid(parameters.tunable.speed[index], parameters.maximum_torque_newton_meter[index]) ||
            !gains_valid(parameters.tunable.position[index], parameters.maximum_speed_rad_per_second[index]))
        {
            return false;
        }
    }
    if (!wheel_parameters_valid(parameters) || !steer_parameters_valid(parameters) ||
        !Drive::parameters_valid(parameters.tunable.drive))
    {
        return false;
    }
    // 轮速目标超过关节的最大转速时会被速度环削掉，四个轮不再按比例，车会走歪
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        if (parameters.tunable.drive.maximum_wheel_speed_mps >
            parameters.tunable.drive.wheel_radius_m * parameters.maximum_speed_rad_per_second[index])
        {
            return false;
        }
    }
    if (parameters.tunable.vehicle.enabled > 1U)
    {
        return false;
    }
    if (!Drive::vehicle_valid(parameters.tunable.vehicle))
    {
        return false;
    }
    if (parameters.tunable.vehicle.command_timeout_us == 0U || parameters.tunable.vehicle.command_timeout_us > 1000000U)
    {
        return false;
    }
    return true;
}

template <typename DriveType>
bool BasicChassis<DriveType>::command_valid(const Command &command) const noexcept
{
    if (command.enable > 1U)
    {
        return false;
    }
    if (command.enable == 0U)
    {
        return true;
    }
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        if (command.mode[index] > static_cast<std::uint32_t>(Mode::POSITION) || !std::isfinite(command.target[index]))
        {
            return false;
        }
    }
    return true;
}

template <typename DriveType>
control::PID::Config BasicChassis<DriveType>::pid_config(const Gains &gains, const float default_dt) const noexcept
{
    control::PID::Config config{};
    config.mode = control::PIDMode::POSITION;
    config.improve.integral_limit = 1U;
    config.kp = gains.kp;
    config.ki = gains.ki;
    config.kd = gains.kd;
    config.maxout = gains.output_limit;
    config.integral_limit = gains.integral_limit;
    config.default_dt = default_dt;
    return config;
}

template <typename DriveType>
bool BasicChassis<DriveType>::init_pids(const Parameters &parameters) noexcept
{
    std::array<control::PID, JOINT_COUNT> speed{};
    std::array<control::PID, JOINT_COUNT> position{};
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        if (!speed[index].init(pid_config(parameters.tunable.speed[index], parameters.tunable.default_dt_seconds)) ||
            !position[index].init(
                pid_config(parameters.tunable.position[index], parameters.tunable.default_dt_seconds)))
        {
            return false;
        }
    }
    speed_pid_ = speed;
    position_pid_ = position;
    return true;
}

template <typename DriveType>
bool BasicChassis<DriveType>::retune_pids(const Parameters &parameters) noexcept
{
    std::array<control::PID, JOINT_COUNT> speed = speed_pid_;
    std::array<control::PID, JOINT_COUNT> position = position_pid_;
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        const control::PID::Config speed_config =
            pid_config(parameters.tunable.speed[index], parameters.tunable.default_dt_seconds);
        const control::PID::Config position_config =
            pid_config(parameters.tunable.position[index], parameters.tunable.default_dt_seconds);
        if (!speed[index].set_param(speed_config.kp, speed_config.ki, speed_config.kd) ||
            !speed[index].set_i_out_max(speed_config.integral_limit) ||
            !speed[index].set_out_max(speed_config.maxout) ||
            !position[index].set_param(position_config.kp, position_config.ki, position_config.kd) ||
            !position[index].set_i_out_max(position_config.integral_limit) ||
            !position[index].set_out_max(position_config.maxout))
        {
            return false;
        }
    }
    speed_pid_ = speed;
    position_pid_ = position;
    return true;
}

template <typename DriveType>
bool BasicChassis<DriveType>::apply_parameters() noexcept
{
    // 平常每拍只比较序号，没有新的修改时不拷贝整份参数
    if (parameters_.sequence() == parameters_.applied_sequence())
    {
        return true;
    }
    // 关节限制（安全参数）沿用当前生效的那份，只换可调的这块；整块检查、整块生效。
    // 直接取进 next.tunable，栈上只放一份参数：底盘任务的栈还要给下面的 retune_pids()
    Parameters next = active_;
    if (!parameters_.take(next.tunable))
    {
        return true;
    }
    if (!parameters_valid(next) || !retune_pids(next))
    {
        parameters_.reject(active_.tunable);
        return false;
    }
    // 换控制律的那个关节：两种控制律的状态都清掉，新的那个从测量开始
    for (std::size_t wheel = 0U; wheel < WHEEL_COUNT; ++wheel)
    {
        if (next.tunable.wheel[wheel].law != active_.tunable.wheel[wheel].law)
        {
            reset_loops(wheel);
        }
    }
    if constexpr (HAS_STEER)
    {
        for (std::size_t steer = 0U; steer < STEER_COUNT; ++steer)
        {
            if (next.tunable.steer[steer].law != active_.tunable.steer[steer].law)
            {
                reset_loops(WHEEL_COUNT + steer);
            }
        }
    }
    (void)tune_observers(next); // parameters_valid() 已经用同样的参数试过
    active_ = next;
    (void)drive_.retune(active_.tunable.drive);
    parameters_.accept();
    return true;
}

template <typename DriveType>
bool BasicChassis<DriveType>::apply_limit() noexcept
{
    if (limit_.sequence == limit_.applied_sequence)
    {
        return true;
    }
    const std::uint32_t sequence = limit_.sequence;
    limit_.applied_sequence = sequence;
    const float value = limit_.torque_limit_newton_meter;
    if (!std::isfinite(value) || value <= 0.0F)
    {
        ++limit_.rejected_count;
        return false;
    }
    torque_limit_newton_meter_ = value;
    return true;
}

template <typename DriveType>
void BasicChassis<DriveType>::disable_joints() noexcept
{
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        joints_[index]->disable();
        reset_loops(index);
    }
}

template <typename DriveType>
void BasicChassis<DriveType>::record(const hal::os::Microseconds now) noexcept
{
    CaptureSample sample{};
    sample.time_us = now;
    sample.phase = static_cast<std::uint32_t>(report_.phase);
    sample.vx = capture_vx_;
    sample.vy = capture_vy_;
    sample.wz = capture_wz_;
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        sample.target[index] = report_.axes[index].target;
        sample.position[index] = report_.axes[index].position_rad;
        sample.velocity[index] = report_.axes[index].velocity_rad_per_second;
        sample.output[index] = report_.axes[index].output_newton_meter;
    }
    for (std::size_t wheel = 0U; wheel < WHEEL_COUNT; ++wheel)
    {
        sample.wheel_disturbance[wheel] = report_.axes[wheel].disturbance;
    }
    if constexpr (HAS_STEER)
    {
        for (std::size_t steer = 0U; steer < STEER_COUNT; ++steer)
        {
            sample.steer_disturbance[steer] = report_.axes[WHEEL_COUNT + steer].disturbance;
        }
    }
    capture_.push(sample);
}

template <typename DriveType>
float BasicChassis<DriveType>::axis_output(const std::size_t index,
                                           const Mode mode,
                                           const float target,
                                           const float dt) noexcept
{
    const device::JointState &state = joints_[index]->state();
    const float maximum_speed = active_.maximum_speed_rad_per_second[index];
    // 每关节的力矩上限取机械/参数上限与功率钳位的较小者
    const float maximum_torque = std::fmin(active_.maximum_torque_newton_meter[index], torque_limit_newton_meter_);
    float output = 0.0F;
    switch (mode)
    {
    case Mode::TORQUE:
        output = target;
        break;
    case Mode::SPEED:
    {
        if (uses_wheel_ladrc(index))
        {
            return wheel_ladrc_output(index, math::limit(target, -maximum_speed, maximum_speed), maximum_torque, dt);
        }
        const float integral_before = speed_pid_[index].get_integral_error();
        if (!speed_pid_[index].calculate_loop(
                state.velocity_rad_per_second, math::limit(target, -maximum_speed, maximum_speed), dt))
        {
            report_.axes[index].status = AxisStatus::LOOP_FAILED;
            return 0.0F;
        }
        const float raw = speed_pid_[index].get_out();
        output = math::limit(raw, -maximum_torque, maximum_torque);
        if (output != raw)
        {
            // 被钳位削掉时回退这一拍的积分，避免积分饱和
            (void)speed_pid_[index].set_integral_error(integral_before);
        }
        break;
    }
    case Mode::POSITION:
    {
        if (uses_ladrc(index))
        {
            return ladrc_output(index, target, 0.0F, maximum_torque, dt);
        }
        if (!position_pid_[index].calculate_loop(state.position_rad, target, dt))
        {
            report_.axes[index].status = AxisStatus::LOOP_FAILED;
            return 0.0F;
        }
        const float speed_target = math::limit(position_pid_[index].get_out(), -maximum_speed, maximum_speed);
        if (uses_wheel_ladrc(index))
        {
            // 轮的位置模式（调试用）：外环仍是位置 PID，内环换成 LADRC
            return wheel_ladrc_output(index, speed_target, maximum_torque, dt);
        }
        const float integral_before = speed_pid_[index].get_integral_error();
        if (!speed_pid_[index].calculate_loop(state.velocity_rad_per_second, speed_target, dt))
        {
            report_.axes[index].status = AxisStatus::LOOP_FAILED;
            return 0.0F;
        }
        const float raw = speed_pid_[index].get_out();
        output = math::limit(raw, -maximum_torque, maximum_torque);
        if (output != raw)
        {
            (void)speed_pid_[index].set_integral_error(integral_before);
        }
        break;
    }
    default:
        report_.axes[index].status = AxisStatus::COMMAND_REJECTED;
        return 0.0F;
    }
    return math::limit(output, -maximum_torque, maximum_torque);
}

template <typename DriveType>
float BasicChassis<DriveType>::steer_output(const std::size_t index,
                                            const float target_rad,
                                            const float error_rad,
                                            const float feedforward,
                                            const float dt) noexcept
{
    const device::JointState &state = joints_[index]->state();
    const float maximum_speed = active_.maximum_speed_rad_per_second[index];
    // 整车模式下舵不受功率钳位：6020 不在裁判系统的底盘输出口上
    const float maximum_torque = active_.maximum_torque_newton_meter[index];
    if (uses_ladrc(index))
    {
        return ladrc_output(index, target_rad, feedforward, maximum_torque, dt);
    }
    // 角度环只看到回绕后的误差，看不到连续角
    if (!position_pid_[index].calculate_loop(0.0F, error_rad, dt))
    {
        report_.axes[index].status = AxisStatus::LOOP_FAILED;
        return 0.0F;
    }
    const float speed_target = math::limit(position_pid_[index].get_out() + feedforward, -maximum_speed, maximum_speed);
    const float integral_before = speed_pid_[index].get_integral_error();
    if (!speed_pid_[index].calculate_loop(state.velocity_rad_per_second, speed_target, dt))
    {
        report_.axes[index].status = AxisStatus::LOOP_FAILED;
        return 0.0F;
    }
    const float raw = speed_pid_[index].get_out();
    const float output = math::limit(raw, -maximum_torque, maximum_torque);
    if (output != raw)
    {
        (void)speed_pid_[index].set_integral_error(integral_before);
    }
    return output;
}

template <typename DriveType>
float BasicChassis<DriveType>::ladrc_output(const std::size_t index,
                                            const float target_rad,
                                            const float rate_reference,
                                            const float maximum_torque,
                                            const float dt) noexcept
{
    if constexpr (HAS_STEER)
    {
        const std::size_t steer = index - WHEEL_COUNT;
        const SteerLadrc &p = active_.tunable.steer[steer];
        estimate::Eso<2> &observer = steer_eso_[steer];
        // 舵无限旋转：测量在估计值附近展开，目标按回绕后的误差走最近的方向
        const float estimate_angle = observer.state(0U);
        const float measured = estimate_angle + math::wrap_pi(joints_[index]->state().position_rad - estimate_angle);
        if (!std::isfinite(target_rad) || !std::isfinite(rate_reference) ||
            !observer.update(measured, steer_input_[steer], dt))
        {
            report_.axes[index].status = AxisStatus::LOOP_FAILED;
            reset_loops(index);
            return 0.0F;
        }
        const float error = math::wrap_pi(target_rad - observer.state(0U));
        const float bandwidth = p.control_bandwidth;
        const float acceleration =
            bandwidth * bandwidth * error + 2.0F * bandwidth * (rate_reference - observer.state(1U));
        const float compensation = math::limit(
            p.compensation_gain * observer.disturbance() / p.input_gain, -p.compensation_limit, p.compensation_limit);
        const float friction = p.friction_newton_meter * std::tanh(rate_reference / p.friction_speed);
        // 输出上限与 PID 相同（速度环的输出上限）：切换控制律不改舵能出的力矩
        const float limit = std::fmin(maximum_torque, active_.tunable.speed[index].output_limit);
        const float output = math::limit(acceleration / p.input_gain - compensation + friction, -limit, limit);
        // 摩擦前馈那一份不送进 ESO：ESO 只看模型以外的部分，换向时不用等它收敛
        steer_input_[steer] = output - friction;
        steer_disturbance_[steer] = observer.disturbance();
        report_.axes[index].disturbance = steer_disturbance_[steer];
        return output;
    }
    else
    {
        static_cast<void>(index);
        static_cast<void>(target_rad);
        static_cast<void>(rate_reference);
        static_cast<void>(maximum_torque);
        static_cast<void>(dt);
        return 0.0F;
    }
}

template <typename DriveType>
float BasicChassis<DriveType>::wheel_ladrc_output(const std::size_t index,
                                                  const float rate_reference,
                                                  const float maximum_torque,
                                                  const float dt) noexcept
{
    const WheelLadrc &p = active_.tunable.wheel[index];
    estimate::Eso<1> &observer = wheel_eso_[index];
    if (!std::isfinite(rate_reference) ||
        !observer.update(joints_[index]->state().velocity_rad_per_second, wheel_input_[index], dt))
    {
        report_.axes[index].status = AxisStatus::LOOP_FAILED;
        reset_loops(index);
        return 0.0F;
    }
    const float feedforward = p.viscous_newton_meter_second * rate_reference +
                              p.friction_newton_meter * std::tanh(rate_reference / p.friction_speed);
    const float correction_limit = std::fmax(p.correction_floor, p.correction_ratio * std::fabs(feedforward));
    const float correction = math::limit(
        (p.control_bandwidth * (rate_reference - observer.state(0U)) - p.compensation_gain * observer.disturbance()) /
            p.input_gain,
        -correction_limit,
        correction_limit);
    // 输出上限与 PID 相同（速度环的输出上限）：切换控制律不改轮能出的力矩
    const float limit = std::fmin(maximum_torque, active_.tunable.speed[index].output_limit);
    const float output = math::limit(feedforward + correction, -limit, limit);
    // 前馈抵消的是摩擦，不送进 ESO：ESO 只看前馈以外的部分，f̂ 是前馈没抵消掉的残余
    wheel_input_[index] = output - feedforward;
    report_.axes[index].disturbance = observer.disturbance();
    return output;
}

template <typename DriveType>
bool BasicChassis<DriveType>::wheel_parameters_valid(const Parameters &parameters) const noexcept
{
    for (std::size_t wheel = 0U; wheel < WHEEL_COUNT; ++wheel)
    {
        const WheelLadrc &p = parameters.tunable.wheel[wheel];
        const float maximum = parameters.maximum_torque_newton_meter[wheel];
        if (p.law > static_cast<std::uint32_t>(WheelLaw::LADRC))
        {
            return false;
        }
        // 用 PID 的轮不看 LADRC 参数（可以全是 0）；切到 LADRC 时整块重新检查
        estimate::Eso<1> trial{};
        if (p.law == static_cast<std::uint32_t>(WheelLaw::LADRC) &&
            (!trial.init({p.observer_bandwidth, p.input_gain, parameters.tunable.default_dt_seconds}) ||
             !std::isfinite(p.control_bandwidth) || p.control_bandwidth <= 0.0F ||
             !std::isfinite(p.compensation_gain) || p.compensation_gain < 0.0F || p.compensation_gain > 1.0F ||
             !std::isfinite(p.correction_floor) || p.correction_floor < 0.0F || p.correction_floor > maximum ||
             !std::isfinite(p.correction_ratio) || p.correction_ratio < 0.0F || p.correction_ratio > 1.0F ||
             !std::isfinite(p.viscous_newton_meter_second) || p.viscous_newton_meter_second < 0.0F ||
             !std::isfinite(p.friction_newton_meter) || p.friction_newton_meter < 0.0F ||
             p.friction_newton_meter > maximum || !std::isfinite(p.friction_speed) || p.friction_speed <= 0.0F))
        {
            return false;
        }
    }
    return true;
}

template <typename DriveType>
bool BasicChassis<DriveType>::steer_parameters_valid(const Parameters &parameters) const noexcept
{
    if constexpr (HAS_STEER)
    {
        for (std::size_t steer = 0U; steer < STEER_COUNT; ++steer)
        {
            const SteerLadrc &p = parameters.tunable.steer[steer];
            const float maximum = parameters.maximum_torque_newton_meter[WHEEL_COUNT + steer];
            if (p.law > static_cast<std::uint32_t>(SteerLaw::LADRC))
            {
                return false;
            }
            // 用 PID 的舵不看 LADRC 参数（可以全是 0）；切到 LADRC 时整块重新检查。
            // ESO 自己检查 ω₀、b₀ 与 ω₀·dt：拿一个副本试一次
            estimate::Eso<2> trial{};
            if (p.law == static_cast<std::uint32_t>(SteerLaw::LADRC) &&
                (!trial.init({p.observer_bandwidth, p.input_gain, parameters.tunable.default_dt_seconds}) ||
                 !std::isfinite(p.control_bandwidth) || p.control_bandwidth <= 0.0F ||
                 !std::isfinite(p.compensation_gain) || p.compensation_gain < 0.0F || p.compensation_gain > 1.0F ||
                 !std::isfinite(p.compensation_limit) || p.compensation_limit < 0.0F ||
                 p.compensation_limit > maximum || !std::isfinite(p.friction_newton_meter) ||
                 p.friction_newton_meter < 0.0F || p.friction_newton_meter > maximum ||
                 !std::isfinite(p.friction_speed) || p.friction_speed <= 0.0F))
            {
                return false;
            }
        }
    }
    else
    {
        static_cast<void>(parameters);
    }
    return true;
}

template <typename DriveType>
bool BasicChassis<DriveType>::tune_observers(const Parameters &parameters) noexcept
{
    for (std::size_t wheel = 0U; wheel < WHEEL_COUNT; ++wheel)
    {
        const WheelLadrc &p = parameters.tunable.wheel[wheel];
        if (p.law == static_cast<std::uint32_t>(WheelLaw::LADRC) &&
            !wheel_eso_[wheel].init({p.observer_bandwidth, p.input_gain, parameters.tunable.default_dt_seconds}))
        {
            return false;
        }
    }
    if constexpr (HAS_STEER)
    {
        // 只换增益、不动状态（Eso::init 的约定）：在线调参时舵不会一抖。用 PID 的舵不配置 ESO
        for (std::size_t steer = 0U; steer < STEER_COUNT; ++steer)
        {
            const SteerLadrc &p = parameters.tunable.steer[steer];
            if (p.law == static_cast<std::uint32_t>(SteerLaw::LADRC) &&
                !steer_eso_[steer].init({p.observer_bandwidth, p.input_gain, parameters.tunable.default_dt_seconds}))
            {
                return false;
            }
        }
    }
    else
    {
        static_cast<void>(parameters);
    }
    return true;
}

template <typename DriveType>
void BasicChassis<DriveType>::reset_loops(const std::size_t index) noexcept
{
    speed_pid_[index].reset();
    position_pid_[index].reset();
    if (index < WHEEL_COUNT)
    {
        wheel_eso_[index].reset();
        wheel_input_[index] = 0.0F;
    }
    if constexpr (HAS_STEER)
    {
        if (index >= WHEEL_COUNT)
        {
            const std::size_t steer = index - WHEEL_COUNT;
            steer_eso_[steer].reset();
            steer_input_[steer] = 0.0F;
            steer_disturbance_[steer] = 0.0F;
        }
    }
}

template <typename DriveType>
bool BasicChassis<DriveType>::uses_ladrc(const std::size_t index) const noexcept
{
    if constexpr (HAS_STEER)
    {
        return index >= WHEEL_COUNT &&
               active_.tunable.steer[index - WHEEL_COUNT].law == static_cast<std::uint32_t>(SteerLaw::LADRC);
    }
    else
    {
        static_cast<void>(index);
        return false;
    }
}

template <typename DriveType>
bool BasicChassis<DriveType>::uses_wheel_ladrc(const std::size_t index) const noexcept
{
    return index < WHEEL_COUNT && active_.tunable.wheel[index].law == static_cast<std::uint32_t>(WheelLaw::LADRC);
}

template class BasicChassis<SwerveDrive>;
template class BasicChassis<OmniDrive>;

} // namespace chassis

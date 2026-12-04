#include "chassis/chassis.hpp"

#include "utils/math/basic_math.hpp"

#include <cmath>

namespace chassis
{

namespace
{

constexpr float HALF_PI{1.57079632679F};

bool gains_valid(const Chassis::Gains &gains, float maximum_output) noexcept
{
    return std::isfinite(gains.kp) && std::isfinite(gains.ki) && std::isfinite(gains.kd) &&
           std::isfinite(gains.integral_limit) && std::isfinite(gains.output_limit) && gains.kp >= 0.0F &&
           gains.ki >= 0.0F && gains.kd >= 0.0F && gains.integral_limit >= 0.0F && gains.output_limit > 0.0F &&
           gains.output_limit <= maximum_output;
}

} // namespace

device::Joint *Chassis::joint_at(const std::size_t index) const noexcept
{
    return index < WHEEL_COUNT ? wheels_[index] : steers_[index - WHEEL_COUNT];
}

bool Chassis::init(const Config &config) noexcept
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
    for (std::size_t index = 0U; index < STEER_COUNT; ++index)
    {
        if (config.steers[index] == nullptr)
        {
            return false;
        }
        joints_[WHEEL_COUNT + index] = config.steers[index];
    }
    if (!parameters_valid(config.parameters) || !init_pids(config.parameters) || !drive_.init(config.parameters.drive))
    {
        return false;
    }
    wheels_ = config.wheels;
    steers_ = config.steers;
    parameters_ = config.parameters;
    command_ = Command{};
    applied_ = Command{};
    tuning_ = Tuning{};
    tuning_.parameters = config.parameters;
    limit_ = Limit{};
    torque_limit_newton_meter_ = limit_.torque_limit_newton_meter;
    report_ = Report{};
    axes_ = {};
    applied_sequence_ = 0U;
    applied_mode_ = {};
    capture_ = Capture{};
    capture_buffer_ = config.capture_buffer;
    capture_capacity_ = config.capture_buffer != nullptr ? config.capture_capacity : 0U;
    capture_skip_ = 0U;
    capture_vx_ = 0.0F;
    capture_vy_ = 0.0F;
    capture_wz_ = 0.0F;
    command_message_ = topics::command::Chassis{};
    command_received_us_ = 0U;
    has_command_ = false;
    phase_ = Phase::DISABLED;
    steer_reference_ = {};
    steer_reference_valid_ = false;
    align_start_us_ = 0U;
    vehicle_ = VehicleReport{};
    enabled_ = false;
    last_step_us_ = 0U;
    initialized_ = true;
    return true;
}

void Chassis::step(const hal::os::Microseconds now) noexcept
{
    if (!initialized_)
    {
        return;
    }

    const std::int32_t delta = static_cast<std::int32_t>(now - last_step_us_);
    const float dt =
        (delta > 0 && delta < 10000) ? static_cast<float>(delta) * 1.0e-6F : parameters_.default_dt_seconds;
    last_step_us_ = now;

    (void)apply_tuning();
    (void)apply_limit();
    report_.torque_limit_newton_meter = torque_limit_newton_meter_;

    // 手动指令：sequence 变了就整条检查、合格才生效（调试器写）
    if (command_.sequence != applied_sequence_)
    {
        applied_sequence_ = command_.sequence;
        if (command_valid(command_))
        {
            applied_ = command_;
            report_.applied_sequence = command_.sequence;
            for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
            {
                if (applied_.mode[index] != applied_mode_[index])
                {
                    speed_pid_[index].reset();
                    position_pid_[index].reset();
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
        command_received_us_ = now;
        has_command_ = true;
        vehicle_.mode = message.mode;
        ++vehicle_.commands;
    }

    // 每个关节的测量：反馈计数与这一份反馈的物理量，出力在下面按模式算
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        device::Joint &joint = *joint_at(index);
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

void Chassis::request_command(const Command &command) noexcept
{
    command_ = command;
}

void Chassis::manual_step(const float dt) noexcept
{
    if (phase_ != Phase::MANUAL)
    {
        // 刚进手动：复位全部 PID；从 ALIGN/RUN 进来的记下原因
        for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
        {
            speed_pid_[index].reset();
            position_pid_[index].reset();
        }
        if (phase_ == Phase::ALIGN || phase_ == Phase::RUN)
        {
            vehicle_.stop_reason = DisableReason::MANUAL;
        }
        phase_ = Phase::MANUAL;
    }
    enabled_ = true;
    vehicle_.reason = DisableReason::MANUAL;
    capture_vx_ = 0.0F;
    capture_vy_ = 0.0F;
    capture_wz_ = 0.0F;

    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        device::Joint &joint = *joint_at(index);
        const device::JointState &state = joint.state();
        AxisReport &axis = report_.axes[index];

        axis.mode = static_cast<Mode>(applied_.mode[index]);
        axis.target = applied_.target[index];
        axis.output_newton_meter = 0.0F;

        if (!state.feedback_valid || !state.online)
        {
            axis.status = AxisStatus::FEEDBACK_INVALID;
            speed_pid_[index].reset();
            position_pid_[index].reset();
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

void Chassis::vehicle_step(const hal::os::Microseconds now, const float dt) noexcept
{
    // 刚离开手动：先撤销全部出力，这一拍接着按整车模式的判断走
    if (phase_ == Phase::MANUAL)
    {
        device::disable_all(joints_.data(), JOINT_COUNT);
        phase_ = Phase::DISABLED;
    }
    enabled_ = false;
    capture_vx_ = 0.0F;
    capture_vy_ = 0.0F;
    capture_wz_ = 0.0F;

    vehicle_.command_age_us = has_command_ ? static_cast<hal::os::Microseconds>(now - command_received_us_) : 0U;
    const DisableReason blocked = blocked_reason(now);
    if (blocked != DisableReason::NONE)
    {
        stop(blocked);
        return;
    }

    // 要从 DISABLED 进 ALIGN：斜坡清零，舵参考用实测角初始化，之后一律用上一拍的目标
    const bool entering = phase_ == Phase::DISABLED;
    if (entering)
    {
        drive_.reset();
        for (std::size_t index = 0U; index < STEER_COUNT; ++index)
        {
            steer_reference_[index] = math::wrap_pi(steers_[index]->state().position_rad);
        }
        steer_reference_valid_ = false;
    }

    Drive::Input input{};
    input.mode = command_message_.mode;
    input.vx = command_message_.vx;
    input.vy = command_message_.vy;
    input.wz = command_message_.wz;
    input.yaw_joint_rad = command_message_.yaw_joint_rad;
    input.yaw_joint_rate = command_message_.yaw_joint_rate;
    // 指令里的时刻是链路任务的，可能比本轮的 now 晚：有符号差，负的按 0
    const std::int32_t age = static_cast<std::int32_t>(now - command_message_.timestamp_us);
    input.age_us = age > 0 ? static_cast<hal::os::Microseconds>(age) : 0U;

    Drive::Output output{};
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
            speed_pid_[index].reset();
            position_pid_[index].reset();
        }
        phase_ = Phase::ALIGN;
        align_start_us_ = now;
        ++vehicle_.enable_count;
    }

    std::array<float, STEER_COUNT> steer_target{};
    for (std::size_t index = 0U; index < STEER_COUNT; ++index)
    {
        steer_target[index] = math::wrap_pi(output.modules[index].steer_rad);
        const float measured = math::wrap_pi(steers_[index]->state().position_rad);
        vehicle_.steer_error_rad[index] = math::wrap_pi(steer_target[index] - measured);
    }

    if (phase_ == Phase::ALIGN)
    {
        bool aligned = true;
        for (const float error : vehicle_.steer_error_rad)
        {
            aligned = aligned && std::fabs(error) <= parameters_.vehicle.align_tolerance_rad;
        }
        if (aligned)
        {
            phase_ = Phase::RUN;
            vehicle_.align_duration_us = now - align_start_us_;
        }
    }

    bool failed = false;
    for (std::size_t index = 0U; index < STEER_COUNT; ++index)
    {
        const std::size_t joint_index = WHEEL_COUNT + index;
        // 舵速前馈：一拍要转的目标差太大就当跳变，不给前馈（免得冲一下）
        float feedforward = 0.0F;
        if (steer_reference_valid_)
        {
            const float difference = math::wrap_pi(steer_target[index] - steer_reference_[index]);
            if (std::fabs(difference) <= parameters_.maximum_speed_rad_per_second[joint_index] * dt)
            {
                feedforward = parameters_.vehicle.steer_rate_feedforward * difference / dt;
            }
        }
        AxisReport &axis = report_.axes[joint_index];
        axis.mode = Mode::POSITION;
        axis.target = steer_target[index];
        axis.status = AxisStatus::ACTIVE;
        const float torque = steer_output(joint_index, vehicle_.steer_error_rad[index], feedforward, dt);
        axis.output_newton_meter = torque;
        if (!steers_[index]->set_torque(torque))
        {
            failed = true;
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
            // 对位时轮不出力
            speed_pid_[index].reset();
        }
        else
        {
            // 舵没转到位时少推歪：轮速目标乘 max(0, cos 舵误差)
            const float cosine = std::cos(vehicle_.steer_error_rad[index]);
            target = output.wheel_rad_per_second[index] * (cosine > 0.0F ? cosine : 0.0F);
            torque = axis_output(index, Mode::SPEED, target, dt);
        }
        axis.target = target;
        axis.output_newton_meter = torque;
        if (!wheels_[index]->set_torque(torque))
        {
            failed = true;
        }
    }

    for (std::size_t index = 0U; index < STEER_COUNT; ++index)
    {
        steer_reference_[index] = steer_target[index];
    }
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

Chassis::DisableReason Chassis::blocked_reason(const hal::os::Microseconds now) const noexcept
{
    if (parameters_.vehicle.enabled == 0U)
    {
        return DisableReason::VEHICLE_OFF;
    }
    if (!has_command_)
    {
        return DisableReason::NO_COMMAND;
    }
    if (hal::os::has_elapsed(command_received_us_, parameters_.vehicle.command_timeout_us, now))
    {
        return DisableReason::COMMAND_TIMEOUT;
    }
    if (command_message_.mode == topics::command::ChassisMode::DISABLED)
    {
        return DisableReason::COMMAND_DISABLED;
    }
    for (const device::Joint *joint : joints_)
    {
        if (joint->inhibited())
        {
            return DisableReason::GATE_LOCKED;
        }
    }
    for (const device::Joint *joint : joints_)
    {
        const device::JointState &state = joint->state();
        if (!state.online || !state.feedback_valid || state.fault)
        {
            return DisableReason::JOINT_FAULT;
        }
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

void Chassis::stop(const DisableReason reason) noexcept
{
    if (phase_ == Phase::ALIGN || phase_ == Phase::RUN)
    {
        vehicle_.stop_reason = reason;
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

void Chassis::update_odometry() noexcept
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
        for (std::size_t index = 0U; index < STEER_COUNT; ++index)
        {
            steer_angles[index] = math::wrap_pi(steers_[index]->state().position_rad);
        }
        if (!drive_.odometry(wheel_rates, steer_angles, odometry))
        {
            odometry = kinematics::ChassisVelocity{};
        }
    }
    report_.odometry = odometry;
}

void Chassis::request_capture(const std::uint32_t count, const std::uint32_t decimation) noexcept
{
    // 没有存储时请求无效：免得调试器写了一个不会生效的数
    capture_.decimation = decimation;
    capture_.request = capture_capacity_ != 0U ? count : 0U;
}

bool Chassis::request_tuning(const Parameters &parameters) noexcept
{
    tuning_.parameters = parameters;
    ++tuning_.sequence;
    return apply_tuning();
}

bool Chassis::request_limit(const float torque_limit_newton_meter) noexcept
{
    limit_.torque_limit_newton_meter = torque_limit_newton_meter;
    ++limit_.sequence;
    return apply_limit();
}

bool Chassis::parameters_valid(const Parameters &parameters) const noexcept
{
    if (!std::isfinite(parameters.default_dt_seconds) || parameters.default_dt_seconds <= 0.0F ||
        parameters.default_dt_seconds >= 1.0F)
    {
        return false;
    }
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        if (!std::isfinite(parameters.maximum_torque_newton_meter[index]) ||
            parameters.maximum_torque_newton_meter[index] <= 0.0F ||
            !std::isfinite(parameters.maximum_speed_rad_per_second[index]) ||
            parameters.maximum_speed_rad_per_second[index] <= 0.0F ||
            !gains_valid(parameters.speed[index], parameters.maximum_torque_newton_meter[index]) ||
            !gains_valid(parameters.position[index], parameters.maximum_speed_rad_per_second[index]))
        {
            return false;
        }
    }
    if (!Drive::parameters_valid(parameters.drive))
    {
        return false;
    }
    // 轮速目标超过关节的最大转速时会被速度环削掉，四个轮不再按比例，车会走歪
    for (std::size_t index = 0U; index < WHEEL_COUNT; ++index)
    {
        if (parameters.drive.maximum_wheel_speed_mps >
            parameters.drive.wheel_radius_m * parameters.maximum_speed_rad_per_second[index])
        {
            return false;
        }
    }
    if (parameters.vehicle.enabled > 1U)
    {
        return false;
    }
    if (!std::isfinite(parameters.vehicle.align_tolerance_rad) || parameters.vehicle.align_tolerance_rad <= 0.0F ||
        parameters.vehicle.align_tolerance_rad > HALF_PI)
    {
        return false;
    }
    if (!std::isfinite(parameters.vehicle.steer_rate_feedforward) || parameters.vehicle.steer_rate_feedforward < 0.0F ||
        parameters.vehicle.steer_rate_feedforward > 2.0F)
    {
        return false;
    }
    if (parameters.vehicle.command_timeout_us == 0U || parameters.vehicle.command_timeout_us > 1000000U)
    {
        return false;
    }
    return true;
}

bool Chassis::command_valid(const Command &command) const noexcept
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

control::PID::Config Chassis::pid_config(const Gains &gains, const float default_dt) const noexcept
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

bool Chassis::init_pids(const Parameters &parameters) noexcept
{
    std::array<control::PID, JOINT_COUNT> speed{};
    std::array<control::PID, JOINT_COUNT> position{};
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        if (!speed[index].init(pid_config(parameters.speed[index], parameters.default_dt_seconds)) ||
            !position[index].init(pid_config(parameters.position[index], parameters.default_dt_seconds)))
        {
            return false;
        }
    }
    speed_pid_ = speed;
    position_pid_ = position;
    return true;
}

bool Chassis::retune_pids(const Parameters &parameters) noexcept
{
    std::array<control::PID, JOINT_COUNT> speed = speed_pid_;
    std::array<control::PID, JOINT_COUNT> position = position_pid_;
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        const control::PID::Config speed_config = pid_config(parameters.speed[index], parameters.default_dt_seconds);
        const control::PID::Config position_config =
            pid_config(parameters.position[index], parameters.default_dt_seconds);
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

bool Chassis::apply_tuning() noexcept
{
    if (tuning_.sequence == tuning_.applied_sequence)
    {
        return true;
    }
    const std::uint32_t sequence = tuning_.sequence;
    if (!parameters_valid(tuning_.parameters) || !retune_pids(tuning_.parameters))
    {
        tuning_.applied_sequence = sequence;
        ++tuning_.rejected_count;
        return false;
    }
    parameters_ = tuning_.parameters;
    (void)drive_.retune(parameters_.drive);
    tuning_.applied_sequence = sequence;
    return true;
}

bool Chassis::apply_limit() noexcept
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

void Chassis::disable_joints() noexcept
{
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        joint_at(index)->disable();
        speed_pid_[index].reset();
        position_pid_[index].reset();
    }
}

void Chassis::record(const hal::os::Microseconds now) noexcept
{
    if (capture_buffer_ == nullptr || capture_capacity_ == 0U)
    {
        return;
    }
    // request 只读一次：开始录时自己清零，调试器再写就是下一段
    const std::uint32_t requested = capture_.request;
    if (requested != 0U)
    {
        // 开始新的一段：target 不超过容量；录到一半来了新请求就重新开始
        const std::uint32_t capacity = capture_capacity_ < static_cast<std::size_t>(0xFFFFFFFFU)
                                           ? static_cast<std::uint32_t>(capture_capacity_)
                                           : 0xFFFFFFFFU;
        const std::uint32_t decimation = capture_.decimation;
        capture_.target = requested < capacity ? requested : capacity;
        capture_.count = 0U;
        capture_.every = decimation > 1U ? decimation : 1U;
        capture_skip_ = 0U;
        ++capture_.sequence;
        capture_.request = 0U;
    }
    if (capture_.count >= capture_.target)
    {
        return;
    }
    if (capture_skip_ > 0U)
    {
        --capture_skip_;
        return;
    }
    capture_skip_ = capture_.every - 1U;

    CaptureSample &sample = capture_buffer_[capture_.count];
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
    ++capture_.count;
}

float Chassis::axis_output(const std::size_t index, const Mode mode, const float target, const float dt) noexcept
{
    const device::JointState &state = joint_at(index)->state();
    const float maximum_speed = parameters_.maximum_speed_rad_per_second[index];
    // 每关节的力矩上限取机械/参数上限与功率钳位的较小者
    const float maximum_torque = std::fmin(parameters_.maximum_torque_newton_meter[index], torque_limit_newton_meter_);
    float output = 0.0F;
    switch (mode)
    {
    case Mode::TORQUE:
        output = target;
        break;
    case Mode::SPEED:
    {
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
        if (!position_pid_[index].calculate_loop(state.position_rad, target, dt))
        {
            report_.axes[index].status = AxisStatus::LOOP_FAILED;
            return 0.0F;
        }
        const float speed_target = math::limit(position_pid_[index].get_out(), -maximum_speed, maximum_speed);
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

float Chassis::steer_output(const std::size_t index,
                            const float error_rad,
                            const float feedforward,
                            const float dt) noexcept
{
    const device::JointState &state = joint_at(index)->state();
    const float maximum_speed = parameters_.maximum_speed_rad_per_second[index];
    // 整车模式下舵不受功率钳位：6020 不在裁判系统的底盘输出口上
    const float maximum_torque = parameters_.maximum_torque_newton_meter[index];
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

} // namespace chassis

#include "chassis/chassis.hpp"

#include "utils/math/basic_math.hpp"

#include <cmath>

namespace chassis
{

namespace
{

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
    }
    for (std::size_t index = 0U; index < STEER_COUNT; ++index)
    {
        if (config.steers[index] == nullptr)
        {
            return false;
        }
    }
    if (!parameters_valid(config.parameters) || !init_pids(config.parameters))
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

    const bool enabled = applied_.enable != 0U;
    if (enabled && !enabled_)
    {
        for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
        {
            speed_pid_[index].reset();
            position_pid_[index].reset();
        }
    }
    enabled_ = enabled;
    report_.phase = enabled ? Phase::MANUAL : Phase::DISABLED;
    if (!enabled)
    {
        disable_joints();
    }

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
        axis.mode = static_cast<Mode>(applied_.mode[index]);
        axis.target = applied_.target[index];
        axis.output_newton_meter = 0.0F;

        if (!enabled)
        {
            axis.status = AxisStatus::DISABLED;
            continue;
        }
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
    record(now);
}

void Chassis::request_command(const Command &command) noexcept
{
    command_ = command;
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
    // 第 1 步还没有整车模式：交给逆解的速度记 0
    sample.vx = 0.0F;
    sample.vy = 0.0F;
    sample.wz = 0.0F;
    for (std::size_t index = 0U; index < JOINT_COUNT; ++index)
    {
        sample.target[index] = report_.axes[index].target;
        sample.position[index] = report_.axes[index].position_rad;
        sample.velocity[index] = report_.axes[index].velocity_rad_per_second;
        sample.output[index] = report_.axes[index].output_newton_meter;
    }
    ++capture_.count;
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

} // namespace chassis

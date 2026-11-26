#include "motor_bench/motor_bench.hpp"

#include "utils/math/basic_math.hpp"

#include <cmath>

namespace motor_bench
{

namespace
{

bool gains_valid(const MotorBench::Gains &gains, float maximum_output) noexcept
{
    return std::isfinite(gains.kp) && std::isfinite(gains.ki) && std::isfinite(gains.kd) &&
           std::isfinite(gains.integral_limit) && std::isfinite(gains.output_limit) && gains.kp >= 0.0F &&
           gains.ki >= 0.0F && gains.kd >= 0.0F && gains.integral_limit >= 0.0F && gains.output_limit > 0.0F &&
           gains.output_limit <= maximum_output;
}

} // namespace

bool MotorBench::init(const Config &config) noexcept
{
    initialized_ = false;
    if (config.joints[0] == nullptr || config.joints[1] == nullptr)
    {
        return false;
    }
    if (!parameters_valid(config.parameters) || !init_pids(config.parameters))
    {
        return false;
    }
    joints_ = config.joints;
    parameters_ = config.parameters;
    command_ = Command{};
    applied_ = Command{};
    tuning_ = Tuning{};
    tuning_.parameters = config.parameters;
    report_ = Report{};
    axes_ = {};
    applied_sequence_ = 0U;
    applied_mode_ = {};
    enabled_ = false;
    last_step_us_ = 0U;
    initialized_ = true;
    return true;
}

void MotorBench::step(const hal::os::Microseconds now) noexcept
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

    if (command_.sequence != applied_sequence_)
    {
        applied_sequence_ = command_.sequence;
        if (command_valid(command_))
        {
            applied_ = command_;
            report_.applied_sequence = command_.sequence;
            for (std::size_t index = 0U; index < AXIS_COUNT; ++index)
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
            disable_axes();
        }
    }

    const bool enabled = applied_.enable != 0U;
    if (enabled && !enabled_)
    {
        for (std::size_t index = 0U; index < AXIS_COUNT; ++index)
        {
            speed_pid_[index].reset();
            position_pid_[index].reset();
        }
    }
    enabled_ = enabled;
    if (!enabled)
    {
        disable_axes();
    }

    for (std::size_t index = 0U; index < AXIS_COUNT; ++index)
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
}

void MotorBench::request_command(const Command &command) noexcept
{
    command_ = command;
}

bool MotorBench::request_tuning(const Parameters &parameters) noexcept
{
    tuning_.parameters = parameters;
    ++tuning_.sequence;
    return apply_tuning();
}

bool MotorBench::parameters_valid(const Parameters &parameters) const noexcept
{
    return std::isfinite(parameters.maximum_torque_newton_meter) && parameters.maximum_torque_newton_meter > 0.0F &&
           std::isfinite(parameters.maximum_speed_rad_per_second) && parameters.maximum_speed_rad_per_second > 0.0F &&
           std::isfinite(parameters.default_dt_seconds) && parameters.default_dt_seconds > 0.0F &&
           parameters.default_dt_seconds < 1.0F &&
           gains_valid(parameters.speed, parameters.maximum_torque_newton_meter) &&
           gains_valid(parameters.position, parameters.maximum_speed_rad_per_second);
}

bool MotorBench::command_valid(const Command &command) const noexcept
{
    if (command.enable > 1U)
    {
        return false;
    }
    if (command.enable == 0U)
    {
        return true;
    }
    for (std::size_t index = 0U; index < AXIS_COUNT; ++index)
    {
        if (command.mode[index] > static_cast<std::uint32_t>(Mode::POSITION) || !std::isfinite(command.target[index]))
        {
            return false;
        }
    }
    return true;
}

control::PID::Config MotorBench::pid_config(const Gains &gains, const Parameters &parameters) const noexcept
{
    control::PID::Config config{};
    config.mode = control::PIDMode::POSITION;
    config.improve.integral_limit = 1U;
    config.kp = gains.kp;
    config.ki = gains.ki;
    config.kd = gains.kd;
    config.maxout = gains.output_limit;
    config.integral_limit = gains.integral_limit;
    config.default_dt = parameters.default_dt_seconds;
    return config;
}

bool MotorBench::init_pids(const Parameters &parameters) noexcept
{
    std::array<control::PID, AXIS_COUNT> speed{};
    std::array<control::PID, AXIS_COUNT> position{};
    const control::PID::Config speed_config = pid_config(parameters.speed, parameters);
    const control::PID::Config position_config = pid_config(parameters.position, parameters);
    for (std::size_t index = 0U; index < AXIS_COUNT; ++index)
    {
        if (!speed[index].init(speed_config) || !position[index].init(position_config))
        {
            return false;
        }
    }
    speed_pid_ = speed;
    position_pid_ = position;
    return true;
}

bool MotorBench::retune_pids(const Parameters &parameters) noexcept
{
    std::array<control::PID, AXIS_COUNT> speed = speed_pid_;
    std::array<control::PID, AXIS_COUNT> position = position_pid_;
    const control::PID::Config speed_config = pid_config(parameters.speed, parameters);
    const control::PID::Config position_config = pid_config(parameters.position, parameters);
    for (std::size_t index = 0U; index < AXIS_COUNT; ++index)
    {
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

bool MotorBench::apply_tuning() noexcept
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

void MotorBench::disable_axes() noexcept
{
    for (std::size_t index = 0U; index < AXIS_COUNT; ++index)
    {
        joints_[index]->disable();
        speed_pid_[index].reset();
        position_pid_[index].reset();
    }
}

float MotorBench::axis_output(const std::size_t index, const Mode mode, const float target, const float dt) noexcept
{
    const device::JointState &state = joints_[index]->state();
    float output = 0.0F;
    switch (mode)
    {
    case Mode::TORQUE:
        output = target;
        break;
    case Mode::SPEED:
        if (!speed_pid_[index].calculate_loop(state.velocity_rad_per_second,
                                              math::limit(target,
                                                          -parameters_.maximum_speed_rad_per_second,
                                                          parameters_.maximum_speed_rad_per_second),
                                              dt))
        {
            report_.axes[index].status = AxisStatus::LOOP_FAILED;
            return 0.0F;
        }
        output = speed_pid_[index].get_out();
        break;
    case Mode::POSITION:
    {
        if (!position_pid_[index].calculate_loop(state.position_rad, target, dt))
        {
            report_.axes[index].status = AxisStatus::LOOP_FAILED;
            return 0.0F;
        }
        const float speed_target = math::limit(position_pid_[index].get_out(),
                                               -parameters_.maximum_speed_rad_per_second,
                                               parameters_.maximum_speed_rad_per_second);
        if (!speed_pid_[index].calculate_loop(state.velocity_rad_per_second, speed_target, dt))
        {
            report_.axes[index].status = AxisStatus::LOOP_FAILED;
            return 0.0F;
        }
        output = speed_pid_[index].get_out();
        break;
    }
    default:
        report_.axes[index].status = AxisStatus::COMMAND_REJECTED;
        return 0.0F;
    }
    return math::limit(output, -parameters_.maximum_torque_newton_meter, parameters_.maximum_torque_newton_meter);
}

} // namespace motor_bench

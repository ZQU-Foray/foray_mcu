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
    capture_buffer_ = config.capture_capacity != 0U ? config.capture_buffer : nullptr;
    capture_capacity_ = capture_buffer_ != nullptr ? config.capture_capacity : 0U;
    capture_ = Capture{};
    capture_divider_ = 0U;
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
    record();
}

void MotorBench::request_command(const Command &command) noexcept
{
    command_ = command;
}

void MotorBench::request_capture(const std::uint32_t count) noexcept
{
    capture_.request = capture_capacity_ != 0U ? count : 0U;
}

void MotorBench::record() noexcept
{
    if (capture_buffer_ == nullptr || capture_capacity_ == 0U)
    {
        return;
    }
    const std::uint32_t requested = capture_.request;
    if (requested != 0U)
    {
        // 开始新的一段：target 不超过容量，从第一条开始，sequence 加 1 让工具认出是新的一份
        const std::uint32_t capacity = capture_capacity_ < static_cast<std::size_t>(0xFFFFFFFFU)
                                           ? static_cast<std::uint32_t>(capture_capacity_)
                                           : 0xFFFFFFFFU;
        capture_.target = requested < capacity ? requested : capacity;
        capture_.count = 0U;
        capture_.request = 0U;
        capture_divider_ = 0U;
        capture_.stats = CaptureStats{};
        ++capture_.sequence;
    }
    if (capture_.count >= capture_.target)
    {
        return;
    }
    const std::uint32_t stride = capture_.stride == 0U ? 1U : capture_.stride;
    ++capture_divider_;
    if (capture_divider_ < stride)
    {
        return;
    }
    capture_divider_ = 0U;
    const std::size_t axis = capture_.axis < AXIS_COUNT ? capture_.axis : 0U;
    const AxisReport &report = report_.axes[axis];
    CaptureSample &sample = capture_buffer_[capture_.count];
    sample.time_us = hal::os::now_us();
    sample.mode = static_cast<std::uint32_t>(report.mode);
    sample.target = report.target;
    sample.position_rad = report.position_rad;
    sample.velocity_rad_per_second = report.velocity_rad_per_second;
    sample.output_newton_meter = report.output_newton_meter;
    sample.feedback_torque_newton_meter = report.torque_newton_meter;
    sample.temperature_celsius = report.temperature_celsius;
    ++capture_.count;
    if (capture_.count == capture_.target)
    {
        compute_stats();
    }
}

void MotorBench::compute_stats() noexcept
{
    CaptureStats &stats = capture_.stats;
    const std::uint32_t count = capture_.count;
    stats = CaptureStats{};
    stats.count = count;
    if (count == 0U)
    {
        return;
    }
    float velocity_sum = 0.0F;
    float output_sum = 0.0F;
    float velocity_min = capture_buffer_[0].velocity_rad_per_second;
    float velocity_max = velocity_min;
    float position_min = capture_buffer_[0].position_rad;
    float position_max = position_min;
    for (std::uint32_t index = 0U; index < count; ++index)
    {
        const CaptureSample &sample = capture_buffer_[index];
        velocity_sum += sample.velocity_rad_per_second;
        output_sum += sample.output_newton_meter;
        velocity_min = sample.velocity_rad_per_second < velocity_min ? sample.velocity_rad_per_second : velocity_min;
        velocity_max = sample.velocity_rad_per_second > velocity_max ? sample.velocity_rad_per_second : velocity_max;
        position_min = sample.position_rad < position_min ? sample.position_rad : position_min;
        position_max = sample.position_rad > position_max ? sample.position_rad : position_max;
    }
    const float mean = velocity_sum / static_cast<float>(count);
    float variance_sum = 0.0F;
    for (std::uint32_t index = 0U; index < count; ++index)
    {
        const float difference = capture_buffer_[index].velocity_rad_per_second - mean;
        variance_sum += difference * difference;
    }
    stats.velocity_mean = mean;
    stats.velocity_std = std::sqrt(variance_sum / static_cast<float>(count));
    stats.velocity_min = velocity_min;
    stats.velocity_max = velocity_max;
    stats.output_mean = output_sum / static_cast<float>(count);
    stats.position_min = position_min;
    stats.position_max = position_max;
}

bool MotorBench::request_tuning(const Parameters &parameters) noexcept
{
    tuning_.parameters = parameters;
    ++tuning_.sequence;
    return apply_tuning();
}

bool MotorBench::parameters_valid(const Parameters &parameters) const noexcept
{
    if (!std::isfinite(parameters.default_dt_seconds) || parameters.default_dt_seconds <= 0.0F ||
        parameters.default_dt_seconds >= 1.0F)
    {
        return false;
    }
    for (std::size_t index = 0U; index < AXIS_COUNT; ++index)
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

control::PID::Config MotorBench::pid_config(const Gains &gains, const float default_dt) const noexcept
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

bool MotorBench::init_pids(const Parameters &parameters) noexcept
{
    std::array<control::PID, AXIS_COUNT> speed{};
    std::array<control::PID, AXIS_COUNT> position{};
    for (std::size_t index = 0U; index < AXIS_COUNT; ++index)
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

bool MotorBench::retune_pids(const Parameters &parameters) noexcept
{
    std::array<control::PID, AXIS_COUNT> speed = speed_pid_;
    std::array<control::PID, AXIS_COUNT> position = position_pid_;
    for (std::size_t index = 0U; index < AXIS_COUNT; ++index)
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
    const float maximum_speed = parameters_.maximum_speed_rad_per_second[index];
    const float maximum_torque = parameters_.maximum_torque_newton_meter[index];
    float output = 0.0F;
    switch (mode)
    {
    case Mode::TORQUE:
        output = target;
        break;
    case Mode::SPEED:
        if (!speed_pid_[index].calculate_loop(
                state.velocity_rad_per_second, math::limit(target, -maximum_speed, maximum_speed), dt))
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
        const float speed_target = math::limit(position_pid_[index].get_out(), -maximum_speed, maximum_speed);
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
    return math::limit(output, -maximum_torque, maximum_torque);
}

} // namespace motor_bench

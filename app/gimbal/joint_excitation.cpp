#include "gimbal/joint_excitation.hpp"

#include "utils/math/basic_math.hpp"

#include <algorithm>
#include <cmath>

namespace gimbal
{

namespace
{

constexpr float RANGE_TOLERANCE_RAD{0.05F}; // 已经停在限位边上时量化与静差不算越界

bool positive(float value) noexcept
{
    return std::isfinite(value) && value > 0.0F;
}

bool inside(const JointRange &range, float angle_rad) noexcept
{
    return angle_rad >= range.minimum_rad - RANGE_TOLERANCE_RAD && angle_rad <= range.maximum_rad + RANGE_TOLERANCE_RAD;
}

} // namespace

void JointExcitation::reset() noexcept
{
    command_ = Command{};
    active_ = Command{};
    hold_rad_.fill(0.0F);
    waited_s_ = 0.0F;
    report_ = Report{};
}

void JointExcitation::request(Command command) noexcept
{
    command.sequence = command_.sequence + 1U;
    command_ = command;
}

bool JointExcitation::valid(const Command &command, const Input &input) noexcept
{
    if (command.joint >= input.joint_count || !std::isfinite(command.amplitude) || command.amplitude == 0.0F ||
        !positive(command.period_s) || !positive(command.abort_rate) || !positive(command.abort_travel))
    {
        return false;
    }
    const float magnitude = std::fabs(command.amplitude);
    if (command.waveform == static_cast<std::uint32_t>(Waveform::TORQUE_PULSE))
    {
        // 松开时角度可能已经出了范围（零点还没标），所以脉冲不查范围，只靠角速度与行程上限
        return command.limp != 0U && magnitude <= input.torque_limit_newton_meter[command.joint] &&
               command.period_s <= MAXIMUM_PULSE_S;
    }
    if (command.waveform == static_cast<std::uint32_t>(Waveform::POSITION_SWING))
    {
        const float start = input.angle_rad[command.joint];
        const JointRange &range = input.range[command.joint];
        return command.limp == 0U && command.cycles >= 1U && command.cycles <= MAXIMUM_CYCLES &&
               command.period_s >= MINIMUM_SWING_PERIOD_S && command.period_s <= MAXIMUM_SWING_PERIOD_S &&
               magnitude < command.abort_travel && magnitude * math::PI / command.period_s < command.abort_rate &&
               inside(range, start) && inside(range, start + command.amplitude);
    }
    return false;
}

void JointExcitation::start(const Input &input) noexcept
{
    active_ = command_;
    report_.applied_sequence = command_.sequence;
    report_.joint = command_.joint;
    report_.elapsed_s = 0.0F;
    report_.peak_rate = 0.0F;
    report_.peak_travel = 0.0F;
    waited_s_ = 0.0F;
    if (command_.waveform == static_cast<std::uint32_t>(Waveform::NONE))
    {
        report_.result = Result::STOPPED;
        return;
    }
    if (!valid(command_, input))
    {
        report_.result = Result::REJECTED;
        return;
    }
    const bool pulse = command_.waveform == static_cast<std::uint32_t>(Waveform::TORQUE_PULSE);
    if (pulse ? input.pulse_blocked[command_.joint] : input.swing_blocked[command_.joint])
    {
        report_.result = Result::POSTURE_BLOCKED;
        return;
    }
    hold_rad_ = input.angle_rad;
    report_.start_rad = input.angle_rad[command_.joint];
    report_.result = Result::WAITING;
}

JointExcitation::Result JointExcitation::supervise(const Input &input) noexcept
{
    if (command_.limp != active_.limp)
    {
        return Result::STOPPED;
    }
    if (!input.chassis_disabled)
    {
        if (report_.result == Result::ACTIVE)
        {
            return Result::CHASSIS_ACTIVE;
        }
        waited_s_ += input.dt_seconds;
        return waited_s_ > CHASSIS_WAIT_S ? Result::CHASSIS_ACTIVE : Result::WAITING;
    }
    const std::size_t joint = active_.joint;
    const float rate = std::fabs(input.rate[joint]);
    const float travel = std::fabs(input.angle_rad[joint] - report_.start_rad);
    report_.peak_rate = std::max(report_.peak_rate, rate);
    report_.peak_travel = std::max(report_.peak_travel, travel);
    if (!(rate <= active_.abort_rate)) // 也接住 NaN
    {
        return Result::RATE_EXCEEDED;
    }
    const bool swing = active_.waveform == static_cast<std::uint32_t>(Waveform::POSITION_SWING);
    if (!(travel <= active_.abort_travel) || (swing && !inside(input.range[joint], input.angle_rad[joint])))
    {
        return Result::TRAVEL_EXCEEDED;
    }
    const float duration = swing ? active_.period_s * static_cast<float>(active_.cycles) : active_.period_s;
    return report_.elapsed_s >= duration ? Result::COMPLETED : Result::ACTIVE;
}

JointExcitation::Output JointExcitation::step(const Input &input) noexcept
{
    Output output{};
    if (command_.sequence != report_.applied_sequence)
    {
        start(input);
    }
    report_.limp = command_.limp;
    if (busy())
    {
        report_.result = supervise(input);
    }
    const bool active = report_.result == Result::ACTIVE;
    const std::size_t joint = active_.joint;
    if (command_.limp != 0U)
    {
        output.action = Action::LIMP;
        if (active)
        {
            output.torque_newton_meter[joint] = active_.amplitude;
        }
    }
    else if (busy())
    {
        output.action = Action::DRIVE;
        output.angle_rad = hold_rad_;
        if (active)
        {
            const float omega = 2.0F * math::PI / active_.period_s;
            // 相位先收进一圈：跑很多圈以后单精度的 cos 才不会变粗
            const float phase = omega * std::fmod(report_.elapsed_s, active_.period_s);
            output.angle_rad[joint] = hold_rad_[joint] + 0.5F * active_.amplitude * (1.0F - std::cos(phase));
            output.rate[joint] = 0.5F * active_.amplitude * omega * std::sin(phase);
        }
    }
    if (active)
    {
        report_.elapsed_s += input.dt_seconds;
    }
    return output;
}

void JointExcitation::idle() noexcept
{
    if (busy())
    {
        report_.result = Result::INTERRUPTED;
    }
    if (command_.sequence != report_.applied_sequence)
    {
        report_.applied_sequence = command_.sequence;
        report_.result =
            command_.waveform == static_cast<std::uint32_t>(Waveform::NONE) ? Result::STOPPED : Result::NOT_RUNNING;
    }
    report_.limp = command_.limp;
}

} // namespace gimbal

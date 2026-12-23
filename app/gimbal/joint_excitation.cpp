#include "gimbal/joint_excitation.hpp"

#include "utils/math/basic_math.hpp"

#include <algorithm>
#include <cmath>

namespace gimbal
{

namespace
{

constexpr float RANGE_TOLERANCE_RAD{0.05F}; // 测量值的容差：已经停在限位边上时量化与静差不算越界

bool positive(float value) noexcept
{
    return std::isfinite(value) && value > 0.0F;
}

/** 测量值在不在范围里（带容差）。 */
bool inside(const JointRange &range, float angle_rad) noexcept
{
    return angle_rad >= range.minimum_rad - RANGE_TOLERANCE_RAD && angle_rad <= range.maximum_rad + RANGE_TOLERANCE_RAD;
}

/** 目标在不在范围里：不带容差，指令不许越过范围的端点（步兵折叠的端点外就是四连杆死点）。 */
bool within(const JointRange &range, float angle_rad) noexcept
{
    return angle_rad >= range.minimum_rad && angle_rad <= range.maximum_rad;
}

/** 摆动的基点：起点的测量值收进范围。往返两端都是目标，停在端点外（容差以内）时回程不回到端点外。 */
float base_of(const JointRange &range, float start_rad) noexcept
{
    return std::min(std::max(start_rad, range.minimum_rad), range.maximum_rad);
}

bool moving(std::uint32_t waveform) noexcept
{
    return waveform == static_cast<std::uint32_t>(JointExcitation::Waveform::POSITION_SWING) ||
           waveform == static_cast<std::uint32_t>(JointExcitation::Waveform::CONSTANT_SPEED);
}

/** 波形的最高转速 / (|幅度| / 周期)。 */
float peak_factor(std::uint32_t waveform) noexcept
{
    return waveform == static_cast<std::uint32_t>(JointExcitation::Waveform::CONSTANT_SPEED)
               ? 2.0F / (1.0F - JointExcitation::RAMP_FRACTION)
               : math::PI;
}

struct Target
{
    float offset_rad; // 离起点
    float rate;
};

/** 摆动与匀速往返的目标；elapsed_s 是开始以后的时间。 */
Target waveform_target(const JointExcitation::Command &command, float elapsed_s) noexcept
{
    // 时间先收进一圈：跑很多圈以后单精度才不会变粗
    const float time = std::fmod(elapsed_s, command.period_s);
    const float amplitude = command.amplitude;
    if (command.waveform != static_cast<std::uint32_t>(JointExcitation::Waveform::CONSTANT_SPEED))
    {
        const float omega = 2.0F * math::PI / command.period_s;
        const float phase = omega * time;
        return Target{0.5F * amplitude * (1.0F - std::cos(phase)), 0.5F * amplitude * omega * std::sin(phase)};
    }
    // 每半个周期一段梯形速度：加速 ramp、匀速、减速 ramp；去程走到幅度，回程是去程倒过来
    const float half = 0.5F * command.period_s;
    const float ramp = JointExcitation::RAMP_FRACTION * half;
    const float speed = amplitude / (half - ramp);
    const bool back = time >= half;
    const float tau = back ? time - half : time;
    float offset = 0.0F;
    float rate = speed;
    if (tau < ramp)
    {
        offset = 0.5F * speed * tau * tau / ramp;
        rate = speed * tau / ramp;
    }
    else if (tau <= half - ramp)
    {
        offset = 0.5F * speed * ramp + speed * (tau - ramp);
    }
    else
    {
        const float left = half - tau;
        offset = amplitude - 0.5F * speed * left * left / ramp;
        rate = speed * left / ramp;
    }
    return back ? Target{amplitude - offset, -rate} : Target{offset, rate};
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
    if (moving(command.waveform))
    {
        const float start = input.angle_rad[command.joint];
        const JointRange &range = input.range[command.joint];
        return command.limp == 0U && command.cycles >= 1U && command.cycles <= MAXIMUM_CYCLES &&
               command.period_s >= MINIMUM_SWING_PERIOD_S && command.period_s <= MAXIMUM_SWING_PERIOD_S &&
               magnitude < command.abort_travel &&
               magnitude * peak_factor(command.waveform) / command.period_s < command.abort_rate &&
               inside(range, start) && within(range, base_of(range, start) + command.amplitude);
    }
    return false;
}

bool JointExcitation::blocked(const Command &command, const Input &input) noexcept
{
    const bool pulse = command.waveform == static_cast<std::uint32_t>(Waveform::TORQUE_PULSE);
    return pulse ? input.pulse_blocked[command.joint] : input.swing_blocked[command.joint];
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
    if (blocked(command_, input))
    {
        report_.result = Result::POSTURE_BLOCKED;
        return;
    }
    hold_rad_ = input.angle_rad;
    if (moving(command_.waveform))
    {
        hold_rad_[command_.joint] = base_of(input.range[command_.joint], input.angle_rad[command_.joint]);
    }
    report_.start_rad = input.angle_rad[command_.joint];
    report_.result = Result::WAITING;
}

JointExcitation::Result JointExcitation::supervise(const Input &input) noexcept
{
    if (command_.limp != active_.limp)
    {
        return Result::STOPPED;
    }
    const std::size_t joint = active_.joint;
    // 姿态每拍复查：开始以后姿态变了（如步兵折叠离开展开位）也停
    if (blocked(active_, input))
    {
        return Result::POSTURE_BLOCKED;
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
    const float rate = std::fabs(input.rate[joint]);
    const float travel = std::fabs(input.angle_rad[joint] - report_.start_rad);
    report_.peak_rate = std::max(report_.peak_rate, rate);
    report_.peak_travel = std::max(report_.peak_travel, travel);
    if (!(rate <= active_.abort_rate)) // 也接住 NaN
    {
        return Result::RATE_EXCEEDED;
    }
    const bool swing = moving(active_.waveform);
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
    // 在换指令前检查上一拍，避免同拍的停止、换轴或重试覆盖故障及中止点。
    if (input.coupled_lost && busy())
    {
        hold_rad_ = input.angle_rad;
        report_.result = Result::TRACKING_LOST;
    }
    if (tracking_lost())
    {
        const bool fresh = command_.sequence != report_.applied_sequence;
        report_.applied_sequence = command_.sequence;
        if (fresh && report_.limp != 0U && input.recovery_ready && command_.limp == 0U &&
            command_.waveform == static_cast<std::uint32_t>(Waveform::NONE))
        {
            report_.limp = 0U;
            report_.result = Result::STOPPED;
            return output;
        }
        // 调试器逐字段写入，limp 置位立即松开，清零本身不能恢复出力。
        if (command_.limp != 0U)
        {
            report_.limp = 1U;
        }
        output.action = report_.limp != 0U ? Action::LIMP : Action::DRIVE;
        output.angle_rad = hold_rad_;
        return output;
    }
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
            const Target target = waveform_target(active_, report_.elapsed_s);
            output.angle_rad[joint] = hold_rad_[joint] + target.offset_rad;
            output.rate[joint] = target.rate;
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
    if (tracking_lost())
    {
        report_.applied_sequence = command_.sequence;
        report_.limp = 1U; // 失能期间机构可能已被移动，回来不再追原来的中止点
        return;
    }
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

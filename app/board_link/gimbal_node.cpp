#include "board_link/gimbal_node.hpp"

namespace board_link
{

namespace
{

// topic 与协议的枚举取值相同，转换只做类型转换
static_assert(static_cast<std::uint8_t>(topics::command::ChassisMode::DISABLED) ==
              static_cast<std::uint8_t>(Mode::DISABLED));
static_assert(static_cast<std::uint8_t>(topics::command::ChassisMode::FOLLOW) ==
              static_cast<std::uint8_t>(Mode::FOLLOW));
static_assert(static_cast<std::uint8_t>(topics::command::ChassisMode::SPIN) == static_cast<std::uint8_t>(Mode::SPIN));
static_assert(static_cast<std::uint8_t>(topics::command::ChassisMode::FREE) == static_cast<std::uint8_t>(Mode::FREE));
static_assert(static_cast<std::uint8_t>(topics::chassis::Phase::DISABLED) ==
              static_cast<std::uint8_t>(ChassisState::DISABLED));
static_assert(static_cast<std::uint8_t>(topics::chassis::Phase::ALIGN) ==
              static_cast<std::uint8_t>(ChassisState::ALIGN));
static_assert(static_cast<std::uint8_t>(topics::chassis::Phase::RUN) == static_cast<std::uint8_t>(ChassisState::RUN));

/** 钳到 [−limit, limit]，钳过返回 true。非有限值原样留着，由 set_command() 拒。 */
bool clamp(float &value, float limit) noexcept
{
    if (value > limit)
    {
        value = limit;
        return true;
    }
    if (value < -limit)
    {
        value = -limit;
        return true;
    }
    return false;
}

} // namespace

bool GimbalNode::init(const Config &config) noexcept
{
    initialized_ = false;
    if (config.parameters.input_timeout_us == 0U || !end_.init(GimbalEnd::Config{config.port, config.parameters.link}))
    {
        return false;
    }
    parameters_ = config.parameters;
    stop_message_ = {};
    chassis_message_ = {};
    stop_received_us_ = 0U;
    chassis_received_us_ = 0U;
    has_stop_ = false;
    has_chassis_ = false;
    inputs_fresh_ = false;
    injection_ = Injection{};
    applied_injection_ = Injection{};
    injection_seen_ = 0U;
    report_ = Report{};
    state_publisher_ = topics::chassis::state.claim_publisher();
    if (!state_publisher_)
    {
        return false;
    }
    initialized_ = true;
    return true;
}

void GimbalNode::request_injection(const Injection &injection) noexcept
{
    const std::uint32_t next = injection_.sequence + 1U;
    injection_ = injection;
    injection_.sequence = next;
}

void GimbalNode::step(hal::os::Microseconds now) noexcept
{
    if (!initialized_)
    {
        return;
    }
    read_inputs(now);
    apply_injection();
    const Command command = compose(now);
    static_cast<void>(end_.set_command(command)); // 不合格时它改发急停并计数
    end_.step(now);
    publish_state(now);
    report_.link = end_.report();
}

void GimbalNode::read_inputs(hal::os::Microseconds now) noexcept
{
    topics::safety::Stop stop{};
    if (stop_.update(stop))
    {
        stop_message_ = stop;
        stop_received_us_ = now; // 新鲜度按收到的时刻算，不用消息里的时间戳
        has_stop_ = true;
    }
    topics::command::Chassis chassis{};
    if (chassis_.update(chassis))
    {
        chassis_message_ = chassis;
        chassis_received_us_ = now;
        has_chassis_ = true;
    }
}

void GimbalNode::apply_injection() noexcept
{
    const Injection candidate = injection_;
    if (candidate.sequence == injection_seen_)
    {
        return;
    }
    injection_seen_ = candidate.sequence;
    Command command{};
    command.mode = static_cast<Mode>(candidate.mode);
    command.flags = candidate.stop != 0U ? command_flag::STOP : 0U;
    command.arm_sequence = candidate.arm_sequence;
    command.vx = candidate.vx;
    command.vy = candidate.vy;
    command.wz = candidate.wz;
    command.yaw_joint = candidate.yaw_joint;
    command.yaw_joint_rate = candidate.yaw_joint_rate;
    if (candidate.enable > 1U || candidate.stop > 1U || candidate.mode > static_cast<std::uint32_t>(Mode::FREE) ||
        check_command(command) != DecodeResult::OK)
    {
        ++report_.injection_rejected; // 沿用上一份
        return;
    }
    applied_injection_ = candidate;
    report_.injection_applied = candidate.sequence;
}

Command GimbalNode::compose(hal::os::Microseconds now) noexcept
{
    const bool stop_fresh = has_stop_ && !hal::os::has_elapsed(stop_received_us_, parameters_.input_timeout_us, now);
    const bool chassis_fresh =
        has_chassis_ && !hal::os::has_elapsed(chassis_received_us_, parameters_.input_timeout_us, now);
    const bool fresh = stop_fresh && chassis_fresh;
    if (inputs_fresh_ && !fresh)
    {
        ++report_.input_timeouts;
    }
    inputs_fresh_ = fresh;
    report_.stop_fresh = stop_fresh;
    report_.chassis_fresh = chassis_fresh;
    report_.injecting = applied_injection_.enable != 0U;

    Command command{}; // 急停、DISABLED、arm_sequence 0
    if (report_.injecting)
    {
        const Injection &injection = applied_injection_;
        command.mode = static_cast<Mode>(injection.mode);
        command.flags = injection.stop != 0U ? command_flag::STOP : 0U;
        command.arm_sequence = injection.arm_sequence;
        command.vx = injection.vx;
        command.vy = injection.vy;
        command.wz = injection.wz;
        command.yaw_joint = injection.yaw_joint;
        command.yaw_joint_rate = injection.yaw_joint_rate;
        report_.command = command;
        return command;
    }

    command.arm_sequence = has_stop_ ? stop_message_.arm_sequence : 0U;
    command.flags = stop_fresh && !stop_message_.stop ? 0U : command_flag::STOP;
    if (chassis_fresh)
    {
        const auto mode = static_cast<std::uint8_t>(chassis_message_.mode);
        command.mode = mode <= static_cast<std::uint8_t>(Mode::FREE) ? static_cast<Mode>(mode) : Mode::DISABLED;
        command.vx = chassis_message_.vx;
        command.vy = chassis_message_.vy;
        command.wz = chassis_message_.wz;
        command.yaw_joint = chassis_message_.yaw_joint_rad;
        command.yaw_joint_rate = chassis_message_.yaw_joint_rate;
        bool clamped = clamp(command.vx, MAX_SPEED_MPS);
        clamped = clamp(command.vy, MAX_SPEED_MPS) || clamped;
        clamped = clamp(command.wz, MAX_RATE_RAD_PER_S) || clamped;
        clamped = clamp(command.yaw_joint, MAX_YAW_JOINT_RAD) || clamped;
        clamped = clamp(command.yaw_joint_rate, MAX_RATE_RAD_PER_S) || clamped;
        if (clamped)
        {
            ++report_.clamped;
        }
    }
    report_.command = command;
    return command;
}

void GimbalNode::publish_state(hal::os::Microseconds now) noexcept
{
    State state{};
    Group group{};
    if (!end_.take_state(state, group))
    {
        return;
    }
    topics::chassis::State message{};
    message.phase = static_cast<topics::chassis::Phase>(state.state);
    message.gate_locked = (state.flags & state_flag::SAFETY_LOCKED) != 0U;
    message.referee_online = (state.flags & state_flag::REFEREE_ONLINE) != 0U;
    message.power_meter_online = (state.flags & state_flag::POWER_METER_ONLINE) != 0U;
    message.power_limited = (state.flags & state_flag::POWER_LIMITED) != 0U;
    message.joint_fault = state.joint_fault;
    message.vx = state.vx;
    message.vy = state.vy;
    message.wz = state.wz;
    message.timestamp_us = now;
    state_publisher_.publish(message);
    ++report_.states_published;
    record_group(group);
}

void GimbalNode::record_group(const Group &group) noexcept
{
    Groups &groups = report_.groups;
    bool decoded = false;
    switch (static_cast<StateGroupId>(group.id))
    {
    case StateGroupId::NONE:
        return;
    case StateGroupId::SHOOTER:
        decoded = decode_group(group, groups.shooter);
        break;
    case StateGroupId::MATCH:
        decoded = decode_group(group, groups.match);
        break;
    case StateGroupId::POWER:
        decoded = decode_group(group, groups.power);
        break;
    case StateGroupId::MAP_COMMAND:
        decoded = decode_group(group, groups.map_command);
        break;
    default:
        ++groups.unknown;
        return;
    }
    if (decoded)
    {
        ++groups.received;
    }
    else
    {
        ++groups.rejected;
    }
}

} // namespace board_link

#include "board_link/chassis_node.hpp"

#include <cmath>

namespace board_link
{

namespace
{

// topic 与协议的枚举取值相同，转换只做类型转换
static_assert(static_cast<std::uint8_t>(topics::command::ChassisMode::DISABLED) ==
              static_cast<std::uint8_t>(Mode::DISABLED));
static_assert(static_cast<std::uint8_t>(topics::command::ChassisMode::FREE) == static_cast<std::uint8_t>(Mode::FREE));
static_assert(static_cast<std::uint8_t>(topics::chassis::Phase::RUN) == static_cast<std::uint8_t>(ChassisState::RUN));

/** 浮点不是有限值时发 0：收端会丢掉整组。 */
float finite_or_zero(float value) noexcept
{
    return std::isfinite(value) ? value : 0.0F;
}

/** 钳到 [−limit, limit]，钳过返回 true。非有限值原样留着，由 set_state() 拒。 */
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

bool ChassisNode::init(const Config &config) noexcept
{
    initialized_ = false;
    if (config.parameters.state_timeout_us == 0U || !end_.init(ChassisEnd::Config{config.port, config.parameters.link}))
    {
        return false;
    }
    parameters_ = config.parameters;
    state_message_ = {};
    state_received_us_ = 0U;
    has_state_ = false;
    state_fresh_ = false;
    self_message_ = {};
    referee_power_message_ = {};
    match_message_ = {};
    ammo_message_ = {};
    map_command_message_ = {};
    measurement_message_ = {};
    report_ = Report{};
    command_publisher_ = topics::command::chassis.claim_publisher();
    stop_publisher_ = topics::safety::stop.claim_publisher();
    if (!command_publisher_ || !stop_publisher_)
    {
        return false;
    }
    initialized_ = true;
    return true;
}

void ChassisNode::step(hal::os::Microseconds now) noexcept
{
    if (!initialized_)
    {
        return;
    }
    read_state(now);
    read_groups();
    end_.step(now);
    publish_command(now);
    report_.link = end_.report();
}

void ChassisNode::read_state(hal::os::Microseconds now) noexcept
{
    topics::chassis::State message{};
    if (state_.update(message))
    {
        state_message_ = message;
        state_received_us_ = now; // 新鲜度按收到的时刻算
        has_state_ = true;
    }
    const bool fresh = has_state_ && !hal::os::has_elapsed(state_received_us_, parameters_.state_timeout_us, now);
    if (state_fresh_ && !fresh)
    {
        ++report_.state_timeouts;
    }
    state_fresh_ = fresh;
    report_.state_fresh = fresh;

    State state{}; // DISABLED、安全门锁住、关节全按故障
    if (fresh)
    {
        const auto phase = static_cast<std::uint8_t>(state_message_.phase);
        state.state = phase <= static_cast<std::uint8_t>(ChassisState::RUN) ? static_cast<ChassisState>(phase)
                                                                            : ChassisState::DISABLED;
        state.flags = 0U;
        state.flags |= state_message_.gate_locked ? state_flag::SAFETY_LOCKED : 0U;
        state.flags |= state_message_.referee_online ? state_flag::REFEREE_ONLINE : 0U;
        state.flags |= state_message_.power_meter_online ? state_flag::POWER_METER_ONLINE : 0U;
        state.flags |= state_message_.power_limited ? state_flag::POWER_LIMITED : 0U;
        state.joint_fault = state_message_.joint_fault;
        state.vx = state_message_.vx;
        state.vy = state_message_.vy;
        state.wz = state_message_.wz;
        bool clamped = clamp(state.vx, MAX_SPEED_MPS);
        clamped = clamp(state.vy, MAX_SPEED_MPS) || clamped;
        clamped = clamp(state.wz, MAX_RATE_RAD_PER_S) || clamped;
        if (clamped)
        {
            ++report_.state_clamped;
        }
    }
    report_.state = state;
    static_cast<void>(end_.set_state(state)); // 不合格（非有限）时沿用上一份并计数
}

void ChassisNode::read_groups() noexcept
{
    const bool self = self_.update(self_message_);
    const bool referee_power = referee_power_.update(referee_power_message_);
    const bool match = match_.update(match_message_);
    const bool ammo = ammo_.update(ammo_message_);
    const bool map_command = map_command_.update(map_command_message_);
    const bool measurement = measurement_.update(measurement_message_);

    if (self || referee_power)
    {
        ShooterGroup group{};
        group.heat_17mm = referee_power_message_.heat_17mm;
        group.heat_limit = referee_power_message_.heat_limit;
        group.cooling_per_s = referee_power_message_.cooling_per_s;
        group.bullet_speed_limit_mps = finite_or_zero(self_message_.bullet_speed_limit_mps);
        group.shooter_output_24v = self_message_.shooter_output_24v;
        put_group(encode_group(group));
    }
    if (self || match || ammo)
    {
        MatchGroup group{};
        group.robot_id = self_message_.robot_id;
        group.level = self_message_.level;
        group.game_progress = match_message_.game_progress;
        group.gimbal_output_24v = self_message_.gimbal_output_24v;
        group.chassis_output_24v = self_message_.chassis_output_24v;
        group.stage_remain_time_s = match_message_.stage_remain_time_s;
        group.current_hp = self_message_.current_hp;
        group.maximum_hp = self_message_.maximum_hp;
        group.allowance_17mm = ammo_message_.allowance_17mm;
        put_group(encode_group(group));
    }
    if (self || referee_power || measurement)
    {
        PowerGroup group{};
        group.chassis_power_limit_w = self_message_.chassis_power_limit_w;
        group.buffer_energy_j = referee_power_message_.buffer_energy_j;
        group.total_power_w = finite_or_zero(measurement_message_.total_power_w);
        put_group(encode_group(group));
    }
    if (map_command)
    {
        MapCommandGroup group{};
        group.sequence = static_cast<std::uint16_t>(map_command_message_.sequence); // 低 16 位
        group.target_x_m = finite_or_zero(map_command_message_.target_x_m);
        group.target_y_m = finite_or_zero(map_command_message_.target_y_m);
        group.target_robot_id = map_command_message_.target_robot_id;
        group.keyboard = map_command_message_.keyboard;
        put_group(encode_group(group));
    }
}

void ChassisNode::put_group(const Group &group) noexcept
{
    if (end_.set_group(group))
    {
        report_.groups_present = static_cast<std::uint8_t>(report_.groups_present | (1U << (group.id - 1U)));
    }
}

void ChassisNode::publish_command(hal::os::Microseconds now) noexcept
{
    Command command{};
    Group group{};
    if (!end_.take_command(command, group))
    {
        return;
    }
    // 先发 safety.stop 再发指令：同一轮里订阅方先看到急停
    topics::safety::Stop stop{};
    stop.stop = (command.flags & command_flag::STOP) != 0U;
    stop.arm_sequence = command.arm_sequence;
    stop.timestamp_us = now;
    stop_publisher_.publish(stop);

    topics::command::Chassis chassis{};
    chassis.mode = static_cast<topics::command::ChassisMode>(command.mode);
    chassis.vx = command.vx;
    chassis.vy = command.vy;
    chassis.wz = command.wz;
    chassis.yaw_joint_rad = command.yaw_joint;
    chassis.yaw_joint_rate = command.yaw_joint_rate;
    chassis.timestamp_us = now;
    command_publisher_.publish(chassis);

    report_.last_command = command;
    ++report_.commands_published;
}

} // namespace board_link

#include "referee/referee.hpp"

#include "utils/math/basic_math.hpp"

#include <cstddef>

namespace referee
{

namespace
{

using protocol::RefereeCommand;

/** 还能打几发：热量上限与当前热量之差够几发，向下取整。 */
std::uint16_t shots_left_17mm(std::uint16_t heat, std::uint16_t heat_limit, std::uint16_t heat_per_shot) noexcept
{
    if (heat >= heat_limit)
    {
        return 0U;
    }
    return static_cast<std::uint16_t>((heat_limit - heat) / heat_per_shot);
}

bool same_map_command(const protocol::RefereeMapCommand &left, const protocol::RefereeMapCommand &right) noexcept
{
    return left.target_x_m == right.target_x_m && left.target_y_m == right.target_y_m &&
           left.cmd_keyboard == right.cmd_keyboard && left.target_robot_id == right.target_robot_id &&
           left.source_id == right.source_id;
}

} // namespace

bool Referee::init(const Parameters &parameters) noexcept
{
    if (parameters.link_timeout_us == 0U || parameters.heat_per_shot_17mm == 0U)
    {
        return false;
    }

    parameters_ = parameters;
    parser_.reset();
    frame_ = protocol::RefereeFrameParser::Frame{};
    snapshot_ = Snapshot{};
    report_ = Report{};
    has_frame_ = false;
    last_connected_ = false;
    has_link_publish_ = false;
    has_map_command_ = false;
    last_frame_us_ = 0U;
    last_link_publish_us_ = 0U;
    dirty_ = 0U;
    last_map_command_ = protocol::RefereeMapCommand{};
    events_sequence_ = 0U;
    snapshot_.robot_id = parameters_.robot_id;

    match_publisher_ = topics::referee::match.claim_publisher();
    self_publisher_ = topics::referee::self.claim_publisher();
    power_publisher_ = topics::referee::power.claim_publisher();
    ammo_publisher_ = topics::referee::ammo.claim_publisher();
    team_publisher_ = topics::referee::team.claim_publisher();
    field_publisher_ = topics::referee::field.claim_publisher();
    events_publisher_ = topics::referee::events.claim_publisher();
    link_publisher_ = topics::referee::link.claim_publisher();
    map_command_publisher_ = topics::referee::map_command.claim_publisher();

    return static_cast<bool>(match_publisher_) && static_cast<bool>(self_publisher_) &&
           static_cast<bool>(power_publisher_) && static_cast<bool>(ammo_publisher_) &&
           static_cast<bool>(team_publisher_) && static_cast<bool>(field_publisher_) &&
           static_cast<bool>(events_publisher_) && static_cast<bool>(link_publisher_) &&
           static_cast<bool>(map_command_publisher_);
}

void Referee::step(hal::os::Microseconds now) noexcept
{
    std::array<std::uint8_t, 64> buffer{};
    for (std::size_t length = hal::uart::read(port_, buffer.data(), buffer.size()); length > 0U;
         length = hal::uart::read(port_, buffer.data(), buffer.size()))
    {
        parser_.push(buffer.data(), length);
        while (parser_.pop(frame_))
        {
            handle_frame(frame_, now);
        }
    }

    const protocol::RefereeFrameParser::Statistics &statistics = parser_.statistics();
    report_.received_bytes = statistics.received_bytes;
    report_.frames = statistics.accepted_frames;
    report_.rejected = statistics.rejected_crc8 + statistics.rejected_crc16 + statistics.rejected_length;
    report_.unknown_commands = statistics.unknown_commands;
    report_.discarded_bytes = statistics.discarded_bytes;
    report_.overflow_bytes = statistics.overflow_bytes;

    update_link(now);
    publish(now);
}

void Referee::handle_frame(const protocol::RefereeFrameParser::Frame &frame, hal::os::Microseconds now) noexcept
{
    last_frame_us_ = now;
    has_frame_ = true;

    const std::size_t index = protocol::referee_command_index(static_cast<std::uint16_t>(frame.command));
    if (index < protocol::REFEREE_COMMAND_COUNT)
    {
        ++report_.command_counts[index];
    }

    const std::uint8_t *const data = frame.data.data();
    const std::size_t length = frame.data_length;

    switch (frame.command)
    {
    case RefereeCommand::GAME_STATUS:
        if (protocol::referee_decode_game_status(data, length, snapshot_.game_status))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::GAME_STATUS);
            dirty_ |= DIRTY_MATCH;
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::GAME_RESULT:
        if (protocol::referee_decode_game_result(data, length, snapshot_.game_result))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::GAME_RESULT);
            dirty_ |= DIRTY_MATCH;
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::TEAM_HEALTH:
        if (protocol::referee_decode_team_health(data, length, snapshot_.team_health))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::TEAM_HEALTH);
            dirty_ |= DIRTY_TEAM;
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::FIELD_EVENT:
        if (protocol::referee_decode_field_event(data, length, snapshot_.field_event))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::FIELD_EVENT);
            dirty_ |= DIRTY_FIELD;
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::REFEREE_WARNING:
        if (protocol::referee_decode_warning(data, length, snapshot_.warning))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::REFEREE_WARNING);
            dirty_ |= DIRTY_EVENTS;
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::DART_INFO:
        if (protocol::referee_decode_dart_info(data, length, snapshot_.dart_info))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::DART_INFO);
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::ROBOT_STATUS:
        if (protocol::referee_decode_robot_status(data, length, snapshot_.robot_status))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::ROBOT_STATUS);
            if (parameters_.robot_id == 0U)
            {
                snapshot_.robot_id = snapshot_.robot_status.robot_id;
            }
            dirty_ |= DIRTY_SELF | DIRTY_POWER;
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::POWER_HEAT:
        if (protocol::referee_decode_power_heat(data, length, snapshot_.power_heat))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::POWER_HEAT);
            dirty_ |= DIRTY_POWER;
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::ROBOT_POSITION:
        if (protocol::referee_decode_position(data, length, snapshot_.position))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::ROBOT_POSITION);
            dirty_ |= DIRTY_FIELD;
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::ROBOT_BUFF:
        if (protocol::referee_decode_buff(data, length, snapshot_.buff))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::ROBOT_BUFF);
            dirty_ |= DIRTY_SELF;
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::HURT:
    {
        protocol::RefereeHurt hurt{};
        if (!protocol::referee_decode_hurt(data, length, hurt))
        {
            ++report_.decode_failures;
            break;
        }
        const std::uint32_t mask = mask_of(RefereeCommand::HURT);
        if ((snapshot_.received_mask & mask) != 0U && hurt.hit_sequence == snapshot_.hurt.hit_sequence)
        {
            ++report_.duplicate_hits;
            break;
        }
        snapshot_.hurt = hurt;
        snapshot_.received_mask |= mask;
        ++snapshot_.hit_count;
        dirty_ |= DIRTY_EVENTS;
        break;
    }

    case RefereeCommand::SHOOT:
        if (protocol::referee_decode_shoot(data, length, snapshot_.shoot))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::SHOOT);
            ++snapshot_.shoot_count;
            dirty_ |= DIRTY_EVENTS;
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::PROJECTILE_ALLOWANCE:
        if (protocol::referee_decode_allowance(data, length, snapshot_.allowance))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::PROJECTILE_ALLOWANCE);
            dirty_ |= DIRTY_AMMO;
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::RFID:
        if (protocol::referee_decode_rfid(data, length, snapshot_.rfid))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::RFID);
            dirty_ |= DIRTY_FIELD;
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::DART_CLIENT:
        if (protocol::referee_decode_dart_client(data, length, snapshot_.dart_client))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::DART_CLIENT);
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::GROUND_ROBOTS:
        if (protocol::referee_decode_ground_robots(data, length, snapshot_.ground_robots))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::GROUND_ROBOTS);
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::RADAR_MARK:
        if (protocol::referee_decode_radar_mark(data, length, snapshot_.radar_mark))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::RADAR_MARK);
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::SENTRY_INFO:
        if (protocol::referee_decode_sentry_info(data, length, snapshot_.sentry_info))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::SENTRY_INFO);
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::RADAR_INFO:
        if (protocol::referee_decode_radar_info(data, length, snapshot_.radar_info))
        {
            snapshot_.received_mask |= mask_of(RefereeCommand::RADAR_INFO);
        }
        else
        {
            ++report_.decode_failures;
        }
        break;

    case RefereeCommand::MAP_COMMAND:
    {
        protocol::RefereeMapCommand command{};
        if (!protocol::referee_decode_map_command(data, length, command))
        {
            ++report_.decode_failures;
            break;
        }
        if (has_map_command_ && same_map_command(command, last_map_command_))
        {
            ++report_.duplicate_map_commands;
            break;
        }
        last_map_command_ = command;
        has_map_command_ = true;
        snapshot_.map_command = command;
        snapshot_.received_mask |= mask_of(RefereeCommand::MAP_COMMAND);
        ++snapshot_.map_sequence;
        dirty_ |= DIRTY_MAP_COMMAND;
        break;
    }

    default:
        break;
    }
}

void Referee::update_link(hal::os::Microseconds now) noexcept
{
    const bool connected = has_frame_ && !hal::os::has_elapsed(last_frame_us_, parameters_.link_timeout_us, now);
    report_.connected = connected;
    report_.port_ready = hal::uart::is_ready(port_);
    report_.last_frame_us = last_frame_us_;

    if (!has_link_publish_ || connected != last_connected_ ||
        hal::os::has_elapsed(last_link_publish_us_, LINK_PUBLISH_PERIOD_US, now))
    {
        dirty_ |= DIRTY_LINK;
        last_link_publish_us_ = now;
        has_link_publish_ = true;
        last_connected_ = connected;
    }
}

void Referee::publish(hal::os::Microseconds now) noexcept
{
    const Snapshot &source = snapshot_;

    if ((dirty_ & DIRTY_MATCH) != 0U)
    {
        topics::referee::Match message{};
        message.game_type = source.game_status.game_type;
        message.game_progress = source.game_status.game_progress;
        message.stage_remain_time_s = source.game_status.stage_remain_time_s;
        message.winner = source.game_result.winner;
        message.winner_valid = (source.received_mask & mask_of(RefereeCommand::GAME_RESULT)) != 0U;
        message.timestamp_valid = source.game_status.sync_timestamp_s != 0U;
        message.sync_timestamp_s = source.game_status.sync_timestamp_s;
        message.timestamp_us = now;
        match_publisher_.publish(message);
        ++report_.published_topics;
    }

    if ((dirty_ & DIRTY_SELF) != 0U)
    {
        topics::referee::Self message{};
        message.robot_id = source.robot_id;
        message.level = source.robot_status.level;
        message.current_hp = source.robot_status.current_hp;
        message.maximum_hp = source.robot_status.maximum_hp;
        message.hp_ratio = source.robot_status.maximum_hp != 0U ? static_cast<float>(source.robot_status.current_hp) /
                                                                      static_cast<float>(source.robot_status.maximum_hp)
                                                                : 0.0F;
        message.shooter_cooling_per_s = source.robot_status.shooter_cooling_per_s;
        message.shooter_heat_limit = source.robot_status.shooter_heat_limit;
        message.chassis_power_limit_w = source.robot_status.chassis_power_limit_w;
        message.bullet_speed_limit_mps = source.robot_status.bullet_speed_limit_mps;
        message.gimbal_output_24v = source.robot_status.gimbal_output_24v;
        message.chassis_output_24v = source.robot_status.chassis_output_24v;
        message.shooter_output_24v = source.robot_status.shooter_output_24v;
        message.recovery_buff_percent = source.buff.recovery_percent;
        message.cooling_buff_per_s = source.buff.cooling_per_s;
        message.defence_buff_percent = source.buff.defence_percent;
        message.vulnerability_buff_percent = source.buff.vulnerability_percent;
        message.attack_buff_percent = source.buff.attack_percent;
        message.timestamp_us = now;
        self_publisher_.publish(message);
        ++report_.published_topics;
    }

    if ((dirty_ & DIRTY_POWER) != 0U)
    {
        topics::referee::Power message{};
        message.buffer_energy_j = source.power_heat.buffer_energy_j;
        message.heat_17mm = source.power_heat.heat_17mm;
        message.heat_42mm = source.power_heat.heat_42mm;
        message.heat_limit = source.robot_status.shooter_heat_limit;
        message.cooling_per_s = source.robot_status.shooter_cooling_per_s;
        message.shots_left_17mm = shots_left_17mm(
            source.power_heat.heat_17mm, source.robot_status.shooter_heat_limit, parameters_.heat_per_shot_17mm);
        message.sustained_fire_hz = static_cast<float>(source.robot_status.shooter_cooling_per_s) /
                                    static_cast<float>(parameters_.heat_per_shot_17mm);
        message.overheat_warn = static_cast<std::uint32_t>(source.power_heat.heat_17mm) +
                                    static_cast<std::uint32_t>(parameters_.heat_per_shot_17mm) >
                                static_cast<std::uint32_t>(source.robot_status.shooter_heat_limit);
        message.timestamp_us = now;
        power_publisher_.publish(message);
        ++report_.published_topics;
    }

    if ((dirty_ & DIRTY_AMMO) != 0U)
    {
        topics::referee::Ammo message{};
        message.allowance_17mm = source.allowance.allowance_17mm;
        message.allowance_42mm = source.allowance.allowance_42mm;
        message.remaining_gold = source.allowance.remaining_gold;
        message.allowance_fortress = source.allowance.allowance_fortress;
        message.timestamp_us = now;
        ammo_publisher_.publish(message);
        ++report_.published_topics;
    }

    if ((dirty_ & DIRTY_TEAM) != 0U)
    {
        topics::referee::Team message{};
        message.ally_1_hp = source.team_health.ally_1_hp;
        message.ally_3_hp = source.team_health.ally_3_hp;
        message.ally_4_hp = source.team_health.ally_4_hp;
        message.ally_7_hp = source.team_health.ally_7_hp;
        message.outpost_r_hp = source.team_health.outpost_r_hp;
        message.ally_base_hp = source.team_health.ally_base_hp;
        message.outpost_b_hp = source.team_health.outpost_b_hp;
        message.enemy_base_hp = source.team_health.enemy_base_hp;
        message.damage_difference = source.team_health.damage_difference;
        message.ally_control_degree = source.team_health.ally_control_degree;
        message.enemy_control_degree = source.team_health.enemy_control_degree;
        message.timestamp_us = now;
        team_publisher_.publish(message);
        ++report_.published_topics;
    }

    if ((dirty_ & DIRTY_FIELD) != 0U)
    {
        topics::referee::Field message{};
        message.x_m = source.position.x_m;
        message.y_m = source.position.y_m;
        message.angle_rad = math::deg_to_rad(source.position.angle_deg);
        message.position_valid = (source.received_mask & mask_of(RefereeCommand::ROBOT_POSITION)) != 0U;
        message.rfid_status = source.rfid.rfid_status;
        message.rfid_status_2 = source.rfid.rfid_status_2;
        message.event_data = source.field_event.event_data;
        message.event_data_2 = source.field_event.event_data_2;
        message.timestamp_us = now;
        field_publisher_.publish(message);
        ++report_.published_topics;
    }

    if ((dirty_ & DIRTY_EVENTS) != 0U)
    {
        topics::referee::Events message{};
        message.sequence = ++events_sequence_;
        message.hit_armor_id = source.hurt.armor_id;
        message.hit_deduction_reason = source.hurt.deduction_reason;
        message.hit_sequence = source.hurt.hit_sequence;
        message.hit_x_mm = source.hurt.hit_x_mm;
        message.hit_y_mm = source.hurt.hit_y_mm;
        message.hit_count = source.hit_count;
        message.bullet_type = source.shoot.bullet_type;
        message.shooter_number = source.shoot.shooter_number;
        message.launching_frequency_hz = source.shoot.launching_frequency_hz;
        message.initial_speed_mps = source.shoot.initial_speed_mps;
        message.shoot_count = source.shoot_count;
        message.warning_level = source.warning.level;
        message.warning_robot_id = source.warning.offending_robot_id;
        message.warning_count = source.warning.count;
        message.timestamp_us = now;
        events_publisher_.publish(message);
        ++report_.published_topics;
    }

    if ((dirty_ & DIRTY_LINK) != 0U)
    {
        topics::referee::Link message{};
        message.connected = report_.connected;
        message.port_ready = report_.port_ready;
        message.last_frame_us = report_.last_frame_us;
        message.received_bytes = report_.received_bytes;
        message.frames = report_.frames;
        message.rejected = report_.rejected;
        message.unknown_commands = report_.unknown_commands;
        message.discarded_bytes = report_.discarded_bytes;
        message.timestamp_us = now;
        link_publisher_.publish(message);
        ++report_.published_topics;
    }

    if ((dirty_ & DIRTY_MAP_COMMAND) != 0U)
    {
        topics::referee::MapCommand message{};
        message.sequence = source.map_sequence;
        message.target_x_m = source.map_command.target_x_m;
        message.target_y_m = source.map_command.target_y_m;
        message.keyboard = source.map_command.cmd_keyboard;
        message.target_robot_id = source.map_command.target_robot_id;
        message.source_id = source.map_command.source_id;
        message.received_us = now;
        map_command_publisher_.publish(message);
        ++report_.published_topics;
    }

    dirty_ = 0U;
}

} // namespace referee

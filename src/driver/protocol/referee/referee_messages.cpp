#include "driver/protocol/referee/referee_messages.hpp"

#include <cstring>

namespace protocol
{

namespace
{

static_assert(sizeof(float) == 4U, "协议里的浮点是 IEEE-754 单精度");

constexpr std::uint16_t read_u16(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint16_t>(data[0] | (static_cast<std::uint16_t>(data[1]) << 8U));
}

constexpr std::uint32_t read_u32(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint32_t>(data[0]) | (static_cast<std::uint32_t>(data[1]) << 8U) |
           (static_cast<std::uint32_t>(data[2]) << 16U) | (static_cast<std::uint32_t>(data[3]) << 24U);
}

constexpr std::uint64_t read_u64(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint64_t>(read_u32(data)) | (static_cast<std::uint64_t>(read_u32(data + 4U)) << 32U);
}

float read_float(const std::uint8_t *data) noexcept
{
    const std::uint32_t raw = read_u32(data);
    float value = 0.0F;
    std::memcpy(&value, &raw, sizeof(value));
    return value;
}

/** 位段：从 value 的第 offset 位起取 width 位。 */
constexpr std::uint32_t bits(std::uint32_t value, unsigned offset, unsigned width) noexcept
{
    return (value >> offset) & ((1U << width) - 1U);
}

/** 长度与命令的定长一致、data 非空。 */
constexpr bool length_matches(const std::uint8_t *data, std::size_t length, RefereeCommand command) noexcept
{
    return data != nullptr && length == referee_command_exact_length(command);
}

} // namespace

bool referee_decode_game_status(const std::uint8_t *data, std::size_t length, RefereeGameStatus &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::GAME_STATUS))
    {
        return false;
    }
    RefereeGameStatus value{};
    value.game_type = static_cast<std::uint8_t>(bits(data[0], 0U, 4U));
    value.game_progress = static_cast<std::uint8_t>(bits(data[0], 4U, 4U));
    value.stage_remain_time_s = read_u16(data + 1U);
    value.sync_timestamp_s = read_u64(data + 3U);
    out = value;
    return true;
}

bool referee_decode_game_result(const std::uint8_t *data, std::size_t length, RefereeGameResult &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::GAME_RESULT))
    {
        return false;
    }
    RefereeGameResult value{};
    value.winner = data[0];
    out = value;
    return true;
}

bool referee_decode_team_health(const std::uint8_t *data, std::size_t length, RefereeTeamHealth &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::TEAM_HEALTH))
    {
        return false;
    }
    RefereeTeamHealth value{};
    value.ally_1_hp = read_u16(data);
    value.reserved = read_u16(data + 2U);
    value.ally_3_hp = read_u16(data + 4U);
    value.ally_4_hp = read_u16(data + 6U);
    value.damage_difference = static_cast<std::int16_t>(read_u16(data + 8U));
    value.ally_7_hp = read_u16(data + 10U);
    value.outpost_r_hp = read_u16(data + 12U);
    value.ally_base_hp = read_u16(data + 14U);
    value.outpost_b_hp = read_u16(data + 16U);
    value.enemy_base_hp = read_u16(data + 18U);
    value.ally_control_degree = read_u16(data + 20U);
    value.enemy_control_degree = read_u16(data + 22U);
    out = value;
    return true;
}

bool referee_decode_field_event(const std::uint8_t *data, std::size_t length, RefereeFieldEvent &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::FIELD_EVENT))
    {
        return false;
    }
    RefereeFieldEvent value{};
    value.event_data = read_u32(data);
    value.event_data_2 = read_u32(data + 4U);
    out = value;
    return true;
}

bool referee_decode_warning(const std::uint8_t *data, std::size_t length, RefereeWarning &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::REFEREE_WARNING))
    {
        return false;
    }
    RefereeWarning value{};
    value.level = data[0];
    value.offending_robot_id = data[1];
    value.count = data[2];
    out = value;
    return true;
}

bool referee_decode_dart_info(const std::uint8_t *data, std::size_t length, RefereeDartInfo &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::DART_INFO))
    {
        return false;
    }
    RefereeDartInfo value{};
    value.dart_remaining_time_s = data[0];
    value.dart_info = read_u16(data + 1U);
    out = value;
    return true;
}

bool referee_decode_robot_status(const std::uint8_t *data, std::size_t length, RefereeRobotStatus &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::ROBOT_STATUS))
    {
        return false;
    }
    RefereeRobotStatus value{};
    value.robot_id = data[0];
    value.level = data[1];
    value.current_hp = read_u16(data + 2U);
    value.maximum_hp = read_u16(data + 4U);
    value.shooter_cooling_per_s = read_u16(data + 6U);
    value.shooter_heat_limit = read_u16(data + 8U);
    value.chassis_power_limit_w = read_u16(data + 10U);
    value.bullet_speed_limit_mps = read_float(data + 12U);
    const std::uint8_t outputs = data[16];
    value.gimbal_output_24v = (outputs & 0x01U) != 0U;
    value.chassis_output_24v = (outputs & 0x02U) != 0U;
    value.shooter_output_24v = (outputs & 0x04U) != 0U;
    out = value;
    return true;
}

bool referee_decode_power_heat(const std::uint8_t *data, std::size_t length, RefereePowerHeat &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::POWER_HEAT))
    {
        return false;
    }
    RefereePowerHeat value{};
    value.buffer_energy_j = read_u16(data + 8U);
    value.heat_17mm = read_u16(data + 10U);
    value.heat_42mm = read_u16(data + 12U);
    out = value;
    return true;
}

bool referee_decode_position(const std::uint8_t *data, std::size_t length, RefereePosition &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::ROBOT_POSITION))
    {
        return false;
    }
    RefereePosition value{};
    value.x_m = read_float(data);
    value.y_m = read_float(data + 4U);
    value.angle_deg = read_float(data + 8U);
    out = value;
    return true;
}

bool referee_decode_buff(const std::uint8_t *data, std::size_t length, RefereeBuff &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::ROBOT_BUFF))
    {
        return false;
    }
    RefereeBuff value{};
    value.recovery_percent = data[0];
    value.cooling_per_s = read_u16(data + 1U);
    value.defence_percent = data[3];
    value.vulnerability_percent = data[4];
    value.attack_percent = read_u16(data + 5U);
    out = value;
    return true;
}

bool referee_decode_hurt(const std::uint8_t *data, std::size_t length, RefereeHurt &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::HURT))
    {
        return false;
    }
    RefereeHurt value{};
    value.armor_id = static_cast<std::uint8_t>(bits(data[0], 0U, 4U));
    value.deduction_reason = static_cast<std::uint8_t>(bits(data[0], 4U, 4U));
    value.hit_sequence = read_u16(data + 1U);
    value.hit_x_mm = static_cast<std::int16_t>(read_u16(data + 3U));
    value.hit_y_mm = static_cast<std::int16_t>(read_u16(data + 5U));
    out = value;
    return true;
}

bool referee_decode_shoot(const std::uint8_t *data, std::size_t length, RefereeShoot &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::SHOOT))
    {
        return false;
    }
    RefereeShoot value{};
    value.bullet_type = data[0];
    value.shooter_number = data[1];
    value.launching_frequency_hz = data[2];
    value.initial_speed_mps = read_float(data + 3U);
    out = value;
    return true;
}

bool referee_decode_allowance(const std::uint8_t *data, std::size_t length, RefereeProjectileAllowance &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::PROJECTILE_ALLOWANCE))
    {
        return false;
    }
    RefereeProjectileAllowance value{};
    value.allowance_17mm = read_u16(data);
    value.allowance_42mm = read_u16(data + 2U);
    value.remaining_gold = read_u16(data + 4U);
    value.allowance_fortress = read_u16(data + 6U);
    out = value;
    return true;
}

bool referee_decode_rfid(const std::uint8_t *data, std::size_t length, RefereeRfid &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::RFID))
    {
        return false;
    }
    RefereeRfid value{};
    value.rfid_status = read_u32(data);
    value.rfid_status_2 = read_u16(data + 4U);
    out = value;
    return true;
}

bool referee_decode_dart_client(const std::uint8_t *data, std::size_t length, RefereeDartClient &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::DART_CLIENT))
    {
        return false;
    }
    RefereeDartClient value{};
    value.launch_opening_status = data[0];
    value.target_change_time_s = read_u16(data + 2U);
    value.latest_launch_cmd_time_s = read_u16(data + 4U);
    out = value;
    return true;
}

bool referee_decode_ground_robots(const std::uint8_t *data, std::size_t length, RefereeGroundRobots &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::GROUND_ROBOTS))
    {
        return false;
    }
    RefereeGroundRobots value{};
    value.heavy_x_m = read_float(data);
    value.heavy_y_m = read_float(data + 4U);
    value.standard_3_x_m = read_float(data + 16U);
    value.standard_3_y_m = read_float(data + 20U);
    value.standard_4_x_m = read_float(data + 24U);
    value.standard_4_y_m = read_float(data + 28U);
    out = value;
    return true;
}

bool referee_decode_radar_mark(const std::uint8_t *data, std::size_t length, RefereeRadarMark &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::RADAR_MARK))
    {
        return false;
    }
    RefereeRadarMark value{};
    value.mark_progress = read_u16(data);
    out = value;
    return true;
}

bool referee_decode_sentry_info(const std::uint8_t *data, std::size_t length, RefereeSentryInfo &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::SENTRY_INFO))
    {
        return false;
    }
    RefereeSentryInfo value{};
    value.sentry_info = read_u32(data);
    value.sentry_info_2 = read_u16(data + 4U);
    value.sentry_info_3 = read_u64(data + 6U);
    out = value;
    return true;
}

bool referee_decode_radar_info(const std::uint8_t *data, std::size_t length, RefereeRadarInfo &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::RADAR_INFO))
    {
        return false;
    }
    RefereeRadarInfo value{};
    value.radar_info = data[0];
    value.radar_info_2 = data[1];
    value.fortify_center_x_mm = read_u16(data + 2U);
    value.fortify_center_y_mm = read_u16(data + 4U);
    value.fortify_radius_mm = read_u16(data + 6U);
    out = value;
    return true;
}

bool referee_decode_map_command(const std::uint8_t *data, std::size_t length, RefereeMapCommand &out) noexcept
{
    if (!length_matches(data, length, RefereeCommand::MAP_COMMAND))
    {
        return false;
    }
    RefereeMapCommand value{};
    value.target_x_m = read_float(data);
    value.target_y_m = read_float(data + 4U);
    value.cmd_keyboard = data[8];
    value.target_robot_id = data[9];
    value.source_id = read_u16(data + 10U);
    out = value;
    return true;
}

} // namespace protocol

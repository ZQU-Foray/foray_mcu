// driver_protocol_referee 的消息解码：每条命令的标准帧解出的字段与生成器里的输入值一致；
// 长度不符、空指针被拒，out 不被改动。
#include "driver/protocol/referee/referee_messages.hpp"
#include "unit/referee/golden.hpp"

#include <cassert>
#include <cstdint>
#include <cstdio>

namespace
{

using namespace protocol;

template <typename T, typename Decoder>
T decode(const golden::Table &table, const char *name, Decoder decoder)
{
    const auto &vector = golden::get(table, name);
    assert(vector.bytes.size() > 9U && vector.bytes[0] == 0xA5U);
    T value{};
    const std::size_t length = vector.bytes.size() - 9U;
    if (!decoder(vector.bytes.data() + 7U, length, value))
    {
        std::fprintf(stderr, "%s 解码失败\n", name);
        assert(false);
    }
    return value;
}

void game_status_is_decoded(const golden::Table &table)
{
    const RefereeGameStatus value =
        decode<RefereeGameStatus>(table, "game_status", referee_decode_game_status);
    assert(value.game_type == 1U && value.game_progress == 4U);
    assert(value.stage_remain_time_s == 200U);
    assert(value.sync_timestamp_s == 1764200000U);
}

void game_result_is_decoded(const golden::Table &table)
{
    const RefereeGameResult value =
        decode<RefereeGameResult>(table, "game_result", referee_decode_game_result);
    assert(value.winner == 2U);
}

void team_health_is_decoded(const golden::Table &table)
{
    const RefereeTeamHealth value = decode<RefereeTeamHealth>(table, "team_health", referee_decode_team_health);
    assert(value.ally_1_hp == 1500U && value.reserved == 0U);
    assert(value.ally_3_hp == 1200U && value.ally_4_hp == 1100U);
    assert(value.damage_difference == -30);
    assert(value.ally_7_hp == 800U && value.outpost_r_hp == 900U && value.ally_base_hp == 1000U);
    assert(value.outpost_b_hp == 850U && value.enemy_base_hp == 700U);
    assert(value.ally_control_degree == 45U && value.enemy_control_degree == 30U);
}

void field_event_is_decoded(const golden::Table &table)
{
    const RefereeFieldEvent value = decode<RefereeFieldEvent>(table, "field_event", referee_decode_field_event);
    assert(value.event_data == 0x12345678U && value.event_data_2 == 0x0ABCDEF0U);
}

void warning_is_decoded(const golden::Table &table)
{
    const RefereeWarning value = decode<RefereeWarning>(table, "referee_warning", referee_decode_warning);
    assert(value.level == 2U && value.offending_robot_id == 3U && value.count == 1U);
}

void dart_info_is_decoded(const golden::Table &table)
{
    const RefereeDartInfo value = decode<RefereeDartInfo>(table, "dart_info", referee_decode_dart_info);
    assert(value.dart_remaining_time_s == 120U && value.dart_info == 0x0123U);
}

void robot_status_is_decoded(const golden::Table &table)
{
    const RefereeRobotStatus value = decode<RefereeRobotStatus>(table, "robot_status", referee_decode_robot_status);
    assert(value.robot_id == 3U && value.level == 2U);
    assert(value.current_hp == 400U && value.maximum_hp == 500U);
    assert(value.shooter_cooling_per_s == 40U && value.shooter_heat_limit == 200U);
    assert(value.chassis_power_limit_w == 80U && value.bullet_speed_limit_mps == 30.0F);
    assert(value.gimbal_output_24v && value.chassis_output_24v && value.shooter_output_24v);
}

void power_heat_is_decoded(const golden::Table &table)
{
    const RefereePowerHeat value = decode<RefereePowerHeat>(table, "power_heat", referee_decode_power_heat);
    assert(value.buffer_energy_j == 60U && value.heat_17mm == 120U && value.heat_42mm == 7U);
}

void position_is_decoded(const golden::Table &table)
{
    const RefereePosition value = decode<RefereePosition>(table, "robot_position", referee_decode_position);
    assert(value.x_m == 1.5F && value.y_m == -2.25F && value.angle_deg == 90.0F);
}

void buff_is_decoded(const golden::Table &table)
{
    const RefereeBuff value = decode<RefereeBuff>(table, "robot_buff", referee_decode_buff);
    assert(value.recovery_percent == 10U && value.cooling_per_s == 20U);
    assert(value.defence_percent == 50U && value.vulnerability_percent == 30U);
    assert(value.attack_percent == 15U);
}

void hurt_is_decoded(const golden::Table &table)
{
    const RefereeHurt value = decode<RefereeHurt>(table, "hurt", referee_decode_hurt);
    assert(value.armor_id == 3U && value.deduction_reason == 0U);
    assert(value.hit_sequence == 77U && value.hit_x_mm == -12 && value.hit_y_mm == 34);
}

void shoot_is_decoded(const golden::Table &table)
{
    const RefereeShoot value = decode<RefereeShoot>(table, "shoot", referee_decode_shoot);
    assert(value.bullet_type == 1U && value.shooter_number == 1U);
    assert(value.launching_frequency_hz == 20U && value.initial_speed_mps == 25.0F);
}

void allowance_is_decoded(const golden::Table &table)
{
    const RefereeProjectileAllowance value =
        decode<RefereeProjectileAllowance>(table, "projectile_allowance", referee_decode_allowance);
    assert(value.allowance_17mm == 200U && value.allowance_42mm == 0U);
    assert(value.remaining_gold == 150U && value.allowance_fortress == 50U);
}

void rfid_is_decoded(const golden::Table &table)
{
    const RefereeRfid value = decode<RefereeRfid>(table, "rfid", referee_decode_rfid);
    assert(value.rfid_status == 0x0000000DU && value.rfid_status_2 == 0x0001U);
}

void dart_client_is_decoded(const golden::Table &table)
{
    const RefereeDartClient value = decode<RefereeDartClient>(table, "dart_client", referee_decode_dart_client);
    assert(value.launch_opening_status == 1U && value.target_change_time_s == 10U);
    assert(value.latest_launch_cmd_time_s == 20U);
}

void ground_robots_is_decoded(const golden::Table &table)
{
    const RefereeGroundRobots value =
        decode<RefereeGroundRobots>(table, "ground_robots", referee_decode_ground_robots);
    assert(value.heavy_x_m == 1.0F && value.heavy_y_m == 2.0F);
    assert(value.standard_3_x_m == 3.0F && value.standard_3_y_m == 4.0F);
    assert(value.standard_4_x_m == 5.0F && value.standard_4_y_m == 6.0F);
}

void radar_mark_is_decoded(const golden::Table &table)
{
    const RefereeRadarMark value = decode<RefereeRadarMark>(table, "radar_mark", referee_decode_radar_mark);
    assert(value.mark_progress == 0x0A0AU);
}

void sentry_info_is_decoded(const golden::Table &table)
{
    const RefereeSentryInfo value = decode<RefereeSentryInfo>(table, "sentry_info", referee_decode_sentry_info);
    assert(value.sentry_info == 0x12345678U && value.sentry_info_2 == 0x0ABCU);
    assert(value.sentry_info_3 == 0x1122334455667788U);
}

void radar_info_is_decoded(const golden::Table &table)
{
    const RefereeRadarInfo value = decode<RefereeRadarInfo>(table, "radar_info", referee_decode_radar_info);
    assert(value.radar_info == 0x2DU && value.radar_info_2 == 0x0BU);
    assert(value.fortify_center_x_mm == 100U && value.fortify_center_y_mm == 200U);
    assert(value.fortify_radius_mm == 300U);
}

void map_command_is_decoded(const golden::Table &table)
{
    const RefereeMapCommand value = decode<RefereeMapCommand>(table, "map_command", referee_decode_map_command);
    assert(value.target_x_m == 1.25F && value.target_y_m == -3.5F);
    assert(value.cmd_keyboard == 0x0BU && value.target_robot_id == 103U && value.source_id == 0x0103U);
}

void rejects_wrong_length_and_null(const golden::Table &table)
{
    const auto &vector = golden::get(table, "robot_status");
    const std::uint8_t *const data = vector.bytes.data() + 7U;
    RefereeRobotStatus value{};
    value.robot_id = 99U;
    assert(!referee_decode_robot_status(data, 16U, value));
    assert(value.robot_id == 99U); // 失败时 out 不变
    assert(!referee_decode_robot_status(nullptr, 17U, value));
    assert(!referee_decode_robot_status(data, 18U, value));
}

void command_table_matches_the_protocol()
{
    static_assert(referee_command_exact_length(RefereeCommand::TEAM_HEALTH) == 24U);
    static_assert(referee_command_exact_length(RefereeCommand::HURT) == 7U);
    static_assert(referee_command_exact_length(RefereeCommand::RFID) == 6U);
    static_assert(referee_command_exact_length(RefereeCommand::INTERACTION) == 0U); // 变长
    static_assert(referee_command_exact_length(RefereeCommand::CUSTOM_DATA) == 300U);
    static_assert(referee_command_index(0x0201U) == 6U);
    static_assert(referee_command_index(0x7777U) == REFEREE_COMMAND_COUNT);
}

} // namespace

int main()
{
    const golden::Table table = golden::load();
    game_status_is_decoded(table);
    game_result_is_decoded(table);
    team_health_is_decoded(table);
    field_event_is_decoded(table);
    warning_is_decoded(table);
    dart_info_is_decoded(table);
    robot_status_is_decoded(table);
    power_heat_is_decoded(table);
    position_is_decoded(table);
    buff_is_decoded(table);
    hurt_is_decoded(table);
    shoot_is_decoded(table);
    allowance_is_decoded(table);
    rfid_is_decoded(table);
    dart_client_is_decoded(table);
    ground_robots_is_decoded(table);
    radar_mark_is_decoded(table);
    sentry_info_is_decoded(table);
    radar_info_is_decoded(table);
    map_command_is_decoded(table);
    rejects_wrong_length_and_null(table);
    command_table_matches_the_protocol();
    std::puts("referee_messages: 全部通过");
    return 0;
}

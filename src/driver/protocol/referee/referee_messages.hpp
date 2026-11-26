#ifndef DRIVER_PROTOCOL_REFEREE_REFEREE_MESSAGES_HPP
#define DRIVER_PROTOCOL_REFEREE_REFEREE_MESSAGES_HPP

#include "driver/protocol/referee/referee_commands.hpp"

#include <cstddef>
#include <cstdint>

// 裁判系统串口协议 V1.0.0 的消息编解码（接收部分）。
// 字段名带单位，与协议原文的表一一对应；位段按原文的 bit 编号从字节里取出，
// 不依赖编译器的位域布局。只处理字节：不碰外设、不分配内存。
//
// 长度不符、data 为空时解码返回 false，out 不变。

namespace protocol
{

/** 0x0001 比赛状态。 */
struct RefereeGameStatus
{
    std::uint8_t game_type;          // bit0-3：比赛类型
    std::uint8_t game_progress;      // bit4-7：当前阶段
    std::uint16_t stage_remain_time_s;
    std::uint64_t sync_timestamp_s; // UNIX 时间，接上 NTP 后有效
};

/** 0x0002 比赛结果。 */
struct RefereeGameResult
{
    std::uint8_t winner; // 0 平局、1 红方、2 蓝方
};

/** 0x0003 机器人血量（相对己方）。 */
struct RefereeTeamHealth
{
    std::uint16_t ally_1_hp;
    std::uint16_t reserved;
    std::uint16_t ally_3_hp;
    std::uint16_t ally_4_hp;
    std::int16_t damage_difference;
    std::uint16_t ally_7_hp;
    std::uint16_t outpost_r_hp;
    std::uint16_t ally_base_hp;
    std::uint16_t outpost_b_hp;
    std::uint16_t enemy_base_hp;
    std::uint16_t ally_control_degree;
    std::uint16_t enemy_control_degree;
};

/** 0x0101 场地事件。 */
struct RefereeFieldEvent
{
    std::uint32_t event_data;
    std::uint32_t event_data_2;
};

/** 0x0104 裁判警告。 */
struct RefereeWarning
{
    std::uint8_t level;              // 1 双方黄牌、2 黄牌、3 红牌、4 判负
    std::uint8_t offending_robot_id; // 判负与双方黄牌时为 0
    std::uint8_t count;              // 该等级违规次数
};

/** 0x0105 飞镖发射相关数据。 */
struct RefereeDartInfo
{
    std::uint8_t dart_remaining_time_s;
    std::uint16_t dart_info;
};

/** 0x0201 机器人性能体系。 */
struct RefereeRobotStatus
{
    std::uint8_t robot_id;
    std::uint8_t level;
    std::uint16_t current_hp;
    std::uint16_t maximum_hp;
    std::uint16_t shooter_cooling_per_s;
    std::uint16_t shooter_heat_limit;
    std::uint16_t chassis_power_limit_w;
    float bullet_speed_limit_mps;
    bool gimbal_output_24v;
    bool chassis_output_24v;
    bool shooter_output_24v;
};

/** 0x0202 缓冲能量与射击热量。 */
struct RefereePowerHeat
{
    std::uint16_t buffer_energy_j;
    std::uint16_t heat_17mm;
    std::uint16_t heat_42mm;
};

/** 0x0203 机器人位置与朝向。 */
struct RefereePosition
{
    float x_m;
    float y_m;
    float angle_deg; // 测速模块的朝向，正北为 0
};

/** 0x0204 机器人增益。 */
struct RefereeBuff
{
    std::uint8_t recovery_percent;
    std::uint16_t cooling_per_s;
    std::uint8_t defence_percent;
    std::uint8_t vulnerability_percent;
    std::uint16_t attack_percent;
};

/** 0x0206 伤害状态。 */
struct RefereeHurt
{
    std::uint8_t armor_id;
    std::uint8_t deduction_reason; // 0 弹丸、1 装甲离线、2 超级电容离线、5 撞击
    std::uint16_t hit_sequence;
    std::int16_t hit_x_mm;
    std::int16_t hit_y_mm;
};

/** 0x0207 实时射击。 */
struct RefereeShoot
{
    std::uint8_t bullet_type;
    std::uint8_t shooter_number;
    std::uint8_t launching_frequency_hz;
    float initial_speed_mps;
};

/** 0x0208 允许发弹量与金币。 */
struct RefereeProjectileAllowance
{
    std::uint16_t allowance_17mm;
    std::uint16_t allowance_42mm;
    std::uint16_t remaining_gold;
    std::uint16_t allowance_fortress;
};

/** 0x0209 RFID 模块状态。 */
struct RefereeRfid
{
    std::uint32_t rfid_status;
    std::uint16_t rfid_status_2;
};

/** 0x020A 飞镖选手端指令。 */
struct RefereeDartClient
{
    std::uint8_t launch_opening_status;
    std::uint16_t target_change_time_s;
    std::uint16_t latest_launch_cmd_time_s;
};

/** 0x020B 地面机器人位置（只发哨兵）。 */
struct RefereeGroundRobots
{
    float heavy_x_m;
    float heavy_y_m;
    float standard_3_x_m;
    float standard_3_y_m;
    float standard_4_x_m;
    float standard_4_y_m;
};

/** 0x020C 雷达标记进度（只发雷达）。 */
struct RefereeRadarMark
{
    std::uint16_t mark_progress;
};

/** 0x020D 哨兵自主决策信息（只发哨兵）。 */
struct RefereeSentryInfo
{
    std::uint32_t sentry_info;
    std::uint16_t sentry_info_2;
    std::uint64_t sentry_info_3;
};

/** 0x020E 雷达自主决策信息（只发雷达）。 */
struct RefereeRadarInfo
{
    std::uint8_t radar_info;
    std::uint8_t radar_info_2;
    std::uint16_t fortify_center_x_mm;
    std::uint16_t fortify_center_y_mm;
    std::uint16_t fortify_radius_mm;
};

/** 0x0303 选手端小地图交互。 */
struct RefereeMapCommand
{
    float target_x_m;
    float target_y_m;
    std::uint8_t cmd_keyboard;
    std::uint8_t target_robot_id;
    std::uint16_t source_id;
};

bool referee_decode_game_status(const std::uint8_t *data, std::size_t length, RefereeGameStatus &out) noexcept;
bool referee_decode_game_result(const std::uint8_t *data, std::size_t length, RefereeGameResult &out) noexcept;
bool referee_decode_team_health(const std::uint8_t *data, std::size_t length, RefereeTeamHealth &out) noexcept;
bool referee_decode_field_event(const std::uint8_t *data, std::size_t length, RefereeFieldEvent &out) noexcept;
bool referee_decode_warning(const std::uint8_t *data, std::size_t length, RefereeWarning &out) noexcept;
bool referee_decode_dart_info(const std::uint8_t *data, std::size_t length, RefereeDartInfo &out) noexcept;
bool referee_decode_robot_status(const std::uint8_t *data, std::size_t length, RefereeRobotStatus &out) noexcept;
bool referee_decode_power_heat(const std::uint8_t *data, std::size_t length, RefereePowerHeat &out) noexcept;
bool referee_decode_position(const std::uint8_t *data, std::size_t length, RefereePosition &out) noexcept;
bool referee_decode_buff(const std::uint8_t *data, std::size_t length, RefereeBuff &out) noexcept;
bool referee_decode_hurt(const std::uint8_t *data, std::size_t length, RefereeHurt &out) noexcept;
bool referee_decode_shoot(const std::uint8_t *data, std::size_t length, RefereeShoot &out) noexcept;
bool
referee_decode_allowance(const std::uint8_t *data, std::size_t length, RefereeProjectileAllowance &out) noexcept;
bool referee_decode_rfid(const std::uint8_t *data, std::size_t length, RefereeRfid &out) noexcept;
bool referee_decode_dart_client(const std::uint8_t *data, std::size_t length, RefereeDartClient &out) noexcept;
bool referee_decode_ground_robots(const std::uint8_t *data, std::size_t length, RefereeGroundRobots &out) noexcept;
bool referee_decode_radar_mark(const std::uint8_t *data, std::size_t length, RefereeRadarMark &out) noexcept;
bool referee_decode_sentry_info(const std::uint8_t *data, std::size_t length, RefereeSentryInfo &out) noexcept;
bool referee_decode_radar_info(const std::uint8_t *data, std::size_t length, RefereeRadarInfo &out) noexcept;
bool referee_decode_map_command(const std::uint8_t *data, std::size_t length, RefereeMapCommand &out) noexcept;

} // namespace protocol

#endif // DRIVER_PROTOCOL_REFEREE_REFEREE_MESSAGES_HPP

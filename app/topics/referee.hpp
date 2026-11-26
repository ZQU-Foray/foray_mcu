#ifndef TOPICS_REFEREE_HPP
#define TOPICS_REFEREE_HPP

#include "hal/os/clock.hpp"
#include "middleware/topic/topic.hpp"

#include <cstdint>

// 裁判系统能力 referee::Referee 发布的 topic。
//
// 消息不算大：一台机器人稳态每秒约 40–50 帧（1–10 Hz），topic 只在对应命令到达时发布。
// 原始帧（0x0301 118 B、0x0310 300 B）不进 topic，留在能力的 Snapshot 里给调试器看。
// 单位统一成 SI：米、弧度、秒、焦耳、瓦、百分比按协议原值（字段名带 percent）。

namespace topics::referee
{

/** 比赛状态与结果（0x0001、0x0002）。 */
struct Match
{
    std::uint8_t game_type;     // 1 超级对抗、2 单项、3 ICRA、4 联盟 3V3、5 联盟步兵对抗
    std::uint8_t game_progress; // 0 未开始、1 准备、2 十五秒自检、3 五秒倒计时、4 比赛中、5 结算中
    std::uint16_t stage_remain_time_s;
    std::uint8_t winner;    // 0 平局、1 红方、2 蓝方；winner_valid 为假时无意义
    bool winner_valid;      // 收到过 0x0002
    bool timestamp_valid;   // NTP 时间有效（接上 NTP 后 sync_timestamp 才可信）
    std::uint64_t sync_timestamp_s;
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<Match> match{"referee.match"};

/**
 * 本机器人状态（0x0201 性能体系 + 0x0204 增益）。
 * 血量、热量、弹量这些选手端自己会显示，HUD 不重复画；这里给仲裁、发射、底盘与告警用。
 */
struct Self
{
    std::uint8_t robot_id;
    std::uint8_t level;
    std::uint16_t current_hp;
    std::uint16_t maximum_hp;
    float hp_ratio; // current / maximum，上限未知时为 0
    std::uint16_t shooter_cooling_per_s;
    std::uint16_t shooter_heat_limit;
    std::uint16_t chassis_power_limit_w;
    float bullet_speed_limit_mps;
    bool gimbal_output_24v;
    bool chassis_output_24v;
    bool shooter_output_24v;
    std::uint8_t recovery_buff_percent;
    std::uint16_t cooling_buff_per_s;
    std::uint8_t defence_buff_percent;
    std::uint8_t vulnerability_buff_percent;
    std::uint16_t attack_buff_percent;
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<Self> self{"referee.self"};

/** 缓冲能量与射击热量（0x0202 + 0x0201 的上限/冷却），附派生量。 */
struct Power
{
    std::uint16_t buffer_energy_j;
    std::uint16_t heat_17mm;
    std::uint16_t heat_42mm;
    std::uint16_t heat_limit;
    std::uint16_t cooling_per_s;
    std::uint16_t shots_left_17mm; // (heat_limit − heat_17mm) / heat_per_shot，向下取整
    float sustained_fire_hz;       // cooling_per_s / heat_per_shot
    bool overheat_warn;            // 再打一发就超限
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<Power> power{"referee.power"};

/** 允许发弹量与金币（0x0208）。 */
struct Ammo
{
    std::uint16_t allowance_17mm;
    std::uint16_t allowance_42mm;
    std::uint16_t remaining_gold;
    std::uint16_t allowance_fortress;
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<Ammo> ammo{"referee.ammo"};

/** 全队血量、伤害差与控制度（0x0003）。 */
struct Team
{
    std::uint16_t ally_1_hp;
    std::uint16_t ally_3_hp;
    std::uint16_t ally_4_hp;
    std::uint16_t ally_7_hp;
    std::uint16_t outpost_r_hp;
    std::uint16_t ally_base_hp;
    std::uint16_t outpost_b_hp;
    std::uint16_t enemy_base_hp;
    std::int16_t damage_difference;
    std::uint16_t ally_control_degree;
    std::uint16_t enemy_control_degree;
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<Team> team{"referee.team"};

/** 位置、朝向、RFID 与场地事件（0x0203、0x0209、0x0101）。 */
struct Field
{
    float x_m;
    float y_m;
    float angle_rad; // 测速模块朝向，场地系；正北为 0、逆时针为正（协议给的是度）
    bool position_valid;
    std::uint32_t rfid_status;
    std::uint16_t rfid_status_2;
    std::uint32_t event_data;
    std::uint32_t event_data_2;
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<Field> field{"referee.field"};

/** 命中、射击与判罚（0x0206、0x0207、0x0104），带发布序号。 */
struct Events
{
    std::uint32_t sequence; // 每次发布加 1，消费方按它判断有没有新事件
    std::uint8_t hit_armor_id;
    std::uint8_t hit_deduction_reason;
    std::uint16_t hit_sequence;
    std::int16_t hit_x_mm;
    std::int16_t hit_y_mm;
    std::uint32_t hit_count;
    std::uint8_t bullet_type;
    std::uint8_t shooter_number;
    std::uint8_t launching_frequency_hz;
    float initial_speed_mps;
    std::uint32_t shoot_count;
    std::uint8_t warning_level;
    std::uint8_t warning_robot_id;
    std::uint8_t warning_count;
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<Events> events{"referee.events"};

/** 链路状态与计数；裁判系统离线时 0x0301 也发不出去，不能靠 HUD 提示。 */
struct Link
{
    bool connected;
    bool port_ready;
    hal::os::Microseconds last_frame_us; // 0 表示还没收到过帧
    std::uint32_t received_bytes;
    std::uint32_t frames;
    std::uint32_t rejected;        // CRC8、CRC16、长度不符
    std::uint32_t unknown_commands;
    std::uint32_t discarded_bytes; // 重新同步时丢掉的字节
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<Link> link{"referee.link"};

/** 选手端小地图点选（0x0303）；服务器会重复发同一包，这里按内容去重。 */
struct MapCommand
{
    std::uint32_t sequence; // 内容变化时加 1
    float target_x_m;
    float target_y_m;
    std::uint8_t keyboard;
    std::uint8_t target_robot_id;
    std::uint16_t source_id;
    hal::os::Microseconds received_us;
};

inline topic::Topic<MapCommand> map_command{"referee.map_command"};

} // namespace topics::referee

#endif // TOPICS_REFEREE_HPP

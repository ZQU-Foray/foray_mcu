#ifndef BOARD_LINK_MESSAGES_HPP
#define BOARD_LINK_MESSAGES_HPP

#include <array>
#include <cstddef>
#include <cstdint>

// 板间链路协议 v1 的消息层：指令（云台 → 底盘，39 字节）与状态（底盘 → 云台，30 字节），
// 各带一个 12 字节的附加组，组号 0 表示没有。
// 字节序小端，浮点是 IEEE-754 binary32；只处理内存里的字节，不碰 topic 与外设。
// 检查顺序固定为长度、枚举、有限、范围，碰到第一个不合格就返回。

namespace board_link
{

inline constexpr std::uint8_t VERSION{1U};

/** 帧类型同时表示方向：指令云台 → 底盘，状态底盘 → 云台。 */
enum class FrameType : std::uint8_t
{
    COMMAND = 0x01U,
    STATE = 0x02U,
};

/** 指令里的底盘模式。 */
enum class Mode : std::uint8_t
{
    DISABLED = 0U,
    FOLLOW = 1U,
    SPIN = 2U,
    FREE = 3U,
};

/** 状态里的底盘状态机。 */
enum class ChassisState : std::uint8_t
{
    DISABLED = 0U,
    ALIGN = 1U,
    RUN = 2U,
};

namespace command_flag
{
inline constexpr std::uint8_t STOP{0x01U};
}

namespace state_flag
{
inline constexpr std::uint8_t SAFETY_LOCKED{0x01U};
inline constexpr std::uint8_t REFEREE_ONLINE{0x02U};
inline constexpr std::uint8_t POWER_METER_ONLINE{0x04U};
inline constexpr std::uint8_t POWER_LIMITED{0x08U};
} // namespace state_flag

inline constexpr std::size_t GROUP_DATA_SIZE{12U};
inline constexpr std::size_t COMMAND_PAYLOAD_SIZE{39U};
inline constexpr std::size_t STATE_PAYLOAD_SIZE{30U};
inline constexpr float MAX_SPEED_MPS{10.0F};
inline constexpr float MAX_RATE_RAD_PER_S{60.0F};
inline constexpr float MAX_YAW_JOINT_RAD{3.15F};

/** 附加组：组号与 12 字节内容，不足的部分补 0。 */
struct Group
{
    std::uint8_t id{0U}; // 0：没有
    std::array<std::uint8_t, GROUP_DATA_SIZE> data{};
};

/** 默认值就是"刚上电"该发的指令：急停、不出力。 */
struct Command
{
    Mode mode{Mode::DISABLED};
    std::uint8_t flags{command_flag::STOP};
    std::uint32_t arm_sequence{0U};
    float vx{0.0F};
    float vy{0.0F};
    float wz{0.0F};
    float yaw_joint{0.0F};
    float yaw_joint_rate{0.0F};
};

/** 默认值是"底盘还什么都不知道"：锁住、关节全按故障。 */
struct State
{
    std::uint16_t command_sequence{0U};
    ChassisState state{ChassisState::DISABLED};
    std::uint8_t flags{state_flag::SAFETY_LOCKED};
    std::uint8_t joint_fault{0xFFU};
    float vx{0.0F};
    float vy{0.0F};
    float wz{0.0F};
};

/** 解码结果：OK 之外的值说明消息该拒，测试与标准帧的期望一一对应。 */
enum class DecodeResult : std::uint8_t
{
    OK,
    WRONG_LENGTH,
    BAD_ENUM,
    NOT_FINITE,
    OUT_OF_RANGE,
};

/** 检查内容（不查长度）：合格返回 OK，否则返回第一个不合格的项。 */
[[nodiscard]] DecodeResult check_command(const Command &command) noexcept;
[[nodiscard]] DecodeResult check_state(const State &state) noexcept;

/** 编码不检查内容（发送方自己保证），长度分别是 39 字节与 30 字节。 */
void encode_command(const Command &command, const Group &group, std::uint8_t *payload) noexcept;
void encode_state(const State &state, const Group &group, std::uint8_t *payload) noexcept;

/** 解码：失败时 command / state 与 group 都不动。 */
[[nodiscard]] DecodeResult
decode_command(const std::uint8_t *payload, std::size_t length, Command &command, Group &group) noexcept;
[[nodiscard]] DecodeResult
decode_state(const std::uint8_t *payload, std::size_t length, State &state, Group &group) noexcept;

/** 状态帧附加组的组号：1–4 有内容，其余忽略（核心字段照用，不升版本）。 */
enum class StateGroupId : std::uint8_t
{
    NONE = 0U,
    SHOOTER = 1U,
    MATCH = 2U,
    POWER = 3U,
    MAP_COMMAND = 4U,
};

/** 组 1 发射：热量、弹速上限、发射机构 24 V。 */
struct ShooterGroup
{
    std::uint16_t heat_17mm{0U};
    std::uint16_t heat_limit{0U};
    std::uint16_t cooling_per_s{0U};
    float bullet_speed_limit_mps{0.0F};
    bool shooter_output_24v{false};
};

/** 组 2 比赛与机器人：号码、等级、比赛阶段、两块板的 24 V、剩余时间、血量、17 mm 允许发弹量。 */
struct MatchGroup
{
    std::uint8_t robot_id{0U};
    std::uint8_t level{0U};
    std::uint8_t game_progress{0U};
    bool gimbal_output_24v{false};
    bool chassis_output_24v{false};
    std::uint16_t stage_remain_time_s{0U};
    std::uint16_t current_hp{0U};
    std::uint16_t maximum_hp{0U};
    std::uint16_t allowance_17mm{0U};
};

/** 组 3 功率：底盘功率上限、缓冲能量、电流计实测总功率。 */
struct PowerGroup
{
    std::uint16_t chassis_power_limit_w{0U};
    std::uint16_t buffer_energy_j{0U};
    float total_power_w{0.0F};
};

/** 组 4 地图点选：序号、目标坐标、目标机器人号、键鼠位。 */
struct MapCommandGroup
{
    std::uint16_t sequence{0U};
    float target_x_m{0.0F};
    float target_y_m{0.0F};
    std::uint8_t target_robot_id{0U};
    std::uint8_t keyboard{0U};
};

/** 编码附加组：组号写进 Group::id，补齐字节写 0。 */
[[nodiscard]] Group encode_group(const ShooterGroup &group) noexcept;
[[nodiscard]] Group encode_group(const MatchGroup &group) noexcept;
[[nodiscard]] Group encode_group(const PowerGroup &group) noexcept;
[[nodiscard]] Group encode_group(const MapCommandGroup &group) noexcept;

/** 解码附加组：组号对、浮点有限才返回 true；失败时 out 不动，补齐字节不看。 */
[[nodiscard]] bool decode_group(const Group &group, ShooterGroup &out) noexcept;
[[nodiscard]] bool decode_group(const Group &group, MatchGroup &out) noexcept;
[[nodiscard]] bool decode_group(const Group &group, PowerGroup &out) noexcept;
[[nodiscard]] bool decode_group(const Group &group, MapCommandGroup &out) noexcept;

} // namespace board_link

#endif // BOARD_LINK_MESSAGES_HPP

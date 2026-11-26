#ifndef DRIVER_PROTOCOL_REFEREE_REFEREE_COMMANDS_HPP
#define DRIVER_PROTOCOL_REFEREE_REFEREE_COMMANDS_HPP

#include <array>
#include <cstddef>
#include <cstdint>

// 裁判系统串口协议 V1.0.0（2026-10-29）的命令码与数据段长度。
// 只列本仓会收到或发出的命令：长度范围供帧层核对，表外的命令由帧层计为未知并丢帧。

namespace protocol
{

/** 命令码（表 1-5）。 */
enum class RefereeCommand : std::uint16_t
{
    GAME_STATUS = 0x0001U,          // 比赛状态
    GAME_RESULT = 0x0002U,          // 比赛结果
    TEAM_HEALTH = 0x0003U,          // 机器人血量（相对己方）
    FIELD_EVENT = 0x0101U,          // 场地事件
    REFEREE_WARNING = 0x0104U,      // 裁判警告
    DART_INFO = 0x0105U,            // 飞镖发射相关
    ROBOT_STATUS = 0x0201U,         // 机器人性能体系
    POWER_HEAT = 0x0202U,           // 缓冲能量与射击热量
    ROBOT_POSITION = 0x0203U,       // 机器人位置与朝向
    ROBOT_BUFF = 0x0204U,           // 机器人增益
    HURT = 0x0206U,                 // 伤害状态
    SHOOT = 0x0207U,                // 实时射击
    PROJECTILE_ALLOWANCE = 0x0208U, // 允许发弹量与金币
    RFID = 0x0209U,                 // RFID 模块状态
    DART_CLIENT = 0x020AU,          // 飞镖选手端指令
    GROUND_ROBOTS = 0x020BU,        // 地面机器人位置（只发哨兵）
    RADAR_MARK = 0x020CU,           // 雷达标记进度（只发雷达）
    SENTRY_INFO = 0x020DU,          // 哨兵自主决策信息（只发哨兵）
    RADAR_INFO = 0x020EU,           // 雷达自主决策信息（只发雷达）
    INTERACTION = 0x0301U,          // 机器人交互数据（变长）
    MAP_COMMAND = 0x0303U,          // 选手端小地图交互
    MAP_ROBOTS = 0x0305U,           // 小地图机器人数据（雷达→选手端）
    MAP_PATH = 0x0307U,             // 小地图路径数据
    CUSTOM_MESSAGE = 0x0308U,       // 自定义短消息
    CUSTOM_DATA = 0x0310U,          // 机器人→自定义终端（图传链路）
    CUSTOM_CONTROL = 0x0311U,       // 自定义终端→机器人（图传链路）
    RADAR_POSITION = 0x0A01U,       // 雷达无线链路：对方位置
    RADAR_HEALTH = 0x0A02U,         // 雷达无线链路：对方血量
    RADAR_AMMO = 0x0A03U,           // 雷达无线链路：对方发弹量
    RADAR_STATUS = 0x0A04U,         // 雷达无线链路：对方宏观状态
    RADAR_BUFFS = 0x0A05U,          // 雷达无线链路：对方增益
    RADAR_KEY = 0x0A06U             // 雷达无线链路：对方干扰波密钥
};

/** 一条命令的数据段长度范围；定长命令的两个值相同。 */
struct RefereeCommandSpec
{
    RefereeCommand command;
    std::uint16_t minimum_data_length;
    std::uint16_t maximum_data_length;
};

/** 表 1-5 的长度（2027 版；与 2025 版不同的几条按本版写）。 */
inline constexpr std::array<RefereeCommandSpec, 32> REFEREE_COMMANDS{{
    {RefereeCommand::GAME_STATUS, 11U, 11U},
    {RefereeCommand::GAME_RESULT, 1U, 1U},
    {RefereeCommand::TEAM_HEALTH, 24U, 24U},
    {RefereeCommand::FIELD_EVENT, 8U, 8U},
    {RefereeCommand::REFEREE_WARNING, 3U, 3U},
    {RefereeCommand::DART_INFO, 3U, 3U},
    {RefereeCommand::ROBOT_STATUS, 17U, 17U},
    {RefereeCommand::POWER_HEAT, 14U, 14U},
    {RefereeCommand::ROBOT_POSITION, 12U, 12U},
    {RefereeCommand::ROBOT_BUFF, 7U, 7U},
    {RefereeCommand::HURT, 7U, 7U},
    {RefereeCommand::SHOOT, 7U, 7U},
    {RefereeCommand::PROJECTILE_ALLOWANCE, 8U, 8U},
    {RefereeCommand::RFID, 6U, 6U},
    {RefereeCommand::DART_CLIENT, 6U, 6U},
    {RefereeCommand::GROUND_ROBOTS, 40U, 40U},
    {RefereeCommand::RADAR_MARK, 2U, 2U},
    {RefereeCommand::SENTRY_INFO, 14U, 14U},
    {RefereeCommand::RADAR_INFO, 8U, 8U},
    {RefereeCommand::INTERACTION, 6U, 118U},
    {RefereeCommand::MAP_COMMAND, 12U, 12U},
    {RefereeCommand::MAP_ROBOTS, 48U, 48U},
    {RefereeCommand::MAP_PATH, 105U, 105U},
    {RefereeCommand::CUSTOM_MESSAGE, 34U, 34U},
    {RefereeCommand::CUSTOM_DATA, 300U, 300U},
    {RefereeCommand::CUSTOM_CONTROL, 60U, 60U},
    {RefereeCommand::RADAR_POSITION, 24U, 24U},
    {RefereeCommand::RADAR_HEALTH, 12U, 12U},
    {RefereeCommand::RADAR_AMMO, 10U, 10U},
    {RefereeCommand::RADAR_STATUS, 12U, 12U},
    {RefereeCommand::RADAR_BUFFS, 47U, 47U},
    {RefereeCommand::RADAR_KEY, 6U, 6U},
}};

inline constexpr std::size_t REFEREE_COMMAND_COUNT{REFEREE_COMMANDS.size()};

/** 表里最大的数据段长度（0x0310 的 300），帧层按它定缓冲。 */
constexpr std::uint16_t referee_maximum_data_length() noexcept
{
    std::uint16_t maximum = 0U;
    for (const RefereeCommandSpec &spec : REFEREE_COMMANDS)
    {
        if (spec.maximum_data_length > maximum)
        {
            maximum = spec.maximum_data_length;
        }
    }
    return maximum;
}

inline constexpr std::size_t REFEREE_MAXIMUM_DATA_LENGTH{referee_maximum_data_length()};

/** 命令在表里的下标；不在表里返回 REFEREE_COMMAND_COUNT。 */
constexpr std::size_t referee_command_index(std::uint16_t command) noexcept
{
    for (std::size_t index = 0U; index < REFEREE_COMMANDS.size(); ++index)
    {
        if (static_cast<std::uint16_t>(REFEREE_COMMANDS[index].command) == command)
        {
            return index;
        }
    }
    return REFEREE_COMMAND_COUNT;
}

/** 命令是否在表里。 */
constexpr bool referee_command_is_known(std::uint16_t command) noexcept
{
    return referee_command_index(command) != REFEREE_COMMAND_COUNT;
}

/** 数据段长度是否在命令的合法范围内；未知命令返回 false。 */
constexpr bool referee_command_accepts_length(std::uint16_t command, std::uint16_t data_length) noexcept
{
    const std::size_t index = referee_command_index(command);
    if (index == REFEREE_COMMAND_COUNT)
    {
        return false;
    }
    return data_length >= REFEREE_COMMANDS[index].minimum_data_length &&
           data_length <= REFEREE_COMMANDS[index].maximum_data_length;
}

/** 定长命令的确切长度；变长（0x0301）或未知命令返回 0。 */
constexpr std::uint16_t referee_command_exact_length(RefereeCommand command) noexcept
{
    const std::size_t index = referee_command_index(static_cast<std::uint16_t>(command));
    if (index == REFEREE_COMMAND_COUNT)
    {
        return 0U;
    }
    const RefereeCommandSpec &spec = REFEREE_COMMANDS[index];
    return spec.minimum_data_length == spec.maximum_data_length ? spec.minimum_data_length : 0U;
}

} // namespace protocol

#endif // DRIVER_PROTOCOL_REFEREE_REFEREE_COMMANDS_HPP

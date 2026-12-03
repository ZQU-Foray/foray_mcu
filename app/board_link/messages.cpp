#include "board_link/messages.hpp"

#include <cmath>
#include <cstring>

namespace board_link
{

namespace
{

static_assert(sizeof(float) == 4U, "协议里的浮点是 IEEE-754 单精度");

// 指令载荷的字段偏移（协议说明 §3.1）
constexpr std::size_t COMMAND_MODE_OFFSET{0U};
constexpr std::size_t COMMAND_FLAGS_OFFSET{1U};
constexpr std::size_t COMMAND_ARM_SEQUENCE_OFFSET{2U};
constexpr std::size_t COMMAND_VX_OFFSET{6U};
constexpr std::size_t COMMAND_VY_OFFSET{10U};
constexpr std::size_t COMMAND_WZ_OFFSET{14U};
constexpr std::size_t COMMAND_YAW_JOINT_OFFSET{18U};
constexpr std::size_t COMMAND_YAW_JOINT_RATE_OFFSET{22U};
constexpr std::size_t COMMAND_GROUP_OFFSET{26U};
constexpr std::size_t COMMAND_GROUP_DATA_OFFSET{27U};
static_assert(COMMAND_GROUP_DATA_OFFSET + GROUP_DATA_SIZE == COMMAND_PAYLOAD_SIZE, "组数据是载荷的最后 12 字节");

// 状态载荷的字段偏移（协议说明 §3.2）
constexpr std::size_t STATE_COMMAND_SEQUENCE_OFFSET{0U};
constexpr std::size_t STATE_STATE_OFFSET{2U};
constexpr std::size_t STATE_FLAGS_OFFSET{3U};
constexpr std::size_t STATE_JOINT_FAULT_OFFSET{4U};
constexpr std::size_t STATE_VX_OFFSET{5U};
constexpr std::size_t STATE_VY_OFFSET{9U};
constexpr std::size_t STATE_WZ_OFFSET{13U};
constexpr std::size_t STATE_GROUP_OFFSET{17U};
constexpr std::size_t STATE_GROUP_DATA_OFFSET{18U};
static_assert(STATE_GROUP_DATA_OFFSET + GROUP_DATA_SIZE == STATE_PAYLOAD_SIZE, "组数据是载荷的最后 12 字节");

// 状态附加组内各字段的偏移（协议说明 §3.3）
constexpr std::size_t SHOOTER_BULLET_SPEED_OFFSET{6U};
constexpr std::size_t SHOOTER_FLAGS_OFFSET{10U};
constexpr std::size_t MATCH_FLAGS_OFFSET{3U};
constexpr std::size_t MATCH_REMAIN_TIME_OFFSET{4U};
constexpr std::size_t MATCH_CURRENT_HP_OFFSET{6U};
constexpr std::size_t MATCH_MAXIMUM_HP_OFFSET{8U};
constexpr std::size_t MATCH_ALLOWANCE_OFFSET{10U};
constexpr std::size_t POWER_TOTAL_OFFSET{4U};
constexpr std::size_t MAP_TARGET_X_OFFSET{2U};
constexpr std::size_t MAP_TARGET_Y_OFFSET{6U};
constexpr std::size_t MAP_TARGET_ROBOT_OFFSET{10U};
constexpr std::size_t MAP_KEYBOARD_OFFSET{11U};

void put_u16(std::uint8_t *data, std::uint16_t value) noexcept
{
    data[0] = static_cast<std::uint8_t>(value & 0xFFU);
    data[1] = static_cast<std::uint8_t>(value >> 8U);
}

void put_u32(std::uint8_t *data, std::uint32_t value) noexcept
{
    data[0] = static_cast<std::uint8_t>(value & 0xFFU);
    data[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
    data[2] = static_cast<std::uint8_t>((value >> 16U) & 0xFFU);
    data[3] = static_cast<std::uint8_t>(value >> 24U);
}

std::uint16_t get_u16(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint16_t>(data[0] | (static_cast<std::uint16_t>(data[1]) << 8U));
}

std::uint32_t get_u32(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint32_t>(data[0]) | (static_cast<std::uint32_t>(data[1]) << 8U) |
           (static_cast<std::uint32_t>(data[2]) << 16U) | (static_cast<std::uint32_t>(data[3]) << 24U);
}

/** 浮点在位模式与值之间转：不用 reinterpret_cast、不用 union。 */
void put_f32(std::uint8_t *data, float value) noexcept
{
    std::uint32_t bits = 0U;
    std::memcpy(&bits, &value, sizeof(bits));
    put_u32(data, bits);
}

float get_f32(const std::uint8_t *data) noexcept
{
    const std::uint32_t bits = get_u32(data);
    float value = 0.0F;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

bool enum_fits(std::uint8_t value, std::uint8_t last) noexcept
{
    return value <= last;
}

} // namespace

DecodeResult check_command(const Command &command) noexcept
{
    if (!enum_fits(static_cast<std::uint8_t>(command.mode), static_cast<std::uint8_t>(Mode::FREE)))
    {
        return DecodeResult::BAD_ENUM;
    }
    if (!std::isfinite(command.vx) || !std::isfinite(command.vy) || !std::isfinite(command.wz) ||
        !std::isfinite(command.yaw_joint) || !std::isfinite(command.yaw_joint_rate))
    {
        return DecodeResult::NOT_FINITE;
    }
    if (std::fabs(command.vx) > MAX_SPEED_MPS || std::fabs(command.vy) > MAX_SPEED_MPS ||
        std::fabs(command.wz) > MAX_RATE_RAD_PER_S || std::fabs(command.yaw_joint) > MAX_YAW_JOINT_RAD ||
        std::fabs(command.yaw_joint_rate) > MAX_RATE_RAD_PER_S)
    {
        return DecodeResult::OUT_OF_RANGE;
    }
    return DecodeResult::OK;
}

DecodeResult check_state(const State &state) noexcept
{
    if (!enum_fits(static_cast<std::uint8_t>(state.state), static_cast<std::uint8_t>(ChassisState::RUN)))
    {
        return DecodeResult::BAD_ENUM;
    }
    if (!std::isfinite(state.vx) || !std::isfinite(state.vy) || !std::isfinite(state.wz))
    {
        return DecodeResult::NOT_FINITE;
    }
    if (std::fabs(state.vx) > MAX_SPEED_MPS || std::fabs(state.vy) > MAX_SPEED_MPS ||
        std::fabs(state.wz) > MAX_RATE_RAD_PER_S)
    {
        return DecodeResult::OUT_OF_RANGE;
    }
    return DecodeResult::OK;
}

void encode_command(const Command &command, const Group &group, std::uint8_t *payload) noexcept
{
    if (payload == nullptr)
    {
        return;
    }
    payload[COMMAND_MODE_OFFSET] = static_cast<std::uint8_t>(command.mode);
    payload[COMMAND_FLAGS_OFFSET] = command.flags;
    put_u32(payload + COMMAND_ARM_SEQUENCE_OFFSET, command.arm_sequence);
    put_f32(payload + COMMAND_VX_OFFSET, command.vx);
    put_f32(payload + COMMAND_VY_OFFSET, command.vy);
    put_f32(payload + COMMAND_WZ_OFFSET, command.wz);
    put_f32(payload + COMMAND_YAW_JOINT_OFFSET, command.yaw_joint);
    put_f32(payload + COMMAND_YAW_JOINT_RATE_OFFSET, command.yaw_joint_rate);
    payload[COMMAND_GROUP_OFFSET] = group.id;
    std::memcpy(payload + COMMAND_GROUP_DATA_OFFSET, group.data.data(), GROUP_DATA_SIZE);
}

void encode_state(const State &state, const Group &group, std::uint8_t *payload) noexcept
{
    if (payload == nullptr)
    {
        return;
    }
    put_u16(payload + STATE_COMMAND_SEQUENCE_OFFSET, state.command_sequence);
    payload[STATE_STATE_OFFSET] = static_cast<std::uint8_t>(state.state);
    payload[STATE_FLAGS_OFFSET] = state.flags;
    payload[STATE_JOINT_FAULT_OFFSET] = state.joint_fault;
    put_f32(payload + STATE_VX_OFFSET, state.vx);
    put_f32(payload + STATE_VY_OFFSET, state.vy);
    put_f32(payload + STATE_WZ_OFFSET, state.wz);
    payload[STATE_GROUP_OFFSET] = group.id;
    std::memcpy(payload + STATE_GROUP_DATA_OFFSET, group.data.data(), GROUP_DATA_SIZE);
}

DecodeResult decode_command(const std::uint8_t *payload, std::size_t length, Command &command, Group &group) noexcept
{
    if (payload == nullptr || length != COMMAND_PAYLOAD_SIZE)
    {
        return DecodeResult::WRONG_LENGTH;
    }
    // 枚举先按 uint8 读出来、比范围，合格再转成枚举
    const std::uint8_t mode = payload[COMMAND_MODE_OFFSET];
    if (!enum_fits(mode, static_cast<std::uint8_t>(Mode::FREE)))
    {
        return DecodeResult::BAD_ENUM;
    }

    Command decoded{};
    decoded.mode = static_cast<Mode>(mode);
    decoded.flags = payload[COMMAND_FLAGS_OFFSET];
    decoded.arm_sequence = get_u32(payload + COMMAND_ARM_SEQUENCE_OFFSET);
    decoded.vx = get_f32(payload + COMMAND_VX_OFFSET);
    decoded.vy = get_f32(payload + COMMAND_VY_OFFSET);
    decoded.wz = get_f32(payload + COMMAND_WZ_OFFSET);
    decoded.yaw_joint = get_f32(payload + COMMAND_YAW_JOINT_OFFSET);
    decoded.yaw_joint_rate = get_f32(payload + COMMAND_YAW_JOINT_RATE_OFFSET);
    const DecodeResult result = check_command(decoded);
    if (result != DecodeResult::OK)
    {
        return result;
    }

    Group decoded_group{};
    decoded_group.id = payload[COMMAND_GROUP_OFFSET];
    std::memcpy(decoded_group.data.data(), payload + COMMAND_GROUP_DATA_OFFSET, GROUP_DATA_SIZE);
    command = decoded;
    group = decoded_group;
    return DecodeResult::OK;
}

DecodeResult decode_state(const std::uint8_t *payload, std::size_t length, State &state, Group &group) noexcept
{
    if (payload == nullptr || length != STATE_PAYLOAD_SIZE)
    {
        return DecodeResult::WRONG_LENGTH;
    }
    const std::uint8_t chassis_state = payload[STATE_STATE_OFFSET];
    if (!enum_fits(chassis_state, static_cast<std::uint8_t>(ChassisState::RUN)))
    {
        return DecodeResult::BAD_ENUM;
    }

    State decoded{};
    decoded.command_sequence = get_u16(payload + STATE_COMMAND_SEQUENCE_OFFSET);
    decoded.state = static_cast<ChassisState>(chassis_state);
    decoded.flags = payload[STATE_FLAGS_OFFSET];
    decoded.joint_fault = payload[STATE_JOINT_FAULT_OFFSET];
    decoded.vx = get_f32(payload + STATE_VX_OFFSET);
    decoded.vy = get_f32(payload + STATE_VY_OFFSET);
    decoded.wz = get_f32(payload + STATE_WZ_OFFSET);
    const DecodeResult result = check_state(decoded);
    if (result != DecodeResult::OK)
    {
        return result;
    }

    Group decoded_group{};
    decoded_group.id = payload[STATE_GROUP_OFFSET];
    std::memcpy(decoded_group.data.data(), payload + STATE_GROUP_DATA_OFFSET, GROUP_DATA_SIZE);
    state = decoded;
    group = decoded_group;
    return DecodeResult::OK;
}

Group encode_group(const ShooterGroup &group) noexcept
{
    Group encoded{};
    encoded.id = static_cast<std::uint8_t>(StateGroupId::SHOOTER);
    put_u16(encoded.data.data(), group.heat_17mm);
    put_u16(encoded.data.data() + 2U, group.heat_limit);
    put_u16(encoded.data.data() + 4U, group.cooling_per_s);
    put_f32(encoded.data.data() + SHOOTER_BULLET_SPEED_OFFSET, group.bullet_speed_limit_mps);
    encoded.data[SHOOTER_FLAGS_OFFSET] = group.shooter_output_24v ? 0x01U : 0x00U;
    return encoded;
}

Group encode_group(const MatchGroup &group) noexcept
{
    Group encoded{};
    encoded.id = static_cast<std::uint8_t>(StateGroupId::MATCH);
    encoded.data[0] = group.robot_id;
    encoded.data[1] = group.level;
    encoded.data[2] = group.game_progress;
    encoded.data[MATCH_FLAGS_OFFSET] = static_cast<std::uint8_t>((group.gimbal_output_24v ? 0x01U : 0x00U) |
                                                                 (group.chassis_output_24v ? 0x02U : 0x00U));
    put_u16(encoded.data.data() + MATCH_REMAIN_TIME_OFFSET, group.stage_remain_time_s);
    put_u16(encoded.data.data() + MATCH_CURRENT_HP_OFFSET, group.current_hp);
    put_u16(encoded.data.data() + MATCH_MAXIMUM_HP_OFFSET, group.maximum_hp);
    put_u16(encoded.data.data() + MATCH_ALLOWANCE_OFFSET, group.allowance_17mm);
    return encoded;
}

Group encode_group(const PowerGroup &group) noexcept
{
    Group encoded{};
    encoded.id = static_cast<std::uint8_t>(StateGroupId::POWER);
    put_u16(encoded.data.data(), group.chassis_power_limit_w);
    put_u16(encoded.data.data() + 2U, group.buffer_energy_j);
    put_f32(encoded.data.data() + POWER_TOTAL_OFFSET, group.total_power_w);
    return encoded;
}

Group encode_group(const MapCommandGroup &group) noexcept
{
    Group encoded{};
    encoded.id = static_cast<std::uint8_t>(StateGroupId::MAP_COMMAND);
    put_u16(encoded.data.data(), group.sequence);
    put_f32(encoded.data.data() + MAP_TARGET_X_OFFSET, group.target_x_m);
    put_f32(encoded.data.data() + MAP_TARGET_Y_OFFSET, group.target_y_m);
    encoded.data[MAP_TARGET_ROBOT_OFFSET] = group.target_robot_id;
    encoded.data[MAP_KEYBOARD_OFFSET] = group.keyboard;
    return encoded;
}

bool decode_group(const Group &group, ShooterGroup &out) noexcept
{
    if (group.id != static_cast<std::uint8_t>(StateGroupId::SHOOTER))
    {
        return false;
    }
    ShooterGroup decoded{};
    decoded.heat_17mm = get_u16(group.data.data());
    decoded.heat_limit = get_u16(group.data.data() + 2U);
    decoded.cooling_per_s = get_u16(group.data.data() + 4U);
    decoded.bullet_speed_limit_mps = get_f32(group.data.data() + SHOOTER_BULLET_SPEED_OFFSET);
    if (!std::isfinite(decoded.bullet_speed_limit_mps))
    {
        return false;
    }
    decoded.shooter_output_24v = (group.data[SHOOTER_FLAGS_OFFSET] & 0x01U) != 0U;
    out = decoded;
    return true;
}

bool decode_group(const Group &group, MatchGroup &out) noexcept
{
    if (group.id != static_cast<std::uint8_t>(StateGroupId::MATCH))
    {
        return false;
    }
    MatchGroup decoded{};
    decoded.robot_id = group.data[0];
    decoded.level = group.data[1];
    decoded.game_progress = group.data[2];
    const std::uint8_t flags = group.data[MATCH_FLAGS_OFFSET];
    decoded.gimbal_output_24v = (flags & 0x01U) != 0U;
    decoded.chassis_output_24v = (flags & 0x02U) != 0U;
    decoded.stage_remain_time_s = get_u16(group.data.data() + MATCH_REMAIN_TIME_OFFSET);
    decoded.current_hp = get_u16(group.data.data() + MATCH_CURRENT_HP_OFFSET);
    decoded.maximum_hp = get_u16(group.data.data() + MATCH_MAXIMUM_HP_OFFSET);
    decoded.allowance_17mm = get_u16(group.data.data() + MATCH_ALLOWANCE_OFFSET);
    out = decoded;
    return true;
}

bool decode_group(const Group &group, PowerGroup &out) noexcept
{
    if (group.id != static_cast<std::uint8_t>(StateGroupId::POWER))
    {
        return false;
    }
    PowerGroup decoded{};
    decoded.chassis_power_limit_w = get_u16(group.data.data());
    decoded.buffer_energy_j = get_u16(group.data.data() + 2U);
    decoded.total_power_w = get_f32(group.data.data() + POWER_TOTAL_OFFSET);
    if (!std::isfinite(decoded.total_power_w))
    {
        return false;
    }
    out = decoded;
    return true;
}

bool decode_group(const Group &group, MapCommandGroup &out) noexcept
{
    if (group.id != static_cast<std::uint8_t>(StateGroupId::MAP_COMMAND))
    {
        return false;
    }
    MapCommandGroup decoded{};
    decoded.sequence = get_u16(group.data.data());
    decoded.target_x_m = get_f32(group.data.data() + MAP_TARGET_X_OFFSET);
    decoded.target_y_m = get_f32(group.data.data() + MAP_TARGET_Y_OFFSET);
    if (!std::isfinite(decoded.target_x_m) || !std::isfinite(decoded.target_y_m))
    {
        return false;
    }
    decoded.target_robot_id = group.data[MAP_TARGET_ROBOT_OFFSET];
    decoded.keyboard = group.data[MAP_KEYBOARD_OFFSET];
    out = decoded;
    return true;
}

} // namespace board_link

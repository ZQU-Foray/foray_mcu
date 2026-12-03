// app_board_link 的消息层：对照独立生成的标准帧，逐字段核对指令、状态与四个附加组；
// 该拒的向量核对结果与"输出参数不动"，另外核对 check_* 的边界与组的轮换。
#include "board_link/group_rotation.hpp"
#include "board_link/messages.hpp"
#include "driver/protocol/board_link/board_link_frame.hpp"
#include "unit/board_link/golden.hpp"

#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <string>
#include <vector>

namespace
{

using board_link::ChassisState;
using board_link::Command;
using board_link::DecodeResult;
using board_link::FrameType;
using board_link::Group;
using board_link::MapCommandGroup;
using board_link::MatchGroup;
using board_link::Mode;
using board_link::PowerGroup;
using board_link::ShooterGroup;
using board_link::State;
using protocol::BoardLinkFrameParser;
using protocol::encode_board_link_frame;

void require(bool condition, const std::string &message)
{
    if (!condition)
    {
        std::fprintf(stderr, "%s\n", message.c_str());
        assert(false);
    }
}

bool same_float(float left, float right)
{
    std::uint32_t left_bits = 0U;
    std::uint32_t right_bits = 0U;
    std::memcpy(&left_bits, &left, sizeof(left_bits));
    std::memcpy(&right_bits, &right, sizeof(right_bits));
    return left_bits == right_bits;
}

bool same_command(const Command &left, const Command &right)
{
    return left.mode == right.mode && left.flags == right.flags && left.arm_sequence == right.arm_sequence &&
           same_float(left.vx, right.vx) && same_float(left.vy, right.vy) && same_float(left.wz, right.wz) &&
           same_float(left.yaw_joint, right.yaw_joint) && same_float(left.yaw_joint_rate, right.yaw_joint_rate);
}

bool same_state(const State &left, const State &right)
{
    return left.command_sequence == right.command_sequence && left.state == right.state && left.flags == right.flags &&
           left.joint_fault == right.joint_fault && same_float(left.vx, right.vx) && same_float(left.vy, right.vy) &&
           same_float(left.wz, right.wz);
}

bool same_group(const Group &left, const Group &right)
{
    return left.id == right.id && left.data == right.data;
}

Group make_group(std::uint8_t id, std::initializer_list<std::uint8_t> bytes)
{
    Group group{};
    group.id = id;
    std::size_t index = 0U;
    for (const std::uint8_t value : bytes)
    {
        assert(index < board_link::GROUP_DATA_SIZE);
        group.data[index] = value;
        ++index;
    }
    return group;
}

Group pattern_group(std::uint8_t id, std::uint8_t start)
{
    Group group{};
    group.id = id;
    for (std::size_t index = 0U; index < board_link::GROUP_DATA_SIZE; ++index)
    {
        group.data[index] = static_cast<std::uint8_t>(start + index);
    }
    return group;
}

BoardLinkFrameParser::Frame parse(const golden::Table &table, const char *name)
{
    const golden::Vector &vector = golden::get(table, name);
    BoardLinkFrameParser parser;
    parser.push(vector.bytes.data(), vector.bytes.size());
    BoardLinkFrameParser::Frame frame{};
    require(parser.pop(frame), std::string{name} + "：帧层取不出帧");
    return frame;
}

// 表里的期望值：字段顺序 mode、flags、arm_sequence、vx、vy、wz、yaw_joint、yaw_joint_rate
struct CommandCase
{
    const char *name;
    Command command;
    Group group;
};

const CommandCase COMMAND_CASES[] = {
    {"command_default", Command{}, Group{}},
    {"command_follow", Command{Mode::FOLLOW, 0x00U, 7U, 1.5F, -0.75F, 0.0F, 0.5F, -2.25F}, Group{}},
    {"command_spin", Command{Mode::SPIN, 0x00U, 8U, 0.25F, 2.0F, 12.5F, -3.140625F, 20.0F}, Group{}},
    {"command_limits", Command{Mode::FREE, 0x00U, 0xFFFFFFFFU, 10.0F, -10.0F, -60.0F, 3.15F, 60.0F}, Group{}},
    {"command_group", Command{Mode::FREE, 0x00U, 9U, -1.0F, 0.5F, 3.0F, 1.0F, 0.0F}, pattern_group(1U, 0x10U)},
};

struct StateCase
{
    const char *name;
    State state;
    Group group;
};

State make_state(ChassisState chassis_state, std::uint8_t flags, std::uint8_t joint_fault, float vx, float vy, float wz)
{
    State state{};
    state.command_sequence = 0U;
    state.state = chassis_state;
    state.flags = flags;
    state.joint_fault = joint_fault;
    state.vx = vx;
    state.vy = vy;
    state.wz = wz;
    return state;
}

State with_sequence(State state, std::uint16_t sequence)
{
    state.command_sequence = sequence;
    return state;
}

std::vector<StateCase> state_cases()
{
    std::vector<StateCase> cases;
    cases.push_back({"state_default", with_sequence(State{}, 0U), Group{}});

    const ShooterGroup shooter{120U, 240U, 40U, 25.0F, true};
    const State shooter_state = make_state(ChassisState::RUN, 0x02U, 0x00U, 1.25F, -0.5F, 0.75F);
    cases.push_back({"state_shooter", with_sequence(shooter_state, 1U), board_link::encode_group(shooter)});

    const MatchGroup match{3U, 2U, 4U, true, true, 299U, 150U, 200U, 300U};
    cases.push_back({"state_match",
                     with_sequence(make_state(ChassisState::RUN, 0x06U, 0x00U, 0.0F, 0.0F, 0.0F), 2U),
                     board_link::encode_group(match)});

    const PowerGroup power{80U, 60U, 72.5F};
    cases.push_back({"state_power",
                     with_sequence(make_state(ChassisState::ALIGN, 0x0EU, 0x10U, 0.0F, 0.0F, 0.0F), 3U),
                     board_link::encode_group(power)});

    const MapCommandGroup map{5U, 12.5F, -3.75F, 7U, 0x51U};
    cases.push_back({"state_map",
                     with_sequence(make_state(ChassisState::RUN, 0x02U, 0x00U, 0.0F, 0.0F, 0.0F), 4U),
                     board_link::encode_group(map)});

    cases.push_back({"state_locked",
                     with_sequence(make_state(ChassisState::DISABLED, 0x0FU, 0xA5U, -10.0F, 10.0F, 60.0F), 0xFFFFU),
                     Group{}});

    // 不认识的组号：核心字段照用，组原样带出来
    cases.push_back(
        {"state_unknown_group",
         with_sequence(make_state(ChassisState::RUN, 0x00U, 0x00U, 0.0F, 0.0F, 0.0F), 6U),
         make_group(9U, {0xAAU, 0xAAU, 0xAAU, 0xAAU, 0xAAU, 0xAAU, 0xAAU, 0xAAU, 0xAAU, 0xAAU, 0xAAU, 0xAAU})});
    return cases;
}

void every_command_vector_decodes(const golden::Table &table)
{
    for (const CommandCase &testcase : COMMAND_CASES)
    {
        const std::string name{testcase.name};
        const BoardLinkFrameParser::Frame frame = parse(table, testcase.name);
        require(frame.type == static_cast<std::uint8_t>(FrameType::COMMAND), name + "：类型不是指令");
        require(frame.version == board_link::VERSION, name + "：版本不是 1");

        Command command{};
        Group group{};
        const DecodeResult result = board_link::decode_command(frame.payload.data(), frame.length, command, group);
        require(result == DecodeResult::OK, name + "：解码结果不是 OK");
        require(same_command(command, testcase.command), name + "：指令字段与表里的不一致");
        require(same_group(group, testcase.group), name + "：附加组与表里的不一致");

        // 用表里的值编码：载荷逐字节相同，整帧与标准帧逐字节相同
        std::array<std::uint8_t, board_link::COMMAND_PAYLOAD_SIZE> payload{};
        board_link::encode_command(testcase.command, testcase.group, payload.data());
        require(std::memcmp(payload.data(), frame.payload.data(), payload.size()) == 0,
                name + "：编码的载荷与标准帧不一致");

        std::array<std::uint8_t, BoardLinkFrameParser::MAX_FRAME_SIZE> encoded{};
        const std::size_t length = encode_board_link_frame(
            frame.version, frame.type, frame.sequence, payload.data(), payload.size(), encoded.data(), encoded.size());
        const golden::Vector &vector = golden::get(table, testcase.name);
        require(length == vector.bytes.size() && std::memcmp(encoded.data(), vector.bytes.data(), length) == 0,
                name + "：组出来的整帧与标准帧不一致");
    }
}

void every_state_vector_decodes(const golden::Table &table)
{
    for (const StateCase &testcase : state_cases())
    {
        const std::string name{testcase.name};
        const BoardLinkFrameParser::Frame frame = parse(table, testcase.name);
        require(frame.type == static_cast<std::uint8_t>(FrameType::STATE), name + "：类型不是状态");
        require(frame.version == board_link::VERSION, name + "：版本不是 1");

        State state{};
        Group group{};
        const DecodeResult result = board_link::decode_state(frame.payload.data(), frame.length, state, group);
        require(result == DecodeResult::OK, name + "：解码结果不是 OK");
        require(same_state(state, testcase.state), name + "：状态字段与表里的不一致");
        require(same_group(group, testcase.group), name + "：附加组与表里的不一致");

        std::array<std::uint8_t, board_link::STATE_PAYLOAD_SIZE> payload{};
        board_link::encode_state(testcase.state, testcase.group, payload.data());
        require(std::memcmp(payload.data(), frame.payload.data(), payload.size()) == 0,
                name + "：编码的载荷与标准帧不一致");

        std::array<std::uint8_t, BoardLinkFrameParser::MAX_FRAME_SIZE> encoded{};
        const std::size_t length = encode_board_link_frame(
            frame.version, frame.type, frame.sequence, payload.data(), payload.size(), encoded.data(), encoded.size());
        const golden::Vector &vector = golden::get(table, testcase.name);
        require(length == vector.bytes.size() && std::memcmp(encoded.data(), vector.bytes.data(), length) == 0,
                name + "：组出来的整帧与标准帧不一致");
    }
}

struct RejectCase
{
    const char *name;
    DecodeResult expect;
};

const RejectCase COMMAND_REJECTS[] = {
    {"command_vx_over", DecodeResult::OUT_OF_RANGE},
    {"command_rate_over", DecodeResult::OUT_OF_RANGE},
    {"command_yaw_over", DecodeResult::OUT_OF_RANGE},
    {"command_nan", DecodeResult::NOT_FINITE},
    {"command_inf", DecodeResult::NOT_FINITE},
    {"command_bad_mode", DecodeResult::BAD_ENUM},
    {"command_short", DecodeResult::WRONG_LENGTH},
};

const RejectCase STATE_REJECTS[] = {
    {"state_bad_state", DecodeResult::BAD_ENUM},
    {"state_nan", DecodeResult::NOT_FINITE},
    {"state_over", DecodeResult::OUT_OF_RANGE},
    {"state_long", DecodeResult::WRONG_LENGTH},
};

void rejecting_vectors_leave_outputs_untouched(const golden::Table &table)
{
    for (const RejectCase &testcase : COMMAND_REJECTS)
    {
        const std::string name{testcase.name};
        const BoardLinkFrameParser::Frame frame = parse(table, testcase.name);

        // 哨兵：解码失败时输出参数不能动
        Command command{Mode::FREE, 0xA5U, 0xDEADBEEFU, 123.0F, -123.0F, 7.0F, -7.0F, 0.25F};
        Group group = make_group(7U, {1U, 2U, 3U});
        const DecodeResult result = board_link::decode_command(frame.payload.data(), frame.length, command, group);
        require(result == testcase.expect, name + "：解码结果与期望不同");
        require(same_command(command, Command{Mode::FREE, 0xA5U, 0xDEADBEEFU, 123.0F, -123.0F, 7.0F, -7.0F, 0.25F}),
                name + "：失败时指令被改了");
        require(same_group(group, make_group(7U, {1U, 2U, 3U})), name + "：失败时附加组被改了");
    }
    for (const RejectCase &testcase : STATE_REJECTS)
    {
        const std::string name{testcase.name};
        const BoardLinkFrameParser::Frame frame = parse(table, testcase.name);

        State state = make_state(ChassisState::RUN, 0xFFU, 0x00U, 5.0F, -5.0F, 9.0F);
        state.command_sequence = 0xABCDU;
        Group group = make_group(7U, {4U, 5U, 6U});
        const DecodeResult result = board_link::decode_state(frame.payload.data(), frame.length, state, group);
        require(result == testcase.expect, name + "：解码结果与期望不同");
        require(
            same_state(state, with_sequence(make_state(ChassisState::RUN, 0xFFU, 0x00U, 5.0F, -5.0F, 9.0F), 0xABCDU)),
            name + "：失败时状态被改了");
        require(same_group(group, make_group(7U, {4U, 5U, 6U})), name + "：失败时附加组被改了");
    }
}

void message_layer_ignores_version(const golden::Table &table)
{
    const BoardLinkFrameParser::Frame frame = parse(table, "command_version_2");
    require(frame.version == 2U, "command_version_2：帧层交出的版本不是 2");
    require(frame.type == static_cast<std::uint8_t>(FrameType::COMMAND), "command_version_2：类型不是指令");

    // 版本由两端判，消息层不管
    Command command{};
    Group group{};
    require(board_link::decode_command(frame.payload.data(), frame.length, command, group) == DecodeResult::OK,
            "command_version_2：消息层不该管版本");
    require(same_command(command, Command{Mode::FOLLOW, 0x00U, 7U, 1.5F, -0.75F, 0.0F, 0.5F, -2.25F}),
            "command_version_2：命令字段与 command_follow 不同");
}

void groups_decode(const golden::Table &table)
{
    {
        const BoardLinkFrameParser::Frame frame = parse(table, "state_shooter");
        State state{};
        Group group{};
        require(board_link::decode_state(frame.payload.data(), frame.length, state, group) == DecodeResult::OK,
                "state_shooter：解码失败");
        ShooterGroup shooter{};
        require(board_link::decode_group(group, shooter), "state_shooter：发射组解不出来");
        require(shooter.heat_17mm == 120U && shooter.heat_limit == 240U && shooter.cooling_per_s == 40U,
                "state_shooter：热量字段不对");
        require(same_float(shooter.bullet_speed_limit_mps, 25.0F) && shooter.shooter_output_24v,
                "state_shooter：弹速或 24 V 不对");
        MatchGroup match{};
        require(!board_link::decode_group(group, match), "state_shooter：换一个组类型不该解开");
        PowerGroup power{};
        require(!board_link::decode_group(group, power), "state_shooter：换一个组类型不该解开");
        MapCommandGroup map{};
        require(!board_link::decode_group(group, map), "state_shooter：换一个组类型不该解开");
    }
    {
        const BoardLinkFrameParser::Frame frame = parse(table, "state_match");
        State state{};
        Group group{};
        require(board_link::decode_state(frame.payload.data(), frame.length, state, group) == DecodeResult::OK,
                "state_match：解码失败");
        MatchGroup match{};
        require(board_link::decode_group(group, match), "state_match：比赛组解不出来");
        require(match.robot_id == 3U && match.level == 2U && match.game_progress == 4U,
                "state_match：号码/等级/阶段不对");
        require(match.gimbal_output_24v && match.chassis_output_24v, "state_match：24 V 标志不对");
        require(match.stage_remain_time_s == 299U && match.current_hp == 150U && match.maximum_hp == 200U &&
                    match.allowance_17mm == 300U,
                "state_match：时间/血量/弹量不对");
        ShooterGroup shooter{};
        require(!board_link::decode_group(group, shooter), "state_match：换一个组类型不该解开");
    }
    {
        const BoardLinkFrameParser::Frame frame = parse(table, "state_power");
        State state{};
        Group group{};
        require(board_link::decode_state(frame.payload.data(), frame.length, state, group) == DecodeResult::OK,
                "state_power：解码失败");
        PowerGroup power{};
        require(board_link::decode_group(group, power), "state_power：功率组解不出来");
        require(power.chassis_power_limit_w == 80U && power.buffer_energy_j == 60U,
                "state_power：功率上限或缓冲能量不对");
        require(same_float(power.total_power_w, 72.5F), "state_power：总功率不对");
        MapCommandGroup map{};
        require(!board_link::decode_group(group, map), "state_power：换一个组类型不该解开");
    }
    {
        const BoardLinkFrameParser::Frame frame = parse(table, "state_map");
        State state{};
        Group group{};
        require(board_link::decode_state(frame.payload.data(), frame.length, state, group) == DecodeResult::OK,
                "state_map：解码失败");
        MapCommandGroup map{};
        require(board_link::decode_group(group, map), "state_map：地图组解不出来");
        require(map.sequence == 5U && same_float(map.target_x_m, 12.5F) && same_float(map.target_y_m, -3.75F),
                "state_map：序号或坐标不对");
        require(map.target_robot_id == 7U && map.keyboard == 0x51U, "state_map：目标号或键鼠位不对");
        ShooterGroup shooter{};
        require(!board_link::decode_group(group, shooter), "state_map：换一个组类型不该解开");
    }
}

void unknown_group_is_ignored(const golden::Table &table)
{
    const BoardLinkFrameParser::Frame frame = parse(table, "state_unknown_group");
    State state{};
    Group group{};
    require(board_link::decode_state(frame.payload.data(), frame.length, state, group) == DecodeResult::OK,
            "state_unknown_group：核心字段该照用");
    require(group.id == 9U && state.state == ChassisState::RUN, "state_unknown_group：组号或状态不对");

    ShooterGroup shooter{};
    MatchGroup match{};
    PowerGroup power{};
    MapCommandGroup map{};
    require(!board_link::decode_group(group, shooter) && !board_link::decode_group(group, match) &&
                !board_link::decode_group(group, power) && !board_link::decode_group(group, map),
            "state_unknown_group：四个组类型都不该解开");
}

void group_with_nan_is_rejected(const golden::Table &table)
{
    const BoardLinkFrameParser::Frame frame = parse(table, "state_group_nan");
    State state{};
    Group group{};
    // 组里的浮点不合格：只丢这一组，核心字段照用
    require(board_link::decode_state(frame.payload.data(), frame.length, state, group) == DecodeResult::OK,
            "state_group_nan：核心字段该照用");
    require(group.id == 1U && state.command_sequence == 7U, "state_group_nan：组号或回显序号不对");
    ShooterGroup shooter{};
    require(!board_link::decode_group(group, shooter), "state_group_nan：弹速为 NaN 的组不该解开");
}

void defaults_match_the_vectors(const golden::Table &table)
{
    // 默认值就是上电后要发的指令 / 底盘还什么都不知道的状态
    const BoardLinkFrameParser::Frame command_frame = parse(table, "command_default");
    std::array<std::uint8_t, board_link::COMMAND_PAYLOAD_SIZE> command_payload{};
    board_link::encode_command(Command{}, Group{}, command_payload.data());
    require(std::memcmp(command_payload.data(), command_frame.payload.data(), command_payload.size()) == 0,
            "Command{} 的编码与 command_default 不同");

    const BoardLinkFrameParser::Frame state_frame = parse(table, "state_default");
    std::array<std::uint8_t, board_link::STATE_PAYLOAD_SIZE> state_payload{};
    board_link::encode_state(State{}, Group{}, state_payload.data());
    require(std::memcmp(state_payload.data(), state_frame.payload.data(), state_payload.size()) == 0,
            "State{} 的编码与 state_default 不同");
}

void checks_agree_with_decoding()
{
    // 边界值正好合格：10 m/s、60 rad/s、3.15 rad
    Command edge{Mode::FREE, 0x00U, 0xFFFFFFFFU, 10.0F, -10.0F, 60.0F, 3.15F, -60.0F};
    require(board_link::check_command(edge) == DecodeResult::OK, "边界上的指令该合格");
    State state_edge = make_state(ChassisState::RUN, 0xFFU, 0xFFU, -10.0F, 10.0F, 60.0F);
    require(board_link::check_state(state_edge) == DecodeResult::OK, "边界上的状态该合格");

    Command command = edge;
    command.vx = 10.0009765625F;
    require(board_link::check_command(command) == DecodeResult::OUT_OF_RANGE, "vx 越界该是 OUT_OF_RANGE");
    command = edge;
    command.yaw_joint = 3.25F;
    require(board_link::check_command(command) == DecodeResult::OUT_OF_RANGE, "yaw_joint 越界该是 OUT_OF_RANGE");
    command = edge;
    command.yaw_joint_rate = -60.5F;
    require(board_link::check_command(command) == DecodeResult::OUT_OF_RANGE, "yaw_joint_rate 越界该是 OUT_OF_RANGE");
    command = edge;
    command.vy = std::numeric_limits<float>::quiet_NaN();
    require(board_link::check_command(command) == DecodeResult::NOT_FINITE, "NaN 该是 NOT_FINITE");
    command = edge;
    command.wz = std::numeric_limits<float>::infinity();
    require(board_link::check_command(command) == DecodeResult::NOT_FINITE, "Inf 该是 NOT_FINITE");
    command = edge;
    command.mode = static_cast<Mode>(4U);
    require(board_link::check_command(command) == DecodeResult::BAD_ENUM, "越界的 mode 该是 BAD_ENUM");

    State state = state_edge;
    state.wz = 60.5F;
    require(board_link::check_state(state) == DecodeResult::OUT_OF_RANGE, "wz 越界该是 OUT_OF_RANGE");
    state = state_edge;
    state.vx = std::numeric_limits<float>::quiet_NaN();
    require(board_link::check_state(state) == DecodeResult::NOT_FINITE, "状态里的 NaN 该是 NOT_FINITE");
    state = state_edge;
    state.state = static_cast<ChassisState>(3U);
    require(board_link::check_state(state) == DecodeResult::BAD_ENUM, "越界的底盘状态该是 BAD_ENUM");
}

void rotation_walks_slots()
{
    board_link::GroupRotation rotation;
    require(rotation.next().id == 0U, "空轮换该给组 0");

    Group one{};
    one.id = 1U;
    one.data[0] = 0x11U;
    Group two{};
    two.id = 2U;
    two.data[0] = 0x22U;
    Group three{};
    three.id = 3U;
    three.data[0] = 0x33U;

    require(rotation.set(one) && rotation.set(three), "组 1、3 该存进去");
    require(rotation.next().id == 1U && rotation.next().id == 3U, "只有 1、3 时该是 1、3");
    require(rotation.next().id == 1U && rotation.next().id == 3U, "轮换该一直 1、3 交替");

    // 再放 2：从上次给出的槽之后找起，1、2、3
    require(rotation.set(two), "组 2 该存进去");
    require(rotation.next().id == 1U && rotation.next().id == 2U && rotation.next().id == 3U,
            "放了 2 之后该是 1、2、3");
    require(rotation.next().id == 1U, "转回组 1");

    // 组号 0 与 5 不存
    Group none{};
    require(!rotation.set(none), "组号 0 不该存");
    Group five{};
    five.id = 5U;
    require(!rotation.set(five), "组号 5 不该存");

    // 同一个组号覆盖内容、不影响轮到谁
    one.data[0] = 0x99U;
    require(rotation.set(one), "组 1 该能覆盖");
    require(rotation.next().id == 2U && rotation.next().id == 3U, "覆盖组 1 之后轮换位置不变");
    const Group again = rotation.next();
    require(again.id == 1U && again.data[0] == 0x99U, "覆盖后的内容该是新的");

    rotation.clear();
    require(rotation.next().id == 0U, "清空之后该给组 0");
    require(rotation.set(three) && rotation.next().id == 3U, "清空之后从组 1 开始找");
}

} // namespace

int main()
{
    const golden::Table table = golden::load();
    every_command_vector_decodes(table);
    every_state_vector_decodes(table);
    rejecting_vectors_leave_outputs_untouched(table);
    message_layer_ignores_version(table);
    groups_decode(table);
    unknown_group_is_ignored(table);
    group_with_nan_is_rejected(table);
    defaults_match_the_vectors(table);
    checks_agree_with_decoding();
    rotation_walks_slots();
    std::puts("board_link_messages: 全部通过");
    return 0;
}

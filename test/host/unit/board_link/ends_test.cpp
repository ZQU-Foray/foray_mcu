// 板间链路的两端在 platform/mock 上：云台端与底盘端各占一个替身 UART，测试在两者之间搬字节，
// 扮演一对 RS485 线。每轮按"云台 step → 搬 0→1 → 底盘 step → 搬 1→0 → 时间加 1 ms"走，
// 这样往返正好 1 ms。Wiring 加回声、丢指令、丢状态、扣住状态帧、插杂字节几个开关。
#include "board_link/chassis_end.hpp"
#include "board_link/gimbal_end.hpp"
#include "mock_hal.hpp"

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>
#include <vector>

namespace
{

using board_link::ChassisEnd;
using board_link::ChassisState;
using board_link::Command;
using board_link::DecodeResult;
using board_link::FrameType;
using board_link::GimbalEnd;
using board_link::Group;
using board_link::MapCommandGroup;
using board_link::MatchGroup;
using board_link::Mode;
using board_link::PowerGroup;
using board_link::ShooterGroup;
using board_link::State;
using protocol::BoardLinkFrameParser;
using protocol::encode_board_link_frame;

constexpr hal::os::Microseconds MS{1000U};
constexpr GimbalEnd::Parameters GIMBAL_PARAMETERS{2000U, 4000U, 20000U};
constexpr ChassisEnd::Parameters CHASSIS_PARAMETERS{50000U};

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

bool same_state_fields(const State &left, const State &right)
{
    return left.state == right.state && left.flags == right.flags && left.joint_fault == right.joint_fault &&
           same_float(left.vx, right.vx) && same_float(left.vy, right.vy) && same_float(left.wz, right.wz);
}

std::vector<std::uint8_t> take(mock::uart::Port &port)
{
    std::array<std::uint8_t, 512> buffer{};
    const std::size_t length = port.take_written(buffer.data(), buffer.size());
    if (port.write_pending())
    {
        require(port.complete_write(false), "替身 UART 的发送结束失败");
    }
    return {buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(length)};
}

void deliver(mock::uart::Port &port, const std::vector<std::uint8_t> &bytes)
{
    if (!bytes.empty())
    {
        require(port.inject(bytes.data(), bytes.size()) == bytes.size(), "替身 UART 的接收队列满了");
    }
}

/** 线路上的开关：回声、丢指令、丢状态、每帧指令前插几个杂字节。 */
struct Wiring
{
    bool echo{false};
    bool drop_command{false};
    bool drop_state{false};
    std::size_t garbage_bytes{0U};
};

/** 两块板：云台端与底盘端，各按 1 ms 一轮 step，中间由 cycle() 搬字节。 */
struct Rig
{
    mock::uart::Port gimbal_port;
    mock::uart::Port chassis_port;
    GimbalEnd gimbal;
    ChassisEnd chassis;
    hal::os::Microseconds now{0U};
    std::size_t hold_states{0U};           // 还要扣住几帧状态
    std::vector<std::uint8_t> held_states; // 扣住的那几帧的字节

    Rig()
    {
        require(gimbal.init(GimbalEnd::Config{&gimbal_port, GIMBAL_PARAMETERS}), "云台端 init 失败");
        require(chassis.init(ChassisEnd::Config{&chassis_port, CHASSIS_PARAMETERS}), "底盘端 init 失败");
    }

    void cycle(const Wiring &wiring = Wiring{})
    {
        gimbal.step(now);

        const std::vector<std::uint8_t> commands = take(gimbal_port);
        if (wiring.echo)
        {
            deliver(gimbal_port, commands);
        }
        if (!wiring.drop_command && !commands.empty())
        {
            std::vector<std::uint8_t> bytes(wiring.garbage_bytes, 0x11U); // 杂字节里没有帧头
            bytes.insert(bytes.end(), commands.begin(), commands.end());
            deliver(chassis_port, bytes);
        }

        chassis.step(now);

        const std::vector<std::uint8_t> states = take(chassis_port);
        if (wiring.echo)
        {
            deliver(chassis_port, states);
        }
        if (!wiring.drop_state && !states.empty())
        {
            if (hold_states > 0U)
            {
                --hold_states;
                held_states.insert(held_states.end(), states.begin(), states.end());
            }
            else
            {
                // 扣住的旧帧排在前面：总线上的先后本来就是上一帧先回完
                std::vector<std::uint8_t> bytes = held_states;
                bytes.insert(bytes.end(), states.begin(), states.end());
                held_states.clear();
                deliver(gimbal_port, bytes);
            }
        }
        now += MS;
    }

    void run(std::size_t cycles, const Wiring &wiring = Wiring{})
    {
        for (std::size_t index = 0U; index < cycles; ++index)
        {
            cycle(wiring);
        }
    }
};

/** 一帧状态：帧层取出、版本类型对、消息层解出来。 */
struct Reply
{
    State state{};
    Group group{};
};

Reply parse_state_frame(const std::vector<std::uint8_t> &bytes)
{
    BoardLinkFrameParser parser;
    parser.push(bytes.data(), bytes.size());
    BoardLinkFrameParser::Frame frame{};
    require(parser.pop(frame), "回不出状态帧");
    require(frame.version == board_link::VERSION, "状态帧的版本不是 1");
    require(frame.type == static_cast<std::uint8_t>(FrameType::STATE), "回的帧不是状态");
    Reply reply{};
    require(board_link::decode_state(frame.payload.data(), frame.length, reply.state, reply.group) == DecodeResult::OK,
            "回的状态帧解不出来");
    return reply;
}

Command follow_command()
{
    Command command{};
    command.mode = Mode::FOLLOW;
    command.flags = 0x00U;
    command.arm_sequence = 7U;
    command.vx = 1.5F;
    command.vy = -0.75F;
    command.wz = 0.0F;
    command.yaw_joint = 0.5F;
    command.yaw_joint_rate = -2.25F;
    return command;
}

State running_state()
{
    State state{};
    state.state = ChassisState::RUN;
    state.flags = 0x02U;
    state.joint_fault = 0x00U;
    state.vx = 1.25F;
    state.vy = -0.5F;
    state.wz = 0.75F;
    return state;
}

void set_four_groups(ChassisEnd &chassis)
{
    require(chassis.set_group(board_link::encode_group(ShooterGroup{120U, 240U, 40U, 25.0F, true})), "放不下组 1");
    require(chassis.set_group(board_link::encode_group(MatchGroup{3U, 2U, 4U, true, true, 299U, 150U, 200U, 300U})),
            "放不下组 2");
    require(chassis.set_group(board_link::encode_group(PowerGroup{80U, 60U, 72.5F})), "放不下组 3");
    require(chassis.set_group(board_link::encode_group(MapCommandGroup{5U, 12.5F, -3.75F, 7U, 0x51U})), "放不下组 4");
}

void test_round_trip()
{
    Rig rig;
    const State state = running_state();
    require(rig.chassis.set_state(state), "set_state 失败");
    set_four_groups(rig.chassis);
    const Command command = follow_command();
    require(rig.gimbal.set_command(command), "set_command 失败");

    std::size_t state_count = 0U;
    std::vector<std::uint8_t> group_ids;
    for (std::size_t index = 0U; index < 100U; ++index)
    {
        rig.cycle();

        Command taken{};
        Group taken_group{};
        if (rig.chassis.take_command(taken, taken_group))
        {
            require(same_command(taken, command), "底盘取到的指令与给的不同");
        }

        State received{};
        Group received_group{};
        if (rig.gimbal.take_state(received, received_group))
        {
            require(same_state_fields(received, state), "云台取到的状态与给的不同");
            require(received.command_sequence == static_cast<std::uint16_t>(state_count), "回显的帧序号不对");
            group_ids.push_back(received_group.id);
            ++state_count;
        }
    }

    const GimbalEnd::Report &a = rig.gimbal.report();
    // 0、2、…、98 ms 各发一帧，下一轮收到应答：往返 1 ms
    require(a.sent == 50U && a.replies == 50U && a.timeouts == 0U && a.late_replies == 0U, "云台端的收发计数不对");
    require(a.rtt_last_us == MS && a.rtt_max_us == MS, "往返不是 1 ms");
    require(a.sequence_gaps == 0U && a.rejected == 0U && a.online, "云台端的链路状态不对");
    const ChassisEnd::Report &peer = rig.chassis.report();
    require(peer.commands == 50U && peer.replies == 50U && peer.overwritten == 0U && peer.online,
            "底盘端的收发计数不对");
    require(peer.sequence_gaps == 0U && peer.rejected == 0U, "底盘端不该有跳号或拒收");

    require(state_count == 50U, "云台取到的状态数不对");
    for (std::size_t index = 0U; index < group_ids.size(); ++index)
    {
        require(group_ids[index] == static_cast<std::uint8_t>(index % 4U + 1U), "组的轮换顺序不对");
    }
}

void test_power_up()
{
    Rig rig;
    rig.cycle(); // 云台没 set_command，底盘没 set_state
    Command command{};
    Group group{};
    require(rig.chassis.take_command(command, group), "底盘该收到上电时的指令");
    require(same_command(command, Command{}), "上电时该发 Command{}（急停、不出力）");

    rig.cycle(); // 第一帧状态在下一轮被云台收下
    State state{};
    Group state_group{};
    require(rig.gimbal.take_state(state, state_group), "云台该收到上电时的状态");
    require(same_state_fields(state, State{}), "上电时该回 State{}（锁住、关节全故障）");
    require(state.command_sequence == 0U, "上电时的回显序号该是 0");
}

void test_no_peer()
{
    // 线没接：每帧等满 4 ms 才发下一帧，超时一直计数，一直判离线
    mock::uart::Port gimbal_port;
    GimbalEnd gimbal;
    require(gimbal.init(GimbalEnd::Config{&gimbal_port, GIMBAL_PARAMETERS}), "云台端 init 失败");
    for (hal::os::Microseconds now = 0U; now < 100U * MS; now += MS)
    {
        gimbal.step(now);
        (void)take(gimbal_port);
    }
    const GimbalEnd::Report &report = gimbal.report();
    // 0、4、…、96 ms 各发一帧：25 帧、24 次超时
    require(report.sent == 25U && report.timeouts == 24U, "没接线时的发送节奏不对");
    require(report.replies == 0U && report.late_replies == 0U && !report.online, "没接线时不该算在线");
}

void test_offline()
{
    Rig rig;
    rig.run(50U);
    const hal::os::Microseconds last_state = rig.gimbal.report().last_state_us;
    const hal::os::Microseconds last_command = rig.chassis.report().last_command_us;

    // 云台判离线 20 ms：正好等于阈值就算过了
    rig.gimbal.step(last_state + 19U * MS);
    require(rig.gimbal.report().online, "19 ms 时云台该还在线");
    rig.gimbal.step(last_state + 20U * MS);
    require(!rig.gimbal.report().online, "20 ms 时云台该判离线");

    // 底盘判离线 50 ms（只是报告，停车靠安全门）
    rig.chassis.step(last_command + 49U * MS);
    require(rig.chassis.report().online, "49 ms 时底盘该还在线");
    rig.chassis.step(last_command + 50U * MS);
    require(!rig.chassis.report().online, "50 ms 时底盘该判离线");
}

void test_drop_state()
{
    Rig rig;
    rig.run(4U); // 0–3 ms：发了序号 0、1 两帧，应答都收下
    Wiring drop{};
    drop.drop_state = true;
    rig.cycle(drop); // 4 ms：序号 2 的指令有应答，但状态丢了
    rig.run(4U);     // 5–8 ms：8 ms 判超时并发下一帧

    const GimbalEnd::Report &a = rig.gimbal.report();
    require(a.timeouts == 1U && a.sent == 4U && a.replies == 2U, "丢状态时云台该等满 4 ms 记一次超时");
    const ChassisEnd::Report &peer = rig.chassis.report();
    require(peer.commands == 4U && peer.replies == 4U, "丢状态不该影响底盘");
}

void test_drop_command()
{
    Rig rig;
    rig.run(2U); // 0 ms 发序号 0、1 ms 收到应答
    Wiring drop{};
    drop.drop_command = true;
    rig.cycle(drop); // 2 ms：序号 1 的指令丢了
    rig.run(4U);     // 3、4、5、6 ms：6 ms 超时并发序号 2，底盘看到跳号

    require(rig.chassis.report().sequence_gaps == 1U, "丢指令时底盘该看到一次跳号");
    require(rig.gimbal.report().timeouts == 1U, "丢指令时云台该超时一次");
}

void test_late_reply()
{
    Rig rig;
    rig.hold_states = 1U;
    rig.cycle(); // 0 ms：发序号 0，应答扣住
    rig.run(4U); // 1–4 ms：4 ms 判超时并发序号 1；扣住的旧应答排在新应答前面一起送到
    rig.cycle(); // 5 ms：云台读旧应答（迟到）与新应答

    const GimbalEnd::Report &a = rig.gimbal.report();
    require(a.timeouts == 1U && a.late_replies == 1U && a.replies == 1U, "迟到的应答该只计迟到、不结束等待");
    require(a.rtt_last_us == MS, "对上的应答该按 4 ms 发、5 ms 收算 1 ms 往返");

    State state{};
    Group group{};
    require(rig.gimbal.take_state(state, group), "迟到的应答内容也该照收");
    require(state.command_sequence == 1U, "take_state 该给下一帧的内容");

    rig.run(2U); // 6、7 ms：下一帧应答照常对上
    require(rig.gimbal.report().replies == 2U && rig.gimbal.report().timeouts == 1U, "紧接着的应答该照常对上");
}

void test_echo()
{
    // 收发器发送时不关接收：两端都收到自己发的帧，单独计数，不影响有效帧
    Rig rig;
    Wiring wiring{};
    wiring.echo = true;
    rig.run(40U, wiring);

    const GimbalEnd::Report &a = rig.gimbal.report();
    require(a.sent == 20U && a.replies == 20U && a.echo_frames == 20U, "云台端的回声计数不对");
    require(a.timeouts == 0U && a.late_replies == 0U && a.sequence_gaps == 0U, "回声不该影响云台端的收发");
    const ChassisEnd::Report &peer = rig.chassis.report();
    require(peer.commands == 20U && peer.replies == 20U && peer.echo_frames == 20U, "底盘端的回声计数不对");
    require(peer.sequence_gaps == 0U && peer.rejected == 0U, "回声不该影响底盘端的收发");
}

std::vector<std::uint8_t> make_command_frame(std::uint8_t version, std::uint16_t sequence, const Command &command)
{
    std::array<std::uint8_t, board_link::COMMAND_PAYLOAD_SIZE> payload{};
    board_link::encode_command(command, Group{}, payload.data());
    std::array<std::uint8_t, BoardLinkFrameParser::MAX_FRAME_SIZE> frame{};
    const std::size_t length = encode_board_link_frame(version,
                                                       static_cast<std::uint8_t>(FrameType::COMMAND),
                                                       sequence,
                                                       payload.data(),
                                                       payload.size(),
                                                       frame.data(),
                                                       frame.size());
    require(length > 0U, "组指令帧失败");
    return {frame.begin(), frame.begin() + static_cast<std::ptrdiff_t>(length)};
}

std::vector<std::uint8_t> make_state_frame(std::uint8_t version, std::uint16_t sequence, const State &state)
{
    std::array<std::uint8_t, board_link::STATE_PAYLOAD_SIZE> payload{};
    board_link::encode_state(state, Group{}, payload.data());
    std::array<std::uint8_t, BoardLinkFrameParser::MAX_FRAME_SIZE> frame{};
    const std::size_t length = encode_board_link_frame(version,
                                                       static_cast<std::uint8_t>(FrameType::STATE),
                                                       sequence,
                                                       payload.data(),
                                                       payload.size(),
                                                       frame.data(),
                                                       frame.size());
    require(length > 0U, "组状态帧失败");
    return {frame.begin(), frame.begin() + static_cast<std::ptrdiff_t>(length)};
}

void test_duplicate_command()
{
    // 同一帧指令又到了：不收下、不应答、不续期；之后跳号的新帧照收
    mock::uart::Port chassis_port;
    ChassisEnd chassis;
    require(chassis.init(ChassisEnd::Config{&chassis_port, CHASSIS_PARAMETERS}), "底盘端 init 失败");
    const std::vector<std::uint8_t> frame = make_command_frame(board_link::VERSION, 7U, follow_command());
    require(chassis_port.inject(frame.data(), frame.size()) == frame.size(), "注入失败");
    chassis.step(0U);
    (void)take(chassis_port);
    Command taken{};
    Group group{};
    require(chassis.take_command(taken, group), "第一帧该收下");

    const ChassisEnd::Report &report = chassis.report();
    for (std::uint32_t round = 1U; round <= 60U; ++round) // 离线时限 50 ms
    {
        require(chassis_port.inject(frame.data(), frame.size()) == frame.size(), "注入失败");
        chassis.step(round * MS);
        require(!chassis.take_command(taken, group), "重复的帧不该交给调用方");
        require(take(chassis_port).empty(), "重复的帧不该应答");
    }
    require(report.duplicates == 60U && report.commands == 1U && report.replies == 1U, "重复的帧该只计数");
    require(report.last_command_us == 0U && report.sequence_gaps == 0U, "重复的帧不该续期、不算跳号");
    require(!report.online, "只有重复的帧，过了离线时限该判离线");

    const std::vector<std::uint8_t> next = make_command_frame(board_link::VERSION, 9U, follow_command());
    require(chassis_port.inject(next.data(), next.size()) == next.size(), "注入失败");
    chassis.step(61U * MS);
    require(chassis.take_command(taken, group) && report.online, "新序号的帧该照收");
    require(report.sequence_gaps == 1U, "7 之后是 9 该算一次跳号");
}

void test_duplicate_state()
{
    // 同一帧状态又到了：不收下、不结束等待、不续期
    mock::uart::Port gimbal_port;
    GimbalEnd gimbal;
    require(gimbal.init(GimbalEnd::Config{&gimbal_port, GIMBAL_PARAMETERS}), "云台端 init 失败");
    gimbal.step(0U); // 发序号 0
    (void)take(gimbal_port);
    State state{};
    state.command_sequence = 0U;
    const std::vector<std::uint8_t> frame = make_state_frame(board_link::VERSION, 3U, state);
    require(gimbal_port.inject(frame.data(), frame.size()) == frame.size(), "注入失败");
    gimbal.step(1U * MS);
    const GimbalEnd::Report &report = gimbal.report();
    require(report.replies == 1U && report.online && report.last_state_us == 1U * MS, "第一帧状态该收下");
    State taken{};
    Group group{};
    require(gimbal.take_state(taken, group), "第一帧状态该交给调用方");

    for (std::uint32_t round = 2U; round <= 30U; ++round)
    {
        (void)take(gimbal_port);
        require(gimbal_port.inject(frame.data(), frame.size()) == frame.size(), "注入失败");
        gimbal.step(round * MS);
        require(!gimbal.take_state(taken, group), "重复的状态不该交给调用方");
    }
    require(report.duplicates == 29U && report.replies == 1U && report.late_replies == 0U, "重复的状态该只计数");
    require(report.last_state_us == 1U * MS && !report.online, "重复的状态不该续期");
}

void test_version_mismatch_chassis()
{
    mock::uart::Port chassis_port;
    ChassisEnd chassis;
    require(chassis.init(ChassisEnd::Config{&chassis_port, CHASSIS_PARAMETERS}), "底盘端 init 失败");

    // 版本 2 的指令：不执行，但仍按自己的版本回一帧，回显填那一帧的序号
    const std::vector<std::uint8_t> frame = make_command_frame(2U, 0x0042U, follow_command());
    require(chassis_port.inject(frame.data(), frame.size()) == frame.size(), "注入失败");
    chassis.step(0U);

    const ChassisEnd::Report &report = chassis.report();
    require(report.version_mismatches == 1U && report.replies == 1U, "版本不符该计数并照常应答");
    require(report.commands == 0U && report.rejected == 0U, "版本不符的指令不该执行");
    Command command{};
    Group group{};
    require(!chassis.take_command(command, group), "版本不符的指令不该交给调用方");

    const Reply reply = parse_state_frame(take(chassis_port));
    require(reply.state.command_sequence == 0x0042U, "应答的回显序号该是那一帧的帧序号");
}

void test_version_mismatch_gimbal()
{
    mock::uart::Port gimbal_port;
    GimbalEnd gimbal;
    require(gimbal.init(GimbalEnd::Config{&gimbal_port, GIMBAL_PARAMETERS}), "云台端 init 失败");

    gimbal.step(0U); // 发序号 0，开始等应答
    (void)take(gimbal_port);
    require(gimbal.report().sent == 1U, "云台该发出第一帧");

    // 在等应答时注入一帧版本 2 的状态
    const std::vector<std::uint8_t> frame = make_state_frame(2U, 0U, State{});
    require(gimbal_port.inject(frame.data(), frame.size()) == frame.size(), "注入失败");
    gimbal.step(1U * MS);

    const GimbalEnd::Report &report = gimbal.report();
    require(report.version_mismatches == 1U, "版本不符的状态该计数");
    require(!report.online, "版本不符的状态不算在线");

    // 等待已结束：下一个时间格就发，不用等 4 ms 超时
    gimbal.step(2U * MS);
    require(report.sent == 2U && report.timeouts == 0U, "版本不符的状态帧该结束等待");
}

void test_invalid_command_content()
{
    mock::uart::Port chassis_port;
    ChassisEnd chassis;
    require(chassis.init(ChassisEnd::Config{&chassis_port, CHASSIS_PARAMETERS}), "底盘端 init 失败");

    // 一帧 CRC 正确、但 vy 是 NaN 的指令
    Command command = follow_command();
    command.vy = std::numeric_limits<float>::quiet_NaN();
    const std::vector<std::uint8_t> frame = make_command_frame(board_link::VERSION, 0U, command);
    require(chassis_port.inject(frame.data(), frame.size()) == frame.size(), "注入失败");
    chassis.step(0U);

    const ChassisEnd::Report &report = chassis.report();
    require(report.rejected == 1U && report.commands == 0U && report.replies == 0U, "不合格的指令该拒收且不应答");
    Command taken{};
    Group group{};
    require(!chassis.take_command(taken, group), "不合格的指令不该交给调用方");
    require(take(chassis_port).empty(), "不合格的指令不该有应答");
}

void test_gimbal_rejects_invalid_command()
{
    Rig rig;
    Command bad = follow_command();
    bad.vx = std::numeric_limits<float>::quiet_NaN();
    require(!rig.gimbal.set_command(bad), "NaN 的指令该被 set_command 拒绝");
    require(rig.gimbal.report().invalid_commands == 1U, "不合格的指令该计数");

    rig.cycle();
    Command taken{};
    Group group{};
    require(rig.chassis.take_command(taken, group), "底盘该收到一帧");
    require(same_command(taken, Command{}), "不合格的指令该改发 Command{}（急停）");
}

void test_chassis_keeps_last_state()
{
    Rig rig;
    State good = running_state();
    require(rig.chassis.set_state(good), "set_state 失败");

    rig.run(2U); // 0、1 ms
    State received{};
    Group group{};
    require(rig.gimbal.take_state(received, group), "云台该收到上电后的第一帧状态");
    require(same_state_fields(received, good), "云台取到的状态不对");

    State bad = good;
    bad.wz = std::numeric_limits<float>::quiet_NaN();
    require(!rig.chassis.set_state(bad), "NaN 的状态该被 set_state 拒绝");
    require(rig.chassis.report().invalid_states == 1U, "不合格的状态该计数");

    rig.run(2U); // 2、3 ms
    require(rig.gimbal.take_state(received, group), "云台该收到下一帧状态");
    require(same_state_fields(received, good), "不合格的 set_state 该沿用上一份");
}

void test_two_commands_in_one_round()
{
    mock::uart::Port chassis_port;
    ChassisEnd chassis;
    require(chassis.init(ChassisEnd::Config{&chassis_port, CHASSIS_PARAMETERS}), "底盘端 init 失败");

    Command first = follow_command();
    first.vx = 1.0F;
    Command second = follow_command();
    second.mode = Mode::SPIN;
    second.wz = 12.5F;

    // 一轮收到两帧有效指令：只按最后一帧回
    const std::vector<std::uint8_t> one = make_command_frame(board_link::VERSION, 0U, first);
    const std::vector<std::uint8_t> two = make_command_frame(board_link::VERSION, 1U, second);
    std::vector<std::uint8_t> stream = one;
    stream.insert(stream.end(), two.begin(), two.end());
    require(chassis_port.inject(stream.data(), stream.size()) == stream.size(), "注入失败");
    chassis.step(0U);

    const ChassisEnd::Report &report = chassis.report();
    require(report.commands == 2U && report.overwritten == 1U && report.replies == 1U,
            "一轮两帧该只回一帧、计一次覆盖");
    require(report.sequence_gaps == 0U, "连续的两帧不该算跳号");

    Command taken{};
    Group group{};
    require(chassis.take_command(taken, group), "该取到最后一帧指令");
    require(same_command(taken, second), "take_command 该给最后一帧");

    const Reply reply = parse_state_frame(take(chassis_port));
    require(reply.state.command_sequence == 1U, "应答的回显序号该是最后一帧的帧序号");
}

void test_sequence_wrap()
{
    // 7 万个来回：两端的 u16 帧序号都回绕一次，不该报跳号或超时
    Rig rig;
    constexpr std::size_t CYCLES{140000U};
    for (std::size_t index = 0U; index < CYCLES; ++index)
    {
        rig.cycle();
    }
    const GimbalEnd::Report &a = rig.gimbal.report();
    const ChassisEnd::Report &peer = rig.chassis.report();
    require(a.sent == CYCLES / 2U && a.replies == CYCLES / 2U, "回绕两端的收发计数不对");
    require(a.sequence_gaps == 0U && peer.sequence_gaps == 0U, "序号回绕不该算跳号");
    require(a.timeouts == 0U && a.late_replies == 0U, "序号回绕不该超时或迟到");
}

void test_noise()
{
    Rig rig;
    Wiring wiring{};
    wiring.garbage_bytes = 3U;
    rig.run(20U, wiring);

    require(rig.gimbal.report().replies == 10U, "插了杂字节也该照常往返");
    require(rig.chassis.report().commands == 10U, "插了杂字节也该照常收到指令");
    require(rig.chassis.report().frame.discarded_bytes == 10U * wiring.garbage_bytes, "丢弃的杂字节数不对");
    require(rig.chassis.report().frame.rejected_crc == 0U, "杂字节不该被当成坏帧");
}

void test_write_busy()
{
    mock::uart::Port gimbal_port;
    GimbalEnd gimbal;
    require(gimbal.init(GimbalEnd::Config{&gimbal_port, GIMBAL_PARAMETERS}), "云台端 init 失败");

    gimbal.step(0U); // 发第一帧，替身不结束发送
    require(gimbal.report().sent == 1U, "云台该发出第一帧");

    gimbal.step(4U * MS); // 4 ms 超时，想发下一帧，但上一帧还没发完
    const GimbalEnd::Report &report = gimbal.report();
    require(report.timeouts == 1U && report.write_busy == 1U && report.sent == 1U, "写忙该计数、不算发出");

    require(gimbal_port.complete_write(false), "结束发送失败");
    gimbal.step(5U * MS);
    require(report.sent == 2U, "发送结束之后该发出下一帧");
}

} // namespace

int main()
{
    test_round_trip();
    test_power_up();
    test_no_peer();
    test_offline();
    test_drop_state();
    test_drop_command();
    test_late_reply();
    test_echo();
    test_duplicate_command();
    test_duplicate_state();
    test_version_mismatch_chassis();
    test_version_mismatch_gimbal();
    test_invalid_command_content();
    test_gimbal_rejects_invalid_command();
    test_chassis_keeps_last_state();
    test_two_commands_in_one_round();
    test_sequence_wrap();
    test_noise();
    test_write_busy();
    std::puts("board_link_ends: 全部通过");
    return 0;
}

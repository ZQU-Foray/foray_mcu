// 板间链路接 topic 的两端在 platform/mock 上：被测的一端（GimbalNode 或 ChassisNode）接 topic，
// 对面用 L2 的 GimbalEnd / ChassisEnd（不碰 topic）扮另一块板，测试在两个替身 UART 之间搬字节。
// 一个 topic 只能有一个发布者，场景按参数分进程运行；每个场景只建一端。
// 覆盖：
// - 云台端：上电默认、指令的组成与逐字段转发、输入过期发急停（边界）、钳到协议范围、非有限值改发急停、
//   调试器注入（含 stop 与 arm_sequence、拒绝不合格的、关掉后回到组成的指令）、状态镜像与附加组；
// - 底盘端：每帧有效指令发布一次 safety.stop 与 command.chassis、没有指令就不发布、状态的转换与钳位、
//   chassis.state 过期发默认状态（边界）、附加组由裁判系统与电流计的 topic 组成、只轮有内容的组。
#include "board_link/chassis_end.hpp"
#include "board_link/chassis_node.hpp"
#include "board_link/gimbal_end.hpp"
#include "board_link/gimbal_node.hpp"
#include "driver/protocol/board_link/board_link_frame.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"
#include "topics/chassis.hpp"
#include "topics/command.hpp"
#include "topics/power.hpp"
#include "topics/referee.hpp"
#include "topics/safety.hpp"

#include <array>
#include <cassert>
#include <cmath>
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
using board_link::ChassisNode;
using board_link::ChassisState;
using board_link::Command;
using board_link::GimbalEnd;
using board_link::GimbalNode;
using board_link::Group;
using board_link::MapCommandGroup;
using board_link::MatchGroup;
using board_link::Mode;
using board_link::PowerGroup;
using board_link::ShooterGroup;
using board_link::State;

constexpr std::uint8_t GIMBAL_PORT{0U};
constexpr std::uint8_t CHASSIS_PORT{1U};
constexpr hal::os::Microseconds MS{1000U};
constexpr hal::os::Microseconds START{1000U};
constexpr GimbalEnd::Parameters GIMBAL_END{2000U, 4000U, 20000U};
constexpr ChassisEnd::Parameters CHASSIS_END{50000U};
constexpr hal::os::Microseconds INPUT_TIMEOUT{20000U};
constexpr hal::os::Microseconds STATE_TIMEOUT{20000U};
constexpr float NOT_A_NUMBER{std::numeric_limits<float>::quiet_NaN()};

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

std::vector<std::uint8_t> take(std::uint8_t port)
{
    std::array<std::uint8_t, 512> buffer{};
    const std::size_t length = mock::uart::take_written(port, buffer.data(), buffer.size());
    if (mock::uart::write_pending(port))
    {
        require(mock::uart::complete_write(port, false), "替身 UART 的发送结束失败");
    }
    return {buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(length)};
}

void deliver(std::uint8_t port, const std::vector<std::uint8_t> &bytes)
{
    if (!bytes.empty())
    {
        require(mock::uart::inject(port, bytes.data(), bytes.size()) == bytes.size(), "替身 UART 的接收队列满了");
    }
}

// ---------------------------------------------------------------------------------------------------------------
// 云台端：被测 GimbalNode，对面是 ChassisEnd

struct GimbalRig
{
    GimbalNode node;
    ChassisEnd peer;
    topic::Publisher<topics::safety::Stop> stop;
    topic::Publisher<topics::command::Chassis> chassis;
    topic::Subscriber<topics::chassis::State> mirror{topics::chassis::state};
    hal::os::Microseconds now{START};
    Command last{}; // 底盘端最近收到的指令
    bool has_last{false};

    GimbalRig()
    {
        mock::reset();
        mock::uart::reset();
        mock::set_now_us(now);
        stop = topics::safety::stop.claim_publisher();
        chassis = topics::command::chassis.claim_publisher();
        require(stop && chassis, "测试取不到发布者");
        require(node.init(GimbalNode::Config{hal::uart::Port{GIMBAL_PORT},
                                             GimbalNode::Parameters{GIMBAL_END, INPUT_TIMEOUT}}),
                "GimbalNode init 失败");
        require(peer.init(ChassisEnd::Config{hal::uart::Port{CHASSIS_PORT}, CHASSIS_END}), "ChassisEnd init 失败");
    }

    void publish_stop(bool stopped, std::uint32_t arm_sequence)
    {
        topics::safety::Stop message{};
        message.stop = stopped;
        message.arm_sequence = arm_sequence;
        message.timestamp_us = now;
        stop.publish(message);
    }

    void publish_chassis(topics::command::ChassisMode mode, float vx, float vy, float wz, float joint, float joint_rate)
    {
        topics::command::Chassis message{};
        message.mode = mode;
        message.vx = vx;
        message.vy = vy;
        message.wz = wz;
        message.yaw_joint_rad = joint;
        message.yaw_joint_rate = joint_rate;
        message.timestamp_us = now;
        chassis.publish(message);
    }

    /** 云台 step → 搬到底盘 → 底盘 step → 搬回 → 时间加 1 ms。 */
    void cycle()
    {
        mock::set_now_us(now);
        node.step(now);
        deliver(CHASSIS_PORT, take(GIMBAL_PORT));
        peer.step(now);
        deliver(GIMBAL_PORT, take(CHASSIS_PORT));
        Command command{};
        Group group{};
        if (peer.take_command(command, group))
        {
            last = command;
            has_last = true;
        }
        now += MS;
    }

    void cycles(std::size_t count)
    {
        for (std::size_t index = 0U; index < count; ++index)
        {
            cycle();
        }
    }
};

// 上电没有 safety.stop 与 command.chassis：发急停、DISABLED、arm_sequence 0
int scenario_gimbal_power_on()
{
    GimbalRig rig;
    rig.cycles(4U);
    require(rig.has_last, "底盘端没收到指令");
    require(same_command(rig.last, Command{}), "上电的指令不是默认的急停");
    require(!rig.node.report().stop_fresh && !rig.node.report().chassis_fresh, "没有输入时不该算新鲜");
    require(rig.node.report().input_timeouts == 0U, "从没新鲜过不算过期");
    return 0;
}

// safety.stop 与 command.chassis 逐字段进指令帧，到底盘端一字不差
int scenario_gimbal_forward()
{
    GimbalRig rig;
    rig.publish_stop(false, 3U);
    rig.publish_chassis(topics::command::ChassisMode::FOLLOW, 1.0F, -0.5F, 0.25F, 0.3F, 2.0F);
    rig.cycles(2U);
    Command expected{};
    expected.mode = Mode::FOLLOW;
    expected.flags = 0U;
    expected.arm_sequence = 3U;
    expected.vx = 1.0F;
    expected.vy = -0.5F;
    expected.wz = 0.25F;
    expected.yaw_joint = 0.3F;
    expected.yaw_joint_rate = 2.0F;
    require(rig.has_last && same_command(rig.last, expected), "底盘端收到的指令与 topic 不一致");
    require(same_command(rig.node.report().command, expected), "报告里的指令不对");
    require(rig.node.report().link.replies >= 1U, "没有应答");

    // 仲裁发急停：stop 位跟着变，arm_sequence 照转
    rig.publish_stop(true, 3U);
    rig.publish_chassis(topics::command::ChassisMode::DISABLED, 0.0F, 0.0F, 0.0F, 0.3F, 0.0F);
    rig.cycles(2U);
    require(rig.last.flags == board_link::command_flag::STOP && rig.last.arm_sequence == 3U, "急停没转发");
    require(rig.last.mode == Mode::DISABLED, "模式没转发");
    return 0;
}

// 输入过期：最后一次收到之后 19 ms 还算新鲜，20 ms 起发急停、DISABLED、速度 0，arm_sequence 用最后一次的
int scenario_gimbal_input_timeout()
{
    GimbalRig rig;
    rig.publish_stop(false, 4U);
    rig.publish_chassis(topics::command::ChassisMode::SPIN, 1.0F, 0.0F, 5.0F, 0.1F, 0.0F);
    rig.cycle(); // 这一轮收下（时刻 START）
    require(rig.node.report().stop_fresh && rig.node.report().chassis_fresh, "刚收到应该新鲜");
    rig.cycles(18U); // 最后一轮在 START + 18 ms
    rig.cycle();     // START + 19 ms
    require(rig.node.report().stop_fresh && rig.node.report().chassis_fresh, "19 ms 还该新鲜");
    rig.cycle(); // START + 20 ms
    require(!rig.node.report().stop_fresh && !rig.node.report().chassis_fresh, "20 ms 该过期");
    require(rig.node.report().input_timeouts == 1U, "过期要计一次");
    rig.cycles(3U);
    Command expected{};
    expected.arm_sequence = 4U; // 急停、DISABLED、速度 0
    require(same_command(rig.last, expected), "过期后不是急停");

    // 恢复：重新收到就照常转发
    rig.publish_stop(false, 4U);
    rig.publish_chassis(topics::command::ChassisMode::FOLLOW, 0.5F, 0.0F, 0.0F, 0.1F, 0.0F);
    rig.cycles(3U);
    require(rig.last.flags == 0U && rig.last.mode == Mode::FOLLOW, "恢复后没照常转发");
    return 0;
}

// 超出协议范围的值钳到边界并计数；非有限值交给 GimbalEnd 改发急停
int scenario_gimbal_clamp()
{
    GimbalRig rig;
    rig.publish_stop(false, 1U);
    rig.publish_chassis(topics::command::ChassisMode::FREE, 12.0F, -11.0F, 70.0F, 3.2F, -61.0F);
    rig.cycles(2U);
    require(rig.last.mode == Mode::FREE, "钳位后应照常发出");
    require(rig.last.vx == board_link::MAX_SPEED_MPS && rig.last.vy == -board_link::MAX_SPEED_MPS, "速度没钳");
    require(rig.last.wz == board_link::MAX_RATE_RAD_PER_S, "wz 没钳");
    require(rig.last.yaw_joint == board_link::MAX_YAW_JOINT_RAD, "θ 没钳");
    require(rig.last.yaw_joint_rate == -board_link::MAX_RATE_RAD_PER_S, "θ̇ 没钳");
    require(rig.node.report().clamped >= 1U, "钳位没计数");

    rig.publish_stop(false, 1U);
    rig.publish_chassis(topics::command::ChassisMode::FOLLOW, NOT_A_NUMBER, 0.0F, 0.0F, 0.0F, 0.0F);
    rig.cycles(2U);
    require(same_command(rig.last, Command{}), "非有限值应改发默认的急停");
    require(rig.node.report().link.invalid_commands >= 1U, "非有限值没计数");
    return 0;
}

// 调试器注入：enable 后用注入的指令（含 stop 与 arm_sequence），不合格的整块拒绝、沿用上一份，关掉回到组成的指令
int scenario_gimbal_injection()
{
    GimbalRig rig;
    GimbalNode::Injection injection{};
    injection.enable = 1U;
    injection.mode = static_cast<std::uint32_t>(Mode::SPIN);
    injection.stop = 0U;
    injection.arm_sequence = 7U;
    injection.vx = 0.5F;
    injection.vy = -0.25F;
    injection.wz = 3.0F;
    injection.yaw_joint = -1.0F;
    injection.yaw_joint_rate = 0.5F;
    rig.node.request_injection(injection);
    rig.cycles(2U); // 没有任何 topic：注入照样生效
    Command expected{};
    expected.mode = Mode::SPIN;
    expected.flags = 0U;
    expected.arm_sequence = 7U;
    expected.vx = 0.5F;
    expected.vy = -0.25F;
    expected.wz = 3.0F;
    expected.yaw_joint = -1.0F;
    expected.yaw_joint_rate = 0.5F;
    require(same_command(rig.last, expected), "注入的指令没原样发出");
    require(rig.node.report().injecting && rig.node.report().injection_applied == 1U, "注入的报告不对");

    // 不合格：模式越界、速度越界、enable 不是 0/1 —— 都拒绝，沿用上一份
    GimbalNode::Injection bad = injection;
    bad.mode = 5U;
    rig.node.request_injection(bad);
    rig.cycles(2U);
    bad = injection;
    bad.vx = 20.0F;
    rig.node.request_injection(bad);
    rig.cycles(2U);
    bad = injection;
    bad.enable = 2U;
    rig.node.request_injection(bad);
    rig.cycles(2U);
    require(rig.node.report().injection_rejected == 3U, "不合格的注入没拒绝");
    require(rig.node.report().injection_applied == 1U, "拒绝后不该改 applied");
    require(same_command(rig.last, expected), "拒绝后应沿用上一份");
    rig.cycles(4U);
    require(rig.node.report().injection_rejected == 3U, "同一份不合格的注入不该反复计数");

    // 关掉：回到 topic 组成的指令
    rig.publish_stop(false, 2U);
    rig.publish_chassis(topics::command::ChassisMode::FOLLOW, 1.0F, 0.0F, 0.0F, 0.0F, 0.0F);
    GimbalNode::Injection off{};
    off.enable = 0U;
    rig.node.request_injection(off);
    rig.cycles(2U);
    require(!rig.node.report().injecting, "关掉后还在注入");
    require(rig.last.mode == Mode::FOLLOW && rig.last.arm_sequence == 2U && rig.last.flags == 0U,
            "关掉后没回到组成的指令");
    return 0;
}

// 状态帧镜像成 chassis.state；附加组解码进报告；不认识的组号计数
int scenario_gimbal_mirror()
{
    GimbalRig rig;
    State state{};
    state.state = ChassisState::RUN;
    state.flags = board_link::state_flag::SAFETY_LOCKED | board_link::state_flag::POWER_METER_ONLINE;
    state.joint_fault = 0x21U;
    state.vx = 1.5F;
    state.vy = -0.25F;
    state.wz = 2.0F;
    require(rig.peer.set_state(state), "底盘端 set_state 失败");
    ShooterGroup shooter{};
    shooter.heat_17mm = 120U;
    shooter.heat_limit = 240U;
    shooter.cooling_per_s = 40U;
    shooter.bullet_speed_limit_mps = 25.0F;
    shooter.shooter_output_24v = true;
    PowerGroup power{};
    power.chassis_power_limit_w = 80U;
    power.buffer_energy_j = 60U;
    power.total_power_w = 42.5F;
    require(rig.peer.set_group(board_link::encode_group(shooter)), "set_group 失败");
    require(rig.peer.set_group(board_link::encode_group(power)), "set_group 失败");
    rig.cycles(10U);

    topics::chassis::State mirror{};
    require(rig.mirror.update(mirror), "没有镜像发布 chassis.state");
    require(mirror.phase == topics::chassis::Phase::RUN, "phase 不对");
    require(mirror.gate_locked && !mirror.referee_online && mirror.power_meter_online && !mirror.power_limited,
            "flags 拆错");
    require(mirror.joint_fault == 0x21U, "joint_fault 不对");
    require(same_float(mirror.vx, 1.5F) && same_float(mirror.vy, -0.25F) && same_float(mirror.wz, 2.0F), "速度不对");
    require(mirror.timestamp_us > START && mirror.timestamp_us < rig.now, "时刻应是收到的那一轮");
    require(rig.node.report().states_published == rig.node.report().link.replies + rig.node.report().link.late_replies,
            "每收到一帧有效状态镜像一次");

    const GimbalNode::Groups &groups = rig.node.report().groups;
    require(groups.shooter.heat_17mm == 120U && groups.shooter.heat_limit == 240U &&
                groups.shooter.cooling_per_s == 40U && same_float(groups.shooter.bullet_speed_limit_mps, 25.0F) &&
                groups.shooter.shooter_output_24v,
            "发射组不对");
    require(groups.power.chassis_power_limit_w == 80U && groups.power.buffer_energy_j == 60U &&
                same_float(groups.power.total_power_w, 42.5F),
            "功率组不对");
    require(groups.received >= 2U && groups.rejected == 0U && groups.unknown == 0U, "组的计数不对");

    // 直接塞一帧组号 9 的状态帧：核心字段照用，组计\"不认识\"
    std::array<std::uint8_t, board_link::STATE_PAYLOAD_SIZE> payload{};
    Group unknown{};
    unknown.id = 9U;
    board_link::encode_state(state, unknown, payload.data());
    std::array<std::uint8_t, protocol::BoardLinkFrameParser::MAX_FRAME_SIZE> frame{};
    const std::size_t length =
        protocol::encode_board_link_frame(board_link::VERSION,
                                          static_cast<std::uint8_t>(board_link::FrameType::STATE),
                                          0x1234U,
                                          payload.data(),
                                          payload.size(),
                                          frame.data(),
                                          frame.size());
    deliver(GIMBAL_PORT, std::vector<std::uint8_t>(frame.begin(), frame.begin() + static_cast<std::ptrdiff_t>(length)));
    const std::uint32_t published = rig.node.report().states_published;
    rig.node.step(rig.now);
    require(rig.node.report().groups.unknown == 1U, "不认识的组号没计数");
    require(rig.node.report().states_published == published + 1U, "不认识的组号也要镜像核心字段");
    return 0;
}

// ---------------------------------------------------------------------------------------------------------------
// 底盘端：被测 ChassisNode，对面是 GimbalEnd

struct ChassisRig
{
    GimbalEnd peer;
    ChassisNode node;
    topic::Publisher<topics::chassis::State> state;
    topic::Publisher<topics::referee::Self> self;
    topic::Publisher<topics::referee::Power> referee_power;
    topic::Publisher<topics::referee::Match> match;
    topic::Publisher<topics::referee::Ammo> ammo;
    topic::Publisher<topics::referee::MapCommand> map_command;
    topic::Publisher<topics::power::Measurement> measurement;
    topic::Subscriber<topics::command::Chassis> command{topics::command::chassis};
    topic::Subscriber<topics::safety::Stop> stop{topics::safety::stop};
    hal::os::Microseconds now{START};
    bool peer_running{true}; // 假时云台不发（拔线、云台停了）
    State last_state{};
    bool has_state{false};
    ShooterGroup shooter{};
    MatchGroup match_group{};
    PowerGroup power_group{};
    MapCommandGroup map_group{};
    std::array<std::uint32_t, 5> group_counts{}; // 按组号计收到几次（0 是没有组）

    ChassisRig()
    {
        mock::reset();
        mock::uart::reset();
        mock::set_now_us(now);
        state = topics::chassis::state.claim_publisher();
        self = topics::referee::self.claim_publisher();
        referee_power = topics::referee::power.claim_publisher();
        match = topics::referee::match.claim_publisher();
        ammo = topics::referee::ammo.claim_publisher();
        map_command = topics::referee::map_command.claim_publisher();
        measurement = topics::power::measurement.claim_publisher();
        require(state && self && referee_power && match && ammo && map_command && measurement, "测试取不到发布者");
        require(peer.init(GimbalEnd::Config{hal::uart::Port{GIMBAL_PORT}, GIMBAL_END}), "GimbalEnd init 失败");
        require(node.init(ChassisNode::Config{hal::uart::Port{CHASSIS_PORT},
                                              ChassisNode::Parameters{CHASSIS_END, STATE_TIMEOUT}}),
                "ChassisNode init 失败");
    }

    void publish_state(topics::chassis::Phase phase, bool locked, std::uint8_t fault, float vx, float vy, float wz)
    {
        topics::chassis::State message{};
        message.phase = phase;
        message.gate_locked = locked;
        message.referee_online = true;
        message.power_meter_online = false;
        message.power_limited = true;
        message.joint_fault = fault;
        message.vx = vx;
        message.vy = vy;
        message.wz = wz;
        message.timestamp_us = now;
        state.publish(message);
    }

    /** 云台 step → 搬到底盘 → 底盘 step → 搬回 → 时间加 1 ms。 */
    void cycle()
    {
        mock::set_now_us(now);
        if (peer_running)
        {
            peer.step(now);
        }
        deliver(CHASSIS_PORT, take(GIMBAL_PORT));
        node.step(now);
        deliver(GIMBAL_PORT, take(CHASSIS_PORT));
        State received{};
        Group group{};
        if (peer_running && peer.take_state(received, group))
        {
            last_state = received;
            has_state = true;
            record(group);
        }
        now += MS;
    }

    void cycles(std::size_t count)
    {
        for (std::size_t index = 0U; index < count; ++index)
        {
            cycle();
        }
    }

    void record(const Group &group)
    {
        require(group.id < group_counts.size(), "组号越界");
        ++group_counts[group.id];
        bool decoded = true;
        switch (group.id)
        {
        case 1U:
            decoded = board_link::decode_group(group, shooter);
            break;
        case 2U:
            decoded = board_link::decode_group(group, match_group);
            break;
        case 3U:
            decoded = board_link::decode_group(group, power_group);
            break;
        case 4U:
            decoded = board_link::decode_group(group, map_group);
            break;
        default:
            break;
        }
        require(decoded, "组解不出来");
    }
};

Command drive_command(std::uint32_t arm_sequence)
{
    Command command{};
    command.mode = Mode::FOLLOW;
    command.flags = 0U;
    command.arm_sequence = arm_sequence;
    command.vx = 1.0F;
    command.vy = 2.0F;
    command.wz = 0.5F;
    command.yaw_joint = -0.3F;
    command.yaw_joint_rate = 1.0F;
    return command;
}

// 每收到一帧有效指令发布一次 safety.stop 与 command.chassis，逐字段与指令一致
int scenario_chassis_forward()
{
    ChassisRig rig;
    require(rig.peer.set_command(drive_command(5U)), "set_command 失败");
    rig.cycles(10U);
    const std::uint32_t sent = rig.peer.report().sent;
    require(sent == 5U, "云台 2 ms 一帧，10 ms 应发 5 帧");
    require(rig.node.report().commands_published == sent, "每帧有效指令发布一次");
    require(topics::safety::stop.publish_count() == sent && topics::command::chassis.publish_count() == sent,
            "两个 topic 各发布一次");

    topics::safety::Stop stop{};
    require(rig.stop.update(stop), "没有 safety.stop");
    require(!stop.stop && stop.arm_sequence == 5U, "safety.stop 不对");
    topics::command::Chassis command{};
    require(rig.command.update(command), "没有 command.chassis");
    require(command.mode == topics::command::ChassisMode::FOLLOW, "模式不对");
    require(same_float(command.vx, 1.0F) && same_float(command.vy, 2.0F) && same_float(command.wz, 0.5F), "速度不对");
    require(same_float(command.yaw_joint_rad, -0.3F) && same_float(command.yaw_joint_rate, 1.0F), "θ 不对");
    require(same_command(rig.node.report().last_command, drive_command(5U)), "报告里的指令不对");

    // 急停位原样转发
    Command stopped = drive_command(5U);
    stopped.flags = board_link::command_flag::STOP;
    stopped.mode = Mode::DISABLED;
    require(rig.peer.set_command(stopped), "set_command 失败");
    rig.cycles(2U);
    require(rig.stop.update(stop) && stop.stop && stop.arm_sequence == 5U, "急停没转发");
    return 0;
}

// 没有指令就不发布：上电、云台停发之后都不发，安全门靠超时锁住
int scenario_chassis_silent()
{
    ChassisRig rig;
    rig.peer_running = false;
    rig.cycles(10U);
    require(topics::safety::stop.publish_count() == 0U && topics::command::chassis.publish_count() == 0U,
            "没有指令不该发布");
    require(rig.node.report().link.replies == 0U, "没有指令不该应答");

    rig.peer_running = true;
    require(rig.peer.set_command(drive_command(1U)), "set_command 失败");
    rig.cycles(4U);
    const std::uint32_t published = topics::safety::stop.publish_count();
    require(published == 2U, "4 ms 应收到 2 帧");

    rig.peer_running = false; // 拔线
    rig.cycles(60U);
    require(topics::safety::stop.publish_count() == published, "断线后不该再发布");
    require(topics::command::chassis.publish_count() == published, "断线后不该再发布");
    require(!rig.node.report().link.online, "50 ms 后应判离线");
    return 0;
}

// chassis.state → 状态帧：flags 拼对、速度钳到范围；20 ms 没更新起发默认状态（19 ms 还用）
int scenario_chassis_state()
{
    ChassisRig rig;
    require(rig.peer.set_command(drive_command(1U)), "set_command 失败");
    rig.cycles(2U);
    require(rig.has_state, "没有应答");
    require(rig.last_state.state == ChassisState::DISABLED &&
                rig.last_state.flags == board_link::state_flag::SAFETY_LOCKED && rig.last_state.joint_fault == 0xFFU,
            "没有 chassis.state 时应发默认状态");

    rig.publish_state(topics::chassis::Phase::RUN, true, 0x81U, 12.0F, -1.0F, 0.5F);
    const hal::os::Microseconds received = rig.now;
    rig.cycles(3U);
    const std::uint8_t flags = board_link::state_flag::SAFETY_LOCKED | board_link::state_flag::REFEREE_ONLINE |
                               board_link::state_flag::POWER_LIMITED;
    require(rig.last_state.state == ChassisState::RUN && rig.last_state.flags == flags, "phase 或 flags 不对");
    require(rig.last_state.joint_fault == 0x81U, "joint_fault 不对");
    require(rig.last_state.vx == board_link::MAX_SPEED_MPS && same_float(rig.last_state.vy, -1.0F) &&
                same_float(rig.last_state.wz, 0.5F),
            "速度不对或没钳");
    require(rig.node.report().state_clamped >= 1U, "钳位没计数");

    // 收到之后 19 ms 还新鲜，20 ms 过期
    while (rig.now < received + 19U * MS)
    {
        rig.cycle();
    }
    rig.cycle(); // received + 19 ms
    require(rig.node.report().state_fresh, "19 ms 还该新鲜");
    rig.cycle(); // received + 20 ms
    require(!rig.node.report().state_fresh && rig.node.report().state_timeouts == 1U, "20 ms 该过期");
    rig.cycles(3U);
    require(rig.last_state.state == ChassisState::DISABLED &&
                rig.last_state.flags == board_link::state_flag::SAFETY_LOCKED && rig.last_state.joint_fault == 0xFFU &&
                rig.last_state.vx == 0.0F,
            "过期后应发默认状态");
    return 0;
}

// 附加组：来源收到过的组才轮；内容逐字段来自裁判系统与电流计的 topic；浮点不是有限值发 0
int scenario_chassis_groups()
{
    ChassisRig rig;
    require(rig.peer.set_command(drive_command(1U)), "set_command 失败");
    rig.cycles(6U);
    require(rig.node.report().groups_present == 0U && rig.group_counts[0] >= 2U, "没有来源时不该带组");

    // 只有电流计：只有功率组在轮，没收到的字段是 0
    topics::power::Measurement measurement{};
    measurement.total_power_w = 123.5F;
    rig.measurement.publish(measurement);
    rig.cycles(6U);
    require(rig.node.report().groups_present == 0x04U, "只有功率组该在轮换里");
    require(rig.group_counts[3] >= 2U && rig.group_counts[1] == 0U && rig.group_counts[2] == 0U, "轮换不对");
    require(same_float(rig.power_group.total_power_w, 123.5F) && rig.power_group.chassis_power_limit_w == 0U,
            "功率组不对");

    // 全部来源
    topics::referee::Self self{};
    self.robot_id = 3U;
    self.level = 2U;
    self.current_hp = 150U;
    self.maximum_hp = 200U;
    self.shooter_cooling_per_s = 99U; // 发射组的冷却取 referee.power 的，不取这个
    self.chassis_power_limit_w = 60U;
    self.bullet_speed_limit_mps = 30.0F;
    self.gimbal_output_24v = true;
    self.chassis_output_24v = false;
    self.shooter_output_24v = true;
    rig.self.publish(self);
    topics::referee::Power power{};
    power.buffer_energy_j = 57U;
    power.heat_17mm = 80U;
    power.heat_limit = 200U;
    power.cooling_per_s = 40U;
    rig.referee_power.publish(power);
    topics::referee::Match match{};
    match.game_progress = 4U;
    match.stage_remain_time_s = 300U;
    rig.match.publish(match);
    topics::referee::Ammo ammo{};
    ammo.allowance_17mm = 500U;
    rig.ammo.publish(ammo);
    topics::referee::MapCommand map{};
    map.sequence = 0x00012345U;
    map.target_x_m = 7.5F;
    map.target_y_m = NOT_A_NUMBER;
    map.target_robot_id = 101U;
    map.keyboard = 0x51U;
    rig.map_command.publish(map);
    measurement.total_power_w = NOT_A_NUMBER;
    rig.measurement.publish(measurement);
    rig.group_counts = {};
    rig.cycles(20U); // 10 帧状态，每组至少 2 次
    require(rig.node.report().groups_present == 0x0FU, "四组都该在轮换里");
    for (std::size_t id = 1U; id <= 4U; ++id)
    {
        require(rig.group_counts[id] >= 2U, "组 " + std::to_string(id) + " 轮得不够");
    }
    require(rig.shooter.heat_17mm == 80U && rig.shooter.heat_limit == 200U && rig.shooter.cooling_per_s == 40U &&
                same_float(rig.shooter.bullet_speed_limit_mps, 30.0F) && rig.shooter.shooter_output_24v,
            "发射组不对");
    require(rig.match_group.robot_id == 3U && rig.match_group.level == 2U && rig.match_group.game_progress == 4U &&
                rig.match_group.gimbal_output_24v && !rig.match_group.chassis_output_24v &&
                rig.match_group.stage_remain_time_s == 300U && rig.match_group.current_hp == 150U &&
                rig.match_group.maximum_hp == 200U && rig.match_group.allowance_17mm == 500U,
            "比赛组不对");
    require(rig.power_group.chassis_power_limit_w == 60U && rig.power_group.buffer_energy_j == 57U &&
                rig.power_group.total_power_w == 0.0F,
            "功率组不对（非有限的总功率应发 0）");
    require(rig.map_group.sequence == 0x2345U && same_float(rig.map_group.target_x_m, 7.5F) &&
                rig.map_group.target_y_m == 0.0F && rig.map_group.target_robot_id == 101U &&
                rig.map_group.keyboard == 0x51U,
            "地图组不对（序号取低 16 位、非有限的坐标发 0）");
    return 0;
}

// 参数与重复 init
int scenario_reject()
{
    mock::reset();
    mock::uart::reset();
    GimbalNode gimbal;
    require(!gimbal.init(GimbalNode::Config{hal::uart::Port{GIMBAL_PORT}, GimbalNode::Parameters{GIMBAL_END, 0U}}),
            "input_timeout_us 为 0 应拒绝");
    require(!gimbal.init(GimbalNode::Config{hal::uart::Port{GIMBAL_PORT},
                                            GimbalNode::Parameters{GimbalEnd::Parameters{0U, 4000U, 20000U}, 20000U}}),
            "链路参数不合格应拒绝");
    ChassisNode chassis;
    require(!chassis.init(ChassisNode::Config{hal::uart::Port{CHASSIS_PORT}, ChassisNode::Parameters{CHASSIS_END, 0U}}),
            "state_timeout_us 为 0 应拒绝");
    require(!chassis.init(ChassisNode::Config{hal::uart::Port{CHASSIS_PORT},
                                              ChassisNode::Parameters{ChassisEnd::Parameters{0U}, 20000U}}),
            "链路参数不合格应拒绝");
    // 没 init 成功时 step 什么也不做
    gimbal.step(START);
    chassis.step(START);
    require(gimbal.report().link.sent == 0U && chassis.report().link.replies == 0U, "没 init 不该收发");
    std::puts("board_link_nodes reject: 全部通过");
    return 0;
}

} // namespace

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        std::fprintf(stderr,
                     "用法：%s gimbal_power_on|gimbal_forward|gimbal_input_timeout|gimbal_clamp|gimbal_injection|"
                     "gimbal_mirror|chassis_forward|chassis_silent|chassis_state|chassis_groups|reject\n",
                     argv[0]);
        return 2;
    }
    const std::string scenario = argv[1];
    if (scenario == "gimbal_power_on")
    {
        return scenario_gimbal_power_on();
    }
    if (scenario == "gimbal_forward")
    {
        return scenario_gimbal_forward();
    }
    if (scenario == "gimbal_input_timeout")
    {
        return scenario_gimbal_input_timeout();
    }
    if (scenario == "gimbal_clamp")
    {
        return scenario_gimbal_clamp();
    }
    if (scenario == "gimbal_injection")
    {
        return scenario_gimbal_injection();
    }
    if (scenario == "gimbal_mirror")
    {
        return scenario_gimbal_mirror();
    }
    if (scenario == "chassis_forward")
    {
        return scenario_chassis_forward();
    }
    if (scenario == "chassis_silent")
    {
        return scenario_chassis_silent();
    }
    if (scenario == "chassis_state")
    {
        return scenario_chassis_state();
    }
    if (scenario == "chassis_groups")
    {
        return scenario_chassis_groups();
    }
    if (scenario == "reject")
    {
        return scenario_reject();
    }
    std::fprintf(stderr, "未知场景：%s\n", scenario.c_str());
    return 2;
}

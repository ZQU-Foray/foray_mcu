// command::Arbiter 在 platform/mock 上：remote.input、pc_link.control 与 gimbal.state 由测试发布，
// 订阅 safety.stop、command.gimbal 与 command.chassis。一个 topic 只能有一个发布者，场景按参数分进程运行（同 imu）。
// 覆盖：上电取基线、拨回再拨上、失控保护与超时后重连要重新拨、自瞄接管条件、手动角速度与钳位、
// 不在运行时 HOLD、接管时的目标外推、底盘指令（模式、速度与合速度钳位、θ 的转发与回绕、θ 不可信与
// PC 直控时 DISABLED、收纳转向）、参数检查。
#include "command/arbiter.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"
#include "topics/command.hpp"
#include "topics/gimbal.hpp"
#include "topics/operator_input.hpp"
#include "topics/pc_link.hpp"
#include "topics/remote.hpp"
#include "topics/safety.hpp"

#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>

namespace
{

using Topics = topics::command::GimbalMode;

constexpr hal::os::Microseconds STEP{1000U};
constexpr hal::os::Microseconds INPUT_TIMEOUT{50000U};
constexpr hal::os::Microseconds TARGET_TIMEOUT{20000U};
constexpr std::uint16_t GIMBAL_FLAG{0x0002U};
constexpr std::uint16_t ESTOP_FLAG{0x0008U};
constexpr float ENGAGE_RANGE{0.2F};
// 底盘：左摇杆 y 前后、x 左右（向右推 → 向右走，vy 为负），满量程 2 m/s，合速度上限 2.5 m/s，小陀螺 5 rad/s
constexpr float DRIVE_FULL_SCALE{2.0F};
constexpr float MAXIMUM_SPEED{2.5F};
constexpr float SPIN_RATE{5.0F};
constexpr std::uint8_t SPIN_SWITCH{3U};
constexpr std::uint8_t FREE_SWITCH{4U};
constexpr std::uint8_t DEPLOY_SWITCH{5U};

command::Parameters parameters()
{
    command::Parameters parameters{};
    parameters.functions = {
        command::Bindings{command::on_switch(command::Source::REMOTE, 0U, topics::SwitchPosition::UP),
                          command::unbound()},
        command::Bindings{command::on_switch(command::Source::REMOTE, 1U, topics::SwitchPosition::UP),
                          command::unbound()},
        command::Bindings{command::on_switch(command::Source::REMOTE, 2U, topics::SwitchPosition::DOWN),
                          command::unbound()},
        command::Bindings{command::on_switch(command::Source::REMOTE, SPIN_SWITCH, topics::SwitchPosition::UP),
                          command::unbound()},
        command::Bindings{command::on_switch(command::Source::REMOTE, FREE_SWITCH, topics::SwitchPosition::UP),
                          command::unbound()},
        command::Bindings{command::on_switch(command::Source::REMOTE, DEPLOY_SWITCH, topics::SwitchPosition::UP),
                          command::unbound()},
    };
    parameters.manual = command::ManualAim{topics::STICK_RIGHT_X, topics::STICK_RIGHT_Y, 3.0F, 2.0F, 6.0F};
    parameters.chassis = command::ChassisDrive{
        topics::STICK_LEFT_Y, topics::STICK_LEFT_X, DRIVE_FULL_SCALE, -DRIVE_FULL_SCALE, MAXIMUM_SPEED, SPIN_RATE};
    parameters.engage_range_rad = ENGAGE_RANGE;
    parameters.input_timeout_us = INPUT_TIMEOUT;
    parameters.target_timeout_us = TARGET_TIMEOUT;
    // 拨上确认关掉：这里的场景测基线、重连与各功能；确认本身由 arm_confirm 用 profile 的取值测
    parameters.arm_stop_hold_us = 0U;
    parameters.arm_run_hold_us = 0U;
    parameters.arm_stick_deadband = 1.0F;
    return parameters;
}

/** 拨上确认按 profile：停止档停够 300 ms、运行档稳住 100 ms、摇杆在 ±0.1 以内。 */
command::Parameters confirm_parameters()
{
    command::Parameters confirm = parameters();
    confirm.arm_stop_hold_us = 300000U;
    confirm.arm_run_hold_us = 100000U;
    confirm.arm_stick_deadband = 0.1F;
    return confirm;
}

/** PC_DIRECT：遥控短路。接管范围设 0，测试里不用发 gimbal.state。 */
command::Parameters direct_parameters()
{
    command::Parameters direct = parameters();
    direct.input_policy = command::InputPolicy::PC_DIRECT;
    direct.engage_range_rad = 0.0F;
    return direct;
}

struct Publishers
{
    topic::Publisher<topics::OperatorInput> input;
    topic::Publisher<topics::pc_link::Control> control;
    topic::Publisher<topics::gimbal::State> state;
};

struct Rig
{
    explicit Rig(Publishers &publishers, const command::Parameters &configuration = parameters()) noexcept
        : parameters_{configuration}, publishers_{publishers}
    {
    }

    command::Arbiter arbiter{};
    topic::Subscriber<topics::safety::Stop> stop{topics::safety::stop};
    topic::Subscriber<topics::command::Gimbal> gimbal{topics::command::gimbal};
    topic::Subscriber<topics::command::Chassis> chassis{topics::command::chassis};

    bool init()
    {
        mock::reset();
        mock::set_now_us(1000U);
        return arbiter.init(parameters_);
    }

    /** 发布一份操作输入：三档开关、两根摇杆与键盘位，其余为默认。 */
    void publish_input(bool run,
                       bool auto_aim,
                       bool fire,
                       bool connected,
                       float yaw_stick = 0.0F,
                       float pitch_stick = 0.0F,
                       std::uint16_t keys = 0U)
    {
        topics::OperatorInput message{};
        message.switches[0] = run ? topics::SwitchPosition::UP : topics::SwitchPosition::DOWN;
        message.switches[1] = auto_aim ? topics::SwitchPosition::UP : topics::SwitchPosition::DOWN;
        message.switches[2] = fire ? topics::SwitchPosition::DOWN : topics::SwitchPosition::UP;
        message.sticks[topics::STICK_RIGHT_X] = yaw_stick;
        message.sticks[topics::STICK_RIGHT_Y] = pitch_stick;
        message.keys = keys;
        message.has_remote = true;
        message.connected = connected;
        message.timestamp_us = hal::os::now_us();
        publishers_.input.publish(message);
    }

    /** 发布云台的当前状态：接管范围用它算，yaw 关节角随底盘指令转发。 */
    void publish_state(float yaw,
                       float pitch,
                       float joint = 0.0F,
                       float joint_rate = 0.0F,
                       bool joint_valid = true,
                       bool spin_permitted = true,
                       bool chassis_inhibited = false,
                       bool spin_pending = false,
                       bool follow_permitted = true,
                       bool steer_permitted = false)
    {
        topics::gimbal::State message{};
        message.yaw_target_rad = yaw;
        message.pitch_target_rad = pitch;
        message.yaw_joint_rad = joint;
        message.yaw_joint_rate = joint_rate;
        message.yaw_joint_valid = joint_valid;
        message.spin_permitted = spin_permitted;
        message.spin_pending = spin_pending;
        message.chassis_inhibited = chassis_inhibited;
        message.follow_permitted = follow_permitted;
        message.steer_permitted = steer_permitted;
        message.timestamp_us = hal::os::now_us();
        publishers_.state.publish(message);
    }

    void publish_control(float yaw,
                         float pitch,
                         std::uint16_t flags = GIMBAL_FLAG,
                         float yaw_rate = 0.0F,
                         float pitch_rate = 0.0F,
                         std::uint16_t validity_hint_ms = 0U,
                         float yaw_accel = 0.0F,
                         float pitch_accel = 0.0F)
    {
        topics::pc_link::Control message{};
        message.flags = flags;
        message.gimbal_yaw = yaw;
        message.gimbal_pitch = pitch;
        message.gimbal_yaw_rate = yaw_rate;
        message.gimbal_pitch_rate = pitch_rate;
        message.gimbal_yaw_accel = yaw_accel;
        message.gimbal_pitch_accel = pitch_accel;
        message.validity_hint_ms = validity_hint_ms;
        message.received_us = hal::os::now_us();
        publishers_.control.publish(message);
    }

    void tick(hal::os::Microseconds delta = STEP)
    {
        arbiter.step(hal::os::now_us());
        topics::safety::Stop stop_message{};
        if (stop.update(stop_message))
        {
            stop_message_ = stop_message;
            has_stop_ = true;
        }
        topics::command::Gimbal command_message{};
        if (gimbal.update(command_message))
        {
            command_message_ = command_message;
            has_command_ = true;
        }
        topics::command::Chassis chassis_message{};
        if (chassis.update(chassis_message))
        {
            chassis_message_ = chassis_message;
            has_chassis_ = true;
        }
        mock::advance_us(delta);
    }

    /** 底盘：运行档、左摇杆（forward 向上推为正、right 向右推为正）、小陀螺与不跟随两个开关，跑一轮。 */
    void step_drive(float forward,
                    float right,
                    bool spin = false,
                    bool free = false,
                    bool run = true,
                    bool connected = true,
                    bool deploy = false)
    {
        topics::OperatorInput message{};
        message.switches[0] = run ? topics::SwitchPosition::UP : topics::SwitchPosition::DOWN;
        message.switches[1] = topics::SwitchPosition::DOWN;
        message.switches[2] = topics::SwitchPosition::UP;
        message.switches[SPIN_SWITCH] = spin ? topics::SwitchPosition::UP : topics::SwitchPosition::DOWN;
        message.switches[FREE_SWITCH] = free ? topics::SwitchPosition::UP : topics::SwitchPosition::DOWN;
        message.switches[DEPLOY_SWITCH] = deploy ? topics::SwitchPosition::UP : topics::SwitchPosition::DOWN;
        message.sticks[topics::STICK_LEFT_Y] = forward;
        message.sticks[topics::STICK_LEFT_X] = right;
        message.has_remote = true;
        message.connected = connected;
        message.timestamp_us = hal::os::now_us();
        publishers_.input.publish(message);
        tick();
    }

    /** 发布输入再跑一轮，返回这一轮发出的两样东西。 */
    void step_with(bool run,
                   bool auto_aim = false,
                   bool fire = false,
                   bool connected = true,
                   float yaw_stick = 0.0F,
                   float pitch_stick = 0.0F,
                   std::uint16_t keys = 0U)
    {
        publish_input(run, auto_aim, fire, connected, yaw_stick, pitch_stick, keys);
        tick();
    }

    const topics::safety::Stop &last_stop() const
    {
        assert(has_stop_);
        return stop_message_;
    }

    const topics::command::Gimbal &last_command() const
    {
        assert(has_command_);
        return command_message_;
    }

    const topics::command::Chassis &last_chassis() const
    {
        assert(has_chassis_);
        return chassis_message_;
    }

  private:
    command::Parameters parameters_{};
    Publishers &publishers_;
    topics::safety::Stop stop_message_{};
    topics::command::Gimbal command_message_{};
    topics::command::Chassis chassis_message_{};
    bool has_stop_{false};
    bool has_command_{false};
    bool has_chassis_{false};
};

bool near(float a, float b, float tolerance = 1.0e-6F)
{
    return std::fabs(a - b) <= tolerance;
}

// 上电时已经在运行档：stop 为假但 arm_sequence 不变（安全门不会放开）；拨回再拨上才加 1
int scenario_run_baseline(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.step_with(true);
    const topics::safety::Stop first = rig.last_stop();
    assert(!first.stop && first.arm_sequence == 0U);
    assert(rig.arbiter.report().input_connected && rig.arbiter.report().run);
    rig.step_with(false);
    assert(rig.last_stop().stop);
    rig.step_with(true);
    const topics::safety::Stop again = rig.last_stop();
    assert(!again.stop && again.arm_sequence == 1U);
    assert(rig.arbiter.report().release_count == 1U);
    return 0;
}

// 拨上确认：停止立即生效；放开要先停够、再稳住、摇杆回中。接收机一帧异常的拨杆值放不开安全门
int scenario_arm_confirm(Publishers &publishers)
{
    Rig rig{publishers, confirm_parameters()};
    assert(rig.init());
    const auto hold = [&](int milliseconds, bool run, float forward = 0.0F, bool connected = true)
    {
        for (int step = 0; step < milliseconds; ++step)
        {
            rig.step_drive(forward, 0.0F, false, false, run, connected);
        }
    };

    // 上电就在运行档：一直不放开；中间一拍下档再回来也不算（之前没停够）
    hold(500, true);
    assert(rig.last_stop().arm_sequence == 0U);
    hold(1, false);
    assert(rig.last_stop().stop);
    hold(500, true);
    assert(rig.last_stop().arm_sequence == 0U);
    assert(rig.arbiter.report().short_stop_count == 1U && !rig.arbiter.report().arm_pending);

    // 停够 300 ms 再拨上：拨上那一拍起算的 100 ms 在等，稳住后加 1
    hold(300, false);
    hold(100, true);
    assert(rig.last_stop().arm_sequence == 0U && rig.arbiter.report().arm_pending);
    hold(1, true);
    assert(!rig.last_stop().stop && rig.last_stop().arm_sequence == 1U);
    assert(!rig.arbiter.report().arm_pending && rig.arbiter.report().release_count == 1U);

    // 停止当拍生效；停了 299 ms 就拨上不算
    hold(1, false);
    assert(rig.last_stop().stop);
    hold(298, false);
    hold(300, true);
    assert(rig.last_stop().arm_sequence == 1U && rig.arbiter.report().short_stop_count == 2U);

    // 停止档里只来一拍运行：stop 当拍为假，但没有确认，arm_sequence 不变（安全门不放开），下一拍又停
    hold(400, false);
    hold(1, true);
    assert(!rig.last_stop().stop && rig.last_stop().arm_sequence == 1U);
    hold(1, false);
    assert(rig.last_stop().stop && rig.last_stop().arm_sequence == 1U);

    // 停够了，但拨上时摇杆推着：一直等，回中才放开
    hold(400, false);
    hold(300, true, 0.5F);
    assert(rig.last_stop().arm_sequence == 1U && rig.arbiter.report().arm_pending);
    hold(1, true);
    assert(rig.last_stop().arm_sequence == 2U);

    // 断开后重连：停止档从重连那一刻重新计时
    hold(400, false);
    hold(10, false, 0.0F, false);
    hold(200, false);
    hold(200, true);
    assert(rig.last_stop().arm_sequence == 2U);
    hold(300, false);
    hold(101, true);
    assert(rig.last_stop().arm_sequence == 3U);
    return 0;
}

// PC_DIRECT：没有遥控输入，上电 100 ms 后自动产生一次 arm_sequence 变化（相当于人工拨上）
int scenario_pc_direct_arm(Publishers &publishers)
{
    Rig rig{publishers, direct_parameters()};
    assert(rig.init());

    // 第一拍先发"停"：安全门由此取到 arm_sequence 的基线
    rig.tick();
    assert(rig.last_stop().stop && rig.last_stop().arm_sequence == 0U);
    assert(!rig.arbiter.report().run);
    assert(rig.arbiter.report().input_connected && rig.arbiter.report().input_bypassed);

    // 100 ms 后三个功能一起成立，RUN 的上升沿让 arm_sequence 加 1
    for (int step = 0; step < 120; ++step)
    {
        rig.tick();
    }
    assert(!rig.last_stop().stop);
    assert(rig.last_stop().arm_sequence == 1U);
    assert(rig.arbiter.report().run && rig.arbiter.report().release_count == 1U);
    assert(rig.arbiter.report().auto_aim && rig.arbiter.report().fire);

    // 遥控断开、运行档关着（甚至完全没接接收机）都不影响
    rig.publish_input(false, false, false, false);
    rig.tick();
    assert(!rig.last_stop().stop && rig.arbiter.report().run);
    return 0;
}

// PC_DIRECT：没有拨杆，PC 目标有效就接管；目标无效回 HOLD（不是 RATE）
int scenario_pc_direct_engage(Publishers &publishers)
{
    Rig rig{publishers, direct_parameters()};
    assert(rig.init());
    for (int step = 0; step < 120; ++step)
    {
        rig.tick();
    }
    assert(rig.arbiter.report().run);

    rig.publish_control(0.3F, -0.2F);
    rig.tick();
    assert(rig.last_command().mode == Topics::ABSOLUTE);
    assert(rig.arbiter.report().engaged);

    rig.publish_control(0.3F, -0.2F, 0U); // flags 没有云台位：目标无效
    rig.tick();
    assert(rig.last_command().mode == Topics::HOLD);
    assert(!rig.arbiter.report().engaged);
    return 0;
}

// PC_DIRECT：PC 的 flags bit3 当急停；清除后自动再确认一次
int scenario_pc_direct_estop(Publishers &publishers)
{
    Rig rig{publishers, direct_parameters()};
    assert(rig.init());
    for (int step = 0; step < 120; ++step)
    {
        rig.tick();
    }
    assert(!rig.last_stop().stop && rig.last_stop().arm_sequence == 1U);

    rig.publish_control(0.3F, 0.0F, GIMBAL_FLAG | ESTOP_FLAG);
    rig.tick();
    assert(rig.last_stop().stop && rig.last_stop().arm_sequence == 1U);
    assert(!rig.arbiter.report().run);

    rig.publish_control(0.3F, 0.0F, GIMBAL_FLAG);
    rig.tick();
    assert(!rig.last_stop().stop && rig.last_stop().arm_sequence == 2U);
    assert(rig.arbiter.report().run);
    return 0;
}

// 失控保护：期间 stop；恢复时拨杆仍在运行档不算一次拨上，要拨回去再拨上
int scenario_failsafe(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.step_with(true);
    assert(!rig.last_stop().stop && rig.last_stop().arm_sequence == 0U);

    rig.step_with(true, false, false, false); // 接收机报失控保护
    assert(rig.last_stop().stop);
    assert(!rig.arbiter.report().input_connected);

    rig.step_with(true); // 恢复，拨杆还在运行档
    assert(!rig.last_stop().stop && rig.last_stop().arm_sequence == 0U);

    rig.step_with(false);
    assert(rig.last_stop().stop);
    rig.step_with(true);
    assert(!rig.last_stop().stop && rig.last_stop().arm_sequence == 1U);
    return 0;
}

// 消息停了（最后一条还写着 connected）：超过 input_timeout_us 后 stop；恢复后要重新拨
int scenario_input_timeout(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.step_with(true);
    assert(!rig.last_stop().stop);
    for (hal::os::Microseconds elapsed = 0U; elapsed < INPUT_TIMEOUT; elapsed += STEP)
    {
        rig.tick();
    }
    rig.tick();
    assert(rig.last_stop().stop);
    assert(!rig.arbiter.report().input_connected);
    rig.step_with(true); // 恢复，拨杆还在运行档
    assert(!rig.last_stop().stop && rig.last_stop().arm_sequence == 0U);
    return 0;
}

// 自瞄开着、按住开火、PC 目标有效：ABSOLUTE，目标和前馈是 PC 的
int scenario_auto_aim(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_state(0.3F, -0.2F);
    // 角加速度只做前馈：仲裁原样透传，不参与目标外推
    rig.publish_control(0.3F, -0.2F, GIMBAL_FLAG, 0.0F, 0.0F, 0U, 12.5F, -3.0F);
    rig.step_with(true, true, true);
    const topics::command::Gimbal command = rig.last_command();
    assert(command.mode == Topics::ABSOLUTE);
    assert(std::fabs(command.yaw_rad - 0.3F) < 1.0e-6F);
    assert(std::fabs(command.pitch_rad + 0.2F) < 1.0e-6F);
    assert(command.yaw_accel == 12.5F && command.pitch_accel == -3.0F);
    assert(rig.arbiter.report().engaged && rig.arbiter.report().engage_count == 1U);
    return 0;
}

// 接管时按 PC 给的角速度把目标外推到这一轮：两帧之间线性外推、最多推 20 ms、新帧到了从新帧算、
// yaw 跨 ±π 时回绕。不外推的话两帧之间目标是阶梯、前馈却是连续的速度
int scenario_extrapolate(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_state(0.3F, -0.2F);
    rig.publish_control(0.3F, -0.2F, GIMBAL_FLAG, 2.0F, -1.0F, 50U, 12.5F, -3.0F); // 有效期 50 ms，比外推上限长
    rig.step_with(true, true, true);
    assert(rig.last_command().mode == Topics::ABSOLUTE);
    assert(std::fabs(rig.last_command().yaw_rad - 0.3F) < 1.0e-6F);
    for (int index = 0; index < 5; ++index)
    {
        rig.step_with(true, true, true); // 5 ms 没有新帧
    }
    assert(rig.last_command().mode == Topics::ABSOLUTE);
    assert(std::fabs(rig.last_command().yaw_rad - (0.3F + 2.0F * 0.005F)) < 1.0e-5F);
    assert(std::fabs(rig.last_command().pitch_rad - (-0.2F - 1.0F * 0.005F)) < 1.0e-5F);
    assert(std::fabs(rig.last_command().yaw_rate - 2.0F) < 1.0e-6F);
    // 角加速度是前馈，不随外推时间变化
    assert(rig.last_command().yaw_accel == 12.5F && rig.last_command().pitch_accel == -3.0F);
    for (int index = 0; index < 25; ++index)
    {
        rig.step_with(true, true, true); // 共 30 ms：超过外推上限 20 ms，但还在有效期内
    }
    assert(rig.last_command().mode == Topics::ABSOLUTE);
    assert(std::fabs(rig.last_command().yaw_rad - (0.3F + 2.0F * 0.020F)) < 1.0e-5F);
    assert(std::fabs(rig.last_command().pitch_rad - (-0.2F - 1.0F * 0.020F)) < 1.0e-5F);

    // 新帧到了：从新帧重新算，这一拍不外推
    rig.publish_state(0.35F, -0.22F);
    rig.publish_control(0.35F, -0.22F, GIMBAL_FLAG, 2.0F, -1.0F, 50U);
    rig.step_with(true, true, true);
    assert(std::fabs(rig.last_command().yaw_rad - 0.35F) < 1.0e-6F);

    // yaw 外推跨过 +π：回绕到 −π 那一侧
    rig.publish_state(3.13F, -0.2F);
    rig.publish_control(3.13F, -0.2F, GIMBAL_FLAG, 2.0F, 0.0F, 50U);
    rig.step_with(true, true, true);
    for (int index = 0; index < 10; ++index)
    {
        rig.step_with(true, true, true);
    }
    const float expected = 3.13F + 2.0F * 0.010F - 2.0F * 3.14159265F;
    assert(rig.last_command().mode == Topics::ABSOLUTE);
    assert(std::fabs(rig.last_command().yaw_rad - expected) < 1.0e-4F);
    return 0;
}

// 自瞄开着、没按开火 → RATE；按着开火、自瞄没开 → RATE
int scenario_no_engage(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_control(0.3F, 0.0F, GIMBAL_FLAG, 0.0F, 0.0F, 0U, 12.5F, -3.0F);
    rig.step_with(true, true, false); // 没开自瞄：不接管，角加速度也不许漏出去
    assert(rig.last_command().mode == Topics::RATE);
    assert(rig.last_command().yaw_accel == 0.0F && rig.last_command().pitch_accel == 0.0F);
    rig.step_with(true, false, true);
    assert(rig.last_command().mode == Topics::RATE);
    assert(!rig.arbiter.report().engaged);
    return 0;
}

// PC 目标无效（过期、bit1 为 0、bit3 为 1）→ RATE
int scenario_pc_invalid(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_state(0.0F, 0.0F);
    for (std::uint16_t flags : {static_cast<std::uint16_t>(0U), static_cast<std::uint16_t>(GIMBAL_FLAG | ESTOP_FLAG)})
    {
        rig.publish_control(0.1F, 0.0F, flags);
        rig.step_with(true, true, true);
        assert(rig.last_command().mode == Topics::RATE);
    }
    // 有效期过了：只发一次目标，等超过默认有效期（20 ms）
    rig.publish_control(0.1F, 0.0F);
    rig.step_with(true, true, true);
    assert(rig.last_command().mode == Topics::ABSOLUTE);
    for (hal::os::Microseconds elapsed = 0U; elapsed <= TARGET_TIMEOUT; elapsed += STEP)
    {
        rig.tick();
    }
    rig.step_with(true, true, true);
    assert(rig.last_command().mode == Topics::RATE);
    return 0;
}

// 手动：摇杆满量程、中间值、反向，钳到上限；遥控断开为 0
int scenario_manual(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.step_with(true, false, false, true, 1.0F, -1.0F);
    topics::command::Gimbal command = rig.last_command();
    assert(command.mode == Topics::RATE);
    assert(std::fabs(command.yaw_rate - 3.0F) < 1.0e-6F);
    assert(std::fabs(command.pitch_rate + 2.0F) < 1.0e-6F);
    assert(command.yaw_accel == 0.0F && command.pitch_accel == 0.0F); // 手动不给角加速度前馈

    rig.step_with(true, false, false, true, 0.5F, 0.0F);
    command = rig.last_command();
    assert(std::fabs(command.yaw_rate - 1.5F) < 1.0e-6F);
    assert(command.pitch_rate == 0.0F);

    // 超过上限：满量程参数改成 10 rad/s 的场合由参数检查挡不住，这里用 1.0 的摇杆值 × 3 rad/s 已经在上限内，
    // 换一根更大的满量程验证钳位：把 yaw 满量程当作 10 需要另一份参数，这里直接用 6 rad/s 上限核对
    assert(command.yaw_rate <= 6.0F && command.yaw_rate >= -6.0F);

    // 遥控断开：角速度为 0
    rig.step_with(true, false, false, false, 1.0F, 1.0F);
    command = rig.last_command();
    assert(command.mode == Topics::HOLD);
    assert(command.yaw_rate == 0.0F && command.pitch_rate == 0.0F);
    assert(command.yaw_accel == 0.0F && command.pitch_accel == 0.0F);
    return 0;
}

// 不在运行：HOLD
int scenario_idle(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.step_with(false, false, false, true, 1.0F, 1.0F);
    const topics::command::Gimbal command = rig.last_command();
    assert(command.mode == Topics::HOLD);
    assert(command.yaw_accel == 0.0F && command.pitch_accel == 0.0F);
    assert(rig.last_stop().stop);
    return 0;
}

// 接管范围：目标离当前瞄准方向超过 engage_range_rad 就不接管；靠近了才接管
int scenario_engage_range(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_state(0.0F, 0.0F);
    rig.publish_control(0.5F, 0.0F); // 离瞄准方向 0.5 rad，超过 0.2
    rig.step_with(true, true, true);
    assert(rig.last_command().mode == Topics::RATE);
    assert(rig.arbiter.report().engage_error_rad > 0.4F);

    rig.publish_state(0.4F, 0.0F); // 挪到 0.1 rad 之内
    rig.step_with(true, true, true);
    assert(rig.last_command().mode == Topics::ABSOLUTE);
    assert(rig.arbiter.report().engage_error_rad < 0.2F);
    return 0;
}

// 接管范围的 yaw 差要回绕：目标 3.1、瞄准 −3.1，实际只差 0.083 rad，应该接管
int scenario_engage_wrap(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_state(-3.1F, 0.0F);
    rig.publish_control(3.1F, 0.0F);
    rig.step_with(true, true, true);
    assert(rig.last_command().mode == Topics::ABSOLUTE);
    assert(rig.arbiter.report().engage_error_rad < 0.1F);
    return 0;
}

// 接管中视觉跳到远处的目标：松开接管，回到手动
int scenario_engage_jump(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_state(0.3F, 0.0F);
    rig.publish_control(0.3F, 0.0F);
    rig.step_with(true, true, true);
    assert(rig.last_command().mode == Topics::ABSOLUTE);

    rig.publish_control(1.0F, 0.0F); // 视觉跳到 1.0，瞄准方向还在 0.3
    rig.step_with(true, true, true);
    assert(rig.last_command().mode == Topics::RATE);
    assert(!rig.arbiter.report().engaged);
    return 0;
}

// TOGGLE 绑定：按一下翻转；重连时正按着不算一次按下，要松开再按
int scenario_toggle(Publishers &publishers)
{
    command::Parameters toggle_parameters = parameters();
    toggle_parameters.functions[static_cast<std::size_t>(command::Function::AUTO_AIM)][0] =
        command::on_keys(command::Source::REMOTE, topics::KEY_R, command::Trigger::TOGGLE);
    Rig rig{publishers, toggle_parameters};
    assert(rig.init());

    rig.step_with(true); // 上电时没按
    assert(!rig.arbiter.report().auto_aim);
    rig.step_with(true, false, false, true, 0.0F, 0.0F, topics::KEY_R); // 按下：翻转成开
    assert(rig.arbiter.report().auto_aim);
    rig.step_with(true, false, false, true, 0.0F, 0.0F, topics::KEY_R); // 按住：不变
    assert(rig.arbiter.report().auto_aim);
    rig.step_with(true); // 松开：保持开
    assert(rig.arbiter.report().auto_aim);
    rig.step_with(true, false, false, true, 0.0F, 0.0F, topics::KEY_R); // 再按：翻转成关
    assert(!rig.arbiter.report().auto_aim);

    // 断开时按着 R：重连时不能自己打开
    rig.step_with(true, false, false, false);
    assert(!rig.arbiter.report().auto_aim);
    rig.step_with(true, false, false, true, 0.0F, 0.0F, topics::KEY_R);
    assert(!rig.arbiter.report().auto_aim);                             // 只记下按着，不算一次按下
    rig.step_with(true);                                                // 松开
    rig.step_with(true, false, false, true, 0.0F, 0.0F, topics::KEY_R); // 再按：这时才翻成开
    assert(rig.arbiter.report().auto_aim);
    return 0;
}

// 上电后的第一条消息就已经"连着"、而且 TOGGLE 控件正按着：第一拍也不能打开
int scenario_toggle_initial(Publishers &publishers)
{
    command::Parameters toggle_parameters = parameters();
    toggle_parameters.functions[static_cast<std::size_t>(command::Function::AUTO_AIM)][0] =
        command::on_keys(command::Source::REMOTE, topics::KEY_R, command::Trigger::TOGGLE);
    Rig rig{publishers, toggle_parameters};
    assert(rig.init());

    rig.step_with(true, false, false, true, 0.0F, 0.0F, topics::KEY_R); // 第一拍就按着
    assert(!rig.arbiter.report().auto_aim);
    rig.step_with(true);                                                // 松开
    rig.step_with(true, false, false, true, 0.0F, 0.0F, topics::KEY_R); // 再按：这时才打开
    assert(rig.arbiter.report().auto_aim);
    return 0;
}

// 手动角速度超过上限时按上限走
int scenario_manual_clamp(Publishers &publishers)
{
    command::Parameters clamp_parameters = parameters();
    clamp_parameters.manual.yaw_rate_full_scale = 10.0F; // 满量程 10 rad/s，上限 6
    Rig rig{publishers, clamp_parameters};
    assert(rig.init());
    rig.step_with(true, false, false, true, 1.0F, 0.0F);
    assert(std::fabs(rig.last_command().yaw_rate - 6.0F) < 1.0e-6F);
    rig.step_with(true, false, false, true, -1.0F, 0.0F);
    assert(std::fabs(rig.last_command().yaw_rate + 6.0F) < 1.0e-6F);
    return 0;
}

// 底盘 FOLLOW：左摇杆按满量程给云台系的速度（向右推是 vy 负），wz 为 0；θ、θ̇ 原样转发，θ 回绕到 (−π, π]
int scenario_chassis_drive(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_state(0.0F, 0.0F, 0.4F, -1.5F);
    rig.step_drive(0.5F, 0.25F);
    const topics::command::Chassis command = rig.last_chassis();
    assert(command.mode == topics::command::ChassisMode::FOLLOW);
    assert(near(command.vx, 0.5F * DRIVE_FULL_SCALE));
    assert(near(command.vy, -0.25F * DRIVE_FULL_SCALE));
    assert(command.wz == 0.0F);
    assert(near(command.yaw_joint_rad, 0.4F) && near(command.yaw_joint_rate, -1.5F));
    assert(rig.arbiter.report().chassis_mode == topics::command::ChassisMode::FOLLOW);
    assert(rig.arbiter.report().yaw_joint_valid);

    // 摇杆回中：FOLLOW、速度 0（底盘自己跟随云台）
    rig.step_drive(0.0F, 0.0F);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::FOLLOW);
    assert(rig.last_chassis().vx == 0.0F && rig.last_chassis().vy == 0.0F);

    // θ 超过 π（大 yaw 加进来以后可能出现）：回绕到 −π 那一侧
    rig.publish_state(0.0F, 0.0F, 3.3F, 2.0F);
    rig.step_drive(0.0F, 0.0F);
    assert(near(rig.last_chassis().yaw_joint_rad, 3.3F - 2.0F * 3.14159265F, 1.0e-5F));
    assert(near(rig.last_chassis().yaw_joint_rate, 2.0F));
    return 0;
}

// 模式：SPIN 优先于 FREE，都不成立是 FOLLOW；SPIN 的 wz 是参数，FREE 的 wz 为 0；速度在每种模式下都给
int scenario_chassis_modes(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_state(0.0F, 0.0F);
    rig.step_drive(1.0F, 0.0F, true, false);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::SPIN);
    assert(near(rig.last_chassis().wz, SPIN_RATE));
    assert(near(rig.last_chassis().vx, DRIVE_FULL_SCALE));

    rig.step_drive(1.0F, 0.0F, false, true);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::FREE);
    assert(rig.last_chassis().wz == 0.0F);
    assert(near(rig.last_chassis().vx, DRIVE_FULL_SCALE));

    rig.step_drive(0.0F, 0.0F, true, true);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::SPIN);
    assert(near(rig.last_chassis().wz, SPIN_RATE));

    rig.step_drive(0.0F, 0.0F);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::FOLLOW);
    assert(rig.last_chassis().wz == 0.0F);

    // 收纳转向的满量程为 0（不用这个功能）：云台报 steer_permitted 也照旧跟随
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, true, false, false, true, true);
    rig.step_drive(0.0F, 0.0F);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::FOLLOW);
    assert(rig.last_chassis().wz == 0.0F && !rig.arbiter.report().steering);
    return 0;
}

// 小陀螺要云台许可（折叠云台收起时不许可）：不许可时按 FREE、FOLLOW 取；展开请求原样进 command.gimbal
int scenario_spin_interlock(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, false);
    rig.step_drive(0.0F, 0.0F, true, false);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::FOLLOW);
    assert(rig.last_chassis().wz == 0.0F);
    assert(!rig.last_command().deploy);
    rig.step_drive(0.0F, 0.0F, true, true);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::FREE);
    // 请求展开：command.gimbal 带出去；云台还没许可，仍不小陀螺
    rig.step_drive(0.0F, 0.0F, true, false, true, true, true);
    assert(rig.last_command().deploy);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::FOLLOW);
    // 展开锁止后云台许可：小陀螺档一直拨着的不算，要拨开再拨回来
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, true);
    rig.step_drive(0.0F, 0.0F, true, false, true, true, true);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::FOLLOW);
    rig.step_drive(0.0F, 0.0F, false, false, true, true, true);
    rig.step_drive(0.0F, 0.0F, true, false, true, true, true);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::SPIN);
    assert(near(rig.last_chassis().wz, SPIN_RATE));
    // 云台撤回许可（开始收起）：当轮退回跟随
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, false);
    rig.step_drive(0.0F, 0.0F, true, false, true, true, false);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::FOLLOW);
    assert(!rig.last_command().deploy);
    return 0;
}

// 小陀螺被拒绝或被撤回之后，要拨开再拨回来才重新批准：云台恢复许可时不自己重新开始自转
int scenario_spin_latch(Publishers &publishers)
{
    using topics::command::ChassisMode;
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, true);
    rig.step_drive(0.0F, 0.0F, true);
    assert(rig.last_chassis().mode == ChassisMode::SPIN); // 许可时拨上：批准
    // 云台撤回许可（折叠失去锁止）：退回跟随；恢复许可时还拨着也不重新开始
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, false);
    rig.step_drive(0.0F, 0.0F, true);
    assert(rig.last_chassis().mode == ChassisMode::FOLLOW);
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, true);
    for (int tick = 0; tick < 10; ++tick)
    {
        rig.step_drive(0.0F, 0.0F, true);
        assert(rig.last_chassis().mode == ChassisMode::FOLLOW);
    }
    rig.step_drive(0.0F, 0.0F, false);
    assert(rig.last_chassis().mode == ChassisMode::FOLLOW);
    rig.step_drive(0.0F, 0.0F, true);
    assert(rig.last_chassis().mode == ChassisMode::SPIN);
    // 运行拨杆拨下再拨上：小陀螺档一直拨着的不接着转
    rig.step_drive(0.0F, 0.0F, true, false, false);
    assert(rig.last_chassis().mode == ChassisMode::DISABLED);
    rig.step_drive(0.0F, 0.0F, true, false, true);
    assert(rig.last_chassis().mode == ChassisMode::FOLLOW);
    rig.step_drive(0.0F, 0.0F, false);
    rig.step_drive(0.0F, 0.0F, true);
    assert(rig.last_chassis().mode == ChassisMode::SPIN);

    // 云台报正在展开（spin_pending）：这期间拨的小陀螺不算被拒绝，展开完（许可）直接转，不用重新拨
    rig.step_drive(0.0F, 0.0F, false);
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, false, false, true);
    for (int tick = 0; tick < 10; ++tick)
    {
        rig.step_drive(0.0F, 0.0F, true);
        assert(rig.last_chassis().mode == ChassisMode::FOLLOW);
    }
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, true);
    rig.step_drive(0.0F, 0.0F, true);
    assert(rig.last_chassis().mode == ChassisMode::SPIN);
    // 等着的时候云台不再报正在展开（例如展开中途改成收起）：按被拒绝处理，之后许可也要重新拨
    rig.step_drive(0.0F, 0.0F, false);
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, false, false, true);
    rig.step_drive(0.0F, 0.0F, true);
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, false, false, false);
    rig.step_drive(0.0F, 0.0F, true);
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, true);
    rig.step_drive(0.0F, 0.0F, true);
    assert(rig.last_chassis().mode == ChassisMode::FOLLOW);
    // 运行拨杆拨上的时候小陀螺已经拨着，即使云台正在展开，也要重新拨
    rig.step_drive(0.0F, 0.0F, false);
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, false, false, true);
    rig.step_drive(0.0F, 0.0F, true, false, false);
    rig.step_drive(0.0F, 0.0F, true, false, true);
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, true);
    rig.step_drive(0.0F, 0.0F, true);
    assert(rig.last_chassis().mode == ChassisMode::FOLLOW);
    return 0;
}

// 合速度超过上限：vx、vy 等比例缩到上限，方向不变；没超过的不动
int scenario_chassis_clamp(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_state(0.0F, 0.0F);
    rig.step_drive(1.0F, 1.0F); // 斜着推满：(2, −2)，合速度 2.83
    const topics::command::Chassis command = rig.last_chassis();
    assert(near(std::sqrt(command.vx * command.vx + command.vy * command.vy), MAXIMUM_SPEED, 1.0e-5F));
    assert(near(command.vx, -command.vy, 1.0e-6F)); // 还是 45°
    assert(command.vx > 0.0F);

    rig.step_drive(-1.0F, 0.0F); // 2 m/s 没到上限
    assert(near(rig.last_chassis().vx, -DRIVE_FULL_SCALE) && rig.last_chassis().vy == 0.0F);
    return 0;
}

// DISABLED：没收到过 gimbal.state、关节角不可信、不在运行、遥控断开；DISABLED 时速度为 0，
// θ 可信就照填
int scenario_chassis_disabled(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());

    // 在运行，但还没有 gimbal.state：不知道云台朝哪
    rig.step_drive(1.0F, 0.0F, true);
    assert(!rig.last_stop().stop);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::DISABLED);
    assert(rig.last_chassis().vx == 0.0F && rig.last_chassis().wz == 0.0F);
    assert(!rig.arbiter.report().yaw_joint_valid);

    // 关节角不可信（yaw 电机掉线）：DISABLED，θ 不填
    rig.publish_state(0.0F, 0.0F, 0.7F, 1.0F, false);
    rig.step_drive(1.0F, 0.0F, true);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::DISABLED);
    assert(rig.last_chassis().yaw_joint_rad == 0.0F && rig.last_chassis().yaw_joint_rate == 0.0F);
    assert(!rig.arbiter.report().yaw_joint_valid);

    // 关节恢复：可以走了
    rig.publish_state(0.0F, 0.0F, 0.7F, 1.0F);
    rig.step_drive(1.0F, 0.0F);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::FOLLOW);

    // 云台在做单关节激励：底盘停，θ 照填；做完恢复
    rig.publish_state(0.0F, 0.0F, 0.7F, 1.0F, true, true, true);
    rig.step_drive(1.0F, 0.0F);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::DISABLED);
    assert(rig.last_chassis().vx == 0.0F && rig.arbiter.report().yaw_joint_valid);
    rig.publish_state(0.0F, 0.0F, 0.7F, 1.0F);
    rig.step_drive(1.0F, 0.0F);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::FOLLOW);

    // 拨回运行档：DISABLED，速度为 0，θ 照填
    rig.step_drive(1.0F, 1.0F, true, false, false);
    assert(rig.last_stop().stop);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::DISABLED);
    assert(rig.last_chassis().vx == 0.0F && rig.last_chassis().vy == 0.0F && rig.last_chassis().wz == 0.0F);
    assert(near(rig.last_chassis().yaw_joint_rad, 0.7F) && near(rig.last_chassis().yaw_joint_rate, 1.0F));

    // 遥控失控保护
    rig.step_drive(1.0F, 0.0F, true, false, true, false);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::DISABLED);
    assert(rig.last_chassis().vx == 0.0F);
    return 0;
}

// PC 直控：云台照常放开，底盘一直 DISABLED；遥控上 SPIN 拨着也不成立
int scenario_chassis_pc_direct(Publishers &publishers)
{
    Rig rig{publishers, direct_parameters()};
    assert(rig.init());
    rig.publish_state(0.0F, 0.0F, 0.2F, 0.0F);
    for (int step = 0; step < 120; ++step)
    {
        rig.tick();
    }
    assert(rig.arbiter.report().run && !rig.last_stop().stop);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::DISABLED);
    rig.step_drive(1.0F, 0.0F, true, true);
    assert(rig.arbiter.report().run);
    assert(rig.last_chassis().mode == topics::command::ChassisMode::DISABLED);
    assert(rig.last_chassis().vx == 0.0F && rig.last_chassis().wz == 0.0F);
    assert(near(rig.last_chassis().yaw_joint_rad, 0.2F));
    return 0;
}

// 参数检查
// 只有拨杆的遥控（ET08A）：运行档的中档只开云台、底盘锁住；上档全部运行。中、上之间切换不算新的放开
int scenario_chassis_lock(Publishers &publishers)
{
    using topics::SwitchPosition;
    using topics::command::ChassisMode;
    command::Parameters p = parameters();
    p.functions[static_cast<std::size_t>(command::Function::RUN)] = {
        command::on_switch(command::Source::REMOTE, 0U, SwitchPosition::UP),
        command::on_switch(command::Source::REMOTE, 0U, SwitchPosition::MIDDLE)};
    p.functions[static_cast<std::size_t>(command::Function::CHASSIS_LOCK)] = {
        command::on_switch(command::Source::REMOTE, 0U, SwitchPosition::MIDDLE), command::unbound()};
    Rig rig{publishers, p};
    assert(rig.init());
    rig.publish_state(0.0F, 0.0F);
    const auto step = [&](SwitchPosition run)
    {
        topics::OperatorInput message{};
        message.switches[0] = run;
        message.switches[1] = SwitchPosition::DOWN;
        message.switches[2] = SwitchPosition::UP;
        message.sticks[topics::STICK_LEFT_Y] = 1.0F;
        message.has_remote = true;
        message.connected = true;
        message.timestamp_us = hal::os::now_us();
        publishers.input.publish(message);
        rig.tick();
    };
    step(SwitchPosition::DOWN); // 基线
    assert(rig.last_stop().stop);
    step(SwitchPosition::MIDDLE);
    assert(!rig.last_stop().stop && rig.last_stop().arm_sequence == 1U);
    assert(rig.last_command().mode == Topics::RATE);
    assert(rig.last_chassis().mode == ChassisMode::DISABLED && rig.last_chassis().vx == 0.0F);
    assert(rig.arbiter.report().chassis_locked);
    step(SwitchPosition::UP);
    assert(!rig.last_stop().stop && rig.last_stop().arm_sequence == 1U);
    assert(rig.last_chassis().mode == ChassisMode::FOLLOW && near(rig.last_chassis().vx, DRIVE_FULL_SCALE));
    assert(!rig.arbiter.report().chassis_locked);
    // 云台撤力或折叠在收展（follow_permitted 为假）：跟随降成只平移，平移照给
    rig.publish_state(0.0F, 0.0F, 0.0F, 0.0F, true, true, false, false, false);
    step(SwitchPosition::UP);
    assert(rig.last_chassis().mode == ChassisMode::FREE && near(rig.last_chassis().vx, DRIVE_FULL_SCALE));
    assert(rig.last_chassis().wz == 0.0F);
    rig.publish_state(0.0F, 0.0F);
    step(SwitchPosition::UP);
    assert(rig.last_chassis().mode == ChassisMode::FOLLOW);
    step(SwitchPosition::MIDDLE);
    assert(!rig.last_stop().stop && rig.last_chassis().mode == ChassisMode::DISABLED);
    step(SwitchPosition::DOWN);
    assert(rig.last_stop().stop && rig.last_chassis().mode == ChassisMode::DISABLED);
    return 0;
}

// engage_requires_fire 为 false：自瞄开着、PC 目标有效就接管，不用开火；关掉自瞄回到手动
int scenario_engage_without_fire(Publishers &publishers)
{
    command::Parameters p = parameters();
    p.engage_requires_fire = false;
    Rig rig{publishers, p};
    assert(rig.init());
    rig.publish_state(0.3F, -0.2F);
    rig.publish_control(0.3F, -0.2F);
    rig.step_with(true, true, false);
    assert(rig.last_command().mode == Topics::ABSOLUTE && rig.arbiter.report().engaged);
    assert(!rig.arbiter.report().fire);
    rig.publish_control(0.3F, -0.2F);
    rig.step_with(true, false, false);
    assert(rig.last_command().mode == Topics::RATE && !rig.arbiter.report().engaged);
    return 0;
}

// PC 目标只来过一次：失效以后一直失效，跨过时刻回绕也不会重新接管
int scenario_pc_stale_wrap(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.publish_state(0.3F, -0.2F);
    const hal::os::Microseconds stamp = hal::os::now_us();
    rig.publish_control(0.3F, -0.2F);
    rig.step_with(true, true, true);
    assert(rig.last_command().mode == Topics::ABSOLUTE && rig.arbiter.report().engaged);
    for (const hal::os::Microseconds age : {300000U, 0x7FFFFFFFU, 0x80000000U, 0xFFFFFFFFU - 500U, 1000U})
    {
        mock::set_now_us(stamp + age);
        rig.publish_state(0.3F, -0.2F);
        rig.step_with(true, true, true);
        assert(rig.last_command().mode == Topics::RATE && !rig.arbiter.report().engaged);
    }
    rig.publish_control(0.3F, -0.2F); // 新目标来了照常接管
    rig.step_with(true, true, true);
    assert(rig.last_command().mode == Topics::ABSOLUTE && rig.arbiter.report().engaged);
    return 0;
}

// 收纳转向：云台报 steer_permitted 时底盘 FREE，wz = yaw 摇杆 × 满量程（钳到满量程），优先于跟随、
// 拨着（不许可的）小陀螺也一样；云台指令 RATE、yaw 角速度 0，不接管自瞄。云台撤销许可的下一轮回到原来的规则
int scenario_steer(Publishers &publishers)
{
    using topics::SwitchPosition;
    using topics::command::ChassisMode;
    command::Parameters p = parameters();
    p.chassis.steer_rate_full_scale = -2.0F;
    Rig rig{publishers, p};
    assert(rig.init());
    const auto step = [&](float yaw_stick, bool auto_aim = false, bool spin = false)
    {
        topics::OperatorInput message{};
        message.switches[0] = SwitchPosition::UP;
        message.switches[1] = auto_aim ? SwitchPosition::UP : SwitchPosition::DOWN;
        message.switches[2] = SwitchPosition::DOWN; // 开火
        message.switches[SPIN_SWITCH] = spin ? SwitchPosition::UP : SwitchPosition::DOWN;
        message.sticks[topics::STICK_RIGHT_X] = yaw_stick;
        message.sticks[topics::STICK_RIGHT_Y] = 0.5F;
        message.sticks[topics::STICK_LEFT_Y] = 0.5F;
        message.has_remote = true;
        message.connected = true;
        message.timestamp_us = hal::os::now_us();
        publishers.input.publish(message);
        rig.tick();
    };
    // 收纳锁零稳住：yaw 摇杆给 wz（往右推 → 负），平移照常
    rig.publish_state(0.3F, -0.2F, 0.0F, 0.0F, true, false, false, false, true, true);
    step(0.5F);
    assert(rig.last_chassis().mode == ChassisMode::FREE && near(rig.last_chassis().wz, -1.0F));
    assert(near(rig.last_chassis().vx, 0.5F * DRIVE_FULL_SCALE));
    assert(rig.last_command().mode == Topics::RATE && rig.last_command().yaw_rate == 0.0F);
    assert(near(rig.last_command().pitch_rate, 1.0F) && rig.arbiter.report().steering);
    step(-1.0F);
    assert(near(rig.last_chassis().wz, 2.0F));
    // 自瞄开着、PC 目标有效且在范围内：不接管，仍是转向
    rig.publish_control(0.3F, -0.2F);
    step(1.0F, true);
    assert(rig.last_command().mode == Topics::RATE && !rig.arbiter.report().engaged);
    assert(rig.last_chassis().mode == ChassisMode::FREE && near(rig.last_chassis().wz, -2.0F));
    // 拨着小陀螺（云台不许可）：仍是转向
    step(1.0F, false, true);
    assert(rig.last_chassis().mode == ChassisMode::FREE && near(rig.last_chassis().wz, -2.0F));
    // 撤销（开始展开，折叠在过渡）：只平移，wz = 0；自瞄照原来的规则接管
    rig.publish_state(0.3F, -0.2F, 0.0F, 0.0F, true, false, false, true, false, false);
    rig.publish_control(0.3F, -0.2F);
    step(1.0F, true);
    assert(rig.last_chassis().mode == ChassisMode::FREE && rig.last_chassis().wz == 0.0F);
    assert(rig.last_command().mode == Topics::ABSOLUTE && !rig.arbiter.report().steering);
    // 撤销（偏离零位，云台仍在收起位）：回到跟随，yaw 摇杆转云台
    rig.publish_state(0.3F, -0.2F, 0.0F, 0.0F, true, false, false, false, true, false);
    step(1.0F);
    assert(rig.last_chassis().mode == ChassisMode::FOLLOW && rig.last_chassis().wz == 0.0F);
    assert(rig.last_command().mode == Topics::RATE && near(rig.last_command().yaw_rate, 3.0F));
    return 0;
}

int scenario_reject(Publishers &)
{
    command::Arbiter arbiter;
    command::Parameters bad = parameters();
    bad.functions[0][0] = command::on_switch(command::Source::REMOTE, 8U, topics::SwitchPosition::UP);
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.functions[0][0] = command::on_switch(command::Source::REMOTE, 0U, topics::SwitchPosition::NONE);
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.functions[1][1] = command::on_keys(command::Source::REMOTE, 0U);
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.functions[2][1] = command::on_mouse(command::Source::REMOTE, 0U);
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.manual.yaw_stick = topics::STICK_COUNT;
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.manual.maximum_rate = 0.0F;
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.engage_range_rad = -1.0F;
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.chassis.steer_rate_full_scale = std::numeric_limits<float>::quiet_NaN();
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.input_timeout_us = 0U;
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.arm_stick_deadband = -0.1F;
    assert(!arbiter.init(bad));
    bad.arm_stick_deadband = 1.5F;
    assert(!arbiter.init(bad));
    bad.arm_stick_deadband = NAN;
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.target_timeout_us = 0U;
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.chassis.vx_stick = topics::STICK_COUNT;
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.chassis.vy_stick = topics::STICK_COUNT;
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.chassis.maximum_speed = 0.0F;
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.chassis.vy_full_scale = INFINITY;
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.chassis.spin_rate = NAN;
    assert(!arbiter.init(bad));
    bad = parameters();
    bad.functions[static_cast<std::size_t>(command::Function::SPIN)][1] = command::on_keys(command::Source::REMOTE, 0U);
    assert(!arbiter.init(bad));
    assert(arbiter.init(parameters()));
    std::puts("arbiter reject: 全部通过");
    return 0;
}

} // namespace

int main(int argc, char **argv)
{
    Publishers publishers{topics::remote::input.claim_publisher(),
                          topics::pc_link::control.claim_publisher(),
                          topics::gimbal::state.claim_publisher()};
    assert(publishers.input && publishers.control && publishers.state);
    if (argc != 2)
    {
        std::fprintf(
            stderr,
            "用法：%s run_baseline|pc_direct_arm|pc_direct_engage|pc_direct_estop|failsafe|input_timeout|auto_aim|"
            "no_engage|pc_invalid|manual|engage_range|"
            "engage_wrap|engage_jump|toggle|toggle_initial|manual_clamp|idle|extrapolate|chassis_drive|"
            "chassis_modes|spin_interlock|spin_latch|chassis_clamp|chassis_disabled|chassis_pc_direct|chassis_lock|"
            "engage_without_fire|reject\n",
            argv[0]);
        return 2;
    }
    const char *scenario = argv[1];
    if (std::strcmp(scenario, "run_baseline") == 0)
    {
        return scenario_run_baseline(publishers);
    }
    if (std::strcmp(scenario, "pc_direct_arm") == 0)
    {
        return scenario_pc_direct_arm(publishers);
    }
    if (std::strcmp(scenario, "pc_direct_engage") == 0)
    {
        return scenario_pc_direct_engage(publishers);
    }
    if (std::strcmp(scenario, "pc_direct_estop") == 0)
    {
        return scenario_pc_direct_estop(publishers);
    }
    if (std::strcmp(scenario, "failsafe") == 0)
    {
        return scenario_failsafe(publishers);
    }
    if (std::strcmp(scenario, "input_timeout") == 0)
    {
        return scenario_input_timeout(publishers);
    }
    if (std::strcmp(scenario, "auto_aim") == 0)
    {
        return scenario_auto_aim(publishers);
    }
    if (std::strcmp(scenario, "no_engage") == 0)
    {
        return scenario_no_engage(publishers);
    }
    if (std::strcmp(scenario, "pc_invalid") == 0)
    {
        return scenario_pc_invalid(publishers);
    }
    if (std::strcmp(scenario, "manual") == 0)
    {
        return scenario_manual(publishers);
    }
    if (std::strcmp(scenario, "engage_range") == 0)
    {
        return scenario_engage_range(publishers);
    }
    if (std::strcmp(scenario, "engage_wrap") == 0)
    {
        return scenario_engage_wrap(publishers);
    }
    if (std::strcmp(scenario, "engage_jump") == 0)
    {
        return scenario_engage_jump(publishers);
    }
    if (std::strcmp(scenario, "toggle_initial") == 0)
    {
        return scenario_toggle_initial(publishers);
    }
    if (std::strcmp(scenario, "toggle") == 0)
    {
        return scenario_toggle(publishers);
    }
    if (std::strcmp(scenario, "manual_clamp") == 0)
    {
        return scenario_manual_clamp(publishers);
    }
    if (std::strcmp(scenario, "idle") == 0)
    {
        return scenario_idle(publishers);
    }
    if (std::strcmp(scenario, "extrapolate") == 0)
    {
        return scenario_extrapolate(publishers);
    }
    if (std::strcmp(scenario, "chassis_drive") == 0)
    {
        return scenario_chassis_drive(publishers);
    }
    if (std::strcmp(scenario, "chassis_modes") == 0)
    {
        return scenario_chassis_modes(publishers);
    }
    if (std::strcmp(scenario, "spin_interlock") == 0)
    {
        return scenario_spin_interlock(publishers);
    }
    if (std::strcmp(scenario, "chassis_clamp") == 0)
    {
        return scenario_chassis_clamp(publishers);
    }
    if (std::strcmp(scenario, "chassis_disabled") == 0)
    {
        return scenario_chassis_disabled(publishers);
    }
    if (std::strcmp(scenario, "spin_latch") == 0)
    {
        return scenario_spin_latch(publishers);
    }
    if (std::strcmp(scenario, "steer") == 0)
    {
        return scenario_steer(publishers);
    }
    if (std::strcmp(scenario, "chassis_lock") == 0)
    {
        return scenario_chassis_lock(publishers);
    }
    if (std::strcmp(scenario, "engage_without_fire") == 0)
    {
        return scenario_engage_without_fire(publishers);
    }
    if (std::strcmp(scenario, "pc_stale_wrap") == 0)
    {
        return scenario_pc_stale_wrap(publishers);
    }
    if (std::strcmp(scenario, "chassis_pc_direct") == 0)
    {
        return scenario_chassis_pc_direct(publishers);
    }
    if (std::strcmp(scenario, "arm_confirm") == 0)
    {
        return scenario_arm_confirm(publishers);
    }
    if (std::strcmp(scenario, "reject") == 0)
    {
        return scenario_reject(publishers);
    }
    std::fprintf(stderr, "未知场景：%s\n", scenario);
    return 2;
}

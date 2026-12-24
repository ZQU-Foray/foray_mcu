// gimbal::FoldGimbal 在 platform/mock 上：四个关节用 JointLink 直接接到测试里的假电机上（不经 CAN），
// 假的 imu.attitude、command.gimbal、command.chassis 发布者。
// 每轮：假电机写反馈 → 发姿态 → step() → 假电机读指令 → 时间 +1 ms。
// 每个 topic 只能有一个发布者，场景按参数分进程运行。
#include "driver/motor/joint.hpp"
#include "gimbal/fold_gimbal.hpp"
#include "gimbal/yaw_split.hpp"
#include "mock_os.hpp"
#include "topics/command.hpp"
#include "topics/gimbal.hpp"
#include "topics/imu.hpp"
#include "unit/gimbal/excitation_scenario.hpp"
#include "unit/gimbal/feedback_loss_scenario.hpp"
#include "unit/kinematics/infantry_gimbal_model.hpp"
#include "utils/math/basic_math.hpp"
#include "utils/math/quaternion.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <limits>

namespace
{

using gimbal::FoldGimbal;
using gimbal::FoldPosture;
using topics::command::ChassisMode;
using topics::command::GimbalMode;

constexpr std::size_t JOINTS{FoldGimbal::JOINT_COUNT};
constexpr float DT{0.001F};
constexpr float DEPLOYED_MOTOR{2.68F};
constexpr float DEPLOYED_LIMIT{2.695F}; // 展开侧的界限：比展开位多 0.015 rad，比到位容差近，确认窗口的上沿取它
constexpr float GRAVITY{9.80665F};
constexpr float MAXIMUM_TORQUE{10.0F};
constexpr float YAW_LEAD{0.5F};
constexpr hal::os::Microseconds ATTITUDE_TIMEOUT{10000U};

FoldGimbal::Parameters parameters()
{
    FoldGimbal::Parameters p{};
    const gimbal::AxisLoop::Parameters loop{gimbal::AxisLoop::Gains{30.0F, 0.0F, 0.0F, 6.0F},
                                            gimbal::AxisLoop::Gains{1.0F, 5.0F, 0.5F, 5.0F}};
    p.tunable = FoldGimbal::Tunable{loop, loop, loop, loop, {}, {}}; // 默认 PID；LQR + ESO 的场景另给
    FoldPosture::Parameters &posture = p.posture;
    posture.four_bar = infantry_gimbal::fold();
    posture.stowed_motor_rad = 0.0F;
    posture.deployed_motor_rad = DEPLOYED_MOTOR;
    posture.deployed_limit_motor_rad = DEPLOYED_LIMIT;
    posture.fold_rate_rad_per_second = 3.0F;
    posture.fold_acceleration_rad_per_second2 = 12.0F;
    posture.settle_tolerance_rad = 0.03F;
    posture.settle_time_s = 0.1F;
    posture.follow_window_rad = 0.6F;
    posture.stowed_yaw_window_rad = 0.4F; // 比 YAW_LEAD 小：收起时领先上限取收纳窗口
    posture.big_yaw_rate_rad_per_second = 6.0F;
    posture.big_yaw_acceleration_rad_per_second2 = 30.0F;
    posture.big_yaw_resync_rad = 1.5F;
    posture.spin_stop_rate = 0.6F;
    posture.small_yaw_stowed = {-0.6F, 0.6F};
    posture.small_yaw_deployed = {-0.6F, 0.6F};
    posture.pitch_stowed = {-0.6F, 0.45F};
    posture.pitch_deployed = {-1.75F, 0.05F};
    posture.transition_barrel_pitch_rad = 0.0F;
    posture.transition_tracking_tolerance_rad = 0.12F;
    posture.transition_tracking_time_s = 0.05F;
    posture.fold_stall_time_s = 0.5F;
    posture.settle_timeout_s = 2.0F;
    p.chain = infantry_gimbal::chain();
    p.inertia = FoldGimbal::InertiaTable{infantry_gimbal::INERTIA_MOTOR_RAD, infantry_gimbal::INERTIA};
    p.torque_limit_newton_meter = {7.0F, 7.0F, 7.0F, 7.0F};
    p.maximum_target_rate = 6.0F;
    p.maximum_yaw_lead_rad = YAW_LEAD;
    p.stowed_yaw_rate_rad_per_second = 1.5F;
    p.stowed_yaw_acceleration_rad_per_second2 = 3.0F;
    p.pitch_deceleration_rad_per_second2 = 10.0F;
    p.stall = {0.95F, 0.2F, 0.1F, 0.5F};
    p.attitude_timeout_us = ATTITUDE_TIMEOUT;
    p.enable_timeout_us = 200000U;
    p.command_timeout_us = 100000U;
    p.joints_calibrated = true;
    return p;
}

bool near(float actual, float expected, float tolerance)
{
    return std::fabs(actual - expected) <= tolerance;
}

struct Publishers
{
    topic::Publisher<topics::imu::Attitude> attitude;
    topic::Publisher<topics::command::Gimbal> command;
    topic::Publisher<topics::command::Chassis> chassis;
};

/** 大 yaw 系的姿态（ZYX：yaw 左转、pitch 低头、roll）。 */
struct Pose
{
    float yaw{0.0F};
    float pitch{0.0F};
    float roll{0.0F};
};

class Rig final
{
  public:
    explicit Rig(Publishers &publishers) noexcept : publishers_{publishers} {}

    [[nodiscard]] bool init(const FoldGimbal::Parameters &p = parameters())
    {
        mock::reset();
        mock::set_now_us(1000U);
        for (device::Joint &joint : joints)
        {
            device::JointLink::Binding binding{};
            binding.modes = device::JointLink::TORQUE_ONLY;
            binding.motor_maximum_torque_newton_meter = MAXIMUM_TORQUE;
            binding.position_absolute = true;
            if (!device::JointLink::bind(joint, binding))
            {
                return false;
            }
            device::JointLink::set_available(joint, true);
        }
        std::array<device::Joint *, JOINTS> pointers{};
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            pointers[joint] = &joints[joint];
        }
        return gimbal.init(FoldGimbal::Config{pointers, p});
    }

    /** 跑一轮：假电机写反馈 → 发姿态 → step() → 读指令。follow 时关节理想地走到目标。 */
    void tick()
    {
        const hal::os::Microseconds now = hal::os::now_us();
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            device::Joint &j = joints[joint];
            device::JointLink::set_status(j, online, device::JointLink::enable_requested(j), fault[joint], 0U);
            device::JointLink::publish(j, device::MotorFeedback{angle[joint], rate[joint], 0.0F, 0.0F, now});
        }
        if (publish_attitude)
        {
            topics::imu::Attitude attitude{};
            const math::Quaternion q = math::from_euler_zyx_radians(math::Vector3{pose.yaw, pose.pitch, pose.roll});
            attitude.quaternion = {q.w, q.x, q.y, q.z};
            attitude.gyro_rad_per_sec = gyro;
            attitude.timestamp_us = now;
            attitude.state = topics::imu::State::READY;
            attitude.valid = true;
            publishers_.attitude.publish(attitude);
        }
        publishers_.command.publish(command);
        publishers_.chassis.publish(chassis);
        gimbal.step(now);
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            torque[joint] = device::JointLink::command(joints[joint], now).torque_newton_meter;
            if (follow && gimbal.report().mode == FoldGimbal::Mode::RUNNING)
            {
                const float target = gimbal.report().joint_target_rad[joint];
                rate[joint] = (target - angle[joint]) / DT;
                angle[joint] = target;
            }
        }
        mock::advance_us(1000U);
    }

    void run(int ticks)
    {
        for (int tick = 0; tick < ticks; ++tick)
        {
            this->tick();
        }
    }

    void aim(GimbalMode mode, float yaw, float pitch, bool deploy, float yaw_rate = 0.0F, float pitch_rate = 0.0F)
    {
        command.mode = mode;
        command.yaw_rad = yaw;
        command.pitch_rad = pitch;
        command.yaw_rate = yaw_rate;
        command.pitch_rate = pitch_rate;
        command.deploy = deploy;
    }

    FoldGimbal gimbal{};
    std::array<device::Joint, JOINTS> joints{};
    std::array<float, JOINTS> angle{};
    std::array<float, JOINTS> rate{};
    std::array<float, JOINTS> torque{};
    std::array<bool, JOINTS> fault{};
    std::array<float, 3> gyro{};
    Pose pose{};
    topics::command::Gimbal command{GimbalMode::HOLD, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, false, 0U};
    topics::command::Chassis chassis{ChassisMode::FOLLOW, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0U};
    bool online{true};
    bool follow{false};
    bool publish_attitude{true};

  private:
    Publishers &publishers_;
};

/** 测试里直接用链算的保持力矩（底盘系重力）。 */
std::array<float, JOINTS> holding(const std::array<float, JOINTS> &chain_angle, const math::Vector3 &gravity)
{
    FoldGimbal::Chain chain{};
    assert(chain.init(infantry_gimbal::chain()));
    assert(chain.update(chain_angle));
    std::array<float, JOINTS> torque{};
    assert(chain.holding_torque(gravity, torque));
    return torque;
}

// 使能：四个关节一起；进入 RUNNING 时目标取当前枪管指向；收起时不许小陀螺
int scenario_enable(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.pose.yaw = 1.0F;
    rig.angle = {0.3F, 0.2F, 0.0F, 0.1F};
    rig.run(3);
    const FoldGimbal::Report &report = rig.gimbal.report();
    assert(report.mode == FoldGimbal::Mode::RUNNING);
    for (const device::Joint &joint : rig.joints)
    {
        assert(joint.state().enabled);
    }
    // 枪管 yaw = 大 yaw 系 yaw + 小 yaw；俯仰 = 倾角 0 + 折叠 0 + pitch
    assert(near(report.barrel_yaw_rad, 1.2F, 1e-5F) && near(report.yaw_target_rad, 1.2F, 1e-5F));
    assert(near(report.barrel_pitch_rad, 0.1F, 1e-4F));
    // 收起：pitch 锁在承托位 0，世界系俯仰目标跟着写回
    assert(near(report.pitch_target_rad, 0.0F, 1e-4F) && !report.pitch_free);
    // 底盘 yaw = 大 yaw 系 yaw − 大 yaw 关节角
    assert(near(report.chassis_yaw_rad, 0.7F, 1e-5F));
    assert(report.fold == FoldPosture::Fold::STOWED && !report.spin_permitted);
    // 收纳航向保持：pitch 回承托位、小 yaw 回中；大 yaw 跟朝向，一使能还在当前角附近
    assert(report.aiming && report.heading_hold);
    for (std::size_t joint = 0U; joint < JOINTS; ++joint)
    {
        const bool centered = joint == FoldPosture::PITCH || joint == FoldPosture::SMALL_YAW;
        const float expected = centered ? 0.0F : rig.angle[joint];
        assert(near(report.joint_target_rad[joint], expected, 1e-3F));
    }
    // 姿态过期：四个一起撤销
    rig.publish_attitude = false;
    rig.run(static_cast<int>(ATTITUDE_TIMEOUT / 1000U) + 2);
    assert(report.mode == FoldGimbal::Mode::DISABLED &&
           report.last_disable_reason == FoldGimbal::DisableReason::IMU_STALE);
    for (const device::Joint &joint : rig.joints)
    {
        assert(!joint.state().enabled);
    }
    // 一个关节故障：全撤，报故障
    rig.publish_attitude = true;
    rig.run(3);
    assert(report.mode == FoldGimbal::Mode::RUNNING);
    rig.fault[2] = true;
    rig.run(1);
    assert(report.mode == FoldGimbal::Mode::DISABLED &&
           report.last_disable_reason == FoldGimbal::DisableReason::JOINT_FAULT);
    return 0;
}

// 重力前馈的方向：底盘水平时与大 yaw 转到哪无关；底盘倾斜时按倾斜后的重力算；折叠电机乘传动比
int scenario_gravity(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    // 大 yaw 关节 0.8、IMU yaw 0.8（底盘朝 0），底盘水平：等于链在底盘系竖直重力下的保持力矩
    rig.angle = {0.8F, 0.1F, 0.0F, 0.2F};
    rig.pose.yaw = 0.8F;
    rig.run(3);
    const FoldGimbal::Report &report = rig.gimbal.report();
    assert(report.mode == FoldGimbal::Mode::RUNNING);
    const std::array<float, JOINTS> level = holding({0.8F, 0.1F, report.fold_rad, 0.2F}, {0.0F, 0.0F, -GRAVITY});
    assert(near(report.gravity_newton_meter[FoldPosture::PITCH], level[3], 1e-4F));
    assert(near(report.gravity_newton_meter[FoldPosture::BIG_YAW], level[0], 1e-4F));
    assert(std::fabs(level[3]) > 0.05F); // 这个位姿下 pitch 确实有重力矩，比较才有意义

    // 底盘车头朝下倾 0.2 rad（底盘系 → 世界系 = Ry(0.2)），大 yaw 关节 0.8：IMU 看到的是 Ry(0.2)·Rz(0.8)
    const math::Quaternion chassis_tilt = math::from_euler_zyx_radians(math::Vector3{0.0F, 0.2F, 0.0F});
    const math::Quaternion joint = math::from_euler_zyx_radians(math::Vector3{0.8F, 0.0F, 0.0F});
    const math::Vector3 euler = math::to_euler_zyx_radians(math::multiply(chassis_tilt, joint));
    rig.pose = Pose{euler.x, euler.y, euler.z};
    rig.run(2);
    const math::Vector3 gravity_chassis = math::rotate_inverse(chassis_tilt, math::Vector3{0.0F, 0.0F, -GRAVITY});
    const std::array<float, JOINTS> tilted = holding({0.8F, 0.1F, report.fold_rad, 0.2F}, gravity_chassis);
    for (std::size_t j : {std::size_t{0U}, std::size_t{1U}, std::size_t{3U}})
    {
        assert(near(report.gravity_newton_meter[j], tilted[j], 2e-3F));
    }
    assert(!near(tilted[3], level[3], 0.01F)); // 倾斜确实改变了 pitch 的重力矩
    // 折叠电机：折叠关节的保持力矩 × 传动比
    rig.angle = {0.0F, 0.0F, 1.2F, -0.5F};
    rig.pose = Pose{};
    rig.run(2);
    float fold = 0.0F;
    float ratio = 0.0F;
    kinematics::FourBar four_bar{};
    assert(four_bar.init(infantry_gimbal::fold()) && four_bar.output(1.2F, fold, ratio));
    const std::array<float, JOINTS> folded = holding({0.0F, 0.0F, fold, -0.5F}, {0.0F, 0.0F, -GRAVITY});
    assert(near(report.gravity_newton_meter[FoldPosture::FOLD_MOTOR], folded[2] * ratio, 1e-4F));
    return 0;
}

// 世界系俯仰：底盘倾斜时，姿态管理拿到的是相对底盘平面的俯仰（世界系目标 − 倾角）
int scenario_tilt(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.pose.pitch = 0.1F; // 大 yaw 系车头朝下 0.1 rad，小 yaw 0：沿枪管的倾角就是 0.1
    rig.run(3);
    const FoldGimbal::Report &report = rig.gimbal.report();
    assert(near(report.tilt_rad, 0.1F, 1e-5F) && near(report.barrel_pitch_rad, 0.1F, 1e-5F));
    // 收起时 pitch 锁在承托位：瞄世界系水平也不动，世界系目标写回成枪管实际的 0.1
    rig.aim(GimbalMode::ABSOLUTE, 0.0F, 0.0F, false);
    rig.run(200);
    assert(near(report.joint_target_rad[FoldPosture::PITCH], 0.0F, 1e-5F));
    assert(near(report.pitch_target_rad, 0.1F, 1e-4F));
    // 展开锁止后瞄世界系水平：pitch 关节要再抬 0.1
    rig.follow = true;
    rig.aim(GimbalMode::ABSOLUTE, 0.0F, 0.0F, true);
    for (int tick = 0; tick < 5000 && !report.pitch_free; ++tick)
    {
        rig.tick();
    }
    assert(report.fold == FoldPosture::Fold::DEPLOYED && report.pitch_free);
    rig.run(200);
    assert(near(report.pitch_target_rad, 0.0F, 1e-5F));
    assert(near(report.joint_target_rad[FoldPosture::PITCH], -0.1F - report.fold_rad, 1e-3F));
    // 小 yaw 转 90°：枪管水平方向是大 yaw 系的 y，车头朝下的倾斜不再影响俯仰
    rig.angle[FoldPosture::SMALL_YAW] = 0.5F * math::PI;
    rig.run(1);
    assert(near(report.tilt_rad, 0.0F, 1e-4F));
    return 0;
}

// 展开、小陀螺许可：只在展开锁止、请求展开、正在出力时许可；请求收起当轮撤回
int scenario_spin_permitted(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.follow = true;
    topic::Subscriber<topics::gimbal::State> state{topics::gimbal::state};
    rig.run(3);
    rig.aim(GimbalMode::HOLD, 0.0F, 0.0F, true);
    const FoldGimbal::Report &report = rig.gimbal.report();
    bool permitted_early = false;
    bool pending_wrong = false; // spin_pending 只在正在展开时为真
    bool pending_seen = false;
    bool follow_wrong = false; // 收展过程中（姿态管理不在 IDLE）不许底盘跟随
    bool follow_blocked_seen = false;
    topics::gimbal::State message{};
    for (int tick = 0; tick < 3000 && report.fold != FoldPosture::Fold::DEPLOYED; ++tick)
    {
        rig.tick();
        permitted_early = permitted_early || (report.spin_permitted && report.fold != FoldPosture::Fold::DEPLOYED);
        pending_wrong = pending_wrong || (report.spin_pending != (report.fold == FoldPosture::Fold::DEPLOYING));
        pending_seen = pending_seen || report.spin_pending;
        if (state.update(message) && report.mode == FoldGimbal::Mode::RUNNING)
        {
            follow_wrong = follow_wrong || (message.follow_permitted != (report.stage == FoldPosture::Stage::IDLE));
            follow_blocked_seen = follow_blocked_seen || !message.follow_permitted;
        }
    }
    assert(!permitted_early && !pending_wrong && pending_seen);
    assert(!follow_wrong && follow_blocked_seen);
    assert(report.fold == FoldPosture::Fold::DEPLOYED);
    rig.run(2);
    assert(report.spin_permitted && !report.spin_pending && report.lock == FoldPosture::Lock::LOCKED);
    assert(state.update(message) && message.spin_permitted && !message.spin_pending && message.follow_permitted);
    // 枪管过渡时保持水平，展开后仍水平（HOLD 的目标是进入时的指向）
    assert(near(report.barrel_pitch_rad, 0.0F, 0.02F));
    rig.aim(GimbalMode::HOLD, 0.0F, 0.0F, false);
    rig.run(1);
    assert(!report.spin_permitted);
    // 马上又请求展开（折叠还没离开展开位）：锁止要重新确认，到位保持 0.1 s 之后才许可
    rig.aim(GimbalMode::HOLD, 0.0F, 0.0F, true);
    rig.run(5);
    assert(!report.spin_permitted && !report.spin_pending && report.lock == FoldPosture::Lock::CONFIRMING);
    rig.run(110);
    assert(report.spin_permitted);
    // 安全门锁住（关节不可用）：不出力，不许可
    for (device::Joint &joint : rig.joints)
    {
        joint.set_inhibited(true);
    }
    rig.run(1);
    assert(report.mode == FoldGimbal::Mode::DISABLED && !report.spin_permitted);
    assert(state.update(message) && !message.follow_permitted); // 撤力：底盘只平移
    return 0;
}

// RATE：收纳航向保持时 yaw 目标限角速度、角加速度，最多领先枪管收纳窗口；展开后最多领先 maximum_yaw_lead_rad；
// pitch 被形态范围钳住时写回，反推当场就动
int scenario_rate_limits(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.run(3);
    const FoldGimbal::Report &report = rig.gimbal.report();
    // 收起时一直往左推（关节不动）：先按 3 rad/s² 起步、最多 1.5 rad/s，最终领先枪管收纳窗口 0.4 就停
    const float start = report.yaw_target_rad;
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, false, 3.0F, 0.0F);
    rig.run(100);
    const float early = math::wrap_pi(report.yaw_target_rad - start);
    assert(report.heading_hold && early > 0.0F && early <= 0.5F * 3.0F * 0.1F * 0.1F + 3.0F * DT * 0.1F);
    rig.run(2000);
    assert(report.aiming && near(math::wrap_pi(report.yaw_target_rad - report.barrel_yaw_rad), 0.4F, 1e-4F));
    // 关节跟着走：收起时一直往下推，pitch 锁在承托位，目标不累积
    rig.follow = true;
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, false, 0.0F, 2.0F);
    rig.run(2000);
    assert(near(report.joint_target_rad[FoldPosture::PITCH], 0.0F, 1e-5F));
    assert(near(report.pitch_target_rad, 0.0F, 1e-4F));
    // 展开锁止后一直往下推：pitch 最多到展开上限 0.05；目标钳在那里，不越积越多
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, true);
    for (int tick = 0; tick < 5000 && !report.pitch_free; ++tick)
    {
        rig.tick();
    }
    assert(report.pitch_free);
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, true, 0.0F, 2.0F);
    rig.run(2000);
    assert(near(report.joint_target_rad[FoldPosture::PITCH], 0.05F, 1e-4F));
    const float bottom = 0.05F + report.fold_rad;
    assert(near(report.pitch_target_rad, bottom, 1e-3F));
    // 反推：下一拍目标就往回走
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, true, 0.0F, -2.0F);
    rig.run(10);
    assert(report.pitch_target_rad < bottom - 0.015F);
    // 自瞄给范围外的绝对目标：pitch 关节目标往展开上限走时按剩余距离减速，不越过端点
    rig.run(500);
    rig.aim(GimbalMode::ABSOLUTE, report.yaw_target_rad, 1.5F, true);
    float previous = report.joint_target_rad[FoldPosture::PITCH];
    float last_step = 0.0F;
    for (int tick = 0; tick < 3000 && report.joint_target_rad[FoldPosture::PITCH] < 0.05F - 1e-6F; ++tick)
    {
        rig.tick();
        const float target = report.joint_target_rad[FoldPosture::PITCH];
        assert(target <= 0.05F + 1e-6F);
        assert(target - previous <= gimbal::stopping_speed(0.05F - previous, 10.0F, DT) * DT + 1e-6F);
        last_step = target - previous;
        previous = target;
    }
    assert(near(report.joint_target_rad[FoldPosture::PITCH], 0.05F, 1e-5F));
    assert(last_step <= 2.0F * 10.0F * DT * DT);
    // 展开时关节不动（follow 关）：一直往左推 2 s，目标停在领先 YAW_LEAD 处
    rig.follow = false;
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, true, 3.0F, 0.0F);
    rig.run(2000);
    assert(report.aiming && near(math::wrap_pi(report.yaw_target_rad - report.barrel_yaw_rad), YAW_LEAD, 1e-4F));
    return 0;
}

// 收纳航向保持：收起时小 yaw、pitch 锁零，大 yaw 按世界系朝向保持（底盘转动时反向抵消），相对底盘不超过收纳窗口；
// yaw 摇杆限角速度、角加速度，不跟 ABSOLUTE；展开从当时的朝向开始瞄准；收起前大 yaw 先回零位再动折叠电机
int scenario_stowed(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.follow = true;
    topic::Subscriber<topics::gimbal::State> state{topics::gimbal::state};
    topics::gimbal::State message{};
    const FoldGimbal::Report &report = rig.gimbal.report();
    const FoldGimbal::Parameters p = parameters();
    const float window = p.posture.stowed_yaw_window_rad;
    // 底盘世界系 yaw 与角速度；板载 IMU 与大 yaw 固连：姿态 = 底盘 + 大 yaw 关节角
    float chassis = 0.0F;
    float chassis_rate = 0.0F;
    float worst_theta = 0.0F;
    const auto run = [&](int ticks)
    {
        for (int tick = 0; tick < ticks; ++tick)
        {
            chassis += chassis_rate * DT;
            rig.pose.yaw = chassis + rig.angle[FoldPosture::BIG_YAW];
            rig.gyro = {0.0F, 0.0F, chassis_rate + rig.rate[FoldPosture::BIG_YAW]};
            rig.tick();
            worst_theta = std::max(worst_theta, std::fabs(math::wrap_pi(rig.angle[FoldPosture::BIG_YAW])));
        }
    };
    rig.angle = {0.1F, 0.2F, 0.0F, 0.0F};
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, false);
    run(500);
    // 使能时的枪管朝向 0.3 就是要保持的朝向：小 yaw 回中，大 yaw 补到 0.3
    assert(report.heading_hold && report.aiming && report.fold == FoldPosture::Fold::STOWED);
    assert(near(rig.angle[FoldPosture::BIG_YAW], 0.3F, 1e-3F) && near(rig.angle[FoldPosture::SMALL_YAW], 0.0F, 1e-4F));
    assert(near(rig.angle[FoldPosture::PITCH], 0.0F, 1e-4F) && near(report.barrel_yaw_rad, 0.3F, 1e-3F));
    assert(state.update(message) && message.heading_hold && message.follow_permitted && !message.spin_permitted);

    // 底盘被带着转 0.3 rad（1 rad/s）：大 yaw 反向抵消，枪管世界系朝向不变
    chassis_rate = 1.0F;
    for (int tick = 0; tick < 300; ++tick)
    {
        run(1);
        assert(near(report.barrel_yaw_rad, 0.3F, 0.02F));
    }
    chassis_rate = 0.0F;
    run(300);
    assert(near(rig.angle[FoldPosture::BIG_YAW], 0.0F, 1e-3F) && near(report.barrel_yaw_rad, 0.3F, 1e-3F));

    // 一直往左推 yaw 摇杆、底盘不动：大 yaw 停在收纳窗口边上，目标最多领先枪管收纳窗口
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, false, 3.0F, 0.0F);
    float previous = report.yaw_target_rad;
    float fastest = 0.0F;
    for (int tick = 0; tick < 2000; ++tick)
    {
        run(1);
        fastest = std::max(fastest, std::fabs(math::wrap_pi(report.yaw_target_rad - previous)) / DT);
        previous = report.yaw_target_rad;
    }
    assert(fastest <= p.stowed_yaw_rate_rad_per_second + 1e-3F && worst_theta <= window + 1e-3F);
    assert(near(rig.angle[FoldPosture::BIG_YAW], window, 1e-3F));
    assert(near(math::wrap_pi(report.yaw_target_rad - report.barrel_yaw_rad), window, 1e-3F));
    // 自瞄的绝对目标不跟：目标按角加速度停下来，不往绝对目标走
    const float held = report.yaw_target_rad;
    rig.aim(GimbalMode::ABSOLUTE, chassis - 1.0F, 0.0F, false);
    run(1000);
    assert(std::fabs(math::wrap_pi(report.yaw_target_rad - held)) <= 0.5F * 1.5F * 1.5F / 3.0F + 1e-3F);
    assert(worst_theta <= window + 1e-3F);

    // 松杆：底盘跟上来（这里手动转底盘），大 yaw 回到朝向
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, false);
    chassis = math::wrap_pi(report.yaw_target_rad);
    run(500);
    assert(near(math::wrap_pi(rig.angle[FoldPosture::BIG_YAW]), 0.0F, 2e-3F));

    // 请求展开：当拍不再保持；收展全程 yaw 目标就是枪管指向；展开后从当时的朝向开始瞄准
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, true, 2.0F, 0.0F);
    run(1);
    assert(!report.heading_hold && state.update(message) && !message.heading_hold);
    bool target_drift = false;
    for (int tick = 0; tick < 5000 && !report.pitch_free; ++tick)
    {
        run(1);
        assert(!report.heading_hold);
        if (!report.aiming)
        {
            target_drift =
                target_drift || !near(math::wrap_pi(report.yaw_target_rad - report.barrel_yaw_rad), 0.0F, 1e-5F);
        }
    }
    assert(!target_drift && report.fold == FoldPosture::Fold::DEPLOYED && report.aiming);
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, true);
    const float heading = report.barrel_yaw_rad;
    run(300);
    assert(near(math::wrap_pi(report.barrel_yaw_rad - heading), 0.0F, 0.01F));

    // 往左瞄 1.0：大 yaw 停在跟随窗口边 0.6；再请求收起，大 yaw 回到零位以前折叠电机不动
    rig.aim(GimbalMode::ABSOLUTE, heading + 1.0F, 0.0F, true);
    run(1500);
    assert(rig.angle[FoldPosture::BIG_YAW] > 0.5F);
    const float deployed = report.joint_target_rad[FoldPosture::FOLD_MOTOR];
    // 收起期间自瞄的绝对目标还在远处：yaw 目标每拍写回实测，平时的前馈按限速记成 6 rad/s
    rig.aim(GimbalMode::ABSOLUTE, heading - 1.0F, 0.0F, false);
    float big_yaw_when_moved = -1.0F;
    for (int tick = 0; tick < 5000 && report.fold != FoldPosture::Fold::STOWED; ++tick)
    {
        run(1);
        if (big_yaw_when_moved < 0.0F && report.joint_target_rad[FoldPosture::FOLD_MOTOR] != deployed)
        {
            big_yaw_when_moved = std::fabs(rig.angle[FoldPosture::BIG_YAW]);
        }
    }
    const float tolerance = p.posture.settle_tolerance_rad;
    assert(report.fold == FoldPosture::Fold::STOWED && big_yaw_when_moved >= 0.0F);
    assert(big_yaw_when_moved <= tolerance + 0.01F);
    // 收起后从实测朝向开始保持，不接着陈旧的前馈转：yaw 目标停在枪管上，大 yaw 留在零位附近
    const float stowed_heading = report.barrel_yaw_rad;
    run(300);
    assert(report.heading_hold && state.update(message) && message.heading_hold);
    assert(near(math::wrap_pi(report.yaw_target_rad - stowed_heading), 0.0F, 1e-3F));
    assert(std::fabs(rig.angle[FoldPosture::BIG_YAW]) <= tolerance + 0.01F);
    return 0;
}

// 在线调参：无效的一块整块拒绝，有效的生效
int scenario_tuning(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.run(2);
    FoldGimbal::Tunable tunable = parameters().tunable;
    tunable.pitch.rate.kp = -1.0F;
    rig.gimbal.parameters().request(tunable);
    rig.run(1);
    const param::GroupView view = rig.gimbal.parameters().view();
    FoldGimbal::Tunable pending{};
    std::memcpy(&pending, view.pending, sizeof(pending));
    assert(pending.pitch.rate.kp == parameters().tunable.pitch.rate.kp);
    tunable.pitch.rate.kp = 2.5F;
    rig.gimbal.parameters().request(tunable);
    rig.run(1);
    std::memcpy(&pending, view.pending, sizeof(pending));
    assert(pending.pitch.rate.kp == 2.5F);
    return 0;
}

// LQR + ESO：一使能只出重力前馈；b₀ 的惯量按折叠电机角插值；在线切换控制律时清新控制律的状态；参数检查
int scenario_lqr(Publishers &publishers)
{
    FoldGimbal::Parameters p = parameters();
    const gimbal::JointLqrEso::Parameters lqr{900.0F, 60.0F, 10.0F, 120.0F, 1.0F, 1.0F, 5.0F, 0.0F, 0.5F};
    p.tunable.lqr = {lqr, lqr, lqr, lqr};
    p.tunable.law.fill(static_cast<std::uint32_t>(FoldGimbal::Law::LQR_ESO));
    Rig rig{publishers};
    assert(rig.init(p));
    rig.run(5);
    const FoldGimbal::Report &report = rig.gimbal.report();
    assert(report.mode == FoldGimbal::Mode::RUNNING);
    for (std::size_t joint = 0U; joint < JOINTS; ++joint)
    {
        assert(report.law[joint] == static_cast<std::uint32_t>(FoldGimbal::Law::LQR_ESO));
        assert(near(report.inertia[joint], infantry_gimbal::INERTIA[0][joint], 1.0e-7F));
        assert(near(report.torque_newton_meter[joint], report.gravity_newton_meter[joint], 0.02F));
    }

    // 插值：两个表点正中间取平均；表外钳到端点
    const auto &motor = infantry_gimbal::INERTIA_MOTOR_RAD;
    rig.angle[FoldPosture::FOLD_MOTOR] = 0.5F * (motor[1] + motor[2]);
    rig.run(1);
    for (std::size_t joint = 0U; joint < JOINTS; ++joint)
    {
        const float expected = 0.5F * (infantry_gimbal::INERTIA[1][joint] + infantry_gimbal::INERTIA[2][joint]);
        assert(near(report.inertia[joint], expected, 1.0e-6F * expected));
    }
    rig.angle[FoldPosture::FOLD_MOTOR] = motor.back() + 0.1F;
    rig.run(1);
    for (std::size_t joint = 0U; joint < JOINTS; ++joint)
    {
        assert(near(report.inertia[joint], infantry_gimbal::INERTIA.back()[joint], 1.0e-7F));
    }
    rig.angle[FoldPosture::FOLD_MOTOR] = -0.1F;
    rig.run(1);
    assert(near(report.inertia[0], infantry_gimbal::INERTIA[0][0], 1.0e-7F));
    rig.angle[FoldPosture::FOLD_MOTOR] = 0.0F;

    // 关节被卡住（假电机不动）、离目标 0.1：ESO 把出不去的那部分估成扰动（收起时 pitch 目标是承托位 0）
    rig.angle[FoldPosture::PITCH] = report.joint_target_rad[FoldPosture::PITCH] - 0.1F;
    rig.run(200);
    assert(std::fabs(report.disturbance[FoldPosture::PITCH]) > 1.0F);
    assert(std::fabs(report.compensation_newton_meter[FoldPosture::PITCH]) > 0.0F);

    // 切到 PID：报告的扰动为 0；切回 LQR + ESO：那一拍 ESO 用测量重新初始化，扰动从 0 开始
    FoldGimbal::Tunable tunable = p.tunable;
    tunable.law[FoldPosture::PITCH] = static_cast<std::uint32_t>(FoldGimbal::Law::PID);
    rig.gimbal.parameters().request(tunable);
    rig.run(1);
    assert(report.law[FoldPosture::PITCH] == static_cast<std::uint32_t>(FoldGimbal::Law::PID));
    assert(report.disturbance[FoldPosture::PITCH] == 0.0F);
    rig.run(50);
    tunable.law[FoldPosture::PITCH] = static_cast<std::uint32_t>(FoldGimbal::Law::LQR_ESO);
    rig.gimbal.parameters().request(tunable);
    rig.run(1);
    assert(report.law[FoldPosture::PITCH] == static_cast<std::uint32_t>(FoldGimbal::Law::LQR_ESO));
    assert(report.disturbance[FoldPosture::PITCH] == 0.0F);
    rig.run(50);
    assert(std::fabs(report.disturbance[FoldPosture::PITCH]) > 1.0F);

    // 在线参数检查：law 超范围、用 LQR 的关节参数无效时整块拒绝；用 PID 的关节不看 LQR 参数
    const std::uint32_t rejected = rig.gimbal.parameters().rejected_count();
    FoldGimbal::Tunable bad = tunable;
    bad.law[0] = 2U;
    rig.gimbal.parameters().request(bad);
    rig.run(1);
    bad = tunable;
    bad.lqr[1].observer_bandwidth = 2000.0F;
    rig.gimbal.parameters().request(bad);
    rig.run(1);
    assert(rig.gimbal.parameters().rejected_count() == rejected + 2U);
    FoldGimbal::Tunable pid = tunable;
    pid.law[2] = static_cast<std::uint32_t>(FoldGimbal::Law::PID);
    pid.lqr[2].angle_gain = 0.0F;
    rig.gimbal.parameters().request(pid);
    rig.run(1);
    assert(rig.gimbal.parameters().rejected_count() == rejected + 2U);
    assert(report.law[2] == static_cast<std::uint32_t>(FoldGimbal::Law::PID));

    // init：惯量表不递增、惯量非正、law 超范围、用 LQR 的关节参数无效都拒绝；全用 PID 时 LQR 参数可以是 0
    FoldGimbal other{};
    std::array<device::Joint *, JOINTS> pointers{};
    for (std::size_t joint = 0U; joint < JOINTS; ++joint)
    {
        pointers[joint] = &rig.joints[joint];
    }
    FoldGimbal::Parameters q = p;
    q.inertia.motor_rad[3] = q.inertia.motor_rad[2];
    assert(!other.init(FoldGimbal::Config{pointers, q}));
    q = p;
    q.inertia.inertia[4][1] = 0.0F;
    assert(!other.init(FoldGimbal::Config{pointers, q}));
    q = p;
    q.tunable.law[3] = 7U;
    assert(!other.init(FoldGimbal::Config{pointers, q}));
    q = p;
    q.tunable.lqr[0].rate_gain = 0.0F;
    assert(!other.init(FoldGimbal::Config{pointers, q}));
    static_cast<void>(publishers);
    return 0;
}

// 参数无效、关节没接驱动：init 拒绝
int scenario_reject(Publishers &)
{
    FoldGimbal gimbal{};
    std::array<device::Joint, JOINTS> joints{};
    std::array<device::Joint *, JOINTS> pointers{&joints[0], &joints[1], &joints[2], &joints[3]};
    assert(!gimbal.init(FoldGimbal::Config{pointers, parameters()})); // 没接驱动：最大力矩 0
    for (device::Joint &joint : joints)
    {
        device::JointLink::Binding binding{};
        binding.modes = device::JointLink::TORQUE_ONLY;
        binding.motor_maximum_torque_newton_meter = MAXIMUM_TORQUE;
        assert(device::JointLink::bind(joint, binding));
    }
    FoldGimbal::Parameters p = parameters();
    p.torque_limit_newton_meter[3] = MAXIMUM_TORQUE + 1.0F; // 超过关节能力
    assert(!gimbal.init(FoldGimbal::Config{pointers, p}));
    p = parameters();
    p.maximum_yaw_lead_rad = 0.0F;
    assert(!gimbal.init(FoldGimbal::Config{pointers, p}));
    p = parameters();
    p.pitch_deceleration_rad_per_second2 = -1.0F;
    assert(!gimbal.init(FoldGimbal::Config{pointers, p}));
    p = parameters();
    p.posture.deployed_motor_rad = std::numeric_limits<float>::quiet_NaN();
    assert(!gimbal.init(FoldGimbal::Config{pointers, p}));
    std::array<device::Joint *, JOINTS> missing = pointers;
    missing[1] = nullptr;
    assert(!gimbal.init(FoldGimbal::Config{missing, parameters()}));
    return 0;
}

// 单关节激励按折叠姿态挡 pitch：收起、折叠变化中、展开还没锁止都拒绝 pitch 摆动（别的关节照常），展开锁止后照常
int scenario_excitation_posture(Publishers &publishers)
{
    using Excitation = gimbal::JointExcitation;
    using Result = Excitation::Result;
    Rig rig{publishers};
    assert(rig.init());
    rig.follow = true;
    rig.chassis.mode = ChassisMode::DISABLED;
    rig.run(5);
    const FoldGimbal::Report &report = rig.gimbal.report();
    assert(report.mode == FoldGimbal::Mode::RUNNING);
    Excitation &excitation = rig.gimbal.excitation();
    Excitation::Command swing{};
    swing.joint = FoldPosture::PITCH;
    swing.waveform = static_cast<std::uint32_t>(Excitation::Waveform::POSITION_SWING);
    swing.amplitude = -0.3F;
    swing.period_s = 0.5F;
    swing.cycles = 1U;
    swing.abort_rate = 6.0F;
    swing.abort_travel = 0.6F;
    const auto request = [&excitation](const Excitation::Command &command) { excitation.request(command); };
    // 收起：pitch 拒绝，小 yaw 照常
    request(swing);
    rig.run(1);
    assert(excitation.report().result == Result::POSTURE_BLOCKED);
    Excitation::Command small_yaw = swing;
    small_yaw.joint = FoldPosture::SMALL_YAW;
    request(small_yaw);
    rig.run(600);
    assert(excitation.report().result == Result::COMPLETED);
    rig.run(50);
    // 展开途中：拒绝
    rig.aim(GimbalMode::HOLD, 0.0F, 0.0F, true);
    rig.run(400);
    assert(report.fold == FoldPosture::Fold::DEPLOYING);
    request(swing);
    rig.run(1);
    assert(excitation.report().result == Result::POSTURE_BLOCKED);
    // 展开锁止后照常摆完
    for (int tick = 0; tick < 5000 && report.lock != FoldPosture::Lock::LOCKED; ++tick)
    {
        rig.tick();
    }
    assert(report.fold == FoldPosture::Fold::DEPLOYED && report.lock == FoldPosture::Lock::LOCKED);
    request(swing);
    rig.run(600);
    assert(excitation.report().result == Result::COMPLETED);
    rig.run(50);
    // 折叠被推离到位窗口、锁止撤销：拒绝；回到位重新锁止后又能摆
    rig.follow = false;
    const float deployed = rig.angle[FoldPosture::FOLD_MOTOR];
    rig.angle[FoldPosture::FOLD_MOTOR] = deployed - 0.1F;
    for (int tick = 0; tick < 1000 && report.lock != FoldPosture::Lock::CONFIRMING; ++tick)
    {
        rig.tick(); // 先 DEVIATING（还算锁止、在累计），0.15 s 后撤销
    }
    assert(report.fold == FoldPosture::Fold::DEPLOYED && report.lock == FoldPosture::Lock::CONFIRMING);
    request(swing);
    rig.run(1);
    assert(excitation.report().result == Result::POSTURE_BLOCKED);
    rig.angle[FoldPosture::FOLD_MOTOR] = deployed;
    rig.follow = true;
    for (int tick = 0; tick < 1000 && report.lock != FoldPosture::Lock::LOCKED; ++tick)
    {
        rig.tick();
    }
    assert(report.lock == FoldPosture::Lock::LOCKED);
    request(swing);
    rig.run(600);
    assert(excitation.report().result == Result::COMPLETED);
    // 力矩脉冲（松开时做，姿态管理不走）：折叠电机要在展开到位的窗口里连续待够确认时间（0.1 s），途中离开就停
    rig.follow = false;
    Excitation::Command limp{};
    limp.limp = 1U;
    request(limp);
    rig.run(5);
    Excitation::Command pulse{};
    pulse.limp = 1U;
    pulse.joint = FoldPosture::PITCH;
    pulse.waveform = static_cast<std::uint32_t>(Excitation::Waveform::TORQUE_PULSE);
    pulse.amplitude = 0.3F;
    pulse.period_s = 0.05F;
    pulse.abort_rate = 6.0F;
    pulse.abort_travel = 0.5F;
    const auto pulse_result = [&](float fold_motor, std::uint32_t joint, int hold_ticks = 2)
    {
        rig.angle[FoldPosture::FOLD_MOTOR] = fold_motor;
        rig.run(hold_ticks);
        Excitation::Command command = pulse;
        command.joint = joint;
        request(command);
        rig.run(1);
        const Result result = excitation.report().result;
        rig.run(60);
        return result;
    };
    assert(pulse_result(0.0F, FoldPosture::PITCH) == Result::POSTURE_BLOCKED);            // 收起
    assert(pulse_result(deployed - 0.1F, FoldPosture::PITCH) == Result::POSTURE_BLOCKED); // 离展开位 0.1
    assert(pulse_result(0.0F, FoldPosture::SMALL_YAW) == Result::ACTIVE);                 // 别的关节照常
    assert(excitation.report().result == Result::COMPLETED);
    assert(pulse_result(deployed, FoldPosture::PITCH) == Result::POSTURE_BLOCKED); // 刚扶到，还没待够
    assert(pulse_result(deployed, FoldPosture::PITCH, 120) == Result::ACTIVE);     // 手扶到展开位待够
    assert(excitation.report().result == Result::COMPLETED);
    // 脉冲途中折叠离开展开位：当拍停
    rig.angle[FoldPosture::FOLD_MOTOR] = deployed;
    rig.run(120);
    request(pulse);
    rig.run(10);
    assert(excitation.report().result == Result::ACTIVE);
    rig.angle[FoldPosture::FOLD_MOTOR] = deployed - 0.1F;
    rig.run(1);
    assert(excitation.report().result == Result::POSTURE_BLOCKED);
    return 0;
}

// 折叠激励：pitch 随折叠反着转、枪管相对底盘的俯仰不变；终点不许越过范围端点；pitch 摆动途中折叠离开展开位就停
int scenario_excitation_fold(Publishers &publishers)
{
    using Excitation = gimbal::JointExcitation;
    using Result = Excitation::Result;
    Rig rig{publishers};
    assert(rig.init());
    rig.follow = true;
    rig.chassis.mode = ChassisMode::DISABLED;
    rig.run(5);
    const FoldGimbal::Report &report = rig.gimbal.report();
    assert(report.mode == FoldGimbal::Mode::RUNNING && report.fold == FoldPosture::Fold::STOWED);
    Excitation &excitation = rig.gimbal.excitation();
    Excitation::Command fold{};
    fold.joint = FoldPosture::FOLD_MOTOR;
    fold.waveform = static_cast<std::uint32_t>(Excitation::Waveform::POSITION_SWING);
    fold.period_s = 3.0F;
    fold.cycles = 1U;
    fold.abort_rate = 6.0F;
    fold.abort_travel = 3.0F;
    // 终点：越过展开位（在测量容差以内）也拒绝；正好到展开位可以
    fold.amplitude = DEPLOYED_MOTOR + 0.03F;
    excitation.request(fold);
    rig.run(1);
    assert(excitation.report().result == Result::REJECTED);
    fold.amplitude = DEPLOYED_MOTOR;
    excitation.request(fold);
    rig.run(1);
    assert(excitation.report().result == Result::ACTIVE);
    excitation.request(Excitation::Command{});
    rig.run(20);
    assert(excitation.report().result == Result::STOPPED);
    // 慢摆 0.8 rad：每拍 pitch 目标 + 折叠角不变（枪管俯仰保持开始时的角度）
    fold.amplitude = 0.8F;
    fold.period_s = 1.9F;
    excitation.request(fold);
    rig.run(1);
    const float barrel = report.joint_target_rad[FoldPosture::PITCH] + report.fold_rad;
    float largest_fold = 0.0F;
    for (int tick = 0; tick < 2100 && excitation.report().result == Result::ACTIVE; ++tick)
    {
        rig.tick();
        assert(near(report.joint_target_rad[FoldPosture::PITCH] + report.fold_rad, barrel, 1e-3F));
        largest_fold = std::max(largest_fold, std::fabs(report.fold_rad));
    }
    assert(excitation.report().result == Result::COMPLETED && largest_fold > 0.2F);
    rig.run(300);
    // pitch 卡住不动：偏离补偿目标超过 0.05 rad 就停，枪管不会跟着折叠杆一直低头
    const float stuck = rig.angle[FoldPosture::PITCH];
    excitation.request(fold);
    rig.tick();
    float largest_error = 0.0F;
    for (int tick = 0; tick < 2100 && excitation.report().result == Result::ACTIVE; ++tick)
    {
        rig.tick();
        rig.angle[FoldPosture::PITCH] = stuck;
        rig.rate[FoldPosture::PITCH] = 0.0F;
        largest_error = std::max(largest_error, std::fabs(report.joint_target_rad[FoldPosture::PITCH] - stuck));
    }
    assert(excitation.report().result == Result::TRACKING_LOST);
    assert(largest_error < 0.07F); // 停在刚越过 0.05 的地方
    // 保持卡住的现场，不能回到收展控制继续压 pitch，也不能重新取偏斜的起点。
    rig.follow = false;
    const float stopped = rig.angle[FoldPosture::FOLD_MOTOR];
    // 卡死时角度量化或卸载引起的小偏差不能让积分或扰动补偿持续增长。
    auto tunable = parameters().tunable;
    tunable.lqr[FoldPosture::PITCH] = {3600.0F, 120.0F, 10.0F, 240.0F, 1.0F, 1.0F, 7.0F, 0.0F, 0.5F};
    rig.angle[FoldPosture::PITCH] = stuck + 0.002F;
    for (const auto law : {FoldGimbal::Law::PID, FoldGimbal::Law::LQR_ESO})
    {
        tunable.law[FoldPosture::PITCH] = static_cast<std::uint32_t>(law);
        rig.gimbal.parameters().request(tunable);
        rig.run(2500);
        assert(report.law[FoldPosture::PITCH] == static_cast<std::uint32_t>(law));
        assert(near(rig.torque[FoldPosture::PITCH], report.gravity_newton_meter[FoldPosture::PITCH], 0.1F));
        assert(report.compensation_newton_meter[FoldPosture::PITCH] == 0.0F);
    }
    rig.angle[FoldPosture::PITCH] = stuck;
    for (int attempt = 0; attempt < 3; ++attempt)
    {
        rig.run(2500);
        assert(excitation.engaged());
        assert(near(report.joint_target_rad[FoldPosture::PITCH], stuck, 1e-5F));
        assert(near(rig.torque[FoldPosture::PITCH], report.gravity_newton_meter[FoldPosture::PITCH], 1e-4F));
        excitation.request(fold);
        rig.run(10);
        assert(excitation.report().result == Result::TRACKING_LOST);
        assert(near(report.joint_target_rad[FoldPosture::FOLD_MOTOR], stopped, 1e-5F));
    }
    // 停止、换轴与展开请求都不能解除故障。
    excitation.request(Excitation::Command{});
    rig.aim(GimbalMode::HOLD, 0.0F, 0.0F, true);
    rig.run(5);
    Excitation::Command other = fold;
    other.joint = FoldPosture::BIG_YAW;
    excitation.request(other);
    rig.run(5);
    assert(excitation.report().result == Result::TRACKING_LOST && !report.spin_permitted);
    assert(near(report.joint_target_rad[FoldPosture::FOLD_MOTOR], stopped, 1e-5F));
    // 允许松开。带力矩的脉冲、提前恢复、断反馈期间的恢复都不能带来出力。
    Excitation::Command limp{};
    limp.limp = 1U;
    excitation.request(limp);
    rig.run(2);
    Excitation::Command pulse = limp;
    pulse.joint = FoldPosture::FOLD_MOTOR;
    pulse.waveform = static_cast<std::uint32_t>(Excitation::Waveform::TORQUE_PULSE);
    pulse.amplitude = 0.8F;
    pulse.period_s = 0.04F;
    pulse.abort_rate = 6.0F;
    pulse.abort_travel = 0.3F;
    excitation.request(pulse);
    rig.tick();
    assert(rig.torque[FoldPosture::FOLD_MOTOR] == 0.0F);
    excitation.request(Excitation::Command{});
    rig.run(200);
    assert(excitation.report().result == Result::TRACKING_LOST && excitation.report().limp == 1U);
    rig.aim(GimbalMode::HOLD, 0.0F, 0.0F, false);
    rig.angle.fill(0.0F);
    rig.rate.fill(0.0F);
    rig.run(200);
    excitation.request(Excitation::Command{});
    rig.tick();
    assert(excitation.engaged()); // 只搬回折叠轴，pitch 还没有活动过
    rig.angle[FoldPosture::PITCH] = -0.0301F;
    rig.tick();
    rig.angle[FoldPosture::PITCH] = -0.0299F;
    rig.run(200);
    excitation.request(Excitation::Command{});
    rig.tick();
    assert(excitation.engaged()); // 在同一个边界上抖动不能算抬起后回中
    rig.angle[FoldPosture::PITCH] = -0.06F;
    rig.run(20);
    rig.angle[FoldPosture::PITCH] = 0.0F;
    rig.run(80);
    rig.online = false;
    excitation.request(Excitation::Command{});
    rig.run(10);
    rig.online = true;
    rig.run(200);
    assert(excitation.report().result == Result::TRACKING_LOST && excitation.engaged());
    rig.angle.fill(0.0F);
    rig.run(200);
    excitation.request(Excitation::Command{});
    rig.tick();
    assert(excitation.engaged()); // 掉线前的活动证明已失效
    rig.angle[FoldPosture::PITCH] = -0.06F;
    rig.run(20);
    rig.angle[FoldPosture::PITCH] = 0.0F;
    rig.run(80);
    excitation.request(Excitation::Command{});
    rig.tick();
    assert(excitation.engaged()); // 确认窗口还没走完
    rig.run(150);
    for (float torque : rig.torque)
    {
        assert(torque == 0.0F);
    }
    excitation.request(fold);
    rig.tick();
    assert(excitation.report().result == Result::TRACKING_LOST); // 不能用摆动代替恢复
    excitation.request(Excitation::Command{});
    rig.tick();
    assert(excitation.report().result == Result::STOPPED && !excitation.engaged());
    rig.follow = true;
    rig.run(300);
    // 起点停在收起端外（容差以内）：往返两端都不出范围，回程不回到端点外
    rig.follow = false;
    rig.angle[FoldPosture::FOLD_MOTOR] = -0.03F;
    rig.angle[FoldPosture::PITCH] = 0.0F;
    rig.run(5);
    fold.amplitude = 0.4F;
    excitation.request(fold);
    rig.tick();
    float lowest_target = 1.0F;
    for (int tick = 0; tick < 2100 && excitation.report().result == Result::ACTIVE; ++tick)
    {
        rig.tick();
        lowest_target = std::min(lowest_target, report.joint_target_rad[FoldPosture::FOLD_MOTOR]);
    }
    assert(excitation.report().result == Result::COMPLETED);
    assert(lowest_target >= 0.0F);
    rig.follow = true;
    rig.run(300);
    // pitch 摆动途中折叠被推离展开位（反馈卡在 2.4 rad 一类）：当拍停
    rig.aim(GimbalMode::HOLD, 0.0F, 0.0F, true);
    for (int tick = 0; tick < 5000 && report.lock != FoldPosture::Lock::LOCKED; ++tick)
    {
        rig.tick();
    }
    assert(report.fold == FoldPosture::Fold::DEPLOYED && report.lock == FoldPosture::Lock::LOCKED);
    Excitation::Command pitch{};
    pitch.joint = FoldPosture::PITCH;
    pitch.waveform = static_cast<std::uint32_t>(Excitation::Waveform::POSITION_SWING);
    pitch.amplitude = -0.3F;
    pitch.period_s = 1.0F;
    pitch.cycles = 1U;
    pitch.abort_rate = 6.0F;
    pitch.abort_travel = 0.6F;
    excitation.request(pitch);
    rig.run(100);
    assert(excitation.report().result == Result::ACTIVE);
    rig.follow = false;
    rig.angle[FoldPosture::FOLD_MOTOR] = DEPLOYED_MOTOR - 0.26F;
    rig.run(1);
    assert(excitation.report().result == Result::POSTURE_BLOCKED);
    return 0;
}

// 卡滞：展开锁止后 pitch 卡住不动，顶着力矩上限 0.5 s 后目标停在卡住的位置；世界系目标写回，往回推解除
int scenario_stall(Publishers &publishers)
{
    Rig rig{publishers};
    FoldGimbal::Parameters p = parameters();
    p.torque_limit_newton_meter = {4.0F, 4.0F, 4.0F, 4.0F}; // 比 PID 的输出上限 5 小：顶住时到得了限幅
    assert(rig.init(p));
    rig.follow = true;
    rig.run(3);
    rig.aim(GimbalMode::HOLD, 0.0F, 0.0F, true);
    const FoldGimbal::Report &report = rig.gimbal.report();
    for (int tick = 0; tick < 5000 && report.lock != FoldPosture::Lock::LOCKED; ++tick)
    {
        rig.tick();
    }
    assert(report.lock == FoldPosture::Lock::LOCKED && report.pitch_free);
    const float level = report.barrel_pitch_rad;
    const float joint = rig.angle[FoldPosture::PITCH];
    rig.follow = false; // 关节都不动
    rig.aim(GimbalMode::ABSOLUTE, report.barrel_yaw_rad, level + 0.3F, true);
    int ticks = 0;
    for (; ticks < 2000 && !report.stalled[FoldPosture::PITCH]; ++ticks)
    {
        rig.tick();
    }
    assert(report.stalled[FoldPosture::PITCH] && report.stall_count[FoldPosture::PITCH] == 1U && ticks > 500);
    rig.run(2);
    assert(near(report.joint_target_rad[FoldPosture::PITCH], joint, 1e-4F));
    assert(near(report.pitch_target_rad, level, 2e-3F)); // 写回到卡住的指向
    assert(std::fabs(rig.torque[FoldPosture::PITCH] - report.gravity_newton_meter[FoldPosture::PITCH]) < 0.05F);
    assert(!report.fold_stalled && report.lock == FoldPosture::Lock::LOCKED && report.spin_permitted);
    rig.run(1000);
    assert(report.stalled[FoldPosture::PITCH] && report.stall_count[FoldPosture::PITCH] == 1U);
    // 往回推（抬头）：解除
    rig.aim(GimbalMode::ABSOLUTE, report.barrel_yaw_rad, level - 0.2F, true);
    rig.run(5);
    assert(!report.stalled[FoldPosture::PITCH]);
    rig.follow = true;
    rig.run(500);
    assert(near(report.barrel_pitch_rad, level - 0.2F, 0.01F) && report.stall_count[FoldPosture::PITCH] == 1U);
    return 0;
}

} // namespace

int main(int argc, char **argv)
{
    Publishers publishers{topics::imu::attitude.claim_publisher(),
                          topics::command::gimbal.claim_publisher(),
                          topics::command::chassis.claim_publisher()};
    assert(publishers.attitude && publishers.command && publishers.chassis);
    if (argc != 2)
    {
        std::fprintf(
            stderr,
            "用法：%s "
            "enable|gravity|tilt|spin_permitted|rate_limits|tuning|reject|lqr|feedback_loss|uncalibrated|excitation|"
            "excitation_posture|excitation_fold|stall\n",
            argv[0]);
        return 2;
    }
    const char *scenario = argv[1];
    if (std::strcmp(scenario, "enable") == 0)
    {
        return scenario_enable(publishers);
    }
    if (std::strcmp(scenario, "stall") == 0)
    {
        return scenario_stall(publishers);
    }
    if (std::strcmp(scenario, "gravity") == 0)
    {
        return scenario_gravity(publishers);
    }
    if (std::strcmp(scenario, "tilt") == 0)
    {
        return scenario_tilt(publishers);
    }
    if (std::strcmp(scenario, "stowed") == 0)
    {
        return scenario_stowed(publishers);
    }
    if (std::strcmp(scenario, "spin_permitted") == 0)
    {
        return scenario_spin_permitted(publishers);
    }
    if (std::strcmp(scenario, "rate_limits") == 0)
    {
        return scenario_rate_limits(publishers);
    }
    if (std::strcmp(scenario, "tuning") == 0)
    {
        return scenario_tuning(publishers);
    }
    if (std::strcmp(scenario, "reject") == 0)
    {
        return scenario_reject(publishers);
    }
    if (std::strcmp(scenario, "lqr") == 0)
    {
        return scenario_lqr(publishers);
    }
    if (std::strcmp(scenario, "feedback_loss") == 0)
    {
        return gimbal_test::run_feedback_loss<FoldGimbal>(publishers.attitude, parameters());
    }
    if (std::strcmp(scenario, "uncalibrated") == 0)
    {
        return gimbal_test::run_uncalibrated<FoldGimbal>(publishers.attitude, parameters());
    }
    if (std::strcmp(scenario, "excitation") == 0)
    {
        // 激励场景在收起位：取消松开后大小 yaw 回到零位
        return gimbal_test::run_excitation<FoldGimbal>(
            publishers.attitude, publishers.chassis, parameters(), FoldPosture::SMALL_YAW);
    }
    if (std::strcmp(scenario, "excitation_posture") == 0)
    {
        return scenario_excitation_posture(publishers);
    }
    if (std::strcmp(scenario, "excitation_fold") == 0)
    {
        return scenario_excitation_fold(publishers);
    }
    std::fprintf(stderr, "未知场景：%s\n", scenario);
    return 2;
}

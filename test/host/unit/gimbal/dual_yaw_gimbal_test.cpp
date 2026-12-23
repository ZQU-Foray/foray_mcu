// gimbal::DualYawGimbal 在 platform/mock 上：三个关节用 JointLink 直接接到测试里的假电机上（不经 CAN），
// 假的 imu.attitude、command.gimbal、command.chassis 发布者。
// 每轮：假电机写反馈 → 发姿态 → step() → 假电机读指令 → 时间 +1 ms。
// 每个 topic 只能有一个发布者，场景按参数分进程运行。
#include "driver/motor/joint.hpp"
#include "gimbal/dual_yaw_gimbal.hpp"
#include "mock_os.hpp"
#include "topics/command.hpp"
#include "topics/gimbal.hpp"
#include "topics/imu.hpp"
#include "unit/gimbal/excitation_scenario.hpp"
#include "unit/gimbal/feedback_loss_scenario.hpp"
#include "unit/kinematics/sentry_gimbal_model.hpp"
#include "utils/math/basic_math.hpp"
#include "utils/math/quaternion.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <limits>

namespace
{

using gimbal::DualYawGimbal;
using topics::command::ChassisMode;
using topics::command::GimbalMode;

constexpr std::size_t JOINTS{DualYawGimbal::JOINT_COUNT};
constexpr std::size_t BIG{DualYawGimbal::BIG_YAW};
constexpr std::size_t SMALL{DualYawGimbal::SMALL_YAW};
constexpr std::size_t PITCH{DualYawGimbal::PITCH};
constexpr float DT{0.001F};
constexpr float GRAVITY{9.80665F};
constexpr float MAXIMUM_TORQUE{10.0F};
constexpr float YAW_LEAD{0.5F};
constexpr float FOLLOW_WINDOW{0.6F};
constexpr float SMALL_YAW_LIMIT{1.0F};
constexpr float PITCH_MINIMUM{-0.5F};
constexpr float PITCH_MAXIMUM{0.35F};
constexpr hal::os::Microseconds ATTITUDE_TIMEOUT{10000U};

DualYawGimbal::Parameters parameters()
{
    DualYawGimbal::Parameters p{};
    const gimbal::AxisLoop::Parameters loop{gimbal::AxisLoop::Gains{30.0F, 0.0F, 0.0F, 6.0F},
                                            gimbal::AxisLoop::Gains{1.0F, 5.0F, 0.5F, 5.0F}};
    p.tunable = DualYawGimbal::Tunable{loop, loop, loop, {}, {}}; // 默认 PID；LQR + ESO 的场景另给
    p.inertia = sentry_gimbal::INERTIA;
    p.yaw_split = gimbal::YawSplit::Parameters{FOLLOW_WINDOW, 6.0F, 30.0F, 1.5F};
    p.small_yaw_range = {-SMALL_YAW_LIMIT, SMALL_YAW_LIMIT};
    p.pitch_range = {PITCH_MINIMUM, PITCH_MAXIMUM};
    p.chain = sentry_gimbal::chain();
    p.torque_limit_newton_meter = {7.0F, 7.0F, 7.0F};
    p.maximum_target_rate = 6.0F;
    p.maximum_yaw_lead_rad = YAW_LEAD;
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

    [[nodiscard]] bool init(const DualYawGimbal::Parameters &p = parameters())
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
        return gimbal.init(DualYawGimbal::Config{pointers, p});
    }

    /**
     * 跑一轮：假电机写反馈 → 发姿态 → step() → 读指令。follow 时关节理想地走到目标；
     * imu_on_big_yaw 时 IMU 的 yaw = 底盘 yaw + 大 yaw 关节角（板子装在大 yaw 上）。
     */
    void tick()
    {
        const hal::os::Microseconds now = hal::os::now_us();
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            device::Joint &j = joints[joint];
            device::JointLink::set_status(j, online, device::JointLink::enable_requested(j), fault[joint], 0U);
            device::JointLink::publish(j, device::MotorFeedback{angle[joint], rate[joint], 0.0F, 0.0F, now});
        }
        if (imu_on_big_yaw)
        {
            pose.yaw = math::wrap_pi(chassis_yaw + angle[BIG]);
            gyro[2] = chassis_rate + rate[BIG];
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
            if (follow && gimbal.report().mode == DualYawGimbal::Mode::RUNNING)
            {
                const float target = gimbal.report().joint_target_rad[joint];
                rate[joint] = (target - angle[joint]) / DT;
                angle[joint] = target;
            }
        }
        chassis_yaw += chassis_rate * DT;
        mock::advance_us(1000U);
    }

    void run(int ticks)
    {
        for (int tick = 0; tick < ticks; ++tick)
        {
            this->tick();
        }
    }

    void aim(GimbalMode mode, float yaw, float pitch, float yaw_rate = 0.0F, float pitch_rate = 0.0F)
    {
        command.mode = mode;
        command.yaw_rad = yaw;
        command.pitch_rad = pitch;
        command.yaw_rate = yaw_rate;
        command.pitch_rate = pitch_rate;
    }

    DualYawGimbal gimbal{};
    std::array<device::Joint, JOINTS> joints{};
    std::array<float, JOINTS> angle{};
    std::array<float, JOINTS> rate{};
    std::array<float, JOINTS> torque{};
    std::array<bool, JOINTS> fault{};
    std::array<float, 3> gyro{};
    Pose pose{};
    float chassis_yaw{0.0F};
    float chassis_rate{0.0F};
    topics::command::Gimbal command{GimbalMode::HOLD, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, false, 0U};
    topics::command::Chassis chassis{ChassisMode::FOLLOW, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0U};
    bool online{true};
    bool follow{false};
    bool imu_on_big_yaw{false};
    bool publish_attitude{true};

  private:
    Publishers &publishers_;
};

/** 测试里直接用链算的保持力矩（底盘系重力）。 */
std::array<float, JOINTS> holding(const std::array<float, JOINTS> &angle, const math::Vector3 &gravity)
{
    DualYawGimbal::Chain chain{};
    assert(chain.init(sentry_gimbal::chain()));
    assert(chain.update(angle));
    std::array<float, JOINTS> torque{};
    assert(chain.holding_torque(gravity, torque));
    return torque;
}

// 使能：三个关节一起；进入 RUNNING 时目标取当前枪管指向、关节目标就是当前角；正在出力就许可小陀螺
int scenario_enable(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.pose.yaw = 1.0F;
    rig.angle = {0.3F, 0.2F, 0.1F};
    rig.run(3);
    const DualYawGimbal::Report &report = rig.gimbal.report();
    assert(report.mode == DualYawGimbal::Mode::RUNNING);
    for (const device::Joint &joint : rig.joints)
    {
        assert(joint.state().enabled);
    }
    // 枪管 yaw = 大 yaw 系 yaw + 小 yaw；俯仰 = 倾角 0 + pitch
    assert(near(report.barrel_yaw_rad, 1.2F, 1e-5F) && near(report.yaw_target_rad, 1.2F, 1e-5F));
    assert(near(report.barrel_pitch_rad, 0.1F, 1e-4F) && near(report.pitch_target_rad, 0.1F, 1e-4F));
    // 底盘 yaw = 大 yaw 系 yaw − 大 yaw 关节角
    assert(near(report.chassis_yaw_rad, 0.7F, 1e-5F));
    assert(report.spin_permitted);
    for (std::size_t joint = 0U; joint < JOINTS; ++joint)
    {
        assert(near(report.joint_target_rad[joint], rig.angle[joint], 1e-4F));
    }
    // 姿态过期：三个一起撤销，不再许可小陀螺
    rig.publish_attitude = false;
    rig.run(static_cast<int>(ATTITUDE_TIMEOUT / 1000U) + 2);
    assert(report.mode == DualYawGimbal::Mode::DISABLED &&
           report.last_disable_reason == DualYawGimbal::DisableReason::IMU_STALE);
    assert(!report.spin_permitted);
    for (const device::Joint &joint : rig.joints)
    {
        assert(!joint.state().enabled);
    }
    // 一个关节故障：全撤，报故障
    rig.publish_attitude = true;
    rig.run(3);
    assert(report.mode == DualYawGimbal::Mode::RUNNING);
    rig.fault[PITCH] = true;
    rig.run(1);
    assert(report.mode == DualYawGimbal::Mode::DISABLED &&
           report.last_disable_reason == DualYawGimbal::DisableReason::JOINT_FAULT);
    return 0;
}

// 重力前馈的方向：底盘水平时等于链在竖直重力下的保持力矩；底盘倾斜时按倾斜后的重力算
int scenario_gravity(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.angle = {0.8F, 0.1F, 0.2F};
    rig.pose.yaw = 0.8F;
    rig.run(3);
    const DualYawGimbal::Report &report = rig.gimbal.report();
    assert(report.mode == DualYawGimbal::Mode::RUNNING);
    const std::array<float, JOINTS> level = holding({0.8F, 0.1F, 0.2F}, {0.0F, 0.0F, -GRAVITY});
    for (std::size_t joint = 0U; joint < JOINTS; ++joint)
    {
        assert(near(report.gravity_newton_meter[joint], level[joint], 1e-4F));
    }
    assert(std::fabs(level[PITCH]) > 0.3F); // 发射机构质心在 pitch 轴前，重力矩不小

    // 底盘车头朝下倾 0.2 rad（底盘系 → 世界系 = Ry(0.2)），大 yaw 关节 0.8：IMU 看到的是 Ry(0.2)·Rz(0.8)
    const math::Quaternion chassis_tilt = math::from_euler_zyx_radians(math::Vector3{0.0F, 0.2F, 0.0F});
    const math::Quaternion joint = math::from_euler_zyx_radians(math::Vector3{0.8F, 0.0F, 0.0F});
    const math::Vector3 euler = math::to_euler_zyx_radians(math::multiply(chassis_tilt, joint));
    rig.pose = Pose{euler.x, euler.y, euler.z};
    rig.run(2);
    const math::Vector3 gravity_chassis = math::rotate_inverse(chassis_tilt, math::Vector3{0.0F, 0.0F, -GRAVITY});
    const std::array<float, JOINTS> tilted = holding({0.8F, 0.1F, 0.2F}, gravity_chassis);
    for (std::size_t j = 0U; j < JOINTS; ++j)
    {
        assert(near(report.gravity_newton_meter[j], tilted[j], 2e-3F));
    }
    assert(!near(tilted[BIG], level[BIG], 0.01F)); // 倾斜后大 yaw 也要扛重力
    return 0;
}

// 世界系俯仰：底盘倾斜时，pitch 关节目标 = 世界系目标 − 倾角
int scenario_tilt(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.pose.pitch = 0.1F; // 大 yaw 系车头朝下 0.1 rad，小 yaw 0：沿枪管的倾角就是 0.1
    rig.run(3);
    const DualYawGimbal::Report &report = rig.gimbal.report();
    assert(near(report.tilt_rad, 0.1F, 1e-5F) && near(report.barrel_pitch_rad, 0.1F, 1e-5F));
    rig.aim(GimbalMode::ABSOLUTE, 0.0F, 0.0F);
    rig.run(200);
    assert(near(report.pitch_target_rad, 0.0F, 1e-5F));
    assert(near(report.joint_target_rad[PITCH], -0.1F, 1e-4F));
    // 小 yaw 转 90°：枪管水平方向是大 yaw 系的 y，车头朝下的倾斜不再影响俯仰
    rig.angle[SMALL] = 0.5F * math::PI;
    rig.run(1);
    assert(near(report.tilt_rad, 0.0F, 1e-4F));
    return 0;
}

// 大小 yaw 分配：FOLLOW 时大 yaw 停在跟随窗口边上、小 yaw 补剩下的；SPIN 时窗口放开，大 yaw 转过去、小 yaw 回中
int scenario_follow(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.follow = true;
    rig.imu_on_big_yaw = true;
    rig.run(3);
    const DualYawGimbal::Report &report = rig.gimbal.report();
    assert(report.mode == DualYawGimbal::Mode::RUNNING);
    rig.aim(GimbalMode::ABSOLUTE, 1.0F, 0.0F);
    rig.run(1000);
    assert(near(report.barrel_yaw_rad, 1.0F, 1e-3F));
    assert(near(rig.angle[BIG], FOLLOW_WINDOW, 1e-3F) && near(report.follow_bound_rad, FOLLOW_WINDOW, 1e-6F));
    assert(near(rig.angle[SMALL], 1.0F - FOLLOW_WINDOW, 1e-3F));
    // 底盘转过来（跟随）：大 yaw 回到窗口里，枪管仍然指着 1.0
    rig.chassis_rate = 1.0F;
    rig.run(400);
    rig.chassis_rate = 0.0F;
    rig.run(1000);
    assert(near(report.barrel_yaw_rad, 1.0F, 1e-3F));
    assert(near(rig.angle[BIG] + rig.angle[SMALL], 1.0F - rig.chassis_yaw, 1e-3F));
    assert(near(rig.angle[SMALL], 0.0F, 1e-3F)); // 窗口内大 yaw 跟到期望朝向，小 yaw 回中
    // 小陀螺：窗口放开到 π
    rig.chassis.mode = ChassisMode::SPIN;
    rig.aim(GimbalMode::ABSOLUTE, -2.0F, 0.0F);
    rig.run(2000);
    assert(near(report.follow_bound_rad, math::PI, 1e-6F));
    assert(near(report.barrel_yaw_rad, -2.0F, 1e-3F) && near(rig.angle[SMALL], 0.0F, 1e-3F));
    // 小 yaw 到行程：给一个大 yaw 在窗口里够不着、小 yaw 也补不满的方向，小 yaw 停在行程上
    rig.chassis.mode = ChassisMode::FOLLOW;
    rig.follow = false;
    rig.angle = {0.0F, 0.0F, 0.0F};
    rig.rate = {0.0F, 0.0F, 0.0F};
    rig.chassis_yaw = 0.0F;
    rig.run(2);
    rig.aim(GimbalMode::ABSOLUTE, 2.5F, 0.0F);
    rig.run(1000);
    assert(near(report.joint_target_rad[SMALL], SMALL_YAW_LIMIT, 1e-5F));
    return 0;
}

// 小陀螺许可：正在出力就许可；安全门锁住（关节不可用）时撤回
int scenario_spin_permitted(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    topic::Subscriber<topics::gimbal::State> state{topics::gimbal::state};
    const DualYawGimbal::Report &report = rig.gimbal.report();
    assert(!report.spin_permitted);
    rig.run(3);
    assert(report.spin_permitted);
    topics::gimbal::State message{};
    assert(state.update(message) && message.spin_permitted);
    for (device::Joint &joint : rig.joints)
    {
        joint.set_inhibited(true);
    }
    rig.run(1);
    assert(report.mode == DualYawGimbal::Mode::DISABLED && !report.spin_permitted);
    assert(state.update(message) && !message.spin_permitted);
    return 0;
}

// RATE：yaw 目标最多领先枪管 maximum_yaw_lead_rad；pitch 被范围钳住时写回，反推当场就动
int scenario_rate_limits(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.run(3);
    const DualYawGimbal::Report &report = rig.gimbal.report();
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, 3.0F, 0.0F);
    rig.run(2000);
    assert(near(math::wrap_pi(report.yaw_target_rad - report.barrel_yaw_rad), YAW_LEAD, 1e-4F));
    rig.follow = true;
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, 0.0F, 2.0F);
    rig.run(2000);
    assert(near(report.joint_target_rad[PITCH], PITCH_MAXIMUM, 1e-4F));
    assert(near(report.pitch_target_rad, PITCH_MAXIMUM, 1e-3F));
    rig.aim(GimbalMode::RATE, 0.0F, 0.0F, 0.0F, -2.0F);
    rig.run(10);
    assert(report.pitch_target_rad < PITCH_MAXIMUM - 0.015F);
    // 往上推到头
    rig.run(2000);
    assert(near(report.joint_target_rad[PITCH], PITCH_MINIMUM, 1e-4F));
    // 自瞄给范围外的绝对目标：目标往下限走时按剩余距离减速，每拍步长不超过刹车速度，到端点时步长降到一拍的
    // 减速量以内，不越过端点（不这样目标会带着 6 rad/s 一头停在端点上，回路冲过去）
    rig.aim(GimbalMode::ABSOLUTE, report.yaw_target_rad, 1.0F);
    float previous = report.joint_target_rad[PITCH];
    float last_step = 0.0F;
    bool braked = false;
    for (int tick = 0; tick < 3000 && report.joint_target_rad[PITCH] < PITCH_MAXIMUM - 1e-6F; ++tick)
    {
        rig.tick();
        const float target = report.joint_target_rad[PITCH];
        const float step = target - previous;
        assert(target <= PITCH_MAXIMUM + 1e-6F && step >= -1e-6F);
        assert(step <= gimbal::stopping_speed(PITCH_MAXIMUM - previous, 10.0F, DT) * DT + 1e-6F);
        braked = braked || step < 6.0F * DT * 0.99F;
        last_step = step;
        previous = target;
    }
    assert(braked && near(report.joint_target_rad[PITCH], PITCH_MAXIMUM, 1e-5F));
    assert(last_step <= 2.0F * 10.0F * DT * DT);
    return 0;
}

// 往端点走时按剩余距离限速；离开端点的方向不受另一头以外的限制；没有位移也没有前馈时原样返回
int scenario_approach_range(Publishers & /*publishers*/)
{
    const float allowed = gimbal::stopping_speed(0.5F, 10.0F, DT);
    gimbal::RangeApproach a = gimbal::approach_range(0.0F, 0.5F, 3.0F, -1.0F, 0.5F, 10.0F, DT);
    assert(a.braked && near(a.angle_rad, allowed * DT, 1e-7F) && a.rate == 3.0F); // 前馈还在刹车速度以内
    a = gimbal::approach_range(0.0F, 0.002F, 5.0F, -1.0F, 0.5F, 10.0F, DT);
    assert(a.braked && near(a.angle_rad, 0.002F, 1e-7F) && near(a.rate, allowed, 1e-5F)); // 只限前馈
    a = gimbal::approach_range(0.5F, 0.5F, 0.0F, -1.0F, 0.5F, 10.0F, DT);
    assert(!a.braked && a.angle_rad == 0.5F && a.rate == 0.0F);
    a = gimbal::approach_range(0.5F, 0.5F, 1.0F, -1.0F, 0.5F, 10.0F, DT); // 停在端点还往外给前馈：清掉
    assert(a.braked && a.angle_rad == 0.5F && a.rate == 0.0F);
    a = gimbal::approach_range(0.5F, 0.496F, -4.0F, -1.0F, 0.5F, 10.0F, DT); // 离开上限，下限还远：不限
    assert(!a.braked && a.angle_rad == 0.496F && a.rate == -4.0F);
    a = gimbal::approach_range(0.5F, 0.494F, -6.0F, -1.0F, 0.5F, 10.0F, DT); // 但离下限 1.5 的刹车速度约 5.5
    assert(a.braked && near(a.rate, -gimbal::stopping_speed(1.5F, 10.0F, DT), 1e-5F));
    return 0;
}

// 在线调参：无效的一块整块拒绝，有效的生效
int scenario_tuning(Publishers &publishers)
{
    Rig rig{publishers};
    assert(rig.init());
    rig.run(2);
    DualYawGimbal::Tunable tunable = parameters().tunable;
    tunable.pitch.rate.kp = -1.0F;
    rig.gimbal.parameters().request(tunable);
    rig.run(1);
    const param::GroupView view = rig.gimbal.parameters().view();
    DualYawGimbal::Tunable pending{};
    std::memcpy(&pending, view.pending, sizeof(pending));
    assert(pending.pitch.rate.kp == parameters().tunable.pitch.rate.kp);
    tunable.pitch.rate.kp = 2.5F;
    rig.gimbal.parameters().request(tunable);
    rig.run(1);
    std::memcpy(&pending, view.pending, sizeof(pending));
    assert(pending.pitch.rate.kp == 2.5F);
    return 0;
}

// LQR + ESO：一使能只出重力前馈；关节卡住时 ESO 估出扰动；在线切换控制律时清新控制律的状态；参数检查
int scenario_lqr(Publishers &publishers)
{
    DualYawGimbal::Parameters p = parameters();
    const gimbal::JointLqrEso::Parameters lqr{900.0F, 60.0F, 10.0F, 120.0F, 1.0F, 1.0F, 5.0F, 0.0F, 0.5F};
    p.tunable.lqr = {lqr, lqr, lqr};
    p.tunable.law.fill(static_cast<std::uint32_t>(DualYawGimbal::Law::LQR_ESO));
    Rig rig{publishers};
    assert(rig.init(p));
    rig.run(5);
    const DualYawGimbal::Report &report = rig.gimbal.report();
    assert(report.mode == DualYawGimbal::Mode::RUNNING);
    for (std::size_t joint = 0U; joint < JOINTS; ++joint)
    {
        assert(report.law[joint] == static_cast<std::uint32_t>(DualYawGimbal::Law::LQR_ESO));
        assert(near(report.torque_newton_meter[joint], report.gravity_newton_meter[joint], 0.02F));
    }

    rig.aim(GimbalMode::ABSOLUTE, report.yaw_target_rad, report.pitch_target_rad + 0.1F);
    rig.run(200);
    assert(std::fabs(report.disturbance[PITCH]) > 1.0F);
    assert(std::fabs(report.compensation_newton_meter[PITCH]) > 0.0F);

    DualYawGimbal::Tunable tunable = p.tunable;
    tunable.law[PITCH] = static_cast<std::uint32_t>(DualYawGimbal::Law::PID);
    rig.gimbal.parameters().request(tunable);
    rig.run(1);
    assert(report.law[PITCH] == static_cast<std::uint32_t>(DualYawGimbal::Law::PID));
    assert(report.disturbance[PITCH] == 0.0F);
    rig.run(50);
    tunable.law[PITCH] = static_cast<std::uint32_t>(DualYawGimbal::Law::LQR_ESO);
    rig.gimbal.parameters().request(tunable);
    rig.run(1);
    assert(report.law[PITCH] == static_cast<std::uint32_t>(DualYawGimbal::Law::LQR_ESO));
    assert(report.disturbance[PITCH] == 0.0F);
    rig.run(50);
    assert(std::fabs(report.disturbance[PITCH]) > 1.0F);

    const std::uint32_t rejected = rig.gimbal.parameters().rejected_count();
    DualYawGimbal::Tunable bad = tunable;
    bad.law[0] = 2U;
    rig.gimbal.parameters().request(bad);
    rig.run(1);
    bad = tunable;
    bad.lqr[1].observer_bandwidth = 2000.0F;
    rig.gimbal.parameters().request(bad);
    rig.run(1);
    assert(rig.gimbal.parameters().rejected_count() == rejected + 2U);
    DualYawGimbal::Tunable pid = tunable;
    pid.law[2] = static_cast<std::uint32_t>(DualYawGimbal::Law::PID);
    pid.lqr[2].angle_gain = 0.0F;
    rig.gimbal.parameters().request(pid);
    rig.run(1);
    assert(rig.gimbal.parameters().rejected_count() == rejected + 2U);
    assert(report.law[2] == static_cast<std::uint32_t>(DualYawGimbal::Law::PID));

    DualYawGimbal other{};
    std::array<device::Joint *, JOINTS> pointers{&rig.joints[0], &rig.joints[1], &rig.joints[2]};
    DualYawGimbal::Parameters q = p;
    q.inertia[1] = 0.0F;
    assert(!other.init(DualYawGimbal::Config{pointers, q}));
    q = p;
    q.tunable.law[2] = 7U;
    assert(!other.init(DualYawGimbal::Config{pointers, q}));
    q = p;
    q.tunable.lqr[0].rate_gain = 0.0F;
    assert(!other.init(DualYawGimbal::Config{pointers, q}));
    return 0;
}

// 参数无效、关节没接驱动：init 拒绝
int scenario_reject(Publishers &)
{
    DualYawGimbal gimbal{};
    std::array<device::Joint, JOINTS> joints{};
    std::array<device::Joint *, JOINTS> pointers{&joints[0], &joints[1], &joints[2]};
    assert(!gimbal.init(DualYawGimbal::Config{pointers, parameters()})); // 没接驱动：最大力矩 0
    for (device::Joint &joint : joints)
    {
        device::JointLink::Binding binding{};
        binding.modes = device::JointLink::TORQUE_ONLY;
        binding.motor_maximum_torque_newton_meter = MAXIMUM_TORQUE;
        assert(device::JointLink::bind(joint, binding));
    }
    DualYawGimbal::Parameters p = parameters();
    p.torque_limit_newton_meter[2] = MAXIMUM_TORQUE + 1.0F; // 超过关节能力
    assert(!gimbal.init(DualYawGimbal::Config{pointers, p}));
    p = parameters();
    p.maximum_yaw_lead_rad = 0.0F;
    assert(!gimbal.init(DualYawGimbal::Config{pointers, p}));
    p = parameters();
    p.pitch_deceleration_rad_per_second2 = 0.0F;
    assert(!gimbal.init(DualYawGimbal::Config{pointers, p}));
    p = parameters();
    p.small_yaw_range = {0.1F, 0.5F}; // 不含 0：小 yaw 回不了中
    assert(!gimbal.init(DualYawGimbal::Config{pointers, p}));
    p = parameters();
    p.pitch_range = {0.2F, 0.1F};
    assert(!gimbal.init(DualYawGimbal::Config{pointers, p}));
    p = parameters();
    p.yaw_split.follow_window_rad = std::numeric_limits<float>::quiet_NaN();
    assert(!gimbal.init(DualYawGimbal::Config{pointers, p}));
    std::array<device::Joint *, JOINTS> missing = pointers;
    missing[1] = nullptr;
    assert(!gimbal.init(DualYawGimbal::Config{missing, parameters()}));
    assert(gimbal.init(DualYawGimbal::Config{pointers, parameters()}));
    return 0;
}

} // namespace

// 卡滞：pitch 卡住不动、顶着力矩上限 0.5 s 后目标停在卡住的位置，不再顶；还往那边推就一直停着，往回推解除
int scenario_stall(Publishers &publishers)
{
    Rig rig{publishers};
    DualYawGimbal::Parameters p = parameters();
    p.torque_limit_newton_meter = {4.0F, 4.0F, 4.0F}; // 比 PID 的输出上限 5 小：顶住时到得了限幅
    assert(rig.init(p));
    rig.run(3);
    const DualYawGimbal::Report &report = rig.gimbal.report();
    assert(report.mode == DualYawGimbal::Mode::RUNNING);
    rig.aim(GimbalMode::ABSOLUTE, 0.0F, PITCH_MAXIMUM); // 关节不动（follow 为假）
    rig.run(300);
    assert(!report.stalled[PITCH] && std::fabs(rig.torque[PITCH]) > 3.9F);
    int ticks = 0;
    for (; ticks < 1000 && !report.stalled[PITCH]; ++ticks)
    {
        rig.tick();
    }
    assert(report.stalled[PITCH] && report.stall_count[PITCH] == 1U && ticks > 150);
    rig.run(2);
    assert(near(report.joint_target_rad[PITCH], 0.0F, 1e-4F) && near(report.pitch_target_rad, 0.0F, 1e-3F));
    assert(std::fabs(rig.torque[PITCH] - report.gravity_newton_meter[PITCH]) < 0.05F); // 只剩重力前馈
    assert(!report.stalled[BIG] && !report.stalled[DualYawGimbal::SMALL_YAW]);
    // 还往卡住的方向推：一直停着，不重新顶
    rig.run(1000);
    assert(report.stalled[PITCH] && report.stall_count[PITCH] == 1U);
    assert(std::fabs(rig.torque[PITCH] - report.gravity_newton_meter[PITCH]) < 0.05F);
    // 往回推：解除；关节能动了就照常跟上
    rig.aim(GimbalMode::ABSOLUTE, 0.0F, -0.2F);
    rig.run(10);
    assert(!report.stalled[PITCH]);
    rig.follow = true;
    rig.run(500);
    assert(near(report.barrel_pitch_rad, -0.2F, 0.01F) && !report.stalled[PITCH] && report.stall_count[PITCH] == 1U);
    // 正常大动作（关节跟得上）不判卡滞
    rig.aim(GimbalMode::ABSOLUTE, 2.0F, PITCH_MAXIMUM);
    rig.run(2000);
    for (std::size_t joint = 0U; joint < JOINTS; ++joint)
    {
        assert(report.stall_count[joint] == (joint == PITCH ? 1U : 0U));
    }
    // 重新使能也解除
    rig.follow = false;
    rig.aim(GimbalMode::ABSOLUTE, 2.0F, -0.45F);
    rig.run(1200);
    assert(report.stalled[PITCH] && report.stall_count[PITCH] == 2U);
    for (device::Joint &joint : rig.joints)
    {
        joint.set_inhibited(true);
    }
    rig.run(2);
    for (device::Joint &joint : rig.joints)
    {
        joint.set_inhibited(false);
    }
    rig.run(5);
    assert(report.mode == DualYawGimbal::Mode::RUNNING && !report.stalled[PITCH]);
    // 参数无效（比例超过 1）被拒绝
    p.stall.torque_ratio = 1.5F;
    DualYawGimbal other{};
    DualYawGimbal::Config config{};
    for (std::size_t joint = 0U; joint < JOINTS; ++joint)
    {
        config.joints[joint] = &rig.joints[joint];
    }
    config.parameters = p;
    assert(!other.init(config));
    return 0;
}

int main(int argc, char **argv)
{
    Publishers publishers{topics::imu::attitude.claim_publisher(),
                          topics::command::gimbal.claim_publisher(),
                          topics::command::chassis.claim_publisher()};
    assert(publishers.attitude && publishers.command && publishers.chassis);
    if (argc != 2)
    {
        std::fprintf(stderr,
                     "用法：%s "
                     "enable|gravity|tilt|follow|spin_permitted|rate_limits|tuning|reject|lqr|feedback_loss|"
                     "uncalibrated|excitation|stall\n",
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
    if (std::strcmp(scenario, "follow") == 0)
    {
        return scenario_follow(publishers);
    }
    if (std::strcmp(scenario, "spin_permitted") == 0)
    {
        return scenario_spin_permitted(publishers);
    }
    if (std::strcmp(scenario, "rate_limits") == 0)
    {
        return scenario_rate_limits(publishers);
    }
    if (std::strcmp(scenario, "approach_range") == 0)
    {
        return scenario_approach_range(publishers);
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
        return gimbal_test::run_feedback_loss<DualYawGimbal>(publishers.attitude, parameters());
    }
    if (std::strcmp(scenario, "uncalibrated") == 0)
    {
        return gimbal_test::run_uncalibrated<DualYawGimbal>(publishers.attitude, parameters());
    }
    if (std::strcmp(scenario, "excitation") == 0)
    {
        return gimbal_test::run_excitation<DualYawGimbal>(publishers.attitude, publishers.chassis, parameters(), PITCH);
    }
    std::fprintf(stderr, "未知场景：%s\n", scenario);
    return 2;
}

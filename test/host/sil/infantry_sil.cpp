// 步兵整车的软件在环：MuJoCo（tool/robot_model/demo_infantry.py）每 1 ms 经标准输入给一行测量与操作请求，
// 本程序跑上车要用的 C++ 逻辑，经标准输出回一行状态与十二个关节的力矩。
//
// 跑的代码：
// - 云台：固件里的能力 gimbal::FoldGimbal（折叠两态、小陀螺联锁、跟随窗口、世界系瞄准、关节空间闭环与重力前馈）。
//   四个关节经 device::JointLink 接到仿真的电机上；imu.attitude 由 MuJoCo 大 yaw 刚体的姿态与角速度给出
//  （板载 IMU 与大 yaw 固连），command.gimbal、command.chassis 由本程序按仲裁的规则发布；
// - 仲裁：只模拟小陀螺联锁（请求 SPIN 而 gimbal.state.spin_permitted 为假时按 FOLLOW）与收纳航向保持
//  （gimbal.state.heading_hold 为真时云台指令改发 RATE，yaw 角速度取输入行里的瞄准角速度，不接 ABSOLUTE）；
// - 底盘：两路模拟 CAN → DjiMotor → SwerveChassis → 控制帧 → 关节力矩，指令 500 Hz，控制 1 kHz。
//
// 协议（空格分隔的文本，一问一答）：
//   init P|A0|A1|B0|B1|PL|L truth|sensors [remote|gimbal|chassis] → ok 输入字段数
//   step <STEP_FIELDS 个数> → 云台报告、底盘指令与状态、四轮与四舵力矩（N·m）
//   reset                               → ok            仿真复位：相当于实车重新使能（关节撤销一拍再放开），斜坡清零。
//                                                        遥控模式与分板没有，要重启本程序
//   uart 十六进制  → ok                遥控模式：接收机串口收到的原始字节，下一次 step 之前生效
//   remote         → 遥控、仲裁、安全门的状态，字段同 test_sentry_sil 的 write_remote()
//   setup 参数     → ok                init 之前用：换掉固件里的方向、零位、电调 ID、枪管质心，见 Sil::setup()
//   joints         → 分板时本板各关节的在线、角度、力矩（底盘板先四轮、后四舵）
//   manual 八个力矩 → ok               底盘板（setup manual 之后）：四轮、四舵直接给力矩
//   speed 关节 转速 → ok              底盘板（setup manual 之后）：这个关节转速闭环（rad/s），其余 0 力矩
//   chassis_capture → ok、chassis_samples → 录制   底盘的 1 kHz 录制
//   board          → 分板时本板的安全门与链路计数，字段同 test_sentry_sil
//   excite、excitation、capture、samples    → 单关节激励与录制，见 excitation_commands.hpp
//   quit                                → 退出
// 字段顺序见下面的 StepInput、写出处。剧本模式的云台参数是仿真的初值：机构范围待设计者核对，增益在仿真里整定；
// 测试不能依赖 config，参数与 config/profiles/infantry_gimbal_dm_mc02/params.hpp 手工保持一致（力矩上限除外：
// 仿真按 4310 的 7 N·m，台架先用 3 N·m）。
// 遥控模式与分板同哨兵（test_sentry_sil）：step 里的指令字段（前 9 个）不用，指令由固件的 Remote → Arbiter 算出来；
// 云台、底盘各有一个 SafetyGate；云台参数、通道标定与拨杆绑定是步兵云台 profile 的快照（PID、3 N·m）。
// 分板时云台板跑 Remote、Arbiter、FoldGimbal、SafetyGate、GimbalNode，四个云台关节走模拟 CAN 与 DjiMotor；
// 底盘板跑 ChassisNode、SafetyGate、SwerveChassis、Status，两边只交换 RS485 上的字节（" link 十六进制"）。
// 这两种模式只接受 P、PL、L 三组控制律（力控分配组只在剧本模式里）。
#include "actuator/safety_gate.hpp"
#include "board_link/chassis_node.hpp"
#include "board_link/gimbal_node.hpp"
#include "chassis/chassis.hpp"
#include "chassis/status.hpp"
#include "command/arbiter.hpp"
#include "driver/motor/joint.hpp"
#include "gimbal/fold_gimbal.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"
#include "remote/remote.hpp"
#include "sil/chassis_bus.hpp"
#include "sil/excitation_commands.hpp"
#include "sil/force_control.hpp"
#include "sil/infantry_chassis_params.hpp"
#include "sil/infantry_gimbal_params.hpp"
#include "sil/infantry_operator_params.hpp"
#include "topics/command.hpp"
#include "topics/gimbal.hpp"
#include "topics/imu.hpp"
#include "unit/kinematics/infantry_gimbal_model.hpp"
#include "utils/math/basic_math.hpp"

#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>

namespace
{

using gimbal::FoldGimbal;
using gimbal::FoldPosture;
using infantry_chassis::ChassisBus;
using GimbalBus = infantry_chassis::EscBus<FoldGimbal::JOINT_COUNT>;
using topics::command::ChassisMode;

constexpr hal::os::Microseconds DT_US{1000U};
constexpr std::size_t JOINTS{FoldPosture::JOINT_COUNT};
constexpr int REMOTE_PERIOD_TICKS{5};                      // 组合根里 remote 任务的周期
constexpr actuator::SafetyGate::Parameters SAFETY{50000U}; // 两块板的 profile 都是 50 ms
// 板间链路，与两块板的 profile 手工保持一致（同哨兵）
constexpr board_link::GimbalNode::Parameters GIMBAL_LINK{{2000U, 4000U, 20000U}, 20000U};
constexpr board_link::ChassisNode::Parameters CHASSIS_LINK{{50000U}, 20000U};

constexpr float J4310_PEAK_NEWTON_METER{7.0F};
constexpr float PITCH_RATIO{48.0F / 22.0F};

// ---- 云台姿态管理：初值取自整车模型（tool/robot_model/infantry/report.md §3、§4） ----
FoldPosture::Parameters posture_parameters()
{
    FoldPosture::Parameters p{};
    p.four_bar = infantry_gimbal::fold();
    p.stowed_motor_rad = 0.0F; // CAD 位姿就是收起
    p.deployed_motor_rad =
        2.6616F; // 152.5°：离输出死点 154.36° 留 1.86°（超调约 0.3°、零点标定误差约 0.5°），传动比约 0.045
    p.deployed_limit_motor_rad = 2.6854F; // 153.86°：死点 154.36° 往回留零点标定误差约 0.5°，越过就撤销锁止
    p.fold_rate_rad_per_second = 3.0F; // 折叠电机侧
    p.fold_acceleration_rad_per_second2 = 12.0F;
    p.settle_tolerance_rad = 0.03F;
    p.settle_time_s = 0.15F;
    p.follow_window_rad = 0.6F;                                                              // 约 34°，待定
    p.stowed_yaw_window_rad = infantry_gimbal_profile::GIMBAL.posture.stowed_yaw_window_rad; // 同 profile
    p.big_yaw_rate_rad_per_second = 6.0F;           // 大 yaw 目标相对底盘
    p.big_yaw_acceleration_rad_per_second2 = 12.0F; // 带着整个上装，力矩够得着的角加速度
    p.big_yaw_resync_rad = 1.57F;                   // 差 90° 视为失步
    p.spin_stop_rate = 0.6F;
    p.small_yaw_stowed = {-0.6F, 0.6F}; // 小 yaw 行程（线缆），待核对
    p.small_yaw_deployed = {-0.6F, 0.6F};
    p.pitch_stowed = {-0.6F, 0.45F}; // 收起时 pitch 固定在承托位 0，这个范围只给单关节激励与参数检查用
    // 折叠 61.15° 时枪管抬头 39°、低头 9.9°。模型里最坏的大小 yaw 组合低头 14.2° 就碰到发射机构下方的固定板，
    // 先用保守的固定上限，实测机械余量后再定
    p.pitch_deployed = {-1.75F, -0.895F};
    p.transition_barrel_pitch_rad = 0.0F; // pitch 锁着（收起、折叠变化中）时枪管保持水平，收起时 pitch 关节就是 0
    p.transition_tracking_tolerance_rad = 0.12F; // 折叠移动时 pitch、小 yaw 的跟踪误差上限：仿真里正常最多 0.042 rad
    p.transition_tracking_time_s = 0.05F;
    // 卡住判定同 profile
    p.fold_stall_time_s = infantry_gimbal_profile::GIMBAL.posture.fold_stall_time_s;
    p.settle_timeout_s = infantry_gimbal_profile::GIMBAL.posture.settle_timeout_s;
    return p;
}

// ---- 关节控制律（关节空间）：仿真默认用 LQR + ESO（law = 1），PID 参数留着给对照 ----
constexpr std::array<float, JOINTS> TORQUE_LIMIT{
    J4310_PEAK_NEWTON_METER, J4310_PEAK_NEWTON_METER, J4310_PEAK_NEWTON_METER, J4310_PEAK_NEWTON_METER *PITCH_RATIO};

FoldGimbal::Parameters gimbal_parameters()
{
    FoldGimbal::Parameters p{};
    // 大 yaw：带着整个上装
    p.tunable.big_yaw = {{25.0F, 0.0F, 0.0F, 12.0F}, {3.0F, 30.0F, 1.5F, TORQUE_LIMIT[0]}};
    // 小 yaw
    p.tunable.small_yaw = {{40.0F, 0.0F, 0.0F, 15.0F}, {0.8F, 10.0F, 0.5F, TORQUE_LIMIT[1]}};
    // 折叠电机：负载只有曲柄，转子惯量占大头
    p.tunable.fold = {{40.0F, 0.0F, 0.0F, 8.0F}, {0.25F, 3.0F, 0.3F, TORQUE_LIMIT[2]}};
    // pitch（关节侧，电机经 22T:48T）
    p.tunable.pitch = {{40.0F, 0.0F, 0.0F, 10.0F}, {1.2F, 15.0F, 0.8F, TORQUE_LIMIT[3]}};
    // LQR + ESO：与 profile 相同的规则（k_θ = ω_c²、k_ω = 2ω_c、ω₀ = 4ω_c），补偿限幅按仿真的力矩上限
    const auto lqr = [](float bandwidth, float maximum_rate, float compensation_limit)
    {
        return gimbal::JointLqrEso::Parameters{bandwidth * bandwidth,
                                               2.0F * bandwidth,
                                               maximum_rate,
                                               4.0F * bandwidth,
                                               1.0F,
                                               1.0F,
                                               compensation_limit,
                                               0.0F,
                                               0.5F};
    };
    p.tunable.lqr = {lqr(45.0F, 12.0F, TORQUE_LIMIT[0]),
                     lqr(60.0F, 15.0F, TORQUE_LIMIT[1]),
                     lqr(30.0F, 8.0F, TORQUE_LIMIT[2]),
                     lqr(60.0F, 10.0F, TORQUE_LIMIT[3])};
    const char *law = std::getenv("FORAY_SIL_GIMBAL_LAW"); // "pid" 时用 PID，给对照
    const bool pid = law != nullptr && std::strcmp(law, "pid") == 0;
    p.tunable.law.fill(static_cast<std::uint32_t>(pid ? FoldGimbal::Law::PID : FoldGimbal::Law::LQR_ESO));
    p.posture = posture_parameters();
    p.chain = infantry_gimbal::chain();
    static_assert(infantry_gimbal::INERTIA_MOTOR_RAD.size() == FoldGimbal::INERTIA_SAMPLES, "惯量表的点数对不上");
    p.inertia = FoldGimbal::InertiaTable{infantry_gimbal::INERTIA_MOTOR_RAD, infantry_gimbal::INERTIA};
    p.torque_limit_newton_meter = TORQUE_LIMIT;
    p.maximum_target_rate = 6.0F;
    p.maximum_yaw_lead_rad = 1.57F;
    p.stowed_yaw_rate_rad_per_second = infantry_gimbal_profile::GIMBAL.stowed_yaw_rate_rad_per_second; // 同 profile
    p.stowed_yaw_acceleration_rad_per_second2 = infantry_gimbal_profile::GIMBAL.stowed_yaw_acceleration_rad_per_second2;
    p.pitch_deceleration_rad_per_second2 = 10.0F;
    p.stall = infantry_gimbal_profile::GIMBAL.stall; // 卡滞判定同 profile
    p.attitude_timeout_us = 10000U;
    p.enable_timeout_us = 200000U;
    p.command_timeout_us = 20000U;
    p.joints_calibrated = true; // 仿真的电机就是模型的名义装配
    return p;
}

/** 遥控与分板：固件 profile 的云台参数，组合根同样把几何填进去。 */
FoldGimbal::Parameters profile_gimbal_parameters()
{
    FoldGimbal::Parameters p = infantry_gimbal_profile::GIMBAL;
    p.chain = infantry_gimbal::chain();
    p.posture.four_bar = infantry_gimbal::fold();
    p.inertia = FoldGimbal::InertiaTable{infantry_gimbal::INERTIA_MOTOR_RAD, infantry_gimbal::INERTIA};
    return p;
}

/** 一拍的输入：顺序就是 step 行里的字段顺序。 */
struct StepInput
{
    float deploy;       // 1 展开，0 收起
    float chassis_mode; // topics::command::ChassisMode 的数值
    float aim_yaw;      // 世界系，rad
    float aim_pitch;    // 世界系，低头为正
    float aim_yaw_rate;
    float aim_pitch_rate;
    float vx; // 云台系，m/s
    float vy;
    float wz;                      // rad/s，SPIN、FREE 用
    std::array<float, 4> attitude; // 大 yaw 刚体：大 yaw 系 → 世界系的四元数 w x y z
    std::array<float, 3> gyro;     // 大 yaw 刚体的角速度，大 yaw 系，rad/s
    std::array<float, JOINTS> angle;
    std::array<float, JOINTS> rate;
    ChassisBus::Values wheel_angle;
    ChassisBus::Values steer_angle;
    ChassisBus::Values wheel_rate;
    ChassisBus::Values steer_rate;
    float vx_body, vy_body, wz_body, yaw_body;
};
constexpr std::size_t STEP_FIELDS{sizeof(StepInput) / sizeof(float)};
static_assert(sizeof(StepInput) == STEP_FIELDS * sizeof(float), "StepInput 只放 float");

class Sil
{
  public:
    bool init(const char *options)
    {
        char group[4]{}, feedback[12]{}, input[16]{};
        const int fields = std::sscanf(options, "%3s %11s %15s", group, feedback, input);
        if (fields < 2)
        {
            return false;
        }
        const char *groups[] = {"P", "A0", "A1", "B0", "B1", "PL", "L"};
        constexpr unsigned GROUP_COUNT = sizeof(groups) / sizeof(groups[0]);
        unsigned id = 0;
        while (id < GROUP_COUNT && std::strcmp(groups[id], group) != 0)
        {
            ++id;
        }
        if (id == GROUP_COUNT)
        {
            return false;
        }
        group_ = static_cast<chassis::ForceGroup>(id);
        sensors_ = std::strcmp(feedback, "sensors") == 0;
        if (!sensors_ && std::strcmp(feedback, "truth") != 0)
        {
            return false;
        }
        if (fields == 3)
        {
            if (std::strcmp(input, "gimbal") == 0)
            {
                board_ = Board::GIMBAL;
            }
            else if (std::strcmp(input, "chassis") == 0)
            {
                board_ = Board::CHASSIS;
            }
            else if (std::strcmp(input, "remote") != 0)
            {
                return false;
            }
            remote_mode_ = board_ != Board::CHASSIS;
            if (!firmware_group())
            {
                return false; // 力控分配组只在剧本模式里
            }
        }
        mock::reset();
        mock::set_now_us(DT_US);
        make_buses();
        attitude_ = topics::imu::attitude.claim_publisher();
        if (!attitude_)
        {
            return false;
        }
        switch (board_)
        {
        case Board::GIMBAL:
            return init_remote() && init_gimbal() &&
                   gimbal_link_.init(board_link::GimbalNode::Config{&link_uart_, GIMBAL_LINK});
        case Board::CHASSIS:
            return init_chassis() &&
                   status_.init(chassis::Status::Config{{axes_[0], axes_[1], axes_[2], axes_[3]},
                                                        {axes_[4], axes_[5], axes_[6], axes_[7]},
                                                        &chassis_.report(),
                                                        4U}) &&
                   chassis_link_.init(board_link::ChassisNode::Config{&link_uart_, CHASSIS_LINK});
        case Board::WHOLE:
            break;
        }
        if (!(remote_mode_ ? init_remote() : init_script()) || !init_gimbal() || !init_chassis())
        {
            return false;
        }
        if (!remote_mode_)
        {
            safety_.publish({true, 0U, DT_US});
            gate_.step(DT_US);
        }
        return true;
    }

    /** 仿真复位（MuJoCo 窗口的 Reset）：相当于实车重新使能。遥控模式与分板返回 false。 */
    bool request_reset()
    {
        reset_ = !remote_mode_ && board_ == Board::WHOLE;
        return reset_;
    }

    /** 接收机串口收到的字节（十六进制）。 */
    bool receive_uart(const char *hex)
    {
        return remote_mode_ && inject(uart_, hex);
    }

    /** 板间链路串口这一拍收到的字节（十六进制，可以为空）。只在分板时有。 */
    bool receive_link(const char *hex)
    {
        return board_ != Board::WHOLE && inject(link_uart_, hex);
    }

    bool step(const StepInput &in)
    {
        switch (board_)
        {
        case Board::GIMBAL:
            return step_gimbal_board(in);
        case Board::CHASSIS:
            return step_chassis_board(in);
        case Board::WHOLE:
            break;
        }
        const hal::os::Microseconds now = hal::os::now_us();
        // 复位：关节撤销一拍（像安全门锁一下），云台回 DISABLED，下一拍按当时的测量重新使能
        const bool available = !reset_;
        reset_ = false;
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            device::Joint &j = joints_[joint];
            device::JointLink::set_available(j, available);
            device::JointLink::set_status(j, true, device::JointLink::enable_requested(j), false, 0U);
            device::JointLink::publish(j, device::MotorFeedback{in.angle[joint], in.rate[joint], 0.0F, 0.0F, now});
        }
        publish_attitude(in, now);

        if (remote_mode_)
        {
            step_remote(now);
        }
        else
        {
            publish_script(in, available, now);
        }

        gimbal_.step(now);
        if (remote_mode_)
        {
            gimbal_gate_.step(now);
        }
        const FoldGimbal::Report &gimbal_report = gimbal_.report();
        valid_ = gimbal_report.mode == FoldGimbal::Mode::RUNNING;
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            torque_[joint] = device::JointLink::command(joints_[joint], now).torque_newton_meter;
        }

        if (!wheels_->receive(in.wheel_angle, in.wheel_rate, !available) ||
            !steers_->receive(in.steer_angle, in.steer_rate, !available))
        {
            return false;
        }
        if (!remote_mode_)
        {
            // 剧本模拟操作者：复位锁一拍，下一拍重新确认。安全门独占关节禁止位。
            if (!available)
            {
                ++arm_;
                gyro_yaw_ = 0.0F;
            }
            safety_.publish({!available, available ? arm_ : arm_ - 1U, now});
        }
        gate_.step(now);
        keep_manual();
        chassis_.step(now);
        const auto &report = chassis_.report();
        // 传感器档仅使用量化轮速里程计和模拟底盘陀螺；不读取车体平移、航向真值。
        kinematics::ChassisVelocity measured{in.vx_body, in.vy_body, in.wz_body};
        float yaw = in.yaw_body;
        if (sensors_)
        {
            measured = report.odometry;
            measured.wz = in.wz_body;
            gyro_yaw_ = math::wrap_pi(gyro_yaw_ + measured.wz * 0.001F);
            yaw = gyro_yaw_;
        }
        if (!firmware_group())
        {
            // 复用固件的就绪检查、对位、指令整形、目标生成与舵向 LADRC。在总线发送前替换暂存的轮速 PID 命令，
            // 每个关节每拍只有一条命令上总线，PID 的输出不与前馈相加。
            const auto start = std::chrono::steady_clock::now();
            if (!force_.step(report, measured, yaw))
            {
                return false;
            }
            elapsed_ns_ =
                std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - start).count();
            if (report.phase == chassis::Phase::RUN || report.phase == chassis::Phase::ALIGN)
            {
                for (std::size_t i = 0; i < 4; ++i)
                {
                    if (!axes_[i]->set_torque(force_.output().wheel[i]))
                    {
                        return false;
                    }
                }
            }
        }
        if (!wheels_->transmit(now, wheel_torque_) || !steers_->transmit(now, steer_torque_))
        {
            return false;
        }
        mock::advance_us(DT_US);
        return true;
    }

    /**
     * 遥控模式的状态：连着、收到的帧、拒收的帧、失控保护帧、四根摇杆（右 x、右 y、左 x、左 y）、三个拨杆、
     * RUN、arm_sequence、云台安全门放开、底盘安全门放开、枪管世界系 yaw 与俯仰。同 test_sentry_sil。
     */
    [[nodiscard]] bool write_remote() const
    {
        if (!remote_mode_)
        {
            return false;
        }
        const remote::Remote::Report &r = remote_.report();
        const command::Report &c = arbiter_.report();
        std::printf("%d %u %u %u",
                    r.connected ? 1 : 0,
                    static_cast<unsigned>(r.frames),
                    static_cast<unsigned>(r.rejected),
                    static_cast<unsigned>(r.failsafe));
        for (float stick : r.sticks)
        {
            std::printf(" %.7g", static_cast<double>(stick));
        }
        for (std::size_t i = 0U; i < 3U; ++i)
        {
            std::printf(" %u", static_cast<unsigned>(r.switches[i]));
        }
        std::printf(" %d %u %u %u %.7g %.7g\n",
                    c.run ? 1 : 0,
                    static_cast<unsigned>(c.arm_sequence),
                    static_cast<unsigned>(gimbal_gate_.report().state),
                    static_cast<unsigned>(gate_.report().state),
                    static_cast<double>(gimbal_.report().barrel_yaw_rad),
                    static_cast<double>(gimbal_.report().barrel_pitch_rad));
        std::fflush(stdout);
        return true;
    }

    [[nodiscard]] FoldGimbal &gimbal() noexcept
    {
        return gimbal_;
    }

    void write() const
    {
        const FoldGimbal::Report &o = gimbal_.report();
        std::printf("%d %d %d %d %d %.7g %.7g %.7g",
                    valid_ ? 1 : 0,
                    static_cast<int>(o.fold),
                    static_cast<int>(o.stage),
                    static_cast<int>(mode_),
                    o.aiming ? 1 : 0,
                    static_cast<double>(math::wrap_pi(o.joint_rad[FoldPosture::BIG_YAW])),
                    static_cast<double>(o.follow_bound_rad),
                    static_cast<double>(o.fold_rad));
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            std::printf(" %.7g", static_cast<double>(torque_[joint]));
        }
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            std::printf(" %.7g", static_cast<double>(o.joint_target_rad[joint]));
        }
        const auto &report = chassis_.report();
        const auto &command = report.vehicle.command;
        std::printf(" %.7g %.7g %.7g %u %u",
                    static_cast<double>(command.vx),
                    static_cast<double>(command.vy),
                    static_cast<double>(command.wz),
                    static_cast<unsigned>(report.phase),
                    static_cast<unsigned>(report.vehicle.reason));
        for (float value : wheel_torque_)
        {
            std::printf(" %.7g", static_cast<double>(value));
        }
        for (float value : steer_torque_)
        {
            std::printf(" %.7g", static_cast<double>(value));
        }
        const auto &f = force_.output();
        const auto write_values = [](const auto &values)
        {
            for (float x : values)
            {
                std::printf(" %.7g", static_cast<double>(x));
            }
        };
        write_values(f.request);
        write_values(f.allocated);
        write_values(f.force);
        write_values(f.reference);
        write_values(f.inertia);
        write_values(f.forward);
        write_values(f.correction);
        if (group_ == chassis::ForceGroup::L)
        {
            for (std::size_t i = 0; i < 4; ++i)
            {
                std::printf(" %.7g", static_cast<double>(report.axes[i].disturbance)); // 固件轮 ESO 的 f̂
            }
        }
        else
        {
            write_values(f.wheel_disturbance);
        }
        for (std::size_t i = 0; i < 4; ++i)
        {
            std::printf(" %.7g", static_cast<double>(report.axes[i + 4].disturbance)); // 固件舵向 ESO 的 f̂
        }
        for (std::size_t i = 0; i < 4; ++i)
        {
            std::printf(" %.7g", static_cast<double>(report.axes[i + 4].target));
        }
        std::printf(" %d %lld", f.fallback ? 1 : 0, elapsed_ns_);
        if (board_ != Board::WHOLE)
        {
            std::printf(" link ");
            for (std::size_t i = 0U; i < link_length_; ++i)
            {
                std::printf("%02X", static_cast<unsigned>(link_bytes_[i]));
            }
        }
        std::printf("\n");
        std::fflush(stdout);
    }

    /** 分板时本板的安全门与链路，字段同 test_sentry_sil 的 write_board()。 */
    [[nodiscard]] bool write_board() const
    {
        if (board_ == Board::WHOLE)
        {
            return false;
        }
        const board_link::GimbalEnd::Report &g = gimbal_link_.report().link;
        const board_link::ChassisEnd::Report &c = chassis_link_.report().link;
        const bool gimbal = board_ == Board::GIMBAL;
        const actuator::SafetyGate &gate = gimbal ? gimbal_gate_ : gate_;
        const auto &frame = gimbal ? g.frame : c.frame;
        std::printf(
            "%d %d %u %u %u %u %u %u\n",
            gate.report().state == actuator::SafetyGate::State::RELEASED ? 1 : 0,
            (gimbal ? g.online : c.online) ? 1 : 0,
            static_cast<unsigned>(gimbal ? g.replies : c.commands),
            static_cast<unsigned>(gimbal ? g.sent : c.replies),
            static_cast<unsigned>(gimbal ? g.timeouts : 0U),
            static_cast<unsigned>(gimbal ? g.sequence_gaps : c.sequence_gaps),
            static_cast<unsigned>(frame.rejected_crc + frame.rejected_length + (gimbal ? g.rejected : c.rejected)),
            static_cast<unsigned>(g.rtt_max_us));
        std::fflush(stdout);
        return true;
    }

    /**
     * init 之前的 setup 命令：代替"改 params.hpp、重新烧录"。
     * gimbal|wheel|steer 给了就换成电机坐标：step 里那几个关节的角度、角速度、力矩是电机输出轴的，方向与零位由调用方管
     * （pitch 的 48:22 也由调用方换算，固件里的减速比照旧）；wheel、steer 的输入按电调 ID 1–4 排。
     *   gimbal 四组"方向 零点 行程中点"；wheel 四组"电调 ID 方向"；steer 四组"电调 ID 方向 零位"。
     * calibrated：固件里的云台标定已填好。不给 gimbal 时电机就是模型的名义装配，按已标定；给了就要再给 calibrated。
     */
    bool setup(const char *text)
    {
        if (std::strncmp(text, "calibrated", 10U) == 0)
        {
            calibrated_ = true;
            return true;
        }
        if (std::strncmp(text, "manual", 6U) == 0)
        {
            manual_ = true; // 整车模式同 profile 关着，只接受 manual 命令
            return true;
        }
        if (std::strncmp(text, "barrel ", 7U) == 0)
        {
            std::array<float, 2> center{};
            if (std::sscanf(text + 7, "%f %f", &center[0], &center[1]) != 2)
            {
                return false;
            }
            barrel_center_ = center;
            return true;
        }
        if (std::strncmp(text, "gimbal ", 7U) == 0)
        {
            gimbal_motor_side_ = true;
            const char *cursor = text + 7;
            for (device::JointMechanics &m : gimbal_mechanics_)
            {
                int used = 0;
                if (std::sscanf(cursor, "%d %f %f%n", &m.direction, &m.zero_offset_rad, &m.travel_center_rad, &used) !=
                    3)
                {
                    return false;
                }
                cursor += used;
            }
            return true;
        }
        if (std::strncmp(text, "wheel ", 6U) == 0)
        {
            wheel_motor_side_ = true;
            const char *cursor = text + 6;
            for (std::size_t i = 0U; i < wheel_ids_.size(); ++i)
            {
                unsigned id = 0U;
                int used = 0;
                if (std::sscanf(cursor, "%u %d%n", &id, &wheel_mechanics_[i].direction, &used) != 2)
                {
                    return false;
                }
                wheel_ids_[i] = static_cast<std::uint8_t>(id);
                cursor += used;
            }
            return true;
        }
        if (std::strncmp(text, "steer ", 6U) == 0)
        {
            steer_motor_side_ = true;
            const char *cursor = text + 6;
            for (std::size_t i = 0U; i < steer_ids_.size(); ++i)
            {
                unsigned id = 0U;
                int used = 0;
                device::JointMechanics &m = steer_mechanics_[i];
                if (std::sscanf(cursor, "%u %d %f%n", &id, &m.direction, &m.zero_offset_rad, &used) != 3)
                {
                    return false;
                }
                steer_ids_[i] = static_cast<std::uint8_t>(id);
                cursor += used;
            }
            return true;
        }
        return false;
    }

    /** 分板时本板各关节：在线、固件换算出的关节角、下发的力矩（关节侧）。底盘板先四轮、后四舵。 */
    [[nodiscard]] bool write_joints() const
    {
        if (board_ == Board::WHOLE)
        {
            return false;
        }
        const bool gimbal = board_ == Board::GIMBAL;
        for (std::size_t i = 0U; i < (gimbal ? JOINTS : 8U); ++i)
        {
            const device::JointState &state =
                (gimbal ? gimbal_bus_->joint(i) : (i < 4U ? wheels_->joint(i) : steers_->joint(i - 4U))).state();
            const float torque =
                gimbal ? gimbal_.report().torque_newton_meter[i] : chassis_.report().axes[i].output_newton_meter;
            std::printf("%s%d %.9g %.7g",
                        i == 0U ? "" : " ",
                        state.online ? 1 : 0,
                        static_cast<double>(state.position_rad),
                        static_cast<double>(torque));
        }
        std::printf("\n");
        std::fflush(stdout);
        return true;
    }

    /** 底盘的逐关节力矩：同调试器写 g_chassis.command_（enable = 1、全部 TORQUE），四轮后四舵。 */
    bool request_manual(const char *text)
    {
        chassis::SwerveChassis::Command c{};
        c.sequence = ++manual_sequence_;
        c.enable = 1U;
        auto &t = c.target;
        const int fields =
            std::sscanf(text, "%f %f %f %f %f %f %f %f", &t[0], &t[1], &t[2], &t[3], &t[4], &t[5], &t[6], &t[7]);
        if (board_ != Board::CHASSIS || !manual_ || fields != 8)
        {
            return false;
        }
        chassis_.request_command(c);
        manual_keep_ = true;
        manual_ticks_ = 0U;
        return true;
    }

    /** 底盘的单关节转速闭环：同调试器写 g_chassis.command_ 的 mode[关节] = SPEED，其余关节 0 力矩。 */
    bool request_speed(const char *text)
    {
        chassis::SwerveChassis::Command c{};
        c.sequence = ++manual_sequence_;
        c.enable = 1U;
        unsigned index = 0U;
        float speed = 0.0F;
        const int fields = std::sscanf(text, "%u %f", &index, &speed);
        if (board_ != Board::CHASSIS || !manual_ || fields != 2 || index >= c.target.size())
        {
            return false;
        }
        c.mode[index] = static_cast<std::uint32_t>(chassis::Mode::SPEED);
        c.target[index] = speed;
        chassis_.request_command(c);
        manual_keep_ = true;
        manual_ticks_ = 0U;
        return true;
    }

    /** 同 chassis_ident_probe.py：调试器每 100 ms 只把板上那份的 sequence 加 1 续租，别的字段不动。 */
    void keep_manual()
    {
        if (!manual_keep_ || ++manual_ticks_ < 100U)
        {
            return;
        }
        manual_ticks_ = 0U;
        auto command = chassis_.command();
        command.sequence = ++manual_sequence_;
        chassis_.request_command(command);
    }

    /** 调试器断开：不再续租，也不写回零。 */
    bool detach_manual()
    {
        manual_keep_ = false;
        return board_ == Board::CHASSIS;
    }

    bool request_chassis_capture()
    {
        chassis_.capture().request(static_cast<std::uint32_t>(chassis_samples_.size()), 1U);
        return board_ == Board::CHASSIS;
    }

    /** 底盘录制：条数，然后逐条 time_us 与各关节（四轮、四舵）的 target、position、velocity、output。 */
    [[nodiscard]] bool write_chassis_capture()
    {
        if (board_ != Board::CHASSIS)
        {
            return false;
        }
        const std::uint32_t count = chassis_.capture().control().count;
        std::printf("%u", static_cast<unsigned>(count));
        for (std::uint32_t k = 0U; k < count; ++k)
        {
            const auto &sample = chassis_samples_[k];
            std::printf(" %u", static_cast<unsigned>(sample.time_us));
            for (const auto &row : {sample.target, sample.position, sample.velocity, sample.output})
            {
                for (float value : row)
                {
                    std::printf(" %.9g", static_cast<double>(value));
                }
            }
        }
        std::printf("\n");
        std::fflush(stdout);
        return true;
    }

  private:
    /** 本进程扮哪块板。WHOLE：两块板的能力在一个进程里，底盘直接订阅仲裁的消息，不经链路。 */
    enum class Board
    {
        WHOLE,
        GIMBAL,
        CHASSIS
    };

    /** P、PL、L：底盘全用固件的控制律；其余是力控分配组，只在剧本模式里。 */
    [[nodiscard]] bool firmware_group() const noexcept
    {
        return group_ == chassis::ForceGroup::P || group_ == chassis::ForceGroup::PL ||
               group_ == chassis::ForceGroup::L;
    }

    void make_buses()
    {
        infantry_chassis::Assembly<JOINTS> gimbal{infantry_gimbal_profile::GIMBAL_ESC_ID, gimbal_mechanics_};
        infantry_chassis::Assembly<ChassisBus::COUNT> wheels{wheel_ids_, wheel_mechanics_};
        infantry_chassis::Assembly<ChassisBus::COUNT> steers{steer_ids_, steer_mechanics_};
        if (gimbal_motor_side_)
        {
            gimbal.mechanics.fill(device::JointMechanics{});
        }
        if (wheel_motor_side_)
        {
            wheels.ids = {1U, 2U, 3U, 4U};
            wheels.mechanics.fill(device::JointMechanics{});
        }
        if (steer_motor_side_)
        {
            steers.ids = {1U, 2U, 3U, 4U};
            steers.mechanics.fill(device::JointMechanics{});
        }
        gimbal_bus_.emplace(
            device::dji::DM4310_ONE_TO_FOUR, infantry_gimbal_profile::GIMBAL_ESC_ID, gimbal_mechanics_, gimbal);
        wheels_.emplace(device::dji::M3508_268_17, wheel_ids_, wheel_mechanics_, wheels);
        steers_.emplace(device::dji::GM6020_CURRENT, steer_ids_, steer_mechanics_, steers);
    }

    bool init_gimbal()
    {
        for (std::size_t joint = 0U; board_ == Board::WHOLE && joint < JOINTS; ++joint)
        {
            device::JointLink::Binding binding{};
            binding.modes = device::JointLink::TORQUE_ONLY;
            binding.motor_maximum_torque_newton_meter = TORQUE_LIMIT[joint];
            binding.position_absolute = true;
            if (!device::JointLink::bind(joints_[joint], binding))
            {
                return false;
            }
            device::JointLink::set_available(joints_[joint], true);
            gimbal_axes_[joint] = &joints_[joint];
        }
        if (board_ == Board::GIMBAL && !gimbal_bus_->init(gimbal_axes_))
        {
            return false;
        }
        FoldGimbal::Parameters parameters = remote_mode_ ? profile_gimbal_parameters() : gimbal_parameters();
        if (remote_mode_)
        {
            parameters.joints_calibrated = !gimbal_motor_side_ || calibrated_;
        }
        if (barrel_center_)
        {
            parameters.chain.links[FoldPosture::PITCH].center_of_mass.x = (*barrel_center_)[0];
            parameters.chain.links[FoldPosture::PITCH].center_of_mass.z = (*barrel_center_)[1];
        }
        return gimbal_.init(FoldGimbal::Config{gimbal_axes_, parameters, samples_.data(), samples_.size()}) &&
               (!remote_mode_ || gimbal_gate_.init({gimbal_axes_.data(), gimbal_axes_.size(), SAFETY}));
    }

    bool init_chassis()
    {
        chassis::SwerveChassis::Config config{};
        config.parameters = infantry_chassis::CHASSIS;
        config.parameters.tunable.vehicle.enabled = manual_ ? 0U : 1U; // 只在仿真里打开整车模式
        config.capture_buffer = chassis_samples_.data();
        config.capture_capacity = chassis_samples_.size();
        // 舵向：P 是串级 PID 的对照，其余各组用固件的二阶 LADRC（参数取 profile；PL 就是 profile 的默认）
        const chassis::SteerLaw steer_law =
            group_ == chassis::ForceGroup::P ? chassis::SteerLaw::PID : chassis::SteerLaw::LADRC;
        for (chassis::SteerLadrc &steer : config.parameters.tunable.steer)
        {
            steer.law = static_cast<std::uint32_t>(steer_law);
        }
        if (group_ == chassis::ForceGroup::L)
        {
            // L：轮也用固件的 LADRC（profile 的初值，b₀ 是架空的 310）
            for (chassis::WheelLadrc &wheel : config.parameters.tunable.wheel)
            {
                wheel.law = static_cast<std::uint32_t>(chassis::WheelLaw::LADRC);
            }
        }
        if (!wheels_->init(config.wheels) || !steers_->init(config.steers) || !chassis_.init(config) ||
            !force_.init(group_, config.parameters.tunable.drive))
        {
            return false;
        }
        for (std::size_t i = 0; i < 4; ++i)
        {
            axes_[i] = config.wheels[i];
            axes_[i + 4] = config.steers[i];
        }
        return gate_.init({axes_.data(), axes_.size(), SAFETY});
    }

    bool init_script()
    {
        command_ = topics::command::gimbal.claim_publisher();
        chassis_command_ = topics::command::chassis.claim_publisher();
        safety_ = topics::safety::stop.claim_publisher();
        return command_ && chassis_command_ && safety_;
    }

    bool init_remote()
    {
        return remote_.init(infantry_operator::REMOTE) && arbiter_.init(infantry_operator::COMMAND);
    }

    static bool inject(mock::uart::Port &port, const char *hex)
    {
        unsigned value = 0U;
        int used = 0;
        while (std::sscanf(hex, " %2x%n", &value, &used) == 1)
        {
            const auto byte = static_cast<std::uint8_t>(value);
            if (port.inject(&byte, 1U) != 1U)
            {
                return false; // 替身的接收队列满了
            }
            hex += used;
        }
        return *hex == '\n' || *hex == '\0';
    }

    void publish_attitude(const StepInput &in, hal::os::Microseconds now)
    {
        topics::imu::Attitude attitude{};
        attitude.quaternion = in.attitude;
        attitude.gyro_rad_per_sec = in.gyro;
        attitude.timestamp_us = now;
        attitude.state = topics::imu::State::READY;
        attitude.valid = true;
        attitude_.publish(attitude);
    }

    /** 遥控任务与云台任务里的仲裁。 */
    void step_remote(hal::os::Microseconds now)
    {
        if (++remote_tick_ >= REMOTE_PERIOD_TICKS)
        {
            remote_tick_ = 0;
            remote_.step(now);
        }
        arbiter_.step(now);
        topics::command::Chassis chassis{};
        if (chassis_monitor_.update(chassis))
        {
            mode_ = chassis.mode;
        }
    }

    /** 剧本模式：按输入行里的请求代仲裁发布云台与底盘指令。 */
    void publish_script(const StepInput &in, bool available, hal::os::Microseconds now)
    {
        // 仲裁：小陀螺要云台许可（用上一拍的 gimbal.state，与固件里仲裁排在云台之前一致）
        topics::gimbal::State state{};
        const bool updated = state_.update(state) && available;
        const bool spin_permitted = updated && state.spin_permitted;
        ChassisMode mode = static_cast<ChassisMode>(static_cast<int>(in.chassis_mode));
        if (mode == ChassisMode::SPIN && !spin_permitted)
        {
            mode = ChassisMode::FOLLOW;
        }
        const bool follow_blocked = mode == ChassisMode::FOLLOW && !(updated && state.follow_permitted);
        if (follow_blocked)
        {
            mode = ChassisMode::FREE; // 云台撤力或折叠在收展：只平移
        }
        if (state.chassis_inhibited)
        {
            mode = ChassisMode::DISABLED; // 云台在做单关节激励
        }
        mode_ = mode;
        topics::command::Gimbal command{};
        command.mode = topics::command::GimbalMode::ABSOLUTE;
        command.yaw_rad = in.aim_yaw;
        command.pitch_rad = in.aim_pitch;
        command.yaw_rate = in.aim_yaw_rate;
        command.pitch_rate = in.aim_pitch_rate;
        if (updated && state.heading_hold)
        {
            // 收纳航向保持：仲裁不接自瞄，只发手动角速度
            command.mode = topics::command::GimbalMode::RATE;
            command.pitch_rate = 0.0F;
        }
        command.deploy = in.deploy > 0.5F;
        command.timestamp_us = now;
        command_.publish(command);
        topics::command::Chassis chassis{};
        chassis.mode = mode;
        chassis.vx = in.vx;
        chassis.vy = in.vy;
        chassis.wz = follow_blocked ? 0.0F : in.wz;
        chassis.yaw_joint_rad = math::wrap_pi(in.angle[FoldPosture::BIG_YAW]);
        chassis.yaw_joint_rate = in.rate[FoldPosture::BIG_YAW];
        chassis.timestamp_us = now;
        // 与板间链路同频。复位时关节禁止出力，下一拍重新采样。
        if (publish_chassis_ || !available)
        {
            chassis_command_.publish(chassis);
        }
        publish_chassis_ = !available || !publish_chassis_;
    }

    /** 云台板的一拍，次序同 infantry_gimbal_dm_mc02 的任务表。 */
    bool step_gimbal_board(const StepInput &in)
    {
        const hal::os::Microseconds now = hal::os::now_us();
        publish_attitude(in, now);
        if (!gimbal_bus_->receive(in.angle, in.rate, false))
        {
            return false;
        }
        step_remote(now);
        gimbal_.step(now);
        gimbal_gate_.step(now);
        valid_ = gimbal_.report().mode == FoldGimbal::Mode::RUNNING;
        if (!gimbal_bus_->transmit(now, torque_))
        {
            return false;
        }
        gimbal_link_.step(now);
        finish_link();
        mock::advance_us(DT_US);
        return true;
    }

    /** 底盘板的一拍，次序同 infantry_chassis_dm_mc02 的任务表；姿态是底盘板自己的 IMU。 */
    bool step_chassis_board(const StepInput &in)
    {
        const hal::os::Microseconds now = hal::os::now_us();
        publish_attitude(in, now);
        if (!wheels_->receive(in.wheel_angle, in.wheel_rate, false) ||
            !steers_->receive(in.steer_angle, in.steer_rate, false))
        {
            return false;
        }
        keep_manual();
        chassis_.step(now);
        status_.step(now);
        gate_.step(now);
        if (!wheels_->transmit(now, wheel_torque_) || !steers_->transmit(now, steer_torque_))
        {
            return false;
        }
        chassis_link_.step(now);
        finish_link();
        mock::advance_us(DT_US);
        return true;
    }

    /** 取走这一拍发出的链路字节。一帧约 0.35 ms，下一拍之前发得完。 */
    void finish_link()
    {
        link_length_ = 0U;
        if (link_uart_.write_pending() && link_uart_.complete_write())
        {
            link_length_ = link_uart_.take_written(link_bytes_.data(), link_bytes_.size());
        }
    }

    chassis::ForceGroup group_{};
    chassis::ForceControl force_{};
    bool sensors_{};
    float gyro_yaw_{};
    long long elapsed_ns_{};
    Board board_{Board::WHOLE};
    bool remote_mode_{false};
    int remote_tick_{0};
    mock::uart::Port uart_{};
    remote::Remote remote_{uart_};
    command::Arbiter arbiter_{};
    actuator::SafetyGate gimbal_gate_{};
    mock::uart::Port link_uart_{};
    board_link::GimbalNode gimbal_link_{};
    board_link::ChassisNode chassis_link_{};
    chassis::Status status_{};
    std::array<std::uint8_t, hal::uart::MAX_WRITE_LENGTH> link_bytes_{};
    std::size_t link_length_{0U};
    topic::Subscriber<topics::command::Chassis> chassis_monitor_{topics::command::chassis};
    std::array<device::Joint *, JOINTS> gimbal_axes_{};
    std::array<device::Joint *, 8> axes_{};
    topic::Publisher<topics::safety::Stop> safety_{};
    actuator::SafetyGate gate_{};
    std::uint32_t arm_{1U};
    FoldGimbal gimbal_{};
    std::array<FoldGimbal::CaptureSample, 2048U> samples_{};
    std::array<device::Joint, JOINTS> joints_{};
    topic::Publisher<topics::imu::Attitude> attitude_{};
    topic::Publisher<topics::command::Gimbal> command_{};
    topic::Publisher<topics::command::Chassis> chassis_command_{};
    topic::Subscriber<topics::gimbal::State> state_{topics::gimbal::state};
    std::array<float, JOINTS> torque_{};
    // 固件参数，setup 命令可以改；改过的那一组按电机坐标交换数据
    std::array<device::JointMechanics, JOINTS> gimbal_mechanics_{infantry_gimbal_profile::GIMBAL_MECHANICS};
    std::array<device::JointMechanics, ChassisBus::COUNT> wheel_mechanics_{infantry_chassis::WHEEL_MECHANICS};
    std::array<std::uint8_t, ChassisBus::COUNT> wheel_ids_{infantry_chassis::WHEEL_ESC_ID};
    std::array<device::JointMechanics, ChassisBus::COUNT> steer_mechanics_{infantry_chassis::STEER_MECHANICS};
    std::array<std::uint8_t, ChassisBus::COUNT> steer_ids_{infantry_chassis::STEER_ESC_ID};
    bool gimbal_motor_side_{false};
    bool calibrated_{false};
    bool wheel_motor_side_{false};
    bool steer_motor_side_{false};
    bool manual_{false};
    std::optional<std::array<float, 2>> barrel_center_{};
    std::optional<GimbalBus> gimbal_bus_{};
    std::optional<ChassisBus> wheels_{};
    std::optional<ChassisBus> steers_{};
    std::array<chassis::SwerveChassis::CaptureSample, 1024U> chassis_samples_{};
    std::uint32_t manual_sequence_{0U};
    chassis::SwerveChassis chassis_{};
    bool manual_keep_{false}; // 调试器在续租；detach 后停
    std::uint32_t manual_ticks_{0U};
    ChassisBus::Values wheel_torque_{};
    ChassisBus::Values steer_torque_{};
    bool publish_chassis_{true};
    ChassisMode mode_{ChassisMode::DISABLED};
    bool valid_{false};
    bool reset_{false};
};

/** 把一行里 command 之后的数读进 values，返回读到几个。 */
std::size_t parse(const char *text, float *values, std::size_t capacity)
{
    std::size_t count = 0U;
    const char *cursor = text;
    while (count < capacity)
    {
        char *end = nullptr;
        const float value = std::strtof(cursor, &end);
        if (end == cursor || !std::isfinite(value))
        {
            break;
        }
        values[count++] = value;
        cursor = end;
    }
    return count;
}

void answer(bool valid)
{
    std::printf(valid ? "ok\n" : "error 命令的参数或时机不对\n");
    std::fflush(stdout);
}

} // namespace

int main()
{
    static Sil sil;
    static char line[4096];
    while (std::fgets(line, sizeof(line), stdin) != nullptr)
    {
        if (std::strncmp(line, "quit", 4U) == 0)
        {
            break;
        }
        if (std::strncmp(line, "init", 4U) == 0)
        {
            std::printf(sil.init(line + 4) ? "ok %zu\n" : "error 参数无效 %zu\n", STEP_FIELDS);
            std::fflush(stdout);
            continue;
        }
        if (std::strncmp(line, "reset", 5U) == 0)
        {
            std::printf(sil.request_reset() ? "ok\n" : "error 遥控模式与分板没有 reset，重启本程序\n");
            std::fflush(stdout);
            continue;
        }
        if (std::strncmp(line, "uart", 4U) == 0)
        {
            std::printf(sil.receive_uart(line + 4) ? "ok\n" : "error uart 只在遥控模式用，后面是十六进制字节\n");
            std::fflush(stdout);
            continue;
        }
        if (std::strncmp(line, "remote", 6U) == 0)
        {
            if (!sil.write_remote())
            {
                std::printf("error 不是遥控模式\n");
                std::fflush(stdout);
            }
            continue;
        }
        if (std::strncmp(line, "setup ", 6U) == 0)
        {
            answer(sil.setup(line + 6));
            continue;
        }
        if (std::strncmp(line, "manual ", 7U) == 0)
        {
            answer(sil.request_manual(line + 7));
            continue;
        }
        if (std::strncmp(line, "speed ", 6U) == 0)
        {
            answer(sil.request_speed(line + 6));
            continue;
        }
        if (std::strncmp(line, "detach", 6U) == 0)
        {
            answer(sil.detach_manual());
            continue;
        }
        if (std::strncmp(line, "chassis_capture", 15U) == 0)
        {
            answer(sil.request_chassis_capture());
            continue;
        }
        if (std::strncmp(line, "chassis_samples", 15U) == 0)
        {
            if (!sil.write_chassis_capture())
            {
                answer(false);
            }
            continue;
        }
        if (std::strncmp(line, "joints", 6U) == 0)
        {
            if (!sil.write_joints())
            {
                answer(false);
            }
            continue;
        }
        if (std::strncmp(line, "board", 5U) == 0)
        {
            if (!sil.write_board())
            {
                std::printf("error 没有分板\n");
                std::fflush(stdout);
            }
            continue;
        }
        if (sil::handle_excitation(line, sil.gimbal()))
        {
            continue;
        }
        if (std::strncmp(line, "step", 4U) == 0)
        {
            std::array<float, STEP_FIELDS> values{};
            if (parse(line + 4, values.data(), values.size()) != values.size())
            {
                std::printf("error step 需要 %zu 个数\n", STEP_FIELDS);
                std::fflush(stdout);
                return 1;
            }
            StepInput input{};
            std::memcpy(&input, values.data(), sizeof(input));
            const char *link = std::strstr(line, " link ");
            if (link != nullptr && !sil.receive_link(link + 6))
            {
                std::printf("error link 只在分板时用，后面是十六进制字节\n");
                std::fflush(stdout);
                continue;
            }
            if (!sil.step(input))
            {
                std::puts("error 底盘 CAN 收发失败");
                return 1;
            }
            sil.write();
            continue;
        }
        std::printf("error 不认识的命令\n");
        std::fflush(stdout);
        return 1;
    }
    return 0;
}

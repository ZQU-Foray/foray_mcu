// 步兵整车的软件在环：MuJoCo（tool/robot_model/demo_infantry.py）每 1 ms 经标准输入给一行测量与操作请求，
// 本程序跑上车要用的 C++ 逻辑，经标准输出回一行状态与十二个关节的力矩。
//
// 跑的代码：
// - 云台：固件里的能力 gimbal::FoldGimbal（折叠两态、小陀螺联锁、跟随窗口、世界系瞄准、关节空间闭环与重力前馈）。
//   四个关节经 device::JointLink 接到仿真的电机上；imu.attitude 由 MuJoCo 大 yaw 刚体的姿态与角速度给出
//  （板载 IMU 与大 yaw 固连），command.gimbal、command.chassis 由本程序按仲裁的规则发布；
// - 仲裁：只模拟小陀螺联锁（请求 SPIN 而 gimbal.state.spin_permitted 为假时按 FOLLOW）；
// - 底盘：两路模拟 CAN → DjiMotor → SwerveChassis → 控制帧 → 关节力矩，指令 500 Hz，控制 1 kHz。
//
// 协议（空格分隔的文本，一问一答）：
//   init P|A0|A1|B0|B1|PL|L truth|sensors → ok 输入字段数
//   step <STEP_FIELDS 个数> → 云台报告、底盘指令与状态、四轮与四舵力矩（N·m）
//   reset                               → ok            仿真复位：相当于实车重新使能（关节撤销一拍再放开），斜坡清零
//   excite、excitation、capture、samples    → 单关节激励与录制，见 excitation_commands.hpp
//   quit                                → 退出
// 字段顺序见下面的 StepInput、写出处。云台参数是仿真的初值：机构范围待设计者核对，增益在仿真里整定；
// 测试不能依赖 config，参数与 config/profiles/infantry_gimbal_dm_mc02/params.hpp 手工保持一致（力矩上限除外：
// 仿真按 4310 的 7 N·m，台架先用 3 N·m）。
#include "actuator/safety_gate.hpp"
#include "chassis/chassis.hpp"
#include "driver/motor/joint.hpp"
#include "gimbal/fold_gimbal.hpp"
#include "mock_os.hpp"
#include "sil/chassis_bus.hpp"
#include "sil/excitation_commands.hpp"
#include "sil/force_control.hpp"
#include "sil/infantry_chassis_params.hpp"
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

namespace
{

using gimbal::FoldGimbal;
using gimbal::FoldPosture;
using infantry_chassis::ChassisBus;
using topics::command::ChassisMode;

constexpr hal::os::Microseconds DT_US{1000U};
constexpr std::size_t JOINTS{FoldPosture::JOINT_COUNT};

constexpr float J4310_PEAK_NEWTON_METER{7.0F};
constexpr float PITCH_RATIO{48.0F / 22.0F};

// ---- 云台姿态管理：初值取自整车模型（tool/robot_model/infantry/report.md §3、§4） ----
FoldPosture::Parameters posture_parameters()
{
    FoldPosture::Parameters p{};
    p.four_bar = infantry_gimbal::fold();
    p.stowed_motor_rad = 0.0F;         // CAD 位姿就是收起
    p.deployed_motor_rad = 2.68F;      // 153.5°：输出死点 154.3° 之前，传动比约 0.02
    p.fold_rate_rad_per_second = 3.0F; // 折叠电机侧
    p.fold_acceleration_rad_per_second2 = 12.0F;
    p.settle_tolerance_rad = 0.03F;
    p.settle_time_s = 0.15F;
    p.follow_window_rad = 0.6F;                     // 约 34°，待定
    p.big_yaw_rate_rad_per_second = 6.0F;           // 大 yaw 目标相对底盘
    p.big_yaw_acceleration_rad_per_second2 = 12.0F; // 带着整个上装，力矩够得着的角加速度
    p.big_yaw_resync_rad = 1.57F;                   // 差 90° 视为失步
    p.spin_stop_rate = 0.6F;
    p.small_yaw_stowed = {-0.6F, 0.6F}; // 小 yaw 行程（线缆），待核对
    p.small_yaw_deployed = {-0.6F, 0.6F};
    p.pitch_stowed = {-0.6F, 0.45F};      // 枪管抬头 34°、低头 26°，待核对
    p.pitch_deployed = {-1.75F, 0.05F};   // 折叠 61° 时枪管俯仰约 −40°…+20°，待核对
    p.transition_barrel_pitch_rad = 0.0F; // 过渡时枪管保持水平（pitch 随折叠反着转）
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
    p.attitude_timeout_us = 10000U;
    p.enable_timeout_us = 200000U;
    p.command_timeout_us = 20000U;
    p.joints_calibrated = true; // 仿真的电机就是模型的名义装配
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
        char group[4]{}, feedback[12]{};
        if (std::sscanf(options, "%3s %11s", group, feedback) != 2)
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
        mock::reset();
        mock::set_now_us(DT_US);
        attitude_ = topics::imu::attitude.claim_publisher();
        command_ = topics::command::gimbal.claim_publisher();
        chassis_command_ = topics::command::chassis.claim_publisher();
        if (!attitude_ || !command_ || !chassis_command_)
        {
            return false;
        }
        std::array<device::Joint *, JOINTS> pointers{};
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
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
            pointers[joint] = &joints_[joint];
        }
        if (!gimbal_.init(FoldGimbal::Config{pointers, gimbal_parameters(), samples_.data(), samples_.size()}))
        {
            return false;
        }
        chassis::SwerveChassis::Config config{};
        config.parameters = infantry_chassis::CHASSIS;
        config.parameters.tunable.vehicle.enabled = 1U; // 只在仿真里打开整车模式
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
        if (!wheels_.init(config.wheels) || !steers_.init(config.steers) || !chassis_.init(config) ||
            !force_.init(group_, config.parameters.tunable.drive))
        {
            return false;
        }
        for (std::size_t i = 0; i < 4; ++i)
        {
            axes_[i] = config.wheels[i];
            axes_[i + 4] = config.steers[i];
        }
        safety_ = topics::safety::stop.claim_publisher();
        if (!safety_ || !gate_.init({axes_.data(), axes_.size(), {50000U}}))
        {
            return false;
        }
        safety_.publish({true, 0U, DT_US});
        gate_.step(DT_US);
        return true;
    }

    /** 仿真复位（MuJoCo 窗口的 Reset）：相当于实车重新使能。 */
    void request_reset()
    {
        reset_ = true;
    }

    bool step(const StepInput &in)
    {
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

        topics::imu::Attitude attitude{};
        attitude.quaternion = in.attitude;
        attitude.gyro_rad_per_sec = in.gyro;
        attitude.timestamp_us = now;
        attitude.state = topics::imu::State::READY;
        attitude.valid = true;
        attitude_.publish(attitude);

        // 仲裁：小陀螺要云台许可（用上一拍的 gimbal.state，与固件里仲裁排在云台之前一致）
        topics::gimbal::State state{};
        const bool spin_permitted = state_.update(state) && available && state.spin_permitted;
        ChassisMode mode = static_cast<ChassisMode>(static_cast<int>(in.chassis_mode));
        if (mode == ChassisMode::SPIN && !spin_permitted)
        {
            mode = ChassisMode::FOLLOW;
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
        command.deploy = in.deploy > 0.5F;
        command.timestamp_us = now;
        command_.publish(command);
        topics::command::Chassis chassis{};
        chassis.mode = mode;
        chassis.vx = in.vx;
        chassis.vy = in.vy;
        chassis.wz = in.wz;
        chassis.yaw_joint_rad = math::wrap_pi(in.angle[FoldPosture::BIG_YAW]);
        chassis.yaw_joint_rate = in.rate[FoldPosture::BIG_YAW];
        chassis.timestamp_us = now;
        // 与板间链路同频。复位时关节禁止出力，下一拍重新采样。
        if (publish_chassis_ || !available)
        {
            chassis_command_.publish(chassis);
        }
        publish_chassis_ = !available || !publish_chassis_;

        gimbal_.step(now);
        const FoldGimbal::Report &gimbal_report = gimbal_.report();
        valid_ = gimbal_report.mode == FoldGimbal::Mode::RUNNING;
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            torque_[joint] = device::JointLink::command(joints_[joint], now).torque_newton_meter;
        }

        if (!wheels_.receive(in.wheel_angle, in.wheel_rate, !available) ||
            !steers_.receive(in.steer_angle, in.steer_rate, !available))
        {
            return false;
        }
        // 剧本模拟操作者：复位锁一拍，下一拍重新确认。安全门独占关节禁止位。
        if (!available)
        {
            ++arm_;
            gyro_yaw_ = 0.0F;
        }
        safety_.publish({!available, available ? arm_ : arm_ - 1U, now});
        gate_.step(now);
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
        if (group_ != chassis::ForceGroup::P && group_ != chassis::ForceGroup::PL && group_ != chassis::ForceGroup::L)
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
        if (!wheels_.transmit(now, wheel_torque_) || !steers_.transmit(now, steer_torque_))
        {
            return false;
        }
        mock::advance_us(DT_US);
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
        std::printf(" %d %lld\n", f.fallback ? 1 : 0, elapsed_ns_);
        std::fflush(stdout);
    }

  private:
    chassis::ForceGroup group_{};
    chassis::ForceControl force_{};
    bool sensors_{};
    float gyro_yaw_{};
    long long elapsed_ns_{};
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
    ChassisBus wheels_{device::dji::M3508_268_17, infantry_chassis::WHEEL_ESC_ID, infantry_chassis::WHEEL_MECHANICS};
    ChassisBus steers_{device::dji::GM6020_CURRENT, infantry_chassis::STEER_ESC_ID, infantry_chassis::STEER_MECHANICS};
    chassis::SwerveChassis chassis_{};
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
            sil.request_reset();
            std::printf("ok\n");
            std::fflush(stdout);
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

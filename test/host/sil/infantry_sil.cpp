// 步兵整车的软件在环：MuJoCo（tool/robot_model/demo_infantry.py）每 1 ms 经标准输入给一行测量与操作请求，
// 本程序跑上车要用的 C++ 逻辑，经标准输出回一行关节力矩与舵轮目标。
//
// 跑的代码：
// - 云台：固件里的能力 gimbal::FoldGimbal（折叠两态、小陀螺联锁、跟随窗口、世界系瞄准、关节空间闭环与重力前馈）。
//   四个关节经 device::JointLink 接到仿真的电机上；imu.attitude 由 MuJoCo 大 yaw 刚体的姿态与角速度给出
//  （板载 IMU 与大 yaw 固连），command.gimbal、command.chassis 由本程序按仲裁的规则发布；
// - 仲裁：只模拟小陀螺联锁（请求 SPIN 而 gimbal.state.spin_permitted 为假时按 FOLLOW）；
// - 底盘：chassis::CommandShaper（跟随、小陀螺、斜坡，按大 yaw 关节角 θ 转到车体系）→ kinematics::Swerve 逆解。
//   舵向与轮速的底层闭环在 Python 里用简单 PD 代替。
//
// 协议（空格分隔的文本，一问一答）：
//   init x1 y1 x2 y2 x3 y3 x4 y4       → ok            舵轴坐标（车体系，m），顺序与 Python 的模块顺序一致
//   step <STEP_FIELDS 个数>              → <OUTPUT_FIELDS 个数>
//   reset                               → ok            仿真复位：相当于实车重新使能（关节撤销一拍再放开），斜坡清零
//   quit                                → 退出
// 字段顺序见下面的 StepInput、写出处。参数是仿真的初值：机构范围待设计者核对，增益在仿真里整定；
// 测试不能依赖 config，参数与 config/profiles/infantry_gimbal_dm_mc02/params.hpp 手工保持一致（力矩上限除外：
// 仿真按 4310 的 7 N·m，台架先用 3 N·m）。
#include "chassis/command_shaper.hpp"
#include "driver/motor/joint.hpp"
#include "gimbal/fold_gimbal.hpp"
#include "lib/kinematics/swerve.hpp"
#include "mock_os.hpp"
#include "topics/command.hpp"
#include "topics/gimbal.hpp"
#include "topics/imu.hpp"
#include "unit/kinematics/infantry_gimbal_model.hpp"
#include "utils/math/basic_math.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace
{

using gimbal::FoldGimbal;
using gimbal::FoldPosture;
using topics::command::ChassisMode;

constexpr float DT{0.001F};
constexpr hal::os::Microseconds DT_US{1000U};
constexpr std::size_t JOINTS{FoldPosture::JOINT_COUNT};
constexpr std::size_t MODULES{4U};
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

// ---- 关节控制律（关节空间）：角度环 rad → rad/s，角速度环 rad/s → N·m ----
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
    p.posture = posture_parameters();
    p.chain = infantry_gimbal::chain();
    p.torque_limit_newton_meter = TORQUE_LIMIT;
    p.maximum_target_rate = 6.0F;
    p.maximum_yaw_lead_rad = 1.57F;
    p.attitude_timeout_us = 10000U;
    p.enable_timeout_us = 200000U;
    p.command_timeout_us = 20000U;
    return p;
}

// ---- 底盘：取自 config/profiles/infantry_chassis_dm_mc02/params.hpp（落地低速的值） ----
constexpr chassis::CommandShaper::Parameters SHAPER{0.50F, 2.0F, 1.0F, 4.0F, 4.0F, 0.2F, 10000U};
constexpr float MAXIMUM_WHEEL_SPEED_MPS{1.50F};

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
    std::array<float, MODULES> steer;
};
constexpr std::size_t STEP_FIELDS{sizeof(StepInput) / sizeof(float)};
static_assert(sizeof(StepInput) == STEP_FIELDS * sizeof(float), "StepInput 只放 float");

class Sil
{
  public:
    bool init(const std::array<kinematics::ModulePosition, MODULES> &modules)
    {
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
        if (!gimbal_.init(FoldGimbal::Config{pointers, gimbal_parameters()}))
        {
            return false;
        }
        kinematics::Swerve::Config config{};
        config.modules = modules;
        config.maximum_wheel_speed_mps = MAXIMUM_WHEEL_SPEED_MPS;
        if (!swerve_.init(config) || !chassis::CommandShaper::parameters_valid(SHAPER))
        {
            return false;
        }
        shaper_.configure(SHAPER);
        return true;
    }

    /** 仿真复位（MuJoCo 窗口的 Reset）：相当于实车重新使能。 */
    void request_reset()
    {
        reset_ = true;
    }

    void step(const StepInput &in)
    {
        const hal::os::Microseconds now = hal::os::now_us();
        // 复位：关节撤销一拍（像安全门锁一下），云台回 DISABLED，下一拍按当时的测量重新使能
        const bool available = !reset_;
        if (reset_)
        {
            shaper_.reset();
            reset_ = false;
        }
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
        if (state_.update(state))
        {
            spin_permitted_ = state.spin_permitted;
        }
        ChassisMode mode = static_cast<ChassisMode>(static_cast<int>(in.chassis_mode));
        if (mode == ChassisMode::SPIN && !spin_permitted_)
        {
            mode = ChassisMode::FOLLOW;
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
        chassis_command_.publish(chassis);

        gimbal_.step(now);
        const FoldGimbal::Report &report = gimbal_.report();
        valid_ = report.mode == FoldGimbal::Mode::RUNNING;
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            torque_[joint] = device::JointLink::command(joints_[joint], now).torque_newton_meter;
        }

        // 底盘：批准的模式 → 整形 → 逆解（θ 是大 yaw 关节角，与固件经板间链路给底盘的一样）
        chassis_ = kinematics::ChassisVelocity{};
        modules_.fill(kinematics::ModuleState{0.0F, 0.0F});
        chassis::DriveInput drive{
            mode, in.vx, in.vy, in.wz, in.angle[FoldPosture::BIG_YAW], in.rate[FoldPosture::BIG_YAW], 0U};
        chassis::CommandShaper::Result shaped{};
        std::array<kinematics::ModuleState, MODULES> modules{};
        if (valid_ && shaper_.shape(drive, false, DT, shaped) && swerve_.inverse(shaped.command, in.steer, modules))
        {
            shaper_.commit(shaped);
            chassis_ = shaped.command;
            modules_ = modules;
        }
        else
        {
            shaper_.reset();
            for (std::size_t i = 0U; i < MODULES; ++i)
            {
                modules_[i] = kinematics::ModuleState{0.0F, in.steer[i]};
            }
        }
        mock::advance_us(DT_US);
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
        std::printf(" %.7g %.7g %.7g",
                    static_cast<double>(chassis_.vx),
                    static_cast<double>(chassis_.vy),
                    static_cast<double>(chassis_.wz));
        for (const auto &module : modules_)
        {
            std::printf(
                " %.7g %.7g", static_cast<double>(module.steer_rad), static_cast<double>(module.wheel_speed_mps));
        }
        std::printf("\n");
        std::fflush(stdout);
    }

  private:
    FoldGimbal gimbal_{};
    std::array<device::Joint, JOINTS> joints_{};
    topic::Publisher<topics::imu::Attitude> attitude_{};
    topic::Publisher<topics::command::Gimbal> command_{};
    topic::Publisher<topics::command::Chassis> chassis_command_{};
    topic::Subscriber<topics::gimbal::State> state_{topics::gimbal::state};
    std::array<float, JOINTS> torque_{};
    chassis::CommandShaper shaper_{};
    kinematics::Swerve swerve_{};
    kinematics::ChassisVelocity chassis_{};
    std::array<kinematics::ModuleState, MODULES> modules_{};
    ChassisMode mode_{ChassisMode::DISABLED};
    bool spin_permitted_{false};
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
        if (end == cursor)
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
            std::array<float, 2U * MODULES> values{};
            std::array<kinematics::ModulePosition, MODULES> modules{};
            if (parse(line + 4, values.data(), values.size()) != values.size())
            {
                std::printf("error init 需要 %zu 个数\n", values.size());
                std::fflush(stdout);
                return 1;
            }
            for (std::size_t i = 0U; i < MODULES; ++i)
            {
                modules[i] = kinematics::ModulePosition{values[2U * i], values[2U * i + 1U]};
            }
            std::printf(sil.init(modules) ? "ok %zu\n" : "error 参数无效 %zu\n", STEP_FIELDS);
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
            sil.step(input);
            sil.write();
            continue;
        }
        std::printf("error 不认识的命令\n");
        std::fflush(stdout);
        return 1;
    }
    return 0;
}

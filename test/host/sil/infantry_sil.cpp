// 步兵整车的软件在环：MuJoCo（tool/robot_model/demo_infantry.py）每 1 ms 经标准输入给一行测量与操作请求，
// 本程序跑上车要用的 C++ 逻辑，经标准输出回一行关节力矩与舵轮目标。
//
// 跑的代码：
// - 云台：gimbal::FoldPosture（折叠两态、小陀螺联锁、大小 yaw 分配与跟随窗口）→ 四个关节各一个 gimbal::AxisLoop
//   （关节空间：外挂陀螺仪未定，先用关节角闭环）+ kinematics::SerialChain 的重力前馈，折叠电机的前馈经
//   kinematics::FourBar 的传动比折算；
// - 底盘：chassis::CommandShaper（跟随、小陀螺、斜坡，按 θ 转到车体系）→ kinematics::Swerve 逆解。
//   舵向与轮速的底层闭环在 Python 里用简单 PD 代替。
//
// 协议（空格分隔的文本，一问一答）：
//   init x1 y1 x2 y2 x3 y3 x4 y4       → ok            舵轴坐标（车体系，m），顺序与 Python 的模块顺序一致
//   step <STEP_FIELDS 个数>              → <OUTPUT_FIELDS 个数>
//   reset                               → ok            仿真复位：下一拍按当时的测量重新判定折叠形态，控制律与斜坡清零
//   quit                                → 退出
// 字段顺序见下面的 StepInput、写出处。参数是仿真的初值：机构范围待设计者核对，增益在仿真里整定。
#include "chassis/command_shaper.hpp"
#include "gimbal/axis_loop.hpp"
#include "gimbal/fold_posture.hpp"
#include "lib/kinematics/swerve.hpp"
#include "unit/kinematics/infantry_gimbal_model.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace
{

using gimbal::FoldPosture;
using topics::command::ChassisMode;

constexpr float DT{0.001F};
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
struct JointSpec
{
    gimbal::AxisLoop::Parameters loop;
    float torque_limit; // 关节侧，N·m
};

const std::array<JointSpec, JOINTS> &joint_specs()
{
    static const std::array<JointSpec, JOINTS> specs{{
        // 大 yaw：带着整个上装
        {{{25.0F, 0.0F, 0.0F, 12.0F}, {3.0F, 30.0F, 1.5F, J4310_PEAK_NEWTON_METER}}, J4310_PEAK_NEWTON_METER},
        // 小 yaw
        {{{40.0F, 0.0F, 0.0F, 15.0F}, {0.8F, 10.0F, 0.5F, J4310_PEAK_NEWTON_METER}}, J4310_PEAK_NEWTON_METER},
        // 折叠电机：负载只有曲柄，转子惯量占大头
        {{{40.0F, 0.0F, 0.0F, 8.0F}, {0.25F, 3.0F, 0.3F, J4310_PEAK_NEWTON_METER}}, J4310_PEAK_NEWTON_METER},
        // pitch（关节侧，电机经 22T:48T）
        {{{40.0F, 0.0F, 0.0F, 10.0F}, {1.2F, 15.0F, 0.8F, J4310_PEAK_NEWTON_METER * PITCH_RATIO}},
         J4310_PEAK_NEWTON_METER * PITCH_RATIO},
    }};
    return specs;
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
    float aim_pitch;    // 相对底盘平面，低头为正
    float aim_yaw_rate;
    float aim_pitch_rate;
    float vx; // 云台系，m/s
    float vy;
    float wz; // rad/s，SPIN、FREE 用
    float chassis_yaw;
    float chassis_yaw_rate;
    std::array<float, 3> gravity; // 底盘系，m/s²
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
        if (!posture_.init(posture_parameters()) || !chain_.init(infantry_gimbal::chain()))
        {
            return false;
        }
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            if (!loops_[joint].init(joint_specs()[joint].loop))
            {
                return false;
            }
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
        first_ = true;
    }

    void step(const StepInput &in)
    {
        FoldPosture::Request request{};
        request.deploy = in.deploy > 0.5F;
        request.chassis = static_cast<ChassisMode>(static_cast<int>(in.chassis_mode));
        request.yaw_rad = in.aim_yaw;
        request.pitch_rad = in.aim_pitch;
        request.yaw_rate = in.aim_yaw_rate;
        request.pitch_rate = in.aim_pitch_rate;
        FoldPosture::Measurement measurement{};
        measurement.chassis_yaw_rad = in.chassis_yaw;
        measurement.chassis_yaw_rate = in.chassis_yaw_rate;
        measurement.angle_rad = in.angle;
        measurement.rate = in.rate;

        torque_.fill(0.0F);
        if (first_)
        {
            posture_.reset(measurement);
            shaper_.reset();
        }
        if (!posture_.step(request, measurement, DT, posture_out_))
        {
            valid_ = false;
            return;
        }
        valid_ = true;
        if (first_)
        {
            for (auto &loop : loops_)
            {
                loop.reset();
            }
            first_ = false;
        }

        // 重力前馈：链的关节是 大 yaw、小 yaw、折叠、pitch；折叠电机按传动比折算
        std::array<float, JOINTS> feedforward{};
        std::array<float, JOINTS> holding{};
        const std::array<float, JOINTS> chain_q{in.angle[FoldPosture::BIG_YAW],
                                                in.angle[FoldPosture::SMALL_YAW],
                                                posture_out_.fold_rad,
                                                in.angle[FoldPosture::PITCH]};
        if (chain_.update(chain_q) &&
            chain_.holding_torque(math::Vector3{in.gravity[0], in.gravity[1], in.gravity[2]}, holding))
        {
            feedforward = holding;
            feedforward[FoldPosture::FOLD_MOTOR] = holding[2] * posture_out_.fold_ratio;
        }

        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            const FoldPosture::Target &target = posture_out_.joints[joint];
            const gimbal::AxisLoop::Output out =
                loops_[joint].update(gimbal::AxisLoop::Measurement{in.angle[joint], in.rate[joint], in.rate[joint]},
                                     gimbal::AxisLoop::Reference{target.angle_rad, target.rate, 0.0F},
                                     DT);
            const float limit = joint_specs()[joint].torque_limit;
            const float total = std::min(std::max(out.torque + feedforward[joint], -limit), limit);
            loops_[joint].apply(total - feedforward[joint]);
            torque_[joint] = total;
        }

        // 底盘：批准的模式 → 整形 → 逆解
        chassis_ = kinematics::ChassisVelocity{};
        modules_.fill(kinematics::ModuleState{0.0F, 0.0F});
        chassis::DriveInput drive{
            posture_out_.chassis, in.vx, in.vy, in.wz, posture_out_.yaw_joint_rad, posture_out_.yaw_joint_rate, 0U};
        chassis::CommandShaper::Result shaped{};
        std::array<kinematics::ModuleState, MODULES> modules{};
        if (shaper_.shape(drive, false, DT, shaped) && swerve_.inverse(shaped.command, in.steer, modules))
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
    }

    void write() const
    {
        const FoldPosture::Output &o = posture_out_;
        std::printf("%d %d %d %d %d %.7g %.7g %.7g",
                    valid_ ? 1 : 0,
                    static_cast<int>(o.fold),
                    static_cast<int>(o.stage),
                    static_cast<int>(o.chassis),
                    o.aiming ? 1 : 0,
                    static_cast<double>(o.yaw_joint_rad),
                    static_cast<double>(o.follow_bound_rad),
                    static_cast<double>(o.fold_rad));
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            std::printf(" %.7g", static_cast<double>(torque_[joint]));
        }
        for (std::size_t joint = 0U; joint < JOINTS; ++joint)
        {
            std::printf(" %.7g", static_cast<double>(o.joints[joint].angle_rad));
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
    FoldPosture posture_{};
    FoldPosture::Output posture_out_{};
    infantry_gimbal::Chain chain_{};
    std::array<gimbal::AxisLoop, JOINTS> loops_{};
    std::array<float, JOINTS> torque_{};
    chassis::CommandShaper shaper_{};
    kinematics::Swerve swerve_{};
    kinematics::ChassisVelocity chassis_{};
    std::array<kinematics::ModuleState, MODULES> modules_{};
    bool valid_{false};
    bool first_{true};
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

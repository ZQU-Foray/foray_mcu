#ifndef PARAMS_HPP
#define PARAMS_HPP

// infantry_chassis_dm_mc02（底盘节点）的参数，只含数据。
// 写法：每组参数在 constexpr lambda 里逐个字段赋值，不按位置初始化；没写的字段用结构里的默认值（没有默认值的为 0）。

#include "actuator/power_outputs.hpp"
#include "actuator/safety_gate.hpp"
#include "board_link/chassis_node.hpp"
#include "chassis/chassis.hpp"
#include "imu/imu.hpp"
#include "power_meter/power_meter.hpp"
#include "referee/referee.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace params
{

// 底盘电机组：4 个车轮（M3508 + C620，CAN1）与 4 个舵（GM6020 电流模式，CAN2），各一条总线、一个驱动。
// 两条总线的电调 ID 都从 1 开始（过滤与驱动实例按总线分开，同 ID 不冲突）。轮号从左上起逆时针：左上 1、左下 2、
// 右下 3、右上 4，车头在 1、4 号之间；电调 ID 与轮号相同，与代码里的角位顺序相同。
// GM6020 必须在 Assistant 里设成电流环，否则 DjiMotor::init() 会因为选的是电压模式的档案而失败。
inline constexpr std::array<std::uint8_t, 4> WHEEL_ESC_ID{1U, 2U, 3U, 4U};
inline constexpr std::array<std::uint8_t, 4> STEER_ESC_ID{1U, 2U, 3U, 4U};

// 车轮：M3508 换 268:17（转子直连），型号 M3508_268_17 已含 268/17，关节侧 gear_ratio=1，
// 关节的位置/速度/力矩就是真实轮侧。机械上限取手册堵转 3.69 N·m（连续额定 2.46 由转速环输出限管）。
// direction 与零位按实际装配标定；轮子按速度控制，位置从第一帧起算，不用回零。
inline constexpr std::array<device::JointMechanics, 4> WHEEL_MECHANICS = []
{
    std::array<device::JointMechanics, 4> p{};
    for (device::JointMechanics &wheel : p)
    {
        wheel.gear_ratio = 1.0F;
        wheel.command_timeout_us = 3000U;
        wheel.maximum_torque_newton_meter = 3.69F;
    }
    // 方向：2026-12-18 装车标定（车翻过来架空，舵在 0、不出力，逐个转速模式正转）。正转时轮子着地那一点
    // 应向车尾走（车向前）；左侧 1、2 号如此，右侧 3、4 号相反（左右模块镜像装），所以 3、4 号取 −1。
    // 零位：轮子按速度控制，位置从第一帧起算，不用回零。
    p[0].direction = 1; // 左上（CAN1 ID1）
    p[0].zero_offset_rad = 0.0F;
    p[1].direction = 1; // 左下（CAN1 ID2）
    p[1].zero_offset_rad = 0.0F;
    p[2].direction = -1; // 右下（CAN1 ID3）
    p[2].zero_offset_rad = 0.0F;
    p[3].direction = -1; // 右上（CAN1 ID4）
    p[3].zero_offset_rad = 0.0F;
    return p;
}();

// 舵：GM6020 直驱（外接减速比写在 gear_ratio，现在按 1），单圈绝对；zero_offset_rad 是舵中位，
// 装机构后逐个标定一次写在这里（行程 < 一圈时上电即绝对，不需要回零）。机械上限 0 = 用电气能力 2.223 N·m。
inline constexpr std::array<device::JointMechanics, 4> STEER_MECHANICS = []
{
    std::array<device::JointMechanics, 4> p{};
    for (device::JointMechanics &steer : p)
    {
        steer.gear_ratio = 1.0F;
        steer.command_timeout_us = 3000U;
        steer.maximum_torque_newton_meter = 0.0F;
    }
    // 方向与舵中位，2026-12-18 装车标定（车翻过来、舵不出力，手转）：
    // - 方向：6020 输出轴朝下装，从车顶看逆时针转舵（舵角正向）时编码器读数变小，四个都是 −1；
    // - 中位：直尺靠在同侧前后两轮的端面上、与车架平行，每个舵对齐两遍，各读 2 s 单圈原始角取平均。
    //   两遍相差最多 0.44°（10 格），这里填两遍的平均。
    p[0].direction = -1; // 左上（CAN2 ID1）
    p[0].zero_offset_rad = 0.75894F;
    p[1].direction = -1; // 左下（CAN2 ID2）
    p[1].zero_offset_rad = 4.93024F;
    p[2].direction = -1; // 右下（CAN2 ID3）
    p[2].zero_offset_rad = 3.90925F;
    p[3].direction = -1; // 右上（CAN2 ID4）
    p[3].zero_offset_rad = 0.75031F;
    return p;
}();

// 每关节一组参数（0–3 车轮、4–7 舵），全部是关节（轮侧/舵侧）单位。
// - 车轮速度环沿用台架整定值 0.5/2.5（Ti=0.2 s）、积分限 0.3、输出限 2.46（连续额定）；总限 3.69（堵转）。
//   台架是空载，上负载后要复调；0.2 rad/s 以下由静摩擦支配，底盘层要限制最小轮速。
// - 舵位置环 8/0.2、输出限 5 rad/s；速度环 0.03/0.15、积分限 0.6、输出限 1.0 N·m；总限 2.0（电气 2.223）。
//   都是台架空轴整定值，装到舵向机构后复核。
inline constexpr chassis::SwerveChassis::Parameters CHASSIS = []
{
    using Chassis = chassis::SwerveChassis;
    Chassis::Parameters p{};

    Chassis::Gains wheel_speed{};
    wheel_speed.kp = 0.5F;
    wheel_speed.ki = 2.5F;
    // 积分限幅要盖得住传动损耗：架空辨识在 5 rad/s 附近约 1 N·m，0.3 N·m 时落地车速只有请求的一半到七成（仿真）
    wheel_speed.integral_limit = 1.5F;
    wheel_speed.output_limit = 2.46F;
    Chassis::Gains wheel_position{};
    wheel_position.kp = 8.0F;
    wheel_position.kd = 0.5F;
    wheel_position.output_limit = 10.0F;
    Chassis::Gains steer_speed{};
    steer_speed.kp = 0.03F;
    steer_speed.ki = 0.15F;
    steer_speed.integral_limit = 0.6F;
    steer_speed.output_limit = 1.0F;
    Chassis::Gains steer_position{};
    steer_position.kp = 8.0F;
    steer_position.kd = 0.2F;
    steer_position.output_limit = 5.0F;

    for (std::size_t wheel = 0U; wheel < Chassis::WHEEL_COUNT; ++wheel)
    {
        p.tunable.speed[wheel] = wheel_speed;
        p.tunable.position[wheel] = wheel_position;
        p.maximum_torque_newton_meter[wheel] = 3.69F;
        p.maximum_speed_rad_per_second[wheel] = 30.0F;
    }
    for (std::size_t steer = Chassis::WHEEL_COUNT; steer < Chassis::JOINT_COUNT; ++steer)
    {
        p.tunable.speed[steer] = steer_speed;
        p.tunable.position[steer] = steer_position;
        p.maximum_torque_newton_meter[steer] = 2.0F;
        p.maximum_speed_rad_per_second[steer] = 30.0F;
    }
    p.tunable.default_dt_seconds = 0.001F;
    p.manual_lease_us = 300000U; // 调试器手动指令 300 ms 没续租（sequence 没加 1）就作废

    // 轮"力矩前馈 + 一阶 LADRC"：b₀ 先取架空辨识的 310（J 0.0031–0.0033 kg·m²），落地后偏软、不失稳；
    // 整车模型估的落地等效惯量约 0.0197 kg·m²（b₀ ≈ 51，m 21.76 kg、r 0.055 m），落地实测 m 后改，
    // 架空台架上不要用落地值（增益大几倍会振荡）。架空辨识里 Fc 与 B 分不开，前馈先取 0、交给 ESO。
    // S2 时修正量的下限 c₀ 取速度环输出上限，LADRC 就是主控制器。默认仍用 PID，调试器把 wheel[i].law 写 1 即切过去。
    chassis::WheelLadrc wheel_ladrc{};
    wheel_ladrc.law = static_cast<std::uint32_t>(chassis::WheelLaw::PID);
    wheel_ladrc.input_gain = 310.0F;
    wheel_ladrc.observer_bandwidth = 200.0F; // 100 时架空的黏性（B·b₀ ≈ 62 rad/s）收敛慢
    wheel_ladrc.control_bandwidth = 20.0F;
    wheel_ladrc.compensation_gain = 1.0F;
    wheel_ladrc.correction_floor = 2.46F;
    wheel_ladrc.correction_ratio = 0.3F;
    wheel_ladrc.viscous_newton_meter_second = 0.0F;
    wheel_ladrc.friction_newton_meter = 0.0F;
    wheel_ladrc.friction_speed = 0.5F;
    for (chassis::WheelLadrc &wheel : p.tunable.wheel)
    {
        wheel = wheel_ladrc;
    }

    // 舵向二阶 LADRC：b₀ = 1/J 取 2026-12-18 架空辨识（J 0.00092–0.00101 kg·m²），ω₀、ω_c 是初值；
    // F̂c 取架空辨识库仑摩擦的下限，落地要重测。默认用 LADRC（PID 落地后跟不上转向），
    // 还没有上板：先架空做阶跃，不对就用调试器把 steer[i].law 写 0 切回 PID。
    chassis::SteerLadrc steer_ladrc{};
    steer_ladrc.law = static_cast<std::uint32_t>(chassis::SteerLaw::LADRC);
    steer_ladrc.input_gain = 1000.0F;
    steer_ladrc.observer_bandwidth = 200.0F;
    steer_ladrc.control_bandwidth = 40.0F;
    steer_ladrc.compensation_gain = 1.0F; // 小于 1 时留 (1 − k_c)·f̂/ω_c² 的稳态误差
    steer_ladrc.compensation_limit = 0.8F;
    steer_ladrc.friction_newton_meter = 0.11F;
    steer_ladrc.friction_speed = 0.5F;
    for (chassis::SteerLadrc &steer : p.tunable.steer)
    {
        steer = steer_ladrc;
    }

    // 整车：模块坐标（舵轴）与轮半径取整车模型的 CAD 值（tool/robot_model/infantry/report.md §1），
    // 轮半径是包胶外径，落地后按直线跑距离复核；速度、加速度先按落地低速给，S2 上板逐步放开。
    p.tunable.drive.modules[0] = {0.201F, 0.201F};   // 左上：x、y（m，车体系）
    p.tunable.drive.modules[1] = {-0.201F, 0.201F};  // 左下
    p.tunable.drive.modules[2] = {-0.201F, -0.201F}; // 右下
    p.tunable.drive.modules[3] = {0.201F, -0.201F};  // 右上
    p.tunable.drive.wheel_radius_m = 0.055F;
    p.tunable.drive.maximum_wheel_speed_mps = 1.50F; // ≤ 0.06 × 30 = 1.8
    p.tunable.drive.standstill_speed_mps = 0.02F;
    p.tunable.drive.maximum_speed_mps = 0.50F; // 落地低速
    p.tunable.drive.maximum_rate_rad_per_second = 2.0F;
    p.tunable.drive.acceleration_mps2 = 1.0F;
    p.tunable.drive.angular_acceleration_rad_per_second2 = 4.0F;
    p.tunable.drive.follow_kp = 4.0F;
    p.tunable.drive.follow_kd = 0.2F;
    p.tunable.drive.extrapolation_limit_us = 10000U;

    // 整车模式关着（enabled = 0）：S1 标定完之前只用手动模式
    p.tunable.vehicle.enabled = 0U;
    p.tunable.vehicle.align_tolerance_rad = 0.10F;
    p.tunable.vehicle.steer_rate_feedforward = 1.0F;
    p.tunable.vehicle.command_timeout_us = 30000U;
    // 云台在转时舵的目标一直变，可能一直对不上位：0.3 s 后直接进 RUN（轮速按 cos 舵误差缩）
    p.tunable.vehicle.align_timeout_us = 300000U;
    return p;
}();

// 底盘板的 IMU 加热与零偏标定照云台板（同一块板、同一个 Flash 扇区）。底盘板的扇区里还没有零偏记录，
// 上电走快窗口（BiasSource::QUICK），这是正常的；温度模型等底盘节点真用上 yaw 的时候再补。
inline constexpr device::Bmi088Heater::Config HEATER = []
{
    device::Bmi088Heater::Config p{};
    p.model.gain_c_per_permille = 0.967F;
    p.model.zone_time_constant_s = 15.5F;
    p.model.sensor_time_constant_s = 0.95F;
    return p;
}();

// IMU 的安装方向（底盘系：x 车头、y 左、z 上）：板子倒装（元件面朝下），2026-12-20 用 tool/debug/imu_mount_probe.py
// 实测（静止、车头压低、左转三段）：BMI088 的 x 指向车头、y 指向右、z 朝下，即底盘 x = 传感器 x，
// y = −传感器 y，z = −传感器 z。零偏与其余参数照云台。
inline constexpr imu::Imu::Parameters IMU = []
{
    imu::Imu::Parameters p{};
    p.driver.gyro_bandwidth = device::Bmi088Gyro::Bandwidth::ODR_2000_HZ_532_HZ;
    p.mounting.source = {0U, 1U, 2U};
    p.mounting.sign = {1, -1, -1};
    p.publish_period_us = 1000U;
    p.heater_target_celsius = 50.0F;
    p.calibrated_bias_uncertainty_rad_per_sec = 0.0F; // 保留 VQF 现有协方差
    p.rest_threshold_gyr_rad_per_sec = 0.35F;
    p.bias_clip_rad_per_sec = 0.05F;
    return p;
}();

// 电流计分电板（USART1，115200）：每个轮用分电板的哪一路，0xFF = 未接。
// 分电板的路与轮号倒序（硬件设计所限）：1 号轮（左上）接电流计 4（第 3 路），2 号接 3，3 号接 2，4 号接 1。
inline constexpr power_meter::PowerMeter::Parameters POWER_METER = []
{
    power_meter::PowerMeter::Parameters p{};
    p.channel_of_wheel = {3U, 2U, 1U, 0U}; // 左上、左下、右下、右上 → 电流计 4、3、2、1
    return p;
}();

inline constexpr actuator::PowerOutputs::Parameters POWER_OUTPUTS = []
{
    actuator::PowerOutputs::Parameters p{};
    p.on = true;
    return p;
}();

// 裁判系统常规链路（115200，先只收）：底盘节点的低频信息，供功率/热量与以后的 HUD 使用。
inline constexpr referee::Referee::Parameters REFEREE = []
{
    referee::Referee::Parameters p{};
    p.robot_id = 0U; // 从 0x0201 学
    p.heat_per_shot_17mm = 10U;
    p.link_timeout_us = 500000U;
    return p;
}();

// 板间链路（USART2 RS485，底盘应答）：50 ms 没有有效指令判离线（只是报告，停车靠安全门）；
// chassis.state 20 ms 没更新（底盘任务 1 kHz 发布）就按默认状态应答
inline constexpr board_link::ChassisNode::Parameters BOARD_LINK = []
{
    board_link::ChassisNode::Parameters p{};
    p.link.offline_timeout_us = 50000U;
    p.state_timeout_us = 20000U;
    return p;
}();

// 安全门：板间链路每收到一帧有效指令（2 ms 一帧）发布一次 safety.stop，50 ms 收不到就锁住
inline constexpr actuator::SafetyGate::Parameters SAFETY = []
{
    actuator::SafetyGate::Parameters p{};
    p.stop_timeout_us = 50000U;
    return p;
}();

} // namespace params

#endif // PARAMS_HPP

#ifndef PARAMS_HPP
#define PARAMS_HPP

#include "actuator/power_outputs.hpp"
#include "actuator/safety_gate.hpp"
#include "board_link/chassis_node.hpp"
#include "chassis/chassis.hpp"
#include "imu/imu.hpp"
#include "power_meter/power_meter.hpp"
#include "referee/referee.hpp"

#include <array>
#include <cstdint>

namespace params
{

// 底盘电机组：4 个车轮（M3508 + C620，CAN1）与 4 个舵（GM6020 电流模式，CAN2），各一条总线、一个驱动。
// 两条总线的电调 ID 都从 1 开始（过滤与驱动实例按总线分开，同 ID 不冲突）；角位按 左上、左下、右下、右上（逆时针）。
// GM6020 必须在 Assistant 里设成电流环，否则 DjiMotor::init() 会因为选的是电压模式的档案而失败。
inline constexpr std::array<std::uint8_t, 4> WHEEL_ESC_ID{1U, 2U, 3U, 4U};
inline constexpr std::array<std::uint8_t, 4> STEER_ESC_ID{1U, 2U, 3U, 4U};

// 车轮：M3508 换 268:17（转子直连），型号 M3508_268_17 已含 268/17，关节侧 gear_ratio=1，
// 关节的位置/速度/力矩就是真实轮侧。机械上限取手册堵转 3.69 N·m（连续额定 2.46 由转速环输出限管）。
// direction 与零位按实际装配标定；轮子按速度控制，位置从第一帧起算，不用回零。
inline constexpr std::array<device::JointMechanics, 4> WHEEL_MECHANICS{{
    {1, 1.0F, 0.0F, 3000U, 3.69F}, // 左上（CAN1 ID1）
    {1, 1.0F, 0.0F, 3000U, 3.69F}, // 左下（CAN1 ID2）
    {1, 1.0F, 0.0F, 3000U, 3.69F}, // 右下（CAN1 ID3）
    {1, 1.0F, 0.0F, 3000U, 3.69F}, // 右上（CAN1 ID4）
}};

// 舵：GM6020 直驱（外接减速比写在 gear_ratio，现在按 1），单圈绝对；zero_offset_rad 是舵中位，
// 装机构后逐个标定一次写在这里（行程 < 一圈时上电即绝对，不需要回零）。机械上限 0 = 用电气能力 2.223 N·m。
inline constexpr std::array<device::JointMechanics, 4> STEER_MECHANICS{{
    {1, 1.0F, 0.0F, 3000U}, // 左上（CAN2 ID1）
    {1, 1.0F, 0.0F, 3000U}, // 左下（CAN2 ID2）
    {1, 1.0F, 0.0F, 3000U}, // 右下（CAN2 ID3）
    {1, 1.0F, 0.0F, 3000U}, // 右上（CAN2 ID4）
}};

// 每关节一组参数（0–3 车轮、4–7 舵），全部是关节（轮侧/舵侧）单位。
// - 车轮速度环沿用台架整定值 0.5/2.5（Ti=0.2 s）、积分限 0.3、输出限 2.46（连续额定）；总限 3.69（堵转）。
//   台架是空载，上负载后要复调；0.2 rad/s 以下由静摩擦支配，底盘层要限制最小轮速。
// - 舵位置环 8/0.2、输出限 5 rad/s；速度环 0.03/0.15、积分限 0.6、输出限 1.0 N·m；总限 2.0（电气 2.223）。
//   都是台架空轴整定值，装到舵向机构后复核。
inline constexpr chassis::Chassis::Parameters CHASSIS{
    {{{0.5F, 2.5F, 0.0F, 0.3F, 2.46F},
      {0.5F, 2.5F, 0.0F, 0.3F, 2.46F},
      {0.5F, 2.5F, 0.0F, 0.3F, 2.46F},
      {0.5F, 2.5F, 0.0F, 0.3F, 2.46F},
      {0.03F, 0.15F, 0.0F, 0.6F, 1.0F},
      {0.03F, 0.15F, 0.0F, 0.6F, 1.0F},
      {0.03F, 0.15F, 0.0F, 0.6F, 1.0F},
      {0.03F, 0.15F, 0.0F, 0.6F, 1.0F}}},
    {{{8.0F, 0.0F, 0.5F, 0.0F, 10.0F},
      {8.0F, 0.0F, 0.5F, 0.0F, 10.0F},
      {8.0F, 0.0F, 0.5F, 0.0F, 10.0F},
      {8.0F, 0.0F, 0.5F, 0.0F, 10.0F},
      {8.0F, 0.0F, 0.2F, 0.0F, 5.0F},
      {8.0F, 0.0F, 0.2F, 0.0F, 5.0F},
      {8.0F, 0.0F, 0.2F, 0.0F, 5.0F},
      {8.0F, 0.0F, 0.2F, 0.0F, 5.0F}}},
    {3.69F, 3.69F, 3.69F, 3.69F, 2.0F, 2.0F, 2.0F, 2.0F},
    {30.0F, 30.0F, 30.0F, 30.0F, 30.0F, 30.0F, 30.0F, 30.0F},
    0.001F,
    // 整车：模块坐标、轮半径是占位，S1 实测后改；速度、加速度先按落地低速给，S2 上板逐步放开。
    chassis::Drive::Parameters{
        {{{0.20F, 0.20F}, {-0.20F, 0.20F}, {-0.20F, -0.20F}, {0.20F, -0.20F}}}, // 左上、左下、右下、右上
        0.060F,                                                                 // wheel_radius_m
        1.50F,  // maximum_wheel_speed_mps：≤ 0.06 × 30 = 1.8
        0.02F,  // standstill_speed_mps
        0.50F,  // maximum_speed_mps：落地低速
        2.0F,   // maximum_rate_rad_per_second
        1.0F,   // acceleration_mps2
        4.0F,   // angular_acceleration_rad_per_second2
        4.0F,   // follow_kp
        0.2F,   // follow_kd
        10000U, // extrapolation_limit_us
    },
    // enabled = 0：S1 标定完之前整车模式关着，手动模式照常可用
    chassis::Chassis::VehicleParameters{0U, 0.10F, 1.0F, 30000U},
};

// 底盘板的 IMU 加热与零偏标定照云台板（同一块板、同一个 Flash 扇区）。底盘板的扇区里还没有零偏记录，
// 上电走快窗口（BiasSource::QUICK），这是正常的；温度模型等底盘节点真用上 yaw 的时候再补。
inline constexpr device::Bmi088Heater::Config HEATER{control::HeaterControl::Model{0.967F, 15.5F, 0.95F}};

// IMU 的安装方向：占位，按 S1 记下的板子朝向改，S2 上板核对。零偏与其余参数照云台。
inline constexpr imu::Imu::Parameters IMU{
    device::Bmi088::Config{device::Bmi088Gyro::Bandwidth::ODR_2000_HZ_532_HZ},
    estimate::AxisMapping{{0U, 1U, 2U}, {1, 1, 1}},
    1000U,
    50.0F,
    estimate::GyroBiasCalibration::Config{},
    imu::power_on_calibration(),
    estimate::BiasStore::Config{},
    0.0F,
    0.35F,
    0.05F,
};

// 电流计分电板（USART1，115200）：每个轮用分电板的哪一路，0xFF = 未接。
// 现在按 M1–M4 顺序占位；实际接线（目前 3508 在 M3）确定后只改这里。
inline constexpr power_meter::PowerMeter::Parameters POWER_METER{
    {0U, 1U, 2U, 3U},
};

inline constexpr actuator::PowerOutputs::Parameters POWER_OUTPUTS{true};

// 裁判系统常规链路（115200，先只收）：底盘节点的低频信息，供功率/热量与以后的 HUD 使用。
inline constexpr referee::Referee::Parameters REFEREE{
    0U,
    10U,
    500000U,
};

// 板间链路（USART2 RS485，底盘应答）：50 ms 没有有效指令判离线（只是报告，停车靠安全门）；
// chassis.state 20 ms 没更新（底盘任务 1 kHz 发布）就按默认状态应答
inline constexpr board_link::ChassisNode::Parameters BOARD_LINK{
    board_link::ChassisEnd::Parameters{50000U},
    20000U, // state_timeout_us
};

// 安全门：板间链路每收到一帧有效指令（2 ms 一帧）发布一次 safety.stop，50 ms 收不到就锁住
inline constexpr actuator::SafetyGate::Parameters SAFETY{50000U};

} // namespace params

#endif // PARAMS_HPP

#ifndef PARAMS_HPP
#define PARAMS_HPP

#include "actuator/power_outputs.hpp"
#include "motor_bench/motor_bench.hpp"
#include "referee/referee.hpp"

#include <cstdint>

namespace params
{

// 台架上的两台电机：M3508（C620）在 CAN1、GM6020（电流模式）在 CAN2，各自一条总线、一个驱动。
// GM6020 必须在 Assistant 里设成电流环，否则 DjiMotor::init() 会因为选的是电压模式的档案而失败。
inline constexpr std::uint16_t M3508_ESC_ID{2U};
inline constexpr std::uint16_t GM6020_ESC_ID{1U};

// 机构：台架直连，方向 +1、无外接减速、零点 0；大疆电调没有使能命令，指令超时 3 ms。
// M3508 换 268:17 后，型号 M3508_268_17 里已经含了 268/17；关节侧不再乘，gear_ratio=1。
// 输出轴 Kt 0.2463 N·m/A、最大 4.926 N·m；Joint 的位置/速度/力矩就是真实轮侧。
inline constexpr device::JointMechanics M3508_MECHANICS{1, 1.0F, 0.0F, 3000U};
// GM6020 直连：轮侧=电机侧；当前台架只接 M3508，GM6020 的参数以后再单独整定。
inline constexpr device::JointMechanics GM6020_MECHANICS{1, 1.0F, 0.0F, 3000U};

// 两轴共用一组参数。轮电机只做速度环；起步值只求稳，上板用 EmberProbe 改 tuning_ 再抄回来：
// - 转速环 PI：轮侧 kp 1、ki 0.5（100/10、5/1 在 0.5 rad/s 都饱和振荡；1/0.5 稳定，实测 0.5–0.8）；
// - 位置环 P + D（kd 0.5）：留给舵向/台架，轮电机不用；
// - M3508_268_17 输出轴最大 4.926 N·m，台架限 4.9；GM6020 轴最大 2.223 N·m，由驱动自己钳位。
inline constexpr motor_bench::MotorBench::Parameters BENCH{
    motor_bench::MotorBench::Gains{1.0F, 0.5F, 0.0F, 1.0F, 4.9F},
    motor_bench::MotorBench::Gains{8.0F, 0.0F, 0.5F, 0.0F, 10.0F},
    4.9F,
    30.0F,
    0.001F,
};

inline constexpr actuator::PowerOutputs::Parameters POWER_OUTPUTS{true};

// 裁判系统常规链路（115200，先只收）：底盘节点的低频信息，供功率/热量与以后的 HUD 使用。
inline constexpr referee::Referee::Parameters REFEREE{
    0U,
    10U,
    500000U,
};

} // namespace params

#endif // PARAMS_HPP

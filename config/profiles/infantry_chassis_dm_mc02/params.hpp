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
inline constexpr device::JointMechanics M3508_MECHANICS{1, 1.0F, 0.0F, 3000U};
inline constexpr device::JointMechanics GM6020_MECHANICS{1, 1.0F, 0.0F, 3000U};

// 两轴共用一组参数。起步值只求稳，上板用 EmberProbe 改 tuning_ 再抄回来：
// - 转速环纯 P（ki 0）：判断方向与量级用；稳定后可加积分；
// - 位置环 P + D（kd 0.5）：D 抑制冲过头；积分先不加；
// - 总力矩 2 N·m 低于 GM6020 的 2.223 N·m，也低于 M3508 的 6 N·m；转速上限 30 rad/s。
inline constexpr motor_bench::MotorBench::Parameters BENCH{
    motor_bench::MotorBench::Gains{0.5F, 0.0F, 0.0F, 0.0F, 2.0F},
    motor_bench::MotorBench::Gains{8.0F, 0.0F, 0.5F, 0.0F, 10.0F},
    2.0F,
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

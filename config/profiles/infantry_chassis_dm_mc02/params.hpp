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
inline constexpr std::uint16_t GM6020_ESC_ID{2U};

// 机构：台架直连，方向 +1、无外接减速、零点 0；大疆电调没有使能命令，指令超时 3 ms。
// M3508 换 268:17 后，型号 M3508_268_17 里已经含了 268/17；关节侧不再乘，gear_ratio=1。
// 输出轴 Kt 0.2463 N·m/A、电气最大 4.926 N·m；机械上限取手册堵转 3.69 N·m（连续额定 2.46 由总限/转速环输出限管）。
// Joint 的位置/速度/力矩就是真实轮侧。
inline constexpr device::JointMechanics M3508_MECHANICS{1, 1.0F, 0.0F, 3000U, 3.69F};
// GM6020 直连：轮侧=电机侧，机械上限不额外限制（电气能力 2.223 N·m 由型号给出）。
// 编码器单圈绝对：zero_offset_rad 标定一次写在这里，之后每次上电的关节角就是对的（行程 < 一圈时无歧义）。
inline constexpr device::JointMechanics GM6020_MECHANICS{1, 1.0F, 0.0F, 3000U};

// 每轴一组参数（两轴的电机、传动和负载不同）。
// 轴 0（M3508 + 268:17，轮侧）：只做速度环；2026-11-27 台架扫速整定（0.2–20 rad/s，每组 5 ms × 60 点）：
// - 转速环 PI：kp 0.5、ki 2.5（Ti=0.2 s，与旧底盘、云台角速度环同一量级），积分限 0.3 N·m、输出限 2.46 N·m（连续额定）；
//   kp 1、ki 0.5 的均值跟踪与此相同，但 kp 减半后力矩抖动小一半；ki 0.5→2.5 把 0.5 rad/s 的均值从 0.43 拉回 0.49；
//   kp≥1 时 100/10、5/1 都会在低速饱和振荡；现在这套 0.5–20 rad/s 的均值误差 ≤4%；
// - 0.2 rad/s 以下由静摩擦（轮侧 >0.18 N·m）支配：均值偏高约 20%、纹波约 160%，当前不追求；
// - 残余 0.2–0.35 rad/s 的 ~35 Hz 纹波来自电调电流环/传动（kp 减半幅值不变），速度环消不掉；
// - 力矩上限按厂家手册 V1.2：减速箱连续额定 2.46 N·m（10 A）、堵转 3.69 N·m（15 A），超过额定可能断齿；
//   总限取 3.69（只给力矩模式短时标定用），转速环输出限取连续值 2.46；20 A 满量程的 4.93 是电气外推，不用。
// 轴 1（GM6020 直驱，单圈绝对，2026-11-27 台架整定，1 kHz 录制）：
// - 转速环 kp 0.03、ki 0.15（Ti=0.2 s）、积分限 0.6 N·m、输出限 1.0 N·m：扫速 2 rad/s 以上均值误差 ≤0.3%
//   （0.5 / 1 rad/s 为 +9.5% / −9.8%）；std 0.31–0.85 rad/s，5 rad/s 最大（0→5 阶跃后是 0.84↔4.82 的 ~30–50 Hz 极限环）；
//   纹波来自 1 rpm 速度字量化与齿槽，P+I 消不掉；决定不加低通（2026-11-27）：舵向主要用位置环，滤波的相位滞后不划算。
//   kp 0.2 会打满 ±2 N·m 的极限环（转子惯量比 3508 的反射惯量小两个量级），起步别超过 0.05。
// - 位置环 P + D：kp 8、kd 0.2、输出限 5 rad/s；kp 2 时 0.04 rad 的残差要靠摩擦慢慢爬（3 s 才收敛一半），
//   kp 8 时 ±0.5 rad 阶跃稳态误差 <0.001 rad、保持力矩 0.01–0.07 N·m。
// - 总限 1.5 N·m（电气上限 2.223，台架不需要打满）；速度上限 30 rad/s。
inline constexpr motor_bench::MotorBench::Parameters BENCH{
    {{{0.5F, 2.5F, 0.0F, 0.3F, 2.46F}, {0.03F, 0.15F, 0.0F, 0.6F, 1.0F}}},
    {{{8.0F, 0.0F, 0.5F, 0.0F, 10.0F}, {8.0F, 0.0F, 0.2F, 0.0F, 5.0F}}},
    {3.69F, 1.5F},
    {30.0F, 30.0F},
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

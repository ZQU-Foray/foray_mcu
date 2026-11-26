#ifndef PARAMS_HPP
#define PARAMS_HPP

// referee_dm_mc02 的参数（只含数据，规则 4）。

#include "actuator/power_outputs.hpp"
#include "imu/imu.hpp"
#include "pc_link/pc_link.hpp"
#include "referee/referee.hpp"

namespace params
{

// 板上电源输出：上电打开（24 V 电机电源与 5 V 外设电源）。本 profile 不接电机，5 V 仍要打开
inline constexpr actuator::PowerOutputs::Parameters POWER_OUTPUTS{true};

// BMI088 加热：DM-MC02 的热模型（与 bringup 相同）。加热要接 24 V（XT30）
inline constexpr device::Bmi088Heater::Config HEATER{control::HeaterControl::Model{0.967F, 15.5F, 0.95F}};

// IMU：
// - 陀螺 2000 Hz / 532 Hz；imu.attitude 最多 1 kHz；加热到 50 ℃，零偏标定在 50 ℃ 上做；
// - 安装方向：云台系 x 沿枪管 / 相机光轴向前、y 向左、z 向上。板子跟着 pitch 转，但水平转了 90°，
//   BMI088 的 x 指向云台左、y 指向后、z 朝上（2026-11-06 实测），所以云台系 x = −y、y = x、z = z；
//   与 infantry_dm_mc02 相同，装法变了两处一起改（estimate::AxisMapping：云台系每个轴取传感器的哪个轴、什么符号）；
// - 零偏分两段：上电先用 power_on_calibration 的 0.5 s 静止窗口（不等温度，约 1 s 内进 READY），
//   精确标定在恒温稳定 20 s、静止窗口 5 s，累计 20 s 没有合格窗口就放弃（旧板实测参数），后台完成；
// - 标定结果交给 VQF 时**不重置协方差**（0）：保留 VQF 的静止零偏更新，让它继续跟踪残余/温度漂移；
// - VQF 静止门限按 2026-11-03 本板实测：60 s 静止三轴偏差 norm RMS 6.2 °/s、最大 19.3 °/s。
//   默认 2 °/s 时有 95.4% 的样本超门限，rest 永不触发；0.35 rad/s（20.1 °/s）覆盖实测最大值，
//   bias_clip 0.05 rad/s（2.9 °/s）大于本板各轴零偏。
inline constexpr imu::Imu::Parameters IMU{
    device::Bmi088::Config{device::Bmi088Gyro::Bandwidth::ODR_2000_HZ_532_HZ},
    estimate::AxisMapping{{1U, 0U, 2U}, {-1, 1, 1}},
    1000U,
    50.0F,
    estimate::GyroBiasCalibration::Config{},
    imu::power_on_calibration(),
    estimate::BiasStore::Config{},
    0.0F,
    0.35F,
    0.05F,
};

// 上位机链路（RoboLink v0.2）：固件版本 0.1.0；心跳 20 ms、状态 200 Hz、诊断尾部 1 s、判活 500 ms、
// 每轮最多处理 8 帧；每轮最多读 8 次 USB（512 B）
inline constexpr pc_link::PcLink::Parameters PC_LINK{
    robolink::Session::Config{{0U, 1U, 0U}, 0U, 0U, 20U, 5000U, 1000000U, 500000U, 8U},
    8U,
};

// 裁判系统常规链路（115200，只收）：
// - robot_id 先填 0，从 0x0201 学；要固定时按附录二填（红方 3/4/5 号、蓝方 103/104/105）；
// - heat_per_shot_17mm 是规则常数（2027 规则手册），暂按 10；只用于"还能打几发"的派生量；
// - 500 ms 收不到帧就当链路断了（link.connected = false）。
inline constexpr referee::Referee::Parameters REFEREE{
    0U,
    10U,
    500000U,
};

} // namespace params

#endif // PARAMS_HPP

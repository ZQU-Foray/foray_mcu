#ifndef PARAMS_HPP
#define PARAMS_HPP

// bringup_dm_mc02 的参数，只含数据。
// 写法：每组参数在 constexpr lambda 里逐个字段赋值，不按位置初始化；没写的字段用结构里的默认值（没有默认值的为 0）。

#include "actuator/power_outputs.hpp"
#include "bringup/dm_check.hpp"
#include "bringup/flash_check.hpp"
#include "bringup/imu_check.hpp"
#include "bringup/indicator.hpp"
#include "bringup/link_check.hpp"
#include "bringup/monitor.hpp"
#include "bringup/usb_report.hpp"

namespace params
{

// 心跳从发布到被监视任务读到的延迟上限：监视任务的优先级更高，正常应在几十 µs 内
inline constexpr bringup::Monitor::Config MONITOR = []
{
    bringup::Monitor::Config p{};
    p.latency_limit_us = 100U;
    return p;
}();

// IMU：陀螺 2000 Hz / 532 Hz；板载 BMI088 的坐标系与 DM-MC02 板面一致（安装方向按整车再定）；
// bringup.imu 最多 1 kHz；中断发布到 IMU 任务读到的延迟上限 200 µs；加热到 50 ℃（与原固件相同）
inline constexpr bringup::ImuCheck::Parameters IMU = []
{
    bringup::ImuCheck::Parameters p{};
    p.driver.gyro_bandwidth = device::Bmi088Gyro::Bandwidth::ODR_2000_HZ_532_HZ;
    p.mounting = estimate::IDENTITY_AXIS_MAPPING;
    p.publish_period_us = 1000U;
    p.latency_limit_us = 200U;
    p.heater_target_celsius = 50.0F;
    return p;
}();

// BMI088 加热：DM-MC02 的热模型，2026-11-01 接 24 V 实测辨识——
// 每 1‰ 占空比稳态高出环境 0.967 ℃；被加热区时间常数 15.5 s；传感器滞后 0.95 s。控制参数用默认值。
inline constexpr device::Bmi088Heater::Config HEATER = []
{
    device::Bmi088Heater::Config p{};
    p.model.gain_c_per_permille = 0.967F;
    p.model.zone_time_constant_s = 15.5F;
    p.model.sensor_time_constant_s = 0.95F;
    return p;
}();

// 外部 Flash 自检：写 64 条 32 B（2 KB），域是 64 KB 的 NVS_TEST
inline constexpr bringup::FlashCheck::Parameters FLASH_CHECK{64U};

// 上电打开板上两路 24 V 输出：接在上面的电机（GM6020、DM-J4310）随之上电
inline constexpr actuator::PowerOutputs::Parameters POWER_OUTPUTS = []
{
    actuator::PowerOutputs::Parameters p{};
    p.on = true;
    return p;
}();

// USB 状态行 10 Hz
inline constexpr bringup::UsbReport::Parameters USB_REPORT = []
{
    bringup::UsbReport::Parameters p{};
    p.period_us = 100000U;
    return p;
}();

// 指示：200 ms 没有新数据算停；灯亮度 32/255；上电响两声
inline constexpr bringup::Indicator::Parameters INDICATOR = []
{
    bringup::Indicator::Parameters p{};
    p.stale_after_us = 200000U;
    p.brightness = 32U;
    p.chirp = true;
    return p;
}();

// 达妙电机检查：CAN1 上 ESC_ID 1、MST_ID 0x11 的 DM-J4310，上电后跑一遍。
// 转动：力矩 1.0 N·m、Kd 1.0，稳态不超过 1 rad/s，2 s 最多 2 rad。2026-11-02 上板用 0.3 N·m 时，
// 减速箱的静摩擦（约 0.1–0.3 N·m）让电机时转时不转，所以加大力矩，同时按比例加大 Kd，限速不变。
// 电机里的通讯超时是 50 ms，停发 300 ms。
// 之后是 1 kHz 控制环基准：使能 10 s，PD 保持位置。
// 装到整车上之前把 spin 与 benchmark 改为 false，或者去掉这个检查
inline constexpr bringup::DmCheck::Parameters DM_CHECK = []
{
    bringup::DmCheck::Parameters p{};
    p.esc_id = 1U;
    p.master_id = 0x11U;
    p.spin = true;
    p.spin_torque_newton_meter = 1.0F;
    p.damping = 1.0F;
    p.verify_timeout_us = 5000000U; // 电机上电自检约 1 s
    p.idle_us = 500000U;
    p.enable_timeout_us = 200000U;
    p.zero_torque_us = 1000000U;
    p.spin_us = 2000000U;
    p.brake_us = 500000U;
    p.silence_us = 300000U;
    p.recover_timeout_us = 3000000U;
    p.benchmark = true;
    p.benchmark_us = 10000000U;
    p.hold_stiffness = 2.0F;
    p.hold_damping = 0.05F;
    p.hold_torque_limit_newton_meter = 0.5F;
    return p;
}();

// 板间 RS485 自检：发起端每 2 ms 一帧请求（与板间链路的指令周期相同）；等应答 4 ms。
// 1 Mbps 下请求、应答各 32 字节约 0.32 ms；两端的任务都是 1 ms 一轮，往返按轮次算通常 1–2 ms，
// 任务被高优先级任务推迟时更长（2026-12-03 台架实测最长 2.87 ms）。超时留出余量：迟到的应答不会和下一帧请求撞在总线上
inline constexpr bringup::LinkCheck::Parameters LINK_CHECK = []
{
    bringup::LinkCheck::Parameters p{};
    p.request_period_us = 2000U;
    p.reply_timeout_us = 4000U;
    return p;
}();

} // namespace params

#endif // PARAMS_HPP

#ifndef PARAMS_HPP
#define PARAMS_HPP

// bringup_dm_mc01 的参数，只含数据。
// 写法：每组参数在 constexpr lambda 里逐个字段赋值，不按位置初始化；没写的字段用结构里的默认值（没有默认值的为 0）。

#include "actuator/power_outputs.hpp"
#include "bringup/imu_check.hpp"
#include "bringup/indicator.hpp"
#include "bringup/link_check.hpp"
#include "bringup/monitor.hpp"

namespace params
{

// 比 DM-MC02（100 µs）宽：单精度姿态解算在这块板上的耗时还没实测，排在前面的 IMU 任务可能占住较久，裸机上还要等同一轮的其他任务
inline constexpr bringup::Monitor::Config MONITOR = []
{
    bringup::Monitor::Config p{};
    p.latency_limit_us = 1000U;
    return p;
}();

// IMU：陀螺先用 1000 Hz / 116 Hz 档，量出单精度姿态解算的耗时后再定要不要提高。
// 安装方向按芯片坐标系（这块板还没有标定）；不加热：DM-MC02 的热模型不适用于这块板
inline constexpr bringup::ImuCheck::Parameters IMU = []
{
    bringup::ImuCheck::Parameters p{};
    p.driver.gyro_bandwidth = device::Bmi088Gyro::Bandwidth::ODR_1000_HZ_116_HZ;
    p.mounting = estimate::IDENTITY_AXIS_MAPPING;
    p.publish_period_us = 1000U;
    p.latency_limit_us = 500U;
    return p;
}();

// 对外 5 V 输出保持打开（CAN 收发器、SBUS 接收机等外设）
inline constexpr actuator::PowerOutputs::Parameters POWER_OUTPUTS = []
{
    actuator::PowerOutputs::Parameters p{};
    p.on = true;
    return p;
}();

// 指示：200 ms 没有新数据算停；这块板没有 RGB 灯，只有上电响两声
inline constexpr bringup::Indicator::Parameters INDICATOR = []
{
    bringup::Indicator::Parameters p{};
    p.stale_after_us = 200000U;
    p.chirp = true;
    return p;
}();

// RS485 自检：两个口各一份，默认都是应答端；对接后用调试器把其中一个设为发起端。
// 1 Mbps 下请求、应答各 32 字节约 0.32 ms；波特率、周期与超时同 DM-MC02
inline constexpr bringup::LinkCheck::Parameters LINK_CHECK = []
{
    bringup::LinkCheck::Parameters p{};
    p.request_period_us = 2000U;
    p.reply_timeout_us = 4000U;
    return p;
}();

} // namespace params

#endif // PARAMS_HPP

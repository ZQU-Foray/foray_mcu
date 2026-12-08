// 组合根：bringup_dm_mc01（DM-MC01 上的框架验证）。
// 构造驱动与能力对象、注入板级外设对象与参数、定义任务表、实现启动入口 boot_*；不含行为。
// 能力与 bringup_dm_mc02 相同的部分直接复用；没有 USB 状态行、外部 Flash 自检与达妙电机检查。
#include "actuator/power_outputs.hpp"
#include "board.hpp"
#include "boot/boot.h"
#include "bringup/can_check.hpp"
#include "bringup/heartbeat.hpp"
#include "bringup/imu_check.hpp"
#include "bringup/indicator.hpp"
#include "bringup/link_check.hpp"
#include "bringup/monitor.hpp"
#include "bringup/sbus_check.hpp"
#include "driver/bmi088/bmi088.hpp"
#include "driver/buzzer/buzzer.hpp"
#include "hal/init.hpp"
#include "hal/os/clock.hpp"
#include "middleware/scheduler/task_runner.hpp"
#include "params.hpp"
#include "topics/bringup.hpp"

#include <array>

namespace
{

// 可选能力的编译期检查（架构 §3.1"能力分级"）：BMI088 驱动只用 SPI 异步事务
static_assert(!device::Bmi088::REQUIRES_SPI_ASYNC || board::SPI_ASYNC, "BMI088 驱动需要板支持 SPI 异步");

// ---- 驱动：板级外设对象在这里注入 ----
device::Bmi088 g_imu{board::SPI_IMU_ACCEL, board::SPI_IMU_GYRO};
device::Buzzer g_buzzer{board::PWM_BUZZER};

// ---- 能力 ----
// 对外 5 V 输出，高电平打开（port 的入口已经打开，CAN 收发器靠它供电）。加热电源 POWER_HEATER 不打开
constexpr std::array<hal::gpio::Pin *, 1> POWER_RAILS{&board::POWER_5V};
actuator::PowerOutputs g_power_outputs;
bringup::Heartbeat g_heartbeat;
bringup::Monitor g_monitor;
bringup::ImuCheck g_imu_check;
// 两路 CAN 都只收
bringup::CanCheck g_can_1{board::CAN_1};
bringup::CanCheck g_can_2{board::CAN_2};
bringup::SbusCheck g_sbus{board::UART_SBUS};
bringup::Indicator g_indicator;
// 两个 RS485 口各一份自检：对接后用调试器把其中一个设为发起端（见 bringup/link_check.hpp）
bringup::LinkCheck g_link_check_1;
bringup::LinkCheck g_link_check_2;

// 任务表里的 step：每个只调一类能力的 step(now)
void heartbeat_step(hal::os::Microseconds now)
{
    g_heartbeat.step(now);
}

void monitor_step(hal::os::Microseconds now)
{
    g_monitor.step(now);
}

void imu_step(hal::os::Microseconds now)
{
    g_imu_check.step(now);
}

void can_step(hal::os::Microseconds now)
{
    g_can_1.step(now);
    g_can_2.step(now);
}

void sbus_step(hal::os::Microseconds now)
{
    g_sbus.step(now);
}

void indicator_step(hal::os::Microseconds now)
{
    g_indicator.step(now);
}

void link_step(hal::os::Microseconds now)
{
    g_link_check_1.step(now);
    g_link_check_2.step(now);
}

// 优先级与 DM-MC02 的 bringup 一致。默认任务是 24，只调 boot_run。裸机版不用栈，优先级决定同时就绪时先跑谁
constexpr std::array<scheduler::TaskSpec, 5> TASKS{{
    {"imu", 1024U, 28U, scheduler::on_topic(topics::bringup::imu_event, 1U), {imu_step}},
    {"monitor", 256U, 26U, scheduler::on_topic(topics::bringup::heartbeat), {monitor_step}},
    {"heartbeat", 256U, 25U, scheduler::every_ms(1U), {heartbeat_step}},
    {"io", 768U, 20U, scheduler::every_ms(5U), {can_step, sbus_step, indicator_step}},
    {"link", 512U, 22U, scheduler::every_ms(1U), {link_step}},
}};

scheduler::TaskRunner<TASKS> g_runner;

} // namespace

bool boot_init(void)
{
    return hal::init() &&
           g_power_outputs.init(actuator::PowerOutputs::Config{
               POWER_RAILS.data(), POWER_RAILS.size(), hal::gpio::Level::HIGH, params::POWER_OUTPUTS}) &&
           g_heartbeat.init() && g_monitor.init(params::MONITOR) &&
           g_imu_check.init(bringup::ImuCheck::Config{
               &g_imu, nullptr, &board::IMU_ACCEL_INTERRUPT, &board::IMU_GYRO_INTERRUPT, params::IMU}) &&
           g_can_1.init() && g_can_2.init() && g_sbus.init() &&
           g_indicator.init(bringup::Indicator::Config{&g_buzzer, nullptr, params::INDICATOR}) &&
           g_link_check_1.init(bringup::LinkCheck::Config{&board::UART_RS485_1, params::LINK_CHECK}) &&
           g_link_check_2.init(bringup::LinkCheck::Config{&board::UART_RS485_2, params::LINK_CHECK}) && g_runner.init();
}

bool boot_init_rtos(void)
{
    return g_runner.start();
}

void boot_run(void)
{
    g_runner.sample_stack_health(hal::os::now_us());
}

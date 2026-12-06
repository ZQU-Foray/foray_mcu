// 组合根：bringup_dm_mc02（框架验证）。
// 构造驱动与能力对象、注入板级外设对象与参数、定义任务表、实现启动入口 boot_*；不含行为。
#include "actuator/power_outputs.hpp"
#include "board.hpp"
#include "boot/boot.h"
#include "bringup/can_check.hpp"
#include "bringup/dm_check.hpp"
#include "bringup/flash_check.hpp"
#include "bringup/heartbeat.hpp"
#include "bringup/imu_check.hpp"
#include "bringup/indicator.hpp"
#include "bringup/link_check.hpp"
#include "bringup/monitor.hpp"
#include "bringup/sbus_check.hpp"
#include "bringup/usb_report.hpp"
#include "middleware/scheduler/task_runner.hpp"
#include "driver/bmi088/bmi088.hpp"
#include "driver/bmi088/bmi088_heater.hpp"
#include "driver/buzzer/buzzer.hpp"
#include "driver/can_bus/can_bus.hpp"
#include "driver/motor/dm/dm_models.hpp"
#include "driver/motor/dm/dm_motor.hpp"
#include "driver/motor/joint.hpp"
#include "driver/ws2812/ws2812.hpp"
#include "hal/init.hpp"
#include "hal/os/clock.hpp"
#include "params.hpp"
#include "topics/bringup.hpp"

#include <array>

namespace
{

// 可选能力的编译期检查（架构 §3.1"能力分级"）：BMI088 驱动只用 SPI 异步事务
static_assert(!device::Bmi088::REQUIRES_SPI_ASYNC || board::SPI_ASYNC, "BMI088 驱动需要板支持 SPI 异步");

// ---- 驱动：板级外设对象在这里注入 ----
device::Bmi088 g_imu{board::SPI_IMU_ACCEL, board::SPI_IMU_GYRO};
device::Bmi088Heater g_heater{board::PWM_IMU_HEATER, params::HEATER};
device::Buzzer g_buzzer{board::PWM_BUZZER};
device::Ws2812 g_led{board::SPI_LED};
// CAN1：总线分发与一台 DM-J4310。关节在电机输出轴上（机构 1:1）
device::CanBus g_can_1{board::CAN_1};
device::Joint g_dm_joint;
constexpr device::DmMotor::Config dm_config()
{
    device::DmMotor::Config config{};
    config.count = 1U;
    config.motors[0] = device::DmMotor::Motor{&g_dm_joint,
                                              device::dm::DM_J4310,
                                              params::DM_CHECK.esc_id,
                                              params::DM_CHECK.master_id,
                                              device::JointMechanics{}};
    return config;
}
device::DmMotor g_dm_motor{g_can_1, dm_config()};
// 总线负载：1 kHz 下一台达妙电机每秒 2000 帧，约 27%（编译期检查）
static_assert(device::can_load_percent(device::DmMotor::frames_per_second(1U, 1000U)) <= 80U, "CAN1 在 1 kHz 下超载");

// ---- 能力 ----
// 板上电源输出，高电平打开：两路 24 V（电机）与 5 V（无线烧录器等外设）
constexpr std::array<hal::gpio::Pin *, 3> POWER_RAILS{&board::POWER_24V_0, &board::POWER_24V_1, &board::POWER_5V};
actuator::PowerOutputs g_power_outputs;
bringup::Heartbeat g_heartbeat;
bringup::Monitor g_monitor;
bringup::ImuCheck g_imu_check;
// CAN1 的接收由达妙驱动占住，收发都由达妙检查验证；CAN2、CAN3 只收
bringup::DmCheck g_dm_check;
bringup::CanCheck g_can_2{board::CAN_2};
bringup::CanCheck g_can_3{board::CAN_3};
bringup::SbusCheck g_sbus{board::UART_SBUS};
bringup::UsbReport g_usb_report{board::USB_CDC};
bringup::Indicator g_indicator;
// 板间 RS485 自检：两块板烧同一个固件，用调试器把其中一块设为发起端（见 bringup/link_check.hpp）
bringup::LinkCheck g_link_check;
// 外部 Flash 自检：启动时擦除测试区，io 任务里写 64 条再读回核对
bringup::FlashCheck g_flash_check;

// 任务表里的 step：每个只调一个能力的 step(now)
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
    g_can_2.step(now);
    g_can_3.step(now);
}

void dm_step(hal::os::Microseconds now)
{
    g_dm_check.step(now);
}

void sbus_step(hal::os::Microseconds now)
{
    g_sbus.step(now);
}

void usb_report_step(hal::os::Microseconds now)
{
    g_usb_report.step(now);
}

void indicator_step(hal::os::Microseconds now)
{
    g_indicator.step(now);
}

void link_step(hal::os::Microseconds now)
{
    g_link_check.step(now);
}

void flash_step(hal::os::Microseconds now)
{
    g_flash_check.step(now);
}

// 优先级：IMU 最高（数据就绪 2 kHz，按中断发布的 topic 触发；1 ms 超时让驱动的初始化按时间推进）；
// 读者（monitor）高于写者（heartbeat），覆盖 topic 读写竞态的情形；其余外设检查 5 ms 一轮。
// CubeMX 的默认任务是 24，只调 boot_run。达妙检查 1 ms 一轮（驱动每轮收发一次），排在最后，前四个任务的序号不变。
// 板间自检 1 ms 一轮（应答端收到请求后最多 1 ms 回），加在最后，前五个任务的序号不变。
constexpr std::array<scheduler::TaskSpec, 6> TASKS{{
    {"imu", 1024U, 28U, scheduler::on_topic(topics::bringup::imu_event, 1U), {imu_step}},
    {"monitor", 256U, 26U, scheduler::on_topic(topics::bringup::heartbeat), {monitor_step}},
    {"heartbeat", 256U, 25U, scheduler::every_ms(1U), {heartbeat_step}},
    {"io", 768U, 20U, scheduler::every_ms(5U), {can_step, sbus_step, usb_report_step, indicator_step, flash_step}},
    {"dm", 512U, 23U, scheduler::every_ms(1U), {dm_step}},
    {"link", 512U, 22U, scheduler::every_ms(1U), {link_step}},
}};

scheduler::TaskRunner<TASKS> g_runner;

} // namespace

bool boot_init(void)
{
    // 电源输出最先打开：达妙电机上电自检约 1 s
    return hal::init() &&
           g_power_outputs.init(actuator::PowerOutputs::Config{
               POWER_RAILS.data(), POWER_RAILS.size(), hal::gpio::Level::HIGH, params::POWER_OUTPUTS}) &&
           g_heartbeat.init() && g_monitor.init(params::MONITOR) &&
           g_imu_check.init(bringup::ImuCheck::Config{
               &g_imu, &g_heater, &board::IMU_ACCEL_INTERRUPT, &board::IMU_GYRO_INTERRUPT, params::IMU}) &&
           g_can_1.init() &&
           g_dm_check.init(bringup::DmCheck::Config{&g_can_1, &g_dm_motor, &g_dm_joint, params::DM_CHECK}) &&
           g_can_2.init() && g_can_3.init() && g_sbus.init() && g_usb_report.init(params::USB_REPORT) &&
           g_indicator.init(bringup::Indicator::Config{&g_buzzer, &g_led, params::INDICATOR}) &&
           g_link_check.init(bringup::LinkCheck::Config{&board::UART_LINK, params::LINK_CHECK}) &&
           g_flash_check.init(bringup::FlashCheck::Config{&board::NVS_TEST, params::FLASH_CHECK}) && g_runner.init();
}

bool boot_init_rtos(void)
{
    return g_runner.start();
}

void boot_run(void)
{
    g_runner.sample_stack_health(hal::os::now_us());
}

// 组合根：referee_dm_mc02（裁判系统常规链路台架：IMU + 上位机链路 + 裁判系统，先只收）。
// 构造驱动与能力对象、注入板级句柄与参数、定义任务表、实现启动入口 boot_*；不含行为。
#include "actuator/power_outputs.hpp"
#include "board.hpp"
#include "boot/boot.h"
#include "common/task_runner.hpp"
#include "driver/bmi088/bmi088.hpp"
#include "driver/bmi088/bmi088_heater.hpp"
#include "hal/init.hpp"
#include "hal/os/clock.hpp"
#include "imu/imu.hpp"
#include "params.hpp"
#include "pc_link/pc_link.hpp"
#include "referee/referee.hpp"
#include "topics/imu.hpp"

#include <array>

namespace
{

// 可选能力的编译期检查（架构 §3.1"能力分级"）：BMI088 驱动只用 SPI 异步事务
static_assert(!device::Bmi088::REQUIRES_SPI_ASYNC || board::SPI_ASYNC, "BMI088 驱动需要板支持 SPI 异步");

// 驱动：板级句柄在这里注入
device::Bmi088 g_bmi088{board::SPI_IMU_ACCEL, board::SPI_IMU_GYRO};
device::Bmi088Heater g_heater{board::PWM_IMU_HEATER, params::HEATER};

// 板上电源输出，高电平打开：两路 24 V（电机，本 profile 不接）与 5 V（无线烧录器等外设）。
// 5 V 即使在不用电机的 profile 里也要打开，否则无线烧录器没有供电。
constexpr std::array POWER_RAILS{board::POWER_24V_0, board::POWER_24V_1, board::POWER_5V};
actuator::PowerOutputs g_power_outputs;

// 能力
imu::Imu g_imu;
pc_link::PcLink g_pc_link{board::USB_CDC};
// 裁判系统常规链路：先按 USART10（board::UART_10，115200 8N1、收发都有 DMA）。
// 实物接口不在它上面时，在 board.hpp 与 port/uart.cpp 各加一行。
referee::Referee g_referee{board::UART_10};

// 任务表里的 step：每个只调一个能力的 step(now)
void imu_step(hal::os::Microseconds now)
{
    g_imu.step(now);
}

void pc_link_step(hal::os::Microseconds now)
{
    g_pc_link.step(now);
}

void referee_step(hal::os::Microseconds now)
{
    g_referee.step(now);
}

// 优先级：IMU 最高（数据就绪 2 kHz，按中断发布的 imu.event 触发；1 ms 超时让驱动初始化按时间推进）；
// 链路按 imu.attitude 触发（最多 1 kHz），姿态一出来就发；1 ms 超时保证没有姿态时握手、状态、保活照常；
// 裁判系统最低（23，低于 CubeMX 默认任务 24）：不参与控制，2 ms 轮询对 1 kB/s 有足够余量。
constexpr std::array<common::TaskSpec, 3> TASKS{{
    {"imu", 1024U, 28U, common::on_topic(topics::imu::event, 1U), {imu_step}},
    {"pc_link", 1024U, 27U, common::on_topic(topics::imu::attitude, 1U), {pc_link_step}},
    {"referee", 512U, 23U, common::every_ms(2U), {referee_step}},
}};

common::TaskRunner<TASKS> g_runner;

} // namespace

bool boot_init(void)
{
    return hal::init() &&
           g_power_outputs.init(actuator::PowerOutputs::Config{
               POWER_RAILS.data(), POWER_RAILS.size(), hal::Gpio::Level::HIGH, params::POWER_OUTPUTS}) &&
           g_imu.init(imu::Imu::Config{&g_bmi088,
                                       &g_heater,
                                       board::IMU_ACCEL_INTERRUPT,
                                       board::IMU_GYRO_INTERRUPT,
                                       board::NVS_BIAS,
                                       params::IMU}) &&
           g_pc_link.init(params::PC_LINK) && g_referee.init(params::REFEREE) && g_runner.init();
}

bool boot_init_rtos(void)
{
    return g_runner.start();
}

void boot_run(void)
{
    g_runner.sample_stack_health(hal::os::now_us());
}

// 组合根：infantry_chassis_dm_mc02（步兵底盘节点 × DM-MC02；当前是电机台架 + 裁判系统）。
// CAN1 的 M3508（C620）与 CAN2 的 GM6020（电流模式）各一条总线、一个驱动；1 kHz 收发，指令与增益由 EmberProbe 写。
#include "actuator/power_outputs.hpp"
#include "board.hpp"
#include "boot/boot.h"
#include "common/task_runner.hpp"
#include "driver/can_bus/can_bus.hpp"
#include "driver/motor/dji/dji_models.hpp"
#include "driver/motor/dji/dji_motor.hpp"
#include "driver/motor/joint.hpp"
#include "hal/init.hpp"
#include "hal/os/clock.hpp"
#include "motor_bench/motor_bench.hpp"
#include "params.hpp"
#include "referee/referee.hpp"

#include <array>
#include <cstddef>

namespace
{

// 编译期检查：每条总线在 1 kHz 下的带宽（各一台电机，反馈 1 + 控制 1）。
constexpr device::DjiMotor::Config LOAD_CONFIG_M3508{
    {device::DjiMotor::Motor{nullptr, device::dji::M3508_268_17, params::M3508_ESC_ID, device::JointMechanics{}}}, 1U};
constexpr device::DjiMotor::Config LOAD_CONFIG_GM6020{
    {device::DjiMotor::Motor{nullptr, device::dji::GM6020_CURRENT, params::GM6020_ESC_ID, device::JointMechanics{}}},
    1U};
static_assert(device::can_load_percent(device::DjiMotor::frames_per_second(LOAD_CONFIG_M3508, 1000U)) <= 80U,
              "CAN1 在 1 kHz 下超载");
static_assert(device::can_load_percent(device::DjiMotor::frames_per_second(LOAD_CONFIG_GM6020, 1000U)) <= 80U,
              "CAN2 在 1 kHz 下超载");

device::CanBus g_can_1{board::CAN_1};
device::CanBus g_can_2{board::CAN_2};
device::Joint g_m3508;
device::Joint g_gm6020;

device::DjiMotor::Config m3508_motor()
{
    device::DjiMotor::Config config{};
    config.count = 1U;
    config.motors[0] = {&g_m3508, device::dji::M3508_268_17, params::M3508_ESC_ID, params::M3508_MECHANICS};
    return config;
}

device::DjiMotor::Config gm6020_motor()
{
    device::DjiMotor::Config config{};
    config.count = 1U;
    config.motors[0] = {&g_gm6020, device::dji::GM6020_CURRENT, params::GM6020_ESC_ID, params::GM6020_MECHANICS};
    return config;
}

device::DjiMotor g_dji_can_1{g_can_1, m3508_motor()};
device::DjiMotor g_dji_can_2{g_can_2, gm6020_motor()};

constexpr std::array POWER_RAILS{board::POWER_24V_0, board::POWER_24V_1, board::POWER_5V};
actuator::PowerOutputs g_power_outputs;
motor_bench::MotorBench g_bench;
// 台架录制的存储：128 KB，放 AXI SRAM（DTCM 放不下）；启动时不清零，台架只写自己录的部分
constexpr std::size_t BENCH_CAPTURE_CAPACITY{4096U};
__attribute__((section(".axi_bss"))) std::array<motor_bench::MotorBench::CaptureSample, BENCH_CAPTURE_CAPACITY>
    g_bench_capture;
referee::Referee g_referee{board::UART_10};

void can_receive(hal::os::Microseconds)
{
    g_can_1.receive();
    g_can_2.receive();
}

void bench_step(hal::os::Microseconds now)
{
    g_bench.step(now);
}

void referee_step(hal::os::Microseconds now)
{
    g_referee.step(now);
}

void can_transmit(hal::os::Microseconds now)
{
    g_can_1.transmit(now);
    g_can_2.transmit(now);
}

// 1 kHz：两条总线各收反馈 → 算一拍 → 各发控制帧。两条总线都只归这一个任务。
constexpr std::array<common::TaskSpec, 2> TASKS{{
    {"motor_bench", 1024U, 27U, common::every_ms(1U), {can_receive, bench_step, can_transmit}},
    // 裁判系统不参与控制，低优先级、2 ms 轮询；1 kB/s 对 115200 有足够余量。
    {"referee", 512U, 23U, common::every_ms(2U), {referee_step}},
}};

common::TaskRunner<TASKS> g_runner;

} // namespace

bool boot_init(void)
{
    return hal::init() &&
           g_power_outputs.init(actuator::PowerOutputs::Config{
               POWER_RAILS.data(), POWER_RAILS.size(), hal::Gpio::Level::HIGH, params::POWER_OUTPUTS}) &&
           g_can_1.init() && g_can_2.init() && g_dji_can_1.init() && g_dji_can_2.init() &&
           g_bench.init(motor_bench::MotorBench::Config{
                   {&g_m3508, &g_gm6020}, params::BENCH, g_bench_capture.data(), g_bench_capture.size()}) &&
           g_referee.init(params::REFEREE) && g_runner.init();
}

bool boot_init_rtos(void)
{
    return g_runner.start();
}

void boot_run(void)
{
    g_runner.sample_stack_health(hal::os::now_us());
}

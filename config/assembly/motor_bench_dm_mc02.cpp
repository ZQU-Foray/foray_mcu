// 组合根：motor_bench_dm_mc02（电机台架 × DM-MC02）。
// CAN1 上两台大疆电机（M3508 + GM6020 电流模式），1 kHz 收发；指令与增益由 EmberProbe 写。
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

#include <array>
#include <cstddef>

namespace
{

// 编译期检查：两台电机在 1 kHz 下占用的 CAN1 带宽。
constexpr device::DjiMotor::Config LOAD_CONFIG{
    {device::DjiMotor::Motor{nullptr, device::dji::M3508, 1U, device::JointMechanics{}},
     device::DjiMotor::Motor{nullptr, device::dji::GM6020_CURRENT, 2U, device::JointMechanics{}}},
    2U};
static_assert(device::can_load_percent(device::DjiMotor::frames_per_second(LOAD_CONFIG, 1000U)) <= 80U,
              "CAN1 在 1 kHz 下超载");

device::CanBus g_can_1{board::CAN_1};
device::Joint g_m3508;
device::Joint g_gm6020;

device::DjiMotor::Config bench_motors()
{
    device::DjiMotor::Config config{};
    config.count = 2U;
    config.motors[0] = {&g_m3508, device::dji::M3508, params::M3508_ESC_ID, params::M3508_MECHANICS};
    config.motors[1] = {&g_gm6020, device::dji::GM6020_CURRENT, params::GM6020_ESC_ID, params::GM6020_MECHANICS};
    return config;
}

device::DjiMotor g_dji{g_can_1, bench_motors()};

constexpr std::array POWER_RAILS{board::POWER_24V_0, board::POWER_24V_1};
actuator::PowerOutputs g_power_outputs;
motor_bench::MotorBench g_bench;

void can_receive(hal::os::Microseconds)
{
    g_can_1.receive();
}

void bench_step(hal::os::Microseconds now)
{
    g_bench.step(now);
}

void can_transmit(hal::os::Microseconds now)
{
    g_can_1.transmit(now);
}

// 1 kHz：收反馈 → 算一拍 → 发控制帧。CAN1 只归这一个任务。
constexpr std::array<common::TaskSpec, 1> TASKS{{
    {"motor_bench", 1024U, 27U, common::every_ms(1U), {can_receive, bench_step, can_transmit}},
}};

common::TaskRunner<TASKS> g_runner;

} // namespace

bool boot_init(void)
{
    return hal::init() &&
           g_power_outputs.init(actuator::PowerOutputs::Config{
               POWER_RAILS.data(), POWER_RAILS.size(), hal::Gpio::Level::HIGH, params::POWER_OUTPUTS}) &&
           g_can_1.init() && g_dji.init() &&
           g_bench.init(motor_bench::MotorBench::Config{{&g_m3508, &g_gm6020}, params::BENCH}) && g_runner.init();
}

bool boot_init_rtos(void)
{
    return g_runner.start();
}

void boot_run(void)
{
    g_runner.sample_stack_health(hal::os::now_us());
}

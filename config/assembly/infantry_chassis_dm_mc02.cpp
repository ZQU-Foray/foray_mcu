// 组合根：infantry_chassis_dm_mc02（步兵底盘节点 × DM-MC02；当前是 4 轮 + 4 舵的电机组 + 裁判系统）。
// CAN1 的 4 台 M3508（C620）与 CAN2 的 4 台 GM6020（电流模式）各一条总线、一个驱动；1 kHz 收发，
// 指令与增益由 EmberProbe 写 g_chassis。
#include "actuator/power_outputs.hpp"
#include "board.hpp"
#include "boot/boot.h"
#include "chassis/chassis.hpp"
#include "common/task_runner.hpp"
#include "driver/can_bus/can_bus.hpp"
#include "driver/motor/dji/dji_models.hpp"
#include "driver/motor/dji/dji_motor.hpp"
#include "driver/motor/joint.hpp"
#include "hal/init.hpp"
#include "hal/os/clock.hpp"
#include "params.hpp"
#include "power_meter/power_meter.hpp"
#include "referee/referee.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace
{

// 编译期检查：每条总线 1 kHz 的带宽（4 台电机：4 条反馈 + 1 条控制帧）。
constexpr device::DjiMotor::Config LOAD_CONFIG_WHEELS{
    {device::DjiMotor::Motor{nullptr, device::dji::M3508_268_17, 1U, device::JointMechanics{}},
     device::DjiMotor::Motor{nullptr, device::dji::M3508_268_17, 2U, device::JointMechanics{}},
     device::DjiMotor::Motor{nullptr, device::dji::M3508_268_17, 3U, device::JointMechanics{}},
     device::DjiMotor::Motor{nullptr, device::dji::M3508_268_17, 4U, device::JointMechanics{}}},
    4U};
constexpr device::DjiMotor::Config LOAD_CONFIG_STEERS{
    {device::DjiMotor::Motor{nullptr, device::dji::GM6020_CURRENT, 1U, device::JointMechanics{}},
     device::DjiMotor::Motor{nullptr, device::dji::GM6020_CURRENT, 2U, device::JointMechanics{}},
     device::DjiMotor::Motor{nullptr, device::dji::GM6020_CURRENT, 3U, device::JointMechanics{}},
     device::DjiMotor::Motor{nullptr, device::dji::GM6020_CURRENT, 4U, device::JointMechanics{}}},
    4U};
static_assert(device::can_load_percent(device::DjiMotor::frames_per_second(LOAD_CONFIG_WHEELS, 1000U)) <= 80U,
              "CAN1 在 1 kHz 下超载");
static_assert(device::can_load_percent(device::DjiMotor::frames_per_second(LOAD_CONFIG_STEERS, 1000U)) <= 80U,
              "CAN2 在 1 kHz 下超载");

device::CanBus g_can_1{board::CAN_1};
device::CanBus g_can_2{board::CAN_2};
// 关节索引与电调 ID 的对应：车轮 左上/左下/右下/右上 = CAN1 ID 1–4；舵同序 = CAN2 ID 1–4。
std::array<device::Joint, chassis::Chassis::WHEEL_COUNT> g_wheels;
std::array<device::Joint, chassis::Chassis::STEER_COUNT> g_steers;

device::DjiMotor::Config wheel_motors()
{
    device::DjiMotor::Config config{};
    config.count = chassis::Chassis::WHEEL_COUNT;
    for (std::size_t index = 0U; index < chassis::Chassis::WHEEL_COUNT; ++index)
    {
        config.motors[index] = {
            &g_wheels[index], device::dji::M3508_268_17, params::WHEEL_ESC_ID[index], params::WHEEL_MECHANICS[index]};
    }
    return config;
}

device::DjiMotor::Config steer_motors()
{
    device::DjiMotor::Config config{};
    config.count = chassis::Chassis::STEER_COUNT;
    for (std::size_t index = 0U; index < chassis::Chassis::STEER_COUNT; ++index)
    {
        config.motors[index] = {
            &g_steers[index], device::dji::GM6020_CURRENT, params::STEER_ESC_ID[index], params::STEER_MECHANICS[index]};
    }
    return config;
}

device::DjiMotor g_dji_can_1{g_can_1, wheel_motors()};
device::DjiMotor g_dji_can_2{g_can_2, steer_motors()};

constexpr std::array POWER_RAILS{board::POWER_24V_0, board::POWER_24V_1, board::POWER_5V};
actuator::PowerOutputs g_power_outputs;
chassis::Chassis g_chassis;
referee::Referee g_referee{board::UART_10};

power_meter::PowerMeter g_power_meter;

void can_receive(hal::os::Microseconds)
{
    g_can_1.receive();
    g_can_2.receive();
}

void chassis_step(hal::os::Microseconds now)
{
    g_chassis.step(now);
}

void referee_step(hal::os::Microseconds now)
{
    g_referee.step(now);
}

void power_meter_step(hal::os::Microseconds now)
{
    g_power_meter.step(now);
}

void can_transmit(hal::os::Microseconds now)
{
    g_can_1.transmit(now);
    g_can_2.transmit(now);
}

// 1 kHz：两条总线各收反馈 → 算一拍 → 各发控制帧。两条总线都只归这一个任务。
constexpr std::array<common::TaskSpec, 3> TASKS{{
    {"chassis", 1024U, 27U, common::every_ms(1U), {can_receive, chassis_step, can_transmit}},
    // 裁判系统不参与控制，低优先级、2 ms 轮询；1 kB/s 对 115200 有足够余量。
    {"referee", 512U, 23U, common::every_ms(2U), {referee_step}},
    // 电流计 2 ms 轮询：100 帧/s、每帧 25–57 B，端口队列 256 B 够用。
    {"power_meter", 512U, 22U, common::every_ms(2U), {power_meter_step}},
}};

common::TaskRunner<TASKS> g_runner;

} // namespace

bool boot_init(void)
{
    return hal::init() &&
           g_power_outputs.init(actuator::PowerOutputs::Config{
               POWER_RAILS.data(), POWER_RAILS.size(), hal::Gpio::Level::HIGH, params::POWER_OUTPUTS}) &&
           g_can_1.init() && g_can_2.init() && g_dji_can_1.init() && g_dji_can_2.init() &&
           g_chassis.init(chassis::Chassis::Config{{&g_wheels[0], &g_wheels[1], &g_wheels[2], &g_wheels[3]},
                                                   {&g_steers[0], &g_steers[1], &g_steers[2], &g_steers[3]},
                                                   params::CHASSIS}) &&
           g_power_meter.init(power_meter::PowerMeter::Config{board::UART_METER, params::POWER_METER}) &&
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

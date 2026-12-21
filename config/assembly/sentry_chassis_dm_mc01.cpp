// 组合根：sentry_chassis_dm_mc01（哨兵底盘节点 × DM-MC01）：4 个全向轮 + IMU + 裁判系统 + 电流计 + 板间链路。
// 构造驱动与能力对象、注入板级外设对象与参数、定义任务表、实现启动入口 boot_*；不含行为。
// 云台板是 DM-MC02，经 RS485 发指令。4 个关节归安全门管：云台板经板间链路放开之前不能出力。
#include "actuator/power_outputs.hpp"
#include "actuator/safety_gate.hpp"
#include "board.hpp"
#include "board_link/chassis_node.hpp"
#include "boot/boot.h"
#include "chassis/chassis.hpp"
#include "chassis/status.hpp"
#include "driver/bmi088/bmi088.hpp"
#include "driver/can_bus/can_bus.hpp"
#include "driver/motor/dji/dji_models.hpp"
#include "driver/motor/dji/dji_motor.hpp"
#include "driver/motor/joint.hpp"
#include "hal/init.hpp"
#include "hal/os/clock.hpp"
#include "imu/imu.hpp"
#include "middleware/scheduler/task_runner.hpp"
#include "params.hpp"
#include "power_meter/power_meter.hpp"
#include "referee/referee.hpp"
#include "topics/imu.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace
{

using Chassis = chassis::OmniChassis;

// 可选能力的编译期检查（架构 §3.1"能力分级"）：BMI088 驱动只用 SPI 异步事务
static_assert(!device::Bmi088::REQUIRES_SPI_ASYNC || board::SPI_ASYNC, "BMI088 驱动需要板支持 SPI 异步");

// 编译期检查：1 kHz 的带宽（每台 1 条反馈 + 用到的控制帧）。电调 ID 取自 params，改 ID 时检查跟着变。
constexpr device::DjiMotor::Config load_config()
{
    device::DjiMotor::Config config{};
    config.count = params::WHEEL_ESC_ID.size();
    for (std::size_t index = 0U; index < params::WHEEL_ESC_ID.size(); ++index)
    {
        config.motors[index] = device::DjiMotor::Motor{
            nullptr, device::dji::M3508_268_17, params::WHEEL_ESC_ID[index], device::JointMechanics{}};
    }
    return config;
}
static_assert(device::can_load_percent(device::DjiMotor::frames_per_second(load_config(), 1000U)) <= 80U,
              "CAN1 在 1 kHz 下超载");

device::CanBus g_can_1{board::CAN_1};
std::array<device::Joint, Chassis::WHEEL_COUNT> g_wheels; // 左上、左下、右下、右上

device::DjiMotor::Config wheel_motors()
{
    device::DjiMotor::Config config{};
    config.count = Chassis::WHEEL_COUNT;
    for (std::size_t index = 0U; index < Chassis::WHEEL_COUNT; ++index)
    {
        config.motors[index] = {
            &g_wheels[index], device::dji::M3508_268_17, params::WHEEL_ESC_ID[index], params::WHEEL_MECHANICS[index]};
    }
    return config;
}

device::DjiMotor g_dji_can_1{g_can_1, wheel_motors()};

// 对外 5 V，高电平打开（CAN 收发器靠它供电）。IMU 的加热电源不打开
constexpr std::array<hal::gpio::Pin *, 1> POWER_RAILS{&board::POWER_5V};
actuator::PowerOutputs g_power_outputs;
device::Bmi088 g_bmi088{board::SPI_IMU_ACCEL, board::SPI_IMU_GYRO};
imu::Imu g_imu;

Chassis g_chassis;
constexpr std::size_t CHASSIS_CAPTURE_CAPACITY{1024U}; // 100 B 一条（含四个轮的 f̂），共 100 KB
std::array<Chassis::CaptureSample, CHASSIS_CAPTURE_CAPACITY> g_chassis_capture;
chassis::Status g_chassis_status;

referee::Referee g_referee{board::UART_3};
power_meter::PowerMeter g_power_meter;
// 板间链路：云台的指令 → command.chassis 与 safety.stop；chassis.state、裁判系统与电流计 → 应答
board_link::ChassisNode g_board_link;

constexpr std::array<device::Joint *, Chassis::JOINT_COUNT> CHASSIS_JOINTS{
    &g_wheels[0], &g_wheels[1], &g_wheels[2], &g_wheels[3]};
actuator::SafetyGate g_safety_gate;

void imu_step(hal::os::Microseconds now)
{
    g_imu.step(now);
}

void can_receive(hal::os::Microseconds)
{
    g_can_1.receive();
}

void chassis_step(hal::os::Microseconds now)
{
    g_chassis.step(now);
}

// 状态在底盘之后：发布的是这一轮的关节状态
void chassis_status_step(hal::os::Microseconds now)
{
    g_chassis_status.step(now);
}

// 安全门排在底盘之后、CAN 发之前：急停当轮就生效
void safety_step(hal::os::Microseconds now)
{
    g_safety_gate.step(now);
}

void can_transmit(hal::os::Microseconds now)
{
    g_can_1.transmit(now);
}

void board_link_step(hal::os::Microseconds now)
{
    g_board_link.step(now);
}

void referee_step(hal::os::Microseconds now)
{
    g_referee.step(now);
}

void power_meter_step(hal::os::Microseconds now)
{
    g_power_meter.step(now);
}

// 顺序与优先级同步兵底盘：IMU 最高，底盘 1 kHz，板间链路仅次于底盘（收到指令的同一轮回应答，云台等 4 ms）。
// 板间链路高于默认任务（24）：默认任务每秒采样一次栈，排在它下面的 1 ms 任务会错过周期
constexpr std::array<scheduler::TaskSpec, 5> TASKS{{
    {"chassis",
     1024U,
     27U,
     scheduler::every_ms(1U),
     {can_receive, chassis_step, chassis_status_step, safety_step, can_transmit}},
    {"referee", 512U, 23U, scheduler::every_ms(2U), {referee_step}},
    {"power_meter", 512U, 22U, scheduler::every_ms(2U), {power_meter_step}},
    {"board_link", 768U, 26U, scheduler::every_ms(1U), {board_link_step}},
    {"imu", 1024U, 28U, scheduler::on_topic(topics::imu::event, 1U), {imu_step}},
}};

scheduler::TaskRunner<TASKS> g_runner;

} // namespace

bool boot_init(void)
{
    return hal::init() &&
           g_power_outputs.init(actuator::PowerOutputs::Config{
               POWER_RAILS.data(), POWER_RAILS.size(), hal::gpio::Level::HIGH, params::POWER_OUTPUTS}) &&
           g_imu.init(imu::Imu::Config{&g_bmi088,
                                       nullptr, // 加热还没整定
                                       &board::IMU_ACCEL_INTERRUPT,
                                       &board::IMU_GYRO_INTERRUPT,
                                       nullptr, // 这块板没有外部 Flash
                                       params::IMU}) &&
           g_can_1.init() && g_dji_can_1.init() &&
           g_safety_gate.init(
               actuator::SafetyGate::Config{CHASSIS_JOINTS.data(), CHASSIS_JOINTS.size(), params::SAFETY}) &&
           g_chassis.init(Chassis::Config{{&g_wheels[0], &g_wheels[1], &g_wheels[2], &g_wheels[3]},
                                          {},
                                          params::CHASSIS,
                                          g_chassis_capture.data(),
                                          g_chassis_capture.size()}) &&
           g_chassis_status.init(chassis::Status::Config{{&g_wheels[0], &g_wheels[1], &g_wheels[2], &g_wheels[3]},
                                                         {},
                                                         &g_chassis.report(),
                                                         Chassis::STEER_COUNT}) &&
           g_power_meter.init(power_meter::PowerMeter::Config{&board::UART_1, params::POWER_METER}) &&
           g_referee.init(params::REFEREE) &&
           g_board_link.init(board_link::ChassisNode::Config{&board::UART_RS485_1, params::BOARD_LINK}) &&
           g_runner.init();
}

bool boot_init_rtos(void)
{
    return g_runner.start();
}

void boot_run(void)
{
    g_runner.sample_stack_health(hal::os::now_us());
}

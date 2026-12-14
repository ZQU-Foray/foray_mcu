// 组合根：infantry_chassis_dm_mc02（步兵底盘节点 × DM-MC02；当前是 4 轮 + 4 舵的电机组 + 裁判系统 + 板间链路）。
// CAN1 的 4 台 M3508（C620）与 CAN2 的 4 台 GM6020（电流模式）各一条总线、一个驱动；1 kHz 收发，
// 指令与增益由 EmberProbe 写 g_chassis。8 个关节归安全门管：云台板经板间链路放开之前不能出力。
#include "actuator/power_outputs.hpp"
#include "actuator/safety_gate.hpp"
#include "board.hpp"
#include "board_link/chassis_node.hpp"
#include "boot/boot.h"
#include "chassis/chassis.hpp"
#include "chassis/status.hpp"
#include "middleware/param/registry.hpp"
#include "middleware/scheduler/task_runner.hpp"
#include "driver/bmi088/bmi088.hpp"
#include "driver/bmi088/bmi088_heater.hpp"
#include "driver/can_bus/can_bus.hpp"
#include "driver/motor/dji/dji_models.hpp"
#include "driver/motor/dji/dji_motor.hpp"
#include "driver/motor/joint.hpp"
#include "hal/init.hpp"
#include "hal/os/clock.hpp"
#include "imu/imu.hpp"
#include "params.hpp"
#include "power_meter/power_meter.hpp"
#include "referee/referee.hpp"
#include "topics/imu.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace
{

// 可选能力的编译期检查（架构 §3.1"能力分级"）：BMI088 驱动只用 SPI 异步事务
static_assert(!device::Bmi088::REQUIRES_SPI_ASYNC || board::SPI_ASYNC, "BMI088 驱动需要板支持 SPI 异步");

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
std::array<device::Joint, chassis::SwerveChassis::WHEEL_COUNT> g_wheels;
std::array<device::Joint, chassis::SwerveChassis::STEER_COUNT> g_steers;

device::DjiMotor::Config wheel_motors()
{
    device::DjiMotor::Config config{};
    config.count = chassis::SwerveChassis::WHEEL_COUNT;
    for (std::size_t index = 0U; index < chassis::SwerveChassis::WHEEL_COUNT; ++index)
    {
        config.motors[index] = {
            &g_wheels[index], device::dji::M3508_268_17, params::WHEEL_ESC_ID[index], params::WHEEL_MECHANICS[index]};
    }
    return config;
}

device::DjiMotor::Config steer_motors()
{
    device::DjiMotor::Config config{};
    config.count = chassis::SwerveChassis::STEER_COUNT;
    for (std::size_t index = 0U; index < chassis::SwerveChassis::STEER_COUNT; ++index)
    {
        config.motors[index] = {
            &g_steers[index], device::dji::GM6020_CURRENT, params::STEER_ESC_ID[index], params::STEER_MECHANICS[index]};
    }
    return config;
}

device::DjiMotor g_dji_can_1{g_can_1, wheel_motors()};
device::DjiMotor g_dji_can_2{g_can_2, steer_motors()};

constexpr std::array<hal::gpio::Pin *, 3> POWER_RAILS{&board::POWER_24V_0, &board::POWER_24V_1, &board::POWER_5V};
actuator::PowerOutputs g_power_outputs;
// 底盘的 IMU：给 chassis.state 的 wz 用（小陀螺时比轮速里程计准）
device::Bmi088 g_bmi088{board::SPI_IMU_ACCEL, board::SPI_IMU_GYRO};
device::Bmi088Heater g_heater{board::PWM_IMU_HEATER, params::HEATER};
imu::Imu g_imu;
chassis::SwerveChassis g_chassis;
// 底盘录制的存储：151 552 B，放 AXI SRAM（DTCM 放不下）；启动时不清零，底盘只读自己写过的部分
constexpr std::size_t CHASSIS_CAPTURE_CAPACITY{1024U};
__attribute__((section(".axi_bss"))) std::array<chassis::SwerveChassis::CaptureSample, CHASSIS_CAPTURE_CAPACITY>
    g_chassis_capture;
chassis::Status g_chassis_status;
referee::Referee g_referee{board::UART_10};

power_meter::PowerMeter g_power_meter;

// 板间链路（USART2 RS485）：云台的指令 → command.chassis 与 safety.stop；chassis.state 与裁判系统 → 应答
board_link::ChassisNode g_board_link;

// 安全门管全部 8 个关节：上电锁住，云台板经链路放开（arm_sequence 变化）才能出力
constexpr std::array<device::Joint *, chassis::SwerveChassis::JOINT_COUNT> CHASSIS_JOINTS{
    &g_wheels[0], &g_wheels[1], &g_wheels[2], &g_wheels[3], &g_steers[0], &g_steers[1], &g_steers[2], &g_steers[3]};
actuator::SafetyGate g_safety_gate;

// 参数登记表：底盘的可调参数存外部 Flash 的 NVS_PARAM，调试器改 parameters_ 再请求保存
param::Registry g_param;

void imu_step(hal::os::Microseconds now)
{
    g_imu.step(now);
}

void can_receive(hal::os::Microseconds)
{
    g_can_1.receive();
    g_can_2.receive();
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

void can_transmit(hal::os::Microseconds now)
{
    g_can_1.transmit(now);
    g_can_2.transmit(now);
}

void param_step(hal::os::Microseconds now)
{
    g_param.step(now);
}

// 1 kHz：两条总线各收反馈 → 算一拍 → 发布状态 → 安全门 → 各发控制帧。两条总线都只归这一个任务。
// 板间链路 1 ms 一轮、仅次于底盘：收到指令的同一轮回应答（云台等 4 ms）。
// IMU 最高（数据就绪按 imu.event 触发，1 ms 超时让驱动初始化按时间推进），加在末尾：前四个任务的序号不变。
constexpr std::array<scheduler::TaskSpec, 6> TASKS{{
    {"chassis",
     1024U,
     27U,
     scheduler::every_ms(1U),
     {can_receive, chassis_step, chassis_status_step, safety_step, can_transmit}},
    // 裁判系统不参与控制，低优先级、2 ms 轮询；1 kB/s 对 115200 有足够余量。
    {"referee", 512U, 23U, scheduler::every_ms(2U), {referee_step}},
    // 电流计 2 ms 轮询：100 帧/s、每帧 25–57 B，端口队列 256 B 够用。
    {"power_meter", 512U, 22U, scheduler::every_ms(2U), {power_meter_step}},
    {"board_link", 768U, 26U, scheduler::every_ms(1U), {board_link_step}},
    {"imu", 1024U, 28U, scheduler::on_topic(topics::imu::event, 1U), {imu_step}},
    // 参数任务最低（FreeRTOS 定时器是 2）：每轮最多写一条 32 B，遇忙下一轮。
    // 栈 512 字：写一条要经 Store、外部 Flash 的 write()（读回检查用 256 B 缓冲）与 HAL，-O0 下约 1.3 KB
    {"param", 512U, 10U, scheduler::every_ms(10U), {param_step}},
}};

scheduler::TaskRunner<TASKS> g_runner;

} // namespace

bool boot_init(void)
{
    return hal::init() &&
           g_power_outputs.init(actuator::PowerOutputs::Config{
               POWER_RAILS.data(), POWER_RAILS.size(), hal::gpio::Level::HIGH, params::POWER_OUTPUTS}) &&
           g_imu.init(imu::Imu::Config{&g_bmi088,
                                       &g_heater,
                                       &board::IMU_ACCEL_INTERRUPT,
                                       &board::IMU_GYRO_INTERRUPT,
                                       &board::NVS_BIAS,
                                       params::IMU}) &&
           g_can_1.init() && g_can_2.init() && g_dji_can_1.init() && g_dji_can_2.init() &&
           g_safety_gate.init(
               actuator::SafetyGate::Config{CHASSIS_JOINTS.data(), CHASSIS_JOINTS.size(), params::SAFETY}) &&
           g_chassis.init(chassis::SwerveChassis::Config{{&g_wheels[0], &g_wheels[1], &g_wheels[2], &g_wheels[3]},
                                                         {&g_steers[0], &g_steers[1], &g_steers[2], &g_steers[3]},
                                                         params::CHASSIS,
                                                         g_chassis_capture.data(),
                                                         g_chassis_capture.size()}) &&
           g_chassis_status.init(chassis::Status::Config{{&g_wheels[0], &g_wheels[1], &g_wheels[2], &g_wheels[3]},
                                                         {&g_steers[0], &g_steers[1], &g_steers[2], &g_steers[3]},
                                                         &g_chassis.report()}) &&
           g_power_meter.init(power_meter::PowerMeter::Config{&board::UART_METER, params::POWER_METER}) &&
           g_referee.init(params::REFEREE) &&
           g_board_link.init(board_link::ChassisNode::Config{&board::UART_LINK, params::BOARD_LINK}) &&
           g_param.init(param::Registry::Config{&board::NVS_PARAM}) && g_param.add("chassis", g_chassis.parameters()) &&
           g_param.load() && g_runner.init();
}

bool boot_init_rtos(void)
{
    return g_runner.start();
}

void boot_run(void)
{
    g_runner.sample_stack_health(hal::os::now_us());
}

// 组合根：infantry_gimbal_dm_mc02（步兵云台节点 × DM-MC02）。
// 构造驱动与能力对象、注入板级外设对象与参数、定义任务表、实现启动入口 boot_*；不含行为。
#include "actuator/power_outputs.hpp"
#include "actuator/safety_gate.hpp"
#include "board.hpp"
#include "board_link/gimbal_node.hpp"
#include "boot/boot.h"
#include "command/arbiter.hpp"
#include "middleware/param/registry.hpp"
#include "middleware/scheduler/task_runner.hpp"
#include "driver/bmi088/bmi088.hpp"
#include "driver/bmi088/bmi088_heater.hpp"
#include "driver/can_bus/can_bus.hpp"
#include "driver/motor/dji/dji_models.hpp"
#include "driver/motor/dji/dji_motor.hpp"
#include "driver/motor/joint.hpp"
#include "gimbal/fold_gimbal.hpp"
#include "gimbal_model.hpp"
#include "hal/init.hpp"
#include "hal/os/clock.hpp"
#include "imu/imu.hpp"
#include "imu_link/imu_link.hpp"
#include "params.hpp"
#include "pc_link/pc_link.hpp"
#include "remote/remote.hpp"
#include "topics/imu.hpp"

#include <array>
#include <cstddef>

namespace
{

// 可选能力的编译期检查（架构 §3.1"能力分级"）：BMI088 驱动只用 SPI 异步事务
static_assert(!device::Bmi088::REQUIRES_SPI_ASYNC || board::SPI_ASYNC, "BMI088 驱动需要板支持 SPI 异步");

// 驱动：板级外设对象在这里注入
device::Bmi088 g_bmi088{board::SPI_IMU_ACCEL, board::SPI_IMU_GYRO};
device::Bmi088Heater g_heater{board::PWM_IMU_HEATER, params::HEATER};
// CAN1：总线分发与四台 DM-J4310（一拖四固件，C620 协议）。关节顺序：大 yaw、小 yaw、折叠电机、pitch
device::CanBus g_can_1{board::CAN_1};
std::array<device::Joint, gimbal::FoldGimbal::JOINT_COUNT> g_gimbal_joints;
constexpr device::DjiMotor::Config gimbal_motors()
{
    device::DjiMotor::Config config{};
    config.count = g_gimbal_joints.size();
    for (std::size_t index = 0U; index < g_gimbal_joints.size(); ++index)
    {
        config.motors[index] = device::DjiMotor::Motor{&g_gimbal_joints[index],
                                                       device::dji::DM4310_ONE_TO_FOUR,
                                                       params::GIMBAL_ESC_ID[index],
                                                       params::GIMBAL_MECHANICS[index]};
    }
    return config;
}
device::DjiMotor g_dji_can_1{g_can_1, gimbal_motors()};
// 总线负载：1 kHz 下一个控制帧加四条反馈，每秒 5000 帧（编译期检查，电调 ID 取自 params）
static_assert(device::can_load_percent(device::DjiMotor::frames_per_second(gimbal_motors(), 1000U)) <= 80U,
              "CAN1 在 1 kHz 下超载");

// 能力
// 板上电源输出，高电平打开：两路 24 V（电机）与 5 V（无线烧录器等外设）
constexpr std::array<hal::gpio::Pin *, 3> POWER_RAILS{&board::POWER_24V_0, &board::POWER_24V_1, &board::POWER_5V};
actuator::PowerOutputs g_power_outputs;
imu::Imu g_imu;
imu_link::ImuLink g_imu_link;
gimbal::FoldGimbal g_gimbal;
// 云台录制的存储：1 kHz 录 2 s，245760 B，放 AXI SRAM（DTCM 放不下）；启动时不清零，云台只读自己写过的部分
constexpr std::size_t GIMBAL_CAPTURE_CAPACITY{2048U};
__attribute__((section(".axi_bss"))) std::array<gimbal::FoldGimbal::CaptureSample, GIMBAL_CAPTURE_CAPACITY>
    g_gimbal_capture;
// 云台参数：params.hpp 的取值加上整车模型生成的几何（gimbal_model.hpp）
constexpr gimbal::FoldGimbal::Parameters GIMBAL_PARAMETERS = []
{
    gimbal::FoldGimbal::Parameters p = params::GIMBAL;
    p.chain = params::GIMBAL_CHAIN;
    p.posture.four_bar = params::GIMBAL_FOLD;
    p.inertia = params::GIMBAL_INERTIA;
    return p;
}();
pc_link::PcLink g_pc_link{board::USB_CDC};
remote::Remote g_remote{board::UART_SBUS};
command::Arbiter g_command;
// 板间链路（USART2 RS485）：safety.stop、command.chassis → 底盘；底盘的状态 → chassis.state
board_link::GimbalNode g_board_link;

// 云台的四个关节：安全门与云台共用。上电锁住，遥控确认过才放开
constexpr std::array<device::Joint *, gimbal::FoldGimbal::JOINT_COUNT> GIMBAL_JOINTS{
    &g_gimbal_joints[0], &g_gimbal_joints[1], &g_gimbal_joints[2], &g_gimbal_joints[3]};
actuator::SafetyGate g_safety_gate;

// 参数登记表：云台的可调参数存外部 Flash 的 NVS_PARAM，调试器改 parameters_ 再请求保存
// 组名用 fold_gimbal：存储按"组名.字段名"对键，不与旧两轴云台存下的 gimbal.* 撞键
param::Registry g_param;

// 任务表里的 step：每个只转调一个对象
void imu_step(hal::os::Microseconds now)
{
    g_imu.step(now);
}

void imu_link_step(hal::os::Microseconds now)
{
    g_imu_link.step(now);
}

void gimbal_receive(hal::os::Microseconds)
{
    g_can_1.receive();
}

// 仲裁排在云台之前：急停当轮生效，云台用的是这一轮的指令
void command_step(hal::os::Microseconds now)
{
    g_command.step(now);
}

void gimbal_step(hal::os::Microseconds now)
{
    g_gimbal.step(now);
}

void gimbal_transmit(hal::os::Microseconds now)
{
    g_can_1.transmit(now);
}

void pc_link_step(hal::os::Microseconds now)
{
    g_pc_link.step(now);
}

void remote_step(hal::os::Microseconds now)
{
    g_remote.step(now);
}

void board_link_step(hal::os::Microseconds now)
{
    g_board_link.step(now);
}

// 安全门排在云台之后、CAN1 发之前：急停当轮就生效
void safety_step(hal::os::Microseconds now)
{
    g_safety_gate.step(now);
}

void param_step(hal::os::Microseconds now)
{
    g_param.step(now);
}

// 优先级：IMU 最高（数据就绪 2 kHz，按中断发布的 imu.event 触发；1 ms 超时让驱动初始化按时间推进）；
// 云台按 imu.attitude 触发，CAN1 的收、云台、安全门、CAN1 的发在同一个任务里（一条总线只归一个任务），
// 2 ms 超时保证没有姿态时总线照常收发；链路低于云台，同一份姿态先算控制、再发给上位机；
// 遥控每 5 ms 发一次 remote.input。CubeMX 的默认任务是 24，只调 boot_run。
// 板间链路 1 ms 一轮（2 ms 的时间格发指令、收应答），加在最后、低于默认任务：前四个任务的序号不变，
// 每轮只有几十微秒，晚一点发不影响（底盘 50 ms 才判超时）。
constexpr std::array<scheduler::TaskSpec, 6> TASKS{{
    {"imu", 1024U, 28U, scheduler::on_topic(topics::imu::event, 1U), {imu_step}},
    {"gimbal",
     1024U,
     27U,
     scheduler::on_topic(topics::imu::attitude, 2U),
     {imu_link_step, gimbal_receive, command_step, gimbal_step, safety_step, gimbal_transmit}},
    {"pc_link", 1024U, 26U, scheduler::on_topic(topics::imu::attitude, 1U), {pc_link_step}},
    {"remote", 512U, 25U, scheduler::every_ms(5U), {remote_step}},
    {"board_link", 768U, 23U, scheduler::every_ms(1U), {board_link_step}},
    // 参数任务最低（FreeRTOS 定时器是 2）：每轮最多写一条 32 B，遇忙下一轮。
    // 栈 512 字：写一条要经 Store、外部 Flash 的 write()（读回检查用 256 B 缓冲）与 HAL，-O0 下约 1.3 KB
    {"param", 512U, 10U, scheduler::every_ms(10U), {param_step}},
}};

scheduler::TaskRunner<TASKS> g_runner;

} // namespace

bool boot_init(void)
{
    // 电源输出最先打开：达妙电机上电自检约 1 s。电机驱动的 init() 接上关节，所以排在云台之前
    return hal::init() &&
           g_power_outputs.init(actuator::PowerOutputs::Config{
               POWER_RAILS.data(), POWER_RAILS.size(), hal::gpio::Level::HIGH, params::POWER_OUTPUTS}) &&
           g_imu.init(imu::Imu::Config{&g_bmi088,
                                       &g_heater,
                                       &board::IMU_ACCEL_INTERRUPT,
                                       &board::IMU_GYRO_INTERRUPT,
                                       &board::NVS_BIAS,
                                       params::IMU}) &&
           g_imu_link.init({&board::UART_IMU_LINK, params::IMU_LINK}) && g_can_1.init() && g_dji_can_1.init() &&
           g_safety_gate.init(
               actuator::SafetyGate::Config{GIMBAL_JOINTS.data(), GIMBAL_JOINTS.size(), params::SAFETY}) &&
           g_gimbal.init(gimbal::FoldGimbal::Config{
               GIMBAL_JOINTS, GIMBAL_PARAMETERS, g_gimbal_capture.data(), g_gimbal_capture.size()}) &&
           g_remote.init(params::REMOTE) && g_command.init(params::COMMAND) && g_pc_link.init(params::PC_LINK) &&
           g_board_link.init(board_link::GimbalNode::Config{&board::UART_LINK, params::BOARD_LINK}) &&
           g_param.init(param::Registry::Config{&board::NVS_PARAM}) &&
           g_param.add("fold_gimbal", g_gimbal.parameters()) && g_param.load() && g_runner.init();
}

bool boot_init_rtos(void)
{
    return g_runner.start();
}

void boot_run(void)
{
    g_runner.sample_stack_health(hal::os::now_us());
}

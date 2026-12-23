#ifndef PARAMS_HPP
#define PARAMS_HPP

// sentry_gimbal_dm_mc02（哨兵云台节点）的参数，只含数据。
// 云台是三关节的 DualYawGimbal（大 yaw、小 yaw、pitch，没有折叠）。增益、范围取整车模型与软件在环的值
// （tool/robot_model/demo_sentry.py），零点、方向、IMU 安装方向是占位，装到哨兵上逐项标定后再改。
// 写法：每组参数在 constexpr lambda 里逐个字段赋值，不按位置初始化；没写的字段用结构里的默认值（没有默认值的为 0）。

#include "actuator/power_outputs.hpp"
#include "actuator/safety_gate.hpp"
#include "board_link/gimbal_node.hpp"
#include "command/arbiter.hpp"
#include "gimbal/dual_yaw_gimbal.hpp"
#include "imu/imu.hpp"
#include "pc_link/pc_link.hpp"
#include "remote/remote.hpp"

#include <array>
#include <cstdint>

namespace params
{

// BMI088 加热：DM-MC02 的热模型（同 bringup）
inline constexpr device::Bmi088Heater::Config HEATER = []
{
    device::Bmi088Heater::Config p{};
    p.model.gain_c_per_permille = 0.967F;
    p.model.zone_time_constant_s = 15.5F;
    p.model.sensor_time_constant_s = 0.95F;
    return p;
}();

// IMU 的安装方向：占位（按板面原样）。板子与大 yaw 固连，姿态当作大 yaw 系（x 在大 yaw 为 0 时指向车头、
// y 向左、z 向上），装到哨兵上后按板子朝向改（tool/debug/imu_mount_probe.py）；
// 步兵云台的板子水平转了 90°，用的是 source {1, 0, 2}、sign {−1, 1, 1}。
// 零偏分两段：上电先用 power_on_calibration 的 0.5 s 静止窗口（不等温度，约 1 s 内进 READY，云台随即能出力），
// 精确标定仍在 50 ℃ 恒温稳定后做（旧板实测参数），后台完成，不重取 yaw 零点。
// 精确标定、快速零偏、零偏记录用默认参数；按温度重算零偏关着（bias_update_temperature_celsius 默认 0）。
inline constexpr imu::Imu::Parameters IMU = []
{
    imu::Imu::Parameters p{};
    p.driver.gyro_bandwidth = device::Bmi088Gyro::Bandwidth::ODR_2000_HZ_532_HZ;
    p.mounting.source = {0U, 1U, 2U};
    p.mounting.sign = {1, 1, 1};
    p.publish_period_us = 1000U;
    p.heater_target_celsius = 50.0F;
    p.calibrated_bias_uncertainty_rad_per_sec = 0.0F; // 保留 VQF 现有协方差
    p.rest_threshold_gyr_rad_per_sec = 0.35F;
    p.bias_clip_rad_per_sec = 0.05F;
    return p;
}();

// 上位机链路（RoboLink v0.2）：固件版本 0.1.0；心跳 20 ms、状态 200 Hz、诊断尾部 1 s、判活 500 ms、
// 每轮最多处理 8 帧；每轮最多读 8 次 USB（512 B）
inline constexpr pc_link::PcLink::Parameters PC_LINK = []
{
    pc_link::PcLink::Parameters p{};
    p.protocol.fw_version = {0U, 1U, 0U};
    p.protocol.git_short = 0U;
    p.protocol.device_id_digest = 0U;
    p.protocol.heartbeat_period_ms = 20U;
    p.protocol.status_period_us = 5000U;
    p.protocol.diagnostics_period_us = 1000000U;
    p.protocol.link_timeout_us = 500000U;
    p.protocol.max_frames_per_process = 8U;
    p.max_reads_per_step = 8U;
    return p;
}();

inline constexpr actuator::PowerOutputs::Parameters POWER_OUTPUTS = []
{
    actuator::PowerOutputs::Parameters p{};
    p.on = true;
    return p;
}();

// 云台电机：CAN1 上三台 DM-J4310，刷达妙一拖四固件（控制帧 0x3FE 低字节在前、正指令使反馈往负走，反馈 0x300 + ID，台架实测见 docs/ai/decisions/2026-12-19-达妙一拖四），与步兵相同。
// ID：大 yaw 1、小 yaw 2、pitch 3（一个控制帧带三台）。三个关节都经同步带 48T:48T，传动比 1。
// 关节角的约定（与整车模型一致）：大小 yaw 朝车头、枪管水平 = 0；yaw 左转为正，pitch 低头为正。
// 方向与零点是占位，上车用 tool/debug/joint_calibrate.py 标，填 direction、zero_offset_rad、travel_center_rad，
// 再把 GIMBAL 的 joints_calibrated 改成 true（之前云台不出力）。
inline constexpr std::array<std::uint8_t, 3> GIMBAL_ESC_ID{1U, 2U, 3U};
inline constexpr std::array<device::JointMechanics, 3> GIMBAL_MECHANICS = []
{
    std::array<device::JointMechanics, 3> p{};
    for (device::JointMechanics &joint : p)
    {
        joint.direction = 1;
        joint.gear_ratio = 1.0F;
        joint.zero_offset_rad = 0.0F;
        joint.command_timeout_us = 3000U;
    }
    p[2].travel_center_rad = -0.30F; // pitch −0.76…0.16，上电认圈用
    return p;
}();

// 三关节云台（关节空间，按编码器与电机角速度闭环）。每个关节两种控制律，law 选：
// 0 串级 PID（角度环 rad → rad/s，角速度环 rad/s → N·m），1 LQR + ESO（b₀ 取 gimbal_model.hpp 的零位惯量）。
// 台架上逐关节把 law 写 1 切过去，确认后改默认；软件在环默认用 1。
// 增益、跟随窗口取软件在环的值（test/host/sil/sentry_sil.cpp），上车按辨识重新整定。
// 力矩上限先按台架取 3 N·m（仿真里用 7），看过实测的量程与行为再放宽。
// 模型几何（链与等效惯量）不在这里：由 tool/robot_model/export_sentry_gimbal.py 生成到同目录的 gimbal_model.hpp，
// 组合根把它填进 chain 与 inertia。
inline constexpr gimbal::DualYawGimbal::Parameters GIMBAL = []
{
    gimbal::DualYawGimbal::Parameters p{};
    constexpr float MOTOR_TORQUE_LIMIT{3.0F};

    // 大 yaw：带着整个上装（零位等效惯量 179 g·m²，约是小 yaw 的 10 倍）
    p.tunable.big_yaw.angle.kp = 20.0F;
    p.tunable.big_yaw.angle.output_limit = 10.0F;
    p.tunable.big_yaw.rate.kp = 4.0F;
    p.tunable.big_yaw.rate.ki = 40.0F;
    p.tunable.big_yaw.rate.integral_limit = 2.0F;
    p.tunable.big_yaw.rate.output_limit = MOTOR_TORQUE_LIMIT;
    // 小 yaw
    p.tunable.small_yaw.angle.kp = 40.0F;
    p.tunable.small_yaw.angle.output_limit = 15.0F;
    p.tunable.small_yaw.rate.kp = 0.6F;
    p.tunable.small_yaw.rate.ki = 8.0F;
    p.tunable.small_yaw.rate.integral_limit = 0.5F;
    p.tunable.small_yaw.rate.output_limit = MOTOR_TORQUE_LIMIT;
    // pitch
    p.tunable.pitch.angle.kp = 40.0F;
    p.tunable.pitch.angle.output_limit = 10.0F;
    p.tunable.pitch.rate.kp = 0.5F;
    p.tunable.pitch.rate.ki = 6.0F;
    p.tunable.pitch.rate.integral_limit = 0.5F;
    p.tunable.pitch.rate.output_limit = MOTOR_TORQUE_LIMIT;

    // LQR + ESO：增益在加速度域，按闭环带宽 ω_c 取 k_θ = ω_c²、k_ω = 2ω_c；ω₀ 取 4 倍 ω_c。
    // 惯量修正系数 = 辨识的 J / 模型的 J（identify_axis.py），F̂c 按辨识填，上车前都是 1 与 0。
    const auto lqr = [](float bandwidth, float maximum_rate, float compensation_limit)
    {
        gimbal::JointLqrEso::Parameters q{};
        q.angle_gain = bandwidth * bandwidth;
        q.rate_gain = 2.0F * bandwidth;
        q.maximum_rate = maximum_rate;
        q.observer_bandwidth = 4.0F * bandwidth;
        q.inertia_scale = 1.0F;
        q.compensation_gain = 1.0F;
        q.compensation_limit = compensation_limit;
        q.friction_newton_meter = 0.0F;
        q.friction_speed = 0.5F;
        return q;
    };
    p.tunable.lqr = {lqr(30.0F, 10.0F, MOTOR_TORQUE_LIMIT),  // 大 yaw
                     lqr(60.0F, 15.0F, MOTOR_TORQUE_LIMIT),  // 小 yaw
                     lqr(60.0F, 10.0F, MOTOR_TORQUE_LIMIT)}; // pitch
    for (std::uint32_t &law : p.tunable.law)
    {
        law = static_cast<std::uint32_t>(gimbal::DualYawGimbal::Law::PID);
    }

    // 大小 yaw 分配：底盘与大 yaw 的夹角上限约 34°（待定），大 yaw 目标曲线的速度与加速度，目标与实测差 90° 视为失步
    p.yaw_split.follow_window_rad = 0.6F;
    p.yaw_split.big_yaw_rate_rad_per_second = 6.0F;
    p.yaw_split.big_yaw_acceleration_rad_per_second2 = 15.0F;
    p.yaw_split.big_yaw_resync_rad = 1.57F;
    // 机构范围：整车模型的网格干涉量出（tool/robot_model/clearance_sentry.py --small-yaw 1.2），不含线缆：
    // 小 yaw 撞块约 ±76°，用 ±1.2 rad（±69°）；小 yaw 在这个范围里时 pitch 撞块约 −46.4°（抬头）… +12.2°（低头），
    // 每边往里收约 0.05 rad。小 yaw 转过约 70° 后 pitch 能低头的范围变小（76° 时只剩 1.8°），所以小 yaw 不放到撞块
    p.small_yaw_range = {-1.2F, 1.2F};
    p.pitch_range = {-0.76F, 0.16F}; // 枪管抬头 43.5°、低头 9.2°

    p.torque_limit_newton_meter = {MOTOR_TORQUE_LIMIT, MOTOR_TORQUE_LIMIT, MOTOR_TORQUE_LIMIT};
    p.maximum_target_rate = 6.0F; // 目标转动速度上限 rad/s（自瞄吸过去的速度、手动角速度的钳位）
    p.maximum_yaw_lead_rad = 1.57F;               // RATE：yaw 目标最多领先枪管 90°
    p.pitch_deceleration_rad_per_second2 = 10.0F; // 往端点走时提前减速（仿真里定的）
    // 关节卡滞：力矩到限幅的 95%、角速度不超过 0.2 rad/s、误差超过 0.1 rad，同时持续 0.5 s 就停在卡住的位置，
    // 往回推就解除（仿真值，上车核对正常大动作时不会误判）
    p.stall = {0.95F, 0.2F, 0.1F, 0.5F};
    p.attitude_timeout_us = 10000U; // 10 ms 没有新姿态就停
    p.enable_timeout_us = 200000U;  // 200 ms 没确认就回 DISABLED
    p.command_timeout_us = 20000U; // 20 ms 收不到 command.gimbal 就按 HOLD（仲裁同一个任务里每轮都发）
    // 关节的方向与零点还是占位：false 时云台一直不出力（报 UNCALIBRATED），放开安全门也不动。
    // 用 joint_calibrate.py 标好、填进 GIMBAL_MECHANICS 之后改成 true
    p.joints_calibrated = false;
    return p;
}();

// 安全门：仲裁每轮（1 kHz）发布一次 safety.stop，50 ms 收不到就当发布者挂了
inline constexpr actuator::SafetyGate::Parameters SAFETY = []
{
    actuator::SafetyGate::Parameters p{};
    p.stop_timeout_us = 50000U;
    return p;
}();

// 板间链路（USART2 RS485，云台发起）：2 ms 一帧指令，等应答 4 ms，20 ms 没有有效状态帧判底盘离线（只告警）；
// safety.stop、command.chassis 由仲裁每轮（1 kHz）发布，20 ms 没更新就发急停
inline constexpr board_link::GimbalNode::Parameters BOARD_LINK = []
{
    board_link::GimbalNode::Parameters p{};
    p.link.command_period_us = 2000U;
    p.link.reply_timeout_us = 4000U;
    p.link.offline_timeout_us = 20000U;
    p.input_timeout_us = 20000U;
    return p;
}();

// 仲裁：拨杆 → 功能。每个功能最多两条绑定（以后一条给遥控、一条给键鼠），任一条成立功能就成立。
// 自瞄开着并按住开火、PC 目标有效时，云台由 PC 接管。
// 操作输入用遥控（REMOTE）：没有遥控、运行拨杆在下档时安全门一直锁住，底盘也不会被放开。
// 拨杆布局与步兵相同（两个三档、两个两档，负责人 2026-12-22 定），拨杆 3 留给导航接管。
// 不带步兵云台的 PC 直控调试模式（那种模式上电约 100 ms 就放开底盘安全门）。
inline constexpr command::Parameters COMMAND = []
{
    command::Parameters p{};
    using command::Function;
    using command::Source;
    using topics::SwitchPosition;
    const auto slot = [](Function function) noexcept { return static_cast<std::size_t>(function); };

    // 拨杆 0（运行）：上档全部运行，中档只开云台、底盘锁住，下档停止。放开安全门要从下档拨上来
    p.functions[slot(Function::RUN)] = {command::on_switch(Source::REMOTE, 0U, SwitchPosition::UP),
                                        command::on_switch(Source::REMOTE, 0U, SwitchPosition::MIDDLE)};
    p.functions[slot(Function::CHASSIS_LOCK)] = {command::on_switch(Source::REMOTE, 0U, SwitchPosition::MIDDLE),
                                                 command::unbound()};
    // 拨杆 1（底盘，两档）：上档跟随，下档小陀螺（还要云台许可）。遥控上没有"不跟随"，FREE 不绑定
    p.functions[slot(Function::SPIN)] = {command::on_switch(Source::REMOTE, 1U, SwitchPosition::DOWN),
                                         command::unbound()};
    // 拨杆 2（瞄准）：上档自瞄并开火，中档自瞄，下档手动（右摇杆）。没有自复位按键，自瞄档就接管
    p.functions[slot(Function::AUTO_AIM)] = {command::on_switch(Source::REMOTE, 2U, SwitchPosition::UP),
                                             command::on_switch(Source::REMOTE, 2U, SwitchPosition::MIDDLE)};
    p.functions[slot(Function::FIRE)] = {command::on_switch(Source::REMOTE, 2U, SwitchPosition::UP),
                                         command::unbound()};
    p.engage_requires_fire = false;
    // 拨杆 3：留给"上位机接管底盘（导航）"，导航的指令通路还没有，暂不绑定

    // 手动瞄准：右摇杆 x 管 yaw、右摇杆 y 管 pitch。摇杆向右、向上为正，而 yaw 左转、pitch 低头为正，
    // 所以两个满量程都是负的（往右推 → yaw 往右转，往上推 → 抬头）；上限 6 rad/s
    p.manual.yaw_stick = topics::STICK_RIGHT_X;
    p.manual.pitch_stick = topics::STICK_RIGHT_Y;
    p.manual.yaw_rate_full_scale = -3.0F;
    p.manual.pitch_rate_full_scale = -3.0F;
    p.manual.maximum_rate = 6.0F;

    // 底盘：左摇杆 y 管前后、x 管左右。摇杆向右为正而 vy 向左为正，所以左右的满量程是负的。
    // 满量程与底盘 profile 的平移上限（maximum_speed_mps，0.5 m/s）一致：更大的话，摇杆推到一半车速就到顶。
    // 提速时两处一起改。小陀螺 4 rad/s 是台架值，底盘现在限到 2 rad/s
    p.chassis.vx_stick = topics::STICK_LEFT_Y;
    p.chassis.vy_stick = topics::STICK_LEFT_X;
    p.chassis.vx_full_scale = 0.5F;
    p.chassis.vy_full_scale = -0.5F;
    p.chassis.maximum_speed = 0.5F;
    p.chassis.spin_rate = 4.0F;

    // PC 目标离瞄准方向超过 0.2 rad 就不接管
    p.engage_range_rad = 0.2F;
    p.input_timeout_us = 50000U; // 50 ms 收不到操作输入就当遥控断了
    // PC 目标的默认有效期。PC 按 100 Hz 发（10 ms 一帧），取 10 倍；
    // 太短的话 USB 抖一下就会"接管 → 放开 → 再接"来回闪（上限见仲裁里的 200 ms）
    p.target_timeout_us = 100000U;
    p.input_policy = command::InputPolicy::REMOTE;
    // 拨上确认：下档停够 0.3 s 再拨上、上档稳住 0.1 s（约 7 帧）、摇杆都回中，安全门才放开
    p.arm_stop_hold_us = 300000U;
    p.arm_run_hold_us = 100000U;
    p.arm_stick_deadband = 0.1F;
    return p;
}();

// 遥控：只有拨杆的布局（ET08A + RF206S，8 个通道；台架上用 ET16S 按同样的通道设）。
// 通道号从 0 起（遥控器上的第 n 条是 n − 1 号）：0 右摇杆左右（副翼），1 右摇杆上下（升降），2 左摇杆上下（油门），
// 3 左摇杆左右（方向），4–7 拨杆 1–4（1、3 三档，2、4 两档）。原始值两端 353 / 1694、回中 1024（新遥控器上板实测）。
// 约定摇杆向右、向上为正。2026-12-22 新遥控器按这个布局设好后上板实测：只有右摇杆往上推原始值变小（inverted）；
// 四个拨杆拨到最上面是 353、中间 1024、最下面 1694，所以原始值小的一档记作 UP。门限取相邻两档的中点。
// 两档拨杆换档时会有约 50 ms 输出中间值（读成中档）：底盘拨杆的中档没有绑定，拨杆 4 的中档与下档同义，不影响。
inline constexpr remote::Remote::Parameters REMOTE = []
{
    remote::Remote::Parameters p{};
    const auto stick = [](std::uint8_t channel, bool inverted) noexcept
    {
        remote::Remote::Stick s{};
        s.channel = channel;
        s.minimum_raw = 353U;
        s.center_raw = 1024U;
        s.maximum_raw = 1694U;
        s.inverted = inverted;
        s.deadband = 0.05F;
        return s;
    };
    p.sticks[topics::STICK_RIGHT_X] = stick(0U, false); // 往右 1694
    p.sticks[topics::STICK_RIGHT_Y] = stick(1U, true);  // 往上 353
    p.sticks[topics::STICK_LEFT_Y] = stick(2U, false);  // 往上 1694
    p.sticks[topics::STICK_LEFT_X] = stick(3U, false);  // 往右 1694

    // 拨杆 0–3：通道 4–7。拨杆 0、2 是三档，拨杆 1、3 是两档（只用两端，门限照样）
    for (std::uint8_t index = 0U; index < 4U; ++index)
    {
        p.switches[index].channel = static_cast<std::uint8_t>(4U + index);
        p.switches[index].lower_raw = 688U;
        p.switches[index].upper_raw = 1359U;
        p.switches[index].low_position = topics::SwitchPosition::UP;
        p.switches[index].high_position = topics::SwitchPosition::DOWN;
    }

    p.frame_timeout_us = 100000U; // 100 ms 没有正常帧就当链路断了
    p.lost_burst_frames = 3U; // 200 ms 里 3 帧带丢帧标志也当断了（ET08A 关机后夹着不带标志的帧）
    p.lost_burst_window_us = 200000U;
    // 两端 353 / 1694 外留 153、106 的余量（微调、换遥控器）；超出就当坏帧，接收机出错时整帧可能是 0
    p.minimum_valid_raw = 200U;
    p.maximum_valid_raw = 1800U;
    return p;
}();

} // namespace params

#endif // PARAMS_HPP

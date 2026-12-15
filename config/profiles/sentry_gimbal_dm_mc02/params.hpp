#ifndef PARAMS_HPP
#define PARAMS_HPP

// sentry_gimbal_dm_mc02（哨兵云台节点）的参数，只含数据。
// 由步兵云台的参数复制而来：机构相关的值（零点、限位、IMU 安装方向、重力前馈）是占位，
// 装到哨兵上逐项标定后再改；PID 沿用步兵 2026-11-06 的点亮值作为起点。
// 写法：每组参数在 constexpr lambda 里逐个字段赋值，不按位置初始化；没写的字段用结构里的默认值（没有默认值的为 0）。

#include "actuator/power_outputs.hpp"
#include "actuator/safety_gate.hpp"
#include "board_link/gimbal_node.hpp"
#include "command/arbiter.hpp"
#include "gimbal/gimbal.hpp"
#include "imu/imu.hpp"
#include "pc_link/pc_link.hpp"
#include "remote/remote.hpp"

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

// IMU 的安装方向：占位（按板面原样）。装到哨兵上后按板子朝向改：云台系 x 是枪管向前、y 向左、z 向上；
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

// 云台电机：CAN1 上两台 DM-J4310（MIT 模式，2026-12-01 起 PMAX 3.14159、VMAX 30、TMAX 10；出厂 PMAX 12.5）。
// 电机 ID、主机 ID 同步兵云台（小 yaw 1 / 0x11，pitch 2 / 0x12）；传动按 1:1。
// 方向让关节与 IMU 同号（yaw 左转为正、pitch 低头为正），零点在云台水平朝前：先在电机里把零点设成水平朝前
// （断电不丢），zero_offset_rad 留 0。方向是占位，装上后逐个核对。
inline constexpr std::uint16_t YAW_ESC_ID{1U};
inline constexpr std::uint16_t YAW_MASTER_ID{0x11U};
inline constexpr device::JointMechanics YAW_MECHANICS = []
{
    device::JointMechanics p{};
    p.direction = 1;
    p.gear_ratio = 1.0F;
    p.zero_offset_rad = 0.0F;
    p.command_timeout_us = 3000U;
    return p;
}();
inline constexpr std::uint16_t PITCH_ESC_ID{2U};
inline constexpr std::uint16_t PITCH_MASTER_ID{0x12U};
inline constexpr device::JointMechanics PITCH_MECHANICS = []
{
    device::JointMechanics p{};
    p.direction = 1;
    p.gear_ratio = 1.0F;
    p.zero_offset_rad = 0.0F;
    p.command_timeout_us = 3000U;
    return p;
}();

// 云台（角速度环 → 角度环，力矩模式）。2026-11-06 上板调出的 PID（点亮用，之后换 LQR + ESO）：
// - 角速度环 kp：只开 P、逐档翻倍。pitch 在 1.6 振荡（约 49 Hz），yaw 在 3.2 振荡（约 24 Hz）；
//   陀螺静止噪声约 0.06 rad/s，kp 再大主要是放大噪声，所以离振荡点留 2.5 倍以上：pitch 0.5、yaw 0.6；
// - 角速度环积分取 kp 的 5 倍，积分上限 0.3 N·m：上限给 1 N·m 时按住再松手会攒满积分、超调约 90%；
//   托住云台只要零点几 N·m（重力矩约 0.05，齿轮箱静摩擦约 0.2）；
// - pitch 角度环 kp 20：压下 3–5° 松手约 0.15 s 回位、超调约 10%；
// - yaw 角度环 kp 8、角速度上限 3 rad/s：yaw 惯量是 pitch 的 3–5 倍，总限幅 1 N·m 下 kp 20 会打满力矩、
//   来回猛抖（约 5 Hz）；kp 8 时拨开 2–4° 约 0.5 s 回位、无超调；
// - 总限幅 1 N·m（4310 峰值 12.5 N·m，夹到手指会很疼），放宽前先重新验 yaw；
// - 重力前馈：点亮时读不出 τ_g（重力矩比摩擦小，稳态补偿力矩随摩擦在 −0.1 ~ +0.05 N·m 之间漂）；
//   2026-11-06 辨识的 G 项（四段扫描合并）是 −0.046 N·m，按它填；
// - 积分碰上库仑摩擦会慢慢"爬行"：静止时每十来秒跳一次、幅度约 0.2°。
inline constexpr gimbal::Gimbal::Parameters GIMBAL = []
{
    gimbal::Gimbal::Parameters p{};

    // yaw：小 yaw 没有滑环，按有限位处理，偏移 = IMU 的 yaw − 小 yaw 关节角。
    // 限位是占位（比步兵的 ±1.50 收窄）：量出机械两端后每边往里收约 0.07 rad
    p.tunable.yaw.angle.kp = 8.0F;
    p.tunable.yaw.angle.output_limit = 3.0F; // 角速度上限 rad/s
    p.tunable.yaw.rate.kp = 0.6F;
    p.tunable.yaw.rate.ki = 3.0F;
    p.tunable.yaw.rate.integral_limit = 0.3F;
    p.tunable.yaw.rate.output_limit = 1.0F;
    p.yaw.limited = true;
    p.yaw.minimum_rad = -0.50F;
    p.yaw.maximum_rad = 0.50F;
    p.yaw.maximum_target_rate = 6.0F; // 目标转动速度上限 rad/s（自瞄吸过去的速度、手动角速度的钳位）

    // pitch：机械限位按关节角给（水平为 0、低头为正）。
    // 限位是占位（比步兵的 −0.52 ~ +0.32 收窄）：量出挡块位置后每边往里收约 0.06 rad
    p.tunable.pitch.angle.kp = 20.0F;
    p.tunable.pitch.angle.output_limit = 6.0F;
    p.tunable.pitch.rate.kp = 0.5F;
    p.tunable.pitch.rate.ki = 2.5F;
    p.tunable.pitch.rate.integral_limit = 0.3F;
    p.tunable.pitch.rate.output_limit = 1.0F;
    p.pitch.limited = true;
    p.pitch.minimum_rad = -0.20F;
    p.pitch.maximum_rad = 0.20F;
    p.pitch.maximum_target_rate = 6.0F;

    p.tunable.pitch_gravity_newton_meter = 0.0F; // 低头方向为正，枪管一侧偏重时是负数；占位，辨识后填
    p.torque_limit_newton_meter = 1.0F;
    p.attitude_timeout_us = 10000U; // 10 ms 没有新姿态就停
    p.enable_timeout_us = 200000U;  // 200 ms 没确认就回 DISABLED
    p.command_timeout_us = 20000U; // 20 ms 收不到 command.gimbal 就按 HOLD（仲裁同一个任务里每轮都发）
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
// 操作输入用遥控（REMOTE）：没有遥控、总开关不在上档时安全门一直锁住，底盘也不会被放开。
// 不带步兵云台的 PC 直控调试模式（那种模式上电约 100 ms 就放开底盘安全门）。
inline constexpr command::Parameters COMMAND = []
{
    command::Parameters p{};
    using command::Function;
    using command::Source;
    using topics::SwitchPosition;
    const auto slot = [](Function function) noexcept { return static_cast<std::size_t>(function); };

    // RUN（放开安全门）：拨杆 0（总开关）在上档
    p.functions[slot(Function::RUN)] = {command::on_switch(Source::REMOTE, 0U, SwitchPosition::UP), command::unbound()};
    // AUTO_AIM（自瞄开关）：拨杆 1（三档）在上档；中档、下档是关
    p.functions[slot(Function::AUTO_AIM)] = {command::on_switch(Source::REMOTE, 1U, SwitchPosition::UP),
                                             command::unbound()};
    // FIRE（开火）：拨杆 2（弹性开关）按住
    p.functions[slot(Function::FIRE)] = {command::on_switch(Source::REMOTE, 2U, SwitchPosition::DOWN),
                                         command::unbound()};
    // SPIN（小陀螺）、FREE（不跟随）：操作者布局未定（负责人定），暂不绑定，运行时底盘只有 FOLLOW
    p.functions[slot(Function::SPIN)] = {command::unbound(), command::unbound()};
    p.functions[slot(Function::FREE)] = {command::unbound(), command::unbound()};

    // 手动瞄准：右摇杆 x 管 yaw、右摇杆 y 管 pitch。摇杆向右、向上为正，而 yaw 左转、pitch 低头为正，
    // 所以两个满量程都是负的（往右推 → yaw 往右转，往上推 → 抬头）；上限 6 rad/s
    p.manual.yaw_stick = topics::STICK_RIGHT_X;
    p.manual.pitch_stick = topics::STICK_RIGHT_Y;
    p.manual.yaw_rate_full_scale = -3.0F;
    p.manual.pitch_rate_full_scale = -3.0F;
    p.manual.maximum_rate = 6.0F;

    // 底盘：左摇杆 y 管前后、x 管左右。摇杆向右为正而 vy 向左为正，所以左右的满量程是负的。
    // 台架值，上车（S2）再定：满量程与合速度上限 1.5 m/s，小陀螺 4 rad/s（约 0.6 圈/秒）
    p.chassis.vx_stick = topics::STICK_LEFT_Y;
    p.chassis.vy_stick = topics::STICK_LEFT_X;
    p.chassis.vx_full_scale = 1.5F;
    p.chassis.vy_full_scale = -1.5F;
    p.chassis.maximum_speed = 1.5F;
    p.chassis.spin_rate = 4.0F;

    // PC 目标离瞄准方向超过 0.2 rad 就不接管
    p.engage_range_rad = 0.2F;
    p.input_timeout_us = 50000U; // 50 ms 收不到操作输入就当遥控断了
    // PC 目标的默认有效期。PC 按 100 Hz 发（10 ms 一帧），取 10 倍；
    // 太短的话 USB 抖一下就会"接管 → 放开 → 再接"来回闪（上限见仲裁里的 200 ms）
    p.target_timeout_us = 100000U;
    p.input_policy = command::InputPolicy::REMOTE;
    return p;
}();

// 遥控：沿用步兵云台的通道与标定（2026-11-06 上板实测）；哨兵换了遥控器或通道设置时，经 SWD 读 SBUS 原始帧核对。
// 通道号从 0 起（遥控器上的第 n 条是 n − 1 号）：0 总开关（两档），1 左摇杆上下，2 左摇杆左右，
// 3 右摇杆上下，4 右摇杆左右，11 三档开关，12 弹性开关；5–10 号没有设。
// 四个摇杆方向都是 321 / 992 / 1663（两端 / 回中）；总开关关 321、开 1663；三档开关上 1663、中 992、下 321；
// 弹性开关松开 321、按住 1663。
// 约定摇杆向右、向上为正。右 y、左 x、左 y 往正方向推时原始值变小，所以设 inverted。
inline constexpr remote::Remote::Parameters REMOTE = []
{
    remote::Remote::Parameters p{};
    const auto stick = [](std::uint8_t channel, bool inverted) noexcept
    {
        remote::Remote::Stick s{};
        s.channel = channel;
        s.minimum_raw = 321U;
        s.center_raw = 992U;
        s.maximum_raw = 1663U;
        s.inverted = inverted;
        s.deadband = 0.05F;
        return s;
    };
    p.sticks[topics::STICK_RIGHT_X] = stick(4U, false); // 往右 1663
    p.sticks[topics::STICK_RIGHT_Y] = stick(3U, true);  // 往上 321
    p.sticks[topics::STICK_LEFT_X] = stick(2U, true);   // 往右 321
    p.sticks[topics::STICK_LEFT_Y] = stick(1U, true);   // 往上 321

    // 拨杆 0：总开关，两档（两个门限相同），开 = UP
    p.switches[0].channel = 0U;
    p.switches[0].lower_raw = 992U;
    p.switches[0].upper_raw = 992U;
    p.switches[0].low_position = topics::SwitchPosition::DOWN;
    p.switches[0].high_position = topics::SwitchPosition::UP;
    // 拨杆 1：三档开关，门限取相邻两档的中点
    p.switches[1].channel = 11U;
    p.switches[1].lower_raw = 656U;
    p.switches[1].upper_raw = 1328U;
    p.switches[1].low_position = topics::SwitchPosition::DOWN;
    p.switches[1].high_position = topics::SwitchPosition::UP;
    // 拨杆 2：弹性开关，两档；按住记作 DOWN、松开记作 UP
    p.switches[2].channel = 12U;
    p.switches[2].lower_raw = 992U;
    p.switches[2].upper_raw = 992U;
    p.switches[2].low_position = topics::SwitchPosition::UP;
    p.switches[2].high_position = topics::SwitchPosition::DOWN;

    p.frame_timeout_us = 100000U; // 100 ms 没有正常帧就当链路断了
    return p;
}();

} // namespace params

#endif // PARAMS_HPP

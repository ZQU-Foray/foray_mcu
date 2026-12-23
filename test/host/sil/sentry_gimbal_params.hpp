// 由 tool/robot_model/export_chassis.py 从哨兵云台 profile 导出，不要手改。
#ifndef SIL_SENTRY_GIMBAL_PROFILE_PARAMS_HPP
#define SIL_SENTRY_GIMBAL_PROFILE_PARAMS_HPP

#include "driver/motor/joint.hpp"
#include "gimbal/dual_yaw_gimbal.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace sentry_gimbal_profile
{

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

} // namespace sentry_gimbal_profile

#endif

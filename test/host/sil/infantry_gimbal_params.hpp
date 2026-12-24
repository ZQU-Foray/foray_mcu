// 由 tool/robot_model/export_chassis.py 从步兵云台 profile 导出，不要手改。
#ifndef SIL_INFANTRY_GIMBAL_PROFILE_PARAMS_HPP
#define SIL_INFANTRY_GIMBAL_PROFILE_PARAMS_HPP

#include "driver/motor/joint.hpp"
#include "gimbal/fold_gimbal.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace infantry_gimbal_profile
{

inline constexpr std::array<std::uint8_t, 4> GIMBAL_ESC_ID{1U, 2U, 3U, 4U};
inline constexpr std::array<device::JointMechanics, 4> GIMBAL_MECHANICS = []
{
    std::array<device::JointMechanics, 4> p{};
    for (device::JointMechanics &joint : p)
    {
        joint.direction = 1;
        joint.gear_ratio = 1.0F;
        joint.zero_offset_rad = 0.0F;
        joint.command_timeout_us = 3000U;
    }
    p[3].gear_ratio = 48.0F / 22.0F; // pitch：电机 22T 带 48T
    // 上电认圈用的行程中点（范围见下面的 posture）：折叠 0…2.68，pitch 收起与展开合起来 −1.75…0.45
    p[2].travel_center_rad = 1.34F;
    p[3].travel_center_rad = -0.65F;
    return p;
}();

// 折叠云台（关节空间，按编码器与电机角速度闭环；外挂陀螺仪未定）。每个关节两种控制律，law 选：
// 0 串级 PID（角度环 rad → rad/s，角速度环 rad/s → N·m，冻结），1 LQR + ESO（b₀ 按 gimbal_model.hpp 的惯量表插值）。
// 台架上逐关节把 law 写 1 切过去，确认后改默认；软件在环默认用 1。
// 形态范围与增益取软件在环的值（tool/robot_model/demo_infantry.py，Decision-20261220-01），
// 机构范围待设计者核对，增益上车重新整定。
// 力矩上限先按台架取 3 N·m（电机侧；仿真里用 7），看过实测的量程与行为再放宽。
// 模型几何（链、折叠四连杆与等效惯量表）不在这里：由 tool/robot_model/export_gimbal.py 生成到同目录的
// gimbal_model.hpp，组合根把它填进 chain、posture.four_bar 与 inertia。
inline constexpr gimbal::FoldGimbal::Parameters GIMBAL = []
{
    gimbal::FoldGimbal::Parameters p{};
    constexpr float MOTOR_TORQUE_LIMIT{3.0F};
    constexpr float PITCH_RATIO{48.0F / 22.0F};

    // 大 yaw：带着整个上装
    p.tunable.big_yaw.angle.kp = 25.0F;
    p.tunable.big_yaw.angle.output_limit = 12.0F;
    p.tunable.big_yaw.rate.kp = 3.0F;
    p.tunable.big_yaw.rate.ki = 30.0F;
    p.tunable.big_yaw.rate.integral_limit = 1.5F;
    p.tunable.big_yaw.rate.output_limit = MOTOR_TORQUE_LIMIT;
    // 小 yaw
    p.tunable.small_yaw.angle.kp = 40.0F;
    p.tunable.small_yaw.angle.output_limit = 15.0F;
    p.tunable.small_yaw.rate.kp = 0.8F;
    p.tunable.small_yaw.rate.ki = 10.0F;
    p.tunable.small_yaw.rate.integral_limit = 0.5F;
    p.tunable.small_yaw.rate.output_limit = MOTOR_TORQUE_LIMIT;
    // 折叠电机：负载只有曲柄，转子惯量占大头
    p.tunable.fold.angle.kp = 40.0F;
    p.tunable.fold.angle.output_limit = 8.0F;
    p.tunable.fold.rate.kp = 0.25F;
    p.tunable.fold.rate.ki = 3.0F;
    p.tunable.fold.rate.integral_limit = 0.3F;
    p.tunable.fold.rate.output_limit = MOTOR_TORQUE_LIMIT;
    // pitch（关节侧）
    p.tunable.pitch.angle.kp = 40.0F;
    p.tunable.pitch.angle.output_limit = 10.0F;
    p.tunable.pitch.rate.kp = 1.2F;
    p.tunable.pitch.rate.ki = 15.0F;
    p.tunable.pitch.rate.integral_limit = 0.8F;
    p.tunable.pitch.rate.output_limit = MOTOR_TORQUE_LIMIT * PITCH_RATIO;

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
    p.tunable.lqr = {lqr(45.0F, 12.0F, MOTOR_TORQUE_LIMIT),                // 大 yaw：带着整个上装
                     lqr(60.0F, 15.0F, MOTOR_TORQUE_LIMIT),                // 小 yaw
                     lqr(30.0F, 8.0F, MOTOR_TORQUE_LIMIT),                 // 折叠电机（电机角）
                     lqr(60.0F, 10.0F, MOTOR_TORQUE_LIMIT * PITCH_RATIO)}; // pitch（关节侧）
    for (std::uint32_t &law : p.tunable.law)
    {
        law = static_cast<std::uint32_t>(gimbal::FoldGimbal::Law::PID);
    }

    // 姿态管理：初值取自整车模型（tool/robot_model/infantry/report.md §3、§4）
    p.posture.stowed_motor_rad = 0.0F; // CAD 位姿就是收起
    p.posture.deployed_motor_rad =
        2.6616F; // 152.5°：离输出死点 154.36° 留 1.86°（超调约 0.3°、零点标定误差约 0.5°），传动比约 0.045
    p.posture.deployed_limit_motor_rad = 2.6854F; // 153.86°：死点 154.36° 往回留零点标定误差约 0.5°，越过就撤销锁止
    p.posture.fold_rate_rad_per_second = 3.0F; // 折叠电机侧
    p.posture.fold_acceleration_rad_per_second2 = 12.0F;
    p.posture.settle_tolerance_rad = 0.03F;
    p.posture.settle_time_s = 0.15F;
    p.posture.follow_window_rad = 0.6F; // 底盘与大 yaw 的夹角上限，约 34°，待定
    // 收起时大 yaw 相对底盘的硬上限，任何底盘模式都生效。模型整圈扫描：收起时 |θ| 到 126° 枪管压到车尾，124° 以内
    // 与 0 位同样有 4.3 mm 以上；取与跟随窗口相同的 34°，留 90° 余量给跟踪误差与外力
    p.posture.stowed_yaw_window_rad = 0.6F;
    p.posture.big_yaw_rate_rad_per_second = 6.0F;
    p.posture.big_yaw_acceleration_rad_per_second2 = 12.0F;
    p.posture.big_yaw_resync_rad = 1.57F; // 目标与实测差 90° 视为失步，从实测重来
    p.posture.spin_stop_rate = 0.6F;
    p.posture.small_yaw_stowed = {-0.6F, 0.6F}; // 收纳时小 yaw 锁在零位，这个范围只给参数检查用
    p.posture.small_yaw_deployed = {-0.6F, 0.6F};
    p.posture.pitch_stowed = {-0.6F, 0.45F}; // 收起时 pitch 固定在承托位 0，这个范围只给单关节激励与参数检查用
    // 折叠 61.15° 时枪管抬头 39°、低头 9.9°。模型里最坏的大小 yaw 组合低头 14.2° 就碰到发射机构下方的固定板，
    // 先用保守的固定上限，实测机械余量后再定
    p.posture.pitch_deployed = {-1.75F, -0.895F};
    p.posture.transition_barrel_pitch_rad =
        0.0F; // pitch 锁着（收起、折叠变化中）时枪管保持水平，收起时 pitch 关节就是 0
    p.posture.transition_tracking_tolerance_rad =
        0.12F; // 折叠移动时 pitch、大小 yaw 的跟踪误差上限：仿真里正常最多 0.042 rad
    p.posture.transition_tracking_time_s = 0.05F;
    p.posture.fold_stall_time_s =
        0.5F; // 折叠电机跟不上曲线（超过上面的容差）这么久判为卡住：仿真里正常最多差 0.016 rad
    p.posture.settle_timeout_s = 2.0F; // 到位保持这么久没完成判为卡住：仿真里正常 0.15 s 就完成

    p.torque_limit_newton_meter = {
        MOTOR_TORQUE_LIMIT, MOTOR_TORQUE_LIMIT, MOTOR_TORQUE_LIMIT, MOTOR_TORQUE_LIMIT * PITCH_RATIO};
    p.maximum_target_rate = 6.0F; // 目标转动速度上限 rad/s（自瞄吸过去的速度、手动角速度的钳位）
    p.maximum_yaw_lead_rad = 1.57F; // RATE：yaw 目标最多领先枪管 90°
    // 收纳航向保持：yaw 目标限 1.5 rad/s、3 rad/s²（底盘自转上限 2 rad/s、角加速度 4 rad/s²，留余量跟得上）
    p.stowed_yaw_rate_rad_per_second = 1.5F;
    p.stowed_yaw_acceleration_rad_per_second2 = 3.0F;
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

} // namespace infantry_gimbal_profile

#endif

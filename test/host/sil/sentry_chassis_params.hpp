// 由 tool/robot_model/export_chassis.py 从哨兵底盘 profile 导出，不要手改。
#ifndef SIL_SENTRY_CHASSIS_PARAMS_HPP
#define SIL_SENTRY_CHASSIS_PARAMS_HPP

#include "chassis/chassis.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace sentry_chassis
{

inline constexpr std::array<std::uint8_t, 4> WHEEL_ESC_ID{1U, 2U, 3U, 4U};

// 轮关节的最大力矩与最大转速：驱动与底盘能力用同一份。
// 与步兵底盘的车轮相同：机械上限取手册堵转 3.69 N·m，连续额定 2.46 由转速环的输出限幅管
inline constexpr float WHEEL_MAXIMUM_TORQUE_NEWTON_METER{3.69F};
inline constexpr float WHEEL_MAXIMUM_SPEED_RAD_PER_SECOND{30.0F};

inline constexpr std::array<device::JointMechanics, 4> WHEEL_MECHANICS = []
{
    std::array<device::JointMechanics, 4> p{};
    for (device::JointMechanics &wheel : p)
    {
        wheel.gear_ratio = 1.0F; // 268/17 已含在电机型号里，轮子直接装在输出轴上
        wheel.command_timeout_us = 3000U;
        wheel.maximum_torque_newton_meter = WHEEL_MAXIMUM_TORQUE_NEWTON_METER;
    }
    // 方向：轮子正转时，轮心要朝下面 CHASSIS 里写的 direction_rad（绕车体逆时针的切向）走。
    // 负责人 2026-12-23：电机 ID 与安装方向同步兵。步兵装车标定（左侧电机正转车向前、右侧向后）说明电机正转
    // 是绕"指向车外的轴"右手转；全向轮的轴指向车外的对角线，这样转时轮心走顺时针切向，所以四个都取 −1。
    // 推导值，架空逐个核对一次
    p[0].direction = -1; // 左上（ID 1）
    p[1].direction = -1; // 左下（ID 2）
    p[2].direction = -1; // 右下（ID 3）
    p[3].direction = -1; // 右上（ID 4）
    return p;
}();

inline constexpr chassis::OmniChassis::Parameters CHASSIS = []
{
    using chassis::OmniChassis;
    constexpr float PI{3.14159265359F};
    OmniChassis::Parameters p{};

    // 增益是同一型号（268:17）的台架空载整定值；装车后在轮子上复调
    chassis::Gains speed{};
    speed.kp = 0.5F;
    speed.ki = 2.5F;
    // 积分限幅要盖得住传动损耗：步兵同型电机的架空辨识在 5 rad/s 附近约 1 N·m，0.3 N·m 时落地车速只有请求的一半到七成（仿真）
    speed.integral_limit = 1.5F;
    speed.output_limit = 2.46F;
    chassis::Gains position{}; // 只有手动模式用
    position.kp = 8.0F;
    position.kd = 0.5F;
    position.output_limit = 10.0F;
    for (std::size_t wheel = 0U; wheel < OmniChassis::WHEEL_COUNT; ++wheel)
    {
        p.tunable.speed[wheel] = speed;
        p.tunable.position[wheel] = position;
        p.maximum_torque_newton_meter[wheel] = WHEEL_MAXIMUM_TORQUE_NEWTON_METER;
        p.maximum_speed_rad_per_second[wheel] = WHEEL_MAXIMUM_SPEED_RAD_PER_SECOND;
    }
    p.tunable.default_dt_seconds = 0.001F;
    p.manual_lease_us = 300000U; // 调试器手动指令 300 ms 没续租（sequence 没加 1）就作废

    // 轮"力矩前馈 + 一阶 LADRC"：b₀ 按整车模型估的架空惯量取 255（转子折到轮轴约 0.0029 kg·m²，沿用步兵同型号的
    // 架空辨识，加上全向轮约 0.0010），架空辨识后改；落地后的等效惯量更大，落地实测后再换。前馈先取 0、交给 ESO。
    // 修正量的下限 c₀ 取速度环输出上限。默认仍用 PID，调试器把 wheel[i].law 写 1 即切过去。
    chassis::WheelLadrc wheel_ladrc{};
    wheel_ladrc.law = static_cast<std::uint32_t>(chassis::WheelLaw::PID);
    wheel_ladrc.input_gain = 255.0F;
    wheel_ladrc.observer_bandwidth = 200.0F;
    wheel_ladrc.control_bandwidth = 20.0F;
    wheel_ladrc.compensation_gain = 1.0F;
    wheel_ladrc.correction_floor = 2.46F;
    wheel_ladrc.correction_ratio = 0.3F;
    wheel_ladrc.viscous_newton_meter_second = 0.0F;
    wheel_ladrc.friction_newton_meter = 0.0F;
    wheel_ladrc.friction_speed = 0.5F;
    for (chassis::WheelLadrc &wheel : p.tunable.wheel)
    {
        wheel = wheel_ladrc;
    }

    // 几何取自整车模型（tool/robot_model/sentry，2026-12-21 从 CAD 量）：轮心在 (±0.2022, ±0.2022) m（车体系，
    // 原点在大 yaw 轴上），轮半径 0.0652 m（滚子外缘）。实车量过后再核对。
    // 滚动正方向都取逆时针的切向：四台电机朝外同向安装时，四个轮子都正转 = 车体逆时针转
    p.tunable.drive.wheels[0] = {0.2022F, 0.2022F, 0.75F * PI};    // 左上
    p.tunable.drive.wheels[1] = {-0.2022F, 0.2022F, -0.75F * PI};  // 左下
    p.tunable.drive.wheels[2] = {-0.2022F, -0.2022F, -0.25F * PI}; // 右下
    p.tunable.drive.wheels[3] = {0.2022F, -0.2022F, 0.25F * PI};   // 右上
    p.tunable.drive.wheel_radius_m = 0.0652F;
    // 速度与加速度先按落地低速给，上车后逐步放开
    p.tunable.drive.maximum_wheel_speed_mps = 1.50F; // ≤ 0.0652 × 30 = 1.96
    p.tunable.drive.maximum_speed_mps = 0.50F;
    p.tunable.drive.maximum_rate_rad_per_second = 2.0F;
    p.tunable.drive.acceleration_mps2 = 1.0F;
    p.tunable.drive.angular_acceleration_rad_per_second2 = 4.0F;
    p.tunable.drive.follow_kp = 4.0F;
    p.tunable.drive.follow_kd = 0.2F;
    p.tunable.drive.extrapolation_limit_us = 10000U;

    // 整车模式关着：轮子方向与几何标定完之前只用手动模式
    p.tunable.vehicle.enabled = 0U;
    p.tunable.vehicle.command_timeout_us = 30000U;
    return p;
}();

} // namespace sentry_chassis

#endif

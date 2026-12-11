#ifndef CHASSIS_DRIVE_HPP
#define CHASSIS_DRIVE_HPP

#include "hal/os/clock.hpp"
#include "lib/kinematics/swerve.hpp"
#include "topics/command.hpp"

#include <array>
#include <cstddef>

// 底盘的整车指令换算：云台系的速度指令 → 钳位、加速度斜坡 → 按 θ 转到车体系 → 舵轮逆解。
// 纯计算：不碰关节、不碰 topic 实例、不读时间，任务与宿主测试里都能用。

namespace chassis
{

/**
 * @brief 整车速度指令 → 四个模块的轮速与舵角。
 *
 * - 平移与自转的加速度斜坡都加在云台系：小陀螺时云台系的目标不随底盘转动，斜坡才不会一直追一个转动的方向。
 * - 逆解的"当前舵角"由调用方给上一拍的目标：用实测值的话，零速保持会把实测当目标、舵没有回复力。
 * - 对位（aligning）时不走斜坡，舵角按钳位后的目标速度算，轮速给 0。
 */
class Drive final
{
  public:
    static constexpr std::size_t MODULE_COUNT{kinematics::Swerve::MODULE_COUNT};

    /** 全是 32 位量（调试器在线改），放在 Chassis::Parameters 里。 */
    struct Parameters
    {
        std::array<kinematics::ModulePosition, MODULE_COUNT> modules; // m，车体系，顺序同关节
        float wheel_radius_m;
        float maximum_wheel_speed_mps; // 单轮线速度上限（逆解的饱和缩放）
        float standstill_speed_mps;    // 模块速度低于它就保持舵角
        float maximum_speed_mps;       // 平移指令上限（合速度）
        float maximum_rate_rad_per_second;
        float acceleration_mps2; // 平移指令的加速度上限（在云台系里限）
        float angular_acceleration_rad_per_second2;
        float follow_kp;                              // FOLLOW：wz = kp·θ + kd·θ̇，1/s
        float follow_kd;                              // 无量纲
        hal::os::Microseconds extrapolation_limit_us; // θ 最多往前推这么久
    };

    struct Input
    {
        topics::command::ChassisMode mode; // FOLLOW、SPIN、FREE；DISABLED 返回 false
        float vx;                          // m/s，云台系
        float vy;
        float wz;                     // rad/s，SPIN、FREE 用，FOLLOW 忽略
        float yaw_joint_rad;          // θ
        float yaw_joint_rate;         // θ̇
        hal::os::Microseconds age_us; // 现在离 θ 的时刻过了多久（调用方保证不为负）
    };

    struct Output
    {
        float yaw_joint_rad;                 // 外推后的 θ，回绕到 [−π, π)
        kinematics::ChassisVelocity target;  // 车体系，钳位后、斜坡前
        kinematics::ChassisVelocity command; // 车体系，这一拍交给逆解的（对位时 = target，运行时是斜坡后的）
        std::array<kinematics::ModuleState, MODULE_COUNT> modules; // 逆解：轮线速度（对位时为 0）与目标舵角
        std::array<float, MODULE_COUNT> wheel_rad_per_second;      // 线速度 / 轮半径（对位时为 0）
    };

    /** 参数是否可用：Swerve 的配置能初始化，其余是有限正数（跟随增益可以为零）。 */
    [[nodiscard]] static bool parameters_valid(const Parameters &parameters) noexcept;

    [[nodiscard]] bool init(const Parameters &parameters) noexcept; // 斜坡清零

    [[nodiscard]] bool retune(const Parameters &parameters) noexcept; // 斜坡保留

    void reset() noexcept; // 斜坡清零

    /**
     * @brief 算一拍。
     * @param reference_steer_rad 逆解的"当前舵角"：调用方给上一拍的舵目标。
     * @param aligning true 时不走斜坡（斜坡清零），舵角按钳位后的目标速度算，轮速给 0。
     * @return 参数、输入、dt 非法，模式是 DISABLED，或逆解失败时返回 false：output 和斜坡都不动。
     */
    [[nodiscard]] bool update(const Input &input,
                              const std::array<float, MODULE_COUNT> &reference_steer_rad,
                              bool aligning,
                              float dt,
                              Output &output) noexcept;

    /** 轮速里程计：轮关节角速度与舵角（回绕的）→ 车体系速度。 */
    [[nodiscard]] bool odometry(const std::array<float, MODULE_COUNT> &wheel_rad_per_second,
                                const std::array<float, MODULE_COUNT> &steer_rad,
                                kinematics::ChassisVelocity &velocity) const noexcept;

  private:
    [[nodiscard]] static kinematics::Swerve::Config swerve_config(const Parameters &parameters) noexcept;

    kinematics::Swerve swerve_{};
    Parameters parameters_{};
    float ramp_vx_{0.0F}; // 云台系
    float ramp_vy_{0.0F};
    float ramp_wz_{0.0F};
    bool initialized_{false};
};

} // namespace chassis

#endif // CHASSIS_DRIVE_HPP

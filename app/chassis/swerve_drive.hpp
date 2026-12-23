#ifndef CHASSIS_SWERVE_DRIVE_HPP
#define CHASSIS_SWERVE_DRIVE_HPP

#include "chassis/command_shaper.hpp"
#include "hal/os/clock.hpp"
#include "lib/kinematics/swerve.hpp"
#include "middleware/param/field.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// 舵轮底盘的策略：整形后的车体系速度 → 舵轮逆解。四个轮 + 四个舵。
// 纯计算：不碰关节、不碰 topic 实例、不读时间，任务与宿主测试里都能用。

namespace chassis
{

/**
 * @brief 整车速度指令 → 四个模块的轮速与舵角（BasicChassis 的策略）。
 *
 * - 钳位、跟随、斜坡与转到车体系由 CommandShaper 做。
 * - 逆解的"当前舵角"由调用方给上一拍的目标：用实测值的话，零速保持会把实测当目标、舵没有回复力。
 * - 对位（aligning）时不走斜坡，舵角按钳位后的目标速度算，轮速给 0。
 */
class SwerveDrive final
{
  public:
    static constexpr std::size_t MODULE_COUNT{kinematics::Swerve::MODULE_COUNT};
    static constexpr std::size_t WHEEL_COUNT{MODULE_COUNT};
    static constexpr std::size_t STEER_COUNT{MODULE_COUNT};

    using Input = DriveInput;

    /** 全是 32 位量（调试器在线改），放在底盘的 Tunable 里。 */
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

    /** 整车模式的参数。 */
    struct VehicleParameters
    {
        std::uint32_t enabled;                    // 0：整车模式关着，1：开
        float align_tolerance_rad;                // 四个舵误差都不超过它，就从 ALIGN 进 RUN
        float steer_rate_feedforward;             // 舵速前馈系数，0 = 关
        hal::os::Microseconds command_timeout_us; // 这么久收不到 command.chassis 就停
        // ALIGN 最长这么久：云台在转时舵的目标一直变，可能一直进不了容差；到时直接进 RUN，
        // 轮速照样按 cos(舵误差) 缩。0 表示不限
        hal::os::Microseconds align_timeout_us;
    };

    /** Parameters 的可调字段，偏移相对 Parameters。 */
    static constexpr std::array<param::Field, 18> PARAMETER_FIELDS{{
        {"drive.modules[0].x",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, modules), sizeof(kinematics::ModulePosition), 0U) +
             offsetof(kinematics::ModulePosition, x)},
        {"drive.modules[0].y",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, modules), sizeof(kinematics::ModulePosition), 0U) +
             offsetof(kinematics::ModulePosition, y)},
        {"drive.modules[1].x",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, modules), sizeof(kinematics::ModulePosition), 1U) +
             offsetof(kinematics::ModulePosition, x)},
        {"drive.modules[1].y",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, modules), sizeof(kinematics::ModulePosition), 1U) +
             offsetof(kinematics::ModulePosition, y)},
        {"drive.modules[2].x",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, modules), sizeof(kinematics::ModulePosition), 2U) +
             offsetof(kinematics::ModulePosition, x)},
        {"drive.modules[2].y",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, modules), sizeof(kinematics::ModulePosition), 2U) +
             offsetof(kinematics::ModulePosition, y)},
        {"drive.modules[3].x",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, modules), sizeof(kinematics::ModulePosition), 3U) +
             offsetof(kinematics::ModulePosition, x)},
        {"drive.modules[3].y",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, modules), sizeof(kinematics::ModulePosition), 3U) +
             offsetof(kinematics::ModulePosition, y)},
        {"drive.wheel_radius_m", param::FieldType::FLOAT, offsetof(Parameters, wheel_radius_m)},
        {"drive.maximum_wheel_speed_mps", param::FieldType::FLOAT, offsetof(Parameters, maximum_wheel_speed_mps)},
        {"drive.standstill_speed_mps", param::FieldType::FLOAT, offsetof(Parameters, standstill_speed_mps)},
        {"drive.maximum_speed_mps", param::FieldType::FLOAT, offsetof(Parameters, maximum_speed_mps)},
        {"drive.maximum_rate_rad_per_second",
         param::FieldType::FLOAT,
         offsetof(Parameters, maximum_rate_rad_per_second)},
        {"drive.acceleration_mps2", param::FieldType::FLOAT, offsetof(Parameters, acceleration_mps2)},
        {"drive.angular_acceleration_rad_per_second2",
         param::FieldType::FLOAT,
         offsetof(Parameters, angular_acceleration_rad_per_second2)},
        {"drive.follow_kp", param::FieldType::FLOAT, offsetof(Parameters, follow_kp)},
        {"drive.follow_kd", param::FieldType::FLOAT, offsetof(Parameters, follow_kd)},
        {"drive.extrapolation_limit_us", param::FieldType::UINT32, offsetof(Parameters, extrapolation_limit_us)},
    }};

    /** VehicleParameters 的可调字段，偏移相对 VehicleParameters。 */
    static constexpr std::array<param::Field, 5> VEHICLE_FIELDS{{
        {"vehicle.enabled", param::FieldType::UINT32, offsetof(VehicleParameters, enabled)},
        {"vehicle.align_tolerance_rad", param::FieldType::FLOAT, offsetof(VehicleParameters, align_tolerance_rad)},
        {"vehicle.steer_rate_feedforward",
         param::FieldType::FLOAT,
         offsetof(VehicleParameters, steer_rate_feedforward)},
        {"vehicle.command_timeout_us", param::FieldType::UINT32, offsetof(VehicleParameters, command_timeout_us)},
        {"vehicle.align_timeout_us", param::FieldType::UINT32, offsetof(VehicleParameters, align_timeout_us)},
    }};

    struct Output
    {
        float yaw_joint_rad;                // 外推后的 θ，回绕到 [−π, π)
        kinematics::ChassisVelocity target; // 车体系，钳位后、斜坡前
        kinematics::ChassisVelocity command; // 车体系，这一拍交给逆解的（对位时 = target，运行时是斜坡后的）
        std::array<kinematics::ModuleState, MODULE_COUNT> modules; // 逆解：轮线速度（对位时为 0）与目标舵角
        std::array<float, MODULE_COUNT> wheel_rad_per_second; // 线速度 / 轮半径（对位时为 0）
    };

    /** 参数是否可用：Swerve 的配置能初始化，其余是有限正数（跟随增益可以为零）。 */
    [[nodiscard]] static bool parameters_valid(const Parameters &parameters) noexcept;

    /** 舵对位与前馈的参数是否可用；enabled 与超时由底盘能力检查。 */
    [[nodiscard]] static bool vehicle_valid(const VehicleParameters &parameters) noexcept;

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
    CommandShaper shaper_{};
    bool initialized_{false};
};

} // namespace chassis

#endif // CHASSIS_SWERVE_DRIVE_HPP

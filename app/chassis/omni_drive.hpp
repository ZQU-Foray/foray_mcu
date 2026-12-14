#ifndef CHASSIS_OMNI_DRIVE_HPP
#define CHASSIS_OMNI_DRIVE_HPP

#include "chassis/command_shaper.hpp"
#include "hal/os/clock.hpp"
#include "lib/kinematics/omni.hpp"
#include "middleware/param/field.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// 全向轮底盘的策略：整形后的车体系速度 → 四个全向轮的轮速。没有舵。
// 纯计算：不碰关节、不碰 topic 实例、不读时间，任务与宿主测试里都能用。

namespace chassis
{

/**
 * @brief 整车速度指令 → 四个全向轮的轮速（BasicChassis 的策略）。
 *
 * - 钳位、跟随、斜坡与转到车体系由 CommandShaper 做。
 * - 没有舵：底盘能力不停留在 ALIGN，舵相关的参数与代码都没有。
 */
class OmniDrive final
{
  public:
    static constexpr std::size_t WHEEL_COUNT{kinematics::Omni::WHEEL_COUNT};
    static constexpr std::size_t STEER_COUNT{0U};

    using Input = DriveInput;

    /** 全是 32 位量（调试器在线改），放在底盘的 Tunable 里。 */
    struct Parameters
    {
        std::array<kinematics::OmniWheel, WHEEL_COUNT> wheels; // 车体系，顺序同关节
        float wheel_radius_m;
        float maximum_wheel_speed_mps; // 单轮线速度上限（逆解的饱和缩放）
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
        hal::os::Microseconds command_timeout_us; // 这么久收不到 command.chassis 就停
    };

    /** Parameters 的可调字段，偏移相对 Parameters。 */
    static constexpr std::array<param::Field, 21> PARAMETER_FIELDS{{
        {"drive.wheels[0].x",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, wheels), sizeof(kinematics::OmniWheel), 0U) +
             offsetof(kinematics::OmniWheel, x)},
        {"drive.wheels[0].y",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, wheels), sizeof(kinematics::OmniWheel), 0U) +
             offsetof(kinematics::OmniWheel, y)},
        {"drive.wheels[0].direction_rad",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, wheels), sizeof(kinematics::OmniWheel), 0U) +
             offsetof(kinematics::OmniWheel, direction_rad)},
        {"drive.wheels[1].x",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, wheels), sizeof(kinematics::OmniWheel), 1U) +
             offsetof(kinematics::OmniWheel, x)},
        {"drive.wheels[1].y",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, wheels), sizeof(kinematics::OmniWheel), 1U) +
             offsetof(kinematics::OmniWheel, y)},
        {"drive.wheels[1].direction_rad",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, wheels), sizeof(kinematics::OmniWheel), 1U) +
             offsetof(kinematics::OmniWheel, direction_rad)},
        {"drive.wheels[2].x",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, wheels), sizeof(kinematics::OmniWheel), 2U) +
             offsetof(kinematics::OmniWheel, x)},
        {"drive.wheels[2].y",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, wheels), sizeof(kinematics::OmniWheel), 2U) +
             offsetof(kinematics::OmniWheel, y)},
        {"drive.wheels[2].direction_rad",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, wheels), sizeof(kinematics::OmniWheel), 2U) +
             offsetof(kinematics::OmniWheel, direction_rad)},
        {"drive.wheels[3].x",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, wheels), sizeof(kinematics::OmniWheel), 3U) +
             offsetof(kinematics::OmniWheel, x)},
        {"drive.wheels[3].y",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, wheels), sizeof(kinematics::OmniWheel), 3U) +
             offsetof(kinematics::OmniWheel, y)},
        {"drive.wheels[3].direction_rad",
         param::FieldType::FLOAT,
         param::element_offset(offsetof(Parameters, wheels), sizeof(kinematics::OmniWheel), 3U) +
             offsetof(kinematics::OmniWheel, direction_rad)},
        {"drive.wheel_radius_m", param::FieldType::FLOAT, offsetof(Parameters, wheel_radius_m)},
        {"drive.maximum_wheel_speed_mps", param::FieldType::FLOAT, offsetof(Parameters, maximum_wheel_speed_mps)},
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
    static constexpr std::array<param::Field, 2> VEHICLE_FIELDS{{
        {"vehicle.enabled", param::FieldType::UINT32, offsetof(VehicleParameters, enabled)},
        {"vehicle.command_timeout_us", param::FieldType::UINT32, offsetof(VehicleParameters, command_timeout_us)},
    }};

    struct Output
    {
        float yaw_joint_rad;                                 // 外推后的 θ，回绕到 [−π, π)
        kinematics::ChassisVelocity target;                  // 车体系，钳位后、斜坡前
        kinematics::ChassisVelocity command;                 // 车体系，这一拍交给逆解的
        std::array<float, WHEEL_COUNT> wheel_rad_per_second; // 线速度 / 轮半径（aligning 时为 0）
    };

    /** 参数是否可用：运动学能初始化，其余是有限正数（跟随增益可以为零）。 */
    [[nodiscard]] static bool parameters_valid(const Parameters &parameters) noexcept;

    /** 没有舵对位与前馈的参数要查；enabled 与超时由底盘能力检查。 */
    [[nodiscard]] static constexpr bool vehicle_valid(const VehicleParameters &) noexcept
    {
        return true;
    }

    [[nodiscard]] bool init(const Parameters &parameters) noexcept; // 斜坡清零

    [[nodiscard]] bool retune(const Parameters &parameters) noexcept; // 斜坡保留

    void reset() noexcept; // 斜坡清零

    /**
     * @brief 算一拍。
     * @param reference_steer_rad 没有舵，空数组：只为与其他策略的写法相同。
     * @param aligning true（使能的那一拍）时不走斜坡（斜坡清零），轮速给 0。
     * @return 参数、输入、dt 非法，模式是 DISABLED，或逆解失败时返回 false：output 和斜坡都不动。
     */
    [[nodiscard]] bool update(const Input &input,
                              const std::array<float, STEER_COUNT> &reference_steer_rad,
                              bool aligning,
                              float dt,
                              Output &output) noexcept;

    /** 轮速里程计：轮关节角速度 → 车体系速度。 */
    [[nodiscard]] bool odometry(const std::array<float, WHEEL_COUNT> &wheel_rad_per_second,
                                const std::array<float, STEER_COUNT> &steer_rad,
                                kinematics::ChassisVelocity &velocity) const noexcept;

  private:
    kinematics::Omni omni_{};
    Parameters parameters_{};
    CommandShaper shaper_{};
    bool initialized_{false};
};

} // namespace chassis

#endif // CHASSIS_OMNI_DRIVE_HPP

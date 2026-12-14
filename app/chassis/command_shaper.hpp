#ifndef CHASSIS_COMMAND_SHAPER_HPP
#define CHASSIS_COMMAND_SHAPER_HPP

#include "hal/os/clock.hpp"
#include "lib/kinematics/kinematics.hpp"
#include "topics/command.hpp"

// 整车指令的整形，各种轮式底盘共用：云台系的速度指令 → 钳位、跟随、加速度斜坡 → 按 θ 转到车体系。
// 纯计算：不碰关节、不碰 topic 实例、不读时间。

namespace chassis
{

/** 一拍的整车指令：command.chassis 的内容加上它的年龄。 */
struct DriveInput
{
    topics::command::ChassisMode mode; // FOLLOW、SPIN、FREE；DISABLED 返回 false
    float vx;                          // m/s，云台系
    float vy;
    float wz;                     // rad/s，SPIN、FREE 用，FOLLOW 忽略
    float yaw_joint_rad;          // θ
    float yaw_joint_rate;         // θ̇
    hal::os::Microseconds age_us; // 现在离 θ 的时刻过了多久（调用方保证不为负）
};

/**
 * @brief 云台系的速度指令 → 车体系的目标与这一拍交给逆解的速度。
 *
 * - 平移与自转的加速度斜坡都加在云台系：小陀螺时云台系的目标不随底盘转动，斜坡才不会一直追一个转动的方向。
 * - shape() 不改状态，逆解成功后调用方再 commit()：失败的那一拍斜坡不动。
 * - 对位（aligning）时不走斜坡，直接用钳位后的目标。
 */
class CommandShaper final
{
  public:
    struct Parameters
    {
        float maximum_speed_mps; // 平移指令上限（合速度）
        float maximum_rate_rad_per_second;
        float acceleration_mps2; // 平移指令的加速度上限（在云台系里限）
        float angular_acceleration_rad_per_second2;
        float follow_kp;                              // FOLLOW：wz = kp·θ + kd·θ̇，1/s
        float follow_kd;                              // 无量纲
        hal::os::Microseconds extrapolation_limit_us; // θ 最多往前推这么久
    };

    struct Result
    {
        float yaw_joint_rad;                 // 外推后的 θ，回绕到 [−π, π)
        kinematics::ChassisVelocity target;  // 车体系，钳位后、斜坡前
        kinematics::ChassisVelocity command; // 车体系，这一拍交给逆解的（对位时 = target）
        kinematics::ChassisVelocity ramp;    // 云台系，commit() 之后的斜坡状态
    };

    /** 从策略的参数里取出整形用的几项：各策略把它们平铺在自己的参数里，字段名相同。 */
    template <typename DriveParameters>
    [[nodiscard]] static constexpr Parameters from(const DriveParameters &parameters) noexcept
    {
        return Parameters{parameters.maximum_speed_mps,
                          parameters.maximum_rate_rad_per_second,
                          parameters.acceleration_mps2,
                          parameters.angular_acceleration_rad_per_second2,
                          parameters.follow_kp,
                          parameters.follow_kd,
                          parameters.extrapolation_limit_us};
    }

    /** 限值是有限正数，跟随增益有限、可以为零。 */
    [[nodiscard]] static bool parameters_valid(const Parameters &parameters) noexcept;

    /** 换参数，斜坡保留：免得调参把正在加的车速打断。调用方先检查参数。 */
    void configure(const Parameters &parameters) noexcept;

    void reset() noexcept; // 斜坡清零

    /** @return 输入或 dt 非法、模式是 DISABLED 时返回 false，result 不动。 */
    [[nodiscard]] bool shape(const DriveInput &input, bool aligning, float dt, Result &result) const noexcept;

    /** 逆解成功后提交这一拍的斜坡。 */
    void commit(const Result &result) noexcept;

  private:
    Parameters parameters_{};
    kinematics::ChassisVelocity ramp_{}; // 云台系
};

} // namespace chassis

#endif // CHASSIS_COMMAND_SHAPER_HPP

#ifndef CHASSIS_TYPES_HPP
#define CHASSIS_TYPES_HPP

#include "lib/kinematics/kinematics.hpp"

#include <cstdint>

// 轮式底盘各构型共用的类型：与轮数、舵数和运动学都无关。

namespace chassis
{

/** 逐关节手动模式里一个关节的控制方式。 */
enum class Mode : std::uint32_t
{
    TORQUE = 0U,
    SPEED = 1U,
    POSITION = 2U
};

/** 底盘这一拍处于什么阶段。前三个取值与 topics::chassis::Phase 相同。 */
enum class Phase : std::uint32_t
{
    DISABLED = 0U, // 不出力
    ALIGN = 1U,    // 舵在对位，轮力矩 0；没有舵的底盘不停留在这里
    RUN = 2U,
    MANUAL = 3U // 逐关节手动（调试器写 command_），整车模式让路
};

/** 这个关节为什么在输出 0（或为什么在开环）。 */
enum class AxisStatus : std::uint32_t
{
    DISABLED = 0U,         // 未使能
    ACTIVE = 1U,           // 闭环正常
    FEEDBACK_INVALID = 2U, // 没有反馈、反馈无效或离线
    COMMAND_REJECTED = 3U, // 模式非法
    UNAVAILABLE = 4U,      // 关节不可用（没接驱动、被安全门禁止、没使能上）
    OUTPUT_FAILED = 5U,    // set_torque() 返回 false
    LOOP_FAILED = 6U       // PID 拒绝计算（内部数值问题）
};

/** 为什么整车模式不出力。取值与顺序都固定（调试器与测试按数值认）。 */
enum class DisableReason : std::uint32_t
{
    NONE = 0U,
    VEHICLE_OFF = 1U, // 参数里整车模式关着
    MANUAL = 2U,      // 手动模式占用
    NO_COMMAND = 3U,  // 还没收到过 command.chassis
    COMMAND_TIMEOUT = 4U,
    COMMAND_DISABLED = 5U,  // 指令模式是 DISABLED
    GATE_LOCKED = 6U,       // 有关节被安全门禁止
    JOINT_FAULT = 7U,       // 有关节离线、反馈无效或报故障
    JOINT_UNAVAILABLE = 8U, // 有关节不能使能（驱动没就绪）
    ENABLE_FAILED = 9U,
    DRIVE_FAILED = 10U, // 策略的 update() 返回 false
    OUTPUT_FAILED = 11U // set_torque 返回 false（驱动撤销了出力）
};

/** 一个环的增益；output_limit 是该环输出的上限（转速环是 N·m，角度环是 rad/s）。 */
struct Gains
{
    float kp;
    float ki;
    float kd;
    float integral_limit;
    float output_limit;
};

/** 报告里与构型无关的部分：发布 chassis.state 只要这些。 */
struct Summary
{
    Phase phase{Phase::DISABLED};
    kinematics::ChassisVelocity odometry{}; // 轮速里程计，车体系；任何关节反馈无效时为 0
};

} // namespace chassis

#endif // CHASSIS_TYPES_HPP

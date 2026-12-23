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
    LOOP_FAILED = 6U       // PID 或观测器拒绝计算（内部数值问题）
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
    DRIVE_FAILED = 10U,  // 策略的 update() 返回 false
    OUTPUT_FAILED = 11U, // set_torque 返回 false（驱动撤销了出力）
    REARM_REQUIRED = 12U // 出力中因故障停过，等操作手重新确认（arm_sequence 变化）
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

/** 舵的位置环用哪种控制律（SteerLadrc::law 的取值）。 */
enum class SteerLaw : std::uint32_t
{
    PID = 0U,  // "角度 → 转速"串级 PID（冻结：不再加功能，S4 验收后删）
    LADRC = 1U // 二阶 LADRC：只拿舵角当测量，舵角速度与总扰动由 ESO 估
};

/**
 * @brief 一个舵的二阶 LADRC 参数，全是 32 位（在线可调）。
 *
 * 被控对象看成 θ̈ = b₀·τ + f。控制律：u₀ = ω_c²·(θ_r − ẑ₁) + 2ω_c·(ω_r − ẑ₂)，
 * τ = u₀/b₀ − sat(k_c·f̂/b₀, 补偿限幅) + F̂c·tanh(ω_r/ω_s)；摩擦前馈那一份不送进 ESO。
 * 总输出钳在关节上限与速度环输出上限（`speed[i].output_limit`）的较小者，与 PID 相同。
 */
struct SteerLadrc
{
    std::uint32_t law;           // SteerLaw 的数值
    float input_gain;            // b₀ = 1/J，(rad/s²)/(N·m)
    float observer_bandwidth;    // ω₀，rad/s；ω₀ × 默认 dt 不超过 1
    float control_bandwidth;     // ω_c，rad/s
    float compensation_gain;     // k_c，0–1
    float compensation_limit;    // 扰动补偿力矩的上限，N·m
    float friction_newton_meter; // F̂c，库仑摩擦前馈，N·m
    float friction_speed;        // ω_s，rad/s：摩擦前馈从 0 过渡到 F̂c 的宽度
};

/** 轮速环的控制律（每个轮一个字段，在线可切；切换那一拍清两边的状态）。 */
enum class WheelLaw : std::uint32_t
{
    PID = 0U,  // 速度 PI（冻结：不再加功能，S4 验收后删）
    LADRC = 1U // 力矩前馈 + 一阶 LADRC：轮速当测量，ESO 估轮速与总扰动
};

/**
 * @brief 一个轮的"力矩前馈 + 一阶 LADRC"参数，全是 32 位（在线可调）。
 *
 * 被控对象看成 ω̇ = b₀·τ + f。前馈 τ_ff = B̂·ω_r + F̂c·tanh(ω_r/ω_s)；修正量
 * (ω_c·(ω_r − ẑ₁) − k_c·f̂)/b₀ 钳在 ±max(c₀, k·|τ_ff|) 以内；τ = τ_ff + 修正量。
 * 前馈抵消的是摩擦，不送进 ESO（送进去时 f̂ 已含全部摩擦，补偿会补两遍、留下稳态转速误差）。
 * 总输出钳在关节上限与速度环输出上限（`speed[i].output_limit`）的较小者，与 PID 相同，再受功率钳位。
 */
struct WheelLadrc
{
    std::uint32_t law;                 // WheelLaw 的数值
    float input_gain;                  // b₀ = 1/J（轮侧；按落地的等效惯量取），(rad/s²)/(N·m)
    float observer_bandwidth;          // ω₀，rad/s；ω₀ × 默认 dt 不超过 1
    float control_bandwidth;           // ω_c，rad/s
    float compensation_gain;           // k_c，0–1
    float correction_floor;            // c₀，修正量上限的下限，N·m
    float correction_ratio;            // k，修正量上限随 |τ_ff| 的比例
    float viscous_newton_meter_second; // B̂，黏性摩擦前馈，N·m·s/rad
    float friction_newton_meter;       // F̂c，库仑摩擦前馈，N·m
    float friction_speed;              // ω_s，rad/s：库仑前馈从 0 过渡到 F̂c 的宽度
};

/** 报告里与构型无关的部分：发布 chassis.state 只要这些。 */
struct Summary
{
    Phase phase{Phase::DISABLED};
    kinematics::ChassisVelocity odometry{}; // 轮速里程计，车体系；任何关节反馈无效时为 0
};

} // namespace chassis

#endif // CHASSIS_TYPES_HPP

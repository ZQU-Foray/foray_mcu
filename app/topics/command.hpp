#ifndef TOPICS_COMMAND_HPP
#define TOPICS_COMMAND_HPP

#include "hal/os/clock.hpp"
#include "middleware/topic/topic.hpp"

#include <cstdint>

// 仲裁能力 command::Arbiter 发布的 topic。
// command.chassis 在底盘节点由板间链路 board_link 发布（收到的指令原样转发），类型与含义两边相同。

namespace topics::command
{

/** 云台怎么动。取值按顺序比较，新增的加在最后。 */
enum class GimbalMode : std::uint8_t
{
    HOLD = 0U,    // 目标不变
    RATE = 1U,    // 手动：yaw_rate、pitch_rate 是角速度指令，云台自己积分
    ABSOLUTE = 2U // 自瞄、全自动：跟踪世界系目标，角速度是前馈
};

/**
 * 云台指令。
 * - RATE：yaw_rate、pitch_rate 有效，yaw_rad、pitch_rad 忽略；
 * - ABSOLUTE：yaw_rad、pitch_rad 是世界系目标（左转、低头为正），yaw_rate、pitch_rate 是角速度前馈，
 *   yaw_accel、pitch_accel 是角加速度前馈；
 * - HOLD：其余字段忽略，云台保持当前目标。
 * 角加速度只有 ABSOLUTE 有效，RATE、HOLD 时为 0（云台自己生成的轨迹不是上位机规划的那条）。
 * deploy 是折叠云台的展开请求（true 展开、false 收起），没有折叠机构的云台不看。
 */
struct Gimbal
{
    GimbalMode mode;
    float yaw_rad;
    float pitch_rad;
    float yaw_rate;
    float pitch_rate;
    float yaw_accel;   // rad/s²，世界系，前馈；0 = 不加前馈
    float pitch_accel; // rad/s²，世界系，前馈；0 = 不加前馈
    bool deploy;       // 折叠云台：请求展开
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<Gimbal> gimbal{"command.gimbal"};

/** 底盘怎么动。取值与板间协议 v1 指令帧的 mode 相同，新增的加在最后。 */
enum class ChassisMode : std::uint8_t
{
    DISABLED = 0U, // 不出力
    FOLLOW = 1U,   // 跟随云台：底盘自己把 yaw 关节角拉向 0，wz 忽略
    SPIN = 2U,     // 小陀螺：wz 是自转速度
    FREE = 3U      // 不跟随：wz 是自转指令
};

/**
 * 底盘指令。速度在云台系（x 指向云台朝向的水平投影、y 向左），底盘用同一条消息里的 θ 转到底盘系：
 * 底盘系的速度 = R(θ) · 云台系的速度。θ 和速度来自同一轮，所以放在一起。
 * DISABLED 时速度为 0；θ、θ̇ 照填（知道的话）。
 */
struct Chassis
{
    ChassisMode mode;
    float vx;             // m/s，云台系，向前为正
    float vy;             // m/s，云台系，向左为正
    float wz;             // rad/s，逆时针为正；SPIN、FREE 用，FOLLOW 为 0
    float yaw_joint_rad;  // θ：云台相对底盘的 yaw 关节角，回绕到 (−π, π]，逆时针为正
    float yaw_joint_rate; // θ̇，rad/s；底盘用它把 θ 外推到用的时刻
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<Chassis> chassis{"command.chassis"};

} // namespace topics::command

#endif

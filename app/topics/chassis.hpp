#ifndef TOPICS_CHASSIS_HPP
#define TOPICS_CHASSIS_HPP

#include "hal/os/clock.hpp"
#include "middleware/topic/topic.hpp"

#include <cstdint>

// 底盘的状态：底盘节点由底盘能力发布，云台节点由板间链路 board_link 镜像发布（收到的状态帧），
// 类型与含义两边相同。

namespace topics::chassis
{

/** 底盘状态机所处的阶段。取值与板间协议 v1 状态帧的 state 相同，新增的加在最后。 */
enum class Phase : std::uint8_t
{
    DISABLED = 0U, // 不出力
    ALIGN = 1U,    // 舵在对位，轮不出力
    RUN = 2U
};

// joint_fault 的位：bit0–3 四个轮、bit4–7 四个舵，顺序同底盘关节（左上、左下、右下、右上）
inline constexpr std::uint8_t WHEEL_FAULT_SHIFT{0U};
inline constexpr std::uint8_t STEER_FAULT_SHIFT{4U};

/**
 * 底盘当前的状态。速度是底盘系的实测值（轮速里程计；wz 以后来自底盘陀螺）。
 * 云台节点上 timestamp_us 是收到状态帧的时刻，判断新不新鲜用它。
 */
struct State
{
    Phase phase;
    bool gate_locked;         // 底盘的安全门锁住
    bool referee_online;      // 裁判系统在线
    bool power_meter_online;  // 电流计在线
    bool power_limited;       // 正在限功率
    std::uint8_t joint_fault; // 离线或故障的关节为 1，位见上
    float vx;                 // m/s，底盘系，向前为正
    float vy;                 // m/s，底盘系，向左为正
    float wz;                 // rad/s，逆时针为正
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<State> state{"chassis.state"};

} // namespace topics::chassis

#endif // TOPICS_CHASSIS_HPP

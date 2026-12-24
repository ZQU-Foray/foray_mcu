#ifndef TOPICS_GIMBAL_HPP
#define TOPICS_GIMBAL_HPP

#include "hal/os/clock.hpp"
#include "middleware/topic/topic.hpp"
#include "topics/command.hpp"

// 云台能力 gimbal::Gimbal 发布的 topic。

namespace topics::gimbal
{

/**
 * @brief 云台当前的状态：模式、实际用的目标、测量的姿态、yaw 关节角。
 *
 * 仲裁用它判断自瞄目标离当前瞄准方向多远，并把 yaw 关节角随 command.chassis 发给底盘；
 * 折叠云台的 yaw 关节是大 yaw（底盘与云台之间那一级）。
 * @note mode 是收到的指令模式，不表示云台在出力：DISABLED 时也可能是 ABSOLUTE。底盘跟随之前要再加一个
 *       "正在出力"的字段。
 */
struct State
{
    topics::command::GimbalMode mode;
    float yaw_rad;        // 测量值，回绕在 (−π, π]
    float pitch_rad;      // 测量值
    float yaw_rate;       // 测量值，rad/s
    float pitch_rate;     // 测量值，rad/s
    float yaw_target_rad; // 实际用的目标（有限位时已钳位）
    float pitch_target_rad;
    float yaw_joint_rad;  // yaw 关节相对底座的角度
    float yaw_joint_rate; // yaw 关节的角速度（关节反馈），rad/s
    bool yaw_joint_valid; // 关节零点已标定、在线、有过有效反馈、位置是绝对的：为假时上面两个值不可信
    bool spin_permitted; // 云台允许底盘小陀螺：折叠云台只在展开锁止、正在出力时为真，没有折叠机构的恒为真
    // 现在不许小陀螺，但正在正常展开、展开完就许可：仲裁让这期间的小陀螺请求等着，不当作被拒绝。没有折叠机构的恒为假
    bool spin_pending;
    bool chassis_inhibited; // 云台在做单关节激励或松开标定：底盘不许出力（仲裁给 DISABLED）
    // 云台允许底盘跟随旋转：正在出力、折叠云台还要不在收展过程中。为假时仲裁把跟随降成只平移（wz = 0），
    // 免得撤力的大 yaw 被底盘带着走、跟随一直追，或者收展时底盘转起来
    bool follow_permitted;
    // 云台锁在收纳零位、允许手动转向：折叠云台完全收起且大小 yaw 稳在零位时为真，仲裁把 yaw 摇杆改给底盘的 wz
    // （FREE），不再转云台、不接自瞄。大小 yaw 偏离零位或折叠开始变化就变假。没有折叠机构的恒为假
    bool steer_permitted;
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<State> state{"gimbal.state"};

} // namespace topics::gimbal

#endif

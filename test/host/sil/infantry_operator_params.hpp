// 由 tool/robot_model/export_chassis.py 从步兵云台 profile 导出，不要手改。
#ifndef SIL_INFANTRY_OPERATOR_PARAMS_HPP
#define SIL_INFANTRY_OPERATOR_PARAMS_HPP

#include "command/arbiter.hpp"
#include "remote/remote.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace infantry_operator
{

inline constexpr command::Parameters COMMAND = []
{
    command::Parameters p{};
    using command::Function;
    using command::Source;
    using topics::SwitchPosition;
    const auto slot = [](Function function) noexcept { return static_cast<std::size_t>(function); };

    // 拨杆 0（运行）：上档全部运行，中档只开云台、底盘锁住，下档停止。放开安全门要从下档拨上来
    p.functions[slot(Function::RUN)] = {command::on_switch(Source::REMOTE, 0U, SwitchPosition::UP),
                                        command::on_switch(Source::REMOTE, 0U, SwitchPosition::MIDDLE)};
    p.functions[slot(Function::CHASSIS_LOCK)] = {command::on_switch(Source::REMOTE, 0U, SwitchPosition::MIDDLE),
                                                 command::unbound()};
    // 拨杆 1（底盘，两档）：上档跟随，下档小陀螺（还要云台许可）。遥控上没有"不跟随"，FREE 不绑定
    p.functions[slot(Function::SPIN)] = {command::on_switch(Source::REMOTE, 1U, SwitchPosition::DOWN),
                                         command::unbound()};
    // 拨杆 2（瞄准）：上档自瞄并开火，中档自瞄，下档手动（右摇杆）。没有自复位按键，自瞄档就接管
    p.functions[slot(Function::AUTO_AIM)] = {command::on_switch(Source::REMOTE, 2U, SwitchPosition::UP),
                                             command::on_switch(Source::REMOTE, 2U, SwitchPosition::MIDDLE)};
    p.functions[slot(Function::FIRE)] = {command::on_switch(Source::REMOTE, 2U, SwitchPosition::UP),
                                         command::unbound()};
    p.engage_requires_fire = false;
    // 拨杆 3（折叠，两档）：上档展开，下档收起
    p.functions[slot(Function::DEPLOY)] = {command::on_switch(Source::REMOTE, 3U, SwitchPosition::UP),
                                           command::unbound()};

    // 手动瞄准：右摇杆 x 管 yaw、右摇杆 y 管 pitch。摇杆向右、向上为正，而 yaw 左转、pitch 低头为正，
    // 所以两个满量程都是负的（往右推 → yaw 往右转，往上推 → 抬头）；上限 6 rad/s
    p.manual.yaw_stick = topics::STICK_RIGHT_X;
    p.manual.pitch_stick = topics::STICK_RIGHT_Y;
    p.manual.yaw_rate_full_scale = -3.0F;
    p.manual.pitch_rate_full_scale = -3.0F;
    p.manual.maximum_rate = 6.0F;

    // 底盘：左摇杆 y 管前后、x 管左右。摇杆向右为正而 vy 向左为正，所以左右的满量程是负的。
    // 满量程与底盘 profile 的平移上限（maximum_speed_mps，0.5 m/s）一致：更大的话，摇杆推到一半车速就到顶。
    // 提速时两处一起改。小陀螺 4 rad/s 是台架值，底盘现在限到 2 rad/s
    p.chassis.vx_stick = topics::STICK_LEFT_Y;
    p.chassis.vy_stick = topics::STICK_LEFT_X;
    p.chassis.vx_full_scale = 0.5F;
    p.chassis.vy_full_scale = -0.5F;
    p.chassis.maximum_speed = 0.5F;
    p.chassis.spin_rate = 4.0F;
    // 收纳转向：折叠完全收起、大小 yaw 稳在零位时右摇杆 x 改给底盘 wz。往右推 → 右转（wz 逆时针为正），所以是负的；
    // 满量程取底盘 profile 的自转上限 2 rad/s，底盘侧再按 4 rad/s² 限角加速度
    p.chassis.steer_rate_full_scale = -2.0F;

    p.engage_range_rad = 0.2F;   // PC 目标离瞄准方向超过 0.2 rad 就不接管
    p.input_timeout_us = 50000U; // 50 ms 收不到操作输入就当遥控断了
    // PC 目标的默认有效期。PC 按 100 Hz 发（10 ms 一帧），取 10 倍；
    // 太短的话 USB 抖一下就会"接管 → 放开 → 再接"来回闪（上限见仲裁里的 200 ms）
    p.target_timeout_us = 100000U;
    p.input_policy = command::InputPolicy::REMOTE;
    // 拨上确认：下档停够 0.3 s 再拨上、上档稳住 0.1 s（约 7 帧）、摇杆都回中，安全门才放开
    p.arm_stop_hold_us = 300000U;
    p.arm_run_hold_us = 100000U;
    p.arm_stick_deadband = 0.1F;
    return p;
}();

// 遥控：只有拨杆的布局（ET08A + RF206S，8 个通道；台架上用 ET16S 按同样的通道设）。
// 通道号从 0 起（遥控器上的第 n 条是 n − 1 号）：0 右摇杆左右（副翼），1 右摇杆上下（升降），2 左摇杆上下（油门），
// 3 左摇杆左右（方向），4–7 拨杆 1–4（1、3 三档，2、4 两档）。原始值两端 353 / 1694、回中 1024（新遥控器上板实测）。
// 约定摇杆向右、向上为正。2026-12-22 新遥控器按这个布局设好后上板实测：只有右摇杆往上推原始值变小（inverted）；
// 四个拨杆拨到最上面是 353、中间 1024、最下面 1694，所以原始值小的一档记作 UP。门限取相邻两档的中点。
// 两档拨杆换档时会有约 50 ms 输出中间值（读成中档）：底盘拨杆的中档没有绑定，拨杆 4 的中档与下档同义，不影响。
inline constexpr remote::Remote::Parameters REMOTE = []
{
    remote::Remote::Parameters p{};
    const auto stick = [](std::uint8_t channel, bool inverted) noexcept
    {
        remote::Remote::Stick s{};
        s.channel = channel;
        s.minimum_raw = 353U;
        s.center_raw = 1024U;
        s.maximum_raw = 1694U;
        s.inverted = inverted;
        s.deadband = 0.05F;
        return s;
    };
    p.sticks[topics::STICK_RIGHT_X] = stick(0U, false); // 往右 1694
    p.sticks[topics::STICK_RIGHT_Y] = stick(1U, true);  // 往上 353
    p.sticks[topics::STICK_LEFT_Y] = stick(2U, false);  // 往上 1694
    p.sticks[topics::STICK_LEFT_X] = stick(3U, false);  // 往右 1694

    // 拨杆 0–3：通道 4–7。拨杆 0、2 是三档，拨杆 1、3 是两档（只用两端，门限照样）
    for (std::uint8_t index = 0U; index < 4U; ++index)
    {
        p.switches[index].channel = static_cast<std::uint8_t>(4U + index);
        p.switches[index].lower_raw = 688U;
        p.switches[index].upper_raw = 1359U;
        p.switches[index].low_position = topics::SwitchPosition::UP;
        p.switches[index].high_position = topics::SwitchPosition::DOWN;
    }

    p.frame_timeout_us = 100000U; // 100 ms 没有正常帧就当链路断了
    p.lost_burst_frames = 3U; // 200 ms 里 3 帧带丢帧标志也当断了（ET08A 关机后夹着不带标志的帧）
    p.lost_burst_window_us = 200000U;
    // 两端 353 / 1694 外留 153、106 的余量（微调、换遥控器）；超出就当坏帧，接收机出错时整帧可能是 0
    p.minimum_valid_raw = 200U;
    p.maximum_valid_raw = 1800U;
    return p;
}();

} // namespace infantry_operator

#endif

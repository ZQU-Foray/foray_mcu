// 由 tool/robot_model/export_chassis.py 从哨兵云台 profile 导出，不要手改。
#ifndef SIL_SENTRY_OPERATOR_PARAMS_HPP
#define SIL_SENTRY_OPERATOR_PARAMS_HPP

#include "command/arbiter.hpp"
#include "remote/remote.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace sentry_operator
{

inline constexpr command::Parameters COMMAND = []
{
    command::Parameters p{};
    using command::Function;
    using command::Source;
    using topics::SwitchPosition;
    const auto slot = [](Function function) noexcept { return static_cast<std::size_t>(function); };

    // RUN（放开安全门）：拨杆 0（总开关）在上档
    p.functions[slot(Function::RUN)] = {command::on_switch(Source::REMOTE, 0U, SwitchPosition::UP), command::unbound()};
    // AUTO_AIM（自瞄开关）：拨杆 1（三档）在上档；中档、下档是关
    p.functions[slot(Function::AUTO_AIM)] = {command::on_switch(Source::REMOTE, 1U, SwitchPosition::UP),
                                             command::unbound()};
    // FIRE（开火）：拨杆 2（弹性开关）按住
    p.functions[slot(Function::FIRE)] = {command::on_switch(Source::REMOTE, 2U, SwitchPosition::DOWN),
                                         command::unbound()};
    // SPIN（小陀螺）：拨杆 1（三档）在下档；中档是跟随
    p.functions[slot(Function::SPIN)] = {command::on_switch(Source::REMOTE, 1U, SwitchPosition::DOWN),
                                         command::unbound()};
    // FREE（不跟随）：操作者布局未定（负责人定），暂不绑定
    p.functions[slot(Function::FREE)] = {command::unbound(), command::unbound()};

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

    // PC 目标离瞄准方向超过 0.2 rad 就不接管
    p.engage_range_rad = 0.2F;
    p.input_timeout_us = 50000U; // 50 ms 收不到操作输入就当遥控断了
    // PC 目标的默认有效期。PC 按 100 Hz 发（10 ms 一帧），取 10 倍；
    // 太短的话 USB 抖一下就会"接管 → 放开 → 再接"来回闪（上限见仲裁里的 200 ms）
    p.target_timeout_us = 100000U;
    p.input_policy = command::InputPolicy::REMOTE;
    return p;
}();

// 遥控：沿用步兵云台的通道与标定（2026-11-06 上板实测）；哨兵换了遥控器或通道设置时，经 SWD 读 SBUS 原始帧核对。
// 通道号从 0 起（遥控器上的第 n 条是 n − 1 号）：0 总开关（两档），1 左摇杆上下，2 左摇杆左右，
// 3 右摇杆上下，4 右摇杆左右，11 三档开关，12 弹性开关；5–10 号没有设。
// 四个摇杆方向都是 321 / 992 / 1663（两端 / 回中）；总开关关 321、开 1663；三档开关上 1663、中 992、下 321；
// 弹性开关松开 321、按住 1663。
// 约定摇杆向右、向上为正。右 y、左 x、左 y 往正方向推时原始值变小，所以设 inverted。
inline constexpr remote::Remote::Parameters REMOTE = []
{
    remote::Remote::Parameters p{};
    const auto stick = [](std::uint8_t channel, bool inverted) noexcept
    {
        remote::Remote::Stick s{};
        s.channel = channel;
        s.minimum_raw = 321U;
        s.center_raw = 992U;
        s.maximum_raw = 1663U;
        s.inverted = inverted;
        s.deadband = 0.05F;
        return s;
    };
    p.sticks[topics::STICK_RIGHT_X] = stick(4U, false); // 往右 1663
    p.sticks[topics::STICK_RIGHT_Y] = stick(3U, true);  // 往上 321
    p.sticks[topics::STICK_LEFT_X] = stick(2U, true);   // 往右 321
    p.sticks[topics::STICK_LEFT_Y] = stick(1U, true);   // 往上 321

    // 拨杆 0：总开关，两档（两个门限相同），开 = UP
    p.switches[0].channel = 0U;
    p.switches[0].lower_raw = 992U;
    p.switches[0].upper_raw = 992U;
    p.switches[0].low_position = topics::SwitchPosition::DOWN;
    p.switches[0].high_position = topics::SwitchPosition::UP;
    // 拨杆 1：三档开关，门限取相邻两档的中点
    p.switches[1].channel = 11U;
    p.switches[1].lower_raw = 656U;
    p.switches[1].upper_raw = 1328U;
    p.switches[1].low_position = topics::SwitchPosition::DOWN;
    p.switches[1].high_position = topics::SwitchPosition::UP;
    // 拨杆 2：弹性开关，两档；按住记作 DOWN、松开记作 UP
    p.switches[2].channel = 12U;
    p.switches[2].lower_raw = 992U;
    p.switches[2].upper_raw = 992U;
    p.switches[2].low_position = topics::SwitchPosition::UP;
    p.switches[2].high_position = topics::SwitchPosition::DOWN;

    p.frame_timeout_us = 100000U; // 100 ms 没有正常帧就当链路断了
    return p;
}();

} // namespace sentry_operator

#endif

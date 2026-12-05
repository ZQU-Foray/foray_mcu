#ifndef BOARD_LINK_GIMBAL_NODE_HPP
#define BOARD_LINK_GIMBAL_NODE_HPP

#include "board_link/gimbal_end.hpp"
#include "board_link/messages.hpp"
#include "hal/os/clock.hpp"
#include "hal/uart.hpp"
#include "middleware/topic/topic.hpp"
#include "topics/chassis.hpp"
#include "topics/command.hpp"
#include "topics/safety.hpp"

#include <cstdint>

// 板间链路在云台节点上的能力：safety.stop、command.chassis → 指令帧；状态帧 → chassis.state（镜像）。
// 收发、等应答与判活在 GimbalEnd 里，本类只管 topic 与指令的组成。

namespace board_link
{

/**
 * @brief 云台节点的板间链路。
 *
 * - 指令：stop 与 arm_sequence 来自 `safety.stop`，模式、速度与 θ 来自 `command.chassis`。
 *   `safety.stop` 没收到过或超过 `input_timeout_us` 没更新 → stop=1（arm_sequence 用最后一次收到的值，
 *   没收到过是 0）；`command.chassis` 同样 → DISABLED、速度为 0。仲裁所在的任务挂了，底盘不会照最后一条走。
 * - 发之前把速度、角速度与 θ 钳到协议的范围，钳过计数；非有限值交给 `GimbalEnd::set_command()` 改发急停。
 * - 调试器注入：`Injection` 改完把 `sequence` 加 1；`enable` 为 1 时用它代替上面组成的指令（含 stop 与
 *   arm_sequence），给台架测底盘的安全门用。内容不合格整块拒绝、计数，沿用上一份。
 * - 收到的状态帧镜像发布 `chassis.state`，时刻是收到的时刻；附加组解码后放在报告里，不发布 topic。
 */
class GimbalNode final
{
  public:
    struct Parameters
    {
        GimbalEnd::Parameters link;
        hal::os::Microseconds input_timeout_us; // safety.stop、command.chassis 这么久没更新就当没有
    };

    struct Config
    {
        hal::uart::Port *port{nullptr}; // 为空时 init() 失败
        Parameters parameters;
    };

    /** 调试器写：改完字段把 sequence 加 1。全部 32 位量，调试器好写。 */
    struct Injection
    {
        std::uint32_t sequence{0U};
        std::uint32_t enable{0U};       // 0/1
        std::uint32_t mode{0U};         // 同协议：0 DISABLED、1 FOLLOW、2 SPIN、3 FREE
        std::uint32_t stop{1U};         // 0/1
        std::uint32_t arm_sequence{0U}; // 原样发出
        float vx{0.0F};
        float vy{0.0F};
        float wz{0.0F};
        float yaw_joint{0.0F};
        float yaw_joint_rate{0.0F};
    };

    /** 状态帧附加组的最新内容与计数（调试器看）。 */
    struct Groups
    {
        ShooterGroup shooter{};
        MatchGroup match{};
        PowerGroup power{};
        MapCommandGroup map_command{};
        std::uint32_t received{0U}; // 解码成功的组
        std::uint32_t rejected{0U}; // 组号认识、内容不合格（浮点不是有限值）
        std::uint32_t unknown{0U};  // 组号不认识
    };

    /** 只有 step() 写报告，调试器与测试只读。 */
    struct Report
    {
        GimbalEnd::Report link{};
        Command command{};                   // 这一轮交给链路的指令
        bool stop_fresh{false};              // safety.stop 在有效期内
        bool chassis_fresh{false};           // command.chassis 在有效期内
        bool injecting{false};               // 正在用注入的指令
        std::uint32_t input_timeouts{0U};    // 两个输入之一从新鲜变成过期的次数
        std::uint32_t clamped{0U};           // 有字段被钳到协议范围的轮数
        std::uint32_t injection_applied{0U}; // 最近一次接受的注入的 sequence
        std::uint32_t injection_rejected{0U};
        std::uint32_t states_published{0U}; // 镜像发布 chassis.state 的次数
        Groups groups{};
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    void step(hal::os::Microseconds now) noexcept;

    /** 测试用：直接给一份注入，sequence 由本函数加 1（调试器走 injection_ + sequence）。 */
    void request_injection(const Injection &injection) noexcept;

    [[nodiscard]] const Injection &injection() const noexcept
    {
        return injection_;
    }

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    void read_inputs(hal::os::Microseconds now) noexcept;
    void apply_injection() noexcept;
    [[nodiscard]] Command compose(hal::os::Microseconds now) noexcept;
    void publish_state(hal::os::Microseconds now) noexcept;
    void record_group(const Group &group) noexcept;

    GimbalEnd end_{};
    Parameters parameters_{};
    topic::Subscriber<topics::safety::Stop> stop_{topics::safety::stop};
    topic::Subscriber<topics::command::Chassis> chassis_{topics::command::chassis};
    topic::Publisher<topics::chassis::State> state_publisher_{};
    topics::safety::Stop stop_message_{};
    topics::command::Chassis chassis_message_{};
    hal::os::Microseconds stop_received_us_{0U};
    hal::os::Microseconds chassis_received_us_{0U};
    bool has_stop_{false};
    bool has_chassis_{false};
    bool inputs_fresh_{false};
    Injection injection_{};
    Injection applied_injection_{};
    std::uint32_t injection_seen_{0U}; // 看过的注入 sequence（不合格的也算看过，免得每轮重复计数）
    Report report_{};
    bool initialized_{false};
};

} // namespace board_link

#endif // BOARD_LINK_GIMBAL_NODE_HPP

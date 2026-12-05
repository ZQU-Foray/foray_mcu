#ifndef BOARD_LINK_CHASSIS_NODE_HPP
#define BOARD_LINK_CHASSIS_NODE_HPP

#include "board_link/chassis_end.hpp"
#include "board_link/messages.hpp"
#include "hal/os/clock.hpp"
#include "hal/uart.hpp"
#include "middleware/topic/topic.hpp"
#include "topics/chassis.hpp"
#include "topics/command.hpp"
#include "topics/power.hpp"
#include "topics/referee.hpp"
#include "topics/safety.hpp"

#include <cstdint>

// 板间链路在底盘节点上的能力：指令帧 → command.chassis 与 safety.stop；chassis.state、裁判系统与电流计 →
// 状态帧与附加组。收、回、覆盖与判活在 ChassisEnd 里，本类只管 topic。

namespace board_link
{

/**
 * @brief 底盘节点的板间链路。
 *
 * - 每收到一帧有效指令发布一次 `safety.stop`（stop 位与 arm_sequence 原样转发）与 `command.chassis`；
 *   收不到就不发布，底盘的安全门按超时锁住，恢复时重新取 arm_sequence 的基线。
 * - 应答的状态来自 `chassis.state`，速度钳到协议的范围；没收到过或超过 `state_timeout_us` 没更新时发默认状态
 *   （DISABLED、安全门锁住、关节全按故障），云台看得出底盘能力停了。
 * - 附加组：发射（`referee.power`、`referee.self`）、比赛与机器人（`referee.self`、`referee.match`、
 *   `referee.ammo`）、功率（`referee.self`、`referee.power`、`power.measurement`）、地图点选
 *   （`referee.map_command`）。某组的来源收到过才放进轮换，没收到过的字段是 0；浮点不是有限值时发 0。
 */
class ChassisNode final
{
  public:
    struct Parameters
    {
        ChassisEnd::Parameters link;
        hal::os::Microseconds state_timeout_us; // chassis.state 这么久没更新就按默认状态应答
    };

    struct Config
    {
        hal::uart::Port *port{nullptr}; // 为空时 init() 失败
        Parameters parameters;
    };

    /** 只有 step() 写报告，调试器与测试只读。 */
    struct Report
    {
        ChassisEnd::Report link{};
        State state{};                        // 这一轮交给链路的状态
        bool state_fresh{false};              // chassis.state 在有效期内
        std::uint32_t state_timeouts{0U};     // chassis.state 从新鲜变成过期的次数
        std::uint32_t state_clamped{0U};      // 速度被钳到协议范围的轮数
        std::uint32_t commands_published{0U}; // 发布 command.chassis 与 safety.stop 的次数
        Command last_command{};               // 最近一次发布的指令（台架逐字段核对）
        std::uint8_t groups_present{0U};      // bit (组号 − 1)：这组已经放进轮换
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    void step(hal::os::Microseconds now) noexcept;

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    void read_state(hal::os::Microseconds now) noexcept;
    void read_groups() noexcept;
    void publish_command(hal::os::Microseconds now) noexcept;
    void put_group(const Group &group) noexcept;

    ChassisEnd end_{};
    Parameters parameters_{};
    topic::Subscriber<topics::chassis::State> state_{topics::chassis::state};
    topic::Subscriber<topics::referee::Self> self_{topics::referee::self};
    topic::Subscriber<topics::referee::Power> referee_power_{topics::referee::power};
    topic::Subscriber<topics::referee::Match> match_{topics::referee::match};
    topic::Subscriber<topics::referee::Ammo> ammo_{topics::referee::ammo};
    topic::Subscriber<topics::referee::MapCommand> map_command_{topics::referee::map_command};
    topic::Subscriber<topics::power::Measurement> measurement_{topics::power::measurement};
    topic::Publisher<topics::command::Chassis> command_publisher_{};
    topic::Publisher<topics::safety::Stop> stop_publisher_{};
    topics::chassis::State state_message_{};
    hal::os::Microseconds state_received_us_{0U};
    bool has_state_{false};
    bool state_fresh_{false};
    topics::referee::Self self_message_{};
    topics::referee::Power referee_power_message_{};
    topics::referee::Match match_message_{};
    topics::referee::Ammo ammo_message_{};
    topics::referee::MapCommand map_command_message_{};
    topics::power::Measurement measurement_message_{};
    Report report_{};
    bool initialized_{false};
};

} // namespace board_link

#endif // BOARD_LINK_CHASSIS_NODE_HPP

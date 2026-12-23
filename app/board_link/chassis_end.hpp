#ifndef BOARD_LINK_CHASSIS_END_HPP
#define BOARD_LINK_CHASSIS_END_HPP

#include "board_link/group_rotation.hpp"
#include "board_link/messages.hpp"
#include "driver/protocol/board_link/board_link_frame.hpp"
#include "hal/os/clock.hpp"
#include "hal/uart.hpp"

#include <cstddef>
#include <cstdint>

// 板间链路的底盘端（RS485 半双工，云台发起、底盘应答）。
// 不碰 topic、不碰 RTOS：UART 由构造时的 Config 注入，step() 由调用方按 1 ms 调。

namespace board_link
{

/**
 * @brief 底盘端：收指令、回状态。
 *
 * - 收：指令的帧序号不连续计跳号；内容不合格整帧丢弃并计数，不应答（云台表现为超时）。
 *   版本不符的指令不执行，但仍按自己的版本回一帧状态（云台借此分清"没接上"与"固件不配套"）。
 * - 回：收到指令的同一轮回一帧；一轮收到多帧有效指令只按最后一帧回，前面的计"覆盖"。
 *   回显序号填收到的那帧的帧序号，帧序号用本端自己的计数。
 * - 上报：online 是"收到过有效指令、且没超过 offline_timeout_us"，只是报告；停车靠安全门。
 */
class ChassisEnd final
{
  public:
    struct Parameters
    {
        hal::os::Microseconds offline_timeout_us; // 这么久没有有效指令就判离线
    };

    struct Config
    {
        hal::uart::Port *port{nullptr}; // 为空时 init() 失败
        Parameters parameters;
    };

    /** 只有 step() 写报告，调试器与测试只读。 */
    struct Report
    {
        bool online{false};
        bool port_ready{false};
        std::uint32_t commands{0U};           // 收下的有效指令
        std::uint32_t overwritten{0U};        // 收到新指令时，上一条还没被 take_command() 取走
        std::uint32_t replies{0U};            // 发出的状态帧
        std::uint32_t sequence_gaps{0U};      // 指令帧的帧序号不连续的次数
        std::uint32_t duplicates{0U};         // 与上一帧序号相同的指令帧（扔掉、不续期）
        std::uint32_t echo_frames{0U};        // 收到状态帧（自己发的回声）
        std::uint32_t version_mismatches{0U}; // 版本不同的指令（照样应答）
        std::uint32_t rejected{0U};           // 类型不认识、指令内容不合格（不应答）
        std::uint32_t invalid_states{0U};     // set_state() 给了不合格的状态（沿用上一份）
        std::uint32_t write_busy{0U};
        std::uint32_t write_failed{0U};
        std::uint16_t last_command_sequence{0U};
        hal::os::Microseconds last_command_us{0U};
        protocol::BoardLinkFrameParser::Statistics frame{};
        hal::uart::Statistics uart{};
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    /** 状态内容由本类在上报时填 command_sequence，给的值忽略；不合格时返回 false，沿用上一份。 */
    bool set_state(const State &state) noexcept;

    /** 状态附加组：放进轮换，每帧带一组。 */
    bool set_group(const Group &group) noexcept;

    void step(hal::os::Microseconds now) noexcept;

    /** 上次取走之后收到过有效指令：给最新的。 */
    bool take_command(Command &command, Group &group) noexcept;

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    void receive(hal::os::Microseconds now) noexcept;
    void handle_frame(const protocol::BoardLinkFrameParser::Frame &frame, hal::os::Microseconds now) noexcept;
    void reply() noexcept;
    bool send(const std::uint8_t *frame, std::size_t length) noexcept;

    hal::uart::Port *port_{nullptr};
    Parameters parameters_{};
    protocol::BoardLinkFrameParser parser_{};
    State state_{};
    GroupRotation rotation_{};
    std::uint16_t next_sequence_{0U};
    bool reply_due_{false};
    std::uint16_t reply_sequence_{0U};
    bool has_command_sequence_{false};
    std::uint16_t last_command_sequence_{0U};
    hal::os::Freshness command_link_{}; // 指令帧的新鲜度，超时锁存
    bool has_new_command_{false};
    Command latest_command_{};
    Group latest_group_{};
    Report report_{};
    bool initialized_{false};
};

} // namespace board_link

#endif // BOARD_LINK_CHASSIS_END_HPP

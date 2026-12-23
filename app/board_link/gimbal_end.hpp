#ifndef BOARD_LINK_GIMBAL_END_HPP
#define BOARD_LINK_GIMBAL_END_HPP

#include "board_link/group_rotation.hpp"
#include "board_link/messages.hpp"
#include "driver/protocol/board_link/board_link_frame.hpp"
#include "hal/os/clock.hpp"
#include "hal/uart.hpp"

#include <cstddef>
#include <cstdint>

// 板间链路的云台端（RS485 半双工，云台发起、底盘应答）。
// 不碰 topic、不碰 RTOS：UART 由构造时的 Config 注入，step() 由调用方按 1 ms 调。

namespace board_link
{

/**
 * @brief 云台端：按时间格发指令、等应答，收状态帧判活。
 *
 * - 发：每 command_period_us 一帧指令；在等应答（或 reply_timeout_us 超时）之前不发下一帧。
 * - 收：状态帧的 command_sequence 等于在等的那帧就算往返、结束等待；不等（迟到的应答）内容照收、
 *   计迟到、不算往返。版本不符的状态帧计版本不符并结束等待（总线已空），不算在线。
 * - 上报：online 是"收到过有效状态帧、且没超过 offline_timeout_us"。
 */
class GimbalEnd final
{
  public:
    struct Parameters
    {
        hal::os::Microseconds command_period_us;  // 发指令的时间格
        hal::os::Microseconds reply_timeout_us;   // 等应答的时限
        hal::os::Microseconds offline_timeout_us; // 这么久没有有效状态帧就判离线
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
        std::uint32_t sent{0U};               // 发出的指令帧
        std::uint32_t replies{0U};            // 回显序号对上的状态帧
        std::uint32_t late_replies{0U};       // 回显序号对不上的状态帧（内容照收）
        std::uint32_t timeouts{0U};           // 等应答超时
        std::uint32_t sequence_gaps{0U};      // 状态帧的帧序号不连续的次数
        std::uint32_t duplicates{0U};         // 与上一帧序号相同的状态帧（不收下、不续期）
        std::uint32_t echo_frames{0U};        // 收到指令帧（自己发的回声）
        std::uint32_t version_mismatches{0U}; // 版本不同的状态帧
        std::uint32_t rejected{0U};           // 类型不认识、状态内容不合格
        std::uint32_t invalid_commands{0U};   // set_command() 给了不合格的指令
        std::uint32_t write_busy{0U};
        std::uint32_t write_failed{0U};
        hal::os::Microseconds last_state_us{0U};
        hal::os::Microseconds rtt_last_us{0U};
        hal::os::Microseconds rtt_max_us{0U};
        protocol::BoardLinkFrameParser::Statistics frame{};
        hal::uart::Statistics uart{};
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    /** 下一帧起生效；内容不合格时返回 false，并改发 Command{}（急停）。 */
    bool set_command(const Command &command) noexcept;

    /** 指令帧的附加组（组号 1–4，0 表示不存）；R3 起用。 */
    bool set_group(const Group &group) noexcept;

    void step(hal::os::Microseconds now) noexcept;

    /** 上次取走之后收到过有效状态帧：给最新的那帧。 */
    bool take_state(State &state, Group &group) noexcept;

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    void receive(hal::os::Microseconds now) noexcept;
    void handle_frame(const protocol::BoardLinkFrameParser::Frame &frame, hal::os::Microseconds now) noexcept;
    void transmit(hal::os::Microseconds now) noexcept;
    bool send(const std::uint8_t *frame, std::size_t length) noexcept;

    hal::uart::Port *port_{nullptr};
    Parameters parameters_{};
    protocol::BoardLinkFrameParser parser_{};
    Command command_{};
    GroupRotation rotation_{};
    std::uint16_t next_sequence_{0U};
    bool outstanding_{false};
    std::uint16_t outstanding_sequence_{0U};
    hal::os::Microseconds sent_us_{0U};
    hal::os::Microseconds next_command_us_{0U}; // 下一格的时刻
    bool has_sent_{false};                      // 发过指令（next_command_us_ 有效）
    hal::os::Freshness state_link_{};           // 状态帧的新鲜度，超时锁存
    bool has_new_state_{false};
    State latest_state_{};
    Group latest_group_{};
    bool has_state_sequence_{false};
    std::uint16_t last_state_sequence_{0U};
    Report report_{};
    bool initialized_{false};
};

} // namespace board_link

#endif // BOARD_LINK_GIMBAL_END_HPP

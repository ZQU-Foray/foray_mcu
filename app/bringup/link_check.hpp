#ifndef BRINGUP_LINK_CHECK_HPP
#define BRINGUP_LINK_CHECK_HPP

#include "hal/os/clock.hpp"
#include "hal/uart.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace bringup
{

/**
 * @brief 板间 RS485 物理层自检：两块板烧同一个固件，一块发问、一块应答，统计两条链路（A、B 口）的收发。
 *
 * - 半双工：同一对线上两端同时发会撞，所以一问一答——发起端每 period 发一帧请求，等到应答或超时才发下一帧；
 *   应答端从不主动发，每收到一帧有效请求就在同一轮从收到的口回一帧应答。
 * - 角色由调试器写 request_ 决定（默认两块板都是应答端，谁也不发）：把其中一块的 request_.role 写成
 *   INITIATOR；改 request_.clear_sequence 清零统计（收发状态不动）。在 step() 里生效。
 * - 帧 32 字节：A5 5A、类型（1 请求、2 应答）、发送口（'A'/'B'）、序号（u32 小端）、应答计数（u32）、
 *   请求方的口、17 字节数据、CRC-16/MCRF4XX（小端）。应答带回请求的序号与数据，发起端逐字节核对。
 * - 回声：收发器发送时若不关接收，会收到自己发的帧。发起端收到"请求"、应答端收到"应答"都算回声，单独计数。
 * - 能力零 RTOS，只提供 init()/step()；UART 由组合根注入，未接线的口照常发、记为丢失。
 */
class LinkCheck final
{
  public:
    static constexpr std::size_t PORT_COUNT{2U};
    static constexpr std::size_t FRAME_LENGTH{32U};
    static constexpr std::size_t PAYLOAD_OFFSET{13U};
    static constexpr std::size_t PAYLOAD_LENGTH{17U};
    static constexpr std::uint8_t HEADER_0{0xA5U};
    static constexpr std::uint8_t HEADER_1{0x5AU};
    static constexpr std::uint8_t KIND_REQUEST{1U};
    static constexpr std::uint8_t KIND_REPLY{2U};

    enum class Role : std::uint8_t
    {
        RESPONDER = 0U,
        INITIATOR = 1U,
    };

    struct Parameters
    {
        hal::os::Microseconds request_period_us; // 发起端发请求的时间格（等应答时顺延）
        hal::os::Microseconds reply_timeout_us;  // 发起端等应答的时限：超过算丢失，然后才发下一帧
    };

    struct Config
    {
        hal::Uart port_a;
        hal::Uart port_b;
        Parameters parameters;
    };

    /** 调试器写：role 变化时换角色、收发状态从头开始；clear_sequence 变化时只清零统计。 */
    struct Request
    {
        Role role;
        std::uint32_t clear_sequence;
    };

    /** 每个口的统计，调试器可读（只有运行 step() 的任务写）。 */
    struct PortReport
    {
        std::uint32_t rx_bytes;
        std::uint32_t frames;          // CRC 对、类型对的帧（发起端：应答；应答端：请求），不含回声
        std::uint32_t echo_frames;     // 收到自己这一端发的那类帧
        std::uint32_t bad_frames;      // 帧头对但 CRC 或长度不对
        std::uint32_t discarded_bytes; // 重新找帧头时丢掉的字节
        std::uint32_t sent;            // 发出的帧（发起端：请求；应答端：应答）
        std::uint32_t write_busy;      // 要发时上一帧还没发完
        std::uint32_t write_failed;    // write() 的其他失败
        std::uint32_t lost;            // 发起端：超时没等到应答；应答端：请求序号的跳号
        std::uint32_t unexpected;      // 发起端：序号对不上的应答
        std::uint32_t payload_errors;  // 发起端：应答带回的数据与请求不同
        std::uint32_t last_sequence;   // 最近一帧有效帧的序号
        hal::os::Microseconds last_frame_us;
        hal::os::Microseconds rtt_last_us; // 发起端：发请求到处理应答的时间（按 step 的时刻，分辨率是任务周期）
        hal::os::Microseconds rtt_max_us;
        std::uint8_t peer_port; // 对端从哪个口发来（'A'/'B'），0 = 还没收到
        bool port_ready;
        hal::Uart::Statistics uart;
    };

    struct Report
    {
        Role role;
        std::uint32_t clear_count;
        std::array<PortReport, PORT_COUNT> ports;
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    void step(hal::os::Microseconds now) noexcept;

    /** 测试用：与调试器写 request_ 相同。 */
    void request(const Request &request) noexcept
    {
        request_ = request;
    }

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

    /** 按序号生成请求的数据（应答原样带回）；测试与核对用。 */
    [[nodiscard]] static std::array<std::uint8_t, PAYLOAD_LENGTH> payload_of(std::uint32_t sequence) noexcept;

  private:
    struct PortState
    {
        hal::Uart port{0U};
        std::uint8_t tag{0U};
        std::array<std::uint8_t, 2U * FRAME_LENGTH> buffer{};
        std::size_t length{0U};
        std::uint32_t next_sequence{0U};
        bool outstanding{false};
        std::uint32_t outstanding_sequence{0U};
        hal::os::Microseconds sent_us{0U};
        hal::os::Microseconds next_request_us{0U}; // 发起端：下一格的时刻
        bool has_request{false};                   // 发起端：发过请求（next_request_us 有效）
        bool has_peer{false};                      // 应答端：收到过请求（peer_sequence 有效）
        std::uint32_t peer_sequence{0U};           // 应答端：上一帧请求的序号
        std::uint32_t reply_count{0U};
    };

    void apply_request() noexcept;
    void receive(std::size_t index, hal::os::Microseconds now) noexcept;
    void handle_frame(std::size_t index, const std::uint8_t *frame, hal::os::Microseconds now) noexcept;
    void handle_reply(std::size_t index, const std::uint8_t *frame, hal::os::Microseconds now) noexcept;
    void handle_request(std::size_t index, const std::uint8_t *frame) noexcept;
    void run_initiator(std::size_t index, hal::os::Microseconds now) noexcept;
    bool send(std::size_t index, const std::array<std::uint8_t, FRAME_LENGTH> &frame) noexcept;

    Parameters parameters_{};
    std::array<PortState, PORT_COUNT> ports_{};
    Request request_{Role::RESPONDER, 0U};
    Request applied_{Role::RESPONDER, 0U};
    Report report_{};
    bool initialized_{false};
};

} // namespace bringup

#endif // BRINGUP_LINK_CHECK_HPP

#ifndef REFEREE_REFEREE_HPP
#define REFEREE_REFEREE_HPP

#include "driver/protocol/referee/referee_commands.hpp"
#include "driver/protocol/referee/referee_frame.hpp"
#include "driver/protocol/referee/referee_messages.hpp"
#include "hal/os/clock.hpp"
#include "hal/uart.hpp"
#include "middleware/topic/topic.hpp"
#include "topics/referee.hpp"

#include <array>
#include <cstdint>

namespace referee
{

/**
 * @brief 裁判系统常规链路能力：收 115200 上的裁判系统数据，解码、去重、发布 topic。
 *
 * 第一版只收不发：帧层定界、消息解码、派生量（剩余可发弹数、可持续射速、超热量预警）与
 * 链路判活。原始帧留在 Snapshot 里给调试器看，对外只发语义 topic。
 *
 * 每个 step()：把 UART 收到的字节喂给帧层，循环取帧、按命令解码；再更新链路状态并按需发布。
 * 能力零 RTOS；UART 端口由组合根在构造时注入。
 */
class Referee final
{
  public:
    /** 来自 profile 的参数（params.hpp）。 */
    struct Parameters
    {
        std::uint8_t robot_id;                 // 自身 ID；0 表示从 0x0201 学
        std::uint16_t heat_per_shot_17mm;      // 规则常数：17 mm 每发热量
        hal::os::Microseconds link_timeout_us; // 这么久没有帧就当链路断了
    };

    /** 最近解出的全部数据，调试器可读；topic 发布时从这里取。 */
    struct Snapshot
    {
        protocol::RefereeGameStatus game_status{};
        protocol::RefereeGameResult game_result{};
        protocol::RefereeTeamHealth team_health{};
        protocol::RefereeFieldEvent field_event{};
        protocol::RefereeWarning warning{};
        protocol::RefereeDartInfo dart_info{};
        protocol::RefereeRobotStatus robot_status{};
        protocol::RefereePowerHeat power_heat{};
        protocol::RefereePosition position{};
        protocol::RefereeBuff buff{};
        protocol::RefereeHurt hurt{};
        protocol::RefereeShoot shoot{};
        protocol::RefereeProjectileAllowance allowance{};
        protocol::RefereeRfid rfid{};
        protocol::RefereeDartClient dart_client{};
        protocol::RefereeGroundRobots ground_robots{};
        protocol::RefereeRadarMark radar_mark{};
        protocol::RefereeSentryInfo sentry_info{};
        protocol::RefereeRadarInfo radar_info{};
        protocol::RefereeMapCommand map_command{};
        std::uint32_t received_mask{0U}; // 位 = protocol::referee_command_index()
        std::uint32_t hit_count{0U};
        std::uint32_t shoot_count{0U};
        std::uint32_t map_sequence{0U}; // 0x0303 内容变化的次数
        std::uint8_t robot_id{0U};      // 参数给的或从 0x0201 学到的自身 ID
    };

    /** 统计，调试器可读（只有运行 step() 的任务写）。 */
    struct Report
    {
        bool connected;
        bool port_ready;
        hal::os::Microseconds last_frame_us;
        std::uint32_t received_bytes;
        std::uint32_t frames;
        std::uint32_t rejected; // CRC8、CRC16、长度不符
        std::uint32_t unknown_commands;
        std::uint32_t discarded_bytes;
        std::uint32_t overflow_bytes;
        std::uint32_t decode_failures;
        std::uint32_t duplicate_hits;
        std::uint32_t duplicate_map_commands;
        std::uint32_t published_topics;
        std::array<std::uint32_t, protocol::REFEREE_COMMAND_COUNT> command_counts;
    };

    constexpr explicit Referee(hal::uart::Port &port) noexcept : port_{port} {}

    /** 检查参数并取得全部 topic 的发布句柄。 */
    [[nodiscard]] bool init(const Parameters &parameters) noexcept;

    void step(hal::os::Microseconds now) noexcept;

    [[nodiscard]] const Snapshot &snapshot() const noexcept
    {
        return snapshot_;
    }

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    static constexpr std::uint8_t DIRTY_MATCH{1U << 0U};
    static constexpr std::uint8_t DIRTY_SELF{1U << 1U};
    static constexpr std::uint8_t DIRTY_POWER{1U << 2U};
    static constexpr std::uint8_t DIRTY_AMMO{1U << 3U};
    static constexpr std::uint8_t DIRTY_TEAM{1U << 4U};
    static constexpr std::uint8_t DIRTY_FIELD{1U << 5U};
    static constexpr std::uint8_t DIRTY_EVENTS{1U << 6U};
    static constexpr std::uint8_t DIRTY_LINK{1U << 7U};
    static constexpr std::uint16_t DIRTY_MAP_COMMAND{1U << 8U};

    static constexpr hal::os::Microseconds LINK_PUBLISH_PERIOD_US{1000000U};

    static constexpr std::uint32_t mask_of(protocol::RefereeCommand command) noexcept
    {
        return 1U << protocol::referee_command_index(static_cast<std::uint16_t>(command));
    }

    void handle_frame(const protocol::RefereeFrameParser::Frame &frame, hal::os::Microseconds now) noexcept;
    void update_link(hal::os::Microseconds now) noexcept;
    void publish(hal::os::Microseconds now) noexcept;

    hal::uart::Port &port_;
    Parameters parameters_{};
    protocol::RefereeFrameParser parser_{};
    protocol::RefereeFrameParser::Frame frame_{};
    Snapshot snapshot_{};
    Report report_{};
    topic::Publisher<topics::referee::Match> match_publisher_{};
    topic::Publisher<topics::referee::Self> self_publisher_{};
    topic::Publisher<topics::referee::Power> power_publisher_{};
    topic::Publisher<topics::referee::Ammo> ammo_publisher_{};
    topic::Publisher<topics::referee::Team> team_publisher_{};
    topic::Publisher<topics::referee::Field> field_publisher_{};
    topic::Publisher<topics::referee::Events> events_publisher_{};
    topic::Publisher<topics::referee::Link> link_publisher_{};
    topic::Publisher<topics::referee::MapCommand> map_command_publisher_{};
    bool has_frame_{false};
    bool last_connected_{false};
    bool has_link_publish_{false};
    bool has_map_command_{false};
    hal::os::Microseconds last_frame_us_{0U};
    hal::os::Microseconds last_link_publish_us_{0U};
    std::uint16_t dirty_{0U};
    protocol::RefereeMapCommand last_map_command_{};
    std::uint32_t events_sequence_{0U};
};

} // namespace referee

#endif // REFEREE_REFEREE_HPP

#ifndef REMOTE_REMOTE_HPP
#define REMOTE_REMOTE_HPP

#include "driver/protocol/sbus/sbus.hpp"
#include "hal/os/clock.hpp"
#include "hal/uart.hpp"
#include "middleware/topic/topic.hpp"
#include "topics/operator_input.hpp"
#include "topics/remote.hpp"

#include <array>
#include <cstdint>

namespace remote
{

/** 参数里表示"没有这个通道"。 */
inline constexpr std::uint8_t NO_CHANNEL{0xFFU};

/**
 * @brief 遥控：SBUS 字节流 → 统一的操作输入 `remote.input`。
 *
 * 本能力只做翻译：摇杆按标定归一化到 [−1, 1]（扣中位、按方向、按死区），拨杆按门限换成档位，
 * 读不到的通道填 NONE / 0。拨杆代表什么功能、能不能动，由仲裁能力判断。
 *
 * 每个 step() 都发布一次 `remote.input`：仲裁按自己记下的收到时刻判断这个来源还活着没有。
 * 失控保护帧或超过 `frame_timeout_us` 没有正常帧时 `connected` 为假，摇杆与拨杆保持上一份正常值
 * （失控帧里的值是接收机预设的，不可信）。带丢帧标志的帧不算正常帧：里面是接收机重复的旧值，
 * 偶尔一帧不影响，连续到超时就断开；`lost_burst_frames` 帧落在 `lost_burst_window_us` 以内也断开（接收机在丢帧帧
 * 之间夹着不带标志的帧时，正常帧超时会被续上），之后一个窗口里不再成串才恢复。用到的通道超出 `minimum_valid_raw`–`maximum_valid_raw` 的帧同样不算正常帧。
 *
 * 帧边界靠帧间空闲认：某一轮 step() 没读到字节就算线路空过（见 `protocol::SbusParser`）。所以周期要大于一个
 * 字节的时间、小于帧间空闲（14 ms 一帧的接收机约 11 ms），上电后第一次空闲之前的字节都不用。
 *
 * 上电后按固定周期（如 5 ms）调用 step()。能力零 RTOS，UART 端口由组合根在构造时注入。
 */
class Remote final
{
  public:
    /** 一根摇杆的标定：中位与两端的原始值、方向、归一化之后的死区。 */
    struct Stick
    {
        std::uint8_t channel{NO_CHANNEL}; // 0–15
        std::uint16_t minimum_raw{0U};
        std::uint16_t center_raw{0U};
        std::uint16_t maximum_raw{0U};
        bool inverted{false}; // 反装、或想让摇杆方向与默认相反
        float deadband{0.0F}; // 归一化之后的死区，0 表示不过滤
    };

    /**
     * @brief 一个拨杆的标定：低于 lower_raw 是 low_position，高于 upper_raw 是 high_position，
     *        两者之间是 MIDDLE。两档开关把两个门限填成同一个值。
     */
    struct Switch
    {
        std::uint8_t channel{NO_CHANNEL};
        std::uint16_t lower_raw{0U};
        std::uint16_t upper_raw{0U};
        topics::SwitchPosition low_position{topics::SwitchPosition::NONE};
        topics::SwitchPosition high_position{topics::SwitchPosition::NONE};
    };

    /** 来自 profile 的参数（params.hpp）。 */
    struct Parameters
    {
        std::array<Stick, topics::STICK_COUNT> sticks{};
        std::array<Switch, topics::SWITCH_COUNT> switches{};
        hal::os::Microseconds frame_timeout_us{100000U}; // 这么久没有正常帧就当链路断了
        // 丢帧标志成串：lost_burst_frames 帧带丢帧标志的帧落在 lost_burst_window_us 以内，就当链路断了，
        // 之后这么久里不再成串才恢复。遥控器关机后接收机会在丢帧帧之间夹几帧不带标志的帧，只靠正常帧超时
        // 会被它们一次次续上。平时的丢帧是零星的单帧，不触发。0 = 不用
        std::uint8_t lost_burst_frames{0U};
        hal::os::Microseconds lost_burst_window_us{200000U};
        // 用到的通道（摇杆与拨杆）原始值的合理范围：有一个超出就当坏帧，不更新、不算正常帧。
        // 接收机出错时整帧可能是 0；默认 0–2047 不检查
        std::uint16_t minimum_valid_raw{0U};
        std::uint16_t maximum_valid_raw{2047U};
    };

    /** 统计，调试器可读（只有运行 step() 的任务写）。 */
    struct Report
    {
        std::uint32_t bytes;        // 读到的字节
        std::uint32_t frames;       // 解析出的帧
        std::uint32_t rejected;     // 格式不对的帧
        std::uint32_t failsafe;     // 接收机报告失控保护的帧
        std::uint32_t frame_lost;   // 接收机报告丢帧、没到失控保护的帧
        std::uint32_t out_of_range; // 用到的通道超出合理范围、当坏帧扔掉的帧
        std::array<float, topics::STICK_COUNT> sticks;
        std::array<topics::SwitchPosition, topics::SWITCH_COUNT> switches;
        bool connected; // 链路活着：超时以内有正常帧、没有失控保护
        bool fresh;     // 最近一帧在超时以内
        bool port_ready;
        std::uint32_t lost_bursts; // 丢帧标志成串、判为断开的次数
    };

    static constexpr std::size_t MAXIMUM_LOST_BURST_FRAMES{8U};

    constexpr explicit Remote(hal::uart::Port &port) noexcept : port_{port} {}

    /** 检查参数并取得 remote.input 的发布句柄。 */
    [[nodiscard]] bool init(const Parameters &parameters) noexcept;

    void step(hal::os::Microseconds now) noexcept;

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    void note_lost_frame(hal::os::Microseconds now) noexcept;

    hal::uart::Port &port_;
    Parameters parameters_{};
    protocol::SbusParser parser_{};
    topic::Publisher<topics::OperatorInput> input_publisher_{};
    Report report_{};
    hal::os::Freshness frame_fresh_{};  // 任意一帧（含失控保护、丢帧标志）的新鲜度，超时锁存
    hal::os::Freshness normal_fresh_{}; // 正常帧的新鲜度，超时锁存
    hal::os::Freshness lost_burst_{};   // 最近一次丢帧标志成串的时刻，过了窗口才恢复
    std::array<hal::os::Microseconds, MAXIMUM_LOST_BURST_FRAMES> lost_stamps_{}; // 最近几帧丢帧的时刻，环形
    std::size_t lost_next_{0U};
    std::size_t lost_recorded_{0U}; // 环里有效的个数：最新一帧丢帧过了窗口就清零
    bool failsafe_{false};
};

} // namespace remote

#endif

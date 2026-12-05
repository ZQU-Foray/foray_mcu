#ifndef POWER_METER_POWER_METER_HPP
#define POWER_METER_POWER_METER_HPP

#include "driver/protocol/power_meter/power_meter_frame.hpp"
#include "hal/os/clock.hpp"
#include "hal/uart.hpp"
#include "middleware/topic/topic.hpp"
#include "topics/power.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// 电流计分电板能力：USART1 上的私有协议 → topics::power::measurement。
//
// - 分电板按轮序映射：`Parameters::channel_of_wheel` 给出每个轮用分电板的哪一路，0xFF = 未接；
//   换接线只改 profile 参数，不动代码。
// - 每解析出一帧就发布一次（最新值语义）；某路状态非 0 时该轮的有效位为 0，数值不用。
// - 能力零 RTOS，只提供 init()/step()；UART 由组合根注入。

namespace power_meter
{

class PowerMeter final
{
  public:
    static constexpr std::size_t WHEEL_COUNT{topics::power::WHEEL_COUNT};
    static constexpr std::uint8_t UNUSED_CHANNEL{0xFFU};

    /** 通道映射：每个轮用分电板的哪一路（0–7），0xFF = 未接。轮序与底盘关节一致。 */
    struct Parameters
    {
        std::array<std::uint8_t, WHEEL_COUNT> channel_of_wheel{};
    };

    struct Config
    {
        hal::uart::Port *port{nullptr}; // 为空时 init() 失败
        Parameters parameters;
    };

    struct Report
    {
        std::uint32_t received_bytes{0U};
        std::uint32_t frames{0U};
        std::uint32_t rejected{0U};
        std::uint32_t discarded_bytes{0U};
        std::uint32_t overflow_bytes{0U};
        std::uint8_t last_flags{0U};
        std::uint8_t last_count{0U};
        std::uint8_t last_valid_mask{0U};
        std::array<float, WHEEL_COUNT> last_power_w{};   // 最近一帧按轮序的功率，调试器可读
        std::array<float, WHEEL_COUNT> last_voltage_v{}; // flags 带电压时有效
        std::array<float, WHEEL_COUNT> last_current_a{}; // flags 带电流时有效
        bool has_frame{false};
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    /** 读空 UART 接收队列，解析出几帧就发布几次；没有字节或没有完整帧时不动。 */
    void step(hal::os::Microseconds now) noexcept;

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    void handle_frame(const protocol::PowerMeterFrameParser::Frame &frame, hal::os::Microseconds now) noexcept;

    hal::uart::Port *port_{nullptr};
    Parameters parameters_{};
    protocol::PowerMeterFrameParser parser_{};
    topic::Publisher<topics::power::Measurement> publisher_{};
    Report report_{};
};

} // namespace power_meter

#endif // POWER_METER_POWER_METER_HPP

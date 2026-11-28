#ifndef TOPICS_POWER_HPP
#define TOPICS_POWER_HPP

#include "hal/os/clock.hpp"
#include "middleware/topic/topic.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// 电流计分电板：每个轮一份功率/电压/电流。轮序与底盘关节一致：左上、左下、右下、右上。

namespace topics::power
{

inline constexpr std::size_t WHEEL_COUNT{4U};

struct Channel
{
    float power_w;
    float voltage_v;
    float current_a;
};

struct Measurement
{
    std::array<Channel, WHEEL_COUNT> wheels;
    float total_power_w;
    std::uint8_t valid_mask; // bit i = 第 i 个轮的数据有效
    std::uint8_t flags;      // 分电板这一帧的 flags：bit0 电压、bit1 电流、bit2 功率
    hal::os::Microseconds timestamp_us;
};

inline topic::Topic<Measurement> measurement{"power.measurement"};

} // namespace topics::power

#endif // TOPICS_POWER_HPP

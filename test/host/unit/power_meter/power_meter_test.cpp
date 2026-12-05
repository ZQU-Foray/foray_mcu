// power_meter：分电板帧 → power.measurement；通道映射、半帧、CRC 错误与粘包。
#include "mock_hal.hpp"
#include "mock_os.hpp"
#include "power_meter/power_meter.hpp"
#include "topics/power.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace
{

using power_meter::PowerMeter;

// 2026-11-28 实抓：flags 0x04、count 4、M3 = 1221 mW
constexpr std::array<std::uint8_t, 25> FRAME{0xAAU, 0x55U, 0x04U, 0x04U, 0x00U, 0x04U, 0x00U, 0x00U, 0x00U,
                                             0x00U, 0x08U, 0x00U, 0x00U, 0x00U, 0x00U, 0xC5U, 0x04U, 0x00U,
                                             0x00U, 0x00U, 0x08U, 0x00U, 0x00U, 0x00U, 0xD4U};

mock::uart::Port g_port; // 分电板串口的替身

bool near(const float actual, const float expected, const float tolerance = 1.0e-5F)
{
    return std::fabs(actual - expected) <= tolerance;
}

void test_invalid_mapping()
{
    mock::reset();
    mock::uart::Port port;

    PowerMeter duplicate;
    assert(!duplicate.init(PowerMeter::Config{&port, {{0U, 0U, 0xFFU, 0xFFU}}}));

    PowerMeter out_of_range;
    assert(!out_of_range.init(PowerMeter::Config{&port, {{8U, 0xFFU, 0xFFU, 0xFFU}}}));

    PowerMeter no_port;
    assert(!no_port.init(PowerMeter::Config{nullptr, {{2U, 0xFFU, 0xFFU, 0xFFU}}}));
    no_port.step(1000U); // 没 init 成功：什么也不做
}

void test_frame_and_mapping(PowerMeter &meter, topic::Subscriber<topics::power::Measurement> &subscriber)
{
    assert(g_port.inject(FRAME.data(), FRAME.size()) == FRAME.size());
    meter.step(2000U);

    topics::power::Measurement message{};
    assert(subscriber.update(message));
    assert(message.flags == 0x04U);
    assert(message.valid_mask == 0x01U); // 只映射了第 0 个轮（通道 2）
    assert(near(message.wheels[0].power_w, 1.221F));
    assert(near(message.total_power_w, 1.221F));
    assert(message.wheels[1].power_w == 0.0F && message.wheels[2].power_w == 0.0F);
    assert(message.timestamp_us == 2000U);
    assert(meter.report().frames == 1U && meter.report().has_frame);
    assert(meter.report().last_flags == 0x04U && meter.report().last_count == 4U);
    assert(meter.report().last_valid_mask == 0x01U);
    assert(near(meter.report().last_power_w[0], 1.221F));
    assert(meter.report().last_power_w[1] == 0.0F && meter.report().last_power_w[2] == 0.0F);
    assert(meter.report().last_voltage_v[0] == 0.0F && meter.report().last_current_a[0] == 0.0F); // 0x04 没有 V/I

    // 没有新字节：不发布
    meter.step(3000U);
    assert(!subscriber.update(message));
}

void test_partial_and_crc(PowerMeter &meter, topic::Subscriber<topics::power::Measurement> &subscriber)
{
    // 半帧：不发布；补上剩下的一半：发布
    assert(g_port.inject(FRAME.data(), 10U) == 10U);
    meter.step(2000U);
    topics::power::Measurement message{};
    assert(!subscriber.update(message));
    assert(g_port.inject(FRAME.data() + 10U, FRAME.size() - 10U) == FRAME.size() - 10U);
    meter.step(3000U);
    assert(subscriber.update(message));
    assert(near(message.wheels[0].power_w, 1.221F));

    // CRC 错误：不发布，rejected 计数
    std::array<std::uint8_t, 25> corrupt = FRAME;
    corrupt[6] ^= 0x01U;
    assert(g_port.inject(corrupt.data(), corrupt.size()) == corrupt.size());
    meter.step(4000U);
    assert(!subscriber.update(message));
    assert(meter.report().rejected >= 1U);

    // 粘包：两帧一次到，发布两次（订阅者读到最新一帧）
    std::array<std::uint8_t, 50> double_frame{};
    for (std::size_t index = 0U; index < FRAME.size(); ++index)
    {
        double_frame[index] = FRAME[index];
        double_frame[FRAME.size() + index] = FRAME[index];
    }
    assert(g_port.inject(double_frame.data(), double_frame.size()) == double_frame.size());
    meter.step(5000U);
    assert(subscriber.update(message));
    assert(meter.report().frames == 4U); // 第一帧 + 半帧补全 + 两帧粘包
}

} // namespace

int main()
{
    test_invalid_mapping();

    mock::reset();
    mock::set_now_us(1000U);
    PowerMeter meter;
    assert(meter.init(PowerMeter::Config{&g_port, {{2U, 0xFFU, 0xFFU, 0xFFU}}}));
    topic::Subscriber<topics::power::Measurement> subscriber{topics::power::measurement};

    test_frame_and_mapping(meter, subscriber);
    test_partial_and_crc(meter, subscriber);
    return 0;
}

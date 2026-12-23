// remote::Remote 在 platform/mock 上：UART 替身注入 SBUS 帧，测试核对发布的 two 个 topic。
// 每个 topic 只能有一个发布者，场景按参数分进程运行（与 imu 相同）。
// 覆盖：remote.input 的摇杆归一化/死区/反向、拨杆门限、失控保护与超时保持上一份正常值、通道超出合理范围、参数检查；
// 实测数据按接收机的时序回放，连接不断、没有错位的指令。
// 安全门那条路（拨杆上升沿、arm_sequence）已经搬到仲裁，见 unit/command/arbiter_test.cpp。
#include "mock_hal.hpp"
#include "remote/remote.hpp"
#include "support/sbus_capture.hpp"
#include "topics/operator_input.hpp"
#include "topics/remote.hpp"
#include "topics/safety.hpp"

#include <array>
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

namespace
{

// SBUS 口的替身。每个场景是单独的进程，替身对象放在文件作用域。
mock::uart::Port g_port;
constexpr hal::os::Microseconds FRAME_TIMEOUT{100000U};
constexpr std::uint8_t RUN_CHANNEL{6U};

using Channels = std::array<std::uint16_t, protocol::SbusParser::CHANNEL_COUNT>;

Channels channels_with(std::uint16_t value)
{
    Channels channels{};
    channels.fill(value);
    return channels;
}

std::array<std::uint8_t, protocol::SbusParser::FRAME_SIZE> sbus_frame(const Channels &channels, std::uint8_t flags)
{
    std::array<std::uint8_t, protocol::SbusParser::FRAME_SIZE> frame{};
    frame[0] = protocol::SbusParser::START_BYTE;
    std::uint32_t bits = 0U;
    std::uint32_t bit_count = 0U;
    std::size_t index = 1U;
    for (const std::uint16_t value : channels)
    {
        bits |= static_cast<std::uint32_t>(value & 0x07FFU) << bit_count;
        bit_count += 11U;
        while (bit_count >= 8U)
        {
            frame[index++] = static_cast<std::uint8_t>(bits & 0xFFU);
            bits >>= 8U;
            bit_count -= 8U;
        }
    }
    frame[23] = flags;
    frame[24] = 0x00U;
    return frame;
}

void inject(const std::array<std::uint8_t, protocol::SbusParser::FRAME_SIZE> &frame)
{
    assert(g_port.inject(frame.data(), frame.size()) == frame.size());
}

remote::Remote::Parameters parameters()
{
    remote::Remote::Parameters parameters{};
    parameters.sticks = {
        remote::Remote::Stick{0U, 0U, 500U, 1000U, false, 0.05F},
        remote::Remote::Stick{1U, 0U, 500U, 1000U, true, 0.05F}, // 反装
        remote::Remote::Stick{2U, 0U, 500U, 1000U, false, 0.0F},
        remote::Remote::Stick{3U, 0U, 500U, 1000U, false, 0.0F},
    };
    parameters.switches = {
        remote::Remote::Switch{4U, 1000U, 1500U, topics::SwitchPosition::DOWN, topics::SwitchPosition::UP},
        remote::Remote::Switch{5U, 1000U, 1500U, topics::SwitchPosition::DOWN, topics::SwitchPosition::UP},
    };
    parameters.frame_timeout_us = FRAME_TIMEOUT;
    return parameters;
}

struct Harness
{
    remote::Remote remote{g_port};
    topic::Subscriber<topics::OperatorInput> input{topics::remote::input};

    bool init(const remote::Remote::Parameters &configuration = parameters())
    {
        if (!remote.init(configuration))
        {
            return false;
        }
        remote.step(0U); // 线路空闲的一轮：之后才开始认帧
        return true;
    }

    topics::OperatorInput publish_input(hal::os::Microseconds now)
    {
        remote.step(now);
        topics::OperatorInput message{};
        assert(input.update(message));
        return message;
    }
};

// 参数检查
int scenario_reject()
{
    remote::Remote remote{g_port};
    remote::Remote::Parameters bad = parameters();
    bad.sticks[0].channel = 16U;
    assert(!remote.init(bad));
    bad = parameters();
    bad.sticks[0].center_raw = 1001U;
    assert(!remote.init(bad));
    bad = parameters();
    bad.sticks[0].deadband = 1.0F;
    assert(!remote.init(bad));
    bad = parameters();
    bad.switches[0].channel = 16U;
    assert(!remote.init(bad));
    bad = parameters();
    bad.switches[0].low_position = topics::SwitchPosition::NONE;
    assert(!remote.init(bad));
    bad = parameters();
    bad.frame_timeout_us = 0U;
    assert(!remote.init(bad));
    bad = parameters();
    bad.lost_burst_frames = 9U; // 环只有 8 格
    assert(!remote.init(bad));
    bad = parameters();
    bad.lost_burst_frames = 3U;
    bad.lost_burst_window_us = 0U;
    assert(!remote.init(bad));
    bad = parameters();
    bad.minimum_valid_raw = 1200U;
    bad.maximum_valid_raw = 1100U;
    assert(!remote.init(bad));
    std::puts("remote reject: 全部通过");
    return 0;
}

// remote.input：摇杆归一化、死区、反向、拨杆门限；失控保护与超时保持上一份正常值
int scenario_input()
{
    Harness harness;
    assert(harness.init());

    Channels channels = channels_with(500U); // 摇杆都在中位
    channels[4] = 800U;                      // 拨杆 0：低于 1000 → DOWN
    channels[5] = 1400U;                     // 拨杆 1：1000–1500 之间 → MIDDLE
    channels[RUN_CHANNEL] = 1700U;
    inject(sbus_frame(channels, 0x00U));
    topics::OperatorInput input = harness.publish_input(1000U);
    assert(input.has_remote && !input.has_keyboard_mouse && input.connected);
    for (std::size_t index = 0U; index < topics::STICK_COUNT; ++index)
    {
        assert(input.sticks[index] == 0.0F);
    }
    assert(input.switches[0] == topics::SwitchPosition::DOWN);
    assert(input.switches[1] == topics::SwitchPosition::MIDDLE);
    assert(input.switches[2] == topics::SwitchPosition::NONE);
    assert(input.timestamp_us == 1000U);

    // 满量程、中间值；1 号摇杆反装；没有死区的摇杆按原始比例
    channels[0] = 1000U;
    channels[1] = 1000U;
    channels[2] = 525U;  // 归一化 0.05
    channels[3] = 550U;  // 归一化 0.1
    channels[4] = 1700U; // 拨杆 0：高于 1500 → UP
    channels[5] = 1700U; // 拨杆 1：UP
    inject(sbus_frame(channels, 0x00U));
    input = harness.publish_input(2000U);
    assert(input.sticks[topics::STICK_RIGHT_X] == 1.0F);
    assert(input.sticks[topics::STICK_RIGHT_Y] == -1.0F); // 反装
    assert(input.sticks[topics::STICK_LEFT_X] > 0.049F && input.sticks[topics::STICK_LEFT_X] < 0.051F);
    assert(input.sticks[topics::STICK_LEFT_Y] > 0.099F && input.sticks[topics::STICK_LEFT_Y] < 0.101F);
    assert(input.switches[0] == topics::SwitchPosition::UP && input.switches[1] == topics::SwitchPosition::UP);

    // 死区：归一化 0.05 落在死区边界上算 0；0.1 在死区之外，重新拉伸到 0.0526（满量程仍是 ±1）
    channels[0] = 525U;
    inject(sbus_frame(channels, 0x00U));
    assert(harness.publish_input(2500U).sticks[topics::STICK_RIGHT_X] == 0.0F);
    channels[0] = 550U;
    inject(sbus_frame(channels, 0x00U));
    input = harness.publish_input(2600U);
    assert(input.sticks[topics::STICK_RIGHT_X] > 0.052F && input.sticks[topics::STICK_RIGHT_X] < 0.054F);

    // 负极值：0 号摇杆到最小
    channels[0] = 0U;
    inject(sbus_frame(channels, 0x00U));
    input = harness.publish_input(3000U);
    assert(input.sticks[topics::STICK_RIGHT_X] == -1.0F);

    // 失控保护：connected 为假，摇杆与拨杆保持上一份正常值
    channels[0] = 1000U;
    channels[4] = 800U;
    inject(sbus_frame(channels, 0x08U));
    input = harness.publish_input(4000U);
    assert(!input.connected);
    assert(input.sticks[topics::STICK_RIGHT_X] == -1.0F); // 上一份正常值（0 号摇杆到最小）
    assert(input.switches[0] == topics::SwitchPosition::UP);

    // 超时：同样 connected 为假
    input = harness.publish_input(4000U + FRAME_TIMEOUT);
    assert(!input.connected);
    assert(input.sticks[topics::STICK_RIGHT_X] == -1.0F);
    assert(input.timestamp_us == 3000U); // 最近一帧正常帧的时刻
    return 0;
}

// 只来过一帧：超时断开以后一直断开，跨过时刻回绕也不会又算连着（值也不会被当成新的）
int scenario_stale_wrap()
{
    Harness harness;
    assert(harness.init());
    Channels channels = channels_with(500U);
    channels[RUN_CHANNEL] = 1700U;
    inject(sbus_frame(channels, 0x00U));
    assert(harness.publish_input(1000U).connected);
    for (const hal::os::Microseconds age : {FRAME_TIMEOUT + 1000U, 0x7FFFFFFFU, 0x80000000U, 0xFFFFFFFFU - 500U, 1000U})
    {
        const topics::OperatorInput input = harness.publish_input(1000U + age);
        assert(!input.connected);
        assert(!harness.remote.report().fresh && !harness.remote.report().connected);
    }
    inject(sbus_frame(channels, 0x00U)); // 新的一帧来了照常连上
    assert(harness.publish_input(3000U).connected);
    return 0;
}

// 丢帧标志：偶尔一帧不断、不更新值；连续到超时就断开，不等失控保护；来一帧正常的就恢复
int scenario_frame_lost()
{
    constexpr std::uint8_t LOST{0x04U};
    constexpr hal::os::Microseconds PERIOD{10000U};
    Harness harness;
    assert(harness.init());
    Channels normal = channels_with(500U);
    normal[0] = 1000U;
    const Channels other = channels_with(500U); // 丢帧标志的帧里换一个值，看有没有被用上

    inject(sbus_frame(other, LOST)); // 还没有过正常帧：不算连上
    assert(!harness.publish_input(PERIOD).connected);

    hal::os::Microseconds now = 2U * PERIOD;
    inject(sbus_frame(normal, 0x00U));
    assert(harness.publish_input(now).connected);
    for (std::uint32_t round = 0U; round < 20U; ++round) // 丢一帧、好一帧交替
    {
        now += PERIOD;
        inject(sbus_frame(round % 2U == 0U ? other : normal, round % 2U == 0U ? LOST : std::uint8_t{0U}));
        const topics::OperatorInput input = harness.publish_input(now);
        assert(input.connected && input.sticks[topics::STICK_RIGHT_X] == 1.0F);
    }

    const hal::os::Microseconds last_normal = now;
    while (now < last_normal + 5U * FRAME_TIMEOUT)
    {
        now += PERIOD;
        inject(sbus_frame(other, LOST));
        const topics::OperatorInput input = harness.publish_input(now);
        assert(input.connected == (now < last_normal + FRAME_TIMEOUT));
        assert(input.sticks[topics::STICK_RIGHT_X] == 1.0F && input.timestamp_us == last_normal);
    }
    assert(harness.remote.report().frame_lost == 61U && harness.remote.report().failsafe == 0U);

    now += PERIOD;
    inject(sbus_frame(other, 0x00U));
    const topics::OperatorInput input = harness.publish_input(now);
    assert(input.connected && input.sticks[topics::STICK_RIGHT_X] == 0.0F);
    return 0;
}

// 丢帧标志成串（3 帧落在 200 ms 里）就断开：遥控器关机后接收机在丢帧帧之间夹着不带标志的帧，
// 只靠正常帧超时会被一次次续上；零星的单帧丢帧不断；成串停了、过了窗口才恢复
int scenario_lost_burst()
{
    constexpr std::uint8_t LOST{0x04U};
    constexpr hal::os::Microseconds PERIOD{10000U};
    constexpr hal::os::Microseconds WINDOW{200000U};
    remote::Remote::Parameters configuration = parameters();
    configuration.lost_burst_frames = 3U;
    configuration.lost_burst_window_us = WINDOW;
    Harness harness;
    assert(harness.init(configuration));
    const Channels normal = channels_with(500U);
    hal::os::Microseconds now = PERIOD;
    inject(sbus_frame(normal, 0x00U));
    assert(harness.publish_input(now).connected);

    // 零星丢帧：每 100 ms 一帧，200 ms 里最多两帧，一直连着；最后再隔开一个窗口
    for (std::uint32_t round = 1U; round <= 80U; ++round)
    {
        now += PERIOD;
        inject(sbus_frame(normal, round % 10U == 0U && round <= 50U ? LOST : std::uint8_t{0U}));
        assert(harness.publish_input(now).connected);
    }
    assert(harness.remote.report().lost_bursts == 0U);

    // 关机的样子：丢、丢、好、丢 → 第三帧丢帧就断开；之后好帧夹在丢帧里也不恢复
    const std::array<std::uint8_t, 12U> pattern{LOST, LOST, 0U, LOST, 0U, LOST, LOST, 0U, LOST, 0U, 0U, LOST};
    hal::os::Microseconds last_lost = 0U;
    for (std::size_t index = 0U; index < pattern.size(); ++index)
    {
        now += PERIOD;
        inject(sbus_frame(normal, pattern[index]));
        const bool connected = harness.publish_input(now).connected;
        assert(connected == (index < 3U)); // 第 4 帧（第三帧丢帧）起断开
        last_lost = pattern[index] == LOST ? now : last_lost;
    }
    assert(harness.remote.report().lost_bursts == 1U);

    // 成串停了，只剩正常帧：最后一帧丢帧过了窗口才恢复
    while (now < last_lost + WINDOW + 5U * PERIOD)
    {
        now += PERIOD;
        inject(sbus_frame(normal, 0x00U));
        assert(harness.publish_input(now).connected == (now - last_lost >= WINDOW));
    }

    return 0;
}

// 用到的通道超出合理范围（接收机出错时整帧是 0）：当坏帧，不更新值、不续连接；没用到的通道不管
int scenario_out_of_range()
{
    constexpr hal::os::Microseconds PERIOD{10000U};
    remote::Remote::Parameters configuration = parameters();
    configuration.minimum_valid_raw = 10U;
    configuration.maximum_valid_raw = 1700U;
    Harness harness;
    assert(harness.init(configuration));
    Channels normal = channels_with(500U);
    normal[0] = 1000U;
    normal[4] = 1600U; // 拨杆 0 在 UP
    normal[10] = 0U;   // 没用到的通道是 0：不影响
    hal::os::Microseconds now = PERIOD;
    inject(sbus_frame(normal, 0x00U));
    topics::OperatorInput input = harness.publish_input(now);
    assert(input.connected && input.sticks[topics::STICK_RIGHT_X] == 1.0F);
    assert(input.switches[0] == topics::SwitchPosition::UP);

    const hal::os::Microseconds last_normal = now;
    const Channels zero = channels_with(0U);
    while (now < last_normal + 2U * FRAME_TIMEOUT)
    {
        now += PERIOD;
        inject(sbus_frame(zero, 0x00U));
        input = harness.publish_input(now);
        assert(input.connected == (now < last_normal + FRAME_TIMEOUT));
        assert(input.sticks[topics::STICK_RIGHT_X] == 1.0F && input.switches[0] == topics::SwitchPosition::UP);
        assert(input.timestamp_us == last_normal);
    }
    assert(harness.remote.report().out_of_range == 20U);

    Channels high = normal;
    high[5] = 1800U; // 用到的拨杆超出上限
    now += PERIOD;
    inject(sbus_frame(high, 0x00U));
    assert(!harness.publish_input(now).connected && harness.remote.report().out_of_range == 21U);

    now += PERIOD;
    inject(sbus_frame(normal, 0x00U));
    assert(harness.publish_input(now).connected);
    return 0;
}

/**
 * 实测数据按时序回放：14.2 ms 一帧，5 ms 一轮。数据是静态的（摇杆回中、总开关关），把总开关改成开。
 * 上电时正在一帧中间。第一帧合格之后不能断开，摇杆一直是 0，总开关一直是开。
 * @param burst true：一帧收完、线路空闲时整块交付（板上的 DMA 接收）；false：逐字节交付
 */
int scenario_capture(bool burst)
{
    constexpr hal::os::Microseconds FRAME_PERIOD{14200U};
    constexpr hal::os::Microseconds BYTE_TIME{120U};
    constexpr hal::os::Microseconds STEP{5000U};
    constexpr std::size_t SKIPPED_BYTES{10U}; // 上电时第一帧已经发了这么多字节

    remote::Remote::Parameters calibration{};
    for (std::size_t index = 0U; index < topics::STICK_COUNT; ++index)
    {
        calibration.sticks[index] =
            remote::Remote::Stick{static_cast<std::uint8_t>(index + 1U), 321U, 992U, 1663U, false, 0.05F};
    }
    calibration.switches[0] =
        remote::Remote::Switch{0U, 992U, 992U, topics::SwitchPosition::DOWN, topics::SwitchPosition::UP};
    calibration.frame_timeout_us = FRAME_TIMEOUT;
    remote::Remote remote{g_port};
    assert(remote.init(calibration));
    topic::Subscriber<topics::OperatorInput> subscriber{topics::remote::input};

    std::vector<support::SbusBurst> bursts = support::load_sbus_capture(SBUS_CAPTURE_PATH);
    assert(bursts.size() == 557U);
    for (support::SbusBurst &burst_bytes : bursts)
    {
        burst_bytes[1] = 0x7FU; // 通道 0 = 1663
        burst_bytes[2] = static_cast<std::uint8_t>((burst_bytes[2] & 0xF8U) | 0x06U);
    }
    bursts.front().erase(bursts.front().begin(), bursts.front().begin() + SKIPPED_BYTES);

    std::size_t burst_index = 0U;
    std::size_t byte_index = 0U;
    bool connected = false;
    const auto end = static_cast<hal::os::Microseconds>(bursts.size()) * FRAME_PERIOD;
    for (hal::os::Microseconds now = STEP; now <= end; now += STEP)
    {
        while (burst_index < bursts.size())
        {
            const support::SbusBurst &bytes = bursts[burst_index];
            const auto start = static_cast<hal::os::Microseconds>(burst_index) * FRAME_PERIOD;
            const std::size_t last = burst ? bytes.size() : byte_index + 1U;
            if (start + static_cast<hal::os::Microseconds>(last) * BYTE_TIME > now)
            {
                break;
            }
            assert(g_port.inject(bytes.data() + byte_index, last - byte_index) == last - byte_index);
            byte_index = last;
            if (byte_index == bytes.size())
            {
                byte_index = 0U;
                ++burst_index;
            }
        }
        remote.step(now);
        topics::OperatorInput input{};
        assert(subscriber.update(input));
        assert(input.connected || !connected); // 连上以后不断
        connected = input.connected;
        assert(connected || now < 3U * FRAME_PERIOD);
        if (connected)
        {
            assert(input.switches[0] == topics::SwitchPosition::UP);
            for (const float stick : input.sticks)
            {
                assert(stick == 0.0F);
            }
        }
    }
    assert(remote.report().frames == bursts.size() - 1U); // 只少上电时的半帧
    return 0;
}

} // namespace

int main(int argc, char **argv)
{
    if (argc != 2)
    {
        std::fprintf(stderr, "用法：%s input|reject|frame_lost|out_of_range|capture_burst|capture_bytes\n", argv[0]);
        return 2;
    }
    const char *scenario = argv[1];
    if (std::strcmp(scenario, "reject") == 0)
    {
        return scenario_reject();
    }
    if (std::strcmp(scenario, "input") == 0)
    {
        return scenario_input();
    }
    if (std::strcmp(scenario, "lost_burst") == 0)
    {
        return scenario_lost_burst();
    }
    if (std::strcmp(scenario, "stale_wrap") == 0)
    {
        return scenario_stale_wrap();
    }
    if (std::strcmp(scenario, "frame_lost") == 0)
    {
        return scenario_frame_lost();
    }
    if (std::strcmp(scenario, "out_of_range") == 0)
    {
        return scenario_out_of_range();
    }
    if (std::strcmp(scenario, "capture_burst") == 0)
    {
        return scenario_capture(true);
    }
    if (std::strcmp(scenario, "capture_bytes") == 0)
    {
        return scenario_capture(false);
    }
    std::fprintf(stderr, "未知场景：%s\n", scenario);
    return 2;
}

// 电流计分电板帧层：文档里的两帧、实抓的一帧、V+I+P 组合、半帧/噪声/CRC 错误/粘包。
#include "driver/protocol/power_meter/power_meter_frame.hpp"
#include "utils/crc/crc8.hpp"

#include <array>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace
{

using protocol::PowerMeterFrameParser;
using Frame = PowerMeterFrameParser::Frame;

constexpr std::uint8_t FLAG_VOLTAGE{0x01U};
constexpr std::uint8_t FLAG_CURRENT{0x02U};
constexpr std::uint8_t FLAG_POWER{0x04U};

struct Builder
{
    std::array<std::uint8_t, 256> data{};
    std::size_t length{0U};

    void u8(const std::uint8_t value)
    {
        data[length] = value;
        ++length;
    }

    void i32(const std::int32_t value)
    {
        const std::uint32_t raw = static_cast<std::uint32_t>(value);
        u8(static_cast<std::uint8_t>(raw & 0xFFU));
        u8(static_cast<std::uint8_t>((raw >> 8U) & 0xFFU));
        u8(static_cast<std::uint8_t>((raw >> 16U) & 0xFFU));
        u8(static_cast<std::uint8_t>((raw >> 24U) & 0xFFU));
    }

    void finish()
    {
        data[length] = crc::crc8_calc(data.data(), length);
        ++length;
    }
};

void header(Builder &builder, const std::uint8_t flags, const std::uint8_t count)
{
    builder.u8(0xAAU);
    builder.u8(0x55U);
    builder.u8(flags);
    builder.u8(count);
}

void channel(Builder &builder,
             const std::uint8_t status,
             const std::uint8_t flags,
             const std::int32_t voltage_mv,
             const std::int32_t current_ua,
             const std::int32_t power_mw)
{
    builder.u8(status);
    if ((flags & FLAG_VOLTAGE) != 0U)
    {
        builder.i32(voltage_mv);
    }
    if ((flags & FLAG_CURRENT) != 0U)
    {
        builder.i32(current_ua);
    }
    if ((flags & FLAG_POWER) != 0U)
    {
        builder.i32(power_mw);
    }
}

bool near(const float actual, const float expected, const float tolerance = 1.0e-5F)
{
    return std::fabs(actual - expected) <= tolerance;
}

void test_doc_no_load()
{
    Builder builder{};
    header(builder, FLAG_POWER, 8U);
    const std::array<std::int32_t, 8> power{4, 8, 8, 4, 8, 8, 4, 11};
    for (const std::int32_t value : power)
    {
        channel(builder, 0U, FLAG_POWER, 0, 0, value);
    }
    builder.finish();
    assert(builder.length == 45U);
    assert(builder.data[44] == 0xE2U); // 文档里的空载帧

    PowerMeterFrameParser parser;
    parser.push(builder.data.data(), builder.length);
    Frame frame{};
    assert(parser.pop(frame));
    assert(frame.flags == FLAG_POWER && frame.count == 8U);
    assert(frame.channels[0].valid && frame.channels[7].valid);
    assert(near(frame.channels[0].power_w, 0.004F));
    assert(near(frame.channels[1].power_w, 0.008F));
    assert(near(frame.channels[7].power_w, 0.011F));
    assert(!frame.channels[0].has_voltage && !frame.channels[0].has_current);
    assert(parser.statistics().accepted_frames == 1U && parser.statistics().rejected_crc == 0U);
    assert(!parser.pop(frame));
}

void test_doc_loaded()
{
    Builder builder{};
    header(builder, FLAG_POWER, 8U);
    channel(builder, 0U, FLAG_POWER, 0, 0, 92350);
    channel(builder, 0U, FLAG_POWER, 0, 0, 45100);
    channel(builder, 0U, FLAG_POWER, 0, 0, 12008);
    channel(builder, 0U, FLAG_POWER, 0, 0, 0);
    channel(builder, 0U, FLAG_POWER, 0, 0, 92350);
    channel(builder, 0U, FLAG_POWER, 0, 0, 45100);
    channel(builder, 0U, FLAG_POWER, 0, 0, 0);
    channel(builder, 1U, FLAG_POWER, 0, 0, 0x7FFFFFFF); // M8 读取失败
    builder.finish();
    assert(builder.length == 45U);
    assert(builder.data[44] == 0x96U); // 文档里的带载帧

    PowerMeterFrameParser parser;
    parser.push(builder.data.data(), builder.length);
    Frame frame{};
    assert(parser.pop(frame));
    assert(near(frame.channels[0].power_w, 92.35F));
    assert(near(frame.channels[2].power_w, 12.008F));
    assert(frame.channels[6].valid && near(frame.channels[6].power_w, 0.0F));
    assert(!frame.channels[7].valid && near(frame.channels[7].power_w, 0.0F)); // 哨兵值不使用
}

void test_capture_frame()
{
    // 2026-11-28 实抓：flags 0x04、count 4、M3 = 1221 mW
    const std::array<std::uint8_t, 25> frame_bytes{0xAAU, 0x55U, 0x04U, 0x04U, 0x00U, 0x04U, 0x00U, 0x00U, 0x00U,
                                                   0x00U, 0x08U, 0x00U, 0x00U, 0x00U, 0x00U, 0xC5U, 0x04U, 0x00U,
                                                   0x00U, 0x00U, 0x08U, 0x00U, 0x00U, 0x00U, 0xD4U};
    PowerMeterFrameParser parser;
    parser.push(frame_bytes.data(), frame_bytes.size());
    Frame frame{};
    assert(parser.pop(frame));
    assert(frame.flags == FLAG_POWER && frame.count == 4U);
    assert(frame.channels[0].valid && near(frame.channels[0].power_w, 0.004F));
    assert(frame.channels[2].valid && near(frame.channels[2].power_w, 1.221F));
    assert(frame.channels[3].valid && near(frame.channels[3].power_w, 0.008F));
}

void test_voltage_current_power()
{
    Builder builder{};
    header(builder, FLAG_VOLTAGE | FLAG_CURRENT | FLAG_POWER, 4U);
    channel(builder, 0U, FLAG_VOLTAGE | FLAG_CURRENT | FLAG_POWER, 24000, 1500000, 36000);
    for (int index = 1; index < 4; ++index)
    {
        channel(builder, 0U, FLAG_VOLTAGE | FLAG_CURRENT | FLAG_POWER, 0, 0, 0);
    }
    builder.finish();
    assert(builder.length == 4U + 4U * 13U + 1U); // 57

    PowerMeterFrameParser parser;
    parser.push(builder.data.data(), builder.length);
    Frame frame{};
    assert(parser.pop(frame));
    assert(frame.flags == (FLAG_VOLTAGE | FLAG_CURRENT | FLAG_POWER));
    assert(frame.count == 4U);
    assert(frame.channels[0].has_voltage && frame.channels[0].has_current && frame.channels[0].has_power);
    assert(near(frame.channels[0].voltage_v, 24.0F));
    assert(near(frame.channels[0].current_a, 1.5F));
    assert(near(frame.channels[0].power_w, 36.0F));
}

void test_partial_and_resync()
{
    Builder builder{};
    header(builder, FLAG_POWER, 4U);
    for (int index = 0; index < 4; ++index)
    {
        channel(builder, 0U, FLAG_POWER, 0, 0, 1234);
    }
    builder.finish();

    PowerMeterFrameParser parser;
    parser.push(builder.data.data(), 10U);
    Frame frame{};
    assert(!parser.pop(frame));
    parser.push(builder.data.data() + 10U, builder.length - 10U);
    assert(parser.pop(frame));
    assert(near(frame.channels[0].power_w, 1.234F));

    // 噪声 3 字节 + 一帧：丢掉噪声后还能对上
    PowerMeterFrameParser noisy;
    const std::array<std::uint8_t, 3> noise{0x00U, 0xAAU, 0x00U};
    noisy.push(noise.data(), noise.size());
    noisy.push(builder.data.data(), builder.length);
    assert(noisy.pop(frame));
    assert(noisy.statistics().discarded_bytes == 3U);
}

void test_crc_error_and_recovery()
{
    Builder builder{};
    header(builder, FLAG_POWER, 4U);
    for (int index = 0; index < 4; ++index)
    {
        channel(builder, 0U, FLAG_POWER, 0, 0, 500);
    }
    builder.finish();

    std::array<std::uint8_t, 256> corrupt = builder.data;
    corrupt[6] ^= 0x01U; // 改一个数据字节，CRC 不符

    PowerMeterFrameParser parser;
    parser.push(corrupt.data(), builder.length);
    Frame frame{};
    assert(!parser.pop(frame));
    assert(parser.statistics().rejected_crc == 1U);

    parser.push(builder.data.data(), builder.length);
    assert(parser.pop(frame));
    assert(near(frame.channels[0].power_w, 0.5F));
}

void test_multiple_frames()
{
    Builder builder{};
    header(builder, FLAG_POWER, 4U);
    for (int index = 0; index < 4; ++index)
    {
        channel(builder, 0U, FLAG_POWER, 0, 0, 100);
    }
    builder.finish();
    const std::size_t frame_length = builder.length;
    // 在同一个缓冲里拼两帧
    for (std::size_t index = 0U; index < frame_length; ++index)
    {
        builder.data[frame_length + index] = builder.data[index];
    }
    PowerMeterFrameParser parser;
    parser.push(builder.data.data(), frame_length * 2U);
    Frame frame{};
    assert(parser.pop(frame));
    assert(parser.pop(frame));
    assert(!parser.pop(frame));
    assert(parser.statistics().accepted_frames == 2U);
}

void test_bad_length()
{
    const std::array<std::uint8_t, 8> no_fields{0xAAU, 0x55U, 0x00U, 0x04U, 0U, 0U, 0U, 0U};
    PowerMeterFrameParser parser;
    parser.push(no_fields.data(), no_fields.size());
    Frame frame{};
    assert(!parser.pop(frame));
    assert(parser.statistics().rejected_length >= 1U);

    const std::array<std::uint8_t, 8> reserved{0xAAU, 0x55U, 0x08U, 0x04U, 0U, 0U, 0U, 0U};
    PowerMeterFrameParser reserved_parser;
    reserved_parser.push(reserved.data(), reserved.size());
    assert(!reserved_parser.pop(frame));
    assert(reserved_parser.statistics().rejected_length >= 1U);

    const std::array<std::uint8_t, 8> zero_count{0xAAU, 0x55U, 0x04U, 0x00U, 0U, 0U, 0U, 0U};
    PowerMeterFrameParser zero_parser;
    zero_parser.push(zero_count.data(), zero_count.size());
    assert(!zero_parser.pop(frame));
    assert(zero_parser.statistics().rejected_length >= 1U);
}

} // namespace

int main()
{
    test_doc_no_load();
    test_doc_loaded();
    test_capture_frame();
    test_voltage_current_power();
    test_partial_and_resync();
    test_crc_error_and_recovery();
    test_multiple_frames();
    test_bad_length();
    return 0;
}

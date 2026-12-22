// protocol::SbusParser：帧边界只靠线路空闲认。覆盖帧尾取值、没空闲过不认帧、任意分段、从帧中间开始收、
// 坏帧尾与缺字节之后等下一次空闲、载荷里的 0x0F 不当帧头，以及实测数据的回放。
#include "driver/protocol/sbus/sbus.hpp"
#include "support/sbus_capture.hpp"

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <vector>

namespace
{

using protocol::SbusParser;
using Bytes = std::vector<std::uint8_t>;
using Channels = std::array<std::uint16_t, SbusParser::CHANNEL_COUNT>;

Bytes frame_bytes(const Channels &channels, std::uint8_t end_byte)
{
    Bytes bytes(SbusParser::FRAME_SIZE, 0U);
    bytes[0] = SbusParser::START_BYTE;
    for (std::size_t bit = 0U; bit < channels.size() * 11U; ++bit)
    {
        if ((channels[bit / 11U] >> (bit % 11U) & 1U) != 0U)
        {
            bytes[1U + bit / 8U] = static_cast<std::uint8_t>(bytes[1U + bit / 8U] | (1U << (bit % 8U)));
        }
    }
    bytes[24] = end_byte;
    return bytes;
}

Channels filled(std::uint16_t value)
{
    Channels channels{};
    channels.fill(value);
    return channels;
}

std::size_t feed(SbusParser &parser, const Bytes &bytes, SbusParser::Frame &frame)
{
    return parser.input(bytes.data(), bytes.size(), frame);
}

void test_end_bytes()
{
    for (unsigned value = 0U; value <= 0xFFU; ++value)
    {
        SbusParser parser;
        SbusParser::Frame frame{};
        parser.mark_gap();
        const bool supported = value <= 0x0FU || value == 0x14U || value == 0x24U || value == 0x34U;
        assert(feed(parser, frame_bytes(filled(1000U), static_cast<std::uint8_t>(value)), frame) ==
               (supported ? 1U : 0U));
        assert(!supported || frame.channels == filled(1000U));
    }
}

void test_needs_gap()
{
    SbusParser parser;
    SbusParser::Frame frame{};
    const Bytes bytes = frame_bytes(filled(992U), 0x00U);
    assert(feed(parser, bytes, frame) == 0U);
    assert(parser.get_statistics().discarded_byte_count == bytes.size());
    parser.mark_gap();
    assert(feed(parser, bytes, frame) == 1U);
    parser.reset();
    assert(feed(parser, bytes, frame) == 0U);
}

// 空闲一次之后，连着来的帧（中间可有填充的 0）逐字节、整块都能接上
void test_back_to_back()
{
    Bytes stream;
    for (std::uint8_t end_byte = 1U; end_byte <= 15U; ++end_byte)
    {
        const Bytes bytes = frame_bytes(filled(static_cast<std::uint16_t>(300U + end_byte)), end_byte);
        stream.insert(stream.end(), bytes.begin(), bytes.end());
        stream.insert(stream.end(), end_byte == 1U ? 3U : 0U, std::uint8_t{0U});
    }
    SbusParser whole;
    SbusParser::Frame frame{};
    whole.mark_gap();
    assert(feed(whole, stream, frame) == 15U && frame.channels == filled(315U));

    SbusParser bytewise;
    bytewise.mark_gap();
    std::uint16_t expected = 301U;
    for (const std::uint8_t byte : stream)
    {
        if (bytewise.input(&byte, 1U, frame) == 1U)
        {
            assert(frame.channels == filled(expected));
            ++expected;
        }
    }
    assert(expected == 316U);
    assert(bytewise.get_statistics().rejected_frame_count == 0U);
}

// 坏帧尾、缺字节、多出来的字节：丢到下一次空闲为止，之后立刻恢复
void test_recovers_at_gap()
{
    const Bytes good = frame_bytes(filled(992U), 0x00U);
    SbusParser parser;
    SbusParser::Frame frame{};
    parser.mark_gap();
    assert(feed(parser, frame_bytes(filled(992U), 0x81U), frame) == 0U);
    assert(parser.get_statistics().rejected_frame_count == 1U);
    assert(feed(parser, good, frame) == 0U); // 还没空闲
    parser.mark_gap();
    assert(feed(parser, good, frame) == 1U);

    Bytes missing = good;
    missing.erase(missing.begin() + 7);
    parser.mark_gap();
    assert(feed(parser, missing, frame) == 0U);
    parser.mark_gap();
    assert(parser.get_statistics().rejected_frame_count == 2U);
    assert(feed(parser, good, frame) == 1U);

    const Bytes noise{0x55U};
    assert(feed(parser, noise, frame) == 0U);
    assert(feed(parser, good, frame) == 0U);
    parser.mark_gap();
    assert(feed(parser, good, frame) == 1U && frame.channels == filled(992U));
}

// 实测数据：从第一轮（15 帧）的任何一个字节开始收，之后每帧都收到，内容与按行直接解码的相同
void test_capture()
{
    const std::vector<support::SbusBurst> bursts = support::load_sbus_capture(SBUS_CAPTURE_PATH);
    assert(bursts.size() == 557U);
    for (std::size_t first = 0U; first < 15U; ++first)
    {
        for (std::size_t skipped = 0U; skipped < bursts[first].size(); ++skipped)
        {
            SbusParser parser;
            parser.mark_gap(); // 上电后先有一轮没读到字节
            for (std::size_t index = first; index < bursts.size(); ++index)
            {
                const std::size_t offset = index == first ? skipped : 0U;
                SbusParser::Frame frame{};
                const std::size_t count =
                    parser.input(bursts[index].data() + offset, bursts[index].size() - offset, frame);
                parser.mark_gap();
                if (offset != 0U)
                {
                    assert(count == 0U); // 半帧
                    continue;
                }
                std::array<std::uint8_t, SbusParser::FRAME_SIZE> raw{};
                for (std::size_t byte = 0U; byte < raw.size(); ++byte)
                {
                    raw[byte] = bursts[index][byte];
                }
                SbusParser::Frame expected{};
                assert(SbusParser::decode_frame(raw, expected));
                assert(count == 1U && frame.channels == expected.channels);
                assert(frame.channels[0] == 320U && frame.channels[2] == 992U && !frame.failsafe);
            }
        }
    }
}

} // namespace

int main()
{
    test_end_bytes();
    test_needs_gap();
    test_back_to_back();
    test_recovers_at_gap();
    test_capture();
    std::puts("sbus: 全部通过");
    return 0;
}

// driver_protocol_board_link 的帧层：用独立生成的标准帧逐字节核对，逐条核对拒收原因；
// 组帧与生成器一致、半帧、粘包、假帧头、按 1 字节喂、噪声重同步、长度越界、缓冲溢出、重置。
#include "driver/protocol/board_link/board_link_frame.hpp"
#include "unit/board_link/golden.hpp"

#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace
{

using protocol::BoardLinkFrameParser;
using protocol::encode_board_link_frame;

std::uint16_t sequence_of(const std::vector<std::uint8_t> &bytes)
{
    return static_cast<std::uint16_t>(bytes[5] | (static_cast<std::uint16_t>(bytes[6]) << 8U));
}

void assert_frame_matches(const golden::Table &table, const char *name, const std::uint8_t *bytes, std::size_t length)
{
    const golden::Vector &vector = golden::get(table, name);
    if (length != vector.bytes.size())
    {
        std::fprintf(stderr, "%s：组帧长度 %zu，期望 %zu\n", name, length, vector.bytes.size());
        assert(false);
    }
    if (std::memcmp(bytes, vector.bytes.data(), length) != 0)
    {
        std::fprintf(stderr, "%s：组帧与标准帧不一致\n", name);
        assert(false);
    }
}

// 帧层只核对自己这几条向量：消息向量是 CRC 正确的整帧，由 messages_test 按名字取用
const char *const FRAME_VECTORS[] = {
    "frame_empty",
    "frame_max",
    "frame_fake_magic",
    "frame_too_long",
    "frame_bad_crc",
    "frame_bad_payload",
};

void every_vector_is_classified(const golden::Table &table)
{
    for (const char *name : FRAME_VECTORS)
    {
        const golden::Vector &vector = golden::get(table, name);
        BoardLinkFrameParser parser;
        parser.push(vector.bytes.data(), vector.bytes.size());
        BoardLinkFrameParser::Frame frame{};
        std::size_t accepted = 0U;
        while (parser.pop(frame))
        {
            ++accepted;
        }

        if (vector.expect == "ok")
        {
            if (accepted != 1U)
            {
                std::fprintf(stderr, "%s：期望 1 帧，实际 %zu\n", name, accepted);
                assert(false);
            }
            assert(parser.statistics().accepted_frames == 1U);
            assert(frame.version == vector.bytes[2]);
            assert(frame.type == vector.bytes[3]);
            assert(static_cast<std::size_t>(frame.length) == vector.bytes[4]);
            assert(frame.sequence == sequence_of(vector.bytes));
            assert(std::memcmp(frame.payload.data(), vector.bytes.data() + 7U, frame.length) == 0);
        }
        else
        {
            if (accepted != 0U)
            {
                std::fprintf(stderr, "%s：期望被拒，实际取到 %zu 帧\n", name, accepted);
                assert(false);
            }
            assert(parser.statistics().accepted_frames == 0U);
            if (vector.expect == "crc")
            {
                assert(parser.statistics().rejected_crc == 1U);
            }
            else if (vector.expect == "length")
            {
                assert(parser.statistics().rejected_length == 1U);
            }
            else
            {
                std::fprintf(stderr, "%s：未知的期望 %s\n", name, vector.expect.c_str());
                assert(false);
            }
        }
    }
}

void encodes_like_the_generator(const golden::Table &table)
{
    std::array<std::uint8_t, BoardLinkFrameParser::MAX_FRAME_SIZE> frame{};

    // 空载荷：长度 0
    std::size_t length = encode_board_link_frame(1U, 1U, 0U, nullptr, 0U, frame.data(), frame.size());
    assert_frame_matches(table, "frame_empty", frame.data(), length);

    // 最长载荷：48 字节 0x00…0x2F
    std::array<std::uint8_t, BoardLinkFrameParser::MAX_PAYLOAD_SIZE> max_payload{};
    for (std::size_t index = 0U; index < max_payload.size(); ++index)
    {
        max_payload[index] = static_cast<std::uint8_t>(index);
    }
    length =
        encode_board_link_frame(1U, 2U, 0x1234U, max_payload.data(), max_payload.size(), frame.data(), frame.size());
    assert_frame_matches(table, "frame_max", frame.data(), length);

    // 载荷里有帧头：组帧照样只是把字节拷进去
    const std::array<std::uint8_t, 7> fake_magic{0x5AU, 0xA5U, 0x01U, 0x01U, 0x30U, 0x00U, 0x00U};
    length = encode_board_link_frame(1U, 1U, 7U, fake_magic.data(), fake_magic.size(), frame.data(), frame.size());
    assert_frame_matches(table, "frame_fake_magic", frame.data(), length);
}

void feeds_one_byte_at_a_time(const golden::Table &table)
{
    const std::vector<std::uint8_t> &bytes = golden::get(table, "frame_max").bytes;
    BoardLinkFrameParser parser;
    BoardLinkFrameParser::Frame frame{};
    std::size_t accepted = 0U;
    for (const std::uint8_t byte : bytes)
    {
        assert(parser.push(&byte, 1U) == 1U);
        while (parser.pop(frame))
        {
            ++accepted;
        }
    }
    assert(accepted == 1U && frame.sequence == 0x1234U && frame.length == 48U);
    assert(parser.statistics().accepted_frames == 1U && parser.statistics().discarded_bytes == 0U);
}

void handles_sticky_frames(const golden::Table &table)
{
    std::vector<std::uint8_t> stream;
    for (const char *name : {"frame_empty", "frame_max", "frame_fake_magic"})
    {
        const std::vector<std::uint8_t> &bytes = golden::get(table, name).bytes;
        stream.insert(stream.end(), bytes.begin(), bytes.end());
    }

    BoardLinkFrameParser parser;
    BoardLinkFrameParser::Frame frame{};
    parser.push(stream.data(), stream.size());
    std::size_t accepted = 0U;
    while (parser.pop(frame))
    {
        ++accepted;
    }
    assert(accepted == 3U);
    assert(frame.sequence == 7U && frame.length == 7U);
}

void handles_half_frames(const golden::Table &table)
{
    const std::vector<std::uint8_t> &bytes = golden::get(table, "frame_max").bytes;
    BoardLinkFrameParser parser;
    BoardLinkFrameParser::Frame frame{};
    assert(parser.push(bytes.data(), 20U) == 20U);
    assert(!parser.pop(frame));
    assert(parser.push(bytes.data() + 20U, bytes.size() - 20U) == bytes.size() - 20U);
    assert(parser.pop(frame));
    assert(frame.sequence == 0x1234U && frame.length == 48U);
    assert(!parser.pop(frame));
}

void waits_for_the_second_magic_byte(const golden::Table &table)
{
    // 只收到帧头的第一个字节：不能当成噪声丢掉，要等下一块
    const std::vector<std::uint8_t> &bytes = golden::get(table, "frame_empty").bytes;
    BoardLinkFrameParser parser;
    BoardLinkFrameParser::Frame frame{};
    assert(parser.push(bytes.data(), 1U) == 1U);
    assert(!parser.pop(frame));
    assert(parser.statistics().discarded_bytes == 0U);
    assert(parser.push(bytes.data() + 1U, bytes.size() - 1U) == bytes.size() - 1U);
    assert(parser.pop(frame) && frame.length == 0U);
}

void skips_garbage_and_recovers(const golden::Table &table)
{
    const std::vector<std::uint8_t> &bad = golden::get(table, "frame_bad_crc").bytes;
    const std::vector<std::uint8_t> &good = golden::get(table, "frame_max").bytes;
    const std::array<std::uint8_t, 3> garbage{0x00U, 0x11U, 0x22U};
    std::vector<std::uint8_t> stream{garbage.begin(), garbage.end()};
    stream.insert(stream.end(), bad.begin(), bad.end());
    stream.insert(stream.end(), good.begin(), good.end());

    BoardLinkFrameParser parser;
    BoardLinkFrameParser::Frame frame{};
    parser.push(stream.data(), stream.size());
    std::size_t accepted = 0U;
    while (parser.pop(frame))
    {
        ++accepted;
    }
    assert(accepted == 1U && frame.sequence == 0x1234U);
    assert(parser.statistics().rejected_crc == 1U);
    // CRC 错只丢 1 字节：坏帧的每个字节都逐个丢掉
    assert(parser.statistics().discarded_bytes == garbage.size() + bad.size());
}

void keeps_the_real_frame_after_a_false_header(const golden::Table &table)
{
    const std::vector<std::uint8_t> &good = golden::get(table, "frame_fake_magic").bytes;
    const std::array<std::uint8_t, 3> partial_header{0x5AU, 0xA5U, 0x01U};
    std::vector<std::uint8_t> stream{partial_header.begin(), partial_header.end()};
    stream.insert(stream.end(), good.begin(), good.end());

    BoardLinkFrameParser parser;
    BoardLinkFrameParser::Frame frame{};
    parser.push(stream.data(), stream.size());
    std::size_t accepted = 0U;
    while (parser.pop(frame))
    {
        ++accepted;
    }
    assert(accepted == 1U && frame.sequence == 7U && frame.length == 7U);
    assert(frame.payload[0] == 0x5AU && frame.payload[1] == 0xA5U);
}

void rejects_an_oversized_length_and_keeps_going(const golden::Table &table)
{
    const std::vector<std::uint8_t> &bad = golden::get(table, "frame_too_long").bytes;
    const std::vector<std::uint8_t> &good = golden::get(table, "frame_empty").bytes;
    std::vector<std::uint8_t> stream = bad;
    stream.insert(stream.end(), good.begin(), good.end());

    BoardLinkFrameParser parser;
    parser.push(stream.data(), stream.size());
    BoardLinkFrameParser::Frame frame{};
    std::size_t accepted = 0U;
    while (parser.pop(frame))
    {
        ++accepted;
    }
    assert(accepted == 1U && frame.length == 0U);
    assert(parser.statistics().rejected_length == 1U);
    assert(parser.statistics().rejected_crc == 0U);
}

void overflow_is_counted_and_safe(const golden::Table &table)
{
    const std::vector<std::uint8_t> &good = golden::get(table, "frame_max").bytes;
    constexpr std::size_t GARBAGE_SIZE{300U};
    std::array<std::uint8_t, GARBAGE_SIZE> garbage{};
    garbage.fill(0x11U); // 没有 0x5A，不会被当成帧头

    BoardLinkFrameParser parser;
    assert(parser.push(garbage.data(), garbage.size()) == garbage.size());
    assert(parser.statistics().overflow_bytes == GARBAGE_SIZE - 2U * BoardLinkFrameParser::MAX_FRAME_SIZE);
    BoardLinkFrameParser::Frame frame{};
    assert(!parser.pop(frame));
    assert(parser.push(good.data(), good.size()) == good.size());
    assert(parser.pop(frame) && frame.sequence == 0x1234U);
}

void encode_rejects_bad_arguments()
{
    std::array<std::uint8_t, BoardLinkFrameParser::MAX_FRAME_SIZE> frame{};
    std::array<std::uint8_t, BoardLinkFrameParser::MAX_PAYLOAD_SIZE + 1U> oversize{};
    oversize.fill(0x00U);

    // 长度超过上限
    assert(encode_board_link_frame(1U, 1U, 0U, oversize.data(), oversize.size(), frame.data(), frame.size()) == 0U);
    // 容量不够（9 + 1 = 10 字节）
    assert(encode_board_link_frame(1U, 1U, 0U, oversize.data(), 1U, frame.data(), 9U) == 0U);
    // 载荷为空而长度非零
    assert(encode_board_link_frame(1U, 1U, 0U, nullptr, 1U, frame.data(), frame.size()) == 0U);
    // 输出为空
    assert(encode_board_link_frame(1U, 1U, 0U, nullptr, 0U, nullptr, 0U) == 0U);
    // 正好放下：9 + 1 字节
    assert(encode_board_link_frame(1U, 1U, 0U, oversize.data(), 1U, frame.data(), 10U) == 10U);
}

void reset_starts_over(const golden::Table &table)
{
    const std::vector<std::uint8_t> &bytes = golden::get(table, "frame_max").bytes;
    BoardLinkFrameParser parser;
    BoardLinkFrameParser::Frame frame{};
    parser.push(bytes.data(), 20U);
    assert(!parser.pop(frame));
    parser.reset();
    assert(parser.statistics().received_bytes == 0U && parser.statistics().discarded_bytes == 0U);
    assert(parser.push(bytes.data(), bytes.size()) == bytes.size());
    assert(parser.pop(frame) && frame.sequence == 0x1234U);
    assert(parser.statistics().accepted_frames == 1U);
}

void rejects_null_input()
{
    BoardLinkFrameParser parser;
    assert(parser.push(nullptr, 10U) == 0U);
    assert(parser.push(nullptr, 0U) == 0U);
    BoardLinkFrameParser::Frame frame{};
    assert(!parser.pop(frame));
}

void limits_are_documented()
{
    static_assert(BoardLinkFrameParser::HEADER_SIZE == 7U);
    static_assert(BoardLinkFrameParser::MAX_PAYLOAD_SIZE == 48U);
    static_assert(BoardLinkFrameParser::MAX_FRAME_SIZE == 57U);
    static_assert(BoardLinkFrameParser::MAGIC_0 == 0x5AU && BoardLinkFrameParser::MAGIC_1 == 0xA5U);
}

} // namespace

int main()
{
    const golden::Table table = golden::load();
    every_vector_is_classified(table);
    encodes_like_the_generator(table);
    feeds_one_byte_at_a_time(table);
    handles_sticky_frames(table);
    handles_half_frames(table);
    waits_for_the_second_magic_byte(table);
    skips_garbage_and_recovers(table);
    keeps_the_real_frame_after_a_false_header(table);
    rejects_an_oversized_length_and_keeps_going(table);
    overflow_is_counted_and_safe(table);
    encode_rejects_bad_arguments();
    reset_starts_over(table);
    rejects_null_input();
    limits_are_documented();
    std::puts("board_link_frame: 全部通过");
    return 0;
}

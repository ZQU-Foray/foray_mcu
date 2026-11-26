// driver_protocol_referee 的帧层：用独立生成的标准帧逐字节核对，逐条核对拒收原因；
// 半帧、粘包、假同步、按 1 字节喂、缓冲溢出、重置。
#include "driver/protocol/referee/referee_frame.hpp"
#include "unit/referee/golden.hpp"
#include "utils/crc/crc8.hpp"

#include <array>
#include <cassert>
#include <cstdio>
#include <string>
#include <vector>

namespace
{

using protocol::RefereeCommand;
using protocol::RefereeFrameParser;

void crc8_anchors()
{
    // 协议附录一的表与标准校验值；原来的 poly 0x07 实现不受影响
    const std::uint8_t text[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    assert(crc::crc8_maxim_calc(text, sizeof(text), 0x00U) == 0xA1U);
    assert(crc::crc8_maxim_calc(text, sizeof(text), 0xFFU) == 0x0BU);
    assert(crc::crc8_calc(text, sizeof(text)) == 0xF4U);
}

std::uint32_t rejected_count(const RefereeFrameParser::Statistics &statistics, const std::string &expect)
{
    if (expect == "crc8")
    {
        return statistics.rejected_crc8;
    }
    if (expect == "crc16")
    {
        return statistics.rejected_crc16;
    }
    if (expect == "length")
    {
        return statistics.rejected_length;
    }
    if (expect == "unknown")
    {
        return statistics.unknown_commands;
    }
    std::fprintf(stderr, "未知的期望 %s\n", expect.c_str());
    assert(false);
    return 0U;
}

void every_vector_is_classified(const golden::Table &table)
{
    for (const auto &[name, vector] : table)
    {
        RefereeFrameParser parser;
        parser.push(vector.bytes.data(), vector.bytes.size());
        RefereeFrameParser::Frame frame{};
        RefereeFrameParser::Frame last{};
        std::size_t accepted = 0U;
        while (parser.pop(frame))
        {
            last = frame;
            ++accepted;
        }

        if (vector.expect == "ok")
        {
            if (accepted != 1U)
            {
                std::fprintf(stderr, "%s：期望 1 帧，实际 %zu\n", name.c_str(), accepted);
                assert(false);
            }
            std::size_t start = 0U;
            while (start < vector.bytes.size() && vector.bytes[start] != RefereeFrameParser::START_BYTE)
            {
                ++start;
            }
            assert(start + 7U <= vector.bytes.size());
            const auto command = static_cast<std::uint16_t>(
                vector.bytes[start + 5U] | (static_cast<std::uint16_t>(vector.bytes[start + 6U]) << 8U));
            const auto data_length =
                static_cast<std::uint16_t>(vector.bytes[start + 1U] | (vector.bytes[start + 2U] << 8U));
            assert(static_cast<std::uint16_t>(last.command) == command);
            assert(last.data_length == data_length);
            assert(parser.statistics().accepted_frames == 1U);
        }
        else
        {
            if (accepted != 0U)
            {
                std::fprintf(stderr, "%s：期望被拒，实际取到 %zu 帧\n", name.c_str(), accepted);
                assert(false);
            }
            if (vector.expect == "discarded")
            {
                // 没有 SOF 的帧要逐字节丢掉，不能被当成一帧（最后不足 5 字节的尾巴留在缓冲里）
                if (parser.statistics().discarded_bytes + 4U < vector.bytes.size())
                {
                    std::fprintf(stderr, "%s：期望几乎全部丢弃\n", name.c_str());
                    assert(false);
                }
                continue;
            }
            if (rejected_count(parser.statistics(), vector.expect) == 0U)
            {
                std::fprintf(stderr, "%s：期望 %s 计数增加\n", name.c_str(), vector.expect.c_str());
                assert(false);
            }
        }
    }
}

void feeds_one_byte_at_a_time(const golden::Table &table)
{
    RefereeFrameParser parser;
    RefereeFrameParser::Frame frame{};
    std::size_t accepted = 0U;
    for (const std::uint8_t byte : golden::get(table, "game_status").bytes)
    {
        assert(parser.push(&byte, 1U) == 1U);
        while (parser.pop(frame))
        {
            ++accepted;
        }
    }
    assert(accepted == 1U && frame.command == RefereeCommand::GAME_STATUS && frame.data_length == 11U);
}

void handles_sticky_frames(const golden::Table &table)
{
    const auto &first = golden::get(table, "game_status").bytes;
    const auto &second = golden::get(table, "team_health").bytes;
    std::vector<std::uint8_t> stream = first;
    stream.insert(stream.end(), second.begin(), second.end());

    RefereeFrameParser parser;
    RefereeFrameParser::Frame frame{};
    parser.push(stream.data(), stream.size());
    std::size_t accepted = 0U;
    while (parser.pop(frame))
    {
        ++accepted;
    }
    assert(accepted == 2U);
    assert(frame.command == RefereeCommand::TEAM_HEALTH);
}

void handles_half_frame(const golden::Table &table)
{
    const auto &bytes = golden::get(table, "game_status").bytes;
    RefereeFrameParser parser;
    RefereeFrameParser::Frame frame{};
    assert(parser.push(bytes.data(), 10U) == 10U);
    assert(!parser.pop(frame));
    assert(parser.push(bytes.data() + 10U, bytes.size() - 10U) == bytes.size() - 10U);
    assert(parser.pop(frame));
    assert(frame.command == RefereeCommand::GAME_STATUS);
    assert(!parser.pop(frame));
}

void skips_garbage_and_recovers(const golden::Table &table)
{
    const auto &bytes = golden::get(table, "game_status").bytes;
    const std::array<std::uint8_t, 3> garbage{0x00U, 0x11U, 0x22U};
    RefereeFrameParser parser;
    RefereeFrameParser::Frame frame{};
    parser.push(garbage.data(), garbage.size());
    assert(!parser.pop(frame));
    parser.push(bytes.data(), bytes.size());
    assert(parser.pop(frame));
    assert(frame.command == RefereeCommand::GAME_STATUS);
    assert(parser.statistics().discarded_bytes == garbage.size());
}

void drops_an_unknown_frame_and_keeps_the_next(const golden::Table &table)
{
    const auto &unknown = golden::get(table, "unknown_command").bytes;
    const auto &valid = golden::get(table, "game_result").bytes;
    std::vector<std::uint8_t> stream = unknown;
    stream.insert(stream.end(), valid.begin(), valid.end());

    RefereeFrameParser parser;
    parser.push(stream.data(), stream.size());
    RefereeFrameParser::Frame frame{};
    std::size_t accepted = 0U;
    while (parser.pop(frame))
    {
        ++accepted;
    }
    assert(accepted == 1U && frame.command == RefereeCommand::GAME_RESULT);
    assert(parser.statistics().unknown_commands == 1U);
}

void reset_starts_over(const golden::Table &table)
{
    const auto &bytes = golden::get(table, "game_status").bytes;
    RefereeFrameParser parser;
    RefereeFrameParser::Frame frame{};
    parser.push(bytes.data(), 8U);
    assert(!parser.pop(frame));
    parser.reset();
    assert(parser.push(bytes.data(), bytes.size()) == bytes.size());
    assert(parser.pop(frame));
    assert(parser.statistics().accepted_frames == 1U);
}

void overflow_is_counted_and_safe(const golden::Table &table)
{
    const auto &bytes = golden::get(table, "game_status").bytes;
    RefereeFrameParser parser;
    for (int repeat = 0; repeat < 100; ++repeat)
    {
        parser.push(bytes.data(), bytes.size());
    }
    assert(parser.statistics().received_bytes == 100U * bytes.size());
    assert(parser.statistics().overflow_bytes > 0U);
    RefereeFrameParser::Frame frame{};
    while (parser.pop(frame))
    {
    }
    assert(parser.statistics().accepted_frames <= 100U);
}

void rejects_null_input()
{
    RefereeFrameParser parser;
    assert(parser.push(nullptr, 10U) == 0U);
    assert(parser.push(nullptr, 0U) == 0U);
    RefereeFrameParser::Frame frame{};
    assert(!parser.pop(frame));
}

void limits_are_documented()
{
    static_assert(RefereeFrameParser::HEADER_SIZE == 5U);
    static_assert(RefereeFrameParser::MAX_DATA_LENGTH == 300U);
    static_assert(RefereeFrameParser::MAX_FRAME_SIZE == 309U);
    static_assert(protocol::referee_command_exact_length(RefereeCommand::GAME_STATUS) == 11U);
    static_assert(protocol::referee_command_accepts_length(0x0301U, 6U));
    static_assert(protocol::referee_command_accepts_length(0x0301U, 118U));
    static_assert(!protocol::referee_command_accepts_length(0x0301U, 5U));
    static_assert(!protocol::referee_command_accepts_length(0x0301U, 119U));
    static_assert(!protocol::referee_command_is_known(0x7777U));
}

} // namespace

int main()
{
    const golden::Table table = golden::load();
    crc8_anchors();
    every_vector_is_classified(table);
    feeds_one_byte_at_a_time(table);
    handles_sticky_frames(table);
    handles_half_frame(table);
    skips_garbage_and_recovers(table);
    drops_an_unknown_frame_and_keeps_the_next(table);
    reset_starts_over(table);
    overflow_is_counted_and_safe(table);
    rejects_null_input();
    limits_are_documented();
    std::puts("referee_frame: 全部通过");
    return 0;
}

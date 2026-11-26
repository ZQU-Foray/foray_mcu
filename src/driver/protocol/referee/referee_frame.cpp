#include "driver/protocol/referee/referee_frame.hpp"

#include "utils/crc/crc16.hpp"
#include "utils/crc/crc8.hpp"

#include <cstring>

namespace protocol
{

namespace
{

constexpr std::uint8_t CRC8_INITIAL{0xFFU};

std::uint16_t read_u16(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint16_t>(data[0] | (static_cast<std::uint16_t>(data[1]) << 8U));
}

} // namespace

void RefereeFrameParser::reset() noexcept
{
    buffer_.fill(0U);
    head_ = 0U;
    tail_ = 0U;
    statistics_ = Statistics{};
}

void RefereeFrameParser::compact() noexcept
{
    if (head_ == 0U)
    {
        return;
    }
    const std::size_t remaining = tail_ - head_;
    if (remaining > 0U)
    {
        std::memmove(buffer_.data(), buffer_.data() + head_, remaining);
    }
    head_ = 0U;
    tail_ = remaining;
}

std::size_t RefereeFrameParser::push(const std::uint8_t *data, std::size_t length) noexcept
{
    if (data == nullptr || length == 0U)
    {
        return 0U;
    }

    compact();
    std::size_t accepted = 0U;
    while (accepted < length)
    {
        if (tail_ == buffer_.size())
        {
            // 缓冲满：丢最旧的 1 字节再写。调用方每轮都会 pop()，正常不会走到这里
            std::memmove(buffer_.data(), buffer_.data() + 1U, buffer_.size() - 1U);
            --tail_;
            ++statistics_.overflow_bytes;
            ++statistics_.discarded_bytes;
        }
        buffer_[tail_] = data[accepted];
        ++tail_;
        ++accepted;
    }
    statistics_.received_bytes += static_cast<std::uint32_t>(accepted);
    return accepted;
}

bool RefereeFrameParser::pop(Frame &frame) noexcept
{
    for (;;)
    {
        const std::size_t available = tail_ - head_;
        if (available < HEADER_SIZE)
        {
            return false;
        }

        const std::uint8_t *const start = buffer_.data() + head_;
        if (start[0] != START_BYTE)
        {
            ++head_;
            ++statistics_.discarded_bytes;
            continue;
        }

        const std::uint16_t data_length = read_u16(start + 1U);
        if (data_length > MAX_DATA_LENGTH)
        {
            ++head_;
            ++statistics_.rejected_length;
            ++statistics_.discarded_bytes;
            continue;
        }

        const std::size_t frame_size = HEADER_SIZE + COMMAND_SIZE + data_length + TAIL_SIZE;
        if (available < frame_size)
        {
            return false;
        }

        if (crc::crc8_maxim_calc(start, 4U, CRC8_INITIAL) != start[4])
        {
            ++head_;
            ++statistics_.rejected_crc8;
            ++statistics_.discarded_bytes;
            continue;
        }

        const std::uint16_t expected_crc16 = crc::crc16_calc(start, frame_size - TAIL_SIZE);
        if (expected_crc16 != read_u16(start + frame_size - TAIL_SIZE))
        {
            ++head_;
            ++statistics_.rejected_crc16;
            ++statistics_.discarded_bytes;
            continue;
        }

        const std::uint16_t command = read_u16(start + HEADER_SIZE);
        if (!referee_command_is_known(command))
        {
            head_ += frame_size;
            ++statistics_.unknown_commands;
            continue;
        }
        if (!referee_command_accepts_length(command, data_length))
        {
            head_ += frame_size;
            ++statistics_.rejected_length;
            continue;
        }

        frame.sequence = start[3];
        frame.command = static_cast<RefereeCommand>(command);
        frame.data_length = data_length;
        std::memcpy(frame.data.data(), start + HEADER_SIZE + COMMAND_SIZE, data_length);
        head_ += frame_size;
        ++statistics_.accepted_frames;
        return true;
    }
}

} // namespace protocol

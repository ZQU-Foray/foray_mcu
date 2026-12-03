#include "driver/protocol/board_link/board_link_frame.hpp"

#include "utils/crc/crc16.hpp"

#include <cstring>

namespace protocol
{

namespace
{

std::uint16_t read_u16(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint16_t>(data[0] | (static_cast<std::uint16_t>(data[1]) << 8U));
}

void write_u16(std::uint8_t *data, std::uint16_t value) noexcept
{
    data[0] = static_cast<std::uint8_t>(value & 0xFFU);
    data[1] = static_cast<std::uint8_t>(value >> 8U);
}

} // namespace

void BoardLinkFrameParser::reset() noexcept
{
    buffer_.fill(0U);
    head_ = 0U;
    tail_ = 0U;
    statistics_ = Statistics{};
}

void BoardLinkFrameParser::compact() noexcept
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

std::size_t BoardLinkFrameParser::push(const std::uint8_t *data, std::size_t length) noexcept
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

bool BoardLinkFrameParser::pop(Frame &frame) noexcept
{
    for (;;)
    {
        const std::size_t available = tail_ - head_;
        if (available == 0U)
        {
            return false;
        }

        const std::uint8_t *const start = buffer_.data() + head_;
        if (start[0] != MAGIC_0)
        {
            ++head_;
            ++statistics_.discarded_bytes;
            continue;
        }
        // 帧头的第二个字节还没到：等下一块，不能把它当噪声丢掉
        if (available < 2U)
        {
            return false;
        }
        if (start[1] != MAGIC_1)
        {
            ++head_;
            ++statistics_.discarded_bytes;
            continue;
        }
        if (available < HEADER_SIZE)
        {
            return false;
        }

        const std::size_t payload_length = start[4];
        if (payload_length > MAX_PAYLOAD_SIZE)
        {
            ++head_;
            ++statistics_.rejected_length;
            ++statistics_.discarded_bytes;
            continue;
        }

        const std::size_t frame_size = HEADER_SIZE + payload_length + CRC_SIZE;
        if (available < frame_size)
        {
            return false;
        }
        // 连同小端的帧尾一起算，CRC 正确时结果为 0
        if (crc::crc16_calc(start, frame_size) != 0U)
        {
            ++head_;
            ++statistics_.rejected_crc;
            ++statistics_.discarded_bytes;
            continue;
        }

        frame.version = start[2];
        frame.type = start[3];
        frame.length = static_cast<std::uint8_t>(payload_length);
        frame.sequence = read_u16(start + 5U);
        std::memcpy(frame.payload.data(), start + HEADER_SIZE, payload_length);
        head_ += frame_size;
        ++statistics_.accepted_frames;
        return true;
    }
}

std::size_t encode_board_link_frame(std::uint8_t version,
                                    std::uint8_t type,
                                    std::uint16_t sequence,
                                    const std::uint8_t *payload,
                                    std::size_t length,
                                    std::uint8_t *out,
                                    std::size_t capacity) noexcept
{
    if (out == nullptr || length > BoardLinkFrameParser::MAX_PAYLOAD_SIZE)
    {
        return 0U;
    }
    if (length > 0U && payload == nullptr)
    {
        return 0U;
    }
    const std::size_t frame_size = BoardLinkFrameParser::HEADER_SIZE + length + BoardLinkFrameParser::CRC_SIZE;
    if (capacity < frame_size)
    {
        return 0U;
    }

    out[0] = BoardLinkFrameParser::MAGIC_0;
    out[1] = BoardLinkFrameParser::MAGIC_1;
    out[2] = version;
    out[3] = type;
    out[4] = static_cast<std::uint8_t>(length);
    write_u16(out + 5U, sequence);
    if (length > 0U)
    {
        std::memcpy(out + BoardLinkFrameParser::HEADER_SIZE, payload, length);
    }
    const std::uint16_t crc = crc::crc16_calc(out, BoardLinkFrameParser::HEADER_SIZE + length);
    write_u16(out + BoardLinkFrameParser::HEADER_SIZE + length, crc);
    return frame_size;
}

} // namespace protocol

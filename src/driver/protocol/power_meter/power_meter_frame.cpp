#include "driver/protocol/power_meter/power_meter_frame.hpp"

#include "utils/crc/crc8.hpp"

#include <cstring>

namespace protocol
{

namespace
{

std::int32_t read_i32(const std::uint8_t *data) noexcept
{
    const std::uint32_t value = static_cast<std::uint32_t>(data[0]) | (static_cast<std::uint32_t>(data[1]) << 8U) |
                                (static_cast<std::uint32_t>(data[2]) << 16U) |
                                (static_cast<std::uint32_t>(data[3]) << 24U);
    return static_cast<std::int32_t>(value);
}

} // namespace

void PowerMeterFrameParser::reset() noexcept
{
    head_ = 0U;
    tail_ = 0U;
    statistics_ = Statistics{};
}

void PowerMeterFrameParser::compact() noexcept
{
    if (head_ == 0U)
    {
        return;
    }
    if (tail_ == head_)
    {
        head_ = 0U;
        tail_ = 0U;
        return;
    }
    const std::size_t length = tail_ - head_;
    std::memmove(buffer_.data(), buffer_.data() + head_, length);
    head_ = 0U;
    tail_ = length;
}

std::size_t PowerMeterFrameParser::push(const std::uint8_t *data, const std::size_t length) noexcept
{
    if (data == nullptr || length == 0U)
    {
        return 0U;
    }
    std::size_t accepted = 0U;
    for (std::size_t index = 0U; index < length; ++index)
    {
        if (tail_ >= buffer_.size())
        {
            // 缓冲满：丢最旧的 1 字节，保证新字节进得来
            if (head_ < tail_)
            {
                ++head_;
            }
            ++statistics_.overflow_bytes;
            compact();
        }
        buffer_[tail_] = data[index];
        ++tail_;
        ++accepted;
    }
    statistics_.received_bytes += static_cast<std::uint32_t>(accepted);
    return accepted;
}

bool PowerMeterFrameParser::pop(Frame &frame) noexcept
{
    for (;;)
    {
        compact();
        const std::size_t available = tail_ - head_;
        if (available < HEADER_SIZE)
        {
            return false;
        }
        if (buffer_[head_] != HEADER_0 || buffer_[head_ + 1U] != HEADER_1)
        {
            ++head_;
            ++statistics_.discarded_bytes;
            continue;
        }

        const std::uint8_t flags = buffer_[head_ + 2U];
        const std::uint8_t count = buffer_[head_ + 3U];
        const std::size_t fields = static_cast<std::size_t>((flags & FLAG_VOLTAGE) != 0U) +
                                   static_cast<std::size_t>((flags & FLAG_CURRENT) != 0U) +
                                   static_cast<std::size_t>((flags & FLAG_POWER) != 0U);
        if ((flags & static_cast<std::uint8_t>(~FLAG_KNOWN)) != 0U || count == 0U || count > MAX_CHANNELS ||
            fields == 0U)
        {
            ++head_;
            ++statistics_.rejected_length;
            continue;
        }

        const std::size_t channel_bytes = 1U + 4U * fields;
        const std::size_t total = HEADER_SIZE + channel_bytes * count + 1U;
        if (available < total)
        {
            return false;
        }
        if (crc::crc8_calc(buffer_.data() + head_, total - 1U) != buffer_[head_ + total - 1U])
        {
            ++head_;
            ++statistics_.rejected_crc;
            continue;
        }

        frame.flags = flags;
        frame.count = count;
        frame.channels = {};
        for (std::size_t channel_index = 0U; channel_index < count; ++channel_index)
        {
            const std::uint8_t *const fields_data =
                buffer_.data() + head_ + HEADER_SIZE + channel_index * channel_bytes;
            Channel &channel = frame.channels[channel_index];
            channel.has_voltage = (flags & FLAG_VOLTAGE) != 0U;
            channel.has_current = (flags & FLAG_CURRENT) != 0U;
            channel.has_power = (flags & FLAG_POWER) != 0U;
            if (fields_data[0] != 0U)
            {
                continue; // 状态非 0：这一路无效
            }
            channel.valid = true;
            std::size_t offset = 1U;
            if (channel.has_voltage)
            {
                channel.voltage_v = static_cast<float>(read_i32(fields_data + offset)) * 0.001F;
                offset += 4U;
            }
            if (channel.has_current)
            {
                channel.current_a = static_cast<float>(read_i32(fields_data + offset)) * 1.0e-6F;
                offset += 4U;
            }
            if (channel.has_power)
            {
                channel.power_w = static_cast<float>(read_i32(fields_data + offset)) * 0.001F;
            }
        }
        head_ += total;
        ++statistics_.accepted_frames;
        return true;
    }
}

} // namespace protocol

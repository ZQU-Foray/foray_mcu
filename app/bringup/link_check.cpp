#include "bringup/link_check.hpp"

#include "utils/crc/crc16.hpp"

#include <algorithm>
#include <cstring>

namespace bringup
{

namespace
{

using Frame = std::array<std::uint8_t, LinkCheck::FRAME_LENGTH>;

constexpr std::size_t KIND_OFFSET{2U};
constexpr std::size_t SEQUENCE_OFFSET{3U};
constexpr std::size_t COUNT_OFFSET{7U};
constexpr std::size_t CRC_OFFSET{30U};
static_assert(COUNT_OFFSET + 4U == LinkCheck::PAYLOAD_OFFSET, "应答计数之后是数据");
static_assert(LinkCheck::PAYLOAD_OFFSET + LinkCheck::PAYLOAD_LENGTH == CRC_OFFSET, "数据之后紧跟 CRC");
static_assert(CRC_OFFSET + 2U == LinkCheck::FRAME_LENGTH, "CRC 是最后两个字节");

constexpr std::size_t READ_CHUNK{64U};

void put_u32(std::uint8_t *data, std::uint32_t value) noexcept
{
    for (std::size_t index = 0U; index < 4U; ++index)
    {
        data[index] = static_cast<std::uint8_t>(value >> (8U * index));
    }
}

std::uint32_t get_u32(const std::uint8_t *data) noexcept
{
    std::uint32_t value = 0U;
    for (std::size_t index = 0U; index < 4U; ++index)
    {
        value |= static_cast<std::uint32_t>(data[index]) << (8U * index);
    }
    return value;
}

Frame make_frame(std::uint8_t kind, std::uint32_t sequence, std::uint32_t count, const std::uint8_t *payload) noexcept
{
    Frame frame{};
    frame[0] = LinkCheck::HEADER_0;
    frame[1] = LinkCheck::HEADER_1;
    frame[KIND_OFFSET] = kind;
    put_u32(frame.data() + SEQUENCE_OFFSET, sequence);
    put_u32(frame.data() + COUNT_OFFSET, count);
    std::memcpy(frame.data() + LinkCheck::PAYLOAD_OFFSET, payload, LinkCheck::PAYLOAD_LENGTH);
    const std::uint16_t crc = crc::crc16_calc(frame.data(), CRC_OFFSET);
    frame[CRC_OFFSET] = static_cast<std::uint8_t>(crc & 0xFFU);
    frame[CRC_OFFSET + 1U] = static_cast<std::uint8_t>(crc >> 8U);
    return frame;
}

// CRC-16/MCRF4XX 连同小端的帧尾一起算，结果为 0
bool crc_valid(const std::uint8_t *frame) noexcept
{
    return crc::crc16_calc(frame, LinkCheck::FRAME_LENGTH) == 0U;
}

} // namespace

std::array<std::uint8_t, LinkCheck::PAYLOAD_LENGTH> LinkCheck::payload_of(std::uint32_t sequence) noexcept
{
    // xorshift32：每帧的数据都不同，0 与 1 的翻转都有
    std::uint32_t state = (sequence * 2654435761U) ^ 0x6D2B79F5U;
    if (state == 0U)
    {
        state = 1U;
    }
    std::array<std::uint8_t, PAYLOAD_LENGTH> payload{};
    for (std::size_t index = 0U; index < PAYLOAD_LENGTH; ++index)
    {
        state ^= state << 13U;
        state ^= state >> 17U;
        state ^= state << 5U;
        payload[index] = static_cast<std::uint8_t>(state >> 24U);
    }
    return payload;
}

bool LinkCheck::init(const Config &config) noexcept
{
    if (config.parameters.request_period_us == 0U || config.parameters.reply_timeout_us == 0U)
    {
        return false;
    }
    port_ = config.port;
    parameters_ = config.parameters;
    length_ = 0U;
    next_sequence_ = 0U;
    outstanding_ = false;
    has_request_ = false;
    has_peer_ = false;
    reply_count_ = 0U;
    request_ = Request{Role::RESPONDER, 0U};
    applied_ = request_;
    report_ = Report{};
    report_.role = Role::RESPONDER;
    initialized_ = true;
    return true;
}

void LinkCheck::step(hal::os::Microseconds now) noexcept
{
    if (!initialized_)
    {
        return;
    }
    apply_request();
    receive(now);
    if (report_.role == Role::INITIATOR)
    {
        run_initiator(now);
    }
    report_.port_ready = hal::uart::is_ready(port_);
    report_.uart = hal::uart::statistics(port_);
}

void LinkCheck::apply_request() noexcept
{
    const Request request = request_;
    if (request.role == applied_.role && request.clear_sequence == applied_.clear_sequence)
    {
        return;
    }
    // 统计从头开始。只是清零时收发状态不动：在等的应答照常收下、按原来的时间格发，
    // 不会马上再发一帧去和路上的应答相撞；序号继续往上数，应答端不会误判跳号。换角色时收发状态也从头开始
    const Role role = request.role == Role::INITIATOR ? Role::INITIATOR : Role::RESPONDER;
    if (role != report_.role)
    {
        length_ = 0U;
        outstanding_ = false;
        has_request_ = false;
        has_peer_ = false;
    }
    const std::uint32_t clear_count = report_.clear_count + 1U;
    report_ = Report{};
    report_.role = role;
    report_.clear_count = clear_count;
    applied_ = request; // 记原样的请求：调试器写了不认识的角色也只清零一次
}

void LinkCheck::receive(hal::os::Microseconds now) noexcept
{
    std::array<std::uint8_t, READ_CHUNK> chunk{};
    for (std::size_t length = hal::uart::read(port_, chunk.data(), chunk.size()); length > 0U;
         length = hal::uart::read(port_, chunk.data(), chunk.size()))
    {
        report_.rx_bytes += static_cast<std::uint32_t>(length);
        std::size_t offset = 0U;
        while (offset < length)
        {
            // 用 data() 加偏移取地址：偏移可以等于长度（缓冲区正好装满、或两帧都处理完），下标运算符会越界
            const std::size_t count = std::min(buffer_.size() - length_, length - offset);
            std::memcpy(buffer_.data() + length_, chunk.data() + offset, count);
            length_ += count;
            offset += count;

            // 找帧头、凑满一帧、核对 CRC；不对就丢一个字节重新找。循环结束时缓冲区里不足一帧
            std::size_t start = 0U;
            while (start < length_)
            {
                const std::uint8_t *candidate = buffer_.data() + start;
                const std::size_t available = length_ - start;
                if (candidate[0] != HEADER_0 || (available >= 2U && candidate[1] != HEADER_1))
                {
                    ++start;
                    ++report_.discarded_bytes;
                    continue;
                }
                if (available < FRAME_LENGTH)
                {
                    break;
                }
                if (!crc_valid(candidate))
                {
                    ++report_.bad_frames;
                    ++start;
                    ++report_.discarded_bytes;
                    continue;
                }
                handle_frame(candidate, now);
                start += FRAME_LENGTH;
            }
            std::memmove(buffer_.data(), buffer_.data() + start, length_ - start);
            length_ -= start;
        }
    }
}

void LinkCheck::handle_frame(const std::uint8_t *frame, hal::os::Microseconds now) noexcept
{
    const std::uint8_t kind = frame[KIND_OFFSET];
    if (kind != KIND_REQUEST && kind != KIND_REPLY)
    {
        ++report_.bad_frames;
        return;
    }
    const bool initiator = report_.role == Role::INITIATOR;
    if (kind == (initiator ? KIND_REQUEST : KIND_REPLY))
    {
        ++report_.echo_frames; // 自己这一端发的那类帧：收发器的回声
        return;
    }
    ++report_.frames;
    report_.last_frame_us = now;
    if (initiator)
    {
        handle_reply(frame, now);
    }
    else
    {
        handle_request(frame);
    }
    report_.last_sequence = get_u32(frame + SEQUENCE_OFFSET);
}

void LinkCheck::handle_reply(const std::uint8_t *frame, hal::os::Microseconds now) noexcept
{
    const std::uint32_t sequence = get_u32(frame + SEQUENCE_OFFSET);
    if (!outstanding_ || sequence != outstanding_sequence_)
    {
        ++report_.unexpected;
        return;
    }
    outstanding_ = false;
    const std::array<std::uint8_t, PAYLOAD_LENGTH> expected = payload_of(sequence);
    if (std::memcmp(frame + PAYLOAD_OFFSET, expected.data(), PAYLOAD_LENGTH) != 0)
    {
        ++report_.payload_errors;
    }
    const hal::os::Microseconds rtt = now - sent_us_;
    report_.rtt_last_us = rtt;
    report_.rtt_max_us = std::max(report_.rtt_max_us, rtt);
}

void LinkCheck::handle_request(const std::uint8_t *frame) noexcept
{
    const std::uint32_t sequence = get_u32(frame + SEQUENCE_OFFSET);
    if (has_peer_)
    {
        if (sequence > peer_sequence_)
        {
            report_.lost += sequence - peer_sequence_ - 1U;
        }
        else
        {
            ++report_.unexpected; // 序号倒退：发起端重启或换过角色
        }
    }
    has_peer_ = true;
    peer_sequence_ = sequence;

    ++reply_count_;
    const Frame reply = make_frame(KIND_REPLY, sequence, reply_count_, frame + PAYLOAD_OFFSET);
    if (send(reply))
    {
        ++report_.sent;
    }
}

void LinkCheck::run_initiator(hal::os::Microseconds now) noexcept
{
    if (outstanding_)
    {
        if (!hal::os::has_elapsed(sent_us_, parameters_.reply_timeout_us, now))
        {
            return; // 还在等应答：总线上可能正在回，不能发
        }
        outstanding_ = false;
        ++report_.lost;
    }
    // 按固定的时间格发：任务每轮的起始时刻有抖动，用"距上次发送满一个周期"会把一部分周期拖长一轮
    if (has_request_ && static_cast<std::int32_t>(now - next_request_us_) < 0)
    {
        return;
    }
    const std::uint32_t sequence = next_sequence_;
    const std::array<std::uint8_t, PAYLOAD_LENGTH> payload = payload_of(sequence);
    const Frame request = make_frame(KIND_REQUEST, sequence, 0U, payload.data());
    if (!send(request))
    {
        return;
    }
    ++next_sequence_;
    outstanding_ = true;
    outstanding_sequence_ = sequence;
    sent_us_ = now;
    next_request_us_ =
        has_request_ ? next_request_us_ + parameters_.request_period_us : now + parameters_.request_period_us;
    if (static_cast<std::int32_t>(now - next_request_us_) >= 0)
    {
        next_request_us_ = now + parameters_.request_period_us; // 落后一整格以上（等过超时）：从现在重新排
    }
    has_request_ = true;
    ++report_.sent;
}

bool LinkCheck::send(const std::array<std::uint8_t, FRAME_LENGTH> &frame) noexcept
{
    const hal::uart::WriteResult result = hal::uart::write(port_, frame.data(), frame.size());
    if (result == hal::uart::WriteResult::STARTED)
    {
        return true;
    }
    if (result == hal::uart::WriteResult::BUSY)
    {
        ++report_.write_busy;
    }
    else
    {
        ++report_.write_failed;
    }
    return false;
}

} // namespace bringup

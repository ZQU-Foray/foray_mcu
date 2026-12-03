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
constexpr std::size_t PORT_OFFSET{3U};
constexpr std::size_t SEQUENCE_OFFSET{4U};
constexpr std::size_t COUNT_OFFSET{8U};
constexpr std::size_t REQUEST_PORT_OFFSET{12U};
constexpr std::size_t CRC_OFFSET{30U};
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

Frame make_frame(std::uint8_t kind, std::uint8_t port, std::uint32_t sequence, std::uint32_t count,
                 std::uint8_t request_port, const std::uint8_t *payload) noexcept
{
    Frame frame{};
    frame[0] = LinkCheck::HEADER_0;
    frame[1] = LinkCheck::HEADER_1;
    frame[KIND_OFFSET] = kind;
    frame[PORT_OFFSET] = port;
    put_u32(&frame[SEQUENCE_OFFSET], sequence);
    put_u32(&frame[COUNT_OFFSET], count);
    frame[REQUEST_PORT_OFFSET] = request_port;
    std::memcpy(&frame[LinkCheck::PAYLOAD_OFFSET], payload, LinkCheck::PAYLOAD_LENGTH);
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
    parameters_ = config.parameters;
    ports_ = {};
    ports_[0].port = config.port_a;
    ports_[0].tag = static_cast<std::uint8_t>('A');
    ports_[1].port = config.port_b;
    ports_[1].tag = static_cast<std::uint8_t>('B');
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
    for (std::size_t index = 0U; index < PORT_COUNT; ++index)
    {
        receive(index, now);
        if (report_.role == Role::INITIATOR)
        {
            run_initiator(index, now);
        }
        PortReport &report = report_.ports[index];
        report.port_ready = ports_[index].port.is_ready();
        report.uart = ports_[index].port.statistics();
    }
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
    for (std::size_t index = 0U; index < PORT_COUNT; ++index)
    {
        if (role != report_.role)
        {
            PortState &state = ports_[index];
            state.length = 0U;
            state.outstanding = false;
            state.has_request = false;
            state.has_peer = false;
        }
        report_.ports[index] = PortReport{};
    }
    applied_ = request; // 记原样的请求：调试器写了不认识的角色也只清零一次
    report_.role = role;
    ++report_.clear_count;
}

void LinkCheck::receive(std::size_t index, hal::os::Microseconds now) noexcept
{
    PortState &state = ports_[index];
    PortReport &report = report_.ports[index];
    std::array<std::uint8_t, READ_CHUNK> chunk{};
    for (std::size_t length = state.port.read(chunk.data(), chunk.size()); length > 0U;
         length = state.port.read(chunk.data(), chunk.size()))
    {
        report.rx_bytes += static_cast<std::uint32_t>(length);
        std::size_t offset = 0U;
        while (offset < length)
        {
            // 用 data() 加偏移取地址：偏移可以等于长度（缓冲区正好装满、或两帧都处理完），下标运算符会越界
            const std::size_t count = std::min(state.buffer.size() - state.length, length - offset);
            std::memcpy(state.buffer.data() + state.length, chunk.data() + offset, count);
            state.length += count;
            offset += count;

            // 找帧头、凑满一帧、核对 CRC；不对就丢一个字节重新找。循环结束时缓冲区里不足一帧
            std::size_t start = 0U;
            while (start < state.length)
            {
                const std::uint8_t *candidate = state.buffer.data() + start;
                const std::size_t available = state.length - start;
                if (candidate[0] != HEADER_0 || (available >= 2U && candidate[1] != HEADER_1))
                {
                    ++start;
                    ++report.discarded_bytes;
                    continue;
                }
                if (available < FRAME_LENGTH)
                {
                    break;
                }
                if (!crc_valid(candidate))
                {
                    ++report.bad_frames;
                    ++start;
                    ++report.discarded_bytes;
                    continue;
                }
                handle_frame(index, candidate, now);
                start += FRAME_LENGTH;
            }
            std::memmove(state.buffer.data(), state.buffer.data() + start, state.length - start);
            state.length -= start;
        }
    }
}

void LinkCheck::handle_frame(std::size_t index, const std::uint8_t *frame, hal::os::Microseconds now) noexcept
{
    PortReport &report = report_.ports[index];
    const std::uint8_t kind = frame[KIND_OFFSET];
    if (kind != KIND_REQUEST && kind != KIND_REPLY)
    {
        ++report.bad_frames;
        return;
    }
    const bool initiator = report_.role == Role::INITIATOR;
    if (kind == (initiator ? KIND_REQUEST : KIND_REPLY))
    {
        ++report.echo_frames; // 自己这一端发的那类帧：收发器的回声
        return;
    }
    ++report.frames;
    report.peer_port = frame[PORT_OFFSET];
    report.last_frame_us = now;
    if (initiator)
    {
        handle_reply(index, frame, now);
    }
    else
    {
        handle_request(index, frame);
    }
    report.last_sequence = get_u32(&frame[SEQUENCE_OFFSET]);
}

void LinkCheck::handle_reply(std::size_t index, const std::uint8_t *frame, hal::os::Microseconds now) noexcept
{
    PortState &state = ports_[index];
    PortReport &report = report_.ports[index];
    const std::uint32_t sequence = get_u32(&frame[SEQUENCE_OFFSET]);
    if (!state.outstanding || sequence != state.outstanding_sequence)
    {
        ++report.unexpected;
        return;
    }
    state.outstanding = false;
    const std::array<std::uint8_t, PAYLOAD_LENGTH> expected = payload_of(sequence);
    if (std::memcmp(&frame[PAYLOAD_OFFSET], expected.data(), PAYLOAD_LENGTH) != 0 ||
        frame[REQUEST_PORT_OFFSET] != state.tag)
    {
        ++report.payload_errors;
    }
    const hal::os::Microseconds rtt = now - state.sent_us;
    report.rtt_last_us = rtt;
    report.rtt_max_us = std::max(report.rtt_max_us, rtt);
}

void LinkCheck::handle_request(std::size_t index, const std::uint8_t *frame) noexcept
{
    PortState &state = ports_[index];
    PortReport &report = report_.ports[index];
    const std::uint32_t sequence = get_u32(&frame[SEQUENCE_OFFSET]);
    if (state.has_peer)
    {
        if (sequence > state.peer_sequence)
        {
            report.lost += sequence - state.peer_sequence - 1U;
        }
        else
        {
            ++report.unexpected; // 序号倒退：发起端重启或清零过
        }
    }
    state.has_peer = true;
    state.peer_sequence = sequence;

    ++state.reply_count;
    const Frame reply = make_frame(KIND_REPLY, state.tag, sequence, state.reply_count, frame[PORT_OFFSET],
                                   &frame[PAYLOAD_OFFSET]);
    if (send(index, reply))
    {
        ++report.sent;
    }
}

void LinkCheck::run_initiator(std::size_t index, hal::os::Microseconds now) noexcept
{
    PortState &state = ports_[index];
    PortReport &report = report_.ports[index];
    if (state.outstanding)
    {
        if (!hal::os::has_elapsed(state.sent_us, parameters_.reply_timeout_us, now))
        {
            return; // 还在等应答：总线上可能正在回，不能发
        }
        state.outstanding = false;
        ++report.lost;
    }
    // 按固定的时间格发：任务每轮的起始时刻有抖动，用"距上次发送满一个周期"会把一部分周期拖长一轮
    if (state.has_request && static_cast<std::int32_t>(now - state.next_request_us) < 0)
    {
        return;
    }
    const std::uint32_t sequence = state.next_sequence;
    const std::array<std::uint8_t, PAYLOAD_LENGTH> payload = payload_of(sequence);
    const Frame request = make_frame(KIND_REQUEST, state.tag, sequence, 0U, 0U, payload.data());
    if (!send(index, request))
    {
        return;
    }
    ++state.next_sequence;
    state.outstanding = true;
    state.outstanding_sequence = sequence;
    state.sent_us = now;
    state.next_request_us = state.has_request ? state.next_request_us + parameters_.request_period_us
                                              : now + parameters_.request_period_us;
    if (static_cast<std::int32_t>(now - state.next_request_us) >= 0)
    {
        state.next_request_us = now + parameters_.request_period_us; // 落后一整格以上（等过超时）：从现在重新排
    }
    state.has_request = true;
    ++report.sent;
}

bool LinkCheck::send(std::size_t index, const std::array<std::uint8_t, FRAME_LENGTH> &frame) noexcept
{
    PortReport &report = report_.ports[index];
    const hal::Uart::WriteResult result = ports_[index].port.write(frame.data(), frame.size());
    if (result == hal::Uart::WriteResult::STARTED)
    {
        return true;
    }
    if (result == hal::Uart::WriteResult::BUSY)
    {
        ++report.write_busy;
    }
    else
    {
        ++report.write_failed;
    }
    return false;
}

} // namespace bringup

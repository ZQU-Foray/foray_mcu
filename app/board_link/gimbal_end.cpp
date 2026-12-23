#include "board_link/gimbal_end.hpp"

#include <array>

namespace board_link
{

bool GimbalEnd::init(const Config &config) noexcept
{
    if (config.port == nullptr || config.parameters.command_period_us == 0U ||
        config.parameters.reply_timeout_us == 0U || config.parameters.offline_timeout_us == 0U)
    {
        return false;
    }
    port_ = config.port;
    parameters_ = config.parameters;
    parser_.reset();
    command_ = Command{};
    rotation_.clear();
    next_sequence_ = 0U;
    outstanding_ = false;
    outstanding_sequence_ = 0U;
    sent_us_ = 0U;
    next_command_us_ = 0U;
    has_sent_ = false;
    has_state_ = false;
    has_new_state_ = false;
    latest_state_ = State{};
    latest_group_ = Group{};
    has_state_sequence_ = false;
    last_state_sequence_ = 0U;
    report_ = Report{};
    initialized_ = true;
    return true;
}

bool GimbalEnd::set_command(const Command &command) noexcept
{
    if (check_command(command) != DecodeResult::OK)
    {
        // 不合格的值是上游的 bug：宁可停车，也不发出去被底盘拒、看起来像链路断了
        ++report_.invalid_commands;
        command_ = Command{};
        return false;
    }
    command_ = command;
    return true;
}

bool GimbalEnd::set_group(const Group &group) noexcept
{
    return rotation_.set(group);
}

void GimbalEnd::step(hal::os::Microseconds now) noexcept
{
    if (!initialized_)
    {
        return;
    }
    receive(now);
    transmit(now);
    report_.online = has_state_ && !hal::os::has_elapsed(report_.last_state_us, parameters_.offline_timeout_us, now);
    report_.port_ready = port_->is_ready();
    report_.frame = parser_.statistics();
    report_.uart = port_->statistics();
}

void GimbalEnd::receive(hal::os::Microseconds now) noexcept
{
    std::array<std::uint8_t, protocol::BoardLinkFrameParser::MAX_FRAME_SIZE> chunk{};
    for (std::size_t length = port_->read(chunk.data(), chunk.size()); length > 0U;
         length = port_->read(chunk.data(), chunk.size()))
    {
        parser_.push(chunk.data(), length);
        protocol::BoardLinkFrameParser::Frame frame{};
        while (parser_.pop(frame))
        {
            handle_frame(frame, now);
        }
    }
}

void GimbalEnd::handle_frame(const protocol::BoardLinkFrameParser::Frame &frame, hal::os::Microseconds now) noexcept
{
    if (frame.type == static_cast<std::uint8_t>(FrameType::COMMAND))
    {
        ++report_.echo_frames; // 自己发的指令：收发器的回声
        return;
    }
    if (frame.type != static_cast<std::uint8_t>(FrameType::STATE))
    {
        ++report_.rejected;
        return;
    }
    if (frame.version != VERSION)
    {
        // 底盘已经回完，总线空了：结束等待，但不算在线
        ++report_.version_mismatches;
        outstanding_ = false;
        return;
    }

    State state{};
    Group group{};
    if (decode_state(frame.payload.data(), frame.length, state, group) != DecodeResult::OK)
    {
        ++report_.rejected; // 不结束等待，留给超时
        return;
    }

    if (has_state_sequence_ && frame.sequence == last_state_sequence_)
    {
        // 同一帧又到了一次（传输层重复、冻结在旧数据上）：不收下、不结束等待，旧状态不能靠它续期
        ++report_.duplicates;
        return;
    }
    if (has_state_sequence_)
    {
        // u16 回绕：相减先提升成 int，差要是转回 u16 再看
        if (static_cast<std::uint16_t>(frame.sequence - last_state_sequence_ - 1U) != 0U)
        {
            ++report_.sequence_gaps;
        }
    }
    has_state_sequence_ = true;
    last_state_sequence_ = frame.sequence;

    latest_state_ = state;
    latest_group_ = group;
    has_state_ = true;
    has_new_state_ = true;
    report_.last_state_us = now;

    if (outstanding_ && state.command_sequence == outstanding_sequence_)
    {
        outstanding_ = false;
        ++report_.replies;
        const hal::os::Microseconds rtt = now - sent_us_;
        report_.rtt_last_us = rtt;
        if (rtt > report_.rtt_max_us)
        {
            report_.rtt_max_us = rtt;
        }
    }
    else
    {
        ++report_.late_replies; // 迟到的应答：内容已经收下，不算往返、不结束等待
    }
}

void GimbalEnd::transmit(hal::os::Microseconds now) noexcept
{
    if (outstanding_)
    {
        if (!hal::os::has_elapsed(sent_us_, parameters_.reply_timeout_us, now))
        {
            return; // 还在等应答：总线上可能正在回，不能发
        }
        outstanding_ = false;
        ++report_.timeouts;
    }
    // 按固定的时间格发：任务每轮的起始时刻有抖动，用"距上次发送满一个周期"会把一部分周期拖长一轮
    if (has_sent_ && static_cast<std::int32_t>(now - next_command_us_) < 0)
    {
        return;
    }

    const Group group = rotation_.next();
    std::array<std::uint8_t, COMMAND_PAYLOAD_SIZE> payload{};
    encode_command(command_, group, payload.data());
    std::array<std::uint8_t, protocol::BoardLinkFrameParser::MAX_FRAME_SIZE> frame{};
    const std::uint16_t sequence = next_sequence_;
    const std::size_t length = protocol::encode_board_link_frame(VERSION,
                                                                 static_cast<std::uint8_t>(FrameType::COMMAND),
                                                                 sequence,
                                                                 payload.data(),
                                                                 payload.size(),
                                                                 frame.data(),
                                                                 frame.size());
    if (length == 0U || !send(frame.data(), length))
    {
        return;
    }
    next_sequence_ = static_cast<std::uint16_t>(next_sequence_ + 1U);
    outstanding_ = true;
    outstanding_sequence_ = sequence;
    sent_us_ = now;
    next_command_us_ =
        has_sent_ ? next_command_us_ + parameters_.command_period_us : now + parameters_.command_period_us;
    if (static_cast<std::int32_t>(now - next_command_us_) >= 0)
    {
        next_command_us_ = now + parameters_.command_period_us; // 落后一整格以上（等过超时）：从现在重新排
    }
    has_sent_ = true;
    ++report_.sent;
}

bool GimbalEnd::send(const std::uint8_t *frame, std::size_t length) noexcept
{
    const hal::uart::WriteResult result = port_->write(frame, length);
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

bool GimbalEnd::take_state(State &state, Group &group) noexcept
{
    if (!has_new_state_)
    {
        return false;
    }
    state = latest_state_;
    group = latest_group_;
    has_new_state_ = false;
    return true;
}

} // namespace board_link

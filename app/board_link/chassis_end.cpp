#include "board_link/chassis_end.hpp"

#include <array>

namespace board_link
{

bool ChassisEnd::init(const Config &config) noexcept
{
    if (config.port == nullptr || config.parameters.offline_timeout_us == 0U)
    {
        return false;
    }
    port_ = config.port;
    parameters_ = config.parameters;
    parser_.reset();
    state_ = State{};
    rotation_.clear();
    next_sequence_ = 0U;
    reply_due_ = false;
    reply_sequence_ = 0U;
    has_command_sequence_ = false;
    last_command_sequence_ = 0U;
    has_command_ = false;
    has_new_command_ = false;
    latest_command_ = Command{};
    latest_group_ = Group{};
    report_ = Report{};
    initialized_ = true;
    return true;
}

bool ChassisEnd::set_state(const State &state) noexcept
{
    if (check_state(state) != DecodeResult::OK)
    {
        ++report_.invalid_states;
        return false; // 沿用上一份
    }
    state_ = state;
    state_.command_sequence = 0U; // 由本类在上报时填，给的值忽略
    return true;
}

bool ChassisEnd::set_group(const Group &group) noexcept
{
    return rotation_.set(group);
}

void ChassisEnd::step(hal::os::Microseconds now) noexcept
{
    if (!initialized_)
    {
        return;
    }
    receive(now);
    if (reply_due_)
    {
        reply();
    }
    report_.online =
        has_command_ && !hal::os::has_elapsed(report_.last_command_us, parameters_.offline_timeout_us, now);
    report_.port_ready = port_->is_ready();
    report_.frame = parser_.statistics();
    report_.uart = port_->statistics();
}

void ChassisEnd::receive(hal::os::Microseconds now) noexcept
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

void ChassisEnd::handle_frame(const protocol::BoardLinkFrameParser::Frame &frame, hal::os::Microseconds now) noexcept
{
    if (frame.type == static_cast<std::uint8_t>(FrameType::STATE))
    {
        ++report_.echo_frames; // 自己发的状态：收发器的回声
        return;
    }
    if (frame.type != static_cast<std::uint8_t>(FrameType::COMMAND))
    {
        ++report_.rejected;
        return;
    }
    if (frame.version != VERSION)
    {
        // 不执行，但仍按自己的版本回一帧：云台能分清"底盘没接上"与"底盘固件不配套"
        ++report_.version_mismatches;
        reply_due_ = true;
        reply_sequence_ = frame.sequence;
        return;
    }

    Command command{};
    Group group{};
    if (decode_command(frame.payload.data(), frame.length, command, group) != DecodeResult::OK)
    {
        ++report_.rejected; // 不应答：云台表现为超时，底盘的安全门按超时锁住
        return;
    }

    if (has_command_sequence_ && frame.sequence == last_command_sequence_)
    {
        // 同一帧又到了一次（传输层重复、冻结在旧数据上）：不收下、不应答，旧指令不能靠它续期。
        // 云台端每发一帧序号加 1（超时重发也换新序号），正常链路上不会有相同的相邻序号
        ++report_.duplicates;
        return;
    }
    if (has_command_sequence_)
    {
        // u16 回绕：相减先提升成 int，差要是转回 u16 再看
        if (static_cast<std::uint16_t>(frame.sequence - last_command_sequence_ - 1U) != 0U)
        {
            ++report_.sequence_gaps;
        }
    }
    has_command_sequence_ = true;
    last_command_sequence_ = frame.sequence;
    report_.last_command_sequence = frame.sequence;

    if (has_new_command_)
    {
        ++report_.overwritten; // 上一条还没被取走
    }
    latest_command_ = command;
    latest_group_ = group;
    has_new_command_ = true;
    has_command_ = true;
    ++report_.commands;
    report_.last_command_us = now;
    reply_due_ = true;
    reply_sequence_ = frame.sequence;
}

void ChassisEnd::reply() noexcept
{
    reply_due_ = false; // 一轮只回一帧；发送失败由 write_busy / write_failed 计数
    State answer = state_;
    answer.command_sequence = reply_sequence_;
    const Group group = rotation_.next();
    std::array<std::uint8_t, STATE_PAYLOAD_SIZE> payload{};
    encode_state(answer, group, payload.data());
    std::array<std::uint8_t, protocol::BoardLinkFrameParser::MAX_FRAME_SIZE> frame{};
    const std::uint16_t sequence = next_sequence_;
    const std::size_t length = protocol::encode_board_link_frame(VERSION,
                                                                 static_cast<std::uint8_t>(FrameType::STATE),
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
    ++report_.replies;
}

bool ChassisEnd::send(const std::uint8_t *frame, std::size_t length) noexcept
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

bool ChassisEnd::take_command(Command &command, Group &group) noexcept
{
    if (!has_new_command_)
    {
        return false;
    }
    command = latest_command_;
    group = latest_group_;
    has_new_command_ = false;
    return true;
}

} // namespace board_link

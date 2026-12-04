// hal::pwm 的宿主替身。参数检查与 DM-MC02 的 port 一致，频率上限不检查。
#include "hal/pwm.hpp"
#include "hal/handle_access.hpp"
#include "mock_hal.hpp"

#include <array>
#include <mutex>

namespace
{

struct ChannelState
{
    bool ready{true};
    mock::pwm::Output output{0U, 0U, 0U};
};

std::mutex g_mutex;
std::array<ChannelState, mock::pwm::CHANNEL_COUNT> g_channels{};

} // namespace

namespace hal::pwm
{

bool is_ready(Channel channel) noexcept
{
    const std::uint8_t index = HandleAccess::index(channel);
    const std::lock_guard<std::mutex> lock{g_mutex};
    return index < g_channels.size() && g_channels[index].ready;
}

Result set(Channel channel, std::uint32_t frequency_hz, std::uint16_t duty_permille) noexcept
{
    const std::uint8_t index = HandleAccess::index(channel);
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (index >= g_channels.size() || frequency_hz == 0U || duty_permille > MAX_DUTY_PERMILLE)
    {
        return Result::INVALID_ARGUMENT;
    }
    ChannelState &state = g_channels[index];
    if (!state.ready)
    {
        return Result::NOT_READY;
    }
    state.output.frequency_hz = frequency_hz;
    state.output.duty_permille = duty_permille;
    ++state.output.set_count;
    return Result::COMPLETED;
}

Result off(Channel channel) noexcept
{
    const std::uint8_t index = HandleAccess::index(channel);
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (index >= g_channels.size())
    {
        return Result::INVALID_ARGUMENT;
    }
    ChannelState &state = g_channels[index];
    if (!state.ready)
    {
        return Result::NOT_READY;
    }
    state.output.duty_permille = 0U;
    ++state.output.set_count;
    return Result::COMPLETED;
}

} // namespace hal::pwm

namespace mock::pwm
{

void reset() noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    g_channels.fill(ChannelState{});
}

void set_ready(std::uint8_t channel, bool ready) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (channel < g_channels.size())
    {
        g_channels[channel].ready = ready;
    }
}

Output output(std::uint8_t channel) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    return channel < g_channels.size() ? g_channels[channel].output : Output{0U, 0U, 0U};
}

} // namespace mock::pwm

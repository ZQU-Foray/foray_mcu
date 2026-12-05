// hal::pwm 的宿主替身（mock::pwm::Channel）。参数检查与 DM-MC02 的 port 一致，频率上限不检查。
#include "hal/pwm.hpp"
#include "mock_hal.hpp"

#include <mutex>

namespace mock::pwm
{

bool Channel::is_ready() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return ready_;
}

hal::pwm::Result Channel::set(std::uint32_t frequency_hz, std::uint16_t duty_permille) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (frequency_hz == 0U || duty_permille > hal::pwm::MAX_DUTY_PERMILLE)
    {
        return hal::pwm::Result::INVALID_ARGUMENT;
    }
    if (!ready_)
    {
        return hal::pwm::Result::NOT_READY;
    }
    output_.frequency_hz = frequency_hz;
    output_.duty_permille = duty_permille;
    ++output_.set_count;
    return hal::pwm::Result::COMPLETED;
}

hal::pwm::Result Channel::off() noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (!ready_)
    {
        return hal::pwm::Result::NOT_READY;
    }
    output_.duty_permille = 0U;
    ++output_.set_count;
    return hal::pwm::Result::COMPLETED;
}

void Channel::set_ready(bool ready) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    ready_ = ready;
}

Output Channel::output() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return output_;
}

} // namespace mock::pwm

// hal::gpio 的宿主替身（mock::gpio::Pin）。
#include "hal/gpio.hpp"
#include "mock_hal.hpp"

#include <mutex>

namespace mock::gpio
{

hal::gpio::Level Pin::read() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return level_;
}

bool Pin::write(hal::gpio::Level level) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (!output_)
    {
        return false;
    }
    level_ = level;
    ++write_count_;
    return true;
}

bool Pin::toggle() noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (!output_)
    {
        return false;
    }
    level_ = level_ == hal::gpio::Level::HIGH ? hal::gpio::Level::LOW : hal::gpio::Level::HIGH;
    ++write_count_;
    return true;
}

bool Pin::set_interrupt(hal::Callback callback, void *context) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (!interrupt_)
    {
        return false;
    }
    callback_ = callback;
    context_ = context;
    return true;
}

void Pin::set_capabilities(bool output, bool interrupt) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    output_ = output;
    interrupt_ = interrupt;
}

void Pin::set_level(hal::gpio::Level level) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    level_ = level;
}

hal::gpio::Level Pin::level() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return level_;
}

std::uint32_t Pin::write_count() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return write_count_;
}

bool Pin::trigger_interrupt() noexcept
{
    hal::Callback callback = nullptr;
    void *context = nullptr;
    {
        const std::lock_guard<std::mutex> lock{mutex_};
        callback = callback_;
        context = context_;
    }
    if (callback == nullptr)
    {
        return false;
    }
    callback(context); // 回调可能再调用这个引脚，所以在锁外执行
    return true;
}

} // namespace mock::gpio

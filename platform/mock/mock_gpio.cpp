// hal::gpio 的宿主替身。
#include "hal/gpio.hpp"
#include "hal/handle_access.hpp"
#include "mock_hal.hpp"

#include <array>
#include <mutex>

namespace
{

struct PinState
{
    hal::gpio::Level level{hal::gpio::Level::LOW};
    bool output{true};
    bool interrupt{true};
    std::uint32_t write_count{0U};
    hal::Callback callback{nullptr};
    void *context{nullptr};
};

std::mutex g_mutex;
std::array<PinState, mock::gpio::PIN_COUNT> g_pins{};

} // namespace

namespace hal::gpio
{

Level read(Pin pin) noexcept
{
    const std::uint8_t index = HandleAccess::index(pin);
    const std::lock_guard<std::mutex> lock{g_mutex};
    return index < g_pins.size() ? g_pins[index].level : Level::LOW;
}

bool write(Pin pin, Level level) noexcept
{
    const std::uint8_t index = HandleAccess::index(pin);
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (index >= g_pins.size() || !g_pins[index].output)
    {
        return false;
    }
    g_pins[index].level = level;
    ++g_pins[index].write_count;
    return true;
}

bool toggle(Pin pin) noexcept
{
    const std::uint8_t index = HandleAccess::index(pin);
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (index >= g_pins.size() || !g_pins[index].output)
    {
        return false;
    }
    PinState &state = g_pins[index];
    state.level = state.level == Level::HIGH ? Level::LOW : Level::HIGH;
    ++state.write_count;
    return true;
}

bool set_interrupt(Pin pin, Callback callback, void *context) noexcept
{
    const std::uint8_t index = HandleAccess::index(pin);
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (index >= g_pins.size() || !g_pins[index].interrupt)
    {
        return false;
    }
    g_pins[index].callback = callback;
    g_pins[index].context = context;
    return true;
}

} // namespace hal::gpio

namespace mock::gpio
{

void reset() noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    g_pins.fill(PinState{});
}

void set_capabilities(std::uint8_t pin, bool output, bool interrupt) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (pin < g_pins.size())
    {
        g_pins[pin].output = output;
        g_pins[pin].interrupt = interrupt;
    }
}

void set_level(std::uint8_t pin, hal::gpio::Level level) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (pin < g_pins.size())
    {
        g_pins[pin].level = level;
    }
}

hal::gpio::Level level(std::uint8_t pin) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    return pin < g_pins.size() ? g_pins[pin].level : hal::gpio::Level::LOW;
}

std::uint32_t write_count(std::uint8_t pin) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    return pin < g_pins.size() ? g_pins[pin].write_count : 0U;
}

bool trigger_interrupt(std::uint8_t pin) noexcept
{
    hal::Callback callback = nullptr;
    void *context = nullptr;
    {
        const std::lock_guard<std::mutex> lock{g_mutex};
        if (pin < g_pins.size())
        {
            callback = g_pins[pin].callback;
            context = g_pins[pin].context;
        }
    }
    if (callback == nullptr)
    {
        return false;
    }
    callback(context); // 回调可能再调用 hal::gpio，所以在锁外执行
    return true;
}

} // namespace mock::gpio

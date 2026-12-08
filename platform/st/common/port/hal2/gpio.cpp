// hal::gpio 的 HAL2 共用实现（port::gpio::Pin）。引脚表是 board_map.hpp 的 GPIO_PINS。
// 覆盖 HAL 弱符号 HAL_EXTI_TriggerCallback：board_map.hpp 带进 HAL 头，定义因此是 C 链接（规则 16）。
#include "hal/gpio.hpp"

#include "board_map.hpp"
#include "notifier.hpp"

#include <array>
#include <cstddef>

namespace
{

using port::map::GPIO_PINS;

std::array<port::Notifier, GPIO_PINS.size()> g_interrupts{};

} // namespace

namespace port::gpio
{

hal::gpio::Level Pin::read() const noexcept
{
    if (index_ >= GPIO_PINS.size())
    {
        return hal::gpio::Level::LOW;
    }
    const map::GpioPin &pin = GPIO_PINS[index_];
    return HAL_GPIO_ReadPin(pin.port, pin.mask) == HAL_GPIO_PIN_SET ? hal::gpio::Level::HIGH : hal::gpio::Level::LOW;
}

bool Pin::write(hal::gpio::Level level) noexcept
{
    if (index_ >= GPIO_PINS.size() || !GPIO_PINS[index_].output)
    {
        return false;
    }
    const map::GpioPin &pin = GPIO_PINS[index_];
    // 写 BSRR，单条存储，不需要临界区
    HAL_GPIO_WritePin(pin.port, pin.mask, level == hal::gpio::Level::HIGH ? HAL_GPIO_PIN_SET : HAL_GPIO_PIN_RESET);
    return true;
}

bool Pin::toggle() noexcept
{
    if (index_ >= GPIO_PINS.size() || !GPIO_PINS[index_].output)
    {
        return false;
    }
    HAL_GPIO_TogglePin(GPIO_PINS[index_].port, GPIO_PINS[index_].mask);
    return true;
}

bool Pin::set_interrupt(hal::Callback callback, void *context) noexcept
{
    if (index_ >= GPIO_PINS.size() || GPIO_PINS[index_].interrupt == nullptr)
    {
        return false;
    }
    g_interrupts[index_].set(callback, context);
    return true;
}

} // namespace port::gpio

// 外部中断（EXTIx_IRQHandler → HAL_EXTI_IRQHandler）：每条线一个句柄，按句柄找到引脚，调用登记的回调。
void HAL_EXTI_TriggerCallback(hal_exti_handle_t *handle, hal_exti_trigger_t trigger)
{
    static_cast<void>(trigger); // 触发沿由生成代码配置
    for (std::size_t index = 0U; index < GPIO_PINS.size(); ++index)
    {
        if (GPIO_PINS[index].interrupt != nullptr && GPIO_PINS[index].interrupt() == handle)
        {
            g_interrupts[index].fire();
        }
    }
}

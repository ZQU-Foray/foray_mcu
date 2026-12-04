// hal::gpio 在 DM-MC02 上的实现。引脚表的下标就是 board.hpp 里句柄的编号。
// 覆盖 HAL 弱符号 HAL_GPIO_EXTI_Callback：main.h 带进 HAL 头，定义因此是 C 链接（规则 16）。
#include "hal/gpio.hpp"

#include "board.hpp"
#include "hal/handle_access.hpp"
#include "main.h" // CubeMX 的引脚名；带进 stm32h7xx_hal.h
#include "port.hpp"

#include <array>
#include <cstdint>

namespace
{

struct PinEntry
{
    GPIO_TypeDef *port;
    std::uint16_t mask; // GPIO_PIN_x，也是外部中断线的编号
    bool output;
    bool interrupt;
};

// 顺序与 board.hpp 一致。SPI 片选（BMI088_*_CS）归 SPI 的 port 管，不在这里。
const std::array PINS{
    PinEntry{DC24_0_OUTPUT_GPIO_Port, DC24_0_OUTPUT_Pin, true, false},
    PinEntry{DC24_1_OUTPUT_GPIO_Port, DC24_1_OUTPUT_Pin, true, false},
    PinEntry{DC5_OUTPUT_GPIO_Port, DC5_OUTPUT_Pin, true, false},
    PinEntry{BMI088_ACCEL_INTERRUPT_GPIO_Port, BMI088_ACCEL_INTERRUPT_Pin, false, true},
    PinEntry{BMI088_GYRO_INTERRUPT_GPIO_Port, BMI088_GYRO_INTERRUPT_Pin, false, true},
    PinEntry{KEY_INPUT_GPIO_Port, KEY_INPUT_Pin, false, false},
};
static_assert(std::tuple_size_v<decltype(PINS)> == board::GPIO_COUNT, "表长必须与 board.hpp 一致");

std::array<port::Notifier, board::GPIO_COUNT> g_interrupts{};

} // namespace

namespace hal::gpio
{

Level read(Pin pin) noexcept
{
    const std::uint8_t index = HandleAccess::index(pin);
    if (index >= PINS.size())
    {
        return Level::LOW;
    }
    const PinEntry &entry = PINS[index];
    return HAL_GPIO_ReadPin(entry.port, entry.mask) == GPIO_PIN_SET ? Level::HIGH : Level::LOW;
}

bool write(Pin pin, Level level) noexcept
{
    const std::uint8_t index = HandleAccess::index(pin);
    if (index >= PINS.size() || !PINS[index].output)
    {
        return false;
    }
    const PinEntry &entry = PINS[index];
    // 写 BSRR，单条存储，不需要临界区
    HAL_GPIO_WritePin(entry.port, entry.mask, level == Level::HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return true;
}

bool toggle(Pin pin) noexcept
{
    const std::uint8_t index = HandleAccess::index(pin);
    if (index >= PINS.size() || !PINS[index].output)
    {
        return false;
    }
    HAL_GPIO_TogglePin(PINS[index].port, PINS[index].mask);
    return true;
}

bool set_interrupt(Pin pin, Callback callback, void *context) noexcept
{
    const std::uint8_t index = HandleAccess::index(pin);
    if (index >= PINS.size() || !PINS[index].interrupt)
    {
        return false;
    }
    g_interrupts[index].set(callback, context);
    return true;
}

} // namespace hal::gpio

// 外部中断（EXTI15_10_IRQHandler → HAL_GPIO_EXTI_IRQHandler）：按中断线找到引脚，调用登记的回调。
void HAL_GPIO_EXTI_Callback(std::uint16_t gpio_pin)
{
    for (std::size_t index = 0U; index < PINS.size(); ++index)
    {
        if (PINS[index].interrupt && PINS[index].mask == gpio_pin)
        {
            g_interrupts[index].fire();
        }
    }
}

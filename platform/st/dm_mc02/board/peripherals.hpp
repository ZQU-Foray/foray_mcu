#ifndef PLATFORM_ST_DM_MC02_BOARD_PERIPHERALS_HPP
#define PLATFORM_ST_DM_MC02_BOARD_PERIPHERALS_HPP

#include "hal/callback.hpp"
#include "hal/gpio.hpp"

#include <cstdint>

// DM-MC02 port 的 hal 实现类。这里只有声明，不含厂商类型；成员函数在 port/<外设>.cpp 里实现。
// 对象在 board.hpp 里定义。可见范围与 board.hpp 相同：只给组合根与本板的 port（规则 1）。
// 每个对象只存 port 外设表的下标，收发状态在 port 的表里；port 用 static_assert 核对表长与 board.hpp 的个数。

namespace port::gpio
{

/** port/gpio.cpp：引脚表 PINS 的下标。 */
class Pin final : public hal::gpio::Pin
{
  public:
    constexpr explicit Pin(std::uint8_t index) noexcept : index_{index} {}

    [[nodiscard]] hal::gpio::Level read() const noexcept override;
    [[nodiscard]] bool write(hal::gpio::Level level) noexcept override;
    [[nodiscard]] bool toggle() noexcept override;
    [[nodiscard]] bool set_interrupt(hal::Callback callback, void *context) noexcept override;

  private:
    std::uint8_t index_;
};

} // namespace port::gpio

#endif // PLATFORM_ST_DM_MC02_BOARD_PERIPHERALS_HPP

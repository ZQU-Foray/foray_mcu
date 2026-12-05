// actuator::PowerOutputs：上电按参数把每一路写成打开或关闭；打开电平由组合根给出；有一路写失败也继续写其余各路。
#include "actuator/power_outputs.hpp"
#include "hal/gpio.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"

#include <array>
#include <cassert>

int main()
{
    mock::reset();
    mock::gpio::Pin first;
    mock::gpio::Pin second;
    const std::array<hal::gpio::Pin *, 2> outputs{&first, &second};
    actuator::PowerOutputs power;
    assert(power.init(actuator::PowerOutputs::Config{outputs.data(), outputs.size(), hal::gpio::Level::HIGH, {true}}));
    assert(power.is_on());
    assert(first.level() == hal::gpio::Level::HIGH && second.level() == hal::gpio::Level::HIGH);
    // 参数为关：写成关闭电平
    assert(power.init(actuator::PowerOutputs::Config{outputs.data(), outputs.size(), hal::gpio::Level::HIGH, {false}}));
    assert(!power.is_on() && first.level() == hal::gpio::Level::LOW);
    // 低电平打开的板
    assert(power.init(actuator::PowerOutputs::Config{outputs.data(), outputs.size(), hal::gpio::Level::LOW, {true}}));
    assert(second.level() == hal::gpio::Level::LOW);
    // 有一路不是输出引脚：返回 false，其余各路照写
    first.set_capabilities(false, false);
    assert(!power.init(actuator::PowerOutputs::Config{outputs.data(), outputs.size(), hal::gpio::Level::HIGH, {true}}));
    assert(!power.is_on() && second.level() == hal::gpio::Level::HIGH);
    assert(!power.init(actuator::PowerOutputs::Config{nullptr, 2U, hal::gpio::Level::HIGH, {true}}));
    // 数组里有空指针：这一路算失败，其余各路照写
    const std::array<hal::gpio::Pin *, 2> with_null{nullptr, &second};
    second.set_level(hal::gpio::Level::LOW);
    assert(!power.init(
        actuator::PowerOutputs::Config{with_null.data(), with_null.size(), hal::gpio::Level::HIGH, {true}}));
    assert(second.level() == hal::gpio::Level::HIGH);
    return 0;
}

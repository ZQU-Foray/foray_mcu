// hal::gpio、hal::pwm 契约在 platform/mock 上的语义。
// 替身的行为就是契约写给驱动的约定：驱动的宿主测试都以它为准，所以先把它测清楚。
#include "hal/gpio.hpp"
#include "hal/pwm.hpp"
#include "mock_hal.hpp"

#include <cassert>
#include <cstdint>

namespace
{

struct Counter
{
    std::uint32_t calls{0U};
};

void count(void *context) noexcept
{
    ++static_cast<Counter *>(context)->calls;
}

// 句柄是一个字节、可以常量初始化，驱动按值保存
constexpr hal::gpio::Pin OUTPUT_PIN{0U};
static_assert(sizeof(hal::gpio::Pin) == 1U && sizeof(hal::pwm::Channel) == 1U);

void test_gpio()
{
    mock::gpio::reset();
    const hal::gpio::Pin input{1U};
    const hal::gpio::Pin invalid{mock::gpio::PIN_COUNT};

    // 输出：write、toggle 改变电平，read 读到正在输出的电平
    assert(hal::gpio::read(OUTPUT_PIN) == hal::gpio::Level::LOW);
    assert(hal::gpio::write(OUTPUT_PIN, hal::gpio::Level::HIGH));
    assert(hal::gpio::read(OUTPUT_PIN) == hal::gpio::Level::HIGH);
    assert(hal::gpio::toggle(OUTPUT_PIN));
    assert(mock::gpio::level(0U) == hal::gpio::Level::LOW);
    assert(mock::gpio::write_count(0U) == 2U);

    // 只能输入的引脚：write、toggle 返回 false，电平由外部决定
    mock::gpio::set_capabilities(1U, false, false);
    assert(!hal::gpio::write(input, hal::gpio::Level::HIGH));
    assert(!hal::gpio::toggle(input));
    mock::gpio::set_level(1U, hal::gpio::Level::HIGH);
    assert(hal::gpio::read(input) == hal::gpio::Level::HIGH);

    // 外部中断：没有中断线的引脚登记失败；登记后每次触发调用一次回调；传 nullptr 取消
    Counter counter;
    assert(!hal::gpio::set_interrupt(input, count, &counter));
    const hal::gpio::Pin interrupt_pin{2U};
    assert(!mock::gpio::trigger_interrupt(2U));
    assert(hal::gpio::set_interrupt(interrupt_pin, count, &counter));
    assert(mock::gpio::trigger_interrupt(2U));
    assert(mock::gpio::trigger_interrupt(2U));
    assert(counter.calls == 2U);
    assert(hal::gpio::set_interrupt(interrupt_pin, nullptr, nullptr));
    assert(!mock::gpio::trigger_interrupt(2U));
    assert(counter.calls == 2U);

    // 无效编号：读到 LOW，其余失败
    assert(hal::gpio::read(invalid) == hal::gpio::Level::LOW);
    assert(!hal::gpio::write(invalid, hal::gpio::Level::HIGH));
    assert(!hal::gpio::set_interrupt(invalid, count, &counter));
}

void test_pwm()
{
    mock::pwm::reset();
    const hal::pwm::Channel channel{3U};
    assert(hal::pwm::is_ready(channel));
    assert(hal::pwm::set(channel, 1000U, 250U) == hal::pwm::Result::COMPLETED);
    mock::pwm::Output output = mock::pwm::output(3U);
    assert(output.frequency_hz == 1000U && output.duty_permille == 250U && output.set_count == 1U);

    // off()：占空比归零，频率不变
    assert(hal::pwm::off(channel) == hal::pwm::Result::COMPLETED);
    output = mock::pwm::output(3U);
    assert(output.frequency_hz == 1000U && output.duty_permille == 0U && output.set_count == 2U);

    // 参数检查先于就绪检查
    assert(hal::pwm::set(channel, 0U, 100U) == hal::pwm::Result::INVALID_ARGUMENT);
    assert(hal::pwm::set(channel, 1000U, hal::pwm::MAX_DUTY_PERMILLE + 1U) == hal::pwm::Result::INVALID_ARGUMENT);
    assert(hal::pwm::set(channel, 1000U, hal::pwm::MAX_DUTY_PERMILLE) == hal::pwm::Result::COMPLETED);
    mock::pwm::set_ready(3U, false);
    assert(!hal::pwm::is_ready(channel));
    assert(hal::pwm::set(channel, 1000U, 100U) == hal::pwm::Result::NOT_READY);
    assert(hal::pwm::off(channel) == hal::pwm::Result::NOT_READY);

    const hal::pwm::Channel invalid{mock::pwm::CHANNEL_COUNT};
    assert(!hal::pwm::is_ready(invalid));
    assert(hal::pwm::set(invalid, 1000U, 100U) == hal::pwm::Result::INVALID_ARGUMENT);
    assert(hal::pwm::off(invalid) == hal::pwm::Result::INVALID_ARGUMENT);
}

} // namespace

int main()
{
    test_gpio();
    test_pwm();
    return 0;
}

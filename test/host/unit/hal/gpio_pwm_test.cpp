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

// pwm 句柄是一个字节、可以常量初始化，驱动按值保存
static_assert(sizeof(hal::pwm::Channel) == 1U);

void test_gpio()
{
    mock::gpio::Pin output_pin;
    mock::gpio::Pin input_pin;
    mock::gpio::Pin interrupt_pin;
    // 驱动经接口调用：下面都通过 hal::gpio::Pin 的引用
    hal::gpio::Pin &output = output_pin;
    hal::gpio::Pin &input = input_pin;
    hal::gpio::Pin &interrupt = interrupt_pin;

    // 输出：write、toggle 改变电平，read 读到正在输出的电平
    assert(output.read() == hal::gpio::Level::LOW);
    assert(output.write(hal::gpio::Level::HIGH));
    assert(output.read() == hal::gpio::Level::HIGH);
    assert(output.toggle());
    assert(output_pin.level() == hal::gpio::Level::LOW);
    assert(output_pin.write_count() == 2U);

    // 只能输入的引脚：write、toggle 返回 false，电平由外部决定
    input_pin.set_capabilities(false, false);
    assert(!input.write(hal::gpio::Level::HIGH));
    assert(!input.toggle());
    input_pin.set_level(hal::gpio::Level::HIGH);
    assert(input.read() == hal::gpio::Level::HIGH);

    // 外部中断：没有中断线的引脚登记失败；登记后每次触发调用一次回调；传 nullptr 取消
    Counter counter;
    assert(!input.set_interrupt(count, &counter));
    assert(!interrupt_pin.trigger_interrupt());
    assert(interrupt.set_interrupt(count, &counter));
    assert(interrupt_pin.trigger_interrupt());
    assert(interrupt_pin.trigger_interrupt());
    assert(counter.calls == 2U);
    assert(interrupt.set_interrupt(nullptr, nullptr));
    assert(!interrupt_pin.trigger_interrupt());
    assert(counter.calls == 2U);

    // 替身之间不共享状态
    assert(input_pin.write_count() == 0U && interrupt_pin.level() == hal::gpio::Level::LOW);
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

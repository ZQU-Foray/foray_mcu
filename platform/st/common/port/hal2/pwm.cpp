// hal::pwm 的 HAL2 共用实现（port::pwm::Channel）。通道表是 board_map.hpp 的 PWM_CHANNELS。
// 生成代码把预分频配成 1 MHz 计数；init_pwm() 按实际时钟核对，不对就拒绝启动。
#include "hal/pwm.hpp"

#include "board.hpp"
#include "board_map.hpp"
#include "port.hpp"

#include <cstddef>
#include <cstdint>

namespace
{

using port::map::PWM_CHANNELS;

constexpr std::uint32_t COUNTER_FREQUENCY_HZ{1000000U};
constexpr std::uint32_t MAX_PERIOD_COUNTS{65536U}; // 按 16 位定时器算
constexpr std::uint32_t MIN_PERIOD_COUNTS{2U};
static_assert(COUNTER_FREQUENCY_HZ / MAX_PERIOD_COUNTS + 1U == board::PWM_MIN_FREQUENCY_HZ);
static_assert(COUNTER_FREQUENCY_HZ / MIN_PERIOD_COUNTS == board::PWM_MAX_FREQUENCY_HZ);

bool g_ready{false};

bool set_compare(const port::map::PwmChannel &channel, std::uint32_t counts) noexcept
{
    return HAL_TIM_OC_SetCompareUnitPulse(channel.timer(), channel.compare_unit, counts) == HAL_OK;
}

} // namespace

bool port::init_pwm() noexcept
{
    g_ready = false;
    for (const map::PwmChannel &channel : PWM_CHANNELS)
    {
        const hal_tim_handle_t *const timer = channel.timer();
        if (HAL_TIM_GetState(timer) != HAL_TIM_STATE_IDLE ||
            HAL_TIM_GetClockFreq(timer) / (HAL_TIM_GetPrescaler(timer) + 1U) != COUNTER_FREQUENCY_HZ)
        {
            return false;
        }
    }

    for (std::size_t started = 0U; started < PWM_CHANNELS.size(); ++started)
    {
        const map::PwmChannel &channel = PWM_CHANNELS[started];
        if (!set_compare(channel, 0U) || HAL_TIM_OC_StartChannel(channel.timer(), channel.channel) != HAL_OK ||
            HAL_TIM_Start(channel.timer()) != HAL_OK)
        {
            for (std::size_t index = 0U; index <= started; ++index)
            {
                (void)HAL_TIM_OC_StopChannel(PWM_CHANNELS[index].timer(), PWM_CHANNELS[index].channel);
                (void)HAL_TIM_Stop(PWM_CHANNELS[index].timer());
            }
            return false;
        }
    }
    g_ready = true;
    return true;
}

namespace port::pwm
{

using hal::pwm::MAX_DUTY_PERMILLE;
using hal::pwm::Result;

bool Channel::is_ready() const noexcept
{
    return g_ready && index_ < PWM_CHANNELS.size();
}

Result Channel::set(std::uint32_t frequency_hz, std::uint16_t duty_permille) noexcept
{
    if (index_ >= PWM_CHANNELS.size() || frequency_hz == 0U || duty_permille > MAX_DUTY_PERMILLE)
    {
        return Result::INVALID_ARGUMENT;
    }
    if (!g_ready)
    {
        return Result::NOT_READY;
    }

    // 四舍五入到整数个计数
    const std::uint32_t period_counts = (COUNTER_FREQUENCY_HZ + frequency_hz / 2U) / frequency_hz;
    if (period_counts < MIN_PERIOD_COUNTS || period_counts > MAX_PERIOD_COUNTS)
    {
        return Result::INVALID_ARGUMENT;
    }
    const std::uint32_t compare_counts =
        (period_counts * duty_permille + MAX_DUTY_PERMILLE / 2U) / static_cast<std::uint32_t>(MAX_DUTY_PERMILLE);

    // 先把比较值清零再改周期，避免新旧周期交替时出现一个过长的脉冲
    const map::PwmChannel &channel = PWM_CHANNELS[index_];
    const bool done = set_compare(channel, 0U) && HAL_TIM_SetPeriod(channel.timer(), period_counts - 1U) == HAL_OK &&
                      HAL_TIM_SetCounter(channel.timer(), 0U) == HAL_OK && set_compare(channel, compare_counts);
    return done ? Result::COMPLETED : Result::ERROR;
}

Result Channel::off() noexcept
{
    if (index_ >= PWM_CHANNELS.size())
    {
        return Result::INVALID_ARGUMENT;
    }
    if (!g_ready)
    {
        return Result::NOT_READY;
    }
    return set_compare(PWM_CHANNELS[index_], 0U) ? Result::COMPLETED : Result::ERROR;
}

} // namespace port::pwm

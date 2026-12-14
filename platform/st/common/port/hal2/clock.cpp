// hal::os 时基的 HAL2 共用实现。用哪个定时器由 board_map.hpp 给出：32 位、1 MHz 自由计数、不开中断，
// 计数值就是当前时刻（µs），回绕周期正好是 2^32 µs，与契约一致。
#include "hal/os/clock.hpp"

#include "board_map.hpp"
#include "port.hpp"

#include <cstdint>

namespace hal::os
{

Microseconds now_us() noexcept
{
    // 32 位寄存器，一次读取就是原子的；任务与中断里都能调用，不进临界区
    return port::map::time_base()->CNT;
}

} // namespace hal::os

bool port::start_clock() noexcept
{
    constexpr std::uint32_t COUNTER_FREQUENCY_HZ{1000000U};
    hal_tim_handle_t *const timer = map::time_base_handle();
    if (HAL_TIM_GetClockFreq(timer) / (HAL_TIM_GetPrescaler(timer) + 1U) != COUNTER_FREQUENCY_HZ ||
        HAL_TIM_GetPeriod(timer) != UINT32_MAX)
    {
        return false;
    }
    // 断点恢复后不会因为时基跳了一大截而集体超时
    map::freeze_time_base();
    return HAL_TIM_Start(timer) == HAL_OK;
}

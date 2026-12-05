#ifndef PLATFORM_OS_FREERTOS_FREERTOS_OS_HPP
#define PLATFORM_OS_FREERTOS_FREERTOS_OS_HPP

#include "hal/os/clock.hpp"

#include "FreeRTOS.h"
#include "task.h"

#include <cstdint>

// platform/os/freertos 的共用小函数（私有头，include 路径是 platform/os）。
// 这里的函数只在调用 RTOS API 的上下文里有意义：任务与框架中断。
// 板级钩子（是否在临界区内、打开框架中断）在 platform/os/os_port.hpp。

namespace freertos_os
{

/** RTOS 节拍的整数微秒数。 */
inline constexpr hal::os::Microseconds MICROSECONDS_PER_TICK{hal::os::MICROSECONDS_PER_SECOND / configTICK_RATE_HZ};
static_assert(hal::os::MICROSECONDS_PER_SECOND % configTICK_RATE_HZ == 0U, "RTOS 节拍必须是整数微秒");
// 节拍是 32 位：PeriodicSleep 与超时换算在 std::uint32_t 与 TickType_t 之间来回转
static_assert(sizeof(TickType_t) == sizeof(std::uint32_t), "TickType_t 要是 32 位");

/** 现在是否在中断里。 */
inline bool in_interrupt() noexcept
{
    return xPortIsInsideInterrupt() != pdFALSE;
}

/**
 * @brief 把还要等的微秒换成 RTOS 节拍。
 * @note NO_WAIT → 0，WAIT_FOREVER → portMAX_DELAY。
 *       其他向上取整再加 1：RTOS 的 n 个节拍从下一个节拍中断算起，第一个是不足一个节拍的零头，
 *       实际等待在 n−1 到 n 个节拍之间；加 1 才能保证"实际等待不少于给的时长"。
 *       只用来给阻塞的 RTOS API 当参数，调用方不要再按 µs 核对（Signal 是例外，它自己核对）。
 */
inline TickType_t to_ticks(hal::os::Microseconds timeout) noexcept
{
    if (timeout == hal::os::NO_WAIT)
    {
        return 0U;
    }
    if (timeout == hal::os::WAIT_FOREVER)
    {
        return portMAX_DELAY;
    }
    const hal::os::Microseconds whole = timeout / MICROSECONDS_PER_TICK;
    const hal::os::Microseconds remainder = timeout % MICROSECONDS_PER_TICK;
    return static_cast<TickType_t>(whole + ((remainder != 0U) ? 1U : 0U) + 1U);
}

} // namespace freertos_os

#endif // PLATFORM_OS_FREERTOS_FREERTOS_OS_HPP

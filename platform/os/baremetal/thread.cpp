// hal::os 的线程、周期睡眠与主循环钩子的裸机实现。
//
// 裸机没有内核：不能建线程，Thread 一律拒绝；由任务运行器的主循环按任务表轮询，
// 所以 PeriodicSleep 与 sleep_for 用忙等（推进软件定时器，见 timer.cpp 的 idle()）。
// 进入主循环前 begin_main_loop() 调板级钩子打开框架中断：内核启动前的临界区把它们屏蔽掉了。
#include "hal/os/thread.hpp"
#include "os_port.hpp"

#include <cstdint>

namespace hal::os
{

bool threads_supported() noexcept
{
    return false;
}

bool Thread::start(const char *name,
                   ThreadEntry entry,
                   void *argument,
                   Priority priority,
                   StackWord *stack,
                   std::uint32_t stack_words) noexcept
{
    // 裸机没有线程：参数都不看，一律拒绝
    static_cast<void>(name);
    static_cast<void>(entry);
    static_cast<void>(argument);
    static_cast<void>(priority);
    static_cast<void>(stack);
    static_cast<void>(stack_words);
    return false;
}

std::uint32_t Thread::stack_free_words() const noexcept
{
    return 0U; // 没有线程，也没有栈水位可采
}

bool PeriodicSleep::start(Microseconds period) noexcept
{
    if (period == 0U)
    {
        return false;
    }
    last_wake_ = now_us();
    period_ = period;
    return true;
}

bool PeriodicSleep::sleep() noexcept
{
    // 周期点按周期累加：错过的周期点不睡、照常前进，与 FreeRTOS 的 xTaskDelayUntil 同语义
    last_wake_ += period_;
    if (static_cast<std::int32_t>(now_us() - last_wake_) >= 0)
    {
        return false;
    }
    while (static_cast<std::int32_t>(now_us() - last_wake_) < 0)
    {
        idle();
    }
    return true;
}

void sleep_for(Microseconds duration) noexcept
{
    const Microseconds start = now_us();
    while (elapsed_us(start) < duration)
    {
        idle();
    }
}

void begin_main_loop() noexcept
{
    port::os::unmask_framework_interrupts();
}

} // namespace hal::os

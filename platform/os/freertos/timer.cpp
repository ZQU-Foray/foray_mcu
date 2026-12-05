// hal::os::Timer 在 RTOS 板上的实现。
//
// 用 RTOS 的软件定时器（xTimerCreateStatic）：回调在定时器任务里执行，它的优先级低于全部框架任务。
// 定时器的周期与启停都经定时器命令队列，所以 start()/stop() 只在任务里调用；
// 命令队列满时 RTOS 返回失败，这里照实返回 false。
#include "hal/os/timer.hpp"

#include "FreeRTOS.h"
#include "freertos_os.hpp"
#include "os_port.hpp"
#include "timers.h"

#include <new>

namespace
{

static_assert(sizeof(StaticTimer_t) <= hal::os::TIMER_STORAGE_BYTES, "Timer 的预留存储放不下定时器控制块");
static_assert(alignof(StaticTimer_t) <= 8U, "Timer 的预留存储对齐不到定时器控制块的要求");

} // namespace

namespace hal::os
{

bool Timer::init(TimerCallback callback, void *context) noexcept
{
    if (handle_ != nullptr || callback == nullptr)
    {
        return false;
    }
    callback_ = callback;
    context_ = context;
    // RTOS 的回调只拿到定时器句柄：用定时器的 ID 找回本对象，再转给契约的回调
    const auto trampoline = [](TimerHandle_t timer)
    {
        auto *const self = static_cast<Timer *>(pvTimerGetTimerID(timer));
        self->callback_(self->context_);
    };
    // 周期先给 1 个节拍，start() 再改；一次性定时器启动时也要先设成有效周期
    handle_ = xTimerCreateStatic("hal_os",
                                 static_cast<TickType_t>(1U),
                                 pdFALSE,
                                 this,
                                 trampoline,
                                 reinterpret_cast<StaticTimer_t *>(storage_.data()));
    return handle_ != nullptr;
}

bool Timer::start(Microseconds period, bool periodic) noexcept
{
    if (handle_ == nullptr || period == 0U || (period % freertos_os::MICROSECONDS_PER_TICK) != 0U)
    {
        return false;
    }
    configASSERT(!freertos_os::in_interrupt());
    configASSERT(!port::os::critical_section_active());
    const TickType_t ticks = static_cast<TickType_t>(period / freertos_os::MICROSECONDS_PER_TICK);
    vTimerSetReloadMode(static_cast<TimerHandle_t>(handle_), periodic ? pdTRUE : pdFALSE);
    // xTimerChangePeriod 顺带启动定时器；命令队列满时返回 pdFAIL
    return xTimerChangePeriod(static_cast<TimerHandle_t>(handle_), ticks, 0U) == pdPASS;
}

bool Timer::stop() noexcept
{
    if (handle_ == nullptr)
    {
        return false;
    }
    configASSERT(!freertos_os::in_interrupt());
    configASSERT(!port::os::critical_section_active());
    return xTimerStop(static_cast<TimerHandle_t>(handle_), 0U) == pdPASS;
}

} // namespace hal::os

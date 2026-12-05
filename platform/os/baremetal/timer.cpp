// hal::os::Timer 与 hal::os::idle() 的裸机实现。
//
// 单线程上没有定时器任务：定时器挂在一张链表上，由主循环空闲时（idle()）按 now_us() 推进。
// - 链表只在 init() 时加节点，之后不摘（契约没有析构函数），所以定时器对象要活到进程结束；
// - 每到期一次先更新周期点与 active，再调回调：回调里可以 start()、stop() 自己；
// - 每次 idle() 每个定时器最多调一次，落后好几个周期的留到后面几次 idle() 补，免得一轮空闲变长。
#include "hal/os/critical_section.hpp"
#include "hal/os/thread.hpp"
#include "hal/os/timer.hpp"
#include "os_port.hpp"

#include <cstdint>
#include <new>

namespace
{

struct TimerState
{
    TimerState *next; // 链表里的下一个；只增不删
    hal::os::Microseconds deadline;
    hal::os::Microseconds period;
    hal::os::TimerCallback callback;
    void *context;
    bool periodic;
    bool active;
};

// 只在临界区内读写；置空后不再改动
TimerState *g_timer_head{nullptr};

} // namespace

static_assert(sizeof(TimerState) <= hal::os::TIMER_STORAGE_BYTES, "Timer 的预留存储放不下实现的状态");

namespace hal::os
{

void idle() noexcept
{
    // 一轮空闲只取一次时刻：本轮里各定时器看到的是同一个 now
    const Microseconds now = now_us();
    for (TimerState *timer = g_timer_head; timer != nullptr; timer = timer->next)
    {
        TimerCallback callback = nullptr;
        void *context = nullptr;
        {
            const CriticalSection critical_section;
            if (timer->active && static_cast<std::int32_t>(now - timer->deadline) >= 0)
            {
                // 先更新周期点与状态，再回调：回调里可以 start()、stop() 自己
                if (timer->periodic)
                {
                    timer->deadline += timer->period;
                }
                else
                {
                    timer->active = false;
                }
                callback = timer->callback;
                context = timer->context;
            }
        }
        if (callback != nullptr)
        {
            callback(context);
        }
    }
}

bool Timer::init(TimerCallback callback, void *context) noexcept
{
    if (handle_ != nullptr || callback == nullptr)
    {
        return false;
    }
    callback_ = callback;
    context_ = context;
    auto *state = new (storage_.data()) TimerState{};
    state->callback = callback;
    state->context = context;
    {
        const CriticalSection critical_section;
        state->next = g_timer_head;
        g_timer_head = state;
    }
    handle_ = this;
    return true;
}

bool Timer::start(Microseconds period, bool periodic) noexcept
{
    if (handle_ == nullptr || period == 0U)
    {
        return false;
    }
    if (port::os::critical_section_active())
    {
        __builtin_trap(); // 不能在 CriticalSection 内调用
    }
    const CriticalSection critical_section;
    auto *state = reinterpret_cast<TimerState *>(storage_.data());
    state->period = period;
    state->periodic = periodic;
    state->deadline = now_us() + period;
    state->active = true;
    return true;
}

bool Timer::stop() noexcept
{
    if (handle_ == nullptr)
    {
        return false;
    }
    if (port::os::critical_section_active())
    {
        __builtin_trap(); // 不能在 CriticalSection 内调用
    }
    const CriticalSection critical_section;
    auto *state = reinterpret_cast<TimerState *>(storage_.data());
    state->active = false;
    return true;
}

} // namespace hal::os

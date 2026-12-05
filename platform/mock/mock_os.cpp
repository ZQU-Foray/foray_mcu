#include "mock_os.hpp"

#include "hal/os/critical_section.hpp"
#include "hal/os/signal.hpp"
#include "mock_os_internal.hpp"

#include <cstdio>
#include <cstdlib>
#include <vector>

namespace mock::detail
{

std::recursive_mutex g_mutex;
std::condition_variable_any g_changed;

std::atomic<hal::os::Microseconds> g_now_us{0U}; // 锁内写；now_us() 不进临界区，所以用原子读
std::uint32_t g_critical_entry_count{0U};        // 锁内读写
std::uint32_t g_waiting_count{0U};               // 锁内读写
std::uint32_t g_begin_main_loop_count{0U};       // 锁内读写
std::uint32_t g_idle_count{0U};                  // 锁内读写
bool g_threads_supported{true};                  // 锁内读写
TimerState *g_timer_head{nullptr};               // 锁内读写

thread_local std::uint32_t g_critical_depth{0U}; // 调用线程的临界区嵌套深度
thread_local char g_waiter_token{0};             // 地址用作等待者标识，对应 FreeRTOS 的任务句柄

void fail(const char *message) noexcept
{
    std::fprintf(stderr, "platform_mock: %s\n", message);
    std::abort();
}

std::chrono::steady_clock::time_point guard_deadline() noexcept
{
    return std::chrono::steady_clock::now() + WAIT_GUARD;
}

void wait_for_change(std::unique_lock<std::recursive_mutex> &lock,
                     std::chrono::steady_clock::time_point guard,
                     const char *message) noexcept
{
    if (g_changed.wait_until(lock, guard) == std::cv_status::timeout)
    {
        fail(message);
    }
}

void sleep_until_us(std::unique_lock<std::recursive_mutex> &lock,
                    hal::os::Microseconds deadline,
                    const char *message) noexcept
{
    const std::chrono::steady_clock::time_point guard = guard_deadline();
    ++g_waiting_count;
    while (static_cast<std::int32_t>(g_now_us.load() - deadline) < 0)
    {
        wait_for_change(lock, guard, message);
    }
    --g_waiting_count;
}

void sleep_for_us(std::unique_lock<std::recursive_mutex> &lock,
                  hal::os::Microseconds start,
                  hal::os::Microseconds duration,
                  const char *message) noexcept
{
    const std::chrono::steady_clock::time_point guard = guard_deadline();
    ++g_waiting_count;
    while (g_now_us.load() - start < duration)
    {
        wait_for_change(lock, guard, message);
    }
    --g_waiting_count;
}

std::vector<DueTimer> set_now_locked(hal::os::Microseconds now)
{
    g_now_us.store(now);
    g_changed.notify_all();

    std::vector<DueTimer> due;
    for (TimerState *timer = g_timer_head; timer != nullptr; timer = timer->next)
    {
        while (timer->active && static_cast<std::int32_t>(now - timer->deadline) >= 0)
        {
            due.push_back(DueTimer{timer->callback, timer->context});
            if (timer->periodic)
            {
                timer->deadline += timer->period;
            }
            else
            {
                timer->active = false;
            }
        }
    }
    return due;
}

} // namespace mock::detail

namespace hal::os
{

Microseconds now_us() noexcept
{
    return mock::detail::g_now_us.load();
}

// 与真实平台的"保存并屏蔽、析构时恢复"一致：保存的是进入前的嵌套深度，析构时原样恢复。
CriticalSection::CriticalSection() noexcept : saved_state_{0U}
{
    mock::detail::g_mutex.lock();
    saved_state_ = mock::detail::g_critical_depth;
    ++mock::detail::g_critical_depth;
    ++mock::detail::g_critical_entry_count;
}

CriticalSection::~CriticalSection()
{
    mock::detail::g_critical_depth = saved_state_;
    mock::detail::g_mutex.unlock();
}

void Signal::notify() noexcept
{
    if (mock::detail::g_critical_depth != 0U)
    {
        mock::detail::fail("Signal::notify() 不能在 CriticalSection 内调用");
    }
    const std::lock_guard<std::recursive_mutex> lock{mock::detail::g_mutex};
    pending_ = true;
    mock::detail::g_changed.notify_all();
}

bool Signal::wait(Microseconds timeout) noexcept
{
    using mock::detail::g_critical_depth;
    // 先查嵌套深度再上锁：在临界区内上锁会成功（递归锁），条件变量等待时却放不开外层的锁
    if (g_critical_depth != 0U)
    {
        mock::detail::fail("Signal::wait() 不能在 CriticalSection 内调用");
    }
    std::unique_lock<std::recursive_mutex> lock{mock::detail::g_mutex};
    if (waiter_ != nullptr)
    {
        mock::detail::fail("两个线程同时等同一个 Signal");
    }
    waiter_ = &mock::detail::g_waiter_token;
    ++mock::detail::g_waiting_count;

    const Microseconds start = mock::detail::g_now_us.load();
    const std::chrono::steady_clock::time_point guard = mock::detail::guard_deadline();
    bool notified = false;
    for (;;)
    {
        if (pending_)
        {
            pending_ = false;
            notified = true;
            break;
        }
        if (timeout != WAIT_FOREVER && has_elapsed(start, timeout, mock::detail::g_now_us.load()))
        {
            break;
        }
        if (mock::detail::g_changed.wait_until(lock, guard) == std::cv_status::timeout)
        {
            mock::detail::fail("Signal::wait() 等了 10 s 真实时间仍未被叫醒：测试漏了 notify() 或推进时间");
        }
    }

    --mock::detail::g_waiting_count;
    waiter_ = nullptr;
    return notified;
}

} // namespace hal::os

namespace mock
{

void reset() noexcept
{
    const std::lock_guard<std::recursive_mutex> lock{detail::g_mutex};
    if (detail::g_critical_depth != 0U || detail::g_waiting_count != 0U)
    {
        detail::fail("reset() 时还有线程在临界区内或在等待");
    }
    // 时间回到 0；链表上还挂着的定时器不管（测试函数返回前要自己 stop()）
    detail::g_now_us.store(0U);
    detail::g_changed.notify_all();
    detail::g_critical_entry_count = 0U;
    detail::g_begin_main_loop_count = 0U;
    detail::g_idle_count = 0U;
    detail::g_threads_supported = true;
}

void set_now_us(hal::os::Microseconds now) noexcept
{
    std::vector<detail::DueTimer> due;
    {
        const std::lock_guard<std::recursive_mutex> lock{detail::g_mutex};
        due = detail::set_now_locked(now);
    }
    for (const detail::DueTimer &timer : due)
    {
        timer.callback(timer.context);
    }
}

void advance_us(hal::os::Microseconds delta) noexcept
{
    std::vector<detail::DueTimer> due;
    {
        const std::lock_guard<std::recursive_mutex> lock{detail::g_mutex};
        due = detail::set_now_locked(detail::g_now_us.load() + delta);
    }
    for (const detail::DueTimer &timer : due)
    {
        timer.callback(timer.context);
    }
}

std::uint32_t critical_depth() noexcept
{
    return detail::g_critical_depth;
}

std::uint32_t critical_entry_count() noexcept
{
    const std::lock_guard<std::recursive_mutex> lock{detail::g_mutex};
    return detail::g_critical_entry_count;
}

std::uint32_t waiting_count() noexcept
{
    const std::lock_guard<std::recursive_mutex> lock{detail::g_mutex};
    return detail::g_waiting_count;
}

void set_threads_supported(bool supported) noexcept
{
    const std::lock_guard<std::recursive_mutex> lock{detail::g_mutex};
    detail::g_threads_supported = supported;
}

std::uint32_t begin_main_loop_count() noexcept
{
    const std::lock_guard<std::recursive_mutex> lock{detail::g_mutex};
    return detail::g_begin_main_loop_count;
}

std::uint32_t idle_count() noexcept
{
    const std::lock_guard<std::recursive_mutex> lock{detail::g_mutex};
    return detail::g_idle_count;
}

} // namespace mock

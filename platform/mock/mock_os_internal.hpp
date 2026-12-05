#ifndef PLATFORM_MOCK_MOCK_OS_INTERNAL_HPP
#define PLATFORM_MOCK_MOCK_OS_INTERNAL_HPP

#include "hal/os/clock.hpp"
#include "hal/os/timer.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <vector>

// platform_mock 的 OS 替身共用状态（mock 私有，只有 mock_os.cpp 与 mock_os_objects.cpp 用）。
//
// - 一把递归锁 g_mutex 既是"临界区"，也保护全部 OS 对象的状态；任何可能阻塞的等待都在 g_changed 上，
//   别的线程改动状态或推进时间时广播；
// - 时间只认 g_now_us，由测试推进；now_us() 不进临界区，用原子读；
// - 每个线程的临界区嵌套深度与等待者标识是 thread_local；
// - 阻塞超过 WAIT_GUARD 的真实时间仍没被叫醒，打印原因并 abort()，避免测试挂起；
// - 定时器的回调在推进时间的线程里执行：先在锁内收集到期的，放锁后逐个回调。

namespace mock::detail
{

/** 等待超过这么久的真实时间仍没被叫醒，认为测试漏了叫醒或推进时间。 */
inline constexpr std::chrono::seconds WAIT_GUARD{10};

extern std::recursive_mutex g_mutex;
extern std::condition_variable_any g_changed;

/** 当前时刻（µs）：锁内写，now_us() 用原子读。 */
extern std::atomic<hal::os::Microseconds> g_now_us;
/** reset() 之后所有线程进入临界区的总次数：锁内读写。 */
extern std::uint32_t g_critical_entry_count;
/** 正在阻塞等待的线程数：锁内读写。 */
extern std::uint32_t g_waiting_count;
/** begin_main_loop() 被调用的次数：锁内读写。 */
extern std::uint32_t g_begin_main_loop_count;
/** idle() 被调用的次数：锁内读写。 */
extern std::uint32_t g_idle_count;

/** 调用线程的临界区嵌套深度。 */
extern thread_local std::uint32_t g_critical_depth;
/** 地址用作等待者标识，对应 FreeRTOS 的任务句柄。 */
extern thread_local char g_waiter_token;

/** threads_supported() 的返回值：锁内读写，mock::set_threads_supported() 改它。 */
extern bool g_threads_supported;

/** 打印原因并 abort()：与 Signal 的误用检查一致，测试按输出判定。 */
[[noreturn]] void fail(const char *message) noexcept;

/** 一次阻塞等待的超时时刻（真实时间），整个等待循环共用一个。 */
[[nodiscard]] std::chrono::steady_clock::time_point guard_deadline() noexcept;

/** 在 g_changed 上等到被叫醒；到 guard 还没醒就 fail(message)。调用方持有 lock。 */
void wait_for_change(std::unique_lock<std::recursive_mutex> &lock,
                     std::chrono::steady_clock::time_point guard,
                     const char *message) noexcept;

/**
 * @brief 在锁内反复等待，直到 predicate 为真（返回 true）或按 mock 时间超时（返回 false）。
 * @param start 开始等待的时刻（µs）；超时按 timeout 从它算起。
 * @param timeout NO_WAIT 只检查一次条件；WAIT_FOREVER 一直等。
 * @note 等待期间计进 g_waiting_count，测试才能用 wait_for_sleepers() 确认已经睡下。predicate 在锁内调用。
 */
template <typename Predicate>
[[nodiscard]] bool wait_until(std::unique_lock<std::recursive_mutex> &lock,
                              Predicate predicate,
                              hal::os::Microseconds start,
                              hal::os::Microseconds timeout,
                              const char *message) noexcept
{
    if (predicate())
    {
        return true;
    }
    if (timeout == hal::os::NO_WAIT)
    {
        return false;
    }
    const std::chrono::steady_clock::time_point guard = guard_deadline();
    bool waiting = false;
    for (;;)
    {
        if (!waiting)
        {
            ++g_waiting_count;
            waiting = true;
        }
        wait_for_change(lock, guard, message);
        if (predicate())
        {
            --g_waiting_count;
            return true;
        }
        if (timeout != hal::os::WAIT_FOREVER && g_now_us.load() - start >= timeout)
        {
            --g_waiting_count;
            return false;
        }
    }
}

/** 睡到 mock 时间不早于 deadline（µs）；等待期间计进 g_waiting_count。 */
void sleep_until_us(std::unique_lock<std::recursive_mutex> &lock,
                    hal::os::Microseconds deadline,
                    const char *message) noexcept;

/** 睡到 mock 时间从 start 起过了 duration（µs）；等待期间计进 g_waiting_count。 */
void sleep_for_us(std::unique_lock<std::recursive_mutex> &lock,
                  hal::os::Microseconds start,
                  hal::os::Microseconds duration,
                  const char *message) noexcept;

/** 一个定时器的状态：链表、周期点与回调。锁内读写，回调在锁外执行。 */
struct TimerState
{
    TimerState *next; // 链表里的下一个；init() 挂到表头
    hal::os::Microseconds deadline;
    hal::os::Microseconds period;
    hal::os::TimerCallback callback;
    void *context;
    bool periodic;
    bool active;
};

/** 定时器链表的表头：锁内读写。 */
extern TimerState *g_timer_head;

/** 到期的一次回调。 */
struct DueTimer
{
    hal::os::TimerCallback callback;
    void *context;
};

/**
 * @brief 把时间改成 now、叫醒等待者，并收集到期的定时器。
 * @note 只在锁内调用；周期定时器一次推进可能到期多次，按顺序每次都收集。回调由调用方放锁后逐个执行。
 */
[[nodiscard]] std::vector<DueTimer> set_now_locked(hal::os::Microseconds now);

} // namespace mock::detail

#endif // PLATFORM_MOCK_MOCK_OS_INTERNAL_HPP

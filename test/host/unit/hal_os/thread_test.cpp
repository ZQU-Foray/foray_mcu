// hal::os::Thread、PeriodicSleep 与 sleep_for 的语义，用 platform_mock 的实现验证：
// 参数检查、入口在另一个线程里拿到参数、栈字数的报告、实现不支持线程时拒绝建线程；
// 周期睡眠的周期点累加与错过（不睡、周期点照常前进）、sleep_for 按测试推进的时间醒来。
#include "hal/os/thread.hpp"
#include "mock_os.hpp"

#include <atomic>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <thread>

namespace
{

using hal::os::MICROSECONDS_PER_MILLISECOND;
using hal::os::PeriodicSleep;
using hal::os::StackWord;
using hal::os::Thread;

// 构造函数是 constexpr：能定义 constexpr 对象，作全局对象时就是常量初始化
[[maybe_unused]] constexpr Thread CONSTANT_INITIALIZED{};
[[maybe_unused]] constexpr PeriodicSleep CONSTANT_INITIALIZED_SLEEP{};

std::atomic<int> g_argument_value{0};
std::atomic<bool> g_entry_ran{false};

// 线程栈要静态存储、8 字节对齐，线程活着时一直归它
alignas(8) StackWord g_stack[hal::os::MIN_STACK_WORDS]{};

void entry_capture(void *argument) noexcept
{
    g_argument_value.store(*static_cast<int *>(argument));
    g_entry_ran.store(true);
}

// 等到有 count 个线程在阻塞等待里睡下；5 s 真实时间内没等到就失败
void wait_for_sleepers(std::uint32_t count)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{5};
    while (mock::waiting_count() != count)
    {
        assert(std::chrono::steady_clock::now() < deadline);
        std::this_thread::yield();
    }
}

// 等到标志为真；5 s 真实时间内没等到就失败
void wait_until_true(const std::atomic<bool> &flag)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{5};
    while (!flag.load())
    {
        assert(std::chrono::steady_clock::now() < deadline);
        std::this_thread::yield();
    }
}

// 给等待者一段真实时间，让它有机会（错误地）返回
void let_waiter_run()
{
    std::this_thread::sleep_for(std::chrono::milliseconds{20});
}

void start_rejects_bad_arguments()
{
    mock::reset();
    Thread thread;
    int value = 1;

    assert(!thread.start("bad", nullptr, &value, 20U, g_stack, hal::os::MIN_STACK_WORDS));            // 入口为空
    assert(!thread.start("bad", entry_capture, &value, 20U, nullptr, hal::os::MIN_STACK_WORDS));      // 栈为空
    assert(!thread.start("bad", entry_capture, &value, 20U, g_stack, hal::os::MIN_STACK_WORDS - 1U)); // 栈太小
    assert(!thread.start("bad", entry_capture, &value, 0U, g_stack, hal::os::MIN_STACK_WORDS));       // 优先级太低
    assert(!thread.start("bad", entry_capture, &value, 32U, g_stack, hal::os::MIN_STACK_WORDS));      // 优先级太高
    assert(!thread.start("bad", entry_capture, &value, 20U, nullptr, hal::os::MIN_STACK_WORDS - 1U));

    // 参数不对的几次都没有把线程建起来：仍然可以正常 start
    assert(thread.stack_free_words() == 0U);
    assert(thread.start("ok", entry_capture, &value, hal::os::LOWEST_PRIORITY, g_stack, hal::os::MIN_STACK_WORDS));
    wait_until_true(g_entry_ran);
    assert(g_argument_value.load() == 1);
}

void thread_reports_stack_and_refuses_second_start()
{
    mock::reset();
    g_entry_ran.store(false);
    Thread thread;
    int value = 7;

    assert(thread.start("worker", entry_capture, &value, hal::os::HIGHEST_PRIORITY, g_stack, hal::os::MIN_STACK_WORDS));
    wait_until_true(g_entry_ran);
    assert(g_argument_value.load() == 7);
    // mock 不用那块栈，按 start() 时给的字数报告
    assert(thread.stack_free_words() == hal::os::MIN_STACK_WORDS);

    assert(!thread.start("again", entry_capture, &value, 20U, g_stack, hal::os::MIN_STACK_WORDS));

    // 线程已经结束，等待计数回到 0 才能 reset
    assert(mock::waiting_count() == 0U);
}

void threads_supported_switch()
{
    mock::reset();
    Thread thread;
    int value = 0;

    assert(hal::os::threads_supported());
    mock::set_threads_supported(false);
    assert(!hal::os::threads_supported());
    assert(!thread.start("none", entry_capture, &value, 20U, g_stack, hal::os::MIN_STACK_WORDS));
    assert(thread.stack_free_words() == 0U);

    mock::reset();
    assert(hal::os::threads_supported());
}

void periodic_sleep_follows_period_points()
{
    mock::reset();
    PeriodicSleep sleep;
    assert(!sleep.start(0U)); // 周期不能为 0
    assert(sleep.start(hal::os::MICROSECONDS_PER_MILLISECOND));

    // 睡到第一个周期点：主线程推进时间后返回 true
    std::atomic<bool> woke{false};
    std::thread sleeper{[&]() { woke.store(sleep.sleep()); }};
    wait_for_sleepers(1U);
    mock::advance_us(hal::os::MICROSECONDS_PER_MILLISECOND);
    sleeper.join();
    assert(woke.load());
    assert(hal::os::now_us() == hal::os::MICROSECONDS_PER_MILLISECOND);

    // 错过三个周期点：这三次都立即返回 false，周期点照常各前进一个
    mock::advance_us(3U * hal::os::MICROSECONDS_PER_MILLISECOND);
    assert(!sleep.sleep());
    assert(!sleep.sleep());
    assert(!sleep.sleep());

    // 第三次之后的那个周期点还没到：睡到它
    std::thread next_sleeper{[&]() { woke.store(sleep.sleep()); }};
    wait_for_sleepers(1U);
    mock::advance_us(hal::os::MICROSECONDS_PER_MILLISECOND);
    next_sleeper.join();
    assert(woke.load());
}

void sleep_for_wakes_at_duration()
{
    mock::reset();
    std::atomic<bool> done{false};
    std::thread sleeper{[&]()
                        {
                            hal::os::sleep_for(1000U);
                            done.store(true);
                        }};
    wait_for_sleepers(1U);

    mock::advance_us(999U); // 差 1 µs
    let_waiter_run();
    assert(!done.load());

    mock::advance_us(1U);
    sleeper.join();
    assert(done.load());
}

} // namespace

int main()
{
    start_rejects_bad_arguments();
    thread_reports_stack_and_refuses_second_start();
    threads_supported_switch();
    periodic_sleep_follows_period_points();
    sleep_for_wakes_at_duration();
    return 0;
}

// middleware_scheduler 的任务运行器（架构 v2 §3.5），用 platform_mock 的实现验证：
// 初始化与任务表的编译期检查、裸机路径（按优先级的轮询、周期点、错过补跑、topic 触发与超时、同一轮共用一个 now）、
// 有线程路径（每个任务一个线程、周期任务由 PeriodicSleep 驱动、栈水位的报告）。
//
// 有线程的用例单独一个进程（ctest scheduler_threads，按参数选场景）：mock 的线程永不返回，
// 结束时用 std::_Exit(0) 退出，否则正常返回会析构 mock 的全局锁与条件变量。
#include "hal/os/clock.hpp"
#include "middleware/scheduler/task_runner.hpp"
#include "middleware/topic/topic.hpp"
#include "mock_os.hpp"

#include <array>
#include <cassert>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <thread>

namespace
{

using hal::os::Microseconds;
using scheduler::TaskRunner;
using scheduler::TaskSpec;

// ---- topic 与发布者：test/ 不受规则 17 管，topic 直接在这里定义，每个场景一个 topic 互不干扰 ----

struct Event
{
    std::uint32_t sequence;
};

topic::Topic<Event> g_topic{"test.scheduler.topic"};
topic::Topic<Event> g_timeout_topic{"test.scheduler.timeout"};
topic::Topic<Event> g_full_topic{"test.scheduler.full"};
topic::Topic<Event> g_threads_topic{"test.scheduler.threads"};
topic::Publisher<Event> g_topic_publisher{};
topic::Publisher<Event> g_threads_publisher{};

// ---- 裸机：优先级 ----

std::array<std::uint32_t, 4> g_order{};
std::size_t g_order_count{0U};

void record(std::uint32_t who) noexcept
{
    if (g_order_count < g_order.size())
    {
        g_order[g_order_count] = who;
        ++g_order_count;
    }
}

void step_low(Microseconds now) noexcept
{
    static_cast<void>(now);
    record(20U);
}

void step_high(Microseconds now) noexcept
{
    static_cast<void>(now);
    record(28U);
}

void step_middle(Microseconds now) noexcept
{
    static_cast<void>(now);
    record(25U);
}

constexpr std::array<TaskSpec, 3> PRIORITY_TASKS{{
    {"low", 256U, 20U, scheduler::every_ms(1U), {step_low}},
    {"high", 256U, 28U, scheduler::every_ms(1U), {step_high}},
    {"middle", 256U, 25U, scheduler::every_ms(1U), {step_middle}},
}};
TaskRunner<PRIORITY_TASKS> g_priority_runner;
// 构造函数是 constexpr：能定义 constexpr 对象，组合根的 g_runner 就是常量初始化、在 .bss
[[maybe_unused]] constexpr TaskRunner<PRIORITY_TASKS> CONSTANT_INITIALIZED{};

// ---- 裸机：周期 ----

std::uint32_t g_period_runs{0U};

void step_count_period(Microseconds now) noexcept
{
    static_cast<void>(now);
    ++g_period_runs;
}

constexpr std::array<TaskSpec, 1> PERIOD_TASKS{{
    {"slow", 256U, 20U, scheduler::every_ms(2U), {step_count_period}},
}};
TaskRunner<PERIOD_TASKS> g_period_runner;

// ---- 裸机：错过补跑（step 第一次用了 5 ms，周期 1 ms） ----

bool g_take_time{true};
std::uint32_t g_overrun_runs{0U};

void step_take_time(Microseconds now) noexcept
{
    static_cast<void>(now);
    ++g_overrun_runs;
    if (g_take_time)
    {
        g_take_time = false;
        mock::advance_us(5000U); // 这一轮 step 用了 5 ms
    }
}

constexpr std::array<TaskSpec, 1> OVERRUN_TASKS{{
    {"fast", 256U, 20U, scheduler::every_ms(1U), {step_take_time}},
}};
TaskRunner<OVERRUN_TASKS> g_overrun_runner;

// ---- 裸机：topic ----

std::uint32_t g_topic_runs{0U};

void step_count_topic(Microseconds now) noexcept
{
    static_cast<void>(now);
    ++g_topic_runs;
}

constexpr std::array<TaskSpec, 1> TOPIC_TASKS{{
    {"topic", 256U, 20U, scheduler::on_topic(g_topic), {step_count_topic}},
}};
TaskRunner<TOPIC_TASKS> g_topic_runner;

// ---- 裸机：topic 超时 ----

std::uint32_t g_timeout_runs{0U};

void step_count_timeout(Microseconds now) noexcept
{
    static_cast<void>(now);
    ++g_timeout_runs;
}

constexpr std::array<TaskSpec, 1> TIMEOUT_TASKS{{
    {"timed", 256U, 20U, scheduler::on_topic(g_timeout_topic, 3U), {step_count_timeout}},
}};
TaskRunner<TIMEOUT_TASKS> g_timeout_runner;

// ---- 裸机：同一轮共用一个 now ----

Microseconds g_first_now{0U};
Microseconds g_second_now{0U};

void step_record_now_first(Microseconds now) noexcept
{
    g_first_now = now;
}

void step_record_now_second(Microseconds now) noexcept
{
    g_second_now = now;
}

constexpr std::array<TaskSpec, 1> NOW_TASKS{{
    {"now", 256U, 20U, scheduler::every_ms(1U), {step_record_now_first, step_record_now_second}},
}};
TaskRunner<NOW_TASKS> g_now_runner;

// ---- 初始化：topic 的等待槽占满 ----

std::array<hal::os::Signal, topic::WAIT_SLOTS> g_full_slots{};

constexpr std::array<TaskSpec, 1> FULL_TASKS{{
    {"locked", 256U, 20U, scheduler::on_topic(g_full_topic), {step_count_topic}},
}};
TaskRunner<FULL_TASKS> g_full_runner;

// ---- 初始化检查：周期任务，init() 只能调用一次，单独一个 runner ----

void step_noop(Microseconds now) noexcept
{
    static_cast<void>(now);
}

constexpr std::array<TaskSpec, 1> INIT_TASKS{{
    {"init", 256U, 20U, scheduler::every_ms(1U), {step_noop}},
}};
TaskRunner<INIT_TASKS> g_init_runner;

// ---- 有线程：一个 1 ms 周期任务、一个按 topic 触发的任务 ----

constexpr std::array<TaskSpec, 2> THREAD_TASKS{{
    {"periodic", 256U, 20U, scheduler::every_ms(1U), {step_noop}},
    {"topic", 256U, 21U, scheduler::on_topic(g_threads_topic), {step_noop}},
}};
TaskRunner<THREAD_TASKS> g_threads_runner;

// 等到条件为真；5 s 真实时间内没等到就失败
template <typename Predicate>
void wait_until(Predicate predicate)
{
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds{5};
    while (!predicate())
    {
        assert(std::chrono::steady_clock::now() < deadline);
        std::this_thread::yield();
    }
}

void init_checks()
{
    mock::reset();
    mock::set_threads_supported(false);

    // init() 之前 start() 返回 false；init() 两次，第二次返回 false
    assert(!g_init_runner.start());
    assert(g_init_runner.init());
    assert(!g_init_runner.init());

    // topic 的等待槽占满时 init() 返回 false
    for (hal::os::Signal &slot : g_full_slots)
    {
        assert(g_full_topic.add_waiter(slot));
    }
    assert(!g_full_runner.init());
}

void baremetal_priority_order()
{
    mock::reset();
    mock::set_threads_supported(false);
    assert(g_priority_runner.init());
    assert(g_priority_runner.start_loop(0U));

    // 三个周期任务在同一时刻都到期：按优先级 28、25、20 依次跑，第四次没有就绪的
    g_order_count = 0U;
    assert(g_priority_runner.run_ready(0U));
    assert(g_priority_runner.run_ready(0U));
    assert(g_priority_runner.run_ready(0U));
    assert(!g_priority_runner.run_ready(0U));

    assert(g_order_count == 3U);
    assert(g_order[0] == 28U);
    assert(g_order[1] == 25U);
    assert(g_order[2] == 20U);
    for (std::size_t index = 0U; index < PRIORITY_TASKS.size(); ++index)
    {
        assert(g_priority_runner.status(index).run_count.load() == 1U);
    }
}

void baremetal_period_points()
{
    mock::reset();
    mock::set_threads_supported(false);
    assert(g_period_runner.init());
    assert(g_period_runner.start_loop(0U));

    // 周期 2 ms：起点跑一轮，差 1 µs 不跑，到点再跑
    g_period_runs = 0U;
    assert(g_period_runner.run_ready(0U));
    assert(!g_period_runner.run_ready(1999U));
    assert(g_period_runner.run_ready(2000U));
    assert(g_period_runs == 2U);
    assert(g_period_runner.status(0U).run_count.load() == 2U);
}

void baremetal_catches_up_after_overrun()
{
    mock::reset();
    mock::set_threads_supported(false);
    g_take_time = true;
    g_overrun_runs = 0U;
    assert(g_overrun_runner.init());
    assert(g_overrun_runner.start_loop(0U));

    // 第一轮 step 把时间推进 5 ms：周期点 1 ms 已经过了，overrun_count 加 1
    assert(g_overrun_runner.run_ready(0U));
    assert(g_overrun_runner.status(0U).overrun_count.load() == 1U);

    // 后面每一轮都马上补跑（周期点照常前进），直到追上时间：一共 6 轮、5 次补跑
    while (g_overrun_runner.run_ready(5000U))
    {
        // 补跑
    }
    assert(g_overrun_runs == 6U);
    assert(g_overrun_runner.status(0U).overrun_count.load() == 5U);
    assert(!g_overrun_runner.run_ready(5000U));
}

void baremetal_topic_triggers()
{
    mock::reset();
    mock::set_threads_supported(false);
    assert(g_topic_runner.init());
    assert(g_topic_runner.start_loop(0U));

    // 没有发布时不跑
    g_topic_runs = 0U;
    assert(!g_topic_runner.run_ready(0U));

    // 发布一次跑一次
    g_topic_publisher.publish(Event{1U});
    assert(g_topic_runner.run_ready(0U));
    assert(g_topic_runs == 1U);

    // 发布三次合并成一轮
    g_topic_publisher.publish(Event{2U});
    g_topic_publisher.publish(Event{3U});
    g_topic_publisher.publish(Event{4U});
    assert(g_topic_runner.run_ready(0U));
    assert(g_topic_runs == 2U);
    assert(!g_topic_runner.run_ready(0U));
}

void baremetal_topic_timeout()
{
    mock::reset();
    mock::set_threads_supported(false);
    assert(g_timeout_runner.init());
    assert(g_timeout_runner.start_loop(0U));

    // 3 ms 没有发布也跑一轮，计入 timeout_count；差 1 µs 不跑
    g_timeout_runs = 0U;
    assert(!g_timeout_runner.run_ready(2999U));
    assert(g_timeout_runner.run_ready(3000U));
    assert(g_timeout_runs == 1U);
    assert(g_timeout_runner.status(0U).timeout_count.load() == 1U);
}

void baremetal_steps_share_one_now()
{
    mock::reset();
    mock::set_threads_supported(false);
    assert(g_now_runner.init());
    assert(g_now_runner.start_loop(0U));

    // 一轮里的两个 step 拿到同一个 now
    assert(g_now_runner.run_ready(1234U));
    assert(g_first_now == g_second_now);
}

void threads_scenario()
{
    mock::reset();
    mock::set_threads_supported(true);
    assert(g_threads_runner.init());
    assert(g_threads_runner.start());

    // 周期任务第一轮在起点就跑（先等它跑到起点，再推进时间：它的周期点从自己的 start() 算起）
    wait_until([]() { return g_threads_runner.status(0U).run_count.load() >= 1U; });
    // 推进 mock 时间 5 次各 1 ms：一共 6 轮
    for (int round = 0; round < 5; ++round)
    {
        mock::advance_us(1000U);
    }
    wait_until([]() { return g_threads_runner.status(0U).run_count.load() >= 6U; });
    assert(g_threads_runner.status(0U).run_count.load() == 6U);

    // topic 任务：发布一次跑一轮
    assert(g_threads_runner.status(1U).run_count.load() == 0U);
    g_threads_publisher.publish(Event{1U});
    wait_until([]() { return g_threads_runner.status(1U).run_count.load() == 1U; });

    // 栈水位：mock 的线程按 start() 时给的字数报告
    g_threads_runner.sample_stack_health(hal::os::now_us());
    assert(g_threads_runner.status(0U).stack_free_words.load() == 256U);
    assert(g_threads_runner.status(1U).stack_free_words.load() == 256U);

    // 任务线程永不返回：正常退出会析构 mock 的全局锁与条件变量
    std::_Exit(EXIT_SUCCESS);
}

} // namespace

int main(int argc, char **argv)
{
    if (argc == 2 && std::strcmp(argv[1], "threads") == 0)
    {
        g_topic_publisher = g_topic.claim_publisher();
        g_threads_publisher = g_threads_topic.claim_publisher();
        assert(g_topic_publisher);
        assert(g_threads_publisher);
        threads_scenario();
        return EXIT_SUCCESS; // 走不到：threads_scenario() 里 std::_Exit
    }
    if (argc != 1)
    {
        std::fprintf(stderr, "用法：%s [threads]\n", argv[0]);
        return 2;
    }
    g_topic_publisher = g_topic.claim_publisher();
    assert(g_topic_publisher);

    init_checks();
    baremetal_priority_order();
    baremetal_period_points();
    baremetal_catches_up_after_overrun();
    baremetal_topic_triggers();
    baremetal_topic_timeout();
    baremetal_steps_share_one_now();
    return EXIT_SUCCESS;
}

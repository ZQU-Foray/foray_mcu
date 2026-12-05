#ifndef MIDDLEWARE_SCHEDULER_TASK_RUNNER_HPP
#define MIDDLEWARE_SCHEDULER_TASK_RUNNER_HPP

#include "hal/os/clock.hpp"
#include "hal/os/signal.hpp"
#include "hal/os/thread.hpp"
#include "middleware/topic/topic.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>

// 任务运行器（架构 v2 §3.5）：按组合根的任务表运行任务，只经 hal/os 的契约碰 OS。
//
// - 两条路径，同一份任务表：有线程的实现（RTOS、宿主替身）每个任务建一个线程，start() 之后返回；
//   裸机实现没有线程，start() 在这里按任务表轮询，不返回（boot_init_rtos() 也就停在主循环里）。
// - 每个任务按顺序调用一组 step，step 是 void (*)(hal::os::Microseconds now)；同一轮的各 step 拿到同一个 now。
//   组合根用普通函数或不捕获的 lambda 调能力对象：void monitor_step(hal::os::Microseconds now) { g_monitor.step(now); }
// - 触发方式：every_ms(周期) 按周期运行；on_topic(topic) 在 topic 每次发布后运行一轮
//   （多次发布可能合并成一轮，step 用 update() 读最新值）；on_topic(topic, 超时) 另外在超过这么久没有发布时
//   也运行一轮（例如驱动的初始化要按时间推进）。
// - 栈、线程控制块与等待用的 Signal 都是本对象的成员（静态分配），不用堆。
// - 任务表作模板实参：scheduler::TaskRunner<TASKS> g_runner; 任务数、栈总字数与任务表的检查都在编译期完成。
// - 三个入口对应启动入口：init() 在 boot_init()，start() 在 boot_init_rtos()，sample_stack_health() 在 boot_run()。

namespace scheduler
{

/** 任务的一步：调用一个能力的 step(now)。 */
using Step = void (*)(hal::os::Microseconds now);

/** 每个任务最多的 step 数。 */
inline constexpr std::size_t MAX_STEPS{8U};

/** 栈高水位的采样周期。 */
inline constexpr hal::os::Microseconds STACK_SAMPLE_PERIOD_US{hal::os::MICROSECONDS_PER_SECOND};

/** 任务的触发方式，用 every_ms()、on_topic() 构造。 */
struct Trigger
{
    enum class Kind : std::uint8_t
    {
        PERIODIC,
        TOPIC
    };

    Kind kind;
    std::uint32_t period_ms;  // PERIODIC：周期（ms），不能为 0；TOPIC：超时（ms），0 表示不超时
    topic::TopicBase *source; // TOPIC：每次发布后运行一轮
};

/** 按周期运行：每 period_ms 跑一轮，错过的周期计入 TaskStatus::overrun_count。 */
[[nodiscard]] constexpr Trigger every_ms(std::uint32_t period_ms) noexcept
{
    return Trigger{Trigger::Kind::PERIODIC, period_ms, nullptr};
}

/**
 * @brief 按 topic 运行：topic 每次发布后运行一轮。占 topic 的一个等待槽。
 * @param timeout_ms 不为 0 时，超过这么久没有发布也运行一轮（计入 TaskStatus::timeout_count）。
 */
[[nodiscard]] constexpr Trigger on_topic(topic::TopicBase &source, std::uint32_t timeout_ms = 0U) noexcept
{
    return Trigger{Trigger::Kind::TOPIC, timeout_ms, &source};
}

/** 任务表的一行。任务表是组合根里的 constexpr std::array<TaskSpec, N>。 */
struct TaskSpec
{
    const char *name;                  // 任务名（字符串字面量）
    std::uint32_t stack_words;         // 栈大小，单位字（hal::os::StackWord）
    hal::os::Priority priority;        // 优先级，数字越大越高
    Trigger trigger;                   // 触发方式
    std::array<Step, MAX_STEPS> steps; // 按顺序调用；第一个 nullptr 之后的忽略
};

/** 任务表全部任务的栈字数之和。 */
template <std::size_t TaskCount>
[[nodiscard]] constexpr std::uint32_t total_stack_words(const std::array<TaskSpec, TaskCount> &tasks) noexcept
{
    std::uint32_t total = 0U;
    for (const TaskSpec &task : tasks)
    {
        total += task.stack_words;
    }
    return total;
}

/**
 * @brief 任务表按优先级从高到低排好序的下标（同优先级按表的顺序）。
 * @note 任务表是 constexpr 的，排序在编译期做完，运行期不再排：裸机路径每轮都要按这个顺序找就绪任务。
 */
template <std::size_t TaskCount>
[[nodiscard]] constexpr std::array<std::size_t, TaskCount>
by_priority(const std::array<TaskSpec, TaskCount> &tasks) noexcept
{
    std::array<std::size_t, TaskCount> order{};
    for (std::size_t index = 0U; index < TaskCount; ++index)
    {
        order[index] = index;
    }
    // 插入排序：稳定，同优先级的任务保持任务表里的顺序
    for (std::size_t index = 1U; index < TaskCount; ++index)
    {
        const std::size_t key = order[index];
        std::size_t position = index;
        while (position > 0U && tasks[order[position - 1U]].priority < tasks[key].priority)
        {
            order[position] = order[position - 1U];
            --position;
        }
        order[position] = key;
    }
    return order;
}

/**
 * @brief 每个任务的观测计数，调试器可读。每个字段只有一个写者（任务自己，或采样栈的默认任务），
 *        用"读一次、写一次"更新（规则 13）。
 */
struct TaskStatus
{
    std::atomic<std::uint32_t> run_count{0U};          // 已运行的轮数
    std::atomic<hal::os::Microseconds> max_run_us{0U}; // 单轮最长耗时（全部 step）
    std::atomic<std::uint32_t> overrun_count{0U};      // PERIODIC：错过周期的次数
    std::atomic<std::uint32_t> timeout_count{0U};      // TOPIC（带超时）：因超时而运行的轮数
    std::atomic<std::uint32_t> stack_free_words{0U};   // 最近一次采样的剩余栈（字），0 表示还没采样
};

// ---- 任务表的编译期检查：写错的任务表编译不过，不留到上电才发现 ----

template <std::size_t TaskCount>
[[nodiscard]] constexpr bool all_have_steps(const std::array<TaskSpec, TaskCount> &tasks) noexcept
{
    for (const TaskSpec &task : tasks)
    {
        if (task.name == nullptr || task.steps[0] == nullptr)
        {
            return false;
        }
    }
    return true;
}

template <std::size_t TaskCount>
[[nodiscard]] constexpr bool all_stacks_fit(const std::array<TaskSpec, TaskCount> &tasks) noexcept
{
    for (const TaskSpec &task : tasks)
    {
        if (task.stack_words < hal::os::MIN_STACK_WORDS)
        {
            return false;
        }
    }
    return true;
}

template <std::size_t TaskCount>
[[nodiscard]] constexpr bool all_priorities_valid(const std::array<TaskSpec, TaskCount> &tasks) noexcept
{
    for (const TaskSpec &task : tasks)
    {
        if (task.priority < hal::os::LOWEST_PRIORITY || task.priority > hal::os::HIGHEST_PRIORITY)
        {
            return false;
        }
    }
    return true;
}

template <std::size_t TaskCount>
[[nodiscard]] constexpr bool all_triggers_valid(const std::array<TaskSpec, TaskCount> &tasks) noexcept
{
    for (const TaskSpec &task : tasks)
    {
        // 周期是不是实现粒度的整数倍由实现在 PeriodicSleep::start 里检查，这里只查不为 0
        const bool valid = task.trigger.kind == Trigger::Kind::PERIODIC ? task.trigger.period_ms != 0U
                                                                        : task.trigger.source != nullptr;
        if (!valid)
        {
            return false;
        }
    }
    return true;
}

/**
 * @brief 按任务表 Tasks 创建并运行任务。
 * @tparam Tasks 组合根里的 constexpr std::array<TaskSpec, N>（静态存储）。任务数与栈总字数由它在编译期求出，
 *         任务表本身也在编译期检查。
 * @note 全部成员初值为零，作全局对象时放在 .bss，不占 Flash，也不依赖全局构造顺序。
 */
template <const auto &Tasks>
class TaskRunner final
{
    static constexpr std::size_t TASK_COUNT{Tasks.size()};
    static constexpr std::uint32_t STACK_WORDS{total_stack_words(Tasks)};
    static constexpr std::array<std::size_t, TASK_COUNT> BY_PRIORITY{by_priority(Tasks)};

    static_assert(TASK_COUNT > 0U, "任务表不能为空");
    static_assert(all_have_steps(Tasks), "每个任务要有名字，且至少有一个 step");
    static_assert(all_stacks_fit(Tasks), "任务栈不能小于 hal::os::MIN_STACK_WORDS");
    static_assert(all_priorities_valid(Tasks), "优先级要在 hal::os::LOWEST_PRIORITY 与 HIGHEST_PRIORITY 之间");
    static_assert(all_triggers_valid(Tasks), "周期不能为 0；按 topic 触发要给出 topic");

  public:
    constexpr TaskRunner() noexcept = default;

    TaskRunner(const TaskRunner &) = delete;
    TaskRunner &operator=(const TaskRunner &) = delete;
    TaskRunner(TaskRunner &&) = delete;
    TaskRunner &operator=(TaskRunner &&) = delete;
    ~TaskRunner() = default;

    /**
     * @brief 登记 topic 等待者。在 boot_init() 里调用，只能调用一次。
     * @return 某个 topic 的等待槽已满（topic::WAIT_SLOTS）时返回 false。
     */
    [[nodiscard]] bool init() noexcept
    {
        if (initialized_)
        {
            return false;
        }
        std::uint32_t offset = 0U;
        for (std::size_t index = 0U; index < TASK_COUNT; ++index)
        {
            const TaskSpec &task = Tasks[index];
            if (task.trigger.kind == Trigger::Kind::TOPIC && !task.trigger.source->add_waiter(signals_[index]))
            {
                return false;
            }
            stack_offsets_[index] = offset;
            offset += task.stack_words;
            contexts_[index] = Context{this, index};
        }
        initialized_ = true;
        return true;
    }

    /**
     * @brief 创建全部任务，或在裸机上进入主循环。在 boot_init_rtos() 里调用，先调用过 init()。
     * @return 有线程的实现上：全部任务都建起来返回 true，任何一个失败返回 false。
     *         裸机上不返回：先 start_loop()，再反复 run_ready()/idle()。
     */
    [[nodiscard]] bool start() noexcept
    {
        if (!initialized_ || started_)
        {
            return false;
        }
        if (!hal::os::threads_supported())
        {
            if (!start_loop(hal::os::now_us()))
            {
                return false;
            }
            hal::os::begin_main_loop();
            for (;;)
            {
                if (!run_ready(hal::os::now_us()))
                {
                    hal::os::idle();
                }
            }
        }
        // 周期任务的周期在真建线程之前先试一遍：不是实现粒度的整数倍就整个失败，不建任何线程
        for (const TaskSpec &task : Tasks)
        {
            if (task.trigger.kind == Trigger::Kind::PERIODIC)
            {
                hal::os::PeriodicSleep probe;
                if (!probe.start(task.trigger.period_ms * hal::os::MICROSECONDS_PER_MILLISECOND))
                {
                    return false;
                }
            }
        }
        for (std::size_t index = 0U; index < TASK_COUNT; ++index)
        {
            const TaskSpec &task = Tasks[index];
            if (!threads_[index].start(task.name,
                                       entry,
                                       &contexts_[index],
                                       task.priority,
                                       &stacks_[stack_offsets_[index]],
                                       task.stack_words))
            {
                return false;
            }
        }
        started_ = true;
        return true;
    }

    /**
     * @brief 裸机路径的第一步：记下各任务的周期点与运行时刻，之后由 run_ready() 逐个跑。
     * @param now 起点（µs）；每个任务的周期点与运行时刻都是它。
     * @return false：没 init 过、已经 start 过。
     * @note 只给裸机路径：start() 在裸机上就是先 start_loop() 再反复 run_ready()。
     *       调用之后要调 begin_main_loop() 打开框架中断。
     */
    [[nodiscard]] bool start_loop(hal::os::Microseconds now) noexcept
    {
        if (!initialized_ || started_)
        {
            return false;
        }
        started_ = true;
        for (std::size_t index = 0U; index < TASK_COUNT; ++index)
        {
            next_due_us_[index] = now;
            last_run_us_[index] = now;
        }
        return true;
    }

    /**
     * @brief 裸机路径的一轮：按优先级从高到低找第一个就绪的任务，跑它一轮 step。
     * @param now 这一轮的时刻（µs）。
     * @return true：跑了一个任务；false：没有就绪的任务（调用方该调 idle()）。
     * @note 只给裸机路径与测试。周期任务跑完后周期点按周期前进，已经晚于新的周期点时 overrun_count 加 1；
     *       topic 任务判就绪时取走通知，判为就绪就一定要跑。
     */
    [[nodiscard]] bool run_ready(hal::os::Microseconds now) noexcept
    {
        if (!started_)
        {
            return false;
        }
        for (std::size_t order = 0U; order < TASK_COUNT; ++order)
        {
            const std::size_t index = BY_PRIORITY[order];
            const TaskSpec &task = Tasks[index];
            bool ready = false;
            bool timed_out = false;
            if (task.trigger.kind == Trigger::Kind::PERIODIC)
            {
                ready = static_cast<std::int32_t>(now - next_due_us_[index]) >= 0;
            }
            else
            {
                // wait(NO_WAIT) 取走通知：判为就绪就一定要跑
                ready = signals_[index].wait(hal::os::NO_WAIT);
                const hal::os::Microseconds timeout_us = task.trigger.period_ms * hal::os::MICROSECONDS_PER_MILLISECOND;
                if (!ready && task.trigger.period_ms != 0U &&
                    hal::os::has_elapsed(last_run_us_[index], timeout_us, now))
                {
                    ready = true;
                    timed_out = true;
                }
            }
            if (!ready)
            {
                continue;
            }

            run_steps(task, status_[index]);
            if (task.trigger.kind == Trigger::Kind::PERIODIC)
            {
                next_due_us_[index] += task.trigger.period_ms * hal::os::MICROSECONDS_PER_MILLISECOND;
                if (static_cast<std::int32_t>(hal::os::now_us() - next_due_us_[index]) >= 0)
                {
                    TaskStatus &status = status_[index];
                    status.overrun_count.store(status.overrun_count.load(std::memory_order_relaxed) + 1U,
                                               std::memory_order_relaxed);
                }
            }
            else
            {
                last_run_us_[index] = hal::os::now_us();
                if (timed_out)
                {
                    TaskStatus &status = status_[index];
                    status.timeout_count.store(status.timeout_count.load(std::memory_order_relaxed) + 1U,
                                               std::memory_order_relaxed);
                }
            }
            return true;
        }
        return false;
    }

    /**
     * @brief 采样各任务的栈高水位，按 STACK_SAMPLE_PERIOD_US 限频。在 boot_run() 里每拍调用。
     * @note 只能由一个任务调用（默认任务）；裸机上不采样（栈水位留 0），而且走不到这里。
     */
    void sample_stack_health(hal::os::Microseconds now) noexcept
    {
        if (!hal::os::threads_supported() || !started_ ||
            (sampled_ && !hal::os::has_elapsed(last_sample_us_, STACK_SAMPLE_PERIOD_US, now)))
        {
            return;
        }
        sampled_ = true;
        last_sample_us_ = now;
        for (std::size_t index = 0U; index < TASK_COUNT; ++index)
        {
            status_[index].stack_free_words.store(threads_[index].stack_free_words(), std::memory_order_relaxed);
        }
    }

    /** 第 index 个任务（与任务表同序）的观测计数。 */
    [[nodiscard]] const TaskStatus &status(std::size_t index) const noexcept
    {
        return status_[index];
    }

  private:
    struct Context
    {
        TaskRunner *runner;
        std::size_t index;
    };

    static void entry(void *argument) noexcept
    {
        const Context &context = *static_cast<const Context *>(argument);
        context.runner->run(context.index);
    }

    void run(std::size_t index) noexcept
    {
        const TaskSpec &task = Tasks[index];
        TaskStatus &status = status_[index];
        if (task.trigger.kind == Trigger::Kind::PERIODIC)
        {
            hal::os::PeriodicSleep sleep;
            if (!sleep.start(task.trigger.period_ms * hal::os::MICROSECONDS_PER_MILLISECOND))
            {
                return; // start() 已经用临时对象试过，走到这里说明实现的行为变了
            }
            for (;;)
            {
                run_steps(task, status);
                if (!sleep.sleep())
                {
                    status.overrun_count.store(status.overrun_count.load(std::memory_order_relaxed) + 1U,
                                               std::memory_order_relaxed);
                }
            }
        }
        const hal::os::Microseconds timeout = task.trigger.period_ms == 0U
                                                  ? hal::os::WAIT_FOREVER
                                                  : task.trigger.period_ms * hal::os::MICROSECONDS_PER_MILLISECOND;
        for (;;)
        {
            const bool published = signals_[index].wait(timeout);
            if (!published)
            {
                if (timeout == hal::os::WAIT_FOREVER)
                {
                    continue;
                }
                status.timeout_count.store(status.timeout_count.load(std::memory_order_relaxed) + 1U,
                                           std::memory_order_relaxed);
            }
            run_steps(task, status);
        }
    }

    static void run_steps(const TaskSpec &task, TaskStatus &status) noexcept
    {
        const hal::os::Microseconds now = hal::os::now_us();
        for (const Step step : task.steps)
        {
            if (step == nullptr)
            {
                break;
            }
            step(now);
        }
        const hal::os::Microseconds duration = hal::os::elapsed_us(now);
        if (duration > status.max_run_us.load(std::memory_order_relaxed))
        {
            status.max_run_us.store(duration, std::memory_order_relaxed);
        }
        status.run_count.store(status.run_count.load(std::memory_order_relaxed) + 1U, std::memory_order_relaxed);
    }

    alignas(8) std::array<hal::os::StackWord, STACK_WORDS> stacks_{};
    std::array<hal::os::Thread, TASK_COUNT> threads_{};
    std::array<hal::os::Signal, TASK_COUNT> signals_{};
    std::array<Context, TASK_COUNT> contexts_{};
    std::array<std::uint32_t, TASK_COUNT> stack_offsets_{};
    std::array<TaskStatus, TASK_COUNT> status_{};
    std::array<hal::os::Microseconds, TASK_COUNT> next_due_us_{}; // 裸机路径：下一个周期点
    std::array<hal::os::Microseconds, TASK_COUNT> last_run_us_{}; // 裸机路径与 topic 超时：上次运行时刻
    hal::os::Microseconds last_sample_us_{0U};
    bool sampled_{false};
    bool initialized_{false};
    bool started_{false};
};

} // namespace scheduler

#endif // MIDDLEWARE_SCHEDULER_TASK_RUNNER_HPP

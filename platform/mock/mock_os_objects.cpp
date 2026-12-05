#include "hal/os/mutex.hpp"
#include "hal/os/queue.hpp"
#include "hal/os/thread.hpp"
#include "hal/os/timer.hpp"
#include "mock_os_internal.hpp"

#include <cstring>
#include <new>
#include <thread>

// hal_os 的宿主替身：线程、周期睡眠、互斥、队列、定时器。
// 路数同 mock_os.cpp：状态都在 mock::detail::g_mutex 下；阻塞都在 mock::detail::g_changed 上，
// 按测试推进的 mock 时间判断超时；误用打印原因并 abort()。
// 两个契约（时基与临界区、Signal）在 mock_os.cpp 里，这里只用它们的共用状态。
//
// 实现私有状态的写法：契约里的 storage_ 是 alignas(8) 的定长字节数组，每个实现定义一个私有结构，
// static_assert 核对放得下，用 placement new 在 init()/start() 里构造。

namespace
{

struct ThreadState
{
    std::uint32_t stack_words; // mock 不用那块栈，只按 start() 时给的字数报告
};

struct QueueState
{
    std::byte *buffer;
    std::size_t item_size;
    std::size_t capacity;
    std::size_t head; // 下一个要取的元素
    std::size_t count;
};

struct MutexState
{
    std::thread::id holder; // 空表示没人持有
};

} // namespace

static_assert(sizeof(ThreadState) <= hal::os::THREAD_STORAGE_BYTES, "Thread 的预留存储放不下实现的状态");
static_assert(sizeof(MutexState) <= hal::os::MUTEX_STORAGE_BYTES, "Mutex 的预留存储放不下实现的状态");
static_assert(sizeof(QueueState) <= hal::os::QUEUE_STORAGE_BYTES, "Queue 的预留存储放不下实现的状态");
static_assert(sizeof(mock::detail::TimerState) <= hal::os::TIMER_STORAGE_BYTES, "Timer 的预留存储放不下实现的状态");

namespace hal::os
{

bool threads_supported() noexcept
{
    const std::lock_guard<std::recursive_mutex> lock{mock::detail::g_mutex};
    return mock::detail::g_threads_supported;
}

bool Thread::start(const char *name,
                   ThreadEntry entry,
                   void *argument,
                   Priority priority,
                   StackWord *stack,
                   std::uint32_t stack_words) noexcept
{
    static_cast<void>(name); // mock 不用线程名
    if (handle_ != nullptr || entry == nullptr || stack == nullptr || stack_words < MIN_STACK_WORDS ||
        priority < LOWEST_PRIORITY || priority > HIGHEST_PRIORITY || !threads_supported())
    {
        return false;
    }
    entry_ = entry;
    argument_ = argument;
    new (storage_.data()) ThreadState{stack_words};
    // 线程永远不 join：任务的入口不返回，测试结束用 std::_Exit(0) 退出进程
    std::thread{[this]() { entry_(argument_); }}.detach();
    handle_ = this;
    return true;
}

std::uint32_t Thread::stack_free_words() const noexcept
{
    if (handle_ == nullptr)
    {
        return 0U;
    }
    const auto *state = reinterpret_cast<const ThreadState *>(storage_.data());
    return state->stack_words;
}

bool PeriodicSleep::start(Microseconds period) noexcept
{
    if (period == 0U)
    {
        return false;
    }
    const std::lock_guard<std::recursive_mutex> lock{mock::detail::g_mutex};
    last_wake_ = mock::detail::g_now_us.load();
    period_ = period;
    return true;
}

bool PeriodicSleep::sleep() noexcept
{
    if (mock::detail::g_critical_depth != 0U)
    {
        mock::detail::fail("PeriodicSleep::sleep() 不能在 CriticalSection 内调用");
    }
    std::unique_lock<std::recursive_mutex> lock{mock::detail::g_mutex};
    last_wake_ += period_;
    if (static_cast<std::int32_t>(mock::detail::g_now_us.load() - last_wake_) >= 0)
    {
        return false; // 周期点已经过了：不睡，周期点照常前进
    }
    mock::detail::sleep_until_us(
        lock, last_wake_, "PeriodicSleep::sleep() 等了 10 s 真实时间仍没被叫醒：测试漏了推进时间");
    return true;
}

void sleep_for(Microseconds duration) noexcept
{
    if (mock::detail::g_critical_depth != 0U)
    {
        mock::detail::fail("sleep_for() 不能在 CriticalSection 内调用");
    }
    std::unique_lock<std::recursive_mutex> lock{mock::detail::g_mutex};
    mock::detail::sleep_for_us(
        lock, mock::detail::g_now_us.load(), duration, "sleep_for() 等了 10 s 真实时间仍没被叫醒：测试漏了推进时间");
}

void begin_main_loop() noexcept
{
    const std::lock_guard<std::recursive_mutex> lock{mock::detail::g_mutex};
    ++mock::detail::g_begin_main_loop_count;
}

void idle() noexcept
{
    // mock 的定时器在推进 mock 时间时回调（mock_os.cpp），这里只计数：运行器要经它推进软件定时器
    const std::lock_guard<std::recursive_mutex> lock{mock::detail::g_mutex};
    ++mock::detail::g_idle_count;
}

bool Mutex::init() noexcept
{
    if (handle_ != nullptr)
    {
        return false;
    }
    new (storage_.data()) MutexState{};
    handle_ = storage_.data();
    return true;
}

bool Mutex::lock(Microseconds timeout) noexcept
{
    if (handle_ == nullptr)
    {
        return false;
    }
    if (mock::detail::g_critical_depth != 0U)
    {
        mock::detail::fail("Mutex::lock() 不能在 CriticalSection 内调用");
    }
    const std::thread::id current = std::this_thread::get_id();
    std::unique_lock<std::recursive_mutex> lock{mock::detail::g_mutex};
    auto *state = reinterpret_cast<MutexState *>(storage_.data());
    if (state->holder == current)
    {
        mock::detail::fail("Mutex 不能重入：同一个线程锁了两次");
    }
    const Microseconds start = mock::detail::g_now_us.load();
    const bool locked = mock::detail::wait_until(
        lock,
        [state]() { return state->holder == std::thread::id{}; },
        start,
        timeout,
        "Mutex::lock() 等了 10 s 真实时间仍没被叫醒：测试漏了解锁或推进时间");
    if (!locked)
    {
        return false;
    }
    state->holder = current;
    return true;
}

void Mutex::unlock() noexcept
{
    if (handle_ == nullptr)
    {
        mock::detail::fail("Mutex::unlock() 在 init() 之前调用");
    }
    if (mock::detail::g_critical_depth != 0U)
    {
        mock::detail::fail("Mutex::unlock() 不能在 CriticalSection 内调用");
    }
    const std::lock_guard<std::recursive_mutex> lock{mock::detail::g_mutex};
    auto *state = reinterpret_cast<MutexState *>(storage_.data());
    if (state->holder != std::this_thread::get_id())
    {
        mock::detail::fail("Mutex::unlock() 不是持有者在调用");
    }
    state->holder = std::thread::id{};
    mock::detail::g_changed.notify_all();
}

bool QueueCore::init(std::byte *buffer, std::size_t item_size, std::size_t capacity) noexcept
{
    if (handle_ != nullptr || buffer == nullptr || item_size == 0U || capacity == 0U)
    {
        return false;
    }
    new (storage_.data()) QueueState{buffer, item_size, capacity, 0U, 0U};
    handle_ = storage_.data();
    return true;
}

bool QueueCore::send(const void *item, Microseconds timeout) noexcept
{
    if (handle_ == nullptr || item == nullptr)
    {
        return false;
    }
    // 临界区内只能不阻塞地发送；要等空位就会卡住主循环（外层的锁放不开）
    if (mock::detail::g_critical_depth != 0U && timeout != NO_WAIT)
    {
        mock::detail::fail("QueueCore::send() 在 CriticalSection 内只能不阻塞");
    }
    std::unique_lock<std::recursive_mutex> lock{mock::detail::g_mutex};
    auto *state = reinterpret_cast<QueueState *>(storage_.data());
    const Microseconds start = mock::detail::g_now_us.load();
    const bool space = mock::detail::wait_until(
        lock,
        [state]() { return state->count < state->capacity; },
        start,
        timeout,
        "QueueCore::send() 等了 10 s 真实时间仍没被叫醒：测试漏了 receive() 或推进时间");
    if (!space)
    {
        return false;
    }
    const std::size_t tail = (state->head + state->count) % state->capacity;
    std::memcpy(state->buffer + tail * state->item_size, item, state->item_size);
    ++state->count;
    mock::detail::g_changed.notify_all();
    return true;
}

bool QueueCore::receive(void *item, Microseconds timeout) noexcept
{
    if (handle_ == nullptr || item == nullptr)
    {
        return false;
    }
    if (mock::detail::g_critical_depth != 0U)
    {
        mock::detail::fail("QueueCore::receive() 不能在 CriticalSection 内调用");
    }
    std::unique_lock<std::recursive_mutex> lock{mock::detail::g_mutex};
    auto *state = reinterpret_cast<QueueState *>(storage_.data());
    const Microseconds start = mock::detail::g_now_us.load();
    const bool available = mock::detail::wait_until(
        lock,
        [state]() { return state->count > 0U; },
        start,
        timeout,
        "QueueCore::receive() 等了 10 s 真实时间仍没被叫醒：测试漏了 send() 或推进时间");
    if (!available)
    {
        return false;
    }
    std::memcpy(item, state->buffer + state->head * state->item_size, state->item_size);
    state->head = (state->head + 1U) % state->capacity;
    --state->count;
    mock::detail::g_changed.notify_all();
    return true;
}

std::size_t QueueCore::size() const noexcept
{
    if (handle_ == nullptr)
    {
        return 0U;
    }
    const std::lock_guard<std::recursive_mutex> lock{mock::detail::g_mutex};
    const auto *state = reinterpret_cast<const QueueState *>(storage_.data());
    return state->count;
}

bool Timer::init(TimerCallback callback, void *context) noexcept
{
    if (handle_ != nullptr || callback == nullptr)
    {
        return false;
    }
    callback_ = callback;
    context_ = context;
    auto *state = new (storage_.data()) mock::detail::TimerState{};
    state->callback = callback;
    state->context = context;
    {
        const std::lock_guard<std::recursive_mutex> lock{mock::detail::g_mutex};
        state->next = mock::detail::g_timer_head;
        mock::detail::g_timer_head = state;
    }
    handle_ = state;
    return true;
}

bool Timer::start(Microseconds period, bool periodic) noexcept
{
    if (handle_ == nullptr || period == 0U)
    {
        return false;
    }
    if (mock::detail::g_critical_depth != 0U)
    {
        mock::detail::fail("Timer::start() 不能在 CriticalSection 内调用");
    }
    const std::lock_guard<std::recursive_mutex> lock{mock::detail::g_mutex};
    auto *state = reinterpret_cast<mock::detail::TimerState *>(storage_.data());
    state->period = period;
    state->periodic = periodic;
    state->deadline = mock::detail::g_now_us.load() + period;
    state->active = true;
    return true;
}

bool Timer::stop() noexcept
{
    if (handle_ == nullptr)
    {
        return false;
    }
    if (mock::detail::g_critical_depth != 0U)
    {
        mock::detail::fail("Timer::stop() 不能在 CriticalSection 内调用");
    }
    const std::lock_guard<std::recursive_mutex> lock{mock::detail::g_mutex};
    auto *state = reinterpret_cast<mock::detail::TimerState *>(storage_.data());
    state->active = false;
    return true;
}

} // namespace hal::os

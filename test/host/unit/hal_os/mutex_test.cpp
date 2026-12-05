// hal::os::Mutex 与 MutexLock 的语义，用 platform_mock 的实现验证：
// init 只能一次、没 init 就 lock 返回 false、跨线程唤醒、超时按测试推进的时间、RAII 守卫的解锁。
#include "hal/os/mutex.hpp"
#include "mock_os.hpp"

#include <atomic>
#include <cassert>
#include <chrono>
#include <thread>

namespace
{

using hal::os::Mutex;
using hal::os::MutexLock;
using hal::os::NO_WAIT;
using hal::os::WAIT_FOREVER;

// 构造函数是 constexpr：能定义 constexpr 对象
[[maybe_unused]] constexpr Mutex CONSTANT_INITIALIZED{};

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

// 给等待者一段真实时间，让它有机会（错误地）返回
void let_waiter_run()
{
    std::this_thread::sleep_for(std::chrono::milliseconds{20});
}

void init_once_and_uninitialized_lock_fails()
{
    mock::reset();
    Mutex mutex;
    assert(!mutex.lock(NO_WAIT)); // 没 init 就用
    assert(mutex.init());
    assert(!mutex.init()); // 第二次
    assert(mutex.lock(NO_WAIT));
    mutex.unlock();
}

void lock_and_unlock()
{
    mock::reset();
    Mutex mutex;
    assert(mutex.init());

    for (int round = 0; round < 3; ++round)
    {
        assert(mutex.lock(WAIT_FOREVER));
        mutex.unlock();
    }
}

void another_thread_gets_lock_after_unlock()
{
    mock::reset();
    Mutex mutex;
    assert(mutex.init());
    assert(mutex.lock(WAIT_FOREVER));

    std::atomic<bool> acquired{false};
    std::thread waiter{[&]()
                       {
                           if (mutex.lock(WAIT_FOREVER))
                           {
                               acquired.store(true);
                               mutex.unlock();
                           }
                       }};
    wait_for_sleepers(1U);
    assert(!acquired.load()); // 主线程还持有着

    mutex.unlock();
    waiter.join();
    assert(acquired.load());
    assert(mock::waiting_count() == 0U);
}

void timeout_follows_test_time()
{
    mock::reset();
    Mutex mutex;
    assert(mutex.init());
    assert(mutex.lock(WAIT_FOREVER));

    std::atomic<bool> done{false};
    std::atomic<bool> result{true};
    std::thread waiter{[&]()
                       {
                           result.store(mutex.lock(1000U));
                           done.store(true);
                       }};
    wait_for_sleepers(1U);

    mock::advance_us(999U); // 差 1 µs
    let_waiter_run();
    assert(!done.load());

    mock::advance_us(1U);
    waiter.join();
    assert(!result.load());

    mutex.unlock();
}

void mutex_lock_guard_unlocks_on_destruction()
{
    mock::reset();
    Mutex mutex;
    assert(mutex.init());
    {
        const MutexLock guard{mutex};
        assert(guard.locked());
    }
    // 守卫析构后锁已经放开：同一线程可以再拿到（重入才是误用）
    assert(mutex.lock(NO_WAIT));
    mutex.unlock();

    // 没 init 的互斥量：守卫拿不到锁，析构时也不去解锁
    Mutex uninitialized;
    {
        const MutexLock guard{uninitialized};
        assert(!guard.locked());
    }
}

} // namespace

int main()
{
    init_once_and_uninitialized_lock_fails();
    lock_and_unlock();
    another_thread_gets_lock_after_unlock();
    timeout_follows_test_time();
    mutex_lock_guard_unlocks_on_destruction();
    return 0;
}

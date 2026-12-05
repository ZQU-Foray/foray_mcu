// hal::os::Timer 的语义，用 platform_mock 的实现验证：
// 一次性与周期性定时器的到期时刻与次数、stop 之后不再回调、回调里 stop() 自己、
// 周期为 0 与重复 init 被拒绝。
//
// 定时器在 init() 时挂进 mock 的全局链表，之后不再摘下来（契约没有析构函数），
// 所以这里的定时器都定义成函数内的 static：对象活到进程结束，链表上的状态不会变成悬空指针。
#include "hal/os/timer.hpp"
#include "mock_os.hpp"

#include <cassert>
#include <cstdint>

namespace
{

using hal::os::Timer;

// 构造函数是 constexpr：能定义 constexpr 对象
[[maybe_unused]] constexpr Timer CONSTANT_INITIALIZED{};

std::uint32_t g_call_count{0U};
Timer *g_self_stopping{nullptr};

void count_call(void *context) noexcept
{
    static_cast<void>(context);
    ++g_call_count;
}

void stop_self(void *context) noexcept
{
    static_cast<void>(context);
    ++g_call_count;
    static_cast<void>(g_self_stopping->stop()); // 回调里可以停自己
}

void one_shot_fires_once()
{
    mock::reset();
    g_call_count = 0U;
    static Timer timer;
    assert(timer.init(count_call, nullptr));
    assert(timer.start(1000U, false));

    mock::advance_us(999U);
    assert(g_call_count == 0U);

    mock::advance_us(1U);
    assert(g_call_count == 1U);

    mock::advance_us(5000U);
    assert(g_call_count == 1U); // 一次性定时器不再回调
}

void periodic_fires_every_period()
{
    mock::reset();
    g_call_count = 0U;
    static Timer timer;
    assert(timer.init(count_call, nullptr));
    assert(timer.start(1000U, true));

    // 一次推进 3500 µs：到期 3 次，按顺序每次都算
    mock::advance_us(3500U);
    assert(g_call_count == 3U);

    assert(timer.stop());
    mock::advance_us(5000U);
    assert(g_call_count == 3U); // stop 之后不调
}

void callback_can_stop_itself()
{
    mock::reset();
    g_call_count = 0U;
    static Timer timer;
    assert(timer.init(stop_self, nullptr));
    g_self_stopping = &timer;
    assert(timer.start(1000U, true));

    // 一次推进里到期的都先收集好了，回调逐个执行：停自己不会死锁，已经收集的不收回
    mock::advance_us(5000U);
    const std::uint32_t calls = g_call_count;
    assert(calls >= 1U);

    mock::advance_us(5000U);
    assert(g_call_count == calls); // 停了之后不再回调
    g_self_stopping = nullptr;
}

void rejects_bad_parameters()
{
    mock::reset();
    g_call_count = 0U;
    static Timer timer;
    assert(!timer.start(1000U, true)); // 没 init 就用
    assert(!timer.stop());
    assert(!timer.init(nullptr, nullptr)); // 回调为空
    assert(timer.init(count_call, nullptr));
    assert(!timer.init(count_call, nullptr)); // 第二次
    assert(!timer.start(0U, true));           // 周期不能为 0
    assert(timer.start(1000U, false));
    assert(timer.stop());
}

} // namespace

int main()
{
    one_shot_fires_once();
    periodic_fires_every_period();
    callback_can_stop_itself();
    rejects_bad_parameters();
    return 0;
}

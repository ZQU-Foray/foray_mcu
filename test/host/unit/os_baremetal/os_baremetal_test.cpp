// hal_os 的裸机实现（platform/os/baremetal）在宿主上的语义：线程被拒绝、begin_main_loop() 打开框架中断、
// Signal 的忙等、PeriodicSleep、互斥、队列的环形缓冲、定时器由 idle() 推进（每次每个定时器最多一次）。
#include "fake_port.hpp"
#include "hal/os/mutex.hpp"
#include "hal/os/queue.hpp"
#include "hal/os/signal.hpp"
#include "hal/os/thread.hpp"
#include "hal/os/timer.hpp"

#include <cassert>
#include <cstdint>

namespace
{

using hal::os::NO_WAIT;
using hal::os::WAIT_FOREVER;

void dummy_entry(void *argument) noexcept
{
    static_cast<void>(argument);
}

void threads_are_not_supported()
{
    fake::set_now_us(0U);
    assert(!hal::os::threads_supported());

    hal::os::Thread thread;
    alignas(8) hal::os::StackWord stack[hal::os::MIN_STACK_WORDS]{};
    assert(!thread.start("none", dummy_entry, nullptr, 20U, stack, hal::os::MIN_STACK_WORDS));
    assert(thread.stack_free_words() == 0U);
}

void begin_main_loop_unmasks_interrupts()
{
    const std::uint32_t before = fake::unmask_count();
    hal::os::begin_main_loop();
    assert(fake::unmask_count() == before + 1U);
}

void signal_semantics()
{
    hal::os::Signal signal;
    assert(!signal.wait(NO_WAIT));
    signal.notify();
    assert(signal.wait(NO_WAIT));
    assert(!signal.wait(NO_WAIT)); // 已经取走

    // 没有通知时忙碌等到超时：实际等待不少于给的时长
    fake::set_now_us(1000U);
    const hal::os::Microseconds start = hal::os::now_us();
    assert(!signal.wait(100U));
    assert(hal::os::now_us() - start >= 100U);

    // 之后来的通知不丢
    signal.notify();
    assert(signal.wait(NO_WAIT));
}

void periodic_sleep_busy_waits()
{
    fake::set_now_us(5000U);
    hal::os::PeriodicSleep sleep;
    assert(!sleep.start(0U));
    const hal::os::Microseconds start = hal::os::now_us();
    assert(sleep.start(1000U));
    assert(sleep.sleep()); // 忙等到第一个周期点，返回时时间不早于起点加一个周期
    assert(hal::os::now_us() - start >= 1000U);

    // 把时间拨过三个周期：周期点已经过了，立即返回 false
    fake::set_now_us(start + 3100U);
    assert(!sleep.sleep());
    assert(!sleep.sleep());
}

void sleep_for_busy_waits()
{
    fake::set_now_us(20000U);
    const hal::os::Microseconds start = hal::os::now_us();
    hal::os::sleep_for(500U);
    assert(hal::os::now_us() - start >= 500U);
}

void mutex_semantics()
{
    hal::os::Mutex mutex;
    assert(!mutex.lock(NO_WAIT)); // 没 init 就用
    assert(mutex.init());
    assert(!mutex.init());
    assert(mutex.lock(NO_WAIT));
    assert(!mutex.lock(NO_WAIT)); // 已锁：单线程上只可能是重入
    mutex.unlock();
    assert(mutex.lock(WAIT_FOREVER));
    mutex.unlock();
}

// 元素带填充（1 + 4 字节，按 4 字节对齐后有 3 字节空余），确认按字节拷贝不丢字段
struct Item
{
    std::uint8_t tag;
    float value;
};

Item make_item(std::uint8_t tag)
{
    return Item{tag, static_cast<float>(tag) * 0.5F};
}

void check_item(const Item &item, std::uint8_t tag)
{
    assert(item.tag == tag);
    assert(item.value == make_item(tag).value);
}

void queue_semantics()
{
    hal::os::Queue<Item, 3U> queue;
    Item item{};
    assert(!queue.send(make_item(1U), NO_WAIT)); // 没 init 就用
    assert(queue.init());
    assert(!queue.init());

    // 先进先出
    assert(queue.send(make_item(1U), NO_WAIT));
    assert(queue.send(make_item(2U), NO_WAIT));
    assert(queue.size() == 2U);
    assert(queue.receive(item, NO_WAIT));
    check_item(item, 1U);
    assert(queue.receive(item, NO_WAIT));
    check_item(item, 2U);
    assert(!queue.receive(item, NO_WAIT));

    // 满与空
    for (std::uint8_t tag = 1U; tag <= 3U; ++tag)
    {
        assert(queue.send(make_item(tag), NO_WAIT));
    }
    assert(!queue.send(make_item(4U), NO_WAIT));
    for (std::uint8_t tag = 1U; tag <= 3U; ++tag)
    {
        assert(queue.receive(item, NO_WAIT));
        check_item(item, tag);
    }

    // 送取各 10 次：环形缓冲回绕后内容不乱
    for (std::uint8_t round = 0U; round < 10U; ++round)
    {
        assert(queue.send(make_item(static_cast<std::uint8_t>(round + 1U)), NO_WAIT));
        assert(queue.receive(item, NO_WAIT));
        check_item(item, static_cast<std::uint8_t>(round + 1U));
        assert(queue.size() == 0U);
    }

    // 空的时候带超时：忙等到超时返回 false，时间至少过了给的时长
    fake::set_now_us(40000U);
    const hal::os::Microseconds start = hal::os::now_us();
    assert(!queue.receive(item, 100U));
    assert(hal::os::now_us() - start >= 100U);
}

std::uint32_t g_timer_calls{0U};
hal::os::Timer *g_self_stopping{nullptr};
hal::os::Timer *g_self_restarting{nullptr};

void restart_self(void *context) noexcept
{
    static_cast<void>(context);
    ++g_timer_calls;
    // 回调里换一个周期重新开始：实现必须先更新周期点再回调，否则重启后的周期点会被再推后一截
    static_cast<void>(g_self_restarting->start(2000U, true));
}

void count_call(void *context) noexcept
{
    static_cast<void>(context);
    ++g_timer_calls;
}

void stop_self(void *context) noexcept
{
    static_cast<void>(context);
    ++g_timer_calls;
    static_cast<void>(g_self_stopping->stop()); // 回调里可以停自己
}

void timer_follows_idle()
{
    // 周期定时器：拨到 2500 µs，三次 idle() 分别回调 1、1、0 次
    g_timer_calls = 0U;
    static hal::os::Timer periodic;
    assert(!periodic.start(1000U, true));     // 没 init 就用
    assert(!periodic.init(nullptr, nullptr)); // 回调为空
    assert(periodic.init(count_call, nullptr));
    assert(!periodic.init(count_call, nullptr));
    assert(!periodic.start(0U, true));
    fake::set_now_us(0U);
    assert(periodic.start(1000U, true));
    fake::set_now_us(2500U);

    hal::os::idle();
    assert(g_timer_calls == 1U);
    hal::os::idle();
    assert(g_timer_calls == 2U);
    hal::os::idle();
    assert(g_timer_calls == 2U); // 每次 idle() 每个定时器最多一次

    assert(periodic.stop());
    hal::os::idle();
    assert(g_timer_calls == 2U); // stop 之后不调

    // 一次性定时器：到点调一次，之后不再调
    static hal::os::Timer one_shot;
    assert(one_shot.init(count_call, nullptr));
    fake::set_now_us(10000U);
    assert(one_shot.start(1000U, false)); // 周期点 11000
    fake::set_now_us(11000U);
    hal::os::idle();
    assert(g_timer_calls == 3U);
    hal::os::idle();
    assert(g_timer_calls == 3U);

    // 回调里 stop() 自己：不卡住，之后不再调
    static hal::os::Timer self_stopping;
    assert(self_stopping.init(stop_self, nullptr));
    g_self_stopping = &self_stopping;
    fake::set_now_us(20000U);
    assert(self_stopping.start(1000U, true)); // 周期点 21000
    fake::set_now_us(21000U);
    hal::os::idle();
    assert(g_timer_calls == 4U);
    hal::os::idle();
    assert(g_timer_calls == 4U);
    g_self_stopping = nullptr;

    // 回调里 start() 自己：新的周期点从现在算起，实现不能把旧周期的更新再加到它上面
    static hal::os::Timer self_restarting;
    assert(self_restarting.init(restart_self, nullptr));
    g_self_restarting = &self_restarting;
    fake::set_now_us(30000U);
    assert(self_restarting.start(1000U, true)); // 周期点 31000
    fake::set_now_us(31000U);
    hal::os::idle();
    assert(g_timer_calls == 5U);
    // 回调里改成 2 ms 周期：下一次到期是回调那一刻 + 2000 µs
    fake::set_now_us(33001U);
    hal::os::idle();
    assert(g_timer_calls == 6U);
    static_cast<void>(self_restarting.stop());
    g_self_restarting = nullptr;
}

} // namespace

int main()
{
    threads_are_not_supported();
    begin_main_loop_unmasks_interrupts();
    signal_semantics();
    periodic_sleep_busy_waits();
    sleep_for_busy_waits();
    mutex_semantics();
    queue_semantics();
    timer_follows_idle();
    return 0;
}

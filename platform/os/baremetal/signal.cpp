// hal::os::Signal 的裸机实现。
//
// 单线程、协作式：只有主循环与中断两种上下文，没有任务切换。
// - 通知就是 Signal 里的 pending_ 标志，读写都在临界区里；
// - wait() 没有通知时只能忙等：主循环整个卡在这里，所以裸机上只有运行器用 NO_WAIT 判就绪，
//   带超时的 wait() 只给驱动初始化这类"按时间推进"的模块用，注释里要说清；
// - 中断里只 notify()，不 wait()。
#include "hal/os/critical_section.hpp"
#include "hal/os/signal.hpp"
#include "hal/os/thread.hpp" // idle()
#include "os_port.hpp"

namespace hal::os
{

void Signal::notify() noexcept
{
    if (port::os::critical_section_active())
    {
        __builtin_trap(); // 不能在 CriticalSection 内调用
    }
    const CriticalSection critical_section;
    pending_ = true;
    // waiter_ 不用：裸机上没有任务可叫醒，wait() 自己忙等
}

bool Signal::wait(Microseconds timeout) noexcept
{
    if (port::os::critical_section_active())
    {
        __builtin_trap(); // 不能在 CriticalSection 内调用
    }
    if (timeout == NO_WAIT)
    {
        const CriticalSection critical_section;
        const bool notified = pending_;
        pending_ = false;
        return notified;
    }

    // 忙等会卡住整个主循环：裸机上只有运行器的裸机路径与驱动初始化会走到这里，
    // 运行器只传 NO_WAIT，带超时的是"按时间推进"的模块。
    const Microseconds start = now_us();
    for (;;)
    {
        {
            const CriticalSection critical_section;
            if (pending_)
            {
                pending_ = false;
                return true;
            }
        }
        if (timeout != WAIT_FOREVER && elapsed_us(start) >= timeout)
        {
            // 超时：与超时同时到来的通知也算取到
            const CriticalSection critical_section;
            const bool notified = pending_;
            pending_ = false;
            return notified;
        }
        idle();
    }
}

} // namespace hal::os

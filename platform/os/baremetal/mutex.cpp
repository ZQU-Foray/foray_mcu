// hal::os::Mutex 的裸机实现。
//
// 单线程上没有别的上下文能持锁：已锁时再 lock() 只可能是重入，返回 false；没锁就 unlock() 是误用。
// 锁本身只是一个标志，读写都在临界区里（中断里不用互斥，临界区已经屏蔽了框架中断）。
#include "hal/os/critical_section.hpp"
#include "hal/os/mutex.hpp"
#include "os_port.hpp"

namespace
{

struct MutexState
{
    bool locked;
};

} // namespace

static_assert(sizeof(MutexState) <= hal::os::MUTEX_STORAGE_BYTES, "Mutex 的预留存储放不下实现的状态");

namespace hal::os
{

bool Mutex::init() noexcept
{
    if (handle_ != nullptr)
    {
        return false;
    }
    // 存储本来就是零，不用 placement new；第一次 init 之前的对象也不能被 lock（handle_ 为空）
    handle_ = this;
    return true;
}

bool Mutex::lock(Microseconds timeout) noexcept
{
    if (handle_ == nullptr)
    {
        return false;
    }
    if (port::os::critical_section_active())
    {
        __builtin_trap(); // 不能在 CriticalSection 内调用
    }
    static_cast<void>(timeout); // 单线程上没有别人会放锁，等不到就直接返回 false
    const CriticalSection critical_section;
    auto *state = reinterpret_cast<MutexState *>(storage_.data());
    if (state->locked)
    {
        return false; // 已锁：单线程上只可能是重入
    }
    state->locked = true;
    return true;
}

void Mutex::unlock() noexcept
{
    if (handle_ == nullptr || port::os::critical_section_active())
    {
        __builtin_trap(); // 没 init 就用，或不能在 CriticalSection 内调用
    }
    const CriticalSection critical_section;
    auto *state = reinterpret_cast<MutexState *>(storage_.data());
    if (!state->locked)
    {
        __builtin_trap(); // 没锁就放锁是误用
    }
    state->locked = false;
}

} // namespace hal::os

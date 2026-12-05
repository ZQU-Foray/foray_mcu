// hal::os::Queue 的裸机实现。
//
// 单线程上的环形缓冲：状态与拷贝都在临界区里，不分配内存。
// - 满或空时带超时的 send/receive 只能忙等（推进软件定时器），会卡住整个主循环，所以裸机上一般只用
//   NO_WAIT；中断里也能 send()，分不出上下文，注释与调用方约定"中断里只用 NO_WAIT"；
// - receive() 只在主循环（"任务"）里用。
#include "hal/os/critical_section.hpp"
#include "hal/os/queue.hpp"
#include "hal/os/thread.hpp" // idle()
#include "os_port.hpp"

#include <cstring>
#include <new>

namespace
{

struct QueueState
{
    std::byte *buffer;
    std::size_t item_size;
    std::size_t capacity;
    std::size_t head; // 下一个要取的元素
    std::size_t count;
};

} // namespace

static_assert(sizeof(QueueState) <= hal::os::QUEUE_STORAGE_BYTES, "Queue 的预留存储放不下实现的状态");

namespace hal::os
{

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
    // 临界区内只能不阻塞地发送：要等空位就会卡住主循环（外层的临界区放不开）。
    // 中断里分不出来，靠调用方约定只用 NO_WAIT（见文件开头）
    if (port::os::critical_section_active() && timeout != NO_WAIT)
    {
        __builtin_trap();
    }
    auto *state = reinterpret_cast<QueueState *>(storage_.data());
    const Microseconds start = now_us();
    for (;;)
    {
        {
            const CriticalSection critical_section;
            if (state->count < state->capacity)
            {
                const std::size_t tail = (state->head + state->count) % state->capacity;
                std::memcpy(state->buffer + tail * state->item_size, item, state->item_size);
                ++state->count;
                return true;
            }
        }
        if (timeout == NO_WAIT)
        {
            return false;
        }
        if (timeout != WAIT_FOREVER && elapsed_us(start) >= timeout)
        {
            return false;
        }
        idle();
    }
}

bool QueueCore::receive(void *item, Microseconds timeout) noexcept
{
    if (handle_ == nullptr || item == nullptr)
    {
        return false;
    }
    if (port::os::critical_section_active())
    {
        __builtin_trap(); // receive() 只在主循环里用，不能在临界区内
    }
    auto *state = reinterpret_cast<QueueState *>(storage_.data());
    const Microseconds start = now_us();
    for (;;)
    {
        {
            const CriticalSection critical_section;
            if (state->count > 0U)
            {
                std::memcpy(item, state->buffer + state->head * state->item_size, state->item_size);
                state->head = (state->head + 1U) % state->capacity;
                --state->count;
                return true;
            }
        }
        if (timeout == NO_WAIT)
        {
            return false;
        }
        if (timeout != WAIT_FOREVER && elapsed_us(start) >= timeout)
        {
            return false;
        }
        idle();
    }
}

std::size_t QueueCore::size() const noexcept
{
    if (handle_ == nullptr)
    {
        return 0U;
    }
    const CriticalSection critical_section;
    const auto *state = reinterpret_cast<const QueueState *>(storage_.data());
    return state->count;
}

} // namespace hal::os

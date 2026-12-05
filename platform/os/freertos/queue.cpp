// hal::os::Queue 在 RTOS 板上的实现。
//
// 队列的内存由调用方给（Queue 的成员），控制块放在契约预留的存储里（xQueueCreateStatic）。
// 满/空时按超时阻塞；框架中断里只能不阻塞地发送（xQueueSendFromISR 加一次调度）。
#include "hal/os/queue.hpp"

#include "FreeRTOS.h"
#include "freertos_os.hpp"
#include "queue.h"

#include <new>

namespace
{

static_assert(sizeof(StaticQueue_t) <= hal::os::QUEUE_STORAGE_BYTES, "Queue 的预留存储放不下队列控制块");
static_assert(alignof(StaticQueue_t) <= 8U, "Queue 的预留存储对齐不到队列控制块的要求");

} // namespace

namespace hal::os
{

bool QueueCore::init(std::byte *buffer, std::size_t item_size, std::size_t capacity) noexcept
{
    if (handle_ != nullptr || buffer == nullptr || item_size == 0U || capacity == 0U)
    {
        return false;
    }
    handle_ = xQueueCreateStatic(static_cast<UBaseType_t>(capacity),
                                 static_cast<UBaseType_t>(item_size),
                                 reinterpret_cast<std::uint8_t *>(buffer),
                                 reinterpret_cast<StaticQueue_t *>(storage_.data()));
    return handle_ != nullptr;
}

bool QueueCore::send(const void *item, Microseconds timeout) noexcept
{
    if (handle_ == nullptr || item == nullptr)
    {
        return false;
    }
    if (freertos_os::in_interrupt())
    {
        // 框架中断里只能不阻塞地发送
        configASSERT(timeout == NO_WAIT);
        BaseType_t higher_priority_task_woken = pdFALSE;
        const BaseType_t sent =
            xQueueSendFromISR(static_cast<QueueHandle_t>(handle_), item, &higher_priority_task_woken);
        portYIELD_FROM_ISR(higher_priority_task_woken);
        return sent == pdTRUE;
    }
    return xQueueSend(static_cast<QueueHandle_t>(handle_), item, freertos_os::to_ticks(timeout)) == pdTRUE;
}

bool QueueCore::receive(void *item, Microseconds timeout) noexcept
{
    if (handle_ == nullptr || item == nullptr)
    {
        return false;
    }
    configASSERT(!freertos_os::in_interrupt());
    return xQueueReceive(static_cast<QueueHandle_t>(handle_), item, freertos_os::to_ticks(timeout)) == pdTRUE;
}

std::size_t QueueCore::size() const noexcept
{
    if (handle_ == nullptr)
    {
        return 0U;
    }
    const UBaseType_t count = freertos_os::in_interrupt()
                                  ? uxQueueMessagesWaitingFromISR(static_cast<QueueHandle_t>(handle_))
                                  : uxQueueMessagesWaiting(static_cast<QueueHandle_t>(handle_));
    return static_cast<std::size_t>(count);
}

} // namespace hal::os

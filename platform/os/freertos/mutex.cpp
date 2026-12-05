// hal::os::Mutex 在 RTOS 板上的实现。
//
// 用带优先级继承的互斥量（xSemaphoreCreateMutexStatic）：等锁的低优先级任务临时继承持有者的优先级，
// 避免优先级反转。不能递归；只在任务里、临界区外使用（临界区内会阻塞的 RTOS API 是误用）。
#include "hal/os/mutex.hpp"

#include "FreeRTOS.h"
#include "freertos_os.hpp"
#include "os_port.hpp"
#include "semphr.h"

namespace
{

static_assert(sizeof(StaticSemaphore_t) <= hal::os::MUTEX_STORAGE_BYTES, "Mutex 的预留存储放不下互斥量控制块");
static_assert(alignof(StaticSemaphore_t) <= 8U, "Mutex 的预留存储对齐不到互斥量控制块的要求");

} // namespace

namespace hal::os
{

bool Mutex::init() noexcept
{
    if (handle_ != nullptr)
    {
        return false;
    }
    handle_ = xSemaphoreCreateMutexStatic(reinterpret_cast<StaticSemaphore_t *>(storage_.data()));
    return handle_ != nullptr;
}

bool Mutex::lock(Microseconds timeout) noexcept
{
    if (handle_ == nullptr)
    {
        return false;
    }
    configASSERT(!freertos_os::in_interrupt());
    configASSERT(!port::os::critical_section_active());
    return xSemaphoreTake(static_cast<SemaphoreHandle_t>(handle_), freertos_os::to_ticks(timeout)) == pdTRUE;
}

void Mutex::unlock() noexcept
{
    configASSERT(handle_ != nullptr);
    if (handle_ == nullptr)
    {
        return;
    }
    configASSERT(!freertos_os::in_interrupt());
    configASSERT(!port::os::critical_section_active());
    // 放锁不能写在 configASSERT 里：没定义 configASSERT 的板上它展开为空，锁就放不掉了
    const BaseType_t given = xSemaphoreGive(static_cast<SemaphoreHandle_t>(handle_));
    configASSERT(given == pdTRUE);
    static_cast<void>(given);
}

} // namespace hal::os

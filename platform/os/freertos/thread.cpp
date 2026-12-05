// hal::os 的线程与周期睡眠在 RTOS 板上的实现。
//
// - 线程用静态创建（xTaskCreateStatic）：栈由调用方给（运行器的成员），任务控制块放在契约预留的
//   存储里；入口经一个不带捕获的 lambda 转一手，返回后删除自己；
// - PeriodicSleep 用 xTaskDelayUntil：错过的周期点不睡、照常前进，与运行器原来的写法同语义；
// - begin_main_loop()、idle() 在 RTOS 上是空函数（裸机运行器才用）。
#include "hal/os/thread.hpp"

#include "FreeRTOS.h"
#include "freertos_os.hpp"
#include "task.h"

#include <cstdint>

#include <new>

namespace
{

static_assert(sizeof(StaticTask_t) <= hal::os::THREAD_STORAGE_BYTES, "Thread 的预留存储放不下任务控制块");
static_assert(alignof(StaticTask_t) <= 8U, "Thread 的预留存储对齐不到任务控制块的要求");
static_assert(sizeof(StackType_t) == sizeof(hal::os::StackWord), "栈的字宽与契约的 StackWord 不一致");
static_assert(configMAX_PRIORITIES > hal::os::HIGHEST_PRIORITY, "契约的最高优先级要低于 RTOS 的优先级上限");

} // namespace

namespace hal::os
{

bool threads_supported() noexcept
{
    return true;
}

bool Thread::start(const char *name,
                   ThreadEntry entry,
                   void *argument,
                   Priority priority,
                   StackWord *stack,
                   std::uint32_t stack_words) noexcept
{
    if (handle_ != nullptr || entry == nullptr || stack == nullptr || stack_words < MIN_STACK_WORDS ||
        priority < LOWEST_PRIORITY || priority > HIGHEST_PRIORITY)
    {
        return false;
    }
    entry_ = entry;
    argument_ = argument;
    // 不带捕获的 lambda 转成任务入口；定义在成员函数里，可以访问本类的私有成员
    const auto trampoline = [](void *parameter) noexcept
    {
        auto *const thread = static_cast<Thread *>(parameter);
        thread->entry_(thread->argument_);
        vTaskDelete(nullptr); // 入口返回后线程结束
    };
    handle_ = xTaskCreateStatic(
        trampoline, name, stack_words, this, priority, stack, reinterpret_cast<StaticTask_t *>(storage_.data()));
    return handle_ != nullptr;
}

std::uint32_t Thread::stack_free_words() const noexcept
{
    if (handle_ == nullptr)
    {
        return 0U;
    }
    return static_cast<std::uint32_t>(uxTaskGetStackHighWaterMark(static_cast<TaskHandle_t>(handle_)));
}

bool PeriodicSleep::start(Microseconds period) noexcept
{
    if (period == 0U || (period % freertos_os::MICROSECONDS_PER_TICK) != 0U)
    {
        return false;
    }
    period_ = period / freertos_os::MICROSECONDS_PER_TICK; // 存节拍
    last_wake_ = static_cast<std::uint32_t>(xTaskGetTickCount());
    return true;
}

bool PeriodicSleep::sleep() noexcept
{
    TickType_t last_wake = static_cast<TickType_t>(last_wake_);
    // 错过的周期点不睡、返回 false；xTaskDelayUntil 无论睡不睡都会把周期点前进一个
    const BaseType_t delayed = xTaskDelayUntil(&last_wake, static_cast<TickType_t>(period_));
    last_wake_ = static_cast<std::uint32_t>(last_wake);
    return delayed != pdFALSE;
}

void sleep_for(Microseconds duration) noexcept
{
    vTaskDelay(freertos_os::to_ticks(duration));
}

void begin_main_loop() noexcept
{
    // RTOS 上由内核启动调度器，不需要打开中断
}

void idle() noexcept
{
    // RTOS 上空闲任务自己跑，不需要推进什么
}

} // namespace hal::os

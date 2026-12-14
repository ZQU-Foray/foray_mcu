// FreeRTOS 在 DM-MC01 上的接入：默认任务、SysTick、静态内存与栈溢出钩子。
// 裸机固件也编译这个文件，但内核不启动，SysTick 只推进 HAL 时基。
#include "rtos.hpp"

#include "FreeRTOS.h"
#include "boot/boot.h"
#include "mx_hal_def.h" // HAL_CORTEX_SYSTICK_Callback 的声明（C 链接）
#include "port.hpp"
#include "task.h"
#include "timers.h"

#include <array>
#include <cstdint>

namespace
{

static_assert(configMAX_SYSCALL_INTERRUPT_PRIORITY == port::FRAMEWORK_PRIORITY << (8U - __NVIC_PRIO_BITS),
              "内核与 hal::os::CriticalSection 要屏蔽到同一条优先级线");
static_assert(configPRIO_BITS == __NVIC_PRIO_BITS, "中断优先级的位数与芯片不一致");

// 与 DM-MC02 的默认任务相同
constexpr UBaseType_t DEFAULT_TASK_PRIORITY{24U};
constexpr std::uint32_t DEFAULT_TASK_STACK_WORDS{512U};

StaticTask_t g_default_task;
std::array<StackType_t, DEFAULT_TASK_STACK_WORDS> g_default_task_stack;
StaticTask_t g_idle_task;
std::array<StackType_t, configMINIMAL_STACK_SIZE> g_idle_task_stack;
StaticTask_t g_timer_task;
std::array<StackType_t, configTIMER_TASK_STACK_DEPTH> g_timer_task_stack;

// 栈溢出的任务名，调试器可读
const char *volatile g_overflowed_task{nullptr};

void default_task(void * /*argument*/)
{
    for (;;)
    {
        boot_run();
        vTaskDelay(1U);
    }
}

} // namespace

void port::run_rtos() noexcept
{
    (void)xTaskCreateStatic(default_task,
                            "default",
                            DEFAULT_TASK_STACK_WORDS,
                            nullptr,
                            DEFAULT_TASK_PRIORITY,
                            g_default_task_stack.data(),
                            &g_default_task);
    vTaskStartScheduler();
}

// 生成的 SysTick_Handler 先推进 HAL 时基，再调这里；两者的节拍都是 1 ms。
// 函数体与移植层自己的 SysTick_Handler 相同（那一个被改名，见板级 CMakeLists.txt）。
void HAL_CORTEX_SYSTICK_Callback(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED)
    {
        return;
    }
    const std::uint32_t saved_mask = portSET_INTERRUPT_MASK_FROM_ISR();
    const BaseType_t switch_required = xTaskIncrementTick();
    portCLEAR_INTERRUPT_MASK_FROM_ISR(saved_mask);
    portYIELD_FROM_ISR(switch_required);
}

void vApplicationGetIdleTaskMemory(StaticTask_t **task, StackType_t **stack, std::uint32_t *stack_words)
{
    *task = &g_idle_task;
    *stack = g_idle_task_stack.data();
    *stack_words = g_idle_task_stack.size();
}

void vApplicationGetTimerTaskMemory(StaticTask_t **task, StackType_t **stack, std::uint32_t *stack_words)
{
    *task = &g_timer_task;
    *stack = g_timer_task_stack.data();
    *stack_words = g_timer_task_stack.size();
}

void vApplicationStackOverflowHook(TaskHandle_t /*task*/, char *name)
{
    g_overflowed_task = name;
    configASSERT(false);
}

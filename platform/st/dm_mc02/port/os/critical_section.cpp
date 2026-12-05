// hal::os 临界区与 OS 实现的板级钩子在 DM-MC02 上的实现。
// 屏蔽框架中断：把 BASEPRI 抬到框架线（FreeRTOS 的 configMAX_SYSCALL_INTERRUPT_PRIORITY，优先级 5），
// 优先级 0–4 的中断照常响应。等价于 FreeRTOS 的 portSET_INTERRUPT_MASK_FROM_ISR /
// portCLEAR_INTERRUPT_MASK_FROM_ISR：保存原值、析构时写回，所以可以嵌套，任务与中断里都能用。
// 不用 taskENTER_CRITICAL：它只能在任务里用，而且按嵌套计数开关中断，不保存原状态。
//
// 另有两个只给 OS 实现用的钩子（声明在 platform/os/os_port.hpp）：
// critical_section_active() 查 BASEPRI，unmask_framework_interrupts() 把它清零。
#include "hal/os/critical_section.hpp"
#include "os_port.hpp"

#include "FreeRTOS.h"  // configMAX_SYSCALL_INTERRUPT_PRIORITY
#include "stm32h7xx.h" // CMSIS：__get_BASEPRI、__set_BASEPRI_MAX、__set_BASEPRI

namespace hal::os
{

CriticalSection::CriticalSection() noexcept : saved_state_{__get_BASEPRI()}
{
    // BASEPRI_MAX 只会把屏蔽抬高、不会降低：已经在更严的屏蔽里时保持不变
    __set_BASEPRI_MAX(configMAX_SYSCALL_INTERRUPT_PRIORITY);
    // 与 FreeRTOS 的 ulPortRaiseBASEPRI 相同：保证后面的指令执行时屏蔽已经生效
    __ISB();
    __DSB();
}

CriticalSection::~CriticalSection()
{
    __set_BASEPRI(saved_state_);
}

} // namespace hal::os

namespace port::os
{

bool critical_section_active() noexcept
{
    return __get_BASEPRI() != 0U;
}

void unmask_framework_interrupts() noexcept
{
    // 内核启动前的临界区把 BASEPRI 留在框架线上；裸机运行器不返回，这里按进入前的样子清零。
    // 与构造函数里的写法一致：写完补一条 ISB，保证后面的指令执行时屏蔽已经生效。
    __set_BASEPRI(0U);
    __ISB();
}

} // namespace port::os

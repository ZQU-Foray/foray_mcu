#ifndef PLATFORM_OS_OS_PORT_HPP
#define PLATFORM_OS_OS_PORT_HPP

// OS 实现需要的板级钩子（platform/os 的私有头，只给 OS 实现与各板的 port 用）。
//
// 和芯片相关的部分留在板级 port：时基、临界区（hal::os 的契约实现）与这里的两个钩子。
// 和芯片无关的 OS 对象在 platform/os 下按 OS 各一份实现，它们经这两个钩子与自己平台的临界区打交道。
// DM-MC02 的实现在 platform/st/dm_mc02/port/os/critical_section.cpp（Cortex-M7 的 BASEPRI）。

namespace port::os
{

/**
 * @brief 现在是否在 hal::os::CriticalSection 内（屏蔽着框架中断）。
 * @note OS 实现用来查误用（在临界区内调用会阻塞的 RTOS API）。任务与框架中断里都能调用，不阻塞。
 */
[[nodiscard]] bool critical_section_active() noexcept;

/**
 * @brief 打开框架中断：清掉内核启动前遗留的屏蔽。
 * @note 只由裸机实现的 begin_main_loop() 调用一次。FreeRTOS 的 Cortex-M 移植在内核启动前进出临界区后
 *       不恢复 BASEPRI，裸机运行器不返回，不清掉就收不到任何框架中断。任务里调用，不阻塞。
 */
void unmask_framework_interrupts() noexcept;

} // namespace port::os

#endif // PLATFORM_OS_OS_PORT_HPP

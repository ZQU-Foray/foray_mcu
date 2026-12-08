#ifndef PLATFORM_ST_DM_MC01_PORT_RTOS_RTOS_HPP
#define PLATFORM_ST_DM_MC01_PORT_RTOS_RTOS_HPP

// FreeRTOS 在 DM-MC01 上的启动，只给 port/main.cpp 用。

namespace port
{

/**
 * @brief 建默认任务（优先级 24，每 1 ms 调一次 boot_run()）并启动内核。
 * @note 在 boot_init_rtos() 成功返回之后调用一次。正常时不返回；返回说明内核没能启动。
 */
void run_rtos() noexcept;

} // namespace port

#endif // PLATFORM_ST_DM_MC01_PORT_RTOS_RTOS_HPP

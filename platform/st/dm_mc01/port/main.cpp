// DM-MC01 的入口。CubeMX2 导出的 main.c 没有 USER CODE 区，不参加编译，由这里代替：
// 生成的系统初始化 → boot_init()（外设与能力）→ boot_init_rtos()（建任务）→ 启动 FreeRTOS。
// 裸机固件在 boot_init_rtos() 里进入主循环，不返回。
#include "boot/boot.h"
#include "mx_system.h"
#include "rtos/rtos.hpp"

#include <cstdint>

namespace
{

enum class BootStage : std::uint8_t
{
    SYSTEM_INIT = 0U, // mx_system_init() 没有完成或失败
    BOOT_INIT = 1U,   // boot_init() 没有完成或失败
    RUNNING = 2U,     // 任务或裸机主循环在运行
    STOPPED = 3U      // 运行器拒绝启动，或内核没能启动
};

// 停在哪一步，调试器可读
volatile BootStage g_boot_stage{BootStage::SYSTEM_INIT};

[[noreturn]] void halt() noexcept
{
    for (;;)
    {
        __NOP();
    }
}

} // namespace

int main()
{
    if (mx_system_init() != SYSTEM_OK)
    {
        halt();
    }
    g_boot_stage = BootStage::BOOT_INIT;
    if (!boot_init())
    {
        halt();
    }
    g_boot_stage = BootStage::RUNNING;
    if (boot_init_rtos())
    {
        port::run_rtos();
    }
    g_boot_stage = BootStage::STOPPED;
    halt();
}

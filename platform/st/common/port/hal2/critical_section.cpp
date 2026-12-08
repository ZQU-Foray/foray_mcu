// hal::os 临界区与 OS 实现的板级钩子（声明在 platform/os/os_port.hpp），Cortex-M33 上用 BASEPRI。
// 框架线是优先级 5：生成代码把全部外设中断配在 5，SysTick（HAL 时基）是 15，都会被屏蔽；0–4 照常响应。
// 保存原值、析构时写回，所以可以嵌套，任务与中断里都能用。
#include "hal/os/critical_section.hpp"
#include "os_port.hpp"

#include "mx_hal_def.h" // CMSIS：__NVIC_PRIO_BITS、__get_BASEPRI、__set_BASEPRI_MAX

#include <cstdint>

namespace
{

constexpr std::uint32_t FRAMEWORK_PRIORITY{5U};
constexpr std::uint32_t FRAMEWORK_BASEPRI{FRAMEWORK_PRIORITY << (8U - __NVIC_PRIO_BITS)};

} // namespace

namespace hal::os
{

CriticalSection::CriticalSection() noexcept : saved_state_{__get_BASEPRI()}
{
    // BASEPRI_MAX 只会把屏蔽抬高、不会降低：已经在更严的屏蔽里时保持不变
    __set_BASEPRI_MAX(FRAMEWORK_BASEPRI);
    // 保证后面的指令执行时屏蔽已经生效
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
    __set_BASEPRI(0U);
    __ISB();
}

} // namespace port::os

// 宿主上替 DM-MC02 的 port 提供裸机实现要的东西（见 fake_port.hpp）。
#include "fake_port.hpp"

#include "hal/os/critical_section.hpp"
#include "os_port.hpp"

namespace
{

hal::os::Microseconds g_now_us{0U}; // 下一次 now_us() 返回它，然后前进 1 µs
std::uint32_t g_unmask_count{0U};
std::uint32_t g_critical_depth{0U};

} // namespace

namespace hal::os
{

Microseconds now_us() noexcept
{
    const Microseconds now = g_now_us;
    ++g_now_us;
    return now;
}

CriticalSection::CriticalSection() noexcept : saved_state_{g_critical_depth}
{
    ++g_critical_depth;
}

CriticalSection::~CriticalSection()
{
    g_critical_depth = saved_state_;
}

} // namespace hal::os

namespace port::os
{

bool critical_section_active() noexcept
{
    return g_critical_depth != 0U;
}

void unmask_framework_interrupts() noexcept
{
    ++g_unmask_count;
}

} // namespace port::os

namespace fake
{

void set_now_us(hal::os::Microseconds now) noexcept
{
    g_now_us = now;
}

std::uint32_t unmask_count() noexcept
{
    return g_unmask_count;
}

std::uint32_t critical_depth() noexcept
{
    return g_critical_depth;
}

} // namespace fake

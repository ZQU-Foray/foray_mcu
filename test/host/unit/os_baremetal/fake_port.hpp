#ifndef TEST_HOST_UNIT_OS_BAREMETAL_FAKE_PORT_HPP
#define TEST_HOST_UNIT_OS_BAREMETAL_FAKE_PORT_HPP

#include "hal/os/clock.hpp"

#include <cstdint>

// 宿主上替板级 port 提供裸机实现要的东西：时基、临界区与两个板级钩子（见 platform/os/os_port.hpp）。
// - 时间只有一个计数器，每读一次 now_us() 前进 1 µs：裸机实现的忙等（Signal::wait、PeriodicSleep、
//   sleep_for、带超时的 queue）在宿主上也会结束；边界时刻用 set_now_us() 直接拨；
// - 临界区只记嵌套深度：宿主测试是单线程的，不需要真的互斥；
// - unmask_framework_interrupts() 只计数，用来确认 begin_main_loop() 调了它。

namespace fake
{

/** 直接设定计数器（下一次 now_us() 返回 now，然后前进 1 µs）。 */
void set_now_us(hal::os::Microseconds now) noexcept;

/** unmask_framework_interrupts() 被调用的次数。 */
[[nodiscard]] std::uint32_t unmask_count() noexcept;

/** 临界区嵌套深度，0 表示不在临界区内。 */
[[nodiscard]] std::uint32_t critical_depth() noexcept;

} // namespace fake

#endif // TEST_HOST_UNIT_OS_BAREMETAL_FAKE_PORT_HPP

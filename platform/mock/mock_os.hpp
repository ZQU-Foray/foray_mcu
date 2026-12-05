#ifndef PLATFORM_MOCK_MOCK_OS_HPP
#define PLATFORM_MOCK_MOCK_OS_HPP

#include "hal/os/clock.hpp"

#include <cstdint>

// 宿主测试控制 hal_os 替身的接口。全部函数线程安全。
// - 时间由测试推进，不随真实时间走；推进时间会叫醒正在等待的线程，让它们重新检查超时，
//   并执行到期的定时器回调（回调在推进时间的线程里跑）。
// - 临界区是一把进程内的递归锁：同一时刻只有一个线程在临界区内，对应单核上关中断的效果。
// - Signal、互斥、队列、定时器检查误用：在临界区内调用、两个线程同时等同一个 Signal、互斥重入或
//   非持有者放锁时，打印原因并 abort()。
// - 任何阻塞等了 10 s 真实时间还没被叫醒，说明测试漏了叫醒或推进时间，打印原因并 abort()，避免测试挂起。
// - 线程用 std::thread 实现，永不 join；有线程的用例要单独一个进程，结束时用 std::_Exit(0) 退出。
// 状态是进程内全局的，测试开始时调用 reset()。

namespace mock
{

/** 恢复初始状态：时间 0、各项计数清零、threads_supported() 恢复为 true。调用时不能有线程在临界区内或在等待。 */
void reset() noexcept;

/** 设置当前时刻，并叫醒正在等待的线程、执行到期的定时器回调。用于设定起点，如测试回绕。 */
void set_now_us(hal::os::Microseconds now) noexcept;

/** 时间前进 delta，并叫醒正在等待的线程、执行到期的定时器回调。 */
void advance_us(hal::os::Microseconds delta) noexcept;

/** 调用线程的临界区嵌套深度，0 表示不在临界区内。 */
[[nodiscard]] std::uint32_t critical_depth() noexcept;

/** reset() 之后所有线程进入临界区的总次数。 */
[[nodiscard]] std::uint32_t critical_entry_count() noexcept;

/** 正在阻塞等待的线程数（Signal、互斥、队列、周期睡眠、sleep_for 都算）。测试用它确认等待者已经睡下，再叫醒或推进时间。 */
[[nodiscard]] std::uint32_t waiting_count() noexcept;

/** 设置 threads_supported() 的返回值：false 时运行器走裸机路径。reset() 恢复为 true。 */
void set_threads_supported(bool supported) noexcept;

/** begin_main_loop() 被调用的次数：确认运行器的裸机路径进主循环前调了它。 */
[[nodiscard]] std::uint32_t begin_main_loop_count() noexcept;

/** idle() 被调用的次数：确认运行器的裸机路径在没就绪任务时调了它。 */
[[nodiscard]] std::uint32_t idle_count() noexcept;

} // namespace mock

#endif // PLATFORM_MOCK_MOCK_OS_HPP

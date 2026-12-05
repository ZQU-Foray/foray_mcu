#ifndef HAL_OS_TIMER_HPP
#define HAL_OS_TIMER_HPP

#include "hal/os/clock.hpp"

#include <array>
#include <cstddef>

// 最小 OS 契约：软件定时器。
// 到期时在定时器上下文里执行回调：RTOS 实现是定时器任务（优先级低于全部框架任务），
// 裸机是任务运行器主循环的空闲时刻（idle()），由实现按时间推进。
// 回调里不得阻塞，也不得调用会阻塞的函数（互斥、队列、Signal 的带超时形式）；可以 start()、stop() 自己。
//
// 对象不拷贝、不移动，构造函数是 constexpr：可以常量初始化，作全局对象时不依赖构造顺序、
// 全部成员零初值时放在 .bss，不占 Flash。

namespace hal::os
{

/** 定时器回调：在定时器上下文里执行，context 是 init() 时给的指针。 */
using TimerCallback = void (*)(void *context) noexcept;

/** 定时器的预留存储（字节），给实现核对自己的结构放得下用。 */
inline constexpr std::size_t TIMER_STORAGE_BYTES{64U};

/**
 * @brief 一次或周期性的软件定时器：init() 之后 start() 开始计时，stop() 停。
 *
 * 定时器不占线程：回调由实现按时间推进（见文件开头）。只在任务里 init()、start()、stop()。
 */
class Timer final
{
  public:
    constexpr Timer() noexcept = default;

    Timer(const Timer &) = delete;
    Timer &operator=(const Timer &) = delete;
    Timer(Timer &&) = delete;
    Timer &operator=(Timer &&) = delete;
    ~Timer() = default;

    /**
     * @brief 建立定时器并登记回调，此时还没开始计时。
     * @param callback 到期时调用；为空时返回 false。
     * @param context 原样传给回调的指针，可以为空。
     * @return false：已经 init 过、callback 为空，或内核建不出来。
     * @note 在 boot_init_rtos() 里或任务里调用，不在 boot_init() 里（内核启动前不能调 RTOS）；
     *       不能在中断里调用，不阻塞。对象要是静态存储（全局或 static）：init() 之后实现一直引用它
     *       （裸机与 mock 把它挂进链表，不再摘下）；宿主测试结束前要 stop()。
     */
    [[nodiscard]] bool init(TimerCallback callback, void *context) noexcept;

    /**
     * @brief 开始计时；已经在走的定时器重新开始（周期点从现在算起）。
     * @param period 周期或一次性定时器的延时（µs）。
     * @param periodic true：每 period 调一次；false：只调一次。
     * @return false：没 init 就用、period 为 0、period 不是实现调度粒度的整数倍，或内核排不下这条命令。
     * @note 任务里调用，不阻塞；不能在中断里调用。
     */
    [[nodiscard]] bool start(Microseconds period, bool periodic) noexcept;

    /**
     * @brief 停止计时；没在走的定时器不影响。
     * @return false：没 init 就用，或内核排不下这条命令。
     * @note 任务里调用，不阻塞；不能在中断里调用。
     */
    [[nodiscard]] bool stop() noexcept;

  private:
    // 实现私有的状态，只由实现读写。RTOS 实现放自己的定时器控制块，裸机与 mock 各自解释。
    alignas(8) std::array<std::byte, TIMER_STORAGE_BYTES> storage_{};
    void *handle_{nullptr}; // init() 成功后不为空
    TimerCallback callback_{nullptr};
    void *context_{nullptr};
};

} // namespace hal::os

#endif // HAL_OS_TIMER_HPP

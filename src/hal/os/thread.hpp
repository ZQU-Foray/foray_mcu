#ifndef HAL_OS_THREAD_HPP
#define HAL_OS_THREAD_HPP

#include "hal/os/clock.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// 最小 OS 契约：线程、周期睡眠与主循环的两个钩子。
// 有内核的实现（固件里是 RTOS，宿主测试是替身）能建线程；裸机实现 threads_supported() 为 false，
// 由任务运行器的裸机路径在主循环里按任务表轮询，Thread、PeriodicSleep 用不到。
//
// 线程只给任务运行器、platform 与测试用；能力、驱动、算法库不建线程（能力只有 init/step）。
// 对象都不拷贝、不移动，构造函数是 constexpr：可以常量初始化，作全局对象时不依赖构造顺序、
// 全部成员零初值时放在 .bss，不占 Flash。

namespace hal::os
{

/** 线程优先级：数字越大越高，与 RTOS 的优先级一一对应。 */
using Priority = std::uint8_t;

/** 最低优先级：高于空闲任务。 */
inline constexpr Priority LOWEST_PRIORITY{1U};
/** 最高优先级：不超过契约的上限 31。 */
inline constexpr Priority HIGHEST_PRIORITY{31U};

/** 栈的单位：一个字，等于 RTOS 的栈元素宽度。 */
using StackWord = std::uint32_t;

/** 线程栈的最小字数。 */
inline constexpr std::uint32_t MIN_STACK_WORDS{128U};

/** 线程控制块的预留存储（字节），给实现核对自己的结构放得下用。 */
inline constexpr std::size_t THREAD_STORAGE_BYTES{128U};

/** 线程入口：在一个新线程里执行，返回后线程结束。 */
using ThreadEntry = void (*)(void *argument) noexcept;

/**
 * @brief 这个实现能不能建线程。有内核的实现为 true，裸机为 false。
 * @note 任务与框架中断里都能调用，不阻塞。
 */
[[nodiscard]] bool threads_supported() noexcept;

/**
 * @brief 一个线程：静态分配的栈与控制块，start() 一次后线程一直运行到入口返回。
 *
 * 栈由调用方给出（静态存储，字对齐），线程活着的时候归它用；本对象只保存控制块的存储。
 * 不可拷贝、不可移动；可以常量初始化，作全局对象时放在 .bss。
 */
class Thread final
{
  public:
    constexpr Thread() noexcept = default;

    Thread(const Thread &) = delete;
    Thread &operator=(const Thread &) = delete;
    Thread(Thread &&) = delete;
    Thread &operator=(Thread &&) = delete;
    ~Thread() = default;

    /**
     * @brief 建一个线程并让它就绪。
     * @param name 线程名（字符串字面量，可以有长度限制）；只用于调试。
     * @param entry 入口函数；返回后线程结束。
     * @param argument 传给 entry 的参数，原样保管。
     * @param priority 在 [LOWEST_PRIORITY, HIGHEST_PRIORITY] 内。
     * @param stack 栈的起始地址，静态存储；线程活着时不能释放。
     * @param stack_words 栈的字数，不小于 MIN_STACK_WORDS。
     * @return 下面任一种返回 false：已经 start 过、entry 或 stack 为空、
     *         stack_words 小于 MIN_STACK_WORDS、priority 超出范围、实现不支持线程、内核建不出来。
     * @note 在 boot_init_rtos() 里或任务里调用，不在 boot_init() 里（内核启动前不能调 RTOS）；
     *       不能在中断里调用，不阻塞。
     */
    [[nodiscard]] bool start(const char *name,
                             ThreadEntry entry,
                             void *argument,
                             Priority priority,
                             StackWord *stack,
                             std::uint32_t stack_words) noexcept;

    /**
     * @brief 栈的历史最少剩余（字）。调试与观测用。
     * @return 从 start 到现在的最小剩余字数；还没 start 时返回 0。
     * @note 任务里调用，不阻塞。
     */
    [[nodiscard]] std::uint32_t stack_free_words() const noexcept;

  private:
    // 实现私有的状态，只由实现读写。RTOS 实现放自己的任务控制块，裸机与 mock 各自解释。
    alignas(8) std::array<std::byte, THREAD_STORAGE_BYTES> storage_{};
    void *handle_{nullptr}; // start() 成功后不为空
    ThreadEntry entry_{nullptr};
    void *argument_{nullptr};
};

/**
 * @brief 固定周期的等待：以 start() 的时刻为起点，每次 sleep() 睡到下一个周期点。
 *
 * 只在有线程的实现上用；一个对象只在一个线程里用。周期点按周期累加，错过的周期点不睡、照常前进，
 * 所以两次醒来之间不会因为上一轮超时把周期越拖越长（与 RTOS 的周期延时同语义）。
 */
class PeriodicSleep final
{
  public:
    constexpr PeriodicSleep() noexcept = default;

    PeriodicSleep(const PeriodicSleep &) = delete;
    PeriodicSleep &operator=(const PeriodicSleep &) = delete;
    PeriodicSleep(PeriodicSleep &&) = delete;
    PeriodicSleep &operator=(PeriodicSleep &&) = delete;
    ~PeriodicSleep() = default;

    /**
     * @brief 以现在为起点、period 为周期。
     * @return period 为 0、或不是实现调度粒度的整数倍时返回 false。
     * @note 任务里调用，不阻塞。
     */
    [[nodiscard]] bool start(Microseconds period) noexcept;

    /**
     * @brief 睡到下一个周期点。
     * @return true：睡到了周期点；false：这个周期点已经过了（不睡），周期点照常前进一个周期。
     * @note 任务里调用，会阻塞到周期点。
     */
    [[nodiscard]] bool sleep() noexcept;

  private:
    std::uint32_t last_wake_{0U}; // 由实现解释（RTOS 实现：节拍；裸机与 mock：µs）
    std::uint32_t period_{0U};    // 同上
};

/**
 * @brief 当前线程睡至少 duration。
 * @note 任务里调用，会阻塞；实际等待不少于 duration，按实现的调度粒度向上取整。
 */
void sleep_for(Microseconds duration) noexcept;

/**
 * @brief 进入主循环之前调用一次。
 * @note 只给任务运行器的裸机路径：裸机实现在这里打开框架中断（内核启动前的临界区把它们屏蔽了），
 *       其他实现什么也不做。任务里调用，不阻塞。
 */
void begin_main_loop() noexcept;

/**
 * @brief 主循环里没有就绪任务时调用。
 * @note 只给任务运行器的裸机路径：裸机实现在这里推进软件定时器，其他实现什么也不做。
 *       任务里调用，不阻塞，不得调用会阻塞的函数。
 */
void idle() noexcept;

} // namespace hal::os

#endif // HAL_OS_THREAD_HPP

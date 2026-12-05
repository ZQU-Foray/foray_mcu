#ifndef HAL_OS_MUTEX_HPP
#define HAL_OS_MUTEX_HPP

#include "hal/os/clock.hpp"

#include <array>
#include <cstddef>

// 最小 OS 契约：互斥。
// 带优先级继承的互斥量，用来保护多个任务共享的数据；不能递归，只在任务里用。
// 中断里、临界区内都不需要互斥：单核上临界区已经屏蔽了框架中断与任务切换。
// 实现：RTOS 实现用带优先级继承的互斥量，裸机与 mock 各自解释。
//
// 对象不拷贝、不移动，构造函数是 constexpr：可以常量初始化，作全局对象时不依赖构造顺序、
// 全部成员零初值时放在 .bss，不占 Flash。

namespace hal::os
{

/** 互斥量的预留存储（字节），给实现核对自己的结构放得下用。 */
inline constexpr std::size_t MUTEX_STORAGE_BYTES{96U};

/**
 * @brief 互斥量：init() 之后由持有者 lock()、unlock()，同一时刻只有一个持有者。
 *
 * 不能递归：同一线程再 lock() 是误用。带优先级继承：等锁的低优先级线程临时继承持有者的优先级，
 * 避免优先级反转。只在任务里用，不能在框架中断里、CriticalSection 内用。
 */
class Mutex final
{
  public:
    constexpr Mutex() noexcept = default;

    Mutex(const Mutex &) = delete;
    Mutex &operator=(const Mutex &) = delete;
    Mutex(Mutex &&) = delete;
    Mutex &operator=(Mutex &&) = delete;
    ~Mutex() = default;

    /**
     * @brief 建立互斥量。
     * @return false：已经 init 过，或内核建不出来。
     * @note 在 boot_init_rtos() 里或任务里调用，不在 boot_init() 里（内核启动前不能调 RTOS）；
     *       不能在中断里调用，不阻塞。
     */
    [[nodiscard]] bool init() noexcept;

    /**
     * @brief 取锁。
     * @param timeout 最长等待时间（µs）。NO_WAIT 只试一次，WAIT_FOREVER 一直等。
     *        超时返回时实际等待不少于 timeout，按实现的调度粒度向上取整。
     * @return true：拿到了锁；false：超时，或者没 init 就用。
     * @note 任务里调用，会阻塞；不能在中断里、CriticalSection 内调用。同一线程已经持有时是误用。
     */
    [[nodiscard]] bool lock(Microseconds timeout) noexcept;

    /**
     * @brief 放锁。
     * @note 任务里调用，不阻塞；只能由持有者调用，否则是误用。
     */
    void unlock() noexcept;

  private:
    // 实现私有的状态，只由实现读写。RTOS 实现放自己的互斥量控制块，裸机与 mock 各自解释。
    alignas(8) std::array<std::byte, MUTEX_STORAGE_BYTES> storage_{};
    void *handle_{nullptr}; // init() 成功后不为空
};

/**
 * @brief 互斥量的 RAII 守卫：构造时 lock(WAIT_FOREVER)，析构时持有才 unlock()。
 *
 * 不可拷贝、不可移动；locked() 为 false 说明没拿到锁，此时析构不解锁。
 */
class MutexLock final
{
  public:
    /** @note 任务里构造，会阻塞到拿到锁。 */
    explicit MutexLock(Mutex &mutex) noexcept : mutex_{&mutex}, locked_{mutex.lock(WAIT_FOREVER)} {}

    ~MutexLock()
    {
        if (locked_)
        {
            mutex_->unlock();
        }
    }

    MutexLock(const MutexLock &) = delete;
    MutexLock &operator=(const MutexLock &) = delete;
    MutexLock(MutexLock &&) = delete;
    MutexLock &operator=(MutexLock &&) = delete;

    /** 是否拿到了锁。 */
    [[nodiscard]] bool locked() const noexcept
    {
        return locked_;
    }

  private:
    Mutex *mutex_;
    bool locked_;
};

} // namespace hal::os

#endif // HAL_OS_MUTEX_HPP

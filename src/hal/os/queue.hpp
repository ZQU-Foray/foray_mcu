#ifndef HAL_OS_QUEUE_HPP
#define HAL_OS_QUEUE_HPP

#include "hal/os/clock.hpp"

#include <array>
#include <cstddef>
#include <type_traits>

// 最小 OS 契约：队列。
// 先进先出的元素通道：满了 send() 等到有空位，空了 receive() 等到有元素，都按超时醒来。
// 多个任务可以同时 send、同时 receive；中断里只能 send(item, NO_WAIT)。
// 与 utils::SpscQueue 的区别：能阻塞、能多对多，代价是要经 OS 实现（RTOS 队列、裸机环形缓冲）。
//
// 元素按字节拷贝，所以 T 必须可平凡拷贝；元素存储是模板成员（静态、按字节计），控制部分是不带类型的
// QueueCore，函数由实现在链接期提供。对象不拷贝、不移动，可以常量初始化。

namespace hal::os
{

/** 队列控制部分的预留存储（字节），给实现核对自己的结构放得下用。 */
inline constexpr std::size_t QUEUE_STORAGE_BYTES{96U};

/**
 * @brief 队列的非模板部分：控制块与收发。直接用 Queue<T, N>，不直接用这个类。
 *
 * 元素的存储由调用方给出（Queue 的成员），init() 时交给实现；实现只按字节拷贝元素。
 */
class QueueCore final
{
  public:
    constexpr QueueCore() noexcept = default;

    QueueCore(const QueueCore &) = delete;
    QueueCore &operator=(const QueueCore &) = delete;
    QueueCore(QueueCore &&) = delete;
    QueueCore &operator=(QueueCore &&) = delete;
    ~QueueCore() = default;

    /**
     * @brief 建立队列。
     * @param buffer 元素存储，至少 item_size × capacity 字节，对齐到元素的对齐。
     * @param item_size 一个元素的字节数。
     * @param capacity 元素个数。
     * @return false：已经 init 过、buffer 为空、item_size 或 capacity 为 0、内核建不出来。
     * @note 在 boot_init_rtos() 里或任务里调用，不在 boot_init() 里（内核启动前不能调 RTOS）；
     *       不能在中断里调用，不阻塞。
     */
    [[nodiscard]] bool init(std::byte *buffer, std::size_t item_size, std::size_t capacity) noexcept;

    /**
     * @brief 放入一个元素。
     * @param item 元素的地址，按 item_size 字节拷贝。
     * @param timeout 队列满时最长等多久（µs）。NO_WAIT 只试一次，WAIT_FOREVER 一直等。
     * @return true：放进去了；false：超时，或者没 init 就用。
     * @note 任务里调用会阻塞；框架中断里只能 NO_WAIT，否则是误用。
     */
    [[nodiscard]] bool send(const void *item, Microseconds timeout) noexcept;

    /**
     * @brief 取出一个元素。
     * @param item 接元素的地址，按 item_size 字节拷贝。
     * @param timeout 队列空时最长等多久（µs）。NO_WAIT 只试一次，WAIT_FOREVER 一直等。
     * @return true：取到一个元素；false：超时，或者没 init 就用。
     * @note 只能在任务里调用，不能在中断里；会阻塞。
     */
    [[nodiscard]] bool receive(void *item, Microseconds timeout) noexcept;

    /**
     * @brief 现在排队的元素个数。
     * @note 任务与框架中断里都能调用，不阻塞；没 init 时返回 0。
     */
    [[nodiscard]] std::size_t size() const noexcept;

  private:
    // 实现私有的状态，只由实现读写。RTOS 实现放自己的队列控制块，裸机与 mock 各自解释。
    alignas(8) std::array<std::byte, QUEUE_STORAGE_BYTES> storage_{};
    void *handle_{nullptr}; // init() 成功后不为空
};

/**
 * @brief 容量为 N 的队列，元素类型 T（可平凡拷贝）。
 *
 * 元素存储是字节数组而不是 std::array<T, N>：后者要求 T 能在 constexpr 构造里值初始化。
 * 元素个数与大小由 static_assert 检查。
 */
template <typename T, std::size_t N>
class Queue final
{
    static_assert(std::is_trivially_copyable_v<T>, "队列按字节拷贝元素");
    static_assert(N > 0U, "容量不能为 0");

  public:
    constexpr Queue() noexcept = default;

    Queue(const Queue &) = delete;
    Queue &operator=(const Queue &) = delete;
    Queue(Queue &&) = delete;
    Queue &operator=(Queue &&) = delete;
    ~Queue() = default;

    /** @brief 建立队列。规则同 QueueCore::init()。 */
    [[nodiscard]] bool init() noexcept
    {
        return core_.init(buffer_.data(), sizeof(T), N);
    }

    /** @brief 放入一个元素。规则同 QueueCore::send()。 */
    [[nodiscard]] bool send(const T &item, Microseconds timeout) noexcept
    {
        return core_.send(&item, timeout);
    }

    /** @brief 取出一个元素。规则同 QueueCore::receive()。 */
    [[nodiscard]] bool receive(T &item, Microseconds timeout) noexcept
    {
        return core_.receive(&item, timeout);
    }

    /** @brief 现在排队的元素个数。规则同 QueueCore::size()。 */
    [[nodiscard]] std::size_t size() const noexcept
    {
        return core_.size();
    }

  private:
    QueueCore core_;
    alignas(T) std::array<std::byte, sizeof(T) * N> buffer_{};
};

} // namespace hal::os

#endif // HAL_OS_QUEUE_HPP

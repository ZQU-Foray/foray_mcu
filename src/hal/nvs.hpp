#ifndef HAL_NVS_HPP
#define HAL_NVS_HPP

#include "hal/os/clock.hpp"

#include <cstddef>
#include <cstdint>

// 硬件契约：非易失存储区（一块可以反复擦写的 Flash 区）。接口由 port 实现，宿主测试由 platform/mock 实现；
// 对象由各板的 board.hpp 给出。

namespace hal::nvs
{

enum class Result : std::uint8_t
{
    OK = 0U,               // 成功
    NOT_READY = 1U,        // hal::init() 还没成功，或这块板的这一区没有实现
    INVALID_ARGUMENT = 2U, // 指针为空、长度为 0 或超出这一区
    NOT_ALIGNED = 3U,      // 写偏移或长度不是 write_granularity() 的整数倍
    NOT_ERASED = 4U,       // 要写的位置不是擦除态，必须先整区擦除
    UNSUPPORTED = 5U,      // 这块板没有实现这一区
    ERROR = 6U,            // Flash 操作失败（写保护、ECC、供电跌落等）
    BUSY = 7U              // 存储器正在编程或擦除，或另一个调用正在用这颗芯片：什么都没做，以后再试
};

/**
 * @brief 一块非易失存储区（抽象接口）：一块可以反复擦写的 Flash 区。
 *
 * 语义按块设备来（不隐藏物理约束，上层的日志式记录要自己利用它们）：
 * - read()：读的是 Flash 里的原始内容；经总线访问的存储器只能在任务里调用，忙时返回 BUSY；
 * - write()：数据交给存储器就返回 OK，编程可能还在后台进行；只能往**擦除态**（0xFF）上写，
 *   偏移与长度都要按 write_granularity() 对齐，地址被占用时返回 NOT_ERASED，不会覆盖旧数据；
 *   一次写不跨 256 B 页：偏移与长度按 write_granularity() 对齐、长度不超过它，就不会跨；
 * - erase()：整区擦除，阻塞到擦完，只在启动期调用。前一次编程还没完成时先等它；
 * - busy()：存储器正在编程或擦除，或另一个调用正在用这颗芯片。不阻塞，任务与框架中断里都能调用；
 *   为 true 时 read()/write() 返回 BUSY。
 *
 * 掉电时最后一次写可能不完整，记录层用 CRC 兜住（零偏记录与参数快照都是追加写 + CRC）。
 * 内部 Flash 的实现同步完成，永不返回 BUSY；外部 Flash 的实现发出编程后立即返回，完成靠中断。
 *
 * 不能拷贝：能力与驱动在构造时拿引用，Config 里存指针。
 */
class Region
{
  public:
    Region(const Region &) = delete;
    Region &operator=(const Region &) = delete;

    /**
     * @brief 这一区的字节数（0 表示这块板没有这一区）。
     * @note 任务与框架中断里都能调用，不阻塞。
     */
    [[nodiscard]] virtual std::size_t size() const noexcept = 0;

    /**
     * @brief 最小可写对齐，字节数（内部 Flash 与外部 Flash 都是 32）。
     * @note 任务与框架中断里都能调用，不阻塞。
     */
    [[nodiscard]] virtual std::size_t write_granularity() const noexcept = 0;

    /**
     * @brief 存储器正在编程或擦除，或另一个调用正在用这颗芯片。
     * @note 任务与框架中断里都能调用，不阻塞。为 true 时 read()/write() 返回 BUSY。
     */
    [[nodiscard]] virtual bool busy() const noexcept = 0;

    /**
     * @brief 读原始内容。
     * @return 成功返回 OK；这块板没有这一区返回 UNSUPPORTED；存储器忙返回 BUSY；
     *         指针为空、长度为 0、offset + length 超出这一区返回 INVALID_ARGUMENT。
     * @note 只在任务里调用（外部 Flash 要经总线传输）；存储器忙时返回 BUSY，调用方下一拍再试。
     */
    [[nodiscard]] virtual Result read(std::size_t offset, std::uint8_t *data, std::size_t length) const noexcept = 0;

    /**
     * @brief 把 data 写到 offset，要求 offset 与 length 按 write_granularity() 对齐、目标已经是擦除态。
     * @return 成功返回 OK（数据已交给存储器，编程可能还在后台进行）；对齐不符返回 NOT_ALIGNED；
     *         目标不是擦除态返回 NOT_ERASED；存储器忙返回 BUSY；其余同 read()。
     * @note 在任务里调用：返回 OK 时编程可能还没完成，芯片在编程期间整个区都读不了，busy() 仍为 true。
     *       一次写不跨 256 B 页：偏移与长度按 write_granularity() 对齐、长度不超过它，就不会跨。
     */
    [[nodiscard]] virtual Result write(std::size_t offset, const std::uint8_t *data, std::size_t length) noexcept = 0;

    /**
     * @brief 把整区擦成 0xFF，阻塞到擦完。
     * @return 成功返回 OK；这块板没有这一区返回 UNSUPPORTED；另一个调用正在用这颗芯片返回 BUSY；
     *         其余失败返回 ERROR。
     * @note 只在启动期（还没有任务在跑）调用：外部 Flash 的 128 KB 区是两个 64 KB 块，约 0.3 s。
     *       前一次编程还没完成时先等它；永远不返回 BUSY 表示"正在等编程完成"。
     */
    [[nodiscard]] virtual Result erase() noexcept = 0;

  protected:
    constexpr Region() noexcept = default;
    ~Region() = default; // 非虚析构：对象不经基类删除；虚析构会把 operator delete 与 malloc 链接进固件
};

/** 启动期等一次编程的上限：手册的页编程最长约 3 ms，留余量。 */
inline constexpr hal::os::Microseconds BOOT_WAIT_LIMIT_US{50000U};

/**
 * @brief 启动期用：忙等到 busy() 为 false，最多 limit_us。
 * @return 等到了返回 true，超时返回 false。
 * @note 只在 boot_init() 里（单线程）调用。任务里遇 BUSY 应下一拍再试，不要在这里转圈。
 */
[[nodiscard]] inline bool wait_until_idle(const Region &region, hal::os::Microseconds limit_us) noexcept
{
    const hal::os::Microseconds start = hal::os::now_us();
    while (region.busy())
    {
        if (hal::os::has_elapsed(start, limit_us))
        {
            return false;
        }
    }
    return true;
}

} // namespace hal::nvs

#endif // HAL_NVS_HPP

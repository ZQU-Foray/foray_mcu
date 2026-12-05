#ifndef HAL_NVS_HPP
#define HAL_NVS_HPP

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
    ERROR = 6U             // Flash 操作失败（写保护、ECC、供电跌落等）
};

/**
 * @brief 一块非易失存储区（抽象接口）：一块 Flash 区。
 *
 * 语义按 Flash 来（不隐藏物理约束，上层的日志式记录要自己利用它们）：
 * - read()：任意偏移、任意长度，读的是 Flash 里的原始内容；任务与框架中断里都能调用，不阻塞；
 * - write()：只能往**擦除态**（0xFF）上写，偏移与长度都要按 write_granularity() 对齐（DM-MC02 为 32 B，
 *   H7 的 Flash word）；地址被占用时返回 NOT_ERASED，不会覆盖旧数据；
 * - erase()：整区擦除（一个扇区），任务里调用；DM-MC02 的 128 KB 扇区要 1–2 s，这期间 CPU 取指会停，
 *   所以只在启动期、还没有任务跑的时候调用。擦到一半掉电会让整区内容不可用（记录层用 CRC 兜住）。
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
     * @brief 最小可写对齐，字节数（DM-MC02 为 32）。
     * @note 任务与框架中断里都能调用，不阻塞。
     */
    [[nodiscard]] virtual std::size_t write_granularity() const noexcept = 0;

    /**
     * @brief 读原始内容。Flash 是内存映射的，读不阻塞，任务与框架中断里都能调用。
     * @return 成功返回 OK；这块板没有这一区返回 UNSUPPORTED；
     *         指针为空、长度为 0、offset + length 超出这一区返回 INVALID_ARGUMENT。
     */
    [[nodiscard]] virtual Result read(std::size_t offset, std::uint8_t *data, std::size_t length) const noexcept = 0;

    /**
     * @brief 把 data 写到 offset，要求 offset 与 length 按 write_granularity() 对齐、目标已经是擦除态。
     * @return 成功返回 OK；对齐不符返回 NOT_ALIGNED；目标不是擦除态返回 NOT_ERASED；其余同 read()。
     * @note 只在任务里调用。写一个 32 B 的 Flash word 约几十 µs，期间 CPU 取指会停；
     *       不要在框架中断里调用，也不要在 DMA 正在读这块 Flash 时调用。
     */
    [[nodiscard]] virtual Result write(std::size_t offset, const std::uint8_t *data, std::size_t length) noexcept = 0;

    /**
     * @brief 把整区擦成 0xFF。
     * @return 成功返回 OK；这块板没有这一区返回 UNSUPPORTED；其余失败返回 ERROR。
     * @note 只在任务里调用，而且只在启动期（还没有任务与 DMA 在跑）调用：DM-MC02 上要 1–2 s。
     */
    [[nodiscard]] virtual Result erase() noexcept = 0;

  protected:
    constexpr Region() noexcept = default;
    ~Region() = default; // 非虚析构：对象不经基类删除；虚析构会把 operator delete 与 malloc 链接进固件
};

} // namespace hal::nvs

#endif // HAL_NVS_HPP

#ifndef MIDDLEWARE_RECORD_RECORDER_HPP
#define MIDDLEWARE_RECORD_RECORDER_HPP

#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace record
{

/**
 * @brief 录制的控制块：调试器写 request 与 decimation，其余由 Recorder 写。
 * @note 调试器只写对齐的 32 位量，不停核。
 */
struct Control
{
    std::uint32_t request{0U};    // 要录的条数；写非 0 就开始新的一段（录到一半也重来）
    std::uint32_t decimation{1U}; // 每几次 push() 录一条（0 按 1）
    std::uint32_t count{0U};      // 本段已录的条数
    std::uint32_t target{0U};     // 本段要录的条数（不超过容量）
    std::uint32_t every{1U};      // 本段的抽样间隔
    std::uint32_t sequence{0U};   // 每开始一段加 1，工具靠它认出新的一份
};

/**
 * @brief 录制缓冲：能力每次有新数据就 push()，开始、抽样、录满由这里管。
 *
 * 缓冲由组合根给（init 的指针与容量），导出仍经调试器（EmberProbe 按变量路径与 DWARF 读缓冲，
 * CSV 的列名就是 T 的字段名）。
 *
 * - 调试器写 `control.request`（条数）与 `control.decimation`；非 0 的 request 开一段新的，
 *   `target` 取它与容量的小者，`sequence` 加 1。
 * - 每 `every` 次 push() 录一条，录满 `target` 就停。
 * - 组合根给 nullptr 或容量 0 表示不录，request() 无效。
 */
template <typename T>
class Recorder final
{
    static_assert(std::is_trivially_copyable<T>::value, "录制的样本要能平凡拷贝");
    static_assert(sizeof(T) % 4U == 0U, "录制的样本只放 32 位量，大小要是 4 的整数倍");

  public:
    constexpr Recorder() noexcept = default;

    Recorder(const Recorder &) = delete;
    Recorder &operator=(const Recorder &) = delete;

    /** 能力 init() 里调：缓冲由组合根给；nullptr 或容量 0 表示不录。 */
    void init(T *buffer, std::size_t capacity) noexcept
    {
        control_ = Control{};
        buffer_ = capacity == 0U ? nullptr : buffer;
        capacity_ = buffer_ == nullptr ? 0U : capacity;
        skip_ = 0U;
    }

    /** 测试与能力外面的代码用：等同于调试器写 decimation 与 request。没有缓冲时无效。 */
    void request(std::uint32_t count, std::uint32_t decimation) noexcept
    {
        if (buffer_ == nullptr || capacity_ == 0U)
        {
            return;
        }
        control_.decimation = decimation == 0U ? 1U : decimation;
        control_.request = count;
    }

    /** 能力每有一份新数据调一次。开始、抽样、录满都在这里判断。 */
    void push(const T &sample) noexcept
    {
        if (buffer_ == nullptr || capacity_ == 0U)
        {
            return;
        }
        const std::uint32_t requested = control_.request;
        if (requested != 0U)
        {
            // 开始新的一段：target 不超过容量，从第一条开始，sequence 加 1 让工具认出是新的一份
            const std::uint32_t capacity = capacity_ < static_cast<std::size_t>(0xFFFFFFFFU)
                                               ? static_cast<std::uint32_t>(capacity_)
                                               : 0xFFFFFFFFU;
            control_.target = requested < capacity ? requested : capacity;
            control_.count = 0U;
            control_.every = control_.decimation == 0U ? 1U : control_.decimation;
            control_.request = 0U;
            ++control_.sequence;
            skip_ = 0U;
        }
        if (control_.count >= control_.target)
        {
            return;
        }
        if (skip_ > 0U)
        {
            --skip_;
            return;
        }
        skip_ = control_.every - 1U;
        buffer_[control_.count] = sample;
        ++control_.count;
    }

    [[nodiscard]] constexpr const Control &control() const noexcept
    {
        return control_;
    }

    /** 缓冲与容量（给调试导出工具与测试用）。 */
    [[nodiscard]] constexpr T *buffer() const noexcept
    {
        return buffer_;
    }

    [[nodiscard]] constexpr std::size_t capacity() const noexcept
    {
        return capacity_;
    }

  private:
    Control control_{};
    T *buffer_{nullptr};
    std::size_t capacity_{0U};
    std::uint32_t skip_{0U};
};

} // namespace record

#endif // MIDDLEWARE_RECORD_RECORDER_HPP
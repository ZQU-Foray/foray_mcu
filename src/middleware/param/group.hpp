#ifndef MIDDLEWARE_PARAM_GROUP_HPP
#define MIDDLEWARE_PARAM_GROUP_HPP

#include "hal/os/critical_section.hpp"
#include "middleware/param/field.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace param
{

/** 登记表眼里的一个组（类型擦除后的指针）。只给 Registry 用。 */
struct GroupView
{
    std::uint8_t *pending;        // 待生效的一份（登记表与调试器写）
    const std::uint8_t *defaults; // params.hpp 给的值
    std::size_t size;             // sizeof(T)
    const Field *fields;
    std::size_t field_count;
    std::uint32_t *sequence; // 要求生效时加 1
    const std::uint32_t *applied_sequence;
    const std::uint32_t *rejected_count;
};

/**
 * @brief 一个能力的可调参数：默认值、待生效的一份、生效与拒绝的计数。
 *
 * 调试器（EmberProbe）改 pending_ 的字段再把 sequence_ 加 1；能力每拍 take()，检查后 accept() 或 reject()。
 * 整块生效：有一项不行就整块都不生效，pending_ 改回当前生效的值。
 * 字段全是 32 位：调试器写对齐的 32 位量不用停核。
 *
 * @note 构造是 constexpr：作全局对象的成员时常量初始化，没有全局构造（看 .init_array）。
 * @note 临界区的构造函数在 port 里，编译器看不见，本身就是编译器屏障：调试器在程序外面改的
 *       pending_ 会真的从内存读。
 */
template <typename T>
class Group final
{
  public:
    template <std::size_t N>
    constexpr explicit Group(const std::array<Field, N> &fields) noexcept : fields_{fields.data()}, field_count_{N}
    {
    }

    Group(const Group &) = delete;
    Group &operator=(const Group &) = delete;

    /** 能力 init() 里调：默认值与待生效的都设为 defaults，计数清零。 */
    void init(const T &defaults) noexcept
    {
        copy(defaults_, defaults);
        copy(pending_, defaults);
        sequence_ = 0U;
        applied_sequence_ = 0U;
        rejected_count_ = 0U;
        taken_sequence_ = 0U;
    }

    /**
     * @brief sequence_ 变了：在临界区里拷出 pending_，返回 true；没变返回 false。
     * @note 平常每拍只多一次比较；变了才进临界区。
     */
    [[nodiscard]] bool take(T &out) noexcept
    {
        if (sequence_ == applied_sequence_)
        {
            return false;
        }
        const hal::os::CriticalSection lock;
        copy(out, pending_);
        taken_sequence_ = sequence_;
        return true;
    }

    /** take() 拿到的那份通过了检查、已经换上。 */
    void accept() noexcept
    {
        applied_sequence_ = taken_sequence_;
    }

    /** take() 拿到的那份没通过：rejected_count_ 加 1，pending_ 改回 active（这期间又有新的修改时不改）。 */
    void reject(const T &active) noexcept
    {
        const hal::os::CriticalSection lock;
        ++rejected_count_;
        if (sequence_ == taken_sequence_)
        {
            copy(pending_, active);
        }
        applied_sequence_ = taken_sequence_;
    }

    /** 整块写 pending_ 并要求生效（sequence_ 加 1）：测试用，也给能力外面的代码用。 */
    void request(const T &values) noexcept
    {
        const hal::os::CriticalSection lock;
        copy(pending_, values);
        ++sequence_;
    }

    [[nodiscard]] constexpr const T &defaults() const noexcept
    {
        return defaults_;
    }

    [[nodiscard]] constexpr std::uint32_t sequence() const noexcept
    {
        return sequence_;
    }

    [[nodiscard]] constexpr std::uint32_t applied_sequence() const noexcept
    {
        return applied_sequence_;
    }

    [[nodiscard]] constexpr std::uint32_t rejected_count() const noexcept
    {
        return rejected_count_;
    }

    [[nodiscard]] GroupView view() noexcept
    {
        return GroupView{reinterpret_cast<std::uint8_t *>(&pending_),
                         reinterpret_cast<const std::uint8_t *>(&defaults_),
                         sizeof(T),
                         fields_,
                         field_count_,
                         &sequence_,
                         &applied_sequence_,
                         &rejected_count_};
    }

  private:
    static void copy(T &destination, const T &source) noexcept
    {
        // T 可平凡拷贝：按对象表示拷（-0.0 与 0.0 位模式不同，按位拷才知道"改过没有"）
        std::memcpy(&destination, &source, sizeof(T));
    }

    const Field *fields_;
    std::size_t field_count_;
    T defaults_{};
    T pending_{};                        // 调试器与登记表写这里
    std::uint32_t sequence_{0U};         // 要求生效时加 1（调试器写）
    std::uint32_t applied_sequence_{0U}; // 处理到哪一次
    std::uint32_t rejected_count_{0U};
    std::uint32_t taken_sequence_{0U}; // take() 拿走的是哪一次
};

} // namespace param

#endif // MIDDLEWARE_PARAM_GROUP_HPP

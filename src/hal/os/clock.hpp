#ifndef HAL_OS_CLOCK_HPP
#define HAL_OS_CLOCK_HPP

#include <cstdint>

// 最小 OS 契约：单调时基，以及所有可能阻塞的调用的超时常量。
// 单位固定为 1 µs，各平台一致，换算都是编译期常量。
// 实现：固件由 platform 的 port 提供（F2），宿主测试由 platform/mock 提供。

namespace hal::os
{

/**
 * 时刻与时长，单位 µs，按 2^32 回绕（约 71.6 分钟）。
 * 两个时刻做无符号减法得到经过的时长，跨回绕也正确，前提是两者相隔不到一个回绕周期。
 */
using Microseconds = std::uint32_t;

inline constexpr Microseconds MICROSECONDS_PER_MILLISECOND{1000U};
inline constexpr Microseconds MICROSECONDS_PER_SECOND{1000000U};

/** 超时参数：不睡眠，只检查一次条件。 */
inline constexpr Microseconds NO_WAIT{0U};
/** 超时参数：一直等到条件满足。 */
inline constexpr Microseconds WAIT_FOREVER{0xFFFFFFFFU};

/**
 * @brief 读取当前时刻。
 * @note 任务与中断里都能调用，不阻塞，不进临界区。
 * @note hal::init() 返回后开始单调递增，之前的读数没有意义。
 */
[[nodiscard]] Microseconds now_us() noexcept;

/**
 * @brief 从 start 到 now 经过的时长。
 * @note now 省略时读当前时刻；一次判断里要多次使用同一时刻时，先读一次再传进来。
 */
[[nodiscard]] constexpr Microseconds elapsed_us(Microseconds start, Microseconds now = now_us()) noexcept
{
    return now - start;
}

/**
 * @brief 从 start 起是否已经过了 duration。
 * @note duration 最大为 2^32 − 1 µs；两次判断之间的间隔要小于一个回绕周期，否则会漏判。
 */
[[nodiscard]] constexpr bool
has_elapsed(Microseconds start, Microseconds duration, Microseconds now = now_us()) noexcept
{
    return now - start >= duration;
}

/**
 * @brief 收到的数据是否还新鲜，超时一次就锁存为过期，直到下一次收到。
 *
 * 只比较时刻差的写法在数据断更很久以后会出错：差值按 2^32 回绕，旧数据过一个回绕周期（约 71.6 分钟，
 * 有符号比较是半个周期）又会被当成新鲜的。这里在超时的那一刻把结果锁住，之后不再看时刻差。
 *
 * 用法：收到时 mark(收到的时刻)；每轮调用 update(超时, now) 取结果（任务每轮调用即可，相隔要短于
 * 2^31 µs）；只能读不能改的场合用 fresh(超时, now)，它不锁存，只在 update 锁存的结果上再核对一次年龄。
 * 收到的时刻比 now 晚（例如中断里记的接收时刻）按年龄 0 算。
 */
class Freshness final
{
  public:
    /** 收到一份新数据。 */
    constexpr void mark(Microseconds stamp) noexcept
    {
        stamp_ = stamp;
        fresh_ = true;
        ever_ = true;
    }

    /** 回到"从没收到过"。 */
    constexpr void reset() noexcept
    {
        stamp_ = 0U;
        fresh_ = false;
        ever_ = false;
    }

    /** 判断并锁存：年龄到了 timeout 就算过期，直到下一次 mark。 */
    constexpr bool update(Microseconds timeout, Microseconds now) noexcept
    {
        if (fresh_ && age(now) >= timeout)
        {
            fresh_ = false;
        }
        return fresh_;
    }

    /** 不改状态的判断：已锁存的结果，且年龄还在 timeout 以内。 */
    [[nodiscard]] constexpr bool fresh(Microseconds timeout, Microseconds now) const noexcept
    {
        return fresh_ && age(now) < timeout;
    }

    /** 收到过没有（不论现在是否过期）。 */
    [[nodiscard]] constexpr bool ever() const noexcept
    {
        return ever_;
    }

    /** 最后一次收到的时刻。 */
    [[nodiscard]] constexpr Microseconds stamp() const noexcept
    {
        return stamp_;
    }

    /** 从最后一次收到到 now 的时长；收到的时刻比 now 晚时按 0 算。 */
    [[nodiscard]] constexpr Microseconds age(Microseconds now) const noexcept
    {
        const Microseconds value = now - stamp_;
        return value >= HALF_WRAP ? 0U : value;
    }

  private:
    static constexpr Microseconds HALF_WRAP{0x80000000U};

    Microseconds stamp_{0U};
    bool fresh_{false};
    bool ever_{false};
};

/**
 * @brief 把时长换算成秒，用于控制周期 dt 这类浮点计算。
 * @note 约 16.8 s（2^24 µs）以内只有除法的一次舍入。
 */
[[nodiscard]] constexpr float to_seconds(Microseconds duration) noexcept
{
    return static_cast<float>(duration) / static_cast<float>(MICROSECONDS_PER_SECOND);
}

} // namespace hal::os

#endif // HAL_OS_CLOCK_HPP

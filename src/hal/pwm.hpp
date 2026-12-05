#ifndef HAL_PWM_HPP
#define HAL_PWM_HPP

#include <cstdint>

// 硬件契约：PWM 输出通道。接口由 port 实现，宿主测试由 platform/mock 实现；对象由各板的 board.hpp 给出。

namespace hal::pwm
{

enum class Result : std::uint8_t
{
    COMPLETED = 0U,
    NOT_READY = 1U,        // hal::init() 还没有成功启动这个通道
    INVALID_ARGUMENT = 2U, // 频率为 0 或超出本板范围、占空比超过 MAX_DUTY_PERMILLE
    ERROR = 3U
};

/** 占空比的单位是千分之一，1000 为一直有效。 */
inline constexpr std::uint16_t MAX_DUTY_PERMILLE{1000U};

/**
 * @brief 一个 PWM 输出通道（抽象接口）：频率与占空比都可以改。
 *
 * 可设的频率范围由板决定（见 board.hpp）。不能拷贝：驱动在构造时拿引用，Config 里存指针。
 */
class Channel
{
  public:
    Channel(const Channel &) = delete;
    Channel &operator=(const Channel &) = delete;

    /**
     * @brief 通道是否已经启动、可以设置输出。
     * @note 任务与框架中断里都能调用，不阻塞。
     */
    [[nodiscard]] virtual bool is_ready() const noexcept = 0;

    /**
     * @brief 设置频率与占空比，立即生效。
     * @param frequency_hz 输出频率（Hz），大于 0，上下限由板决定。
     * @param duty_permille 占空比（‰），0 到 MAX_DUTY_PERMILLE。
     * @note 在任务里调用，不阻塞。一个通道只应有一个写入方。
     */
    [[nodiscard]] virtual Result set(std::uint32_t frequency_hz, std::uint16_t duty_permille) noexcept = 0;

    /**
     * @brief 关闭输出：占空比设为 0，频率不变。
     * @note 同 set()。
     */
    [[nodiscard]] virtual Result off() noexcept = 0;

  protected:
    constexpr Channel() noexcept = default;
    ~Channel() = default; // 非虚析构：对象不经基类删除；虚析构会把 operator delete 与 malloc 链接进固件
};

} // namespace hal::pwm

#endif // HAL_PWM_HPP

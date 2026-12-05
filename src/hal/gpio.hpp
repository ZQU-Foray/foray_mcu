#ifndef HAL_GPIO_HPP
#define HAL_GPIO_HPP

#include "hal/callback.hpp"

#include <cstdint>

// 硬件契约：GPIO 引脚。接口由 port 实现，宿主测试由 platform/mock 实现；对象由各板的 board.hpp 给出。

namespace hal::gpio
{

enum class Level : std::uint8_t
{
    LOW = 0U,
    HIGH = 1U
};

/**
 * @brief 一个 GPIO 引脚（抽象接口）。
 *
 * 能力按引脚区分，各板的 board.hpp 写明每个引脚支持什么：
 * - 必选：read()；
 * - 只有输出引脚支持 write()、toggle()，其他引脚返回 false；
 * - 只有接了外部中断的引脚支持 set_interrupt()，其他引脚返回 false。触发边沿由板级配置决定。
 *
 * 不能拷贝：驱动在构造时拿引用，Config 里存指针。
 */
class Pin
{
  public:
    Pin(const Pin &) = delete;
    Pin &operator=(const Pin &) = delete;

    /**
     * @brief 读引脚电平（输出引脚读到的是正在输出的电平）。
     * @note 任务与框架中断里都能调用，不阻塞。
     */
    [[nodiscard]] virtual Level read() const noexcept = 0;

    /**
     * @brief 设置输出电平。
     * @return 不是输出引脚时返回 false，电平不变。
     * @note 任务与框架中断里都能调用，不阻塞。一个引脚只应有一个写入方。
     */
    [[nodiscard]] virtual bool write(Level level) noexcept = 0;

    /**
     * @brief 翻转输出电平。
     * @return 不是输出引脚时返回 false。
     * @note 同 write()。
     */
    [[nodiscard]] virtual bool toggle() noexcept = 0;

    /**
     * @brief 登记外部中断回调：引脚出现触发边沿时，在框架中断里调用 callback(context)。
     * @param callback 传 nullptr 取消登记。
     * @return 引脚没有接外部中断时返回 false。
     * @note 在任务里调用，一般在初始化阶段；登记与中断并发时，中断看到的是登记前或登记后的完整状态。
     */
    [[nodiscard]] virtual bool set_interrupt(Callback callback, void *context) noexcept = 0;

  protected:
    constexpr Pin() noexcept = default;
    ~Pin() = default; // 非虚析构：对象不经基类删除；虚析构会把 operator delete 与 malloc 链接进固件
};

} // namespace hal::gpio

#endif // HAL_GPIO_HPP

#ifndef PLATFORM_ST_COMMON_PORT_HAL2_PORT_HPP
#define PLATFORM_ST_COMMON_PORT_HAL2_PORT_HPP

// HAL2 共用实现内部的常量与初始化函数，只给同目录与各板 port 的 .cpp 用。
// 初始化函数由 hal::init() 依次调用一次，在 mx_system_init() 之后。

#include <cstdint>

namespace port
{

/** 框架线：临界区屏蔽这个抢占优先级与数值更大的中断。生成代码把外设中断都配在 5。 */
inline constexpr std::uint32_t FRAMEWORK_PRIORITY{5U};

/** 启动时基：核对计数频率与周期，调试暂停时冻结。之前 now_us() 一直读到 0。 */
[[nodiscard]] bool start_clock() noexcept;

/** 核对 PWM 定时器的计数频率，以占空比 0 启动全部通道。 */
[[nodiscard]] bool init_pwm() noexcept;

/** 打开消息丢失中断，启动全部总线。过滤器与其余中断由生成代码配置。 */
[[nodiscard]] bool init_can() noexcept;

/** 检查 SPI 与 DMA 的配置，复位总线状态，取消全部片选。 */
[[nodiscard]] bool init_spi() noexcept;

/** 在全部端口上开始循环 DMA 接收。 */
[[nodiscard]] bool init_uart() noexcept;

} // namespace port

#endif // PLATFORM_ST_COMMON_PORT_HAL2_PORT_HPP

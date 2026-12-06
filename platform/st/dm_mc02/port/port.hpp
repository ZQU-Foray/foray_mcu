#ifndef PLATFORM_ST_DM_MC02_PORT_PORT_HPP
#define PLATFORM_ST_DM_MC02_PORT_PORT_HPP

#include "hal/callback.hpp"
#include "hal/os/critical_section.hpp"

// DM-MC02 port 私有的内容：各外设的初始化与中断通知。只给 port 自己的 .cpp 用。

namespace port
{

// ---- 各外设的初始化：hal::init() 依次调用一次，在 CubeMX 初始化外设之后、内核启动之前 ----

/** 检查 PWM 定时器的计数频率，以占空比 0 启动全部通道。 */
[[nodiscard]] bool init_pwm() noexcept;

/** 配置接收过滤器（收下全部标准帧与扩展帧），启动 FDCAN1–3 并打开接收与 Bus-Off 中断。 */
[[nodiscard]] bool init_can() noexcept;

/** 检查 SPI 与 DMA 的配置，复位总线状态，取消全部片选。 */
[[nodiscard]] bool init_spi() noexcept;

/** 在全部端口上开始 DMA 接收（接收到空闲）。 */
[[nodiscard]] bool init_uart() noexcept;

/**
 * @brief 外部 Flash（OCTOSPI2）：软复位芯片，读 JEDEC ID 与三个状态寄存器，填 g_external_flash。
 * @return 总是 true：读不到芯片不算启动失败，三个区都返回 NOT_READY，用它们的能力照常运行。
 */
[[nodiscard]] bool init_external_flash() noexcept;

/**
 * @brief 中断通知：任务登记回调，中断取出并调用（代替旧 PortKit 的 Notifier）。
 *
 * 登记在临界区内写入回调与上下文，屏蔽了框架中断，中断里读到的总是一对完整的值。
 */
class Notifier final
{
  public:
    /** 登记或取消（callback 为 nullptr）。任务里调用。 */
    void set(hal::Callback callback, void *context) noexcept
    {
        const hal::os::CriticalSection guard;
        callback_ = callback;
        context_ = context;
    }

    /** 有登记就调用。在框架中断里调用。 */
    void fire() const noexcept
    {
        if (callback_ != nullptr)
        {
            callback_(context_);
        }
    }

  private:
    hal::Callback callback_{nullptr};
    void *context_{nullptr};
};

} // namespace port

#endif // PLATFORM_ST_DM_MC02_PORT_PORT_HPP

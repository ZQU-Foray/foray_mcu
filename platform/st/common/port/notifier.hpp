#ifndef PLATFORM_ST_COMMON_PORT_NOTIFIER_HPP
#define PLATFORM_ST_COMMON_PORT_NOTIFIER_HPP

#include "hal/callback.hpp"
#include "hal/os/critical_section.hpp"

// ST 各板的 port 共用的内容，只给 port 自己的 .cpp 用。

namespace port
{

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

#endif // PLATFORM_ST_COMMON_PORT_NOTIFIER_HPP

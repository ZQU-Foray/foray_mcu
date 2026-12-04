#ifndef HAL_HANDLE_ACCESS_HPP
#define HAL_HANDLE_ACCESS_HPP

#include <cstdint>

// 读硬件句柄里的编号。只给实现 hal 契约的 platform（port、mock、host_sim）用：
// 驱动、能力与组合根不 include 本文件，看不到编号（规则 19，arch_check.py scan 检查）。

namespace hal
{

/**
 * @brief 句柄编号的唯一读取口。各外设的句柄类把它声明为友元。
 *
 * 编号是 port 外设表的下标，由 board.hpp 给出；mock 按同一个编号保存替身的状态。
 */
class HandleAccess final
{
  public:
    template <typename Handle>
    [[nodiscard]] static constexpr std::uint8_t index(Handle handle) noexcept
    {
        return handle.index_;
    }
};

} // namespace hal

#endif // HAL_HANDLE_ACCESS_HPP

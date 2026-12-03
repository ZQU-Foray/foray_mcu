#ifndef BOARD_LINK_GROUP_ROTATION_HPP
#define BOARD_LINK_GROUP_ROTATION_HPP

#include "board_link/messages.hpp"

#include <array>
#include <cstddef>

// 板间链路两个方向共用的附加组轮换：组是一帧的当前快照，丢一帧下一轮补上，不需要确认。

namespace board_link
{

/**
 * @brief 按组号 1–4 分槽存放，next() 从上次给出的槽的下一个起，找下一个有内容的槽。
 *
 * 只有 1、3 两组有内容时轮换顺序是 1、3、1、3……；set() 同一个组号覆盖内容、不影响轮到谁；
 * 一组都没有时 next() 一直给组 0。
 */
class GroupRotation final
{
  public:
    static constexpr std::size_t SLOT_COUNT{4U}; // 组号 1–4

    /** 组号 1–4 存进对应的槽并标记有内容；其他组号返回 false、不存。 */
    bool set(const Group &group) noexcept;

    /** 从上次给出的槽的下一个起，找下一个有内容的槽；全空返回 Group{}。 */
    [[nodiscard]] Group next() noexcept;

    void clear() noexcept;

  private:
    std::array<Group, SLOT_COUNT> slots_{};
    std::array<bool, SLOT_COUNT> present_{};
    std::size_t last_{SLOT_COUNT - 1U}; // 第一次 next() 从槽 0（组 1）开始
};

} // namespace board_link

#endif // BOARD_LINK_GROUP_ROTATION_HPP

#include "board_link/group_rotation.hpp"

namespace board_link
{

bool GroupRotation::set(const Group &group) noexcept
{
    if (group.id == 0U || static_cast<std::size_t>(group.id) > SLOT_COUNT)
    {
        return false;
    }
    slots_[group.id - 1U] = group;
    present_[group.id - 1U] = true;
    return true;
}

Group GroupRotation::next() noexcept
{
    for (std::size_t step = 1U; step <= SLOT_COUNT; ++step)
    {
        const std::size_t index = (last_ + step) % SLOT_COUNT;
        if (present_[index])
        {
            last_ = index;
            return slots_[index];
        }
    }
    return Group{};
}

void GroupRotation::clear() noexcept
{
    slots_.fill(Group{});
    present_.fill(false);
    last_ = SLOT_COUNT - 1U;
}

} // namespace board_link

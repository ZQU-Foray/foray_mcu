// hal::nvs 的宿主替身：两个 4 KB 的区（各 128 条 32 B 记录，测试里能很快写满），
// 参数检查与 DM-MC02 的 port 一致：只能写在擦除态上、按 32 B 对齐、擦除是整区。
#include "hal/nvs.hpp"
#include "hal/handle_access.hpp"
#include "mock_hal.hpp"

#include <array>
#include <cstring>
#include <mutex>

namespace
{

constexpr std::uint8_t ERASED_BYTE{0xFFU};

struct RegionState
{
    bool ready{true};
    hal::nvs::Result write_result{hal::nvs::Result::OK}; // OK：正常写；其他：直接返回它
    hal::nvs::Result erase_result{hal::nvs::Result::OK};
    std::size_t write_count{0U};
    std::size_t erase_count{0U};
    std::array<std::uint8_t, mock::nvs::REGION_SIZE> bytes{};
};

std::mutex g_mutex;
std::array<RegionState, mock::nvs::REGION_COUNT> g_regions{};

RegionState *region_of(std::uint8_t index) noexcept
{
    return index < g_regions.size() ? &g_regions[index] : nullptr;
}

} // namespace

namespace hal::nvs
{

std::size_t size(Region region) noexcept
{
    const std::uint8_t index = HandleAccess::index(region);
    const std::lock_guard<std::mutex> lock{g_mutex};
    return region_of(index) != nullptr ? mock::nvs::REGION_SIZE : 0U;
}

std::size_t write_granularity(Region region) noexcept
{
    const std::uint8_t index = HandleAccess::index(region);
    const std::lock_guard<std::mutex> lock{g_mutex};
    return region_of(index) != nullptr ? mock::nvs::WRITE_GRANULARITY : 0U;
}

Result read(Region region, std::size_t offset, std::uint8_t *data, std::size_t length) noexcept
{
    const std::uint8_t index = HandleAccess::index(region);
    const std::lock_guard<std::mutex> lock{g_mutex};
    const RegionState *state = region_of(index);
    if (state == nullptr)
    {
        return Result::UNSUPPORTED;
    }
    if (!state->ready)
    {
        return Result::NOT_READY;
    }
    if (data == nullptr || length == 0U || offset > mock::nvs::REGION_SIZE || length > mock::nvs::REGION_SIZE - offset)
    {
        return Result::INVALID_ARGUMENT;
    }
    std::memcpy(data, state->bytes.data() + offset, length);
    return Result::OK;
}

Result write(Region region, std::size_t offset, const std::uint8_t *data, std::size_t length) noexcept
{
    const std::uint8_t index = HandleAccess::index(region);
    const std::lock_guard<std::mutex> lock{g_mutex};
    RegionState *state = region_of(index);
    if (state == nullptr)
    {
        return Result::UNSUPPORTED;
    }
    if (!state->ready)
    {
        return Result::NOT_READY;
    }
    if (data == nullptr || length == 0U || offset > mock::nvs::REGION_SIZE || length > mock::nvs::REGION_SIZE - offset)
    {
        return Result::INVALID_ARGUMENT;
    }
    if ((offset % mock::nvs::WRITE_GRANULARITY) != 0U || (length % mock::nvs::WRITE_GRANULARITY) != 0U)
    {
        return Result::NOT_ALIGNED;
    }
    const hal::nvs::Result forced = state->write_result;
    if (forced != Result::OK && forced != Result::NOT_ERASED)
    {
        return forced;
    }
    for (std::size_t position = 0U; position < length; ++position)
    {
        if (state->bytes[offset + position] != ERASED_BYTE)
        {
            return Result::NOT_ERASED;
        }
    }
    if (forced == Result::NOT_ERASED)
    {
        return forced;
    }
    std::memcpy(state->bytes.data() + offset, data, length);
    ++state->write_count;
    return Result::OK;
}

Result erase(Region region) noexcept
{
    const std::uint8_t index = HandleAccess::index(region);
    const std::lock_guard<std::mutex> lock{g_mutex};
    RegionState *state = region_of(index);
    if (state == nullptr)
    {
        return Result::UNSUPPORTED;
    }
    if (!state->ready)
    {
        return Result::NOT_READY;
    }
    if (state->erase_result != Result::OK)
    {
        return state->erase_result;
    }
    state->bytes.fill(ERASED_BYTE);
    ++state->erase_count;
    return Result::OK;
}

} // namespace hal::nvs

namespace mock::nvs
{

void reset() noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    for (RegionState &state : g_regions)
    {
        state = RegionState{};
        state.bytes.fill(ERASED_BYTE);
    }
}

void reset(std::uint8_t index) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    RegionState *state = region_of(index);
    if (state != nullptr)
    {
        *state = RegionState{};
        state->bytes.fill(ERASED_BYTE);
    }
}

void set_ready(std::uint8_t index, bool ready) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (RegionState *state = region_of(index); state != nullptr)
    {
        state->ready = ready;
    }
}

void set_write_result(std::uint8_t index, hal::nvs::Result result) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (RegionState *state = region_of(index); state != nullptr)
    {
        state->write_result = result;
    }
}

void set_erase_result(std::uint8_t index, hal::nvs::Result result) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (RegionState *state = region_of(index); state != nullptr)
    {
        state->erase_result = result;
    }
}

std::size_t write_count(std::uint8_t index) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    const RegionState *state = region_of(index);
    return state != nullptr ? state->write_count : 0U;
}

std::size_t erase_count(std::uint8_t index) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    const RegionState *state = region_of(index);
    return state != nullptr ? state->erase_count : 0U;
}

bool is_erased(std::uint8_t index, std::size_t offset, std::size_t length) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    const RegionState *state = region_of(index);
    if (state == nullptr || offset > REGION_SIZE || length > REGION_SIZE - offset)
    {
        return false;
    }
    for (std::size_t position = 0U; position < length; ++position)
    {
        if (state->bytes[offset + position] != ERASED_BYTE)
        {
            return false;
        }
    }
    return true;
}

void poke(std::uint8_t index, std::size_t offset, std::uint8_t value) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    if (RegionState *state = region_of(index); state != nullptr && offset < REGION_SIZE)
    {
        state->bytes[offset] = value;
    }
}

std::uint8_t peek(std::uint8_t index, std::size_t offset) noexcept
{
    const std::lock_guard<std::mutex> lock{g_mutex};
    const RegionState *state = region_of(index);
    if (state == nullptr || offset >= REGION_SIZE)
    {
        return ERASED_BYTE;
    }
    return state->bytes[offset];
}

} // namespace mock::nvs

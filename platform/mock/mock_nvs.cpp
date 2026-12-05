// hal::nvs 的宿主替身（mock::nvs::Region）：4 KB 的区（128 条 32 B 记录，测试里能很快写满），
// 参数检查与 DM-MC02 的 port 一致：只能写在擦除态上、按 32 B 对齐、擦除是整区。
#include "hal/nvs.hpp"
#include "mock_hal.hpp"

#include <cstring>
#include <mutex>

namespace
{

constexpr std::uint8_t ERASED_BYTE{0xFFU};

bool in_bounds(std::size_t offset, std::size_t length) noexcept
{
    return offset <= mock::nvs::REGION_SIZE && length <= mock::nvs::REGION_SIZE - offset;
}

} // namespace

namespace mock::nvs
{

using hal::nvs::Result;

Region::Region() noexcept
{
    bytes_.fill(ERASED_BYTE);
}

std::size_t Region::size() const noexcept
{
    return REGION_SIZE;
}

std::size_t Region::write_granularity() const noexcept
{
    return WRITE_GRANULARITY;
}

Result Region::read(std::size_t offset, std::uint8_t *data, std::size_t length) const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (!ready_)
    {
        return Result::NOT_READY;
    }
    if (data == nullptr || length == 0U || !in_bounds(offset, length))
    {
        return Result::INVALID_ARGUMENT;
    }
    std::memcpy(data, bytes_.data() + offset, length);
    return Result::OK;
}

Result Region::write(std::size_t offset, const std::uint8_t *data, std::size_t length) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (!ready_)
    {
        return Result::NOT_READY;
    }
    if (data == nullptr || length == 0U || !in_bounds(offset, length))
    {
        return Result::INVALID_ARGUMENT;
    }
    if ((offset % WRITE_GRANULARITY) != 0U || (length % WRITE_GRANULARITY) != 0U)
    {
        return Result::NOT_ALIGNED;
    }
    const Result forced = write_result_;
    if (forced != Result::OK && forced != Result::NOT_ERASED)
    {
        return forced;
    }
    for (std::size_t position = 0U; position < length; ++position)
    {
        if (bytes_[offset + position] != ERASED_BYTE)
        {
            return Result::NOT_ERASED;
        }
    }
    if (forced == Result::NOT_ERASED)
    {
        return forced;
    }
    std::memcpy(bytes_.data() + offset, data, length);
    ++write_count_;
    return Result::OK;
}

Result Region::erase() noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (!ready_)
    {
        return Result::NOT_READY;
    }
    if (erase_result_ != Result::OK)
    {
        return erase_result_;
    }
    bytes_.fill(ERASED_BYTE);
    ++erase_count_;
    return Result::OK;
}

void Region::set_ready(bool ready) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    ready_ = ready;
}

void Region::set_write_result(Result result) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    write_result_ = result;
}

void Region::set_erase_result(Result result) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    erase_result_ = result;
}

std::size_t Region::write_count() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return write_count_;
}

std::size_t Region::erase_count() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return erase_count_;
}

bool Region::is_erased(std::size_t offset, std::size_t length) const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (!in_bounds(offset, length))
    {
        return false;
    }
    for (std::size_t position = 0U; position < length; ++position)
    {
        if (bytes_[offset + position] != ERASED_BYTE)
        {
            return false;
        }
    }
    return true;
}

void Region::poke(std::size_t offset, std::uint8_t value) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (offset < REGION_SIZE)
    {
        bytes_[offset] = value;
    }
}

std::uint8_t Region::peek(std::size_t offset) const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return offset < REGION_SIZE ? bytes_[offset] : ERASED_BYTE;
}

} // namespace mock::nvs

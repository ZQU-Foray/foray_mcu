// hal::nvs 的宿主替身（mock::nvs::Region）：4 KB 的区（128 条 32 B 记录，测试里能很快写满），
// 参数检查与 DM-MC02 的 port 一致：只能写在擦除态上、按 32 B 对齐、擦除是整区。
// 还能模拟"存储器忙"：成功的写之后先忙几次（后台编程），或一直忙（别的调用占着芯片）；
// 答"忙"时把 mock 的时钟推进 1 µs，不然 force_busy(true) 下的 wait_until_idle() 永远等不到超时。
#include "hal/nvs.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"

#include <cstring>
#include <mutex>

namespace
{

constexpr std::uint8_t ERASED_BYTE{0xFFU};
constexpr hal::os::Microseconds BUSY_ADVANCE_US{1U}; // 每次答"忙"推进的时间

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

bool Region::consume_busy() const noexcept
{
    if (forced_busy_)
    {
        return true;
    }
    if (program_left_ > 0U)
    {
        --program_left_;
        return true;
    }
    return false;
}

bool Region::busy() const noexcept
{
    bool stalled = false;
    {
        const std::lock_guard<std::mutex> lock{mutex_};
        stalled = ready_ && consume_busy();
    }
    if (stalled)
    {
        mock::advance_us(BUSY_ADVANCE_US);
    }
    return stalled;
}

Result Region::read(std::size_t offset, std::uint8_t *data, std::size_t length) const noexcept
{
    bool stalled = false;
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
        stalled = consume_busy();
        if (stalled)
        {
            ++busy_count_;
        }
        else
        {
            std::memcpy(data, bytes_.data() + offset, length);
        }
    }
    if (stalled)
    {
        mock::advance_us(BUSY_ADVANCE_US);
        return Result::BUSY;
    }
    return Result::OK;
}

Result Region::write(std::size_t offset, const std::uint8_t *data, std::size_t length) noexcept
{
    bool stalled = false;
    Result result = Result::OK;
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
        stalled = consume_busy();
        if (stalled)
        {
            ++busy_count_;
        }
        else
        {
            const Result forced = write_result_;
            if (forced != Result::OK && forced != Result::NOT_ERASED)
            {
                result = forced;
            }
            else
            {
                bool erased = true;
                for (std::size_t position = 0U; position < length; ++position)
                {
                    if (bytes_[offset + position] != ERASED_BYTE)
                    {
                        erased = false;
                        break;
                    }
                }
                if (!erased || forced == Result::NOT_ERASED)
                {
                    result = Result::NOT_ERASED;
                }
                else
                {
                    std::memcpy(bytes_.data() + offset, data, length);
                    ++write_count_;
                    program_left_ = program_polls_; // 数据交出去了，芯片接着忙几次
                }
            }
        }
    }
    if (stalled)
    {
        mock::advance_us(BUSY_ADVANCE_US);
        return Result::BUSY;
    }
    return result;
}

Result Region::erase() noexcept
{
    bool stalled = false;
    Result result = Result::OK;
    {
        const std::lock_guard<std::mutex> lock{mutex_};
        if (!ready_)
        {
            return Result::NOT_READY;
        }
        if (forced_busy_)
        {
            stalled = true;
            ++busy_count_;
        }
        else
        {
            program_left_ = 0U; // 先等前一次编程完成，等价于忙等 busy() 落下
            if (erase_result_ != Result::OK)
            {
                result = erase_result_;
            }
            else
            {
                bytes_.fill(ERASED_BYTE);
                ++erase_count_;
            }
        }
    }
    if (stalled)
    {
        mock::advance_us(BUSY_ADVANCE_US);
        return Result::BUSY;
    }
    return result;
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

void Region::set_program_polls(std::size_t polls) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    program_polls_ = polls;
    program_left_ = 0U;
}

void Region::force_busy(bool busy) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    forced_busy_ = busy;
}

std::size_t Region::busy_count() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return busy_count_;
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

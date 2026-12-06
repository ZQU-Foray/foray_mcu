#include "bringup/flash_check.hpp"

#include <array>
#include <cstddef>

namespace bringup
{

namespace
{

constexpr std::uint8_t ERASED_BYTE{0xFFU};

} // namespace

bool FlashCheck::init(const Config &config) noexcept
{
    config_ = config;
    report_ = Report{};
    report_.stage = Stage::WRITING;
    if (config_.nvs == nullptr || config_.parameters.records == 0U)
    {
        report_.stage = Stage::FAILED;
        report_.first_error = hal::nvs::Result::INVALID_ARGUMENT;
        return false;
    }
    const std::size_t granularity = config_.nvs->write_granularity();
    const std::size_t size = config_.nvs->size();
    if (granularity != RECORD_SIZE || size / granularity < config_.parameters.records)
    {
        report_.stage = Stage::FAILED;
        report_.first_error = hal::nvs::Result::INVALID_ARGUMENT;
        return false;
    }
    // 整区擦除：64 KB 约 0.15 s。擦除失败记在报告里，不让启动失败
    report_.erase_result = config_.nvs->erase();
    return true;
}

void FlashCheck::step(hal::os::Microseconds) noexcept
{
    if (config_.nvs == nullptr || report_.stage == Stage::PASSED || report_.stage == Stage::FAILED)
    {
        return;
    }
    if (config_.nvs->busy())
    {
        ++report_.busy_seen;
        return;
    }
    if (report_.stage == Stage::WRITING)
    {
        write_one();
    }
    else
    {
        verify_one();
    }
}

void FlashCheck::write_one() noexcept
{
    if (report_.written >= config_.parameters.records)
    {
        report_.stage = Stage::VERIFYING;
        return;
    }
    std::array<std::uint8_t, RECORD_SIZE> data{};
    for (std::uint32_t offset = 0U; offset < RECORD_SIZE; ++offset)
    {
        data[offset] = byte_of(report_.written, offset);
    }
    const std::size_t address = static_cast<std::size_t>(report_.written) * RECORD_SIZE;
    const hal::nvs::Result result = config_.nvs->write(address, data.data(), data.size());
    if (result == hal::nvs::Result::OK)
    {
        ++report_.written;
        // 不等待的实现在这里应该还是"忙"：编程在后台做，完成靠中断
        if (config_.nvs->busy())
        {
            ++report_.returned_while_programming;
        }
    }
    else if (result == hal::nvs::Result::BUSY)
    {
        ++report_.busy_seen;
    }
    else
    {
        fail(result);
    }
}

void FlashCheck::verify_one() noexcept
{
    const std::uint32_t index = report_.verified + report_.mismatches;
    if (index >= config_.parameters.records)
    {
        report_.stage = report_.mismatches == 0U ? Stage::PASSED : Stage::FAILED;
        return;
    }
    std::array<std::uint8_t, RECORD_SIZE> data{};
    const std::size_t address = static_cast<std::size_t>(index) * RECORD_SIZE;
    const hal::nvs::Result result = config_.nvs->read(address, data.data(), data.size());
    if (result == hal::nvs::Result::OK)
    {
        bool same = true;
        for (std::uint32_t offset = 0U; offset < RECORD_SIZE; ++offset)
        {
            if (data[offset] != byte_of(index, offset))
            {
                same = false;
                break;
            }
        }
        if (same)
        {
            ++report_.verified;
        }
        else
        {
            ++report_.mismatches;
        }
    }
    else if (result == hal::nvs::Result::BUSY)
    {
        ++report_.busy_seen;
    }
    else
    {
        fail(result);
    }
}

void FlashCheck::fail(hal::nvs::Result result) noexcept
{
    if (report_.first_error == hal::nvs::Result::OK)
    {
        report_.first_error = result;
    }
    report_.stage = Stage::FAILED;
}

std::uint8_t FlashCheck::byte_of(std::uint32_t record, std::uint32_t offset) noexcept
{
    return static_cast<std::uint8_t>(record * 31U + offset * 7U + 0x5AU);
}

} // namespace bringup

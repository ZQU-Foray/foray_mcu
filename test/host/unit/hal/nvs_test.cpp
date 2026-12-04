// hal::nvs::Region 在 platform/mock 上的契约语义：大小与粒度、读写、只能写在擦除态上、
// 对齐、越界、可用性与强制失败。
#include "hal/nvs.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"

#include <cassert>
#include <cstdint>

namespace
{

constexpr std::uint8_t REGION{0U};
constexpr std::size_t GRANULARITY{mock::nvs::WRITE_GRANULARITY};

void erased_region_reads_0xff()
{
    mock::nvs::reset();
    const hal::nvs::Region nvs{REGION};
    assert(hal::nvs::size(nvs) == mock::nvs::REGION_SIZE);
    assert(hal::nvs::write_granularity(nvs) == GRANULARITY);
    std::uint8_t bytes[GRANULARITY]{};
    assert(hal::nvs::read(nvs, 0U, bytes, sizeof(bytes)) == hal::nvs::Result::OK);
    for (const std::uint8_t byte : bytes)
    {
        assert(byte == 0xFFU);
    }
}

void write_requires_alignment_and_erased_area()
{
    mock::nvs::reset();
    const hal::nvs::Region nvs{REGION};
    std::uint8_t data[2U * GRANULARITY]{};
    for (std::size_t index = 0U; index < sizeof(data); ++index)
    {
        data[index] = static_cast<std::uint8_t>(index + 1U);
    }
    // 对齐不符
    assert(hal::nvs::write(nvs, 1U, data, GRANULARITY) == hal::nvs::Result::NOT_ALIGNED);
    assert(hal::nvs::write(nvs, 0U, data, GRANULARITY - 1U) == hal::nvs::Result::NOT_ALIGNED);
    // 正常写
    assert(hal::nvs::write(nvs, 0U, data, GRANULARITY) == hal::nvs::Result::OK);
    std::uint8_t readback[GRANULARITY]{};
    assert(hal::nvs::read(nvs, 0U, readback, sizeof(readback)) == hal::nvs::Result::OK);
    for (std::size_t index = 0U; index < sizeof(readback); ++index)
    {
        assert(readback[index] == data[index]);
    }
    // 同一位置再写：不是擦除态
    assert(hal::nvs::write(nvs, 0U, data, GRANULARITY) == hal::nvs::Result::NOT_ERASED);
    // 第二块还是擦除态：能写
    assert(hal::nvs::write(nvs, GRANULARITY, data + GRANULARITY, GRANULARITY) == hal::nvs::Result::OK);
    assert(mock::nvs::write_count(REGION) == 2U);
}

void bounds_and_arguments_are_checked()
{
    mock::nvs::reset();
    const hal::nvs::Region nvs{REGION};
    std::uint8_t data[GRANULARITY]{};
    assert(hal::nvs::read(nvs, mock::nvs::REGION_SIZE, data, 1U) == hal::nvs::Result::INVALID_ARGUMENT);
    assert(hal::nvs::read(nvs, mock::nvs::REGION_SIZE - 1U, data, 2U) == hal::nvs::Result::INVALID_ARGUMENT);
    assert(hal::nvs::read(nvs, 0U, nullptr, 1U) == hal::nvs::Result::INVALID_ARGUMENT);
    assert(hal::nvs::read(nvs, 0U, data, 0U) == hal::nvs::Result::INVALID_ARGUMENT);
    assert(hal::nvs::write(nvs, mock::nvs::REGION_SIZE - GRANULARITY, data, 2U * GRANULARITY) ==
           hal::nvs::Result::INVALID_ARGUMENT);
    assert(hal::nvs::write(nvs, 0U, nullptr, GRANULARITY) == hal::nvs::Result::INVALID_ARGUMENT);
    // 编号越界
    const hal::nvs::Region bad{mock::nvs::REGION_COUNT};
    assert(hal::nvs::size(bad) == 0U && hal::nvs::write_granularity(bad) == 0U);
    assert(hal::nvs::read(bad, 0U, data, 1U) == hal::nvs::Result::UNSUPPORTED);
    assert(hal::nvs::write(bad, 0U, data, GRANULARITY) == hal::nvs::Result::UNSUPPORTED);
    assert(hal::nvs::erase(bad) == hal::nvs::Result::UNSUPPORTED);
}

void erase_clears_the_region_and_failures_are_reported()
{
    mock::nvs::reset();
    const hal::nvs::Region nvs{REGION};
    std::uint8_t data[GRANULARITY]{};
    assert(hal::nvs::write(nvs, 0U, data, GRANULARITY) == hal::nvs::Result::OK);
    assert(!mock::nvs::is_erased(REGION, 0U, GRANULARITY));
    assert(hal::nvs::erase(nvs) == hal::nvs::Result::OK);
    assert(mock::nvs::is_erased(REGION, 0U, mock::nvs::REGION_SIZE));
    // 擦完之后能重新写
    assert(hal::nvs::write(nvs, 0U, data, GRANULARITY) == hal::nvs::Result::OK);
    // 强制失败
    mock::nvs::set_write_result(REGION, hal::nvs::Result::ERROR);
    assert(hal::nvs::write(nvs, GRANULARITY, data, GRANULARITY) == hal::nvs::Result::ERROR);
    mock::nvs::set_erase_result(REGION, hal::nvs::Result::ERROR);
    assert(hal::nvs::erase(nvs) == hal::nvs::Result::ERROR);
    // 不可用
    mock::nvs::set_ready(REGION, false);
    assert(hal::nvs::read(nvs, 0U, data, 1U) == hal::nvs::Result::NOT_READY);
    assert(hal::nvs::write(nvs, GRANULARITY, data, GRANULARITY) == hal::nvs::Result::NOT_READY);
    assert(hal::nvs::erase(nvs) == hal::nvs::Result::NOT_READY);
}

} // namespace

int main()
{
    mock::reset();
    erased_region_reads_0xff();
    write_requires_alignment_and_erased_area();
    bounds_and_arguments_are_checked();
    erase_clears_the_region_and_failures_are_reported();
    return 0;
}

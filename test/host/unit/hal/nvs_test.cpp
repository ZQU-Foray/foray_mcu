// hal::nvs::Region 在 platform/mock 上的契约语义：大小与粒度、读写、只能写在擦除态上、
// 对齐、越界、可用性、强制失败，以及"忙"（后台编程、别的调用占着芯片）与启动期的忙等。
#include "hal/nvs.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"

#include <cassert>
#include <cstdint>

namespace
{

constexpr std::size_t GRANULARITY{mock::nvs::WRITE_GRANULARITY};

void erased_region_reads_0xff()
{
    mock::nvs::Region region;
    hal::nvs::Region &nvs = region; // 经接口调用
    assert(nvs.size() == mock::nvs::REGION_SIZE);
    assert(nvs.write_granularity() == GRANULARITY);
    std::uint8_t bytes[GRANULARITY]{};
    assert(nvs.read(0U, bytes, sizeof(bytes)) == hal::nvs::Result::OK);
    for (const std::uint8_t byte : bytes)
    {
        assert(byte == 0xFFU);
    }
}

void write_requires_alignment_and_erased_area()
{
    mock::nvs::Region region;
    hal::nvs::Region &nvs = region; // 经接口调用
    std::uint8_t data[2U * GRANULARITY]{};
    for (std::size_t index = 0U; index < sizeof(data); ++index)
    {
        data[index] = static_cast<std::uint8_t>(index + 1U);
    }
    // 对齐不符
    assert(nvs.write(1U, data, GRANULARITY) == hal::nvs::Result::NOT_ALIGNED);
    assert(nvs.write(0U, data, GRANULARITY - 1U) == hal::nvs::Result::NOT_ALIGNED);
    // 正常写
    assert(nvs.write(0U, data, GRANULARITY) == hal::nvs::Result::OK);
    std::uint8_t readback[GRANULARITY]{};
    assert(nvs.read(0U, readback, sizeof(readback)) == hal::nvs::Result::OK);
    for (std::size_t index = 0U; index < sizeof(readback); ++index)
    {
        assert(readback[index] == data[index]);
    }
    // 同一位置再写：不是擦除态
    assert(nvs.write(0U, data, GRANULARITY) == hal::nvs::Result::NOT_ERASED);
    // 第二块还是擦除态：能写
    assert(nvs.write(GRANULARITY, data + GRANULARITY, GRANULARITY) == hal::nvs::Result::OK);
    assert(region.write_count() == 2U);
}

void bounds_and_arguments_are_checked()
{
    mock::nvs::Region region;
    hal::nvs::Region &nvs = region; // 经接口调用
    std::uint8_t data[GRANULARITY]{};
    assert(nvs.read(mock::nvs::REGION_SIZE, data, 1U) == hal::nvs::Result::INVALID_ARGUMENT);
    assert(nvs.read(mock::nvs::REGION_SIZE - 1U, data, 2U) == hal::nvs::Result::INVALID_ARGUMENT);
    assert(nvs.read(0U, nullptr, 1U) == hal::nvs::Result::INVALID_ARGUMENT);
    assert(nvs.read(0U, data, 0U) == hal::nvs::Result::INVALID_ARGUMENT);
    assert(nvs.write(mock::nvs::REGION_SIZE - GRANULARITY, data, 2U * GRANULARITY) ==
           hal::nvs::Result::INVALID_ARGUMENT);
    assert(nvs.write(0U, nullptr, GRANULARITY) == hal::nvs::Result::INVALID_ARGUMENT);
}

void erase_clears_the_region_and_failures_are_reported()
{
    mock::nvs::Region region;
    hal::nvs::Region &nvs = region; // 经接口调用
    std::uint8_t data[GRANULARITY]{};
    assert(nvs.write(0U, data, GRANULARITY) == hal::nvs::Result::OK);
    assert(!region.is_erased(0U, GRANULARITY));
    assert(nvs.erase() == hal::nvs::Result::OK);
    assert(region.is_erased(0U, mock::nvs::REGION_SIZE));
    // 擦完之后能重新写
    assert(nvs.write(0U, data, GRANULARITY) == hal::nvs::Result::OK);
    // 强制失败
    region.set_write_result(hal::nvs::Result::ERROR);
    assert(nvs.write(GRANULARITY, data, GRANULARITY) == hal::nvs::Result::ERROR);
    region.set_erase_result(hal::nvs::Result::ERROR);
    assert(nvs.erase() == hal::nvs::Result::ERROR);
    // 不可用
    region.set_ready(false);
    assert(nvs.read(0U, data, 1U) == hal::nvs::Result::NOT_READY);
    assert(nvs.write(GRANULARITY, data, GRANULARITY) == hal::nvs::Result::NOT_READY);
    assert(nvs.erase() == hal::nvs::Result::NOT_READY);
}

void fresh_region_is_idle()
{
    mock::nvs::Region region;
    hal::nvs::Region &nvs = region; // 经接口调用
    assert(!nvs.busy());
    assert(region.busy_count() == 0U);
}

void programming_in_background_reports_busy()
{
    mock::nvs::Region region;
    hal::nvs::Region &nvs = region; // 经接口调用
    std::uint8_t data[GRANULARITY]{};
    data[0] = 0x11U;
    region.set_program_polls(2U);
    // 写成功：数据交出去了，芯片接着忙两次
    assert(nvs.write(0U, data, GRANULARITY) == hal::nvs::Result::OK);
    assert(nvs.busy());
    std::uint8_t readback[GRANULARITY]{};
    assert(nvs.read(0U, readback, sizeof(readback)) == hal::nvs::Result::BUSY);
    assert(region.busy_count() == 1U);
    // 忙完就能读了
    assert(!nvs.busy());
    assert(nvs.read(0U, readback, sizeof(readback)) == hal::nvs::Result::OK);
    assert(readback[0] == data[0]);
    // 下一次写照样会忙
    std::uint8_t second[GRANULARITY]{};
    second[0] = 0x22U;
    assert(nvs.write(GRANULARITY, second, GRANULARITY) == hal::nvs::Result::OK);
    assert(nvs.busy());
    // 编程中还剩次数时擦除：先等它完成再擦（不返回 BUSY）
    assert(nvs.erase() == hal::nvs::Result::OK);
    assert(!nvs.busy());
    assert(region.is_erased(0U, mock::nvs::REGION_SIZE));
}

void forced_busy_returns_busy_and_changes_nothing()
{
    mock::nvs::Region region;
    hal::nvs::Region &nvs = region; // 经接口调用
    std::uint8_t data[GRANULARITY]{};
    data[0] = 0x5AU;
    region.force_busy(true);
    assert(nvs.busy());
    assert(nvs.write(0U, data, GRANULARITY) == hal::nvs::Result::BUSY);
    assert(region.busy_count() == 1U);
    assert(region.is_erased(0U, GRANULARITY)); // 什么都没写
    assert(nvs.erase() == hal::nvs::Result::BUSY);
    assert(region.busy_count() == 2U);
    std::uint8_t readback[GRANULARITY]{};
    assert(nvs.read(0U, readback, sizeof(readback)) == hal::nvs::Result::BUSY);
    assert(region.busy_count() == 3U);
    // 放开后照常
    region.force_busy(false);
    assert(!nvs.busy());
    assert(nvs.write(0U, data, GRANULARITY) == hal::nvs::Result::OK);
}

void wait_until_idle_waits_for_programming_and_gives_up()
{
    mock::nvs::Region region;
    hal::nvs::Region &nvs = region; // 经接口调用
    std::uint8_t data[GRANULARITY]{};
    // 编程中：等几次就落下
    region.set_program_polls(5U);
    assert(nvs.write(0U, data, GRANULARITY) == hal::nvs::Result::OK);
    const hal::os::Microseconds before = hal::os::now_us();
    assert(hal::nvs::wait_until_idle(nvs, hal::nvs::BOOT_WAIT_LIMIT_US));
    assert(hal::os::now_us() - before == 5U); // 每次答"忙"推进 1 µs
    assert(!nvs.busy());
    // 一直忙：到上限返回 false，时钟推进了至少一个上限
    region.force_busy(true);
    const hal::os::Microseconds started = hal::os::now_us();
    assert(!hal::nvs::wait_until_idle(nvs, hal::nvs::BOOT_WAIT_LIMIT_US));
    assert(hal::os::now_us() - started >= hal::nvs::BOOT_WAIT_LIMIT_US);
    region.force_busy(false);
    assert(hal::nvs::wait_until_idle(nvs, hal::nvs::BOOT_WAIT_LIMIT_US));
}

} // namespace

int main()
{
    mock::reset();
    erased_region_reads_0xff();
    write_requires_alignment_and_erased_area();
    bounds_and_arguments_are_checked();
    erase_clears_the_region_and_failures_are_reported();
    fresh_region_is_idle();
    programming_in_background_reports_busy();
    forced_busy_returns_busy_and_changes_nothing();
    wait_until_idle_waits_for_programming_and_gives_up();
    return 0;
}

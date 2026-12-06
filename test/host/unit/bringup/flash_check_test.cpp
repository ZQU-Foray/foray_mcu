// bringup::FlashCheck 在 platform/mock 上的自检流程：整区擦除、写、读回核对；
// mock 能模拟后台编程（写返回后仍忙）与读回不一致。
#include "bringup/flash_check.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"

#include <cassert>
#include <cstddef>
#include <cstdint>

namespace
{

using hal::nvs::Result;
using Stage = bringup::FlashCheck::Stage;

bringup::FlashCheck::Config config_of(mock::nvs::Region &region, std::uint32_t records) noexcept
{
    bringup::FlashCheck::Config config{};
    config.nvs = &region;
    config.parameters.records = records;
    return config;
}

// 推进到 PASSED 或 FAILED（最多一万轮：mock 的"忙"每答一次推进 1 µs，不会卡住）
void run_to_end(bringup::FlashCheck &check) noexcept
{
    for (std::uint32_t round = 0U; round < 10000U; ++round)
    {
        if (check.report().stage == Stage::PASSED || check.report().stage == Stage::FAILED)
        {
            return;
        }
        check.step(hal::os::now_us());
    }
    assert(false);
}

void normal_flow_passes()
{
    mock::reset();
    mock::nvs::Region region;
    bringup::FlashCheck check;
    assert(check.init(config_of(region, 8U)));
    assert(check.report().stage == Stage::WRITING);
    assert(check.report().erase_result == Result::OK);
    run_to_end(check);
    assert(check.report().stage == Stage::PASSED);
    assert(check.report().written == 8U);
    assert(check.report().verified == 8U);
    assert(check.report().mismatches == 0U);
    assert(check.report().first_error == Result::OK);
    assert(check.report().returned_while_programming == 0U); // mock 默认写完立即空闲
    assert(region.write_count() == 8U);
    assert(region.erase_count() == 1U);
    // 写进去的不是整条 0xFF（否则"读回一致"什么也证明不了）
    assert(!region.is_erased(0U, 32U));
}

void write_returns_while_programming()
{
    mock::reset();
    mock::nvs::Region region;
    region.set_program_polls(3U); // 每次写之后忙 3 次：write() 先返回，完成靠"中断"
    bringup::FlashCheck check;
    assert(check.init(config_of(region, 8U)));
    run_to_end(check);
    assert(check.report().stage == Stage::PASSED);
    assert(check.report().verified == 8U);
    assert(check.report().returned_while_programming > 0U); // 没有等到编程完成才返回
    assert(check.report().busy_seen > 0U);
}

void mismatching_readback_fails()
{
    mock::reset();
    mock::nvs::Region region;
    bringup::FlashCheck check;
    assert(check.init(config_of(region, 8U)));
    // 先写完（可能已经进了核对阶段），再把第 1 条的一个字节改掉
    for (std::uint32_t round = 0U; round < 1000U && check.report().written < 8U; ++round)
    {
        check.step(hal::os::now_us());
    }
    assert(check.report().written == 8U);
    region.poke(bringup::FlashCheck::RECORD_SIZE + 3U, 0x00U);
    run_to_end(check);
    assert(check.report().mismatches == 1U);
    assert(check.report().verified == 7U);
    assert(check.report().stage == Stage::FAILED);
    assert(check.report().first_error == Result::OK); // 读本身成功，是不一致
}

void erase_failure_is_reported_but_boots()
{
    mock::reset();
    mock::nvs::Region region;
    region.set_erase_result(Result::ERROR);
    bringup::FlashCheck check;
    assert(check.init(config_of(region, 4U))); // 擦除失败不让启动失败
    assert(check.report().erase_result == Result::ERROR);
    // 区本来就是擦除态：擦除失败不影响后面的写与核对
    run_to_end(check);
    assert(check.report().stage == Stage::PASSED);
}

void write_failure_is_recorded()
{
    mock::reset();
    mock::nvs::Region region;
    bringup::FlashCheck check;
    assert(check.init(config_of(region, 4U)));
    region.set_write_result(Result::ERROR);
    check.step(hal::os::now_us());
    assert(check.report().stage == Stage::FAILED);
    assert(check.report().first_error == Result::ERROR);
    assert(check.report().written == 0U);
}

void rejects_bad_parameters()
{
    mock::reset();
    mock::nvs::Region region;
    bringup::FlashCheck check;
    assert(!check.init(config_of(region, 0U))); // 一条都不写
    bringup::FlashCheck::Config config = config_of(region, 0U);
    config.nvs = nullptr;
    assert(!check.init(config));
    // 区 4 KB / 32 B = 128 条
    assert(!check.init(config_of(region, 129U)));
    assert(check.report().stage == Stage::FAILED);
    assert(check.report().first_error == Result::INVALID_ARGUMENT);
}

} // namespace

int main()
{
    normal_flow_passes();
    write_returns_while_programming();
    mismatching_readback_fails();
    erase_failure_is_reported_but_boots();
    write_failure_is_recorded();
    rejects_bad_parameters();
    return 0;
}

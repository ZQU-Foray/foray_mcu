#ifndef BRINGUP_FLASH_CHECK_HPP
#define BRINGUP_FLASH_CHECK_HPP

#include "hal/nvs.hpp"
#include "hal/os/clock.hpp"

#include <cstdint>

namespace bringup
{

/**
 * @brief 外部 Flash 自检：启动时整区擦除测试区；任务里按 32 B 一条写 records 条、再逐条读回核对。
 *
 * 写走的是运行期的不等待路径：write() 返回时芯片应该还在编程，完成靠中断（returned_while_programming
 * 记这种次数，为 0 说明写变成同步的了）。页编程与块擦除的用时由 port 的诊断量记录，bringup_probe.py 一起读。
 *
 * - 启动期（init）：检查参数（区可用、粒度 32 B、records 不超过区容量），整区擦除；擦除失败记在报告里，
 *   不让启动失败。
 * - 任务里（step）：每轮最多做一次写或一次读；芯片忙就记一次 busy_seen，下一轮再试。
 */
class FlashCheck final
{
  public:
    static constexpr std::uint32_t RECORD_SIZE{32U};

    enum class Stage : std::uint32_t
    {
        WRITING = 0U,
        VERIFYING = 1U,
        PASSED = 2U,
        FAILED = 3U
    };

    /** 来自 profile 的参数。 */
    struct Parameters
    {
        std::uint32_t records; // 写多少条 32 B，不超过区大小 / 32
    };

    /** 组合根注入的依赖与参数。 */
    struct Config
    {
        hal::nvs::Region *nvs;
        Parameters parameters;
    };

    /** 统计与诊断，调试器可读（只有运行 step() 的任务写）。 */
    struct Report
    {
        Stage stage;
        hal::nvs::Result erase_result;            // 启动时的整区擦除
        hal::nvs::Result first_error;             // 写或读的第一个失败（OK：没有）
        std::uint32_t written;                    // 写成功的条数
        std::uint32_t verified;                   // 读回一致的条数
        std::uint32_t mismatches;                 // 读回不一致的条数
        std::uint32_t busy_seen;                  // 遇到"忙"的次数
        std::uint32_t returned_while_programming; // write() 返回 OK 时 busy() 仍为 true 的次数
    };

    /**
     * @brief 启动期：检查参数，整区擦除。
     * @return 参数非法（或没有区）时返回 false；擦除失败也返回 true，失败记在报告里。
     */
    [[nodiscard]] bool init(const Config &config) noexcept;

    /** 每轮最多做一次写或一次读。 */
    void step(hal::os::Microseconds now) noexcept;

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    /** 第 record 条第 offset 字节：既不是整条 0xFF，也随条数变化。 */
    [[nodiscard]] static std::uint8_t byte_of(std::uint32_t record, std::uint32_t offset) noexcept;

    void fail(hal::nvs::Result result) noexcept;
    void write_one() noexcept;
    void verify_one() noexcept;

    Config config_{nullptr, Parameters{}};
    Report report_{};
};

} // namespace bringup

#endif // BRINGUP_FLASH_CHECK_HPP

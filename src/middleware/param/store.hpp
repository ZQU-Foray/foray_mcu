#ifndef MIDDLEWARE_PARAM_STORE_HPP
#define MIDDLEWARE_PARAM_STORE_HPP

#include "hal/nvs.hpp"
#include "middleware/param/group.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace param
{

/**
 * @brief 参数快照的 Flash 存储：32 B 一条，BEGIN → 若干 ENTRIES → END，只存与默认值不同的字段。
 *
 * - 记录格式（小端，没用到的字节写 0）：
 *   BEGIN  0x01 | 格式版本 | 0 | 快照序号 | 8–11 魔数 "PRMS"
 *   ENTRIES 0x02 | 本条的条目数 1–3 | 0 | 快照序号 | 3 组"键 4 B + 值 4 B"
 *   END    0x03 | 格式版本 | 0 | 快照序号 | 8–11 条目总数 | 12–15 CRC-32（从 BEGIN 起每条 32 B，加 END 的前 12 字节）
 * - 日志式追加，运行期不擦除；写到一半掉电或作废的那份没有 END，载入时跳过、退回前一份。
 * - 扫描、载入与压缩只在启动期（`boot_init()` 里），此时可以忙等 `busy()`；保存每轮最多写一条 32 B。
 *
 * 只给 Registry 用：它拿着各个组的 GroupView 与按组序、字段序排好的键，交给这里去比差异、造记录。
 */
class Store final
{
  public:
    static constexpr std::size_t RECORD_SIZE{32U};
    static constexpr std::size_t ENTRIES_PER_RECORD{3U};
    static constexpr std::size_t MAX_SOURCE_GROUPS{16U};
    static constexpr std::uint8_t FORMAT_VERSION{1U};
    static constexpr std::uint32_t MAGIC{0x534D5250U}; // 内存里依次是 'P' 'R' 'M' 'S'

    /** 一份快照的来源：各组的视图，与按组序、字段序排好的键。 */
    struct Source
    {
        const GroupView *groups;
        std::size_t group_count;
        const std::uint32_t *keys;
        std::size_t field_count;
    };

    /** 打开（扫描）的结果。 */
    enum class OpenResult : std::uint8_t
    {
        OK = 0U,
        UNAVAILABLE = 1U, // 没有区、区不可用、参数不对，或读不出来（这次上电不保存、不压缩）
        DAMAGED = 2U      // 日志中间有写坏的记录：保存之前要压缩
    };

    /** 一次保存的结果（Registry 的报告也用它）。 */
    enum class SaveResult : std::uint8_t
    {
        NONE = 0U,
        SAVED = 1U,
        FULL = 2U,
        ABANDONED = 3U,
        UNAVAILABLE = 4U,
        ERROR = 5U
    };

    /** 载入时逐条交出快照里的条目。 */
    struct Sink
    {
        void *context;
        void (*entry)(void *context, std::uint32_t key, std::uint32_t value) noexcept;
    };

    /**
     * @brief 启动期：扫描日志，记下最新的有效快照与追加位置。
     * @note 内容不对（不是擦除态，也不是合法的记录）算写坏了，要压缩；读不出来不算，这一区这次上电不可用。
     */
    [[nodiscard]] OpenResult open(hal::nvs::Region *region) noexcept;

    [[nodiscard]] bool available() const noexcept
    {
        return storage_available_;
    }

    [[nodiscard]] bool has_snapshot() const noexcept
    {
        return has_snapshot_;
    }

    [[nodiscard]] std::uint32_t snapshot_sequence() const noexcept
    {
        return newest_sequence_;
    }

    [[nodiscard]] std::size_t capacity_records() const noexcept
    {
        return capacity_;
    }

    [[nodiscard]] std::size_t used_records() const noexcept
    {
        return append_slot_;
    }

    [[nodiscard]] std::uint32_t busy_retries() const noexcept
    {
        return busy_retries_;
    }

    [[nodiscard]] bool saving() const noexcept
    {
        return saving_;
    }

    /** 启动期：把最新快照的条目逐条交给 sink。 */
    void load(const Sink &sink) noexcept;

    /** 启动期：要不要在保存之前压缩（日志写坏，或剩下的条数放不下一份最大的快照）。 */
    [[nodiscard]] bool needs_compaction(const Source &source) const noexcept;

    /** 启动期：整区擦除后把各组现在的差异写成一份新快照；失败时 available() 变 false。 */
    [[nodiscard]] bool compact(const Source &source) noexcept;

    /**
     * @brief 运行期：没在保存时开始一份，然后每轮最多写一条 32 B。
     * @return NONE：还在写（含芯片忙，下一轮再来）；SAVED/FULL/ABANDONED/ERROR/UNAVAILABLE：这一轮结束了。
     * @note 开始之前由调用方确认"每个组都已经处理到最新的 sequence"（保存的是已生效的值）。
     */
    [[nodiscard]] SaveResult step(const Source &source) noexcept;

  private:
    struct Entry
    {
        std::uint32_t key;
        std::uint32_t value;
    };

    [[nodiscard]] bool boot_read(std::size_t slot, std::array<std::uint8_t, RECORD_SIZE> &record) const noexcept;
    [[nodiscard]] bool boot_write(std::size_t slot, const std::array<std::uint8_t, RECORD_SIZE> &record) noexcept;
    [[nodiscard]] std::size_t count_different(const Source &source) const noexcept;
    [[nodiscard]] std::size_t next_different(const Source &source, std::size_t cursor) const noexcept;
    [[nodiscard]] bool
    locate(const Source &source, std::size_t flat, std::size_t &group, std::size_t &field) const noexcept;
    [[nodiscard]] bool entry_at(const Source &source, std::size_t flat, Entry &entry) const noexcept;

    static void put_begin(std::array<std::uint8_t, RECORD_SIZE> &record, std::uint32_t sequence) noexcept;
    static void put_entries(std::array<std::uint8_t, RECORD_SIZE> &record,
                            std::uint32_t sequence,
                            std::size_t count,
                            const Entry *entries) noexcept;
    static void put_end(std::array<std::uint8_t, RECORD_SIZE> &record,
                        std::uint32_t sequence,
                        std::uint32_t entries,
                        std::uint32_t crc) noexcept;
    [[nodiscard]] bool begin_save(const Source &source) noexcept;
    [[nodiscard]] bool sequences_unchanged(const Source &source) const noexcept;

    /** 运行期写一条的结果：写进了、芯片忙、失败。 */
    enum class WriteOutcome : std::uint8_t
    {
        WRITTEN = 0U,
        BUSY = 1U,
        FAILED = 2U
    };
    [[nodiscard]] WriteOutcome write_record_runtime(std::size_t slot,
                                                    const std::array<std::uint8_t, RECORD_SIZE> &record) noexcept;
    void abandon_progress() noexcept;

    hal::nvs::Region *region_{nullptr};
    std::size_t stride_{0U}; // open() 里设成区的写粒度
    std::size_t capacity_{0U};
    std::size_t append_slot_{0U};
    std::uint32_t newest_sequence_{0U};
    std::size_t newest_start_slot_{0U};
    std::size_t newest_end_slot_{0U};
    std::uint32_t newest_entry_count_{0U};
    bool has_snapshot_{false};
    bool damaged_{false};
    bool storage_available_{false};
    std::uint32_t busy_retries_{0U};

    // 保存进行中的状态
    bool saving_{false};
    std::size_t save_start_slot_{0U}; // 这份从哪个槽开始
    std::size_t save_records_{0U};    // 这份已经写了几条
    std::size_t save_total_{0U};      // 这份一共几条
    std::size_t save_cursor_{0U};     // 下一个要找差异的字段（组序、字段序拍平的下标）
    std::uint32_t save_sequence_{0U};
    std::uint32_t save_crc_{0U};
    std::uint32_t save_entries_{0U};
    bool save_began_{false};
    std::array<std::uint32_t, MAX_SOURCE_GROUPS> save_group_sequences_{};
};

} // namespace param

#endif // MIDDLEWARE_PARAM_STORE_HPP

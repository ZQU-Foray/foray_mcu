#include "middleware/param/store.hpp"

#include "utils/crc/crc32.hpp"

#include <array>
#include <cstring>

namespace param
{

namespace
{

constexpr std::uint8_t KIND_BEGIN{0x01U};
constexpr std::uint8_t KIND_ENTRIES{0x02U};
constexpr std::uint8_t KIND_END{0x03U};
constexpr std::size_t ENTRY_SIZE{8U};       // 键 4 B + 值 4 B
constexpr std::size_t ENTRIES_OFFSET{8U};   // 条目从记录的第 8 字节开始
constexpr std::size_t CRC_OFFSET{12U};      // END 里 CRC-32 的位置
constexpr std::size_t END_CRC_COVERED{12U}; // END 参与 CRC 的前 12 字节
constexpr std::size_t END_ENTRY_COUNT_OFFSET{8U};

std::uint32_t get_u32(const std::uint8_t *bytes) noexcept
{
    return static_cast<std::uint32_t>(bytes[0]) | (static_cast<std::uint32_t>(bytes[1]) << 8U) |
           (static_cast<std::uint32_t>(bytes[2]) << 16U) | (static_cast<std::uint32_t>(bytes[3]) << 24U);
}

void put_u32(std::uint8_t *bytes, std::uint32_t value) noexcept
{
    bytes[0] = static_cast<std::uint8_t>(value & 0xFFU);
    bytes[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
    bytes[2] = static_cast<std::uint8_t>((value >> 16U) & 0xFFU);
    bytes[3] = static_cast<std::uint8_t>((value >> 24U) & 0xFFU);
}

bool is_erased(const std::array<std::uint8_t, Store::RECORD_SIZE> &record) noexcept
{
    for (const std::uint8_t byte : record)
    {
        if (byte != 0xFFU)
        {
            return false;
        }
    }
    return true;
}

} // namespace

void Store::put_begin(std::array<std::uint8_t, RECORD_SIZE> &record, std::uint32_t sequence) noexcept
{
    record.fill(0U);
    record[0] = KIND_BEGIN;
    record[1] = FORMAT_VERSION;
    put_u32(record.data() + 4U, sequence);
    put_u32(record.data() + 8U, MAGIC);
}

void Store::put_entries(std::array<std::uint8_t, RECORD_SIZE> &record,
                        std::uint32_t sequence,
                        std::size_t count,
                        const Entry *entries) noexcept
{
    record.fill(0U);
    record[0] = KIND_ENTRIES;
    record[1] = static_cast<std::uint8_t>(count);
    put_u32(record.data() + 4U, sequence);
    for (std::size_t index = 0U; index < count; ++index)
    {
        put_u32(record.data() + ENTRIES_OFFSET + index * ENTRY_SIZE, entries[index].key);
        put_u32(record.data() + ENTRIES_OFFSET + index * ENTRY_SIZE + 4U, entries[index].value);
    }
}

void Store::put_end(std::array<std::uint8_t, RECORD_SIZE> &record,
                    std::uint32_t sequence,
                    std::uint32_t entries,
                    std::uint32_t crc) noexcept
{
    record.fill(0U);
    record[0] = KIND_END;
    record[1] = FORMAT_VERSION;
    put_u32(record.data() + 4U, sequence);
    put_u32(record.data() + END_ENTRY_COUNT_OFFSET, entries);
    put_u32(record.data() + CRC_OFFSET, crc);
}

bool Store::boot_read(std::size_t slot, std::array<std::uint8_t, RECORD_SIZE> &record) const noexcept
{
    if (region_ == nullptr)
    {
        return false;
    }
    if (!hal::nvs::wait_until_idle(*region_, hal::nvs::BOOT_WAIT_LIMIT_US))
    {
        return false;
    }
    return region_->read(slot * stride_, record.data(), RECORD_SIZE) == hal::nvs::Result::OK;
}

bool Store::boot_write(std::size_t slot, const std::array<std::uint8_t, RECORD_SIZE> &record) noexcept
{
    if (region_ == nullptr)
    {
        return false;
    }
    if (!hal::nvs::wait_until_idle(*region_, hal::nvs::BOOT_WAIT_LIMIT_US))
    {
        return false;
    }
    return region_->write(slot * stride_, record.data(), RECORD_SIZE) == hal::nvs::Result::OK;
}

Store::OpenResult Store::open(hal::nvs::Region *region) noexcept
{
    region_ = nullptr;
    capacity_ = 0U;
    append_slot_ = 0U;
    newest_sequence_ = 0U;
    newest_start_slot_ = 0U;
    newest_end_slot_ = 0U;
    newest_entry_count_ = 0U;
    has_snapshot_ = false;
    damaged_ = false;
    storage_available_ = false;
    busy_retries_ = 0U;
    saving_ = false;
    save_records_ = 0U;
    save_total_ = 0U;
    save_cursor_ = 0U;
    save_sequence_ = 0U;
    save_crc_ = crc::CRC32_INITIAL;
    save_entries_ = 0U;
    save_began_ = false;
    if (region == nullptr || region->size() == 0U || region->write_granularity() != RECORD_SIZE)
    {
        return OpenResult::UNAVAILABLE;
    }
    region_ = region;
    stride_ = RECORD_SIZE;
    capacity_ = region->size() / stride_;
    if (capacity_ == 0U)
    {
        region_ = nullptr;
        return OpenResult::UNAVAILABLE;
    }
    storage_available_ = true;

    // 从第 0 条往后扫：擦除态是日志末尾；快照外只认 BEGIN；快照里认 ENTRIES 与 END，
    // 遇到新的 BEGIN 说明上一份没写完；其他都是写坏了。
    std::size_t slot = 0U;
    bool in_snapshot = false;
    std::uint32_t sequence = 0U;
    std::uint32_t crc = 0U;
    std::uint32_t entries = 0U;
    std::size_t start_slot = 0U;
    for (; slot < capacity_; ++slot)
    {
        std::array<std::uint8_t, RECORD_SIZE> record{};
        if (!boot_read(slot, record))
        {
            // 读不出来（芯片不应答、一直不空闲）不是日志写坏了：这次上电不用这一区，也不压缩，
            // 免得把还能读的快照整区擦掉
            region_ = nullptr;
            storage_available_ = false;
            has_snapshot_ = false;
            return OpenResult::UNAVAILABLE;
        }
        if (is_erased(record))
        {
            break;
        }
        const std::uint8_t kind = record[0];
        const bool begin = kind == KIND_BEGIN && record[1] == FORMAT_VERSION && get_u32(record.data() + 8U) == MAGIC;
        if (!in_snapshot)
        {
            if (!begin)
            {
                damaged_ = true;
                break;
            }
            in_snapshot = true;
            sequence = get_u32(record.data() + 4U);
            crc = crc::crc32_update(crc::CRC32_INITIAL, record.data(), RECORD_SIZE);
            entries = 0U;
            start_slot = slot;
            continue;
        }
        if (begin)
        {
            // 上一份没写完（掉电或作废）：从这条开始新的一份
            sequence = get_u32(record.data() + 4U);
            crc = crc::crc32_update(crc::CRC32_INITIAL, record.data(), RECORD_SIZE);
            entries = 0U;
            start_slot = slot;
            continue;
        }
        const std::size_t record_entries = record[1];
        if (kind == KIND_ENTRIES && record_entries >= 1U && record_entries <= ENTRIES_PER_RECORD &&
            get_u32(record.data() + 4U) == sequence)
        {
            crc = crc::crc32_update(crc, record.data(), RECORD_SIZE);
            entries += static_cast<std::uint32_t>(record_entries);
            continue;
        }
        if (kind == KIND_END && record[1] == FORMAT_VERSION && get_u32(record.data() + 4U) == sequence &&
            get_u32(record.data() + END_ENTRY_COUNT_OFFSET) == entries &&
            get_u32(record.data() + CRC_OFFSET) ==
                (crc::crc32_update(crc, record.data(), END_CRC_COVERED) ^ 0xFFFFFFFFU))
        {
            // 有效的一份：记成"最新"
            has_snapshot_ = true;
            newest_sequence_ = sequence;
            newest_start_slot_ = start_slot;
            newest_end_slot_ = slot;
            newest_entry_count_ = entries;
            in_snapshot = false;
            continue;
        }
        damaged_ = true;
        break;
    }
    append_slot_ = slot;
    return damaged_ ? OpenResult::DAMAGED : OpenResult::OK;
}

void Store::load(const Sink &sink) noexcept
{
    if (!has_snapshot_ || region_ == nullptr || sink.entry == nullptr)
    {
        return;
    }
    for (std::size_t slot = newest_start_slot_; slot <= newest_end_slot_; ++slot)
    {
        std::array<std::uint8_t, RECORD_SIZE> record{};
        if (!boot_read(slot, record))
        {
            // 扫描时读得出、这里读不出：已交出的条目留着，这次上电不再保存，也不压缩
            storage_available_ = false;
            return;
        }
        if (record[0] != KIND_ENTRIES || get_u32(record.data() + 4U) != newest_sequence_)
        {
            continue;
        }
        const std::size_t count = record[1];
        for (std::size_t index = 0U; index < count && index < ENTRIES_PER_RECORD; ++index)
        {
            sink.entry(sink.context,
                       get_u32(record.data() + ENTRIES_OFFSET + index * ENTRY_SIZE),
                       get_u32(record.data() + ENTRIES_OFFSET + index * ENTRY_SIZE + 4U));
        }
    }
}

bool Store::locate(const Source &source, std::size_t flat, std::size_t &group, std::size_t &field) const noexcept
{
    for (std::size_t index = 0U; index < source.group_count; ++index)
    {
        const std::size_t count = source.groups[index].field_count;
        if (flat < count)
        {
            group = index;
            field = flat;
            return true;
        }
        flat -= count;
    }
    return false;
}

bool Store::entry_at(const Source &source, std::size_t flat, Entry &entry) const noexcept
{
    std::size_t group = 0U;
    std::size_t field = 0U;
    if (!locate(source, flat, group, field))
    {
        return false;
    }
    const GroupView &view = source.groups[group];
    const std::size_t offset = view.fields[field].offset;
    // 按 4 字节位模式比：-0.0 与 0.0 算不同，不要紧
    if (std::memcmp(view.pending + offset, view.defaults + offset, 4U) == 0)
    {
        return false;
    }
    entry.key = source.keys[flat];
    std::memcpy(&entry.value, view.pending + offset, 4U);
    return true;
}

std::size_t Store::count_different(const Source &source) const noexcept
{
    std::size_t count = 0U;
    for (std::size_t flat = 0U; flat < source.field_count; ++flat)
    {
        Entry entry{};
        if (entry_at(source, flat, entry))
        {
            ++count;
        }
    }
    return count;
}

std::size_t Store::next_different(const Source &source, std::size_t cursor) const noexcept
{
    for (std::size_t flat = cursor; flat < source.field_count; ++flat)
    {
        Entry entry{};
        if (entry_at(source, flat, entry))
        {
            return flat;
        }
    }
    return source.field_count;
}

bool Store::needs_compaction(const Source &source) const noexcept
{
    if (!storage_available_)
    {
        return false;
    }
    if (damaged_)
    {
        return true;
    }
    const std::size_t largest = 2U + (source.field_count + ENTRIES_PER_RECORD - 1U) / ENTRIES_PER_RECORD;
    return capacity_ - append_slot_ < largest;
}

bool Store::compact(const Source &source) noexcept
{
    if (!storage_available_ || region_ == nullptr)
    {
        return false;
    }
    // 128 KB 的区是两个 64 KB 块，约 0.3 s；只在这里（启动期）擦
    if (region_->erase() != hal::nvs::Result::OK)
    {
        storage_available_ = false;
        return false;
    }
    const std::uint32_t sequence = newest_sequence_ + 1U;
    std::uint32_t crc = crc::CRC32_INITIAL;
    std::uint32_t entries = 0U;
    std::size_t written = 0U;
    std::size_t cursor = 0U;
    std::array<std::uint8_t, RECORD_SIZE> record{};
    put_begin(record, sequence);
    if (!boot_write(written, record))
    {
        storage_available_ = false;
        return false;
    }
    crc = crc::crc32_update(crc, record.data(), RECORD_SIZE);
    ++written;
    for (;;)
    {
        std::size_t flat = next_different(source, cursor);
        if (flat >= source.field_count)
        {
            break;
        }
        Entry batch[ENTRIES_PER_RECORD]{};
        std::size_t count = 0U;
        while (flat < source.field_count && count < ENTRIES_PER_RECORD)
        {
            Entry entry{};
            if (entry_at(source, flat, entry))
            {
                batch[count] = entry;
                ++count;
            }
            ++flat;
        }
        cursor = flat;
        put_entries(record, sequence, count, batch);
        if (!boot_write(written, record))
        {
            storage_available_ = false;
            return false;
        }
        crc = crc::crc32_update(crc, record.data(), RECORD_SIZE);
        entries += static_cast<std::uint32_t>(count);
        ++written;
    }
    // 先把 END 的前 12 字节填好，再算覆盖它们的 CRC：顺序不能反（参数求值会先算 CRC）
    put_end(record, sequence, entries, 0U);
    put_u32(record.data() + CRC_OFFSET, crc::crc32_update(crc, record.data(), END_CRC_COVERED) ^ 0xFFFFFFFFU);
    if (!boot_write(written, record))
    {
        storage_available_ = false;
        return false;
    }
    ++written;
    append_slot_ = written;
    newest_sequence_ = sequence;
    newest_start_slot_ = 0U;
    newest_end_slot_ = written - 1U;
    newest_entry_count_ = entries;
    has_snapshot_ = true;
    damaged_ = false;
    return true;
}

bool Store::begin_save(const Source &source) noexcept
{
    const std::size_t different = count_different(source);
    const std::size_t total = 2U + (different + ENTRIES_PER_RECORD - 1U) / ENTRIES_PER_RECORD;
    // 放不下：运行期不擦除，等下次启动压缩
    if (append_slot_ + total > capacity_)
    {
        return false;
    }
    save_sequence_ = newest_sequence_ + 1U;
    save_crc_ = crc::CRC32_INITIAL;
    save_entries_ = 0U;
    save_total_ = total;
    save_records_ = 0U;
    save_cursor_ = 0U;
    save_began_ = false;
    save_start_slot_ = append_slot_;
    for (std::size_t index = 0U; index < source.group_count && index < MAX_SOURCE_GROUPS; ++index)
    {
        save_group_sequences_[index] = *source.groups[index].sequence;
    }
    saving_ = true;
    return true;
}

bool Store::sequences_unchanged(const Source &source) const noexcept
{
    for (std::size_t index = 0U; index < source.group_count && index < MAX_SOURCE_GROUPS; ++index)
    {
        if (*source.groups[index].sequence != save_group_sequences_[index])
        {
            return false;
        }
    }
    return true;
}

void Store::abandon_progress() noexcept
{
    // 已经写下的记录不能重写：算进已用，下次保存从它们后面开始
    append_slot_ = save_start_slot_ + save_records_;
    saving_ = false;
}

Store::WriteOutcome Store::write_record_runtime(std::size_t slot,
                                                const std::array<std::uint8_t, RECORD_SIZE> &record) noexcept
{
    switch (region_->write(slot * stride_, record.data(), RECORD_SIZE))
    {
    case hal::nvs::Result::OK:
        return WriteOutcome::WRITTEN;
    case hal::nvs::Result::BUSY:
        ++busy_retries_;
        return WriteOutcome::BUSY;
    default:
        return WriteOutcome::FAILED;
    }
}

Store::SaveResult Store::step(const Source &source) noexcept
{
    if (!storage_available_ || region_ == nullptr)
    {
        return SaveResult::UNAVAILABLE;
    }
    if (!saving_ && !begin_save(source))
    {
        return SaveResult::FULL;
    }
    // 芯片忙：下一轮再写同一条
    if (region_->busy())
    {
        ++busy_retries_;
        return SaveResult::NONE;
    }
    std::array<std::uint8_t, RECORD_SIZE> record{};
    if (!save_began_)
    {
        put_begin(record, save_sequence_);
        const WriteOutcome outcome = write_record_runtime(save_start_slot_ + save_records_, record);
        if (outcome == WriteOutcome::BUSY)
        {
            return SaveResult::NONE;
        }
        if (outcome != WriteOutcome::WRITTEN)
        {
            abandon_progress();
            return SaveResult::ERROR;
        }
        save_crc_ = crc::crc32_update(save_crc_, record.data(), RECORD_SIZE);
        ++save_records_;
        save_began_ = true;
        return SaveResult::NONE;
    }
    std::size_t flat = next_different(source, save_cursor_);
    if (flat < source.field_count)
    {
        Entry batch[ENTRIES_PER_RECORD]{};
        std::size_t count = 0U;
        while (flat < source.field_count && count < ENTRIES_PER_RECORD)
        {
            Entry entry{};
            if (entry_at(source, flat, entry))
            {
                batch[count] = entry;
                ++count;
            }
            ++flat;
        }
        save_cursor_ = flat;
        put_entries(record, save_sequence_, count, batch);
        const WriteOutcome outcome = write_record_runtime(save_start_slot_ + save_records_, record);
        if (outcome == WriteOutcome::BUSY)
        {
            return SaveResult::NONE;
        }
        if (outcome != WriteOutcome::WRITTEN)
        {
            abandon_progress();
            return SaveResult::ERROR;
        }
        save_crc_ = crc::crc32_update(save_crc_, record.data(), RECORD_SIZE);
        save_entries_ += static_cast<std::uint32_t>(count);
        ++save_records_;
        return SaveResult::NONE;
    }
    // 写 END 之前核对每个组的 sequence 没变：变了这份作废，不留 END
    if (!sequences_unchanged(source))
    {
        abandon_progress();
        return SaveResult::ABANDONED;
    }
    // 先把 END 的前 12 字节填好，再算覆盖它们的 CRC：顺序不能反（参数求值会先算 CRC）
    put_end(record, save_sequence_, save_entries_, 0U);
    put_u32(record.data() + CRC_OFFSET, crc::crc32_update(save_crc_, record.data(), END_CRC_COVERED) ^ 0xFFFFFFFFU);
    const WriteOutcome outcome = write_record_runtime(save_start_slot_ + save_records_, record);
    if (outcome == WriteOutcome::BUSY)
    {
        return SaveResult::NONE;
    }
    if (outcome != WriteOutcome::WRITTEN)
    {
        abandon_progress();
        return SaveResult::ERROR;
    }
    const std::size_t total = save_records_ + 1U;
    append_slot_ = save_start_slot_ + total;
    newest_sequence_ = save_sequence_;
    newest_start_slot_ = save_start_slot_;
    newest_end_slot_ = append_slot_ - 1U;
    newest_entry_count_ = save_entries_;
    has_snapshot_ = true;
    saving_ = false;
    return SaveResult::SAVED;
}

} // namespace param

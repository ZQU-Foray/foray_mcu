#include "middleware/param/registry.hpp"

#include "hal/os/critical_section.hpp"

#include <cstring>

namespace param
{

namespace
{

constexpr std::uint32_t FNV_OFFSET{2166136261U};
constexpr std::uint32_t FNV_PRIME{16777619U};

std::uint32_t hash_text(std::uint32_t hash, const char *text) noexcept
{
    while (*text != '\0')
    {
        hash ^= static_cast<std::uint32_t>(static_cast<std::uint8_t>(*text));
        hash *= FNV_PRIME;
        ++text;
    }
    return hash;
}

std::uint32_t hash_value(std::uint32_t hash, std::uint8_t value) noexcept
{
    hash ^= static_cast<std::uint32_t>(value);
    return hash * FNV_PRIME;
}

/** "<组名>.<字段名>" 加类型的一个字节：字段改名、换组或改类型都会换一个键，旧值自动作废。 */
std::uint32_t field_key(const char *group, const Field &field) noexcept
{
    std::uint32_t hash = hash_text(FNV_OFFSET, group);
    hash = hash_text(hash, ".");
    hash = hash_text(hash, field.name);
    return hash_value(hash, static_cast<std::uint8_t>(field.type));
}

bool valid_group_name(const char *name) noexcept
{
    if (name == nullptr)
    {
        return false;
    }
    std::size_t length = 0U;
    while (name[length] != '\0')
    {
        const char value = name[length];
        if (!((value >= 'a' && value <= 'z') || (value >= '0' && value <= '9') || value == '_'))
        {
            return false;
        }
        ++length;
    }
    return length >= 1U && length <= Registry::MAX_GROUP_NAME;
}

bool same_text(const char *first, const char *second) noexcept
{
    std::size_t index = 0U;
    while (first[index] != '\0' && second[index] != '\0' && first[index] == second[index])
    {
        ++index;
    }
    return first[index] == second[index];
}

/** path 是不是 "<group>.<field>"。 */
bool path_matches(const char *path, const char *group, const char *field) noexcept
{
    std::size_t index = 0U;
    while (group[index] != '\0')
    {
        if (path[index] != group[index])
        {
            return false;
        }
        ++index;
    }
    if (path[index] != '.')
    {
        return false;
    }
    ++index;
    std::size_t position = 0U;
    while (field[position] != '\0')
    {
        if (path[index + position] != field[position])
        {
            return false;
        }
        ++position;
    }
    return path[index + position] == '\0';
}

} // namespace

bool Registry::init(const Config &config) noexcept
{
    nvs_ = config.nvs;
    store_ = Store{};
    groups_ = {};
    group_names_ = {};
    entries_ = {};
    keys_ = {};
    load_marks_ = {};
    report_ = Report{};
    group_count_ = 0U;
    field_count_ = 0U;
    loaded_ = false;
    save_pending_ = false;
    save_enabled_ = true;
    save_seen_ = 0U;
    reset_seen_ = 0U;
    control = Control{};
    return true;
}

bool Registry::add_view(const char *name, const GroupView &view) noexcept
{
    if (loaded_ || name == nullptr || view.pending == nullptr || !valid_group_name(name))
    {
        return false;
    }
    if (group_count_ >= MAX_GROUPS || view.field_count == 0U || view.field_count > MAX_GROUP_FIELDS ||
        field_count_ + view.field_count > MAX_FIELDS)
    {
        return false;
    }
    for (std::size_t index = 0U; index < group_count_; ++index)
    {
        if (same_text(group_names_[index], name))
        {
            return false;
        }
    }
    // 先查重：与已登记的字段、与这一组里前面的字段都不能撞
    for (std::size_t field = 0U; field < view.field_count; ++field)
    {
        const std::uint32_t key = field_key(name, view.fields[field]);
        for (std::size_t index = 0U; index < field_count_; ++index)
        {
            if (entries_[index].key == key)
            {
                return false;
            }
        }
        for (std::size_t other = 0U; other < field; ++other)
        {
            if (field_key(name, view.fields[other]) == key)
            {
                return false;
            }
        }
    }
    const std::uint8_t group_index = static_cast<std::uint8_t>(group_count_);
    groups_[group_count_] = view;
    group_names_[group_count_] = name;
    for (std::size_t field = 0U; field < view.field_count; ++field)
    {
        const std::uint32_t key = field_key(name, view.fields[field]);
        entries_[field_count_] = FieldEntry{key, group_index, static_cast<std::uint8_t>(field)};
        keys_[field_count_] = key;
        ++field_count_;
    }
    ++group_count_;
    report_.groups = static_cast<std::uint32_t>(group_count_);
    report_.fields = static_cast<std::uint32_t>(field_count_);
    return true;
}

Store::Source Registry::source() noexcept
{
    return Store::Source{groups_.data(), group_count_, keys_.data(), field_count_};
}

void Registry::on_entry(void *context, std::uint32_t key, std::uint32_t value) noexcept
{
    static_cast<Registry *>(context)->load_entry(key, value);
}

void Registry::load_entry(std::uint32_t key, std::uint32_t value) noexcept
{
    for (std::size_t index = 0U; index < field_count_; ++index)
    {
        if (entries_[index].key != key)
        {
            continue;
        }
        const FieldEntry &entry = entries_[index];
        GroupView &view = groups_[entry.group];
        std::memcpy(view.pending + view.fields[entry.field].offset, &value, 4U);
        load_marks_[entry.group].active = true;
        ++report_.loaded_fields;
        return;
    }
    ++report_.unknown_keys;
}

bool Registry::load() noexcept
{
    loaded_ = true;
    report_.loaded_fields = 0U;
    report_.unknown_keys = 0U;
    report_.compactions = 0U;
    report_.load_rejected_groups = 0U;
    if (nvs_ == nullptr)
    {
        report_.storage_available = false;
        update_report();
        return true;
    }
    (void)store_.open(nvs_);
    report_.storage_available = store_.available();
    if (!store_.available())
    {
        update_report();
        return true;
    }
    if (store_.has_snapshot())
    {
        const Store::Sink sink{this, &Registry::on_entry};
        store_.load(sink);
        // 有载入值的组：临界区里要求生效（sequence_ 加 1），记下这一次与 rejected_count
        const hal::os::CriticalSection lock;
        for (std::size_t index = 0U; index < group_count_; ++index)
        {
            LoadMark &mark = load_marks_[index];
            if (!mark.active)
            {
                continue;
            }
            GroupView &view = groups_[index];
            ++*view.sequence;
            mark.sequence = *view.sequence;
            mark.rejected = *view.rejected_count;
        }
    }
    if (store_.needs_compaction(source()))
    {
        if (store_.compact(source()))
        {
            report_.compactions = 1U;
        }
    }
    report_.storage_available = store_.available();
    update_report();
    return true;
}

bool Registry::all_settled() const noexcept
{
    for (std::size_t index = 0U; index < group_count_; ++index)
    {
        if (*groups_[index].applied_sequence != *groups_[index].sequence)
        {
            return false;
        }
    }
    return true;
}

void Registry::check_load_rejections() noexcept
{
    for (std::size_t index = 0U; index < group_count_; ++index)
    {
        LoadMark &mark = load_marks_[index];
        if (!mark.active)
        {
            continue;
        }
        const GroupView &view = groups_[index];
        if (*view.applied_sequence != *view.sequence)
        {
            continue; // 能力还没处理到载入的那一次
        }
        if (*view.rejected_count != mark.rejected)
        {
            report_.load_rejected_groups |= 1U << index;
        }
        mark.active = false;
    }
}

void Registry::apply_reset() noexcept
{
    const hal::os::CriticalSection lock;
    for (std::size_t index = 0U; index < group_count_; ++index)
    {
        GroupView &view = groups_[index];
        std::memcpy(view.pending, view.defaults, view.size);
        ++*view.sequence;
        // 恢复默认之后被拒也记进 load_rejected_groups（与载入值被拒同一个位，校准用）
        LoadMark &mark = load_marks_[index];
        mark.active = true;
        mark.sequence = *view.sequence;
        mark.rejected = *view.rejected_count;
    }
}

void Registry::step(hal::os::Microseconds) noexcept
{
    check_load_rejections();

    // 恢复默认：每个组回到 params.hpp 的值并要求生效，再记一次保存（保存出来是空快照）
    const std::uint32_t reset = control.reset_request;
    if (reset != reset_seen_)
    {
        reset_seen_ = reset;
        apply_reset();
        save_pending_ = true;
    }
    const std::uint32_t save = control.save_request;
    if (save != save_seen_)
    {
        save_seen_ = save;
        save_pending_ = true;
    }
    if (save_pending_ && save_enabled_)
    {
        // 保存的是已生效的值：各组的 applied_sequence 都追上了才开始；已经在写的让 Store 发现作废
        if (store_.saving() || all_settled())
        {
            const SaveResult result = store_.step(source());
            if (result != SaveResult::NONE)
            {
                report_.last_save = result;
                if (result == SaveResult::SAVED)
                {
                    ++report_.saves;
                    save_pending_ = false;
                }
                else if (result == SaveResult::ABANDONED)
                {
                    // 写的途中有组要求生效：这份作废，接着重来
                }
                else if (result == SaveResult::ERROR)
                {
                    // 追加位置不可信：本次上电不再保存，等启动时扫描
                    save_pending_ = false;
                    save_enabled_ = false;
                }
                else
                {
                    save_pending_ = false; // FULL / UNAVAILABLE
                }
            }
        }
    }
    update_report();
}

std::size_t Registry::field_count() const noexcept
{
    return field_count_;
}

bool Registry::field(std::size_t index, FieldInfo &info) const noexcept
{
    if (index >= field_count_)
    {
        return false;
    }
    const FieldEntry &entry = entries_[index];
    const GroupView &view = groups_[entry.group];
    info.group = group_names_[entry.group];
    info.name = view.fields[entry.field].name;
    info.type = view.fields[entry.field].type;
    info.key = entry.key;
    info.group_index = entry.group;
    return true;
}

bool Registry::find(const char *path, std::size_t &index) const noexcept
{
    if (path == nullptr)
    {
        return false;
    }
    for (std::size_t flat = 0U; flat < field_count_; ++flat)
    {
        const FieldEntry &entry = entries_[flat];
        const GroupView &view = groups_[entry.group];
        if (path_matches(path, group_names_[entry.group], view.fields[entry.field].name))
        {
            index = flat;
            return true;
        }
    }
    return false;
}

bool Registry::get(std::size_t index, std::uint32_t &bits) const noexcept
{
    if (index >= field_count_)
    {
        return false;
    }
    const FieldEntry &entry = entries_[index];
    const GroupView &view = groups_[entry.group];
    std::memcpy(&bits, view.pending + view.fields[entry.field].offset, 4U);
    return true;
}

bool Registry::set(std::size_t index, std::uint32_t bits) noexcept
{
    if (index >= field_count_)
    {
        return false;
    }
    const FieldEntry &entry = entries_[index];
    GroupView &view = groups_[entry.group];
    const hal::os::CriticalSection lock;
    std::memcpy(view.pending + view.fields[entry.field].offset, &bits, 4U);
    return true;
}

bool Registry::commit(std::size_t group_index) noexcept
{
    if (group_index >= group_count_)
    {
        return false;
    }
    const hal::os::CriticalSection lock;
    ++*groups_[group_index].sequence;
    return true;
}

void Registry::request_save() noexcept
{
    const hal::os::CriticalSection lock;
    ++control.save_request;
}

void Registry::request_reset() noexcept
{
    const hal::os::CriticalSection lock;
    ++control.reset_request;
}

void Registry::update_report() noexcept
{
    report_.groups = static_cast<std::uint32_t>(group_count_);
    report_.fields = static_cast<std::uint32_t>(field_count_);
    report_.storage_available = store_.available();
    report_.capacity_records = static_cast<std::uint32_t>(store_.capacity_records());
    report_.used_records = static_cast<std::uint32_t>(store_.used_records());
    report_.snapshot_sequence = store_.snapshot_sequence();
    report_.busy_retries = store_.busy_retries();
}

} // namespace param

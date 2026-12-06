// param::Registry + param::Store 在 platform/mock 上的行为：快照的保存与重启后载入、
// 只存与默认值不同的字段、恢复默认、写到一半被忽略、CRC 不对退回上一份并压缩、不认识的键、
// 写满后拒绝与下次启动压缩、每轮最多写一条、遇忙重试、只保存已生效的值、写的途中作废、载入被拒、
// 启动时读不出来不压缩。
#include "middleware/param/registry.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace
{

using SaveResult = param::Registry::SaveResult;
constexpr std::size_t RECORD{param::Store::RECORD_SIZE};

struct Tunable
{
    float gain;
    float limit;
    std::uint32_t mode;
    std::int32_t offset;
};

constexpr std::array<param::Field, 4> FIELDS{{
    {"gain", param::FieldType::FLOAT, offsetof(Tunable, gain)},
    {"limit", param::FieldType::FLOAT, offsetof(Tunable, limit)},
    {"mode", param::FieldType::UINT32, offsetof(Tunable, mode)},
    {"offset", param::FieldType::INT32, offsetof(Tunable, offset)},
}};
static_assert(param::check_fields<Tunable>(FIELDS), "字段表要覆盖 Tunable 的每个字段");

constexpr Tunable DEFAULTS{1.0F, 2.0F, 3U, 4};

/**
 * @brief 一次"上电"：一块区、一个组、一个登记表。
 * @note 同一个区可以反复建系统来模拟断电重启（区对象在测试里活着，内容保留）。
 */
template <std::size_t N>
struct System
{
    mock::nvs::Region &region;
    param::Group<Tunable> group;
    param::Registry registry;

    System(mock::nvs::Region &shared, const std::array<param::Field, N> &table) : region{shared}, group{table} {}

    [[nodiscard]] bool boot(const Tunable &defaults = DEFAULTS)
    {
        group.init(defaults);
        if (!registry.init(param::Registry::Config{&region}))
        {
            return false;
        }
        if (!registry.add("test", group))
        {
            return false;
        }
        return registry.load();
    }

    /** 能力的一拍：拿到参数就接受；再跑一遍参数任务。 */
    void cycle()
    {
        Tunable candidate{};
        if (group.take(candidate))
        {
            group.accept();
        }
        registry.step(hal::os::now_us());
    }

    /** 跑到这一次保存有结果（SAVED / FULL / ERROR / UNAVAILABLE）。 */
    [[nodiscard]] SaveResult run_until_result(int max_rounds = 4000)
    {
        const std::uint32_t saves_before = registry.report().saves;
        for (int round = 0; round < max_rounds; ++round)
        {
            cycle();
            if (registry.report().saves > saves_before)
            {
                return SaveResult::SAVED;
            }
            const SaveResult last = registry.report().last_save;
            if (last == SaveResult::FULL || last == SaveResult::ERROR || last == SaveResult::UNAVAILABLE)
            {
                return last;
            }
        }
        return SaveResult::NONE;
    }

    [[nodiscard]] SaveResult save()
    {
        registry.request_save();
        return run_until_result();
    }

    /** 能力取走 pending 并接受（载入后第一拍就该这样做）。 */
    Tunable take()
    {
        Tunable candidate{};
        const bool taken = group.take(candidate);
        assert(taken);
        group.accept();
        return candidate;
    }

    [[nodiscard]] Tunable pending() const
    {
        // view() 不是 const 的，复制一份指针看 pending_
        const param::GroupView view = const_cast<param::Group<Tunable> &>(group).view();
        Tunable value{};
        std::memcpy(&value, view.pending, sizeof(value));
        return value;
    }
};

void save_and_reload()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    assert(first.registry.report().storage_available);
    assert(first.registry.report().snapshot_sequence == 0U);
    assert(first.registry.report().used_records == 0U);
    assert(first.registry.report().capacity_records == mock::nvs::REGION_SIZE / RECORD);

    Tunable changed = DEFAULTS;
    changed.gain = 2.5F;
    first.group.request(changed);
    first.cycle();
    assert(first.save() == SaveResult::SAVED);
    // 一条差异：BEGIN + 1 条 ENTRIES + END
    assert(first.registry.report().used_records == 3U);
    assert(first.registry.report().saves == 1U);
    assert(first.registry.report().snapshot_sequence == 1U);
    assert(first.region.erase_count() == 0U); // 运行期不擦除

    System<4> second{region, FIELDS};
    assert(second.boot());
    assert(second.registry.report().loaded_fields == 1U);
    assert(second.registry.report().unknown_keys == 0U);
    assert(second.registry.report().snapshot_sequence == 1U);
    assert(second.registry.report().compactions == 0U);
    const Tunable loaded = second.take();
    assert(loaded.gain == 2.5F);
    assert(loaded.limit == DEFAULTS.limit && loaded.mode == DEFAULTS.mode && loaded.offset == DEFAULTS.offset);
}

void untouched_fields_follow_new_defaults()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    Tunable changed = DEFAULTS;
    changed.gain = 2.5F;
    first.group.request(changed);
    first.cycle();
    assert(first.save() == SaveResult::SAVED);

    // 换了固件：params.hpp 的默认值变了
    System<4> second{region, FIELDS};
    const Tunable new_defaults{10.0F, 20.0F, 30U, 40};
    assert(second.boot(new_defaults));
    const Tunable loaded = second.take();
    assert(loaded.gain == 2.5F);                // 调过的保持
    assert(loaded.limit == new_defaults.limit); // 没调过的跟着新默认值
    assert(loaded.mode == new_defaults.mode);
    assert(loaded.offset == new_defaults.offset);
}

void reset_writes_an_empty_snapshot()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    Tunable changed = DEFAULTS;
    changed.gain = 2.5F;
    first.group.request(changed);
    first.cycle();
    assert(first.save() == SaveResult::SAVED);

    first.registry.request_reset();
    assert(first.run_until_result() == SaveResult::SAVED);
    assert(first.registry.report().saves == 2U);
    assert(first.pending().gain == DEFAULTS.gain);
    assert(first.registry.report().used_records == 5U); // 前一份 3 条 + 空快照 2 条

    System<4> second{region, FIELDS};
    assert(second.boot());
    assert(second.registry.report().loaded_fields == 0U);
    assert(second.registry.report().snapshot_sequence == 2U);
    // 空快照没有条目：不需要能力处理，pending_ 就是默认值
    Tunable candidate{};
    assert(!second.group.take(candidate));
    assert(second.pending().gain == DEFAULTS.gain);
}

void incomplete_snapshot_is_ignored()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    Tunable changed = DEFAULTS;
    changed.gain = 2.5F;
    first.group.request(changed);
    first.cycle();
    assert(first.save() == SaveResult::SAVED);

    // 第二份只写了 BEGIN 与一条 ENTRIES 就"断电"（条目已经在 Flash 里，只差 END）
    Tunable other = DEFAULTS;
    other.gain = 9.0F;
    first.group.request(other);
    first.cycle();
    first.registry.request_save();
    first.cycle(); // BEGIN
    first.cycle(); // ENTRIES
    assert(first.registry.report().saves == 1U);
    assert(first.region.peek(4U * RECORD) == 0x02U); // 第 5 条是 ENTRIES

    System<4> second{region, FIELDS};
    assert(second.boot());
    assert(second.registry.report().snapshot_sequence == 1U); // 退回上一份
    assert(second.registry.report().loaded_fields == 1U);
    assert(second.registry.report().compactions == 0U); // 没有写坏，不用压缩
    const Tunable loaded = second.take();
    assert(loaded.gain == 2.5F);
}

void corrupted_snapshot_falls_back_and_compacts()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    Tunable first_value = DEFAULTS;
    first_value.gain = 2.5F;
    first.group.request(first_value);
    first.cycle();
    assert(first.save() == SaveResult::SAVED);
    Tunable second_value = DEFAULTS;
    second_value.gain = 3.5F;
    first.group.request(second_value);
    first.cycle();
    assert(first.save() == SaveResult::SAVED);
    assert(first.registry.report().used_records == 6U);

    // 第二份（从第 3 条开始）的 BEGIN 里翻一个字节：整份 CRC 不对
    const std::size_t address = 3U * RECORD + 20U;
    first.region.poke(address, static_cast<std::uint8_t>(first.region.peek(address) ^ 0xFFU));

    System<4> second{region, FIELDS};
    assert(second.boot());
    assert(second.registry.report().compactions == 1U);
    assert(second.region.erase_count() == 1U);
    assert(second.registry.report().snapshot_sequence == 2U); // 压缩写成序号 +1
    assert(second.registry.report().used_records == 3U);      // 只剩重写的那一份
    const Tunable loaded = second.take();
    assert(loaded.gain == 2.5F);
}

void unknown_keys_are_skipped()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    Tunable changed = DEFAULTS;
    changed.gain = 2.5F;
    changed.mode = 7U;
    first.group.request(changed);
    first.cycle();
    assert(first.save() == SaveResult::SAVED);

    // 重启时把 mode 的类型标成 FLOAT（改了类型的旧值作废），其余字段照常
    constexpr std::array<param::Field, 4> CHANGED_TYPES{{
        {"gain", param::FieldType::FLOAT, offsetof(Tunable, gain)},
        {"limit", param::FieldType::FLOAT, offsetof(Tunable, limit)},
        {"mode", param::FieldType::FLOAT, offsetof(Tunable, mode)},
        {"offset", param::FieldType::INT32, offsetof(Tunable, offset)},
    }};
    static_assert(param::check_fields<Tunable>(CHANGED_TYPES), "改了类型的表仍然覆盖每个字段");
    System<4> second{region, CHANGED_TYPES};
    assert(second.boot());
    assert(second.registry.report().loaded_fields == 1U);
    assert(second.registry.report().unknown_keys == 1U);
    const Tunable loaded = second.take();
    assert(loaded.gain == 2.5F);
    assert(loaded.mode == DEFAULTS.mode); // 认不出的那个键跳过
}

void full_region_refuses_then_compacts_on_restart()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    Tunable changed = DEFAULTS;
    changed.gain = 2.5F;
    first.group.request(changed);
    first.cycle();
    assert(first.save() == SaveResult::SAVED);
    SaveResult result = SaveResult::SAVED;
    for (int round = 0; round < 200 && result == SaveResult::SAVED; ++round)
    {
        result = first.save();
    }
    assert(result == SaveResult::FULL);
    assert(first.region.erase_count() == 0U); // 写满时运行期不擦除
    // 128 条容量、每份 3 条：42 份用掉 126 条，第 43 份放不下
    assert(first.registry.report().used_records == 126U);
    assert(first.registry.report().saves == 42U);

    // 重启：启动时压缩，值还在，还能接着保存
    System<4> second{region, FIELDS};
    assert(second.boot());
    assert(second.registry.report().compactions == 1U);
    assert(second.region.erase_count() == 1U);
    assert(second.registry.report().used_records == 3U);
    const Tunable loaded = second.take();
    assert(loaded.gain == 2.5F);
    assert(second.save() == SaveResult::SAVED);
}

void writes_at_most_one_record_per_step()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    // 4 个字段全都改：BEGIN + 2 条 ENTRIES + END 共 4 条
    Tunable changed{2.5F, 5.0F, 9U, -3};
    first.group.request(changed);
    first.cycle();
    const std::size_t writes_before = first.region.write_count();
    first.registry.request_save();
    std::size_t steps = 0U;
    for (;;)
    {
        assert(steps < 50U);
        const std::size_t writes = first.region.write_count();
        first.cycle();
        ++steps;
        assert(first.region.write_count() - writes <= 1U); // 每轮最多一条
        if (first.registry.report().saves == 1U)
        {
            break;
        }
    }
    assert(steps == 4U);
    assert(first.region.write_count() - writes_before == 4U);
}

void busy_write_is_retried()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    first.region.set_program_polls(2U); // 每次写之后芯片忙两次
    Tunable changed = DEFAULTS;
    changed.gain = 2.5F;
    first.group.request(changed);
    first.cycle();
    assert(first.save() == SaveResult::SAVED);
    assert(first.registry.report().busy_retries > 0U);
    System<4> second{region, FIELDS};
    assert(second.boot());
    const Tunable loaded = second.take();
    assert(loaded.gain == 2.5F);
}

void save_waits_for_the_capability()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    Tunable changed = DEFAULTS;
    changed.gain = 2.5F;
    first.group.request(changed); // 请求了，但能力还没 take/accept
    first.registry.request_save();
    for (int round = 0; round < 20; ++round)
    {
        first.registry.step(hal::os::now_us());
    }
    // 保存的是已生效的值：能力没处理就不开始
    assert(first.registry.report().saves == 0U);
    assert(first.registry.report().used_records == 0U);
    assert(first.registry.report().last_save == SaveResult::NONE);
    // 能力处理之后才写
    assert(first.save() == SaveResult::SAVED);
    assert(first.registry.report().used_records == 3U);
}

void save_is_abandoned_when_a_group_changes_midway()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    Tunable changed{2.5F, 5.0F, 9U, -3}; // 4 条差异
    first.group.request(changed);
    first.cycle();
    first.registry.request_save();
    first.cycle(); // BEGIN
    first.cycle(); // ENTRIES（3 个）
    Tunable newer = changed;
    newer.gain = 7.0F;
    first.group.request(newer); // 写的途中有组要求生效
    first.cycle();              // ENTRIES（1 个）；这一拍能力也接受了新值
    first.cycle();              // 要写 END 之前发现 sequence 变了：作废
    assert(first.registry.report().last_save == SaveResult::ABANDONED);
    assert(first.registry.report().saves == 0U);
    // 接着重来，最终保存成功
    for (int round = 0; round < 50 && first.registry.report().saves == 0U; ++round)
    {
        first.cycle();
    }
    assert(first.registry.report().saves == 1U);
    assert(first.registry.report().last_save == SaveResult::SAVED);

    System<4> second{region, FIELDS};
    assert(second.boot());
    const Tunable loaded = second.take();
    assert(loaded.gain == 7.0F);
}

void rejected_loaded_value_is_reported()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    Tunable changed = DEFAULTS;
    changed.gain = 2.5F;
    first.group.request(changed);
    first.cycle();
    assert(first.save() == SaveResult::SAVED);

    System<4> second{region, FIELDS};
    assert(second.boot());
    assert(second.registry.report().loaded_fields == 1U);
    Tunable candidate{};
    assert(second.group.take(candidate));
    assert(candidate.gain == 2.5F);
    second.group.reject(DEFAULTS); // 能力不要这份
    second.registry.step(hal::os::now_us());
    assert(second.registry.report().load_rejected_groups == 1U);
    assert(second.pending().gain == DEFAULTS.gain); // pending 被改回当前生效的值
}

void rejected_reset_defaults_are_reported()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    Tunable changed = DEFAULTS;
    changed.gain = 2.5F;
    first.group.request(changed);
    first.cycle();
    assert(first.save() == SaveResult::SAVED);

    // 恢复默认，但能力拒绝这份默认值（参数检查不过时就是这样）
    first.registry.request_reset();
    first.registry.step(hal::os::now_us()); // 参数任务把默认值写进 pending_ 并要求生效
    Tunable candidate{};
    assert(first.group.take(candidate));
    assert(candidate.gain == DEFAULTS.gain);
    first.group.reject(changed); // 当前生效的值是改过的那份
    first.registry.step(hal::os::now_us());
    assert(first.registry.report().load_rejected_groups == 1U);
}

void unreadable_region_is_not_erased()
{
    mock::reset();
    mock::nvs::Region region;
    System<4> first{region, FIELDS};
    assert(first.boot());
    Tunable changed = DEFAULTS;
    changed.gain = 2.5F;
    first.group.request(changed);
    first.cycle();
    assert(first.save() == SaveResult::SAVED);

    // 下次上电时芯片一直不空闲（比如卡在编程里）：在区的最后一条写一下，让它之后"忙"十万次，
    // 启动期的等待（50 ms）等不到。读不出来不是写坏了，不能压缩，否则会擦掉还能读的快照。
    region.set_program_polls(100000U);
    const std::array<std::uint8_t, RECORD> filler{};
    assert(region.write(mock::nvs::REGION_SIZE - RECORD, filler.data(), filler.size()) == hal::nvs::Result::OK);
    const std::size_t erases_before = region.erase_count();
    System<4> second{region, FIELDS};
    assert(second.boot()); // 存储不可用也不让启动失败
    assert(!second.registry.report().storage_available);
    assert(second.registry.report().compactions == 0U);
    assert(region.erase_count() == erases_before);
    assert(second.pending().gain == DEFAULTS.gain); // 这次上电用默认值
    second.registry.request_save();
    second.cycle();
    assert(second.registry.report().last_save == SaveResult::UNAVAILABLE);

    // 再下次上电芯片正常了：快照还在
    region.set_program_polls(0U);
    System<4> third{region, FIELDS};
    assert(third.boot());
    assert(third.registry.report().storage_available);
    assert(third.registry.report().snapshot_sequence == 1U);
    assert(third.take().gain == 2.5F);
}

} // namespace

int main()
{
    save_and_reload();
    untouched_fields_follow_new_defaults();
    reset_writes_an_empty_snapshot();
    incomplete_snapshot_is_ignored();
    corrupted_snapshot_falls_back_and_compacts();
    unknown_keys_are_skipped();
    full_region_refuses_then_compacts_on_restart();
    writes_at_most_one_record_per_step();
    busy_write_is_retried();
    save_waits_for_the_capability();
    save_is_abandoned_when_a_group_changes_midway();
    rejected_loaded_value_is_reported();
    rejected_reset_defaults_are_reported();
    unreadable_region_is_not_erased();
    return 0;
}

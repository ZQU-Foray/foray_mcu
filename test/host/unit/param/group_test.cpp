// param::Group：默认值、take/accept/reject 的计数与 pending_ 的往返；构造必须是 constexpr，
// 否则常量初始化的守卫编不过（全局构造会进 .init_array）。
#include "middleware/param/field.hpp"
#include "middleware/param/group.hpp"
#include "mock_os.hpp"

#include <array>
#include <cassert>
#include <cstdint>
#include <cstring>

namespace
{

struct Tunable
{
    float gain;
    float limit;
    std::uint32_t mode;
};

constexpr std::array<param::Field, 3> FIELDS{{
    {"gain", param::FieldType::FLOAT, offsetof(Tunable, gain)},
    {"limit", param::FieldType::FLOAT, offsetof(Tunable, limit)},
    {"mode", param::FieldType::UINT32, offsetof(Tunable, mode)},
}};
static_assert(param::check_fields<Tunable>(FIELDS), "字段表要覆盖 Tunable 的每个字段");

constexpr Tunable DEFAULTS{1.0F, 2.0F, 3U};

// 常量初始化的守卫：构造函数必须是 constexpr
constexpr param::Group<Tunable> CONSTANT_GROUP{FIELDS};
static_assert(CONSTANT_GROUP.defaults().gain == 0.0F, "默认值在 init() 之前是全 0");

Tunable read_pending(param::Group<Tunable> &group)
{
    const param::GroupView view = group.view();
    Tunable value{};
    std::memcpy(&value, view.pending, sizeof(value));
    return value;
}

void init_sets_defaults_and_clears_counters()
{
    mock::reset();
    param::Group<Tunable> group{FIELDS};
    group.request(Tunable{9.0F, 9.0F, 9U}); // init 之前的请求会被清掉
    group.init(DEFAULTS);
    assert(group.sequence() == 0U && group.applied_sequence() == 0U && group.rejected_count() == 0U);
    Tunable candidate{};
    assert(!group.take(candidate)); // 没有要求生效
    assert(std::memcmp(&group.defaults(), &DEFAULTS, sizeof(DEFAULTS)) == 0);
    const Tunable pending = read_pending(group);
    assert(std::memcmp(&pending, &DEFAULTS, sizeof(DEFAULTS)) == 0);
}

void take_only_after_request_and_accept_records_it()
{
    mock::reset();
    param::Group<Tunable> group{FIELDS};
    group.init(DEFAULTS);
    Tunable requested = DEFAULTS;
    requested.gain = 5.0F;
    group.request(requested);
    assert(group.sequence() == 1U && group.applied_sequence() == 0U);

    Tunable candidate{};
    assert(group.take(candidate));
    assert(candidate.gain == 5.0F && candidate.limit == DEFAULTS.limit);
    assert(group.applied_sequence() == 0U); // take 还没算处理完
    // 还没 accept 之前再 take 一次拿到的还是同一份（能力每拍只调一次，这里确认不会丢）
    assert(group.take(candidate) && candidate.gain == 5.0F);
    group.accept();
    assert(group.applied_sequence() == group.sequence());
    assert(!group.take(candidate)); // 处理完了
    assert(group.rejected_count() == 0U);
}

void reject_reverts_pending_to_active()
{
    mock::reset();
    param::Group<Tunable> group{FIELDS};
    group.init(DEFAULTS);
    Tunable requested = DEFAULTS;
    requested.limit = 9.0F;
    group.request(requested);
    Tunable candidate{};
    assert(group.take(candidate));
    group.reject(DEFAULTS); // 当前生效的是 defaults
    assert(group.rejected_count() == 1U);
    assert(group.applied_sequence() == group.sequence());
    // pending 改回当前生效的值
    const Tunable pending = read_pending(group);
    assert(pending.limit == DEFAULTS.limit);
}

void reject_keeps_a_newer_request()
{
    mock::reset();
    param::Group<Tunable> group{FIELDS};
    group.init(DEFAULTS);
    Tunable first = DEFAULTS;
    first.gain = 5.0F;
    group.request(first);
    Tunable candidate{};
    assert(group.take(candidate));
    // take 之后、reject 之前又有人改了：这份新的不能被改回
    Tunable second = DEFAULTS;
    second.gain = 7.0F;
    group.request(second);
    group.reject(DEFAULTS);
    assert(group.rejected_count() == 1U);
    const Tunable pending = read_pending(group);
    assert(pending.gain == 7.0F);
    // 下一次 take 拿到新的一份
    assert(group.take(candidate));
    assert(candidate.gain == 7.0F);
}

void view_exposes_the_same_storage()
{
    mock::reset();
    param::Group<Tunable> group{FIELDS};
    group.init(DEFAULTS);
    const param::GroupView view = group.view();
    assert(view.size == sizeof(Tunable));
    assert(view.field_count == FIELDS.size());
    assert(view.fields == FIELDS.data());
    assert(*view.sequence == group.sequence());
    assert(*view.applied_sequence == group.applied_sequence());
    assert(*view.rejected_count == group.rejected_count());
}

} // namespace

int main()
{
    init_sets_defaults_and_clears_counters();
    take_only_after_request_and_accept_records_it();
    reject_reverts_pending_to_active();
    reject_keeps_a_newer_request();
    view_exposes_the_same_storage();
    return 0;
}

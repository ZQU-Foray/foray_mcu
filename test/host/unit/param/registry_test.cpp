// param::Registry：组名与上限的检查、键冲突、按名字查字段、读写与 commit 的往返、
// 没有存储区时的载入与保存结果。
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

struct Gains
{
    float kp;
    float ki;
};

constexpr std::array<param::Field, 2> GAINS_FIELDS{{
    {"kp", param::FieldType::FLOAT, offsetof(Gains, kp)},
    {"ki", param::FieldType::FLOAT, offsetof(Gains, ki)},
}};
static_assert(param::check_fields<Gains>(GAINS_FIELDS), "字段表要覆盖 Gains 的每个字段");

void rejects_bad_group_names_and_duplicates()
{
    mock::reset();
    param::Registry registry;
    assert(registry.init(param::Registry::Config{nullptr}));
    param::Group<Gains> first{GAINS_FIELDS};
    first.init(Gains{1.0F, 2.0F});
    // 第二组用另一张字段表：键与第一组不同，重名只能靠组名检查挡住（靠键冲突挡不算）
    struct Speeds
    {
        float x;
        float y;
    };
    constexpr std::array<param::Field, 2> SPEED_FIELDS{{
        {"x", param::FieldType::FLOAT, offsetof(Speeds, x)},
        {"y", param::FieldType::FLOAT, offsetof(Speeds, y)},
    }};
    static_assert(param::check_fields<Speeds>(SPEED_FIELDS), "字段表要覆盖 Speeds 的每个字段");
    param::Group<Speeds> second{SPEED_FIELDS};
    second.init(Speeds{3.0F, 4.0F});

    assert(!registry.add(nullptr, first));
    assert(!registry.add("", first));
    assert(!registry.add("Upper", first));
    assert(!registry.add("with-dash", first));
    assert(!registry.add("this_name_is_too_long", first)); // 超过 15 个字符
    assert(registry.add("gimbal", first));
    assert(!registry.add("gimbal", second)); // 重名
    assert(registry.add("chassis", second));
    assert(registry.field_count() == 4U);
    assert(registry.report().groups == 2U);
}

void rejects_adding_after_load()
{
    mock::reset();
    param::Registry registry;
    assert(registry.init(param::Registry::Config{nullptr}));
    param::Group<Gains> group{GAINS_FIELDS};
    group.init(Gains{1.0F, 2.0F});
    assert(registry.load());
    assert(!registry.add("gimbal", group));
}

void rejects_key_collisions()
{
    mock::reset();
    param::Registry registry;
    assert(registry.init(param::Registry::Config{nullptr}));
    // "costarring" 与 "liquid" 的 FNV-1a 相同（1.5e6 个单词里的一对），字段名与类型再一样，键就撞了
    param::Group<Gains> first{GAINS_FIELDS};
    first.init(Gains{1.0F, 2.0F});
    param::Group<Gains> second{GAINS_FIELDS};
    second.init(Gains{3.0F, 4.0F});
    assert(registry.add("costarring", first));
    assert(!registry.add("liquid", second));
    assert(registry.report().groups == 1U);
    // 换一个字段名就不撞了（但组名与另一个已登记的组名不重名，这里换的是组名）
    param::Group<Gains> third{GAINS_FIELDS};
    third.init(Gains{5.0F, 6.0F});
    assert(registry.add("macallums", third)); // 这一对是 "macallums" / "declinate"
    param::Group<Gains> fourth{GAINS_FIELDS};
    fourth.init(Gains{7.0F, 8.0F});
    assert(!registry.add("declinate", fourth));
}

void rejects_limits_groups()
{
    mock::reset();
    param::Registry registry;
    assert(registry.init(param::Registry::Config{nullptr}));
    // 用 17 个 1 字段的组试上限：先在栈上放 17 个组（Group 不可拷贝，直接定义）
    struct Tiny
    {
        float value;
    };
    constexpr std::array<param::Field, 1> TINY_FIELDS{{{"value", param::FieldType::FLOAT, 0U}}};
    static_assert(param::check_fields<Tiny>(TINY_FIELDS), "字段表要覆盖 Tiny");
    param::Group<Tiny> g00{TINY_FIELDS};
    param::Group<Tiny> g01{TINY_FIELDS};
    param::Group<Tiny> g02{TINY_FIELDS};
    param::Group<Tiny> g03{TINY_FIELDS};
    param::Group<Tiny> g04{TINY_FIELDS};
    param::Group<Tiny> g05{TINY_FIELDS};
    param::Group<Tiny> g06{TINY_FIELDS};
    param::Group<Tiny> g07{TINY_FIELDS};
    param::Group<Tiny> g08{TINY_FIELDS};
    param::Group<Tiny> g09{TINY_FIELDS};
    param::Group<Tiny> g10{TINY_FIELDS};
    param::Group<Tiny> g11{TINY_FIELDS};
    param::Group<Tiny> g12{TINY_FIELDS};
    param::Group<Tiny> g13{TINY_FIELDS};
    param::Group<Tiny> g14{TINY_FIELDS};
    param::Group<Tiny> g15{TINY_FIELDS};
    param::Group<Tiny> g16{TINY_FIELDS};
    std::array<param::Group<Tiny> *, 17> list{
        &g00, &g01, &g02, &g03, &g04, &g05, &g06, &g07, &g08, &g09, &g10, &g11, &g12, &g13, &g14, &g15, &g16};
    const char *names[] = {"g00",
                           "g01",
                           "g02",
                           "g03",
                           "g04",
                           "g05",
                           "g06",
                           "g07",
                           "g08",
                           "g09",
                           "g10",
                           "g11",
                           "g12",
                           "g13",
                           "g14",
                           "g15",
                           "g16"};
    for (std::size_t index = 0U; index < param::Registry::MAX_GROUPS; ++index)
    {
        assert(registry.add(names[index], *list[index]));
    }
    assert(!registry.add("g16", *list[16])); // 第 17 组：超过上限
}

void finds_and_round_trips_fields()
{
    mock::reset();
    param::Registry registry;
    assert(registry.init(param::Registry::Config{nullptr}));
    param::Group<Gains> group{GAINS_FIELDS};
    group.init(Gains{1.0F, 2.0F});
    assert(registry.add("gimbal", group));

    std::size_t index = 0U;
    assert(!registry.find("gimbal", index));
    assert(!registry.find("gimbal.nothing", index));
    assert(!registry.find("gimbal.kp.extra", index));
    assert(registry.find("gimbal.kp", index));
    assert(index == 0U);
    assert(registry.find("gimbal.ki", index));
    assert(index == 1U);

    param::Registry::FieldInfo info{};
    assert(!registry.field(2U, info));
    assert(registry.field(0U, info));
    assert(info.group_index == 0U);
    assert(std::strcmp(info.name, "kp") == 0);
    assert(std::strcmp(info.group, "gimbal") == 0);
    assert(info.type == param::FieldType::FLOAT);
    assert(info.key != 0U);

    // get 读 pending_（= 默认值）
    std::uint32_t bits = 0U;
    assert(!registry.get(2U, bits));
    assert(registry.get(0U, bits));
    float value = 0.0F;
    static_assert(sizeof(value) == sizeof(bits), "float 与 32 位量同宽");
    std::memcpy(&value, &bits, sizeof(value));
    assert(value == 1.0F);

    // set 只写 pending_，不要求生效；commit 才加 sequence
    const std::uint32_t sequence_before = group.sequence();
    float replacement = 5.0F;
    std::uint32_t replacement_bits = 0U;
    std::memcpy(&replacement_bits, &replacement, sizeof(replacement_bits));
    assert(!registry.set(2U, replacement_bits));
    assert(registry.set(0U, replacement_bits));
    assert(group.sequence() == sequence_before);
    assert(registry.commit(1U) == false);
    assert(registry.commit(0U));
    assert(group.sequence() == sequence_before + 1U);

    // 能力 take 拿到的是 set 进去的值
    Gains candidate{};
    assert(group.take(candidate));
    assert(candidate.kp == 5.0F);
    group.accept();

    // request_save/request_reset 走调试器的同一条路（Control 加 1）
    registry.request_save();
    registry.request_save();
    registry.request_reset();
    assert(registry.control.save_request == 2U);
    assert(registry.control.reset_request == 1U);
}

void unavailable_storage_reports_unavailable()
{
    mock::reset();
    param::Registry registry;
    assert(registry.init(param::Registry::Config{nullptr}));
    param::Group<Gains> group{GAINS_FIELDS};
    group.init(Gains{1.0F, 2.0F});
    assert(registry.add("gimbal", group));
    assert(registry.load());
    assert(!registry.report().storage_available);
    // 有请求也报 UNAVAILABLE，不会卡在"正在保存"
    registry.request_save();
    for (int round = 0; round < 5; ++round)
    {
        registry.step(hal::os::now_us());
    }
    assert(registry.report().last_save == param::Registry::SaveResult::UNAVAILABLE);
    assert(registry.report().saves == 0U);
}

} // namespace

int main()
{
    rejects_bad_group_names_and_duplicates();
    rejects_adding_after_load();
    rejects_key_collisions();
    rejects_limits_groups();
    finds_and_round_trips_fields();
    unavailable_storage_reports_unavailable();
    return 0;
}

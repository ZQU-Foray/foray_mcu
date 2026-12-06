// param 的字段表：check_fields 的编译期核对（正例在这里编得过，反例在 test/host/CMakeLists.txt 里用
// check_compiles 确认编不过）、element_offset 的算法、嵌套成员与数组元素的偏移写法。
#include "middleware/param/field.hpp"

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>

namespace
{

struct Gains
{
    float kp;
    float ki;
    float kd;
    float maximum;
};

struct Tunable
{
    Gains yaw;
    Gains pitch;
    float gravity;
};

// 嵌套成员可以直接写进 offsetof
constexpr std::array<param::Field, 9> TUMBLE_FIELDS{{
    {"yaw.kp", param::FieldType::FLOAT, offsetof(Tunable, yaw.kp)},
    {"yaw.ki", param::FieldType::FLOAT, offsetof(Tunable, yaw.ki)},
    {"yaw.kd", param::FieldType::FLOAT, offsetof(Tunable, yaw.kd)},
    {"yaw.maximum", param::FieldType::FLOAT, offsetof(Tunable, yaw.maximum)},
    {"pitch.kp", param::FieldType::FLOAT, offsetof(Tunable, pitch.kp)},
    {"pitch.ki", param::FieldType::FLOAT, offsetof(Tunable, pitch.ki)},
    {"pitch.kd", param::FieldType::FLOAT, offsetof(Tunable, pitch.kd)},
    {"pitch.maximum", param::FieldType::FLOAT, offsetof(Tunable, pitch.maximum)},
    {"gravity", param::FieldType::FLOAT, offsetof(Tunable, gravity)},
}};
static_assert(param::check_fields<Tunable>(TUMBLE_FIELDS), "字段表要覆盖 Tunable 的每个字段");
static_assert(TUMBLE_FIELDS[0].offset == 0U);
static_assert(TUMBLE_FIELDS[4].offset == sizeof(Gains));
static_assert(TUMBLE_FIELDS[8].offset == 2U * sizeof(Gains));

// std::array 的下标不能写进 offsetof，用 element_offset 算
struct Swerve
{
    std::array<Gains, 2> wheel;
    std::uint32_t flags;
};

constexpr std::array<param::Field, 9> SWERVE_FIELDS{{
    {"wheel[0].kp",
     param::FieldType::FLOAT,
     param::element_offset(offsetof(Swerve, wheel), sizeof(Gains), 0U) + offsetof(Gains, kp)},
    {"wheel[0].ki",
     param::FieldType::FLOAT,
     param::element_offset(offsetof(Swerve, wheel), sizeof(Gains), 0U) + offsetof(Gains, ki)},
    {"wheel[0].kd",
     param::FieldType::FLOAT,
     param::element_offset(offsetof(Swerve, wheel), sizeof(Gains), 0U) + offsetof(Gains, kd)},
    {"wheel[0].maximum",
     param::FieldType::FLOAT,
     param::element_offset(offsetof(Swerve, wheel), sizeof(Gains), 0U) + offsetof(Gains, maximum)},
    {"wheel[1].kp",
     param::FieldType::FLOAT,
     param::element_offset(offsetof(Swerve, wheel), sizeof(Gains), 1U) + offsetof(Gains, kp)},
    {"wheel[1].ki",
     param::FieldType::FLOAT,
     param::element_offset(offsetof(Swerve, wheel), sizeof(Gains), 1U) + offsetof(Gains, ki)},
    {"wheel[1].kd",
     param::FieldType::FLOAT,
     param::element_offset(offsetof(Swerve, wheel), sizeof(Gains), 1U) + offsetof(Gains, kd)},
    {"wheel[1].maximum",
     param::FieldType::FLOAT,
     param::element_offset(offsetof(Swerve, wheel), sizeof(Gains), 1U) + offsetof(Gains, maximum)},
    {"flags", param::FieldType::UINT32, offsetof(Swerve, flags)},
}};
static_assert(param::check_fields<Swerve>(SWERVE_FIELDS), "字段表要覆盖 Swerve 的每个字段");

void element_offset_counts_elements()
{
    assert(param::element_offset(0U, 16U, 0U) == 0U);
    assert(param::element_offset(4U, 16U, 2U) == 36U);
    assert(param::element_offset(0U, sizeof(Gains), 1U) == sizeof(Gains));
}

void names_follow_the_rules()
{
    // 反例在 CMake 里编译不过；这里确认合法的名字都被接受
    assert(param::detail::valid_name("gain"));
    assert(param::detail::valid_name("yaw.angle.kp"));
    assert(param::detail::valid_name("speed[3].ki"));
    assert(param::detail::valid_name("a0_b"));
    assert(!param::detail::valid_name(nullptr));
    assert(!param::detail::valid_name(""));
    assert(!param::detail::valid_name(".leading"));
    assert(!param::detail::valid_name("trailing."));
    assert(!param::detail::valid_name("Upper"));
    assert(!param::detail::valid_name("with space"));
    // 超过 48 个字符
    assert(!param::detail::valid_name(
        "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa")); // 49 个
    assert(param::detail::valid_name(
        "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa")); // 48 个
}

} // namespace

int main()
{
    element_offset_counts_elements();
    names_follow_the_rules();
    return 0;
}

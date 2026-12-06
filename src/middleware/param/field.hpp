#ifndef MIDDLEWARE_PARAM_FIELD_HPP
#define MIDDLEWARE_PARAM_FIELD_HPP

#include <array>
#include <cstddef>
#include <cstdint>
#include <type_traits>

namespace param
{

/** 字段的类型：只允许 32 位量（调试器写对齐的 32 位不用停核）。 */
enum class FieldType : std::uint8_t
{
    FLOAT = 1U,
    UINT32 = 2U,
    INT32 = 3U
};

/** 一个可调字段：名字相对组名写（"yaw.angle.kp"、"speed[3].ki"），偏移是在 Tunable 里的字节偏移。 */
struct Field
{
    const char *name;
    FieldType type;
    std::size_t offset;
};

/** 字段名的最大长度（不含结尾的 '\0'）。底盘有一个 42 字符的参数名（drive.angular_acceleration_rad_per_second2）。 */
inline constexpr std::size_t MAX_FIELD_NAME{48U};

/** 一组的字段数上限：登记表用一个字节存字段序号。 */
inline constexpr std::size_t MAX_GROUP_FIELDS{255U};

/**
 * @brief std::array 的第 index 个元素的偏移：offsetof 里不能写 std::array 的下标。
 * @note 用法：element_offset(offsetof(Tunable, speed), sizeof(Gains), 3U) + offsetof(Gains, ki)
 */
constexpr std::size_t element_offset(std::size_t array_offset, std::size_t element_size, std::size_t index) noexcept
{
    return array_offset + element_size * index;
}

namespace detail
{

constexpr bool is_name_character(char value) noexcept
{
    return (value >= 'a' && value <= 'z') || (value >= '0' && value <= '9') || value == '_' || value == '.' ||
           value == '[' || value == ']';
}

constexpr std::size_t name_length(const char *name) noexcept
{
    std::size_t length = 0U;
    while (name[length] != '\0')
    {
        ++length;
    }
    return length;
}

constexpr bool same_name(const char *first, const char *second) noexcept
{
    std::size_t index = 0U;
    while (first[index] != '\0' && second[index] != '\0' && first[index] == second[index])
    {
        ++index;
    }
    return first[index] == second[index];
}

constexpr bool valid_name(const char *name) noexcept
{
    if (name == nullptr)
    {
        return false;
    }
    const std::size_t length = name_length(name);
    if (length == 0U || length > MAX_FIELD_NAME || name[0] == '.' || name[length - 1U] == '.')
    {
        return false;
    }
    for (std::size_t index = 0U; index < length; ++index)
    {
        if (!is_name_character(name[index]))
        {
            return false;
        }
    }
    return true;
}

constexpr bool valid_type(FieldType type) noexcept
{
    return type == FieldType::FLOAT || type == FieldType::UINT32 || type == FieldType::INT32;
}

} // namespace detail

/**
 * @brief 编译期核对字段表：结构的每 4 字节恰好被一项覆盖，偏移 4 对齐，名字合法且不重复。
 * @note 项数 × 4 == sizeof(T) 且偏移两两不同、都在范围内，就等于"每 4 字节恰好一项"。
 *       核对不了字段的类型写对没有（float 写成 UINT32 照样编得过）。
 */
template <typename T, std::size_t N>
constexpr bool check_fields(const std::array<Field, N> &fields) noexcept
{
    static_assert(std::is_trivially_copyable<T>::value, "可调参数结构要能平凡拷贝");
    static_assert(std::is_standard_layout<T>::value, "可调参数结构要是标准布局");
    static_assert(sizeof(T) % 4U == 0U, "可调参数结构只放 32 位量，大小要是 4 的整数倍");
    static_assert(N <= MAX_GROUP_FIELDS, "一组的字段数不能超过 255");
    if (N * 4U != sizeof(T))
    {
        return false;
    }
    for (std::size_t index = 0U; index < N; ++index)
    {
        const Field &field = fields[index];
        if (!detail::valid_name(field.name) || !detail::valid_type(field.type))
        {
            return false;
        }
        if ((field.offset % 4U) != 0U || field.offset >= sizeof(T))
        {
            return false;
        }
        for (std::size_t other = index + 1U; other < N; ++other)
        {
            if (fields[other].offset == field.offset || detail::same_name(field.name, fields[other].name))
            {
                return false;
            }
        }
    }
    return true;
}

} // namespace param

#endif // MIDDLEWARE_PARAM_FIELD_HPP

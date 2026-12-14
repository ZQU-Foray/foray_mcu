#ifndef CHASSIS_FIELDS_HPP
#define CHASSIS_FIELDS_HPP

#include "chassis/types.hpp"
#include "middleware/param/field.hpp"

#include <array>
#include <cstddef>

// 底盘可调参数的字段表：各构型的表在编译期由"每关节两组增益 + 默认 dt + 策略的两张表"拼成。

namespace chassis::fields
{

inline constexpr std::size_t MAX_JOINTS{8U};
inline constexpr std::size_t GAIN_COUNT{5U};

using GainNames = std::array<std::array<const char *, GAIN_COUNT>, MAX_JOINTS>;

// 字段名要是静态字符串：逐个写出来，比编译期拼字符串好懂、好搜
inline constexpr GainNames SPEED_NAMES{{
    {{"speed[0].kp", "speed[0].ki", "speed[0].kd", "speed[0].integral_limit", "speed[0].output_limit"}},
    {{"speed[1].kp", "speed[1].ki", "speed[1].kd", "speed[1].integral_limit", "speed[1].output_limit"}},
    {{"speed[2].kp", "speed[2].ki", "speed[2].kd", "speed[2].integral_limit", "speed[2].output_limit"}},
    {{"speed[3].kp", "speed[3].ki", "speed[3].kd", "speed[3].integral_limit", "speed[3].output_limit"}},
    {{"speed[4].kp", "speed[4].ki", "speed[4].kd", "speed[4].integral_limit", "speed[4].output_limit"}},
    {{"speed[5].kp", "speed[5].ki", "speed[5].kd", "speed[5].integral_limit", "speed[5].output_limit"}},
    {{"speed[6].kp", "speed[6].ki", "speed[6].kd", "speed[6].integral_limit", "speed[6].output_limit"}},
    {{"speed[7].kp", "speed[7].ki", "speed[7].kd", "speed[7].integral_limit", "speed[7].output_limit"}},
}};
inline constexpr GainNames POSITION_NAMES{{
    {{"position[0].kp", "position[0].ki", "position[0].kd", "position[0].integral_limit", "position[0].output_limit"}},
    {{"position[1].kp", "position[1].ki", "position[1].kd", "position[1].integral_limit", "position[1].output_limit"}},
    {{"position[2].kp", "position[2].ki", "position[2].kd", "position[2].integral_limit", "position[2].output_limit"}},
    {{"position[3].kp", "position[3].ki", "position[3].kd", "position[3].integral_limit", "position[3].output_limit"}},
    {{"position[4].kp", "position[4].ki", "position[4].kd", "position[4].integral_limit", "position[4].output_limit"}},
    {{"position[5].kp", "position[5].ki", "position[5].kd", "position[5].integral_limit", "position[5].output_limit"}},
    {{"position[6].kp", "position[6].ki", "position[6].kd", "position[6].integral_limit", "position[6].output_limit"}},
    {{"position[7].kp", "position[7].ki", "position[7].kd", "position[7].integral_limit", "position[7].output_limit"}},
}};
inline constexpr std::array<std::size_t, GAIN_COUNT> GAIN_OFFSETS{offsetof(Gains, kp),
                                                                  offsetof(Gains, ki),
                                                                  offsetof(Gains, kd),
                                                                  offsetof(Gains, integral_limit),
                                                                  offsetof(Gains, output_limit)};

/**
 * @brief 拼出一张字段表：speed[]、position[]、default_dt_seconds、drive、vehicle。
 * @tparam Tunable 底盘的可调参数结构，成员名见 BasicChassis::Tunable。
 * @param drive 策略的字段，偏移相对 drive 成员。
 * @param vehicle 整车模式的字段，偏移相对 vehicle 成员。
 */
template <typename Tunable, std::size_t JointCount, std::size_t DriveCount, std::size_t VehicleCount>
[[nodiscard]] constexpr std::array<param::Field, 2U * JointCount * GAIN_COUNT + 1U + DriveCount + VehicleCount>
compose(const std::array<param::Field, DriveCount> &drive,
        const std::array<param::Field, VehicleCount> &vehicle) noexcept
{
    static_assert(JointCount <= MAX_JOINTS, "关节更多时把 SPEED_NAMES、POSITION_NAMES 加长");
    std::array<param::Field, 2U * JointCount * GAIN_COUNT + 1U + DriveCount + VehicleCount> table{};
    std::size_t next = 0U;
    for (std::size_t joint = 0U; joint < JointCount; ++joint)
    {
        for (std::size_t gain = 0U; gain < GAIN_COUNT; ++gain)
        {
            table[next++] = param::Field{SPEED_NAMES[joint][gain],
                                         param::FieldType::FLOAT,
                                         param::element_offset(offsetof(Tunable, speed), sizeof(Gains), joint) +
                                             GAIN_OFFSETS[gain]};
        }
    }
    for (std::size_t joint = 0U; joint < JointCount; ++joint)
    {
        for (std::size_t gain = 0U; gain < GAIN_COUNT; ++gain)
        {
            table[next++] = param::Field{POSITION_NAMES[joint][gain],
                                         param::FieldType::FLOAT,
                                         param::element_offset(offsetof(Tunable, position), sizeof(Gains), joint) +
                                             GAIN_OFFSETS[gain]};
        }
    }
    table[next++] = param::Field{"default_dt_seconds", param::FieldType::FLOAT, offsetof(Tunable, default_dt_seconds)};
    for (const param::Field &field : drive)
    {
        table[next++] = param::Field{field.name, field.type, offsetof(Tunable, drive) + field.offset};
    }
    for (const param::Field &field : vehicle)
    {
        table[next++] = param::Field{field.name, field.type, offsetof(Tunable, vehicle) + field.offset};
    }
    return table;
}

} // namespace chassis::fields

#endif // CHASSIS_FIELDS_HPP

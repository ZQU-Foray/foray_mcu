#ifndef CHASSIS_FIELDS_HPP
#define CHASSIS_FIELDS_HPP

#include "chassis/types.hpp"
#include "middleware/param/field.hpp"

#include <array>
#include <cstddef>

// 底盘可调参数的字段表：各构型的表在编译期由"每关节两组增益 + 每轮、每舵一组 LADRC + 默认 dt + 策略的两张表"拼成。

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
inline constexpr std::size_t MAX_WHEELS{4U};
inline constexpr std::size_t WHEEL_LADRC_COUNT{10U};

using WheelLadrcNames = std::array<std::array<const char *, WHEEL_LADRC_COUNT>, MAX_WHEELS>;

inline constexpr WheelLadrcNames WHEEL_NAMES{{
    {{"wheel[0].law",
      "wheel[0].input_gain",
      "wheel[0].observer_bandwidth",
      "wheel[0].control_bandwidth",
      "wheel[0].compensation_gain",
      "wheel[0].correction_floor",
      "wheel[0].correction_ratio",
      "wheel[0].viscous_newton_meter_second",
      "wheel[0].friction_newton_meter",
      "wheel[0].friction_speed"}},
    {{"wheel[1].law",
      "wheel[1].input_gain",
      "wheel[1].observer_bandwidth",
      "wheel[1].control_bandwidth",
      "wheel[1].compensation_gain",
      "wheel[1].correction_floor",
      "wheel[1].correction_ratio",
      "wheel[1].viscous_newton_meter_second",
      "wheel[1].friction_newton_meter",
      "wheel[1].friction_speed"}},
    {{"wheel[2].law",
      "wheel[2].input_gain",
      "wheel[2].observer_bandwidth",
      "wheel[2].control_bandwidth",
      "wheel[2].compensation_gain",
      "wheel[2].correction_floor",
      "wheel[2].correction_ratio",
      "wheel[2].viscous_newton_meter_second",
      "wheel[2].friction_newton_meter",
      "wheel[2].friction_speed"}},
    {{"wheel[3].law",
      "wheel[3].input_gain",
      "wheel[3].observer_bandwidth",
      "wheel[3].control_bandwidth",
      "wheel[3].compensation_gain",
      "wheel[3].correction_floor",
      "wheel[3].correction_ratio",
      "wheel[3].viscous_newton_meter_second",
      "wheel[3].friction_newton_meter",
      "wheel[3].friction_speed"}},
}};

inline constexpr std::array<std::size_t, WHEEL_LADRC_COUNT> WHEEL_LADRC_OFFSETS{
    offsetof(WheelLadrc, law),
    offsetof(WheelLadrc, input_gain),
    offsetof(WheelLadrc, observer_bandwidth),
    offsetof(WheelLadrc, control_bandwidth),
    offsetof(WheelLadrc, compensation_gain),
    offsetof(WheelLadrc, correction_floor),
    offsetof(WheelLadrc, correction_ratio),
    offsetof(WheelLadrc, viscous_newton_meter_second),
    offsetof(WheelLadrc, friction_newton_meter),
    offsetof(WheelLadrc, friction_speed)};

inline constexpr std::size_t MAX_STEERS{4U};
inline constexpr std::size_t LADRC_COUNT{8U};

using LadrcNames = std::array<std::array<const char *, LADRC_COUNT>, MAX_STEERS>;

inline constexpr LadrcNames STEER_NAMES{{
    {{"steer[0].law",
      "steer[0].input_gain",
      "steer[0].observer_bandwidth",
      "steer[0].control_bandwidth",
      "steer[0].compensation_gain",
      "steer[0].compensation_limit",
      "steer[0].friction_newton_meter",
      "steer[0].friction_speed"}},
    {{"steer[1].law",
      "steer[1].input_gain",
      "steer[1].observer_bandwidth",
      "steer[1].control_bandwidth",
      "steer[1].compensation_gain",
      "steer[1].compensation_limit",
      "steer[1].friction_newton_meter",
      "steer[1].friction_speed"}},
    {{"steer[2].law",
      "steer[2].input_gain",
      "steer[2].observer_bandwidth",
      "steer[2].control_bandwidth",
      "steer[2].compensation_gain",
      "steer[2].compensation_limit",
      "steer[2].friction_newton_meter",
      "steer[2].friction_speed"}},
    {{"steer[3].law",
      "steer[3].input_gain",
      "steer[3].observer_bandwidth",
      "steer[3].control_bandwidth",
      "steer[3].compensation_gain",
      "steer[3].compensation_limit",
      "steer[3].friction_newton_meter",
      "steer[3].friction_speed"}},
}};
inline constexpr std::array<std::size_t, LADRC_COUNT> LADRC_OFFSETS{offsetof(SteerLadrc, law),
                                                                    offsetof(SteerLadrc, input_gain),
                                                                    offsetof(SteerLadrc, observer_bandwidth),
                                                                    offsetof(SteerLadrc, control_bandwidth),
                                                                    offsetof(SteerLadrc, compensation_gain),
                                                                    offsetof(SteerLadrc, compensation_limit),
                                                                    offsetof(SteerLadrc, friction_newton_meter),
                                                                    offsetof(SteerLadrc, friction_speed)};

inline constexpr std::array<std::size_t, GAIN_COUNT> GAIN_OFFSETS{offsetof(Gains, kp),
                                                                  offsetof(Gains, ki),
                                                                  offsetof(Gains, kd),
                                                                  offsetof(Gains, integral_limit),
                                                                  offsetof(Gains, output_limit)};

/**
 * @brief 拼出一张字段表：speed[]、position[]、wheel[]、steer[]、default_dt_seconds、drive、vehicle。
 * @tparam Tunable 底盘的可调参数结构，成员名见 BasicChassis::Tunable。
 * @param drive 策略的字段，偏移相对 drive 成员。
 * @param vehicle 整车模式的字段，偏移相对 vehicle 成员。
 */
template <typename Tunable,
          std::size_t JointCount,
          std::size_t SteerCount,
          std::size_t DriveCount,
          std::size_t VehicleCount>
[[nodiscard]] constexpr std::array<param::Field,
                                   2U * JointCount * GAIN_COUNT + (JointCount - SteerCount) * WHEEL_LADRC_COUNT +
                                       SteerCount * LADRC_COUNT + 1U + DriveCount + VehicleCount>
compose(const std::array<param::Field, DriveCount> &drive,
        const std::array<param::Field, VehicleCount> &vehicle) noexcept
{
    static_assert(JointCount <= MAX_JOINTS, "关节更多时把 SPEED_NAMES、POSITION_NAMES 加长");
    static_assert(SteerCount <= MAX_STEERS, "舵更多时把 STEER_NAMES 加长");
    static_assert(SteerCount <= JointCount && JointCount - SteerCount <= MAX_WHEELS, "轮更多时把 WHEEL_NAMES 加长");
    std::array<param::Field,
               2U * JointCount * GAIN_COUNT + (JointCount - SteerCount) * WHEEL_LADRC_COUNT + SteerCount * LADRC_COUNT +
                   1U + DriveCount + VehicleCount>
        table{};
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
    for (std::size_t wheel = 0U; wheel < JointCount - SteerCount; ++wheel)
    {
        for (std::size_t item = 0U; item < WHEEL_LADRC_COUNT; ++item)
        {
            table[next++] = param::Field{WHEEL_NAMES[wheel][item],
                                         item == 0U ? param::FieldType::UINT32 : param::FieldType::FLOAT,
                                         param::element_offset(offsetof(Tunable, wheel), sizeof(WheelLadrc), wheel) +
                                             WHEEL_LADRC_OFFSETS[item]};
        }
    }
    if constexpr (SteerCount > 0U)
    {
        for (std::size_t steer = 0U; steer < SteerCount; ++steer)
        {
            for (std::size_t item = 0U; item < LADRC_COUNT; ++item)
            {
                table[next++] = param::Field{
                    STEER_NAMES[steer][item],
                    item == 0U ? param::FieldType::UINT32 : param::FieldType::FLOAT,
                    param::element_offset(offsetof(Tunable, steer), sizeof(SteerLadrc), steer) + LADRC_OFFSETS[item]};
            }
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

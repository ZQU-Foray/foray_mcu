#include "driver/protocol/imu_link/imu_link_messages.hpp"

#include <cmath>
#include <cstring>
#include <limits>

namespace protocol
{
namespace
{
static_assert(sizeof(float) == 4U && std::numeric_limits<float>::is_iec559);

std::uint16_t read_u16(const std::uint8_t *data) noexcept
{
    return static_cast<std::uint16_t>(data[0] | (data[1] << 8U));
}

std::uint32_t read_u32(const std::uint8_t *data) noexcept
{
    return read_u16(data) | (static_cast<std::uint32_t>(read_u16(data + 2)) << 16U);
}

float read_float(const std::uint8_t *data) noexcept
{
    const auto bits = read_u32(data);
    float value;
    std::memcpy(&value, &bits, sizeof(value));
    return value;
}

void write_u16(std::uint8_t *data, std::uint16_t value) noexcept
{
    data[0] = static_cast<std::uint8_t>(value);
    data[1] = static_cast<std::uint8_t>(value >> 8U);
}

void write_u32(std::uint8_t *data, std::uint32_t value) noexcept
{
    write_u16(data, static_cast<std::uint16_t>(value));
    write_u16(data + 2, static_cast<std::uint16_t>(value >> 16U));
}

void write_float(std::uint8_t *data, float value) noexcept
{
    std::uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    write_u32(data, bits);
}

void read_flags(const std::uint8_t *data, ImuLinkState &state, ImuLinkFlags &flags) noexcept
{
    const auto bits = data[0]; // 高字节保留
    state = static_cast<ImuLinkState>(bits & 3U);
    flags = {(bits & 4U) != 0U,
             (bits & 8U) != 0U,
             (bits & 16U) != 0U,
             (bits & 32U) != 0U,
             (bits & 64U) != 0U,
             (bits & 128U) != 0U};
}

void write_flags(std::uint8_t *data, ImuLinkState state, const ImuLinkFlags &flags) noexcept
{
    write_u16(data,
              static_cast<std::uint16_t>(state) | (flags.bmi088_used << 2U) | (flags.icm_used << 3U) |
                  (flags.bmi088_fault << 4U) | (flags.icm_fault << 5U) | (flags.temperature_unsettled << 6U) |
                  (flags.accel_rejected << 7U));
}

ImuLinkCheck check_header(const BoardLinkFrameParser::Frame &frame, std::uint8_t type, std::size_t size) noexcept
{
    if (frame.type != type)
    {
        return ImuLinkCheck::WRONG_TYPE;
    }
    if (frame.version != IMU_LINK_VERSION)
    {
        return ImuLinkCheck::VERSION;
    }
    return frame.length == size ? ImuLinkCheck::OK : ImuLinkCheck::WRONG_LENGTH;
}

bool consistent(ImuLinkState state, const ImuLinkFlags &flags) noexcept
{
    if (state == ImuLinkState::INIT || state == ImuLinkState::FAULT)
    {
        return true;
    }
    return (flags.bmi088_used || flags.icm_used) && !(flags.bmi088_used && flags.bmi088_fault) &&
           !(flags.icm_used && flags.icm_fault);
}

template <std::size_t Size>
bool all_finite(const std::array<float, Size> &values) noexcept
{
    for (float value : values)
    {
        if (!std::isfinite(value))
        {
            return false;
        }
    }
    return true;
}

template <std::size_t Size>
bool in_range(const std::array<float, Size> &values, float low, float high) noexcept
{
    for (float value : values)
    {
        if (value < low || value > high)
        {
            return false;
        }
    }
    return true;
}
} // namespace

ImuLinkCheck decode_imu_link_attitude(const BoardLinkFrameParser::Frame &frame, ImuLinkAttitude &out) noexcept
{
    const auto check = check_header(frame, IMU_LINK_TYPE_ATTITUDE, IMU_LINK_ATTITUDE_SIZE);
    if (check != ImuLinkCheck::OK)
    {
        return check;
    }
    const auto *data = frame.payload.data();
    ImuLinkAttitude value{};
    value.sample_index = read_u32(data);
    value.quaternion = {read_float(data + 4), read_float(data + 8), read_float(data + 12), read_float(data + 16)};
    value.gyro_rad_per_sec = {read_float(data + 20), read_float(data + 24), read_float(data + 28)};
    value.age_us = read_u16(data + 32);
    read_flags(data + 34, value.state, value.flags);

    if (!all_finite(value.quaternion) || !all_finite(value.gyro_rad_per_sec))
    {
        return ImuLinkCheck::NOT_FINITE;
    }
    float norm_squared = 0.0F;
    for (float component : value.quaternion)
    {
        norm_squared += component * component;
    }
    if (std::fabs(std::sqrt(norm_squared) - 1.0F) > 0.01F || !in_range(value.gyro_rad_per_sec, -40.0F, 40.0F))
    {
        return ImuLinkCheck::OUT_OF_RANGE;
    }
    if (!consistent(value.state, value.flags))
    {
        return ImuLinkCheck::INCONSISTENT;
    }
    out = value;
    return ImuLinkCheck::OK;
}

ImuLinkCheck decode_imu_link_status(const BoardLinkFrameParser::Frame &frame, ImuLinkStatus &out) noexcept
{
    const auto check = check_header(frame, IMU_LINK_TYPE_STATUS, IMU_LINK_STATUS_SIZE);
    if (check != ImuLinkCheck::OK)
    {
        return check;
    }
    const auto *data = frame.payload.data();
    ImuLinkStatus value{};
    value.uptime_ms = read_u32(data);
    value.fw_version = read_u16(data + 4);
    value.output_rate_hz = read_u16(data + 6);
    value.bmi088_temperature_c = read_float(data + 8);
    value.icm_temperature_c = read_float(data + 12);
    value.ntc_temperature_c = read_float(data + 16);
    value.temperature_setpoint_c = read_float(data + 20);
    value.heater_duty = read_float(data + 24);
    value.gyro_bias_rad_per_sec = {read_float(data + 28), read_float(data + 32), read_float(data + 36)};
    read_flags(data + 40, value.state, value.flags);
    value.sensor_errors = read_u16(data + 42);

    const std::array temperatures{
        value.bmi088_temperature_c, value.icm_temperature_c, value.ntc_temperature_c, value.temperature_setpoint_c};
    if (!all_finite(temperatures) || !std::isfinite(value.heater_duty) || !all_finite(value.gyro_bias_rad_per_sec))
    {
        return ImuLinkCheck::NOT_FINITE;
    }
    if (!in_range(temperatures, -40.0F, 125.0F) || value.heater_duty < 0.0F || value.heater_duty > 1.0F ||
        !in_range(value.gyro_bias_rad_per_sec, -0.2F, 0.2F))
    {
        return ImuLinkCheck::OUT_OF_RANGE;
    }
    if (!consistent(value.state, value.flags))
    {
        return ImuLinkCheck::INCONSISTENT;
    }
    out = value;
    return ImuLinkCheck::OK;
}

std::size_t encode_imu_link_attitude(const ImuLinkAttitude &value, std::uint8_t *out, std::size_t capacity) noexcept
{
    if (out == nullptr || capacity < IMU_LINK_ATTITUDE_SIZE)
    {
        return 0U;
    }
    write_u32(out, value.sample_index);
    for (std::size_t i = 0; i < value.quaternion.size(); ++i)
    {
        write_float(out + 4 + 4 * i, value.quaternion[i]);
    }
    for (std::size_t i = 0; i < value.gyro_rad_per_sec.size(); ++i)
    {
        write_float(out + 20 + 4 * i, value.gyro_rad_per_sec[i]);
    }
    write_u16(out + 32, value.age_us);
    write_flags(out + 34, value.state, value.flags);
    return IMU_LINK_ATTITUDE_SIZE;
}

std::size_t encode_imu_link_status(const ImuLinkStatus &value, std::uint8_t *out, std::size_t capacity) noexcept
{
    if (out == nullptr || capacity < IMU_LINK_STATUS_SIZE)
    {
        return 0U;
    }
    write_u32(out, value.uptime_ms);
    write_u16(out + 4, value.fw_version);
    write_u16(out + 6, value.output_rate_hz);
    write_float(out + 8, value.bmi088_temperature_c);
    write_float(out + 12, value.icm_temperature_c);
    write_float(out + 16, value.ntc_temperature_c);
    write_float(out + 20, value.temperature_setpoint_c);
    write_float(out + 24, value.heater_duty);
    for (std::size_t i = 0; i < value.gyro_bias_rad_per_sec.size(); ++i)
    {
        write_float(out + 28 + 4 * i, value.gyro_bias_rad_per_sec[i]);
    }
    write_flags(out + 40, value.state, value.flags);
    write_u16(out + 42, value.sensor_errors);
    return IMU_LINK_STATUS_SIZE;
}

} // namespace protocol

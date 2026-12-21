#ifndef DRIVER_PROTOCOL_IMU_LINK_IMU_LINK_MESSAGES_HPP
#define DRIVER_PROTOCOL_IMU_LINK_IMU_LINK_MESSAGES_HPP

#include "driver/protocol/board_link/board_link_frame.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace protocol
{

// v1 只有上行，0x18–0x1F 预留给以后的下行命令。
inline constexpr std::uint8_t IMU_LINK_VERSION{1U};
inline constexpr std::uint8_t IMU_LINK_TYPE_ATTITUDE{0x10U};
inline constexpr std::uint8_t IMU_LINK_TYPE_STATUS{0x11U};
inline constexpr std::size_t IMU_LINK_ATTITUDE_SIZE{36U};
inline constexpr std::size_t IMU_LINK_STATUS_SIZE{44U};

enum class ImuLinkState : std::uint8_t
{
    INIT,
    SETTLING,
    READY,
    FAULT
};

struct ImuLinkFlags
{
    bool bmi088_used;
    bool icm_used;
    bool bmi088_fault;
    bool icm_fault;
    bool temperature_unsettled;
    bool accel_rejected;
};

struct ImuLinkAttitude
{
    std::uint32_t sample_index;
    std::array<float, 4> quaternion; // 模块系 → 世界系，w、x、y、z
    std::array<float, 3> gyro_rad_per_sec;
    std::uint16_t age_us; // 采样到开始发送
    ImuLinkState state;
    ImuLinkFlags flags;
};

struct ImuLinkStatus
{
    std::uint32_t uptime_ms;
    std::uint16_t fw_version;
    std::uint16_t output_rate_hz;
    float bmi088_temperature_c;
    float icm_temperature_c;
    float ntc_temperature_c;
    float temperature_setpoint_c;
    float heater_duty;
    std::array<float, 3> gyro_bias_rad_per_sec;
    ImuLinkState state;
    ImuLinkFlags flags;
    std::uint16_t sensor_errors;
};

enum class ImuLinkCheck : std::uint8_t
{
    OK,
    WRONG_TYPE,
    VERSION,
    WRONG_LENGTH,
    NOT_FINITE,
    OUT_OF_RANGE,
    INCONSISTENT
};

// 返回第一项失败的检查，失败时 out 不变。四元数保留原值，安装方向换算后再归一化。
[[nodiscard]] ImuLinkCheck decode_imu_link_attitude(const BoardLinkFrameParser::Frame &frame,
                                                    ImuLinkAttitude &out) noexcept;
[[nodiscard]] ImuLinkCheck decode_imu_link_status(const BoardLinkFrameParser::Frame &frame,
                                                  ImuLinkStatus &out) noexcept;

// 只写载荷，保留位清零。输出为空或容量不足时返回 0 且不写。
[[nodiscard]] std::size_t
encode_imu_link_attitude(const ImuLinkAttitude &value, std::uint8_t *out, std::size_t capacity) noexcept;
[[nodiscard]] std::size_t
encode_imu_link_status(const ImuLinkStatus &value, std::uint8_t *out, std::size_t capacity) noexcept;

} // namespace protocol

#endif // DRIVER_PROTOCOL_IMU_LINK_IMU_LINK_MESSAGES_HPP

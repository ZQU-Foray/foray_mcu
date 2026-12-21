#include "driver/protocol/imu_link/imu_link_messages.hpp"
#include "unit/imu_link/golden.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <random>

namespace
{
using namespace protocol;
using Parser = BoardLinkFrameParser;

void check_golden()
{
    constexpr std::array NAMES{
        "ok", "wrong_type", "version", "wrong_length", "not_finite", "out_of_range", "inconsistent"};
    const auto table = golden::load();
    for (const auto &[name, item] : table)
    {
        std::fprintf(stderr, "%s\n", name.c_str());
        Parser parser;
        parser.push(item.bytes.data(), item.bytes.size());
        Parser::Frame frame{};
        const bool received = parser.pop(frame);
        if (item.expect == "crc" || item.expect == "length")
        {
            assert(!received);
            assert(parser.statistics().rejected_crc == (item.expect == "crc" ? 1U : 0U));
            assert(parser.statistics().rejected_length == (item.expect == "length" ? 1U : 0U));
            continue;
        }
        assert(received);
        ImuLinkAttitude attitude{};
        ImuLinkStatus status{};
        const bool is_status = frame.type == IMU_LINK_TYPE_STATUS;
        const auto result =
            is_status ? decode_imu_link_status(frame, status) : decode_imu_link_attitude(frame, attitude);
        assert(item.expect == NAMES[static_cast<std::size_t>(result)]);
        if (result != ImuLinkCheck::OK)
        {
            continue;
        }
        if (name == "attitude_typical")
        {
            assert(attitude.sample_index == 123456U && attitude.age_us == 350U);
            assert((attitude.quaternion == std::array{0.9238795F, 0.F, 0.3826834F, 0.F}));
            assert((attitude.gyro_rad_per_sec == std::array{0.5F, -1.25F, 3.F}));
        }
        if (name == "status_distinct")
        {
            assert(status.uptime_ms == 1000U && status.fw_version == 0x0100U && status.output_rate_hz == 1000U);
            assert(status.bmi088_temperature_c == 10 && status.icm_temperature_c == 25 &&
                   status.ntc_temperature_c == 125);
            assert(status.temperature_setpoint_c == 43 && status.heater_duty == 0 && status.sensor_errors == 0x1234U);
            assert((status.gyro_bias_rad_per_sec == std::array{-0.2F, 0.F, 0.2F}));
            assert(status.flags.accel_rejected && status.flags.bmi088_used && !status.flags.icm_used);
        }
        std::array<std::uint8_t, Parser::MAX_PAYLOAD_SIZE> payload{};
        const auto length = is_status ? encode_imu_link_status(status, payload.data(), payload.size())
                                      : encode_imu_link_attitude(attitude, payload.data(), payload.size());
        std::array<std::uint8_t, Parser::MAX_FRAME_SIZE> bytes{};
        const auto size = encode_board_link_frame(
            IMU_LINK_VERSION, frame.type, frame.sequence, payload.data(), length, bytes.data(), bytes.size());
        // 接收忽略保留位，重发清零，连同 CRC 对照无保留位的标准帧。
        const auto &expected =
            name == "attitude_reserved_bits" ? golden::get(table, "attitude_default").bytes : item.bytes;
        assert(size == expected.size() && std::equal(expected.begin(), expected.end(), bytes.begin()));
    }
}

bool same_flags(const ImuLinkFlags &a, const ImuLinkFlags &b)
{
    return a.bmi088_used == b.bmi088_used && a.icm_used == b.icm_used && a.bmi088_fault == b.bmi088_fault &&
           a.icm_fault == b.icm_fault && a.temperature_unsettled == b.temperature_unsettled &&
           a.accel_rejected == b.accel_rejected;
}

void round_trip()
{
    std::mt19937 random(5361U);
    auto bit = [&] { return (random() & 1U) != 0U; };
    auto word = [&] { return static_cast<std::uint16_t>(random()); };
    auto number = [&](float limit) { return std::uniform_real_distribution<float>(-limit, limit)(random); };
    Parser::Frame frame{};
    frame.version = IMU_LINK_VERSION;
    auto *data = frame.payload.data();
    assert(encode_imu_link_attitude({}, nullptr, 36) == 0 && encode_imu_link_status({}, nullptr, 44) == 0);
    assert(encode_imu_link_attitude({}, data, 35) == 0 && encode_imu_link_status({}, data, 43) == 0);
    for (unsigned i = 0; i < 1000; ++i)
    {
        const auto state = static_cast<ImuLinkState>(random() % 4U);
        const bool bmi = bit();
        const bool icm = !bmi || bit();
        const ImuLinkFlags flags{bmi, icm, !bmi && bit(), !icm && bit(), bit(), bit()};
        const float angle = number(3.14F);
        const ImuLinkAttitude a{static_cast<std::uint32_t>(random()),
                                {std::cos(angle), 0, std::sin(angle), 0},
                                {number(40), number(40), number(40)},
                                word(),
                                state,
                                flags};
        frame.type = IMU_LINK_TYPE_ATTITUDE;
        frame.length = encode_imu_link_attitude(a, data, 36);
        ImuLinkAttitude decoded{};
        assert(frame.length == 36 && decode_imu_link_attitude(frame, decoded) == ImuLinkCheck::OK);
        assert(decoded.sample_index == a.sample_index && decoded.quaternion == a.quaternion &&
               decoded.gyro_rad_per_sec == a.gyro_rad_per_sec && decoded.age_us == a.age_us && decoded.state == state &&
               same_flags(decoded.flags, flags));

        const ImuLinkStatus s{static_cast<std::uint32_t>(random()),
                              word(),
                              word(),
                              number(40),
                              number(40),
                              number(40),
                              number(40),
                              std::fabs(number(1)),
                              {number(0.2F), number(0.2F), number(0.2F)},
                              state,
                              flags,
                              word()};
        frame.type = IMU_LINK_TYPE_STATUS;
        frame.length = encode_imu_link_status(s, data, 44);
        ImuLinkStatus read{};
        assert(frame.length == 44 && decode_imu_link_status(frame, read) == ImuLinkCheck::OK);
        assert(read.uptime_ms == s.uptime_ms && read.fw_version == s.fw_version &&
               read.output_rate_hz == s.output_rate_hz);
        assert(read.bmi088_temperature_c == s.bmi088_temperature_c && read.icm_temperature_c == s.icm_temperature_c &&
               read.ntc_temperature_c == s.ntc_temperature_c &&
               read.temperature_setpoint_c == s.temperature_setpoint_c && read.heater_duty == s.heater_duty &&
               read.gyro_bias_rad_per_sec == s.gyro_bias_rad_per_sec && read.state == state &&
               same_flags(read.flags, flags) && read.sensor_errors == s.sensor_errors);
    }
}
} // namespace

int main()
{
    check_golden();
    round_trip();
}

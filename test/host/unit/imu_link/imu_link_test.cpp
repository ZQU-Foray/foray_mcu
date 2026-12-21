#include "imu_link/imu_link.hpp"
#include "mock_hal.hpp"
#include "mock_os.hpp"
#include "unit/imu_link/golden.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <random>
#include <string_view>

namespace
{
using imu_link::ImuLink;
using namespace protocol;
using topics::imu::head_attitude;
using topics::imu::State;

struct Rig
{
    mock::uart::Port port;
    ImuLink link;
    topic::Subscriber<topics::imu::Attitude> subscriber{head_attitude};
    topics::imu::Attitude message{};

    void inject(const std::uint8_t *data, std::size_t length)
    {
        assert(port.inject(data, length) == length);
    }

    void inject(const golden::Vector &item)
    {
        inject(item.bytes.data(), item.bytes.size());
    }

    void send(std::uint32_t index,
              ImuLinkState state = ImuLinkState::READY,
              ImuLinkFlags flags = {true, true, false, false, false, false})
    {
        // 模块绕 x 转过 60°，故意略微偏离单位模，验证发布时归一化。
        const ImuLinkAttitude value{index, {0.8660254F * 1.005F, 0.5025F, 0, 0}, {1, 0, 0}, 300, state, flags};
        std::array<std::uint8_t, IMU_LINK_ATTITUDE_SIZE> payload{};
        const auto length = encode_imu_link_attitude(value, payload.data(), payload.size());
        std::array<std::uint8_t, BoardLinkFrameParser::MAX_FRAME_SIZE> frame{};
        // 帧头序号固定，避免误用帧头序号判断姿态新旧。
        const auto size = encode_board_link_frame(
            IMU_LINK_VERSION, IMU_LINK_TYPE_ATTITUDE, 1, payload.data(), length, frame.data(), frame.size());
        assert(size == 45U);
        inject(frame.data(), size);
    }

    void step(std::uint32_t now, bool published)
    {
        mock::set_now_us(now);
        const auto before = head_attitude.publish_count();
        link.step(now);
        assert(head_attitude.publish_count() == before + (published ? 1U : 0U));
        assert(subscriber.update(message) == published);
        std::uint8_t byte{};
        assert(!port.write_pending() && port.take_written(&byte, 1) == 0U);
    }
};

void check_states(Rig &rig)
{
    std::uint32_t index = 0;
    for (auto state : {ImuLinkState::INIT, ImuLinkState::FAULT})
    {
        rig.send(++index, state, {});
        rig.step(index * 1000U, true);
        assert(!rig.message.valid);
    }
    rig.send(++index, ImuLinkState::SETTLING);
    rig.step(index * 1000U, true);
    assert(rig.message.valid && rig.message.state == State::SETTLING);
    for (bool cold : {false, true})
    {
        for (bool rejected : {false, true})
        {
            for (unsigned mask : {1U, 2U, 3U})
            {
                const bool bmi = (mask & 1U) != 0U;
                const bool icm = (mask & 2U) != 0U;
                rig.send(++index, ImuLinkState::READY, {bmi, icm, !bmi, !icm, cold, rejected});
                rig.step(index * 1000U, true);
                const auto expected = !cold && bmi && icm ? State::READY : State::DEGRADED;
                assert(rig.message.valid && rig.message.state == expected);
                assert(rig.link.report().last_flags.accel_rejected == rejected);
            }
        }
    }
    rig.send(++index, ImuLinkState::READY, {true, false, false, false, false, false});
    rig.step(index * 1000U, true);
    assert(rig.message.valid && rig.message.state == State::DEGRADED);
}

void check_mounting(Rig &rig, std::string_view scenario)
{
    rig.send(1);
    rig.step(1000U, true);
    const auto &q = rig.message.quaternion;
    const math::Quaternion rotation{q[0], q[1], q[2], q[3]};
    assert(std::fabs(math::norm(rotation) - 1.0F) < 1e-6F);
    if (scenario == "mounting")
    {
        assert((rig.message.gyro_rad_per_sec == std::array{0.F, 1.F, 0.F}));
        // Rx(60°) Rz(-90°) = Rz(-90°) Ry(60°)。
        const auto angles = math::to_euler_zyx_radians(rotation);
        assert(std::fabs(angles.x + 1.5707963F) < 1e-5F && std::fabs(angles.y - 1.0471976F) < 1e-5F);
        assert(std::fabs(angles.z) < 1e-5F);
    }
    else
    {
        // 绕 (1, -1, 0) 转 180°，头系 x 指向模块系 -y。
        const auto x = math::rotate(rotation, {1, 0, 0});
        assert(std::fabs(x.x) < 1e-6F && std::fabs(x.y + 0.5F) < 1e-6F && std::fabs(x.z + 0.8660254F) < 1e-6F);
    }
}
} // namespace

int main(int argc, char **argv)
{
    assert(argc == 2);
    const std::string_view scenario = argv[1];
    mock::reset();
    Rig rig;
    ImuLink::Parameters params{estimate::IDENTITY_AXIS_MAPPING, 20000U, 1000000U};
    if (scenario == "init")
    {
        assert(!rig.link.init({nullptr, params}));
        assert(!rig.link.init({&rig.port, {{{0, 1, 2}, {1, 1, -1}}, 20000, 1000000}}));
        assert(!rig.link.init({&rig.port, {params.mounting, 0, 1000000}}));
        assert(!rig.link.init({&rig.port, {params.mounting, 20000, 0}}));
        assert(rig.link.init({&rig.port, params}));
        ImuLink second;
        assert(!second.init({&rig.port, params}));
        return 0;
    }
    if (scenario == "mounting")
    {
        params.mounting = {{1, 0, 2}, {-1, 1, 1}};
    }
    if (scenario == "half_turn")
    {
        params.mounting = {{1, 0, 2}, {-1, -1, -1}};
    }
    assert(rig.link.init({&rig.port, params}));
    const auto &report = rig.link.report();
    const auto table = golden::load();
    if (scenario == "stream" || scenario == "silent")
    {
        for (std::uint32_t i = 1; i <= 1000; ++i)
        {
            rig.send(i);
            if (i % 100 == 0)
            {
                rig.inject(table.at("status_default"));
            }
            rig.step(1000 * i, true);
            assert(report.connected && report.port_ready && report.last_sample_index == i);
            assert(rig.message.valid && rig.message.state == State::READY);
        }
        assert(report.attitude_frames == 1000 && report.status_frames == 10 && report.lost == 0 &&
               report.duplicates == 0);
        assert(head_attitude.publish_count() == 1000 && rig.port.statistics().transmitted_byte_count == 0);
        rig.step(1025000, true);
    }
    else if (scenario == "split")
    {
        const auto &data = table.at("attitude_default").bytes;
        std::size_t offset = 0;
        for (unsigned length : {1, 7, 22, 15})
        {
            rig.inject(data.data() + offset, length);
            offset += length;
            rig.step(1000 + offset, offset == data.size());
        }
        assert(report.attitude_frames == 1 && report.frame_statistics.overflow_bytes == 0);

        // 52 字节残帧再读入 64 字节会超过帧层的 114 字节缓冲，必须分段取帧。
        const auto &status = table.at("status_default").bytes;
        rig.inject(status.data(), status.size() - 1U);
        rig.step(2000, false);
        rig.inject(&status.back(), 1U);
        rig.inject(table.at("status_cold"));
        rig.send(2);
        rig.step(3000, true);
        assert(report.status_frames == 2 && report.attitude_frames == 2 && report.frame_statistics.overflow_bytes == 0);
    }
    else if (scenario == "batch")
    {
        rig.send(1, ImuLinkState::FAULT);
        rig.send(2);
        rig.send(3, ImuLinkState::SETTLING);
        rig.step(3000, true);
        assert(report.attitude_frames == 3 && report.last_sample_index == 3 && rig.message.state == State::SETTLING);
        rig.step(4000, false);
    }
    else if (scenario == "noise")
    {
        std::mt19937 random(3);
        for (unsigned i = 1; i <= 30; ++i)
        {
            std::array<std::uint8_t, 12> noise{};
            for (auto &byte : noise)
            {
                byte = static_cast<std::uint8_t>(random());
            }
            rig.inject(noise.data(), noise.size());
            rig.inject(table.at("frame_bad_crc"));
            rig.inject(table.at("frame_too_long"));
            rig.send(i);
            rig.step(1000 * i, true);
        }
        assert(report.frame_statistics.discarded_bytes > 0 && report.frame_statistics.overflow_bytes == 0);
        assert(report.frame_statistics.rejected_crc == 30 && report.frame_statistics.rejected_length == 30);
        assert(report.attitude_frames == 30);
    }
    else if (scenario == "checks")
    {
        // 与 ImuLinkCheck 从 WRONG_TYPE 开始的顺序一致。
        constexpr std::array NAMES{"unknown_type",
                                   "attitude_version_2",
                                   "status_as_attitude",
                                   "attitude_inf_rate",
                                   "status_hot",
                                   "attitude_used_but_fault"};
        std::array<std::uint32_t, NAMES.size() + 1U> expected{};
        for (std::size_t i = 0; i < NAMES.size(); ++i)
        {
            rig.inject(table.at(NAMES[i]));
            rig.step(1000, false);
            ++expected[i + 1];
            assert(!report.connected && report.checks == expected);
        }
    }
    else if (scenario == "lost")
    {
        rig.send(123);
        rig.send(128);
        rig.step(1000, true);
        assert(report.lost == 4);
    }
    else if (scenario == "duplicate")
    {
        rig.send(4);
        rig.step(1000, true);
        rig.send(4);
        rig.send(3);
        rig.step(2000, false);
        assert(report.duplicates == 2 && report.last_attitude_us == 1000 && report.last_sample_index == 4);
    }
    else if (scenario == "wrap")
    {
        unsigned now = 1000;
        for (auto i : {0xFFFFFFFEU, 0xFFFFFFFFU, 0U, 1U})
        {
            rig.send(i);
            rig.step(now, true);
            assert(report.last_sample_index == i && report.lost == 0);
            now += 1000;
        }
        rig.send(0xFFFFFFFFU);
        rig.step(now, false);
        assert(report.duplicates == 1);
    }
    else if (scenario == "timeout")
    {
        constexpr std::uint32_t START{0xFFFFF000U};
        rig.step(START - 1000, false);
        rig.send(10);
        rig.step(START, true);
        rig.send(10);
        rig.inject(table.at("status_default"));
        rig.inject(table.at("attitude_norm_low"));
        rig.step(START + 19999U, false);
        assert(report.connected);
        rig.step(START + 20000U, true);
        assert(!report.connected && !rig.message.valid);
        rig.step(START + 25000U, false);
        rig.send(11);
        rig.step(START + 26000U, true);
        assert(report.connected && rig.message.valid);
    }
    else if (scenario == "restart")
    {
        rig.send(100000);
        rig.step(1000, true);
        rig.step(21000, true);
        assert(!report.connected && !rig.message.valid);
        // 模块单独重启后序号从头开始，断开后的第一帧合格姿态直接作为新的起点。
        rig.send(1);
        rig.step(400000, true);
        assert(report.connected && rig.message.valid && report.last_sample_index == 1);
        assert(report.duplicates == 0 && report.lost == 0);
        rig.send(2);
        rig.step(401000, true);
        assert(report.lost == 0);
    }
    else if (scenario == "state")
    {
        check_states(rig);
    }
    else if (scenario == "mounting" || scenario == "half_turn")
    {
        check_mounting(rig, scenario);
    }
    else if (scenario == "timestamp")
    {
        rig.send(1);
        rig.step(5000, true);
        assert(rig.message.timestamp_us == 4250);
    }
    else if (scenario == "status")
    {
        const auto &item = table.at("status_distinct");
        rig.inject(item);
        rig.step(1000, false);
        assert(report.status_frames == 1 && !report.connected && report.checks[0] == 1);
        std::array<std::uint8_t, 44> payload{};
        assert(encode_imu_link_status(report.last_status, payload.data(), payload.size()) == 44);
        assert(std::equal(payload.begin(), payload.end(), item.bytes.begin() + BoardLinkFrameParser::HEADER_SIZE));
        rig.inject(table.at("status_hot"));
        rig.step(2000, false);
        assert(report.status_frames == 1 && report.last_status.sensor_errors == 0x1234U);
    }
    else
    {
        assert(scenario == "wrong_type");
        rig.inject(table.at("board_link_command"));
        rig.step(1000, false);
        assert(report.checks[static_cast<std::size_t>(ImuLinkCheck::WRONG_TYPE)] == 1);
    }
}

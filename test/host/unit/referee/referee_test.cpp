// app_referee 在 platform/mock 上：UART 替身注入标准帧，核对发布的 referee.* topic、
// 链路判活、0x0303/0x0206 去重与拒收统计。每个 topic 只能有一个发布者，场景按参数分进程运行。
#include "mock_hal.hpp"
#include "referee/referee.hpp"
#include "topics/referee.hpp"
#include "unit/referee/golden.hpp"
#include "utils/crc/crc16.hpp"
#include "utils/crc/crc8.hpp"
#include "utils/math/basic_math.hpp"

#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

namespace
{

constexpr std::uint8_t PORT{0U};
constexpr hal::os::Microseconds LINK_TIMEOUT{500000U};

referee::Referee::Parameters parameters()
{
    referee::Referee::Parameters parameters{};
    parameters.robot_id = 0U;
    parameters.heat_per_shot_17mm = 10U;
    parameters.link_timeout_us = LINK_TIMEOUT;
    return parameters;
}

/** 用本仓的 CRC 组一帧（给"换内容"的单条命令用；帧层本身已由标准帧核对）。 */
std::vector<std::uint8_t> build_frame(std::uint16_t command, const std::vector<std::uint8_t> &data)
{
    std::vector<std::uint8_t> frame;
    frame.push_back(0xA5U);
    frame.push_back(static_cast<std::uint8_t>(data.size() & 0xFFU));
    frame.push_back(static_cast<std::uint8_t>((data.size() >> 8U) & 0xFFU));
    frame.push_back(0U);
    frame.push_back(crc::crc8_maxim_calc(frame.data(), 4U, 0xFFU));
    frame.push_back(static_cast<std::uint8_t>(command & 0xFFU));
    frame.push_back(static_cast<std::uint8_t>((command >> 8U) & 0xFFU));
    frame.insert(frame.end(), data.begin(), data.end());
    const std::uint16_t tail = crc::crc16_calc(frame.data(), frame.size());
    frame.push_back(static_cast<std::uint8_t>(tail & 0xFFU));
    frame.push_back(static_cast<std::uint8_t>((tail >> 8U) & 0xFFU));
    return frame;
}

struct Harness
{
    referee::Referee referee{hal::uart::Port{PORT}};
    topic::Subscriber<topics::referee::Match> match{topics::referee::match};
    topic::Subscriber<topics::referee::Self> self{topics::referee::self};
    topic::Subscriber<topics::referee::Power> power{topics::referee::power};
    topic::Subscriber<topics::referee::Ammo> ammo{topics::referee::ammo};
    topic::Subscriber<topics::referee::Team> team{topics::referee::team};
    topic::Subscriber<topics::referee::Field> field{topics::referee::field};
    topic::Subscriber<topics::referee::Events> events{topics::referee::events};
    topic::Subscriber<topics::referee::Link> link{topics::referee::link};
    topic::Subscriber<topics::referee::MapCommand> map_command{topics::referee::map_command};

    bool init()
    {
        mock::uart::reset();
        return referee.init(parameters());
    }

    void inject(const golden::Vector &vector)
    {
        assert(mock::uart::inject(PORT, vector.bytes.data(), vector.bytes.size()) == vector.bytes.size());
    }

    void inject(const std::vector<std::uint8_t> &bytes)
    {
        assert(mock::uart::inject(PORT, bytes.data(), bytes.size()) == bytes.size());
    }

    void step(hal::os::Microseconds now)
    {
        referee.step(now);
    }
};

void receive_all(const golden::Table &table)
{
    Harness harness;
    assert(harness.init());
    // UART 替身的接收队列只有 256 字节，按 192 字节分块喂，块之间跑一次 step 排空队列
    std::size_t queued = 0U;
    hal::os::Microseconds now = 0U;
    for (const char *name : {"game_status",
                             "game_result",
                             "team_health",
                             "field_event",
                             "referee_warning",
                             "robot_status",
                             "power_heat",
                             "robot_position",
                             "robot_buff",
                             "hurt",
                             "shoot",
                             "projectile_allowance",
                             "rfid",
                             "map_command"})
    {
        const golden::Vector &vector = golden::get(table, name);
        if (queued + vector.bytes.size() > 192U)
        {
            now += 1000U;
            harness.step(now);
            queued = 0U;
        }
        harness.inject(vector);
        queued += vector.bytes.size();
    }
    now += 1000U;
    harness.step(now);
    // 1 s 后再来一帧：既让链路按周期重发（带上最终计数），又保证没有超时
    now += 1000000U;
    harness.inject(golden::get(table, "game_status"));
    harness.step(now);

    topics::referee::Match match{};
    assert(harness.match.update(match));
    assert(match.game_type == 1U && match.game_progress == 4U);
    assert(match.stage_remain_time_s == 200U);
    assert(match.winner == 2U && match.winner_valid && match.timestamp_valid);
    assert(match.sync_timestamp_s == 1764200000U);

    topics::referee::Self self{};
    assert(harness.self.update(self));
    assert(self.robot_id == 3U); // 参数为 0 时从 0x0201 学
    assert(self.level == 2U && self.current_hp == 400U && self.maximum_hp == 500U);
    assert(self.hp_ratio == 0.8F);
    assert(self.shooter_cooling_per_s == 40U && self.shooter_heat_limit == 200U);
    assert(self.chassis_power_limit_w == 80U && self.bullet_speed_limit_mps == 30.0F);
    assert(self.gimbal_output_24v && self.chassis_output_24v && self.shooter_output_24v);
    assert(self.recovery_buff_percent == 10U && self.cooling_buff_per_s == 20U);
    assert(self.defence_buff_percent == 50U && self.vulnerability_buff_percent == 30U);
    assert(self.attack_buff_percent == 15U);

    topics::referee::Power power{};
    assert(harness.power.update(power));
    assert(power.buffer_energy_j == 60U && power.heat_17mm == 120U && power.heat_42mm == 7U);
    assert(power.heat_limit == 200U && power.cooling_per_s == 40U);
    assert(power.shots_left_17mm == 8U); // (200 − 120) / 10
    assert(power.sustained_fire_hz == 4.0F);
    assert(!power.overheat_warn);

    topics::referee::Ammo ammo{};
    assert(harness.ammo.update(ammo));
    assert(ammo.allowance_17mm == 200U && ammo.allowance_42mm == 0U);
    assert(ammo.remaining_gold == 150U && ammo.allowance_fortress == 50U);

    topics::referee::Team team{};
    assert(harness.team.update(team));
    assert(team.ally_1_hp == 1500U && team.ally_3_hp == 1200U && team.ally_4_hp == 1100U);
    assert(team.ally_7_hp == 800U && team.outpost_r_hp == 900U && team.ally_base_hp == 1000U);
    assert(team.outpost_b_hp == 850U && team.enemy_base_hp == 700U);
    assert(team.damage_difference == -30 && team.ally_control_degree == 45U && team.enemy_control_degree == 30U);

    topics::referee::Field field{};
    assert(harness.field.update(field));
    assert(field.x_m == 1.5F && field.y_m == -2.25F);
    assert(field.angle_rad == math::deg_to_rad(90.0F));
    assert(field.position_valid && field.rfid_status == 0x0000000DU && field.rfid_status_2 == 0x0001U);
    assert(field.event_data == 0x12345678U && field.event_data_2 == 0x0ABCDEF0U);

    topics::referee::Events events{};
    assert(harness.events.update(events));
    assert(events.sequence >= 1U && events.hit_count == 1U && events.shoot_count == 1U);
    assert(events.hit_armor_id == 3U && events.hit_sequence == 77U);
    assert(events.hit_x_mm == -12 && events.hit_y_mm == 34);
    assert(events.warning_level == 2U && events.warning_robot_id == 3U && events.warning_count == 1U);
    assert(events.bullet_type == 1U && events.initial_speed_mps == 25.0F);

    topics::referee::Link link{};
    assert(harness.link.update(link));
    assert(link.connected && link.port_ready);
    assert(link.frames == 15U && link.rejected == 0U && link.unknown_commands == 0U);

    topics::referee::MapCommand command{};
    assert(harness.map_command.update(command));
    assert(command.sequence == 1U && command.target_x_m == 1.25F && command.target_y_m == -3.5F);
    assert(command.keyboard == 0x0BU && command.target_robot_id == 103U && command.source_id == 0x0103U);

    const auto &report = harness.referee.report();
    assert(report.connected && report.frames == 15U && report.rejected == 0U);
    assert(report.decode_failures == 0U);
    assert(report.command_counts[protocol::referee_command_index(0x0201U)] == 1U);
    assert(harness.referee.snapshot().robot_id == 3U);
}

void link_times_out(const golden::Table &table)
{
    Harness harness;
    assert(harness.init());
    harness.inject(golden::get(table, "game_status"));
    harness.step(0U);

    topics::referee::Link link{};
    assert(harness.link.update(link));
    assert(link.connected && link.frames == 1U);
    assert(harness.referee.report().connected);

    harness.step(LINK_TIMEOUT + 1U);
    assert(harness.link.update(link));
    assert(!link.connected);
    assert(!harness.referee.report().connected);

    // 链路状态没变时也按 1 s 周期发布
    harness.step(LINK_TIMEOUT + 2U);
    assert(!harness.link.update(link));
    harness.step(LINK_TIMEOUT + 1U + 1000000U);
    assert(harness.link.update(link));
    assert(!link.connected);
}

void map_and_hit_are_deduplicated(const golden::Table &table)
{
    Harness harness;
    assert(harness.init());

    // 0x0303：服务器触发后 5 连发 + 1 Hz 重发，内容相同只发布一次
    harness.inject(golden::get(table, "map_command"));
    harness.step(0U);
    topics::referee::MapCommand command{};
    assert(harness.map_command.update(command));
    assert(command.sequence == 1U);

    harness.inject(golden::get(table, "map_command"));
    harness.step(1000U);
    assert(!harness.map_command.update(command));
    assert(harness.referee.report().duplicate_map_commands == 1U);

    // 内容变了才再发布
    std::vector<std::uint8_t> data(12U, 0U);
    const float x = 2.5F;
    std::memcpy(data.data(), &x, sizeof(x));
    harness.inject(build_frame(0x0303U, data));
    harness.step(2000U);
    assert(harness.map_command.update(command));
    assert(command.sequence == 2U && command.target_x_m == 2.5F);
    assert(command.target_robot_id == 0U);

    // 0x0206：命中序号没变就不重复发布
    harness.inject(golden::get(table, "hurt"));
    harness.step(3000U);
    topics::referee::Events events{};
    assert(harness.events.update(events));
    assert(events.sequence == 1U && events.hit_count == 1U && events.hit_sequence == 77U);

    harness.inject(golden::get(table, "hurt"));
    harness.step(4000U);
    assert(!harness.events.update(events));
    assert(harness.referee.report().duplicate_hits == 1U);

    // 序号变了才算新的一次命中
    std::vector<std::uint8_t> hurt{0x03U, 78U, 0x00U, 0xF4U, 0xFFU, 0x22U, 0x00U};
    harness.inject(build_frame(0x0206U, hurt));
    harness.step(5000U);
    assert(harness.events.update(events));
    assert(events.sequence == 2U && events.hit_count == 2U && events.hit_sequence == 78U);
}

void rejects_bad_frames(const golden::Table &table)
{
    referee::Referee bad{hal::uart::Port{PORT}};
    referee::Referee::Parameters parameters_without_timeout = parameters();
    parameters_without_timeout.link_timeout_us = 0U;
    assert(!bad.init(parameters_without_timeout));
    referee::Referee::Parameters parameters_without_heat = parameters();
    parameters_without_heat.heat_per_shot_17mm = 0U;
    assert(!bad.init(parameters_without_heat));

    Harness harness;
    assert(harness.init());
    for (const char *name : {"crc8_bad", "crc16_bad", "length_mismatch", "unknown_command"})
    {
        harness.inject(golden::get(table, name));
    }
    harness.step(0U);

    const auto &report = harness.referee.report();
    assert(report.frames == 0U);
    assert(report.rejected == 3U); // crc8 + crc16 + length
    assert(report.unknown_commands == 1U);
    assert(report.decode_failures == 0U);

    topics::referee::Match match{};
    assert(!harness.match.update(match));
    topics::referee::Link link{};
    assert(harness.link.update(link));
    assert(!link.connected && link.frames == 0U);
}

void partial_frame_is_buffered(const golden::Table &table)
{
    Harness harness;
    assert(harness.init());
    const auto &bytes = golden::get(table, "game_result").bytes;
    harness.inject(std::vector<std::uint8_t>(bytes.begin(), bytes.begin() + 5));
    harness.step(0U);
    topics::referee::Match match{};
    assert(!harness.match.update(match));

    harness.inject(std::vector<std::uint8_t>(bytes.begin() + 5, bytes.end()));
    harness.step(1000U);
    assert(harness.match.update(match));
    assert(match.winner == 2U && match.winner_valid);
}

void fixed_robot_id_overrides(const golden::Table &table)
{
    Harness harness;
    mock::uart::reset();
    referee::Referee::Parameters fixed = parameters();
    fixed.robot_id = 5U;
    assert(harness.referee.init(fixed));
    harness.inject(golden::get(table, "robot_status"));
    harness.step(0U);

    topics::referee::Self self{};
    assert(harness.self.update(self));
    assert(self.robot_id == 5U); // 参数优先，不被 0x0201 覆盖
    assert(harness.referee.snapshot().robot_id == 5U);
}

} // namespace

int main(int argc, char **argv)
{
    assert(argc == 2);
    const std::string scenario{argv[1]};
    const golden::Table table = golden::load();

    if (scenario == "receive")
    {
        receive_all(table);
    }
    else if (scenario == "timeout")
    {
        link_times_out(table);
    }
    else if (scenario == "dedup")
    {
        map_and_hit_are_deduplicated(table);
    }
    else if (scenario == "reject")
    {
        rejects_bad_frames(table);
    }
    else if (scenario == "partial")
    {
        partial_frame_is_buffered(table);
    }
    else if (scenario == "fixed_id")
    {
        fixed_robot_id_overrides(table);
    }
    else
    {
        std::fprintf(stderr, "未知场景 %s\n", scenario.c_str());
        return 1;
    }

    std::printf("referee_%s: 全部通过\n", scenario.c_str());
    return 0;
}

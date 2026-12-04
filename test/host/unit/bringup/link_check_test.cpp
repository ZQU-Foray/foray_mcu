// bringup::LinkCheck 在 platform/mock 上：两块"板"各一个 LinkCheck，替身 UART 之间由测试搬运字节，
// 扮演一对 RS485 线。时间由测试给，1 ms 一轮。
#include "bringup/link_check.hpp"
#include "mock_hal.hpp"
#include "utils/crc/crc16.hpp"

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <vector>

namespace
{

using bringup::LinkCheck;
using Role = LinkCheck::Role;

// 发起端用替身 UART 0，应答端用 1；单独造请求帧用 7
constexpr std::uint8_t INITIATOR_PORT{0U};
constexpr std::uint8_t RESPONDER_PORT{1U};
constexpr std::uint8_t SOURCE_PORT{7U};
constexpr LinkCheck::Parameters PARAMETERS{2000U, 3000U};
constexpr hal::os::Microseconds MS{1000U};

std::vector<std::uint8_t> take(std::uint8_t port)
{
    std::array<std::uint8_t, 512> buffer{};
    const std::size_t length = mock::uart::take_written(port, buffer.data(), buffer.size());
    if (mock::uart::write_pending(port))
    {
        assert(mock::uart::complete_write(port, false));
    }
    return {buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(length)};
}

void deliver(std::uint8_t port, const std::vector<std::uint8_t> &bytes)
{
    if (!bytes.empty())
    {
        assert(mock::uart::inject(port, bytes.data(), bytes.size()) == bytes.size());
    }
}

struct Wiring
{
    bool echo{false}; // 收发器发送时不关接收：发出的字节自己也收到
    bool drop_reply{false};
    bool drop_request{false};
};

/** 两块板：发起端与应答端，各自按 1 ms 一轮 step，中间由 shuttle 搬运字节。 */
struct Rig
{
    LinkCheck initiator;
    LinkCheck responder;
    hal::os::Microseconds now{0U};

    Rig()
    {
        mock::uart::reset();
        assert(initiator.init(LinkCheck::Config{hal::uart::Port{INITIATOR_PORT}, PARAMETERS}));
        assert(responder.init(LinkCheck::Config{hal::uart::Port{RESPONDER_PORT}, PARAMETERS}));
        initiator.request(LinkCheck::Request{Role::INITIATOR, 0U});
    }

    static void shuttle(std::uint8_t from, std::uint8_t to, bool echo, bool drop)
    {
        const std::vector<std::uint8_t> bytes = take(from);
        if (echo)
        {
            deliver(from, bytes);
        }
        if (!drop)
        {
            deliver(to, bytes);
        }
    }

    void cycle(const Wiring &wiring = Wiring{})
    {
        initiator.step(now);
        shuttle(INITIATOR_PORT, RESPONDER_PORT, wiring.echo, wiring.drop_request);
        responder.step(now);
        shuttle(RESPONDER_PORT, INITIATOR_PORT, wiring.echo, wiring.drop_reply);
        now += MS;
    }

    void run(std::size_t cycles, const Wiring &wiring = Wiring{})
    {
        for (std::size_t index = 0U; index < cycles; ++index)
        {
            cycle(wiring);
        }
    }
};

void test_round_trip()
{
    Rig rig;
    rig.run(100U);
    const LinkCheck::Report &a = rig.initiator.report();
    const LinkCheck::Report &peer = rig.responder.report();
    assert(a.role == Role::INITIATOR && peer.role == Role::RESPONDER);

    // 0、2、…、98 ms 各发一帧请求，下一轮收到应答（往返 1 ms），2 ms 一帧
    assert(a.sent == 50U && a.frames == 50U && a.lost == 0U && a.unexpected == 0U);
    assert(a.payload_errors == 0U && a.bad_frames == 0U && a.echo_frames == 0U && a.discarded_bytes == 0U);
    assert(a.rtt_last_us == MS && a.rtt_max_us == MS);
    assert(a.last_sequence == 49U && a.rx_bytes == 50U * LinkCheck::FRAME_LENGTH);
    assert(a.port_ready && a.uart.transmitted_byte_count == 50U * LinkCheck::FRAME_LENGTH);
    // 应答端：收到 50 帧请求、回了 50 帧，没有跳号
    assert(peer.frames == 50U && peer.sent == 50U && peer.lost == 0U && peer.unexpected == 0U);
    assert(peer.last_sequence == 49U);
}

void test_no_peer()
{
    // 线没接：每帧请求等 3 ms 超时，超时那一轮就发下一帧（0、3、…、99 ms）
    mock::uart::reset();
    LinkCheck initiator;
    assert(initiator.init(LinkCheck::Config{hal::uart::Port{INITIATOR_PORT}, PARAMETERS}));
    initiator.request(LinkCheck::Request{Role::INITIATOR, 0U});
    for (hal::os::Microseconds now = 0U; now < 100U * MS; now += MS)
    {
        initiator.step(now);
        (void)take(INITIATOR_PORT);
    }
    const LinkCheck::Report &a = initiator.report();
    assert(a.sent == 34U && a.lost == 33U && a.frames == 0U && a.rx_bytes == 0U);
}

void test_echo()
{
    // 收发器不关接收：两端都收到自己发的帧，单独计数，不影响有效帧与序号
    Rig rig;
    Wiring wiring{};
    wiring.echo = true;
    rig.run(40U, wiring);
    const LinkCheck::Report &a = rig.initiator.report();
    const LinkCheck::Report &peer = rig.responder.report();
    assert(a.sent == 20U && a.frames == 20U && a.echo_frames == 20U && a.lost == 0U && a.unexpected == 0U);
    assert(peer.frames == 20U && peer.sent == 20U && peer.echo_frames == 20U && peer.lost == 0U);
}

void test_lost()
{
    {
        // 应答丢了：发起端等满 3 ms 记丢失，然后发下一帧
        Rig rig;
        rig.run(10U); // 0–9 ms：序号 0–4 都有应答
        Wiring drop{};
        drop.drop_reply = true;
        rig.cycle(drop); // 10 ms：发序号 5，应答丢了
        rig.run(3U);     // 11、12 ms 还在等；13 ms 判丢失并发序号 6
        const LinkCheck::Report &a = rig.initiator.report();
        assert(a.lost == 1U && a.frames == 5U && a.sent == 7U && a.unexpected == 0U);
    }
    {
        // 请求丢了：应答端从序号跳号里看出来，发起端按超时记丢失
        Rig rig;
        rig.run(2U); // 0 ms 发序号 0，1 ms 收到应答
        Wiring drop{};
        drop.drop_request = true;
        rig.cycle(drop); // 2 ms：序号 1 的请求丢了
        rig.run(4U);     // 3、4 ms 等；5 ms 判丢失并发序号 2；6 ms 收到应答，按时间格发序号 3
        assert(rig.initiator.report().lost == 1U && rig.initiator.report().frames == 2U);
        const LinkCheck::Report &peer = rig.responder.report();
        assert(peer.lost == 1U && peer.frames == 3U && peer.last_sequence == 3U);
    }
}

std::vector<std::uint8_t> request_frame(std::uint32_t sequence_count)
{
    // 用一个独立的发起端在替身 UART 7 上产生请求帧（与 rig 用的口不冲突）
    LinkCheck source;
    assert(source.init(LinkCheck::Config{hal::uart::Port{SOURCE_PORT}, PARAMETERS}));
    source.request(LinkCheck::Request{Role::INITIATOR, 0U});
    std::vector<std::uint8_t> frames;
    hal::os::Microseconds now = 0U;
    for (std::uint32_t index = 0U; index < sequence_count; ++index)
    {
        source.step(now);
        const std::vector<std::uint8_t> bytes = take(SOURCE_PORT);
        frames.insert(frames.end(), bytes.begin(), bytes.end());
        now += PARAMETERS.reply_timeout_us; // 等应答超时，下一轮发下一帧
    }
    return frames;
}

void test_resync()
{
    mock::uart::reset();
    LinkCheck responder;
    assert(responder.init(LinkCheck::Config{hal::uart::Port{RESPONDER_PORT}, PARAMETERS}));
    const std::vector<std::uint8_t> frames = request_frame(3U);
    assert(frames.size() == 3U * LinkCheck::FRAME_LENGTH);

    std::vector<std::uint8_t> stream{0x00U, 0xA5U, 0x11U, 0xA5U}; // 杂字节：其中一个 A5 后面不是 5A
    std::vector<std::uint8_t> corrupted(frames.begin(), frames.begin() + LinkCheck::FRAME_LENGTH);
    corrupted[20] ^= 0x01U; // 第一帧错一位：CRC 不过
    stream.insert(stream.end(), corrupted.begin(), corrupted.end());
    stream.insert(stream.end(), frames.begin() + LinkCheck::FRAME_LENGTH, frames.end()); // 第二、三帧完好
    // 分成长短不一的几段送进去：解析器要能跨段拼帧
    // 每段最多补齐一帧：应答端一轮只回得了一帧（上一帧还在发）
    const std::array<std::size_t, 5> cuts{5U, 17U, 40U, 70U, stream.size()};
    std::size_t begin = 0U;
    hal::os::Microseconds now = 0U;
    for (const std::size_t end : cuts)
    {
        deliver(RESPONDER_PORT,
                std::vector<std::uint8_t>(stream.begin() + static_cast<std::ptrdiff_t>(begin),
                                          stream.begin() + static_cast<std::ptrdiff_t>(end)));
        responder.step(now);
        (void)take(RESPONDER_PORT);
        now += MS;
        begin = end;
    }
    const LinkCheck::Report &report = responder.report();
    assert(report.bad_frames == 1U && report.frames == 2U && report.sent == 2U);
    // 第一帧错了：从序号 1 开始收，没有跳号
    assert(report.lost == 0U && report.last_sequence == 2U);
    assert(report.rx_bytes == stream.size());
    assert(report.discarded_bytes == 4U + LinkCheck::FRAME_LENGTH); // 杂字节 4 个，坏帧的 32 个字节逐个丢掉
}

void test_two_frames_at_once()
{
    // 应答端一轮里收到两帧请求（缓冲区正好装满 64 字节）：两帧都要处理；上一帧应答还没发完，第二帧回不了
    mock::uart::reset();
    LinkCheck responder;
    assert(responder.init(LinkCheck::Config{hal::uart::Port{RESPONDER_PORT}, PARAMETERS}));
    const std::vector<std::uint8_t> frames = request_frame(2U);
    assert(frames.size() == 2U * LinkCheck::FRAME_LENGTH);
    deliver(RESPONDER_PORT, frames);
    responder.step(0U);
    const LinkCheck::Report &report = responder.report();
    assert(report.frames == 2U && report.sent == 1U && report.write_busy == 1U);
    assert(report.lost == 0U && report.discarded_bytes == 0U && report.last_sequence == 1U);
}

void test_clear_keeps_exchange()
{
    // 只清零统计（角色不变）：在等的应答照常收下，不会马上再发一帧（半双工上会和在路上的应答撞）
    Rig rig;
    rig.run(3U); // 0 ms 发序号 0、1 ms 收应答；2 ms 发序号 1，应答当轮送回
    rig.initiator.request(LinkCheck::Request{Role::INITIATOR, 1U});
    rig.cycle(); // 3 ms：清零，收到序号 1 的应答；下一格是 4 ms
    const LinkCheck::Report &a = rig.initiator.report();
    assert(a.clear_count == 2U);
    assert(a.frames == 1U && a.unexpected == 0U && a.sent == 0U && a.last_sequence == 1U);
    rig.cycle(); // 4 ms：按时间格发序号 2
    assert(a.sent == 1U);
    // 应答端清零：序号接着往下数，不算跳号
    rig.responder.request(LinkCheck::Request{Role::RESPONDER, 1U});
    rig.run(4U);
    const LinkCheck::Report &peer = rig.responder.report();
    assert(peer.lost == 0U && peer.unexpected == 0U && peer.frames == 2U);
}

void test_payload_error()
{
    Rig rig;
    rig.cycle(); // 0 ms：发起端发请求，应答端回应答——这一帧应答由测试改一个数据字节再送回去
    // 应答已被 shuttle 送进发起端的接收队列：取出来改掉、重算 CRC 再放回
    std::array<std::uint8_t, LinkCheck::FRAME_LENGTH> reply{};
    assert(hal::uart::read(hal::uart::Port{INITIATOR_PORT}, reply.data(), reply.size()) == LinkCheck::FRAME_LENGTH);
    reply[LinkCheck::PAYLOAD_OFFSET] ^= 0xFFU;
    const std::uint16_t crc = crc::crc16_calc(reply.data(), LinkCheck::FRAME_LENGTH - 2U);
    reply[LinkCheck::FRAME_LENGTH - 2U] = static_cast<std::uint8_t>(crc & 0xFFU);
    reply[LinkCheck::FRAME_LENGTH - 1U] = static_cast<std::uint8_t>(crc >> 8U);
    deliver(INITIATOR_PORT, std::vector<std::uint8_t>(reply.begin(), reply.end()));
    rig.cycle();
    const LinkCheck::Report &a = rig.initiator.report();
    assert(a.frames == 1U && a.payload_errors == 1U && a.bad_frames == 0U && a.lost == 0U);
}

void test_role_and_clear()
{
    mock::uart::reset();
    LinkCheck check;
    assert(!check.init(LinkCheck::Config{hal::uart::Port{0U}, LinkCheck::Parameters{0U, 3000U}}));
    assert(check.init(LinkCheck::Config{hal::uart::Port{0U}, PARAMETERS}));
    // 默认是应答端：谁也不发
    check.step(0U);
    check.step(MS);
    assert(check.report().role == Role::RESPONDER && check.report().sent == 0U);
    assert(!mock::uart::write_pending(0U));

    check.request(LinkCheck::Request{Role::INITIATOR, 0U});
    check.step(2U * MS);
    assert(check.report().role == Role::INITIATOR && check.report().clear_count == 1U);
    assert(check.report().sent == 1U);

    // 上一帧还没发完（替身没完成发送）：要发时记"忙"，不算丢失之外的错误
    check.step(5U * MS); // 3 ms 超时 → 丢失，接着想发下一帧
    assert(check.report().lost == 1U && check.report().write_busy == 1U && check.report().sent == 1U);

    // 改 clear_sequence：统计清零，角色不变
    check.request(LinkCheck::Request{Role::INITIATOR, 1U});
    check.step(6U * MS);
    assert(check.report().clear_count == 2U && check.report().lost == 0U);
    assert(check.report().write_busy == 1U); // 清零后这一轮又碰到没发完

    // 不认识的角色按应答端
    check.request(LinkCheck::Request{static_cast<Role>(7U), 1U});
    check.step(7U * MS);
    assert(check.report().role == Role::RESPONDER && check.report().clear_count == 3U);
}

void test_payload_pattern()
{
    // 每帧的数据都不同，且不是全 0
    const auto first = LinkCheck::payload_of(0U);
    const auto second = LinkCheck::payload_of(1U);
    assert(first != second);
    bool nonzero = false;
    for (const std::uint8_t value : first)
    {
        nonzero = nonzero || value != 0U;
    }
    assert(nonzero);
}

} // namespace

int main()
{
    test_round_trip();
    test_no_peer();
    test_echo();
    test_lost();
    test_resync();
    test_two_frames_at_once();
    test_clear_keeps_exchange();
    test_payload_error();
    test_role_and_clear();
    test_payload_pattern();
    return 0;
}

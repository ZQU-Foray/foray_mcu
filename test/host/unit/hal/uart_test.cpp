// hal::uart 契约在 platform/mock 上的语义：驱动与能力的宿主测试以它为准。
#include "hal/uart.hpp"
#include "mock_hal.hpp"

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>

namespace
{

void count(void *context) noexcept
{
    ++*static_cast<std::uint32_t *>(context);
}

} // namespace

int main()
{
    using WriteResult = hal::uart::WriteResult;
    mock::uart::reset();
    const hal::uart::Port port{1U};
    static_assert(sizeof(hal::uart::Port) == 1U);
    assert(hal::uart::is_ready(port));

    // 接收：注入后通知，read() 按顺序取，分批取
    std::uint32_t received_calls = 0U;
    assert(hal::uart::set_receive_notification(port, count, &received_calls));
    const std::array<std::uint8_t, 5> bytes{1U, 2U, 3U, 4U, 5U};
    assert(mock::uart::inject(1U, bytes.data(), bytes.size()) == 5U);
    assert(received_calls == 1U);
    std::array<std::uint8_t, 3> buffer{};
    assert(hal::uart::read(port, buffer.data(), buffer.size()) == 3U && buffer[0] == 1U && buffer[2] == 3U);
    assert(hal::uart::read(port, buffer.data(), buffer.size()) == 2U && buffer[0] == 4U && buffer[1] == 5U);
    assert(hal::uart::read(port, buffer.data(), buffer.size()) == 0U);
    assert(hal::uart::read(port, nullptr, 3U) == 0U);

    // 接收队列满：丢弃并计数，丢光了不通知
    std::array<std::uint8_t, mock::uart::QUEUE_CAPACITY + 4U> flood{};
    assert(mock::uart::inject(1U, flood.data(), flood.size()) == mock::uart::QUEUE_CAPACITY);
    assert(hal::uart::statistics(port).dropped_byte_count == 4U);
    assert(mock::uart::inject(1U, bytes.data(), 1U) == 0U);
    assert(received_calls == 2U);
    std::array<std::uint8_t, mock::uart::QUEUE_CAPACITY> drain{};
    assert(hal::uart::read(port, drain.data(), drain.size()) == mock::uart::QUEUE_CAPACITY);

    // 发送：一次只能有一个；结束时通知并计数
    std::uint32_t write_calls = 0U;
    assert(hal::uart::set_write_notification(port, count, &write_calls));
    assert(hal::uart::write(port, bytes.data(), 3U) == WriteResult::STARTED);
    assert(hal::uart::write(port, bytes.data(), 3U) == WriteResult::BUSY);
    assert(mock::uart::write_pending(1U));
    assert(mock::uart::complete_write(1U));
    assert(write_calls == 1U && hal::uart::statistics(port).transmitted_byte_count == 3U);
    assert(hal::uart::write(port, bytes.data(), 2U) == WriteResult::STARTED);
    assert(mock::uart::complete_write(1U, true));
    assert(write_calls == 2U && hal::uart::statistics(port).transmit_failure_count == 1U);
    std::array<std::uint8_t, 8> written{};
    assert(mock::uart::take_written(1U, written.data(), written.size()) == 5U);
    assert(written[0] == 1U && written[3] == 1U && written[4] == 2U);

    // 参数与能力
    std::array<std::uint8_t, hal::uart::MAX_WRITE_LENGTH + 1U> too_long{};
    assert(hal::uart::write(port, too_long.data(), too_long.size()) == WriteResult::INVALID_ARGUMENT);
    assert(hal::uart::write(port, bytes.data(), 0U) == WriteResult::INVALID_ARGUMENT);
    mock::uart::set_capabilities(2U, true, false); // 只接了 RX
    assert(hal::uart::write(hal::uart::Port{2U}, bytes.data(), 1U) == WriteResult::UNSUPPORTED);
    mock::uart::set_capabilities(3U, false, true);
    assert(!hal::uart::is_ready(hal::uart::Port{3U}));
    assert(hal::uart::write(hal::uart::Port{3U}, bytes.data(), 1U) == WriteResult::NOT_READY);
    const hal::uart::Port invalid{mock::uart::PORT_COUNT};
    assert(!hal::uart::is_ready(invalid));
    assert(hal::uart::write(invalid, bytes.data(), 1U) == WriteResult::INVALID_ARGUMENT);
    assert(hal::uart::read(invalid, buffer.data(), buffer.size()) == 0U);
    assert(!hal::uart::set_receive_notification(invalid, count, &received_calls));
    return 0;
}

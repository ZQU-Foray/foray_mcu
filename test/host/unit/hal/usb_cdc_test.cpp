// hal::usb_cdc 契约在 platform/mock 上的语义，以及与 hal::uart 同形：
// 同一个字节流模板对两者都能编译、行为一致。
#include "hal/uart.hpp"
#include "hal/usb_cdc.hpp"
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

// 回显：把读到的字节原样写回。read、write 不写命名空间，由参数类型找到 hal::uart 或 hal::usb_cdc 的实现。
template <typename Stream>
bool echo_once(Stream stream)
{
    std::array<std::uint8_t, 16> buffer{};
    const std::size_t length = read(stream, buffer.data(), buffer.size());
    using WriteResult = decltype(write(stream, buffer.data(), length));
    return length > 0U && write(stream, buffer.data(), length) == WriteResult::STARTED;
}

} // namespace

int main()
{
    using WriteResult = hal::usb_cdc::WriteResult;
    mock::usb_cdc::reset();
    const hal::usb_cdc::Port usb{0U};
    assert(hal::usb_cdc::is_ready(usb) && !hal::usb_cdc::is_connected(usb));

    // 没连上：不能写，收到的数据算错误
    const std::array<std::uint8_t, 3> bytes{7U, 8U, 9U};
    assert(hal::usb_cdc::write(usb, bytes.data(), bytes.size()) == WriteResult::NOT_READY);
    assert(mock::usb_cdc::inject(bytes.data(), bytes.size()) == 0U);
    assert(hal::usb_cdc::statistics(usb).receive_error_count == 1U);

    // 连上：收、发、回显
    std::uint32_t received_calls = 0U;
    std::uint32_t write_calls = 0U;
    assert(hal::usb_cdc::set_receive_notification(usb, count, &received_calls));
    assert(hal::usb_cdc::set_write_notification(usb, count, &write_calls));
    mock::usb_cdc::set_connected(true);
    assert(hal::usb_cdc::is_connected(usb) && hal::usb_cdc::statistics(usb).connection_count == 1U);
    assert(mock::usb_cdc::inject(bytes.data(), bytes.size()) == 3U && received_calls == 1U);
    assert(echo_once(usb));
    assert(hal::usb_cdc::write(usb, bytes.data(), 1U) == WriteResult::BUSY);
    assert(mock::usb_cdc::complete_write());
    assert(write_calls == 1U && hal::usb_cdc::statistics(usb).transmitted_byte_count == 3U);
    std::array<std::uint8_t, 8> written{};
    assert(mock::usb_cdc::take_written(written.data(), written.size()) == 3U && written[2] == 9U);

    // 断开：进行中的发送算失败并通知，接收队列清空
    assert(mock::usb_cdc::inject(bytes.data(), bytes.size()) == 3U);
    assert(hal::usb_cdc::write(usb, bytes.data(), 2U) == WriteResult::STARTED);
    mock::usb_cdc::set_connected(false);
    assert(!hal::usb_cdc::is_connected(usb));
    assert(write_calls == 2U && hal::usb_cdc::statistics(usb).transmit_failure_count == 1U);
    assert(hal::usb_cdc::statistics(usb).disconnection_count == 1U);
    std::array<std::uint8_t, 8> buffer{};
    assert(hal::usb_cdc::read(usb, buffer.data(), buffer.size()) == 0U);

    // 参数与编号
    mock::usb_cdc::set_connected(true);
    std::array<std::uint8_t, hal::usb_cdc::MAX_WRITE_LENGTH + 1U> too_long{};
    assert(hal::usb_cdc::write(usb, too_long.data(), too_long.size()) == WriteResult::INVALID_ARGUMENT);
    const hal::usb_cdc::Port invalid{1U};
    assert(!hal::usb_cdc::is_ready(invalid) && !hal::usb_cdc::is_connected(invalid));
    assert(hal::usb_cdc::write(invalid, bytes.data(), 1U) == WriteResult::INVALID_ARGUMENT);

    // 同一个模板用在 UART 上
    mock::uart::reset();
    const hal::uart::Port uart{0U};
    assert(mock::uart::inject(0U, bytes.data(), bytes.size()) == 3U);
    assert(echo_once(uart));
    assert(mock::uart::take_written(0U, written.data(), written.size()) == 3U && written[0] == 7U);
    return 0;
}

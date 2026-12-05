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

// 回显：把读到的字节原样写回。hal::uart::Port 与 hal::usb_cdc::Port 的 read、write 同名同参数，同一个模板都能用。
template <typename Stream>
bool echo_once(Stream &stream)
{
    std::array<std::uint8_t, 16> buffer{};
    const std::size_t length = stream.read(buffer.data(), buffer.size());
    using WriteResult = decltype(stream.write(buffer.data(), length));
    return length > 0U && stream.write(buffer.data(), length) == WriteResult::STARTED;
}

} // namespace

int main()
{
    using WriteResult = hal::usb_cdc::WriteResult;
    mock::usb_cdc::Port cdc;
    hal::usb_cdc::Port &usb = cdc; // 经接口调用
    assert(usb.is_ready() && !usb.is_connected());

    // 没连上：不能写，收到的数据算错误
    const std::array<std::uint8_t, 3> bytes{7U, 8U, 9U};
    assert(usb.write(bytes.data(), bytes.size()) == WriteResult::NOT_READY);
    assert(cdc.inject(bytes.data(), bytes.size()) == 0U);
    assert(usb.statistics().receive_error_count == 1U);

    // 连上：收、发、回显
    std::uint32_t received_calls = 0U;
    std::uint32_t write_calls = 0U;
    assert(usb.set_receive_notification(count, &received_calls));
    assert(usb.set_write_notification(count, &write_calls));
    cdc.set_connected(true);
    assert(usb.is_connected() && usb.statistics().connection_count == 1U);
    assert(cdc.inject(bytes.data(), bytes.size()) == 3U && received_calls == 1U);
    assert(echo_once(usb));
    assert(usb.write(bytes.data(), 1U) == WriteResult::BUSY);
    assert(cdc.complete_write());
    assert(write_calls == 1U && usb.statistics().transmitted_byte_count == 3U);
    std::array<std::uint8_t, 8> written{};
    assert(cdc.take_written(written.data(), written.size()) == 3U && written[2] == 9U);

    // 断开：进行中的发送算失败并通知，接收队列清空
    assert(cdc.inject(bytes.data(), bytes.size()) == 3U);
    assert(usb.write(bytes.data(), 2U) == WriteResult::STARTED);
    cdc.set_connected(false);
    assert(!usb.is_connected());
    assert(write_calls == 2U && usb.statistics().transmit_failure_count == 1U);
    assert(usb.statistics().disconnection_count == 1U);
    std::array<std::uint8_t, 8> buffer{};
    assert(usb.read(buffer.data(), buffer.size()) == 0U);

    // 参数
    cdc.set_connected(true);
    std::array<std::uint8_t, hal::usb_cdc::MAX_WRITE_LENGTH + 1U> too_long{};
    assert(usb.write(too_long.data(), too_long.size()) == WriteResult::INVALID_ARGUMENT);
    assert(usb.write(nullptr, 1U) == WriteResult::INVALID_ARGUMENT);

    // 同一个模板用在 UART 上
    mock::uart::Port uart;
    hal::uart::Port &uart_port = uart;
    assert(uart.inject(bytes.data(), bytes.size()) == 3U);
    assert(echo_once(uart_port));
    assert(uart.take_written(written.data(), written.size()) == 3U && written[0] == 7U);
    return 0;
}

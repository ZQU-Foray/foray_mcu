// hal::spi 契约在 platform/mock 上的语义：驱动的宿主测试以它为准。
#include "hal/spi.hpp"
#include "mock_hal.hpp"

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>

namespace
{

// 设备：把收到的每个字节加 1 回送
void echo_plus_one(void *, const std::uint8_t *transmit, std::uint8_t *receive, std::size_t length)
{
    for (std::size_t index = 0U; index < length && receive != nullptr; ++index)
    {
        receive[index] = static_cast<std::uint8_t>(transmit[index] + 1U);
    }
}

struct Completion
{
    hal::spi::Device &device;
    std::uint32_t calls{0U};
    hal::spi::Result result_in_callback{hal::spi::Result::ERROR};
};

// 回调里读到的已经是最终结果，且总线已释放
void on_complete(void *context) noexcept
{
    auto &completion = *static_cast<Completion *>(context);
    ++completion.calls;
    completion.result_in_callback = completion.device.async_result();
}

} // namespace

int main()
{
    using Result = hal::spi::Result;
    mock::spi::Bus bus;
    mock::spi::Device first_device{bus}; // 两个设备共用一条总线
    mock::spi::Device second_device{bus};
    hal::spi::Device &first = first_device; // 经接口调用
    hal::spi::Device &second = second_device;
    first_device.set_responder(echo_plus_one, nullptr);

    // 阻塞全双工与发送
    std::array<std::uint8_t, 3> transmit{1U, 2U, 3U};
    std::array<std::uint8_t, 3> receive{};
    assert(first.is_ready());
    assert(first.async_result() == Result::NOT_READY); // 还没有异步事务
    assert(first.transfer(transmit.data(), receive.data(), receive.size(), 1000U) == Result::COMPLETED);
    assert((receive == std::array<std::uint8_t, 3>{2U, 3U, 4U}));
    assert(first.transmit(transmit.data(), transmit.size(), 1000U) == Result::COMPLETED);
    assert(first_device.transaction_count() == 2U);

    // 参数检查
    assert(first.transmit(nullptr, 1U, 1000U) == Result::INVALID_ARGUMENT);
    assert(first.transmit(transmit.data(), 0U, 1000U) == Result::INVALID_ARGUMENT);
    assert(first.start_transfer(transmit.data(), nullptr, 3U, nullptr, nullptr) == Result::INVALID_ARGUMENT);
    std::array<std::uint8_t, hal::spi::MAX_ASYNC_LENGTH + 1U> too_long{};
    assert(first.start_transmit(too_long.data(), too_long.size(), nullptr, nullptr) == Result::INVALID_ARGUMENT);

    // 异步：发送数据返回前拷走；总线忙时同总线的设备得到 BUSY；结束后结果为 COMPLETED，回调在释放总线之后
    Completion completion{first};
    receive.fill(0U);
    assert(first.start_transfer(transmit.data(), receive.data(), receive.size(), on_complete, &completion) ==
           Result::STARTED);
    transmit.fill(9U); // 调用方立即复用发送缓冲区
    assert(first.async_result() == Result::BUSY);
    assert(!first.is_ready() && !second.is_ready());
    assert(second.transmit(transmit.data(), 1U, 1000U) == Result::BUSY);
    assert(second.start_transmit(transmit.data(), 1U, nullptr, nullptr) == Result::BUSY);
    assert(bus.busy() && bus.active_device() == &first_device);
    assert(completion.calls == 0U);
    assert(bus.complete());
    assert(completion.calls == 1U && completion.result_in_callback == Result::COMPLETED);
    assert((receive == std::array<std::uint8_t, 3>{2U, 3U, 4U})); // 按开始时的发送数据应答
    assert(second.is_ready());
    assert(!bus.complete()); // 没有进行中的事务

    // 出错：结果为 ERROR，不写接收缓冲区
    receive.fill(0U);
    assert(first.start_transfer(transmit.data(), receive.data(), receive.size(), on_complete, &completion) ==
           Result::STARTED);
    assert(bus.complete(true));
    assert(completion.calls == 2U && completion.result_in_callback == Result::ERROR);
    assert((receive == std::array<std::uint8_t, 3>{}));

    // 立即完成：回调在 start_* 返回之前就被调用
    bus.set_complete_immediately(true);
    assert(first.start_transmit(transmit.data(), 1U, on_complete, &completion) == Result::STARTED);
    assert(completion.calls == 3U && first.async_result() == Result::COMPLETED);
    bus.set_complete_immediately(false);

    // 能力：只能发送的设备、不支持异步的板、未初始化
    mock::spi::Bus other_bus; // 下面的设备各占一条总线，不受上面的事务影响
    mock::spi::Device transmit_only_device{other_bus};
    transmit_only_device.set_capabilities(true, true, false);
    hal::spi::Device &transmit_only = transmit_only_device;
    assert(transmit_only.transfer(transmit.data(), receive.data(), 1U, 1000U) == Result::UNSUPPORTED);
    assert(transmit_only.start_transfer(transmit.data(), receive.data(), 1U, nullptr, nullptr) == Result::UNSUPPORTED);
    assert(transmit_only.start_transmit(transmit.data(), 1U, nullptr, nullptr) == Result::STARTED);
    mock::spi::Bus blocking_bus;
    mock::spi::Device blocking_only_device{blocking_bus};
    blocking_only_device.set_capabilities(true, false, true);
    hal::spi::Device &blocking_only = blocking_only_device;
    assert(blocking_only.start_transmit(transmit.data(), 1U, nullptr, nullptr) == Result::UNSUPPORTED);
    assert(blocking_only.async_result() == Result::UNSUPPORTED);
    assert(blocking_only.transmit(transmit.data(), 1U, 1000U) == Result::COMPLETED);
    mock::spi::Bus not_ready_bus;
    mock::spi::Device not_ready{not_ready_bus};
    not_ready.set_capabilities(false, true, true);
    assert(not_ready.transmit(transmit.data(), 1U, 1000U) == Result::NOT_READY);
    assert(not_ready.async_result() == Result::NOT_READY && !not_ready.is_ready());

    return 0;
}

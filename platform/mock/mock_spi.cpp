// hal::spi 的宿主替身。参数检查与结果优先级与 DM-MC02 的 port 一致：
// 参数 → 初始化 → 总线占用 → 能力。
#include "hal/spi.hpp"
#include "mock_hal.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <mutex>

namespace
{

using Result = hal::spi::Result;
constexpr std::size_t BLOCKING_MAX_LENGTH{0xFFFFU};

} // namespace

namespace mock::spi
{

void Bus::set_complete_immediately(bool enabled) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    complete_immediately_ = enabled;
}

bool Bus::busy() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return pending_.device != nullptr;
}

const Device *Bus::active_device() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return pending_.device;
}

bool Bus::complete(bool error) noexcept
{
    Pending pending{};
    Responder responder = nullptr;
    void *responder_context = nullptr;
    {
        const std::lock_guard<std::mutex> lock{mutex_};
        if (pending_.device == nullptr)
        {
            return false;
        }
        pending = pending_;
        responder = pending.device->responder_;
        responder_context = pending.device->responder_context_;
    }
    // 应答与数据拷贝在锁外：应答函数可以推进时间、读写测试状态
    if (!error)
    {
        std::array<std::uint8_t, hal::spi::MAX_ASYNC_LENGTH> received{};
        if (responder != nullptr)
        {
            responder(responder_context,
                      pending.transmit.data(),
                      pending.receive != nullptr ? received.data() : nullptr,
                      pending.length);
        }
        if (pending.receive != nullptr)
        {
            std::memcpy(pending.receive, received.data(), pending.length);
        }
    }
    {
        const std::lock_guard<std::mutex> lock{mutex_};
        pending.device->result_ = error ? Result::ERROR : Result::COMPLETED;
        pending_.device = nullptr; // 总线先释放，回调里就能开始下一个事务
    }
    if (pending.callback != nullptr)
    {
        pending.callback(pending.context);
    }
    return true;
}

bool Device::is_ready() const noexcept
{
    const std::lock_guard<std::mutex> lock{bus_.mutex_};
    return ready_ && bus_.pending_.device == nullptr;
}

Result Device::transmit(const std::uint8_t *data, std::size_t length, hal::os::Microseconds) noexcept
{
    return blocking(data, nullptr, length, false);
}

Result Device::transfer(const std::uint8_t *transmit_data,
                        std::uint8_t *receive_data,
                        std::size_t length,
                        hal::os::Microseconds) noexcept
{
    return blocking(transmit_data, receive_data, length, true);
}

Result
Device::start_transmit(const std::uint8_t *data, std::size_t length, hal::Callback callback, void *context) noexcept
{
    return start(data, nullptr, length, false, callback, context);
}

Result Device::start_transfer(const std::uint8_t *transmit_data,
                              std::uint8_t *receive_data,
                              std::size_t length,
                              hal::Callback callback,
                              void *context) noexcept
{
    return start(transmit_data, receive_data, length, true, callback, context);
}

Result Device::async_result() const noexcept
{
    const std::lock_guard<std::mutex> lock{bus_.mutex_};
    if (!ready_)
    {
        return Result::NOT_READY;
    }
    return async_ ? result_ : Result::UNSUPPORTED;
}

void Device::set_capabilities(bool ready, bool async, bool transfer) noexcept
{
    const std::lock_guard<std::mutex> lock{bus_.mutex_};
    ready_ = ready;
    async_ = async;
    transfer_ = transfer;
}

void Device::set_responder(Responder responder, void *context) noexcept
{
    const std::lock_guard<std::mutex> lock{bus_.mutex_};
    responder_ = responder;
    responder_context_ = context;
}

std::uint32_t Device::transaction_count() const noexcept
{
    const std::lock_guard<std::mutex> lock{bus_.mutex_};
    return transaction_count_;
}

std::size_t Device::last_transmit(std::uint8_t *data, std::size_t capacity) const noexcept
{
    if (data == nullptr)
    {
        return 0U;
    }
    const std::lock_guard<std::mutex> lock{bus_.mutex_};
    const std::size_t length = std::min(capacity, last_transmit_length_);
    std::memcpy(data, last_transmit_.data(), length);
    return length;
}

// 检查到"能开始"为止；返回 COMPLETED 表示可以开始。调用时持有总线的锁。
Result Device::admit(bool async, bool transfer) const noexcept
{
    if (!ready_)
    {
        return Result::NOT_READY;
    }
    if (bus_.pending_.device != nullptr)
    {
        return Result::BUSY;
    }
    if ((async && !async_) || (transfer && !transfer_))
    {
        return Result::UNSUPPORTED;
    }
    return Result::COMPLETED;
}

void Device::record_transmit(const std::uint8_t *data, std::size_t length) noexcept
{
    ++transaction_count_;
    last_transmit_length_ = std::min(length, last_transmit_.size());
    std::memcpy(last_transmit_.data(), data, last_transmit_length_);
}

Result Device::blocking(const std::uint8_t *transmit_data,
                        std::uint8_t *receive_data,
                        std::size_t length,
                        bool transfer) noexcept
{
    if (transmit_data == nullptr || (transfer && receive_data == nullptr) || length == 0U ||
        length > BLOCKING_MAX_LENGTH)
    {
        return Result::INVALID_ARGUMENT;
    }
    Responder responder = nullptr;
    void *context = nullptr;
    {
        const std::lock_guard<std::mutex> lock{bus_.mutex_};
        const Result admitted = admit(false, transfer);
        if (admitted != Result::COMPLETED)
        {
            return admitted;
        }
        record_transmit(transmit_data, length);
        responder = responder_;
        context = responder_context_;
    }
    if (receive_data != nullptr)
    {
        std::memset(receive_data, 0, length);
    }
    if (responder != nullptr)
    {
        responder(context, transmit_data, receive_data, length);
    }
    return Result::COMPLETED;
}

Result Device::start(const std::uint8_t *transmit_data,
                     std::uint8_t *receive_data,
                     std::size_t length,
                     bool transfer,
                     hal::Callback callback,
                     void *context) noexcept
{
    if (transmit_data == nullptr || (transfer && receive_data == nullptr) || length == 0U ||
        length > hal::spi::MAX_ASYNC_LENGTH)
    {
        return Result::INVALID_ARGUMENT;
    }
    bool complete_now = false;
    {
        const std::lock_guard<std::mutex> lock{bus_.mutex_};
        const Result admitted = admit(true, transfer);
        if (admitted != Result::COMPLETED)
        {
            return admitted;
        }
        record_transmit(transmit_data, length);
        result_ = Result::BUSY;
        Bus::Pending &pending = bus_.pending_;
        pending.device = this;
        std::memcpy(pending.transmit.data(), transmit_data, length); // 与 port 一样，发送数据返回前已拷走
        pending.receive = receive_data;
        pending.length = length;
        pending.callback = callback;
        pending.context = context;
        complete_now = bus_.complete_immediately_;
    }
    if (complete_now)
    {
        (void)bus_.complete();
    }
    return Result::STARTED;
}

} // namespace mock::spi

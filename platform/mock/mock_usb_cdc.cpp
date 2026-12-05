// hal::usb_cdc 的宿主替身。参数检查与结果优先级与 DM-MC02 的 port 一致。
#include "hal/usb_cdc.hpp"
#include "mock_hal.hpp"

#include <deque>
#include <mutex>

namespace mock::usb_cdc
{

using hal::usb_cdc::MAX_WRITE_LENGTH;
using hal::usb_cdc::Statistics;
using hal::usb_cdc::WriteResult;

bool Port::is_ready() const noexcept
{
    return true;
}

bool Port::is_connected() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return connected_;
}

std::size_t Port::read(std::uint8_t *data, std::size_t capacity) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (data == nullptr)
    {
        return 0U;
    }
    std::size_t count = 0U;
    while (count < capacity && !received_.empty())
    {
        data[count++] = received_.front();
        received_.pop_front();
    }
    return count;
}

WriteResult Port::write(const std::uint8_t *data, std::size_t length) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (data == nullptr || length == 0U || length > MAX_WRITE_LENGTH)
    {
        return WriteResult::INVALID_ARGUMENT;
    }
    if (!connected_)
    {
        return WriteResult::NOT_READY;
    }
    if (write_pending_)
    {
        return WriteResult::BUSY;
    }
    written_.insert(written_.end(), data, data + length);
    write_pending_ = true;
    pending_length_ = length;
    return WriteResult::STARTED;
}

bool Port::set_receive_notification(hal::Callback callback, void *context) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    receive_notification_ = callback;
    receive_context_ = context;
    return true;
}

bool Port::set_write_notification(hal::Callback callback, void *context) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    write_notification_ = callback;
    write_context_ = context;
    return true;
}

Statistics Port::statistics() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return statistics_;
}

void Port::set_connected(bool connected) noexcept
{
    hal::Callback notification = nullptr;
    void *context = nullptr;
    {
        const std::lock_guard<std::mutex> lock{mutex_};
        if (connected_ == connected)
        {
            return;
        }
        connected_ = connected;
        received_.clear();
        if (connected)
        {
            ++statistics_.connection_count;
        }
        else
        {
            ++statistics_.disconnection_count;
            if (write_pending_)
            {
                write_pending_ = false;
                pending_length_ = 0U;
                ++statistics_.transmit_failure_count;
                notification = write_notification_;
                context = write_context_;
            }
        }
    }
    if (notification != nullptr)
    {
        notification(context);
    }
}

std::size_t Port::inject(const std::uint8_t *data, std::size_t length) noexcept
{
    hal::Callback notification = nullptr;
    void *context = nullptr;
    std::size_t accepted = 0U;
    {
        const std::lock_guard<std::mutex> lock{mutex_};
        if (data == nullptr)
        {
            return 0U;
        }
        if (!connected_)
        {
            ++statistics_.receive_error_count;
            return 0U;
        }
        while (accepted < length && received_.size() < QUEUE_CAPACITY)
        {
            received_.push_back(data[accepted++]);
        }
        statistics_.received_byte_count += static_cast<std::uint32_t>(length);
        statistics_.dropped_byte_count += static_cast<std::uint32_t>(length - accepted);
        notification = accepted > 0U ? receive_notification_ : nullptr;
        context = receive_context_;
    }
    if (notification != nullptr)
    {
        notification(context);
    }
    return accepted;
}

bool Port::write_pending() const noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    return write_pending_;
}

bool Port::complete_write(bool error) noexcept
{
    hal::Callback notification = nullptr;
    void *context = nullptr;
    {
        const std::lock_guard<std::mutex> lock{mutex_};
        if (!write_pending_)
        {
            return false;
        }
        if (error)
        {
            ++statistics_.transmit_failure_count;
        }
        else
        {
            statistics_.transmitted_byte_count += static_cast<std::uint32_t>(pending_length_);
        }
        write_pending_ = false;
        pending_length_ = 0U;
        notification = write_notification_;
        context = write_context_;
    }
    if (notification != nullptr)
    {
        notification(context);
    }
    return true;
}

std::size_t Port::take_written(std::uint8_t *data, std::size_t capacity) noexcept
{
    const std::lock_guard<std::mutex> lock{mutex_};
    if (data == nullptr)
    {
        return 0U;
    }
    std::size_t count = 0U;
    while (count < capacity && !written_.empty())
    {
        data[count++] = written_.front();
        written_.pop_front();
    }
    return count;
}

} // namespace mock::usb_cdc

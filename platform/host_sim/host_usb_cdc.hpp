#ifndef PLATFORM_HOST_SIM_HOST_USB_CDC_HPP
#define PLATFORM_HOST_SIM_HOST_USB_CDC_HPP

#include "hal/callback.hpp"
#include "hal/usb_cdc.hpp"

#include <cstddef>
#include <cstdint>

namespace host_sim::usb_cdc
{

/**
 * hal::usb_cdc::Port 的宿主实现：用宿主机上的字符设备（通常是 virtual_cdc.py 建出的 PTY 从端）顶替板上的 USB CDC。
 * 设备路径取环境变量 DIESEL_SIM_USB_CDC，缺省 /tmp/diesel_mcu。
 * 设备状态在 host_usb_cdc.cpp 里只有一份：一个进程只建一个对象（组合点建好后注入能力）。
 */
class Port final : public hal::usb_cdc::Port
{
  public:
    constexpr Port() noexcept = default;

    [[nodiscard]] bool is_ready() const noexcept override;
    [[nodiscard]] bool is_connected() const noexcept override;
    [[nodiscard]] std::size_t read(std::uint8_t *data, std::size_t capacity) noexcept override;
    [[nodiscard]] hal::usb_cdc::WriteResult write(const std::uint8_t *data, std::size_t length) noexcept override;
    [[nodiscard]] bool set_receive_notification(hal::Callback callback, void *context) noexcept override;
    [[nodiscard]] bool set_write_notification(hal::Callback callback, void *context) noexcept override;
    [[nodiscard]] hal::usb_cdc::Statistics statistics() const noexcept override;
};

} // namespace host_sim::usb_cdc

#endif // PLATFORM_HOST_SIM_HOST_USB_CDC_HPP

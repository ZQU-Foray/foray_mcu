#ifndef PLATFORM_ST_DM_MC02_BOARD_PERIPHERALS_HPP
#define PLATFORM_ST_DM_MC02_BOARD_PERIPHERALS_HPP

#include "hal/callback.hpp"
#include "hal/can.hpp"
#include "hal/gpio.hpp"
#include "hal/nvs.hpp"
#include "hal/pwm.hpp"
#include "hal/spi.hpp"
#include "hal/uart.hpp"
#include "hal/usb_cdc.hpp"

#include <cstddef>
#include <cstdint>

// DM-MC02 port 的 hal 实现类。这里只有声明，不含厂商类型；成员函数在 port/<外设>.cpp 里实现。
// 对象在 board.hpp 里定义。可见范围与 board.hpp 相同：只给组合根与本板的 port（规则 1）。
// 每个对象只存 port 外设表的下标，收发状态在 port 的表里；port 用 static_assert 核对表长与 board.hpp 的个数。

namespace port::can
{

/** port/can.cpp：总线表 HANDLES 的下标。 */
class Bus final : public hal::can::Bus
{
  public:
    constexpr explicit Bus(std::uint8_t index) noexcept : index_{index} {}

    [[nodiscard]] bool is_ready() const noexcept override;
    [[nodiscard]] bool claim_receiver() noexcept override;
    [[nodiscard]] hal::can::SendResult send(const hal::can::Frame &frame) noexcept override;
    [[nodiscard]] hal::can::ReceiveResult receive(hal::can::Frame &frame) noexcept override;
    [[nodiscard]] bool set_receive_notification(hal::Callback callback, void *context) noexcept override;
    [[nodiscard]] hal::can::Statistics statistics() const noexcept override;

  private:
    std::uint8_t index_;
};

} // namespace port::can

namespace port::gpio
{

/** port/gpio.cpp：引脚表 PINS 的下标。 */
class Pin final : public hal::gpio::Pin
{
  public:
    constexpr explicit Pin(std::uint8_t index) noexcept : index_{index} {}

    [[nodiscard]] hal::gpio::Level read() const noexcept override;
    [[nodiscard]] bool write(hal::gpio::Level level) noexcept override;
    [[nodiscard]] bool toggle() noexcept override;
    [[nodiscard]] bool set_interrupt(hal::Callback callback, void *context) noexcept override;

  private:
    std::uint8_t index_;
};

} // namespace port::gpio

namespace port::pwm
{

/** port/pwm.cpp：通道表 CHANNELS 的下标。 */
class Channel final : public hal::pwm::Channel
{
  public:
    constexpr explicit Channel(std::uint8_t index) noexcept : index_{index} {}

    [[nodiscard]] bool is_ready() const noexcept override;
    [[nodiscard]] hal::pwm::Result set(std::uint32_t frequency_hz, std::uint16_t duty_permille) noexcept override;
    [[nodiscard]] hal::pwm::Result off() noexcept override;

  private:
    std::uint8_t index_;
};

} // namespace port::pwm

namespace port::spi
{

/** port/spi.cpp：设备表 DEVICES 的下标。 */
class Device final : public hal::spi::Device
{
  public:
    constexpr explicit Device(std::uint8_t index) noexcept : index_{index} {}

    [[nodiscard]] bool is_ready() const noexcept override;
    [[nodiscard]] hal::spi::Result
    transmit(const std::uint8_t *data, std::size_t length, hal::os::Microseconds timeout) noexcept override;
    [[nodiscard]] hal::spi::Result transfer(const std::uint8_t *transmit_data,
                                            std::uint8_t *receive_data,
                                            std::size_t length,
                                            hal::os::Microseconds timeout) noexcept override;
    [[nodiscard]] hal::spi::Result start_transmit(const std::uint8_t *data,
                                                  std::size_t length,
                                                  hal::Callback callback,
                                                  void *context) noexcept override;
    [[nodiscard]] hal::spi::Result start_transfer(const std::uint8_t *transmit_data,
                                                  std::uint8_t *receive_data,
                                                  std::size_t length,
                                                  hal::Callback callback,
                                                  void *context) noexcept override;
    [[nodiscard]] hal::spi::Result async_result() const noexcept override;

  private:
    std::uint8_t index_;
};

} // namespace port::spi

namespace port::uart
{

/** port/uart.cpp：端口表 MAPPINGS 的下标。 */
class Port final : public hal::uart::Port
{
  public:
    constexpr explicit Port(std::uint8_t index) noexcept : index_{index} {}

    [[nodiscard]] bool is_ready() const noexcept override;
    [[nodiscard]] std::size_t read(std::uint8_t *data, std::size_t capacity) noexcept override;
    [[nodiscard]] hal::uart::WriteResult write(const std::uint8_t *data, std::size_t length) noexcept override;
    [[nodiscard]] bool set_receive_notification(hal::Callback callback, void *context) noexcept override;
    [[nodiscard]] bool set_write_notification(hal::Callback callback, void *context) noexcept override;
    [[nodiscard]] hal::uart::Statistics statistics() const noexcept override;

  private:
    std::uint8_t index_;
};

} // namespace port::uart

namespace port::usb_cdc
{

/** port/usb_cdc.cpp：只有一个接口，编号 0。 */
class Port final : public hal::usb_cdc::Port
{
  public:
    constexpr explicit Port(std::uint8_t index) noexcept : index_{index} {}

    [[nodiscard]] bool is_ready() const noexcept override;
    [[nodiscard]] bool is_connected() const noexcept override;
    [[nodiscard]] std::size_t read(std::uint8_t *data, std::size_t capacity) noexcept override;
    [[nodiscard]] hal::usb_cdc::WriteResult write(const std::uint8_t *data, std::size_t length) noexcept override;
    [[nodiscard]] bool set_receive_notification(hal::Callback callback, void *context) noexcept override;
    [[nodiscard]] bool set_write_notification(hal::Callback callback, void *context) noexcept override;
    [[nodiscard]] hal::usb_cdc::Statistics statistics() const noexcept override;

  private:
    std::uint8_t index_;
};

} // namespace port::usb_cdc

namespace port::nvs
{

/** port/nvs.cpp：只有一块区，编号 0。 */
class Region final : public hal::nvs::Region
{
  public:
    constexpr explicit Region(std::uint8_t index) noexcept : index_{index} {}

    [[nodiscard]] std::size_t size() const noexcept override;
    [[nodiscard]] std::size_t write_granularity() const noexcept override;
    [[nodiscard]] bool busy() const noexcept override;
    [[nodiscard]] hal::nvs::Result
    read(std::size_t offset, std::uint8_t *data, std::size_t length) const noexcept override;
    [[nodiscard]] hal::nvs::Result
    write(std::size_t offset, const std::uint8_t *data, std::size_t length) noexcept override;
    [[nodiscard]] hal::nvs::Result erase() noexcept override;

  private:
    std::uint8_t index_;
};

/**
 * @brief 外部 Flash（OCTOSPI2）上的一块区；index 是 external_flash.cpp 区表的序号。
 * @note 三个区共用一颗芯片，区表在实现文件里；诊断量是同文件的 port::nvs::g_external_flash。
 */
class ExternalRegion final : public hal::nvs::Region
{
  public:
    constexpr explicit ExternalRegion(std::uint8_t index) noexcept : index_{index} {}

    [[nodiscard]] std::size_t size() const noexcept override;
    [[nodiscard]] std::size_t write_granularity() const noexcept override;
    [[nodiscard]] bool busy() const noexcept override;
    [[nodiscard]] hal::nvs::Result
    read(std::size_t offset, std::uint8_t *data, std::size_t length) const noexcept override;
    [[nodiscard]] hal::nvs::Result
    write(std::size_t offset, const std::uint8_t *data, std::size_t length) noexcept override;
    [[nodiscard]] hal::nvs::Result erase() noexcept override;

  private:
    std::uint8_t index_;
};

} // namespace port::nvs

#endif // PLATFORM_ST_DM_MC02_BOARD_PERIPHERALS_HPP

#ifndef PLATFORM_ST_COMMON_BOARD_STM32_PERIPHERALS_HPP
#define PLATFORM_ST_COMMON_BOARD_STM32_PERIPHERALS_HPP

#include "hal/callback.hpp"
#include "hal/can.hpp"
#include "hal/gpio.hpp"
#include "hal/pwm.hpp"
#include "hal/spi.hpp"
#include "hal/uart.hpp"

#include <cstddef>
#include <cstdint>

// ST 各板共用的 hal 实现类。这里只有声明，不含厂商类型；成员函数由各板的 port 实现，
// 一个固件里只有一份。对象在各板的 board.hpp 里定义，可见范围与 board.hpp 相同（规则 1）。
// 每个对象只存 port 外设表的下标，收发状态在 port 的表里；port 用 static_assert 核对表长与 board.hpp 的个数。

namespace port::can
{

/** CAN 总线，下标是 port 总线表的序号。 */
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

/** GPIO 引脚，下标是 port 引脚表的序号。 */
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

/** PWM 通道，下标是 port 通道表的序号。 */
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

/** SPI 设备，下标是 port 设备表的序号。 */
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

/** UART 端口，下标是 port 端口表的序号。 */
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

#endif // PLATFORM_ST_COMMON_BOARD_STM32_PERIPHERALS_HPP

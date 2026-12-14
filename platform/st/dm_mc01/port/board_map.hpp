#ifndef PLATFORM_ST_DM_MC01_PORT_BOARD_MAP_HPP
#define PLATFORM_ST_DM_MC01_PORT_BOARD_MAP_HPP

#include "board.hpp"
#include "map_types.hpp"
#include "stm32c5xx_ll_dbgmcu.h" // HAL 的 DBGMCU 模块没有启用，用 LL

#include <array>

// DM-MC01 的外设映射表，给 platform/st/common/port/hal2 的共用实现用。顺序与 board.hpp 一致。

namespace port::map
{

inline constexpr std::array CAN_BUSES{
    CanBus{mx_fdcan1_gethandle}, // CAN_1
    CanBus{mx_fdcan2_gethandle}, // CAN_2
};
static_assert(CAN_BUSES.size() == board::CAN_COUNT, "表长必须与 board.hpp 一致");

// SPI 片选归 SPI_DEVICES 管，不在这里
inline constexpr std::array GPIO_PINS{
    GpioPin{OUT_5V_EN_PIN_PORT, OUT_5V_EN_PIN_PIN, true, nullptr},   // POWER_5V
    GpioPin{HEAT_5V_EN_PIN_PORT, HEAT_5V_EN_PIN_PIN, true, nullptr}, // POWER_HEATER
    GpioPin{BMI088_ACCEL_INT_PIN_PORT, BMI088_ACCEL_INT_PIN_PIN, false, mx_gpio_default_exti2_gethandle},
    GpioPin{BMI088_GYRO_INT_PIN_PORT, BMI088_GYRO_INT_PIN_PIN, false, mx_gpio_default_exti3_gethandle},
    GpioPin{USER_KEY_PIN_PORT, USER_KEY_PIN_PIN, false, mx_gpio_default_exti15_gethandle},
    GpioPin{USER_LED_PIN_PORT, USER_LED_PIN_PIN, true, nullptr},
};
static_assert(GPIO_PINS.size() == board::GPIO_COUNT, "表长必须与 board.hpp 一致");

inline constexpr std::array PWM_CHANNELS{
    PwmChannel{mx_tim3_gethandle, HAL_TIM_CHANNEL_3, HAL_TIM_OC_COMPARE_UNIT_3}, // PWM_BUZZER
    PwmChannel{mx_tim2_gethandle, HAL_TIM_CHANNEL_3, HAL_TIM_OC_COMPARE_UNIT_3}, // PWM_IMU_HEATER
};
static_assert(PWM_CHANNELS.size() == board::PWM_COUNT, "表长必须与 board.hpp 一致");

inline constexpr std::array SPI_BUSES{
    SpiBus{mx_spi2_gethandle, true},
};

inline constexpr std::array SPI_DEVICES{
    SpiDevice{0U, SPI2_CS0_PIN_PORT, SPI2_CS0_PIN_PIN}, // SPI_IMU_ACCEL
    SpiDevice{0U, SPI2_CS1_PIN_PORT, SPI2_CS1_PIN_PIN}, // SPI_IMU_GYRO
};
static_assert(SPI_DEVICES.size() == board::SPI_COUNT, "表长必须与 board.hpp 一致");

inline constexpr std::array UART_PORTS{
    UartPort{mx_uart7_uart_gethandle, false}, // UART_SBUS：只接了 RX
    UartPort{mx_usart2_uart_gethandle, true}, // UART_RS485_1
    UartPort{mx_uart5_uart_gethandle, true},  // UART_RS485_2
    UartPort{mx_usart1_uart_gethandle, true}, // UART_1
    UartPort{mx_usart3_uart_gethandle, true}, // UART_3
};
static_assert(UART_PORTS.size() == board::UART_COUNT, "表长必须与 board.hpp 一致");

// ---- 时基：TIM5（32 位，144 MHz / 144 = 1 MHz） ----
inline TIM_TypeDef *time_base() noexcept
{
    return TIM5;
}

inline hal_tim_handle_t *time_base_handle() noexcept
{
    return mx_tim5_gethandle();
}

inline void freeze_time_base() noexcept
{
    LL_DBGMCU_APB1_GRP1_FreezePeriph(LL_DBGMCU_TIM5_STOP);
}

} // namespace port::map

#endif // PLATFORM_ST_DM_MC01_PORT_BOARD_MAP_HPP

#ifndef PLATFORM_ST_DM_MC01_BOARD_BOARD_HPP
#define PLATFORM_ST_DM_MC01_BOARD_BOARD_HPP

#include "stm32_peripherals.hpp"

#include <cstdint>

// DM-MC01 V2（STM32C593）的物理资源：hal 接口的实现对象、各类外设的个数与能力常量。
// 只给组合根（config/assembly）与本板的 port 用（规则 1）。对象只存映射表的下标，constexpr 构造，
// 常量初始化、没有全局构造；映射表在 port/board_map.hpp，用 static_assert 核对表长与这里的个数。

namespace board
{

// ---- CAN：FDCAN1、FDCAN2，Classic CAN 1 Mbps ----
inline port::can::Bus CAN_1{0U};
inline port::can::Bus CAN_2{1U};
inline constexpr std::uint8_t CAN_COUNT{2U};

// ---- GPIO ----
// 对外 5 V 输出（PC14）：高电平打开。CAN 收发器也由它供电，port 的入口在 boot_init() 之前打开，关掉后 CAN 不通。
// BMI088 加热电源（PC15）：高电平打开，上电为关。
inline port::gpio::Pin POWER_5V{0U};
inline port::gpio::Pin POWER_HEATER{1U};
// BMI088 的数据就绪：输入，上升沿外部中断（set_interrupt 可用）。
inline port::gpio::Pin IMU_ACCEL_INTERRUPT{2U};
inline port::gpio::Pin IMU_GYRO_INTERRUPT{3U};
// 用户按键（PA15）：按下为低电平，两个沿都触发外部中断。
inline port::gpio::Pin USER_KEY{4U};
// 用户灯（PC0）：低电平点亮。
inline port::gpio::Pin USER_LED{5U};
inline constexpr std::uint8_t GPIO_COUNT{6U};

// ---- PWM：计数频率 1 MHz，周期 2–65536 个计数，可设频率约 16 Hz–500 kHz ----
inline port::pwm::Channel PWM_BUZZER{0U};     // 板载蜂鸣器（TIM3 CH3）
inline port::pwm::Channel PWM_IMU_HEATER{1U}; // BMI088 加热电阻（TIM2 CH3），还要打开 POWER_HEATER 才会加热
inline constexpr std::uint8_t PWM_COUNT{2U};
inline constexpr std::uint32_t PWM_MIN_FREQUENCY_HZ{16U};
inline constexpr std::uint32_t PWM_MAX_FREQUENCY_HZ{500000U};

// ---- SPI：设备 = 总线 + 片选 ----
// SPI2 上外接的 BMI088（9 Mbps），加速度计与陀螺仪各有片选，共用总线；支持全双工。
inline port::spi::Device SPI_IMU_ACCEL{0U};
inline port::spi::Device SPI_IMU_GYRO{1U};
inline constexpr std::uint8_t SPI_COUNT{2U};
// 可选能力：全部设备都支持 DMA 异步事务，单次最多 hal::spi::MAX_ASYNC_LENGTH 字节。
inline constexpr bool SPI_ASYNC{true};

// ---- UART：波特率与帧格式由 CubeMX2 配置 ----
// UART7：SBUS 接口（100 kbps、8E2），只接了 RX，write() 返回 UNSUPPORTED。
inline port::uart::Port UART_SBUS{0U};
// USART2、UART5：两路 RS485，1 Mbps 8N1（与 DM-MC02 的板间链路相同），方向由 DE 硬件切换。半双工：同一对线上两端不能同时发。
inline port::uart::Port UART_RS485_1{1U};
inline port::uart::Port UART_RS485_2{2U};
// USART1、USART3：115200 bps 8N1，收发都可用。
inline port::uart::Port UART_1{3U};
inline port::uart::Port UART_3{4U};
inline constexpr std::uint8_t UART_COUNT{5U};

} // namespace board

#endif // PLATFORM_ST_DM_MC01_BOARD_BOARD_HPP

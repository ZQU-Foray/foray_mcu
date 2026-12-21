#ifndef PLATFORM_ST_DM_MC02_BOARD_BOARD_HPP
#define PLATFORM_ST_DM_MC02_BOARD_BOARD_HPP

#include "hal/can.hpp"
#include "hal/gpio.hpp"
#include "hal/nvs.hpp"
#include "hal/pwm.hpp"
#include "hal/spi.hpp"
#include "hal/uart.hpp"
#include "hal/usb_cdc.hpp"
#include "peripherals.hpp"

#include <cstdint>

// DM-MC02（STM32H723）的物理资源：hal 接口的实现对象、各类外设的个数与能力常量。
// 只给组合根（config/assembly）与本板的 port 用：驱动与能力只认构造时或 Config 里传进来的 hal 接口，
// 不知道这些名字（规则 1）。对象只存 port 外设表的下标（实现类见 peripherals.hpp），constexpr 构造，
// 常量初始化、没有全局构造；port 用 static_assert 核对表长与这里的个数。

namespace board
{

// ---- CAN（port/can.cpp）：FDCAN1–3，Classic CAN 1 Mbps（CubeMX 配置）----
inline port::can::Bus CAN_1{0U};
inline port::can::Bus CAN_2{1U};
inline port::can::Bus CAN_3{2U};
inline constexpr std::uint8_t CAN_COUNT{3U};

// ---- GPIO（port/gpio.cpp）----
// 电源输出：高电平打开，上电为关。
inline port::gpio::Pin POWER_24V_0{0U};
inline port::gpio::Pin POWER_24V_1{1U};
inline port::gpio::Pin POWER_5V{2U};
// BMI088 的数据就绪：输入，上升沿外部中断（set_interrupt 可用）。
inline port::gpio::Pin IMU_ACCEL_INTERRUPT{3U};
inline port::gpio::Pin IMU_GYRO_INTERRUPT{4U};
// 板上的用户按键：输入，没有外部中断。
inline port::gpio::Pin USER_KEY{5U};
inline constexpr std::uint8_t GPIO_COUNT{6U};

// ---- PWM（port/pwm.cpp）----
// 计数频率 1 MHz，周期 2–65536 个计数：可设频率约 16 Hz–500 kHz。
inline port::pwm::Channel PWM_BUZZER{0U};     // 板载蜂鸣器（TIM12 CH2）
inline port::pwm::Channel PWM_IMU_HEATER{1U}; // BMI088 加热电阻（TIM3 CH4）
inline constexpr std::uint8_t PWM_COUNT{2U};
inline constexpr std::uint32_t PWM_MIN_FREQUENCY_HZ{16U};
inline constexpr std::uint32_t PWM_MAX_FREQUENCY_HZ{500000U};

// ---- SPI（port/spi.cpp）：设备 = 总线 + 片选 ----
// SPI2 上的板载 BMI088，加速度计与陀螺仪各有片选，共用总线；支持全双工。
inline port::spi::Device SPI_IMU_ACCEL{0U};
inline port::spi::Device SPI_IMU_GYRO{1U};
// SPI6 只接了 MOSI，用来产生板载 WS2812 的波形：只能发送（transfer 返回 UNSUPPORTED）。
inline port::spi::Device SPI_LED{2U};
inline constexpr std::uint8_t SPI_COUNT{3U};
// 可选能力：全部设备都支持 DMA 异步事务（start_transmit、start_transfer），单次最多 hal::spi::MAX_ASYNC_LENGTH 字节。
inline constexpr bool SPI_ASYNC{true};

// ---- UART（port/uart.cpp）：波特率与帧格式由 CubeMX 配置 ----
// UART5：板上的 SBUS 接口（100 kbps、8E2 + 硬件反相），只接了 RX，write() 返回 UNSUPPORTED。
inline port::uart::Port UART_SBUS{0U};
// USART10：115200 bps 8N1，收发都可用。
inline port::uart::Port UART_10{1U};
// USART1：115200 bps 8N1，收发都可用（电流计分电板）。
inline port::uart::Port UART_METER{2U};
// USART2（PD5 TX、PD6 RX、PD4 DE）：板上的 RS485，1 Mbps 8N1，收发器的方向由 USART 的 DE 硬件切换
// （发送时高）。半双工：同一对线上两端不能同时发。板间链路用。
inline port::uart::Port UART_LINK{3U};
// USART3（PD8 TX、PD9 RX、PB14 DE）：第二路 RS485，1 Mbps 8N1，收发器方向由 USART 的 DE 硬件切换。
// 外挂陀螺仪链路 v1 只接收。
inline port::uart::Port UART_IMU_LINK{4U};
inline constexpr std::uint8_t UART_COUNT{5U};

// ---- 非易失存储（port/external_flash.cpp）：OCTOSPI2 上的 8 MB 芯片，区表在实现文件里 ----
// 内部 Flash 只放程序，不再存数据。烧录不碰外部 Flash，重刷固件不清记录；整区擦除只在启动期做。
// NVS_BIAS：0x000000 起 128 KB，零偏-温度记录（estimate::BiasStore）。
// NVS_PARAM：0x020000 起 128 KB，参数快照（param::Registry）。
// NVS_TEST：0x7F0000 起 64 KB，bringup 自检专用，每次上电擦除。
inline port::nvs::ExternalRegion NVS_BIAS{0U};
inline port::nvs::ExternalRegion NVS_PARAM{1U};
inline port::nvs::ExternalRegion NVS_TEST{2U};

// ---- USB CDC（port/usb_cdc.cpp）：USB OTG HS 接口上的虚拟串口 ----
// 生成区在内核启动后的默认任务里初始化 USB（MX_USB_DEVICE_Init → UsbCdcPort_Init），之前 is_ready() 为 false。
inline port::usb_cdc::Port USB_CDC{0U};
inline constexpr std::uint8_t USB_CDC_COUNT{1U};

} // namespace board

#endif // PLATFORM_ST_DM_MC02_BOARD_BOARD_HPP

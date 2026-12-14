#ifndef PLATFORM_ST_COMMON_PORT_HAL2_MAP_TYPES_HPP
#define PLATFORM_ST_COMMON_PORT_HAL2_MAP_TYPES_HPP

#include "mx_hal_def.h" // CubeMX2 生成：带进 HAL2 的全部头

#include <cstddef>
#include <cstdint>

// HAL2 共用实现的映射表条目。各板在自己的 port/board_map.hpp 里填表（命名空间 port::map）：
//   CAN_BUSES、GPIO_PINS、PWM_CHANNELS、SPI_BUSES、SPI_DEVICES、UART_PORTS，
//   以及时基的 time_base()、time_base_handle()、freeze_time_base()。
// 表的下标就是 board.hpp 里对象的编号。HAL2 的句柄是生成文件里的静态变量，只能经 mx_*_gethandle() 拿到，
// 所以表里存取句柄的函数。

namespace port::map
{

struct CanBus
{
    hal_fdcan_handle_t *(*handle)();
};

struct GpioPin
{
    hal_gpio_t port;
    std::uint32_t mask; // HAL_GPIO_PIN_x
    bool output;
    hal_exti_handle_t *(*interrupt)(); // 为空：没有外部中断
};

// 每个通道独占一个定时器：设频率会改整个定时器的周期
struct PwmChannel
{
    hal_tim_handle_t *(*timer)();
    hal_tim_channel_t channel;
    hal_tim_oc_compare_unit_t compare_unit;
};

struct SpiBus
{
    hal_spi_handle_t *(*handle)();
    bool receive; // 有接收 DMA；没有的总线只能发送
};

struct SpiDevice
{
    std::size_t bus; // SPI_BUSES 的下标
    hal_gpio_t chip_select_port;
    std::uint32_t chip_select_mask; // 低电平选中
};

struct UartPort
{
    hal_uart_handle_t *(*handle)();
    bool transmit; // 接了 TX
};

} // namespace port::map

#endif // PLATFORM_ST_COMMON_PORT_HAL2_MAP_TYPES_HPP

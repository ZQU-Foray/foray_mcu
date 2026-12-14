// hal::init() 的 HAL2 共用实现：先启动时基，再逐个启动外设。
// 生成的 mx_system_init() 已经配置好时钟、外设与 DMA，这里只做 port 自己的检查与启动。
#include "hal/init.hpp"

#include "port.hpp"

namespace hal
{

bool init() noexcept
{
    return port::start_clock() && port::init_pwm() && port::init_can() && port::init_spi() && port::init_uart();
}

} // namespace hal

# DM-MC01 板的平台层：
#   mx_generated_<板>  CubeMX2 生成物（外设初始化、HAL2 驱动、启动文件）                 OBJECT
#   rtos_<板>          FreeRTOS 内核与 Cortex-M33 移植层                                OBJECT
#   port_<板>          hal 与 hal/os 契约的 HAL2 共用实现 + 本板的映射表、入口、RTOS 接入  OBJECT
#   board_<板>         board.hpp（外设对象与能力常量）、生成的链接脚本与主栈的 overlay    OBJECT
#   os_freertos_<板>   RTOS 头文件与配置，只给 os_freertos_impl_<板>                    INTERFACE
# 生成工程不带 RTOS：内核在 platform/os/third_party/freertos，配置在 port/rtos/FreeRTOSConfig.h。
#
# port 与 board 必须是 OBJECT 库（覆盖 HAL 弱符号的回调在静态库里会被静默丢弃）。
# 生成区（cubemx/）冻结，只能重新导出；导出工程自己的 CMake 文件根工程不用，重新导出后可对照它更新下面的清单。
set(cubemx_dir "${CMAKE_CURRENT_SOURCE_DIR}/cubemx")
set(common_dir "${PROJECT_SOURCE_DIR}/platform/st/common") # ST 各板共用：实现类的声明、HAL2 的外设实现
set(device_dir "${cubemx_dir}/user_modifiable/Device/STM32C593RET6")
set(hal_driver_dir "${cubemx_dir}/stm32c5xx_drivers/hal")

# ---- mx_generated：生成的初始化代码 + HAL2 驱动 + 启动文件 ----
# 导出的 main.c 没有 USER CODE 区，不编译，入口在 port/main.cpp。
add_library(mx_generated_${BOARD_ID} OBJECT
    "${cubemx_dir}/generated/hal/mx_adc1.c"
    "${cubemx_dir}/generated/hal/mx_adc2.c"
    "${cubemx_dir}/generated/hal/mx_cortex_debug.c"
    "${cubemx_dir}/generated/hal/mx_cortex_mpu.c"
    "${cubemx_dir}/generated/hal/mx_cortex_nvic.c"
    "${cubemx_dir}/generated/hal/mx_fdcan1.c"
    "${cubemx_dir}/generated/hal/mx_fdcan2.c"
    "${cubemx_dir}/generated/hal/mx_gpio_default.c"
    "${cubemx_dir}/generated/hal/mx_icache.c"
    "${cubemx_dir}/generated/hal/mx_rcc.c"
    "${cubemx_dir}/generated/hal/mx_spi1.c"
    "${cubemx_dir}/generated/hal/mx_spi2.c"
    "${cubemx_dir}/generated/hal/mx_system.c"
    "${cubemx_dir}/generated/hal/mx_tim2.c"
    "${cubemx_dir}/generated/hal/mx_tim3.c"
    "${cubemx_dir}/generated/hal/mx_tim5.c"
    "${cubemx_dir}/generated/hal/mx_tim8.c"
    "${cubemx_dir}/generated/hal/mx_uart5.c"
    "${cubemx_dir}/generated/hal/mx_uart7.c"
    "${cubemx_dir}/generated/hal/mx_usart1.c"
    "${cubemx_dir}/generated/hal/mx_usart2.c"
    "${cubemx_dir}/generated/hal/mx_usart3.c"
    "${cubemx_dir}/generated/hal/mx_usb_drd_fs.c"
    "${hal_driver_dir}/stm32c5xx_hal.c"
    "${hal_driver_dir}/stm32c5xx_hal_adc.c"
    "${hal_driver_dir}/stm32c5xx_hal_cortex.c"
    "${hal_driver_dir}/stm32c5xx_hal_dma.c"
    "${hal_driver_dir}/stm32c5xx_hal_exti.c"
    "${hal_driver_dir}/stm32c5xx_hal_fdcan.c"
    "${hal_driver_dir}/stm32c5xx_hal_flash_itf.c"
    "${hal_driver_dir}/stm32c5xx_hal_gpio.c"
    "${hal_driver_dir}/stm32c5xx_hal_icache.c"
    "${hal_driver_dir}/stm32c5xx_hal_pcd.c"
    "${hal_driver_dir}/stm32c5xx_hal_pwr.c"
    "${hal_driver_dir}/stm32c5xx_hal_q.c"
    "${hal_driver_dir}/stm32c5xx_hal_rcc.c"
    "${hal_driver_dir}/stm32c5xx_hal_spi.c"
    "${hal_driver_dir}/stm32c5xx_hal_tim.c"
    "${hal_driver_dir}/stm32c5xx_hal_uart.c"
    "${hal_driver_dir}/stm32c5xx_usb_drd_core.c"
    "${device_dir}/startup_stm32c593xx.c"
    "${device_dir}/system_stm32c5xx.c"
    "${cubemx_dir}/utilities/syscalls/syscalls.c"
    "${cubemx_dir}/utilities/syscalls/sysmem.c")
# USE_EXTERNAL_ENV 来自生成的 Pre_Include_Global.h（导出工程用 -include 带进去，里面只有这一个宏）：
# 外部晶振频率等由 stm32_external_env.h 给出。
target_compile_definitions(mx_generated_${BOARD_ID} PUBLIC STM32C593xx _RTE_ USE_EXTERNAL_ENV)
# SYSTEM：厂商头里的告警不算在 port 的 -Werror 里
target_include_directories(mx_generated_${BOARD_ID} SYSTEM PUBLIC
    "${cubemx_dir}/arch/cmsis/CMSIS/Core/Include"
    "${cubemx_dir}/generated/hal"
    "${cubemx_dir}/stm32c5xx_dfp/Include"
    "${cubemx_dir}/stm32c5xx_drivers/hal"
    "${cubemx_dir}/stm32c5xx_drivers/ll"
    # 生成的 RTE_Components.h，Debug 与 Release 两份内容相同
    "${cubemx_dir}/user_modifiable/_debug_GCC_STM32C593RET6")
target_link_libraries(mx_generated_${BOARD_ID} INTERFACE m)

# ---- rtos：FreeRTOS 内核与 Cortex-M33（无 TrustZone）移植层 ----
# 裸机固件也编译它，但内核不启动，与 DM-MC02 相同。
set(freertos_dir "${PROJECT_SOURCE_DIR}/platform/os/third_party/freertos")
set(freertos_port_dir "${freertos_dir}/portable/GCC/ARM_CM33_NTZ/non_secure")
set(freertos_include_dirs
    "${CMAKE_CURRENT_SOURCE_DIR}/port/rtos" # FreeRTOSConfig.h
    "${freertos_dir}/include"
    "${freertos_port_dir}")
add_library(rtos_${BOARD_ID} OBJECT
    "${freertos_dir}/list.c"
    "${freertos_dir}/queue.c"
    "${freertos_dir}/tasks.c"
    "${freertos_dir}/timers.c"
    "${freertos_port_dir}/port.c"
    "${freertos_port_dir}/portasm.c")
# SysTick 由生成的 SysTick_Handler 处理，再经 HAL 回调推进内核（port/rtos/rtos.cpp）；移植层自己的那一个改名，避免重复定义
target_compile_definitions(rtos_${BOARD_ID} PRIVATE SysTick_Handler=unused_freertos_systick_handler)
target_include_directories(rtos_${BOARD_ID} SYSTEM PUBLIC ${freertos_include_dirs})

add_library(os_freertos_${BOARD_ID} INTERFACE)
target_include_directories(os_freertos_${BOARD_ID} SYSTEM INTERFACE ${freertos_include_dirs})

# ---- port：hal 与 hal/os 契约的 HAL2 共用实现，按本板的 port/board_map.hpp 编译 ----
# 覆盖 HAL 弱符号的回调写在对应外设的 .cpp 里（规则 16）。
add_library(port_${BOARD_ID} OBJECT
    port/board_map.hpp
    port/main.cpp
    port/rtos/FreeRTOSConfig.h
    port/rtos/rtos.cpp
    port/rtos/rtos.hpp
    "${common_dir}/port/notifier.hpp"
    "${common_dir}/port/hal2/can.cpp"
    "${common_dir}/port/hal2/clock.cpp"
    "${common_dir}/port/hal2/critical_section.cpp"
    "${common_dir}/port/hal2/gpio.cpp"
    "${common_dir}/port/hal2/hal_init.cpp"
    "${common_dir}/port/hal2/map_types.hpp"
    "${common_dir}/port/hal2/port.hpp"
    "${common_dir}/port/hal2/pwm.cpp"
    "${common_dir}/port/hal2/spi.cpp"
    "${common_dir}/port/hal2/uart.cpp")
enable_strict_warnings(port_${BOARD_ID})
target_include_directories(port_${BOARD_ID} PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/port"
    "${common_dir}/port"
    "${common_dir}/port/hal2"
    "${PROJECT_SOURCE_DIR}/platform/os") # OS 实现的板级钩子 os_port.hpp
# boot：main() 与默认任务调用启动入口
target_link_libraries(port_${BOARD_ID} PRIVATE boot hal hal_os utils_concurrency board_${BOARD_ID})
link_object_library(port_${BOARD_ID} mx_generated_${BOARD_ID} rtos_${BOARD_ID})

# ---- board：board.hpp、实现类的声明、生成的链接脚本（冻结）与主栈的 overlay ----
# include 路径只开到 board/，看不到 port/（规则 1）。两个 -T 必须在同一次调用里给，保证生成脚本在前。
set(linker_script "${device_dir}/stm32c593xe_flash.ld")
set(linker_overlay "${CMAKE_CURRENT_SOURCE_DIR}/board/overlay.ld")
add_library(board_${BOARD_ID} OBJECT "${linker_script}" "${linker_overlay}" board/board.hpp
    "${common_dir}/board/stm32_peripherals.hpp")
set_target_properties(board_${BOARD_ID} PROPERTIES LINKER_LANGUAGE C)
target_include_directories(board_${BOARD_ID} INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/board" "${common_dir}/board")
target_link_libraries(board_${BOARD_ID} INTERFACE hal)
target_link_options(board_${BOARD_ID} INTERFACE "-T${linker_script}" "-T${linker_overlay}")
set_property(TARGET board_${BOARD_ID} APPEND PROPERTY INTERFACE_LINK_DEPENDS
    "${linker_script}" "${linker_overlay}")

# ---- OS 契约的 FreeRTOS 实现：用本板的 FreeRTOS 头与配置（os_freertos_<板>） ----
add_os_freertos(${BOARD_ID})

# Cortex-M33（STM32C5，只有单精度 FPU fpv5-sp-d16，double 走软件库）。板卡在 board.cmake 中声明 BOARD_CPU，配置时与 TOOLCHAIN_CPU 核对。
set(TOOLCHAIN_CPU cortex-m33)
set(TOOLCHAIN_CPU_FLAGS "-mcpu=cortex-m33 -mfpu=fpv5-sp-d16 -mfloat-abi=hard -mthumb")
include("${CMAKE_CURRENT_LIST_DIR}/arm-gcc-common.cmake")

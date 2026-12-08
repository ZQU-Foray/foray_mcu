# 板卡描述（纯数据），在根 CMakeLists.txt 中先于各层加载：其他层的 target 名要用 BOARD_ID。
# DM-MC01 V2：STM32C593RET6，Cortex-M33 144 MHz，单精度 FPU，512 KB Flash、256 KB RAM。

# 板标识：用作 target 名后缀（port_dm_mc01 等）。
set(BOARD_ID dm_mc01)

# 必须与工具链一致（cmake/toolchains/arm-gcc-cortex-m33.cmake 的 TOOLCHAIN_CPU）。
set(BOARD_CPU cortex-m33)

# 这块板支持的 OS 实现。profile 用 OS 选一个，不写时用 freertos。
set(BOARD_OS freertos baremetal)

# 烧录：OpenOCD 0.12.0 没有 STM32C5 的配置，不生成 flash target；用 pyOCD，见 tool/flash/README.md。

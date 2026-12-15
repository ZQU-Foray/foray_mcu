# DM-MC01 V2（STM32C593RET6）

Cortex-M33 144 MHz（PSI，由板上 8 MHz 晶振锁定，CAN 也用它），单精度 FPU，512 KB Flash、256 KB RAM，没有 D-cache。profile：`bringup_dm_mc01`（FreeRTOS）、`bringup_baremetal_dm_mc01`（裸机），见 Decision-20261208-01、-02；哨兵底盘 `sentry_chassis_dm_mc01`（Decision-20261214-02）。

上板用 Release：Debug（-O0）下哨兵底盘固件 CPU 满载、任务错过周期，Release 空闲约 63%（负责人 2026-12-15 定，记录在 plan.md）。

BMI088 是外接的，没接时 IMU 检查没有数据，其余功能不受影响。

CAN 收发器由对外 5 V（PC14，`board::POWER_5V`）供电：`port/main.cpp` 在 `boot_init()` 之前打开它并等 20 ms，运行中关掉 CAN 就不通。

- `board/`：`board.hpp`（外设对象）、`overlay.ld`（16 KB 主栈）。
- `port/`：`board_map.hpp`（外设映射表）、`main.cpp`（入口）、`rtos/`（FreeRTOS 的配置与接入，内核在 `platform/os/third_party/freertos`）。外设实现在 `platform/st/common/port/hal2`。
- `cubemx/`：CubeMX2 1.2.0 的导出物与 `mc01_cpp.ioc2`，HAL 驱动包 2.1.0，不手改。

## 构建与烧录

```sh
cmake --preset arm-m33-debug && cmake --build --preset arm-m33-debug
```

烧录见 [tool/flash/README.md](../../../tool/flash/README.md)。

## 重新导出

1. 用 CubeMX2 打开 `cubemx/mc01_cpp.ioc2`，改完后导出到空目录（CMake 工程、GCC）。驱动包保持 2.1.0：2.2.0 生成不出 RS485 的 DE 引脚。
2. 把导出物拷回 `cubemx/`，只留下面这些：
   - `main.c`、`main.h`（不编译，留作对照）、`generated/`、`user_modifiable/`；
   - `utilities/syscalls/` 的两个 `.c`；
   - `arch/cmsis/CMSIS/Core/Include/`：`cmsis_compiler.h`、`cmsis_gcc.h`、`cmsis_clang.h`、`cmsis_version.h`、`core_cm33.h`，`m-profile/` 下的 `cmsis_gcc_m.h`、`cmsis_clang_m.h`、`armv8m_mpu.h`；
   - `stm32c5xx_dfp/Include/`：`stm32c5xx.h`、`stm32c593xx.h`、`system_stm32c5xx.h`；
   - `stm32c5xx_drivers/`：`hal/*.h`、`ll/*.h` 与 `CMakeLists.txt` 里列出的 `.c`；
   - 各目录的 `LICENSE.md`。
3. 启用了新外设时，把新的 `.c` 加进 `CMakeLists.txt`。
4. 外设中断都要在抢占优先级 5：临界区按这条线屏蔽。

# 第三方 OS 源码

`freertos/`：FreeRTOS V10.6.2，MIT 许可。从 STM32Cube H7 固件包 1.13.0 的 `Middlewares/Third_Party/FreeRTOS/Source` 原样拷来，不改；只取用到的 `.c`、头文件与 `ARM_CM33_NTZ` 移植层。

给生成工程不带内核的板用（现在是 DM-MC01），由板级 CMake 编译。DM-MC02 用它生成区里的同版本内核。

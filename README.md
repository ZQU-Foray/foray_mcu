# Foray MCU（foray_mcu）

> **下位机（MCU）固件** · owner 角色：电控组
> `layer: MCU` —— **不在 L1–L5 分层内**，位于 L2 下行 HAL **之下**

## 1. 本仓是什么

RoboMaster 多兵种、多开发板的 MCU 下位机固件。

- 目标平台：STM32H723（DM-MC02）、STM32C593（DM-MC01）、TI 等；`src/` + `platform/` 作为可复用框架，另供 MSPM0 等小项目（裸机）使用。

## 2. 项目结构

| 目录 | 职责 | 目标依赖方向 |
|---|---|---|
| `app/` | 业务能力：imu / chassis / gimbal / remote / launch / pc_link …，**每个能力一个 target**，只提供 init/step、零 RTOS；`topics/` 集中定义产品的全部 topic | → `src/`；能力之间只经 topic；**禁止**依赖 `platform/` 与 `config/` |
| `config/` | `profiles/<兵种>_<板>/`：选板、选能力、选 OS（`profile.cmake`）与 constexpr 参数（`params.hpp`）；`assembly/`：组合根（构造对象、注入参数、任务表、启动入口） | `assembly` → `profile` + `app` + `platform/<板>/board`；只有固件链接 assembly |
| `platform/` | 厂商 / 板两级：`<厂商>/<板>/{cubemx,port,board}`（如 `st/dm_mc02`）；`os/` 是 OS 契约的 FreeRTOS 与裸机实现；`mock/` 供宿主测试 | → `src/hal` 契约（用 C++ 实现）；**禁止**依赖 app/config；**禁止**把 HAL/CMSIS/FreeRTOS 类型放进公共头 |
| `src/` | 通用框架：`hal`（硬件契约：每类外设一个抽象接口类，加上 `os`）、`boot`、`utils`（无领域含义的基础件）、`middleware`（系统服务：topic 发布/订阅机制、任务运行器 scheduler 等）、`lib`（领域算法）、`driver`（设备与设备协议）、`third_party` | 层内依赖见架构 v2 §2.3；**禁止**依赖 platform/app/config/RTOS/HAL；必须能独立构建、能裸机构建 |
| `test/` | 宿主单元/集成测试（ctest），链接 `platform/mock`；**必须入库** | → 被测 target + `platform/mock`；**不进固件链接图** |
| `tool/` | 烧录、调试、数据回放、代码生成、CI 脚本 | 无构建期依赖；不得再被 `.gitignore` 排除 |
| `docs/` | 架构、评审、迁移、决策与证据链 | — |

**语言**：主语言 C++17（`-fno-rtti -fno-exceptions -fno-threadsafe-statics`，无堆分配）；C 只用于外部强制的接缝：CubeMX 生成区调用的启动入口、覆盖 HAL 弱符号的回调、生成区里的中断入口（架构 v2 §9.3）。命名按 ROS 2 C++ 风格，格式按组织规则（4 空格、LF、UTF-8），分别由根目录 `.clang-tidy` 与 `.clang-format` 执行（评审报告 §5.12）。

## 3. 构建

需要 CMake ≥ 3.22、Ninja；固件需要 Arm GNU 工具链（与基线一致的版本是 xPack GCC 15.2.1），宿主测试需要 GCC 或 Clang。

```bash
export ARM_GCC_ROOT=<Arm GNU 工具链根目录>        # 或把 arm-none-eabi-gcc 加入 PATH
cmake --preset arm-debug   && cmake --build --preset arm-debug     # build/arm-debug/firmware_bringup_dm_mc02.{elf,bin,hex,map}
cmake --preset arm-release && cmake --build --preset arm-release
cmake --build --preset arm-debug --target flash                    # OpenOCD + CMSIS-DAP 烧录（会覆盖芯片固件）
cmake --preset arm-m33-debug && cmake --build --preset arm-m33-debug # DM-MC01（STM32C593）的 bringup；烧录见 tool/flash/README.md
cmake --preset host-tests  && cmake --build --preset host-tests && ctest --preset host-tests
cmake --preset framework   && cmake --build --preset framework     # 框架独立构建（不含产品）；framework-m0plus 为 Cortex-M0+ 构建
```

- 固件构建唯一的开关是 `-DPROFILE=<名称>`（preset 中为 `bringup_dm_mc02`，框架验证 × DM-MC02；a2cfd16 基线固件 `baseline` 只能从 tag `archive/pre-rebuild` 构建）；板卡由 profile 声明，工具链在 `cmake/toolchains/`。本机路径（工具链、Windows 上的宿主编译器）写在 `CMakeUserPresets.json`，不入库。
- 不用 preset 时：`cmake -S . -B build/<目录> --toolchain cmake/toolchains/<工具链>.cmake -DPROFILE=<名称>`。
- 两个产品节点：云台 `infantry_gimbal_dm_mc02`（IMU + 链路 + 遥控 + 仲裁 + 云台）与底盘 `infantry_chassis_dm_mc02`（4 轮 + 4 舵底盘、IMU、裁判系统、电流计、板间链路）。例如云台：`cmake --preset arm-release -B build/arm-release-gimbal -DPROFILE=infantry_gimbal_dm_mc02`，再 `cmake --build build/arm-release-gimbal`；底盘把 `gimbal` 换成 `chassis`。PC 端探测脚本 `tool/robolink/link_probe.py`，见 [tool/robolink/README.md](tool/robolink/README.md)。
- 哨兵底盘节点 `sentry_chassis_dm_mc01`（DM-MC01：4 全向轮底盘、IMU、裁判系统、电流计、板间链路）：`cmake --preset sentry-chassis-release`，再 `cmake --build --preset sentry-chassis-release`；IDE 里选预设"固件 Release（哨兵底盘 × DM-MC01）"。上板用 Release。
- 哨兵云台节点 `sentry_gimbal_dm_mc02`（DM-MC02：与步兵云台的结构相同，小 yaw + pitch、IMU、上位机链路、遥控、仲裁、板间链路；参数单独一份）：`cmake --preset sentry-gimbal-release`，再 `cmake --build --preset sentry-gimbal-release`。

## 4. 依赖

| 类型 | 依赖 |
|---|---|
| 组织自研仓 | `foray_interfaces` —— 链路协议 RoboLink v0.2（`protocol/robolink.md`）；编解码在本仓 `src/middleware/robolink` 一处实现，用独立生成的标准帧核对（Decision-20261103-01） |
| 第三方 | STM32 HAL/LL、FreeRTOS（CMSIS-RTOS2 仅迁移期使用）、ST USB Device、CMSIS（随板级 `cubemx/` 一起提交） |

## 5. 上游 / 下游

| 方向 | 对象 |
|---|---|
| **上游**（本仓依赖谁） | `foray_interfaces`（仅消费生成头文件）；历史基线 `ControllerCode` |
| **下游**（谁依赖本仓） | 无 —— 最底层硬件侧固件 |

```text
上位机（算法组）
   foray_platform / foray_decision / ...
        │   USB CDC
        │   （契约：foray_interfaces/protocol/robolink.md，RoboLink v0.2）
        ▼
下位机（电控组）
   foray_mcu  ← 本仓
        │   CAN / UART / SPI / PWM
        ▼
   电机 · 云台 · 发射机构 · IMU
```

## 6. 仓库规范

| 文件 | 内容 |
|---|---|
| [README.md](README.md) | 本仓定位、目标结构、构建与依赖 |
| [AGENTS.md](AGENTS.md) | AI 协作规范 |
| [plan.md](plan.md) | 分阶段执行计划与进度 |
| [tree.md](tree.md) | 目录结构说明与关键位置 |
| [decision.md](decision.md) | 关键工程决策日志（含本次重构的决策） |

组织合规件：`.foray-layer`（layer: MCU）、`CODEOWNERS`（`@ZQU-Foray/电控组`）、`.github/workflows/ci.yml`。

## 7. 参考

- [上位机 ↔ 下位机链路协议 RoboLink v0.2](https://github.com/ZQU-Foray/foray_interfaces/blob/dev/protocol/robolink.md)
- [算法结构](https://github.com/ZQU-Foray/foray_docs/blob/main/algorithm_structure.md) / [仓库结构](https://github.com/ZQU-Foray/foray_docs/blob/main/repository_structure.md)
- [组织贡献指南](https://github.com/ZQU-Foray/.github/blob/main/CONTRIBUTING.md)

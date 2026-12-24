# 关键工程决策日志（foray_mcu）

> 记录 fork patch、换版本、**破坏性接口变更**、架构取舍。
> 格式见 `foray_docs/repository_structure.md` §7.2。
> 状态约定：`Accepted` = 已生效；`Proposed` = 待评审/未生效；`Superseded` = 被新决策替代；`Rejected` = 负责人否决。
> 什么时候登记（Decision-20261204-02 第 7 条）：只记影响架构的决策——分层与依赖规则、契约与接口、生成区、工具链与 HAL/RTOS 版本、产品线划分、负责人定的方向；缺陷修复、参数取值、上板记录写在提交信息、plan.md 与 `docs/ai/decisions/` 的记录里。
> 不必通读本文件：用标题行（`## Decision-…`）找相关条目。

---

## Decision-20260219-01（继承自 ControllerCode，Accepted）

- **Date**：2026-02-19
- **Status**：Accepted（随本仓迁移继承）。第 3 点于 2026-11-03 被 Decision-20261103-01 取代：链路用 RoboLink v0.2，编解码在本仓一处手写，用独立生成的标准帧核对
- **Source**：ControllerCode `origin/chore/align-org-structure` @ `f1f46cd` 的 `decision.md`

**Context**：MCU 下位机固件此前未对齐组织仓库规范——无五件套、无 `CODEOWNERS`、无层级声明；同时上位机 ↔ 下位机链路协议已在 `foray_interfaces` 落定 v0.1（USB CDC）。

**Decision**：

1. 本仓层级声明为 **`layer: MCU`**，**不在 L1–L5 分层内**——下位机位于 L2 下行 HAL 之下。
2. 依赖方向：`depends_on_layers: [X2]`，但**仅消费生成的头文件**（vendor），非构建期依赖。
3. 应用层协议编解码**必须使用** `foray_interfaces/generated/lower_link.hpp`，禁止手写。
4. `CODEOWNERS` 指向 **`@ZQU-Foray/电控组`**。
5. 链路失联的安全降级**由本仓自主实现**（硬路径），不依赖上位机。

**Reason**：

- 算法结构的 6 层 + 装配根全部是上位机；下位机固件不在这套分层里，但 CI 的依赖方向校验需要一个显式声明，故用 `MCU` 而非硬塞进 `L0`。
- 手写两侧编解码必然在字节序 / 字段偏移 / CRC 上漂移——生成是唯一可靠解法。
- 链路失联时上位机可能已经死了；安全不能依赖一个可能已经不在的进程。

**Alternatives / Rejected**：

- 把本仓标为 `L0` —— 否决：会让它看起来像"最底层软件库"，而它其实是硬件侧固件。
- 把协议规范放本仓 —— 否决：跨队契约应放 X2 契约仓（`foray_interfaces`）。
- 上位机与下位机各自维护一份编解码 —— 否决：漂移风险不可接受。
- 安全定时器依赖上位机心跳 —— 否决：链路断了就失效，与"硬路径"要求矛盾。

---

## Decision-20261025-01（结构重构方案，Accepted）

- **Date**：2026-10-25
- **Status**：**Accepted**（2026-10-25，负责人确认评审报告 **v1.0** §11.1 的 Q1–Q18 全部采纳建议；评审材料见 [docs/ai/reviews/2026-10-25-foray_mcu-架构评审报告.md](docs/ai/reviews/2026-10-25-foray_mcu-架构评审报告.md)）
- **影响范围**：目录结构、CMake target 模型、平台契约、启动接缝、迁移流程；**不影响迁移源代码行为（P0–P2.5 为不改行为阶段，P3a 只改接口不改行为）**

**Context**：

- 本仓当前为空骨架（无 `.git`、无源码）；迁移源为 ControllerCode（`main` @ `a2cfd16`），P0 才迁入 git 历史。迁移源现有结构为 Application / Libraries / Platform / CubeMX 四层，依赖倒置在 include 层成立（业务对 Platform 的 26 条依赖全部指向 `Platform/Interface/*.hpp`），但存在四个结构性问题：
  1. 整车装配知识分散在 5 处（`Entry.cpp`、`TaskManager.cpp`、`ChassisTask.cpp`/`GimbalTask.cpp`、板级 CMake）；`DjiMotorModelMap` 中是电机型号的厂商固有参数，建议留在驱动层（Q11 默认采纳）；
  2. 构建为单 executable + `file(GLOB)` + 全仓 include，层没有链接期边界；
  3. CubeMX 生成代码反向 include 应用头（`main.c`/`freertos.c` → `Application/Entry.h`），启动权在生成区（`Entry.h` 已是纯 C 启动契约，收口工作量小）；
  4. 平台契约枚举是"本机器人能力集"（CAN 3 通道、SPI 3 设备、UART 2 端点、PWM 2 通道、GPIO 8 脚，Interface 与 Detail 双份硬编码），多板复用会污染公共契约。
- 新结构提案（app 按兵种 / config 装配根 / platform 按厂商和开发板 / src 通用框架 + bsp/topic/算法/组件）方向正确，但存在 `config` 双角色成环、`app` 按兵种复制分叉、`src/bsp` 命名与 os/boot 契约缺失（v0.4 起不再要求 C ABI 层）、CubeMX 边界破口四处必须先修正的边界。
- 另：ControllerCode 的 host 测试（`fd1edbb` 的 `Tests/` 26 文件 / 2,979 行；该提交共 28 文件 / 3,008 行）已被后续提交删除且被 `.gitignore` 屏蔽；`.docs/`、`Tools/`、`*.py`、`*.cfg`、`.clang-format/.clang-tidy` 等排除/删除导致测试、工具、证据链丢失。迁移基线数据（Debug/Release `.bin` 与 SHA）所在的《固件恢复可行性评估》也未入 git，本仓已转存到 `docs/assets/` 与 `docs/ai/decisions/`。本仓必须先把这些资产恢复，再谈结构迁移。
- 负责人确认的前提见 Decision-20261025-02（平台范围与开发前提）与 Decision-20261025-03（双精度浮点暂不处理）。

**Decision**：

1. 采用 `app / config / platform / src / test / tool / docs` 七块结构作为重构目标；`test`、`tool`、`docs` 与源码同为一级资产，必须入库。
2. **`config` 拆两个角色**：`profiles/<profile>/` 为纯数据（INTERFACE 叶子：能力集合、参数、板卡）；`assembly/` 为组合根（STATIC：任务表、对象构造、启动入口）。`app` 不依赖 `assembly`；参数由 assembly 注入。
3. **`app` 按能力/角色划分**（imu/chassis/gimbal/remote/link/launch…），兵种（`robot_type`，避免与 git branch 混淆）与机器人（robot）只作为 profile 的属性/实例；能力用链接期 target 组合，不用 `#ifdef`。
4. **`src/bsp` 调整为 `src/hal`**：契约统一用 **C++**（取消原 `Detail/*.h` 的 C ABI 层，P3a 合并；C 链接只留在生成区启动入口、HAL 弱符号回调、中断入口三处）+ **最小 OS 契约**（C++ RAII 临界区 + 单调时基；线程、队列、事件不进框架）+ boot 契约（`extern "C"` 声明头，实现为 C++）；契约头不再枚举板级逻辑设备，设备 ID 由 board 头提供、经 `Config` 注入。`platform` 拆 `cubemx/`（生成物）+ `port/`（手写 C++，P3a 由现有 C 文件改写）+ `board/`（pinmap/能力清单/启动胶水），port 与 board 用 OBJECT 库。
5. **生成区隔离 + boot ABI**：`platform/**/cubemx/**` 只放生成物；生成代码只调用稳定的 `foray_boot_init / init_rtos / run` C 契约（由 `Entry.h` 演进；裸机构建只用 Init + Run），不再 include app 头。
6. **迁移分 P0–P5**：P0 基线与测试恢复（迁移源整体放在 `legacy/`）→ P0.5 格式与命名统一（不改行为，见 Decision-20261025-04）→ P1 原地建 target 骨架（零源码改动）→ P2 机械搬迁（1:1 项）→ P2.5 混合文件拆分搬迁（不改行为）→ P3a 框架化与契约 v1（改接口不改行为，F407 验证）→ P3b 装配根/能力拆分（在新结构中重建丢失业务）→ P4 链路协议/UsbCdc/CI 矩阵（TI port 按需）→ P5 MSPM0 与框架提取（第一个小项目启动时）。每阶段可构建、可回滚、有对照数据。
7. **框架与产品分开**：框架（`src/`、`platform/`、`cmake/`）不得引用产品（`app/`、`config/`），必须能独立构建、能裸机构建；同仓开发，第一个小项目启动时用 `git subtree split` 提取。框架代码不直接用 `std::atomic` 读改写（用 `src/utils` 并发原语），并开启 `-Wdouble-promotion`。
8. 已于 2026-10-25 生效：Q1–Q18 按评审报告 v1.0 §11.1 的建议执行；仓库、环境与布局见 Decision-20261025-05。

**Reason**：

- 现有代码的分层哲学（依赖倒置、Libraries 零 RTOS、任务层薄壳、宿主测试）是资产；重构应"重新切片"而不是重写。
- `config` 单 target 同时"被 app 依赖"又"装配 app"在 CMake 图上成环；`app` 按兵种会导致同能力代码复制分叉。
- 生成区破界与契约枚举耦合是多板/多供应商复用的根障碍，必须先从构建与物理边界上隔离。
- 没有 target 边界与宿主测试，目录调整的收益接近零（现状单 executable + GLOB，任何文件都能 include 任何文件）。

**Alternatives（详见评审报告 §10）**：

- **方案 A（最小改造）**：保留 Application/Libraries/Platform 三目录，只新增 `config/{profiles,assembly}`、根 CMake/presets、test/tool/docs、CI；1–2 周、低风险，解决"能切兵种 + 能回归"约 60–70%，但 Libraries 混杂、Algorithm→Device 违规、平台契约与框架复用问题保留。v0.3 起只作为临近比赛节点时的退路。
- **方案 B（原提案照抄）**：`app/{兵种}` + `config/{机器人}` + 空 `src/bsp`；4–6 周、高风险（复制分叉、#ifdef 蔓延、契约污染），**不建议**。
- **方案 C（本决策 2–8 条，推荐）**：完整修正方案；P0–P4 约 40–75 人日（1 人约 8–15 周，不含 TI port、P5 与丢失业务重建）、中风险。负责人已确认后续多人、多平台且当前时间充裕，因此直接走 C。
- **P0 期间可先做**：恢复 Tests、root CMake/presets、CI 第一版（无论 A/C 都需要）。

**Rejected**：

- 一次性大重构（把路径/分层/构建/配置/协议五类变更叠在一个 PR）——回归无法定位，且当前基线不唯一（见评审报告 §1.4）。
- `app` 下按兵种建目录、复制 Application —— 业务分叉后修复无法汇总。
- 用 `#ifdef FORAY_CAP_*` / `USE_XXX` 做能力裁剪 —— 组合爆炸、不可枚举、无法 CI 矩阵验证。
- 把 `config` 做成单个"被 app 依赖的库" —— 构建循环/职责错位。
- 把 CubeMX 生成文件搬进"通用框架"、或让 Port include 应用头 —— 违反依赖倒置与生成区隔离。
- 用 `file(GLOB)` 收集业务源码、把仓库根加进全局 include —— 取消所有层边界。
- 在 `src/lib` 或 app 里手写链路协议编解码 —— 违反组织 X2 约束。

---

## Decision-20261025-02（平台范围与开发前提，Accepted）

- **Date**：2026-10-25
- **Status**：Accepted（负责人在评审讨论中确认；作为 Decision-20261025-01 的输入前提）
- **Source**：评审报告 v0.3 §1.5

**Context**：结构重构需要知道团队规模、目标平台与运行模型，才能决定框架要做到多通用。

**Decision**：

1. 当前单人开发，时间充裕；后续确定多人协作。因此现在就建立 target 边界、能力所有权边界与 CI；评审流程在单人阶段轻量化。
2. 主力平台 STM32H723（DM-MC02），先按 H723 开发；第二块板为 STM32F407（RM C 板），在 P3a 用来验证契约 v1。
3. TI 平台限定为 Cortex-M（TM4C）或 Cortex-R（AM26x），**不含 C2000**；契约设计沿用（v0.4 起统一为 C++ 契约，见 Decision-20261025-01 第 4 条）。
4. MSPM0（Cortex-M0+）不是团队开发主力，用于其他小型项目，**大概率裸机**；框架必须能裸机构建，MSPM0 port 在第一个小项目启动时（P5）再做。

**Reason**：

- 多人加入后再补边界和 CI，返工成本远高于现在建立。
- Cortex-R 没有 PRIMASK/BASEPRI、M0+ 没有无锁原子读改写（评审报告 §5.8 实测），这两点决定了最小 OS 契约与并发原语必须进框架。
- C2000 的 16 位 `char` 会影响全部字节级契约；排除它之后，现有契约设计可以沿用。

**Alternatives / Rejected**：

- 等第二个人加入再建边界 —— 否决：多人基于无边界的结构并行开发，后期分层成本更高。
- 现在就做 MSPM0 port —— 否决：没有真实项目驱动，容易抽象错位。

---

## Decision-20261025-03（双精度浮点暂不处理，Accepted）

- **Date**：2026-10-25
- **Status**：Accepted（负责人确认；两道防护随 P3a 落地）
- **Source**：评审报告 v0.3 §5.10（Q14）

**Context**：IMU 姿态解算（VQF、`Matrix3`、巴特沃斯低通、零偏标定）内部使用 double，热路径为陀螺 2000 Hz、加速度计 1600 Hz。H723 有硬件双精度；F407、TM4C（Cortex-M4F）上 double 会编译为软件库调用。double 是有意设计（`ButterworthLowPass.hpp:19`），且没有扩散：`-Wdouble-promotion` 只在 `Vqf.cpp` 报警；接口均为 float。

**Decision**：

1. 先按 H723 开发，双精度暂不处理。
2. 防护一：框架代码开启 `-Wdouble-promotion`，IMU 姿态解算文件豁免；新增豁免需在本文件登记。
3. 防护二：`Vqf.cpp` 增加编译期检查，目标无双精度 FPU（`__ARM_FP` 不含 0x8）时 `#error`。
4. 触发条件：第一个要在 M4F 板上链接 IMU 姿态解算能力的 profile 出现时，先实测耗时，再优先选混合精度方案，并用 `test/data` 的 IMU 基准数据对照。

**Reason**：

- 低性能平台不一定需要这类解算；改动只在 IMU 能力内部，推迟处理的成本低。
- 两道防护让问题在第一次编译时暴露，而不是上板后才发现 CPU 占用异常。

**Alternatives / Rejected**：

- 现在全部改为 float —— 否决：上游 VQF 明确指出 float 状态在长时运行下有数值问题，且需要精度验证。
- 现在按标量类型模板化 —— 否决：没有需求驱动，增加复杂度。

---

## Decision-20261025-04（命名与格式，Accepted）

- **Date**：2026-10-25
- **Status**：Accepted（负责人确认；配置已在 P0 提交，代码在 P0.5 统一）
- **Source**：评审报告 v1.0 §5.12（Q18）

**Context**：迁移源的命名是 LLVM 风格（函数 PascalCase、变量 camelBack），历史上两份 `.clang-format` 缩进不一致（`Libraries/Algorithm` 为 4，`Platform/STM32H7/DM_MC02` 为 2）。组织 CONTRIBUTING 规定 4 空格缩进、LF、UTF-8、文件末尾换行，C/C++ 命名为变量/函数 `snake_case`、类 `PascalCase`、宏/枚举 `UPPER_SNAKE_CASE`。

**Decision**：

1. 命名按 ROS 2 C++ 风格：类型 PascalCase；函数、方法、变量、参数 snake_case；私有与受保护成员加尾下划线；全局变量加 `g_` 前缀；命名空间 snake_case；枚举值、宏、编译期常量 UPPER_SNAKE_CASE；文件 snake_case，C++ 用 `.hpp`/`.cpp`。由根 `.clang-tidy`（readability-identifier-naming）执行。
2. 格式按组织规则：根 `.clang-format` 原样沿用历史 `Libraries/Algorithm/.clang-format`（缩进 4），追加 `LineEnding: LF` 与 `InsertNewlineAtEOF: true`；clang-format 统一用 18。
3. ROS 2 与组织规则冲突的排版项（缩进 2、行宽 100 等）以组织为准。
4. 手写代码在 P0.5 一次性格式化与改名，格式化与改名分开提交，并写入 `.git-blame-ignore-revs`；文件改名随 P2 搬迁进行；C ABI 在 P3a 合并时直接按新规则重写。

**Reason**：

- 组织已经规定了排版与基本命名；ROS 2 风格补齐了组织规定没覆盖的细节（成员后缀、全局前缀、文件扩展名），也与组织其他 ROS 2 仓库一致。
- 一次性统一并单独提交，可以用 `.bin` 的 SHA 不变来证明没有改变行为。

**Alternatives / Rejected**：

- 全部按 ROS 2（含 2 空格缩进）—— 否决：与组织的 4 空格规则冲突。
- 沿用迁移源的 LLVM 命名 —— 否决：与组织规定的 `snake_case` 不一致。

---

## Decision-20261025-05（仓库、开发环境与迁移源布局，Accepted）

- **Date**：2026-10-25
- **Status**：Accepted（负责人确认；第 1–5 项已执行，2026-10-26 完成 GitHub 首次推送；第 7 项的芯片存档已完成）
- **Source**：评审报告 v1.0 §1.4、§1.5、§7.4

**Decision**：

1. 本仓已建 git（`main`）。迁移源 ControllerCode（GitHub `ZQU-Foray/foray_mcu_controller`）作为 `legacy` remote 导入 main、dev、chore/align-org-structure 的历史，基线 tag 为 `baseline/a2cfd16`。
2. 迁移源文件整体放在 `legacy/`（一个纯重命名提交），避免 `Platform/` 与 `platform/` 在不区分大小写的文件系统上冲突；P0–P2.5 期间 `legacy/` 只做机械搬出，不在其中开发新功能。
3. `.gitattributes` 设为 `* -text`，不做行尾自动转换（迁移源有 47 个 CRLF 文件）；手写代码在 P0.5 统一为 LF。
4. 根 `.gitignore` 重写，只忽略构建产物、IDE 目录与本机配置。
5. 远程仓库在 GitHub ZQU-Foray 组织下新建（负责人有完整权限，Actions 可用），待创建后首次推送。
6. 开发以 Windows 为主，WSL 可选；基线在 Windows 上用 xPack GCC 15.2.1 复现；CI 在 GitHub Actions（Linux）上用同版本 GCC，跨环境对照以符号名与大小集合为准。
7. 迁移基线风险由负责人接受：`a2cfd16` 之后的进度（新电机控制、启动时间优化、上下位机通信、云台逻辑）找不回，在新结构中重做；芯片内固件在烧录新固件前先读出存档，作为行为参考。

**Reason**：

- `legacy/` 让迁移源保持可构建、零改动，同时与目标结构完全隔开；后续搬迁都是可追溯的重命名。
- 团队以 Windows 为主，仓库布局与行尾策略必须在 Windows 上不出问题。

---

## Decision-20261026-01（组织合规件、CI 第一版与分支模型，Accepted）

- **Date**：2026-10-26
- **Status**：Accepted（负责人授权推进 P0；CI 在首个 PR 上运行验证）。2026-12-11 起组织仓模板接管 `ci.yml`，本条设计的作业大多不再由 CI 执行，现状见 Decision-20261215-04
- **Source**：组织 `foray_docs/repository_structure.md` §6.4、§6.5、§7.3；组织 `ZQU-Foray/.github` 的 `workflows/ci-template.yml`；迁移源 `chore/align-org-structure` @ `f1f46cd` 的合规件

**Context**：组织要求每个仓库有 `.foray-layer`、`CODEOWNERS`，并把组织 CI 模板复制为 `.github/workflows/ci.yml`。模板的 lint-c 会对全部 C/C++ 文件做 clang-format 检查，而本仓的 `legacy/` 手写代码与从 `fd1edbb` 恢复的测试要到 P0.5 才统一格式，CubeMX 生成区与厂商代码则永远不应格式化。clang-format 18 的 `.clang-format-ignore` 不支持 `**`，`*` 也不跨目录（2026-10-26 实测），排除不了整棵目录树。

**Decision**：

1. `.foray-layer` 沿用迁移源 `f1f46cd` 的版本（`layer: MCU`、`depends_on_layers: [X2]`，与 Decision-20260219-01 一致）。
2. `CODEOWNERS` 放在仓库根目录，内容为 `* @ZQU-Foray/电控组`。链路协议的算法组 Review 规则等 P4 vendor 生成头时再加（届时需要先给算法组 Write 权限）。
3. `.github/workflows/ci.yml` 从组织模板复制：lint-python、test-python 保持原样（无 Python 文件时自动跳过），只把 ruff 改为 `--output-format=github` 输出，让错误直接标在 PR 的文件行上（2026-10-26 补充）；删除 build-ros2（本仓不是 ROS 2 工作空间）。
4. **lint-c 改为增量检查**：只检查相对 PR 基准（或推送前提交）改动的 C/C++ 文件；用 CI 脚本中的正则排除 `legacy/Platform/STM32H7/DM_MC02/{Core,Drivers,Middlewares,USB_DEVICE}/`、`platform/**/cubemx/`、`src/third_party/`；clang-format 通过 pip 固定为 18.1.8。P0.5 一次性格式化之后改为全量检查（排除项保留）。
5. 新增 **host-tests** 作业：构建并运行 `test/host`（ctest）。
6. 新增 **firmware-legacy** 作业：用 xPack GCC 15.2.1-1.1 linux-x64（发布包 SHA-256 固定在 CI 中）构建 `legacy/` 的 Debug 与 Release。**Release 镜像必须与基线 SHA-256 逐字节一致**（`docs/ai/decisions/baseline-a2cfd16/SHA256SUMS`）；Debug 镜像内含工具链安装路径，只要求构建成功。该闸门在 P0–P0.5 有效，P1 起改为根工程构建 + 符号名与大小集合对照。
7. **分支模型按组织规范 §6.1**（负责人 2026-10-26 确认）：从 `main`（`28a5533`）建 `dev`；日常 PR 一律合到 `dev`，功能分支从 `dev` 切出；`main` 只承载里程碑快照，每个阶段（如 P0）验收后由 `dev` 合入 `main`。

**Reason**：

- 增量检查沿用迁移源已经跑通的做法：新代码不放过，存量代码也不会让 CI 长期红灯（组织模板的设计原则同样是"长期红灯等于没有 CI"）。
- Release SHA 闸门把"P0–P0.5 不改变 legacy 行为"从约定变成了自动检查，P0.5 的格式化与改名尤其需要它；2026-10-26 已在 Linux 上验证 Release 能逐字节复现基线。

**Alternatives / Rejected**：

- 照搬模板的全量 lint-c：P0.5 之前必然红灯。否决。
- 用 `.clang-format-ignore` 排除生成区：clang-format 18 的模式语法排除不了整棵目录树。否决（P0.5 再评估按深度展开的写法）。
- 在生成区目录放 `DisableFormat: true` 的 `.clang-format`：要往 `legacy/` 与生成区里加文件，违反冻结约定。否决。
- 对 Debug 也做 SHA 闸门：Debug 镜像随工具链安装路径变化，CI 上不可能复现。否决。

**待负责人在 GitHub 上操作**：把默认分支改为 `dev`；给 `电控组` 本仓 Write 权限（否则 CODEOWNERS 静默失效）；`main` 与 `dev` 的分支保护（组织规范：PR + 1 approve、禁强推、禁删除）。

---

## Decision-20261026-02（docs/ai/architecture.md v1 与例外登记表，Accepted）

- **Date**：2026-10-26
- **Status**：Accepted（PR 合并即负责人评审通过）
- **Source**：评审报告 v1.0 §3.2–§3.3、§5、§8.4；Decision-20260219-01、Decision-20261025-01 至 -05、Decision-20261026-01

**Context**：评审报告 §8.4 要求 `docs/ai/architecture.md` 在 P0 创建并与 §5 的依赖规则一致。规则、例外与白名单此前分散在评审报告、多条决策与 plan.md 中，评审 PR 时没有一张可对照的清单。

**Decision**：

1. `docs/ai/architecture.md` v1 作为分层判据、16 条依赖规则、一级目录白名单、生成区治理与例外登记的唯一人读入口；规则条文与评审报告 §5.3 一致，另为每条规则标注检查方式与生效阶段（与 plan.md 的阶段对齐）。
2. 已批准的例外集中登记为 X-01–X-13；其中 X-10（`test/host` 在 P0 作为独立 CMake 工程直接编译 `legacy/` 源码，不链接被测 target 与 `platform/mock`）为本条新登记，P1 改由根工程引入后取消。
3. 违反目标规则但不属于例外的既有问题列为"已知结构债"；评审报告 §2.3 缺口 1（SPI 可选能力被当作必选）此前未排期，补入 plan.md P3a。
4. 此后新增或修改规则、白名单、例外：先在本文件登记，再改 `docs/ai/architecture.md` 与 CI 检查。

**Reason**：

- 评审 PR 与 AI 代理需要一份可直接对照的规则表；把"何时由什么检查执行"写清楚，避免把尚未生效的规则当作已执行。

**Alternatives / Rejected**：

- 只在 `docs/ai/architecture.md` 中引用评审报告章节：评审报告是历史记录，会随阶段推进与决策变化而过时，否决。

---

## Decision-20261026-03（AI 撰写的文档放入 docs/ai/，Accepted）

- **Date**：2026-10-26
- **Status**：Accepted（负责人要求）
- **Source**：负责人 2026-10-26 指示

**Context**：`docs/` 下的评审报告、架构判据、基线与决策证据都由 AI 撰写，与人工撰写的文档混在一起，读者无法区分来源与可信程度。

**Decision**：

1. AI 撰写的文档统一放在 `docs/ai/`：`architecture.md`、`README.md`（改为 docs/ai 索引）、`reviews/`（含 `archive/`）、`decisions/`（含 `baseline-a2cfd16/`）、`assets/controller_code-固件恢复可行性评估.md`（从迁移源转存，按写作时间与风格判断为 AI 撰写）。
2. 人工制作的材料留在 `docs/` 的其他位置：`docs/assets/controller_code-架构图.png`（迁移源既有架构图）。
3. 此后 AI 代理新写的文档一律放 `docs/ai/`（写入 `AGENTS.md`）；根目录五件套与各目录内 `README.md` 的位置由组织规范与工具约定固定，不受此限。
4. 移动用 `git mv` 完成（`git log --follow` 可追溯），全仓引用同步更新；评审报告历史版本（`archive/`）只修正链接目标、不改正文（其中 24 条链接在移动前就是断的，一并修复）。

**Reason**：区分 AI 产出与人工产出，便于评审时判断哪些内容需要人逐条核对。

---

## Decision-20261026-04（P0.5 格式化范围与全量格式检查，Accepted）

- **Date**：2026-10-26
- **Status**：Accepted（按 plan.md P0.5 执行，"二选一并记入 decision.md"）
- **Source**：评审报告 §5.12；Decision-20261025-04；Decision-20261026-01 第 4 项

**Context**：P0.5 要一次性格式化手写代码并排除生成区与厂商代码。clang-format 18 的 `.clang-format-ignore` 不支持 `**`，`*` 也不跨目录（2026-10-26 实测），只能按目录深度展开模式；CI 的增量检查此前把排除正则写在 workflow 里。

**Decision**：

1. 格式化范围由 `tool/ci/format.py` 统一定义，CI 与本地共用：git 跟踪的 `.c/.h/.cpp/.hpp`，排除 `legacy/Platform/STM32H7/DM_MC02/{Core,Drivers,Middlewares,USB_DEVICE}/`、`platform/**/cubemx/`、`src/third_party/`。不使用 `.clang-format-ignore`。
2. 一次性格式化 126 个手写文件，单独提交（`c23eb5e`），并去除块注释内残留的 CR（手写文件统一为 LF）；提交登记在 `.git-blame-ignore-revs`。
3. CI 的 lint-c 改为全量检查（`tool/ci/format.py --check`），关闭 Decision-20261026-01 第 4 项的增量检查与 `docs/ai/architecture.md` 例外 X-13。

**验证**：legacy Debug/Release `.bin` 与基线 SHA-256 逐字节一致（Windows，xPack GCC 15.2.1，同一安装路径）；`test/host` 13 项 ctest 全绿。

**Alternatives / Rejected**：

- `.clang-format-ignore` 按深度展开（如 `Drivers/*`、`Drivers/*/*`……）：生成区目录很深、写法冗长，新增层级会漏，否决。
- 在生成区放 `DisableFormat: true` 的 `.clang-format`：要往生成区与 `legacy/` 里加文件，否决。

---

## Decision-20261026-05（P0.5 命名统一：工具、规则微调与改名结果，Accepted）

- **Date**：2026-10-26
- **Status**：Accepted（按 plan.md P0.5 执行；`.clang-tidy` 首版的微调按评审报告 §5.12 在此登记）
- **Source**：评审报告 §5.12；Decision-20261025-04；过程与证据见 `docs/ai/decisions/2026-10-26-P0.5-改名/`

**Context**：P0.5 要用 clang-tidy 把 C++ 标识符改为 ROS 2 命名。首次运行发现：

1. 同一个头文件会被多个翻译单元重复报告，并行 `clang-tidy --fix` 会互相覆盖；pip 版 clang-tidy 18 不带 `clang-apply-replacements`。
2. 迁移源固件工程的 include 目录写成 `DM_MC02/../../..`，clang 看到的头文件路径不规范化，原 `HeaderFilterRegex` 匹配不上，固件独有的头文件被整体漏掉；Windows 路径用 `\` 时同样匹配不上。
3. `Application_Init` 等 C ABI 函数、测试替身重新声明的 CMSIS-RTOS2 函数会被当成普通函数改名，导致链接失败。
4. 被 `#if` 关掉的代码（`IMU_ENABLE_DIAGNOSTICS` 只在 Debug 打开）、没有被任何翻译单元包含的头文件，对 clang-tidy 都不可见。

**Decision**：

1. 新增 `tool/ci/naming.py`，CI 与本地共用：
   - 输入多个编译数据库，向交叉编译器查询目标三元组与系统头目录后交给 clang-tidy 18；
   - 汇总各单元导出的修正，去重、查冲突，全部成功后才写盘；有任一单元无法自动修正的标识符整体跳过；
   - 用 `-H` 找出孤立头文件，借路径最近的翻译单元的编译参数单独检查。
2. `.clang-tidy` 微调：
   - `HeaderFilterRegex` 兼容 `/` 与 `\`，接受以 `../` 开头的写法，并纳入 `Platform/Interface/*.hpp`（C++ 包装层）；
   - 新增 `FunctionIgnoredRegexp`，不改名的函数包括"模块_函数"形式的 C ABI、`os*`（CMSIS-RTOS2）、`HAL_*`（覆盖 HAL 弱符号的回调）。
3. 命名检查覆盖三个编译数据库：固件 Debug、固件 Release、宿主测试。以后新增编译开关时，要把对应配置加入检查。
4. 补充一条命名约定（`.clang-tidy` 检查不出，评审时把关）——标识符里的数字：
   - "数值+单位"和序号单独成段，如 `ACCEL_ODR_100_HZ`、`GYRO_RANGE_2000_DPS`、`POWER_24V_0`、`CHANNEL_1`、`LEVEL_0`；C++ 包装层的枚举名因此与 C 层宏后缀一致（`CAN_PORT_CHANNEL_1`）；
   - 名字里固有的数字不拆：型号（`BMI088`、`GM6020_CURRENT`、`c610`）、引脚名（`INTERRUPT1`）、术语（`OSR2`、`crc8`）、数学常量（`SQRT2`）、标号（`WHEEL_M1`）。
5. 改名结果：
   - 自动改名 2190 处（9383 处修改）；
   - 手工修正模板依赖访问、未实例化模板里的调用、2 处同名遮蔽、注释中的旧名字 205 处；
   - 改名提交（`2b3fbf8`）与改名后的格式化提交（`0c51793`）分开，均登记在 `.git-blame-ignore-revs`。
6. CI 新增 `lint-naming` 作业（`naming.py --check`），存量已清零，此后全量检查。

**验证**：
- legacy Debug/Release `.bin` 与基线 SHA-256 逐字节一致（Windows，xPack GCC 15.2.1）；
- 符号"地址+大小+类型"集合与基线一致；
- 宿主测试 13/13 通过；
- 三种配置的命名检查均为 0 处。

**Consequences**：
- 芯片里旧固件的符号名仍是旧名，调试时按地址对照（改名后的符号表与基线地址一一对应）。
- `alg_math::PI` 与 CMSIS-DSP `arm_math.h` 的 `#define PI` 同名，同一翻译单元不能同时包含两者（P3a 注意）。
- 未实例化模板里依赖类型的旧名字，clang-tidy 与编译器都发现不了，只能靠残留扫描（`residual.py`）。P1 起新写的模板要有实例化测试。

**Alternatives / Rejected**：

- 直接并行 `clang-tidy --fix`：同一头文件被多个进程改写，结果不确定，否决。
- 用 `clang-apply-replacements`：pip 版不带，要另装完整 LLVM，且不处理"部分单元无法修正"的情况，否决。
- 只用固件 Release 数据库：会漏掉诊断代码与测试代码，否决。

---

## Decision-20261026-06（名字去掉 foray 前缀，Accepted）

- **Date**：2026-10-26
- **Status**：Accepted（负责人 2026-10-26 要求："所有原本有 foray 前缀的都不需要这些前缀，其它不变"）
- **Source**：负责人指示；适用于评审报告 §5、`docs/ai/architecture.md` 与此前决策中的命名

**Decision**：计划中凡是带 `foray`/`FORAY` 前缀的名字一律去掉前缀，含义与结构不变：

| 类别 | 原名 | 新名 |
|---|---|---|
| CMake target | `foray_hal`、`foray_hal_os`、`foray_boot`、`foray_utils`、`foray_msg`、`foray_lib_<pkg>`、`foray_driver_<device>`、`foray_middleware_<svc>`、`foray_app_<capability>`、`foray_app_common`、`foray_assembly_<profile>`、`foray_profile_<profile>`、`foray_firmware_<profile>`、`foray_os_freertos_<board>`、`foray_port_<board>`、`foray_board_<board>`、`foray_mx_generated_<board>`、`foray_rtos_<board>`、`foray_usb_<board>`、`foray_platform_mock`、`foray_test_<name>`、`foray_hal_detail`、`foray_legacy_include` | 去掉 `foray_`，如 `hal`、`port_<board>`、`legacy_include` |
| CMake 变量 | `FORAY_PROFILE`（以及示意 schema 中的 `FORAY_PROFILE_ID`、`FORAY_BOARD`、`FORAY_FEATURES` 等） | `PROFILE`、`PROFILE_ID`、`BOARD`、`FEATURES` |
| 启动入口（C 链接） | `foray_boot_init`、`foray_boot_init_rtos`、`foray_boot_run`，头文件 `src/boot/foray_boot.h` | `boot_init`、`boot_init_rtos`、`boot_run`，`src/boot/boot.h`（P3b 落地） |
| 文件与函数 | `cmake/foray_targets.cmake`、`foray_profile.hpp(.in)`、宿主测试的 `foray_host_test()` | `cmake/targets.cmake`、`profile.hpp(.in)`、`host_test()` |

**不改**（不是计划里的前缀）：仓库名 `foray_mcu`、组织规定的 `.foray-layer`、外部仓库 `foray_interfaces`、`foray_docs` 等。

**适用**：此前的 Accepted 决策与评审报告 v1.0 中的旧名一律按上表理解，不逐条改写历史记录；`docs/ai/architecture.md`、`plan.md`、`tree.md` 等现行文档已同步。

**Consequences**：
- target 名不再带项目标识。将来把框架提成独立仓库、被其他 CMake 工程引入时（P5），`hal`、`utils` 这类通用名可能与对方的 target 重名，届时用带命名空间的 ALIAS（如 `framework::hal`）或在提取时统一加前缀。
- 架构检查（`tool/ci/arch_check.py`）按新名字的命名白名单判定 target 所在的层。

---

## Decision-20261026-07（P1 构建骨架的设计与验收，Accepted）

- **Date**：2026-10-26
- **Status**：Accepted（按 plan.md P1 执行；过程与对照数据见 `docs/ai/decisions/2026-10-26-P1-构建骨架/`）
- **Source**：评审报告 §5.2、§5.4、§7.2 P1、§7.3；Decision-20261026-06

**Context**：P1 要在零源码改动的前提下建立根工程与 target 骨架，并以"符号名与大小集合与基线一致"验收。源码在 P2 之前仍在 `legacy/`。

**Decision**：

1. **profile 与板卡的 schema**（评审报告 §5.4 要求 P1 定稿）：
   - 唯一开关是 `-DPROFILE=<名称>`；
   - `config/profiles/<名称>/profile.cmake` 只含数据：`PROFILE_ID`（须与目录名一致）、`BOARD`（`platform/` 下的板卡目录）、`FEATURES`（P3b 起决定链接哪些能力）；
   - 板卡目录下的 `board.cmake` 声明 `BOARD_ID`（target 名后缀）、`BOARD_CPU`（配置时与工具链核对）、`BOARD_OPENOCD_CONFIG`；
   - 第一个 profile 是 `baseline`（a2cfd16 基线固件，DM-MC02，板标识 `dm_mc02`），P1–P2.5 用它做符号对照，P3b 起再按兵种建立正式 profile；
   - `profile_<名称>` 是生成头 `profile.hpp`（`profile::ID`、`profile::BOARD`），叶子 target。
2. **target 归属**：每个 legacy 文件按 P2/P2.5 的目标位置归属一个 target（头文件也列入），源码引用 `legacy/` 路径，P2 搬迁时只改路径。图中新增的节点有三类：
   - `app_tasks`：任务外壳，对应 `app/tasks`；
   - 迁移期过渡件：`legacy_include`、`legacy_build_options`、`portkit`；
   - `msg`、`middleware_<svc>` 暂不建立，P3b/P4 有内容时再建。
3. **OBJECT 库的目标文件传递**：CMake 只把直接链接的 OBJECT 库放进最终链接。`link_object_library()` 用 PRIVATE 链接保留依赖边，同时把 `$<TARGET_OBJECTS:…>` 放进链接接口。这样 port 下的生成区、assembly 下的 board 都能进入固件，依赖图也保持与 §5.2 一致。
4. **编译选项与迁移源一致**：工具链文件照抄迁移源的 CPU、优化、调试选项，Release 不定义 `NDEBUG`。C 用 gnu11，C++ 用 C++17。差异只限于对应文件不使用的宏，逐文件对照表见证据目录。两点经验：
   - **`-Wall` 加给全部代码**：GCC 15 在 -O0 下 `-Wall` 会改变生成代码，空死循环里多一条 `nop`。按 target 加会使 34 个函数大小不同，所以由工具链统一添加；
   - **严格告警**（`-Wextra -Werror`）按 target 添加，只加给手写代码。
5. **include 约定**（P2 起适用）：
   - 新代码以层的根目录为 include 根：框架为 `src/`（`#include "hal/os/clock.hpp"`），产品为 `app/`；两边一级目录不重名；
   - 不把仓库根加入 include 路径；
   - 迁移期的 `legacy_include` 与 `hal` 对 `legacy/Platform/Interface` 的暴露在 P2 删除。
6. **头文件保护宏**：路径大写，单下划线分隔，如 `HAL_OS_CLOCK_HPP`，与迁移源一致。`architecture.md` 原示例的双下划线写法通不过 `.clang-tidy` 的宏命名检查，而且是 C++ 保留标识符，予以更正。
7. **最小 OS 契约草案**：`hal::os::CriticalSection`（RAII，可嵌套，析构恢复进入前状态）、`hal::os::now_ticks()`、`hal::os::tick_frequency_hz()`。platform_mock 实现并有宿主测试；固件的 port 实现与契约 v1 冻结在 P3a。
8. **宿主测试**：
   - 由根工程在宿主构建中引入；框架的单元测试链接 `lib_*`、`driver_*` target；
   - 底盘集成测试要用影子头，仍在测试里直接编译 app 源码，例外 X-10 缩小为这一项，P3b 解决；
   - 测试可执行文件为 `test_<名称>`，ctest 名称不变。
9. **工具与 CI**：
   - `tool/ci/symbols.py`：readelf 归一化的符号对照。存档的符号表在 Windows xPack 与 Linux Arm GNU 两套工具链上逐项一致，解决了基线对照文档 §7 记录的 `nm` 跨平台问题；
   - `tool/ci/arch_check.py`：依赖图检查与文本扫描；
   - CI 的 `firmware` 作业比较根工程与迁移源构建的符号集合；`lint-arch` 做文本扫描；`host-tests` 与 `lint-naming` 改用根工程 preset；
   - 迁移源构建与 Release SHA 校验保留到 P2；
   - xPack 安装抽成 `.github/actions/setup-arm-gcc`。
10. **新增例外**：X-14（`legacy_build_options`，P3b）、X-15（`portkit`，P2.5）、X-16（`os_freertos_<board>` 只能整目录暴露 CubeMX 的 `Core/Inc`）。依赖图中迁移期放行的边：
    - `hal → hal_detail`（X-07）；
    - `mx_generated → hal_detail/legacy_include`（X-01、X-09）；
    - `lib_estimate → driver_bmi088`（已知结构债）；
    - `app_common → app_tasks`（TaskManager 含任务表，P3b）。

11. **CMake 文件按层组织**（负责人 2026-10-26 选定）：
    - 一层的全部 target 定义在该层的一个 `CMakeLists.txt` 里，不在子目录里各放一个；
    - 手写的共 7 个：根、`src/`、`app/`、`config/`、每块板一个（`platform/<vendor>/<mcu>/<board>/`）、`platform/mock`、`test/host`；
    - 某一层以后变大或由不同的人维护时，再拆出子目录的文件，拆分在本文件登记；
    - P1 初版曾按子目录各放一个（共 14 个），合并前后的依赖图（节点、边与可见性）和每个文件的编译命令逐字相同。

**验证**：
- 根工程固件与迁移源构建的符号集合一致：Debug 1426 个、Release 1038 个函数与对象符号，名称、大小、类型、绑定、输出段全部相同；Windows xPack GCC 15.2.1 与 Linux Arm GNU 15.2.Rel1 各验证一次；
- `.bin` 因对齐填充差几个字节，SHA 不同（预期内）；
- ctest 14/14（MSYS2 g++ 16.2、WSL g++ 11.4）；
- 依赖图检查与文本扫描通过，并做了反向验证；
- 命名检查 0 处，格式检查 131 个文件通过；
- `legacy/` 无任何改动。

**Alternatives / Rejected**：
- **固件直接链接全部 OBJECT 库**：依赖图会变成"固件 → 生成区"，与 §5.2 不符，检查也无法区分合法与违规的直连，否决。
- **把 port、board 改为 STATIC 加 WHOLE_ARCHIVE**：需要 CMake 3.24，且与规则"port 与 board 用 OBJECT"不符，否决。
- **只给手写代码加 `-Wall`**：会改变生成代码（第 4 点），否决。
- **每个子目录一个 CMakeLists**（P1 初版的做法）：搬迁前大部分目录只有一个指向 `legacy/` 的构建文件，本仓规模（手写源码约 100 个文件）用不着这么细，负责人选定按层组织（第 11 点），否决。

---

## Decision-20261026-08（P2 机械搬迁的规则与结果，Accepted）

- **Date**：2026-10-26
- **Status**：Accepted（按 plan.md P2 执行；移动表、脚本与验证见 `docs/ai/decisions/2026-10-26-P2-机械搬迁/`）
- **Source**：评审报告 §7.2、§7.2.1、附录 A；Decision-20261026-07

**Decision**：

1. **范围**：按附录 A 把 1:1 项搬出 `legacy/`：
   - Platform/Interface → `src/hal`（Detail → `src/hal/detail`）；
   - Libraries/Algorithm、Component → `src/lib`；
   - Libraries/Device → `src/driver`；Libraries/Protocol → `src/driver/protocol`；
   - 任务外壳 → `app/tasks`；ChassisController → `app/chassis`；RemoteReceiver → `app/remote`；
   - DM_MC02 的 CubeMX 生成物 → `platform/st/stm32h7/board_dm/cubemx`；Port → `port`。

   计划外的两处：
   - `Application/Module/GimbalModule` 计划未写阶段，它是 1:1 项，随 P2 搬到 `app/gimbal`；
   - 测试与支持文件名一并改为 snake_case。

   留到 P2.5：`Application/{Entry,Imu,Task/TaskManager}`、PortKit、`Port/UsbCdc`。
2. **文件名**：
   - 一律 snake_case；
   - 迁移源 Algorithm 下的 `.h` 是 C++ 头，统一改为 `.hpp`；C 头（`hal/detail/*.h`、port 头）保持 `.h`；
   - 被 CubeMX 生成代码按名字 include 的头保持原名：`port/Init.h`；P2.5 的 `UsbCdc.h`、`Entry.h` 同理。生成区不手改，改名会让大小写敏感的系统找不到文件。
3. **include 与保护宏**：
   - include 一律相对层根目录书写：`src/` 下如 `"hal/can.hpp"`，`app/` 下如 `"tasks/imu_task.hpp"`，测试如 `"support/mock_motor.hpp"`；
   - 去掉裸头名 include；
   - `hal/detail` 只能经 `src/` 根引用，其中的 `time.h`、`spi.h` 等与标准库、CubeMX 头同名，不得把该目录本身加入 include 路径；
   - 保护宏由新的 include 路径大写得到，如 `HAL_DETAIL_CAN_H`。
   - 改写由 `move.py --rewrite` 完成：按搬迁前的查找顺序解析到具体文件再换写法，只改 include 与保护宏所在的行。
4. **提交拆分**：
   - 纯 `git mv` 单独一个提交，323 个文件全部 R100；
   - include 改写、构建与工具适配各一个提交。

   这样即使是只有一行 include 的文件（`basic_math.cpp`、`fsm.cpp`），改写后合计相似度低于 50%，`git log --follow` 仍能逐提交追溯到迁移源最早的提交。
5. **迁移源旧构建**：
   - DM_MC02 的 `CMakeLists.txt`、`CMakePresets.json`（含本机路径）、`cmake/gcc-arm-none-eabi.cmake`，以及 Interface、PortKit 的 `CMakeLists.txt` 删除，由根工程取代；
   - CubeMX 每次都会重写的 `cmake/stm32cubemx/CMakeLists.txt` 与 `starm-clang.cmake` 随生成区保留（根工程不用，可对照源文件清单）；
   - CubeMX 再生成时附带产生的旧式构建文件写入 `.gitignore`；
   - `.clangd` 移到仓库根；`Libraries/README.md` → `src/README.md`，`motor/README.md` 随驱动搬迁，正文保留旧路径并加迁移说明，P3b 更新。
6. **legacy_include 推迟到 P2.5 删除**（修订 plan.md 与例外 X-11）：P2.5 的文件仍以 `"Application/..."` 被引用，P2 结束时只有它们还需要 `legacy/` include 根。
   - 框架 target 与已搬迁的 app target 已不再链接 `legacy_include`，依赖图少了 21 条指向它的边；
   - `.clang-tidy` 头文件过滤只保留 `legacy/Application` 一段，同样到 P2.5。
7. **工具与 CI**：
   - `naming.py` 排除 C ABI 头 `src/hal/detail`（X-07）；
   - `arch_check.py` 规则 9 放行 X-14 的两个构建开关（`IMU_ENABLE_DIAGNOSTICS`、`BMI088_GYRO_BANDWIDTH_REGISTER`），规则 15 跳过生成区；
   - CI `firmware` 作业删除迁移源构建与基线 SHA 校验，符号对照改用 P1 存档的符号表。

**验证**：
- 符号与 P1 存档一致：Debug 1426、Release 1038；Windows xPack 与 Linux Arm GNU 各验证一次；
- 112 个固件源文件除 include 目录外的编译选项与 P1 逐项相同；
- ctest 14/14（MSYS2 g++ 16.2、WSL g++ 11.4）；
- 依赖图与 P1 相比只少了指向 `legacy_include` 的边；
- 命名检查 0 处，格式检查 131 个文件通过，文本扫描通过。

**Alternatives / Rejected**：
- **搬迁与改写合成一个提交**：小文件的改名识别会失效，`git log --follow` 断链，否决。
- **把 `Init.h` 也改为 `init.h`，同时手改 `main.c` 的 USER CODE**：违反生成区不手改的规则，否决。等 P3b 的 boot ABI 落地后，生成区不再直接调用 `Port_Init`，届时再处理。
- **P2 一并搬走 P2.5 的项以便按原计划删除 `legacy_include`**：会把 P2.5 的拆分判断混进机械搬迁，否决。

---

## Decision-20261026-09（src/lib 去掉 alg_ 前缀，Accepted）

- **Date**：2026-10-26
- **Status**：Accepted（负责人 2026-10-26 要求："取消掉 alg_ 这样的前缀"）
- **Source**：负责人指示；修订 Decision-20261026-08 第 1 点"保留 `alg_*` 子目录名"与 tree.md 中"P3b 统一"的安排。过程与验证见 `docs/ai/decisions/2026-10-26-P2.5-去掉alg前缀/`

**Decision**：

1. **范围**：`src/lib` 的子目录与命名空间一起去掉 `alg_` 前缀。目录名、命名空间名、target 名后缀三者一致：

   | 原目录 / 命名空间 | 新目录 / 命名空间 | target（不变） |
   |---|---|---|
   | `alg_math` | `math` | `lib_math` |
   | `alg_controller` | `control` | `lib_control` |
   | `alg_crc`、`alg_estimate`、`alg_filter`、`alg_fsm`、`alg_slope` | `crc`、`estimate`、`filter`、`fsm`、`slope` | `lib_<同名>` |
   | `alg_kinematics`（另有命名空间 `alg_odometry`） | `kinematics`（`odometry`） | `lib_kinematics` |

   - `alg_controller` 改为 `control`，不是字面去前缀的 `controller`：与已有 target 名 `lib_control`、tree.md 目标结构的分类名一致；
   - `component` 本来没有前缀，不变。
2. **时机**：放在 P2.5 开头，单独一个 PR。它是改名类变更，按"一个 PR 只做一类变更"与 P2.5 的拆分搬迁分开。原计划 P3b 统一，提前的理由：P3b 同时改行为，改名混在其中难以审查；现在改，除 `legacy/Application/Imu` 外的引用都已在新位置，一次改完。
3. **提交拆分**（同 P2）：
   - 纯 `git mv`：8 个目录、31 个文件，全部 R100；
   - 整词替换：45 个文件 416 行，只改命名空间、限定名、include、保护宏与 `src/CMakeLists.txt` 的源文件路径；
   - 重新格式化：10 个文件。
   - 后两个提交登记到 `.git-blame-ignore-revs`。
4. **对照判据不变，基准不变**：命名空间改名会改变修饰名。
   - `tool/ci/symbols.py compare` 新增 `--renames`：按改名表把 P1 存档修饰名里的"长度+旧名"换成"长度+新名"，大小等其余字段仍须逐项一致；
   - CI `firmware` 作业带改名表对照，基准仍是 P1 存档；
   - 固件中没有大小随名字变化的符号（如 `__PRETTY_FUNCTION__`），只换算名字、不放宽大小。

**验证**：
- 符号集合与 P1 存档一致（带改名表）：Debug 1426、Release 1038；Windows xPack 与 Linux Arm GNU 各验证一次。不带改名表时报不一致，说明对照覆盖了改名的符号；
- 编译选项与 P2 相比只有源文件路径不同；依赖图不变；
- ctest 14/14；命名检查 0 处，格式检查 131 个文件通过，文本扫描通过。

**Consequences**：
- 新名字较通用（`math`、`filter`、`control`）。与局部变量、参数同名（如 `filter`、`crc`）不冲突，因为 `X::` 前的名字只按命名空间与类型查找。框架将来被其他工程引入时（P5）若与对方命名空间冲突，再整体加外层命名空间，与 Decision-20261026-06 的 target 名同样处理。
- 历史记录中的 `alg_*` 按上表理解，不逐条改写：评审报告、Decision-20261026-05（如 `alg_math::PI` 与 CMSIS-DSP 的 `PI` 同名，现为 `math::PI`）、-08、P2 移动表、`src/README.md` 正文。

**Alternatives / Rejected**：
- **只改目录、不改命名空间**：`lib/math/` 下是 `alg_math::`，同一模块两套名字，否决。
- **按原计划在 P3b 统一**：P3b 允许改行为，改名混在其中难以审查，否决。

---

## Decision-20261026-10（P2.5 搬迁的去向与结果，Accepted）

- **Date**：2026-10-26
- **Status**：Accepted（按 plan.md P2.5 执行；脚本与验证见 `docs/ai/decisions/2026-10-26-P2.5-拆分搬迁/`）
- **Source**：评审报告 §7.2.1、附录 A；Decision-20261026-08 第 6 点

**Decision**：

1. **去向**（16 个文件，全部 R100）：
   - `Application/Entry.cpp` → `config/assembly/entry_legacy.cpp`；
   - `Application/Task/TaskManager.*` → `app/common/task_manager.*`；
   - `Application/Imu/*` → `app/imu/`；
   - `Port/UsbCdc.c` → `platform/.../port/usb_cdc.c`。

   被生成代码按名字 include 的头保持路径与文件名：`Entry.h` 放在 `config/assembly/Application/Entry.h`，`UsbCdc.h` 放在 port。
2. **PortKit 整体并入 port，拆分推迟到 P3a**（修订 plan.md P2.5 与评审报告 §7.2.1 的这一项）：`PortKit.{c,h}` → `platform/st/stm32h7/board_dm/port/port_kit.{c,h}`，删除过渡 target `portkit`。原样拆分做不到：
   - 队列与通知也用 CMSIS 的 `__DMB()`，放进零平台的 `src/utils` 违反规则 3；
   - 临界区拆到另一个文件会改变 Release 生成代码：`PortKit_Critical_Enter/Exit` 原本内联进 `PortKit_Notifier_Set`，拆开后变成调用。

   P3a 把 PortKit 改写为 C++ 时一并拆分：队列与通知 → `src/utils` 并发原语，临界区 → `src/hal/os` 契约 + 各板 port 实现。
3. **生成区接缝的 include 路径由组合根注入**（例外 X-09）：`config/CMakeLists.txt` 对 `mx_generated_<board>` 追加 `config/assembly` 的 include 路径。
   - 平台层 CMake 不出现产品路径，规则 15 不变；
   - 这条耦合只是 include 路径，不在依赖图上；
   - P3b 生成区改为只调 boot ABI 后删除。
4. **删除迁移期过渡件**：
   - `legacy_include`、`legacy_library()`、`LEGACY_DIR`；
   - `.clang-tidy` 头文件过滤中的 `legacy/Application` 一段；
   - 例外 X-11、X-15 关闭。X-12 也关闭：`legacy/` 只剩迁移源 README 与架构图，没有代码与构建文件。

   `cmake/legacy.cmake` 只剩 `legacy_build_options`（X-14，P3b）。
5. **编译选项的一处变化**：`port_kit.c` 随 port 带上严格告警（`-Wextra -Werror`）。它没有告警，目标文件的反汇编与重定位与搬迁前逐项相同。其余 111 个固件源文件除 include 目录外不变。
6. **工具**：`arch_check.py` 删去 `portkit` 层、`legacy_include`、生成区 → legacy 的放行；测试不再允许依赖 legacy 层。

**验证**：
- 符号与 P1 存档一致（带 `alg_` 改名表）：Debug 1426、Release 1038；Windows xPack 与 Linux Arm GNU 各验证一次；
- 搬迁的 4 个目标文件反汇编（含重定位）与数据段逐项相同；
- ctest 14/14（WSL g++ 11.4、MSYS2 g++ 16.2）；
- 命名检查 0 处，格式检查 131 个文件通过，文本扫描与两张依赖图检查通过；
- `git log --follow` 可追溯到迁移源最早的提交。

**Alternatives / Rejected**：
- **按计划把队列/通知原样放进 `src/utils`**：`src/` 会 include CMSIS 头，违反规则 3；把 `__DMB()` 换成 C11 `atomic_thread_fence` 会改变生成的指令（`dmb ish` 与 `dmb sy`），不属于不改行为的阶段。否决。
- **保留 `portkit` 过渡 target，原地不动**：`legacy/` 搬不空，`legacy_include` 与例外 X-15 都要继续保留。否决。
- **把 `Entry.h` 放进 `src/boot`，让生成区链接 `boot`**：这是 P3b boot ABI 的形态，但现有 `Application_*` 入口是产品的组合根，提前放进框架会让框架含产品接口。否决。
- **在平台 CMake 里直接写 `config/assembly` 路径**：违反规则 15（框架不得引用产品路径）。否决。

---

## Decision-20261027-01（按负责人骨架重建：架构 v2，Accepted）

- **Date**：2026-10-27
- **Status**：Accepted（负责人 2026-10-27 逐条答复 15 个骨架问题）。其中第 4 点"topic 清单放在 `app/topics`"与"不支持多发布者"是负责人提出疑问后 AI 给出的建议，随架构 v2 一并待负责人审阅确认（负责人 2026-12-04 已确认，Decision-20261204-02 第 10 条）。第 8 点（线程归组合根、任务运行器在 `app/common`）于 2026-12-04 被 Decision-20261204-02 第 2 条取代：调度器与 OS 抽象进框架；第 5 点的硬件契约回到"自由函数 + 不透明句柄"（Decision-20261204-02 第 3 条）
- **Source**：负责人对 P2.5 结果的意见："我以为你的迁移是以原工程为参考，以我的想法为骨架然后重新构建，但是你现在的现状是充满了对原项目的妥协和新架构的适配"。负责人最初的提案见评审报告 §3.1。
- **修订**：Decision-20261025-01 第 6 点的迁移方式（P3a–P5）及其 Reason 中的"重新切片而不是重写"；评审报告 §5.7 的"topic 第一版不引入"；评审报告中 platform 的厂商/芯片/板三级布局；Decision-20261026-10 第 2 点的 PortKit 拆分时机。其余 Accepted 条目不变。

**Context**：P0–P2.5 采用渐进迁移，每一步与旧固件逐符号对照，可验证、可回滚。代价有两个：
- 旧结构的形状被一路带过来：C 接口层、`Application_*` 入口、PortKit 放在 port、`config/assembly/Application/Entry.h`。
- 目标架构本身是从分析旧工程推出来的，几处偏离了负责人的提案：topic 被推迟，lib/utils 的划分，platform 分三级。

另外，被保护的基线 `a2cfd16` 本身不完整：遥控 → 底盘/云台的链路缺失，底盘从不使能输出。对它做到逐符号一致，价值有限。

**Decision**（编号对应 15 个问题）：

1. **app 按能力划分**；兵种 = 能力组合 + 参数（profile）。
2. **依赖方向**：config（组合根）依赖 app，参数经 `Config` 注入；app 不依赖 config。
3. **profile = 兵种 × 板**；一个兵种只有一台车，不需要单车覆盖。
4. **topic 进入框架**，机制在 `src/middleware/topic`（负责人审阅时提出：topic 是给能力用的系统服务，放在 middleware；middleware 只收与产品无关的运行期服务，新增先登记）：
   - 语义：最新值，不做队列；
   - 中断里可以发布；订阅者可以阻塞等待新数据；
   - 清单集中一处；框架验证好用后改为从描述文件生成。
   - AI 建议（待确认）：
     - 清单放在产品侧 `app/topics/`，不放 `src/`：具体 topic（云台指令等）是 RM 产品的数据，放进框架会让框架含产品内容；
     - 每个 topic 只有一个发布者，多个来源由仲裁能力合并；
     - topic 的单位是"一种数据"，归发布它的能力所有，清单按能力分组；一个能力可以发布多个 topic。
5. **硬件契约名为 `hal`**，风格为自由函数 + 不透明句柄，链接期绑定。
6. **platform 按板一级**：`platform/<板标识>/{cubemx,port,board}`。
7. **utils 与 lib 的边界**：
   - 没有领域含义、哪一层都可能用的放 `src/utils`：SPSC 队列、最新值邮箱、fsm、crc；
   - 领域算法放 `src/lib`：slope 归入 `lib/control`；轴级执行器骨架（component）留在 lib。
8. **线程归组合根**：能力只提供 `init()`/`step()`，零 RTOS；任务表在 assembly，由 `app/common` 的任务运行器执行。
9. **RTOS 接口**：任务层直接用 FreeRTOS 原生 API；框架只经 `hal/os`（临界区、时基、信号）。
10. **允许修改 CubeMX 的 USER CODE 区**，但只能写 `boot_*` 调用；改动行登记在 decision.md，由 CI 检查。
11. **profile 参数**用 C++ `constexpr` 头文件（`params.hpp`）。
12. **重建期间不需要能上车的固件**：当前目标是搭建可行的框架。
13. **先框架、后能力**：框架建成并经负责人确认好用后，才重建能力。
14. **F407 C 板**放在 DM-MC02 重建完成之后。
15. **验收方式**：宿主单元测试 + `test/data` 录制数据回放 + 实机检查清单（实机部分由负责人执行）。

**由此而来的安排**：
- 迁移方式改为"以负责人骨架为准重建，迁移源只作参考与零件来源"。写得好的算法与驱动直接搬来，按新契约适配。
- 架构文档重写为 `docs/ai/architecture.md` v2。
- plan.md 的 P3a–P5 改为 F1–F4（框架）、A（能力重建）、B（F407）、E（框架提取与 MSPM0），原任务的去向见 plan.md 的对照表。
- F2 开始时，旧能力代码打 tag `archive/pre-rebuild` 后移出构建；能力重建时从 tag 取参考。
- "与旧固件逐符号对照"的判据止于 P2.5，CI 的符号对照在 F2 退役。

**Alternatives / Rejected**：
- **继续按原 P3a/P3b 改造旧代码**：每一步都要兼容旧结构，过渡件会延续，负责人的骨架要到很晚才成形。否决。
- **推倒重来，不复用旧代码**：PID、VQF、EKF、BMI088、DJI 协议等经过实车使用，重写没有收益。否决。
- **topic 回调式订阅**：回调在发布者的上下文执行，中断里发布时不可控。否决。
- **topic 支持多发布者**：最新值语义下多个来源交替写入，"最新"失去意义；单写者 seqlock 也无法保持无锁。否决（待确认）。

---

## Decision-20261027-02（F1 第 1 步：utils、middleware、lib 的归类，Accepted）

- **Date**：2026-10-27
- **Status**：Accepted（负责人动手完成并确认；fsm 放 middleware 为负责人决定）
- **Source**：Decision-20261027-01 第 7 点；修订其中"fsm 归 utils、math 留 lib"的划分

**Decision**：

1. **math → `src/utils/math`**：向量、四元数、矩阵没有领域含义，按"无领域含义、哪层都可能用"的标准归 utils。命名空间仍为 `math`。lib 的算法改为依赖 `utils_math`。
2. **crc → `src/utils/crc`**（同 -01）。
3. **fsm → `src/middleware/fsm`**（负责人决定）：
   - 状态机作为给能力组织模式与流程的运行期机制，与 topic 同属 middleware；
   - middleware 的定义相应改为"给能力用的运行期机制与服务"；
   - driver 与 lib 仍不得依赖 middleware，驱动内部的少量状态自己处理。
4. **slope 并入 `src/lib/control`**：目录名即命名空间，`slope::` 改为 `control::`；`lib_slope` 并入 `lib_control`。
5. **target 与构建**：
   - utils 每个子目录一个 target：`utils_<名>`；
   - utils 用新的 `utils_library()`，不链接迁移期的构建开关 `legacy_build_options`，因为 utils 只依赖标准库；
   - 删除 P1 留下的空 target `utils`。
6. **依赖图检查**：
   - target 名规则 `utils_\w+`；
   - lib 可以依赖 utils；
   - middleware 收紧为只依赖 utils、契约与 middleware 内部（迁移期另允许 `legacy_build_options`）。

**验证**：
- 宿主 ctest 14/14；
- arm-debug、arm-release 构建通过，固件符号与 P1 存档一致：被移动或改名的代码（math 之外）固件都没有链接，math 的命名空间未变；
- 两张依赖图检查、文本扫描、格式、命名检查通过；
- 纯移动单独一个提交，只有一行的 `basic_math.cpp`、`fsm.cpp` 也能被识别为改名。

**Alternatives / Rejected**：
- **fsm 放 utils**（-01 原方案）：驱动也能用状态机。负责人选择把它作为能力层的运行期机制，放 middleware。
- **utils 也链接 `legacy_build_options` 并在检查中放行**：utils 会背上产品的迁移期宏，与"只依赖标准库"矛盾。否决。

---

## Decision-20261028-01（template 声明单独一行，Accepted）

- **Date**：2026-10-28
- **Status**：Accepted（负责人决定）
- **Source**：负责人在 F1 编写 `spsc_queue` 时提出；修订 Decision-20261025-04 第 2 点（根 `.clang-format` 原样沿用历史配置）

**Context**：根 `.clang-format` 基于 LLVM 风格，`AlwaysBreakTemplateDeclarations` 取默认值 `MultiLine`：模板声明与后面的类或函数能放进一行（行宽 120）时合并成一行，如 `template <typename T, std::size_t Capacity> class SpscQueue`，放不下时才换行。同一个文件里两种写法混用，模板参数与类名、函数名挤在一行，不好读。

**Decision**：

1. `.clang-format` 增加 `AlwaysBreakTemplateDeclarations: Yes`：`template <...>` 总是单独一行，类、函数、成员模板、前置声明与 `template <>` 特化都适用。clang-format 19 起该选项改名为 `BreakTemplateDeclarations`，旧名仍可用；本仓固定 18.1.8，用旧名。
2. 已有代码按新配置重新格式化，单独一个 `style` 提交，登记在 `.git-blame-ignore-revs`。
3. 组织规则（4 空格、LF、UTF-8、文件末尾换行）不涉及模板换行，不冲突。

**验证**：
- 重新格式化 12 个已跟踪文件，拆开 25 处模板声明；去掉全部空白后与改动前相同，只改了换行；
- 格式检查 131 个文件通过；宿主 ctest 14/14。

**Alternatives / Rejected**：
- **保持默认 `MultiLine`**：短声明并成一行、长声明换行，同一文件里写法不统一。否决。
- **只在新代码里手动换行**：clang-format 会把它合并回去，CI 的格式检查不通过。否决。

---

## Decision-20261029-01（utils 并发原语放 src/utils/concurrency，Accepted）

- **Date**：2026-10-29
- **Status**：Accepted（目录 `concurrency` 由负责人建立，AI 建议保留；`latest_value` 的实现由 AI 按负责人的骨架补齐）
- **Source**：plan.md F1"`src/utils`：spsc_queue、latest_value"；修订架构 v2 §2.1、tree.md 中 `src/utils/spsc_queue` 的写法

**Context**：架构 v2 与 tree.md 把 F1 的并发原语写成 `spsc_queue`、`latest_value` 两项，没有定目录。负责人编写队列时建了 `src/utils/concurrency/`。按 Decision-20261027-02，utils 每个子目录一个 target，命名空间与子目录同名。

**Decision**：

1. 并发原语放 `src/utils/concurrency/`，命名空间 `concurrency`，target `utils_concurrency`：
   - `SpscQueue<T, Capacity>`（`spsc_queue.hpp`）：单生产者、单消费者环形队列，由 PortKit 的队列改写，acquire/release，不依赖 CMSIS；容量是 2 的幂，不超过 2^31；
   - `LatestValue<T>`（`latest_value.hpp`）：单写者、多读者的最新值邮箱（seqlock）。数据按 32 位字做 relaxed 原子读写，用内存屏障排序（Boehm 2012 的写法），读写同时发生也不是数据竞争，ThreadSanitizer 不会误报。版本号 31 位，按 2^31 回绕，求差用 `VERSION_MASK`；
   - 读者不能在写入中途抢占写者，见 Decision-20261029-02。
2. **不用原子读改写**（规则 13），只用原子读、原子写与内存屏障。也不用 `static_assert(is_always_lock_free)`：它要求全部原子操作都无锁，Cortex-M0+ 没有 LDREX/STREX，GCC 在那里报 false。实测 M0+、M4、M7 上的原子读写都是单条 LDR/STR 加 DMB，没有库调用。这条约束改由 CI 检查"Cortex-M0+ 编译后不出现 `__atomic_*`、`__sync_*` 库调用"，随 F1 的 CI 项加入。
3. **只有头文件**：用现有的 `framework_interface()` 建 INTERFACE 库。它不链接迁移期构建开关，符合 utils"只依赖标准库"，所以不新增辅助函数。头文件的告警由使用方的编译检查（宿主测试带 `-Werror`）。依赖图检查已按 `utils_\w+` 归类，脚本不用改。
4. **宿主测试**：`spsc_queue`、`latest_value`，含多线程压力与计数器回绕，用 `-O2`。ThreadSanitizer 只在本地跑，CI 不跑。

**验证**：
- 宿主 ctest 17/17（WSL g++ 11.4）；两个并发测试另用 MSYS2 g++ 16.2 加 `-Werror` 编译运行通过；
- ThreadSanitizer 无报告；
- 反向验证，每一项都被测试抓到：
  - 读者去掉第二次比对、写者不先写奇数：压力测试报出数十万次不一致；
  - 数据改成普通 `memcpy`：ThreadSanitizer 报数据竞争；
  - 队列的 `size()` 改成不处理回绕的写法：回绕测试失败；
- 交叉编译：Cortex-M0+/M4/M7 × `-O0`/`-Os`/`-O2` 加 `-Werror` 通过，没有 `__atomic_*`、`__sync_*` 库调用；全局对象放在 `.bss`，不需要运行期初始化（topic 要求常量初始化）；
- 格式、命名（0 处）、文本扫描、两张依赖图检查通过；固件 Debug/Release 构建通过，符号与 P1 存档一致（1426、1038）。

**Alternatives / Rejected**：
- **按 tree.md 分成 `utils/spsc_queue/`、`utils/latest_value/`**：变成两个各只有一个头文件的 target，命名空间也要各取一个名字。否决。
- **新增 `utils_interface()`**：与 `framework_interface()` 完全相同。否决。

---

## Decision-20261029-02（seqlock 的读写竞态与 topic 发布，Accepted）

- **Date**：2026-10-29（2026-10-31 决定）
- **Status**：Accepted（2026-10-31，负责人选定 AI 建议的方案 1）
- **Source**：编写 `LatestValue` 时发现；补充架构 v2 §3.4"中断里不订阅"的理由

**Context**：

- `LatestValue` 的读者遇到写入中途（序号是奇数），或拷贝期间有新的写入（前后两次序号不同），会重试，直到读到一份完整的数据。
- 写者打断读者没有问题：读者恢复运行后发现序号变了，重读一次即可。
- 反过来不行。单核上，读者在写入中途抢占写者后，写者要等读者让出 CPU 才能写完，而读者在等写者写完：读者无限重试，系统卡死。
- 架构 v2 §3.4 只考虑了中断："中断不能等被它打断的写端完成，所以中断里不订阅"。同样的问题也出在任务之间：
  - **高优先级任务读低优先级任务发布的 topic 会卡死**，如控制任务读低频的裁判系统数据；
  - 优先级相同时，时间片轮转会让读者空转一个时间片后写者继续，不会卡死，但浪费时间。
- 只有读者恰好在写入的几十个时钟周期里抢占写者才会触发。测试很难覆盖，现场表现为偶发卡死。
- 跨核共享（如 AM26x 的两个核）不在本决策范围。

**可选方案**：

1. **topic 发布时用 `hal::os::CriticalSection` 包住 `write`（AI 建议）**：
   - 写入期间不会被任何读者打断，上面的限制全部消失，在中断里读也安全（中断里仍不能阻塞等待）；
   - 代价：每次发布关一次中断，时长等于一次消息拷贝。可以给消息大小设上限（如 `static_assert(sizeof(T) <= 64)`）来限制关中断的时长，数值 F2 在板上实测后定；
   - 依赖：`CriticalSection` 可以在中断里用、可以嵌套（P1 草案已经这样约定）。如果它只屏蔽 RTOS 管理的中断（BASEPRI），优先级高于阈值的中断既不能发布也不能读 topic；这一点在 hal/os 定稿时一并确定。
   - hal/os 定稿结果（2026-10-31，Decision-20261031-03）：临界区只屏蔽框架中断。选本方案时，优先级高于框架线的中断既不能发布也不能读 topic；这与"线以上的中断不得使用框架"的规则一致，不是新增的限制。
2. **规定优先级**：每个 topic 的发布者优先级必须高于全部订阅者，中断里不订阅。
   - 不需要关中断；
   - 编译期查不出来。任务表或优先级一改就可能静默违反，后果是偶发卡死。
3. **读者重试若干次后让出 CPU**：`hal/os` 要增加"让出"操作；仍会空转，最坏延迟不确定。
4. **多缓冲**：读者不用重试。但三缓冲的交换要用原子读改写，规则 13 不允许；改成每个读者各有一个槽位，内存与复杂度都更高。

**Decision**（2026-10-31）：

1. 采用方案 1：topic 发布时用 `hal::os::CriticalSection` 包住 `LatestValue::write` 与发布计数；叫醒等待者（`Signal::notify()`）放在临界区外。实现见 Decision-20261031-05。
2. 结果：
   - 写入期间框架中断与任务切换都被屏蔽，读者不会在写入中途抢占写者，也就不会无限重试。任务之间不再有优先级限制；框架中断里可以用 `update()` 读 topic，`wait()` 仍只在任务里用；
   - 框架线以上的中断既不能发布，也不能读 topic，与 Decision-20261031-03 的规则一致；
   - 消息大小上限 `topic::MAX_MESSAGE_SIZE` 暂定 64 字节，由 `static_assert` 检查，F2 在板上实测关中断的时长后再定。
3. `LatestValue` 不改。它是通用原语，在 topic 之外直接使用时，仍按类注释里的限制使用，或者同样在写入时关中断。
4. 跨核共享仍不在本决策范围。

**Alternatives / Rejected**：

- 方案 2（规定优先级）：编译期查不出来，任务表一改就可能静默违反。否决。
- 方案 3（重试后让出 CPU）：要扩充 `hal/os`，最坏延迟不确定。否决。
- 方案 4（多缓冲）：三缓冲违反规则 13；每个读者一个槽位，内存与复杂度更高。否决。

---

## Decision-20261031-01（hal/os 时基固定为 1 µs，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（负责人选定 AI 建议的方案 B）
- **Source**：plan.md F1 第 3 步；修订 P1 草案 `src/hal/os/clock.hpp`（`now_ticks()` 加 `tick_frequency_hz()`）与架构 v2 §3.2

**Context**：

- P1 草案按平台频率计数，频率在运行时由 `tick_frequency_hz()` 给出。
- DM-MC02 上旧的 `platform::Time` 数的是 DWT 周期（480 MHz），32 位计数约 8.9 s 回绕一次；F407（168 MHz）约 25.6 s；AM26x、MSPM0 没有 DWT（架构 §8.2）。
- 回绕周期太短，已经造成两类问题：
  - `src/hal/time.hpp` 的 `has_elapsed_ms` 遇到超过约 8.9 s 的超时，永远返回"未到期"；
  - 9 s 没更新的数据，用 32 位周期差算出来只"过了" 0.05 s，超时检测失灵。
- 频率因板而异，使用方都要在运行时换算。`app/imu/gyro_bias_calibration.hpp`、`zero_rate_bias_observer.hpp` 把 480000000 写成了默认值。

**Decision**：

1. 契约只有一个时基 `hal::os::now_us()`：
   - 单位固定为 1 µs，类型 `hal::os::Microseconds`（`std::uint32_t`），按 2^32 回绕，约 71.6 分钟一次；
   - 任务、中断里都能调用，不阻塞，不进临界区；
   - `now_ticks()`、`tick_frequency_hz()` 删除。
2. 换算辅助写在契约头里（`constexpr`，平台无关）：
   - `elapsed_us`、`has_elapsed`、`to_seconds`，常量 `MICROSECONDS_PER_MILLISECOND`、`MICROSECONDS_PER_SECOND`；
   - 两个时刻一律用无符号差比较，间隔必须小于一个回绕周期。
3. topic 的时间戳、`Signal` 的超时都用这个单位（Decision-20261031-02）。
4. 不进 v1 的两项：
   - 周期级计数器（性能分析用）：需要时作为板级可选能力再加（选项 D）；
   - 忙等延时：现有代码没有调用 `Time::delay_us` 的地方。
5. 实现：
   - **DM-MC02（F2）**：
     - TIM2 是 32 位定时器，现在没有使用。APB1 定时器时钟 240 MHz，分频值 239，得到 1 MHz 自由计数，自动重装值 0xFFFFFFFF，不开中断；`now_us()` 读一次 `TIM2->CNT`。
     - TIM2 在 `.ioc` 里配置（生成区变更，负责人用 CubeMX 6.17.0 操作）。计数器由 port 在 `hal::init()` 里启动，USER CODE 区不加代码。
     - 加入 TIM2 会改变固件符号，所以随 F2 第一批提交进行，那时符号对照正好退役；不放进 F1。
     - 调试暂停时是否冻结 TIM2（`DBGMCU`）在 F2 定。建议冻结：SysTick 在调试暂停时也停，冻结后两者一致，断点恢复后不会集体超时。
   - **F407（阶段 B）**：用 TIM2 或 TIM5（都是 32 位），做法相同。
   - **其他平台**：届时按板选计数源，契约不变。
   - **宿主**：`platform/mock` 的时间由测试推进。
6. 旧的 `src/hal/time.hpp`（`platform::Time`）与 `hal/detail/time.h` 只剩 bmi088 驱动在用，驱动改用 `hal::os::now_us()` 后删除（F3）。hal 契约 v1 不再单列 time。

**Alternatives / Rejected**：

- **A 保持按平台频率计数**：精度最高（约 2 ns），但回绕短且各板不同，每处超时与时间戳都要按运行时频率换算。否决。
- **C 1 µs、64 位**：实际上永不回绕，但时间戳占 8 字节；32 位 CPU 读不了原子的 64 位数，每个 port 都要在中断里数溢出，再"高位、低位、高位"拼起来。否决。
- **D 另加周期计数器**：以后需要时再加，见第 4 点。

---

## Decision-20261031-02（hal/os 的 Signal：语义与存储，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（负责人选定 AI 的建议；"等待者怎么确定"在实现时由 AI 细化，见第 2 点与 Alternatives 第 1 条）
- **Source**：plan.md F1 第 3 步；架构 v2 §3.2"`Signal`：二值信号"

**Context**：

- 架构 v2 只定了：`Signal` 是二值信号，`wait(timeout)` 在任务里阻塞，`notify()` 在任务或中断里都能调用。没有定：等待者怎么确定、早到的通知怎么处理、超时的单位、对象里存什么。
- 用到 `Signal` 的地方：
  - topic 的阻塞等待；
  - 任务表里"等某个 topic 再运行"的任务；
  - 驱动等 DMA 完成。等待的是调用驱动的那个任务，它可能同时也在等 topic，所以一个任务要能先后等多个 `Signal`。
- FreeRTOS V10.6.2 支持带下标的任务通知：
  - CMSIS-RTOS2 的线程标志（`osThreadFlags*`，现有 IMU 任务在用）和 stream buffer 用 0 号；
  - `FreeRTOSConfig.h` 没有设置 `configTASK_NOTIFICATION_ARRAY_ENTRIES`，默认只有 1 个槽。

**Decision**：

1. 接口（`src/hal/os/signal.hpp`）：
   - `void notify() noexcept`；
   - `bool wait(Microseconds timeout) noexcept`：true 表示取走了一个通知，false 表示超时；
   - 常量 `NO_WAIT`（0，只检查不睡眠）、`WAIT_FOREVER`（0xFFFFFFFF）。
2. 语义：
   - **通知不丢**：`notify()` 早于 `wait()` 时，下一次 `wait()` 立即返回 true；
   - **合并**：上一次 `wait()` 返回之后的多次 `notify()` 只算一次，需要计数时用队列；
   - **一次一个等待者**：每次 `wait()` 时登记当前任务，返回时注销。不同任务可以先后等同一个 `Signal`，一个任务可以先后等多个 `Signal`；两个任务同时等同一个 `Signal` 是误用；
   - **返回 true 不等于有新数据**：true 只说明"上次取走之后有过 `notify()`"，对应的事件可能已经被调用方处理过。调用方醒来后要重新检查条件（如 topic 的版本号）。这是 10-29 建议里"允许虚假唤醒"的具体含义；
   - **超时**：实际等待不少于 `timeout`，按实现的调度粒度向上取整（DM-MC02 上是 1 ms 的 RTOS 节拍）；
   - **上下文**：`notify()` 在任务与框架中断里都能调用（框架中断见 Decision-20261031-03），由实现区分上下文；`wait()` 只在任务里调用（裸机板为主循环）；两者都不能在 `CriticalSection` 内调用；
   - **常量初始化**：`constexpr` 默认构造，不可拷贝、不可移动，作全局对象时不依赖构造顺序。
3. 存储：契约头里只有两个与 RTOS 无关的私有字段，由实现在临界区内读写：
   - `void *waiter_`：正在等待的任务，FreeRTOS 上存任务句柄；
   - `bool pending_`：有没有待处理的通知。

   待处理状态放在 `Signal` 里，不放在任务通知里。这样一个任务先后等几个 `Signal` 也互不干扰：任务通知只用来叫醒任务，醒来后各自检查自己的 `pending_`。
4. FreeRTOS 实现（F2）：
   - `wait()`：在临界区内检查 `pending_`，有就清掉并返回 true；没有就登记当前任务，出临界区后 `ulTaskNotifyTakeIndexed(1, pdTRUE, 剩余节拍)`，醒来再检查。剩余时间按 `now_us()` 计算。
   - `notify()`：在临界区内置 `pending_`、取出 `waiter_`；出临界区后，有等待者就叫醒它：任务里用 `xTaskNotifyGiveIndexed`，中断里用 `vTaskNotifyGiveIndexedFromISR` 加 `portYIELD_FROM_ISR`。用 IPSR 判断是否在中断里。
   - 用 1 号通知槽，避开 0 号（CMSIS 线程标志、stream buffer），`configTASK_NOTIFICATION_ARRAY_ENTRIES` 改为 2。`FreeRTOSConfig.h` 属于生成区：F2 先查 CubeMX 6.17.0 的 FreeRTOS 参数里有没有这一项；没有的话只能写在 `USER CODE BEGIN Defines` 区，超出规则 7 的范围，要另行登记例外，由负责人决定。
     - 2026-10-31 补充：CubeMX 6.18.1 没有这一项，改用板级 CMake 的编译宏统一设置，不改生成区，见 Decision-20261031-10。
   - 裸机板（MSPM0）：`pending_` 加 WFI，不用 `waiter_`。
5. 宿主替身（`platform/mock`）：
   - 用条件变量等待，超时按测试推进的时间计算；
   - 检查误用并 `abort()`：在临界区内调用 `wait()`、`notify()`；两个线程同时等同一个 `Signal`；
   - 真实时间 10 s 还没被叫醒也 `abort()`，说明测试漏了 `notify()` 或推进时间，避免测试挂起。

**Alternatives / Rejected**：

- **第一次 `wait()` 时绑定，以后固定不变**（10-29 的建议）：驱动等 DMA 完成用的 `Signal` 由调用驱动的任务来等，绑定死以后就不能换任务。每次 `wait()` 时登记的代价相同（本来就要进一次临界区）。改为每次登记。
- **待处理状态只存在任务通知里**（`Signal` 里不放 `pending_`）：一个任务等多个 `Signal` 时，A 的通知会被 `wait(B)` 取走，A 的通知就丢了。否决。
- **FreeRTOS 二值信号量**：任意任务都能等，也支持多个等待者；但对象必须在运行时创建，中断里不能创建，`Signal` 就不能常量初始化；对象约 80 字节，大小还因平台而异，契约头没法预留空间。否决。
- **多个等待者**：要用信号量或事件组，架构已定不进框架。否决。

---

## Decision-20261031-03（hal/os 临界区只屏蔽框架中断，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（负责人选定 AI 建议的方案 B）
- **Source**：plan.md F1 第 3 步；架构 v2 §3.2"`CriticalSection`：构造时关中断"；Decision-20261029-02 方案 1 的依赖

**Context**：

- Cortex-M 有两种关中断的方式（优先级数字越小越高）：
  - PRIMASK：一刀切，关掉全部可屏蔽中断；
  - BASEPRI：只关优先级数值大于等于阈值的中断，阈值以上的照常响应。
- FreeRTOS 的阈值是 5（`configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`）：优先级 5–15 的中断可以调用 `FromISR` 函数，0–4 的不能调用 FreeRTOS，FreeRTOS 自己的临界区也从不屏蔽它们。
- DM-MC02（`.ioc` 的 NVIC 配置）：外设中断（FDCAN、SPI、DMA、BDMA、MDMA、串口、USB、EXTI、OCTOSPI、TIM4/5）全部是 5；SysTick、PendSV、HAL 时基 TIM1 是 15；没有中断用 0–4。
- 旧 PortKit 的临界区用 PRIMASK。按 DM-MC02 现在的配置，两种方式效果完全一样；只有将来把某个不能被耽误的中断（如高频电流环、编码器捕获）放到 0–4 时才有区别。

**Decision**：

1. 临界区屏蔽全部"框架中断"，不屏蔽框架线以上的中断：
   - **框架线**每块板一条。FreeRTOS 板与 `configMAX_SYSCALL_INTERRUPT_PRIORITY` 相同，DM-MC02 是优先级 5；
   - **框架中断**：优先级不高于框架线的中断（DM-MC02 为 5–15），可以使用框架（`hal::os`、topic，以及用到它们的驱动）；
   - **线以上的中断**（DM-MC02 为 0–4）不得调用 RTOS，也不得使用框架，只能自己处理数据，再经框架中断或任务转交；
   - 各平台：M3/M4/M7 用 BASEPRI；M0+ 没有 BASEPRI，用 PRIMASK，没有线以上的中断；R5 屏蔽 IRQ，FIQ 在线以上。
2. 实现要求：
   - 构造时保存原状态再屏蔽，析构时恢复原状态；任务与框架中断里都能用；可以嵌套；
   - 不能用 `taskENTER_CRITICAL`：它只能在任务里用，而且按嵌套计数开关中断，不保存原状态；
   - DM-MC02 的做法等价于 FreeRTOS 的 `portSET_INTERRUPT_MASK_FROM_ISR` / `portCLEAR_INTERRUPT_MASK_FROM_ISR`：读出旧 BASEPRI，用 `BASEPRI_MAX` 抬到框架线，析构时写回。
3. 临界区内不得阻塞，不得调用 RTOS API，也不得调用 `Signal`。原因：FreeRTOS 的任务级 API 退出它自己的临界区时，嵌套计数归零就把 BASEPRI 清零，会在我们的临界区里提前打开中断。
4. 宿主替身（`platform/mock`）：一把进程内的递归锁，同一时刻只有一个线程在临界区内，对应单核上关中断的效果。
5. 对 Decision-20261029-02：topic 若选方案 1（发布时用临界区包住写入），线以上的中断既不能发布也不能读 topic，与第 1 点的规则一致。

**Alternatives / Rejected**：

- **A 全部屏蔽（PRIMASK）**：任何中断都能使用框架；但最高优先级的中断也会被推迟，每次推迟一个临界区的时长（发布 topic 时是一次消息拷贝）。否决。

---

## Decision-20261031-04（DM-MC02 启用 TIM2 作时基计数源；CubeMX 改用 6.18.1，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（负责人在 CubeMX 中配置并生成；提交方式与合入时机由负责人选定 AI 的建议）
- **Source**：Decision-20261031-01 第 5 点；修订其中的 CubeMX 版本（6.17.0 → 6.18.1）

**Context**：

- Decision-20261031-01 定了 DM-MC02 用 TIM2 分频到 1 MHz 作时基，`.ioc` 由负责人配置。
- 2026-10-31 起开发环境从 Windows（WSL）换到 Ubuntu 24.04。负责人用 Linux 上的 STM32CubeMX 6.18.1（数据库 DB.6.0.181）生成，上一版是 Windows 上的 6.17.0（DB.6.0.170）。
- 生成结果与上一版的差别分两类：
  - **格式**：`.ioc` 行尾 CRLF → LF（953 行）；`usbd_conf.c` 行尾 LF → CRLF（665 行，文件末尾补了换行）；`.mxproject` 路径分隔符 `\` → `/`，头文件列表换了顺序。去掉这些差异后内容相同。
  - **内容**：TIM2（`.ioc` 48 行；`tim.c`、`tim.h`；`main.c` 多一行 `MX_TIM2_Init()`）。`tim.c` 里 `HAL_TIM_PWM_Msp*` 与 `HAL_TIM_Base_Msp*` 换了先后顺序，函数内容不变。
- 固件包仍是 FW_H7 V1.13.0，`Drivers/`、`Middlewares/` 没有变化；时钟树没变，TIM2 的时钟仍是 240 MHz。

**Decision**：

1. TIM2 配置：
   - 内部时钟，分频 240−1，向上计数，自动重装 0xFFFFFFFF，时钟不分频，不预装载，TRGO Reset；
   - 不开中断，不接 DMA；
   - `MX_TIM2_Init()` 只初始化、不启动。计数器由 port 在 `hal::init()` 里启动（F2），USER CODE 区不加代码。
2. CubeMX 的基准版本改为 6.18.1（DB.6.0.181），以后在 Linux 上用这个版本生成。`docs/ai/decisions/2026-10-25-迁移基线与对照.md` 里的 6.17.0 是迁移源的历史记录，不改。
3. 生成物按 Linux 上 CubeMX 的输出入库，以后在本机重新生成就不会再出现格式差异。分两次提交：
   - 第一次只含格式变化（上述三个文件，去掉行尾与分隔符差异后内容不变），登记到 `.git-blame-ignore-revs`；
   - 第二次是 TIM2 的实际变化；
   - 本分支合入时用 merge 提交，不要 rebase 或 squash，否则 `.git-blame-ignore-revs` 里的提交号会失效。
4. 固件符号的变化（对照 P1 存档，其他符号不变）：
   - 新增 `htim2`（76 B）、`MX_TIM2_Init`（Debug 156 B、Release 108 B）；
   - `HAL_TIM_Base_MspInit` 变大（Debug 144 → 184 B，Release 120 → 152 B）；
   - `main` 变大（Debug 232 → 236 B，Release 184 → 188 B）。
5. 合入时机：CI 的 `firmware` 作业还在对照 P1 存档，上面的变化会让它失败。分支 `f2/tim2-timebase` 等 F2 让符号对照退役的 CI 改动合入后再开 PR。

**验证**：固件 Debug、Release 构建无告警；符号差异与第 4 点完全一致。

**Alternatives / Rejected**：

- **把生成物手工转回 Windows 上的格式**：等于手工修改生成区；而且下次在 Linux 上重新生成又会变回来。否决。
- **继续用 6.17.0**：Linux 上要另装旧版本；6.18.1 这次生成的代码除 TIM2 外与上一版相同，没有理由留在旧版本。否决。
- **现在就合入，并在 CI 的符号对照里加"预期变化"清单**：要为一个提前一个阶段的改动修改 `symbols.py` 和 CI。否决。

---

## Decision-20261031-05（topic 机制 v1：接口与实现，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（落实架构 v2 §3.4 与 Decision-20261029-02 方案 1；接口细节由 AI 拟定，负责人在 F4 框架验收时评估用起来是否顺手）
- **Source**：plan.md F1 第 4 步；架构 v2 §3.4
- **编号**：Decision-20261031-04 已在分支 `f2/tim2-timebase` 上使用（TIM2 时基），本条顺延为 -05

**Context**：

- 架构 v2 §3.4 定了 topic 的语义：最新值、单发布者、中断里可发布、`update()` 与 `wait()`、观测计数、常量初始化。
- 没有定的：发布句柄怎么取得和保管、等待槽有几个、`wait()` 什么时候返回、丢失次数从什么时候算、调试通道怎么列出全部 topic、target 的形式。

**Decision**：

1. **位置与 target**：`src/middleware/topic/topic.hpp`，命名空间 `topic`。只有头文件，INTERFACE target `middleware_topic`，依赖 `hal_os`、`utils_concurrency`。
2. **`Topic<T>`**：
   - 用 `LatestValue<T>` 保存最新值；构造函数是 `constexpr`，名字字符串只存指针；
   - 只在 `app/topics` 定义；
   - 消息约束用 `static_assert` 检查：可平凡拷贝，`sizeof(T) <= MAX_MESSAGE_SIZE`（暂定 64 字节，Decision-20261029-02）。
3. **`Publisher<T>`**：
   - 由 `Topic::claim_publisher()` 取得。每个 topic 只有第一次调用成功（在临界区内检查标志），以后都返回无效句柄，初始化时检查，失败则初始化失败；
   - 可移动、不可拷贝；无效句柄的 `publish()` 什么也不做；
   - `publish()` 的步骤：先读 `now_us()`；在临界区内写入消息，并记录发布次数与时刻；出临界区后逐个叫醒等待者。任务与框架中断里都能调用。
4. **`Subscriber<T>`**：
   - 构造函数是 `constexpr`，可以常量初始化；一个订阅者对象只给一个上下文用；
   - `update(out)`：版本号变了才拷贝；错过的发布计入 `lost_count()`。订阅者构造后还没读过时，此前的发布都算错过。任务与框架中断里都能用；
   - `wait(out, timeout)`：先 `update()`，有没读过的数据就立即返回；没有才睡眠，醒来再 `update()`。通知是旧的（数据已被读过）就接着等；超时返回 false。只在任务里用；
   - `enable_wait()`：在 topic 上占一个等待槽，登记自己的 `Signal`。初始化阶段调用，失败则初始化失败；重复调用只占一个槽。
5. **等待槽**：每个 topic 固定 `WAIT_SLOTS = 4` 个，只增不减，在临界区内写。发布时在临界区外用 acquire 读取。没有调用 `enable_wait()` 就 `wait()` 的，发布叫不醒它，只能睡到超时，不会空转。
6. **观测**：
   - 非模板基类 `TopicBase` 提供 `name()`、`publish_count()`（按 2^32 回绕）、`last_publish_us()`；订阅者提供 `lost_count()`；
   - 产品在 `app/topics/all.hpp` 用 `const topic::TopicBase *` 的数组列出全部 topic，给调试通道用。它是编译期常量，不需要运行期登记。
7. **不用原子读改写**（规则 13）：每个计数都只有一个写者，用"读一次、写一次"更新。
8. **清单约定**：写在 `app/topics/README.md`。`app_topics` target 与 `arch_check.py` 的 topics 层随第一个 topic 加入（F2）；topic 实例不加 `g_`，与 `.clang-tidy` 的全局变量规则冲突，届时一并处理。`arch_check.py` 的 app 目录白名单现在补上 `topics`，与架构 §5.4 一致。
9. **留给以后**：
   - 任务运行器按 topic 触发任务（F2）时，可能要让运行器直接在 `TopicBase` 上登记自己的 `Signal`。现在只有订阅者能登记；
   - 等待槽数与消息上限在 F2 实测后复核。

**验证**：
- 宿主 ctest 22/22（Ubuntu 24.04，g++ 13.3）：新增 `topic` 测试；另加 3 项配置期检查，64 字节的消息能编译，65 字节的和不可平凡拷贝的被 topic 的 `static_assert` 拒绝；
- 本地 ThreadSanitizer 跑 3 次无报告（g++ 13.3 加 `-Wno-tsan`）；clang++ 18 加 `-Wall -Wextra -Wshadow -Werror` 编译运行通过；正常构建连续 50 次通过；
- 反向验证，下面 10 处故意改坏都被测试抓到：
  - 发布不进临界区；写入挪到临界区外；在临界区内叫醒等待者；
  - 丢失计数少减 1；
  - 超时后不再检查新数据；把旧通知当作新数据；等待前不先检查；
  - 发布者不检查；等待槽不去重；只叫醒第一个等待者；
- 交叉编译：Cortex-M0+/M4/M7 × `-O0`/`-Os`/`-O2` 加 `-Werror` 通过，没有 `__atomic_*`、`__sync_*` 库调用；全局的 `Topic`、`Subscriber`、`Publisher` 在 `.data`、`.bss`，没有运行期构造；
- 格式、命名（0 处）、文本扫描、两张依赖图检查通过；固件 Debug/Release 构建通过，符号与 P1 存档一致（1426、1038）。topic 还没有进固件。

**Alternatives / Rejected**：
- **每个 topic 用模板参数指定等待槽数**：订阅者的类型要带上槽数，或者多一层基类；预计每个 topic 只有 1–2 个等待者。否决，固定 4 个，不够时改常量。
- **`wait()` 严格等下一次发布**：两次 `wait()` 之间到来的发布会被跳过，任务处理慢一点就整拍丢数据。否决，改为"有没读过的就立即返回"，与 `update()` 的判断一致。
- **没有 `enable_wait()` 时 `wait()` 立即返回 false**：任务循环会空转，高优先级任务会饿死其他任务。否决，改为睡到超时。
- **第一次 `wait()` 时自动登记**：槽满要到运行时才发现，违背"初始化阶段发现"。否决。
- **发布句柄可拷贝**：同一个 topic 容易出现两个发布者。否决。

---

## Decision-20261031-06（F1 的 CI：框架独立构建、Cortex-M0+ 原子检查、规则 13 与 17 的文本扫描，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（负责人要求直接推进 F1 的 CI 项；做法由 AI 拟定）
- **Source**：plan.md F1"CI"项；架构 v2 §5.2 规则 2、13、15、17，§5.3；Decision-20261029-01 第 2 点（用 M0+ 编译检查代替 `is_always_lock_free`）

**Context**：

- 规则 2、15 要求框架（`src/` + `platform/` + `cmake/`）不引用产品。现在只有依赖图检查与文本扫描，没有在"产品不存在"的条件下构建过框架：
  - 链接一个不存在的 target 名时，CMake 只把它当成库文件名，静态库照常生成；
  - 产品目录还在，include 产品路径也能编译通过。
- 规则 13（不用原子读改写）还没有检查。现有的原子读改写正好是 X-08 登记的那些：dji 电机 2 处，旧 app 6 处。文本扫描只能查函数名，查不到对原子变量直接用 `++`、`+=` 的写法。
- Cortex-M0+ 没有 LDREX/STREX，原子读改写只能编译成 `__atomic_*` 库调用。在 M0+ 上编译，就能把所有写法都查出来。
- 规则 17 只有 topic 的 `static_assert`。"只在 `app/topics` 定义"和"一个发布者"还没有静态检查。
- 只有头文件的模板（`utils_concurrency`、`middleware_topic`）没有使用方就不会被编译。框架独立构建与 M0+ 检查都要先把它们实例化。

**Decision**：

1. **框架独立构建**：根 `CMakeLists.txt` 加选项 `FRAMEWORK_ONLY`，新增两个 preset：
   - `framework`（宿主）：配置 `src` 与 `platform/mock`；
   - `framework-m0plus`：用新工具链文件 `cmake/toolchains/arm-gcc-cortex-m0plus.cmake` 交叉编译 `src`，不选板卡，只编译不链接；
   - 两者都不含 `app/`、`config/`、`test/host` 与任何板卡，都另编 `check_templates`（见第 2 点）；
   - 固件构建仍只有 `-DPROFILE` 一个开关；`FRAMEWORK_ONLY` 只用于这两个 preset，区分构建种类，与 host-tests 用工具链区分是同一类做法。
2. **模板实例化**：`test/framework/template_check.cpp` 显式实例化 `SpscQueue`、`LatestValue`、`Topic`、`Publisher`、`Subscriber`，target 是 `check_templates`（STATIC），定义在根 `CMakeLists.txt` 的 `FRAMEWORK_ONLY` 分支里。
   - 不为它新建 CMakeLists：它只有一个文件，只在框架独立构建里出现；
   - `arch_check.py` 新增 `check` 层（`check_\w+`），只能依赖框架；
   - 以后新增只有头文件的并发原语或 topic 模板时，在这里补实例化。
3. **CI 作业 `framework`**：
   - 用 `git archive` 只取出 `CMakeLists.txt`、`CMakePresets.json`、`cmake/`、`src/`、`platform/mock/`、`test/framework/`，在这个副本里构建；
   - 宿主：配置后用 `arch_check.py graph --mode framework` 检查依赖图，再构建。framework 模式下，图里不得出现产品、板卡、RTOS 或测试，连"外部库"形式的同名节点也不行，这样链接不存在的产品 target 也会被拦下；
   - Cortex-M0+：构建后用新增的 `arch_check.py atomics` 检查所有静态库没有 `__atomic_*`、`__sync_*` 调用。
   - 放在单独的作业里，不放进 host-tests：它要 Arm 工具链，而且必须在副本里构建。架构 §5.3 原来写的是"host-tests 增加框架独立构建"，这里改为单独作业。
4. **M0+ 的范围**：plan 原来只写 utils 与 topic，现在扩大为整个框架的默认构建，新写的框架代码自动纳入检查。暂时排除 3 个 target，登记为**例外 X-17**，F3 驱动适配后解除：
   - `driver_bmi088`、`driver_motor_dji`：用 `static_assert(is_always_lock_free)` 要求原子读改写无锁，M0+ 上编译失败，后者另有 X-08；
   - `lib_estimate`：经 `imu_body_mapping` 依赖 `driver_bmi088`（已知结构债）。

   排除的写法是在根 `CMakeLists.txt` 里给这 3 个 target 设 `EXCLUDE_FROM_ALL`，只在交叉编译的框架构建里生效。其余 11 个静态库都能为 M0+ 编译，也没有原子库调用。
5. **文本扫描**（`arch_check.py scan`，lint-arch）：
   - **规则 13**：扫描 `src/`、`app/`、`config/`、`platform/` 的手写代码（生成区与 vendor 头除外），查 `.fetch_*(`、`.exchange(`、`.compare_exchange_*(`、`.test_and_set(` 与 `std::atomic_*` 的读改写自由函数。`std::exchange` 不是原子操作，不算。X-08 的 4 个文件放行；放行的文件改掉以后，扫描会提示删掉这一条；
   - **规则 17**：`topic::Topic<` 只能出现在 `app/topics/` 与 `src/middleware/topic/`；同一个 topic 的 `claim_publisher()` 只能出现在一处；`app/topics/` 的头文件只能 include 标准库头（不带 `.h` 的名字）、`middleware/topic/topic.hpp`、`hal/os/clock.hpp` 与清单里的其他头，消息因此用不了 `lib` 等层的类型。
6. **命名检查**：lint-naming 的编译数据库加上 `framework` preset，否则 `test/framework` 不会被检查。

**验证**：
- 只含框架文件的副本里：`framework` 构建通过，framework 模式的依赖图检查通过（24 个 target）；`framework-m0plus` 构建通过，11 个静态库没有原子库调用；
- 反向验证，下面每一项都被拦下：
  - 依赖图：`lib_control` 链接 `app_imu`；
  - 构建：框架 include 产品头；
  - M0+：utils 里对 `std::atomic` 用 `++`（文本扫描查不到的写法），报 `__atomic_fetch_add_4`；
  - 规则 13：`fetch_add`、`compare_exchange_weak`。`std::exchange` 不误报；
  - 规则 17：框架里定义 `topic::Topic`；同一 topic 两处 `claim_publisher()`（只出现一次的不误报）；清单头 include `lib` 头与 `<stdint.h>`（`<array>`、topic 头、清单头不误报）；
  - X-08 放行文件改掉原子读改写后，扫描给出删除提示；
- 现有构建不变：宿主 ctest 22/22；固件 Debug/Release 构建通过，符号与 P1 存档一致（1426、1038）；固件与宿主依赖图检查通过；格式检查通过；命名检查用 4 个编译数据库，0 处。

**Alternatives / Rejected**：
- **只为 M0+ 编 utils 与 topic**（plan 原文）：新写的驱动和 lib 代码要等到阶段 E 做 MSPM0 时才会被检查。否决，改为全框架 + 例外。
- **用 `static_assert(is_always_lock_free)` 检查**：它要求全部原子操作都无锁，M0+ 上恒为 false（Decision-20261029-01）。否决。
- **在完整仓库里配置框架构建**：产品目录还在，include 产品路径照样能编译，证明不了规则 15。否决，改为在副本里构建。
- **为 `check_templates` 单独建 `test/framework/CMakeLists.txt`**：多一个 CMake 文件（Decision-20261026-07 要求先登记），换来的只是一个只有一个源文件的 target。否决。

---

## Decision-20261031-07（F2 的顺序：第 1–4 步按外设无关的部分先做，第 5 步待定，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（第 1–4 步：负责人同意 AI 建议的顺序）；第 5 步 Proposed（负责人考虑中）
- **Source**：plan.md F2、F3；待登记中"旧包装类与 `src/hal/detail` 的删除时机"（2026-10-31 登记）

**Context**：

- plan 的 F2 先归档旧 app，再建契约 v1、用 C++ 重写 port，最后删除 `src/hal/detail`。驱动改用 hal v1 放在 F3。
- 2026-10-31 登记的问题：F2 一删旧接口，4 个驱动就编不过。当时 AI 建议方案 A，F2 先保留旧接口到 F3。
- 补充发现：现在的 C port 自己定义了 9 个 HAL 回调（`HAL_FDCAN_RxFifo0Callback`、`HAL_SPI_TxCpltCallback` 等）。同一个回调只能有一份实现，所以同一个外设的新 C++ port 不能和旧 C port 同时存在。方案 A 要新旧并存，就得多写一层用完即弃的转接代码。

**Decision**：

F2 先做与具体外设无关的部分，每一步固件都可构建：

1. CI 的固件符号对照退役，改为段大小报告，加入 HAL 回调符号检查（Decision-20261031-08）；合入 TIM2 分支（Decision-20261031-04）。
2. 板级目录从 `platform/st/stm32h7/board_dm` 搬到 `platform/dm_mc02`（按板一级），只移动不改内容。
3. hal/os 的 port 实现：TIM2 时基、BASEPRI 临界区、`Signal` 用 1 号任务通知槽（Decision-20261031-01～03）。
4. 启动入口 `boot_*`、`app/common` 任务运行器、profile `bringup_dm_mc02` 就位后，归档旧 app 与 profile `baseline`，固件改为 bringup。

第 5 步（外设）待负责人决定，见"待登记"。AI 建议按外设纵向推进，把 F2 与 F3 合起来排：

- 每个外设依次做：契约 v1 + mock → port 用 C++ 重写这一块 → 改用它的驱动 → 删除这一块的旧包装与 `hal/detail`；
- 顺序：gpio/pwm → can → spi → uart → usb_cdc。

**本地分支**（PR 暂不开，负责人要求先在本地推进）：
- 第 1 步在 `f2/firmware-ci`，从 `f1/ci` 切出；
- 第 2 步的分支先用 merge 合入 `f2/tim2-timebase`，再搬目录；
- 以后开 PR 的顺序：`f1/topic` → `f1/ci` → `f2/firmware-ci` → `f2/tim2-timebase`（merge 提交，保留提交号）→ 第 2 步起的分支。

**Alternatives / Rejected**：
- **原方案 A（新旧接口并存到 F3）**：要多写一层转接代码，port 的 C++ 重写也要推迟。否决。
- **原 plan 的顺序（F2 开头就归档旧 app）**：bringup 就位之前没有可构建的固件。否决，改为第 4 步先建 bringup 再归档。

---

## Decision-20261031-08（固件 CI：符号对照退役，改为段大小报告；HAL 回调符号检查，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（plan.md F2 的 CI 项；负责人同意 F2 第 1 步）
- **Source**：plan.md F2"CI"项；架构 v2 §5.2 规则 16、§5.3；AGENTS.md §4、§6；Decision-20261031-04

**Context**：

- P1–P2.5 的判据是"固件符号与迁移源一致"，基准是 P1 存档的符号表。F2 起固件行为开始改变（TIM2、port 重写、归档旧 app），这个判据不再适用。TIM2 的提交也一直在等它退役。
- 规则 16：覆盖 HAL 弱符号的回调写在 `.cpp` 里却没有 include 对应 HAL 头时，定义会得到 C++ 链接（改名），HAL 的弱实现照旧生效，编译、链接都不报错。port 改用 C++ 之前，需要先有检查。

**Decision**：

1. firmware 作业删除符号对照。`tool/ci/symbols.py` 与 P1 存档保留：纯移动、纯改名的提交（如 F2 第 2 步）仍可在本地用 `symbols.py compare` 自证符号不变。
2. 新增 `symbols.py report`：段大小报告（Markdown），写入作业摘要，并附 `.bin` 的 sha256。
   - 存储区取自 map 文件的 Memory Configuration；
   - 用量与链接器的 `--print-memory-usage` 一致：用到的最高地址减去起始地址；段按运行地址归入存储区，LOAD 段按装载地址归入（`.data` 的初值在 FLASH）；
   - 只是报告，不设门槛。
3. 新增 `arch_check.py callbacks`（规则 16）：
   - 从 port 源码找出全部 `HAL_*Callback` 定义，每个在固件里都必须是强符号（nm 的 `T`）。仍是弱实现（`W`）或没有进入固件的，都报错；
   - 固件里出现被 C++ 改名的 HAL 回调（`_Z…HAL_…Callback`）也报错；
   - CI 对 arm-debug、arm-release 两个固件都检查，port 路径随第 2 步搬目录更新。

**验证**：
- 报告与链接器一致：Release FLASH 100652、RAM_D1 17408、DTCMRAM 91584 字节；Debug FLASH 238096、RAM_D1 86112 字节；
- 回调检查：现有固件 Debug、Release 都是 9 个回调全部生效。反向验证：
  - 把 GPIO 回调挪到不 include HAL 头的 `.cpp`：报"弱实现仍在生效"。被改名的定义没人引用，被 `--gc-sections` 回收了，所以靠强符号检查发现；
  - 把 CAN 错误回调标成 `weak`：报"弱实现仍在生效"。

**Alternatives / Rejected**：
- **段大小设门槛**（如与 `dev` 比较，增长超过阈值即失败）：F2–A 阶段固件变化大，门槛只会频繁误报。暂不设，需要时再加。
- **回调清单写死在 CI 里**：port 增减回调时容易漏改。否决，改为从 port 源码提取。

---

## Decision-20261031-09（板级目录按板一级：`platform/dm_mc02`，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（F2 第 2 步，负责人同意 Decision-20261031-07 的顺序）
- **Source**：架构 v2 §2.1、§3.7、§5.4；plan.md F2 第 2 步

**Context**：

- 架构 v2 规定板级目录按板一级，目录名就是板标识（`platform/dm_mc02`）。现在的目录还是 P2 时的 `platform/st/stm32h7/board_dm`，是"厂商 / 芯片 / 板"三级。
- `platform/st/stm32f4/board_c` 与 `platform/ti` 只是空目录，没有任何入库文件。

**Decision**：

1. `git mv platform/st/stm32h7/board_dm platform/dm_mc02`，生成区（`cubemx/`）随之整体移动，内容不变：
   - `.ioc`、`.mxproject` 里只有相对路径，`ProjectManager.UnderRoot=false`；
   - 板目录里的 CMake 都以 `CMAKE_CURRENT_SOURCE_DIR` 为基准。

   负责人以后用 CubeMX 打开 `platform/dm_mc02/cubemx/mc02_cpp.ioc` 重新生成。
2. 只改 4 处路径：
   - profile `baseline` 的 `BOARD` 改为 `dm_mc02`，与 `board.cmake` 的 `BOARD_ID` 相同；
   - CI 回调检查的 port 路径；
   - `arch_check.py` 的 `platform/` 一级目录白名单由 `st`、`ti`、`mock` 改为 `dm_mc02`、`mock`，与架构 §5.4 一致；
   - OpenOCD 配置里的注释。
3. 验证方式：纯移动，固件的函数与对象符号集合应与移动前完全相同，用 `symbols.py compare` 对比移动前后的 dump（基准是本分支合入 TIM2 之后、移动之前的固件）。

**Alternatives / Rejected**：
- **保留"厂商 / 芯片 / 板"三级**：与架构 v2 不符；同一芯片出现第二块板时再决定共用代码放哪里（§3.7）。否决。

---

## Decision-20261031-10（hal/os 在 DM-MC02 上的实现：TIM2、BASEPRI、任务通知槽，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（F2 第 3 步，负责人同意 Decision-20261031-07 的顺序；第 2、3 点按此前登记的建议执行，负责人可以否决）
- **Source**：Decision-20261031-01 第 5 点、-02 第 4 点、-03 第 2 点、-04；plan.md F2 第 3 步

**Context**：

- hal/os 契约 v1 在 F1 定稿，固件上还没有实现。
- Decision-20261031-02 第 4 点：`Signal` 用 1 号任务通知槽，`configTASK_NOTIFICATION_ARRAY_ENTRIES` 要改成 2。先查 CubeMX 有没有这一项；没有的话只能写进 `FreeRTOSConfig.h` 的 USER CODE 区，超出规则 7，要登记例外，由负责人决定。
- 查得：CubeMX 6.18.1 的整个参数数据库（`db/`）里都没有 `ARRAY_ENTRIES`。`FreeRTOS.h` 在没有定义时用 `#ifndef` 取默认值 1。
- Decision-20261031-01 第 5 点：调试暂停时是否冻结 TIM2 在 F2 定，当时建议冻结。

**Decision**：

1. 实现放在 `platform/dm_mc02/port/os/`（C++），每个契约头对应一个文件：
   - `clock.cpp`：`now_us()` 读一次 `TIM2->CNT`；
   - `critical_section.cpp`：保存 BASEPRI，用 `BASEPRI_MAX` 抬到 `configMAX_SYSCALL_INTERRUPT_PRIORITY`（优先级 5），然后 `isb`、`dsb`；析构时写回；
   - `signal.cpp`：`pending_`、`waiter_` 在临界区内读写，用 1 号通知槽叫醒任务（中断里用 FromISR 版本加 `portYIELD_FROM_ISR`，按 IPSR 判断上下文）；醒来后以 `pending_` 为准，超时按 µs 核对；误用由 `configASSERT` 拦下（在中断里或临界区内调用 `wait()`、在临界区内调用 `notify()`、两个任务同时等）；
   - port 私有的 `os.hpp` 声明 `port::os::start_clock()`。
2. **通知槽的个数用编译宏统一设置，不改生成区**：板级 CMake 定义 `rtos_definitions`（`configTASK_NOTIFICATION_ARRAY_ENTRIES=2`），同时加进 `cubemx_definitions`（生成代码、内核、USB、port）与 `os_freertos_<板>` 的接口。
   - 它决定任务控制块与 `StaticTask_t` 的大小，所有 include FreeRTOS 头的编译单元都必须一致；
   - `signal.cpp` 用 `static_assert` 检查至少有 2 个槽；
   - 这样不需要第 -02 第 4 点说的 USER CODE 例外。
3. **调试暂停时冻结 TIM2**（`__HAL_DBGMCU_FREEZE_TIM2()`），按 -01 的建议：SysTick 在内核暂停时也停，两者一致，断点恢复后不会集体超时。
4. TIM2 的计数器由 `port::os::start_clock()` 启动，F2 第 4 步由 `hal::init()` 调用。在那之前固件里没有调用方，这一步的函数会被 `--gc-sections` 回收，要到第 4 步的 bringup 才在板上运行。
5. port 链接 `hal_os` 契约（依赖图允许 port → 契约）。

**验证**：
- 固件 Debug、Release 构建无告警（port 带 `-Wextra -Werror`）；
- 用 ninja 的依赖记录核对：Debug、Release 各有 16 个编译单元 include `FreeRTOS.h`，全部带 `-DconfigTASK_NOTIFICATION_ARRAY_ENTRIES=2`；
- 反汇编核对：
  - 临界区是 `mrs BASEPRI` → `msr BASEPRI_MAX, 0x50` → `isb` → `dsb`，析构是 `msr BASEPRI`；
  - `now_us()` 是一次读 `0x40000024`（TIM2_CNT）；
  - `start_clock()` 置 DBGMCU `APB1LFZ1` 的 TIM2 位再启动 TIM2；
  - `notify()` 调用 `vTaskGenericNotifyGiveFromISR` / `xTaskGenericNotify`，下标都是 1；
- 固件符号的变化（Release）只有：`Idle_TCB`、`Timer_TCB`（cmsis_os2.c 里的 `StaticTask_t`）由 92 变为 96 字节，与内核的任务控制块一致；`xTaskGenericNotify`、`xTaskGenericNotifyFromISR`、`xTaskGenericNotifyWait` 变大；
- HAL 回调检查、依赖图、文本扫描、格式、命名（0 处）通过。

**Alternatives / Rejected**：
- **写进 `FreeRTOSConfig.h` 的 USER CODE 区**（-02 第 4 点的原方案）：要为生成区登记例外，而且宏的位置不显眼。改用编译宏，效果相同，不碰生成区。
- **改用 0 号通知槽**：会与 CMSIS-RTOS2 的线程标志、stream buffer 冲突。旧 app 归档后线程标志虽然没人用，但 stream buffer 仍可能被引入。否决。
- **不冻结 TIM2**：断点停住后 TIM2 继续走，SysTick 停着，恢复运行时 µs 超时会集体到期，调试时的行为与正常运行不同。否决。

---

## Decision-20261031-11（启动入口 `boot_*` 与 `hal::init()`；生成区只调 `boot_*`，X-09 关闭，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（F2 第 4 步的第一部分；负责人同意 Decision-20261031-07 的顺序）
- **Source**：架构 v2 §3.1"初始化"、§3.3、§6；AGENTS.md §2"USER CODE 区里对 `boot_*` 的调用（改动行登记在 decision.md）"；plan.md F2 第 4 步

**Context**：

- 现在 `main.c` 的 USER CODE 区先调 port 的 `Port_Init()`，再调 `Application_Init()`；`freertos.c` 调 `Application_InitRtos()`，默认任务循环调 `Application_Start()`。头文件是 `config/assembly/Application/Entry.h`，由 config 把 assembly 目录注入生成区的 include 路径（例外 X-09）。
- 架构 v2：生成区只调 `src/boot/boot.h` 的 `boot_*`，`hal::init()` 由 port 实现，assembly 在 `boot_init()` 里调用；生成区不直接调 port。
- 第 4 步的任务运行器与 bringup 需要先确认设计，旧 app 要到 bringup 就位后才归档。启动入口可以先换，旧 app 照常运行。

**Decision**：

1. `src/boot/boot.h`（C 头，`extern "C"`）：
   - `bool boot_init(void)`：外设初始化之后、内核初始化之前；
   - `bool boot_init_rtos(void)`：内核初始化之后、启动之前，创建任务；
   - `void boot_run(void)`：默认任务每拍调用一次，可以为空。

   `boot` target 列出这个头。
2. `src/hal/init.hpp`：`[[nodiscard]] bool hal::init() noexcept`，初始化本板外设与 hal/os 的时基，在 `boot_init()` 里调用一次。
   - DM-MC02 的实现在 `platform/dm_mc02/port/hal_init.cpp`：先 `port::os::start_clock()`，再调迁移期的 C port `Port_Init()`；
   - `Port_Init()` 第 5 步随外设逐个改写后去掉。
3. **生成区的改动行**（只在 USER CODE 区，CRLF 行尾不变）：
   - `Core/Src/main.c`：
     - `USER CODE BEGIN Includes`：`#include "Application/Entry.h"`、`#include "Init.h"` 两行改为 `#include "boot/boot.h"`；
     - `USER CODE BEGIN 2`：`Port_Init()`、`Application_Init()` 两段改为一段 `if (!boot_init()) { Error_Handler(); }`；
   - `Core/Src/freertos.c`：
     - `USER CODE BEGIN Includes`：`#include "Application/Entry.h"` 改为 `#include "boot/boot.h"`；
     - `USER CODE BEGIN RTOS_THREADS`：`Application_InitRtos()` 改为 `boot_init_rtos()`；
     - `USER CODE BEGIN StartDefaultTask`：循环里的 `(void)Application_Start();` 改为 `boot_run();`，`osDelay(1)` 不变。
4. 迁移期的 assembly `entry_legacy.cpp` 改为实现 `boot_*`：
   - `boot_init()` = `hal::init()` + 原 `Application_Init()` 的内容；
   - `boot_init_rtos()` = 原 `Application_InitRtos()`；
   - `boot_run()` = 原 `Application_Start()`，返回值不再需要。

   删除 `Application/Entry.h` 与 config 向生成区注入 include 路径的那一行，**例外 X-09 关闭**。生成区经 `boot` target 取得 `src/` 的 include 路径。
5. `arch_check.py`：
   - `boot` 从契约层分出来单独成层，只有生成区（vendor）与 assembly 可以依赖它；
   - 文本扫描加入规则 7 的 include 部分：生成区（`cubemx/`，`Drivers/`、`Middlewares/` 除外）的 `#include "…"` 只能指向生成区自己的头，或 `boot/boot.h`，或 X-01 的 `UsbCdc.h`。规则 7 中"USER CODE 区只调 `boot_*`"的部分靠本条登记的改动行与评审把关。
6. 行为变化：启动时多启动了 TIM2（hal/os 时基），其余与原来相同。负责人上板确认旧固件照常运行。

**上板验证**（2026-10-31，记录见 `docs/ai/decisions/2026-10-31-F2-启动入口上板验证/`）：
- 烧录前先只读备份板上固件：与 2026-10-26 的存档逐字节相同。备份放在仓库外的 `foray_mcu_archive/2026-10-31_DM-MC02_flash_before_f2/`；
- 烧录 arm-debug 固件，`Verified OK`；
- 不停核读取：
  - TIM2 1 s 增加约 100 万，与 RTOS 节拍的增量一致；调试冻结位已置；
  - 调度器运行，共 6 个任务；TaskManager 为 RUNNING，任务在内核启动前创建，3 个任务全部创建成功；
  - 栈余量充足；
  - PC 采样不在 `Error_Handler`；
  - BMI088 陀螺、加速度计的采样序号按 2 kHz、1.6 kHz 增长。

  旧固件照常运行。

**Alternatives / Rejected**：
- **等任务运行器与 bringup 一起换**：一次改动太大，出问题时不好定位。否决，先单独换入口。
- **`hal::init()` 等第 5 步的契约写法定了再加**：三种写法里它都是同一个自由函数，不受写法影响。否决。

---

## Decision-20261031-12（任务运行器、bringup 能力与 profile，第一个 topic，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（F2 第 4 步的第二部分；负责人选定 AI 推荐的三点：step 用函数指针、任务栈静态分配、公开 `TopicBase::add_waiter()`）。任务运行器于 2026-12-04 按 Decision-20261204-02 第 2 条移入框架（阶段 G3），位置与写法见 Decision-20261205-01
- **Source**：架构 v2 §3.4、§3.5、§3.6；plan.md F2 第 4 步；Decision-20261031-05 第 9 点、`app/topics/README.md`"待第一个 topic 加入时处理"

**Context**：

- 架构 v2 §3.5 只定了任务表的内容（名称、栈、优先级、触发方式、按顺序调用的 step）与"运行器用 FreeRTOS 原生 API、巡检栈水位"，没有定写法。
- 按 topic 触发的任务要在 topic 上登记自己的 `Signal`，而现在只有订阅者能登记（-05 第 9 点）。
- bringup profile 不含 RM 能力，但它的行为（发布、订阅、统计）按架构属于能力，不能写进组合根；它用的 topic 也必须定义在 `app/topics`（规则 17）。

**Decision**：

1. **topic**：`TopicBase::add_waiter(hal::os::Signal &)` 改为公开，供任务运行器登记。语义不变：占一个等待槽，重复登记不占新槽，槽满返回 false。
2. **任务运行器**（`app/common/task_runner.hpp`，命名空间 `common`，只有头文件，用 FreeRTOS 原生 API）：
   - `using Step = void (*)(hal::os::Microseconds now)`。组合根用普通函数（或不捕获的 lambda）调能力对象；同一个任务的各 step 拿到同一个 `now`（本轮开始的时刻）；
   - `TaskSpec{名称, 栈（字）, 优先级, 触发方式, step 列表}`，每个任务最多 `MAX_STEPS`（8）个 step，第一个 `nullptr` 之后的忽略。任务表是组合根里的 `constexpr std::array<TaskSpec, N>`；
   - 触发方式：
     - `common::every_ms(周期)`：`xTaskDelayUntil`；错过周期计入 `overrun_count`；
     - `common::on_topic(topic)`：运行器的 `Signal` 经 `add_waiter()` 登记到 topic，`wait(WAIT_FOREVER)` 醒来就跑一轮。多次发布可能合并成一轮，step 用 `update()` 读最新值；
   - `TaskRunner<TASKS>`：任务表作模板实参（`template <const auto &Tasks>`）：
     - 任务数与栈总字数在编译期求出；
     - 任务表在编译期检查（`static_assert`）：有名字和 step、栈不小于 `configMINIMAL_STACK_SIZE`、优先级在范围内、周期换成节拍后不为 0、按 topic 触发时给了 topic；
     - 栈、任务控制块、`Signal` 都是成员，用 `xTaskCreateStatic`，不用堆；
     - 全部成员初值为零，作全局对象时放在 `.bss`，不占 Flash 的初值空间。最初的写法是构造时传入任务表的指针，结果整个对象（含 2 KB 栈）进了 `.data`，所以改为模板实参；
   - 三个入口，分别对应 `boot_*`：
     - `init()`（`boot_init`）：登记 topic 等待者。等待槽满是唯一的运行期失败；
     - `start()`（`boot_init_rtos`）：创建任务；
     - `sample_stack_health(now)`（`boot_run`，1 Hz）：读各任务的栈高水位；
   - 观测：每个任务的运行轮数、单轮最长耗时、错过周期次数、剩余栈（字），调试器可读。
3. **bringup 能力**（`app/bringup`，target `app_bringup`，新增一级目录 `bringup`，命名空间 `bringup`）：
   - `Heartbeat`：每轮发布一次 `topics::bringup::heartbeat`（序号 + 发布时刻）；
   - `Monitor`：每轮用 `update()` 读心跳，统计收到次数、丢失次数（`lost_count()`）、乱序、延迟（本轮时刻 − 发布时刻）的最大值和超过 `Config::latency_limit_us` 的次数；
   - 不依赖 RTOS。宿主测试暂时在测试里直接编译 `app/bringup` 的源码（与 X-10 相同的做法），旧 app 归档后 `app/` 再加入宿主构建。
4. **第一个 topic**（`app/topics`）：
   - `bringup.hpp`（`Heartbeat` 消息与 `heartbeat` 实例）、`all.hpp`（`topics::ALL`，全部 topic 的 `const TopicBase *`）；
   - INTERFACE target `app_topics`，只依赖 `middleware_topic` 与 `hal_os`。`arch_check.py` 新增 `topics` 层，只能依赖 middleware 与契约，能力、运行器与组合根都可以依赖它；
   - **命名**：`tool/ci/naming.py` 不对 `app/topics/` 下的全局变量要求 `g_` 前缀，topic 实例按清单命名（架构 §9.2）。清单头里的全局变量只能是 topic 实例，`ALL` 是编译期常量，按常量规则大写。
5. **profile `bringup_dm_mc02`**：
   - `profile.cmake`：板 `dm_mc02`，能力 `bringup`；
   - `params.hpp`：`Monitor` 的配置，只含数据；
   - 组合根 `config/assembly/bringup_dm_mc02.cpp`：构造 `Heartbeat`、`Monitor` 与运行器，定义任务表，实现 `boot_*`；
   - 任务表：
     - `heartbeat`：1 ms 周期，优先级 25；
     - `monitor`：按 `bringup.heartbeat` 触发，优先级 26。

     读者优先级高于写者，正好是 Decision-20261029-02 修好的情形。CubeMX 的默认任务是 24，只调 `boot_run`。
   - `config/CMakeLists.txt` 按 profile 选组合根：`baseline` 仍用 `entry_legacy.cpp`，其他 profile 用 `assembly/<profile>.cpp`，链接 `CAPABILITIES` 列出的 `app_<能力>`。
6. **preset**：`arm-debug`、`arm-release` 改为 `bringup_dm_mc02`。`baseline` 在第 4 步归档前仍可用 `-DPROFILE=baseline` 构建。CI 的固件路径改为 `firmware_*.elf`，不写死 profile。
7. **待定**：F2 验收的"中断里发布的 topic 能被阻塞等待的任务收到"。现在没有不改生成区就能挂接的空闲中断源（TIM1 的周期回调在生成的 `main.c` 里，SysTick 钩子要改 CubeMX 配置，EXTI 只给 BMI088 的两个引脚）。方案另行提出，由负责人决定。

**验证**：
- 宿主：ctest 23/23（新增 `bringup`；`topic` 补"直接登记的 Signal"）；
- 编译期检查：任务表写错的 5 种情况（没有 step、栈太小、优先级等于空闲任务、优先级越界、周期为 0）都编译失败，报错指明原因；
- 固件 Debug、Release 无告警；`g_runner` 在 `.bss`；依赖图、HAL 回调、文本扫描、格式、命名检查通过。关掉 naming.py 的豁免时，`heartbeat` 会被报出来；
- `baseline` 仍可用 `-DPROFILE=baseline` 构建；
- **上板**（2026-10-31，记录见 `docs/ai/decisions/2026-10-31-F2-bringup上板验证/`）：
  - 心跳 1 kHz，没有错过周期；
  - monitor 的运行轮数与 heartbeat 相同，收到全部心跳，丢失、乱序都是 0，最大延迟 9 µs；
  - 两个任务的栈各剩一半以上；
  - PC 采样都在空闲任务里。

**Alternatives / Rejected**：
- **step 用"函数指针 + 上下文指针"**：任务表里要多一列 `void *`，组合根还要做类型转换。否决。
- **任务栈用 FreeRTOS 的堆**（`xTaskCreate`）：违背"无堆分配"。否决。
- **运行器内部建一个类型擦除的订阅者来等 topic**：要为每种消息类型实例化，或者另写一套等待接口。公开 `add_waiter()` 一处就够了。否决。
- **bringup 的行为写在组合根里**：组合根只做构造、注入、任务表与入口（§3.6），topic 也只能在 `app/topics` 定义。否决。

---

## Decision-20261031-13（归档旧能力代码：tag `archive/pre-rebuild`，X-04、X-10 关闭，Accepted）

- **Date**：2026-10-31
- **Status**：Accepted（F2 第 4 步的最后一部分；负责人同意"按 AI 的方案做 4c"）
- **Source**：plan.md F2 第 4 步"归档旧能力代码"；Decision-20261027-01（能力在阶段 A 重建，从 tag 取参考）

**Context**：

- bringup profile 已经就位，preset 默认构建它（Decision-20261031-12），并已上板验证。旧 app（迁移源的 imu、chassis、gimbal、remote、tasks、TaskManager）只剩 profile `baseline` 在用。
- 旧 app 带着三项例外：X-04（任务外壳用 CMSIS-RTOS2）、X-08 的 6 处原子读改写、X-10（集成测试直接编译 app 源码）。它们还让 `app_common` 依赖 `app_tasks`，让 `app/` 无法加入宿主构建。

**Decision**：

1. **打 tag**：在分支 `f2/bringup` 的末端（`9c11546`，旧 app 与 `baseline` 仍可构建）打附注 tag `archive/pre-rebuild`。阶段 A 重建能力时从 tag 取参考。
   - PR 都用 merge 提交合入，所以这个提交会留在 `dev` 的历史里；
   - tag 随这批分支一起推送。
2. **删除**：
   - `app/{imu,chassis,gimbal,remote,tasks}`；
   - `app/common/task_manager.*`；
   - `config/assembly/entry_legacy.cpp`；
   - `config/profiles/baseline/`；
   - `config/CMakeLists.txt` 里 `baseline` 的分支；
   - 宿主测试：底盘集成测试（`chassis_controller`、`controller_equivalence`、`mock_*` 共 6 项）及其专用的支持文件（`mock_motor.*`、`task_runtime_stub.cpp`、`shadow/`），以及 `bmi088_acquisition` 中测旧 app 的两段。

   `bmi088_acquisition` 删掉的两段：
   - `ImuDataReadyMailbox`（`app/tasks`）：被 `utils` 的 `LatestValue` 与 topic 取代；
   - `ImuDiagnostics` 的采集（`app/imu`）：随 IMU 能力在阶段 A 重建。

   BMI088 驱动本身的测试全部保留。
3. **`app/` 加入宿主构建**：
   - `app_topics`、`app_bringup` 在宿主上编译；
   - `app_common`（任务运行器，要 RTOS）只在固件构建里定义，改为 INTERFACE（只有头文件）；
   - `bringup` 测试改为链接 `app_bringup`，不再直接编译源码。
4. **迁移期构建开关（X-14）**：
   - `IMU_ENABLE_DIAGNOSTICS` 已经没有使用者，删除；
   - `BMI088_GYRO_BANDWIDTH_REGISTER` 留给 BMI088 驱动，驱动改写时改为 `Config` 参数；
   - `app_library()` 不再链接 `legacy_build_options`。
5. **`arch_check.py`**：
   - 删除 `app_tasks` 层与"`app_common` → `app_tasks`"的放行边；
   - 能力（`app`）不得依赖 `app_common`：任务运行器带 RTOS 头，规则 10；
   - app 白名单去掉 `tasks`、`debug_comm`；
   - 原子读改写的放行只剩 `dji_motor.cpp`（X-08）；
   - 条件编译的放行只剩 `BMI088_GYRO_BANDWIDTH_REGISTER`；
   - 文本扫描加入规则 10：`src/`、`app/` 中只有 `app/common` 可以 include FreeRTOS 与 CMSIS-RTOS 的头。
6. **例外**：X-04、X-10 关闭；X-08 只剩 `dji_motor.cpp` 的 2 处；X-14 只剩陀螺带宽。
7. **验证方式**：bringup 固件不链接旧 app，归档前后它的函数与对象符号应完全相同，用 `symbols.py compare` 对比。

**Alternatives / Rejected**：
- **保留旧 app，只移出构建**：留在树里的旧代码会被误用，也让 CI 的检查规则一直带着放行。否决，删除并以 tag 保存。
- **保留 `bmi088_acquisition` 里的邮箱与诊断两段，把头文件挪进 test/**：等于在测试目录里维护一份旧 app 代码。否决。

---

## Decision-20261101-01（hal 契约 v1 用句柄类写法；F2 第 5 步按外设纵向推进，Accepted）

- **Date**：2026-11-01
- **Status**：Accepted（负责人 2026-11-01："全部按照你认为的最优的方式就行，我想象中的架构就是文档那样"，由 AI 按建议推进，负责人事后学习、审阅）。2026-11-01 已上板验证（`docs/ai/decisions/2026-11-01-F2-外设上板验证/README.md`）。"句柄类"写法于 2026-12-04 被 Decision-20261204-02 第 3 条取代：硬件契约改回自由函数 + 不透明句柄（阶段 G2）
- **Source**：待登记中的"F2 第 5 步（外设）怎么做"与"hal 契约的写法与谁来写"；Decision-20261031-07 第 5 步；Decision-20261031-12 第 7 点（中断里发布的验收）
- **修订**：架构 §3.1 的示意写法（命名空间 + 自由函数）；Decision-20261027-01 第 5 点"自由函数 + 不透明句柄"中的"自由函数"改为"句柄类的成员函数"。不透明句柄、链接期绑定、没有虚函数不变。**这是对负责人骨架答复的一处偏离**，理由见 Reason，负责人可以改回甲。

**Context**：

- 第 5 步要定稿 `src/hal` 契约 v1，用 C++ 重写 port，删除 `src/hal/detail`（X-07）。三种写法（甲：命名空间 + 自由函数；乙：静态类；丙：句柄类）的对比见待登记的原文，运行开销、mock、链接方式都相同，差别在调用形式与句柄能否被随意读写。
- 负责人的草稿 `src/hal/temp/can.hpp` 把类型都收进 `class Can`，方向与乙、丙一致。
- 旧 C port 自己定义了 9 个 HAL 回调，同一外设的新旧 port 不能并存（-07）。
- F2 验收要求"中断发布的 topic 能被阻塞等待的任务收到"，不改生成区就能挂接的中断只有 BMI088 的两个数据就绪 EXTI（-12 第 7 点）。

**Decision**：

1. **写法：丙，句柄本身是类**：
   - 每类外设一个句柄类：`hal::Gpio`、`hal::Pwm`、`hal::Can`、`hal::Spi`、`hal::Uart`、`hal::UsbCdc`，头文件 `src/hal/<外设>.hpp`；
   - 句柄只有一个私有编号 `index_`（`std::uint8_t`），`constexpr explicit` 构造。编号由 `board.hpp` 给出，驱动与能力读不到也改不了；句柄可拷贝，驱动按值存进自己的 `Config`；
   - 成员函数由 port 实现，宿主测试由 `platform/mock` 实现，一次构建只链接其中一份；
   - 全板只有一份、不需要句柄的用自由函数：`hal::init()`、`hal::os::now_us()`。规律与 hal/os 相同：多实例的用类（`Signal`），单例的用自由函数；
   - 结果、帧、统计等类型收在类里（`hal::Can::Frame`、`hal::Can::SendResult`），枚举只定义一份；
   - 中断回调统一为 `hal::Callback`（`void (*)(void *context) noexcept`，`src/hal/callback.hpp`），在框架中断里执行，只做取数据、发布 topic、`notify()`；
   - 时间参数用 `hal::os::Microseconds`；`src/hal/time.hpp` 随驱动改用 `hal::os::now_us()` 删除（Decision-20261031-01 第 4 点）；
   - 每个成员函数注明：在任务还是中断里调用、是否阻塞、必选还是可选。
2. **可选能力**（架构 §3.1"能力分级"）：
   - 可选的成员函数在不支持时返回 `UNSUPPORTED`（或 `false`），板级用 `board.hpp` 的 `constexpr` 常量声明，如 `board::SPI_ASYNC`；
   - 要求可选能力的驱动给出编译期常量（如 `device::Bmi088::REQUIRES_SPI_ASYNC`），组合根 `static_assert`；能回退的驱动在运行期回退（WS2812 遇到 `UNSUPPORTED` 改用阻塞发送）。
3. **`board.hpp`**：`platform/<板>/board/board.hpp`，命名空间 `board`，只 include `hal/*.hpp`：
   - 物理资源句柄（`board::CAN_1`、`board::SPI_IMU_GYRO`、`board::PWM_BUZZER` 等）、每类外设的个数与能力常量；
   - 只有组合根与本板的 port 能看到（`board_<板>` 的 include 路径只开到 `board/`），规则 1 的 `board.hpp` 部分由依赖图与文本扫描检查；
   - port 用 `static_assert` 核对自己的外设表与 `board.hpp` 的个数一致。
4. **第 5 步按外设纵向推进，F2 与 F3 合排**。每个外设依次做完：契约 v1 + mock → port 用 C++ 重写 → 改用它的驱动 → 删除旧包装与 `hal/detail` 的对应文件 → 宿主测试。顺序与本地分支：
   - `f2/gpio-pwm`：gpio、pwm；驱动 buzzer、BMI088 加热；
   - `f2/can`：can；驱动 DJI 电机（X-08 的原子读改写一并去掉）；
   - `f2/spi`：spi；驱动 BMI088、WS2812（X-14 的陀螺带宽改为 `Config` 参数）；
   - `f2/uart`、`f2/usb-cdc`：uart、usb_cdc（X-01 的 `UsbCdcPort_Handle*` 保留为 port 的 C 接口）；
   - `f2/port-cleanup`：删除 PortKit、`hal/time.hpp` 与 DWT 时基、`hal/detail`、`Init.h`（X-07 关闭）。
5. **port**：C++，每个外设一个 `.cpp`，覆盖 HAL 回调的文件 include 对应 HAL 头（规则 16）。PortKit 拆分：
   - 队列 → `concurrency::SpscQueue`；
   - 临界区 → `hal::os::CriticalSection`。已核对生成代码：全部外设中断（FDCAN、SPI、UART、DMA、BDMA、EXTI、OTG_HS）都在优先级 5，即框架线上，BASEPRI 能屏蔽它们；
   - 中断通知 → port 私有的 `Notifier`（回调 + 上下文，在临界区内设置）；
   - D-cache 维护 → port 私有的 `cache.hpp`。
6. **mock**：`platform/mock` 实现全部 hal 契约，测试控制接口在 `mock_hal.hpp`：按编号注入输入（CAN 帧、UART 字节、GPIO 电平与中断）、检查输出（发出的帧、PWM 设定、写出的字节），SPI 由测试登记设备应答函数，异步传输由测试决定何时完成。驱动的宿主测试改用 mock，删除测试里的 C ABI 桩。
7. **中断里发布的验收**：用 BMI088 陀螺仪的数据就绪中断（2 kHz）。bringup 能力在 GPIO 中断回调里发布 topic，按 topic 触发的任务统计条数、丢失与延迟。BMI088 要先由驱动配置好才会产生中断，所以随 `f2/spi` 之后的 bringup 检查一起做。
8. **谁来写**：AI 写，负责人事后审阅与学习（负责人 2026-11-01）。负责人的草稿 `src/hal/temp/can.hpp`（未入库）由 `src/hal/can.hpp` 取代，草稿里的 `QUEUED_FULL` 按旧代码改回 `QUEUE_FULL`，`MAX_DATA_LENGTH` 收进类里，避免以后 uart 等外设的同名常量在 `hal` 命名空间冲突。

**Reason**（为什么不按 Decision-20261027-01 第 5 点的字面写成自由函数）：
- 句柄的不透明由编译器保证：编号是私有的，甲、乙的句柄编号是公开字段；
- 与已经定稿的 hal/os 是同一套规律（`Signal` 是类、`now_us()` 是自由函数），以后加外设不用再选写法；
- 调用最短（`config_.bus.send(frame)`），IDE 能直接列出一个外设能做什么；
- 与负责人草稿的方向一致；
- 代价：类不能再打开，可选能力只能写在类里（不支持的板返回 `UNSUPPORTED`）；成员函数经 `this` 取编号，多一次内存读取，可以忽略。

**Alternatives / Rejected**：
- **甲（命名空间 + 自由函数，架构原文）**：完全可行，可选能力能拆到单独的头文件；但句柄编号是公开字段。负责人更看重这两点时可以改回，改动是机械的（成员函数改为以句柄为第一个参数的自由函数）。
- **乙（静态类）**：没有甲的灵活，也没有丙的封装。否决。
- **新旧接口并存到 F3（原方案 A）**：要多写一层转接代码，原因见 -07。否决。
- **中断发布用软件触发的 EXTI 或改 CubeMX 配置腾出一个定时器**：前者要为测试加一条只在 bringup 用的路径，后者要改生成区。BMI088 的数据就绪中断是阶段 A 的 IMU 能力本来就要用的路径。否决。

---

## Decision-20261101-02（F3：lib/estimate 去掉对 BMI088 驱动的依赖，X-17 关闭；规则 14 生效，Accepted）

- **Date**：2026-11-01
- **Status**：Accepted（负责人 2026-11-01 授权 AI 按最优方式推进，同 Decision-20261101-01）
- **Source**：plan.md F3"`src/lib/estimate` 去掉对 BMI088 驱动的依赖（POD 入参）；框架开启 `-Wdouble-promotion`"；架构 §7"框架阶段必须处理的已知问题"；例外 X-17、X-06

**Context**：

- `lib/estimate/imu_body_mapping` include BMI088 驱动的头，把驱动的样本记录换算成机体系的角速度、加速度，是 lib → driver 的反向依赖（依赖图检查单独放行）；它也是 Cortex-M0+ 框架构建跳过 `lib_estimate` 的原因（X-17）。这些函数目前没有使用者。
- 规则 14（框架开启 `-Wdouble-promotion`）还没有生效。

**Decision**：

1. `imu_body_mapping` 只保留与传感器无关的部分：`AxisMapping`、`is_valid_axis_mapping`、`map_sensor_vector_to_body`（三维 float 向量），新增 `IDENTITY_AXIS_MAPPING`。删除：
   - `gyro_record_to_body`、`accel_record_to_body`（以驱动的样本记录为参数）；
   - `BMI088_SENSOR_TO_BODY`：安装方向是整车参数，阶段 A 由 IMU 能力的 `Config` 接收，profile 给值；
   - 关于 BMI088 量程的两条 `static_assert`：EKF 标度假设由阶段 A 的 IMU 能力检查。
   陀螺的 rad/s 换算移到驱动：`Bmi088Gyro::to_radians_per_second()`（与原实现逐位一致：先 `to_dps` 再乘 `DEG_TO_RAD`）。
2. `lib_estimate` 不再链接 `driver_bmi088`，依赖图检查删除这条放行边；Cortex-M0+ 框架构建编译全部框架 target，**X-17 关闭**。
3. **规则 14 生效**：`framework_library()`、`utils_library()` 加 `-Wdouble-promotion`（随严格告警即为错误）。实测只有 `vqf.cpp` 有隐式提升（18 处，都是有意的双精度计算），按 X-06 单独对这个文件关掉。
4. X-06 要求的"目标没有双精度 FPU 就报错"的检查推迟到阶段 B（第一块没有双精度 FPU 的板，F407）：现在的写法要么在 `src/` 里写 `#if`（规则 9），要么让 Cortex-M0+ 的框架构建失败，而现有的唯一固件目标（Cortex-M7）有双精度 FPU。阶段 B 在板级 CMake 声明 FPU 能力，由组合根检查。

**验证**：宿主测试新增 `axis_mapping`（合法与不合法的映射、原地映射）；Cortex-M0+ 构建 14 个框架静态库，没有原子读改写的库调用；三套构建里 `-Wdouble-promotion` 只报 `vqf.cpp`。

**Alternatives / Rejected**：
- **把 BMI088 专用的换算留在 lib，改成以 POD 为参数**：换算本身依赖驱动的量程常量，放进 lib 仍要复制驱动的知识。换算属于驱动，组合属于 IMU 能力。否决。
- **规则 14 的豁免按 target（整个 `lib_estimate`）**：会把 EKF、滤波器里的意外提升一起放过。否决，按文件豁免。

---

## Decision-20261101-03（bringup 固件加入外设检查；中断里发布 topic 的验收；任务运行器的 topic 超时，Accepted）

- **Date**：2026-11-01
- **Status**：Accepted（负责人 2026-11-01 授权 AI 按最优方式推进，同 Decision-20261101-01）。2026-11-01 已按检查清单上板验证（`docs/ai/decisions/2026-11-01-F2-外设上板验证/README.md`）：中断里发布的 topic 叫醒阻塞等待的任务，F2 验收项满足
- **Source**：plan.md F2 验收"中断发布的 topic 能被阻塞等待的任务收到"、F3"bringup 固件加入各驱动的检查"、F4"用框架写一个最小示范：IMU 驱动 → 姿态 topic → USB 输出"；Decision-20261101-01 第 7 点；架构 §3.5、§3.6

**Decision**：

1. **bringup 能力加入外设检查**（`app/bringup`，仍是框架验证用，不含 RM 业务）：
   - `ImuCheck`：板载 BMI088。两个数据就绪中断（GPIO 外部中断）与 SPI 事务完成中断在**框架中断里发布** `bringup.imu_event`（累计次数与时刻）；IMU 任务按它触发，把事件交给驱动、收割样本、换算到机体坐标系、喂 VQF，限频发布 `bringup.imu`（角速度、加速度、四元数、温度）；加热器按温度恒温（PWM）。报告事件数、样本数、中断发布到任务读到的延迟（最大值与超限次数）。这就是 F2 验收的"中断里发布"，也是 F4 的最小示范与阶段 A IMU 能力的起点；
   - `CanCheck`：每条总线一个，**只收不发**（接在整车上也不会让电机动），统计帧数、见过的 DJI 反馈标识符、port 的计数；
   - `SbusCheck`：UART → SBUS 解析 → 发布 `bringup.sbus`；
   - `UsbReport`：USB 虚拟串口回显收到的字节，10 Hz 输出一行状态（心跳、IMU、SBUS），是 F4 示范的输出端；
   - `Indicator`：上电蜂鸣器响两声（PWM），板载 RGB 灯按状态闪烁（SPI 发送）：IMU 在更新为绿、只有心跳为黄、都停为红。
2. **能力的 `Config` 分两部分**：组合根注入的依赖（驱动对象的指针、引脚等句柄）与 profile 给的 `Parameters`（只含数据，写在 `params.hpp`）。`params.hpp` 不能 include `board.hpp` 与驱动对象，依赖由组合根组装（架构 §3.6）。
3. **任务运行器**：`common::on_topic(topic, timeout_ms)` 新增可选的超时：超过这么久没有发布也运行一轮（`TaskStatus::timeout_count` 计数）。IMU 任务用 1 ms：数据就绪中断开始之前，驱动的初始化要按时间推进。
4. **任务表**（组合根）：`imu`（按 `bringup.imu_event`，1 ms 超时，优先级 28）、`monitor`（26）、`heartbeat`（1 ms，25）、`io`（5 ms，20：CAN、SBUS、USB 报告、指示）。
5. **规则 4 的检查生效**：`config/profiles/*/params.hpp` 只能 include 能力的头（`app/` 下除 `topics`、`common` 外的一级目录）与标准库头（`arch_check.py scan`）。
6. 能力也加 `-Wdouble-promotion`（`app_library()`），与框架一致。

**影响**：
- Flash 与 RAM：Release 的 `.text` 约 87 KB；`.data` 由约 0.4 KB 增至约 5 KB——几个全局对象（BMI088 驱动、`ImuCheck` 里的 VQF、加热器等）有非零初值，整个对象带 Flash 初值。1 MB Flash 上可以接受；以后在意时可改为 `init()` 里赋值。
- USB 在内核启动后才由生成区的默认任务初始化（`MX_USB_DEVICE_Init`），`UsbReport::init()` 不要求 USB 就绪。

**验证**：宿主测试新增 `bringup_imu`（SPI 替身扮演 BMI088、GPIO 替身触发数据就绪：初始化、中断里发布、样本换算与 VQF、限频、加热器、延迟超限）与 `bringup_io`（CAN 只收、SBUS 跨段拼帧与失控保护、USB 状态行格式与回显、蜂鸣器两声与灯的三种状态、定点格式化）；固件 Debug、Release 构建、依赖图、回调、文本扫描、格式、命名通过。上板验证见 2026-11-01 的记录：首轮发现 `ImuCheck` 的延迟在任务醒来后、读 topic 前又有新发布时得负值并计入 late，改为用 `bringup.imu_event` 里的发布时刻（`published_us`），宿主测试补上这个情形；探测脚本的速率与 monitor 判定一并修正。修正后探测 20/20。

**Alternatives / Rejected**：
- **IMU 任务按 1 kHz 周期运行**：2 kHz 的陀螺数据就绪会被合并一半，也验证不了"中断里发布"。否决。
- **SPI 完成中断直接叫醒任务的 `Signal`，不经 topic**：任务只能等一个触发源；三个中断都发布同一个 topic 最简单，发布在临界区内完成，多个中断共用一个发布者是安全的。否决。
- **CAN 检查发送探测帧**：没有其他节点时帧得不到应答，接在整车上又可能干扰电调。否决，只收。

---

## Decision-20261101-04（板级目录改为"厂商 / 板"两级：`platform/st/dm_mc02`，Accepted）

- **Date**：2026-11-01
- **Status**：Accepted（负责人 2026-11-01："dm_mc02 移动到 st 里面就行"）
- **Source**：负责人要求；修订 Decision-20261031-09（按板一级）与架构 §2.1、§3.7、§5.4

**Context**：

- Decision-20261031-09 把 `platform/st/stm32h7/board_dm`（厂商 / 芯片 / 板三级）改成了 `platform/dm_mc02`（按板一级）。
- 负责人要求板级目录放在厂商目录下。以后的板（F407 C 板、TI 的板）按厂商归类，同一厂商的共用代码也有地方放。

**Decision**：

1. `git mv platform/dm_mc02 platform/st/dm_mc02`，生成区（`cubemx/`）随之整体移动，内容不变（`.ioc`、`.mxproject` 只有相对路径；板目录里的 CMake 都以 `CMAKE_CURRENT_SOURCE_DIR` 为基准）。负责人以后用 CubeMX 打开 `platform/st/dm_mc02/cubemx/mc02_cpp.ioc`。
2. 布局为"厂商 / 板"两级，不再有芯片一级：`platform/<厂商>/<板标识>/{cubemx,port,board}`。板标识（`BOARD_ID`，target 名的后缀）仍是 `dm_mc02`；profile 的 `BOARD` 是 `platform/` 下的路径 `st/dm_mc02`。同一厂商的板之间要共用代码时，再登记放在 `platform/<厂商>/` 下的哪里。
3. 路径改动：
   - profile `bringup_dm_mc02` 的 `BOARD` 改为 `st/dm_mc02`；
   - CI 回调检查的 port 路径；
   - `arch_check.py`：`platform/` 一级目录白名单改为厂商（`st`）与 `mock`，另加二级白名单（`st` 下只有 `dm_mc02`）；`board.hpp`、`extern "C"`、生成区 include 的路径匹配改为允许厂商一级；
   - 板内头文件的保护宏随路径改名（`PLATFORM_ST_DM_MC02_…`；`UsbCdc.h` 的保护宏还是 P2 前的旧路径，一并改正）；
   - OpenOCD 配置里的注释。
4. 验证方式：纯移动加路径改写，固件的函数与对象符号集合应与移动前完全相同（`symbols.py compare`），Release 的 `.bin` 应逐字节相同。

**Alternatives / Rejected**：
- **恢复"厂商 / 芯片 / 板"三级**（`platform/st/stm32h7/dm_mc02`）：负责人只要求放进厂商目录；芯片一级在只有一块 H7 板时是空层级。否决。

---

## Decision-20261101-05（BMI088 加热改为模型预测：两级预热 + 平台校正加热器强度 + 前馈 PI 恒温；丢失功能 L6 提前到 F3，Accepted）

- **Date**：2026-11-01
- **Status**：Accepted（负责人 2026-11-01："提升陀螺仪的初始化速度……之前实测启动慢的原因就是因为陀螺仪温度稳定太慢了"；做法按 Decision-20261101-01 的授权由 AI 决定）。2026-11-01 已上板验证（`docs/ai/decisions/2026-11-01-L6-加热提速上板验证/README.md`）
- **Source**：丢失功能 L6（`docs/ai/decisions/2026-10-26-丢失功能与恢复依据.md` §2）。原计划在阶段 A 的 `app/imu` 能力里做，负责人要求提前；加热控制在驱动层，不需要等能力重建

**Context**：

- 陀螺零偏校准要等温度稳定（旧 app：进入 50 ±0.5 ℃、带内极差 ≤ 0.25 ℃ 并保持 20 s 才开窗），陀螺初始化的时间主要花在加热到稳。
- 现有 `device::Bmi088Heater`（沿用 `a2cfd16`）：45 ℃ 以下固定 200‰ 预热，之后 PI（Kp 10、Ki 1）。2026-11-01 实测（接 24 V，从 36.9 ℃ 复位启动）：3.6 s 就到 50 ℃，但冲到 **56.9 ℃（+6.9 ℃）**，再回落到 48.0 ℃，28 s 才进入并保持 ±0.25 ℃，49 s 才满足旧 app 的校准条件。
- 原因：加热器很强、传感器很慢。200‰ 时读数一个更新周期就涨 9.5 ℃，而 BMI088 的温度寄存器 1.28 s 才更新一次、分辨率 0.125 ℃；只看读数的 PI 看到温度时早已冲过。
- 原固件（源码已丢）的冷启动：24.1 s 到 50 ℃、过冲 +0.375 ℃、111 s 进入并保持 ±0.25 ℃；它在内部估计热源侧温度（升到约 63 ℃ 后回落），据此提前收功率。
- 实测辨识（`foray_mcu_archive/2026-11-01_heater_warmup/`）：从占空比到读数，等价于两级一阶滞后串联——被加热区（时间常数 15.5 s，稳态增益 0.967 ℃/‰）→ 传感器（滞后 0.95 s）→ 每 1.28 s 采样、0.125 ℃ 截断。用这个模型仿真现有算法：过冲 6.0 ℃、±0.25 ℃ 稳定 27.3 s、校准条件 48.7 s，与实测（6.9 ℃、28 s、49.4 s）吻合。
- 加热功率与供电电压的平方成正比：6S 电池 25.2 V → 21 V，功率差 44%。同一组参数必须能承受 ±25% 的加热器强度误差，只按模型一次性开环预热不行（仿真：强度 +25% 时过冲 8 ℃）。

**Decision**：

1. **算法放 `src/lib/control/heater_control.{hpp,cpp}`**（`control::HeaterControl`）：纯算法，输入目标、读数、读数距今的时间、周期，输出占空比，不依赖 hal，宿主测试可以接热模型仿真。`device::Bmi088Heater` 改用它，不再用 PID；BMI088 特有的读数周期（1.28 s）、分辨率（0.125 ℃）由驱动给出。
2. **模型**：`dx1/dt = (K·u + Ta − x1)/τ1`（被加热区），`dx2/dt = (x1 − x2)/τ2`（传感器），读数是 x2 在寄存器更新时刻的截断采样。第一个读数到来时认为各处温度相同（x1 = x2 = Ta = 读数）。
3. **观测器**：由读数跳变锁定寄存器的更新相位，之后每 1.28 s 一次，在更新时刻用"读数 − 模型在那一刻的 x2"修正被加热区与传感器的估计。
4. **两级预热**：
   - 探测级：用预热功率（300‰）加热；每个控制周期向前推演"之后保持在本级目标所需功率时，传感器的最高温度"，到本级目标就收功率，最后一个周期按插值只补到恰好。本级目标 = 当前 + 剩余温差 × 0.7，加热器偏强 25% 也不越过目标。
   - 收功率后等 4 次读数更新，温度停在平台上；**实际温升 / 预测温升**就是加热器强度的修正系数（电池电压、个体差异），之后的预测都乘上它。
   - 逼近级：用修正后的模型瞄准目标下方 0.8 ℃，等 3 次读数更新；最多再补一级。剩余温差不到 0.5 ℃ 时直接恒温。
5. **恒温**：维持功率（模型前馈）+ 比例（16 ‰/℃，对模型估计的传感器温度）+ 积分（1.0 ‰/(℃·s)，对读数，限幅 30‰），上限 100‰，输出四舍五入到 1‰。读数低于目标 2 ℃ 以上（例如加热电源断开又恢复）时按当前读数重新预热，积分不在没电时累积。
6. **接口**：`Bmi088Heater` 在构造时接收 `Bmi088Heater::Config`（本板的热模型 + 可选的控制参数），由组合根从 profile 的 `params.hpp` 注入；DM-MC02 的模型参数写在 `config/profiles/bringup_dm_mc02/params.hpp`。65 ℃ 硬保护、500 ms 样本超时、100 Hz PWM、128 ms 控制周期不变。
7. **整定依据**：Python 原型（不入库）在 144 种情况下搜索参数——加热器强度 ±25%、两个时间常数各 ±10%/±25%、4 种寄存器相位、3 种起点（25 ℃ 冷启动且板子自热升温、37 ℃ 板子降温、37 ℃ 板子升温）。所选参数：标称从 37 ℃ 起过冲 0.125 ℃、14.6 s 进入并保持 ±0.25 ℃；从 25 ℃ 起过冲 0.25 ℃、14.6 s；最坏过冲 0.5 ℃、34.7 s。现有算法在同样情况下过冲 6–9 ℃。
   **上板实测**（`docs/ai/decisions/2026-11-01-L6-加热提速上板验证/README.md`，从 39.5 ℃ 复位）：最高 50.125 ℃（+0.125 ℃）、15.3 s 进入并保持 ±0.25 ℃、35.4 s 满足旧 app 的校准条件；旧 PI 实测为 +6.875 ℃、28.0 s、49.4 s，原固件为 +0.375 ℃、111 s。加热电源断开时控制器判定没电、不修正强度，来电后不冲过头。
8. **范围**：只改加热控制。陀螺校准的 20 s 稳定门控属于阶段 A 的 `app/imu`，温度稳定变快之后再评估缩短。

**Alternatives / Rejected**：
- **保留 PI 只调参数**：读数 1.28 s 一次、升温最快约 7.5 ℃/s，只看读数的反馈避免不了过冲或慢爬。否决。
- **一次性按模型开环预热到目标**：标称很好（过冲 0.25 ℃），加热器强度 +25% 时过冲 8 ℃。否决。
- **二自由度（平滑参考曲线 + 模型前馈 + 反馈）**：仿真试过一轮，最坏情况下稳不进 ±0.25 ℃。否决。
- **测供电电压补偿加热功率**：要先确认板上有没有电压采样并加 ADC 契约；平台校正已经覆盖这部分误差。以后有电压采样时可以作为补充。
- **照搬原固件的做法**：源码已丢，按约定只作行为参考，不做逆向。

**回滚**：revert 本决策的提交，`Bmi088Heater` 回到 PID 实现；`params.hpp` 去掉 `HEATER`，组合根改回只传 PWM 句柄。

---

## Decision-20261101-06（bringup 上电打开板上两路 24 V 输出，Accepted）

- **Date**：2026-11-01
- **Status**：Accepted（负责人 2026-11-01："帮我常态打开板载 24v"）
- **Source**：bringup 接电机做检查（GM6020、DM-J4310）时，电机由板上两路可控 24 V 输出供电；此前每次复位后都要经 SWD 写 `GPIOC_BSRR` 打开

**Context**：DM-MC02 的两路 24 V 输出由 PC14、PC13 控制（`board::POWER_24V_0/1`，高电平打开，2026-11-01 实测），CubeMX 初始化为低（关）。bringup 不碰它们，接在上面的电机没电。

**Decision**：
1. 新增 bringup 能力 `bringup::PowerOutputs`：`init()` 按 profile 参数把组合根注入的输出一次写好（打开或关闭），没有 `step()`。打开的电平由组合根给出（DM-MC02 为高），能力不假定极性。
2. profile `bringup_dm_mc02` 的 `POWER_OUTPUTS` 为打开；组合根在 `hal::init()` 之后第一个初始化它，电机尽早上电（达妙电机上电自检约 1 s）。5 V 输出不动。
3. 安全：达妙电机上电默认失能，大疆电调没有控制帧不出力，bringup 只收不发，打开电源不会让电机动。

**Alternatives / Rejected**：
- **在 port 的 `hal::init()` 里打开**：电源开不开是产品决定，不归平台层。否决。
- **在组合根里直接写 GPIO**：组合根只装配、不含行为（架构 §3.6）。否决。

---

## Decision-20261102-01（达妙电机驱动：启动回读核对后才允许使能；电机组契约加入使能 / 失能，DJI 也要使能才出力，Accepted）

- **Date**：2026-11-02
- **Status**：Accepted（负责人 2026-11-02："你开始写驱动吧"；做法按 Decision-20261101-01 的授权由 AI 决定）
- **2026-11-02 补记**：第 8、9 点（电机组契约 `MotorGroup` 的使能 / 失能、DJI 适配器）已被 Decision-20261102-03 取代：电机组与两个适配器在电机架构 M6 删除，能力改用关节 `device::Joint`，"要先 `enable()` 才出力"的约定由 `Joint` 继承。第 1–7 点仍有效（达妙驱动改为登记到 `CanBus`，状态机不变）
- **Source**：plan.md F3"达妙电机"的驱动一项；协议层 `protocol::DmEsc`（`f3/dm-protocol`）；寄存器回读排查（`docs/ai/decisions/2026-11-01-达妙电机寄存器回读/README.md`）；《DM-J4310-2EC V1.2 减速电机使用说明书》V1.4

**Context**：

- 达妙电机的控制帧按量程（PMAX、VMAX、TMAX）线性映射，量程是电机里的寄存器，可以被调试助手改掉；驱动用的量程与电机里的不一致时，指令与反馈都会被等比例缩放，控制环不会察觉。控制模式同理：MIT 帧发给速度模式的电机，含义完全不同。
- 达妙电机上电默认失能，要发"使能"才出力；出错（过温、欠压、通讯丢失等）后自己退出使能，要"清除错误"再使能。使能、失能、清除错误的帧 ID 跟随电机当前的控制模式（说明书"使能"一节）。
- 电机只在收到发给自己的帧时回一帧反馈（问询式），反馈与寄存器应答都发到 MST_ID。负责人 2026-11-01 已把 ESC_ID 1 的电机的 MST_ID 改为 0x11（约定 MST_ID = ESC_ID + 0x10），回读确认应答从 0x011 回来。
- 反馈帧 D0 是 `ID | 状态 << 4`：ESC_ID 只有低 4 位进反馈，说明书建议 ESC_ID 小于 16。
- 通讯超时保护（寄存器 TIMEOUT，0x09，以 50 µs 计数）只在使能时生效，出厂值未知；写寄存器只改 RAM，不写 flash。
- 现有电机组契约（`device::MotorGroup`）只有 `init`、`process`、`read_state`、`set_torque`、`clear_commands`，没有使能的概念：DJI 电调收到控制帧就出力。

**Decision**：

1. **驱动 `device::DmMotor`**（`src/driver/motor/dm/`，target `driver_motor_dm`）：一条 CAN 总线上最多 4 台达妙电机，用 MIT 模式。只用 `protocol::DmEsc` 编解码；构造时接收 `Config`（总线句柄、型号档案、每台电机的 ESC_ID 与 MST_ID）。
2. **启动核对**（`init()` 不阻塞，`process()` 里逐台推进，请求 20 ms 没有应答就重发，一直重试，电机晚上电也能接上）：
   1. 读控制模式（0x0A）；
   2. 按读到的模式发"失能"，等到一帧反馈：单片机复位时电机可能还在使能状态，先让它停下；
   3. 读 PMAX、VMAX、TMAX（0x15–0x17）；
   4. 写通讯超时（0x09）= 档案值（J4310 为 50 ms，即 1000 个计数），核对回显；
   5. 模式是 MIT、三个量程与档案一致（相对误差 1e-5）、超时回显一致 → `READY`；否则 `MISMATCH`，不允许使能，重新 `init()` 才会再核对。读到的值都在快照里，便于排查。
3. **使能**：`enable(i)` 只在 `READY` 时有效。之后的 `process()` 先发一次"清除错误"，再每周期发"使能"，直到反馈的状态为"使能"才开始发 MIT 帧（Kp = Kd = 0，只给力矩，或 `set_command()` 给完整的 MIT 指令）。"清除错误"之后 2 ms 内收到的反馈不算确认，避免把之前在路上的反馈当成使能成功（Decision-20261102-04 起按接收时刻计，改为 1 ms）。50 ms 内没确认就放弃，记为使能失败。
4. **运行中**：
   - 没有请求出力时，每周期发"失能"作保活，用来取得反馈并确保电机不出力；
   - 使能后反馈出现故障状态 → 撤销请求、转为发"失能"；要再次 `enable()` 才会清错重试，驱动不自动重试；
   - 使能后反馈变成"失能"（电机复位）或 50 ms 没有反馈（离线）→ 撤销请求并重新核对（电机掉电重启后，RAM 里写的超时值会丢）。
5. **一帧属于哪台电机**：帧 ID 等于它的 MST_ID，且寄存器应答的 D0–D1 等于 ESC_ID，或反馈 D0 的低 4 位等于 ESC_ID。所以几台电机共用 MST_ID 也能分开；推荐仍按 ESC_ID + 0x10 设置。
6. **配置检查**（`init()` 拒绝）：
   - ESC_ID 在 1–15 之内且互不相同；
   - MST_ID 不是 0x7FF，低 8 位不等于本组任何 ESC_ID：电机按帧 ID 低 8 位认帧，否则别的电机会把反馈当成发给自己的帧；
   - 数量 1–4，量程有效，超时至少一个计数。
   带宽：每台电机每周期一帧指令加一帧反馈。1 Mbps、1 kHz 时每台约占 26% 总线负载，一条总线建议不超过 3 台。
7. **位置**：反馈位置在 ±PMAX 处回绕（说明书的 float_to_uint 按 16 位截断）。驱动按 65536 个计数累计多圈；`MotorState::angle_degrees` 仍按契约从核对后的第一帧反馈起算。电机掉电重启后，它的位置从 [−π, π] 重新开始，多圈计数可能差 2π 的整数倍；离线期间的运动不做推断。
8. **电机组契约**（`src/driver/motor/`）：
   - `MotorGroup` 加 `enable() -> bool`（全组请求出力：任何一台还不能使能就一台都不使能，返回 false）和 `disable()`（全组撤销请求并清零指令）。`init()` 之后默认不出力；
   - `set_torque()` 在没有请求出力时返回 false，不暂存；
   - `MotorState` 加 `enabled`（已经在出力）与 `fault`（核对不符、电机报故障或使能失败）；
   - `MotorConnection` 加 `master_id`，DJI 不用；
   - `MotorModel` 加 `DM_J4310`（档案：MIT，量程 12.5 rad / 30 rad/s / 10 N·m，峰值扭矩 12.5 N·m，通讯超时 50 ms；最大力矩取峰值与 TMAX 的较小者，即 10 N·m）。
9. **DJI 适配器同样要 `enable()` 才出力**：没有使能时 `set_torque()` 返回 false，但仍发全零保活帧（C610/C620 要收到控制帧才回反馈）；`disable()` 清零指令。`DjiMotor` 本身不变。这样"失能"对所有品牌含义相同，能力可以统一处理失控保护。

**偏离负责人原先说法之处**：plan.md 只写了"回读控制模式与量程，核对后才允许使能"。本决策另外做了三件事：核对前先失能电机；把通讯超时写进电机 RAM；DJI 适配器也改为要使能才出力。改 DJI 的原因：阶段 A 还没开始，现在统一契约代价最小。

**Alternatives / Rejected**：
- **只核对、不写通讯超时**：出厂值或调试助手里的值未知，为 0 时单片机死机后电机会一直保持最后的力矩。写进 RAM 不磨损 flash，掉电恢复原值，代价只是多一次往返。否决只核对。
- **启动时直接按档案的模式发"失能"**：电机若处在别的模式，帧 ID 不对，失能不生效。先读模式。否决。
- **使能失败或故障后驱动自动清错重试**：过流、过温这类故障会被反复清除、反复出力。重试与否是能力的策略。否决。
- **要求每台电机的 MST_ID 各不相同**：按内容区分已经足够，不额外限制已有接线。否决。
- **DJI 适配器保持"收到指令就出力"，`enable()` 为空操作**：两种品牌的"失能"含义不同，能力写失控保护时要区分品牌。否决。

**回滚**：revert 本决策的提交。`driver_motor_dm` 删除；电机组契约回到没有 `enable`/`disable` 的版本；DJI 适配器恢复为收到指令就出力。

---

## Decision-20261102-02（bringup 加入达妙电机检查：取代 CAN1 的只收检查，上电后让电机转一小段，Accepted）

- **Date**：2026-11-02
- **Status**：Accepted（负责人 2026-11-02："先验证 dm 的驱动的正确吧……电机可自由转动无刚性连接，放心测试就行"）
- **Source**：plan.md F3"达妙电机"的 bringup 检查一项；Decision-20261102-01

**Context**：

- `device::DmMotor` 只在宿主机上用模拟电机测过。上板要证明四件事：
  - 回读核对、使能状态机、MIT 指令在真电机上成立；
  - 写进电机 RAM 的通讯超时真的生效；
  - 驱动换算出的速度、位置方向与指令一致；
  - CAN 发送正常（bringup 至今只收不发，CAN 发送没有验证过）。
- 电机在 DM-MC02 丝印 CAN1 上（ESC_ID 1、MST_ID 0x11），由板上 24 V 输出供电。负责人确认电机能自由转动，没有刚性连接。

**Decision**：

1. 新增 bringup 能力 `bringup::DmCheck`（`app/bringup/dm_check.{hpp,cpp}`），持有组合根注入的 `device::DmMotor`（CAN1，一台）。每轮 `step()` 先调驱动的 `process()`，再按阶段推进，上电后只跑一遍：
   1. 核对：等驱动 READY（5 s 内；电机上电自检约 1 s）；
   2. 失能保活 0.5 s：没有使能时也在线；
   3. 使能：200 ms 内确认；
   4. 零力矩 1 s：MIT 全零指令，电机保持使能，记录位置漂移；
   5. 转动 2 s：Kd 1.0 N·m·s/rad、力矩 1.0 N·m，稳态转速不超过力矩 / Kd = 1 rad/s，2 s 最多转 2 rad。看反馈的速度、位置是否朝正方向变。最初用 0.3 N·m、Kd 0.3，上板时减速箱的静摩擦（约 0.1–0.3 N·m）让电机时转时不转，于是按比例加大，限速不变；
   6. 刹车 0.5 s：只留 Kd；
   7. 通讯超时：300 ms 不调 `process()`。电机应按写进去的 50 ms 超时自己失能，报"通讯丢失"（0xD）；驱动看到故障后撤销出力。最初停发期间留在接收队列里的旧反馈，会让驱动在恢复后第一次 `process()` 里还认为电机在线，所以走的是"电机报故障 → 撤销出力"。Decision-20261102-04 给帧加了接收时刻之后，驱动按接收时刻判出离线，改为"离线 → 撤销出力并重新核对"。两种路径检查都接受；
   8. 再使能（先清错）后失能：确认反馈回到"失能"。
   之后一直发失能保活。必过项是第 1、3、4、5、7、8 步的状态机与时限；转动方向另记一项（`motion_ok`），通讯丢失状态也另记，不影响必过项。
2. 电机接线（ESC_ID、MST_ID）与各阶段参数写在 profile 的 `params.hpp`（`DmCheck::Parameters`），转动可以关掉（`spin`）。
3. 原来 CAN1 上的只收检查 `g_can_1` 删去：CAN1 的接收由驱动占住，收发都由本检查验证；CAN2、CAN3 的只收检查不变。
4. 新增任务 `dm`：1 ms 周期，优先级 23：在心跳（25）与 CubeMX 默认任务（24）之下、io（20）之上。
5. 上板探测脚本 `tool/debug/bringup_probe.py` 读 `g_dm_check.report_`，判定结果并列出各阶段测得的值。

**安全**：这一条改变了 Decision-20261101-06 第 3 点的前提。从此 bringup 固件上电后，会让 CAN1 上 ESC_ID 1、MST_ID 0x11 的达妙电机使能并转一小段（≤ 2 rad，≤ 1 rad/s）。总线上没有这台电机时，检查停在核对阶段，不发任何控制帧。bringup 固件装到整车上之前，要把 `params.hpp` 里的 `spin` 关掉，或者去掉本检查。

**Alternatives / Rejected**：
- **只做"使能 → 零力矩 → 失能"**：证明不了指令真的起作用、方向对不对。否决。
- **纯力矩、不加阻尼地转**：空载电机会一直加速到最高转速。加 Kd 后转速有上限。否决纯力矩。
- **停核来模拟通讯中断**：停核会冻住加热 PWM（可能停在高电平，见加热测试的经验），还会停掉别的任务。改为检查自己暂停调用 `process()`。否决停核。
- **经电机组（`MotorGroup<DM_J4310, 1>`）来测**：电机组只给力矩，做不了阻尼转动，也读不到核对值。适配器很薄，已有宿主测试。否决。

**回滚**：revert 本决策的提交，组合根恢复 `g_can_1`，删掉任务 `dm`。

---

## Decision-20261102-03（电机架构：能力只用关节 Joint，品牌驱动挂在每条总线的 CanBus 上，型号做成数据，Accepted）

- **Date**：2026-11-02
- **Status**：Accepted（负责人 2026-11-02："那我没有什么问题了，就按照你自己推荐的来改吧"）。2026-11-02 先以 Proposed 写出方案；负责人追问 CanBus 的适用范围与能否放进 `src/hal` 后补了 D9，随后 D1–D9 全部按推荐通过
- **Source**：负责人 2026-11-02 提出：电机品牌、型号多，管理麻烦、用法不统一；控制要稳定 1 kHz，问引入方便开发的架构会不会降低控制性能
- **方案全文**：[docs/ai/decisions/2026-11-02-电机架构方案/README.md](docs/ai/decisions/2026-11-02-电机架构方案/README.md)

**Context**：现在的电机组（`MotorGroup<型号, N>` + `MotorAdapterFor` + `MotorModel` 枚举）有六个问题：
- 一条总线只能挂一组同型号电机；
- 型号写在类型里，能力代码要知道型号；
- 加型号要改通用代码；
- 只有力矩接口，单位是度、rpm；
- 位置一律从第一帧起算，丢了达妙、GM6020 的绝对位置；
- 安全策略分散在各能力里。

现在没有能力用电机组，改的代价最小。

**Decision（提议）**：
1. 能力只读写关节 `device::Joint`：状态与指令，SI 单位，含方向、外接传动、零点。
2. 每条总线一个 `device::CanBus`：独占接收，按帧 ID 分给登记的品牌驱动，装配时检查 ID 冲突。
3. 品牌驱动（`DjiMotor`、`DmMotor`）改为登记到 `CanBus`、读写关节，各自的状态机保留。
4. 型号做成 `constexpr` 数据（型号目录），删去通用枚举与模板特化。
5. 一条总线只归一个任务，控制环在同一任务里按"收 → 算 → 发"排 step，不经 topic。
6. 组合根用 `static_assert` 检查各总线负载。
7. 集中的安全门能力：急停 / 失控与指令超时。
8. 性能用上板基准验收：重构前后的单轮耗时、周期抖动、反馈到下发延迟，都不劣于重构前。

**待负责人决定**（方案第 5 节，括号里是推荐；D9 为负责人 2026-11-02 追问后补充）：
- D1 指令模式（力矩 + 电机内阻抗）；
- D2 控制计算所在任务（各能力自己的任务）；
- D3 总线能否跨任务共用（不能）；
- D4 位置含义（有绝对编码器的给绝对位置）；
- D5 单位（SI）；
- D6 DJI 混接产品线（能，装配时查冲突）；
- D7 安全（集中：安全门 + 指令超时；急停后人工确认才恢复）；
- D8 名字（Joint）；
- D9 `CanBus` 放在哪一层（`src/driver/can_bus`，hal 契约不变；负责人问过能否放进 `src/hal`，比较见方案）。

**结论**：D1–D9 全部按推荐：
- D1 力矩 + 电机内阻抗；
- D2 控制在各能力自己的任务；
- D3 一条总线只归一个任务；
- D4 有绝对编码器的给绝对位置；
- D5 SI 单位；
- D6 DJI 混接、装配时查冲突；
- D7 集中安全门 + 指令超时、急停后人工确认才恢复；
- D8 Joint；
- D9 `src/driver/can_bus`，hal 契约不变。

**实施时的两处调整**（不改变结论）：
1. 步骤 M1（`hal::Can::Frame` 加接收时刻）提前到 M0（性能基线）之前。基线要测"收到反馈 → 下发指令"的延迟，需要接收时刻才准；加时间戳本身不改变要对比的结构。
2. 型号目录不集中成一个文件：每个品牌的型号写在该品牌目录里（如 `device::dji::M3508`、`device::dm::DM_J4310`）。通用代码因此不必知道有哪些品牌，原来的边界检查继续有效。
3. 一条总线上的 DJI 电机只能放在一个 `DjiMotor` 里（M4 发现）：控制帧一帧带四台，两个实例各发一份同 ID 的帧会互相覆盖。`DjiMotor` 因此把用到的控制帧 ID 也登记到 `CanBus`，第二个实例登记时被拒绝；总线上收到这些 ID 的帧计入 `foreign_control_frame_count`（别的主机也在发）。
4. 帧的接收时刻可能晚于本轮开始时取的 `now`（M3 上板发现）：关节指令超时与达妙离线判定原来用无符号差，回绕成很大的值，指令一直算超时、电机只收到 0 力矩。改为有符号差（`2ec417b`），宿主测试补了回归。
5. 安全门 `actuator::SafetyGate` 上电即锁定，收到"不急停"且 `arm_sequence` 与锁定时不同才放行；bringup 固件没有接安全门（bringup 的达妙检查自己管使能），阶段 A 的产品 profile 再接。

**实施进度**：M0–M7 完成（分支 `f3/can-rx-timestamp` → `f3/motor-benchmark` → `f3/can-bus-joint` → `f3/dm-joint` → `f3/stamp-order-fix` → `f3/dji-joint` → `f3/actuator-safety` → `f3/motor-cleanup`）。M7 基准复测（[基准记录](docs/ai/decisions/2026-11-02-电机控制环基准/README.md)）：反馈 → 下发延迟 1753 → 753 µs，抖动不劣于重构前；单轮平均耗时稳定多 1.2 µs（Release 11.2 → 12.4 µs，最长不变），按判据第 8 条的字面不算"不劣于"，交负责人判断，AI 建议接受。DJI 的新驱动只有宿主测试，上板要等 CAN2 接上 GM6020。

**Alternatives**：见方案第 5 节各项的其他选项。

**回滚**：按步骤分支逐个 revert（方案第 7 节）。

---

## Decision-20261102-04（hal 契约：`hal::Can::Frame` 带接收时刻 `received_us`，Accepted）

- **Date**：2026-11-02
- **Status**：Accepted。电机架构 Decision-20261102-03 第 6 节已列出，负责人同意按推荐实施；这是 hal 契约变更，按惯例单独登记
- **Source**：电机架构的迁移步骤 M1；2026-11-02 达妙电机上板验证的发现

**Context**：

- `hal::Can::Frame` 不带时间，驱动只能用自己 `process()` 取帧的时刻当"收到的时刻"。
- 2026-11-02 上板发现：停发期间，最后一帧反馈一直留在接收队列里。恢复后第一次 `process()` 才取出它，驱动就以为电机刚刚还在线，离线判定晚了一个 LINK_TIMEOUT。
- 电机架构要给关节状态打时间戳，性能基线要测"收到反馈 → 下发指令"的延迟，也都需要真实的接收时刻。

**Decision**：
1. `hal::Can::Frame` 加 `hal::os::Microseconds received_us{0U}`：
   - 接收时由 port 填写：在中断里把帧放进软件接收队列之前写入 `hal::os::now_us()`；
   - 发送时忽略。
   mock 的 `inject()` 用当时的模拟时刻填写。
2. 驱动用 `received_us` 作为收到反馈的时刻：
   - DJI：在线判定与快照的 `last_update_us`；
   - 达妙：在线判定、使能确认的守护时间、快照的 `last_update_us`。
   比较"这帧是不是在某个时刻之后收到的"，要用有符号差：帧可能早于参考时刻，无符号相减会回绕成很大的数。
   达妙使能确认的守护时间从 2 ms 改为 1 ms：
   - 原来按取帧时刻计，2 ms 实际放过的是清错后约 1 ms 收到的应答，改成按接收时刻计后同样是 1 ms；
   - 上一周期发出的帧，应答约在清错前 0.7 ms 收到；使能命令的应答约在清错后 1.3 ms 收到。
3. 结果：停发后恢复时，驱动按旧帧的接收时刻判出离线，重新核对。bringup 达妙检查的"恢复"一步，走的路径从"电机报故障 → 撤销出力"变为"离线 → 重新核对"；两种路径检查都接受。

**代价**：每帧多 4 字节。DM-MC02 三条总线的软件接收队列共 384 帧，多占约 1.5 KB RAM。

**Alternatives / Rejected**：
- **用 FDCAN 硬件的接收时间戳**：时钟与单位要换算到 `hal::os` 的 µs，每块板不同；中断入队时取 `now_us()` 的误差只有中断延迟（几 µs），足够用。否决。
- **只在驱动里修**：驱动拿不到帧进入队列的时刻，修不了。否决。

**回滚**：revert 本决策的提交，`Frame` 回到没有时间的版本，驱动回到用取帧时刻。

---

## Decision-20261103-01（上位机链路：RoboLink v0.2；MCU 端手写一处编解码、用独立生成的标准帧核对，规则 11 改写；IMU 能力与链路能力，Accepted）

- **Date**：2026-11-03
- **Status**：Accepted（AI 按负责人授权决定）。负责人 2026-11-02："RoboLink v0.2 是已经协商好了的协议，如果我没记错里面的冲突点应该只有单位问题了"；2026-11-03："那继续做 robolink 的部分吧，有什么要我决定的再和我说"；同日确认 F1–F4 验收通过、云台安装方向（板面即云台系）无需改。本决策覆盖链路及它需要的 IMU 能力
- **Source**：负责人 2026-11-02 提出先做上下位机通信，把 IMU 解算后的四元数传给上位机，辅助视觉做手眼标定
- **对账记录**：[docs/ai/decisions/2026-11-03-RoboLink-对账/README.md](docs/ai/decisions/2026-11-03-RoboLink-对账/README.md)

**Context**：
- `foray_interfaces` 的 `dev` 分支（`5973436`）里有两份草案：
  - `lower_link`：只定义消息内容，从 YAML 生成编解码，消息表是空的；
  - RoboLink v0.2（`protocol/robolink.md`）：帧层、槽位层、8 条消息全部定义，单位全 SI（m/s、rad、rad/s、s）。
- 负责人确认 RoboLink v0.2 已和算法组商定。它和 lower_link 的三处分歧（帧层归属、时间戳、消息号分段）都按 RoboLink 的写法，lower_link 不用。`robolink.md` 开头仍写"候选稿"，`foray_interfaces` 那边要补一个定稿的改动。
- 本仓规则 11（继承自 Decision-20260219-01 第 3 点）要求只用生成的 `lower_link.hpp`、禁止手写。RoboLink 没有生成器，PC 端 `foray_platform`（`dev` @ `de496bd`）已经手写了一份编解码。按原规则 MCU 端写不了。
- 规则 11 要防的是两端编解码漂移。PC 端的评审文档也要求电控用独立的测试向量对账，不能只拿 PC 自己的编码结果做往返测试。
- 旧固件的 MCU 实现（`controller_code/Libraries/Protocol/robolink/`）没有随迁移源进来（丢失功能 L3），远端各分支里也没有。

**Decision**：

1. **协议**：上下位机链路用 RoboLink v0.2，以 `foray_interfaces` 提交 `5973436` 的 `protocol/robolink.md` 为准。
2. **规则 11 改写**（取代 Decision-20260219-01 第 3 点）：
   - RoboLink 的组帧、链路 CRC 与消息编解码只在 `src/middleware/robolink` 一处手写，其他代码不得自己组帧；
   - 核对：`tool/robolink/make_golden.py` 只照协议文本，用 `zlib.crc32` 与 `struct` 生成标准帧 `test/data/robolink/golden_v0_2.txt`，宿主测试逐字节对照；`tool/robolink/pc_crosscheck.cpp` 用 PC 端的编解码核对同一批标准帧（PC 端更新后重跑）；
   - 检查：`utils/crc/crc32.hpp`（CRC-32/ISO-HDLC）只能由 `src/middleware/robolink` 与测试 include（`arch_check.py scan`）；
   - `src/third_party` 留着，给以后 vendor 的生成头用。
3. **分层**：
   - `src/middleware/robolink`（target `middleware_robolink`，只依赖 `utils_crc`）：帧层与槽位层（`wire`）、8 条消息的载荷（`messages`）、连接会话（`session`：握手、判活、序号、发送调度、计数）。只处理内存里的字节，不依赖 hal 与 hal/os，宿主测试直接驱动；
   - 产品能力 `app/pc_link`：用 `hal::UsbCdc` 收发；把 IMU 的 topic 填进 `GIMBAL_ATTITUDE`；决定 `SYSTEM_STATUS` 的内容；发布收到的控制快照。
   - 能力目录叫 `pc_link`，不叫白名单里的 `link`：命名空间要与目录同名，`link` 与 POSIX `unistd.h` 的 `link()` 函数重名，宿主与 ARM 工具链上同时 include 都会报错（2026-11-03 实测）。
4. **握手**（协议 §5.1 没写哪一端先发，PC 端评审文档第 3 条列为待确认）：
   - PC 先发 HELLO；
   - MCU 收到 PC 的 HELLO 后，在同一帧里回 HELLO_ACK 与本端 HELLO（固件版本、能力位图）。HELLO_ACK 为 OK 时 MCU 就进入 READY，不等 PC 确认 MCU 的 HELLO（PC 端的 `RoboLinkHostLink` 不回）；
   - 进入 READY 时帧序号与消息序号归零，随后先发一次带诊断尾部的完整 SYSTEM_STATUS，发出后进入 ACTIVE；
   - 已在 READY 或 ACTIVE 时再收到 HELLO（PC 重启），按新连接重新握手。
   这与 PC 端现有代码一致，要请算法组确认后写进协议。
5. **发送调度**（MCU 每轮最多组一帧，不超过 96 B）：
   - 握手应答 > 完整状态 > 状态（200 Hz，核心 28 B，与姿态同帧 94 B）> 姿态 > 保活帧；
   - 诊断尾部每 1 s 附一次，这一帧放不下姿态，姿态顺延一轮；
   - 姿态只在 PC 的 HELLO 声明了 0x30 时发，有新的 IMU 结果才发（最多 1 kHz）；
   - 20 ms 内什么都没发时发零槽保活帧，本端 HELLO 报心跳周期 20 ms；
   - USB 上一次发送没结束（`BUSY`）时，这一帧不算发出：握手应答下一轮重发，状态与姿态下一轮按最新值重组，记入 `tx_busy_drop`。
6. **接收**：
   - 每轮最多处理 8 帧（§1.4）；
   - 方向不对的消息（PC 发来 SYSTEM_STATUS、GIMBAL_ATTITUDE）、未握手时的控制快照只计数，不回 ERROR；
   - 槽位标志按注册表严格比对，不接受附加的 ACK_REQ（8 条消息都不带它，与 PC 端一致）。
7. **判活**：READY、ACTIVE 时任一合法帧都算活；500 ms 收不到就回到 USB_CONNECTED，停发状态与姿态，等 PC 重新握手；USB 断开回到 DISCONNECTED。
8. **控制快照**（第一版只记账、不执行）：
   - 解码后发布 topic `pc_link.control`，`last_rx_control_seq` 前进；
   - 没有能力接受它：`last_accepted_control_seq`、`last_applied_control_seq` 保持 0，`safety_state` 报 0（未收到快照），`mode` 报 IDLE，`control_source` 报 NONE，`control_msg_age_ms` 报 65535；
   - 接受与执行（模式裁决、云台跟踪、失联降级）随云台与仲裁能力重建时再做。
9. **IMU 能力 `app/imu`**（GIMBAL_ATTITUDE 的数据来源）：
   - 由 bringup 的 `ImuCheck` 改写：BMI088 数据就绪中断里发布事件，任务里读样本、换到云台坐标系（安装方向在 profile），VQF 解算，加热恒温；
   - 上电零偏标定由归档的 `GyroBiasCalibration`（tag `archive/pre-rebuild`，参数是旧板实测的）改写：恒温到位并稳定后，取 5 s 静止窗口；累计 20 s 没有合格窗口就放弃（DEGRADED）；
   - 状态按协议：标定中 SETTLING、标定完成 READY、超时 DEGRADED；
   - 进入 READY（或 DEGRADED）时把标定的零偏交给 VQF，并把 yaw 归零：世界系的 yaw 零点取这一刻云台的水平朝向，去掉标定期间零偏造成的漂移。云台静止时，这一朝向就是启动时的朝向，与协议一致；
   - 发布 `imu.attitude`（云台系 → 世界系四元数、扣除零偏的角速度、采样时刻、状态）。
   - 协议提到"复位后沿用复位前的标定，约 0.2 s 转 READY"，第一版不做：每次复位都重新标定。
10. **固件**：新增 profile `link_dm_mc02`（链路联调：IMU、加热与链路，不接电机），bringup 不变。USB 的生成区接缝（X-01、X-02）这次不动，Q8 另做。
11. **HELLO 的版本信息**（2026-11-03 补）：`fw_version` 写在 profile 参数里，手工维护（现为 0.1.0）；`git_short` 填 0（协议：未知），不把提交号嵌进固件。本仓用"固件逐字节相同"做证据（如电机架构 M7 的基准复测），嵌入提交号后只改文档的提交也会让固件变样。
12. **`foray_interfaces` 的改动**（2026-11-03 补）：协议定稿、握手方向、§7.1 与标准帧生成器的改动已做成补丁与 PR 说明（仓库外 `foray_mcu_archive/2026-11-03_foray_interfaces_pr/`），由负责人提交；本仓 `tool/robolink/make_golden.py` 与其中的 `scripts/robolink_golden.py` 生成相同的向量，合入后本仓改为对照那一份。

**待负责人与算法组**（不挡开工）：
- 握手方向（第 4 点）写进 `robolink.md`，并把它从"候选稿"改为定稿；
- PC 端载荷长度要求正好等于协议长度，协议 §7.1 允许末尾追加字段（对账记录有这一条）；
- 标准帧生成器与 `golden_v0_2.txt` 建议移到 `foray_interfaces`，两端测试用同一份；
- profile 名 `link_dm_mc02` 是临时的联调配置，第一个兵种 profile 由负责人定名。

**Reason**：
- 协议已商定，PC 端已实现，等生成器会卡住手眼标定。
- 漂移风险由两份独立实现对同一份标准帧来控制：Python 生成器只照协议文本，MCU 与 PC 的 C++ 各自对照。
- 会话放 middleware：握手、判活、调度是协议本身的规则，与产品无关；用哪个外设、发什么内容属于产品。

**Alternatives / Rejected**：
- 等 `foray_interfaces` 给 RoboLink 写生成器：生成器连同测试至少几天，还要两个组协调，手眼标定等不起。否决（标准帧移到 `foray_interfaces` 后，以后有生成器时可以平滑换上）。
- 照搬 PC 端的编解码：它用异常与堆（`std::vector`），MCU 不能用；也就谈不上独立对账。否决。
- 编解码放 `src/driver/protocol/robolink`：PC 不是设备，而且会话要放在中间件（架构 §2.2 第 5 条把"链路传输"列在 middleware）。否决。
- MCU 等 PC 回应它的 HELLO 才进 READY：现有 PC 代码不回，握手永远完不成。否决。

**回滚**：revert 本决策的各分支（`a/robolink-wire` 起），规则 11 回到原文。

---

## Decision-20261103-02（加热控制器热启动：修正环境温度估计，恒温时温差小不立即重新预热，Accepted）

- **Date**：2026-11-03
- **Status**：Accepted（负责人 2026-11-03 选定"改控制器"的方案："按你推荐的来"）
- **Source**：2026-11-03 RoboLink 上板时发现（[对账记录](docs/ai/decisions/2026-11-03-RoboLink-对账/README.md) §5）；改的是 Decision-20261101-05 的 `control::HeaterControl`

**Context**：
- 控制器把第一次读数当成环境温度（"加热器之前关着、各处温度相同"）。板子热着时复位（调试器复位、烧录、24 V 掉电后），环境温度就估高了：
  - 维持功率偏小，分级预热的平台停在目标下方；
  - 恒温时"低于目标 2 ℃ 就重新预热"立刻触发，积分清零，恒温积分没机会补上；
  - 结果卡在目标下方。板上实测卡在 48 ℃，IMU 一直等不到恒温，停在 SETTLING。
- 仿真复现：热复位 47.5 ℃（环境 42 ℃）卡在 47.6–48.4 ℃；50 ℃ 复位（环境 40 ℃）停在 49.4–49.5 ℃。
- 再扫 768 个场景（热复位、冷板、断电、没 24 V 上电后来电 × 加热器强度 ±25% × 4 种传感器相位）：原控制器失败 298 个，其中 242 个最后都到不了目标 ±0.25 ℃。

**Decision**（`HeaterControl` 加三处，参数进 `Tuning`）：
1. **"无加热"模型修正环境估计**：
   - 另跑一个"假如加热器一直关着"的模型，每次（重新）预热时从读数出发；
   - 读数比它还低 0.25 ℃ 以上时，就算加热器完全没电也降不到这么低，只能是环境温度估高了：按差值下调环境估计，并把这个模型拉回读数；
   - 断电时读数落在"有电"与"没电"两个模型之间，分不清，就不动环境估计。
2. **恒温积分转成环境修正**：温度在目标 ±2 ℃ 以内、积分超过限幅一半时，积分按 10 s 的时间常数转进环境估计（维持功率前馈与模型预测随之变对）。
3. **重新预热的条件**：
   - 低于目标 4 ℃ 以上：照旧立即重新预热，大温差由分级预热处理；
   - 低于目标 2–4 ℃：要持续 2 s、且这段时间读数没有上升，才重新预热。有电时比例项会把温度拉上来；断电时温度不升。

**结果**（仿真）：
- 仓库原有的测试（标称、冷启动、加热器 ±25% × 4 种相位、断电 60 s）全部照旧通过，另加 4 个热启动场景也通过；
- 768 个场景全部收敛到目标 ±0.25 ℃；仍有 88 个过冲超过 0.5 ℃，最高 1.875 ℃：
  - 主要是加热器偏强 25% 时"没 24 V 上电、之后来电"；
  - 以及环境 30 ℃ 或加热器偏弱的热复位（0.6–0.9 ℃）；
- 原来能过、现在不过的 3 个："没 24 V 上电、之后来电"多冲一个刻度（0.625–0.75 ℃）。

**Alternatives / Rejected**：
- **观测器直接把读数误差累加进环境估计**：热复位好了，但断电时把"加热器没电"当成"环境变冷"，来电冲到 52–76 ℃。否决。
- **低于 2 ℃ 一律等 2 s 才重新预热**：大温差时来电，比例与积分已经很大，断电类过冲变多（7 → 29 个）。改为只给 2–4 ℃ 的小温差宽限。
- **按分级预热的平台修正环境估计**：全部收敛，但断电与没电起步的过冲变大，原有测试 2–6 项不过。否决。
- **复位时保留学到的环境温度与加热器强度（复位不清零的 RAM）**：只管热复位，不管"没 24 V 上电后来电"，还要先做链接脚本扩展（X-03）。以后作为缩短 READY 时间的优化再议。

**回滚**：revert 本决策的提交，`HeaterControl` 回到 Decision-20261101-05 的版本。

---

## Decision-20261103-03（yaw 漂移：恢复 VQF 板级静止零偏参数，按本板实测填 0.35 rad/s，Accepted）

- **Date**：2026-11-03
- **Status**：Accepted（负责人要求"实测板上数据然后把正确的参数填进去"；参数按本板静态数据选取）
- **Source**：2026-11-03 排查 yaw 漂移；1.28 s 温度寄存器已按官方 datasheet 核实，不是本条的主因；当前 `app/imu` 由 `ImuCheck` 改写，漏掉了旧 `AttitudeEstimator` 的 VQF 板级调参

**Context**：

- 旧 `AttitudeEstimator`（`archive/pre-rebuild:app/imu/attitude_estimator.cpp`）给 VQF 设了 `rest_threshold_gyr_rad_per_sec = 0.35F`（20 °/s）、`bias_clip_rad_per_sec = 0.05F`，并在标定完成后调用 `set_bias_estimate(bias)`，不重置协方差；注释写明"532 Hz 带宽下本板静止三轴瞬时偏离高于上游 2 °/s 默认门槛"。
- 当前 `Imu::init` 用 `Vqf::Config{}` 默认（rest 门限 2 °/s、bias clip 2 °/s），标定时传 `0.001 rad/s` 重置协方差。本板 60 s 静止实测（1 kHz 链路数据，一阶低通 τ=0.5 s 近似 VQF 静止低通）：三轴偏差 norm RMS **6.18 °/s**、p99 **12.44 °/s**、最大 **19.34 °/s**；2 °/s 门限有 **95.4%** 样本超限，0.35 rad/s（20.1 °/s）在 59748 个样本中 0 个超限。
- 主机仿真（把实测陀螺样本喂 VQF）：默认门限下 `rest_detected` 0/29874；0.35 rad/s 下 95.0% 样本为静止，陀螺侧偏差比 0.418。说明默认参数下静止零偏更新从未执行，标定零偏被冻结；当前 READY 后 60 s yaw 漂 0.34–0.53 °/min（旧固件 <1 °/5 min）。
- 单独的 `ZeroRateBiasObserver` 在 `a2cfd16` 中只被编译、没有被调用；旧固件的零速零偏更新实际来自 VQF 内部的 `rest_bias_est`，不是那个类。

**Decision**：

1. `imu::Imu::Parameters` 增加 `rest_threshold_gyr_rad_per_sec{0.35F}`、`bias_clip_rad_per_sec{0.05F}`；`Imu::init` 把它们写进 `Vqf::Config`。`link_dm_mc02` 的 profile 显式填 0.35 / 0.05，注释记录实测依据。
2. `calibrated_bias_uncertainty_rad_per_sec` 改为：**> 0 才重置 VQF 协方差；0 表示保留协方差**（旧 `AttitudeEstimator` 的行为）。profile 填 0；测试里的 0.001 仍走旧路径。
3. `Imu::Report` 填上 `bias_rad_per_sec`、`rest_detected`、`rest_gyro_ratio`、`rest_accel_ratio`（原来 `bias_rad_per_sec` 只声明、从未赋值），供 SWD 判断静止更新是否真的在跑。
4. 宿主测试全绿（39/39）；`link_dm_mc02` Release 构建通过。上板 5 min 静止复测通过（2026-11-03，`2026-11-03_yaw_vqf_fix`）。

**Result（上板，2026-11-03）**：

- 烧录前用 SWD 把加热目标改成 20 ℃，从 51.1 ℃ 降到 40.5 ℃ 再烧，避免 L6 热启动问题；新固件 57 s 内进入 READY。
- `link_probe.py --duration 300`：READY 后 300 s 的 yaw 变化 **-0.05°（-0.010 °/min）**，pitch/roll 0.065/0.035°；姿态 995.9 Hz，CRC/帧头/槽位/帧序号错误全 0。
- SWD 读 `g_imu.report_`：`rest_detected = 1`，`rest_gyro_ratio = 0.37`、`rest_accel_ratio = 0.14`，`bias = (-0.00031, -0.00865, 0.00164) rad/s`（y/z 与旧板实测相符）。
- 对照修复前默认 2 °/s：宿主仿真 `rest_detected` 0/29874，60 s 静止偏差 95.4% 超门限；本板 READY 后 60 s 漂 0.34–0.53 °/min。

**Reason**：

- 1.28 s 温度更新是物理限制，但温度稳定后它只造成慢漂；旧固件在同样传感器、同样 50 ℃ 下能做到 <1 °/5 min，差异在零偏是否持续更新。
- 本板静止噪声远高于上游默认 2 °/s；门限设 2 °/s 等于把 rest 更新永久关掉。0.35 rad/s 由实测最大值 19.34 °/s 加约 0.7 °/s 余量得到，与旧生产代码一致。
- 不重置协方差让 VQF 在标定后仍能跟踪残余和温度引起的零偏变化；0.001 rad/s 的协方差会把更新压得很弱。

**Alternatives / Rejected**：

- 保持默认 2 °/s：实测 95.4% 样本超限，rest 永不触发。否决。
- 0.30 rad/s（17.2 °/s）：59748 个样本中仍有 10 个超限，余量不足；0.35 与旧生产值一致。否决。
- 直接把 rest 门限抬得很高（如 1 rad/s）：会把真实慢速 yaw 误判为静止，风险更大。否决。
- 立刻接入 `ZeroRateBiasObserver`（严格 z 均值门 0.004 rad/s）：长期更稳，但旧固件未使用，先按旧参数恢复并实测；如果慢速 yaw 场景需要，再单独做。

**回滚**：revert 本决策的提交，`Imu::Parameters` 回到默认 VQF；`report_` 新增字段可保留。

---

## Decision-20261103-04（USB 生成桩按 Q8 方案①归入板级实现，X-01 关闭；X-02 改为长期例外，Accepted）

- **Date**：2026-11-03
- **Status**：Accepted（AI 按负责人授权决定；负责人同意按"链路能力之后清理 X-01"的顺序推进）
- **Source**：例外 X-01 的到期条件"重建链路能力时按 Q8 改为回调注册"；评审报告 Q8（默认采纳"方案①先落地，方案②作为 P4 目标"）

**Context**：
- 现状已是 Q8 方案①：
  - USB 生成代码（`usb_device.c`、`usbd_cdc_if.c`）的 USER CODE 区调用 port 私有的 C 接口 `UsbCdcPort_*`（`port/UsbCdc.h`）；
  - 能力层只经 `hal::UsbCdc` 契约收发（`app/pc_link`、`bringup::UsbReport`）。
- 方案②"用 HAL 回调注册替代 `--wrap`"核对后不成立：
  - `--wrap=HAL_PCD_EP_Transmit`（X-02）解决的是 OTG HS 内部 DMA 访问不到 DTCM、要求 4 字节对齐，与回调无关；
  - CDC 收发缓冲区与 USB 栈静态内存已在 `.usb_dma_buffer`（AXI SRAM），但控制端点会从 USB 设备句柄 `hUsbDeviceHS`（DTCM）发数据；
  - CDC 类的回调表必须在 `USBD_Start` 之前登记，生成代码里总要有一处调用进 port。

**Decision**：
1. 按 Q8 方案①定稿：USB 生成桩是本板 USB CDC 实现的一部分，USER CODE 区调用 `UsbCdcPort_*` 写进规则 7、§6 与 §9.3，不再作为例外；X-01 关闭。
2. X-02（`--wrap`）改为长期例外。到期条件：USB 设备句柄等也放进 DMA 可达内存（随 X-03 的链接脚本 overlay），并确认所有发送都 4 字节对齐后删除。
3. 只改文档与注释（architecture v2.14、AGENTS、tree、port 与 CMake 的注释、`arch_check.py` 的说明文字），检查逻辑不变；bringup 与 link 的 Debug/Release 固件改前改后逐字节相同。

**偏离原计划**：plan 与 X-01 原写"按 Q8 改为回调注册"，本决策改为接受方案①为最终形态。原因见 Context。

**回滚**：revert 本决策的提交，X-01 回到例外表。

---

## Decision-20261103-05（仓库整理：本地分支链快进合入 dev、提交号不变，删除全部功能分支；以后每步一个分支，验证后合入即删，Accepted）

- **Date**：2026-11-03
- **Status**：Accepted（负责人 2026-11-03 要求"做其它能力之前，先整理当前的分支和提交，该删的删该保留的保留"，并保证工作区整洁；做法由 AI 按授权决定）
- **Source**：整理前 GitHub 上有 51 个分支（`main`、`dev` 与 49 个功能分支），`dev` 停在 `91f5afb`（2026-10-31，PR #9）；本地有 52 个分支、1 个 stash，工作区有另一会话未提交的 VQF 调参（Decision-20261103-03）与负责人的改动

**Context**：

- 2026-10-31 起负责人让 PR 暂缓，每步一个本地分支、叠在前一个上（plan 中 F2 与链路两段的分支链），推送过的分支也留在 GitHub。这些分支实际上是一条直线：除 `p2/mechanical-move` 外，本地与远端的每个分支都是当前链尾的祖先，链尾也包含 `origin/dev`，可以直接快进。
- `p2/mechanical-move` 独有的提交 `6f1f76d`（给 `move.py` 加可执行位）已被 `e10e226` 取代，两个 `move.py` 在 `dev` 上都是 100755。
- `stash@{0}` 是负责人 2026-11-01 未提交的改动：12 个 hal 与 boot 头删掉注释里的决策号，另有一份旧 `dm_esc` 草稿。草稿已被 `f3/dm-driver` 的正式实现取代；删决策号是否作为注释风格，等负责人定。
- 提交历史不能压缩：文档里引用了 48 个提交号，`.git-blame-ignore-revs` 有 32 条，tag `archive/pre-rebuild` 也指向历史提交，压缩或变基会让这些引用全部失效，而且 `dev` 已推送，改写要强推。

**Decision**：

1. 工作区按类分开提交：VQF 调参（`fix`）、`link_probe.py --follow`（`feat`）、上位机接入说明（`docs`）、负责人删 `dm_esc.hpp` 注释分隔线（`style`）。
2. `dev` 快进到链尾（`origin/dev..` 共 106 个提交，加上本条的文档提交），等于按 plan 的顺序依次合入、不产生 merge 提交，提交号不变；只推送 `dev`。
3. 删除远端除 `main`、`dev` 外的全部分支（49 个），删除本地除 `main`、`dev` 外的全部分支；`stash@{0}` 存为补丁后丢弃。tag `baseline/a2cfd16`、`archive/pre-rebuild` 保留；`main` 不动，里程碑合并等负责人定。迁移源的远端 `legacy`（`foray_mcu_controller`）不动。
4. 整理前的全部引用（110 个，含 stash 与两个 tag）打包为 `foray_mcu_archive/2026-11-03_branch_cleanup/foray_mcu_all_refs_before_cleanup.bundle`，已用 `git bundle verify` 核对；`refs_before_cleanup.txt` 记录每个分支名与提交号；stash 的补丁与说明在同一目录。恢复某个分支：`git fetch <bundle> refs/heads/<分支名>:refs/heads/<分支名>`。
5. 以后的分支：每步一个功能分支，从 `dev` 切出；宿主测试、构建与需要的上板验证通过后，由 Lead 快进合入 `dev` 并推送，随即删除该分支。功能分支不推送到 GitHub，也不再长期叠在一起；负责人恢复 PR 流程后，改回"PR 合到 `dev`"（AGENTS §3）。

**偏离原计划**：

- AGENTS §3 写的是"PR 合到 `dev`"。负责人暂缓 PR 期间由 Lead 快进合入，见第 5 点。
- plan 写的是"以后按这个顺序依次合入 `dev`"。本条用一次快进完成，结果与逐个合入相同。

**Alternatives / Rejected**：

- 把历史压缩成少量提交：会让 48 处提交号引用、32 条 blame 忽略与 tag 全部失效，并且要强推 `dev`。否决。
- 开一个 PR 合入：106 个提交无法在一个 PR 里逐个评审。GitHub 的 "Rebase and merge" 会改写提交号，"Create a merge commit" 多一个不带信息的 merge 提交。否决，直接快进。
- 保留已合入的分支作历史：分支名与顺序已经记在 plan 的分支链和 `refs_before_cleanup.txt` 里，留在 GitHub 只会增加噪声。否决。

**回滚**：

- 从 bundle 恢复需要的分支后推送。
- `dev` 要退回整理前，执行 `git push --force-with-lease=dev:<新 dev 提交号> origin 91f5afb:dev`。

---

## Decision-20261103-06（代码与配置文件的注释不写决策号，文档照常写，Accepted）

- **Date**：2026-11-03
- **Status**：Accepted（负责人 2026-11-03："头文件注释中的决策号全部都删掉"；随后追加"都删了但是别删文档的"）
- **Source**：负责人 2026-11-01 自己在 12 个 hal 与 boot 头里删过决策号（未提交，2026-11-03 整理时存为补丁，Decision-20261103-05）；整理后问负责人是否作为注释风格

**Decision**：

1. 删掉手写头文件（不含生成区、`third_party`、`legacy`）注释里的决策号，共 55 个文件、77 处，连同只对决策号有意义的后缀（`D7`、`第 9 点`、`的 M0`）一起删；其余注释内容不动。做法、命令与对照见[记录](docs/ai/decisions/2026-11-03-头文件删决策号/README.md)。
2. 第二步（负责人追加）：代码与配置文件里的决策号也删，共 76 个文件。范围包括 `.cpp`、CMake、Python、CI 配置、`.clang-format`、`.clang-tidy`、`CODEOWNERS`、`.gitignore`，以及标准帧文件头（由生成器重新生成）。`*.md`、`docs/` 下的记录与脚本、`.git-blame-ignore-revs` 属于文档与记录，照常保留决策号。
3. 以后代码与配置文件的注释不写决策号（AGENTS §1）。来由记在 decision.md、plan、`docs/` 与提交信息里。
4. 提交 `f71cdb0`（头文件）与 `4540b4b`（其余代码与配置）只改注释，四个固件逐字节相同，都已登记到 `.git-blame-ignore-revs`。

**范围说明**：

- 负责人的补丁还删了几处整行的开头说明（如"硬件契约：中断回调"）以及"架构 v2 §3.3""规则 16 的 §9.3"一类引用。这些不是决策号，本次没有删。

**回滚**：revert `f71cdb0`、`4540b4b` 与本决策的提交。

---

## Decision-20261105-01（云台能力：IMU 闭环串级、力矩模式、READY 后才出力、两轴同进同出；电源输出移到 actuator；遥控最小版发布 safety.stop，Accepted）

- **Date**：2026-11-05
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条；附修改：实车有小 yaw、小 pitch 后换 LQR + ESO，云台扩到大 yaw + 小 yaw + 小 pitch）。原记录：设计登记；第 5 步的宿主测试与构建已通过，第 6 步上板调参后补结果、改 Accepted
- **Source**：负责人要求做两台 DM-J4310 的 yaw / pitch 双轴云台（按 IMU 稳住指向、跟踪上位机目标），并借机把框架从头走一遍；步骤与判据见工作笔记（`notes/`，不入库）。IMU 能力与链路见 Decision-20261103-01，安全门见 Decision-20261102-03
- **影响范围**：新增能力 `app/gimbal`、`app/remote`，新 profile `infantry_dm_mc02` 与组合根；`PowerOutputs` 从 `app/bringup` 移到 `app/actuator`；`utils/math` 新增 `wrap_pi()`；`config/CMakeLists.txt` 的 profile 增加 `DRIVERS` 列表；阶段 A 的能力重建顺序

**Context**：

- 小 yaw + pitch 用 IMU 稳住指向是云台的核心，与大 yaw（只把小 yaw 拉回活动范围中间）没有强耦合。台架上就是这两台 4310，先做小 yaw + pitch；大 yaw 以后作为可选的第三个关节加进来。
- 云台要的是**世界系**指向：底盘转、车身晃时编码器角度跟着变，只有 IMU 测到世界系姿态。所以角度环与角速度环的反馈都用 `imu.attitude`，编码器只做机械限位与诊断。达妙的阻抗模式（MIT 的 Kp、Kd）用的是电机相对底座的位置与速度，做不了稳定，只能用 `JointMode::TORQUE`，两个环在 MCU 上算。
- 上电后约 40–70 s（加热 + 零偏标定）IMU 处于 SETTLING。这期间出力有两个问题：出力会抖，零偏标定要求静止 5 s，可能一直过不了；进入 READY 时 yaw 会重新归零跳一下，云台会追着跳变甩一下。所以等到 READY / DEGRADED 才出力。
- 安全门（Decision-20261102-03）上电时锁住，要收到一条"不是急停、且 `arm_sequence` 变过"的 `safety.stop` 才放开；现在没有任何发布者。云台一旦请求出力，没有急停来源就等于没有安全通路。仲裁能力还没设计，按负责人"第 6 步上板出力时先让遥控临时发布"的要求，先做最小版遥控。
- `bringup::PowerOutputs` 在 `app_bringup` 里，产品 profile 不该链接框架验证用的能力；两台 4310 接在板上可控的 24 V 输出上，上电必须打开。
- 能力只用 `device::Joint`，看不到达妙；而达妙驱动要由组合根直接构造。`config` 原来只有 `CAPABILITIES`，组合根直接 include 品牌驱动时缺一条显式的依赖。

**Decision**：

1. **控制结构**：`app/gimbal` 一个能力，`init` / `step`；两个环（角度 rad → rad/s，角速度 rad/s → N·m）用一个单轴类 `AxisLoop`，yaw、pitch 各一个实例。串级是 RM 专用，放 `app/gimbal/axis_loop.{hpp,cpp}`，不预先抽象到 `src/lib`。`wrap_pi()` 没有领域含义、以后底盘也要用，放 `src/utils/math/basic_math.hpp`。
2. **单位与坐标系**：关节、IMU、目标一律 SI；世界系 yaw 左转为正、pitch 低头为正（与 `imu.attitude`、`pc_link.control` 一致）。角速度环的反馈用欧拉角速度（pitch_rate、yaw_rate 由陀螺的 y、z 与 roll、pitch 换算），不用陀螺的 z、y 直接当欧拉角速度。
3. **误差回绕与限位换算**：yaw 误差用 `wrap_pi()` 回绕，目标先展开到测量值附近再进 PID。机械限位是关节角，世界系目标与它差一个"底座倾斜"偏移（`world − joint`），yaw、pitch 都按这个偏移钳目标。
4. **状态机**：DISABLED → ENABLING → HOLD ⇄ TRACK。条件是姿态有效、新鲜（超过 `attitude_timeout_us` 停）、不是 SETTLING、两个关节都 `available()` 且没有 `fault`。条件不满足立即 `disable_all()`；两个关节同进同出（`enable_all()`），进入 HOLD 时两个环清零、目标取当前姿态；出力中任一关节掉了（`enabled` 变假、`fault`、`available()` 变假）两个都撤销。ENABLING 超时回 DISABLED 并计数。PC 的 `flags` bit3（急停请求）第一版只当"目标无效"，不当急停：急停只走遥控 → `safety.stop` → 安全门。
5. **`AxisLoop.apply(torque)`**：把本周期实际下发的力矩（总限幅之后、减去重力前馈）告诉控制器。PID 现在用来做积分抗饱和：力矩被总限幅削掉、且这一拍积分的增量与控制器输出同号时退回这一拍的积分。`Output` 只有 `torque` 是正式输出，`rate_target` 放 `Diagnostics`；与扰动有关的量叫"补偿力矩"，不叫积分项——以后换 LQR + ESO 时只换这个类。
6. **重力前馈**：`τ = τ_g · cos(pitch)`，`τ_g` 由 `Parameters::pitch_gravity_newton_meter` 给，0 表示不补。水平静止时读 `Diagnostics::compensation_newton_meter` 的稳态值即为 τ_g。
7. **电源输出**：`PowerOutputs` 从 `app/bringup` 移到 `app/actuator`（执行器的公共设施），命名空间 `bringup` → `actuator`；bringup profile 的 `CAPABILITIES` 改为 `bringup actuator`。纯搬迁：bringup 固件除一个符号改名外逐符号一致，段大小不变。
8. **新 profile**：兵种定名 `infantry`，目录 `config/profiles/infantry_dm_mc02/`，组合根 `config/assembly/infantry_dm_mc02.cpp`；`link_dm_mc02` 保留为不接电机的链路联调配置。云台电机：yaw 用 CAN1 上现有的一台（ESC_ID 1、MST_ID 0x11），pitch 用新的一台（ESC_ID 2、MST_ID 0x12），机构都是输出轴直连、传动比 1。任务表：`gimbal` 按 `imu.attitude` 触发（优先级 27，2 ms 超时），step 顺序为"CAN1 收 → 云台 → 安全门 → CAN1 发"。
9. **profile 的 `DRIVERS`**：`profile.cmake` 增加可选的 `DRIVERS`（`driver_<名称>`），`config/CMakeLists.txt` 据此链接。组合根直接构造、能力又不链接的驱动（达妙电机）由它表达；写在 `config/CMakeLists.txt` 的注释里，不新增 target 层。
10. **遥控最小版**：`app/remote`，只做"SBUS → `safety.stop`"；摇杆控制、控制权仲裁以后单独做。每个 step 都发布一次（安全门靠超时判断发布者挂了）；"运行档 + 帧新鲜 + 没有 failsafe"三条都满足才 `stop = false`；`arm_sequence` 只在拨杆从非运行档拨到运行档时加 1（上电就在运行档不放开，这是故意的）。仲裁做好后，本条改成发布 `remote.input`、`safety.stop` 由仲裁发布，改动只在 remote 与组合根。
11. **与以后的大 yaw、换输入相关的三处留口**：关节放进一个数组（`enable_all` / `disable_all` / "任一关节掉了"都对数组做）；"选目标"是一个函数（输出 `Setpoint{yaw, pitch, yaw_rate, pitch_rate, valid}`），以后从 `pc_link.control` 换成仲裁的 `command.gimbal` 只改它；"从姿态算 yaw、pitch 与欧拉角速度"是一个函数，车上板子若不跟 pitch 转只改它。小 yaw 按有限位处理（`limited = true`），偏移 = IMU 的 yaw − 小 yaw 关节角。

**Reason**：

- 反馈取 IMU 是"指向在世界系不变"的唯一办法；力矩模式把两个环留在 MCU 上，换控制律不用换电机。
- 就绪条件把"标定期间不动"和"yaw 归零不甩"两件事一起解决；代价是上电后约 40–70 s 云台是软的，负责人接受。
- 两轴同进同出：只有一边出力的云台会乱甩，宁可两个都撤销。
- `apply()` 的接口现在就能用（积分抗饱和），以后 ESO 用它估扰动；名字中性、`Diagnostics` 分开，换 LQR + ESO 时不改 `AxisLoop` 以外的代码。
- 遥控最小版是第 6 步上板出力的前提；不做就等于没有急停。

**Alternatives / Rejected**：

- 用达妙的阻抗模式（MIT 的 Kp、Kd）：反馈是电机相对底座的位置与速度，不是世界系，底盘一转就失稳。否决。
- 角度环直接用陀螺的 z、y 当角速度反馈：与角度环的欧拉角不是同一种量，pitch、roll 大时对不上。否决。
- 在 SETTLING 期间也出力：标定过不了或 yaw 归零时甩一下。否决。
- 不做遥控、用别的东西临时发 `stop = false`：等于没有急停。否决。
- 单开 `app/power` 放电源输出：要先改 `arch_check.py` 的白名单、登记新目录，不值得；`app/actuator` 已经是"执行器的公共设施"，安全门与动力电源都算。否决。
- 另建库放 `AxisLoop`：只有一个产品用，按架构 §2.2 留在 `app/`。否决。
- 保留 `bringup::PowerOutputs` 让产品 profile 链接 `app_bringup`：产品会带上框架验证的全部外设检查。否决。
- `link_dm_mc02` 直接加电机：链路联调配置不该依赖云台与电机。否决。

**回滚**：revert 本条相关提交（`PowerOutputs` 回去、删 `app/gimbal`、`app/remote` 与 `infantry_dm_mc02` profile、`profiles` 去掉 `DRIVERS`）。不涉及生成区，`.ioc` 与链接脚本不动。

---

## Decision-20261105-02（控制律接口与 profile 参数结构调整：参数不透明、输入打包、连续角度、reset 语义、测试拆分，Accepted）

- **Date**：2026-11-05
- **Status**：Accepted（负责人 2026-11-05 要求"以后换控制律时尽可能方便"，按附录 D 评审结论执行；本条是 Decision-20261105-01 第 5、11 条的补充，接口变更先登记再改代码）
- **Source**：工作笔记的附录 D（`notes/`，不入库）；对本条之前已提交的 `app/gimbal` 的评审

**Context**：

- Decision-20261105-01 的原话是"以后换 LQR + ESO 时直接替换这个类，不并存，`AxisLoop` 以外的代码都不用改"。按现在的代码核对，这句说过头了：
  - `Gimbal::AxisParameters` 里直接摊着 PID 的 `Gains`（kp、ki、integral_limit、output_limit），换控制律要同时改 `gimbal.hpp`、`params.hpp`、组合根与测试；
  - `update()` 有 4 个位置参数，加输入（关节角速度、目标角加速度）就改签名，所有调用点跟着改；
  - 传给控制律的 yaw 在 ±π 处跳 2π。PID 不受影响（误差对着展开后的目标算、不对角度做微分），但 ESO 拿角度当观测量时，会把这次跳变当成一次真实的大扰动；
  - `reset()` 的语义没写下来：PID 清零就够，观测器要拿复位后的第一份测量做初值，否则一使能就有一下冲击；
  - 测试写死了 `AxisLoop` 与 `Gains`，且有几个场景断言的是 PID 内部量（积分不超限、`rate_target`），换控制律时大半要重写。
- 评审时还发现两处与换控制律无关的问题，已在 `fcfa695` 修掉、本条不改它们的行为：姿态新鲜度按"这一轮收到的时刻"算（采样时刻晚于本轮 `now` 时，无符号相减会下溢成巨大的数、被判成过期）；目标被限位钳住的轴，这一拍不加角速度前馈（否则轴会停在"前馈 ÷ 角度环增益"之外）。

**Decision**：

1. **控制律参数不透明**：`AxisLoop::Parameters` 是控制律自己的参数（PID 版是角度环、角速度环两组 `Gains`）；`Gimbal::AxisParameters` 改成 `{AxisLoop::Parameters controller; bool limited; float minimum_rad; float maximum_rad;}`，`Gimbal` 不看 `controller` 里面有什么。删掉 `Gimbal::LoopGains` 别名。`init()` 里由 `AxisLoop` 自己检查参数，`Gimbal` 只检查限位。
2. **输入打包**：`update(Measurement, Reference, dt)`。`Measurement{angle, rate, joint_velocity}`（`angle` 连续、`rate` 是欧拉角速度、`joint_velocity` 取关节相对底座的速度，PID 不用），`Reference{angle, rate}`（`angle` 已展开到测量值附近，`rate` 是前馈）。以后加输入只在结构体里加字段，签名不变。
3. **连续角度**：`Gimbal` 自己算连续 yaw，控制律的测量、无限位时的目标展开、有限位时的底座倾斜都用它；`Report` 仍给回绕后的 `yaw_rad`，另加 `yaw_continuous_rad`。两个环每次 reset（进入 HOLD、撤销出力）时把连续 yaw 重新锚定到回绕后的值，并让 HOLD 的目标取它，圈数不会跨多次出力累积。
   - 一开始写的是逐次累加增量（`yaw_continuous_ += wrap_pi(yaw − yaw_previous_)`），评审后发现这会随转动时间累积舍入误差（一直朝一个方向转几分钟能到 0.1 rad 量级，直接变成瞄准偏差）。改为**记圈数**：跨 ±π 时调整整数圈数，连续值 = 回绕角度 + 圈数 × 2π，误差不随转动时间增长。
   - 这段换算抽成 `math::AngleUnwrapper`（`src/utils/math`），带单元测试：一直朝一个方向转几十万拍，与 double 算的真值比。
4. **`reset()` 语义写进接口注释**：复位后第一次 `update()` 用当时的测量初始化内部状态（PID 清零就够，观测器拿它做初值）。
5. **接口约定写进 `axis_loop.hpp` 的类注释**：纯计算、SI、不读时间；角度连续、目标已展开；`apply()` 在每次 `update()` 之后、`set_torque()` 之前调用一次，收到的是总限幅之后的力矩减去重力前馈；输入非有限时输出 0 且不污染内部状态；`init()` 自己检查参数。
6. **测试拆两份**：`test/host/unit/gimbal/axis_law_scenarios.hpp` 放被控对象与控制律无关的闭环场景（写成对控制器类型通用的模板，只要求"造控制器"的函数）；`axis_loop_test.cpp` 放 PID 版的 `make_controller()`、全部通用场景与 PID 特有场景（积分限幅、`rate_target`、`Gains` 检查）。通用场景文件里不出现 `Gains`、`kp`、`integral`、`rate_target`。
7. **不在本条做**：目标转动速度上限移到 `Gimbal`（附录 D.4.6）。它是行为变化，与操作输入/仲裁那套的"按开火吸目标"一起做，单独一个 `feat:`。

**Reason**：

- 换控制律时只动 `axis_loop.{hpp,cpp}`、profile 里 `controller` 的数值、控制律测试里的 `make_controller()` 与特有场景；`gimbal.{hpp,cpp}`、组合根、`gimbal_probe.py` 不用动。
- 参数不透明是把"控制律长什么样"收进一个类里；输入打包是把"控制律需要什么"变成可扩展的数据；连续角度与 reset 语义是以后 ESO 能直接用的前提（这两条现在不做，换成观测器时会在 ±π 和一使能两处出问题，而且很难查）。
- PID 下这些改动行为等价：`params.hpp` 的数值原样搬过去、只多套一层花括号，宿主测试全过。

**Alternatives / Rejected**：

- 保持 `update(angle, target, rate, feedforward, dt)` 的位置参数：加一个输入就改签名，调用点全是位置参数、看不出含义。否决。
- 在 `Gimbal` 里判断"当前控制律是不是 PID"、按类型分支：控制律就该是可替换的，判断类型等于把控制律的知识漏到 `Gimbal`。否决。
- 连续角度放到控制律内部算：每个控制律都要写一遍，而且 `Gimbal` 的目标限位换算也要用它（那是 `Gimbal` 的事）。否决。
- 现在就把目标速度上限（D.4.6）搬进 `Gimbal`：没有 RATE/ABSOLUTE 目标模式，验收里"跳 0.5 rad"的场景造不出来；和按开火吸目标一起做才完整。推迟。

**回滚**：revert 本条相关提交，`AxisParameters` 回到直接摊开 `Gains`、`update()` 回到位置参数、去掉连续角度与 `yaw_continuous_rad`；`params.hpp` 与测试同步回退。不涉及生成区。

---

## Decision-20261105-03（操作输入与仲裁：遥控器为中心，仲裁集中管安全与功能，云台加手动模式与 `gimbal.state`，Accepted）

- **Date**：2026-11-05
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：设计登记；代码与宿主测试随后落地，上板验收后改 Accepted
- **Source**：负责人的要求"机器人的功能开不开由遥控器决定；第一个功能是自瞄：大范围移动靠操作手，按住开火时自瞄才接管，手感接近游戏里的辅助瞄准"；工作笔记（`notes/`，不入库）。本条取代 Decision-20261105-01 第 10 条里"遥控临时发布 `safety.stop`"那部分
- **影响范围**：新增能力 `app/command` 与 topic `operator_input`、`remote.input`、`command.gimbal`、`gimbal.state`；`app/remote` 的输出从 `safety.stop` 改成 `remote.input`；`app/gimbal` 改订 `command.gimbal`、加手动模式、发布 `gimbal.state`；组合根的任务表与参数；`arch_check.py` 与架构 §5.4 的白名单加 `command`

**Context**：

- 现在只有一个"开关"：`remote` 自己判断拨杆、直接发布 `safety.stop`（Decision-20261105-01 第 10 条的临时做法，当时仲裁还没设计）。云台的目标来自 `pc_link.control`，谁在用上位机的目标、什么时候用，没有地方统一决定。
- 负责人定下的操作方式：**遥控器为中心**。功能的开关由遥控决定；第一个功能是自瞄，规则是"开了自瞄、并且按住开火，自瞄才接管"，松开开火就回到手动、从当前位置接着走。以后有键鼠，键鼠只是映射到同一组功能上，功能逻辑不再改。
- 图传、裁判系统还没到位（第二部分）。第一部分只用 SBUS 遥控，但结构要按最终版做，第二部分只加一个输入来源与几条绑定。
- 云台要能手动转（手柄摇杆 → 角速度），并且要让仲裁知道"现在瞄准哪里"才能判断自瞄目标远不远。这正好是 Decision-20261105-01 第 11 条留的"选目标"那处口子，`gimbal.state` 也是云台那边计划好的。

**Decision**：

1. **统一的操作输入**：每个输入能力把自己的协议换成同一种消息 `topics::OperatorInput`（摇杆归一化到 [−1, 1]、拨杆档位、鼠标、键盘、连没连着），类型放 `app/topics/operator_input.hpp`（只有类型、没有 topic 实例）；每个来源各一个 topic（现在 `remote.input`）。源里没有的那部分填空（`has_remote` / `has_keyboard_mouse`），第二部分加键鼠时消息不用改。
2. **`remote` 只做翻译**：SBUS → `remote.input`。摇杆的中位、量程、方向、死区与拨杆的门限、档位写进 profile 的参数；失控保护或超时只把 `connected` 置假，摇杆与拨杆保持上一份正常值（失控帧里的值不可信，与 596e010 同一条道理）。`remote` 不再发布 `safety.stop`，也不再自己判断拨杆代表什么。
3. **仲裁 `app/command`**：读各输入与 PC 目标，把遥控的拨杆翻译成功能（RUN、AUTO_AIM、FIRE），发布 `safety.stop` 与 `command.gimbal`。
   - 功能 = 最多两条绑定（来源 + 控件 + 档位/掩码 + 按住或切换），任一条成立即成立；组合键用掩码；`TOGGLE` 在上升沿翻转、断开时清零。
   - **安全**：`stop = !(连着 && RUN)`；`arm_sequence` 只在 RUN 的上升沿加 1；**上电第一条消息与断开后重连都取基线**，不算上升沿（要拨回去再拨上），与现在 `remote` 的行为一致。每轮都发布，安全门靠超时判断发布者挂了。
   - **连着**：收到过消息、最近一次**收到**的时刻（仲裁自己记的 `now`）在 `input_timeout_us` 内、消息里的 `connected` 为真。新鲜度不用消息里的时间戳，原因与云台那条相同（别的任务填的时刻可能晚于本轮 `now`，无符号相减会下溢；而且发布任务挂掉时最后一条消息一直写着"连着"）。
4. **云台指令 `command.gimbal`**：`GimbalMode` 三种——`HOLD`（目标不变）、`RATE`（手动角速度，云台自己积分）、`ABSOLUTE`（世界系目标 + 角速度前馈）。选法：不在运行 → HOLD；自瞄开着、按住开火、PC 目标有效、且 PC 目标离当前瞄准方向不超过 `engage_range_rad` → ABSOLUTE；其余 → RATE。
5. **自瞄接管范围在 MCU 这边兜底**：选哪块装甲板是视觉的事，MCU 只防止视觉突然换到远处目标时云台一下甩过去；检查是持续的。当前瞄准方向来自云台发布的 `gimbal.state`（不让仲裁自己从 `imu.attitude` 算，那等于把"板子跟着 pitch 转"的假设复制一份）。
6. **云台加手动模式与目标转动速度上限**：`RATE` 每来一份新姿态 `目标 += 角速度 × dt`，再走现有的关节角钳位；被钳住时把钳完的目标写回（否则摇杆一直往限位外推会积分饱和），没被钳住时不写回（避免每拍舍入误差累积）。目标转动速度上限 `maximum_target_rate` 在 `Gimbal` 里、与控制律无关：每拍平滑目标最多走 `maximum_target_rate × dt`，被限住时前馈用平滑目标实际的移动速度、否则用指令带的前馈。`ABSOLUTE → RATE` 从当前目标接着走（松开开火不跳回去）。
7. **`gimbal.state`**：每轮发布模式、实际用的目标、测量的 yaw/pitch、yaw 关节角（底盘以后跟随云台直接用）。`Mode` 加 `MANUAL = 4U`，原有取值不变。
8. **`Gimbal` 删掉**与 PC 目标有关的判断：`GIMBAL_FLAG`、急停请求位、有效期与 `target_timeout_us`（改名 `command_timeout_us`）都搬到仲裁；云台只按 `command.gimbal` 的模式出力。状态机、使能、两轴同进同出、重力前馈、限位换算、被钳时清前馈、没有新姿态时重发力矩、`AxisLoop` 都不动。
9. **线程**：仲裁放在 gimbal 任务里、云台之前（`gimbal_receive → command_step → gimbal_step → safety_step → gimbal_transmit`）。急停当轮生效；自瞄目标不走 5 ms 的遥控周期。
10. **白名单**：`app/command` 加进 `arch_check.py` 与架构 §5.4；`app/referee` 等第二部分再做时再登记。
11. **第二部分不做**：图传、裁判系统、键鼠、来源切换规则都留到第二部分；绑定里的 `source` 字段现在就留着，params 的写法以后不用改。

**Reason**：

- 功能与安全集中在一处判断，第二部分加键鼠时只多一个来源与几条绑定，功能逻辑一份；如果让 `remote` 继续直接发 `safety.stop`、云台继续直接读 `pc_link.control`，键鼠接进来时安全和自瞄的判断都要复制一份。
- 自瞄"按住开火才接管"是负责人定的手感：大范围移动靠操作手，按下开火的那一刻才吸到附近目标，松开就回到手动。
- 接管范围放在 MCU 是兜底，不是选板；视觉仍然负责挑最近的目标。
- 手动积分放在云台，不放在仲裁：积分后的目标要钳在机械限位里，而限位与底座倾斜只有云台知道；切换模式要从当前目标接着走，当前目标存在云台里。

**Alternatives / Rejected**：

- **把键鼠映射成"虚拟遥控器"**（Ctrl+R 等于把运行拨杆拨上）：拨杆是状态、按键是瞬时的，键鼠要冒充拨杆就得自己维护"按一下切换"的状态；鼠标是速度、摇杆是位置，冒充摇杆会在 ±1 饱和，手感也不同。映射到"功能"这一层时"按一下切换"就是绑定的一种（TOGGLE），不用另造虚拟拨杆。否决。
- **仲裁放在 `remote` 任务里**：遥控 5 ms 一轮，自瞄目标会多 0–5 ms 延迟。否决；放在 gimbal 任务里、云台之前。
- **让云台自己判断"PC 目标有没有效"**（现状）：与安全、功能判断分在两处，第二部分加键鼠时要改两遍。否决。
- **用消息里的 `timestamp_us` 判断输入新不新鲜**：跨任务填的时刻可能晚于本轮的 `now`；发布任务挂了时也看不出来。否决，用收到时刻。
- **自瞄接管范围放到视觉**：视觉要挑最近的目标，但视觉突然跳到远处目标时 MCU 没有兜底。两边都做，MCU 这边是兜底。否决"只靠视觉"。
- **现在就把键鼠、图传、裁判系统的结构一起做**：没有硬件，协议、CRC、波特率都要抓包确认。推迟到第二部分。

**实现与验证（2026-11-05）**：

- 第 0–4 步的代码、宿主测试与文档已落地：`topics/operator_input.hpp`、`topics/remote.hpp`、`topics/command.hpp`、`topics/gimbal.hpp`、`app/command/arbiter`；`remote` 只发 `remote.input`；`gimbal` 改订 `command.gimbal`、加 `MANUAL`、目标转动速度上限（`AxisParameters::maximum_target_rate`）与 `gimbal.state`。
- 宿主测试：`remote_input`/`remote_reject`、`arbiter_*` 12 个场景、`gimbal_*` 21 个场景；四个固件构建通过。
- **尚未上板**：遥控的通道与门限、拨杆的功能映射、手动方向、自瞄接管范围都要上板核对（`params.hpp` 里现在是占位值）。本条在那些核对通过后改 Accepted。
- 与计划不一样的地方：
  - 仲裁的 `Parameters` 用 `std::array<Bindings, FUNCTION_COUNT>` 按下标对应功能，params 里每条绑定单写一行并加注释（比嵌套的花括号可读）；
  - `remote` 的安全逻辑（拨杆上升沿、`arm_sequence`）在同一个提交里整体搬到仲裁，`remote` 不再保留任何与安全有关的参数；
  - 云台在**没有被钳住**时不写回目标（计划里只说了被钳住时写回），避免每拍换算的舍入误差累积。

**上板与补充（2026-11-06）**：

- 上板核对（`docs/ai/decisions/2026-11-06-云台点亮上板/`）：
  - 发现组合根漏了 `g_command.init()`，已在 `ed51668` 补上；
  - 遥控按实测标定；
  - 安全门四项测试（放开、拨回、断开重连不放、拨回再拨上）都通过。
- **`ABSOLUTE` 的目标按 PC 给的角速度外推到本轮**：目标 + 角速度 × 距收到那一帧的时间，最多外推 20 ms。
  - 原因：PC 两帧之间（视觉约 100 Hz）目标是阶梯，前馈却是连续的速度，两者对不上。
  - 台架上 PC 按 1 kHz 发时，USB 偶尔卡一下，帧晚到再补上时目标会跳一下，云台的目标平滑会把前馈打到上限，力矩瞬间打满一拍。辨识录制中约占 0.1% 的样本。
  - 宿主测试 `arbiter_extrapolate` 覆盖：线性外推、20 ms 上限、新帧到达从新帧算、yaw 跨 ±π 回绕。去掉外推、或去掉上限，都会被它抓到。
  - 上板复核（`180899b`，pitch 4 Hz 扫描）：单点力矩尖峰从 1.43% 降到 0.35%，打满从 1.12% 降到 0.18%，跟踪不变（`docs/ai/decisions/2026-11-06-云台辨识/` 的"外推的上板复核"）。

---

## Decision-20261106-01（控制律框架：线性 ESO、状态反馈、离线设计与辨识工具，Accepted）

- **Date**：2026-11-06
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：设计登记；**第一部分（第 0–6 步，不上板）已于 2026-11-06 落地并通过宿主验证**；上板录到数据、第二部分的 LQR + ESO 验收后改 Accepted
- **Source**：负责人的工作笔记（`notes/LQR与ESO框架指引.md`，不入库，对照 `dev` 的 `5202f1b`）；负责人的要求"做一套通用的控制律零件：线性 ESO、状态反馈，以及电脑上的设计工具和辨识工具"
- **影响范围**：新增 `src/lib/estimate/eso.{hpp,cpp}`（删 `extended_state_observer.hpp`）、`src/lib/control/state_feedback.hpp`、`tool/control/`；`app/gimbal` 加录制与在线调参通道、`AxisLoop` 的约定加两条；链接脚本 overlay（另见 Decision-20261106-02）；Release 调试信息（另见 Decision-20261106-03）；`params.hpp` 的第二部分参数

**Context**：

- 云台现在用 PID 串级（`AxisLoop`，Decision-20261105-01、-02），上板调参还没做（plan 云台第 6 步）。即便把 PID 调好，摩擦、重力前馈误差、底盘耦合这些扰动也只能靠积分慢慢补。
- 想要的是一套可以复用的零件：观测器（线性 ESO）、状态反馈（K 在电脑上算好，板上只做乘法）、电脑上的设计工具（模型 + Q、R → K）与辨识工具（录到的数据 → J、摩擦、重力、延迟）。云台先用 PID 点亮，点亮时顺便录辨识数据，辨识出模型后把 `AxisLoop` 换成 LQR + ESO；以后的底盘轮速、摩擦轮、大 yaw、轮腿都用同一套零件。
- 迁移源带来的 `src/lib/estimate/extended_state_observer.hpp` 没人用、没有测试：非线性 `fal`、函数指针修正、10 阶上限、只测角度（n = 2），反而用不上陀螺仪。它不是这套零件的基础，留着只会让人以为它是。

**Decision**：

1. **ESO 重写**（第 1 步）：`src/lib/estimate/eso.{hpp,cpp}`，类 `estimate::Eso<Order>`，替换旧实现（旧文件删掉）。线性、离散、**当前估计形式**（每拍先预测、再修正，修正后的值就是这一拍的估计，比预测形式少一拍滞后）；`Order` 只支持 1、2（增益有闭式解，`static_assert` 挡住其他阶数）；增益按带宽 ω₀ 一个数配置（误差的 `Order + 1` 个极点都在 `e^(−ω₀·h)`）；`init()` 检查 ω₀、b₀、h 与 ω₀·h，只换参数与增益、不动状态（在线调参靠这一点）；`reset()` 后第一次 `update()` 用测量初始化；`dt` 超过 10 倍设计周期时不跨着预测（前 `Order` 个状态用测量重新初始化，扰动估计保留）；输入非有限时返回 false、状态不动。旧的非线性 `fal`、`CorrectionFunction`、诊断计数、10 阶上限都不搬过来。
2. **状态反馈**（第 2 步）：`src/lib/control/state_feedback.hpp`，命名空间 `control`，只有头文件（模板 `StateFeedback<States, Inputs>`）：`u = −K·(x − x_ref)`，K 作为数据给进来（行是输入、列是状态），可以每拍换 K（以后按腿长调度）。不在板上检查闭环稳定性：N 阶特征值不划算，具体的控制律自己做（云台用 §3.3 的三个不等式）。
3. **K 在电脑上离线算**（第 3 步）：`tool/control/lqr_design.py`（零阶保持离散化 → DARE → K → 闭环极点与 ω_n、ζ → 可直接粘贴的 C++ 片段，注释里带可重跑的命令）、`models.py`（被控对象的连续 A、B 与状态名）、`requirements.txt`（numpy、scipy）、`README.md`。板上不解 Riccati 方程。理由：
   - 轮腿的 K 随腿长变：离线对一组腿长求 K、拟合成多项式，板上按腿长求值；启动时解一次覆盖不了；
   - 选 Q、R 要看闭环极点、阶跃响应、模型误差下的余量，这些都在电脑上看；
   - 板上少一个求解器：没有"不收敛""精度不够"这类故障，也不占启动时间；
   - 速度不是问题：每拍的 `u = −Kx` 只有几十次乘加。工具的自检（`--selftest`，复现设计表）在本地跑，CI 只对 Python 做 ruff 与 black。
4. **云台的调试接口**（第 5 步）：录制（`Gimbal::CaptureSample`、`Capture`、`Config` 带存储指针与容量，在 `update_report()` 里每份新姿态录一条）与在线调参通道（`Gimbal::Tuning`、`AxisLoop::retune()`，改完 `sequence` 加 1 才生效，无效时整块拒绝并记 `rejected_count`）。`AxisLoop` 的约定加两条：`retune()` 换参数、不清内部状态；`Parameters` 只放 `float` / `std::uint32_t`（调试器只有写对齐的 32 位量才不停核）。安全参数（总限幅）不进调参区，只从 `params.hpp` 来。
5. **上板调参与取数用 EmberProbe**（VS Code 插件，经 SWD 不停核）：在线改参数、看波形、触发录制、按切片把录制缓冲导出成 CSV。不自己写 OpenOCD 读取工具（`tool/debug/gimbal_probe.py` 留着，用于写日志与脚本化）。辨识工具 `identify_axis.py`（第 6 步）读导出的切片。
6. **参考轨迹前馈**（第二部分实现）：角加速度前馈 αr（上位机给）；库仑摩擦前馈 `F̂c·tanh(ωr/ωs)`（按参考角速度算，**那份力矩不送进 ESO**）；ESO 补偿系数 `k_c`（0–1）与补偿限幅（上板调试的旋钮）；通用场景加正弦跟踪。不采纳：角度积分（LQI）、按"下发力矩 − 反馈力矩"积分的偏置、按角速度与参考加速度决定 ESO 接不接入、角度误差死区、随 J 变的连续 K。
7. **角加速度由上位机给**（第三部分，方案一）：协议改动在 `foray_interfaces`（控制快照末尾追加 yaw、pitch 的角加速度，由负责人在算法组那边定），本仓只做准备，协议定稿之前不开工（规则 11：改协议先改生成器）。
8. **云台先用 PID 点亮**：换控制律是第二部分，录到辨识数据以后另开一条决策（参数结构变了、行为变了、PID 版删掉）。
9. **与之前说法不同的地方**：ESO 放 `src/lib/estimate`（指引 1 §8 原来写的是 `src/lib/control`）——它是观测器，与 VQF、四元数 EKF、零偏标定同类；`lib/control` 放"误差 → 控制量"的东西（PID、斜坡、状态反馈），两个 lib 之间不产生依赖，控制律在能力里组合它们。另外，指引 1 没有参考轨迹前馈，本指引对照南理工的 yaw 自瞄控制器后补上（§3.8）。

**Reason**：

- 零件与产品分开：观测器、状态反馈、设计工具、辨识工具都是通用的，云台只是第一个用户；第二部分的 `AxisLoop` 只做组合，不改零件。
- 线性、按带宽配置是最省事的：只有一个 ω₀ 要调，参数有物理意义（b₀ 靠辨识，ω_n、ω₀ 是两个带宽）。非线性 `fal` 那套修正函数在嵌入式里既难调又难查。
- 离线算 K、在线只做乘法的理由见第 3 条；辨识必须在实物上做，因为 b₀ = 1/J 是 ESO 唯一要"知道"的模型参数，延迟决定 ω₀ 能给多高。

**Alternatives / Rejected**：

- **保留旧的 `ExtendedStateObserver`、往上加功能**：非线性 `fal`、函数指针修正、10 阶上限都在这套零件里用不到；按角度观测（n = 2）用不上陀螺仪，扰动估计还多一拍滞后。删掉重写比改便宜。否决。
- **ESO 放 `src/lib/control`**（指引 1 §8 原来的说法）：观测器不产生控制量，放进去以后 `control` 里既有"误差 → 控制量"又有"测量 → 估计"，两类东西混在一起。否决。
- **板上解 Riccati 方程**：轮腿的变 K 覆盖不了，还多一类故障与启动时间的开销。否决。
- **启动时解一次、以后不换 K**：腿长变化时 K 就错了。否决。
- **给 `StateFeedback` 加闭环稳定性检查**：N 阶特征值在板上算不划算，而且"稳定"的判据与具体控制律的模型有关。由控制律自己检查。否决。
- **在线调参直接改对象里的数**：`AxisLoop` 的参数在 `init()` 里换算过（PID 现在是 `control::PID::Config`，以后 ESO 要从 ω₀ 算增益），直接改要么不生效、要么只改了一半。必须走"改完 `sequence` 加 1、由云台统一检查后生效"的通道。否决。
- **自己写 OpenOCD 读取工具导出录制**：EmberProbe 已经能把全局变量按切片导出成 CSV，再写一遍是重复劳动，而且探针同一时刻只能有一个 OpenOCD。否决。
- **在 `Reference` 里加角加速度、但不做第三部分的协议**：字段现在加也可以（PID 不用），但协议没定之前没有数据来源，等第 12 步一起做。推迟。

**实现与验证（2026-11-06，第一部分第 0–6 步）**：

- 第 0 步：本条与 Decision-20261106-02、-03 登记，plan 加"控制律框架（LQR + ESO）"小节。
- 第 1 步 `feat/linear-eso`：`src/lib/estimate/eso.{hpp,cpp}`（1–2 阶、当前估计形式、带宽配置），删旧 `extended_state_observer.hpp`；宿主测试 `eso`（增益即极点、常值与斜坡扰动、b₀ 偏差、2 阶速度估计、复位、断档、换参数、dt 抖动、非有限输入、参数检查）。故意改坏 5 处（两个增益对调、预测形式、漏 b₀·u、修正误差写反、断档清扰动）都被抓到。
- 第 2 步 `feat/state-feedback`：`src/lib/control/state_feedback.hpp`；宿主测试 `state_feedback`（手算、6×2 与朴素矩阵乘法对账、符号、无效 K 与输入、离散双积分器闭环与不稳定对照）。改坏 2 处被抓到。
- 第 3 步 `feat/lqr-design-tool`：`tool/control/{models.py,lqr_design.py,README.md,requirements.txt}`；`--selftest` 复现设计表四行（误差 < 1e-4）、0.1 ms 下与连续公式相差 0.28%/0.14%、DARE 残差 4.6e-16、两条命令 K 相同。改坏 2 处自检都失败。
- 第 4 步 `feat/axi-overlay`：`platform/st/dm_mc02/board/overlay.ld`（见 Decision-20261106-02）。
- 第 4b 步 `build/release-debug-info`：Release 改 `-Os -g3`（见 Decision-20261106-03）。
- 第 5 步 `feat/gimbal-debug-interface`：`Gimbal::CaptureSample`/`Capture`/`Tuning`、`AxisLoop::retune()`、组合根 `.axi_bss` 里的 4096 条存储、`link_probe.py --sweep-axis`；宿主测试 `gimbal_capture`、`gimbal_capture_off`、`gimbal_tuning`、`gimbal_tuning_reject` 与 `axis_loop` 的 retune 检查。改坏 4 处（`apply()` 不做抗饱和、retune 清积分、录制不看新姿态、没有新姿态也处理调参）都被抓到。
- 第 6 步 `feat/axis-identify-tool`：`tool/control/identify_axis.py`；`--simulate` 两个轴都通过（pitch：J +0.2%、Fc −7%、G +0.1%、延迟 3 拍；yaw：J +0.1%、Fc −7%、c +0.2%、延迟 3 拍，真值延迟 2 拍，全在 ±1 内）；另用 24 个按 EmberProbe 格式写出的切片跑过读取路径。
- 合计：ctest 83 → 90 项全过（复查后补了 `gimbal_tuning_idle`）；六个固件（bringup/infantry/link × Debug/Release）构建通过；`arch_check`、format、naming 通过；infantry Release FLASH 121,500 → 122,764 字节（录制与调参代码），`.axi_bss` 163,840 字节（4096 × 40）。
- 与原计划不一样的地方：
  - ESO 的常值扰动收敛用 **6/ω₀** 检查（两个极点重合，误差按 k·β^k 衰减：5 个时间常数时约 4%，6 个才进入 2%）；
  - 没有录制存储时 `request_capture()` 不写 `request`（"没有效果"），另加 `gimbal_capture_off` 场景；
  - 在线调参把两个控制律**拷贝**出来各 `retune()` 一次，全部通过才换回去（`AxisLoop` 可以拷贝，积分跟着复制，符合"不清内部状态"）；
  - `link_probe.py --sweep-axis` 在第 5 步一并做了（原计划第 5 步只给出了接口）；
  - 辨识工具把每段按 `time_us` 重采样到均匀 dt（Savitzky–Golay 要求均匀采样），兼容 32 位 `time_us` 回绕，遇到时间跳变报错；列名允许前缀（`g_gimbal_capture.pitch_rad`），实际列名待第一次导出后【核对】。
- **还没做的**（第二、三部分）：`AxisLoop` 改写成 LQR + ESO + 参考轨迹前馈、上板调参、RoboLink 的角加速度字段。
- **按负责人复查修正（2026-11-06）**：在线调参原来放在"没有新姿态就返回"之后，DISABLED、ENABLING 时根本走不到——安全门锁着时改参数（最安全的改法）看不到 `applied_sequence` 动、被拒也不知道。改成每份新姿态都处理（不管模式），补场景 `gimbal_tuning_idle`（锁着时改参数当场生效/被拒，使能后参数还在）。

**上板辨识（2026-11-06，第 7 步）**：记录见 `docs/ai/decisions/2026-11-06-云台辨识/`，每轴三段数据在 `test/data/gimbal/`。

- pitch（直连）：J 0.0037 kg·m²（b₀ 270），延迟约 4.2 ms，G −0.046 N·m，Fc 0.09 N·m。
- yaw（同步带）：J 0.0029 kg·m²（b₀ 340），延迟约 8.7 ms，Fc 0.085 N·m。
- 用 MANUAL 段交叉验证，两轴的 J 都相差不到 10%。
- 与原计划不一样的地方：
  - **yaw 的延迟是 pitch 的两倍**（同步带的弹性），ω₀ 上限只有约 52 rad/s，原定统一的起步值 ω₀ 100 对 yaw 不成立，第 8、9 步按轴给；
  - 辨识工具的延迟扫描从 5 拍放到 15 拍；
  - 电机反馈力矩像是被低通过，不能当真实力矩，回归用下发力矩。

**回退**：各步是独立的 `feat:` 提交，按步 revert；删掉的旧 ESO 文件随第 1 步一起回来。不涉及生成区。

---

## Decision-20261106-02（链接脚本 overlay 落地：AXI SRAM 的 `.axi_bss` 段，例外 X-03 关闭，Accepted）

- **Date**：2026-11-06
- **Status**：**Accepted**（2026-11-06 落地：六个固件链接通过、超容量的反向验证报出 ASSERT）
- **Source**：架构 v2 的例外 X-03（"链接脚本 overlay：第一个自定义段出现时落地"）；云台录制需要 160 KB 的静态缓冲（`notes/LQR与ESO框架指引.md` §3.6）
- **影响范围**：新增 `platform/st/dm_mc02/board/overlay.ld`；`platform/st/dm_mc02/CMakeLists.txt` 的 board 段；architecture 的例外表与 §6；AGENTS §2 的路径；`tree.md`

**Context**：

- 录制要 1 kHz 的角度、角速度、力矩，一条 40 字节、4096 条共 160 KB。DTCM 的 `.bss` 默认放这里，Release 固件实测只剩约 25 KB，要留给以后的底盘、发射、裁判系统；AXI SRAM（RAM_D1）还空着约 300 KB。所以录制缓冲必须放 AXI SRAM，也就是一个自定义段。
- 生成的 `STM32H723xG_flash.ld` 属于 CubeMX 生成区，禁止手工编辑（AGENTS §2）；自定义段用第二个 `-T` 追加 overlay（Q9、例外 X-03）。
- 三种写法都试过（先在 scratch、落地后又在仓库里复现过一遍）：
  - **第二个 `-T`、不加 `INSERT`**：干净、无告警，新段落在 RAM_D1 里 `.dma_buffer` 后面——用这个；
  - **第二个 `-T` + `INSERT AFTER .dma_buffer`**：报 `'.dma_buffer not found for insert'`；
  - **overlay 放前面 + `INSERT`**：能链上、也找得到 `.dma_buffer`，但报 `memory region 'RAM_D1' not declared`（overlay）与 `redeclaration of memory region 'RAM_D1'`（生成脚本）两条告警。
- 差别在 `INSERT` 的语义：按 GNU ld 手册，`INSERT` 把**它之前的全部链接脚本语句**搬到目标输出段之后，并且在输入段映射完之后才插入。overlay 排在生成脚本后面时，"之前的全部语句"就是整个生成脚本，`.dma_buffer` 自己也在被搬走的语句里，等到按名字找目标段时它已经不在原处，所以报 not found——生成脚本里确实有 `.dma_buffer`（第 234 行），只是被搬走了。overlay 排在前面时只搬 overlay 自己的语句，`.dma_buffer` 还在、找得到，但 overlay 先用到还没声明的 `RAM_D1`（它在后读的生成脚本里才声明），于是报那两条告警。

**Decision**：

1. **用法**：生成的 `.ld` 不动；overlay 作为第二个 `-T`、在 `target_link_options` 的**同一次调用里**写在生成脚本之后（保证顺序）；不用 `INSERT`——`INSERT` 会把 overlay 之前的全部链接脚本语句（这里是整个生成脚本，连同 `.dma_buffer` 自己）搬到目标段之后，目标段反而找不到了；把 overlay 提前虽然找得到，但 `RAM_D1` 先引用后声明会告警，两头都不好。
2. **段的语义**：`.axi_bss` 是大块静态缓冲，不给 DMA 用（DMA 可达的内存在 `.dma_buffer`），启动时**不清零**（`NOLOAD`，启动代码只清 `.bss`），代码不能假设里面是 0；录制只读自己写过的部分。
3. **自证**：overlay 里自带 `ASSERT(. <= _sstack, "RAM_D1: .axi_bss overlaps the interrupt stack")`，放超了在链接期报错，而不是运行期踩坏中断栈。
4. **文件路径**：`platform/st/dm_mc02/board/overlay.ld`（与 architecture §6 一致）；AGENTS §2 原来写的 `board/link/overlay.ld` 改成一致。
5. **CMake**：overlay 也进 `board_<板>` 的源文件列表（和生成的 `.ld` 一样，只为在 IDE 里看得见）与 `INTERFACE_LINK_DEPENDS`（改 overlay 会重新链接）。

**Reason**：

- 第二个 `-T` 不加 `INSERT` 是三种写法里唯一没有告警的：追加的 `SECTIONS` 按内存区域放置，不需要把生成脚本的语句搬来搬去（`INSERT` 正是要搬），也不必调整两个 `-T` 的先后。
- 段单独命名（不塞进 `.bss` 或 `.data`）：放进 DTCM 放不下，放进 `.bss` 会在启动时白白清零 160 KB（拖慢启动），放进 `.dma_buffer` 会与 DMA 的语义混淆。

**Alternatives / Rejected**：

- **手工改生成的 `.ld`**：违反生成区规则，重新生成即丢失。否决。
- **`INSERT AFTER .dma_buffer`**：生成脚本里确实有 `.dma_buffer`，但 `INSERT` 要把它之前的全部语句搬到目标段后面——overlay 排在后面时连同整个生成脚本一起被搬走，`.dma_buffer` 反而找不到；排在前面时只搬 overlay 自己，找得到，但 `RAM_D1` 先引用后声明，报两条告警。两种顺序都不干净。否决。
- **overlay 放在前面或 `-dT`**：能链上，但告警"内存区域未声明"与"重复声明"，CI 与本地都要背着这两条告警。否决。
- **录制缓冲放 DTCM、减小容量**：160 KB 放不下；减小到 25 KB 只有约 600 条（0.6 s），1–4 Hz 扫描做不了辨识。否决。

**实现与验证（2026-11-06，第 4 步）**：

- 新增 `platform/st/dm_mc02/board/overlay.ld`；board 的 CMake 把 overlay 放进源文件列表，并在同一次 `target_link_options` 里给两个 `-T`，`INTERFACE_LINK_DEPENDS` 也加上。
- 六个固件（bringup/infantry/link × Debug/Release）链接通过、没有任何告警；还没有东西放进 `.axi_bss` 时它是 0 字节，FLASH/RAM 用量与改前逐项相同（如 infantry Release text 113,820、data 7,680、bss 118,256）。
- 反向验证（不提交）：临时在组合根放一个 400 KB 的 `.axi_bss` 数组并从 `boot_init()` 引用（不引用会被 `--gc-sections` 回收、测不出来），链接报 `section '.axi_bss' will not fit in region 'RAM_D1'` 与 `RAM_D1: .axi_bss overlaps the interrupt stack`（后者是 overlay 自己的 ASSERT）。
- 第 5 步的录制缓冲放进去以后 `.axi_bss` 是 163,840 字节（4096 × 40），地址 0x24005140，在 RAM_D1 的 DMA 段之后；DTCM 的用量不变。

**回退**：revert 第 4 步的提交（删 overlay、board 段恢复只链生成脚本）；`tree.md` 与 architecture 同步回退。不涉及生成区。

---

## Decision-20261106-03（Release 带调试信息：`-Os -g0` → `-Os -g3`，Accepted）

- **Date**：2026-11-06
- **Status**：**Accepted**（2026-11-06：三个 Release 固件的 `.bin` 逐字节不变，ELF 带 `.debug_info`）
- **Source**：EmberProbe 与 gdb 要靠 DWARF 展开结构体；比赛用的固件是 Release（`notes/LQR与ESO框架指引.md` §3.9、§4b）
- **影响范围**：`cmake/toolchains/arm-gcc-common.cmake` 的 `CMAKE_C_FLAGS_RELEASE`、`CMAKE_CXX_FLAGS_RELEASE`

**Context**：

- 在线调参与录制要在**比赛用的固件**上做（Release，`-Os`），不是只能用 Debug（`-O0`）。但 Release 现在是 `-g0`，插件与 gdb 展不开 `g_gimbal.tuning_`、`g_gimbal.report_` 这类结构体，只看得到推测类型。
- GCC 的 `-g` 只影响调试信息，不改变生成的代码。2026-11-06 在 scratch 里实测：infantry 固件用 `-Os -g0` 与 `-Os -g3` 各编一次，`.bin` 的 SHA-256 都是 `3a05e366…`，ELF 从 204,100 字节变成 4,338,648 字节。

**Decision**：

1. `CMAKE_C_FLAGS_RELEASE`、`CMAKE_CXX_FLAGS_RELEASE` 从 `"-Os -g0"` 改成 `"-Os -g3"`（与 Debug 的调试信息级别一样）。
2. **验证**：改前、改后各编一次 bringup、link、infantry 三个 Release 固件，`sha256sum` 对比 `.bin` 必须逐字节相同；ELF 里有 `.debug_info`（`arm-none-eabi-readelf -S`）。
3. 只有 ELF 变大；`.bin`、`.hex`、烧进 Flash 的内容都不变，烧录与运行行为不受影响。

**Reason**：

- 调参、录制、看诊断都应该在比赛用的固件上做：Debug 固件的时序与代码大小都不一样，`-O0` 下的抖动与延迟不代表实际。
- 代价只是 ELF 变大（MB 级），对烧录（按 `.bin`）与 CI 的存档体积都无影响。

**Alternatives / Rejected**：

- **只在需要时切 Debug 固件调参**：时序不同，调出来的参数到 Release 上还要再验一遍；而且每换一次都要重新烧录。否决。
- **`-g1`**：只保留行号与函数，仍然展不开结构体。否决。
- **把调试信息放到别的段、或拆分 ELF**：没有必要，ELF 本来就不进 Flash。否决。

**实现与验证（2026-11-06，第 4b 步）**：

- `cmake/toolchains/arm-gcc-common.cmake` 的 `CMAKE_C_FLAGS_RELEASE`、`CMAKE_CXX_FLAGS_RELEASE` 改成 `"-Os -g3"`（注释同步）。
- 改前、改后各编一次三个 Release 固件的 `.bin`，SHA-256 逐字节相同：bringup `03acdf20…`、infantry `3a05e366…`、link `10ccf3f0…`；infantry 的 ELF 从 204,168 变成 4,338,664 字节，三个 ELF 都有 `.debug_info`。
- `arm-none-eabi-gdb` 用 Release 的 ELF 能展开 `gimbal::Gimbal::Report`（成员名、类型、顺序都对）；`gimbal_probe.py` 的用法示例改成 Release 的 ELF。

**回退**：revert 第 4b 步的提交，两个变量改回 `-g0`；不涉及生成区与源码。

---

## Decision-20261113-01（仿真宿主后端：`hal::UsbCdc` 落到伪终端，链路代码原样在 PC 上跑，Accepted）

- **Date**：2026-11-13
- **Status**：**Accepted**（2026-11-13：宿主回归 `host_sim_link` 14 项断言通过、`host-tests` 91/91、与仿真仓 `virtual_cdc.py` 联调进入 `USB_CONNECTED`）
- **Source**：仿真仓要把「上位机 → USB CDC → 下位机」这条链路打通，需要一个能跑**本仓真源码**的下位机；负责人问的是「能不能装载下位机代码 / 打通 USB CDC 虚拟通道」
- **影响范围**：新增 `platform/host_sim/`、`test/host_sim/`；根 `CMakeLists.txt` 的宿主分支与 `CMakePresets.json` 新增 `HOST_SIM`、`host-sim`。不改 `src/`、`app/`，不改固件与生成区

**Context**：

- 仿真里原本是 `ros_gz_bridge` 把 `/cmd_vel` 直接桥进 gz，协议层被完全绕过，验证不到「上位机发的帧到底会不会被固件正确解析」。
- 想在仿真里跑真固件，最直觉的是 QEMU/Renode。但 QEMU 没有 STM32H7 整机模型，更没有 USB OTG device 模型；Renode 有 `stm32h7.repl`，但 STM32 的 USB CDC 至今没有仿真支持（renode#722、renode#533 均未合并）。也就是说固件能跑起来，`hal::UsbCdc` 却没有外设，链路永远连不上。
- 本仓已经有 `host-tests` preset 与 `platform/mock`：`hal` 与 `hal/os` 的契约本来就是句柄类，实现可替换。缺的只是一个"把 USB CDC 换成宿主能提供的东西"的后端。

**Decision**：

1. 新增 `platform/host_sim/`，实现 `hal/os` 三件（`now_us()` 用 `steady_clock`、`CriticalSection` 递归锁、`Signal` 条件变量）与 `hal::UsbCdc`（打开环境变量 `DIESEL_SIM_USB_CDC` 指定的字符设备/伪终端，`cfmakeraw` + `VMIN=1`，写不完整进待发队列，100 ms 节流重开）。`src/` 与 `app/` **一行不改**。
2. `hal::UsbCdc` 的另一端是伪终端（PTY），由仿真仓的 `virtual_cdc.py` 提供一对互连的 PTY，上位机侧用同一份 `RoboLinkHostLink` 打开另一端。不用 usbip/tty0tty：前者要内核模块与 root，后者要自己编驱动；PTY 是内核自带、进程内可清理、CI 也能跑。
3. 不做 QEMU/Renode 全系统仿真：验证价值在**帧与状态机**，不在外设时序；真伪取决于跑的是不是同一份编解码与状态机，这一点 host_sim 已经满足。
4. 宿主构建二选一：`HOST_SIM=ON` 时编 `platform/host_sim` + `test/host_sim` 与 `firmware_sim`；否则仍是 `platform/mock` + `test/host`。两者**不能同时链接**（`hal::UsbCdc`、`hal::os` 符号重复）。
5. 控制快照仍然只记账、不执行（沿用阶段 A 的约定），本后端不改变这一点。

**Reason**：

- 宿主后端跑的是同一份 `hal::UsbCdc` 契约、同一份 `robolink` 编解码与 `Session` 状态机、"同一份 `app/pc_link` 逻辑，改的只有外设实现——这正是仿真要验的东西。
- PTY 不需要任何特权，`posix_openpt` / `openpt` 在 CI 容器里也能用；设备路径是环境变量，仿真仓可以按轮次换名，不污染宿主。
- `host_sim` 与 `platform/mock` 互斥，避免"两个 `hal::UsbCdc` 实现同时进链接"这种静默错误；用 option 而不是新 preset 之外的新开关，构建入口只有 `host-tests` 与 `host-sim` 两个。

**Alternatives / Rejected**：

- **QEMU/Renode 跑真固件**：STM32H7 + USB CDC 都没有可用模型，做不出来。否决（理由写在 Context）。
- **usbip / tty0tty / vhci 驱动**：要内核模块或自编驱动，仿真仓的使用者得先配环境。否决。
- **在 `app/pc_link` 里加一层"模拟模式"**：等于把仿真逻辑塞进产品能力，且绕过了真实的 `hal::UsbCdc` 契约。否决。
- **让仿真直接调 `robolink` 的编解码而不经 `hal`**：验不到字节流与判活，和现有 `ros_gz_bridge` 直连没有本质区别。否决。

**实现与验证（2026-11-13，第 1–3 步）**：

- 新增 `platform/host_sim/host_os.cpp`、`host_usb_cdc.cpp`（`platform_host_sim` 库），组合点 `app/host_sim/main.cpp` 与可执行目标 `firmware_sim` **放在根 `CMakeLists.txt`**（与固件目标同一层，框架目录不引用产品，规则 15），`test/host_sim/host_sim_link.cpp`；根 `CMakeLists.txt` 加 `option(HOST_SIM)` 并让宿主分支二选一；`CMakePresets.json` 加 `host-sim`。
- 调试中修掉三个真问题：PTY 默认行缓冲会吞/改二进制帧（必须 `cfmakeraw`）；`VMIN=0` 时"没数据"与"断开"都返回 0（必须 `VMIN=1`，空读是 `EAGAIN`）；`posix_openpt` 的主端默认阻塞（测试要 `O_NONBLOCK`，否则挂死）。
- 文件落位：`platform/host_sim/` 只留 `hal` 的两个实现与库目标（框架，不引用产品）；组合点 `app/host_sim/main.cpp` + 可执行 `firmware_sim` 在根 `CMakeLists.txt`，与 `firmware_<profile>` 的结构一致。
- `ctest --test-dir build/host-sim`：`host_sim_link` 0.50 s 通过，14 项断言（握手到 READY、控制快照记账、HELLO_ACK status=OK 与版本 v0.2、静默 500 ms 退回 `USB_CONNECTED`、主端关闭后 `DISCONNECTED`）；`build/host-tests` 91/91；`arch_check.py scan`「架构检查通过」；`format.py --check` 221 个文件完成。
- 与仿真仓联调：`virtual_cdc.py` 建 `/tmp/diesel_host`、`/tmp/diesel_mcu`，`DIESEL_SIM_USB_CDC=/tmp/diesel_mcu ./firmware_sim` 输出 `state=USB_CONNECTED connected=1`。
- 未跑：`arch_check.py graph/atomics/callbacks` 需要 arm 构建产物（本机无 arm 工具链）；`naming.py` 需要 clang-tidy 18（本机只有 clang-format 18.1.8）。

**脚本改动**：`tool/ci/arch_check.py` 的一级目录白名单加 `platform/host_sim` 与 `app/host_sim`（规则 12 新增一类目录，按 AGENTS §5「先登记再改脚本」在本决策里登记）。

**回退**：删除 `platform/host_sim/`、`app/host_sim/` 与 `test/host_sim/`，`option(HOST_SIM)` 默认 OFF 时宿主构建行为与之前完全一致；不影响固件与生成区。

---

## Decision-20261125-01（恢复 5 V 输出：无线烧录器供电，Accepted）

- **Date**：2026-11-25
- **Status**：**Accepted**（2026-11-25：三个 profile 构建通过；上板 `GPIOC_ODR = 0x0000E009`，DC5 为高，见[上板记录](docs/ai/decisions/2026-11-25-IMU快速启动上板验证/README.md)）
- **Source**：负责人 2026-11-25："在上一个固件中，关掉了 5 V 的额外供电，需要重新打开，不然无线烧录器的供电无法工作，目前烧录器处于有线状态下，可以直接烧录"
- **影响范围**：`config/assembly/{bringup,infantry,link}_dm_mc02.cpp`、`config/profiles/link_dm_mc02/params.hpp`、`config/profiles/link_dm_mc02/profile.cmake`、`app/actuator/power_outputs.hpp` 的注释

**Context**：

- 迁移源的启动入口（`archive/pre-rebuild:config/assembly/entry_legacy.cpp`）在 `boot_init()` 里把 `POWER_5V` 写成 HIGH。
- 重建时 `PowerOutputs`（Decision-20261101-06）只把两路 24 V 收进 profile 的数组：5 V 不是电机电源，当时没跟上。
- 板上的 5 V 输出给无线烧录器供电。5 V 关着时只能用 USB 线烧录，无线模式用不了；任何一份"忘了 5 V"的固件烧进去，下一次无线烧录就做不了。

**Decision**：

1. 电源表改成三路：两路 24 V 加 5 V（`board::POWER_5V`），bringup、infantry、link 三个 profile 都在 `boot_init()` 里打开。
2. link profile 原来不接电源输出，为 5 V 增加 `actuator` 能力与 `POWER_OUTPUTS` 参数。
3. `PowerOutputs` 的注释从"接在这些输出上的电机随之上电"改成"24 V 电机电源与 5 V 外设电源"。

**Reason**：

- 5 V 与 24 V 都是"上电就打开"的板级电源，放进同一张表最省事，以后新增 profile 也不会漏。
- 5 V 的负载是烧录器这类外设，不是电机：打开它不会让云台动（安全门仍锁着、达妙电机上电默认失能）。

**Alternatives / Rejected**：

- **只在 infantry 加 5 V**：link 与 bringup 固件都会把 5 V 关掉，下一次无线烧录就断供。否决。
- **在 `hal::init()` 里打开 5 V**：板级 port 偷偷改硬件状态，组合根看不见，违反"板级资源在组合根注入"的约定。否决。
- **把 5 V 做成独立能力**：只为一路电源多一个 target，没有收益。否决。

**实现与验证（2026-11-25，第 1 步）**：

- 三个 profile 的 Debug 固件构建通过（bringup FLASH 239,392 B、infantry 284,200 B、link 223,512 B）；`tool/ci/format.py --check` 221 个文件完成。
- 上板（2026-11-25）：烧 infantry Release 固件后 `GPIOC_ODR`（`0x58020814`）= `0x0000E009`，bit 15（DC5）与 bit 14/13（两路 24 V）都是 1；见[上板记录](docs/ai/decisions/2026-11-25-IMU快速启动上板验证/README.md)。

**回退**：revert 本提交，三个数组恢复两路 24 V，link profile 的 `actuator` 与参数一并删掉。

---

## Decision-20261125-02（IMU 上电快速 READY：短静止窗口先出力，精确标定转后台，Accepted）

- **Date**：2026-11-25
- **Status**：**Accepted**（2026-11-25：宿主测试 92/92、三个 profile 构建通过；上板冷启动 0.66 s、热复位 0.16 s，见[上板记录](docs/ai/decisions/2026-11-25-IMU快速启动上板验证/README.md)）
- **Source**：负责人 2026-11-24"肯定是越快越好"、"能接受前几十秒在临时零偏下工作"；2026-11-25 选择先写代码、上板验证随后
- **影响范围**：`src/lib/estimate/gyro_bias_calibration.{hpp,cpp}`、`app/imu/imu.{hpp,cpp}`、`app/topics/imu.hpp` 与 `app/gimbal/gimbal.hpp` 的注释、两个 profile 的 `IMU` 参数、`docs/ai/guide/{上位机接入现状,云台上板调参清单}.md`

**Context**：

- 冷启动约 42 s 才进 READY，拆开是：加热 39.5 → 50 ℃ 约 15 s、温度稳定门槛 20 s、静止窗口 5 s、其余约 2 s；热复位也要 20 + 5 s。云台只在 `SETTLING` 时禁止出力（`Gimbal::stop_reason` 的 `IMU_SETTLING`）。
- 20 s 稳定门槛是给旧 PI 加热器定的（过冲 6.9 ℃）；现在的加热器只过冲 0.125 ℃，它要防的升温瞬态零偏偏差只有 0.008 °/s。
- 长期精度不靠上电标定：READY 之后只要静止，VQF 一直在修零偏，2026-11-03 实测静止 5 min 漂 −0.01 °/min。
- 隐患：标定超时预算只在 `SAMPLING` 累加，温度门控不过时永远停在 `WAITING_FOR_TEMPERATURE`。不接 24 V 或加热器坏了，IMU 永远不 READY、云台永远不出力。

**Decision**：

1. `estimate::GyroBiasCalibration::Config` 增加 `temperature_gated`（默认 `true`）。为 `false` 时跳过温度门控与温度稳定门控，第一个样本就进采样；窗口、静止门控、超时预算照旧。
2. `imu::Imu` 同时跑两个估计器：
   - `quick_calibration`（默认 `imu::power_on_calibration()`：无温度门控、0.5 s 窗口、1 s 超时）决定什么时候进 READY；
   - `calibration`（原参数：50 ℃ 恒温稳定 20 s、5 s 窗口、累计 20 s 超时）转到后台。
3. READY / DEGRADED 由快窗口决定：完成后把零偏交给 VQF、在那一刻取世界系 yaw 零点、进 READY；1 s 还拿不到（上电时在动）就按零偏 0 进 DEGRADED。**状态一旦定下，整个上电周期不再变化。**
4. 精确标定完成时只调 `set_bias_estimate`（沿用"不重置协方差"的参数），**不重取 yaw 零点、不改状态**：正在保持的云台和 PC 的世界系目标都不会跳。
5. `Report` 增加 `quick_calibration`、`bias_source`（NONE/QUICK/PRECISE）、`precise_applied`；`calibrated_bias_rad_per_sec` 先是快窗口结果、精确完成后被覆盖。
6. 静止门控阈值沿用旧板实测：均值 0.05 rad/s、极差 1.0 rad/s、加速度模长 0.5 m/s²。

**Reason**：

- 停在上电温度的 0.5 s 静止均值误差约 0.1 °/s 量级（单样本噪声约 4 °/s，2000 个样本平均），够云台先动；精确值随后补上。
- 把 READY 与"标定完"解耦，25 s 的稳定门槛与窗口从关键路径上消失，冷启动与热复位都进 1 s 量级。
- 快窗口不等温度，顺带修掉"加热器坏了永远 SETTLING"的隐患。
- 精确标定不重取 yaw 零点，是因为零点是世界系目标与云台保持的共同基准；在云台出力后重取会让两边一起跳。

**Alternatives / Rejected**：

- **只缩短稳定门槛与静止窗口（2026-11-24 的方案）**：冷启动仍要 15–20 s、热复位 5 s 量级，且要等零偏-温度数据才能定参数。保留为后续调参，不作为第一步。
- **传感器一就绪就用零偏 0 进 READY**：能再快 0.3 s，但零偏 0 时 yaw 以约 0.018 rad/s 漂，yaw 零点与 PC 目标的质量明显变差；0.5 s 窗口的代价只有 0.3 s。
- **DEGRADED 之后精确标定完成时升为 READY**：协议的 READY 是上位机"作废世界系目标"的时刻，而 yaw 零点已在 DEGRADED 取过；升级会让上位机白作废一次，语义也乱。否决。
- **在 `app/imu` 另写一个静止窗口平均器**：与 lib 里的累加、极差、均值门控重复。否决（改成一个配置项）。

**实现与验证（2026-11-25，第 2 步）**：

- 宿主 `ctest` 92/92（原 91，新增 `imu_heater`；`gyro_bias_calibration` 加无温度门控用例）：`imu_ready` 在 0.5 s 进 READY、精确标定约 2 s 后完成且 `yaw_zero_rad` 不变、`imu_degraded` 在 1 s 超时进 DEGRADED、`imu_heater` 在 42 ℃ 下 10 s 仍是 READY 且精确标定停在等温度。
- 三个 profile 的 Debug 固件构建通过、无告警；infantry FLASH 284,200 → 284,944 B。
- 上板（2026-11-25）：冷启动（记录区空）`settled_us` 661,209 µs = 0.66 s、热复位（有记录）161,571 / 162,031 µs = 0.16 s；同一时刻 `calibration = WAITING_FOR_TEMPERATURE`（板子 48.6 ℃、加热中）而 `imu_state = READY`，说明 READY 已与精确标定解耦。断电冷启动、拔 24 V 与前一分钟的 yaw 漂移没有测，见[上板记录](docs/ai/decisions/2026-11-25-IMU快速启动上板验证/README.md)的"没做的"。

**回退**：revert 本提交：删掉 `temperature_gated` 与快速零偏，`Imu::step` 恢复"精确标定完成才 READY"；profile 与 `Report` 同步回退。

---

## Decision-20261125-03（零偏存储：`hal::Nvs` 契约与 DM-MC02 Flash 扇区、`estimate::BiasStore` 日志式记录，Accepted）

- **Date**：2026-11-25
- **Status**：第 1 点的 `read()`"不阻塞、中断里能调"与第 2、3 点（内部 Flash 扇区 7、`overlay.ld` 断言）于 2026-12-05 被 Decision-20261205-02 取代：DM-MC02 的零偏记录改存外部 Flash，`hal::nvs` 加 `BUSY`；`BiasStore` 的记录格式与算法不变。
  **Accepted**（2026-11-25：宿主测试 96/96、三个 profile 构建通过、overlay 断言负向验证通过；上板重刷固件后记录仍在、热复位沿用标定，见[上板记录](docs/ai/decisions/2026-11-25-IMU快速启动上板验证/README.md)）
- **Source**：负责人 2026-11-24"比赛中主控板会断电"、"肯定是越快越好"、"能接受前一段时间的临时零偏"；2026-11-25 开始实现
- **影响范围**：新增 `src/hal/nvs.hpp`、`platform/st/dm_mc02/port/nvs.cpp`、`platform/mock/mock_nvs.cpp`、`src/lib/estimate/bias_store.{hpp,cpp}`；`app/imu`、`board.hpp`、两个 profile 与组合根、`platform/st/dm_mc02/board/overlay.ld`、`src/CMakeLists.txt`、`platform/mock/CMakeLists.txt`、`platform/st/dm_mc02/CMakeLists.txt`

**Context**：

- 上电快速零偏（Decision-20261125-02）解决"停着上电"的 1 s READY；但复位/复活时云台可能在动，0.5 s 静止窗口拿不到零偏（进 DEGRADED）。主控板在比赛里会断电，RAM 保持不住，所以上一次的标定必须落 Flash。
- 协议文档一直有"复位后沿用标定、约 0.2 s READY"的约定，现在才有条件实现。
- 零偏随温度变化：正常工作时传感器在 50 ℃（加热恒温），刚上电时可能在 40–47 ℃。存一条 (温度, 零偏) 只是常数模型；多存几次就能学出直线。

**Decision**：

1. **`hal::Nvs` 契约**（`src/hal/nvs.hpp`）：一个句柄 = 一块可整区擦除的 Flash 区，语义不隐藏物理约束——`read()` 任意偏移、任意长度、不阻塞；`write()` 只能写在擦除态上、偏移与长度按 `write_granularity()` 对齐；`erase()` 整区擦除、任务里调用、会停 CPU。方法都是 `const`（与 `hal::Pwm::set`、`hal::Can::send` 一致）。
2. **DM-MC02 的实现**（`port/nvs.cpp`）：H723 的最后一个扇区 `0x080E0000–0x080FFFFF`（128 KB），写用 `HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD)`（32 B），擦除用 `HAL_FLASHEx_Erase(FLASH_SECTOR_7)`，电压范围 3（2.7–3.6 V）。`board.hpp` 给出 `board::NVS_BIAS{0}`。
3. **链接期保证**：`board/overlay.ld` 加 `ASSERT(_sidata + SIZEOF(.data) <= 0x080E0000, "flash image overlaps the NVS sector")`。程序长进那个扇区在链接时报错，不是运行期踩坏记录。
4. **`estimate::BiasStore`**：每条记录 32 B（正好一个 Flash word）——magic "VSNB"、版本、窗口长度（拟合权重）、序号、温度、三轴零偏、保留、CRC-16/MCRF4XX。追加写，区内的顺序就是时间顺序；扫描从 0 号槽开始，遇到擦除态停止，遇到坏记录也停止（后面的不再采用）。区满或中间有坏记录时**只在 `init()` 里压缩**（整区擦除 + 回写最新的 8 条）；运行期写不进去就返回 false，绝不擦除（擦一个扇区 CPU 停 1–2 s，会打乱 1 kHz 控制环）。4096 槽 ≈ 2000 次上电才压缩一次。
5. **模型**：内存留最新 8 条。观测温度范围 < 0.5 ℃ 时按窗口长度加权平均（常数）；否则按窗口长度加权拟合直线，求值时温度夹在观测范围外最多 3 ℃；斜率超过 0.1 rad/s/℃ 视为不可信、退回常数。窗口长度作为权重（快窗口 500 ms、精确 5000 ms → 10:1）。
6. **分层**：`BiasStore` 不依赖 `hal`（架构表的 `lib → lib, utils` 不允许这条边），存储后端是 `BiasStore::Storage`（5 个函数指针 + context），由 `app/imu` 接到 `hal::Nvs` 上。记录层的算法可以脱离 hal 单测。
7. **`app/imu`**：`Config` 增加 `hal::Nvs nvs`、`Parameters` 增加 `estimate::BiasStore::Config bias_store`。上电时 `store_.init()`（必要时压缩）；有记录就在第一个样本后直接用 b(T₀) 进 READY（`bias_source = STORED`），第一条温度读数到了再按 b(T₀) 重算一次（姿态不跳，只改积分角速度）；快窗口与精确标定的结果都追加进记录；快窗口出结果时温度可能还没更新（寄存器 1.28 s 一次），这条记录最多等 3 s，等不到就丢掉。
8. **写 Flash 的代价**：32 B 一次约几十 µs，每个上电最多写两条；压缩只在启动期（`boot_init()` 里，任务还没跑）。

**Reason**：

- 断电重启（比赛复活）时唯一能用的信息是 Flash 里的记录；这是"越快越好"在断电场景下的必要条件。
- 记录格式 32 B 对齐 H7 的 Flash word，一次 `HAL_FLASH_Program` 写一条，不需要读改写；CRC 让写到一半掉电的记录被跳过而不是当成零偏用。
- 区满时的压缩放在启动期，是因为擦除会让 CPU 停 1–2 s；运行期宁可这次不记录。
- b(T) 的直线可以自学习：每次上电写一条（快窗口在 40–47 ℃）与一条（精确在 50 ℃），几次上电就覆盖工作温区，不需要专门做降温实验。

**Alternatives / Rejected**：

- **`lib_estimate` 直接依赖 `hal`**：`arch_check.py graph` 的 `lib: {lib, utils}` 不允许；加上这条边会把"算法层不碰硬件"的判据打开一个口子。否决（改成函数指针后端）。
- **记录结构直接 memcpy 结构体**：依赖编译器布局与端序，换编译器/换板就可能读错。否决（逐字段按小端序列化）。
- **运行期擦除压缩**：CPU 停 1–2 s，控制环会丢拍、IMU 可能溢出；比赛里更不能在出力的瞬间擦。否决。
- **存 Backup SRAM / RTC 备份寄存器**：主控板整块断电，VBAT 也没有。否决。
- **存到程序镜像所在扇区（免预留）**：擦除会连程序一起擦掉，而且要停 CPU 更久。否决。
- **只存最新一条、不拟合温度**：冷启动与 50 ℃ 差 5–8 ℃，常数模型的误差不可控；拟合几乎不花代价。否决。

**实现与验证（2026-11-25，第 3 步）**：

- 宿主 `ctest` 96/96：新增 `hal_nvs`（对齐、擦除态、越界、可用性与强制失败）、`bias_store`（空区、常数/直线、外推夹紧、权重、斜率护栏、坏记录、区满压缩、擦到一半、跨实例持久化、参数与设备失败）、`imu_stored`（20 ms 内 READY、20 ms 内 `settled_us`）、`imu_stored_moving`（有记录时上电在动也立刻 READY）。
- 三个 profile 的 Debug 固件构建通过、无告警；infantry FLASH 284,944 → 296,120 B。
- overlay 断言做过负向验证：临时把边界改成 `0x08030000`，链接报 `flash image overlaps the NVS sector`；改回即恢复。
- `format.py --check`、`naming.py --check`、`arch_check.py scan` 通过。
- 上板（2026-11-25）：第一次上电记录区是空的（最后一个扇区全是 `0xFF`）→ 冷启动按 QUICK 0.66 s；之后两次复位都走 STORED、0.16 s；**重刷同一固件后记录仍在**（`store_has_bias = 1`、3 条），因为 OpenOCD 只擦镜像覆盖的扇区。b(T₀) 与精确值的差、断电冷启动还没测，见[上板记录](docs/ai/decisions/2026-11-25-IMU快速启动上板验证/README.md)。

**回退**：revert 本提交：删掉 `hal::Nvs`、port 与 mock、`BiasStore` 与 `Imu` 的接入、overlay 断言；Flash 最后一个扇区的内容不参与运行，回退后不用擦它。

---

## Decision-20261125-04（零偏随温度跟踪：温度变了就按 b(T) 重算，Rejected）

- **Date**：2026-11-25
- **Status**：**Rejected**（2026-11-26：上板复测发现模型误差会被一直压进零偏，每次重算把 yaw 推 0.5–0.9°；参数保留但默认 **0（关闭）**，等记录层的坏点问题解决后再评估）
- **Source**：2026-11-25 上板实测（[记录](docs/ai/decisions/2026-11-25-IMU快速启动上板验证/README.md)）：接上 24 V 后从 32 ℃ 升到 50 ℃ 的 18 s 里 yaw 走了 **+0.28°**，稳定后继续累积到 +0.37°
- **影响范围**：`app/imu` 的 `Parameters`（`bias_update_temperature_celsius`）、`Report`（`bias_updates`）、`step()` 与 `apply_bias_at_temperature()`；两个 profile 的注释；宿主测试 `imu_stored`、`imu_reject`

**Context**：

- 上电零偏只在"进入 READY 那一刻"取一次（快窗口或 Flash 里的 b(T)），之后靠 VQF 的静止零偏更新慢慢追。
- 冷启动后加热器会用十几秒把芯片从 30–35 ℃ 拉到 50 ℃；由 Decision-20261125-03 的记录拟合出的斜率约 **0.006 °/s per ℃**（30 ℃ 差 → 0.15–0.19 °/s），而 VQF 的静止更新跟不上这个速度。
- 2026-11-25 上板：32 → 50 ℃ 的升温段 yaw 走 +0.28°，加上稳定后的几十秒共 +0.37°；同一块板在 50 ℃ 稳态 60 s 只有 +0.016 °/min。差别不在"稳态精度"，在"升温过程"。

**Decision**：

1. `imu::Imu::Parameters` 增加 `bias_update_temperature_celsius`（默认 **1.0 ℃**，0 表示关掉）。
2. `Imu::step()`：只要 **Flash 里有模型**、温度已知、且 `|T − 当前零偏对应的温度| ≥ 阈值`，就调 `store_.bias_at(T)` 把零偏换成 b(T)，并记一次 `Report::bias_updates`。
3. 只改积分用的角速度：**不重取 yaw 零点、不改 `imu_state`、不写 Flash**。`Report::bias_temperature_celsius` 改成"当前应用的零偏对应的温度"。
4. 阈值是 1 ℃：稳态下温度只在 ±0.125 ℃ 内摆，不会触发；升温 / 降温时才动，约每 1–2 s 一次。
5. 参数为负或非有限值时 `init()` 拒绝。

**Reason**：

- 模型是现成的（Decision-20261125-03 的记录拟合），用它比等 VQF 的静止更新快得多，代价只是一次赋值。
- 只换零偏不会让姿态跳（云台与 PC 的世界系目标不受影响），这一点与精确标定完成时一致。
- 1 ℃ 的滞回把稳态与升温分开：稳态交给 VQF（它比模型更准，能修模型的残余），升温用模型。

**Alternatives / Rejected**：

- **只靠 VQF 的静止更新**（现状）：升温段 0.3–0.4° 的偏移，比赛冷启动头二十秒都在这个偏移里。否决。
- **把 VQF 的静止更新调快**：稳态时会把传感器噪声当成零偏变化，50 ℃ 稳态的 −0.01 °/min 保不住。否决。
- **每个控制周期都按 b(T) 覆盖零偏**：稳态时等于关掉 VQF 的更新，模型本身的残余误差没人修。否决（用阈值滞回）。
- **降低加热目标**：省掉升温段，但牺牲长期零偏稳定性与温漂，得不偿失。否决。

**实现与验证（2026-11-25，第 4 步）**：

- 宿主 `ctest` 96/96：`imu_stored` 新增"温度从 42 → 46 ℃ 后零偏按 b(46) 重算、`bias_updates` 增加、发布的角速度多扣 0.004 rad/s"，以及"温度不变时不再动零偏"；`imu_reject` 新增负阈值。
- 三个 profile 构建通过；`format` / `naming` / `arch_check scan` 通过。
- 上板复测（2026-11-25，刷 `d172b825…` 后，关 24 V 降温约 200 s 再打开）：
  - `bias_updates` 从 5 涨到 25，跟着温度动了 20 次；
  - 模型与精确标定在同一温度上的差：b(50.25 ℃) = (0.005795, 0.000481, 0.001795)，随后精确标定给出
    (0.005760, 0.000394, 0.001833) rad/s——差 ≤ 1e-4 rad/s（0.006 °/s），模型在标定点附近是准的；
  - 升温 34 → 50 ℃（约 20 s）yaw 走 **−0.21°**（不改之前的升温段是 +0.28°，两次方向不同是模型残差的方向不同）；
  - 慢降温 50 → 34 ℃（约 200 s）yaw 累计 **−3.5°**（约 0.6 °/min）：这是直线模型在离标定点 16 ℃ 处的残差
    （约 2e-4 rad/s）被一直压着的结果；不跟踪时固定 50 ℃ 的零偏在 34 ℃ 处会差约 1.4e-3 rad/s（约 4.8 °/min，
    上界估计，VQF 会补一部分），所以跟踪仍然把慢温变的漂移压小了一个量级；
  - 结论：比赛里云台工作时温度稳定在 50 ℃（跟踪不触发、稳态仍由 VQF 维持 0.01 °/min 量级），
    慢降温只发生在台架上。模型在中间温度的残差要靠更多温度点的记录来收（每次上电自动积累），
    不再用"在整个 30 ℃ 跨度上强制套直线"的办法去追。

**复测与结论（2026-11-26，参数改为默认 0）**：

板子只接烧录器（探针供电、没有 24 V，芯片 17 → 30 ℃ 靠核心自热慢慢升），云台电机不出力、是自由的。用 EmberProbe 读 `g_imu.store_.points_`：

- 17.375 ℃ 的快窗口记录：零偏 (−0.00031, 0.00026, **0.00111**) rad/s（权重 500）；
- 19 ℃ 的快窗口记录：零偏 (0.00231, 0.00359, **0.00462**) rad/s（权重 500）。

两条温度只差 1.6 ℃，z 却差 **0.0035 rad/s（0.2 °/s）**——至少有一条是坏点（很可能是某次上电时云台还在动/还在落位时取的 0.5 s 窗口）。直线模型因此自相矛盾：它在 17.375 ℃ 处给出 z = 0.00248，而同一温度的记录本身是 0.00111。

同一时刻 VQF 的静止估计是 z = 0.0008 rad/s，与 17.4 / 31.25 / 50 ℃ 三条一致（温度依赖很弱），说明坏的是 19 ℃ 那条。于是每次跟踪重算（每 1 ℃ 一次，当前慢速升温下约 40 s 一次）都把 VQF 的 0.0008 换成模型的 0.0022，修正角速度差 0.0014 rad/s，yaw 在约 10 s 里被推 **0.75°**，然后 VQF 再慢慢拉回来——用户看到的"几分钟走了六七度"就是这些台阶叠起来的。

**结论**：跟踪本身没错，但**记录层的坏点 + 没有离群判断**让它弊大于利。参数保留、默认 **0（关闭）**，上电零偏仍由"快窗口 + VQF 静止更新"负责（这是最可靠的组合，50 ℃ 稳态实测 0.01 °/min 量级）。要重新打开跟踪，先把下面两件事做了：

1. 低温点改由**精确标定的 5 s 窗口**产生（把精确标定"必须在 50 ℃"放宽成"温度稳定 20 s 即可"），快窗口只在温度已经稳定时才记；
2. 记录层加离群判断（同温度附近互相差太多的记录不参与拟合，或用稳健拟合）。

**回退**：revert 本提交：删掉参数与 `step()` 里的跟踪段，`apply_bias_at_temperature()` 只在进入 READY 时调用。

---

## Decision-20261126-01（裁判系统接入：常规链路先行、快照留能力、topic 只发小消息，Accepted）

- **Date**：2026-11-26
- **Status**：**Accepted**（2026-11-26 负责人指示先做 R1、R2；设计见 [docs/ai/decisions/2026-11-26-裁判系统接入/](docs/ai/decisions/2026-11-26-裁判系统接入/README.md)，协议摘录见同目录 `协议摘录.md`。其余问题按设计文档 §7，随 R3–R6 再定）
- **影响范围**：新增 utils 的 CRC-8/MAXIM、driver target `driver_protocol_referee`、能力 `app_referee`、`app/topics/referee.hpp`、台架 profile `referee_dm_mc02` 与工具 `tool/referee/`；不改生成区（先按 `board::UART_10`）、不改现有能力的行为

**Context**：

- 官方《RoboMaster 2027 机甲大师高校系列赛通信协议 V1.0.0（20261029）》发布（85 页）。它定义四条链路：常规链路（115200，电源管理模块 User 口）、图传链路（921600）、雷达无线链路（只有雷达）、自定义终端（MQTT + Protobuf，PC 侧）。
- 本仓现状：没有任何裁判系统代码；`crc::crc16_calc` 已经是协议要的 CRC-16/MCRF4XX，但 `crc::crc8_calc` 是 poly 0x07/init 0，**不是**帧头要的 CRC-8/MAXIM（反射 0x8C、init 0xFF）；`topic::MAX_MESSAGE_SIZE` 64 B；生成区已初始化 6 个串口（UART7/USART1/USART10 都是 115200 8N1 双向 + DMA），hal 只暴露 2 个（其中 `board::UART_10` 可直接用）。
- 协议是"慢遥测"：延迟 130–200 ms、丢包 <3%、频率 1–10 Hz；写入只有 0x0301（≤30 Hz、≤112 B 内容、每 1000 ms 3720 B × λ 额度）、0x0307/0x0308 与图传侧 0x0310/0x0311。
- 2027 与 2025 的布局差异大（0x0003 从 32 B 绝对红蓝变 24 B 己方/对方、0x0101 翻倍、0x0206 从 1 B 变 7 B 并删掉超热量/超功率/超射速三种扣血原因、0x0208/0x0209/0x020C/0x020D/0x020E 变大、0x0302/0x0304 删除、0x0310/0x0311 与 0x0A0x 新增），公开的 RM 裁判系统库按旧版写，不能直接用。

**Decision**：

1. **分层**：帧层、消息表与 0x0301 图形编码放 `src/driver/protocol/referee/`（target `driver_protocol_referee`，纯字节、只依赖 `utils_crc`）；UART 收发、快照、派生量与 topic 放 `app/referee/`（target `app_referee`）。与 SBUS 的分法一致。
2. **链路顺序**：先常规链路（R1–R4），图传链路与兵种（哨兵/雷达）放 R6。常规链路先按 `board::UART_10` 接，**不改生成区**；实物接口不在它上面时，只在 `board.hpp` 加句柄、在 `port/uart.cpp` 加一行 `Mapping`。
3. **topic**：不改 `topic::MAX_MESSAGE_SIZE`（64 B）。能力内部保留完整的 `Snapshot`（含 118 B 的交互帧，EmberProbe 可读），对外按语义发布 9 个 ≤64 B 的 topic（match/self/power/ammo/team/field/events/link/map_command），原始帧不进 topic。
4. **发送**：0x0301/0x0307/0x0308 由 `app/referee` 独占发送（`hal::Uart` 的单写者约定）；发送调度做令牌桶（`3720 × λ × 0.8`，λ 夹在 [0.1, 1]）与每类最小间隔，超额丢帧并计数，单帧在途。
5. **安全**：裁判系统**不进安全硬路径**。它只发布事实（血量、阶段、热量、判罚、链路状态），门控（是否允许开火/武装）由仲裁按 profile 参数决定；`require_referee` 默认关，比赛 profile 再开，台架没有裁判系统也能动。
6. **CRC**：新增 CRC-8/MAXIM（init 0xFF）的实现与测试锚点（表前 8 项、`"123456789"` 的 check 0xA1/0x0B、一个 20 B 的 0x0001 整帧）；现有 `crc8_calc` 保留不动。
7. **协议版本**：固定 V1.0.0，字段表入 `docs/ai/decisions/2026-11-26-裁判系统接入/协议摘录.md`，代码里留 `PROTOCOL_VERSION`；升级先改摘录与 `tool/referee/make_golden.py`，再改代码。
8. **核对先行**：设计文档 §6 的 10 项（接插件、电平/共地、2027 键鼠格式、UTF-16 端序、场地正北、规则常数等）在对应阶段开始前核对；没有核对结论的项按"最保守假设 + 参数可关"实现。
9. **HUD 的内容**：0x0301 只画**裁判系统与选手端都不知道的机器人自身状态**（云台模式与是否自瞄接管、自瞄目标误差、IMU 状态、安全门/急停、关节温度与故障码、摩擦轮目标/实测、我们自己估的功率与限幅、录制/诊断），**不重复**选手端已有的血量/热量/弹量/金币/阶段/增益/判罚——重复既占 0x0301 额度，又可能出现两份不一致的数据。

**Reason**：

- 常规链路信息量最大（比赛阶段、血量、热量、功率、弹量、位置、场地事件、判罚），且**零硬件改动**即可上板；图传链路要改波特率与缓冲、键鼠格式在本版文档里还缺失，放后面不影响收益。
- 原始帧进 topic 会冲破 64 B 上限（0x0301 118 B、0x0307 105 B、0x0310 300 B），要么改上限（发布关中断变长），要么拆消息；消费方真正需要的是语义字段，原始帧只对调试有用，所以快照留在能力里、用 EmberProbe 看。
- 慢遥测不能进控制环：延迟 130–200 ms、10 Hz，做功率/热量的快环会振荡；只能做监督、限幅、HUD 与门控。安全必须留在急停 + 指令超时 + 安全门这条硬路径上。
- 布局代差决定了"抄库"不可行：错位不报错，只会让热量/血量/弹量静默错。
- HUD 的增量信息来自机器人自身状态：裁判系统的事实数据选手端本来就会显示，0x0301 再画一遍没有信息增量。

**Alternatives / Rejected**：

- **直接用公开的 RM 裁判系统库**（`rm_referee` 等）：按 2025/2024 的 32 B 血量、1 B 受伤、4 B RFID 写，2027 会静默错位；且没有本仓的标准帧与故意改坏测试。否决。
- **把 118 B 帧塞进 topic / 提高 `MAX_MESSAGE_SIZE`**：发布时要关中断拷贝，消息越大关中断越久；消费方也不需要原始帧。否决。
- **让 `app/pc_link` 或其他能力也往裁判系统口发**：违反 `hal::Uart` 的单写者约定，DMA 会打架。否决（要发就发 topic 请求，由 referee 统一调度）。
- **在 MCU 上实现 MQTT/Protobuf**：引入堆、异常与大依赖，违反本仓 `-fno-exceptions`、无堆约束；自定义终端的协议栈属于操作手 PC。否决。
- **把裁判系统数据接进功率/热量快环**：延迟与频率都不够。否决。
- **等图传一起做**：键鼠格式待核（K3），会拖住信息量最大的常规链路。否决。

**实现与验证（2026-11-26，R1、R2）**：

- R1（`feat/referee-frame`）：`crc8_maxim_calc`、`referee_commands`、`RefereeFrameParser`、`tool/referee/make_golden.py` 与 39 条标准帧、宿主测试 `referee_frame`；ctest 104/104，`--check` 一致；5 处故意改坏全部被抓到。
- R2（`feat/referee-receive`）：`referee_messages`（20 条接收解码）、`app/referee`（只收，9 个 topic，派生量、去重、链路判活）、台架 profile `referee_dm_mc02`、`tool/referee/replay.py`、宿主测试 6 个场景；三个现有 profile 的 `.bin` 与改动前逐字节相同，`referee_dm_mc02` Debug 构建通过；4 处故意改坏全部被抓到。
- **上板（2026-11-26，模拟裁判系统）**：烧 `referee_dm_mc02` Release（SHA-256 `31c65277…`），用烧录器自带串口（`/dev/ttyACM0` → USART10）跑 `tool/referee/replay.py`：39 条标准帧 ×10 遍共 12,000 B → `frames` 331、`received_bytes` 12,020、拒收 0、丢字节 30（正好是噪声）、0x0303/0x0206 去重各 9、1 Hz 时 `connected` 按 500 ms 超时翻转；坏帧只增加拒收计数。记录见 [docs/ai/decisions/2026-11-26-裁判系统R2上板验证/](docs/ai/decisions/2026-11-26-裁判系统R2上板验证/README.md)。接真实电源管理模块后再测实际帧率与丢包。

> 2026-11-26 收敛：`referee_dm_mc02` 已并入底盘节点 `infantry_chassis_dm_mc02`（Decision-20261126-04）；本文的记录与尺寸是当时的 `referee_dm_mc02`。

**待办**：

- 设计文档 §7 的 Q1–Q8 中，Q1（常规链路先行）、Q2（先按 `board::UART_10`）、Q3（topic 拆分）、Q6（不进安全硬路径）已随 R1/R2 落实；其余（HUD 内容、发送归属、版本管理）随 R3 定（Q1 常规链路先行、Q2 先按 `board::UART_10`、Q3 topic 拆分、Q6 裁判系统不进安全硬路径）。
- 设计文档 §6 的 K1–K10 核对（硬件接口、电平、键鼠格式、端序、场地坐标、规则常数）。
- 批准后按 plan.md 的 R1–R6 实施，每步一个分支，验证通过后快进合入 `dev`。

---

## Decision-20261126-02（控制快照追加角加速度前馈，Accepted）

- **Date**：2026-11-26
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：协议改动待 `foray_interfaces` 合入；本仓实现与宿主验证见下，PC 端待同步
- **影响范围**：`foray_interfaces` 的 `protocol/robolink.md`（§3.1、§4.7、§6）；本仓 `tool/robolink/make_golden.py`、`test/data/robolink/`、`src/middleware/robolink`、`topics::pc_link`、`topics::command`、`app/pc_link`、`app/command`、`app/gimbal`、`tool/robolink/link_probe.py`；不改生成区

**Context**：

- LQR + ESO 的仿真（[LQR 与 ESO 框架指引](notes/LQR与ESO框架指引.md) §3.8）：没有角加速度前馈时，跟踪运动目标的误差约为 `αr / k₁`；3 Hz、0.15 rad 的目标 `αr ≈ 53 rad/s²`，误差约 60 mrad（3°+）。前馈要由上位机规划器给（方案一），MCU 自己差分陀螺噪声大、且有延迟。
- 协议 v0.2（`foray_interfaces` @`5973436`）§4.7 末尾已经写了"按 §7.1 在载荷末尾追加 `gimbal_yaw_accel` / `gimbal_pitch_accel`"，§7.1 规定旧接收方按 Payload Length 截断读取；缺的是正式字段表、载荷长度与高频通道的整帧上限。
- 现状：`CONTROL_SNAPSHOT` 48 B，整帧正好 72 B（协议 §6 的高频通道上限）；`robolink` 解码只查 `length < 48`；本仓生成器已有一条 56 B 的 `pc_control_extended` 向量，但没有字段语义。

**Decision**：

1. **字段**：`CONTROL_SNAPSHOT` 末尾追加两个 f32——偏移 48..51 `gimbal_yaw_accel`、52..55 `gimbal_pitch_accel`，单位 rad/s²，世界系，正方向与角度、角速度一致（yaw 左转、pitch 低头为正）；`0` 表示不加前馈。
2. **长度与缺失**：发送方总是发 56 B；接收方最小长度仍是 48 B，`length ≥ 56` 才读两个字段。49–55 B 的半个尾部视为"不存在"（两个都解成 0），不因此拒收。`flags.bit1` 置位时必须是有限值（与现有云台字段一致），否则拒收；`bit1=0` 时忽略并解成 0。
3. **兼容**：不加新 MsgType，主版本仍 `0x02`。旧 PC（48 B）→ 新 MCU 按 0；新 PC（56 B）→ 旧 MCU 忽略尾部。不需要能力位：字段追加本身向后兼容。
4. **帧长与带宽**：带角加速度的整帧 80 B（14 + 6 + 56 + 4），协议 §6 的高频通道上限 72 → 80 B；下行 1 kHz × 80 B = 80 KB/s，仍低于"每方向 ≤ 100 KB/s"，相对实测 690 KB/s 余量约 8.6 倍。
5. **本仓分层**：生成器与标准帧 → 编解码（`ControlSnapshot` 两个字段 + `has_gimbal_acceleration`）→ `topics::pc_link::Control`（52 → 60 B）→ `topics::command::Gimbal`（24 → 32 B）→ `AxisLoop::Reference::acceleration`。命名跟协议用 `accel`，不另起 `acceleration`。
6. **仲裁**：只有 ABSOLUTE（自瞄接管）透传角加速度；RATE、HOLD、指令超时为 0。**本版不改目标外推**，仍是一阶 `θ + ω·age`；二阶 `θ + ω·t + ½·α·t²` 单独评估。
7. **云台**：目标被限位钳住、目标正在按最大速度平滑（本地生成轨迹）时，角加速度前馈清零，理由与角速度前馈相同（§3.8：这时的轨迹不是上位机规划的那条）。
8. **控制律**：`AxisLoop::Reference` 加 `acceleration`；PID 版忽略它，LQR + ESO 版用它。非有限时按约定 6 输出 0。
9. **约束登记**：`topics::pc_link::Control` 加完 60 B，离 `MAX_MESSAGE_SIZE` 64 只剩 4 B；以后再加字段要先拆 topic 或另议上限。

**Reason**：

- 前馈是仿真里唯一能把 3 Hz 跟踪误差从 54 mrad 降到 16 mrad 的手段，而协议已经为它留好了追加规则，改动风险最低。
- 不做新 MsgType：字段语义没变，只是末尾追加；新类型反而让旧端整帧丢弃。
- 不做 MCU 差分：陀螺噪声直接进力矩，且前馈要的是规划轨迹的二阶导，不是测量值。
- 只加 yaw 省 4 B 但要再改一次协议；两个一起加、不需要的轴填 0 更省事。
- 二阶外推会改变现有自瞄目标的行为，没有上板数据支持，先不夹进来。

**Alternatives / Rejected**：

- **只加 `gimbal_yaw_accel`**：协议已点名两个字段，且 pitch 的跟踪误差更大；省 4 B 不值一次协议修订。否决。
- **新增 MsgType（如 0x22）**：旧端遇到未注册类型会丢整帧，兼容性更差。否决。
- **用 `reserved` 原地扩展**：§4.7 只剩偏移 46 的 2 B，装不下两个 f32。否决。
- **MCU 对陀螺差分出角加速度**：噪声与延迟都不可接受，且与"前馈是规划值"的语义不符。否决。
- **本次一起改二阶外推**：见 Decision 第 6 条。暂缓。
- **把角加速度放进 `GIMBAL_ATTITUDE`（上行）**：上位机需要的是自己规划的前馈，不是 MCU 测出来的加速度；上行加字段解决不了跟踪滞后。否决。

**实现与验证（2026-11-26，分支 `feat/robolink-acceleration`）**：

- **生成器与标准帧**：`control()` 支持可选的 `accel`；新增 `pc_control_acceleration`（56 B）与 `pc_control_partial_acceleration`（52 B，半个尾部）两个向量，`pc_control` 保持 48 B 测兼容。标准帧共 38 个，`make_golden.py --check` 一致。
- **编解码**：`CONTROL_SNAPSHOT_CORE_SIZE` 48、`CONTROL_SNAPSHOT_SIZE` 56；`ControlSnapshot` 加 `gimbal_yaw_accel` / `gimbal_pitch_accel` / `has_gimbal_acceleration`；解码 `length ≥ 56` 才读，49–55 B 按不存在；云台使能时非有限值拒收、未使能时解成 0。
- **topic**：`topics::pc_link::Control` 52 → 60 B（`MAX_MESSAGE_SIZE` 64，余 4 B）；`topics::command::Gimbal` 24 → 32 B。
- **仲裁**：只有 ABSOLUTE 透传两个角加速度；RATE、HOLD、指令超时为 0；目标外推仍是一阶 `θ + ω·age`。
- **云台与控制律**：`AxisLoop::Reference::acceleration`（PID 忽略，非有限时输出 0）；`Gimbal` 在目标被限位钳住、按最大速度平滑途中清零；`Gimbal::Report` 暴露这一拍实际交给控制律的前馈，供宿主测试与调试器看。
- **工具**：`link_probe.py --sweep` 同时发 `−A·ω²·sin` 的角加速度，新增 `--no-acceleration` 做开、关对比；`pc_crosscheck` 把两个新向量记为"PC 端待同步"的已知差异。
- **验证**：`ctest --preset host-tests` 106/106；`make_golden.py --check` 一致；四处故意改坏都被抓到——解码只认 56 B（旧上位机断）、编码把 yaw 角加速度符号弄反、平滑途中不清零、仲裁在 RATE 也漏角加速度。
- **未完成**：`foray_interfaces` 的协议表与 §6 上限尚未合入（文本见 `docs/ai/decisions/2026-11-26-控制快照角加速度/README.md`）；`foray_platform` 仍要求 48 B，需同步后才能实发 56 B；上板对比（第 13 步）未做。

---

## Decision-20261126-03（电机台架：M3508 / GM6020 的驱动与控制验证，Rejected）

- **Date**：2026-11-26
- **Status**：**Rejected**（负责人 2026-12-04 否决保留台架：`app/motor_bench` 与它的宿主测试删除，见 Decision-20261204-02 第 9 条；台架上得到的方向、整定值与力矩上限仍然有效）。原记录：代码与宿主测试完成；上板验证待做
- **影响范围**：新增 `app/motor_bench`、`config/profiles/infantry_chassis_dm_mc02/`、`config/assembly/infantry_chassis_dm_mc02.cpp`、`test/host/unit/motor_bench/`、[台架记录](docs/ai/decisions/2026-11-26-电机台架/README.md)；`tool/ci/arch_check.py` 的 app 目录白名单加 `motor_bench`，电机边界检查清单加 `motor_bench.hpp`；不改 `platform`、不改现有 profile

**Context**：

- 负责人 2026-11-26 指示：先完成 M3508 与 GM6020 的电机控制，再划分云台/底盘业务。
- `device::DjiMotor` 已支持 M3508（C620）与 GM6020 电流模式：型号档案、反馈、力矩换算、混接与 ID 冲突检查、宿主测试 `dji_motor` 都在；缺的是**应用层闭环**与**上板台架**。
- 云台节点 `infantry_gimbal_dm_mc02` 的 CAN1 是两台达妙，把台架塞进去会让启动依赖云台电机在线；旧的 `component::AxisController` 是 deg/rpm、原子量、未接入新架构，不能直接复用。
- 业务划分（云台/底盘两节点、板间 CAN）依赖电机的方向、零点、减速比和闭环参数；这些没定之前先搭业务壳会返工。

**Decision**：

1. **新增能力 `app/motor_bench`**：两轴，力矩 / 转速 / 位置三种模式；转速环与角度环用 `control::PID` 级联；参数、指令、报告都是 32 位量，EmberProbe 可写 `command_`/`tuning_`、读 `report_`。能力零 RTOS，只提供 `init()`/`step()`，关节由组合根注入，不认识品牌。
2. **新增底盘节点 profile `infantry_chassis_dm_mc02`**：`CAPABILITIES=actuator motor_bench`，`DRIVERS=motor_dji`；M3508（C620，ID 1）在 CAN1、GM6020（电流模式，ID 1）在 CAN2，各一个 `CanBus`/`DjiMotor`；1 kHz 任务（两条总线各收 → 算 → 各发），组合根逐总线 `static_assert` 检查负载。
3. **安全**：上电默认不使能；总力矩 2 N·m（低于 GM6020 的 2.223 N·m）；关节指令超时 3 ms；台架有人值守，没有仲裁/安全门；非有限目标或非法模式整条指令拒绝并回不使能。
4. **宿主测试 `motor_bench`**：力矩帧逐字节（M3508 1 N·m → 2730、GM6020 0.5 N·m → 3685）、转速/位置方向、无效指令、反馈无效、在线调参与拒绝、失能。
5. **业务划分推迟**：台架不是兵种角色，云台节点 `infantry_gimbal_dm_mc02` 不动；台架验证通过后再按“云台决策、底盘执行”造 `infantry_gimbal_*`/`infantry_chassis_*` 与板间链路。
6. **工具与边界**：`arch_check` 的 app 目录白名单加 `motor_bench`；`motor_bench.hpp` 加进“通用电机头不得引用具体驱动”的边界清单；`params.hpp` 只 include 能力头（`motor_bench/motor_bench.hpp`、`actuator/power_outputs.hpp`），不直接 include 驱动头。

**Reason**：

- 驱动已经就绪，先验证硬件与闭环，避免把业务划分和电机调试混在一起；台架随底盘节点构建，不影响云台节点。
- EmberProbe 直接写 32 位量与云台 `Tuning` 的方式一致，不需要新工具或新协议。
- 先不做 `chassis`/`gimbal` 的业务壳，避免在方向、零点、减速比未定时返工。

**Alternatives / Rejected**：

- **复用旧的 `component::AxisController`**：deg/rpm、原子量、未接入新架构，单位与依赖都不合适。否决。
- **把台架塞进 `bringup_dm_mc02`**：bringup 是框架验证，混入产品/台架会混淆用途。否决。
- **先做 `app/chassis` 再用它验证 3508**：业务壳会绑住未定的方向、零点和减速比。否决。
- **直接在 `infantry_gimbal_dm_mc02` 里加台架**：扰动现有云台固件、任务表与电源。否决。
- **先做两节点/板间 CAN**：电机还没验证，链路的消息表（速度、功率、模式）没有可靠输入。否决。

**实现与验证（2026-11-26，分支 `feat/motor-bench`）**：

- 新增 `app/motor_bench`（`motor_bench.{hpp,cpp}`）、profile `infantry_chassis_dm_mc02`（`profile.cmake`、`params.hpp`）、组合根 `config/assembly/infantry_chassis_dm_mc02.cpp`、宿主测试 `test/host/unit/motor_bench/motor_bench_test.cpp`。
- `app/CMakeLists.txt` 加 `app_motor_bench`；`test/host/CMakeLists.txt` 加 `motor_bench` 测试与 `motor_bench.hpp` 边界检查；`arch_check.py` 白名单加 `motor_bench`。
- **宿主**：`ctest --preset host-tests` 107/107；`format.py --check`、`arch_check.py scan`、`naming.py --check`（arm-debug/host-tests/arm-debug-gimbal/arm-debug-chassis）通过。
- **固件**：`-DPROFILE=infantry_chassis_dm_mc02` 的 arm-debug 构建通过（`build/arm-debug-chassis`，Flash 190760 B / 1 MB，含裁判系统）。
- **上板待做**：3508 力矩/转速方向与阶跃、6020 位置/转速、温度与电流、失联、GM6020 电流模式确认；清单见[台架记录](docs/ai/decisions/2026-11-26-电机台架/README.md) §5。
- **CI**：底盘节点已加进 `.github/workflows/ci.yml` 的固件矩阵（与云台、bringup 三条线）。

> 2026-11-26 收敛：该 profile 已改名为 `infantry_chassis_dm_mc02`，并并入 `referee`；见 Decision-20261126-04。

---

## Decision-20261126-04（产品线收敛：云台/底盘两个节点 profile，退役 feature profile，Accepted）

- **Date**：2026-11-26
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：结构、构建与宿主验证完成；两节点上板待做
- **影响范围**：`config/profiles` 与 `config/assembly` 的改名/删除；`.github/workflows/ci.yml` 的 firmware 与 naming 作业；`docs/`、`tool/` 与五件套里的 profile 名；不改能力代码、不改 `platform`、不改 CAN/电机驱动

**Context**：

- `config` 里每个特性/分支一个 profile：`bringup`、`infantry`、`link`、`referee`、`motor_bench`；参数各一份，`link`/`referee` 与 `infantry` 的 IMU/链路参数逐渐漂移。
- 负责人 2026-11-26 指示：以后不再新增 profile/固件分支，只改产品节点 profile；同一兵种内按云台/底盘两个节点组织。
- 比较过三种做法：单目录 + `ROLE`（编译期）、两个产品节点 profile、运行时一个 ELF。底盘可能是 C 板，单目录方案会被迫引入 `#if`/跨板 include；运行时方案镜像大、角色识别风险高。选两个产品节点 profile。

**Decision**：

1. **产品节点 profile**：`infantry_gimbal_dm_mc02`（云台：IMU + 链路 + 遥控 + 仲裁 + 云台）与 `infantry_chassis_dm_mc02`（底盘：台架 + 裁判；以后底盘能力在这条线上增量加）；`bringup_dm_mc02` 只做框架检查。
2. **退役 feature profile**：删 `link_dm_mc02`（`pc_link` 已在云台）与 `referee_dm_mc02`（`referee` 并入底盘）；删除对应 `config/profiles` 与 `config/assembly`；能力、宿主测试、`tool/referee` 保留。
3. **不再为特性新增 profile/固件**：新特性只改对应节点的 `profile.cmake`/`params.hpp`/`assembly`；一条代码线、两个节点构建。
4. **CI**：`firmware` 作业构建 bringup、gimbal、chassis 三个 profile；`naming` 的编译数据库用 gimbal/chassis 的 arm-debug；依赖图检查三条。
5. **共享常量**：两节点共享的协议常量以后放 `config/vehicles/infantry.hpp`（两个 `params.hpp` include）；本次未建，随板间 CAN 链路一起加。
6. **历史记录**：`docs/`、`tool/` 与五件套里的当前引用按新节点名替换；`decision.md` 的旧决策与历史验证记录保留当时的 profile 名，并加注记；旧 profile 目录已删除。

**Reason**：

- `config` 变乱的根源是 feature profile，不是两个产品节点；两个节点共享 `src/`、`app/`，只有 `profile`/`params`/`assembly` 不同。
- 底盘可能是 C 板，两个节点目录不引入 `#if`、不要求同板编译；固件名、CI、烧录清单清晰。
- 云台和底盘的控制周期与硬件完全不同，各自一个固件比运行时选角色简单、可验证。

**Alternatives / Rejected**：

- **一个 `infantry` 目录 + `ROLE` 编译期切换**：底盘为 C 板时组合根会引用不存在的 `board::` 句柄；就算同板，也只省目录，参数/装配/CI 仍两套。否决。
- **运行时一个 ELF 选云台/底盘**：镜像包含两套能力，`TaskRunner` 任务表、topic 发布者、安全门都要运行时判断；角色识别错会驱动错的电机；C 板不可能。否决。
- **保留 feature profile**：参数继续漂移，正是这次要解决的问题。否决。

**实现与验证（2026-11-26，分支 `refactor/profile-consolidation`）**：

- 改名：`infantry_dm_mc02` → `infantry_gimbal_dm_mc02`；`motor_bench_dm_mc02` → `infantry_chassis_dm_mc02`。
- 删除：`link_dm_mc02`、`referee_dm_mc02` 的 profile 与 assembly；`referee` 能力并进底盘（`CAPABILITIES=actuator motor_bench referee`，任务表加 2 ms/优先级 23 的 `referee`）。
- 构建：`infantry_gimbal_dm_mc02` Debug Flash 296880 B（与原 infantry 相同）；`infantry_chassis_dm_mc02` Debug Flash 190760 B（台架 + 裁判）。
- 宿主：`ctest --preset host-tests` 107/107；`format.py --check`、`arch_check.py scan`、`naming.py --check`（gimbal/chassis 编译数据库）通过。
- CI：firmware 作业改为 bringup + gimbal + chassis；naming 数据库与依赖图路径同步。
- **上板待做**：云台行为应与原 `infantry_dm_mc02` 逐字节相同；底盘先验证台架 + 裁判，再往上加底盘能力。

**待办**：

- `config/vehicles/infantry.hpp`：两节点共享的协议常量（CAN ID、频率、超时、定点比例），随板间链路一起加。
- 底盘能力（4 轮 + 4 舵、功率限幅）在 `infantry_chassis_dm_mc02` 上增量实现；台架能力保留作回归台。

---

## Decision-20261127-01（M3508 268:17 手册参数与力矩上限，Accepted）

- **Date**：2026-11-27
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：代码、构建、宿主测试与上板烧录完成；个体抽检与底盘机械限幅待做
- **影响范围**：`config/profiles/infantry_chassis_dm_mc02/params.hpp` 的限幅与注释；`src/driver/motor/dji/{dji_motor,dji_models}.hpp` 的注释；不改接口、不改 CAN/驱动逻辑

**Context**：

- 底盘/台架用 M3508 换 268:17 减速箱（转子直连，原 19.2 已换），代码里的输出轴 Kt 是 `0.3 × 268/(17×19.2) = 0.24632`，按手册旧 19.2 系数缩放得来，未核对过新减速箱的厂家数据。
- 2026-11-27 拿到厂家手册 V1.2（起越智能，2025/12/15）：额定 2.46 N·m / 10 A、堵转 3.69 N·m、空载 587 rpm、最大效率 70%，并明确“超过额定负载可能导致齿轮断裂”。
- 台架原 `maximum_torque = 4.9 N·m`（= Kt × 20 A 电气外推），是连续额定的 2 倍、也超过堵转，存在断齿风险。

**Decision**：

1. **Kt 保持 0.24632**：手册额定点 2.46 / 10 A = 0.246 N·m/A，与代码差 0.13%，一致；注释补手册来源。
2. **台架力矩上限**：`maximum_torque` 4.9 → 3.69 N·m（手册堵转，只给力矩模式短时标定）；转速环 `output_limit` 4.9 → 2.46 N·m（连续额定）。
3. **电气满量程 4.93 N·m** 只在型号注释里保留，注明是 20 A 外推，不作限幅。
4. **功率模型**按手册最大效率 70%（额定点约 61%）：`P_elec` 不能用 τ·ω 直接当，继续用母线电流计 `P = V_bus × I_bus`。
5. 手册“堵转电流 2.5 A”与 3.69 N·m 对不上（应为 15 A），按笔误处理，不写进代码。

**Reason**：

- 手册的额定/堵转是该减速箱唯一的机械依据；`Kt × 20 A` 只是电调满量程的推算，不能当机械能力。
- 台架/底盘的力矩限幅必须按机械额定（连续）与堵转（短时）分开，否则一条阶跃或堵转就可能断齿。
- Kt 已与手册一致，不需要再按比例修正；个体差异留给抽检。

**Alternatives / Rejected**：

- **保持 4.9 N·m**：超过堵转 33%、超连续额定 1 倍，违反手册；否决。
- **统一用 2.46 N·m**：力矩模式没法做 15 A 点的标定；改为总限 3.69、转速环 2.46 的分工。
- **把 Kt 改成 0.26–0.27**（按效率差推算）：手册没有支持这个数，反而与额定点矛盾；否决，改为抽检。

**实现与验证（2026-11-27）**：

- 改动：`params.hpp` 的 `BENCH`（2.46/3.69）与注释；`c620_268_17()`、`M3508_268_17` 注释。
- 构建：`build/arm-debug-chassis`，Flash 190760 B（18.19%）、DTCMRAM 74.18%。
- 宿主：`ctest --preset host-tests` 107/107。
- 烧录：sha256 `b7334ee3…`，Programmed → Verified OK → Reset；回读 `kp 0.5 / ki 2.5 / il 0.3 / out 2.46 / max 3.69`，上电失能、电机在线。
- 记录：[docs/ai/decisions/2026-11-27-M3508减速箱手册与力矩上限/README.md](docs/ai/decisions/2026-11-27-M3508减速箱手册与力矩上限/README.md)。

**补充（2026-11-27，机械限幅落地）**：

- `JointMechanics` 加 `maximum_torque_newton_meter{0.0F}`（0 = 不加限制）；`JointLink::bind()` 取 `min(电机电气能力 × 传动比, 机械上限)` 作为 `Joint::maximum_torque_newton_meter()`，`Joint::set_torque()` 超限钳位，绑定校验拒绝负数/非有限。
- profile：`M3508_MECHANICS{1, 1.0F, 0.0F, 3000U, 3.69F}`；GM6020 保持 0（电气 2.223 N·m）。
- 测试：`joint_test` 加机械限幅用例（钳位、0 = 不限、大于电气取电气、非法值拒绝）；ctest 107/107。
- 构建：Flash 191076 B（+316 B）；烧录 sha256 `5995a331…`，回读 `g_m3508.maximum_torque_newton_meter_ = 3.69`、`g_gm6020 = 2.223`。

**待办**：

- 个体抽检 10 A 点（杠杆法），确认 15 A 附近饱和；
- ~~底盘能力加“机械限幅”参数~~ 已加（见上）。

**追加（2026-11-27，台架参数改每轴一组）**：

- `MotorBench::Parameters` 的 `speed`/`position`/`maximum_torque`/`maximum_speed` 改成 `std::array<..., AXIS_COUNT>`，`pid_config` 只再取 `default_dt`；`axis_output` 按轴取限幅。宿主测试的 `parameters()` 与调参用例跟着改。
- profile：轴 0（M3508）0.5/2.5/0.3/2.46、总限 3.69；轴 1（GM6020，待整定）0.2/1.0/0.3/2.0、总限 2.22（电气 2.223）。
- 构建 Flash 191784 B；ctest 107/107；烧录 sha256 `0fd117e6…`，回读 `speed[0].kp=0.5`、`speed[1].kp=0.2`、`output_limit[0]=2.46`、`[1]=2.0`、`maximum_torque[0]=3.69`、`[1]=2.22`。

---

## Decision-20261128-01（底盘电机组：4+4 组合根与逐关节手动模式，Accepted）

- **Date**：2026-11-28
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：代码、宿主测试与固件构建完成；上板接线/方向/零位待验证
- **影响范围**：新增 `app/chassis`、重写 `infantry_chassis_dm_mc02` 的组合根与参数；`app/motor_bench` 从该 profile 退役（代码保留）；不改框架与 HAL

**Context**：

- 台架（两轴 `MotorBench`）已完成 3508 与 6020 的驱动、方向、闭环与参数整定（Decision-20261126-03、Decision-20261127-01），负责人 2026-11-28 指示“台架去掉，直接做电机组”。
- 底盘是 4 轮 + 4 舵：轮电机 M3508（C620）接 CAN1，舵电机 GM6020（电流模式）接 CAN2；两条总线独立，电调 ID 都可以从 1 开始。
- 负责人指定角位与 ID 的对应：俯视图左上角为 1，逆时针递增（左上、左下、右下、右上）。
- 板间链路已决定改串口（用户 2026-11-27），端口与协议另行登记；不属于本步。

**Decision**：

1. **组合根换成 4+4**：CAN1 上 4 台 M3508（`M3508_268_17`，C620），CAN2 上 4 台 GM6020（电流模式）；两条总线各一个 `CanBus` + 一个 `DjiMotor`，1 kHz 收 → 算 → 发。
2. **ID 与角位**：两条总线的电调 ID 都是 1–4，角位按 左上 = 1、左下 = 2、右下 = 3、右上 = 4（逆时针）；关节索引 0–3 车轮、4–7 舵，与 ID 一一对应。
3. **台架从 profile 退役**：`infantry_chassis_dm_mc02` 的 `CAPABILITIES` 由 `motor_bench` 改为 `chassis`；`app/motor_bench` 的代码与宿主测试保留，作回归与新电机参考，不再进固件。
4. **底盘能力先做电机组**：`app/chassis` 提供 8 个关节的力矩/转速/位置闭环、逐关节手动指令（`command_` + `sequence`）、在线调参（`tuning_` + `sequence`）与状态报告；单电机测试由它接管台架原来的角色。
5. **参数沿用台架整定值**：车轮速度环 0.5/2.5、积分限 0.3、输出限 2.46（连续额定），总限 3.69（堵转）；舵位置环 8/0.2/5 rad/s、速度环 0.03/0.15/1.0；方向、零位与舵机构减速比先占位，装车后标定。

**Reason**：

- 台架只覆盖 1 轮 + 1 舵，底盘需要 8 个关节同时 1 kHz；`Joint` / `CanBus` / `DjiMotor` 已能承载 N 轴，缺的是组合根与能力。
- 两条总线各自独立，同 ID 不冲突；驱动器与过滤器都按总线实例化，CAN 帧 ID 也不同（0x200/0x201–0x204 与 0x1FE/0x205–0x208）。
- 先保留逐关节手动模式，装车时能逐台确认方向、零位、温度与总线统计，再交给运动学闭环；避免第一次上电就整车轮速闭环。

**Alternatives / Rejected**：

- **保留 `motor_bench` 与底盘并存**：一条总线只能有一个 `CanBus` 接收方/一个 `DjiMotor`，两套对象图会抢同一总线；否决。
- **新建 `app/motor_group` 能力**：底盘能力迟早要接管这 8 个关节，多一个能力只是把同一份接线写两遍；否决，直接做 `app/chassis`。
- **两条总线用不同 ID 段（如 CAN1 1–4、CAN2 5–7）**：没有必要，且与负责人指定的“都从 1 开始”不符；否决。
- **先写舵轮运动学再建组合根**：运动学是纯算法，不阻塞；但装车验证需要先有 8 关节的接线与手动模式，所以先落组合根。

**实现与验证（2026-11-28）**：

- 新增 `app/chassis/chassis.{hpp,cpp}`（8 关节、三种模式、每关节参数、在线调参、报告）；`app/CMakeLists.txt` 增加 `app_chassis`。
- 重写 `config/assembly/infantry_chassis_dm_mc02.cpp`（4+4 对象图、`static_assert` 总线负载 68%）与 `params.hpp`（两条总线 ID 1–4、四角机械参数、每关节增益）。
- 宿主测试 `test_chassis`：8 关节使能/失能、力矩帧逐字节（M3508_268_17 1 N·m → 3326，GM6020 0.5 N·m → 3685）、ID→关节的反馈与槽位映射、转速/位置环、限幅、无效指令、反馈无效、逐关节增益、调参拒绝。
- `ctest --preset host-tests` **108/108**；`format.py --check` 246 文件通过；`arch_check.py scan` 通过。
- 固件 `build/arm-debug-chassis`：Flash **196264 B（18.72%）**、DTCMRAM 74.22%。

**待办**：

- 上板：4 台 C620 与 4 台 6020 的 ID 设成 1–4，逐台确认方向、零位、温度、总线负载；`STEER_MECHANICS.zero_offset_rad` 标定。
- 舵轮运动学、速度闭环、状态机、安全门；电流计与功率限制；板间链路改串口（端口与协议待定）。
- `README.md` 里“底盘 = 电机台架 + 裁判”的描述待随用户未提交的 README 改动一起更新。

---

## Decision-20261128-02（舵轮运动学：逆解/正解与舵角策略，Accepted）

- **Date**：2026-11-28
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：算法与宿主测试完成；几何参数与上板验证待做
- **影响范围**：新增 `src/lib/kinematics/swerve.{hpp,cpp}` 与宿主测试 `swerve`；不改现有的 `kinematics::Kinematics`

**Context**：

- 底盘是 4 舵轮：每个模块有轮速与舵角两个自由度；现有 `src/lib/kinematics` 只有 omni/mecanum 的固定轮向解算（输出 4 个轮 rpm），算不了舵角。
- 舵向是 GM6020 单圈绝对编码器、关节累计连续多圈；舵向没有硬限位（连续 360°），但装车后可能有线缆/机构限位。
- 需要：底盘速度（车体系）→ 4 轮速 + 4 舵角；以及反过来的正解（里程计、校验）；还要处理就近展开、±π 翻转、零速保持与轮速饱和。

**Decision**：

1. **新增独立的 `kinematics::Swerve`**，不复用也不改造 `Kinematics`：后者的输出结构只有 4 个轮速，语义是固定轮向；把舵角塞进去会让两种模式互相污染。
2. **单位 SI**：m/s、rad、rad/s；模块顺序由 `Config::modules` 数组决定，底盘按电调 ID 1–4（左上、左下、右下、右上，逆时针）填。
3. **逆解**：
   - 模块速度 = 底盘速度 + ω × r；舵角 = atan2(vy, vx)，轮速 = 模长；
   - 目标舵角取**当前角附近的等价角**（`remainder(angle − current, 2π)`，多圈连续角也适用），**差值超过 90° 时翻转换向**（角差减 π、轮速取反）；
   - 低于 `standstill_speed_mps` 时轮速 0、保持当前舵角；
   - 任一模块超过 `maximum_wheel_speed_mps` 时，所有轮速**等比缩放**（方向不变，实际底盘速度按比例变小）。
4. **正解**：四个模块对 3 个未知量（vx、vy、wz）的最小二乘，正规方程的解析解；模块位置退化（四个点重合）时返回 false。
5. **限位不放进 lib**：连续 360° 的舵向直接可用；有机械限位或需要回零/对齐时，由底盘能力按参数处理并检查目标角是否可达。

**Reason**：

- 舵轮与麦克纳姆的逆解结构不同（舵角是自由度），共用一个类会把两种语义混在一起；现有 `Kinematics` 还被 omni/mecanum 的测试与以后的小车复用。
- 就近/翻转/零速/缩放是舵轮的必备策略：不翻转会让舵角绕远路、轮子反拖；零速不保持会让停车时舵角乱回中；不缩放会在斜行/自旋叠加时让某个轮子过速。
- 目标角用“当前角 + 角差”表示，多圈连续角不会突然要求转一整圈；这一点在台架上用过单圈绝对的 6020 时尤其重要。

**Alternatives / Rejected**：

- **给 `Kinematics` 加 `SWERVE` 模式**：`WheelRpm` 只有 4 个值，放不下 4 个舵角；旧模式用 rpm、新解算用 SI；否决。
- **在 `app/chassis` 里直接算**：不可复用、只能整机测试；否决。
- **把舵角限位/回零放进 lib**：不同机构的限位与零位不同，lib 不掌握硬件；留给能力与参数；否决。
- **只做逆解不做正解**：里程计与“舵角/轮速是否自洽”的校验都需要正解；顺手做掉，成本很低。

**实现与验证（2026-11-28）**：

- 新增 `src/lib/kinematics/swerve.{hpp,cpp}`，加入 `lib_kinematics`；宿主测试 `test_swerve` 覆盖：直行、横移、自旋、就近展开（当前 3.0 rad → 目标 π）、多圈连续角（当前 7.0 rad → 目标 2π）、零速保持、饱和缩放、正解回代、翻转后的正解、非法输入与退化几何。
- `ctest --preset host-tests` **109/109**；`format.py --check` 249 文件通过；`arch_check.py scan` 通过；`framework` 与 `framework-m0plus` 构建通过。

**待办**：

- 底盘能力接入逆解（速度指令 → 四舵角 + 四轮速）与正解（里程计）；上板前定模块坐标、轮径、最大轮速/最大舵速。
- 若装车后舵向有限位，补“目标角可达性检查 + 对齐/回零”策略（放在底盘能力）。

---

## Decision-20261128-03（底盘功率钳位接口与速度环抗饱和，Accepted）

- **Date**：2026-11-28
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：接口、抗饱和与宿主测试完成；电流计与功率模型待接
- **影响范围**：`app/chassis` 增加 `Limit` 块、动态力矩上限与速度环积分回退；不改接口之外的代码

**Context**：

- 底盘最终要做“功率计 + 力控 + 功率控制”：力矩必须在“速度环输出 → `Joint::set_torque()`”之间被限幅，不能另起任务经 topic 发力矩（多一拍、带调度抖动）。
- 当前只有 `Parameters::maximum_torque_newton_meter` 这个**静态**上限；功率预算是运行期变化的，需要每拍/低频可改的动态上限。
- 限幅一咬住，速度环 PID 的积分会继续累积；放开限幅时会冲出去（积分饱和），所以限幅和抗饱和必须一起做。
- 电流计的型号/协议还没定；这一版先把“钳位通道”做出来，默认给一个很大的值（不限制），行为与现在一致。

**Decision**：

1. **`Chassis::Limit` 块**：`sequence`、`applied_sequence`、`rejected_count`、`torque_limit_newton_meter`（默认 `1e6`）。改完把 `sequence` 加 1，下一拍生效；非有限或 <= 0 整块拒绝，旧值继续用。
2. **钳位位置**：每个关节的可用上限 = `min(Parameters::maximum_torque_newton_meter, Limit::torque_limit_newton_meter)`；TORQUE / SPEED / POSITION 三种模式都钳，最后 `set_torque()` 拿到的就是钳过的值。
3. **抗饱和**：速度环计算前记下积分；输出被钳位削掉时，把积分回退到这一拍之前的值（与云台 `AxisLoop::apply()` 的做法一致）。位置环输出到速度目标的限幅保持原样。
4. **观测**：`Report::torque_limit_newton_meter` 给这一拍实际生效的上限，`Limit::rejected_count` 记无效写入。

**Reason**：

- 先把通道和抗饱和做好，功率模块以后只改“上限来源”，不用再动控制链；默认 1e6 保证现在行为不变。
- 动态上限放在 `Chassis` 内、同一拍执行，满足“1 kHz 钳位在电机任务里”的约束；功率计/链路仍然是独立能力，经 topic 提供数据。
- 积分回退用 PID 现成的 `get_integral_error()` / `set_integral_error()`，不新增控制律代码。

**Alternatives / Rejected**：

- **做成独立 `app/power` 能力经 topic 下发限幅**：多一拍、调度抖动，违反“1 kHz 钳位在电机任务里”；否决（功率策略仍可独立，钳位留在 chassis）。
- **只加静态参数**：功率预算运行期变化，改参数要整块 `Tuning`，还会把在线调参和功率限幅混在一起；否决。
- **现在就做每关节独立限幅数组**：电流计/功率分配还没定，全局一个值够用；等功率模块确定“按轮分配”再扩，避免先拍一个用不上的接口。
- **不加抗饱和**：放开限幅时会冲（积分饱和），等于给后面的功率控制埋雷；否决。

**实现与验证（2026-11-28）**：

- `app/chassis/chassis.{hpp,cpp}`：`Limit`、`request_limit()`、`apply_limit()`、`axis_output()` 的动态上限与积分回退、`Report::torque_limit_newton_meter`。
- 宿主测试 `test_chassis` 新增：0.5 N·m 钳位（CAN 计数 1663）、无效限幅拒绝、抗饱和（限幅 0.05 跑 200 拍后放开，输出回到 ≈0.5 而不是积分饱和的 0.8）。
- `ctest --preset host-tests` **109/109**；`format.py --check` 249 文件；`arch_check.py scan` 通过。
- 固件 `build/arm-debug-chassis`：Flash **196904 B（18.78%）**。

**待办**：

- 电流计接入后由功率模块写 `Limit`（全局或按轮）；确认采样率与 1 kHz 钳位的配合。
- 若功率预算要按轮分配，把 `Limit` 扩成每关节数组（接口变更前先登记）。
- 力控语义、低速摩擦前馈、Kt 个体标定仍按原计划，不在本步。

---

## Decision-20261128-04（电流计分电板接入：UART 帧层与 power.measurement，Accepted）

- **Date**：2026-11-28
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：帧层、能力、topic、宿主测试与固件构建完成；分电板改 V+I+P、通道映射与功率策略待定
- **影响范围**：新增 `src/driver/protocol/power_meter`、`app/power_meter`、`topics/power.hpp`；USART1 在 board/port 暴露；底盘 profile 增加 `power_meter` 能力与任务

**Context**：

- 电流计分电板走私有串口协议：115200 8N1、100 帧/s、`AA 55` 帧头、`flags`/`count`、每路状态 + int32 小端电压/电流/功率、CRC-8（poly 0x07、初值 0）。
- 负责人指定用 USART1；实抓（2026-11-28）确认板子当前是 `flags=0x04`、`count=4`、25 B/帧，81 帧 CRC 全过，M3 接 3508（C620 待机约 1.22 W）。
- 通道与轮的对应还没定；负责人明确“后期根据实际接线再定”，不能硬绑。
- 底盘已经有 `Chassis::Limit`（功率钳位接口，默认 1e6 不限制），缺的是测量数据与 topic。

**Decision**：

1. **协议层** `src/driver/protocol/power_meter`：流式帧解析 + 解码，支持 `flags` 的 7 种组合与 `count` 1–8；按 `count`/`1+4×置位数` 算帧长；状态非 0 的通道标无效、不用哨兵值；CRC 不符或长度越界丢 1 字节重同步。复用 `utils_crc` 的 `crc8_calc`。
2. **能力** `app/power_meter`：USART1 轮询（2 ms 任务），每帧发布 `topics::power::measurement`（4 个轮、`valid_mask`、总功率、`flags`、时间戳）。能力不认识分电板的通道号。
3. **映射可配**：`PowerMeter::Parameters::channel_of_wheel`（0–7，`0xFF` = 未接）放 profile，按实际接线改，不改代码；初始化时拒绝越界与重复映射。现在按 M1–M4 身份占位。
4. **注册新能力**：`app/` 白名单加入 `power_meter`，架构 v2 §5.4 与 `arch_check.py` 同步。
5. **板子配置**：建议分电板改 `flags=0x07`（V+I+P）、`count=4`，57 B/帧 ≈ 5.7 kB/s，115200 下余量足够；本仓解析已支持。

**Reason**：

- 帧层放 `src/driver`、能力只做“读 UART + 映射 + 发布”，与裁判/云台的分层一致；底盘以后只订阅 topic，不碰串口。
- 帧长按 `count`/`flags` 动态算，实抓已经证明 `count=4` 与文档的 8 通道默认不一致，写死长度会直接错。
- 映射做成参数是负责人明确要求的；接线未定时先占位，换线只改 profile。

**Alternatives / Rejected**：

- **映射硬编码在驱动里**：接线未定，换线要改代码；否决。
- **按文档的 8 通道/45 B 写死**：实抓是 4 通道/25 B；否决。
- **放在 `app/chassis` 里直接读串口**：底盘能力会变成外设总线，且功率计独立于运动学；否决（沿用“外设各自能力、topic 汇合”）。
- **只支持当前 0x04**：马上要改 0x07，且 flags 组合是协议的一部分；否决。

**实现与验证（2026-11-28）**：

- 帧层：`power_meter_frame.{hpp,cpp}`；测试覆盖文档两帧（CRC 0xE2 / 0x96）、实抓帧、0x07 V+I+P、半帧、噪声重同步、CRC 错恢复、粘包、非法长度。
- 能力：`power_meter.{hpp,cpp}`；测试覆盖通道映射（M3 → 轮 0）、有效位、总功率、半帧、CRC 错、粘包；初始化拒绝重复/越界映射。
- `ctest --preset host-tests` **111/111**；`format.py --check` 256 文件；`arch_check.py scan` 通过。
- 固件 `build/arm-debug-chassis`：Flash **204300 B（19.48%）**；USART1 已在 board/port 暴露，2 ms 任务。
- **上板（2026-11-28，sha `fd4611be…`）**：USART1 收到 2133 帧、rejected 0、`flags=0x04`、`count=4`、`valid_mask=0x0F`；M3 = **1.221 W**（映射到轮 2），与实抓一致。
- **启动时的一次 UART 错误**：`error_event_count=1`、`restart_failure_count=1`，port 的 `receiving` 被置 0、接收停住（`received_byte_count=0`）。修复：`Uart::read` 在任务里发现 `receiving=false` 时重开接收（必要时先 `HAL_UART_AbortReceive`）；修复后连续 2000+ 帧无丢失。

**补充（2026-11-28，分电板改 0x07）**：

- 分电板改 `flags=0x07`（V+I+P）、`count=4` 后，本仓不改代码：`last_flags=7`、`last_count=4`、`rejected=0`、`valid_mask=0x0F`；57 B/帧仍稳定在 100 Hz。
- 实读轮 0：**23.008 V、56.31 mA、1.293 W**，`V×I = 1.295 W`，与功率字段一致（0.2% 内）；其余三路约 23.01 V、0 A、4–8 mW 噪声。
- 注意：0x04 抓取时 3508 在 M3（轮 2），0x07 下 1.293 W 出现在 M1（轮 0）；接线或分电板通道顺序变了，`POWER_METER.channel_of_wheel` 待按实际接线确认。
- `PowerMeter::Report` 增加 `last_voltage_v` / `last_current_a`，调试器可直接看。

**待办**：

- 分电板改 `flags=0x07`、`count=4`；确认后本仓不用改代码。
- 确认 M1–M4 与四个轮的对应，改 `POWER_METER.channel_of_wheel`。
- 功率控制策略：总功率/预算 → 力矩上限（写 `Chassis::Limit`）；裁判 `chassis_power_limit_w` 的 10 Hz 降额另做。
- USART1 的物理座子/电平（TTL）确认。

---

## Decision-20261129-01（云台调试：PC 直控的遥控短路，Accepted（临时））

- **Date**：2026-11-29
- **Status**：**Accepted（临时调试分支；比赛/交付前按 [云台无遥控调试模式](docs/ai/guide/云台无遥控调试模式.md) 第 6 节回退）**。2026-12-17 已按第 6.1 节回退：`infantry_gimbal_dm_mc02` 改回 `REMOTE`、接管范围 0.2，`InputPolicy` 的代码保留
- **影响范围**：`app/command` 的 `Parameters` 增加 `InputPolicy`、`Report` 增加 `input_bypassed`；`infantry_gimbal_dm_mc02` 的 `COMMAND` 临时改为 `PC_DIRECT`、接管范围 0；宿主测试新增 4 项

**Context**：

- 云台自瞄联调每次都要遥控在线、拨运行档、拨自瞄、按住开火；复位后还要拨下再拨上。台上调上位机链路与视觉时这是纯负担。
- 安全门（Decision-20261102-03）要求 `arm_sequence` 变化才放开，而上电第一条消息只取基线；所以"把 RUN 恒置真"不会放开，必须模拟一次上升沿。
- 负责人 2026-11-29 要求临时短路遥控的安全门与模式，上电直接吃上位机指令，并留下可回退的记录。

**Decision**：

1. `command::Parameters` 增加 `InputPolicy { REMOTE, PC_DIRECT }`，默认 `REMOTE`；`PC_DIRECT` 只给台架调试。
2. `PC_DIRECT` 下仲裁：忽略遥控在线判定；上电 100 ms 后 RUN / AUTO_AIM / FIRE 一起成立，借现有 RUN 上升沿产生一次 `arm_sequence`；PC 目标有效且在接管范围内就 `ABSOLUTE`，否则 `HOLD`；PC 的 `flags` bit3 当急停（RUN 掉线，清除后重新确认）。
3. `SafetyGate`、50 ms 发布超时、关节指令超时、1 N·m 限幅、机械限位不变。
4. `infantry_gimbal_dm_mc02` 的参数临时改为 `PC_DIRECT`、`engage_range_rad = 0`；回退步骤写在 guide。
5. 新增宿主场景 `arbiter_pc_direct_*` 与 `arbiter_pc_direct` 集成测试。

**Reason**：

- 改动集中在仲裁一个类，云台、遥控、安全门都不动；回退只需改两个参数（或删一个分支）。
- 100 ms 延迟借现有上升沿逻辑，不在安全门里开后门；50 ms 超时仍能发现仲裁任务挂掉。
- PC 的 bit3 在这个模式下升级成真正的停，弥补没有遥控急停。

**Alternatives / Rejected**：

- **只改 `params.hpp`**：`unbound()` 永远不成立、`connected_` 写死，做不到；否决。
- **去掉 `SafetyGate`**：关节能 enable，但仲裁仍 HOLD，云台不动，而且丢掉超时兜底；否决。
- **独立 profile/assembly**：产物名更清楚，但要复制/搬迁 150 行参数，临时调试不划算；以后长期保留再改。
- **调试器可写旁路**：比赛镜像留后门；否决。

**实现与验证（2026-11-29）**：

- `app/command/arbiter.{hpp,cpp}`：`InputPolicy`、`init_us_`、`PC_DIRECT` 分支、`Report::input_bypassed`。
- `config/profiles/infantry_gimbal_dm_mc02/params.hpp`：`COMMAND` 设为 `PC_DIRECT`、`engage_range_rad = 0`。
- 宿主测试：`arbiter_pc_direct_arm/engage/estop` 与 `arbiter_pc_direct`（仲裁 + 安全门）；`ctest --preset host-tests` **115/115**。
- 固件 `build/arm-debug-gimbal`：Flash **297992 B（28.42%）**、DTCM **105168 B（80.24%）**（Debug，当前工作区）。
- **上板（2026-11-29，ELF `a63303f8…06485`，烧录后 `Verified OK`）**：接收机在发 failsafe（`frames=5496`、`failsafe=5496`、`connected=0`）时，安全门自动放开并保持（`safety.state=1`、`arm_sequence=1`、`lock_count=0`、`input_bypassed=1`），关节未被禁止（`inhibited_=0`）。电机上电后 yaw 恢复（`slots_[0].phase=2`、反馈约 1 kHz、`yaw_available=1`，BUS_OFF 计数冻结），pitch 仍无应答（`feedback_count=0`、`last_update_us=0`、`request_timeout_count` 每秒 +49），云台仍 `JOINT_UNAVAILABLE`。2026-11-29 16:41（本地）只接 pitch 复查：CAN1 发送仍在进行且 BUS_OFF 不增长（`tx_result_counts[QUEUED]` 约 +98/s、`[BUS_OFF]` 冻在 103080），说明有节点在 ACK；但 `received_count_` 冻在 181824、`unclaimed_count_=0`，pitch 的 ESC ID 不是 2（也不是 1），不回应 0x7FF 的寄存器读；待用达妙调试助手确认 ESC/MST ID。2026-11-29 18:18（本地）复查：pitch 已有应答，但 `phase=3`（MISMATCH）、`mismatch_register=0x15`（`POSITION_MAX`），实际 PMAX/VMAX/TMAX = 18/180/12，固件按 DM-J4310 的 12.5/30/10 核对；`pitch_fault=1`，云台 `JOINT_FAULT`，MISMATCH 需复位后重试。PC 链路未接，`ABSOLUTE/TRACK` 与 bit3 急停待补测。2026-11-29 18:41 首次使能发现 pitch 零点偏约 π（`pitch_rad=+0.337`、`pitch_joint_rad=-2.781`、`tilt≈3.12`），HOLD 目标把关节顶向低头限位（`pitch_torque=0.956 N·m`）；属零点标定，不是安全门/短路，待重设 pitch 零点。**2026-11-30 13:33 串口干扰取证**：暂停 MCU（CAN 线仍接、只停发帧）后电机调试串口立即恢复；同时读到 yaw 槽 `VERIFYING`、每 20 ms 发一次 `0x7FF` 核对读（`request_timeout_count` +49/s），pitch 槽 `READY` 但未使能、每 1 ms 发一次 `DISABLE`，合计约 1050 帧/s。确认是**固件的 CAN 流量干扰电机的调试串口**，不是电机、地环路或适配器本身；手册第 20 页的调试台不包含 1 kHz 主控。待办：未使能时 `DISABLE` 降频、核对重试降频、上电延迟。

**待办**：

- 上板验证后补记录；比赛前回退（guide 第 6 节）。

---

## Decision-20261201-01：DM-J4310 PMAX 改为 3.14159（输出轴一圈）

- **日期**：2026-12-01
- **状态**：Accepted（已上板）
- **背景**：达妙客服建议 PMAX=3.14159 使 16 位位置量正好对应输出轴一圈；当前 12.5 对应约 4 圈（分辨率 0.0219°），π 对应 1 圈（0.0055°），位置分辨率细 4 倍。
- **决定**：本车云台两台 DM-J4310-2EC 的 PMAX 改为 3.14159；固件 `Profile::j4310()` 的 position limit 改为 `3.14159F`；VMAX/TMAX 保持 30/10；峰值扭矩 12.5 N·m 不变。**负责人 2026-12-02 补充：以后本队所有 DM-J4310 真电机的 PMAX 都设为 3.14159**，所以型号档案 `DM_J4310` 直接用 π，不再按车区分；出厂 12.5 的电机接上来会判为不符（`MISMATCH`，寄存器 0x15），要先用调试助手改 PMAX。
- **影响**：`DmMotor` 的 `POSITION_MAX` 核对、MIT 位置编解码、反馈位置换算都按 π；电机与固件必须同时改，否则 `MISMATCH`（`mismatch_register=0x15`）；上位机/助手必须读电机实际 PMAX；零点/限位/方向需重验；速度/力矩映射不变。
- **验证**：`arm-debug-gimbal` 构建通过（Flash 297992 B、DTCM 105168 B）；烧录 ELF `0877ca52…7694d`，OpenOCD `Verified OK`；助手改 PMAX 后 PCAN 读回 `3.141590118`；pitch 零点 `0x51` `+0.01577`→`+0.00031`、yaw `-1.18126`→`+0.00011`；主控 CAN 接回后两槽 `phase=2` READY、`mismatch=0`、HOLD，pitch 关节 `-0.0223`、yaw `-0.0112`，力矩小，未顶限位。
- **测试同步（2026-12-02）**：只改档案时宿主测试 33 项失败（假电机仍按 12.5 回读，核对判为不符）。已同步：假电机 `dm_fake_motor` 的 PMAX 改为 3.14159；`dm_motor_test` 的量程、回绕与 MIT 位置期望按档案的 PMAX 计算（p 1.0 → `0xA8BD`），"出厂 12.5 的电机判为不符"取代原来的 25；`bringup/dm_check_test`、`gimbal_test` 跟着改；`dm_esc_test` 的手算样例仍按出厂量程（协议与量程无关），另加 π 的 PMAX 应答帧、反馈换算与映射往返。`ctest --preset host-tests` **115/115**。
- **回退**：电机 PMAX 改回 12.5；`Profile::j4310()` 改回 `12.5F`；重新烧录并重设零点；VMAX/TMAX 不变。
- **相关文档**：[PCAN/USB-CAN 调试 DM 电机指南](docs/ai/guide/PCAN_USB-CAN调试DM电机.md)、[云台无遥控调试模式](docs/ai/guide/云台无遥控调试模式.md)。

---

## Decision-20261202-01（底盘整车控制路线：速度闭环 → 辨识 → 力控与功率 → MPC（车体合力输入），Accepted）

- **Date**：2026-12-02
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：负责人 2026-12-02 同意按推荐推进；各步实施并验证后补记，全部完成后改 Accepted
- **影响范围**：本条只登记路线，不改代码。后续涉及 `app/chassis`（整车模式、状态机、力控、MPC 组合）、`src/lib/kinematics`（力分配）、`src/lib/control`（MPC 求解器）、`tool/control`（车体模型、辨识、MPC 仿真）、`infantry_chassis_dm_mc02` 的 profile 与组合根（安全门、IMU、录制）；`Chassis::Limit` 的接口变更在 S4 前另行登记
- **设计说明**：[docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/README.md)（含 MPC 方案的介绍与对比）

**Context**：

- 负责人要对舵轮底盘整体做力控，以 MPC 为目标。现在只有 8 个关节各自的闭环（Decision-20261128-01）、舵轮运动学（-02）、单一的力矩上限（-03）与电流计（-04）。
- 负责人 2026-12-02 确认：舵向能无限旋转；6020 不在裁判系统的底盘输出口上、不受功率限制，电流计只测 4 个轮；板间链路一起做（Decision-20261202-02）。
- 还缺：整车速度指令与状态机、安全门、指令源、标定（舵零位、方向、轮径、模块坐标）、整车模型参数、功率模型。

**Decision**：

1. **分层**：车体层（世界系的车速误差 → 期望合力 Fx、Fy、Mz）→ 分配层（1 kHz：合力 → 模块力；舵角目标取模块速度方向；轮力矩 = 模块力在实际轮向上的投影 × 轮径 + 摩擦与惯量前馈）→ 功率层（1 kHz：功率模型预测，超预算整体缩放）→ 关节（轮 TORQUE、舵 POSITION + 舵速前馈）。MPC 只替换车体层。
2. **坐标系**：车体层在世界系写模型，世界系由底盘 IMU 积分的 yaw 定义；云台系的指令用板间链路给的相对角转换。底盘节点加 IMU。
3. **舵向**：无限旋转，不做限位、回零、解缠绕；保留就近展开与 ±π 翻转；舵角控制用 wrap 到 ±π 的角（累计角长时间运行后精度下降）。
4. **功率**：只管 4 个轮；模型 P = Σ(τω + k₁τ² + k₂ω²) + P₀，系数由电流计辨识；预算由裁判系统的底盘功率上限与缓冲能量决定；1 kHz 用模型预测与缩放，电流计（100 Hz）只做辨识与慢速校正。
5. **MPC 用方案 A**：输入取车体合力（3 个），线性模型，100 Hz、步长 10 ms、预测 20–30 步；约束为单轮力 |F|/4 + |Mz|/(4R) ≤ f_max（多边形近似）与功率（机械功率 F·v + Mz·ω 加铜损，沿预测轨迹线性化）；代价含合力变化率；在 1 kHz 底盘任务里每 10 拍解一次、固定迭代次数，超时或不收敛回退 S4 的控制器。方案 B（模块力，8 个输入）作为升级，触发条件是录到的数据表明附着受限或分配饱和是瓶颈。
6. **求解器手写**：放 `src/lib/control`，无堆、C++17、固定迭代、热启动；用 Python 求出的标准解逐项核对。
7. **顺序**：S1 装车标定 → S2 速度闭环与状态机 →（L1–L3 板间链路，可与 S2 并行）→ S3 整车辨识 → S4 不用 MPC 的力控与功率 → S5 MPC 离线评估（给出 go/no-go）→ S6 MPC 上板。每步一个分支，验证后快进合入 `dev`。
8. **测试**：宿主上做车体被控对象仿真与一套与控制器无关的整车场景，S2、S4、S6 共用；沿用"故意改坏"的检查。

**Reason**：

- S2–S4 既是 MPC 的前提（执行层、模型、兜底），也是评估 MPC 的对照组；跳过它们，MPC 的效果无从比较，出问题也没有退路。
- 方案 A 线性、规模小（3 状态 3 输入）、输出可读，分配层与 S4 共用；B 的独有收益（载荷转移、单轮降额）在以功率受限为主的步兵底盘上不常起作用。
- 舵向动态非线性，放进 MPC 会变成非线性问题；交给下层的投影与舵速前馈，车体层用合力变化率惩罚配合。
- 问题规模小，手写求解器的代价不高；第三方求解器（OSQP 是 C，TinyMPC 依赖 Eigen）与"C 只用于外部接缝"和无堆的约束冲突，要登记例外，收益不抵。

**Alternatives / Rejected**：

- **跳过 S4 直接做 MPC**：没有对照、没有兜底；否决。
- **现在就做方案 B**：规模与调试难度大，收益要数据证明；推迟，作为升级。
- **把舵向动态放进 MPC（非线性 MPC）**：板上求解不现实；否决。
- **MPC 放单独的低频任务、经 topic 传参考**：关节只能在拥有总线的任务里用，状态要拆成多个 ≤ 64 B 的消息；同一任务分拍求解更简单；否决（耗时超出预算时再议）。
- **缓冲能量放进 MPC 的预测**：秒级过程要很长的预测，用单独的预算规则更简单；否决。
- **引入第三方求解器**：见 Reason；否决。

**实现与验证**：按步补记。

- S2 宿主部分（2026-12-04）：整车速度模式、状态机、录制、`chassis.state` 带阶段与实测速度、底盘节点加 IMU，见 Decision-20261204-01。S1 与 S2 上板待做。

**待办**：

- S1 标定与舵向机构整定（负责人上板）；
- S4 前登记 `Chassis::Limit` 的接口变更。

**回退**：本条只登记路线；各步的回退写在对应步骤里。

---

## Decision-20261202-02（板间链路：RS485（USART2，1 Mbps），云台发起、底盘应答，Accepted）

- **Date**：2026-12-02
- **Status**：**Accepted**（负责人 2026-12-02 同意方案，并定链路先于 S1、S2 在台架上做：两块板、不接 24 V，USART2 对 USART2；L1–L3 的实施与验证记录随各步补在下面。负责人 2026-12-03：板间链路**只用 USART2**（一对线、半双工），USART3 不用、不测；终端电阻与失效保护不核对；上车经滑环、电机全速时的复测等有实物再做）
- **影响范围**：本条只登记方案，不改代码。后续涉及 `platform/st/dm_mc02` 的 `board.hpp` 与 `port/uart.cpp`（加 USART2 的句柄与映射，**不动生成区**；L1 时一并加过 USART3，负责人 2026-12-03 定只用 USART2 后已去掉）、新增 `src/driver/protocol/board_link`、`app/board_link`、`app/topics`（`command.chassis`、`chassis.state`）、`tool/board_link`、两个节点的 profile 与组合根；`arch_check.py` 的 app 白名单加 `board_link`
- **设计说明**：[docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/README.md) §5

**Context**：

- 负责人 2026-11-27 定板间链路用串口；2026-12-02 要求与底盘整车控制一起做、双板联调。
- 底盘板上 USART10 给裁判系统、USART1 给电流计。生成区还初始化了 UART7（TTL，115200）与 USART2/3（RS485，1 Mbps，硬件 DE：USART2 PD5/PD6/DE PD4，USART3 PD8/PD9/DE PB14），hal 尚未暴露。
- 链路要传：云台 → 底盘的速度指令、模式、急停与 `arm_sequence`、云台相对底盘的角与角速度（500 Hz 以上）；底盘 → 云台的底盘状态、功率与缓冲能量、发射与视觉要用的裁判子集。
- 两板之间要过滑环，与电机动力线并行。负责人问过 UART7 改 921600 是否可行（见 Alternatives）。

**Decision**：

1. **物理层用 RS485**：USART2（原方案 USART2/3，负责人 2026-12-03 定只用 USART2 一对线），1 Mbps 8N1，硬件 DE；只加 board 句柄与 port 映射，不改生成区。
2. **云台发起、底盘应答**：云台每 2 ms 发一帧指令，底盘每收到一帧有效指令应答一帧，底盘从不主动发；一对线（半双工）与两对线都能用。帧带来源字段，收到自己发出的帧（回声）丢弃；应答回显指令序号，用来测往返延迟。
3. **消息**：草案见设计说明 §5.3，L2 定稿；单帧约 30–40 B，裁判子集在应答帧里轮流带。（负责人 2026-12-03 审定协议 v1：[L2 协议说明](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/L2-协议说明.md)，指令帧 48 B、状态帧 39 B，两个方向都带附加组。）
4. **安全**：底盘收不到有效指令超过阈值（暂定 50 ms）就刹停并锁定，急停位立即锁定；恢复后要 `arm_sequence` 变化才放开（沿用 `SafetyGate`）。云台端对底盘应答超时只告警。每帧带协议版本，不一致丢弃并计数。
5. **代码位置**：帧层（定界、长度、CRC-16，不含消息语义）放 `src/driver/protocol/board_link`；消息、两端的收发与判活、topic 放 `app/board_link`。云台节点的 `command.chassis` 由仲裁发布、底盘节点由 `board_link` 发布；`chassis.state` 在底盘节点由底盘能力发布、云台节点由 `board_link` 镜像发布；底盘节点的 `safety.stop` 由 `board_link` 发布。
6. **标准帧**：`tool/board_link/make_golden.py` 独立生成，宿主测试逐字节核对（与规则 11 同样的做法）。
7. **备选**：485 口用不上时，退回 UART7 改 921600（生成区变更，先登记）或 CAN3；协议是字节流，只改板级映射。

**Reason**：

- 带宽：115200 约 11.5 kB/s，500 Hz × 30 B 就超；1 Mbps 有 100 kB/s，2 ms 一个来回占用约三分之一。
- 可靠性：差分信号过滑环、靠近电机动力线更抗干扰；TTL 单端在高波特率下更容易误码。
- 零生成区改动：USART2/3 在生成区已配好。
- 云台发起、底盘应答：半双工不冲突，一对线就够。
- 两个节点由同一仓库构建，编解码同源，不会漂移；版本字段防止两块板刷了不配套的固件。

**Alternatives / Rejected**：

- **UART7 保持 115200**：带宽不够；否决。
- **UART7 改 921600**：带宽够（时钟 120 MHz，BRR 130，实际 923 077 bps，误差 +0.16%），但要改生成区，而且单端信号过滑环、与动力线并行，可靠性差；作为备选，不作首选。
- **CAN3**：差分、现有 `CanBus` 可用；负责人 2026-11-27 定为串口，未采用，作为备选。
- **复用 RoboLink 的帧层**：它是对上位机的外部契约（`foray_interfaces`），板间链路不应绑在上面；否决。
- **两端各自定时发、不应答**：半双工会冲突，只适合两对线；否决。

**实现与验证**：

- **L1 板间物理层（2026-12-03，`feat/board-link-phy`）**：`board.hpp` 加 `UART_LINK_A`（USART2）、`UART_LINK_B`（USART3），`port/uart.cpp` 加两路映射与 DMA 缓冲区，生成区不动；bringup 固件加 `bringup::LinkCheck`（一问一答的自检：发起端按 2 ms 的时间格发 32 字节请求、等应答 4 ms，应答端收到即回；统计字节、有效帧、回声、坏帧、丢失、序号与数据核对、往返时间）与第 6 个任务 `link`（1 ms）；探测脚本 `tool/debug/link_check_probe.py` 经调试器设角色、两板同时读数并判定。宿主测试 `bringup_link`（两个 LinkCheck 经替身 UART 对接：往返、两口、回声、丢失、坏帧重同步、数据错、角色与清零），`ctest` 116/116。
- 台架（两板不接 24 V，USART2 对 USART2，云台板发起）：收发器无 24 V 能工作；接的座子是 A 口（USART2），两端 A 对 A；**没有回声**；**1 Mbps 连续 10 min 30 万个来回零错误**，往返最长 3.18 ms；负责人拔线、A/B 反接后不复位自行恢复（期间丢失约 2 万帧，CRC 拦下 2 帧坏帧，没有数据错）。A/B 反接时收不到有效帧，线序必须 A 对 A、B 对 B。
- 发现并修复：FIFO 模式的接收 DMA 在空闲中断里停流偶尔卡死整块板，改直接模式（Decision-20261203-01）；自检代码在一轮收到两帧时越界中止（GCC 15 `-O0` 的 libstdc++ 断言），修复并让宿主 Debug 构建也开断言（Decision-20261203-02）；只清零统计时不再清掉"在等应答"的状态，免得清零后马上再发一帧和路上的应答相撞。修复后复位互发 30 次全部通过。
- 记录：[L1 台架记录](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/L1-台架记录.md)。
- **L1 收口（2026-12-03，`feat/board-link-usart2-only`）**：按负责人"只用 USART2"去掉 USART3：`board.hpp` 只留 `UART_LINK`（USART2，`UART_COUNT` 5 → 4），`port/uart.cpp` 删 USART3 的映射与 DMA 缓冲区；`LinkCheck` 改单口，帧去掉发送口与请求方口两个字段（数据 17 → 19 字节），报告不再分口；探测脚本与宿主测试相应改写（"两口"换成"没接线"）。宿主 116/116；两板重新烧录后复位互发 10 次全部通过，见 L1 台架记录 §3.1。
- **L2 板间协议（2026-12-03，`feat/board-link-protocol`；负责人照 AI 的指引实现，AI 验收）**：帧层 `src/driver/protocol/board_link`（`BoardLinkFrameParser`、`encode_board_link_frame`）；`app/board_link` 的消息与附加组（`messages`）、组轮换（`GroupRotation`）、云台端 `GimbalEnd` 与底盘端 `ChassisEnd`（不接 topic，指令与状态由调用方给）；标准帧生成器 `tool/board_link/make_golden.py`（31 条，`test/data/board_link/golden_v1.txt`）；app 白名单加 `board_link`。宿主测试 `board_link_frame`、`board_link_messages`、`board_link_ends`，`ctest` 119/119；`make_golden.py --check` 一致，31 条的 CRC 与帧长另用独立实现复核；format、arch_check、naming、black、ruff 通过，`framework`、`framework-m0plus` 构建通过；三个固件的 `.bin` 与 `6c3023f` 逐字节相同（L2 不进固件）。故意改坏 12 处（组帧 CRC 少算一字节、CRC 错时跳整帧、去掉长度上限、范围边界、去掉有限检查、检查顺序、底盘回显填错、版本不符不应答、迟到的应答结束等待、版本不符的状态算在线、轮换从头找、序号差不转回 u16）全部被测试抓到。
- **L3 两端接入与双板联调（2026-12-03，`feat/board-link-nodes`）**：云台端 `GimbalNode`、底盘端 `ChassisNode`、底盘的 `chassis::Status`，底盘节点加安全门（Decision-20261203-04）；台架上 10 min 零错误、注入逐字段一致、断线 50 ms 内锁住且要 arm 变化才放开、复位任一块板能恢复，见 [L3 台架记录](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/L3-台架记录.md)。台架上发现并修复复位底盘板时 UART 上溢出导致 `boot_init()` 失败（Decision-20261203-05）。第 4 条的断线阈值 50 ms、云台 20 ms 判离线、应答超时 4 ms 按台架结果不改（往返最长 3.59 ms）。

**待办**：

- L1 余项：上车后经滑环、电机全速运行时复测（有实物再做）。USART3 不用、不测，终端电阻与失效保护不核对，滑环只需一对信号线（均为负责人 2026-12-03 所定）。
- L3（台架部分已完成，见实现与验证）：上车后遥控开车，拔线刹停并锁定。
- L3a（已完成）：`command.chassis` 与 `chassis.state` 的字段、仲裁的底盘输入见 Decision-20261203-03。
- L2（已完成，见实现与验证）：协议 v1 已审定（2026-12-03，见上面第 3 条与 [L2 协议说明](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/L2-协议说明.md) §6）：底盘模式 DISABLED/FOLLOW/SPIN/FREE；指令用云台系、反馈用底盘系；状态帧带四个裁判附加组，图传（键鼠）接在云台板、不过链路；指令帧现在就留附加组（HUD，R3 定内容）；底盘断线 50 ms 锁住、云台 20 ms 判离线、应答超时 4 ms，L3 台架再定。断线时底盘停发 `safety.stop`、由安全门超时锁住并在恢复时重取基线（云台复位后 arm_sequence 从 0 重数，见协议说明 §4）。两端的收发类提前到 L2 做（不接 topic），L3 只接 topic、组合根与台架。实现由负责人照 AI 的指引写，AI 验收。

**回退**：本条只登记方案。

---

## Decision-20261203-01（UART 接收 DMA 改用直接模式：port 初始化时覆盖 CubeMX 的 FIFO 设置，Accepted）

- **Date**：2026-12-03
- **Status**：**Accepted**（L1 台架上发现并验证）
- **影响范围**：`platform/st/dm_mc02/port/uart.cpp`；不改生成区。端口表里的全部 UART 都生效：USART1（底盘节点的电流计）、USART2（板间链路；当时端口表里还有 USART3，已随"只用 USART2"去掉）原来是 FIFO 模式，UART5（SBUS）、USART10 本来就是直接模式，不变。

**Context**：

- L1 两板经 USART2 以 1 Mbps 一问一答时，约五分之一的上电后整块板卡死：`ICSR.VECTACTIVE` 为 54（USART2 中断），PC 停在 `HAL_DMA_Abort` 等流的 EN 清零的循环里，接收流 `DMA1_Stream1` 的 CR 里 EN 仍为 1、中断使能全已清掉。
- 来由：接收用 ReceiveToIdle + 普通模式 DMA，空闲事件时 HAL 在 UART 中断里清 `DMAR`、调用阻塞的 `HAL_DMA_Abort` 停流。CubeMX 给 USART1/2/3 的接收 DMA 开了 FIFO（阈值满）；FIFO 模式下停流偶尔等不到 EN 清零。`HAL_DMA_Abort` 的超时靠 `HAL_GetTick`，而 HAL 节拍（TIM1，优先级 15）抢不了 UART 中断（优先级 5），超时永不触发，板子就卡死在中断里。

**Decision**：

1. `port::init_uart()` 在开始接收前，把端口表里各 UART 的接收 DMA 改成直接模式（`FIFOMode = DMA_FIFOMODE_DISABLE`，再 `HAL_DMA_Init`）；已是直接模式的不动。
2. 生成区不改。以后重新生成 CubeMX 时顺手把这几路接收 DMA 的 FIFO 关掉（`.ioc` 的 `Dma.USARTx_RX.*.FIFOMode`），届时 port 里的覆盖自然不起作用，可删可留。

**Reason**：

- 直接模式下每个字节立刻写进内存，停流不用等 FIFO 排空；ReceiveToIdle 读到的长度与内存里的数据也始终一致（FIFO 模式下 NDTR 计的是外设侧，数据可能还在 FIFO 里）。
- 验证：改前复位后互发，5 次里卡死 1 次（另有一次是改前的第一次长测里卡死）；改后反复复位互发 100 次没有再卡在中断里，连续 10 min 30 万个来回零错误，A/B 反接时应答端 5920 次 UART 错误事件后都恢复了接收（记录见 [L1 台架记录](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/L1-台架记录.md) §4.1）。

**Alternatives / Rejected**：

- **改 `.ioc` 重新生成**：生成区变更要能复现、单独登记，L1 不为这一处重新生成；留到下次重新生成时一起做（见 Decision 第 2 点）。
- **接收改循环 DMA**：空闲事件时 HAL 不再停流，中断里没有阻塞，是更彻底的做法；但要改 port 的接收逻辑（按位置取数、处理回绕），且循环模式同样要求直接模式；留作后续。
- **只改 USART2/3**：USART1 的配置与它们相同，同样会卡；否决。

**待办**：USART1 改直接模式后，底盘节点的电流计还没上板复测（有实物再做）。只关了接收流的 FIFO，DMA 照用：台架上读寄存器，USART1、USART2 的接收流都在运行（EN=1、USART 的 `DMAR`=1）、FCR 为直接模式，发送流仍是 FIFO 模式；裁判系统的 USART10 与 SBUS 的 UART5 一直是直接模式。

**回退**：删掉 `use_direct_receive` 的调用。

---

## Decision-20261203-02（宿主 Debug 构建定义 `_GLIBCXX_ASSERTIONS`，与固件的 GCC 15 `-O0` 一致，Accepted）

- **Date**：2026-12-03
- **Status**：**Accepted**（L1 台架上发现）
- **影响范围**：`cmake/toolchains/host.cmake`：用它的 `host-tests`、`host-sim`、`framework` 三个 preset（都是 Debug）给 C++ 加 `-D_GLIBCXX_ASSERTIONS`。固件构建不变。已有的宿主构建目录要 `cmake --preset <名> --fresh` 才会带上（编译选项在缓存里）。

**Context**：

- L1 台架上，应答端的 `link` 任务偶尔停住、更低优先级的 `io` 任务跟着饿死，PC 采样多数落在 `_exit`。原因是 `LinkCheck::receive()` 用 `&buffer[start]` 取地址，一轮收到两帧（正好 64 字节）时 `start` 等于 64；固件的 `arm-debug` 用 GCC 15、`-O0` 编译，GCC 15 起 libstdc++ 在不优化时默认打开断言，于是 `__glibcxx_assert_fail` → `abort` → `_exit` 原地空转。
- 宿主测试用的 GCC 13 不会默认打开断言，同样的越界在宿主上悄无声息地通过。

**Decision**：

1. 宿主工具链在 Debug 构建里定义 `_GLIBCXX_ASSERTIONS`（`string(APPEND CMAKE_CXX_FLAGS_DEBUG_INIT ...)`），让宿主测试与固件的调试构建在越界这类问题上表现一致。libc++ 不认这个宏，Clang + libc++ 不受影响。
2. LinkCheck 的修复（`data()` 加偏移；只清零时不动收发状态）随 L1 提交，宿主测试加"一轮收到两帧""只清零时在等的应答照收"两项。

**Reason**：

- 验证：开断言的宿主构建里，新测试在修复前的代码上中止（`std::array::operator[]` 的 `__n < this->size()`），修复后通过；其余 115 项开断言后照常通过（`ctest` 116/116）；`framework` 构建通过。
- 修复后两板复位互发 30 次全部通过（之前 70 次里有 6–7 次停住）。

**Alternatives / Rejected**：

- **只修代码、不改构建**：宿主测试照样抓不到下一处同类越界；否决。
- **宿主测试开 AddressSanitizer**：能抓到更多问题，但改动面大、要逐项排查现有测试，留作后续。

**待办**：固件里 `abort`/`_exit` 现在只会原地空转，要靠"任务每秒 0 轮"和 PC 采样才看得出来；以后让它进 `Error_Handler`（或 `bkpt`），探测脚本的"停在故障处理函数里"就能直接报出来。

**回退**：删掉 `host.cmake` 里那一行，重新配置。

---

## Decision-20261203-03（底盘指令 topic 与仲裁的底盘输入：`command.chassis`、`chassis.state`，Accepted）

- **Date**：2026-12-03
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：负责人 2026-12-03 让 AI 直接写 L3a；字段与仲裁的做法待负责人审阅，摇杆满量程、小陀螺转速与 SPIN/FREE 的绑定上车（S2）再定
- **影响范围**：`app/topics`（新增 `command.chassis` 与 `chassis.state`，`gimbal.state` 加 yaw 关节角速度与有效位）；`app/command` 的 `Arbiter`（`Function` 加 `SPIN`、`FREE`，`FUNCTION_COUNT` 3 → 5；`Parameters` 在 `manual` 之后加 `chassis`——**破坏性接口变更**，按位置初始化的 profile 要跟着改）；`app/gimbal` 填两个新字段；云台节点的 profile。板间协议 v1 不变。
- **设计说明**：Decision-20261202-02 第 5 条；[L2 协议说明](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/L2-协议说明.md) §3.1、§3.2

**Context**：

- L3 要把板间链路接上 topic：云台节点由仲裁发布 `command.chassis`、底盘节点由 `board_link` 发布；`chassis.state` 在底盘节点由底盘能力发布、云台节点由 `board_link` 镜像发布（1202-02 第 5 条）。同一个 topic 在两个节点上的类型与含义必须一样。
- 指令帧带 θ、θ̇（云台相对底盘的 yaw 关节角与角速度）：底盘要用 θ 把云台系的速度转到底盘系。θ 只在云台节点有（`gimbal.state.yaw_joint_rad`），没有角速度、也不知道关节读数可不可信。
- 遥控只设了三个开关（总开关、三档、弹性），两根摇杆：右摇杆已经给了手动瞄准。

**Decision**：

1. **`command.chassis`**（`app/topics/command.hpp`，与 `command.gimbal` 同一个头）：`mode`（DISABLED/FOLLOW/SPIN/FREE，取值与协议 v1 的 mode 相同）、`vx`、`vy`（m/s，云台系）、`wz`（rad/s）、`yaw_joint_rad`（θ，回绕到 (−π, π]）、`yaw_joint_rate`（θ̇）、`timestamp_us`。θ 放在指令里：云台系的速度离开这个角就没有意义，两个节点上的同一条消息自洽，L3 的云台端只要订阅 `safety.stop` 与 `command.chassis`。
2. **`chassis.state`**（`app/topics/chassis.hpp`）：`phase`（DISABLED/ALIGN/RUN，即协议的 state）、安全门锁住、裁判系统在线、电流计在线、功率受限中（协议 flags 的四位拆成 `bool`）、`joint_fault`（位序同协议）、`vx`、`vy`、`wz`（底盘系实测）、`timestamp_us`。L3a 只定义，L3 才有发布者。
3. **`gimbal.state`** 加 `yaw_joint_rate`（关节反馈的角速度）与 `yaw_joint_valid`（关节在线、有过有效反馈、位置是绝对的）。
4. **仲裁发布 `command.chassis`**，与 `command.gimbal` 同一轮：
   - 功能加 `SPIN`（小陀螺）与 `FREE`（不跟随），绑定方式与已有功能相同；没在运行 → DISABLED；运行中 SPIN 优先，其次 FREE，都不成立是 FOLLOW。
   - 速度：参数 `ChassisDrive` 给前后、左右两根摇杆与带符号的满量程；合速度超过 `maximum_speed` 时等比例缩（不按轴各自钳位，方向不变）。wz：SPIN 用参数 `spin_rate`，FOLLOW 与 FREE 为 0（遥控没有空出的摇杆，键鼠接入后再给 FREE 的转向）。
   - **θ 不可信时发 DISABLED**：没收到过 `gimbal.state` 或 `yaw_joint_valid` 为假。不知道云台朝哪，就不知道“前”是哪个方向。
   - **PC 直控（`PC_DIRECT`）时发 DISABLED**：它只给云台台架调试用。
5. 云台节点的 profile：左摇杆管速度，台架值（满量程与上限 1.5 m/s、小陀螺 4 rad/s）；SPIN、FREE 暂不绑定（操作者布局由负责人定），所以运行时只有 FOLLOW。

**Reason**：

- θ 和速度来自同一轮，L3 不用在云台端再对齐两个 topic；仲裁本来就订阅 `gimbal.state`（接管范围）。
- 不可信的 θ 会让底盘朝错误的方向走，停下更安全，也看得出来（报告里有 `chassis_mode` 与 `yaw_joint_valid`）。

**Alternatives / Rejected**：

- **θ 不进 `command.chassis`，L3 的云台端直接读 `gimbal.state`**：θ 新一个周期（1 ms），但底盘节点上没有 `gimbal.state`，要么再加一个 topic，要么同一类型的字段在两个节点上含义不同；否决（θ̇ 足够把这 1 ms 外推掉）。
- **合速度按轴各自钳位**：斜着推满会偏向 45°；否决。
- **模式用一个三档开关直接选**：只有三档开关空着中档、下档，而它的上档是自瞄；绑定机制已经能表达，以后键鼠用 TOGGLE；否决。

**实现与验证**（2026-12-03，`feat/command-chassis`）：

- 宿主测试：仲裁加 5 个场景（`chassis_drive`、`chassis_modes`、`chassis_clamp`、`chassis_disabled`、`chassis_pc_direct`）与参数检查，`gimbal_state` 核对 yaw 关节角速度与有效位（电机回第一帧反馈之前不可信）；`topics::ALL` 21 → 23。`ctest` 124/124，format、arch_check、naming 通过。
- 故意改坏 9 处全被抓到：合速度按轴钳位、不看有效位、PC 直控时底盘照走、FREE 优先于 SPIN、θ 不回绕、不在运行时照给速度、参数不查小陀螺转速、云台不填关节角速度、有效位不看在线。
- 固件：云台节点 Debug 构建 text +2264 B、data +152 B（两个 topic 实例），bss 不变；bringup 与底盘节点的 `.bin` 与改动前逐字节相同。

**待办**：

- 大小 yaw：现在 θ 只是小 yaw 的关节角（台架只有小 yaw）。大 yaw 加进来后 θ = 大 yaw + 小 yaw，由云台能力在 `gimbal.state` 里给，仲裁不变。
- SPIN、FREE 的绑定，摇杆满量程与小陀螺转速：上车（S2）时负责人定（负责人 2026-12-03：绑定后期再做）。
- 负责人 2026-12-03：云台节点现在用 PC 直控，是为了让视觉的同学直接调小云台，L3 不动它；L3 台架联调靠调试器注入指令，上车开车前改回遥控。

**回退**：回退本分支的提交；协议与 L2 代码不受影响。

---

## Decision-20261203-04（板间链路 L3：两端接 topic、底盘节点加安全门，Accepted）

- **Date**：2026-12-03
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：负责人 2026-12-03 让 AI 开始 L3；台架验收已做，见实现与验证；设计待负责人审阅
- **影响范围**：`app/board_link` 加 `GimbalNode`、`ChassisNode`（接 topic 的两端，内部各用 L2 的 `GimbalEnd`、`ChassisEnd`）；`app/chassis` 加 `Status`（发布 `chassis.state`）；两个节点的 profile、组合根与任务表；**底盘节点加 `SafetyGate`，管 8 个关节**；`tool/debug/board_link_probe.py`。协议 v1 与 L2 的类不变。
- **设计说明**：Decision-20261202-02 第 4、5 条，[L2 协议说明](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/L2-协议说明.md) §3、§4

**Decision**：

1. **云台端 `GimbalNode`**（云台节点，1 ms 任务）：
   - 指令由 `safety.stop` 与 `command.chassis` 组成。`safety.stop` 没收到过或超过 `input_timeout_us` 没更新 → stop=1；`command.chassis` 同样 → DISABLED、速度为 0。arm_sequence 用最后一次收到的值（没收到过是 0）。
   - 发之前把速度、角速度、θ 钳到协议的范围（不合格的范围不该让整帧被拒、看起来像断线），钳过计数；非有限值仍交给 `set_command()` 改发急停。
   - **调试器注入**：`Injection` 块（改完字段把 `sequence` 加 1），`enable` 为 1 时用它代替上面组成的指令，**包括 stop 与 arm_sequence**——台架上要用它测“拔线后要 arm_sequence 变化才放开”。内容不合格整块拒绝、计数，沿用上一份。
   - 收到的状态帧镜像发布 `chassis.state`（时刻为收到的时刻）；附加组解码后放在报告里给调试器看，**不发布 topic**：云台上还没有用它们的能力（发射、HUD、R4 的门控），到时候按用法再定 topic。
2. **底盘端 `ChassisNode`**（底盘节点，1 ms 任务，优先级仅次于底盘控制）：
   - 每收到一帧有效指令发布一次 `command.chassis` 与 `safety.stop`（stop 位与 arm_sequence 原样转发），收不到就不发布，由安全门按超时锁住。
   - 应答的状态来自 `chassis.state`；没收到过或超过 `state_timeout_us` 没更新 → 发默认状态（DISABLED、安全门锁住、关节全按故障），云台看得出底盘能力停了。
   - 附加组由裁判系统与电流计的 topic 组成（对应见协议说明 §3.3），某组的来源收到过才放进轮换；浮点不是有限值时发 0。
3. **`chassis::Status`**（底盘能力里的一个小类，在底盘任务里、底盘之后调用）：发布最小的 `chassis.state`——phase 固定 DISABLED（状态机在 S2）、安全门锁住（任一关节被禁止）、裁判系统在线（`referee.link`）、电流计在线（50 ms 内收到过 `power.measurement`）、功率受限为假（S4）、关节故障（离线或报故障）、速度为 0（里程计在 S2）。不改 `Chassis` 类：它的参数块给 EmberProbe 用，S2 重写时再合并。（S2 起 phase 与速度取底盘的报告，见 Decision-20261204-01 第 10 条。）
4. **规则 17 的“一个发布者”指一个固件之内**：`safety.stop`、`command.chassis` 在云台节点由仲裁发布、在底盘节点由 `ChassisNode` 发布，`chassis.state` 在底盘节点由 `chassis::Status`、在云台节点由 `GimbalNode` 发布。`arch_check.py` 的文本扫描按文件看不出哪个固件装了谁（`board_link` 一个能力里有两端），所以把这几处列进 `NODE_PUBLISHERS`，其他 topic 仍要求全仓只有一处；运行时第二个 `claim_publisher()` 失败、`boot_init()` 随之失败。architecture 的规则 17 相应改写。
5. **底盘节点加安全门**（plan 的 L3 本来就有）：管 4 轮 4 舵，`stop_timeout_us` 50 ms，排在底盘之后、CAN 发送之前。**底盘单板用 EmberProbe 调电机时，要云台板连着、并且放开过安全门**（云台 PC 直控时上电 100 ms 自动放开；底盘板后复位要 arm_sequence 再变一次，台架上用注入）。

**Reason**：

- 云台端在输入超时时主动发 stop：云台任务挂了而链路任务还活着时，底盘不会一直照最后一条“放开”的指令走；比等底盘 50 ms 超时快。
- 注入覆盖 stop 与 arm_sequence 只在调试器写了 `enable` 之后才生效，上电默认关闭。

**Alternatives / Rejected**：

- **云台节点把附加组发布成 `referee.*` topic**：类型字段多、链路只带子集，填不满会让订阅方误用；没有用户之前不定；否决。
- **`chassis.state` 由 `Chassis` 类直接发布**：要在参数块与测试里多占一个 topic 发布者，S2 反正要重写；否决。
- **底盘节点保留“无安全门”的调试方式**：与 1202-02 第 4 条冲突；需要时再加一个类似 PC 直控的调试开关（先登记）。

**实现与验证**（2026-12-03，`feat/board-link-nodes`）：

- 代码：`app/board_link/gimbal_node.*`、`chassis_node.*`，`app/chassis/status.*`；两个节点的 profile 加 `board_link` 能力与参数（云台 `GimbalEnd` 2/4/20 ms、输入过期 20 ms；底盘断线 50 ms、`chassis.state` 过期 20 ms、安全门 50 ms），组合根加任务 `board_link`（1 ms；云台优先级 23、底盘 26），底盘任务加 `Status` 与安全门；`arch_check.py` 加 `NODE_PUBLISHERS`，architecture 规则 17 改写。
- 宿主测试：`board_link_nodes` 11 个场景、`chassis_status`，`ctest` 136/136；format、arch_check、naming、black、ruff 通过。故意改坏 19 处全被抓到（云台端：stop 与 `command.chassis` 不看新鲜度、不钳位、注入不覆盖 stop、不合格的注入也生效、拒绝后反复计数、过期每轮计数、镜像的标志位拆错、不认识的组号不计数；底盘端：每轮都发布 `safety.stop`、`chassis.state` 不看新鲜度、状态不钳位、没有来源也放进轮换、发射组冷却取错来源、浮点不清零、急停位不转发；`Status`：舵的故障位移错、电流计超时差一拍、只看轮的禁止）。
- 固件（Debug，与 `4c57032` 比）：云台 text +14 576 B、data +908 B、bss +3208 B；底盘 text +30 956 B、data +1300 B、bss +3216 B；bringup 的 `.bin` 逐字节相同。
- 台架（两板不接 24 V 与电机，云台 PC 直控，指令靠注入）：10 min 294 060 个来回、两端各类错误全为 0，往返最长 3.59 ms，帧率平均约 490/s（逐秒 435–502，随两板任务的相位）；注入的三组指令在底盘端逐字段一致；停住云台（当作拔线）后底盘安全门 47.6–50.8 ms 锁住、恢复后要 arm 变化才放开；停住底盘后云台 17.9–19.9 ms 判离线；复位任一块板都能恢复；版本不符时两端计数、判离线，底盘照样应答、不发布指令；两块板的链路任务与底盘 1 ms 任务不错过周期。记录：[L3 台架记录](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/L3-台架记录.md)。
- 台架上发现：复位底盘板时约 15% 停在 `Error_Handler`（对端照发时 UART 开始接收前上溢出），修复单独登记为 Decision-20261203-05、先合入 `dev`。

**待办**：

- 上车后：遥控开车，拔线刹停并锁定（plan L3 的上车项）。
- 帧率随两板 1 ms 任务的相位变化（约每 2.5 min 有一段降到 460 左右，平均约 490/s，见台架记录 §4.1）；要稳定 500 就让底盘在收帧中断里应答，或放宽时间格，先不改。
- 附加组：台架上底盘没接裁判系统与电流计，状态帧不带附加组；有实物后核对云台端解出的值。

**回退**：回退本分支的提交；两个节点回到 L3a 的样子（链路不进固件）。

---

## Decision-20261203-05（UART 开始接收前清错误标志、丢旧数据，并在临界区里启动 DMA，Accepted）

- **Date**：2026-12-03
- **Status**：**Accepted**（L3 台架上发现并验证）
- **影响范围**：`platform/st/dm_mc02/port/uart.cpp` 的 `start_receive()`（上电的 `init_uart()` 与出错后的重新接收都经它）；不改生成区，hal 契约不变。端口表里的全部 UART 都生效。

**Context**：

- L3 台架上复位底盘板，底盘板停在 `Error_Handler`：`boot_init()` 返回 false，失败的是 `hal::init()` 里的 `init_uart()`。板间链路端口（USART2）的统计是错误事件 1、重新接收失败 1，`huart2.ErrorCode` 为 0x8（上溢出），`RxState` 为 READY，接收 DMA 仍是 BUSY。
- 来由：底盘复位期间云台照常每 5 ms 发一帧（离线时的重试）。生成区的 `MX_USART2_UART_Init()` 已经打开接收器，`init_uart()` 开始 DMA 接收之前到的字节没人读，USART2 不开硬件 FIFO，第二个字节就置上溢出标志。HAL 的 `UART_Start_Receive_DMA` 先启动 DMA、再开错误中断（EIE）、最后才置 `DMAR`：带着上溢出标志开 EIE，错误中断就在后两步之间进来，HAL 看 `DMAR` 没置位，当作非 DMA 接收直接调 `HAL_UART_ErrorCallback`；这时 DMA 还在忙，port 重新开始接收失败、把端口标为不可用；中断返回后 HAL 照样置上 `DMAR`、返回成功，`start_receive()` 的核对随之失败。
- 运行中也有同样的窗口：出错后在回调里重新开始接收时，若期间又上溢出、而 UART 中断能抢占当时所在的中断，端口同样从此收不到数据。
- 以前没遇到：L1 的自检固件上电后不发，探测脚本设了角色才开始；L2 不进固件；L3 的云台节点是第一个上电就自己发、对端复位时照发的固件。云台的 SBUS 接收机、底盘的裁判系统也是一直在发的对端，同样受影响（概率随波特率与上电时序而定）。

**Decision**：

1. `start_receive()` 在调用 `HAL_UARTEx_ReceiveToIdle_DMA` 之前清掉上溢出、噪声、校验、帧错误标志，并请求丢弃接收寄存器里的数据（`UART_RXDATA_FLUSH_REQUEST`）。
2. 清标志、开始接收与关半满中断放在 `hal::os::CriticalSection` 里（BASEPRI 屏蔽框架中断，UART 与 DMA 中断都在其中）：屏蔽约 1 µs，1 Mbps 下两个字节要 20 µs，期间不会再上溢出，错误中断也进不来。上电（任务上下文、调度器启动前）和出错回调（中断里）都能用：守卫保存并恢复原来的屏蔽状态。

**Reason**：

- 开始接收之前到的数据本来就是不完整的帧，丢掉不影响任何协议（各帧层都按帧头重新同步）。
- 验证：同一台架、云台照常发帧，复位底盘板 20 次，修复前 3 次停在 `Error_Handler`；修复后复位 40 次全部正常收发（每次复位后 0.4 s 读 PC 与收指令计数）。

**Alternatives / Rejected**：

- **`init_uart()` 失败时重试**：只救上电，运行中重新接收的窗口还在；否决。
- **改 `.ioc` 打开 USART 的硬件 FIFO**：生成区变更，只把窗口从 2 个字节放宽到 9 个字节，不消除；否决。
- **接收改循环 DMA**：空闲事件时不停流，出错后也要重开接收，同样要这一步；留作后续（见 Decision-20261203-01）。

**回退**：回退本提交。

---

## Decision-20261204-01（S2 宿主部分：底盘整车速度模式与状态机、录制、`chassis.state` 带阶段与实测速度、底盘节点加 IMU，Accepted）

- **Date**：2026-12-04
- **Status**：**Accepted**（负责人 2026-12-04 认可设计，见 Decision-20261204-02 第 9 条）。原记录：负责人 2026-12-03 同意按 AI 推荐的顺序做 S1、S2：S2 的宿主部分先做，标定值用占位；S1 等车装好再做；S2 上板放在 S1 之后。代码由负责人照 AI 的指引写，AI 验收。下面第 2–9 条是指引里 AI 替负责人定的取舍，负责人照着实现了，没有提出修改。S2 上板验证后改 Accepted
- **影响范围**：
  - `app/chassis`：新增 `Drive`；`Chassis` 加整车模式、录制与轮速里程计；`Status::Config` 加底盘报告的指针。
  - **破坏性接口变更**：`Chassis::Parameters` 末尾加 `drive`、`vehicle`，按位置初始化的 profile 已跟着改；`Chassis::Report` 加 `phase`、`odometry`、`vehicle`，字段顺序变了。
  - `app_chassis` 链接 `lib_kinematics`。
  - 底盘节点的 profile：加 `imu` 能力，`CHASSIS` 加整车参数，加 `HEATER`、`IMU`。
  - 底盘节点的组合根：录制缓冲、IMU 任务。
  - 其他：`app/topics/imu.hpp` 的注释；`tool/debug/board_link_probe.py` 的任务名单。
  - 本条取代 Decision-20261203-04 第 3 条里"phase 固定 DISABLED、速度为 0"的说法。
- **设计说明**：Decision-20261202-01；[设计说明](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/README.md) §2、§2.1

**Context**：

- S2 是 plan 里的"速度闭环与状态机"。车还没装好：方向、舵零位、轮径和模块坐标都还不知道。
- 指令 `command.chassis`（L3a）给的是云台系的速度，外加 θ、θ̇；底盘节点已经有安全门（L3）。

**Decision**：

1. **结构**：分成 `chassis::Drive` 和 `Chassis` 的整车模式两层。
   - `chassis::Drive` 只做计算。它对云台系的指令依次做：
     - 平移按合速度等比钳位；
     - 算 wz 并钳位：FOLLOW 时 wz = kp·θ + kd·θ̇，SPIN、FREE 时用指令值；
     - 加速度斜坡；
     - 按 θ 转到车体系，θ 按 θ̇ 外推，最多推 10 ms；
     - `Swerve` 逆解，得到轮角速度。
     - 另外还算轮速里程计。
   - `Chassis` 的整车模式：
     - 状态机 DISABLED → ALIGN → RUN；ALIGN 期间舵对位、轮力矩为 0。
     - 舵：角度环只看回绕后的误差，加上舵速前馈，再进速度环。
     - 轮：速度环。
2. **斜坡加在云台系**，再转到车体系。
3. **逆解的"当前舵角"**用上一拍的舵目标；进 ALIGN 时用实测值初始化。
4. **舵速前馈** = 系数 × 回绕后的目标差 / dt。一拍的目标差超过"最大舵速 × dt"时当作跳变，前馈给 0。
5. **RUN 时轮速目标乘 max(0, cos 舵误差)**。
6. **停**：出现下面任何一种情况，整车进 DISABLED，撤销全部出力（滑行，不主动刹车）：
   - 30 ms 收不到 `command.chassis`；
   - 指令模式是 DISABLED；
   - 任一关节被安全门禁止、离线、反馈无效、报故障或不可用；
   - 使能、下发或 `Drive` 失败。

   条件消失后自动重新 ALIGN。原因写在 `report_.vehicle.reason`；从 ALIGN 或 RUN 掉下来的原因写在 `stop_reason`，保留到下次进 ALIGN。
7. **手动与总开关**：
   - 逐关节手动模式（调试器写 `command_`）优先，整车模式让路。
   - 参数 `vehicle.enabled` 是整车模式的总开关，profile 默认 0；S1 标定完、S2 上板时再开。
8. **其余取舍**：
   - FOLLOW 只把车头对正云台（θ → 0）；
   - 整车模式下，舵的力矩上限不受功率钳位 `Limit` 管；
   - 平移加自转超过单轮上限时，沿用逆解的等比缩放，"先保谁"留给 S4、S5；
   - 车体系原点取四个舵轴的几何中心。
9. **录制**：每条 148 B（时刻、阶段、交给逆解的车体系速度，以及 8 个关节的目标、位置、速度、力矩）；1024 条放在 AXI SRAM（`.axi_bss`）；可以隔几拍录一条。
10. **`chassis.state`**：
    - phase 取底盘的报告，手动模式发 DISABLED；
    - vx、vy 用轮速里程计；
    - wz 在 IMU 有效、不在 SETTLING、20 ms 内收到过时用 IMU，否则用里程计。
11. **底盘节点加 IMU**：
    - 任务加在任务表末尾，前四个任务的序号不变，优先级 28；
    - 安装方向先用恒等映射占位，按 S1 记下的板子朝向改；
    - 加热与零偏参数照云台；NVS 用同一个 Flash 扇区。底盘板上还没有零偏记录，上电走快窗口。

**Reason**：

- **斜坡在云台系**：在同一个车体模型上用 Python 仿真，加速度 1 m/s²、小陀螺 4 rad/s 加平移 0.5 m/s。斜坡放在车体系时，1 s 只走 0.25 m、方向偏 70°；放在云台系是 0.52 m、偏 5°。
- **参考用上一拍目标**：零速保持时，如果用实测值，舵没有回复力，前馈还会变成正反馈。仿真里给舵加 0.5 N·m 扰动 0.1 s：用实测值时停在偏 0.14 rad 处，用上一拍目标时回到 0.016 rad 以内。
- **舵速前馈**：小陀螺加平移时，舵误差最大值从 0.26 rad 降到 0.09 rad。
- **链路断了由能力先停**：30 ms 比安全门的 50 ms 快，而且不依赖安全门。选滑行而不是主动刹车，和安全门"急停 = 不出力"一致。
- **总开关默认关**：S2 合入后到 S1 做完之前，没标定的车不会因为误开遥控而动起来。

**Alternatives / Rejected**：

- **斜坡放在车体系**、**逆解参考用实测舵角**：见 Reason；否决。
- **链路断了主动刹车（轮速目标 0）**：要改安全门的语义，不在 S2 做。
- **单个关节出问题时降级运行**：S2 先不做。
- **FOLLOW 就近对齐四个方向**：先做简单的。
- **录制 2048 条**：要 296 KB，RAM_D1 放不下；否决。

**实现与验证**：2026-12-04 完成，提交在 `feat/chassis-capture` 与 `feat/chassis-velocity`，共 5 个。负责人照 AI 的指引实现，AI 验收。

- **代码**：
  - `app/chassis/drive.*`；`app/chassis/chassis.*`（录制、整车模式、里程计）；`app/chassis/status.*`；
  - 底盘节点的 profile 与组合根；
  - 车体仿真 `test/host/unit/chassis/vehicle_sim.hpp`：四个舵轮、线性轮胎、刚体三自由度，10 个子步/ms。
- **宿主测试**：
  - 新增 `chassis_drive`（18 组）与 `chassis_vehicle_*`（19 个场景：直行、横移、云台系、小陀螺、小陀螺平移、跟随、停车、再起步、保持、超时、DISABLED、没有指令、总开关关着、安全门、关节故障、多圈舵角、手动、录制、调参被拒）；
  - `chassis` 加录制用例；`chassis_status` 加阶段、里程计与 IMU 的回退；
  - `ctest` 从 136 个到 156 个，全部通过；format、arch_check、naming 通过；
  - 5 个提交逐个从零构建：宿主零告警，每一步的测试都全过。
  - 场景门限取自同一车体模型的 Python 仿真。
- **故意改坏 15 处，全被抓到**：
  - 转换用 R(−θ)；
  - 斜坡放在车体系；
  - FOLLOW 取反；
  - 外推不限时长；
  - 舵参考用实测；
  - 舵误差不回绕；
  - 前馈为 0；
  - ALIGN 时轮出力；
  - 超时判断 `>=` 写成 `>`；
  - 不查安全门禁止；
  - 停下后回 ALIGN；
  - 去掉 cos；
  - 录制跳拍差一；
  - SETTLING 也用 IMU；
  - `Drive` 失败时改了斜坡。
- **固件**（Debug，与 `8f749a7` 比）：
  - 底盘 FLASH 236 740 → 333 204 B；
  - RAM_D1 21 728 → 179 488 B（录制 151 552 B、IMU 对象约 5.4 KB）；
  - DTCM 103 544 → 107 808 B（82.25%；IMU 任务的栈 4 KB）；
  - bringup 与云台的 `.bin` 逐字节相同。

**待办**：

- **S1**（负责人上车）：
  - 方向、舵零位、电流计通道、几何、3508 的 10 A 抽检、舵向环整定，结果写进 profile；
  - 记下底盘板的朝向，用来定 IMU 的安装方向。
- **S2 上板**（S1 之后）：
  - 先架空，再落地低速；
  - 核对 IMU 方向和任务耗时（`board_link_probe.py --watch` 列出 5 个任务）；
  - 通过后把 `vehicle.enabled` 改成 1。
- **`chassis.state` 的 wz 噪声**：现在取的是单个陀螺样本，静止时噪声约 ±0.1 rad/s。等有了订阅方（如云台的底盘转动前馈）再定滤波：取两次发布之间样本的平均，或者取 VQF 的输出。
- **整车模式真跑起来后的耗时**：要再看 `chassis` 任务的单轮耗时（台架上已经有 456 µs，大部分是被 IMU 抢占的时间）。

**验收后的修改**（2026-12-04，`fix/chassis-s2-review`，AI 应负责人要求直接改）：

- `e23e8db`：从 DISABLED 进 ALIGN 时先换算、后使能。指令换算不了时，关节不再每拍被使能一下又撤销，`enable_count` 也不涨。`stop()` 时清掉报告里的 θ、目标、指令、舵误差与轮速。新增场景 `chassis_vehicle_drive_failed`，`timeout` 场景核对清零；改回旧行为时，两处都被测试抓到。
- `7211498`：去掉只写不读的 `enabled_`；测试注释不再引用指引的附录。
- `ctest` 157/157；format、arch_check、naming 通过；bringup 与云台的 `.bin` 不变。

**台架复核**（2026-12-04，两块板不接 24 V 与电机，见 [S2 台架记录](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/S2-台架记录.md)）：

- 加 IMU 后能正常启动；IMU 进 READY（零偏来自上电快窗口）。
- 各任务不错过周期：`chassis` 单轮最长 456 µs，`imu` 每秒约 6730 轮、最长 148 µs。
- 链路 180 s 平均 485.6 帧/s、超时 0，与 L3 相当。
- 录制在板上能用。
- 整车模式的判断依次是：总开关关着 → 指令 DISABLED → 注入后关节故障（没接电机），没有"使能一下又撤销"。
- 停住云台时，`reason` 在最后一条指令之后 26.6–33.0 ms 之间变成指令超时，安全门约 49.7 ms 锁住；恢复后要 arm 变化才放开。

**回退**：回退这 5 个提交。底盘回到 L3 的逐关节手动模式，`chassis.state` 回到固定 DISABLED。

---

## Decision-20261204-02（负责人方向对齐：通用中间件定位、OS 抽象与调度器进框架、硬件契约改回自由函数、参数服务、按厂商的板级适配、底盘构型族、流程减负；15 条 Proposed 的裁决，Accepted）

- **Date**：2026-12-04
- **Status**：**Accepted**（负责人 2026-12-04 逐项填写方向对齐确认表，共两轮）。第 2–6 条是已定的方向，按 plan.md 阶段 G 实施；每一步开始前登记接口细节。第 3 条中"链接期绑定、没有虚函数""不做虚接口""新的 OS 契约也按这种写法写"于 2026-12-04 被 Decision-20261204-04 取代：硬件契约改为虚接口，OS 契约不用虚接口（该条第 6 点）
- **影响范围**：
  - 本次只改文档：
    - 本条与 15 条 Proposed 的状态；
    - plan.md 改写（旧内容存档到 `docs/ai/archive/`）；
    - AGENTS.md、tree.md、README.md、`docs/ai/architecture.md` §0、`docs/ai/README.md` 去掉进度描述。
  - 之后的代码改动见第 2–6、9 条。
- **证据**：[方向对齐记录](docs/ai/decisions/2026-12-04-负责人方向对齐/README.md)（问题、负责人的答案、AI 的评估）

**Context**：

- 2026-10-27 起的重建大部分由 AI 按负责人的骨架答复与授权推进（"全部按照你认为的最优的方式就行"，见 Decision-20261101-01），负责人参与很少；到 12-04 有 15 条 Proposed 决策没有审过。
- 负责人的目标是一套类似 XRobot 的电控中间件：换芯片时尽量不改上层业务与组件，业务好迭代维护，新人和 AI 都容易上手。
- 12-04 AI 做了工程评估，把需要负责人确认的设计整理成确认表：
  - 第一轮：骨架答复 15 条、AI 替负责人定的设计 10 条、15 条 Proposed、9 个方向问题、6 个开放问题；
  - 第二轮：负责人第一轮拿不准的项，由 AI 解释后归成 6 题再答。

**Decision**：

1. **框架定位**（Q9）：`src/`、`platform/`、`cmake/` 做成通用电控中间件，与产品同仓开发，给其他项目复用。拆仓仍等第一个外部项目（阶段 E 不变）。
2. **OS 抽象与调度器进框架**（第一部分第 8 条修改、第 9 条、A-06 修改、Q1 选 C、R5 选否）：
   - 框架提供完整的 OS 契约：线程、互斥、信号、队列、定时器，加上现有的时基与临界区；FreeRTOS 与裸机各一份实现。
   - 任务运行器从 `app/common` 移进框架，任务表的写法不变。
   - **能力仍只有 `init`/`step`、零 RTOS，不自己建线程。** OS 契约只给框架内部（调度器、中间件服务）和登记过的模块用；CI 禁止能力使用线程、互斥、队列契约。
   - 裸机上由框架的主循环按任务表调度。
   - 取代 Decision-20261027-01 第 8 点的"线程归组合根、运行器在 `app/common`"。第 9 点"用 FreeRTOS 原生 API、不经 CMSIS-RTOS2"保留，只是原生 API 的位置从任务层移到框架的 FreeRTOS 实现。
3. **硬件契约改回"自由函数 + 不透明句柄"**（第一部分第 5 条、A-01、Q2、R1）：
   - 例如 `hal::can::send(board::CAN_1, frame)`，这是负责人 10-27 的原始答复。
   - 句柄仍然不透明，驱动拿不到内部编号；链接期绑定、没有虚函数，这两点不变。
   - 同一块板上不会用两种实现驱动同一类外设，所以不做虚接口。
   - 取代 Decision-20261101-01 的"句柄类"写法。新的 OS 契约也按这种写法写。
4. **参数**（第一部分第 11 条、Q7、A-07、R2、R3）：
   - (a) `params.hpp` 改成具名字段写法：constexpr 函数里逐个字段赋值，不再按位置初始化。
   - (b) 之后做中间件的参数与录制服务：
     - 按名字登记参数，建在 `hal::Nvs` 上存 Flash，经通信口读写；
     - 不接调试器也能调参，调好的参数掉电保存；
     - 各能力里的调参（`Tuning`）与录制（`Capture`）结构由它取代；
     - EmberProbe 留给台架用。
   - 通信口用 RoboLink 还是调试串口，到实施前再定。
   - 能力的 Config 仍分"依赖 + Parameters"两部分。
5. **板级适配按厂商共用**（Q5 选 C、A-08、R4）：
   - `platform/st/` 下放通用的 STM32 外设实现，每块板只给映射表；`board.hpp` 与映射表从 CubeMX 的 `.ioc` 生成。
   - 以下机制不变：`board.hpp` 只给组合根与 port 看；可选的硬件能力用编译期常量声明。
   - 用 F407 C 板验收，要求 `app/` 零改动。
6. **底盘按构型族**（Q4、R6、P-06）：
   - 对外统一用 `command.chassis` / `chassis.state`。
   - 轮式（舵轮、全向、麦轮）一个能力，运动学作为策略；腿式（并联腿、连杆腿）另一个能力。
   - 算法放 `src/lib` 共用：轮式与腿部运动学、VMC、LQR。安全门、功率预算、参数服务放在能力之外。
   - 现在的 4 轮 + 4 舵是轮式族的第一个成员。第二种轮式底盘出现时再抽通用能力；腿式等立项再做。
7. **流程减负**（Q8 选 B）：
   - 决策只记影响架构的：分层与依赖规则、契约与接口、生成区、工具链与 HAL/RTOS 版本、产品线划分、负责人定的方向。
   - 缺陷修复、参数取值、上板记录写在提交信息、plan.md 和 `docs/ai/decisions/` 下的记录里。
   - 状态与进度只写在 plan.md，其他文档不写"现阶段"。plan.md 只留当前和后续的阶段，已完成的部分存档。
   - 新增能力的脚手架脚本放在阶段 G 里做。
8. **顺序**（负责人 2026-12-04）：
   - 实车还要两周以上，现有功能没有车推进不了，所以**先做框架优化**，即 plan.md 阶段 G：G1 清理 → G2 硬件契约改写法 → G3 OS 抽象与调度器 → G4 参数与录制服务 → G5 按厂商的板级适配。
   - 车到后先上车（S1、S2 与两节点联调），框架工作让路。
   - 阶段 G 每一步合入 `dev` 之前，都要在两块板上做台架回归，保证 `dev` 随时能上车。
9. **15 条 Proposed 决策的裁决**：
   - **改为 Accepted（14 条）**：Decision-20261105-01、-20261105-03、-20261106-01、-20261126-02、-20261126-04、-20261127-01、-20261128-01、-20261128-02、-20261128-03、-20261128-04、-20261202-01、-20261203-03、-20261203-04、-20261204-01。
     - 负责人认可的是设计；各条里写的上板验证照旧待做。
     - Decision-20261105-01 附一条修改：实车有了小 yaw、小 pitch 之后换 LQR + ESO，云台扩到大 yaw + 小 yaw + 小 pitch。
   - **改为 Rejected（1 条）**：Decision-20261126-03（电机台架）。
     - 负责人在 Decision-20261128-01 已认可台架从固件退役、由底盘的逐关节手动模式接管；本条否决把 `app/motor_bench` 留作宿主回归，代码与测试删除。
     - 台架上得到的结论仍然有效：方向、整定值、力矩上限（Decision-20261127-01）。
10. **其余设计不变**（负责人认可）：
    - 能力与组织：按能力划分；Config 注入；profile = 兵种 × 角色 × 板，步兵分云台、底盘两个节点。
    - topic 机制：最新值、单发布者、64 字节、4 个等待槽，清单在 `app/topics`。
    - 目录与启动：厂商 / 板两级目录；utils 与 middleware 的归类；生成区只调 `boot_*`。
    - 推进顺序与验收：先框架后能力；F407 在 DM-MC02 之后；验收方式不变。
    - 电机与链路：电机架构（Joint、CanBus、D2/D3、D7 安全门）；RoboLink 一处编解码；`hal::Nvs`。
    - topic 的 64 字节上限需要时再定（控制快照已用到 60 字节）。

**Reason**：

- 评估的结论：分层、契约与 CI 检查是扎实的，值得原地优化。与"XRobot 类似物"的差距在四处：OS 抽象、按厂商的板级适配、中间件服务（参数、录制），以及能力的通用性。
- 第 2 条的"能力不自己建线程"，是"完整的 OS 抽象"与"兼容裸机"能同时成立的前提：裸机上没有真正的线程。
- 第 3 条：两种写法的能力与性能相同，选自由函数有两点理由：
  - 它与 STM32 HAL 的调用习惯一致，新成员更熟悉；
  - 它是负责人原来的答复。
  - 代价是一次机械改写：约 100 个文件，其中一半是测试，不改行为。
- 第 8 条：阶段 G 的各步都不依赖实车；每步都做台架回归，车到时 `dev` 可以直接上车。

**Alternatives / Rejected**：

- **推倒重写，或改用 XRobot/LibXR**：业务与验证记录都要重来，还会失去现有的静态检查与测试；否决（评估）。
- **能力自己建线程**（XRobot 模块的写法）：裸机上做不到；否决（R5）。
- **硬件契约改成虚接口**：同一块板不会有两种实现；否决（R1）。
- **一个"通用底盘 + 运动学策略"能力装下全部构型**：腿式的平衡、腿长控制、起立与跳跃状态机装不下；否决（R6）。
- **先上车，再改框架**：车两周以后才到；负责人改为先做框架（第 8 条）。

**回退**：本条只改文档，回退本提交即可。之后各步的代码改动，按各自的提交回退。

---

## Decision-20261204-03（G2：硬件契约改为"命名空间 + 自由函数 + 不透明句柄"，Accepted）

- **Date**：2026-12-04
- **Status**：Accepted（负责人 2026-12-04 过目后认可）。第 1–4 条（自由函数 + 不透明句柄的写法、UART 与 USB CDC 靠实参相关查找同形）于 2026-12-04 被 Decision-20261204-04 取代：硬件契约改为虚接口（阶段 G2b）；第 5 条列为不变的内容继续有效
- **Source**：Decision-20261204-02 第 3 条（负责人第二轮 R1）；Decision-20261027-01 第 5 点
- **修订**：取代 Decision-20261101-01 第 1 条的"句柄类"写法；该条第 2–8 条（可选能力、`board.hpp`、port、mock、回调）不变
- **影响范围**：
  - `src/hal` 的 7 个外设头，新增 `src/hal/handle_access.hpp`；
  - 实现：DM-MC02 的 port、`platform/mock`、`platform/host_sim`；
  - 使用方：`src/driver`、`app`、`config/assembly`、`test` 里引用句柄的文件，共约 97 个（测试 28 个）；
  - 文档与检查：`docs/ai/architecture.md` §3.1、§5.2，框架使用指南，`arch_check.py scan` 加第 19 条。

**Context**：

- 2026-11-01 AI 把负责人"自由函数 + 不透明句柄"的答复改成了句柄类（`bus_.send(frame)`），理由是编号能做成私有、与 hal/os 的写法一致、调用最短；记录里写明负责人可以改回。
- 负责人 2026-12-04 选择改回（R1：同一块板不会用两种实现，不需要虚接口，但写法改成自由函数 + 句柄）。
- 两种写法的能力与运行开销相同，差别只在调用形式。这次只改写法，不改任何外设的语义。

**Decision**：

1. **每类外设一个命名空间** `hal::<外设>`，里面放三样东西：
   - 句柄类型；
   - 结果、帧、统计等类型与常量；
   - 以句柄为第一个参数的自由函数。

   | 外设 | 命名空间 | 句柄 | 自由函数 |
   |---|---|---|---|
   | GPIO | `hal::gpio` | `Pin` | `read`、`write`、`toggle`、`set_interrupt` |
   | PWM | `hal::pwm` | `Channel` | `is_ready`、`set`、`off` |
   | CAN | `hal::can` | `Bus` | `is_ready`、`claim_receiver`、`send`、`receive`、`set_receive_notification`、`statistics` |
   | SPI | `hal::spi` | `Device` | `is_ready`、`transmit`、`transfer`、`start_transmit`、`start_transfer`、`async_result` |
   | UART | `hal::uart` | `Port` | `is_ready`、`read`、`write`、`set_receive_notification`、`set_write_notification`、`statistics` |
   | USB CDC | `hal::usb_cdc` | `Port` | `is_ready`、`is_connected`、`read`、`write`、`set_receive_notification`、`set_write_notification`、`statistics` |
   | NVS | `hal::nvs` | `Region` | `size`、`write_granularity`、`read`、`write`、`erase` |

   函数名、参数、返回值、语义与注释都照搬现在的成员函数，只是把句柄挪成第一个参数：

   ```cpp
   // 现在
   const hal::Can::SendResult result = bus_.send(frame);
   // 改后
   const hal::can::SendResult result = hal::can::send(bus_, frame);
   ```

2. **类型跟着搬进命名空间**：`hal::Can::Frame` → `hal::can::Frame`，`hal::Gpio::Level` → `hal::gpio::Level`，`hal::Spi::MAX_ASYNC_LENGTH` → `hal::spi::MAX_ASYNC_LENGTH`，其余同理（`hal::<类>::<名>` → `hal::<外设>::<名>`）。常量放在各自的命名空间里，不会互相冲突。

3. **句柄不透明**：每个句柄是只含一个私有编号的小类，`constexpr explicit` 构造，可以拷贝，按值传（1 字节，放在寄存器里）：

   ```cpp
   namespace hal::can
   {
   class Bus final
   {
     public:
       constexpr explicit Bus(std::uint8_t index) noexcept : index_{index} {}

     private:
       std::uint8_t index_; // 只有 platform 能读
       friend class hal::HandleAccess;
   };

   [[nodiscard]] SendResult send(Bus bus, const Frame &frame) noexcept;
   } // namespace hal::can
   ```

   - 编号只有 platform（port、mock、host_sim）读：`hal::HandleAccess::index(handle)`，定义在 `src/hal/handle_access.hpp`。
   - 新增依赖规则 19：只有 `platform/` 下的文件可以 include `hal/handle_access.hpp`，由 `arch_check.py scan` 检查。
   - 驱动与能力照旧读不到编号，`board.hpp` 照旧给出句柄（`inline constexpr hal::can::Bus CAN_1{0U};`）。

4. **UART 与 USB CDC 同形**：两者的句柄都叫 `Port`，读写函数同名同参。以后处理字节流的模板可以写不带命名空间的 `read(port, data, capacity)`，编译器按参数类型找到 `hal::uart` 或 `hal::usb_cdc` 里的实现（实参相关查找）。这次不新增模板。

5. **不变的**：
   - `hal::Callback`、`hal::init()`；
   - `hal/os`（时基、临界区、`Signal`）：留给 G3 与 OS 抽象一起定；
   - `board.hpp` 的可见范围与能力常量；可选能力不支持时返回 `UNSUPPORTED`；
   - mock 的测试控制接口仍按编号（`mock::can::inject(0U, frame)`），只把类型名换成新的。

6. **实施**：分支 `refactor/hal-free-functions`，按外设逐个提交：gpio → pwm → nvs → can → spi → uart → usb_cdc，最后一个提交改文档与检查。每个提交都能构建、宿主测试全过。

7. **验收**：
   - 宿主测试全过，项数不变（156）；
   - 三个固件的 Debug/Release、framework、framework-m0plus 构建 0 告警；`format.py`、`naming.py`、`arch_check.py` 通过；
   - 固件对照：旧成员函数与新自由函数按名字一一对应后比较大小，差异只能来自句柄改为传值——调用处把编号读进寄存器，实现里少一次读内存。差异逐个列在提交信息里；全局对象的大小不变；
   - 两块板台架冒烟：bringup 固件探测通过；两个节点固件的链路、注入与断线复核通过（同 G1）。

**Reason**：

- 负责人的设想（10-27 答复、12-04 的 R1）。
- 与 STM32 HAL 的调用习惯一致（`HAL_CAN_AddTxMessage(&hcan1, …)`），新成员更熟悉。
- 11-01 选句柄类的主要理由（编号私有）由 `HandleAccess` 加第 19 条保留；"IDE 能列出外设能做什么"，命名空间同样能做到（输入 `hal::can::` 补全）。
- 以后可以按需把可选能力拆到单独的头（例如 SPI 异步），不支持的板不提供；这次不做。
- 代价：一次机械改写，约 97 个文件。运行开销不变。

**Alternatives / Rejected**：

- **句柄用 `enum class`**（`enum class Bus : std::uint8_t {};`）：写法最短，但任何代码都能用 `static_cast` 读写编号，挡不住。否决。
- **句柄用公开字段的结构体**：同上。否决。
- **一个模板句柄 `hal::Handle<Tag>`**：只写一份，但报错信息里是 `hal::Handle<hal::can::BusTag>`，新人看不懂。否决。
- **保留 `hal::Can` 作句柄名，只把函数挪到 `hal::can`**：改动最少，但 `Can` 与 `can` 只差大小写，容易混；实参相关查找也找不到 `hal::can` 里的函数。否决。

**回退**：回退 `refactor/hal-free-functions` 合入的提交。

---

## Decision-20261204-04（G2b：硬件契约改为虚接口：抽象类 + 平台实现类 + 对象注入，Accepted）

- **Date**：2026-12-04
- **Status**：**Accepted**（负责人 2026-12-04 过目后认可："没问题，按草案执行"）。Decision-20261204-03 与 Decision-20261204-02 第 3 条的 Status 已补记被本条部分取代；plan.md 在 G2 与 G3 之间加 G2b，G3 的"按 G2 的写法"改为本条第 6 点
- **Source**：负责人 2026-12-04（G2 合入之后）："改成虚函数会更方便开发"；看过 AI 的改动量评估后选虚函数
- **修订**：
  - 取代 Decision-20261204-03 第 1–3 条（自由函数 + 不透明句柄的写法）与第 4 条（UART、USB CDC 靠实参相关查找同形）；该条第 5 条列为"不变"的内容继续有效；
  - 取代 Decision-20261204-02 第 3 条里的"链接期绑定、没有虚函数""不做虚接口""新的 OS 契约也按这种写法写"；
  - 架构 §1.1 原则 5 的"热路径不用虚函数"加一条例外：硬件契约。
  - R1 的回答（同一块板上不会用两种实现驱动同一类外设）不变，改用虚接口不靠推翻它，理由见 Reason。
- **影响范围**：
  - 契约：`src/hal` 的 7 个外设头改为抽象类；删除 `src/hal/handle_access.hpp`；
  - 实现：DM-MC02 的 port（7 个外设）、`board.hpp`，新增实现类的声明头 `board/peripherals.hpp`；`platform/mock` 改为替身对象；`platform/host_sim`；
  - 使用方：与 G2 同一批文件——`src/driver`、`app`、`config/assembly`、`test`，约 97 个（测试 28 个）；
  - 检查与文档：`arch_check.py`（规则 19 改写，规则 1 扩到 `peripherals.hpp`，`firmware` 作业加一项 `nm` 检查）；architecture.md §1.1、§3.1、§5.2、§5.3；框架使用指南、AGENTS.md、README.md、tree.md。

**Context**：

- G2（自由函数 + 不透明句柄）当天合入。负责人看过写法之后，认为虚函数更方便开发。
- 与 G2 相比，虚接口多出这些好处：
  1. **测试替身是对象**：`mock::can::Bus bus;` 新建就是初始状态，测试之间不共享状态，不用 `reset()`，也不用按编号对照。现在 28 个测试文件里有 255 处按编号的 mock 控制调用、114 处手写句柄。
  2. **同一个驱动能接不同的实现**：板上外设、宿主替身、host_sim 的伪终端；以后的扩展芯片（如 SPI 转 CAN）和包装层（G4 的录制、故障注入）也一样，不再靠链接期只能有一份实现。
  3. **调用写法** `bus_.send(frame)`：输入 `bus_.` 就能补全。
  4. **给其他项目复用时**（Decision-20261204-02 第 1 条），对方加一种外设实现只要派生一个类，不用照着编号表写一套自由函数。
  5. UART 与 USB CDC 以后可以统一成一个字节流接口（本步不做，见第 8 点）。
- 代价：
  - 每次调用多两次读内存（虚表指针、函数指针）。工程没开 LTO，port 的函数现在本来就是跨文件调用、不内联，所以差别只有这两次读；
  - 每个外设对象 8 字节 RAM，每个实现类一张虚表。
- AI 在 GCC 15.2（xPack，`-mcpu=cortex-m7`、`--specs=nano.specs`、`-fno-rtti -fno-exceptions -fno-threadsafe-statics`、`--gc-sections`）上做了小实验，`-O0` 与 `-Os` 结果相同：
  - 抽象类用 `protected` 的非虚析构：固件里没有 `__cxa_pure_virtual`、`std::terminate`；驱动的全局对象引用外设对象，仍在 `.data`（常量初始化），没有全局构造；
  - 改成 `virtual ~Bus() = default;`：链接进 `operator delete`、`free`、`_malloc_r`、`_sbrk`，`-O0` 下还多一个全局构造（登记析构）。这是虚接口在本仓唯一要防的坑，见第 7 点。

**Decision**：

1. **每类外设一个抽象类**。命名空间与类名沿用 G2（`hal::can::Bus` 等），类型与常量留在原命名空间（`hal::can::Frame`）。函数名、参数、返回值、语义与注释照搬 G2 的自由函数，只是去掉句柄参数，改成纯虚成员函数。查询类函数是 `const`（表里加 \*）：

   | 外设 | 接口类 | 纯虚成员函数 |
   |---|---|---|
   | GPIO | `hal::gpio::Pin` | `read`\*、`write`、`toggle`、`set_interrupt` |
   | PWM | `hal::pwm::Channel` | `is_ready`\*、`set`、`off` |
   | CAN | `hal::can::Bus` | `is_ready`\*、`claim_receiver`、`send`、`receive`、`set_receive_notification`、`statistics`\* |
   | SPI | `hal::spi::Device` | `is_ready`\*、`transmit`、`transfer`、`start_transmit`、`start_transfer`、`async_result`\* |
   | UART | `hal::uart::Port` | `is_ready`\*、`read`、`write`、`set_receive_notification`、`set_write_notification`、`statistics`\* |
   | USB CDC | `hal::usb_cdc::Port` | `is_ready`\*、`is_connected`\*、`read`、`write`、`set_receive_notification`、`set_write_notification`、`statistics`\* |
   | NVS | `hal::nvs::Region` | `size`\*、`write_granularity`\*、`read`\*、`write`、`erase` |

   ```cpp
   namespace hal::can
   {
   class Bus
   {
     public:
       Bus(const Bus &) = delete;
       Bus &operator=(const Bus &) = delete;

       [[nodiscard]] virtual bool is_ready() const noexcept = 0;
       [[nodiscard]] virtual bool claim_receiver() noexcept = 0;
       [[nodiscard]] virtual SendResult send(const Frame &frame) noexcept = 0;
       [[nodiscard]] virtual ReceiveResult receive(Frame &frame) noexcept = 0;
       [[nodiscard]] virtual bool set_receive_notification(Callback callback, void *context) noexcept = 0;
       [[nodiscard]] virtual Statistics statistics() const noexcept = 0;

     protected:
       constexpr Bus() noexcept = default;
       ~Bus() = default; // 非虚析构：对象不经基类删除（没有堆）；虚析构会把 operator delete 与 malloc 链接进固件
   };
   } // namespace hal::can
   ```

   - 接口全是纯虚函数，没有默认实现。实现类漏写一个函数或签名写错时仍是抽象类，在定义对象的地方编译报错。
   - 接口不能拷贝：驱动只保存引用或指针。

2. **实现类**。实现类都是 `final`，函数都标 `override`；命名为"实现方命名空间 + 与接口同名"：
   - **port**：`port::can::Bus final : public hal::can::Bus`。
     - 只存 port 外设表的编号；收发队列、统计、通知等状态仍在 port 的表里，成员函数在 `port/<外设>.cpp` 里实现，与现在的自由函数一一对应。
     - 类的声明不含厂商类型，放在 `platform/st/dm_mc02/board/peripherals.hpp`，供 `board.hpp` 定义对象。可见范围与 `board.hpp` 相同：只给组合根与本板的 port（规则 1 的扫描扩到这个头）。
     - G5 再决定是否把状态搬进对象，以及按厂商共用的实现类怎么拿映射表。
   - **`board.hpp` 定义对象**，名字不变：

     ```cpp
     // platform/st/dm_mc02/board/board.hpp
     #include "peripherals.hpp"

     namespace board
     {
     inline port::can::Bus CAN_1{0U}; // constexpr 构造：常量初始化，放在 .data，没有全局构造
     inline port::can::Bus CAN_2{1U};
     // ……个数常量、能力常量（SPI_ASYNC 等）不变
     } // namespace board
     ```

   - **mock**：`mock::can::Bus final : public hal::can::Bus` 等。
     - 每个对象自己保存状态（队列、发送记录、统计、回调），内部加锁，仍然线程安全；新建即为现在 `reset()` 之后的状态。
     - 现在按编号的控制函数改成成员函数，名字照旧，只去掉编号参数：`bus.inject(frame)`、`bus.pop_sent(frame)`、`bus.set_ready(false)`……
     - SPI 的共用总线单独一个对象 `mock::spi::Bus`（进行中的事务、`complete()`、立即完成模式）。`mock::spi::Device` 构造时可以接一条 `mock::spi::Bus`，不接时自己占一条。
     - `mock::os`（模拟时间、`Signal`）不变，留给 G3。
   - **host_sim**：`host_sim::usb_cdc::Port`（伪终端），`app/host_sim` 与 `test/host_sim` 建一个对象注入。

3. **注入与保存**：
   - **构造注入**（驱动在构造时拿外设）：参数与成员都是引用 `hal::can::Bus &`，与现在 `DjiMotor(CanBus &bus, …)` 的写法一样。构造函数保持 `constexpr`，组合根里的全局驱动仍是常量初始化。
   - **`Config` 里的外设**：用指针（`hal::uart::Port *port`），默认 `nullptr`，`init()` 检查非空，与现在 `Config` 里的驱动指针（`device::Bmi088 *imu`）一样；`Config` 要在 `init()` 里赋值，所以不用引用。能力里在 `init()` 之前就存在的成员（如 `port_`）默认 `nullptr`。改写时逐个核对：`init()` 成功之前，`step()` 不解引用外设。
   - **引脚数组**（`actuator::PowerOutputs`）：`hal::gpio::Pin *const *outputs`；组合根写 `constexpr std::array<hal::gpio::Pin *, 3> POWER_RAILS{&board::POWER_24V_0, &board::POWER_24V_1, &board::POWER_5V};`。
   - **`estimate::BiasStore` 的存储上下文**：`void *` 里放 `hal::nvs::Region *`（现在放句柄的地址）。
   - **`device::CanBus::bus()`**：返回 `hal::can::Bus &`。

   ```cpp
   // 驱动
   class CanBus final
   {
     public:
       constexpr explicit CanBus(hal::can::Bus &bus) noexcept : bus_{bus} {}
       // ……
     private:
       hal::can::Bus &bus_;
   };
   // 调用
   const hal::can::SendResult result = bus_.send(frame);
   // 组合根（与现在相同）
   device::CanBus g_can_1{board::CAN_1};
   // 宿主测试
   mock::can::Bus bus;
   device::CanBus can{bus};
   bus.inject(0x201U, data);
   ```

4. **契约里不再有编号**：
   - 删除 `hal/handle_access.hpp` 与各句柄的 `friend`；
   - 契约注释里"编号无效"的情形删去（引用总是指向一个真实对象）。结果枚举不变，`INVALID_ARGUMENT` 仍用于其他参数；
   - port 仍按编号查表：对象只在 `board.hpp` 里建，表长有 `static_assert`，port 里的越界检查留作防御；
   - mock 不再有编号，宿主测试里"无效编号"的断言删去，逐条列在提交信息里。

5. **不变的**：
   - `hal::Callback`、`hal::init()`、`hal::os`（时基、临界区、`Signal`）；
   - `board.hpp` 的可见范围；可选能力用编译期常量声明，不支持时返回 `UNSUPPORTED`；
   - `hal::uart` 与 `hal::usb_cdc` 仍是两个独立的接口。

6. **OS 契约（G3）不用虚接口**：
   - 一个固件只有一套 OS 实现（FreeRTOS 或裸机），不会在运行期换；宿主测试用链接期的 mock 就够了；
   - OS 对象多（每个任务、每个 `Signal`、topic 的等待槽），每个都加一个虚表指针不值得；
   - 所以 G3 的线程、互斥、队列、定时器照现在 `hal::os::Signal` 的写法：具体类，由 FreeRTOS、裸机或 mock 在链接期提供实现。具体接口在 G3 开始前登记。

7. **防坑规则**：
   - **改写规则 19**（取代"只有 platform 能读句柄编号"）："硬件契约的接口类只有 `protected` 的非虚析构，派生它的类只在 `platform/`（port、mock、host_sim）"。检查方式：
     - `arch_check.py scan` 文本扫描：`src/hal` 里不出现 `virtual ~`；`platform/` 以外不出现派生 `hal::<外设>::` 接口的类。以后中间件要包装外设（如 G4 的录制），先登记例外；
     - `firmware` 作业用 `nm` 检查：固件里没有 `operator delete` 与 `__cxa_pure_virtual`，与规则 16 的回调检查放在同一步。
       - 不直接查 `malloc`：现在的 Debug 云台固件里已经有 `_malloc_r`、`_sbrk`，是 newlib 的 stdio 初始化（`findfp.o`）带进来的。
       - 这两个符号在 G2 之后构建的三个 Debug 固件与 bringup Release 固件里都没有。
   - **规则 3 的措辞**：契约头"类型只用 enum class、POD、不透明句柄"改为"enum class、POD 与抽象接口类"。

8. **本步不做**：
   - **字节流统一接口**：UART 与 USB CDC 的 `WriteResult` 取值相同，但 `MAX_WRITE_LENGTH`（256 / 512）与统计结构不同；统一要合并类型、改语义。等 G4 定参数服务走哪条通信口时再登记。
   - **port 状态搬进对象、按厂商共用的实现类**：G5。
   - **运行期按名字查找外设**：不做，外设仍由组合根注入。

9. **实施**：
   - 分支 `refactor/hal-virtual`，按外设逐个提交：gpio → pwm → nvs → can → spi → uart → usb_cdc；
   - 最后一个提交删 `handle_access.hpp`，改检查与文档；
   - 每个提交都能构建，宿主测试全过。

10. **验收**：
    - 宿主测试全过，项数不变（156）；删去的"无效编号"断言逐条列出；
    - 构建与检查：
      - 三个固件的 Debug/Release、framework、framework-m0plus、host-sim 0 告警；
      - `format.py`、`naming.py`、`arch_check.py` 通过；
      - 新规则 19 做反例自测：在 `src/hal` 里加一个虚析构，或在 `app/` 下派生一个接口，`scan` 都报错；用虚析构编出的固件 `nm` 检查报错；
    - 固件对照（基准：G2 的 `614466e`），差异逐项列在提交信息里，只允许以下几类：
      - 每个外设对象 8 B 的 `.data`（DM-MC02 共 20 个），每个实现类一张虚表；
      - 驱动与能力对象里，存外设的成员从 1 B 变为 4 B（含对齐）；
      - 代码段的变化只在调用 hal 的函数与 port 的实现里；
      - 没有 `operator delete`、`__cxa_pure_virtual`，`.init_array` 不变（没有新增全局构造）；
    - 两块板台架冒烟（同 G2）：
      - bringup 固件探测通过；
      - 两个节点固件的链路、注入与断线复核通过，链路帧率不低于 G2（488 帧/s）。

**Reason**：

- 负责人的选择（2026-12-04）。
- 好处主要在开发与复用：
  - 测试替身对象化，每个测试独立；
  - 驱动能接任何实现：替身、伪终端，以及以后的扩展芯片与包装层；
  - `bus_.` 可以补全；
  - 其他项目加一种外设实现只要派生一个类。
  - R1 说的"同一块板不会用两种实现"只排除了运行期换实现这一种用处，上面这些不受它影响。
- 运行开销可以忽略：
  - 每次调用只多两次读内存；
  - 1 kHz 控制环里，每毫秒几十次 hal 调用，在 H723 上合计远小于 1 µs。
- 风险只有一处：虚析构或纯虚函数把堆、`std::terminate` 拉进固件。实验证实，只要不写虚析构就没有；由新规则 19 的扫描与 `nm` 检查兜住。
- 选在 G3 之前做：G3 的新契约直接按定下来的写法写，不再返工。

**Alternatives / Rejected**：

- **保持 G2 的自由函数**：测试仍按编号、用全局状态，驱动只能接链接期的那一份实现。负责人改选虚接口。
- **回到 G2 之前的句柄类**（成员函数、链接期绑定）：只换回调用写法，测试替身与可替换实现的问题都不解决。否决。
- **模板注入**（`CanBus<Bus>`、CRTP）：零开销，但驱动与能力全部变成模板，代码搬进头文件，报错难读，新人不易上手。否决。
- **C 风格函数表**（句柄 + ops 结构体，Zephyr 的写法）：效果与虚函数相同，但表与 `context` 要手写，类型检查弱。否决。
- **抽象类用虚析构**：会链接进 `operator delete` 与 `malloc`（见 Context 的实验）。否决。
- **`board.hpp` 只给接口引用，不暴露实现类**（`extern hal::can::Bus &CAN_1;`）：引用的初始值在别的文件里，不是常量表达式，组合根里每个驱动对象都会多一个全局构造，违背"全局对象常量初始化"（架构 §8.2）。否决。
- **OS 契约也用虚接口**：见第 6 点。否决。

**回退**：回退 `refactor/hal-virtual` 合入的提交，回到 G2 的写法。

## Decision-20261205-01（G3：OS 契约补齐、FreeRTOS 与裸机实现、任务运行器进框架，Proposed）

- **Date**：2026-12-05
- **Status**：**Accepted**（负责人 2026-12-05 过目后认可；第 5、6 点选了推荐项）。代码由负责人照实施指引编写，AI 负责文档收尾与验收
- **Source**：Decision-20261204-02 第 2 条（OS 抽象与调度器进框架）；Decision-20261204-04 第 6 点（OS 契约不用虚接口）；plan.md G3
- **修订**：
  - 取代架构 §3.2 的"线程、队列、事件组不进框架"；
  - 取代 Decision-20261031-12 第 2 条的位置与 FreeRTOS 类型（`app/common`、`UBaseType_t`、`configMINIMAL_STACK_SIZE`），任务表与运行器的写法不变；
  - 规则 10 收紧（`app/common` 删除后，`src/`、`app/`、`config/` 都不再能看到 RTOS 头）；新增规则 20。
  - 2026-12-05 写实施指引时补充（第 1、3、4、6 点）：新增契约函数 `hal::os::begin_main_loop()` 与板级钩子 `port::os::unmask_framework_interrupts()`。原因：FreeRTOS 的 Cortex-M 移植在内核启动前进出临界区后不会恢复 BASEPRI（`uxCriticalNesting` 初值 `0xaaaaaaaa`，到 `xPortStartScheduler()` 才清零）。`MX_FREERTOS_Init()` 建默认任务之后，框架中断一直被屏蔽，到 `osKernelStart()` 才打开；裸机运行器在 `boot_init_rtos()` 里不返回，不清掉就收不到任何框架中断。同一原因，第 1 点里"`init()` 在 `boot_init()` 里调用"改为在 `boot_init_rtos()` 或任务里调用。
- **影响范围**：
  - 契约：`src/hal/os` 新增 `thread.hpp`、`mutex.hpp`、`queue.hpp`、`timer.hpp`；`clock`、`critical_section`、`signal` 不变；
  - 实现：新增 `platform/os/freertos`、`platform/os/baremetal`；DM-MC02 的 `port/os/signal.cpp` 移到 `platform/os/freertos`；`platform/mock` 实现新头；
  - 运行器：`app/common/task_runner.hpp` 移到 `src/middleware/scheduler/`；三个组合根只改命名空间；
  - 构建与检查：profile 加 OS 一项；`arch_check.py`（白名单、依赖图的层、规则 10、新规则 20）；CI 多构建一个裸机 profile；
  - 文档：architecture.md §3.2、§3.5、§3.6、§5.2、§5.4，框架使用指南，AGENTS.md，tree.md，`src/boot/boot.h` 的注释。

**Context**：

- **现状**：
  - `hal/os` 只有时基、临界区、`Signal`。
  - 运行器在 `app/common`，直接用 FreeRTOS 原生 API（`xTaskCreateStatic`、`xTaskDelayUntil`、`uxTaskGetStackHighWaterMark`）。任务表的类型里有 `UBaseType_t`，编译期检查用 `configMINIMAL_STACK_SIZE`、`configMAX_PRIORITIES`。
  - `Signal` 的 FreeRTOS 实现在 DM-MC02 的 port 里，用 CMSIS 读 IPSR 与 BASEPRI。
- **已定的方向**：
  - 框架提供完整的 OS 契约（线程、互斥、信号、队列、定时器，加上时基与临界区），FreeRTOS 与裸机各一份实现。
  - 运行器进框架，任务表写法不变；裸机上由框架的主循环按任务表调度。
  - 能力仍只有 `init`/`step`、零 RTOS；CI 禁止能力使用线程、互斥、队列契约（-02 第 2 条）。
  - OS 契约不用虚接口，照 `Signal` 的写法：具体类，链接期实现（-04 第 6 点）。
- **约束**：
  - `src` 零 RTOS：契约头里不能出现 FreeRTOS 类型。可是不用堆的静态创建（`xTaskCreateStatic` 等）要调用方给出 `StaticTask_t` 这类存储。
    - 本板 FreeRTOS V10.6.2 下实测（`arm-none-eabi-gcc`，通知槽 2 个）：`StaticTask_t` 96 B，`StaticSemaphore_t` 80 B，`StaticQueue_t` 80 B，`StaticTimer_t` 44 B；`StackType_t`、`TickType_t` 各 4 B。
  - **生成区不改**。`main.c` 的顺序：`boot_init()` → `osKernelInitialize()` → `MX_FREERTOS_Init()`（其中调用 `boot_init_rtos()`）→ `osKernelStart()`。USB 在默认任务开头初始化（`MX_USB_DEVICE_Init()`）。HAL 时基用 TIM（`stm32h7xx_hal_timebase_tim.c`），不依赖内核。
  - FreeRTOS 的定时器任务优先级是 CubeMX 配的 2，低于全部框架任务（20–28）与默认任务（24）。
  - 调试工具（`tool/debug/*_probe.py`）按变量路径读 `g_runner.status_`，不依赖类型名与命名空间。

**Decision**：

1. **OS 契约新增四个头**（`src/hal/os`，命名空间 `hal::os`）。写法照 `Signal`：
   - 具体类，`constexpr` 构造、零初值：可以常量初始化，全局对象放在 `.bss`；不可拷贝、不可移动；
   - 实现私有的存储是定长字节数组（`alignas(8)`），大小是契约常量。各实现用 `static_assert` 核对自己的结构放得下（FreeRTOS：`StaticTask_t` 等）；
   - 要调用 RTOS 才能建好的对象有 `init()`。互斥、队列、定时器都是这样；线程的 `start()` 就是它的 `init()`。
     - 在 `boot_init_rtos()` 里（内核初始化之后、启动之前）或任务里调用，**不在 `boot_init()` 里调用**；
     - 原因：FreeRTOS 在内核启动前进出临界区之后，不会恢复 BASEPRI。`boot_init()` 后面的代码会一直收不到框架中断，包括 HAL 时基 TIM1（优先级 15）与 DMA 完成中断；
   - 超时用 `Microseconds`，`NO_WAIT`、`WAIT_FOREVER` 与 `Signal` 相同，按实现的调度粒度向上取整。

   | 头 | 内容 | 预留存储（FreeRTOS 实测） |
   |---|---|---|
   | `thread.hpp` | `Priority`（`std::uint8_t`，1–31，数字越大越高）、`StackWord`（`std::uint32_t`）、`MIN_STACK_WORDS`（128）；`Thread::start(name, entry, argument, priority, stack, stack_words)`、`stack_free_words()`；`threads_supported()`；`PeriodicSleep`：`start(period)`，`sleep()` 返回 false 表示已经错过这个周期点；`sleep_for(duration)` | 128 B（96） |
   | `mutex.hpp` | `Mutex`：`init()`、`lock(timeout)`、`unlock()`；RAII 的 `MutexLock`。带优先级继承，不能递归，只在任务里用 | 96 B（80） |
   | `queue.hpp` | `Queue<T, N>`（T 可平凡拷贝）：`init()`、`send(item, timeout)`、`receive(item, timeout)`、`size()`。框架中断里只能 `send(item, NO_WAIT)`。元素存储是模板成员；控制部分是非模板类 `QueueCore`，函数由实现在链接期提供 | 96 B（80） |
   | `timer.hpp` | `Timer`：`init(callback, context)`、`start(period, periodic)`、`stop()`。回调在定时器上下文里执行（RTOS 是定时器任务，裸机是运行器的主循环），不得阻塞 | 64 B（44） |

   另加两个函数，只给运行器的裸机路径用：
   - `hal::os::begin_main_loop()`：进入主循环前调用一次。裸机实现在这里调用板级钩子 `port::os::unmask_framework_interrupts()`，打开框架中断（见第 6 点）；
   - `hal::os::idle()`：主循环在没有就绪任务时调用。裸机实现在这里推进软件定时器。

   这两个函数在 FreeRTOS 实现里都是空函数。
   - **FreeRTOS 实现**：契约优先级与 FreeRTOS 优先级一一对应，现有任务表的 20–28 不变；要求 `configMAX_PRIORITIES > 31`（本板是 56）。`PeriodicSleep` 用 `xTaskDelayUntil`，与现在的运行器同语义：错过的周期点不睡、照常前进。
   - **裸机实现**：
     - `threads_supported()` 返回 false，`Thread::start()` 返回 false；
     - `Mutex` 在单线程上只检查误用，重入时 `lock()` 返回 false；
     - `Queue` 是临界区保护的环形缓冲。阻塞的 `receive()` 会卡住整个主循环，所以裸机上只用 `NO_WAIT`；
     - `PeriodicSleep`、`sleep_for` 忙等；不做低功耗（`idle()` 不执行 WFI）。

2. **谁能用（新增规则 20）**：
   - `thread`、`mutex`、`queue`、`timer` 四个头只给 `src/middleware/scheduler`、`platform/`、`test/` 与登记过的模块用。G4 的参数与录制服务要用时，登记加入名单。
   - `app/`、`config/profiles`、`src/driver`、`src/lib`、`src/utils` 与其他 middleware 都不得 include 这四个头。检查方式是文本扫描。
   - 时基、临界区、`Signal` 照旧，谁都能用。

3. **实现放哪**：
   - **和芯片相关的留在板级 port**：时基（TIM2）、临界区（BASEPRI）。另加两个只给 OS 实现用的板级钩子，声明在 `platform/os` 的私有头里，由每块板的 port 实现：
     - `critical_section_active()`：DM-MC02 上是 BASEPRI ≠ 0；
     - `unmask_framework_interrupts()`：DM-MC02 上把 BASEPRI 清零。
   - **和芯片无关的按 OS 放**：
     - `platform/os/freertos/`：
       - `Signal` 从 `port/os/signal.cpp` 移来，语义不变。判断是否在中断里改用 FreeRTOS 的 `xPortIsInsideInterrupt()`；不在临界区内的断言改用上面的 `critical_section_active()`；
       - 加上 `Thread`、`PeriodicSleep`、`Mutex`、`Queue`、`Timer`。
     - `platform/os/baremetal/`：全部契约，只用标准库和 `hal::os` 的时基与临界区。
   - **构建**：
     - `platform` 一级白名单加 `os`（规则 12）；
     - 新增 `platform/os/CMakeLists.txt`。按 Decision-20261026-07 的"一层一个 CMake 文件"，这里算新增一层。其中：
       - `os_baremetal`：OBJECT，框架构建与 M0+ 构建都编译；
       - 函数 `add_os_freertos(<板>)`：由板级 CMake 调用，生成 `os_freertos_impl_<板>`（OBJECT）。它要用这块板的 FreeRTOS 头与配置（`os_freertos_<板>`），所以每块板各编一份。
     - 依赖图：`os_*` 层可以依赖契约、`os_freertos_<板>` 与本板的 port；只有固件与组合根能链接它们。
   - **mock**：`platform/mock` 实现四个新头：
     - `Thread` 用 `std::thread`；`PeriodicSleep` 与各种超时按测试推进的时间；
     - `threads_supported()` 默认返回 true，测试可以切成 false，走运行器的裸机路径。
   - **host_sim**：本步不实现（`firmware_sim` 不用运行器）。

4. **任务运行器进框架**：
   - **位置**：`src/middleware/scheduler/task_runner.hpp`，命名空间 `scheduler`，target `middleware_scheduler`（INTERFACE，依赖 `hal_os`、`middleware_topic`）。它依赖 topic（`on_topic`），所以放在 middleware。
   - **写法不变**：`TaskSpec`、`every_ms()`、`on_topic()`、`TaskRunner<TASKS>`、`init()`、`start()`、`sample_stack_health()`、`status()`、`TaskStatus` 的字段，以及成员名 `status_`（调试工具照旧能读）。只改这几处：
     - 命名空间 `common` → `scheduler`；
     - 优先级的类型 `UBaseType_t` → `hal::os::Priority`；
     - 编译期检查改用契约常量：栈不小于 `MIN_STACK_WORDS`，优先级在 1–31。周期本来就以 ms 为单位，FreeRTOS 实现另外核对周期是节拍的整数倍，不是时 `start()` 返回 false。
   - **有线程的实现**（FreeRTOS、mock）：`start()` 用 `Thread` 建任务；周期任务用 `PeriodicSleep`；按 topic 触发的任务仍用 `Signal`。行为与现在相同。
   - **裸机实现**：`start()` 不返回，在这里按任务表轮询。协作式，不抢占：
     - 每一圈从高优先级往低找第一个就绪的任务，跑它的一轮 step，然后从头再找；
     - 周期任务按 `now_us()` 判断到期；错过的周期点照 FreeRTOS 的规则补跑，计入 `overrun_count`；
     - 按 topic 触发的任务用 `Signal::wait(NO_WAIT)` 判断，加上超时；
     - 进入轮询前调用一次 `hal::os::begin_main_loop()`；没有就绪的任务时调用 `hal::os::idle()`；
     - 任务延迟的上限是最长一轮 step 的耗时；
     - 栈水位不采样，`stack_free_words` 留 0。
   - 组合根不用为 OS 改代码：同一份 `boot_init_rtos() { return g_runner.start(); }` 两种实现都对。`boot.h` 的注释补一句："裸机实现上 `boot_init_rtos()` 不返回"。
   - 删除 `app/common` 与 `app_common`。`app` 白名单去掉 `common`；依赖图去掉 `app_common` 层。
   - 规则 10 改为：`src/`、`app/`、`config/` 都不得 include RTOS 头，只有 `platform/` 与生成区可以。`os_freertos_<板>` 只给 platform 的 target 用。

5. **profile 选 OS**（负责人 2026-12-05 选定）：
   - `profile.cmake` 加一项 `OS`（`freertos` 默认，或 `baremetal`）；`board.cmake` 声明这块板支持哪几种（DM-MC02 两种都支持）。
   - 新增 profile `bringup_baremetal_dm_mc02`：`profile.cmake` 写 `OS baremetal` 和 `BASE bringup_dm_mc02`，复用 bringup 的组合根与 `params.hpp`，不复制。`BASE` 只能指向同一块板的 profile，被指向的 profile 不能再有 `BASE`。
   - 唯一的构建开关仍是 `-DPROFILE`（架构 §3.6）。CI 的 `firmware` 作业多构建这个 profile（Debug、Release）。

6. **裸机在 DM-MC02 上怎么验收**（负责人 2026-12-05 选定：生成区不改）：
   - `boot_init_rtos()` 在 `osKernelStart()` 之前被调用，裸机运行器在这里不返回，所以内核初始化了但不会启动。
   - 代价：USB 在默认任务里初始化，裸机下没有 USB，bringup 的 USB 检查会显示没连上。
   - 不受影响的：HAL 时基是 TIM，`HAL_Delay` 照常能用；CAN、SPI、UART、GPIO 中断和 BASEPRI 临界区都不依赖内核。
   - 要处理的：`MX_FREERTOS_Init()` 建默认任务时，FreeRTOS 把 BASEPRI 留在了框架线（内核启动前的临界区不恢复）。所以裸机运行器进入主循环时，要经 `begin_main_loop()` 调用 DM-MC02 的 `unmask_framework_interrupts()` 把它清掉。

7. **本步不做**：
   - FreeRTOS 定时器任务的优先级（2）。改它要重新生成 CubeMX，等 `Timer` 有了第一个使用者再登记；
   - `host_sim` 的线程实现；
   - 裸机实现的低功耗；
   - UART 与 USB CDC 统一成字节流（G4）。

8. **提交与验收**（每个提交都能构建、能测试）：
   - **提交拆分**：
     1. 四个契约头、mock 实现、契约的宿主测试；
     2. `platform/os/baremetal`，接入框架构建与 M0+ 构建；
     3. `platform/os/freertos`（`Signal` 搬家与新对象），删除 `port/os/signal.cpp`；
     4. 运行器进 `src/middleware/scheduler`；三个组合根改命名空间；删除 `app/common`；规则 10、规则 20、白名单、依赖图；运行器的宿主测试（有线程路径、裸机路径）；
     5. profile 选 OS、裸机 bringup profile、CI；
     6. 文档。
   - **验收**（plan.md G3 的三条，具体化）：
     - 宿主测试全过；framework、framework-m0plus（含 `os_baremetal`、`middleware_scheduler`）、全部固件 0 告警；
     - format、naming、arch_check 通过；规则 20 做反例自测；
     - 固件对照 `8cf8ac9`：运行器换成经契约调用后，`.text` 与 `.bss` 的变化要列明来源；
     - 两块板台架回归：任务周期不错过、链路帧率与安全门判据同 G2b；bringup 的 IMU 唤醒最大延迟不劣于改前（G2b 为 73 µs）；
     - 裸机 bringup 在 DM-MC02 上按任务表运行：用 `bringup_probe.py` 查心跳 1 kHz、monitor 收到全部心跳、IMU 按事件唤醒且样本率正常；USB 不查。

**Reason**：

- **定长存储 + `static_assert`**：契约头只用标准库，各实现自己核对。每个对象比实测多占 16–32 B，换来契约头不随实现变化。F2 删掉 `hal/detail` 也是这个原因（Decision-20261101-01）。
- **一个运行器、两条路径**：组合根与任务表在两种 OS 上是同一份。换 OS 只改 `profile.cmake`，代价是每个固件都带着另一条路径的代码（估计几百字节）。
- **`app/common` 删除后规则 10 收紧**：RTOS 头只在 platform 与生成区，"能力零 RTOS"从约定变成看不见。
- **四个新头不让能力用**：能力只有 `step`，裸机上也一样能跑。这是"完整 OS 抽象"与"兼容裸机"能同时成立的前提（-02 的 Reason）。

**Alternatives / Rejected**：

- **OS 契约用虚接口**：见 Decision-20261204-04 第 6 点。否决。
- **实现提供类型头**（契约 include 一个由实现给出的头，里面是 `StaticTask_t` 等类型）：契约头会随实现变化，与 F2 删除的 `hal/detail` 是同一类做法。否决。
- **裸机线程用栈切换或协程**：要写汇编，每种内核各写一份；而且能力只有 `step`，用不上。否决。
- **运行器拆成两个类（`ThreadRunner`、`LoopRunner`），组合根按 OS 选**：组合根要跟着 OS 改，换 OS 就不只是改 `profile.cmake`。否决。
- **运行器放进 `src/hal/os` 或新开一级目录 `src/os`**：运行器依赖 topic，契约层不能依赖 middleware。否决。
- **构建开关 `-DOS=baremetal`**（第 5 点的另一个选项）：不用新建 profile，但打破了"唯一的构建开关是 `-DPROFILE`"（架构 §3.6）。负责人选了 profile 加 `OS` 项。
- **DM-MC02 另开一个不带 FreeRTOS 的 CubeMX 工程**（第 6 点）：裸机下也有 USB，但多一份生成区与链接脚本，只为证明裸机实现能跑。否决。
- **在 USER CODE 区改调用顺序**（第 6 点）：属于生成区变更，同样没有 USB。否决。
- **裸机运行器靠 `boot_run()` 每拍轮询**：DM-MC02 上 `boot_run()` 由 FreeRTOS 默认任务每 1 ms 调用一次，内核得启动，而且事件触发的任务（IMU 每秒约 6800 次）跟不上。否决。

**回退**：回退 G3 的提交，运行器回到 `app/common`。契约新增的头没有其他使用者，可以一起删除。

---

## Decision-20261205-02（G4：存储改用外部 Flash、参数服务与录制缓冲进框架（板内部分）、新增能力的脚手架，Accepted）

- **Date**：2026-12-05
- **Status**：**Accepted**（负责人 2026-12-05 过目后认可；第 1 点的四项由负责人选定）。代码照 G3 的分工：AI 写实施指引，负责人写代码，AI 收尾文档与验收
- **Source**：Decision-20261204-02 第 4 条 (b)（参数与录制服务）、第 7 条（脚手架）；方向对齐记录 R2a、R2b；负责人 2026-12-05"板上有外部 Flash 就用上，零偏记录本来就想放外部 Flash"；plan.md G4
- **修订**：
  - `hal::nvs` 契约修订（破坏性，第 3 点）：新增 `Result::BUSY` 与 `busy()`；`write()` 交出数据就返回、编程在后台完成；`read()` 只在任务里调用。取代 Decision-20261125-03 第 1 点里 `read()`"不阻塞、中断里能调"的约定；
  - 零偏记录从 H723 内部 Flash 扇区 7 搬到外部 Flash，DM-MC02 不再用内部 Flash 存数据：取代 Decision-20261125-03 第 2、3 点（内部 Flash 实现与 `overlay.ld` 的扇区断言）；
  - 取代云台、底盘的在线调参块 `Tuning` 与录制块 `Capture`（Decision-20261204-02 第 4 条已定由服务取代）；
  - 底盘的可调范围收窄：关节力矩、转速上限不再能在线改，与云台"安全参数只从 `params.hpp` 来"一致（第 8 点）；
  - 架构 §2.3 的 middleware 依赖："传输类服务另可依赖 hal"扩为"传输与存储类服务"。
  - 2026-12-06 验收时补充：规则 11 的文本扫描放行 `src/middleware/param` include `utils/crc/crc32.hpp`（实现时已改 `arch_check.py`）。参数快照用同一个 CRC-32 校验整份快照，不组帧、不碰链路协议，规则 11"组帧只在一处"的本意不变；架构 §5.2 的规则 11 一行同步改写。
- **影响范围**：
  - 契约：`src/hal/nvs.hpp` 修订；`platform/mock` 的 nvs 替身能模拟"忙"；
  - 板：DM-MC02 新增外部 Flash（OCTOSPI2）的 `hal::nvs` 实现，删除内部 Flash 的实现与 `overlay.ld` 的扇区断言；`board.hpp` 的 `NVS_BIAS` 改到外部 Flash，新增 `NVS_PARAM`、`NVS_TEST`；
  - 能力：IMU 写零偏记录遇到"忙"时下一拍重试；云台、底盘删 `Tuning`、`Capture`，改用参数组与录制缓冲，`Parameters` 拆出可调部分，`params.hpp` 跟着改字段路径；bringup 加外部 Flash 自检；
  - 框架：新增 `src/middleware/param`（参数组、登记表、Flash 存储）与 `src/middleware/record`（录制缓冲）；
  - 组合根：登记参数组，任务表加一个低优先级的参数任务；
  - 工具：新增 `tool/scaffold/new_capability.py`；`bringup_probe.py` 加外部 Flash 自检的判定；EmberProbe 的观察路径改名（第 6 点）；
  - 文档：architecture.md（§2.3、§3.1 的 nvs、新增参数与录制一节）、框架使用指南、tree.md。

**Context**：

- **现状**：
  - 云台、底盘各自有 `Tuning`：调试器（EmberProbe）改字段、把 `sequence` 加 1，能力下一拍整块检查、整块生效，无效时整块拒绝并把块改回当前值。云台只开放两轴增益与重力矩，总限幅与超时不开放；底盘开放整个 `Parameters`，含关节力矩与转速上限。
  - 各自有 `Capture`：调试器写 `request`（底盘另有 `decimation`），能力按拍往组合根给的缓冲里录，EmberProbe 按切片导出 CSV，`tool/control/identify_axis.py` 读 CSV。两份控制块字段不同。
  - 改过的参数掉电就丢；不接调试器改不了参数。
  - 唯一用 NVS 的是 IMU 的零偏记录（`estimate::BiasStore`，H723 内部 Flash 的扇区 7）：追加写、运行期不擦、下次启动时压缩；每次上电最多写两条，写在 IMU 任务（优先级 28，每秒约 6700 轮）里。
  - DM-MC02 板上有一颗外部 NOR Flash，接在 OCTOSPI2（四根数据线、片选、时钟都接了）。CubeMX 已配置并在 `main.c` 里初始化（`MX_OCTOSPI2_Init()`，`DeviceSize=23` 即 8 MB，中断优先级 5）；框架里还没有它的实现，型号没在本仓验证过。
- **已定的方向**：
  - 按名字登记参数，存 Flash，经通信口读写；不接调试器也能调参，掉电保存；`Tuning`、`Capture` 由服务取代；EmberProbe 留给台架（-02 第 4 条）。
  - 能力的 `Config` 仍分"依赖 + `Parameters`"两部分（R3）。
  - 负责人 2026-12-05 选定：本步只做板内部分，通信口另开一步；底盘以后走自己的 USB；录制先只统一缓冲；参数与零偏记录都存外部 Flash（第 1 点）。
- **约束**：
  - 外部 NOR Flash（W25Q 一类，型号上板确认）：页编程最多 256 B、一次约 0.4 ms（最长约 3 ms）；4 KB 扇区擦除约 45 ms，64 KB 块擦除约 150 ms（最长约 2 s）。编程与擦除在芯片里进行，MCU 取指不停；但芯片忙的时候不能读，也不能发下一条命令。
  - 内部 Flash（现在的做法）：写 32 B 时 CPU 取指停几十 µs，128 KB 扇区擦除 CPU 停 1–2 s。
  - IMU 任务是最高优先级、事件触发，不能在里面等几毫秒的 Flash 编程。
  - EmberProbe 只写对齐的 32 位量，不停核：可调字段要全是 32 位。
  - 能力只有 `init`/`step`、零 RTOS；middleware 只依赖 utils 与契约（规则表 §2.3）；OS 对象的 `init()` 不在 `boot_init()` 里（G3）。

**Decision**：

1. **范围与分步**（负责人 2026-12-05 选定）：
   - G4 只做板内部分：外部 Flash、参数组、登记表、Flash 存储、生效与保存的机制、录制缓冲、脚手架。服务留好给通信口用的接口（第 4 点的登记表 API）。
   - 通信口另开一步（plan.md 记为 G4b）：协议到时再定（RoboLink v0.3 加参数消息，或别的）。底盘走底盘板自己的 USB，不经板间链路转发。plan.md G4 验收里的"不接调试器能改参数"挪到 G4b。
   - 录制只统一缓冲与控制块，导出仍经调试器（EmberProbe 或 OpenOCD 读内存）；经通信口导出等用到时再做。
   - 参数与零偏记录都存外部 Flash；DM-MC02 的内部 Flash 只放程序。
2. **外部 Flash 的实现**（DM-MC02，`port/nvs.cpp` 改写）：
   - 只用 OCTOSPI 的间接模式与单线命令（1-1-1：快速读 `0Bh`（8 个空周期；OCTOSPI2 的时钟是 240 MHz 的 `D1HCLK` 二分频即 120 MHz，普通读 `03h` 在 W25Q 上只到 50 MHz，2026-12-05 写指引时更正）、写使能 `06h`、页编程 `02h`、块擦除 `D8h`、读状态 `05h`、读 ID `9Fh`），一次只传几十字节，够用；不用内存映射、四线与 DMA。生成区不改。
   - **不等待**：发出页编程后立即返回，用 OCTOSPI 的自动轮询（等状态寄存器的 WIP 清零）中断清掉"忙"标志。覆盖 HAL 回调的 `.cpp` include HAL 头（规则 16）。
   - **几个区共用一颗芯片**：实现在临界区里抢"正在用"标志，抢不到或芯片还在编程就返回 `BUSY`。任何任务都不会因为别的任务在用 Flash 而阻塞；不用互斥量（`boot_init()` 里还不能用 OS 对象，高优先级任务也不该被低优先级的保存拖住）。
   - **区的划分**（地址是外部 Flash 内的偏移）：`NVS_BIAS` `0x000000` 起 128 KB，`NVS_PARAM` `0x020000` 起 128 KB，`NVS_TEST` `0x7F0000` 起 64 KB（bringup 自检专用）；其余留给以后（录制导出、日志）。三个区都对齐到 64 KB 块，整区擦除按块擦。
   - **上板先确认芯片**：单线命令要求芯片的 `/WP`、`/HOLD` 不起作用（状态寄存器的 QE 位为 1；出厂值随型号后缀不同），或板上有上拉；读不到 ID 时先查这一点。bringup 固件加外部 Flash 自检：读 JEDEC ID 与状态寄存器（型号、容量、QE 与写保护位），在 `NVS_TEST` 上擦除、写、读回、核对，并量页编程与块擦除的用时；`bringup_probe.py` 判定。烧录（OpenOCD）不碰外部 Flash，重刷固件不会清掉记录。
   - 删除内部 Flash 的实现与 `overlay.ld` 的扇区断言（镜像上限回到整片 1 MB）。以后别的板（如 F407 C 板）要用内部 Flash 时，从历史里取回这份实现。
3. **`hal::nvs` 契约修订**（破坏性，本条登记）：
   - 新增 `Result::BUSY`：存储器正在编程或擦除，或另一个任务正在用这颗芯片。调用方以后再试；契约里没有"等它完成"的函数。
   - 新增 `busy()`：任务与框架中断里都能调用，不阻塞。
   - `write()`：数据交给存储器就返回 `OK`，编程可能还在后台进行（内部 Flash 的实现是同步的，永不返回 `BUSY`）。一次写不跨 256 B 页：外部区的 `write_granularity()` 报 32，按 32 B 对齐写就不会跨页。掉电时最后一次写可能不完整，记录层用 CRC 兜住（零偏记录与参数快照本来就这样）。
   - `read()`：改为只在任务里调用（外部 Flash 要经 OCTOSPI 传输）；存储器忙时返回 `BUSY`。现在没有在中断里读 NVS 的地方。
   - `erase()` 不变：整区、阻塞到擦完、只在启动期调用（外部 128 KB 区是两个 64 KB 块，约 0.3 s）。
   - **启动期与运行期的用法**：`boot_init()` 里是单线程，调用方可以忙等 `busy()`；任务里不等，遇到 `BUSY` 下一拍再试。
   - mock：`mock::nvs::Region` 能让接下来若干次调用返回 `BUSY`、模拟后台编程，用来测重试路径。
4. **零偏记录搬到外部 Flash**：
   - `estimate::BiasStore` 的记录格式与算法不变，只是存储后端换成外部 Flash 的 `NVS_BIAS`。
   - `app/imu`：启动期（`init()` 里的载入与压缩）遇到 `BUSY` 就等；任务里写记录遇到 `BUSY` 时保留这条待写记录，下一拍重试（现在写失败就丢掉）。
   - 内部 Flash 里已有的零偏记录不迁移：换固件后第一次上电按"没有记录"处理，要一个静止窗口重新标定，之后照旧。
5. **参数组**（`src/middleware/param`，target `middleware_param`，命名空间 `param`）：
   - **可调部分是一个结构**：能力把可调字段放进一个结构（如 `gimbal::Gimbal::Tunable`），它是 `Parameters` 的一个成员。只放 `float`、`std::uint32_t`、`std::int32_t`（布尔用 `std::uint32_t` 存 0/1），全部 4 字节、4 字节对齐；结构可平凡拷贝、标准布局。安全参数（总限幅、力矩与转速上限、超时）不放进去。
   - **字段表**：能力头里一张 `constexpr` 表，每项是名字、类型、偏移（`offsetof`，嵌套成员与数组元素由辅助函数算）。名字只用小写字母、数字、`_`、`.`、`[]`，相对组名写（如 `yaw.angle.kp`、`speed[3].ki`）。
   - **编译期核对**：`param::check_fields<T>(TABLE)` 是 `constexpr` 函数，能力头里紧跟一句 `static_assert`：结构的每个字节恰好被一项覆盖（漏写、重叠都编不过）、偏移 4 对齐、名字不空且不重复、字符合法。
   - **`param::Group<T>`**：能力的成员。持有 `defaults_`（`init` 时给的 `params.hpp` 值）、`pending_`（待生效的一份，调试器与登记表写这里）、`sequence_`（要求生效时加 1）、`applied_sequence_`、`rejected_count_`。能力每拍调用 `take(T &out)`：`sequence_` 变了才在临界区里拷出 `pending_` 并返回 true；能力检查后调用 `accept()`，或调用 `reject(active)` 把 `pending_` 改回当前生效的值。整块检查、整块生效的语义与现在的 `Tuning` 相同。
   - **`param::Registry`**：组合根的一个全局对象，最多 16 组。
     - `add(name, group)`：组名由组合根给（同一能力的两个实例用不同的名字），只用小写字母、数字、`_`。
     - 每个字段的键是 `<组名>.<字段名>` 加类型的 32 位哈希（FNV-1a），`add()` 时查重，有冲突返回 false（组合根的 `boot_init` 因此失败）。
     - 给通信口用的接口：按名字查字段、按下标列字段、读、写（在临界区里写进 `pending_`）、`commit(组)`（`sequence_` 加 1）、请求保存、请求恢复默认。
     - 给调试器用的控制块：`save_request`、`reset_request`（调试器加 1）与报告（存储用了多少、上次保存的结果、启动时载入了几个字段、不认识的键几个、哪些组的载入值被能力拒绝）。
6. **Flash 存储与流程**（`param::Store`，登记表内部用；存在外部 Flash 的 `NVS_PARAM`）：
   - **只存与默认值不同的字段**。没调过的字段跟着 `params.hpp` 走，改了默认值就生效；"恢复默认"就是写一份空快照，不用擦除。
   - **记录格式**：32 B 一条。一次保存是一份快照：开头一条（魔数、格式版本、快照序号、条目数），中间若干条（每条 3 个"键 + 值"），结尾一条（序号、整份快照的 CRC-32）。
   - **载入**：取最后一份结尾有效的快照；写到一半的快照（掉电）被忽略，退回前一份。不认识的键（字段改名、删掉或改了类型）跳过并计数。
   - **写满**：保存返回"已满"，运行期不擦除；下次启动 `load()` 时压缩（整区擦除约 0.3 s，重写最新的一份快照）。一区 4096 条记录，改动 100 个字段的快照占 36 条，写满前能保存一百多次。
   - **启动**（`boot_init`，内核启动前）：各能力 `init()`（生效值是 `params.hpp`，照旧检查）→ 组合根 `g_param.add(...)` 每个组 → `g_param.load()`：读外部 Flash（要压缩就在这里擦除），把"默认值 + 存过的差异"写进各组的 `pending_` 并把 `sequence_` 加 1 → 各能力在第一拍按 `take()` 检查并生效；被拒绝就保持默认值，报告里记下。
   - **任务表**：加一个参数任务（`every_ms(10)`，优先级最低），每轮调用 `g_param.step(now)`：处理保存、恢复默认的请求；每轮最多写一条 32 B，遇到 `BUSY` 下一轮再写。裸机上同样在主循环里跑。
   - **保存的是已生效的值**：所有组都处理完最新的 `sequence_`（`applied_sequence_ == sequence_`）才开始写，否则等下一轮。
   - **现在（G4b 之前）的用法**：EmberProbe 改 `pending_` 里的字段、把 `sequence_` 加 1（与现在改 `Tuning` 相同，只是路径从 `g_gimbal.tuning_.…` 变成 `g_gimbal.parameters_.pending_.…`）；要保存就把 `g_param` 控制块的 `save_request` 加 1。
7. **录制缓冲**（`src/middleware/record`，target `middleware_record`，命名空间 `record`）：
   - `record::Recorder<T>`：T 可平凡拷贝、全是 32 位量。控制块统一成底盘的字段：`request`、`decimation`（调试器写）与 `count`、`target`、`every`、`sequence`。缓冲仍由组合根给（`Config` 里的指针与容量）。
   - 能力每次有新数据就 `push(sample)`，开始、抽样、录满由 `Recorder` 管；测试用 `request(count, decimation)`。
   - 导出不变：EmberProbe 按变量路径与 DWARF 读缓冲，CSV 的列名就是 `Sample` 的字段名；`identify_axis.py` 不用改。
8. **云台、底盘改用**：
   - 云台：`Parameters` 拆成 `Tunable tunable`（两轴的控制律参数、重力矩）与其余（总限幅、三个超时）。删掉 `Tuning`、`Capture`、`request_capture()`，改用 `param::Group<Tunable>` 与 `record::Recorder<CaptureSample>`。
   - 底盘：`Tunable` 放两组增益、`default_dt_seconds`、`drive`、`vehicle`；关节力矩与转速上限留在 `Parameters` 里，**不再能在线改**（现在的 `Tuning` 能改）。`Command`、`Limit` 是指令不是参数，不变。
   - `params.hpp` 跟着改字段路径（`p.tunable.yaw.angle.kp`），组合根登记两个组、加参数任务；宿主测试跟着改。
9. **新增能力的脚手架**（`tool/scaffold/new_capability.py <名字>`）：
   - 生成 `app/<名字>/<名字>.{hpp,cpp}`：`Parameters`、`Config`、`init`、`step` 的骨架；`--tunable` 再加 `Tunable`、字段表与 `param::Group`；`--topic <名字>` 在 `app/topics` 加一个 topic。
   - 改接触点：`app/CMakeLists.txt` 加 target，`arch_check.py` 的能力白名单加一项，`test/host/unit/<名字>/` 加测试骨架并接进 `test/host/CMakeLists.txt`；`--profile <名字>` 再往 profile 的 `CAPABILITIES` 与 `params.hpp` 里加一项。
   - 组合根（构造对象、`init`、任务表的一行）不自动改，脚本打印要加的代码。目录已存在就拒绝；`--dry-run` 只列要改的文件。
10. **本步不做**：通信口（G4b）；经通信口导出录制；录制的板上字段描述（导出靠 DWARF 就够）；字段的取值范围（能力的整块检查说了算）；IMU 加热等 `lib`、`driver` 里的调参块（它们不能依赖 middleware）；外部 Flash 的四线、DMA 与内存映射。
11. **提交与验收**（每个提交都能构建、能测试）：
    - **提交拆分**：
      1. `hal::nvs` 契约修订（`BUSY`、`busy()`、`read()` 只在任务里）、mock、IMU 遇忙重试；这时仍用内部 Flash，行为不变；
      2. DM-MC02 外部 Flash 的实现（先只给 `NVS_TEST`）与 bringup 自检、`bringup_probe.py` 的判定；
      3. `NVS_BIAS` 搬到外部 Flash，加 `NVS_PARAM`，删除内部 Flash 的实现与 `overlay.ld` 的扇区断言；
      4. `middleware_param`：字段表与核对、`Group`、`Registry`、`Store`，宿主测试；
      5. `middleware_record`：`Recorder`，宿主测试；
      6. 云台改用（含 `params.hpp`、组合根、测试）；
      7. 底盘改用（同上）；
      8. 脚手架与它的 pytest；
      9. 文档（AI）。
    - **验收**：
      - 宿主测试：nvs 替身的 `BUSY` 与后台编程；IMU 遇忙重试、启动期等待；参数存储的断电重启（替身重新 `load()`）、写满后拒绝与下次启动压缩、写到一半的快照被忽略、不认识的键、默认值改了之后没调过的字段跟着变、恢复默认、遇忙下一轮再写；键冲突；组的接受与拒绝；录制的开始、抽样与录满。
      - 全部固件、framework、framework-m0plus、host-sim 0 告警；format、naming、arch_check 通过；固件对照 `dev` 的变化列明来源（外部 Flash 实现、字段表与名字、两个服务、参数任务的栈）。
      - 台架：外部 Flash 自检通过（型号、容量、擦写读回、页编程与块擦除用时）；零偏记录写进外部 Flash，复位后走"沿用记录"（`bias_source = STORED`）；两块板各改一个参数、生效、保存，复位与断电后仍是改过的值；恢复默认后回到 `params.hpp`；保存与写零偏记录的过程中各任务不错过周期，IMU 唤醒延迟不劣于 G3；两节点回归同 G3。
      - EmberProbe 能照新路径调参与录制（框架使用指南写明路径）。
      - 脚手架：在临时副本里生成一个能力，宿主测试构建通过、format、naming、arch_check 通过。

**Reason**：

- **外部 Flash**：编程与擦除在芯片里进行，CPU 不停，控制环不受写 Flash 影响；内部 Flash 全部留给程序；8 MB 足够以后放录制与日志；烧录不碰它，重刷固件不丢记录。
- **不等待的契约**：最高优先级的 IMU 任务也能写记录，只是遇忙推迟一拍；几个区共用一颗芯片也不需要互斥量。内部 Flash 的实现同步完成、永不 `BUSY`，以后换回内部 Flash 的板不受影响。
- **只存差异**：调好的字段在换固件后仍然有效；没调过的字段跟着 `params.hpp`，改默认值不会被一份旧快照悄悄盖掉。
- **按名字的哈希做键**：字段增删、换顺序不影响别的字段；类型进哈希，改了类型的旧值自动作废，不会按错的类型解释。
- **字段表手写 + `constexpr` 核对**：不需要生成步骤；漏字段、重叠在编译期就报出来，名字写错只影响那一个字段。
- **整块生效沿用现在的 `Tuning`**：一组增益不会生效一半；能力的检查仍是唯一的准绳，存储与通信口不需要知道取值范围。
- **快照式追加 + 启动期压缩**：与零偏记录同一做法，运行期不擦除；写一半掉电只丢这一次保存。
- **组合根给组名、登记**：能力只认识 `param::Group`，不认识登记表与名字；同一能力的两个实例不会撞名。

**Alternatives / Rejected**：

- **存内部 Flash**（本条的第一稿）：每写 32 B CPU 停几十 µs，要让出一个 128 KB 扇区。负责人选外部 Flash。
- **外部 Flash 用阻塞写**（等编程完成再返回）：IMU 任务每写一条要停 0.4–3 ms，错过样本。否决。
- **实现里用互斥量排队**：`boot_init()` 里还不能用 OS 对象；高优先级任务会被低优先级的保存拖住。否决。
- **零偏记录留在内部 Flash**：两种存储并存，内部 Flash 还得留扇区。负责人选一起搬。
- **每组存一整块，带结构的哈希**：结构一变（加一个字段）整组调好的值全部作废，调参期间固件常改。否决。
- **存全部字段的当前值**：第一次保存之后 `params.hpp` 的默认值再也不起作用。否决。
- **服务只管存储，能力保留 `Tuning`**：调参块与存储各一份，通信口还要另找名字。否决。
- **从 DWARF 或代码生成字段表**：要加构建步骤；编译期核对已能挡住漏写。暂不做。
- **运行期擦除**：外部 Flash 擦除 CPU 不停，但擦除期间这颗芯片上的所有区都读写不了（零偏记录也写不进）；启动期压缩已经够用。暂不做。
- **能力在 `init()` 里自己登记**（`Config` 带登记表指针与名字）：能力要知道登记表与命名。否决。
- **本步就做通信口**：协议未定（负责人选了后定）。

## Decision-20261208-01（G5 提前并分三步；G5a：DM-MC01（STM32C593）裸机 bringup，同厂商共用代码放 `platform/st/common`，Accepted）

- **Date**：2026-12-08
- **Status**：**Accepted**（负责人 2026-12-08："登记吧，然后开始写 c593 的裸机 bringup，也就是先做 g5"）。细节由 AI 定，代码由 AI 编写，负责人上板。第 1 点的 G5b、G5c 与修订里"F407 仍在阶段 B"于 2026-12-15 被 Decision-20261215-03 取消
- **Source**：Decision-20261204-02 第 5 条（按厂商的板级适配）；架构 §3.7"同一厂商的板之间要共用代码时先登记"；plan.md G5
- **修订**：
  - plan.md 的顺序：G5 排到 G4b（参数通信口）之前，并分成 G5a、G5b、G5c；
  - 第二块板从 F407 C 板改为 DM-MC01：先用手上的板检验"换芯片不改上层"，F407 仍在阶段 B；
  - 规则 12：`platform/st/` 下加 `dm_mc01` 与共用目录 `common`；
  - 规则 16 第 3 处、规则 7：C5 的生成工程没有 USER CODE 区，启动入口的调用写在生成区之外（第 3 点）。
- **影响范围**：`platform/st/common`、`platform/st/dm_mc01`（新增）；`platform/st/dm_mc02` 只把五个实现类的声明与 `Notifier` 移到共用目录，生成的固件不变；新的工具链文件与 preset；`config/` 加一个 profile 与组合根；`arch_check.py`、CI、文档。`src/`、`app/` 不改。

**Context**：

- DM-MC01 V2：STM32C593RET6，Cortex-M33 144 MHz，单精度 FPU，512 KB Flash、256 KB RAM，没有 D-cache。板载 BMI088、蜂鸣器、SBUS、两路 CAN、两路 RS485；没有外部 Flash。
- C5 只有 CubeMX2 与 HAL2：句柄类型、函数签名、回调都和 H7、F4 的 HAL 不同，外设的 `.cpp` 不能共用。能共用的是实现类的声明（只存下标、不含厂商类型）与 `Notifier`。
- HAL2 的几处行为决定了 port 的写法（读 2.1.0 源码得出，未上板）：
  - 生成配置里 `USE_HAL_CHECK_PROCESS_STATE` 为 0，HAL 不检查句柄是否空闲，重复启动不会报错；
  - 串口的接收 DMA 是循环链表模式，空闲、半满、满三种事件都不停 DMA；接收超时只要开着，在"接收到空闲"模式下就被当成错误，接收随之停止；
  - SPI 全双工结束（EOT）时发送 DMA 的中断可能还没处理，这时启动下一次传输会失败在一半。

**Decision**：

1. **G5 分三步**：
   - **G5a**（本条）：DM-MC01 裸机 bringup，外设按"共用实现 + 板级映射表"写；
   - **G5b**：DM-MC02 的 HAL1 实现改成同样的结构，两块板台架回归；
   - **G5c**：`board.hpp` 与映射表从 `.ioc`、`.ioc2` 生成。
   - 分开的理由：G5a 不动 DM-MC02 的行为，`dev` 随时能上车；有了第二块板，再抽 HAL1 的共用部分才知道哪些真的共用。
2. **同厂商共用代码放 `platform/st/common/`**，内部沿用板目录的两分：
   - `board/stm32_peripherals.hpp`：CAN、GPIO、PWM、SPI、UART 五个实现类的声明，给各板的 `board.hpp` 用，可见范围与规则 1 相同；
   - `port/notifier.hpp`：中断通知；
   - `port/hal2/`：HAL2 系列的外设实现、时基与临界区。它们编进各板的 `port_<板>`，从本板的 `port/board_map.hpp` 取映射表，表长与 `board.hpp` 的个数用 `static_assert` 核对。`common` 不是板，没有自己的 target。
3. **DM-MC01 的板级**（`platform/st/dm_mc01`，profile `bringup_dm_mc01`，`BOARD_OS` 只有 `baremetal`）：
   - `cubemx/` 放 CubeMX2 导出物与 `.ioc2`，只留构建用到的厂商文件，不手改。导出的 `main.c` 没有 USER CODE 区，不编译；
   - 入口写在生成区之外的 `port/main.cpp`：`mx_system_init()` → `boot_init()` → `boot_init_rtos()`（裸机上不返回）。任何一步失败就停在死循环里，由调试器看。因此允许 `port` 依赖 `boot`；
   - 主循环与中断共用一个栈，生成脚本只给 1 KB。`board/overlay.ld` 重新给栈的符号赋值，改用 RAM 顶部的 16 KB，并用 `ASSERT` 防止压到静态数据；启动代码把栈底写进 MSPLIM，溢出会触发硬件异常；
   - 外设中断都在优先级 5，临界区用 BASEPRI，与 DM-MC02 相同。时基用 TIM5。
4. **首版能力**：心跳、监视、IMU、CAN×2（只收）、SBUS、RS485 自检、蜂鸣器。不含 USB（CubeMX2 的导出只有 PCD，没有 CDC 类）、参数存储（没有外部 Flash）与达妙电机检查（会让电机转动）。加热不开：DM-MC02 的热模型不适用于这块板，加热电源脚保持关。
5. **姿态解算的 double**（例外 X-06）：C593 没有双精度 FPU，`vqf.cpp` 走软件库。bringup 先接受，陀螺用 1000 Hz 档；上板量出耗时后，再定改单精度还是加编译期检查。
6. **烧录**：OpenOCD 0.12.0 没有 STM32C5 的配置，厂商例程用 pyOCD 加 ST 的 DFP 包。`board.cmake` 可以不给 OpenOCD 配置，这时不生成 `flash` target；pyOCD 的用法写在 `tool/flash/README.md`。

**验收**：

- `src/`、`app/` 零改动；DM-MC02 四个固件的 `.bin` 与改动前逐字节相同；
- DM-MC01 固件 Debug、Release 零告警，依赖图、HAL 回调、接口类检查通过；
- 上板：心跳与监视正常；IMU 就绪、姿态随板转动；两路 CAN 能收；SBUS 能解出帧；两个 RS485 口对接互发无坏帧；主循环单轮最长耗时有记录。

**Alternatives / Rejected**：

- **先把 DM-MC02 改成共用结构，再加新板**：要先动正在用的板，而且只凭一块板猜不准该共用什么。否决。
- **共用代码直接放 `platform/st/`**：和板目录混在一层，规则 1、12 的路径判断要另写。否决。
- **在导出的 `main.c` 里加 `boot_*` 调用**：没有 USER CODE 区，重新导出就丢。否决。
- **直接改生成的链接脚本**：违反生成区冻结。否决。

## Decision-20261208-02（DM-MC01 也跑 FreeRTOS；内核源码放 `platform/os/third_party/freertos`，Accepted）

- **Date**：2026-12-08
- **Status**：**Accepted**（负责人 2026-12-08："c593 也要跑 rtos"）。细节由 AI 定
- **Source**：Decision-20261208-01；Decision-20261205-01（OS 契约的 FreeRTOS 与裸机实现）
- **修订** Decision-20261208-01：
  - 第 3 点的 `BOARD_OS` 改为 `freertos` 与 `baremetal`。`bringup_dm_mc01` 改跑 FreeRTOS，裸机版改名 `bringup_baremetal_dm_mc01`（`BASE` 写法），与 DM-MC02 一致；
  - Context 里的"板载 BMI088"有误：这块板的 BMI088 是外接的（负责人 2026-12-08）。没接时没有 IMU 数据属正常，IMU 一项等接上后再验收。
- **影响范围**：`platform/os/third_party`（新增）、`platform/st/dm_mc01`、`config/`、CI 与文档。`src/`、`app/`、DM-MC02 与它的固件不改。

**Context**：CubeMX2 的 C5 导出工程不带 RTOS。本机的 STM32Cube H7 固件包 1.13.0 里有 FreeRTOS V10.6.2 的 Cortex-M33 无 TrustZone 移植层（`ARM_CM33_NTZ`），内核源码与 DM-MC02 生成区里的相同。

**Decision**：

1. **内核**：FreeRTOS V10.6.2，从上述固件包原样拷到 `platform/os/third_party/freertos`，只取 `tasks.c`、`queue.c`、`list.c`、`timers.c`、头文件、`ARM_CM33_NTZ` 移植层与 LICENSE，不改。生成工程不带内核的板都从这里取；DM-MC02 仍用生成区里的。
2. **不用 CMSIS-RTOS2，不用内核堆**：`configSUPPORT_DYNAMIC_ALLOCATION` 为 0，任务都静态创建。
3. **配置** `port/rtos/FreeRTOSConfig.h` 手写。节拍 1 kHz、优先级 56 级、可调用内核的中断上限 5、Signal 用的 2 个通知槽，都与 DM-MC02 相同。
4. **SysTick 由 HAL 与内核共用**：生成的 `SysTick_Handler` 先推进 HAL 时基，再调 `HAL_CORTEX_SYSTICK_Callback`；port 覆盖这个回调，内核启动后推进内核节拍。移植层自己的 `SysTick_Handler` 用编译宏改名，不参加链接。
5. **入口**：`main()` 在 `boot_init_rtos()` 返回后建默认任务（优先级 24，每 1 ms 调一次 `boot_run()`），再启动内核。裸机版不返回，内核照样编译但不运行，与 DM-MC02 相同。

**验收**：两个 profile 的 Debug、Release 零告警，检查通过；DM-MC02 的 `.bin` 不变；上板后各任务按周期运行，任务栈余量有记录。

**Alternatives / Rejected**：

- **直接引用 DM-MC02 生成区里的内核**：一块板依赖另一块板的生成区，而且那里没有 M33 移植层。否决。
- **HAL 时基改用另一个定时器，SysTick 给内核**：要多占一个定时器并重新导出，两者节拍都是 1 ms，共用就够。否决。

## Decision-20261208-03（DM-MC01 的系统时钟改由外部晶振锁定，Accepted）

- **Date**：2026-12-08
- **Status**：**Accepted**（负责人 2026-12-08："换成外部时钟 是有硬件时钟的"）
- **Source**：Decision-20261208-01、-02；上板实测板上时基比主机快 0.58%
- **影响范围**：生成区 `platform/st/dm_mc01/cubemx`（改 `mc01_cpp.ioc2` 后重新导出）与宿主机上的基座工程 mc01。`src/`、`app/`、DM-MC02 不改。

**Context**：原配置照达妙例程，系统时钟用内部 RC（HSI 144 MHz），只有 CAN 与 ADC 用 PSI（160 MHz，由板上 8 MHz 晶振锁定）。PSI 只有一个输出频率，可选 100、144、160 MHz；内核最高 144 MHz。

**Decision**：

1. PSI 改为 144 MHz（8 MHz 的 18 倍），系统时钟改用 PSI。内核与总线频率不变，定时器、串口、SPI 的分频都不用动。
2. CAN 仍用 PSI。1 Mbps 的位时序按 144 MHz 重算：分频 1，seg1 107，seg2 36，同步跳转 36；采样点仍是 75%。
3. ADC 时钟随之从 20 MHz 变成 18 MHz，现在没有代码用 ADC。USB 的 48 MHz 仍来自 HSI。
4. 晶振不起振时 `mx_system_init()` 失败，固件停在 `g_boot_stage` 0，不退回内部 RC。

**验收**：固件零告警、检查通过；上板读回时钟寄存器，板上时基与主机之差在万分之二以内，心跳与任务统计正常；CAN 收发留到第二轮接外设时验。

## Decision-20261208-04（姿态解算改成单精度，所有芯片用同一份；关闭例外 X-06，Accepted）

- **Date**：2026-12-08
- **Status**：**Accepted**（负责人 2026-12-08："可以，开分支改成单精度版，并且包含修复mc02溢出的问题"）；DM-MC02 上板对比后合入 `dev`
- **Source**：例外 X-06；Decision-20261208-01 第 5 条（上板量出耗时后再定）；负责人的问题"c593 只有单精度 fpu，岂不是得单独给它写一份解算"
- **影响范围**：`src/lib/estimate/vqf`、`src/lib/filter/butterworth_low_pass.hpp`、`src/utils/math/matrix3`，以及用到它们的全部固件（含 DM-MC02）。`Vqf` 的更新与读取接口不变；`InternalState` 快照的布局变了（没有持久化的使用方）。

**Context**：VQF 的低通状态、零偏协方差与一部分标量是 double。DM-MC01（C593，M33 单精度 FPU，144 MHz）上用合成输入实测，Debug 固件里陀螺 1000 Hz 加加速度计 1600 Hz 要占 80% 的 CPU。直接把 double 换成 float 不行：时间常数 3 s、1600 Hz 时直接型低通的直流增益分母约 9e-8，与 float 的机器精度相当，仿真里倾角误差到几十度。

**Decision**：

1. **只有一份单精度的 VQF**，不按芯片分版本，不做精度模板。
2. **低通换结构**：直接型改成状态变量形式（两个梯形积分器）。双线性变换与传递函数不变，系数没有相近数相减；输出状态用补偿求和，消掉"每拍增量小于末位"的死区。因此框架不能用 `-ffast-math` 编译。
3. **`Matrix3` 改成单精度**。零偏噪声参数推出的协方差行列式超出单精度范围时 `Vqf::init()` 返回 false（默认参数离上限约 13 个数量级）。
4. **规则 14 不再有豁免**：删掉 `vqf.cpp` 的 `-Wno-double-promotion`，X-06 关闭；原定"目标没有双精度 FPU 就报错"的检查不再需要。

**验收**：

- 宿主测试：低通与双精度差分方程逐点对照；合成轨迹（陀螺 1000、2000 Hz，静止与运动）下的倾角、航向与零偏；
- 全部固件零告警，检查通过；
- DM-MC02 上板：静止与转动时姿态、航向漂移、零偏不劣于原版，IMU 任务不错过周期。

**Alternatives / Rejected**：

- **给 C593 单写一份**：以后每块没有双精度 FPU 的板都要维护两份。否决。
- **按精度做模板，H7 继续用 double**：两种精度都要验证，而仿真里两者的差别远小于传感器噪声带来的误差。否决。
- **只把低通留成 double**：每个加速度计样本有 17 个通道的低通，软件 double 仍占大头。否决。

## Decision-20261214-01（DM-MC01 两路 RS485 改为 1 Mbps，与 DM-MC02 的板间链路一致，Accepted）

- **Date**：2026-12-14
- **Status**：**Accepted**（负责人 2026-12-14："波特率先改成一样的"）
- **Source**：Decision-20261202-02（板间链路：USART2 RS485，1 Mbps）；哨兵的云台板是 DM-MC02、底盘板是 DM-MC01
- **影响范围**：生成区 `platform/st/dm_mc01/cubemx` 与两处注释。`src/`、`app/`、DM-MC02 不改。

**Context**：DM-MC01 的 USART2、UART5 照达妙例程是 2 Mbps，DM-MC02 的板间口是 1 Mbps，两块板不能直接互通。板间链路协议的台架验证都是在 1 Mbps 下做的。

**Decision**：

1. USART2 与 UART5 都改成 1 Mbps。只有一路接云台板；两路一起改，这样 bringup 仍能把板上两个口对接自检。
2. 用 CubeMX2 1.2.0 命令行导出（包版本与工程里记的相同）。改之前先原样导出一次，与仓库逐字节一致；改之后只有 `mx_usart2.c`、`mx_uart5.c` 各一行不同。
3. `mc01_cpp.ioc2` 只改两个波特率的值，不收 CubeMX 重新保存时带来的界面状态与导出路径；用改后的文件再导出一次，结果相同。

**验收**：DM-MC01 固件零告警；DM-MC02 与 DM-MC01 各烧 bringup，互发零错误（记录见 plan.md）。

## Decision-20261214-02（轮式底盘抽出共用部分：`BasicChassis<运动学策略>`，加全向轮策略；哨兵底盘用 DM-MC01，Accepted）

- **Date**：2026-12-14
- **Status**：**Accepted**（负责人 2026-12-14 同意按"先抽共用部分、再加全向轮策略、再写哨兵组合根"的顺序做，并确认下面的硬件）
- **Source**：Decision-20261204-02 第 6 条（底盘按构型族，等第二种轮式底盘立项时抽出）；哨兵底盘是第二种
- **影响范围**：`app/chassis`、`src/lib/kinematics`（新增 `Omni`）、用到底盘能力的组合根、参数与测试。topic、板间协议、可调参数的名字与布局不变。

**Context**：底盘能力写死了 4 轮 + 4 舵与舵轮逆解。哨兵的底盘是 4 个全向轮（45° 布置，M3508 + C620，全在 CAN1），控制板是 DM-MC01；云台板是 DM-MC02，经 RS485 发底盘指令。裁判系统与电流计接底盘板。状态机、停车条件、轮速环、手动模式、录制与里程计两种底盘相同，只有指令到各轮的换算与舵不同。

**Decision**：

1. **能力是类模板 `chassis::BasicChassis<DriveType>`**，策略在编译期选定，热路径没有虚函数。`SwerveChassis`、`OmniChassis` 是两个别名，在 `chassis.cpp` 里显式实例化。
2. **策略提供**：轮数与舵数、几何与限值参数、整车模式参数、各自的可调字段表、`update()`（一拍的换算）与 `odometry()`。舵数为 0 时没有舵的代码，也没有舵的参数。
3. **指令整形 `CommandShaper` 两种策略共用**：θ 外推、合速度钳位、跟随、云台系斜坡、转到车体系。逆解失败时不提交斜坡，语义同原来的 `Drive`。
4. **没有舵的底盘不需要对位**：`ALIGN` 只占使能那一拍（轮速目标为 0），同一拍进 `RUN`。阶段的取值与板间协议不变。
5. **全向轮运动学新写 `kinematics::Omni`**：每个轮子给位置与滚动正方向，逆解是投影、正解是最小二乘，不限布置角。原有 `Kinematics` 的 OMNI 模式没有 45° 布置的投影系数，不用它，也不改它。
6. **`Status` 不做成模板**：只读底盘报告里与构型无关的 `Summary`（阶段与里程计）；没有舵时 `joint_fault` 的 bit4–7 恒为 0。
7. **DM-MC01 没有外部 Flash，加热也没有整定**：`imu::Imu` 的 `nvs` 与 `heater` 可以为空（不存零偏、不加热）；哨兵底盘的参数只从 `params.hpp` 来。

**验收**：

- 步兵底盘行为不变：原有宿主测试全部通过；新旧实现用同一组随机输入逐拍比较，力矩、阶段与报告逐位相同；可调字段表的名字、类型、偏移逐项相同；
- 全向轮有运动学、换算与整车闭环仿真的宿主测试；
- 全部固件零告警，检查通过。

**Alternatives / Rejected**：

- **策略做成虚接口**：热路径多一次虚调用，舵数不同还要运行期分支。否决（编程规则）。
- **复制一份底盘能力改成全向轮**：状态机与停车条件要维护两份。否决。
- **用组合（能力持有策略对象的指针）**：参数结构与字段表随构型变，仍然要模板。否决。

## Decision-20261215-01（哨兵云台节点 `sentry_gimbal_dm_mc02`：从步兵云台复制组合根，参数单独一份，Accepted）

- **Date**：2026-12-15
- **Status**：**Accepted**（负责人 2026-12-15："哨兵的云台固件可以拿步兵的改，它们都是大小 yaw，只是步兵多了一个折叠电机"；同意先登记、再复制出 `sentry_gimbal_dm_mc02`）
- **Source**：Decision-20261214-02（哨兵底盘用 DM-MC01，云台板是 DM-MC02，经 RS485 发底盘指令）；Decision-20261105-01（云台能力）
- **影响范围**：新增 `config/assembly/sentry_gimbal_dm_mc02.cpp`、`config/profiles/sentry_gimbal_dm_mc02/`、两个 preset。`src/`、`app/`、`platform/` 与现有 profile 不改。

**Context**：哨兵与步兵的云台结构相同（大 yaw + 小 yaw + pitch；步兵另有折叠电机）。仓库里的云台固件 `infantry_gimbal_dm_mc02` 现在只控小 yaw 与 pitch（CAN1 上两台 DM-J4310），大 yaw、发射、折叠电机都还没写。12-14 起台架上用它代替哨兵云台。profile 的 `BASE` 继承连 `params.hpp` 一起继承，换不了参数；而零点、限位、IMU 安装方向是按步兵的机构标定的，不能用在哨兵上。

**Decision**：

1. **新增产品节点 `sentry_gimbal_dm_mc02`**（DM-MC02，FreeRTOS），能力与驱动同步兵云台：`actuator imu pc_link gimbal remote command board_link`，`motor_dm`。
2. **组合根整份复制** `infantry_gimbal_dm_mc02.cpp`，只改开头的说明。两份组合根的结构相同；以后做大 yaw、发射时，两台车各自加。
3. **参数单独一份**，机构相关的值先填占位、装到哨兵上再标定：
   - 电机 ID、主机 ID 同步兵（CAN1：小 yaw 1 / 0x11，pitch 2 / 0x12）；方向 +1、零点 0（零点要在电机里设成云台水平朝前）；
   - 软限位收窄：小 yaw ±0.5 rad、pitch −0.2 ~ +0.2 rad；重力前馈 0；
   - IMU 安装方向按板面原样（恒等映射）；
   - PID 与力矩总限幅（1 N·m）沿用步兵 2026-11-06 的点亮值，作为起点；
   - 遥控的通道与标定沿用步兵，换遥控器后核对。
4. **操作输入用 `InputPolicy::REMOTE`、接管范围 0.2 rad**（生产行为）。PC 直控模式下，云台板上电约 100 ms 就自动放开底盘安全门，哨兵架空轮前本来就要退出，所以新节点不带这个调试模式。
5. **不做的**：大 yaw、发射、导航的底盘速度（上位机快照里的 `chassis_vx/vy/wz` 已收到，仲裁没用）——各自另立一步。

**验收**：

- `sentry_gimbal_dm_mc02` 的 Debug、Release 零告警；`format.py`、`arch_check.py scan` 与固件依赖图通过；
- 现有固件不变：`infantry_gimbal_dm_mc02` 的 `.bin` 与改前逐字节一致；
- 台架：DM-MC02 烧哨兵云台、DM-MC01 烧哨兵底盘，两板链路无错误、IMU 就绪；没有遥控时安全门保持锁住。

**Alternatives / Rejected**：

- **哨兵云台直接烧步兵云台固件**：零点、限位、IMU 方向都是步兵的，而且带着 PC 直控。否决。
- **`BASE` 继承步兵云台、只换参数**：要改 profile 的继承规则（参数也能单独覆盖），为一个节点改构建机制不值得。否决。
- **两车共用一份组合根、用参数区分**：大 yaw 与折叠电机做出来以后两车的组合不同，到时还要拆开。否决。

## Decision-20261215-02（云台主控控制大 yaw 与小 yaw；外挂陀螺仪与小 yaw、pitch 固连，板载 BMI088 与大 yaw 固连，Accepted）

- **Date**：2026-12-15
- **Status**：**Accepted**（负责人 2026-12-15："大小 yaw 都由云台主控控制，但是除了主控自带的 bmi088 以外，还会有外挂陀螺仪，外挂陀螺仪与 pitch 和小 yaw 固连，bmi088 与大 yaw 固连"）。本条只登记控制归属与传感器的安装位置；实现方案等外挂陀螺仪的型号与接口定了再登记
- **Source**：Decision-20261105-01 的附修改（实车云台扩到大 yaw + 小 yaw + 小 pitch）；Decision-20261203-03 待办（大 yaw 加进来后 θ = 大 yaw + 小 yaw）；Decision-20261215-01 第 5 条；plan.md "大 yaw 由哪块板控制，开始前定"
- **影响范围**：本条不改代码。以后影响云台能力、IMU 能力与 imu topic、两车云台的组合根与参数、上位机链路发出的云台姿态。

**Context**：台架上的云台只有小 yaw + pitch，主控板跟着 pitch 转（步兵云台参数里 IMU 安装方向的注释），板载 BMI088 测的就是枪管的姿态，云台闭环、上位机链路发出的姿态都用它。实车上两台车的云台都是大 yaw + 小 yaw + pitch（步兵另有折叠电机），主控板装在大 yaw 上。

**Decision**：

1. **控制归属**：大 yaw、小 yaw、pitch 三个关节都由云台主控（DM-MC02）控制。步兵与哨兵相同。
2. **两个惯性传感器的安装**：
   - 板载 BMI088 与大 yaw 固连：测的是大 yaw 这一级的转动；
   - 外挂陀螺仪与小 yaw、pitch 固连（云台头）：测的是枪管指向。
3. **由此定下的用法**（原则；接口与数据流在实现前另登记）：
   - 枪管指向的闭环（小 yaw、pitch 的稳定，自瞄的世界系目标）用外挂陀螺仪；上位机链路发出的云台姿态也取外挂陀螺仪；
   - 大 yaw 用 BMI088 与它自己的关节角，任务是把小 yaw 拉回活动范围中间（Decision-20261105-01 的背景）；
   - 底盘跟随用的 θ = 大 yaw 关节角 + 小 yaw 关节角，由云台能力在 `gimbal.state` 里给（Decision-20261203-03 待办），仲裁不变。
4. **台架现状只是过渡**：现在两份云台固件把 BMI088 当枪管姿态，是因为台架上主控板随 pitch 转。上车后 BMI088 不再代表枪管方向，在外挂陀螺仪接进来之前，实车云台的小 yaw、pitch 闭环不能用 BMI088 代替。
5. **开始实现前要定的**：
   - 外挂陀螺仪的型号、接口（SPI、UART 或 CAN）与数据率；只给角速度，还是自己给姿态（决定板上要不要再跑一份姿态解算）；
   - 大 yaw 电机的型号、总线与 ID；大 yaw 是否经滑环无限旋转（决定它按有限位还是连续角处理）；
   - 两个传感器同时存在时的 topic：现在 `imu.*` 只有一个发布者，第二个传感器要另起 topic（每个 topic 一个发布者，架构 v2 §3.4）。

**验收**：本条不改代码，无验收项；实现时的验收随实现方案登记。

**Alternatives / Rejected**：

- **大 yaw 由底盘主控控制**：大 yaw 与小 yaw 要配合（大 yaw 把小 yaw 拉回中间），分在两块板上要经板间链路闭环，延迟与断线处理都更复杂。负责人定由云台主控控制。

## Decision-20261215-03（F407 C 板不再考虑：取消阶段 B，G5b、G5c 不做，Accepted）

- **Date**：2026-12-15
- **Status**：**Accepted**（负责人 2026-12-15："f407 差不多会被淘汰了，所以基本不考虑了"；同意按下面 5 条登记并改 plan）
- **Source**：Decision-20261208-01（G5 分三步、F407 仍在阶段 B）；Decision-20261027-01（F407 C 板在 DM-MC02 之后）；Decision-20261204-02 第 5 条（按厂商的板级适配，"与 F407 C 板一起验收"）
- **修订**：
  - Decision-20261208-01 第 1 点的 G5b、G5c 与修订里"F407 仍在阶段 B"取消；
  - Decision-20261027-01 里"F407 C 板在 DM-MC02 重建完成后再做"取消；
  - plan.md 的总验收"换芯片不改上层"只看 DM-MC01。
- **影响范围**：plan.md、architecture.md（§0、§1.1、§3.7、§8.2）、tree.md、README.md。代码不改；`cmake/toolchains/arm-gcc-cortex-m4f.cmake` 留着（TM4C 等 M4F 板以后还用得上）。

**Context**：G5b 要把 DM-MC02 的 HAL1 外设实现抽成共用代码，G5c 要从 `.ioc`、`.ioc2` 生成 `board.hpp` 与映射表，两步的验收都落在 F407 C 板上（阶段 B）。F407 不做以后，DM-MC02 是唯一的 HAL1 板，"共用"没有第二个使用者；只为与 DM-MC01 对称而改 DM-MC02 的 port，要动两台车都在用的板。G5c 还有一个没解决的设计问题：CubeMX 的引脚标签与 `board.hpp` 的名字对不上（`BMI088_ACCEL_CS` 对 `SPI_IMU_ACCEL`；`UART_LINK`、`NVS_PARAM` 这类按用途起的名字 `.ioc` 里没有），只有两块板、很少加新板时不值得为它写生成器。

**Decision**：

1. **取消阶段 B（F407 C 板）**。
2. **G5b、G5c 不做**。以后有新的 ST 板（尤其是第二块 HAL1 板）时再提，到时另登记；DM-MC02 的外设实现留在自己的 `port/`，只共用声明与 `Notifier`（现状）。
3. **总验收"换芯片不改上层"只看 DM-MC01**：G5a 已做到 `src/`、`app/` 零改动，这一项算完成。
4. **G5 只剩 G5a 的余项（CAN2 接设备收发）**，做完 G5 收尾。
5. **阶段 E（框架提取与 MSPM0）不受影响**：MSPM0 是 TI 的芯片，本来就不走 `.ioc`。

**验收**：文档一致——plan.md、architecture.md、tree.md、README.md 不再把 F407、G5b、G5c 当作计划中的工作。

**Alternatives / Rejected**：

- **只做 G5b 的前半（DM-MC02 改成"实现 + 本板映射表"，不抽到 `common`）**：结构与 DM-MC01 对称，也是 G5c 的前提；但 G5c 也不做，剩下的收益只有对称，代价是改两台车都在用的 port 并做两块 DM-MC02 的台架回归。否决。

## Decision-20261215-04（CI 现状与修复：`lint-c` 固定 clang-format 18.1.8，宿主测试、框架独立构建、固件检查放回本仓 `ci.yml`，Accepted）

- **Date**：2026-12-15
- **Status**：**Accepted**。先记录现状（负责人 2026-12-15 要求"更新全部文档"）；第 3 条的两件事负责人 2026-12-15 定（"按你推荐的方式完成就行"），见第 4 条
- **Source**：组织仓对本仓 `ci.yml` 的改动，没有先在本仓登记：
  - #12（2026-12-11）：作业改为引用组织仓 `ZQU-Foray/.github` 的可复用工作流；
  - #14（2026-12-11）：`lint-c` 不再指定 clang-format 版本，改用组织模板统一锁定的版本；
  - #16（2026-12-11）：组织仓（`ZQU-Foray/.github#26`）只留 lint-python、test-python、cxx、ros2 四个公共门禁，删除 `ci-mcu.yml`；本仓去掉 `mcu` 作业，"后续把等价检查落到本仓测试，见 #15"；`ci.yml` 开头写明"本仓专属的检查请在本文件里写 job"。
- **修订**：Decision-20261026-01 设计的 `lint-naming`、`lint-arch`、`host-tests`、`framework`、`firmware` 作业不再由 CI 执行；Decision-20261025-04（clang-format 18）不变。
- **影响范围**：`.github/workflows/ci.yml`；AGENTS.md §6、architecture.md §5.3（v2.25、v2.26）、tree.md、plan.md、框架使用指南 §7 与 §8、`test/host/README.md`。

**Context**：现在的 CI 只有三个作业：

| 作业 | 内容 | 状态 |
|---|---|---|
| `lint-python` | 组织模板：`ruff check`（本仓指定 `--output-format=github`）与 `black --check` | 通过 |
| `test-python` | 组织模板：`pytest` 跑 `git ls-files` 列出的 `*test_*.py`、`*_test.py` | 通过 |
| `cxx / lint-c` | 组织模板装 clang-format 23.1.5（全组织统一锁定），再执行本仓的 `tool/ci/format.py --check` | **失败**：`format.py` 要求 clang-format 18，版本检查不过。自 #14（`2a58e75`）起 `dev` 上每次都失败，到 `f012545` 连续 8 次 |

原来由 CI 做的宿主测试、框架独立构建与 Cortex-M0+ 原子检查、固件构建与依赖图、HAL 回调与接口类符号检查、段大小报告、依赖规则的文本扫描、命名检查，现在都不在 CI 里。12-11 以后合入 `dev` 的提交，靠的是本地检查（plan.md 的进度记录里有每步跑过的检查）。

**Decision**：

1. **文档写 CI 实际做的事**。不在 CI 里的检查改为"合入 `dev` 前由 Lead 在本地跑"，清单在框架使用指南 §7，结果写进 plan.md 的进度记录（12-11 以来的做法）。
2. **格式仍以 clang-format 18.1.8 为准**（Decision-20261025-04）：本地 `format.py --check` 是格式的门槛；CI 的 `lint-c` 失败在负责人定下第 3 条之前不当作格式问题。
3. **待负责人定**：
   - `lint-c` 怎么修：在本仓 `ci.yml` 覆盖 `lint-c-install-run`，固定装 18.1.8；或跟随组织的 23.1.5（要登记决策、做一次全量格式化提交并登记到 `.git-blame-ignore-revs`、`format.py` 的版本检查改为 23、本地工具换版本）；
   - 去掉的检查要不要以本仓自己的作业放回 `ci.yml`（#16 允许），放回哪些。宿主测试、框架独立构建、固件构建与符号检查（要装 Arm 工具链，`.github/actions/setup-arm-gcc` 还在）是最有用的三项。
4. **负责人 2026-12-15 定**：
   - `lint-c`：本仓 `ci.yml` 覆盖组织模板的 `lint-c-install-run`，固定装 clang-format 18.1.8（PyPI），装完核对版本；格式不变；
   - 放回三个本仓作业（写在本仓 `ci.yml` 里，不加到组织仓）：
     - `host-tests`：依赖规则的文本扫描（`arch_check.py scan`）、宿主依赖图、宿主测试；
     - `framework`：在只含框架文件的副本里做宿主构建与依赖图检查，Cortex-M0+ 构建与原子检查；
     - `firmware`：八个 profile 的 Debug 与 Release，编译输出有告警即失败（原 `firmware` 作业不查告警）；固件依赖图、HAL 回调与接口类符号检查、段大小与 `.bin` 的 sha256 写入作业摘要；
   - 命名检查（clang-tidy，要先生成十几个编译数据库）不放回，合入前本地跑。

**验收**：文档与 CI 的实际情况一致；改后的 `ci.yml` 在 `dev` 上全部作业通过。

**Alternatives / Rejected**：

- **跟随组织的 clang-format 23.1.5**：要全量重新格式化、改 `format.py` 的版本检查、换本地工具，收益只是与组织版本一致。否决。
- **命名检查也放回 CI**：要在 CI 里生成十几个编译数据库，作业最慢；命名问题少、本地跑足够。否决。

---

## Decision-20261219-01（底盘关节控制律：舵向二阶 LADRC，轮"力矩前馈 + 一阶 LADRC"，Accepted）

- **Date**：2026-12-19
- **Status**：**Accepted**（负责人 2026-12-18 定方向："力矩 + LADRC 修小误差"，舵向环现在不调 PID；2026-12-19 定第 7–9 条，按建议）。实现与上板验证后补记
- **Source**：负责人 2026-12-18 上车时的要求；同日的架空辨识（plan 进度记录 2026-12-18，数据 `test/data/chassis/`，工具 `tool/debug/chassis_ident_probe.py`、`tool/control/identify_joint.py`）
- **影响范围**：`app/chassis`（关节环 `axis_output()`、`Tunable`、录制）、`infantry_chassis_dm_mc02` 的 `params.hpp`、宿主测试；复用 `estimate::Eso<1>`、`Eso<2>`（Decision-20261106-01），不改 `src/lib` 的接口。细化 Decision-20261202-01 第 1 条的关节层（"轮 TORQUE、舵 POSITION + 舵速前馈"）

**Context**：

- 现在 8 个关节都是 PID：转速模式是速度 PI，位置模式是"位置 P(D) → 速度 PI"串级（Decision-20261128-01、-03）。
- 1 号舵装上轮模块后做 ±0.2 rad 位置阶跃（台架整定的参数）：上升 265–827 ms、超调最多 23%、残差最多 2.6°。原因是库仑摩擦 0.11–0.19 N·m 比速度环比例项能给的（约 0.05 N·m）大，起步与停准都靠积分。
- 测量：GM6020 位置 8192/圈（0.77 mrad），转速按 1 rpm 上报（0.105 rad/s 一档，低速只有 0、±1、±2 档）；M3508 转速是转子 rpm，折到轮侧约 0.0066 rad/s 一档。
- 架空辨识（2026-12-18）：
  - 舵：J 0.00092–0.00101 kg·m²（b₀ 约 1000），Fc 0.11–0.19 N·m，B 约 0.01–0.018，延迟 < 1 ms。落地后 J 不变，摩擦变大（轮胎搓地），要落地重测；
  - 轮（轮侧）：J 0.0031–0.0033 kg·m²（b₀ 约 310，主要是转子），速度相关损耗为主（B 0.16–0.28），延迟 1–3 ms。落地后等效惯量 ≈ J_空 + (m/4)·r²，m、r 未测。

**Decision**：

1. **舵（关节 4–7，位置模式）改二阶 LADRC**，取代"位置 → 速度"串级 PID：
   - ESO 用 `Eso<2>`，**只拿舵角当测量**，舵角速度由 ESO 估（不用电调的转速）；舵向无限旋转，测量在估计值附近展开：y = ẑ₁ + wrap(θ − ẑ₁)；
   - 控制：u₀ = k_p·(θ_r − ẑ₁) + k_d·(ω_r − ẑ₂) + α_r，τ = (u₀ − k_c·f̂)/b₀ + τ_fc；
   - 摩擦前馈 τ_fc = F̂c·tanh(ω_r/ω_s)，按参考角速度算，**这份力矩不送进 ESO**（同 Decision-20261106-01 第 6 条）；
   - 参考：θ_r 是逆解给的舵角（已含就近展开与 ±π 翻转），ω_r 是现有的舵速前馈，α_r 先取 0；
   - k_p、k_d 按闭环带宽 ω_c 给（k_p = ω_c²、k_d = 2ω_c），或用 `lqr_design.py double-integrator`；
   - 抗饱和：ESO 的输入用钳位后的实际力矩；f̂ 的补偿另设限幅。
2. **轮（关节 0–3）改"力矩前馈 + 一阶 LADRC"**：
   - τ = τ_ff + (k_ω·(ω_r − ẑ₁) − k_c·f̂)/b₀，再按现有力矩上限与功率钳位限幅；
   - ESO 用 `Eso<1>`，测量是轮速，输入是钳位后的总力矩（含 τ_ff）；
   - S2（现在的整车速度模式）：ω_r 由车速逆解给，τ_ff 只有摩擦前馈（B̂·ω_r + F̂c·tanh(ω_r/ω_s)）；
   - S4（力控）：τ_ff 由分配层给（模块力 × 轮径 + 惯量与摩擦前馈），LADRC 只修小误差，修正量单独限幅（"小"的大小见待定项）；
   - b₀ 按**落地等效惯量**取：架空时的 b₀ 用到落地，增益偏小几倍（偏软、不失稳），反过来会振荡。
3. **参数**：`Tunable` 每关节加一组 LADRC 参数（b₀、ω₀、ω_c、k_c、补偿限幅、F̂c、ω_s，轮另加 B̂），全是 `float`，走现有的 `sequence` 通道；`Eso::init()` 失败整块拒绝。力矩、转速上限仍是安全参数，只从 `params.hpp` 来。初值：舵 b₀ 1000、ω₀ 200、ω_c 40；轮 b₀ 架空 310（落地待算）、ω₀ 100、ω_c 20。上板再调。
4. **使能与切换**：关节使能、模式切换、调参后不清状态（同 `retune()` 的约定），只有使能那一拍 `reset()` ESO（用测量初始化），避免带着旧扰动估计起步。
5. **录制**：`CaptureSample` 每关节加 f̂（8 个 `float`，148 → 180 B/条，容量照旧 1024 条；`.axi_bss` 余量在实现时核对）。
6. **验证**：
   - 宿主：关节被控对象仿真（辨识得到的 J、B、Fc，含静摩擦黏滞、1–2 拍延迟、编码器与转速量化），场景含阶跃、穿越 ±π、力矩饱和、在线换参数、使能复位；沿用"故意改坏"；
   - 上板架空：舵 ±0.2 rad 阶跃与 PID 对照（上升、超调、残差），轮速度阶跃；
   - 落地：重测舵的接地摩擦，按实测 m、r 定轮的 b₀，在落地状态下定 ω₀、ω_c。

7. **PID 留作对照与退路，不成为历史包袱**（负责人 2026-12-19 定）：
   - 每关节在 `Tunable` 里加一个"控制律"字段（0 PID、1 LADRC），在线可切；切换那一拍清新控制律的状态（PID 清积分，ESO 用测量初始化）；PID 用现有的 `control::PID` 与现有参数，不加新代码；
   - PID 路径冻结：摩擦前馈、舵速前馈、参考限速只加在 LADRC 上，PID 不改、不补测试；
   - 架空验证通过后 `params.hpp` 默认改 LADRC；
   - **S4 验收通过后，一个提交删掉 PID 路径、选择字段与 PID 参数**，写进 plan 的 S4 验收清单。
8. **轮的修正量限幅**（负责人 2026-12-19 定，按建议）：限幅 = max(c₀, k·|τ_ff|)，c₀、k 在线可调。S2（τ_ff 只有摩擦前馈）时 c₀ 取总力矩上限，LADRC 实际是主控制器；S4（分配层给 τ_ff）从 c₀ ≈ 0.3 N·m、k ≈ 0.3 起调。不单按比例：τ_ff ≈ 0 时（匀速、静止）修正量也 ≈ 0，被推、停坡都顶不住。打滑由 S4 的分配层或打滑检测处理，不靠这个限幅。
9. **舵参考的限速**（负责人 2026-12-19 定，按建议）：先不限、只靠力矩钳位上板，录 90° 阶跃的超调与电流峰值；超调明显时改成 PD 里限速 u₀ = k_d·(sat(k_p/k_d·e, ω_max) − ẑ₂)（大误差时按 ω_max 匀速转过去，小误差时就是原来的 PD）；要平滑的 ω_r、α_r 前馈时（MPC 阶段）再考虑跟踪微分器或斜坡。
10. **补充（2026-12-20，实现轮的部分时改第 2 条）**：
   - ESO 的输入由"钳位后的总力矩（含 τ_ff）"改为"钳位后的总力矩减去抵消扰动的那部分前馈"。S2 的 τ_ff 全是摩擦前馈：送进 ESO 后 f̂ 估的是全部摩擦，补偿项 −k_c·f̂/b₀ 已经补满，τ_ff 又补一遍，稳态要求 k_ω·e/b₀ = −τ_ff，留下 e = −b₀·τ_ff/k_ω 的转速误差（前馈越准误差越大）。与第 1 条舵的约定一致。
   - S4 时分配层给的前馈拆开：让轮加速的那份（J·α_r）送进 ESO，抵消地面反力与摩擦的那份（模块力 × 轮径、摩擦前馈）不送，同 Decision-20261220-03 力控组的轮侧修正。
   - 修正量 (k_ω·(ω_r − ẑ₁) − k_c·f̂)/b₀，k_ω = ω_c，按第 8 条限幅；总输出与舵一样钳在关节上限与速度环输出上限的较小者，再受功率钳位。控制律字段与舵相同（0 PID、1 LADRC），手动位置模式下 LADRC 换掉的是内环。
   - 初值：b₀ 按第 3 条取架空的 310（落地偏软、不失稳；整车模型估的落地值约 51，m 21.76 kg、r 0.055 m，落地实测后改；架空时用落地值会振荡，宿主仿真复现过）、ω₀ 200（第 3 条的 100 在架空时太低：轮自带的黏性 B·b₀ ≈ 62 rad/s 接近 ω₀，ESO 跟不上随转速变的这部分，闭环多出约 8 rad/s 的慢极点，阶跃 0.6 s 后还差 1.3%；200 时上升约 200 ms、误差 0.2%，落地与两三拍延迟下都稳）、ω_c 20、k_c 1；B̂、F̂c 先取 0（架空辨识里 Fc 与 B 分不开，交给 ESO）；c₀ 取速度环输出上限 2.46 N·m、k 0.3。录制每条再加 4 个轮的 f̂（舵向底盘 164 → 180 B，全向轮底盘 84 → 100 B）。
11. **补充（负责人 2026-12-21 定，改第 7 条的时机）**：步兵的舵向在 `params.hpp` 里提前默认 LADRC，不等架空验证；轮仍默认 PID，两台车的速度环积分限幅 0.3 → 1.5 N·m。
   - 依据：仿真加上架空实测的摩擦后，请求 0.4 m/s，原默认步兵只有 0.21、哨兵 0.28；改后都到约 0.4。轮不改 LADRC，是因为步兵"小陀螺 + 平移"时四个轮的 LADRC 会互相顶（2026-12-20 的记录）。
   - 上车仍先架空做第 6 条的舵阶跃；不对就在线把 `steer[i].law` 写 0。

**Reason**：

- 舵的主要非线性是库仑摩擦（比把舵转起来要的惯性力矩还大）。有了摩擦前馈，再由 ESO 估掉剩下的，对象近似双积分器，PD 就够；外面再套 PID 会和 ESO 抢着修同一个误差。
- 6020 的转速太粗，撑不起以转速为测量的内环；位置每格 0.044°，二阶 ESO 正好只要位置。
- 轮速测量细（轮侧 0.0066 rad/s 一档），一阶 ESO 够用；力矩前馈承担模型已知的部分（车身加速、摩擦），LADRC 只修残差，S2 与 S4 共用一套关节环。
- b₀ = 1/J 是 ESO 唯一要知道的模型参数，已经辨识出来；延迟小（≤ 3 ms），ω₀ 有余量。

**Alternatives / Rejected**：

- **舵用"内环 LADRC（转速）+ 外环 PID（位置）"**：内环要拿 1 rpm 一档的转速当测量，低速、小误差这一段只能看到几档，会形成极限环；用位置差分代替更粗（1 kHz 下一格就是 0.77 rad/s）。外环 PID 的积分与 ESO 的扰动估计重复。否决。
- **先把串级 PID 调好**：最后要换掉，调参的工作白做。只在 LADRC 落地前确实需要舵向环时，把速度环 kp 加一两档让它能用。推迟（按需）。
- **把摩擦前馈的力矩也送进 ESO**：ESO 会把它当已知输入，估出的扰动里就带着整个摩擦，补偿时要等 ESO 收敛，换向时跟不上。否决。
- **轮用架空的 b₀**：落地后增益偏小几倍。否决（只在架空台架上用）。

**回退**：S4 验收前把控制律字段改回 PID 即可（在线可改）；之后回退到删 PID 之前的提交。

## Decision-20261219-02（运动学库加串联转动链与平面四连杆；步兵云台的模型参数由整车模型生成，宿主测试对照 MuJoCo，Accepted）

- **Date**：2026-12-19
- **Status**：**Accepted**（负责人 2026-12-19："可以开分支并且提交，然后继续写运动学"；目标是负责人 2026-12-19 提出的"把步兵的运动学都写完，实车落地后只需要对齐一些参数"）。接口按本条，实现后补记验证结果
- **Source**：整车模型 `tool/robot_model/`（plan 进度记录 2026-12-19）；Decision-20261215-02（大 yaw、小 yaw、pitch 都由云台主控控制，外挂陀螺仪与小 yaw、pitch 固连）
- **影响范围**：`src/lib/kinematics` 新增 `serial_chain.hpp`、`four_bar.hpp/.cpp`，`lib_kinematics` 改为依赖 `utils_math`；`test/host` 新增单元测试与步兵云台的模型对照；`tool/robot_model` 新增导出脚本。不改能力、topic 与参数结构

**Context**：

- 步兵云台是四级串联：大 yaw → 小 yaw（轴偏 115 mm）→ 折叠臂 → pitch。折叠由小 yaw 上的 4310 经四连杆驱动，传动比非线性，抬到顶是设计的死点锁止位；pitch 的 4310 随 pitch 头转，22T 绕固定在折叠臂上的 48T。
- 各关节的重力矩随其他关节的角度与底盘倾斜变化（折叠角、pitch 角、车身倾斜都会改变力臂），单写 τg·cos(pitch) 不够用；折叠电机的力矩要经四连杆的传动比折算。
- 整车模型已经给出各刚体的关节位置、轴向、质量与质心，MuJoCo 可以算出任意姿态下的重力矩作对照。

**Decision**：

1. **`kinematics::SerialChain<N>`**（`src/lib/kinematics/serial_chain.hpp`，模板、只有头文件）：N 个转动关节串联，每个关节给 q = 0 时关节系在父刚体系里的位置与姿态、关节系里的转轴，每个刚体给质量与质心（刚体系）。提供：
   - `update(q)`：正运动学，算各刚体系在基座系里的位姿；
   - `point()`、`direction()`：刚体上的点、方向换到基座系（枪口、相机、外挂陀螺仪的位置与朝向）；
   - `holding_torque(g)`：给定基座系里的重力加速度向量，算静止时平衡重力的各关节力矩（与 MuJoCo 的 `qfrc_bias` 同号）。基座可以是底盘（g 由底盘 IMU 的姿态给），也可以从大 yaw 起（g 由板载 BMI088 给）。
2. **`kinematics::FourBar`**（`src/lib/kinematics/four_bar.hpp/.cpp`）：平面四连杆，输入关节角 ↔ 输出关节角，同时给传动比 r = d输出/d输入。力矩换算按虚功：输入侧力矩 = 输出侧力矩 × r。传动角接近 0° 或 180° 时（死点附近）正解或反解返回 false，调用方据此把目标限在工作段内。
3. **约定**：库里的关节角是"模型关节角"（q = 0 是 CAD 位姿，正向按转轴右手定则）。电机角 → 模型关节角的符号、零位与减速比属于能力的参数，上车标定；库不管电机。全部单精度，无堆分配、无虚函数。
4. **参数来源**：步兵云台的链参数与四连杆参数由 `tool/robot_model/export_gimbal.py` 从 `model.json` 生成。四连杆的曲柄、连杆（共 44 g）按 CAD 位姿并进小 yaw。这一步只生成到宿主测试（`test/host/unit/kinematics/infantry_gimbal_model.hpp`），同时生成 MuJoCo 算出的对照数据（随机姿态、随机底盘倾斜下的重力矩与外挂陀螺仪位置，四连杆的角度与传动比）；云台能力接入时再进 `params.hpp`（规则 4：参数头只能 include 能力的配置类型）。
5. **暂不接入云台能力**：等外挂陀螺仪的型号与接口、达妙一拖四（plan"云台"各项）。接入时另登记：能力的 Config 怎样带链参数，重力前馈用哪个传感器给 g。
6. **验收**：宿主测试——
   - `SerialChain`、`FourBar` 的手算用例（单摆、平行四边形四连杆、正反解互逆、传动比与数值微分一致、死点返回 false、参数无效拒绝）；
   - 步兵云台：C++ 与 MuJoCo 的重力矩、外挂陀螺仪位置逐项一致，四连杆与 `tool/robot_model/linkage.py` 的扫描一致；
   - 框架独立构建与 Cortex-M0+ 构建照常通过。

**Reason**：

- 链与四连杆是通用结构（哨兵云台、以后的机构都能用），放进框架的运动学库；步兵的数值只是参数。
- 重力矩按刚体逐个累加，质量表核对后只换参数；对照 MuJoCo 能同时查出库的错误与导出脚本的错误。
- 模板加只有头文件：N 在编译期定，数组定长，无堆分配。

**Alternatives / Rejected**：

- **按步兵写死的专用函数（折叠角、pitch 重力矩的拟合公式）**：换质量、换机构都要重新拟合，哨兵用不上。否决。
- **把四连杆做成查表**：要么表大、要么插值误差；四连杆有闭式解，单精度下几十次浮点运算。否决。
- **现在就把链参数写进 `params.hpp`**：能力还没有对应的配置类型，违反规则 4。推迟到接入时。

## Decision-20261220-01（折叠云台的姿态管理 `gimbal::FoldPosture`：折叠两态、小陀螺联锁、双 yaw 分配与跟随夹角；MuJoCo 软件在环跑同一份 C++，Accepted）

- **Date**：2026-12-20
- **Status**：**Accepted**（负责人 2026-12-20：逻辑写进 C++ 能力代码并做软件在环；跟随夹角超限时"大 yaw 限速等底盘"；收起或过渡中收到小陀螺请求"拒绝，保持跟随"；折叠过渡期间"小 yaw 和 pitch 锁在安全位姿"）。已实现，验证结果见 plan 进度记录 2026-12-20
- **Source**：负责人 2026-12-20 看整车模型演示后指出：折叠机构只有完全收起与完全展开两态（展开后四连杆的曲柄与连杆近似共线，顶住折叠臂，重力压不塌）；只有展开时才能小陀螺；底盘与大 yaw 的夹角要限制在一定范围内。Decision-20261219-02（链与四连杆库）、Decision-20261215-02（大小 yaw 由云台主控控制）
- **影响范围**：`app/gimbal` 新增 `fold_posture.hpp/.cpp`（进 `app_gimbal`，`app_gimbal` 加依赖 `lib_kinematics`）；`test/host` 新增 `fold_posture` 单元测试与软件在环程序 `test_infantry_sil`（`NO_TEST`，由 `tool/robot_model/demo_infantry.py` 驱动）。不改现有 `Gimbal`、topic 与参数结构

**Context**：

- 折叠只有两种合法形态：收起（CAD 位姿，电机角 0）与展开（四连杆输出死点附近，电机角约 +154°，折叠角 +61.2°，传动比趋于 0，重力不能反推电机）。中间角度只是过渡，不能停在那里瞄准。
- 小陀螺时离心力与底盘倾斜会让收起的云台头扫到车体，只能在展开锁止后进入；退出小陀螺前不能开始收起。
- 大 yaw 与小 yaw 都是竖直轴：大 yaw 慢、带着整个上装，小 yaw 快、行程有限（线缆）。跟随时底盘把大 yaw 关节角 θ 拉向 0，θ 太大时底盘转得猛、功率与侧翻都不好控制。
- 外挂陀螺仪还没定，现有 `Gimbal` 能力是两轴、按 IMU 闭环，四轴云台能力等它（plan"接入云台运动学"）。这里先把与传感器无关的姿态逻辑做成纯计算的类，软件在环里先用关节空间闭环验证。

**Decision**：

1. **`gimbal::FoldPosture`**（纯计算，零 RTOS，不读时间，`dt` 由调用方给）：输入请求（展开/收起、底盘模式、世界系瞄准 yaw 与 pitch 及其角速度）与测量（底盘世界系 yaw 与角速度、四个关节角与角速度），输出四个关节的目标角与角速度前馈、折叠状态、批准的底盘模式与跟随用的 θ。
2. **折叠状态机**：`STOWED → DEPLOYING → DEPLOYED → STOWING → STOWED`。过渡先**准备**（小 yaw 回中、枪管转到过渡俯仰，大 yaw 照常），到位后**移动**（折叠电机目标按最大速度、最大加速度的梯形曲线走到目标电机角），目标到达且误差在容差内保持一段时间才算完成。过渡中途改请求就从当前曲线位置掉头。收起前若底盘还在转（底盘 yaw 角速度超过阈值），先等它停下。上电（`reset()`）按测量的电机角判定：靠近展开位为 `DEPLOYED`，否则按收起处理（不在收起位就走一次收起）。
3. **小陀螺联锁**：只在 `DEPLOYED` 且请求的是展开时批准 `SPIN`，否则改发 `FOLLOW`；`FREE`、`DISABLED` 原样批准。
4. **双 yaw 分配**：期望的云台相对朝向 h = wrap(瞄准 yaw − 底盘 yaw)。大 yaw 目标 θ* = h，`FOLLOW` 时钳到 ±窗口，再经速度、加速度受限的目标曲线（带角速度前馈），往外转时速度不超过"到允许范围边缘还刹得住"的速度——这就是"大 yaw 限速等底盘"；小 yaw 目标 = wrap(h − 大 yaw 测量值)，钳到小 yaw 行程，所以大 yaw 慢、被钳时枪管朝向由小 yaw 补。窗口按"只收不放"处理：进入 `FOLLOW` 时若 |θ| 已超过窗口（刚退出小陀螺），允许范围取当前 |θ|、目标曲线现在的位置、曲线现在刹车能停下的位置三者中最大的，随底盘追上而收紧（只看 |θ| 不够：往窗口里走时电机可能跑在曲线前面），不会突然把大 yaw 拽回窗口，目标也不会越过允许范围。大 yaw 经滑环可整周转，目标总是展开到测量值附近（误差不超过半圈）；目标与测量差超过失步阈值（默认 90°，电机掉电重上、编码器重新计圈、被拦住后松开）时，目标曲线从测量值重新开始，不去追累计的圈数（负责人 2026-12-20 在演示里点 Reset 后大 yaw 狂转发现）。
5. **pitch**：pitch 关节目标 = 瞄准 pitch（相对底盘平面，低头为正）− 折叠角（由测量电机角经 `FourBar` 正解），钳到当前形态的 pitch 关节范围。过渡期间枪管相对底盘保持"过渡俯仰"（默认水平）：pitch 关节 = 过渡俯仰 − 折叠角，角速度前馈 = −传动比 × 折叠电机角速度。折叠臂抬起时会带着 pitch 头低头，pitch 关节不动的话枪管随折叠角一起低头，整车模型算出折叠到 33° 以后发射上板压进前装甲板约 7 mm；保持水平则全程无干涉，离车体最近约 6 mm（折叠 6° 处，枪管俯仰误差 ±2° 时不少于 5 mm），收起位靠在 TPU 大 pitch 缓冲板上（负责人 2026-12-20 看演示发现碰撞后定）。
6. **参数**：形态目标电机角、折叠的速度与加速度、到位容差与保持时间、跟随窗口、小 yaw 与 pitch 在两种形态下的范围、过渡俯仰、允许开始收起的底盘角速度，加上四连杆参数。初值从整车模型取，形态范围是占位值，待设计者核对；能力接入固件时再进 `params.hpp`。
7. **软件在环**：`test/host/sil/infantry_sil.cpp` 编成宿主程序，经标准输入输出按 1 kHz 一问一答与 MuJoCo 同步：Python 给测量（关节、底盘姿态）与操作请求，C++ 跑 `FoldPosture`、四个关节的 `AxisLoop`（关节空间）加 `SerialChain` 的重力前馈与 `FourBar` 的力矩换算、底盘侧的 `CommandShaper` 与 `kinematics::Swerve` 逆解，回给关节力矩与舵轮目标。舵向、轮速的底层闭环仍在 Python 里用简单 PD 代替。Windows 上用 pip 的 `ziglang`（clang）编译，Linux 照常用 host-tests。
8. **验收**：宿主单元测试覆盖状态机各转移、小陀螺联锁、跟随窗口与"只收不放"、小 yaw 钳位后的朝向补偿、过渡中掉头、上电判定、大 yaw 失步重来、参数无效拒绝；软件在环跑演示剧本：收起时请求小陀螺被拒、展开后批准，跟随时 |θ| 不超过窗口（退出小陀螺后单调收紧），折叠只停在两种形态，关节跟踪误差与抖振有数。

**Reason**：

- 这些约束来自机构本身，换控制律、换传感器都不变，做成纯计算的类可以先在仿真里验证，接上外挂陀螺仪后直接复用。
- 软件在环跑的是要上车的 C++ 代码：上车时只剩参数辨识与行为核对，不用再把 Python 里的逻辑翻译一遍。
- 一问一答的标准输入输出不需要 `extern "C"` 接缝，也不需要平台相关代码。

**Alternatives / Rejected**：

- **只在 Python 演示里写这些限制**：上车还要重写一遍，两份逻辑会分叉。否决（负责人选 C++）。
- **底盘加速追 θ**：θ 越大底盘转得越猛，极端时仍可能超限，功率也不好管。否决（负责人选"大 yaw 限速等底盘"）。
- **收起时收到小陀螺请求就自动展开**：操作手不知道车会突然变形。否决（负责人选"拒绝，保持跟随"）。
- **把姿态逻辑并进现有 `Gimbal`**：`Gimbal` 是两轴、按 IMU 闭环，等外挂陀螺仪再改成四轴；现在并进去要先改它的结构。推迟到四轴云台能力。

## Decision-20261220-02（步兵折叠云台接入固件：四关节能力 `gimbal::FoldGimbal`、达妙 4310 一拖四驱动、小陀螺联锁进仲裁；软件在环改跑这个能力，Accepted）

- **Date**：2026-12-20
- **Status**：**Accepted**（负责人 2026-12-20：先接进固件、按编码器闭环；展开/收起与小陀螺先不绑定遥控；四台 4310 全在 CAN1、ID 1–4；直接写一拖四驱动，量程与角度口径实测后再填）。
- **Source**：负责人 2026-12-20 要求把仿真里验证过的云台控制接进固件，同时给达妙电机刷一拖四固件。
- **影响范围**：
  - `app/gimbal` 新增 `fold_gimbal.hpp/.cpp`（进 `app_gimbal`）；
  - topic：`command.gimbal` 加 `deploy`，`gimbal.state` 加 `spin_permitted`；
  - `command::Arbiter` 加功能 `DEPLOY`，`SPIN` 要 `gimbal.state.spin_permitted` 才批准；`gimbal::Gimbal`（哨兵）发布 `spin_permitted = true`；
  - `driver/motor/dji` 加达妙 4310 一拖四的电调档案与型号；
  - 步兵云台组合根改挂 `FoldGimbal` 与四个关节，参数进 `params.hpp`，模型几何由 `tool/robot_model/export_gimbal.py` 生成到 profile 目录的 `gimbal_model.hpp`；
  - `test_infantry_sil` 改为驱动 `FoldGimbal`（软件在环跑的就是固件里的能力）。哨兵云台的 `Gimbal` 不变。

**Context**：

- 实车云台是四个关节：大 yaw、小 yaw、折叠电机（经四连杆抬起折叠臂）、pitch（4310 经 22T:48T），都是达妙 4310。原步兵组合根是两轴 `Gimbal`，按板载 IMU 在世界系闭环。
- 板载 BMI088 与大 yaw 固连（Decision-20261215-02）；外挂陀螺仪（与小 yaw、pitch 固连）型号未定，所以枪管指向暂时没有直接的世界系测量。
- 姿态逻辑 `FoldPosture`、库 `SerialChain` 与 `FourBar` 已在软件在环里验证（Decision-20261219-02、-20261220-01），但没有接入任何任务。
- 达妙一拖四固件兼容 C620 协议（控制帧 0x200 带 ID 1–4，±16384；反馈 0x200 + ID，每 1 ms 主动上传），4310 上的量程、角度口径、停发是否停没有文档，要实测（[记录](docs/ai/decisions/2026-12-19-达妙一拖四/README.md)）。

**Decision**：

1. **能力 `gimbal::FoldGimbal`**：四个 `device::Joint`（大 yaw、小 yaw、折叠电机、pitch），零 RTOS，只有 `init`/`step`。
   - 输入：`imu.attitude`、`command.gimbal`、`command.chassis`（仲裁批准后的底盘模式）。
   - 状态机与 `Gimbal` 同构：`DISABLED → ENABLING → RUNNING`，姿态无效或过期、关节不可用或故障时四个一起撤销；进入 `RUNNING` 时 `FoldPosture` 按当时的测量复位（停在中间就先收起），控制律清零，瞄准目标取当前枪管指向。
   - 目标：世界系 yaw、pitch，`HOLD`/`RATE`/`ABSOLUTE` 含义与 `Gimbal` 相同；`RATE` 时 yaw 目标离当前枪管指向不超过一个上限（大 yaw 等底盘时不累积），pitch 被形态范围钳住时把钳完的值写回。
   - 出力：`FoldPosture` 给四个关节的目标角与角速度，每个关节一个 `AxisLoop`（关节空间，按编码器闭环），加 `SerialChain` 算的重力前馈（折叠电机乘四连杆传动比），钳到参数与关节能力的较小者。
2. **板载 IMU 的用法**（外挂陀螺仪接入前）：IMU 姿态当作大 yaw 系的姿态，不当枪管姿态；四个关节都按编码器在关节空间闭环（与 Decision-20261215-02 第 4 条一致：小 yaw、pitch 的闭环不用 BMI088 代替）。
   - 底盘世界系 yaw = 大 yaw 系 yaw − 大 yaw 关节角，角速度同理（世界系 z 分量减关节角速度）；
   - 重力前馈的重力方向 = 把世界系重力转到大 yaw 系、再绕 z 转回底盘系；
   - 枪管相对底盘平面的俯仰目标 = 世界系俯仰目标 − 大 yaw 系沿枪管水平方向（小 yaw 角）的倾角，所以底盘倾斜时枪管仍按世界系瞄；
   - 枪管世界系指向 ≈ 大 yaw 系 yaw + 小 yaw，俯仰 = 倾角 + 折叠角 + pitch 关节角。接入外挂陀螺仪时改为直接测量，另登记。
3. **topic**：`command.gimbal` 加 `deploy`（展开请求，只有折叠云台看）；`gimbal.state` 加 `spin_permitted`（`FoldGimbal` 在正在出力、展开锁止且姿态管理空闲时为真，请求收起的那一拍就撤回；`Gimbal` 恒为真）。`gimbal.state` 的 `yaw_joint_rad` 在折叠云台上是大 yaw 关节角，底盘跟随照旧把它拉向 0。
4. **仲裁**：`Function::DEPLOY` 加在最后，`command.gimbal.deploy` 取它；`SPIN` 成立且 `spin_permitted` 时才发 `SPIN`，否则按 `FREE`/`FOLLOW` 的顺序取。`FoldPosture` 内部的联锁保留（双重保险）。步兵 profile 的 `DEPLOY`、`SPIN` 先不绑定：上电保持收起、只能跟随，操作布局负责人定了再填。
5. **一拖四驱动**：复用 `device::DjiMotor`，加电调档案 `Profile::dm4310_one_to_four()`（C620 方言）与型号 `DM4310_ONE_TO_FOUR`。实测前的取值：满量程按 10 N·m（4310 的 TMAX，偏大，实际出力只会比指令小）、位置按输出轴角（减速比 1、上电即绝对）。错误字节（D7）暂不解析。**实测清单做完前不放开安全门**：角度口径、停发是否停、量程与转矩常数、方向、上电是否不用使能。
6. **参数**：`params.hpp` 里四个关节的方向与零点是占位（方向 +1、零点 0），按"CAD 收起位姿 = 关节角 0"上车标定；pitch 关节的外接传动比 48/22；增益、形态范围、跟随窗口取软件在环的值，待上车整定与设计者核对。模型几何（链与四连杆）由 `export_gimbal.py` 生成到同目录的 `gimbal_model.hpp`，不手改；`params.hpp` 只含数据、只 include 能力头（规则 4），所以由组合根把几何并进云台参数。力矩上限台架先取 3 N·m（电机侧，pitch 再乘 48/22；仿真用 7），看过实测再放宽。可调参数登记成组 `fold_gimbal`：存储按"组名.字段名"对键，不与旧两轴云台存下的 `gimbal.*` 撞键。
7. **软件在环**：`test_infantry_sil` 改为构造 `FoldGimbal`，用 `JointLink` 把四个关节接到仿真的电机上，发布 `imu.attitude`（MuJoCo 大 yaw 刚体的姿态与角速度）、`command.gimbal`、`command.chassis`（按仲裁的联锁规则），读回关节力矩。参数仍是测试里的一份（测试不能依赖 `config`），与 profile 的取值手工保持一致。
8. **验收**：宿主测试覆盖 `FoldGimbal` 的使能与撤销、世界系目标换算（底盘倾斜、底盘转动）、重力前馈的方向、`RATE` 的目标上限与 pitch 写回、`spin_permitted`；仲裁的 `DEPLOY` 与 `SPIN` 联锁；一拖四档案的编解码。软件在环 `--check` 各项与上一版一致。五个 DM-MC02 / 三个 DM-MC01 固件 Debug/Release 零告警。
9. **台架实测更正（2026-12-22，负责人同意按实测改驱动）**：4310 一拖四固件并不兼容 C620 协议（[实测记录](docs/ai/decisions/2026-12-19-达妙一拖四/README.md#台架实测结果2026-12-22)）。控制帧 0x3FE、控制值低字节在前；反馈 0x300 + ID、高字节在前；正的控制值让反馈往负走；反馈转速是输出轴 0.01 rpm；角度是输出轴角、上电即绝对（与原假设一致）；停发后保持最后的电流约 0.8 s 才撤力。改法：`protocol::DjiEsc` 的方言加控制值字节序（默认高字节在前，大疆各型号不变）与工厂 `dm_one_to_four()`；`device::DjiMotor::Profile` 加指令方向 `command_sign` 与转速单位 `speed_raw_per_rpm`（默认 +1、1，大疆不变），同一控制帧里字节序不同的电机 `init()` 拒绝。满量程按第 5 条的假设（16384 = 10 N·m，与电机的 TMAX 一致），空转加速测得的每计数力矩（下限 0.51–0.65 mN·m）与之相符；反馈的电流原始值与指令不是同一比例，反馈力矩只看方向与量级。0.8 s 的停发撤力意味着主控死机或断线时电机还会按最后的力矩出力约 0.8 s，安全仍靠主控在锁住时主动发零。

**Reason**：

- 能力只认 `Joint`，驱动换成一拖四只动组合根；仿真跑的是同一个能力，上车只剩标定、辨识与行为核对。
- 外挂陀螺仪未定时，板载 IMU 加编码器已经能给出底盘 yaw、倾角与重力方向，按世界系瞄准不必等。
- 小陀螺联锁放进仲裁：底盘指令只有仲裁发布（一个 topic 一个发布者），由它看云台的许可最直接。

**Alternatives**：

- 在 `Gimbal` 里加可选的关节指针扩成四轴：两种机构的状态机与目标换算差别太大，哨兵会背上用不到的折叠逻辑。
- 先用 MIT 驱动：四台 MIT 一条总线 1 kHz 约 108% 负载，要拆总线或降频；负责人已在刷一拖四固件。

## Decision-20261220-03（步兵底盘力控先在 MuJoCo 做五组对照，Accepted）

- **范围**：负责人确认的 [软件在环验证方案](docs/ai/decisions/2026-12-20-步兵底盘力控MuJoCo验证方案.md)。只在宿主验证，不改变 S1–S6 的上板顺序、实车默认值与功率限制。
- **控制**：P 保留固件速度控制。A、B 分别使用实测轮向的解析投影、带界最小二乘，舵向二阶 LADRC。0 只发动力学前馈，1 额外使用一阶误差 ESO，观测轮速实测减参考，输入上一拍执行力矩减上一拍限幅后前馈。与 Decision-20261219-01 的总扰动方案分开验证。
- **接口**：SIL 内部文本协议同步升级，传入车体反馈、反馈来源与组别，回传分配和观测器诊断。C++ 控制器复用整车状态机、运动学、关节、模拟 CAN 与 ESO。地面参数、接触力只在评测端。实车移植另行评审。
- **补充（2026-12-20）**：加 PL 组（轮速固件 PID + 舵向二阶 LADRC），隔离舵向控制器；比较力分配与轮侧修正以 PL 为基线（[对照报告 §5](docs/ai/decisions/2026-12-20-步兵底盘力控五组对照.md)）。

## Decision-20261220-04（规则 17：同一能力的互斥实现可以各自发布同一个 topic，Accepted）

- **Date**：2026-12-20
- **Status**：**Accepted**（负责人 2026-12-20 同意修正）
- **影响范围**：`tool/ci/arch_check.py` 的 `NODE_PUBLISHERS`、`docs/ai/architecture.md` §4 的发布者约定与规则 17

**Context**：Decision-20261220-02 加了折叠云台 `gimbal::FoldGimbal`，它和两轴云台 `gimbal::Gimbal` 都发布 `gimbal.state`（仲裁的小陀螺联锁读它）。两者在同一个 `app_gimbal` 里，由组合根选一个：步兵装折叠云台，哨兵装两轴云台。规则 17 的文本扫描按源码数发布句柄，报两处，`arch_check.py scan` 从 `8932940` 起失败（当时误报为通过）。

**Decision**：`NODE_PUBLISHERS` 的含义从"每个节点一个发布者"扩为"每个固件一个发布者"，登记 `gimbal.state` 的两个位置 `app/gimbal/gimbal.cpp`、`app/gimbal/fold_gimbal.cpp`。运行期约束不变：同一个固件装了两个时，第二个 `claim_publisher()` 失败，`boot_init()` 随之失败。

**Reason**：两种云台给仲裁的是同一份状态，消息不该按实现拆成两个 topic；新增一个"云台状态转发"能力只为过检查，比登记一行更绕。

## Decision-20261220-05（步兵折叠云台四关节换 LQR + ESO，PID 留作可切换的退路；ESO 的 b₀ 按折叠角查表，由整车模型生成，Accepted）

- **Date**：2026-12-20
- **Status**：**Accepted**（负责人 2026-12-20 定："先把舵向 LADRC 移植进固件，再把云台的控制器换成 LQR + ESO，再做仿真行为验证"；PID 去留、b₀ 来源、ESO 测量三项按建议选定）
- **Source**：Decision-20261106-01 第 8 条（"换控制律另开一条决策"）；底盘对照报告 §5（舵向控制器决定了跟随与对位，云台同样应当按模型设计控制律）
- **影响范围**：`app/gimbal`（新控制律 `JointLqrEso`、`FoldGimbal` 的 `Tunable` 与 `Parameters`、录制不变）、`config/profiles/infantry_gimbal_dm_mc02/{params.hpp,gimbal_model.hpp}`、`tool/robot_model/export_gimbal.py`、宿主测试与软件在环。不改 `src/lib`（复用 `estimate::Eso<1>`），`AxisLoop` 与两轴云台 `Gimbal` 不动

**Context**：

- `FoldGimbal` 四个关节都是 `AxisLoop`（角度 P → 角速度 PI），增益在仿真里手调。零件（`Eso`、`lqr_design.py`、`identify_axis.py`、`identify_joint.py`）都在，Decision-20261106-01 第二部分一直没做。
- 落地目标是"辨识参数填进去就能用"：增益要由物理量算出来。ESO 唯一要知道的模型量是 b₀ = 1/J，而大 yaw、小 yaw、折叠电机的等效惯量随折叠角变化（收起到展开相差数倍），一个常数要么展开时偏软、要么收起时偏硬。
- 云台板装在大 yaw 上：陀螺仪量得到大 yaw 的世界系角速度，量不到小 yaw、折叠、pitch。控制在关节空间进行，关节角速度来自电机反馈（大 yaw 用陀螺换算与用电机反馈是同一个量）。

**Decision**：

1. **控制律 `gimbal::JointLqrEso`**（`app/gimbal/joint_lqr_eso.{hpp,cpp}`），遵守 `AxisLoop` 头注释的九条约定，另在每拍给 b₀：
   - ESO 用 `Eso<1>`，测量是关节角速度；输入按加速度单位给（ESO 的 b₀ 取 1，输入 = b₀(q)·τ），b₀ 每拍随姿态变化时不用重算增益，f̂ 的单位是 rad/s²；
   - 控制：u₀ = k_ω·(sat((k_θ/k_ω)·e + ω_r, ω_max) − ω̂) + α_r，τ = u₀/b₀ − sat(k_c·f̂/b₀, 补偿限幅) + τ_fc；e = θ_r − θ。小误差时就是 LQR 的 u₀ = k_θ·e + k_ω·(ω_r − ω̂)，大误差时按 ω_max 匀速趋近（同 Decision-20261219-01 第 9 条的写法）；
   - k_θ、k_ω 在加速度域给（单位 s⁻²、s⁻¹），由 `lqr_design.py double-integrator` 算或按闭环带宽 ω_c 取 k_θ = ω_c²、k_ω = 2ω_c；b₀ 变化时闭环带宽不变；
   - 摩擦前馈 τ_fc = F̂c·tanh(ω_r/ω_s)，不送进 ESO；ESO 的输入是 `apply()` 收到的力矩（总限幅之后、去掉重力前馈）减去 τ_fc；
   - 参数（全是 `float`）：k_θ、k_ω、ω_max、ω₀、惯量修正系数（= 辨识的 J / 模型的 J，b₀ = 1/(系数·查表 J)，初值 1）、k_c、补偿限幅、F̂c、ω_s。
2. **b₀ 查表**：`export_gimbal.py` 用 MuJoCo 的质量矩阵算四个关节的等效惯量（含转子的 armature；折叠电机按四连杆的速度关系折到电机侧），自变量是折叠电机角，pitch 取"枪管水平"、小 yaw 取 0，写进 `gimbal_model.hpp` 的一张表（9 个点）；脚本同时打印小 yaw、pitch 走全行程时惯量的变化，供判断要不要加维度。板上按当前折叠电机角线性插值，表外钳到端点。
3. **PID 留作退路**（同 Decision-20261219-01 第 7 条）：`Tunable` 每关节加控制律字段（0 PID、1 LQR + ESO），在线可切，切换那一拍清新控制律的状态；`AxisLoop` 冻结；上车验收通过后一个提交删掉 PID 路径、选择字段与 PID 参数。`params.hpp` 默认先用 PID，台架上逐关节切过去，确认后改默认；软件在环默认用 LQR + ESO。
4. **初值**：ω_c 按关节取（大 yaw 45、小 yaw 60、折叠电机 30、pitch 60 rad/s；最初按 20/30/30/30 定，软件在环里瞄准误差与抗推都比 PID 差；提到这组后展开时 yaw 与抗推好于 PID，收起时与小陀螺下的俯仰仍差一些，见实施记录），ω₀ 取 4 倍 ω_c 且不超过 Decision-20261106-01 实测延迟对应的上限，k_c 取 1（小于 1 会留下 (1−k_c)·f̂/ω_c² 的静差，舵向的宿主测试量到过），F̂c 先取 0（没有 4310 的摩擦辨识），上车按 `identify_axis.py` 的结果填惯量修正系数与 F̂c，再在实车上按规则调 ω_c、ω₀。
5. **验证**：宿主单测（阶跃、b₀ 偏差、常值扰动、限幅抗饱和、在线换参数与切换控制律、非有限输入、"故意改坏"）；软件在环跑完整剧本，与 PID 对照瞄准误差、折叠过渡、小陀螺下的稳瞄。

**Reason**：

- 增益在加速度域、b₀ 单独给，"辨识 J → 填 b₀"就自动把力矩增益换对，闭环带宽不随惯量变；这正是"只填参数"需要的结构。
- 查表比板上算质量矩阵便宜（`SerialChain` 只算位姿与重力），而惯量主要随折叠角变；表由同一份整车模型生成，和链、四连杆参数同源。
- 一阶 ESO 用关节角速度：4310 的速度反馈细（浮点上报），比二阶 ESO 只用角度少一拍相位；云台板陀螺量不到下游关节，用不上。

**Alternatives / Rejected**：

- **直接替换、删掉 PID**：两套控制律都没上过实车，没有退路。否决（负责人选退路）。
- **收起、展开各一组 b₀**：过渡中惯量连续变化，两组之间偏差大。否决。
- **每关节一个固定 b₀，靠 ESO 吸收**：b₀ 偏小几倍时 ESO 修正量大、偏大时振荡，相当于把模型误差交给 ω₀。否决。
- **二阶 ESO 只测角度**：丢掉电机速度反馈，多一拍相位滞后。否决。
- **板上算质量矩阵**：要给 `SerialChain` 加惯量参数与递推，收益只是少一张表。推迟。

**回退**：控制律字段改回 0 即回到 PID（在线可改）；代码层面按提交 revert。

## Decision-20261220-06（智能体在 `docs/ai/log/` 写日志并写明身份，用作不同智能体之间的交流，Accepted）

- **Date**：2026-12-20
- **Status**：**Accepted**（负责人 2026-12-20 提出）
- **影响范围**：`AGENTS.md` §5、新目录 `docs/ai/log/`、`tree.md`、`docs/ai/README.md`

**Context**：本仓同时有多个智能体工作（Claude Code、Codex 等）。它们改了什么、执行时定了哪些做法、对别人的工作有什么意见，以前只散在提交信息与对话里。下一个智能体看不到对话，也分不清某个改动出自谁。

**Decision**：
1. 每个智能体修改了项目或敲定了要执行的做法，在 `docs/ai/log/` 写一篇日志，写明自己是哪个智能体（名称、运行方式、模型）。用子代理时由 Lead 写。
2. 一篇一个文件，文件名 `YYYY-MM-DD-<智能体>-<主题>.md`。只追加：不改别人的日志，回应就新写一篇并注明回应哪篇；自己的写错了，在末尾加补记。
3. 日志不代替 decision.md 与 plan.md：影响架构的仍先登记决策，进度仍只写 plan。日志里的"决定"只是执行时的做法，冲突时以 decision.md 与负责人为准。
4. 格式与规矩见 `docs/ai/log/README.md`，AGENTS.md §5 写入要求，所有智能体开工前都会读到。

**Reason**：
- 一篇一个文件，并行写不会冲突（AGENTS.md §5 禁止同一文件并行写）。
- 只追加，保留了各智能体的原话，交流可以追溯。
- 写明身份，负责人审阅时能分清来源。

## Decision-20261221-01（外挂陀螺仪链路：解算在陀螺仪上，经 RS485 单向推姿态与角速度；帧层复用板间链路，消息编解码进框架，主控侧新增 `imu_link` 能力与 `imu.head_attitude`，Accepted）

- **Date**：2026-12-21
- **Status**：**Accepted**（负责人 2026-12-21：解算在外挂陀螺仪的主控上做、只收解算后的数据；用 485，陀螺仪的 485 芯片没有 DE 引脚；陀螺仪主控 HPM5361IEG1，固件复用框架但不在本仓；走线不经过滑环；有恒温与 NTC；"先做文档，代码写进 notes 让别人做，再验收"）
- **Source**：Decision-20261215-02 第 5 条（外挂陀螺仪的接口与输出待定）；Decision-20261202-02（板间链路的帧层）；评估与协议见 `docs/ai/decisions/2026-12-21-外挂陀螺仪链路/`
- **影响范围**：
  - 框架：新增 `src/driver/protocol/imu_link`；DM-MC02 的 port 与 board 加 USART3（生成区不动，CubeMX 已配好 USART3 的 485、DMA 与中断）；
  - 产品：新增能力 `app/imu_link` 与 topic `imu.head_attitude`；`arch_check.py` 的 `WHITELIST["app"]`、`NODE_PUBLISHERS`；`infantry_gimbal_dm_mc02` 的组合根与参数；
  - 工具与数据：`tool/imu_link/make_golden.py`、`test/data/imu_link/golden_v1.txt`。

**Context**：实车云台头（小 yaw、pitch）要用外挂陀螺仪闭环，它还没有实物。陀螺仪由 BMI088 与 ICM-42688P（华轩阳 HXY，与 TDK 同型号但寄存器不兼容）组成，有自己的主控 HPM5361，固件也由我们写，所以协议可以先定，让陀螺仪适配。陀螺仪一侧的 485 收发器没有 DE 引脚（自动方向或全双工，型号待核对）。

**Decision**：
1. **分工**：双 IMU 驱动、恒温、融合都在陀螺仪的主控上做；云台主控只接收、检查、换算安装方向、发布，不再解算。
2. **物理层**：云台板 USART3 的 RS485，8N1，默认 1 Mbps，两边波特率都是参数。v1 只有陀螺仪 → 主控一个方向，主控不发任何字节；主控 → 陀螺仪的命令类型 `0x18`–`0x1F` 预留，启用时升版本另行登记。
3. **帧层**：复用板间链路的帧层（`5A A5`、版本、类型、长度、u16 序号、CRC-16/MCRF4XX），本协议用类型 `0x10`–`0x1F`，与板间链路不重叠。
4. **消息**：姿态帧（`0x10`，36 B，每个融合输出一帧，默认 1 kHz）带融合序号、模块系 → 世界系的四元数、模块系角速度（已扣零偏）、采样到发送的延迟与状态位；状态帧（`0x11`，44 B，10 Hz）带版本、推流率、三个温度、恒温设定与加热占空比、零偏估计、状态位与传感器错误计数。字节布局、检查顺序与范围以协议说明与标准帧为准。
5. **代码位置**：
   - 消息编解码与检查放在框架的 `src/driver/protocol/imu_link`，陀螺仪固件复用框架时用同一份，规则"链路协议只在一处编解码"照旧成立；
   - 标准帧由 `tool/imu_link/make_golden.py` 只照协议说明独立生成；
   - 主控侧能力 `imu_link::ImuLink` 放在 `app/imu_link`：收字节、解码、检查、数丢帧、按 profile 的安装方向换到云台系，发布 `imu.head_attitude`（类型沿用 `topics::imu::Attitude`），链路统计留在能力的报告里给调试器看。
6. **云台怎样用**按 Decision-20261215-02 第 3 条，另做；本条只到"`imu.head_attitude` 在实车上有数据"为止。哨兵云台的接入等它的外挂陀螺仪到了再做。
7. **实现方式**：主控侧代码由负责人安排的人照 `notes/外挂陀螺仪链路指引.md` 写（个人笔记，不入 git），Claude 验收；陀螺仪固件在另一个仓库。

**Reason**：
- 解算放在陀螺仪上，云台主控少一份解算，双 IMU 的冗余判断也在离传感器最近的地方做。
- 帧层已经在同样的 485、1 Mbps 上验证过。消息层放在框架，是为了两个仓库共用。
- 姿态与角速度都给，是因为闭环要角速度，差分姿态会放大噪声。
- 单向推流避开了自动方向收发器的切换问题。

**验收**（主控侧实现）：
- 标准帧逐字节一致；
- 宿主测试覆盖：检查顺序、丢帧与重复、回绕、超时、安装方向换算、插反的板间链路帧；
- `arch_check`、命名、格式检查通过；八个固件 Debug/Release 零告警，`infantry_gimbal_dm_mc02` 段大小有记录；
- 上板项等硬件：示波器看波形、连续 10 min 零坏帧、静止时 yaw 漂移量级。

**Alternatives / Rejected**：
- **主控自己解算（陀螺仪只发原始数据）**：双 IMU 原始数据 1 kHz 要的带宽更大，恒温与冗余判断也不在传感器旁边；负责人定解算在陀螺仪上。
- **只发欧拉角**：转动顺序要另外约定，yaw 跨 ±180° 会跳，不好叠加安装方向；改发四元数。
- **int16 定标的紧凑格式**：1 Mbps 下用不着；收发器只到 500 kbps 以下时再考虑。
- **CAN**：负责人定用 485；云台板 CAN1 已给达妙电机。

## Decision-20261221-02（哨兵三关节云台能力 `gimbal::DualYawGimbal`；双 yaw 分配从 `FoldPosture` 抽成 `gimbal::YawSplit` 两种云台共用；哨兵云台固件换装三台 4310 一拖四，Accepted）

- **Date**：2026-12-21
- **Status**：**Accepted**（负责人 2026-12-21：按步兵的进度推进哨兵仿真，哨兵没有折叠机构；三个云台关节都是 DM-J4310，经同步带 48T:48T（1:1），ID 还没分配，"可以按照步兵那样配，只是少了个折叠电机"；同意把固件换成 `DualYawGimbal`）
- **Source**：负责人 2026-12-21 给出哨兵整车 CAD 导出；Decision-20261215-02（大小 yaw 都由云台主控控制）；Decision-20261220-01、-02、-05（步兵的姿态管理、四关节能力与 LQR + ESO）
- **影响范围**：
  - `app/gimbal` 新增 `yaw_split.hpp/.cpp`、`dual_yaw_gimbal.hpp/.cpp`（进 `app_gimbal`）；`fold_posture` 改为调用 `YawSplit`；
  - `tool/ci/arch_check.py` 的 `NODE_PUBLISHERS`：`gimbal.state` 登记第三个位置 `app/gimbal/dual_yaw_gimbal.cpp`（按 Decision-20261220-04，同一固件只装一个）；
  - 宿主测试 `dual_yaw_gimbal_*`、`sentry_gimbal_model`、`sentry_sil_protocol`；`test_sentry_sil` 与 `tool/robot_model` 的哨兵脚本；
  - `config/profiles/sentry_chassis_dm_mc01/params.hpp`：轮心与轮径改为 CAD 量取值，加轮 LADRC 的参数块（默认仍是 PID）；
  - `sentry_gimbal_dm_mc02`：组合根改挂 `DualYawGimbal` 与三台 DM-J4310 一拖四（驱动由 `driver_motor_dm` 换成 `driver_motor_dji`），参数组改名 `dual_yaw_gimbal`，profile 加生成的 `gimbal_model.hpp`。

**Context**：

- 哨兵云台是大 yaw、小 yaw、pitch 三个关节，没有折叠；板载 IMU 与大 yaw 固连（Decision-20261215-02）。原组合根是两轴 `Gimbal`（小 yaw、pitch 两台 4310 MIT），在台架上用着。
- 步兵 `FoldPosture` 里的双 yaw 分配（跟随窗口只收不放、大 yaw 目标曲线的速度与加速度限制、窗口边缘提前刹车、失步重来、小 yaw 补偿）与折叠无关，哨兵要的是同一套逻辑。

**Decision**：

1. **抽出 `gimbal::YawSplit`**：`FoldPosture` 中双 yaw 分配的状态与计算原样搬到 `YawSplit`（`step_big_yaw` 给大 yaw 目标与跟随窗口，`small_yaw` 给小 yaw 目标与补偿），`FoldPosture` 持有一个并调用。纯重构：步兵 `test_infantry_sil` 改前改后同一串闭环输入 8 万拍逐字节相同（覆盖折叠四个状态、跟随与小陀螺、复位）。
2. **能力 `gimbal::DualYawGimbal`**：三个 `device::Joint`，零 RTOS，只有 `init`/`step`，与 `FoldGimbal` 同构：
   - 输入 `imu.attitude`（当大 yaw 系）、`command.gimbal`、`command.chassis`；状态机 `DISABLED → ENABLING → RUNNING`，姿态无效或过期、关节不可用或故障时三个一起撤销；
   - 由 IMU 与大 yaw 关节角推出底盘 yaw、底盘系重力与沿枪管的倾角；世界系瞄准，`YawSplit` 分配大小 yaw，pitch 目标扣倾角后按范围钳住并写回；
   - 每个关节在 `AxisLoop` 与 `JointLqrEso` 之间在线可切（`law`），重力前馈按 `SerialChain<3>` 用测量角算；LQR 的 b₀ 用常数惯量（零位值）：模型算出小 yaw、pitch 走全行程（第 3 条的范围）时三个关节的等效惯量最多变 11%、33%、0%，在 ESO 对 b₀ 偏 ×0.5–×2 的测试范围内，不查表；
   - `gimbal.state` 的 `spin_permitted` 在出力时为真（没有折叠联锁），`yaw_joint_rad` 是大 yaw 关节角。
3. **固件装配**：`sentry_gimbal_dm_mc02` 按步兵的方式配：CAN1 三台 DM-J4310 刷一拖四固件，ID 大 yaw 1、小 yaw 2、pitch 3，传动比 1；零点、方向是占位，上车标定；一拖四实测清单做完前不放开安全门（同 Decision-20261220-02 第 5 条）。
   - 链与零位惯量由 `export_sentry_gimbal.py` 生成到 profile 的 `gimbal_model.hpp`，组合根并进参数；
   - 小 yaw、pitch 的范围由 `tool/robot_model/clearance_sentry.py` 用 CAD 原始网格量出（零件干涉，不含线缆）：小 yaw 撞块约 ±76°，取 ±1.2 rad；pitch 撞块约 −46.4° … +12.2°，每边收约 0.05 rad 取 −0.76 … +0.16 rad。小 yaw 转过约 70° 后 pitch 能低头的范围变小，所以两个范围一起定；
   - 增益、跟随窗口取软件在环的值，力矩上限台架先取 3 N·m（仿真 7），控制律默认 PID；参数组 `dual_yaw_gimbal`，不与两轴云台存下的 `gimbal.*` 撞键；
   - 负责人 2026-12-21 在问到"大 yaw 电机定下来以后是否同意换装"时答"可"，并在同一条回复里给了电机与传动，所以这次一起换。台架上原来两台 MIT 模式的 4310 要改刷一拖四固件才能用。
4. **软件在环**：`test_sentry_sil` 跑 `DualYawGimbal` 与 `OmniChassis`（底盘参数是 profile 的快照，`export_chassis.py --robot sentry` 生成），`demo_sentry.py` 只当操作手与底层。云台参数在 `sentry_sil.cpp` 开头（测试不能依赖 `config`）。

**Reason**：

- 双 yaw 分配是两种云台共同的、在仿真里反复修过的逻辑，复制一份会让两边的修正分叉；抽成一个类后各自只剩形态相关的部分。
- 不把哨兵塞进 `FoldGimbal`（折叠关节可选）：折叠的状态机、联锁与四连杆折算会成为哨兵用不到的分支，参数也会多出一半无意义的项。

**Alternatives**：

- 两轴 `Gimbal` 扩成三轴：它按 IMU 在世界系闭环两个轴，与按编码器在关节空间闭环、IMU 只给大 yaw 系的做法不同，改动面比新能力大。
- 大 yaw 没接时先保留两轴 `Gimbal`：台架两台 4310 能接着调，但上车要再换一次组合根与参数组，负责人选了现在换。

## 待登记

- 分支保护的具体设置（组织规范 §6.1、§10，负责人在 GitHub 上操作后补记）。
- 契约 v1 冻结记录（P3a 结束时）；TM4C、AM26x port 的启动条件与编译器选择（Q13）。

## Decision-20261222-01（遥控改为四个三档拨杆的布局；仲裁加"底盘锁住"功能与 `engage_requires_fire`，遥控下自瞄档即接管，Accepted）

- **Date**：2026-12-22
- **Status**：**Accepted**（负责人 2026-12-22：实车的遥控是 ET08A + RF206S，只有 8 个通道；比赛用官方客户端的键鼠，遥控只分配调试必需的功能；同意按下面的布局改，先用 ET16S 按同样的通道测）
- **Source**：负责人 2026-12-22 的说明与确认；Decision-20261105-03 的"开了自瞄、并且按住开火，自瞄才接管"是按有自复位按键的遥控定的，本条只对遥控改这一点（参数默认仍是原规则）
- **影响范围**：
  - `app/command/arbiter`：`Function::CHASSIS_LOCK`（运行中成立时底盘指令 DISABLED，云台照常；`FUNCTION_COUNT` 由 6 变 7）、`Parameters::engage_requires_fire`（默认 true，保持原规则）、`Report::chassis_locked`；
  - `infantry_gimbal_dm_mc02`、`sentry_gimbal_dm_mc02` 的 `REMOTE` 与 `COMMAND`；
  - 宿主测试 `arbiter_chassis_lock`、`arbiter_engage_without_fire`，`sentry_sil_remote`、`sentry_sil_link` 与 `tool/robot_model` 的合成遥控（`sbus_source.py`）按新通道改；
- **Decision**：
  1. 通道（从 1 数）：1–4 是右摇杆左右、右摇杆上下、左摇杆上下、左摇杆左右（RadioLink 默认的副翼、升降、油门、方向）；5–8 是拨杆 1–4，都是三档，原始值大的一档记作上。
  2. 拨杆 1 运行：上档全部运行，中档只开云台（`RUN` 与 `CHASSIS_LOCK` 同时成立），下档停止。放开安全门仍要看到 `RUN` 的上升沿（先拨到下档）；中、上之间切换不算新的放开。急停靠拨杆，不用旋钮：旋钮拧回门限太慢，停在门限附近还会抖。
  3. 拨杆 2 底盘：上跟随、中不跟随（`FREE`）、下小陀螺（`SPIN`，仍要云台许可）。
  4. 拨杆 3 瞄准：上自瞄并开火（`AUTO_AIM` 与 `FIRE`）、中自瞄（`AUTO_AIM`）、下手动。ET08A 没有自复位按键，"按住开火才接管"做不出来，两台车的 profile 设 `engage_requires_fire = false`：自瞄档、PC 目标有效、在接管范围内就接管。以后接键鼠时可以按需改回。
  5. 拨杆 4：步兵是折叠（上展开，中、下收起）；哨兵留给导航接管，导航的指令通路还没有，暂不绑定。
  6. 旋钮与微调不分配功能。接收机的失控保护设成拨杆 1 在下档；固件也把失控保护当作遥控断开。
- **后果**：2026-12-22 之前录的 SBUS 文件是旧布局，`drive_sentry.py --replay` 不能再用来核对；ET08A 到手后要按 §1 的方法在板上复核每个通道的方向与档位。

## Decision-20261222-02（`gimbal.state` 加 `spin_pending`；仲裁的小陀螺请求被拒绝或撤回后要重新拨，正在展开期间的请求等展开完直接批准，Accepted）

- **Date**：2026-12-22
- **Status**：**Accepted**（负责人 2026-12-22：小陀螺被拒绝后要不要重新拨，选"只在转着时被撤回、使能时拨杆已在小陀螺档这两种情况要求重新拨，展开途中拨的请求等锁止后自动开转"）
- **Source**：Codex 2026-12-22 的二次复审（步兵折叠与小陀螺联锁的 A、B 两条复现）与 `fix/fold-lock` 的回归：一律要求重新拨时，操作手在展开途中拨的小陀螺会作废，展开完还得再拨一次
- **影响范围**：
  - topic：`gimbal.state` 加 `spin_pending`（现在不许小陀螺，但正在正常展开、展开完就许可）。`FoldGimbal` 在正在出力、不在激励、折叠为 `DEPLOYING` 时为真；`DualYawGimbal` 与 `Gimbal` 没有折叠，恒为假；
  - `app/command/arbiter`：小陀螺请求在不能批准时（不在运行、只开云台、关节角不可信、底盘被激励禁止、云台不许可）记为被拒绝，要拨开再拨回来才重新批准；例外是运行中云台报 `spin_pending`，这时请求只是等着，云台一许可就批准。小陀螺仍只在云台许可时发出；
  - 宿主测试 `arbiter_spin_latch`、`fold_gimbal_spin_permitted`、`infantry_sil_remote`。
- **Decision**：
  1. 正在转的时候许可被撤回（折叠失去锁止、开始收起、云台撤力），退回跟随或不跟随，拨杆还在小陀螺档也不再自己转。
  2. 运行拨杆拨上、只开云台切回全部运行、关节角恢复可信的时候，小陀螺档已经拨着的，要重新拨。哨兵同样适用。
  3. 展开途中（包括收起中途掉头再展开）拨的小陀螺不算被拒绝：展开完成、到位保持确认锁止的那一拍起批准。等的期间云台不再报 `spin_pending`（例如改成收起、云台撤力），就按被拒绝处理。
  4. 收起时拨的、折叠偏离锁止时拨的，都按被拒绝处理。
- **后果**：操作手要知道"小陀螺没转"时先拨开再拨回来；调试时看 `FoldGimbal::Report` 的 `spin_permitted`、`spin_pending` 与 `lock`。

## Decision-20261222-03（`gimbal.state` 加 `follow_permitted`；云台没在出力或折叠在过渡中时，仲裁把底盘跟随降成只平移，Accepted）

- **Date**：2026-12-22
- **Status**：**Accepted**（负责人 2026-12-22：云台撤力后底盘"只许平移、不许转"；叠加故障复查 B–G 五项都按推荐做）
- **Source**：Codex 2026-12-22 的叠加故障复查（`docs/ai/decisions/2026-12-22-步兵与哨兵叠加故障安全复查/`）E、F 两条，Claude 在 `dev@0f20091` 上复现：
  - E：步兵小陀螺已被拒绝时，跟随照样让底盘在收展过程中转到约 2 rad/s（0.6 rad/s 只是"等底盘停转"阶段的离开条件，过渡全程不限）；
  - F：小 yaw、pitch、折叠任一反馈中断或姿态停止更新时云台整组撤力，底盘继续跟随；撤力的大 yaw 被底盘带着走，跟随一直追（步兵末速 1.96 rad/s）。
- **影响范围**：
  - topic：`gimbal.state` 加 `follow_permitted`（云台允许底盘跟随旋转）。`DualYawGimbal`：正在出力时为真；`FoldGimbal`：正在出力且折叠不在过渡中（姿态管理的阶段为 IDLE）时为真；`Gimbal`：使能完成之后为真；
  - `app/command/arbiter`：运行中 `follow_permitted` 为假时，FOLLOW 降成 FREE（wz = 0，只平移）；SPIN 仍只看 `spin_permitted`（这几种情况下本来就不许可）；
  - `app/gimbal/fold_posture`：折叠移动阶段底盘实际转速超过 `spin_stop_rate`（0.6 rad/s）也按跟不上处理，曲线停在当前位置，降下来再走；
  - 宿主测试 `arbiter`、`fold_gimbal`、`dual_yaw_gimbal`、`fold_posture`。
- **Decision**：
  1. 云台撤力（关节故障、姿态失效、急停之外的停机）时，底盘只许平移、不许转，操作手可以把车开回去；整车停与否仍由安全门与大 yaw 关节可信决定（大 yaw 不可信时底盘照旧 DISABLED）。
  2. 步兵折叠从下发收展指令到完成目标（等底盘停转、准备、移动、到位保持、中途掉头），底盘不跟随旋转；外力带转超过 0.6 rad/s 时折叠暂停。
- **后果**：步兵收展期间横推云台，底盘不会跟着转；完成后恢复跟随。云台撤力后操作手看到的是"车能走、不跟随"。

## Decision-20261222-04（遥控改为两个三档、两个两档拨杆；底盘拨杆去掉"不跟随"，Accepted）

- **Date**：2026-12-22
- **Status**：**Accepted**（负责人 2026-12-22：新到的遥控器四个拨杆是两个三档、两个两档；确认按下面的分配改）
- **Source**：负责人 2026-12-22 的说明与确认；修订 Decision-20261222-01 的第 1、3、5 条，其余照旧
- **影响范围**：
  - `infantry_gimbal_dm_mc02`、`sentry_gimbal_dm_mc02` 的 `COMMAND`（去掉 `FREE` 的绑定）与注释；`REMOTE` 的通道与门限不变；
  - `infantry_sil_remote`、`infantry_sil_link`、`sentry_sil_remote` 与 `tool/robot_model/sbus_source.py` 里用底盘拨杆中档测"不跟随"的步骤；
  - 标定流程的遥控布局表。
- **Decision**：
  1. 通道（从 1 数）不变：5 运行、6 底盘、7 瞄准、8 拨杆 4。遥控器上把两个三档拨杆分到通道 5、7，两个两档拨杆分到通道 6、8。
  2. 运行（通道 5，三档）与瞄准（通道 7，三档）照旧。运行的中档"只开云台、底盘锁住"是标定的前提（单关节激励要求底盘指令 DISABLED），不能去掉。
  3. 底盘（通道 6，两档）：上跟随、下小陀螺。遥控上不再有"不跟随"（`FREE` 不绑定）：比赛里基本只用跟随与小陀螺，云台撤力或折叠收展时仲裁本来就自动降成只平移（Decision-20261222-03）。小陀螺被拒绝后的"重新拨"就是拨到上档再拨回下档。
  4. 拨杆 4（通道 8，两档）：步兵上展开、下收起；哨兵仍留给导航接管。
  5. 固件里拨杆按原始值判档：低于下门限、高于上门限是两端，中间是中档。两档拨杆要实测两端的原始值都落在门限外；有一档落在中间（会被当成中档）时改遥控器的输出或改 `REMOTE` 的门限。
- **后果**：要"不跟随"只能改 profile 绑定（例如哨兵的拨杆 4）；SIL 与合成遥控里不再有拨杆给出的 `FREE`，剧本模式代仲裁时照样能发 `FREE`。

## Decision-20261223-01（`gimbal.state.spin_pending` 覆盖展开完成后的首次锁止确认，Accepted）

- **Date**：2026-12-23
- **Status**：**Accepted**（负责人 2026-12-23 要求修 Codex 复审第 2 条"展开锁止的连续计时"；本条按 Decision-20261222-02 第 3 条"展开途中拨的小陀螺等展开完直接批准"的原意细化，不改变它的规则）
- **Source**：Codex 2026-12-23 两车故障恢复与折叠锁止复审第 2 条；修复后到位保持与锁止确认可能不在同一拍完成
- **影响范围**：
  - `app/gimbal/fold_posture`：到位保持期间按锁止的确认窗口连续计时，不再在保持完成时把锁止计时置满；`Output` 加 `awaiting_lock`；
  - `app/gimbal/fold_gimbal`：`spin_pending` 由"折叠为 `DEPLOYING`"改为"折叠为 `DEPLOYING`，或刚展开完成、首次锁止还在确认（`awaiting_lock`）"；topic 字段不变，含义扩大；
  - 宿主测试 `fold_posture`。
- **Decision**：
  1. 展开的到位保持期间，锁止计时按锁止的确认窗口（展开侧上沿取界限）连续累计，出窗口清零；保持完成时已经待够的那一拍锁止，否则回到窗口后再连续待满 `settle_time_s`。
  2. 展开完成后到首次锁止之间也报 `spin_pending`，最长 `settle_timeout_s`；超时没锁止就不再报，仲裁按被拒绝处理（要重新拨）。
  3. 锁止过之后再撤销、重新使能时已在展开位，仍按 Decision-20261222-02 第 1、2 条要求重新拨。
- **后果**：正常展开（保持期间一直在窗口里）批准时刻不变；保持期间越过展开侧界限的，批准推迟到回窗口后连续 `settle_time_s`。


## Decision-20261223-02（`hal::os::Freshness`：数据新鲜度超时锁存，Accepted）

- **Date**：2026-12-23
- **Status**：**Accepted**（负责人 2026-12-23 要求修 Codex 复审第 3 条"时刻回绕后旧数据重新算新鲜"）
- **Source**：Codex 2026-12-23 两车故障恢复与折叠锁止复审第 3 条；`Microseconds` 按 2^32 µs（约 71.6 分钟）回绕，只比时刻差的新鲜度判断在断更足够久以后会重新成立
- **影响范围**：
  - `src/hal/os/clock.hpp`（契约，只增不改）：加 `constexpr` 的 `Freshness`，无平台实现；
  - 用到"最近收到时刻 + 超时"判新鲜的地方改用它：`driver/motor/joint`（指令超时改为锁存）、`driver/motor/dji`、`driver/bmi088/bmi088_heater`、`app/actuator/safety_gate`、`app/command/arbiter`（操作输入、PC 目标）、`app/remote`、`app/board_link` 四端、`app/chassis`（整车指令、姿态、功率计）、三种云台（姿态、指令）、`app/referee`；
  - 宿主测试 `hal_os_mock`、`dji_motor`、`remote`、`arbiter`。
- **Decision**：
  1. `Freshness` 记最近一次收到的时刻；`update(timeout, now)` 在过期时锁存为失效，只有下一次 `mark` 才恢复；`fresh()` 是不锁存的只读判断，给 `const` 的查询用。
  2. 年龄按无符号差算，差值不小于 2^31 µs 的当作"晚于 now 的时间戳"（接收中断在本轮取好 now 之后才写入），年龄取 0；所以 `update` 必须每轮都调、间隔小于 2^31 µs，不能只在收到数据时调。
  3. 新代码凡是"多久没收到就作废"的判断都用 `Freshness`；状态内的事件计时（使能、对位、按住时长、应答超时）与周期定时不在此列，它们回绕时只会多等，不会把旧数据当新的。
  4. 达妙驱动不改：链路超时会退回核对阶段，要等新的寄存器应答才回到 READY，本身就是锁存。
- **后果**：断更超过一个超时的数据一直作废，跨过时刻回绕也不会重新生效；正常收发与超时时刻不变。

## Decision-20261223-03（底盘手动指令的租期与作废，Accepted）

- **Date**：2026-12-23
- **Status**：**Accepted**（负责人 2026-12-23 要求修 Codex 第二轮复审"手动辨识中断后，旧指令能跨越一次锁门"，租期取 300 ms）
- **Source**：Codex 2026-12-23 第二轮复审：调试器只写一次手动指令后停写，安全门锁住再解锁，旧指令重新生效；调试器断开时板上没有期限
- **影响范围**：
  - `app/chassis`：`Parameters` 加 `manual_lease_us`（默认 0 = 不限）；`Report` 末尾加 `manual_revoked_count`；
  - 两台底盘的 profile 与 SIL 参数取 300 ms；
  - 调试器一侧：`tool/debug/chassis_ident_probe.py` 等待时每 100 ms 续租、见到作废就停；新增 `chassis_manual_probe.py` 代替在 EmberProbe 里手写手动指令；
  - 宿主测试 `chassis_vehicle_manual_revoke`、`chassis_vehicle_manual_lease`，SIL 加 `detach` 命令。
- **Decision**：
  1. 手动指令（`command_`）在两种情况下作废：任一关节被安全门禁止（锁住）；`manual_lease_us` 不为 0 且这么久没有被接受的新 `sequence`。
  2. 作废时板上把 `command_.enable` 清成 0、`manual_revoked_count` 加 1，退回整车模式的判断。只加 `sequence` 的续租不会让它复活，要调试器重新写 `enable = 1` 再加 `sequence`。
  3. 续租就是 `sequence` 加 1、内容不变；内容不变时不复位控制环。调试器要按比租期短得多的间隔续租（工具取 100 ms）。
- **后果**：调试器停写或断开，手动出力在租期内停下；锁过安全门的手动指令不会在解锁后自己恢复。在 EmberProbe 里手写手动指令只能动 0.3 s，手动转关节改用 `chassis_manual_probe.py`。

## Decision-20261223-04（单关节激励的终点、途中姿态复查与折叠激励的 pitch 补偿，Accepted）

- **Date**：2026-12-23
- **Status**：**Accepted**（负责人 2026-12-23 要求修 Codex"关节角与台架辨识复查"的三条）
- **Source**：Codex 2026-12-23 关节角与台架辨识复查：默认折叠慢摆定住 pitch，模型里相机固定板压进硬缓冲板；激励终点套用了测量容差，步兵折叠能指到四连杆死点外、哨兵 pitch 能指到 +0.20 rad；pitch 激励只在开始时看折叠姿态；底盘手动指令在被测关节掉线恢复后接着执行
- **影响范围**：
  - `app/gimbal/joint_excitation`：终点（起点 + 幅度）按范围严格检查，起点与运行中的测量值仍带 0.05 rad 容差；`swing_blocked`、`pulse_blocked` 每拍复查，途中被挡住报 `POSTURE_BLOCKED`；
  - `app/gimbal/fold_posture`：加 `leaving_deployed()`（锁止的撤销区，锁止判断改用它）；
  - `app/gimbal/fold_gimbal`：折叠激励时 pitch 目标随折叠反着转；pitch 摆动每拍看折叠在不在撤销区；pitch 力矩脉冲要折叠在展开到位窗口里连续待够 `settle_time_s`；
  - `app/chassis`：关节故障按关节记，手动指令期间有关节新出现掉线或出错就作废（补 Decision-20261223-03 第 1 条）；
  - 步兵云台模型：`tool/robot_model/export_gimbal.py` 的折叠电机惯量改按 pitch 反转算，重新生成 `config/profiles/infantry_gimbal_dm_mc02/gimbal_model.hpp` 与 `test/host/unit/kinematics/infantry_gimbal_model.hpp`（只变折叠电机一列）；`ident_gimbal.py` 的折叠真值同样算。
- **Decision**：
  1. 激励的目标不许越过关节范围的端点；测量容差只给起点与运行中的角度检查。
  2. 云台每拍给姿态挡板，激励开始时与途中同样检查；步兵 pitch 摆动途中折叠进锁止的撤销区（不等累计）就停，力矩脉冲的入口与锁止一样要连续确认。
  3. 步兵折叠激励期间 pitch 不定在起点：关节目标 = 起点 pitch −（折叠角 − 起点折叠角），速度前馈 = −传动比 × 折叠电机转速，与正常收展的补偿相同，枪管相对底盘的俯仰不变。
  4. 折叠电机的惯量表与辨识的真值都按"pitch 随折叠反着转"算：折叠电机看到的惯量 = 环内速度 · M · 含 pitch 反转的速度（pitch 的力矩由 pitch 电机出）。收展与折叠激励都这样动，原来按 pitch 锁住算的表在收起侧多算 15%、中段多算 38%；只改表、激励改成补偿的话一个比例系数补不回来（仿真里折叠 J 偏 −11%～−13%）。
  5. 底盘的关节故障按关节判"新出现"：上电时都当作已出过；一直没上线的关节不挡手动，被测关节新掉线时照样认得出。新出现时手动指令作废（同安全门锁住），整车模式要求重新确认。
- **后果**：折叠辨识的轨迹与正常收展同样不碰缓冲板，辨识出的折叠惯量是收展时实际看到的那个；用 LQR 的折叠轴模型惯量变小（PID 不受影响）；越界的激励指令当场拒绝；只给部分关节反馈的测试要让其余关节保持在线。

## Decision-20261223-05（折叠激励监督 pitch 跟踪、激励基点收进范围、手动指令不接受反馈无效的关节，Accepted）

- **Date**：2026-12-23
- **Status**：**Accepted**（负责人 2026-12-23 要求按 Codex"CI 影响与辨识修复复测"的建议改；补 Decision-20261223-03、-04）
- **Source**：Codex 2026-12-23 CI 影响与辨识修复复测的三个新工况：pitch 卡住时折叠辨识照样走进模型干涉区；被测轮已掉线时写入的手动目标在恢复后生效；起点在端点外（容差以内）时往返的回程回到端点外
- **影响范围**：
  - `app/gimbal/joint_excitation`：`Result` 加 `TRACKING_LOST`（12），`Input` 加 `coupled_lost`；摆动与匀速往返的基点是起点收进范围的值；
  - `app/gimbal/fold_gimbal`：折叠激励时 pitch 偏离补偿目标超过 0.05 rad 报 `coupled_lost`；
  - `app/chassis`：手动指令里要动的关节反馈无效就作废；
  - `tool/control/gimbal_capture.py` 的结果文字加第 12 项。
- **Decision**：
  1. 激励的被测关节带着别的关节一起动时，云台每拍判它们跟不跟得上；跟不上当拍停，报 `TRACKING_LOST`。步兵折叠激励的判据是 pitch 测量与上一拍补偿目标之差超过 0.05 rad（仿真里正常不到 0.01 rad，模型里低头约 4° 碰软缓冲板、约 8° 碰硬缓冲板）。
  2. 摆动与匀速往返以"起点收进范围"为基点，往返两端都按范围严格检查；起点在端点外（容差以内）时开头有一个不超过 0.05 rad 的跳变。
  3. 底盘手动指令里"要动的关节"（转速、位置模式，或力矩不为 0）只要反馈无效就作废，写入时已经掉线的也一样；力矩为 0 的关节不看，没接满电机的台架照样能手动。
- **后果**：pitch 卡住时折叠辨识在枪管偏 0.05 rad 以内停下；写给掉线关节的手动指令恢复后不会自己跑；激励目标不会越过关节范围的端点。没反馈时下手动指令不再逐轴报 `FEEDBACK_INVALID`，而是整条作废。

## Decision-20261223-06（折叠辨识跟踪故障的保持与恢复，Accepted）

- **日期**：2026-12-23
- **依据**：负责人要求修复跟踪丢失后重试累积偏角的问题。补充 Decision-20261223-05 的异常退出约定。
- **决定**：步兵折叠闭环辨识丢失俯仰跟踪后锁存 `TRACKING_LOST`。重置控制器，保持中止点，继续禁止底盘出力。故障中允许松开，禁止启动新波形。失能后保持锁存，不重新追赶失能前目标。
- **恢复**：复用松开和恢复命令。松开时确认收起位的俯仰活动及回中，连续稳定到位后才接受新的恢复命令。提前发来的命令不排队。未故障时的松开、方向脉冲与正常驾驶逻辑保持原有约定。
- **故障保持**：pitch 不用积分或扰动估计追赶卡死后的微小静差。两种控制律都只用重力前馈和串级 PID 的比例项保持中止点，纠偏速度上限取卡滞判据的静止速度与角度环限速中较小者。正常控制律选择不变。

## Decision-20261223-07（步兵收起时三轴锁零、右摇杆转底盘；`gimbal.state` 加 `steer_permitted`，Accepted）

- **Date**：2026-12-23
- **Status**：**Accepted**（负责人 2026-12-23：按 Codex 记录的方案改，先做开环的；大 yaw 回中放在 PREPARE，顺序确定）。第 1–3 点与 `steer_permitted`、`ChassisDrive::steer_rate_full_scale` 于 2026-12-23 被 Decision-20261223-08 取代：收起时改为收纳航向保持；第 4 点（先停转、大 yaw 回零位再动折叠）保留
- **Source**：Codex 日志 `docs/ai/log/2026-12-23-codex-步兵收纳时三轴锁零与底盘转向.md`（本条登记时还在主工作树里、没进 `dev`）；Claude 的评估、实现与仿真对照见 `docs/ai/log/2026-12-23-claude-步兵收纳锁零与底盘转向.md`、`docs/ai/decisions/2026-12-23-步兵收纳锁零与底盘转向仿真对照/`
- **影响范围**：
  - topic：`gimbal.state` 加 `steer_permitted`（云台锁在收纳零位、允许手动转向）。`FoldGimbal`：正在出力、没被自瞄接管且姿态管理给出许可时为真；其他云台恒为假；
  - `app/gimbal/fold_posture`：只有展开空闲与等底盘停转（WAIT_SPIN）时瞄准；完全收起时大 yaw 目标是最近的零位（沿用 `YawSplit` 的限速限加速度曲线），小 yaw 目标 0，pitch 照旧在承托位；PREPARE 增加"大 yaw 回到零位"与"底盘转速低于 `spin_stop_rate`"两个条件，MOVE 期间大 yaw 跟不上也暂停；
  - `app/gimbal/fold_gimbal`：不瞄准时每拍把 yaw 目标写回实测枪管 yaw，展开后从当前朝向开始瞄准；
  - `app/command/arbiter`：`ChassisDrive` 加 `steer_rate_full_scale`（0 关闭）。遥控模式下 `steer_permitted` 为真时底盘 FREE、`wz` 取瞄准 yaw 摇杆乘满量程，云台 RATE 只给 pitch（yaw 0）、不进入自瞄接管；小陀螺优先于转向；
  - profile：`infantry_gimbal_dm_mc02` 的满量程 −2 rad/s（推右车右转，与底盘限速一致）；哨兵与其他 profile 为 0，行为不变；
  - 宿主测试 `fold_posture`、`fold_gimbal`（新 `steer`）、`arbiter`（新 `steer`）、`infantry_sil_remote`、`infantry_sil_link`；MuJoCo `demo_infantry.py`、`drive_infantry.py` 加收纳转向核对。
- **Decision**：
  1. 步兵完全收起（STOWED、IDLE）时三轴锁零：大 yaw、小 yaw 在零位，pitch 在承托位；瞄准指令与自瞄都不转云台。
  2. 大小 yaw 在零位 `settle_tolerance_rad` 内连续 `settle_time_s` 后批准转向；任一偏离超过 `transition_tracking_tolerance_rad` 累计 `transition_tracking_time_s` 撤销，折叠一开始变化也撤销。撤销后仲裁按 `follow_permitted` 回到跟随（大 yaw 被外力带偏时底盘与大 yaw 一起回零）或只平移。
  3. 转向是开环角速度，没有航向保持：越障颠偏由操作手修正。航向保持要另行决定。
  4. 展开与收起都先停转再动折叠：底盘转速降到 `spin_stop_rate` 以下、大小 yaw 回到零位、枪管到过渡俯仰之后才进入 MOVE。
- **后果**：收起时右摇杆左右转车而不是转云台；从展开拨收起要等大 yaw 回中，仿真里收起多用约 0.4–0.8 s（转着收起时 PREPARE 最长约 1.05 s）；转着拨展开时折叠移动期间的底盘转速从 1.7 rad/s 降到 0.7 rad/s 以下。PREPARE 里大 yaw 回中时力矩会短时接近 3 N·m 上限（基线的小陀螺停转阶段也有）。

## Decision-20261223-08（步兵收纳航向保持；`gimbal.state` 的 `steer_permitted` 换成 `heading_hold`，Accepted）

- **Date**：2026-12-23
- **Status**：**Accepted**（负责人 2026-12-23："按我的方案去改"：收起时小 yaw、pitch 锁零，大 yaw 恢复跟朝向、底盘跟随，收起时的 yaw 指令做灵敏度限幅，保留大 yaw 抵消底盘转动的能力；收纳状态不考虑瞄准）
- **Source**：负责人的方案与 Claude 的评估、实现、仿真对照见 `docs/ai/log/2026-12-23-claude-步兵收纳航向保持.md`、`docs/ai/decisions/2026-12-23-步兵收纳航向保持仿真对照/`；取代 Decision-20261223-07 的第 1–3 点
- **影响范围**：
  - topic：`gimbal.state` 去掉 `steer_permitted`，加 `heading_hold`（折叠云台完全收起、正在出力、没被激励占用时为真）；其他云台恒为假；
  - `app/gimbal/yaw_split`：`Input` 加 `limit_rad`，大 yaw 相对底盘的硬上限，所有底盘模式都生效（跟随窗口只在 FOLLOW 时收紧）；
  - `app/gimbal/fold_posture`：参数加 `stowed_yaw_window_rad`（收纳窗口，(0, π]）；完全收起空闲时大 yaw 跟期望朝向、钳在收纳窗口内，小 yaw 目标 0，pitch 照旧在承托位；输出 `steer_permitted` 换成 `heading_hold`；
  - `app/gimbal/fold_gimbal`：参数加 `stowed_yaw_rate_rad_per_second`、`stowed_yaw_acceleration_rad_per_second2`；收纳航向保持时 yaw 目标按这两个限角速度、角加速度，最多领先枪管 min(`maximum_yaw_lead_rad`, 收纳窗口)，不跟 ABSOLUTE；进入保持那一拍目标写回实测、角速度从 0 起步；
  - `app/command/arbiter`：`ChassisDrive::steer_rate_full_scale` 去掉，`ManualAim` 加 `stowed_yaw_rate_full_scale`（0 沿用平时的满量程）；`heading_hold` 为真时不进入自瞄接管（已接管的下一轮退出），yaw 摇杆换收纳满量程，底盘照常按 `follow_permitted` 跟随；
  - profile：`infantry_gimbal_dm_mc02` 收纳窗口 0.6 rad，收纳 yaw 限 1.5 rad/s、3 rad/s²，yaw 摇杆收纳满量程 −1.5 rad/s；
  - 宿主测试 `fold_posture`、`fold_gimbal`（`steer` 换成 `stowed`）、`arbiter`（`steer` 换成 `heading_hold`）、`infantry_sil_remote`、`infantry_sil_link`；MuJoCo `demo_infantry.py`、`drive_infantry.py` 的收纳核对。
- **Decision**：
  1. 步兵完全收起（STOWED、IDLE）时收纳航向保持：小 yaw 在零位、pitch 在承托位；大 yaw 按大 yaw 陀螺仪保持世界系朝向，底盘转动时反向抵消，底盘照常跟随大 yaw。
  2. 防干涉靠硬上限，不靠灵敏度：大 yaw 相对底盘不超过收纳窗口，所有底盘模式都生效。整车模型收起姿态下大 yaw 整圈扫描：|θ| ≥ 126° 时枪管碰底盘后部，±124° 以内非转动件最小间隙与 0° 相同（约 4.3 mm），窗口取 0.6 rad（34°）留出余量。外力超过电机力矩时窗口挡不住，与展开时的跟随窗口一样。
  3. 收起时的 yaw 指令只是手感：限角速度、角加速度，目标最多领先枪管一个收纳窗口（底盘被挡住时松杆不会再多转一大段）。收纳状态不瞄准：仲裁不接自瞄，ABSOLUTE 被忽略。
  4. Decision-20261223-07 第 4 点保留：展开与收起都先停转、大小 yaw 回到零位再动折叠。
- **后果**：收起时右摇杆左右转的是朝向，车身随后跟上（跟改动前 dev 上的手感一样，只是更慢）；越障时底盘被带偏，大 yaw 先抵消、底盘再转回来，|θ| 超过收纳窗口时朝向保持让位于防干涉。仿真里收纳航向保持时枪管朝向误差 RMS 0.05°，|θ| 最多 17°（窗口 34°）；收展过程与 Decision-20261223-07 相同。

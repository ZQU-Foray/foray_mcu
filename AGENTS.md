# AI 协作规范（foray_mcu）

> 本文件与 [README.md](README.md)、[plan.md](plan.md)、[tree.md](tree.md)、[decision.md](decision.md) 构成仓库五件套。
> 任何自动化代理或子代理在修改本仓之前，必须先读 README.md、本文件、plan.md、tree.md 与 [docs/ai/architecture.md](docs/ai/architecture.md)（架构 v2，分层、机制与依赖规则的唯一人读入口）；decision.md 不必通读，用标题行（`## Decision-…`）找与改动相关的条目。

## 0. 当前阶段

进度与当前阶段只记在 [plan.md](plan.md)。

2026-12-04 负责人完成方向对齐（Decision-20261204-02）：
- 框架（`src/`、`platform/`、`cmake/`）定位为通用电控中间件。
- 先做阶段 G（框架优化），车到后上车优先。阶段 G 包括：
  - 硬件契约改为抽象接口类 + 平台实现类 + 对象注入（G2 先改为自由函数 + 不透明句柄，G2b 由 Decision-20261204-04 改为虚接口）；
  - OS 抽象与调度器进框架；
  - 参数与录制服务；
  - 按厂商的板级适配。
- 这些方向已定，按 plan.md 的阶段 G 逐步实施：还没落地的部分，新代码先按现有写法写，由对应步骤统一改。

评审报告 `docs/ai/reviews/2026-10-25-foray_mcu-架构评审报告.md` v1.0 是历史记录，与架构 v2 冲突处以 v2 为准。

迁移源 ControllerCode 的历史已导入（基线 tag `baseline/a2cfd16`），`legacy/` 只剩迁移源 README 与架构图。新代码的 include 写成相对层根目录的路径（`"hal/can.hpp"`、`"tasks/imu_task.hpp"`），文件名 snake_case、C++ 头用 `.hpp`（Decision-20261026-08）；宿主测试由根工程的 host-tests preset 引入（见 `test/host/README.md`）。target、函数、变量名一律不加项目前缀（Decision-20261026-06）；`src/lib` 的子目录与命名空间同名，不加 `alg_` 前缀（Decision-20261026-09）。**按 [plan.md](plan.md) 的阶段顺序推进，不跨阶段混做。**

## 1. 语言与格式

- 注释、文档、提交信息一律使用 **简体中文**；文件编码 **UTF-8（无 BOM）**。
- 代码与配置文件（头文件、源文件、CMake、脚本、CI 配置等）的注释不写决策号（`Decision-YYYYMMDD-NN`）：注释只说明代码本身，来由记在 decision.md、plan、`docs/` 与提交信息里；文档照常引用决策号（负责人 2026-11-03，Decision-20261103-06）。
- 主语言 **C++17**（`-fno-rtti -fno-exceptions -fno-threadsafe-statics`，无堆分配，热路径不用虚函数；唯一的例外是硬件契约的接口类，架构 v2 §3.1）。C 只用于外部强制的接缝：CubeMX 生成区调用的启动入口 `boot_*`（`extern "C"` 声明，实现写在 C++ 里）、覆盖 HAL 弱符号的回调、生成区里的中断入口，以及 USB 生成桩调用的板级接口 `UsbCdcPort_*` 与例外 X-02 的 `--wrap`（架构 v2 §9.3；`extern "C"` 的位置由 `arch_check.py scan` 检查）。覆盖 HAL 回调的 `.cpp` 必须 include 对应 HAL 头，否则回调会被 C++ 改名而静默失效（评审报告 §5.11）。
- 命名按 ROS 2 C++ 风格，格式按组织规则（4 空格、LF、UTF-8、文件末尾换行），分别由根目录 `.clang-tidy` 与 `.clang-format` 执行；clang-format/clang-tidy 统一用 18（评审报告 §5.12、Decision-20261025-04）。格式化与改名必须单独提交，并登记到 `.git-blame-ignore-revs`。
- `.clang-tidy` 查不出的命名约定（Decision-20261026-05）：标识符里"数值+单位"和序号单独成段（`ACCEL_ODR_100_HZ`、`POWER_24V_0`、`CHANNEL_1`），名字里固有的数字不拆（型号 `BMI088`、`GM6020_CURRENT`，术语 `crc8`，标号 `WHEEL_M1`）。C ABI 的"模块_函数"、`os*`、`HAL_*` 回调不按 C++ 规则改名。
- 不提交编译产物（`build/`、`*.elf`、`*.hex`、`*.bin`、`*.map`）、IDE 配置、临时文件与日志。
- **AI 撰写的文档放在 `docs/ai/`**（评审报告、架构判据、决策证据、转存材料等），人工撰写的文档放在 `docs/` 的其他位置，以便区分来源（Decision-20261026-03）。根目录五件套与各目录内的 `README.md` 位置由组织规范与工具约定固定，不受此限。

## 2. 冻结区与禁止事项

- `platform/**/cubemx/**`、`*.ioc`、`.mxproject`、startup 文件与链接脚本属于 **CubeMX 生成区**：只能通过重新生成修改，**禁止手工编辑**；唯一的例外是 USER CODE 区里对 `boot_*` 的调用（改动行登记在 decision.md，Decision-20261027-01；现行的改动行见 Decision-20261031-11）；自定义段用 `platform/.../board/overlay.ld` 以第二个 `-T` 追加（Q9），不改生成 `.ld`；生成前后必须可复现（CI regenerate-diff 或生成清单校验）。
- `legacy/` 是迁移源的原样副本：只允许按 plan.md 的阶段做机械操作（搬出、改名、格式化），**禁止在 `legacy/` 里开发新功能或修 bug**；新代码从 P1 起按目标结构编写。
- **链路协议只在一处编解码**：上下位机链路用 RoboLink v0.2（`foray_interfaces` 的 `protocol/robolink.md`）。组帧、链路 CRC 与消息编解码只在 `src/middleware/robolink`，由 `tool/robolink/make_golden.py` 独立生成的标准帧逐字节核对，改协议先改生成器；其他代码不得自己组帧（规则 11，Decision-20261103-01，取代"只用生成的 `lower_link.hpp`"）。
- 禁止引入反向/跨层依赖：`app → platform 实现`、`src → platform/app/config`、任何层 → 厂商 HAL/RTOS 头。**例外**：`src/hal` 契约头本身不得出现 HAL/RTOS 类型；`platform` 实现 `src/hal` 时可以使用厂商头。硬件契约是每类外设一个抽象接口类（`hal::can::Bus`，调用写成 `bus.send(frame)`，Decision-20261204-04）：接口类只有 `protected` 的非虚析构，只有 `platform`（port、mock、host_sim）派生它（规则 19）；板级的外设对象在 `platform/<厂商>/<板>/board/board.hpp`，实现类的声明在同目录的 `peripherals.hpp`（如 `platform/st/dm_mc02`，Decision-20261101-04），只有组合根与本板的 port 能 include 它们；驱动在构造时拿接口的引用，能力的 `Config` 里存指针。规则以评审报告 §5 与 [docs/ai/architecture.md](docs/ai/architecture.md) 为准；后者是分层判据、依赖规则表与例外登记表的人读入口（v1，Decision-20261026-02）。
- 禁止 `file(GLOB)` 收集业务源码；禁止全局 `include_directories()`；禁止把仓库根加入 include 路径。
- CMake 文件按层组织：一层的全部 target 写在该层的一个 `CMakeLists.txt` 里（根、`src/`、`app/`、`config/`、每块板、`platform/mock`、`test/host`），不在子目录里各放一个；需要拆分时先在 [decision.md](decision.md) 登记（Decision-20261026-07）。
- 禁止在 `app/` 与 `src/` 代码中用 `#if` 兵种/能力宏做裁剪（能力用 target/装配表达；`#if` 只允许出现在生成头与 platform 适配层）。
- 框架（`src/`、`platform/`、`cmake/`）不得引用产品（`app/`、`config/`）的路径或 target；`src/`、`app/`、`config/` 零 RTOS（RTOS 头只在 `platform/` 与生成区，规则 10），需要临界区、时间或等待时只经 `src/hal/os` 契约。
- 框架代码不直接使用 `std::atomic` 的 `fetch_*` / `exchange` / `compare_exchange_*`（Cortex-M0+ 不支持无锁实现），改用 `src/utils` 并发原语。
- 能力之间只经 topic 通信：topic 只在 `app/topics` 定义，每个 topic 一个发布者，消息可平凡拷贝（架构 v2 §3.4）；能力零 RTOS，只提供 `init`/`step`，不自己建线程，线程由组合根的任务表决定：任务运行器在 `src/middleware/scheduler`，线程、互斥、队列、定时器契约在 `src/hal/os`、实现在 `platform/os`，只给调度器、platform 与测试用（规则 20，Decision-20261205-01）。
- 框架代码开启 `-Wdouble-promotion`，不用 double，IMU 姿态解算也是单精度（Decision-20261208-04）；新增豁免需在 [decision.md](decision.md) 登记（Decision-20261025-03）。
- port 与 board 用 OBJECT 库，不用 STATIC（HAL 弱符号回调可能被链接器静默丢弃）。
- 破坏性接口变更、换 HAL/RTOS 版本、生成区变更，必须先在 [decision.md](decision.md) 登记，再改代码。

## 3. 工作流

- 先读后改：读相关源码、当前阶段计划与最近决策记录，再动手。
- 分支：功能分支从 `dev` 切出，PR 合到 `dev`；`main` 只放里程碑快照，阶段验收后由 `dev` 合入（组织规范 §6.1，Decision-20261026-01）。负责人暂缓 PR 期间，每步一个功能分支，验证通过后由 Lead 快进合入 `dev` 并推送，随即删除该分支；功能分支不推送、不长期叠放（Decision-20261103-05）。
- 小步提交：**一个 PR 只做一类变更**；"目录搬迁"与"行为修改"不得混在同一个 PR。
- 决策只记影响架构的：分层与依赖规则、契约与接口、生成区、工具链与 HAL/RTOS 版本、产品线划分、负责人定的方向。缺陷修复、参数取值、上板记录写在提交信息、plan.md 与 `docs/ai/decisions/` 的记录里（Decision-20261204-02 第 7 条）。
- 文档各管一件事：
  - 进度只写 plan.md；
  - 目录变了改 tree.md；
  - 规则或机制变了改 architecture.md；
  - 其他文档不写"现阶段"。
- 每个阶段必须 **可构建、可验证、可回滚**；验收标准以 [plan.md](plan.md) 为准。
- 不得在没有构建/测试证据时声称"已完成"；没有宿主测试的阶段，必须给出人工验证记录（测点、固件、日志/存档）。

## 4. 测试与基线

- 宿主测试优先（`test/`，ctest）；没有 mock 平台的模块不得依赖真实硬件验证。
- 固件改动必须对照基线检查 `.map`/`.bin`（段大小、关键符号、hash）；基线数据见 [docs/ai/decisions/2026-10-25-迁移基线与对照.md](docs/ai/decisions/2026-10-25-迁移基线与对照.md)（来源：ControllerCode `docs/固件恢复可行性评估.md`，已转存）。
- 新功能先补测试或验收脚本；历史测试从 ControllerCode 提交 `fd1edbb` 恢复（`Tests/` 26 文件 / 2,979 行；该提交共 28 文件 / 3,008 行）。其中 `Tests/ImuStream` 的被测模块已不存在，需要重写；其余测试适配后恢复。
- F1 起按模块验证：宿主单元测试、`test/data` 录制数据回放、实机检查清单（Decision-20261027-01）。
- 结构调整阶段（P1–P2.5）的对照判据是函数与对象符号的名称、大小集合（`tool/ci/symbols.py`，readelf 归一化，不含地址），不要求 `.bin` 的 SHA 一致（链接顺序会变）；P2 起基准为 `docs/ai/decisions/2026-10-26-P1-构建骨架/symbols-*.txt`。编译选项改动要逐文件对照 `compile_commands.json`：告警选项也可能改变生成代码（GCC 15 的 `-Wall`，Decision-20261026-07）。IMU 相关改动用 `test/data/` 中的真实 IMU 数据在宿主机上对照。

## 5. 自动化与子代理

- 子代理适合做**只读**分析、检索、评审；**写操作由 Lead 统一裁决**并核对最终 diff。
- 同一文件/目录禁止并行写；共享任务必须登记写范围，避免相互覆盖。
- 生成的文件、批量脚本改名的结果必须可复现，并在 PR 描述中给出命令与对照结果。
- **智能体日志**（Decision-20261220-06）：每个智能体（Claude、Codex 等）修改了项目或敲定了要执行的做法，都在 [docs/ai/log/](docs/ai/log/README.md) 写一篇日志，**写明自己是哪个智能体**（名称、运行方式、模型）；用子代理时由 Lead 写。日志只追加：不改别人的，回应就新写一篇。开始工作前看一眼最近的日志。日志不代替 decision.md 与 plan.md，冲突时以它们和负责人的话为准。

## 6. 与组织规范的关系

- 本仓 `layer: MCU`，**不在 L1–L5 分层内**，位于 L2 下行 HAL 之下；`depends_on_layers: [X2]`，仅 vendor 消费 `foray_interfaces` 生成头文件。
- 组织合规件：`.foray-layer`、`CODEOWNERS`（`@ZQU-Foray/电控组`）、`.github/workflows/ci.yml` 已落地（CI 原设计见 Decision-20261026-01，现状见 Decision-20261215-04）；`docs/ai/architecture.md` v2（Decision-20261027-01）。
- CI（`ci.yml`，Decision-20261215-04）：公共门禁 `lint-python`（ruff、black）、`test-python`（pytest）、`cxx / lint-c`（`tool/ci/format.py --check`）引用组织仓 `ZQU-Foray/.github` 的可复用工作流，其中 `lint-c` 固定装 clang-format 18.1.8；本仓自己的作业 `host-tests`、`framework`、`firmware` 写在本仓 `ci.yml` 里（不往组织仓加）。提交前本地执行 `python tool/ci/format.py --fix`。
- 合入 `dev` 前要过的检查（命令见[框架使用指南](docs/ai/guide/框架使用指南.md) §7，结果写进 plan.md 的进度记录）；除命名检查外 CI 都会再跑一遍：
  - 宿主测试（host-tests preset 的 ctest）与宿主依赖图；
  - 框架独立构建：在只含框架文件的副本里构建，并为 Cortex-M0+ 构建框架、检查没有原子读改写的库调用（Decision-20261031-06）；
  - 固件：DM-MC02 的 `bringup_dm_mc02`、`bringup_baremetal_dm_mc02`、`infantry_gimbal_dm_mc02`、`infantry_chassis_dm_mc02`、`sentry_gimbal_dm_mc02`，DM-MC01 的 `bringup_dm_mc01`、`bringup_baremetal_dm_mc01`、`sentry_chassis_dm_mc01`，Debug 与 Release 零告警；固件依赖图、HAL 回调与接口类符号检查（规则 16、19）、段大小。与 P1 存档的符号对照已在 F2 第 1 步退役（Decision-20261031-08），纯移动、纯改名的提交仍用 `tool/ci/symbols.py compare` 自证；
  - `tool/ci/arch_check.py scan` 检查依赖规则（新增一类 target 或迁移期例外，先登记再改脚本）；
  - `tool/ci/naming.py --check` 检查 C++ 命名（只在本地跑；clang-tidy 18.1.8，编译数据库为根工程 arm-debug、arm-release、host-tests、framework 与各产品 profile 的 Debug；Windows 上 MSYS2 的 libstdc++ 16 与 clang 18 不兼容，本地检查用 Linux/WSL）。
- 规则与组织仓库规范冲突时，以组织 `foray_docs/repository_structure.md` 为准，并在 [decision.md](decision.md) 登记。

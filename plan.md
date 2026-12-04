# 开发计划（foray_mcu）

> 本文件是进度与计划的唯一记录：现在做什么、接下来做什么、怎样验收。其他文档不写进度（Decision-20261204-02 第 7 条）。
> 架构见 [docs/ai/architecture.md](docs/ai/architecture.md)，决策见 [decision.md](decision.md)。
> 已完成阶段（R0、P0–P2.5、F1–F4，以及截至 2026-12-04 的阶段 A）的任务、验收与进度记录，存档在 [docs/ai/archive/2026-12-04-plan存档.md](docs/ai/archive/2026-12-04-plan存档.md)。

## 当前状态（2026-12-04）

- 云台节点 `infantry_gimbal_dm_mc02`、底盘节点 `infantry_chassis_dm_mc02` 两个固件已在台架上运行；实车还要两周以上才到。
- 负责人 2026-12-04 完成方向对齐（Decision-20261204-02，[记录](docs/ai/decisions/2026-12-04-负责人方向对齐/README.md)）：
  - 框架定位为通用电控中间件；
  - **先做阶段 G（框架优化）**；车到后上车优先，阶段 G 让路。
- 分支：每步一个功能分支，验证后快进合入 `dev` 并推送，分支随即删除（Decision-20261103-05）。
- 状态：`EXECUTING`（阶段 G1）。

## 阶段 G：框架优化（2026-12-04 起，Decision-20261204-02）

> 目标：
>
> - 补齐"XRobot 类似物"缺的部分：OS 抽象与调度器、参数与录制服务、按厂商的板级适配；
> - 把硬件契约改回负责人的写法；
> - 能力仍只有 `init`/`step`。
>
> 每一步的规矩：
>
> - **先登记接口再改代码**：破坏性变更先在 decision.md 登记。
> - **合入 `dev` 之前要过的检查**：
>   - 宿主测试全过；
>   - 框架独立构建与 Cortex-M0+ 构建通过；
>   - 三个固件（bringup、云台、底盘）的 Debug 与 Release 都能构建，且没有告警；
>   - `format.py`、`naming.py`、`arch_check.py` 通过；
>   - **两块板上做台架回归**（云台板调试器 `8D86347A76`、底盘板 `72000F4A76`），保证 `dev` 随时能上车。

- [ ] **G1 清理**（不改固件行为）
  - [x] 登记方向对齐（Decision-20261204-02），15 条 Proposed 改状态（14 条 Accepted、1 条 Rejected）
  - [x] 文档减负：plan.md 存档后改写；AGENTS.md、tree.md、README.md、architecture.md §0、`docs/ai/README.md` 去掉进度描述
  - [x] 删除电机台架：`app/motor_bench` 与宿主测试 `motor_bench`（Decision-20261126-03 Rejected）
  - [ ] `params.hpp` 改具名字段写法（三个 profile）。验收：三个 profile 的 Debug 与 Release `.bin` 与改前逐字节一致
- [ ] **G2 硬件契约改写法**：自由函数 + 不透明句柄（gpio、pwm、can、spi、uart、usb_cdc、nvs），port、mock、host_sim、驱动、能力、测试一起改；不改行为
  - 验收：宿主测试全过；固件的函数与对象除改名外大小一致；两块板台架冒烟（bringup 探测、两节点链路）
- [ ] **G3 OS 抽象与调度器进框架**
  - OS 契约加线程、互斥、队列、定时器（信号、时基、临界区已有），按 G2 的写法；FreeRTOS 实现、裸机实现、mock。
  - 任务运行器从 `app/common` 移进框架（位置先登记），任务表写法不变。
  - CI 加一条：能力不得使用线程、互斥、队列契约。
  - 验收：
    - 两个节点固件台架回归，任务周期、topic 延迟、链路帧率不劣于改前；
    - bringup profile 用裸机实现在 DM-MC02 上按任务表运行；
    - Cortex-M0+ 裸机构建通过。
- [ ] **G4 参数与录制服务**（中间件）
  - 参数：按名字登记；默认值来自 `params.hpp`；建在 `hal::Nvs` 上存 Flash；经一条通信口读写。通信口开始前定：RoboLink 或调试串口。
  - 录制：统一的录制缓冲与导出。云台、底盘的 `Tuning`/`Capture` 改用它。
  - 新增能力的脚手架脚本：一次生成能力、topic、CMake、白名单、profile 与测试的接触点。
  - 验收：不接调试器能改参数，掉电后保留；台架上 EmberProbe 仍可用；脚手架生成的能力能直接构建、通过检查。
- [ ] **G5 按厂商的板级适配**
  - `platform/st/` 放通用的 STM32 外设实现，每块板只给映射表；`board.hpp` 与映射表从 `.ioc` 生成。
  - 验收：DM-MC02 三个固件行为不变；F407 C 板（阶段 B）`app/` 零改动。

## 车到后：上车（阶段 A 余项）

- **底盘**（Decision-20261202-01，[设计](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/README.md)）：
  - [ ] S1 装车标定（负责人上板）：
    - 8 个关节的方向与舵零位；
    - 电流计通道映射；
    - 轮径与模块坐标；
    - 3508 逐台抽检；
    - 舵向环在机构上重新整定；
    - 底盘板朝向（IMU 安装方向）。
  - [ ] S2 上板：先架空轮，再落地低速（宿主部分与台架复核已完成）。
  - [ ] S3 整车辨识；S4 力控与功率；S5 MPC 离线评估；S6 MPC 上板。
- **板间链路**：[ ] 上车项（遥控开车、拔线刹停）；经滑环、电机全速时复测。
- **云台**（Decision-20261105-01、-20261106-01）：
  - [ ] 第 6 步调参验收：扰动与验收清单、放宽限幅。
  - [ ] LQR + ESO（`AxisLoop` 改写、上板调参、收尾）：实车有小 yaw、小 pitch 后做，云台扩到大 yaw + 小 yaw + 小 pitch。大 yaw 由哪块板控制，开始前定。
  - [ ] 角加速度前馈上板对比：等 `foray_interfaces` 合入协议（Decision-20261126-02）。
  - [ ] 比赛前回退 PC 直控调试模式（[回退步骤](docs/ai/guide/云台无遥控调试模式.md)，Decision-20261129-01）。
- **裁判系统**（Decision-20261126-01）：
  - [ ] R3 HUD 发送；
  - [ ] R4 地图点选与门控；
  - [ ] R5 与底盘、发射、自瞄联动；
  - [ ] R6 图传与兵种；
  - [ ] 接插件、电平等待核对项。
- **其他**：
  - [ ] 输入第二部分：图传与键鼠，等硬件到位。
  - [ ] IMU 零偏随温度跟踪：现在默认关闭，先修记录质量再评估。
  - [ ] topic 清单改为从描述文件生成。
  - [ ] 安全硬路径：失联降级、开火硬上限。

## 阶段 B：F407 C 板（与 G5 一起）

- `platform/st/` 下加 C 板：用 G5 的通用实现，只加映射表与生成区；第二个 profile；CI 矩阵扩到 profile × Debug/Release。

## 阶段 E：框架提取与 MSPM0（第一个外部项目启动时）

- MSPM0 裸机 port 与最小示例（用 G3 的裸机实现）；`git subtree split` 把框架提成独立仓库并保留历史。

## 待负责人

- GitHub：给电控组本仓 Write 权限（否则 CODEOWNERS 不生效）；`main`、`dev` 的分支保护。
- `foray_interfaces`：提交 RoboLink v0.2 的改动（补丁在 `foray_mcu_archive/2026-11-03_foray_interfaces_pr/`）；与算法组合入控制快照的角加速度字段。
- 里程碑合并 `dev` → `main` 的时机。

## 验收标准（总）

- [ ] 换芯片不改上层：F407 C 板 `app/` 零改动（G5 + B）
- [ ] 裸机与 RTOS 共用能力代码：同一 profile 在两种实现下运行（G3）
- [ ] 不接调试器调参并掉电保存（G4）
- [ ] 实车：两节点联调、遥控开车、拔线刹停（上车）
- [x] 框架独立构建与 Cortex-M0+ 构建在 CI 中通过（F1）
- [x] CI 架构门禁：依赖方向、生成区、禁止 `file(GLOB)`、链路编解码只在一处

## 进度记录

| 日期 | 阶段 | 内容 | 结果 |
|---|---|---|---|
| 2026-12-04 | G1 | 方向对齐登记（Decision-20261204-02）、15 条 Proposed 改状态、文档减负（plan.md 存档后改写） | 完成 |

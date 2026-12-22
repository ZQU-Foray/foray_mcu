# docs/ai 索引（foray_mcu）

> 本目录下的文档都由 AI 撰写（Decision-20261026-03），供人审阅；人工撰写的文档放在 `docs/` 的其他位置。
> 其中的结论以负责人确认、`decision.md` 登记为准。进度不写在这里，见根目录的 [plan.md](../../plan.md)。

## 先读这些

| 文档 | 内容 |
|---|---|
| [architecture.md](architecture.md) | 架构 v2：分层与目录、关键机制（hal、hal/os、boot、topic、能力与任务、profile 与组合根、板级、电机、上位机链路）、依赖规则、目录白名单、例外登记 |
| [guide/框架使用指南.md](guide/框架使用指南.md) | 怎样新增外设接口、驱动、topic、能力、profile、板；提交前的检查；常见的坑 |
| [decisions/2026-12-04-负责人方向对齐/](decisions/2026-12-04-负责人方向对齐/README.md) | 负责人 2026-12-04 的方向对齐：问题、答案与评估（Decision-20261204-02） |

## 智能体日志

[log/](log/README.md)：各智能体（Claude、Codex 等）改了什么、执行时定了哪些做法、彼此的意见与疑问，每篇写明作者是哪个智能体，只追加（Decision-20261220-06）。

## 指南

| 文档 | 内容 |
|---|---|
| [guide/上位机接入现状.md](guide/上位机接入现状.md) | 上位机接收 RoboLink v0.2 的最小接入说明 |
| [guide/云台上板调参清单.md](guide/云台上板调参清单.md) | 云台上板调参的步骤与验收 |
| [guide/整车标定与辨识流程.md](guide/整车标定与辨识流程.md) | 有实车以后：标方向与零点、核对力矩方向、辨识、回填、验收的顺序与命令 |
| [guide/云台无遥控调试模式.md](guide/云台无遥控调试模式.md) | 无遥控 PC 直控的临时调试模式与**回退步骤**（比赛前必须回退，Decision-20261129-01） |
| [guide/PCAN_USB-CAN调试DM电机.md](guide/PCAN_USB-CAN调试DM电机.md) | 用 PCAN-USB 兼容模块调试达妙电机 |

## 决策证据与上板记录

`decisions/` 下每个目录或文件对应一条决策的证据、设计说明或上板记录，按日期命名；对应的决策在 [decision.md](../../decision.md)。常用的几份：

| 文档 | 内容 |
|---|---|
| [外挂陀螺仪链路](decisions/2026-12-21-外挂陀螺仪链路/README.md) | 外挂陀螺仪（HPM5361 + BMI088 + HXY ICM-42688P）的器件评估、485 无 DE 的影响与 v1 协议说明（Decision-20261221-01） |
| [步兵底盘力控 MuJoCo 验证方案](decisions/2026-12-20-步兵底盘力控MuJoCo验证方案.md) | 整车力控、两种分配与误差 ESO 的五组对照，多地面测试与 PID 基线 |
| [步兵底盘力控五组对照](decisions/2026-12-20-步兵底盘力控五组对照.md) | 两档反馈与多地面的实测结果、分配残差、跟踪、滑移与机械能；§5 补 P 组偏低的原因与 PL 对照（舵向控制器是主因） |
| [decisions/2026-12-02-底盘整车控制与板间链路/](decisions/2026-12-02-底盘整车控制与板间链路/README.md) | 舵轮底盘整车控制的分层、MPC 方案、功率模型、板间链路设计；L1、L3、S2 的台架记录 |
| [decisions/2026-11-26-裁判系统接入/](decisions/2026-11-26-裁判系统接入/README.md) | 2027 裁判系统协议的接入方案、分期、风险与待核对项 |
| [decisions/2026-11-02-电机架构方案/](decisions/2026-11-02-电机架构方案/README.md) | 关节 `Joint`、`CanBus` 与品牌驱动的方案（D1–D9） |
| [decisions/2026-10-26-丢失功能与恢复依据.md](decisions/2026-10-26-丢失功能与恢复依据.md) | `a2cfd16` 之后丢失的功能（L1–L6）与重做的验收依据 |
| [decisions/2026-10-25-迁移基线与对照.md](decisions/2026-10-25-迁移基线与对照.md) | 迁移基线数据、SHA、工具链与芯片 Flash 存档记录；符号表在 `decisions/baseline-a2cfd16/` |

## 存档与历史

| 文档 | 内容 |
|---|---|
| [archive/2026-12-04-plan存档.md](archive/2026-12-04-plan存档.md) | 2026-10-25 至 12-04 的 plan.md 原文：已完成阶段的任务、验收与进度记录 |
| [reviews/2026-10-25-foray_mcu-架构评审报告.md](reviews/2026-10-25-foray_mcu-架构评审报告.md) | 结构重构评审报告 v1.0（历史记录；与架构 v2 冲突处以 v2 为准）；v0.1–v0.4 在 `reviews/archive/` |
| [assets/controller_code-固件恢复可行性评估.md](assets/controller_code-固件恢复可行性评估.md) | 迁移源基线数据的来源文档（原样转存） |
| [../assets/controller_code-架构图.png](../assets/controller_code-架构图.png) | 迁移源 ControllerCode 的架构图（人工绘制） |

仓库级文档（五件套）见根目录：[README.md](../../README.md)、[AGENTS.md](../../AGENTS.md)、[plan.md](../../plan.md)、[tree.md](../../tree.md)、[decision.md](../../decision.md)。

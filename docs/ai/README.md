# docs/ai 索引（foray_mcu）

> 本目录下的文档都由 AI 撰写（Decision-20261026-03），供人审阅；人工撰写的文档放在 `docs/` 的其他位置。
> 其中的结论以负责人确认、`decision.md` 登记为准。

| 文档 | 内容 | 状态 |
|---|---|---|
| [reviews/2026-10-25-foray_mcu-架构评审报告.md](reviews/2026-10-25-foray_mcu-架构评审报告.md) | 结构重构方案完整评审报告（**v1.0，已确认**）：现状事实、负责人确认的前提、M1–M4 必改项、目标 DAG 与依赖规则、平台可移植性约束、框架与产品边界、浮点策略、契约语言（C++）、命名与格式、P0–P5 迁移路径、Q1–Q18 与反馈表、实测记录 | 📄 历史记录（2026-10-27 起与架构 v2 冲突处以 v2 为准） |
| [reviews/archive/](reviews/archive) | 评审报告 v0.1–v0.4 原文存档（仅供对照，不再维护） | 📄 已归档 |
| [architecture.md](architecture.md) | 架构 v2：重建原则、目录与分层、关键机制（hal、hal/os、boot、topic、任务模型、profile 与组合根、板级）、18 条依赖规则、目录白名单、例外登记表的唯一人读入口 | 📄 v2.14（2026-11-03，Decision-20261027-01 起，待负责人审阅） |
| [guide/框架使用指南.md](guide/框架使用指南.md) | 怎样新增外设接口、驱动、topic、能力、profile、板；提交前的检查；常见的坑（F4） | 📄 2026-11-01 |
| [guide/上位机接入现状.md](guide/上位机接入现状.md) | 上位机接收 RoboLink v0.2 的最小接入说明：帧、握手、`GIMBAL_ATTITUDE`/`SYSTEM_STATUS`、当前固件实际行为与坑 | 📄 2026-11-03 |
| [guide/云台无遥控调试模式.md](guide/云台无遥控调试模式.md) | 无遥控 PC 直控的临时调试模式：行为对照、构建与确认、**回退步骤**（Decision-20261129-01） | 🟡 临时（安全门自动放开已上板验证；yaw 已 READY，pitch 无应答待查；PC 链路待接；比赛前回退） |
| [guide/PCAN_USB-CAN调试DM电机.md](guide/PCAN_USB-CAN调试DM电机.md) | 用 PCAN-USB 兼容的 XCAN-USB 模块调试达妙 DM 电机：Linux SocketCAN/Windows PCAN-Basic、DM 帧格式与寄存器、零点/使能流程、参考 Python 与上位机软件结构 | 📄 2026-12-01（PMAX 改为 3.14159 后的零点/上板记录；模块与协议不变） |
| [decisions/2026-12-02-底盘整车控制与板间链路/](decisions/2026-12-02-底盘整车控制与板间链路/README.md) | 舵轮底盘整车控制的分层（车体层、分配层、功率层）、MPC 介绍与方案 A/B 对比、功率模型、板间链路（RS485 物理层、云台发起/底盘应答、消息草案、安全）、风险与待核对（Decision-20261202-01、-02） | 📄 路线 Proposed、链路 Accepted（2026-12-02；链路先行）；L1 物理层已完成，见目录内 [L1 台架记录](decisions/2026-12-02-底盘整车控制与板间链路/L1-台架记录.md)（2026-12-03，Decision-20261203-01、-02） |
| [decisions/2026-11-26-裁判系统R2上板验证/](decisions/2026-11-26-裁判系统R2上板验证/README.md) | R2 接收链路的上板验证：烧录器自带串口模拟裁判系统，39 条标准帧 ×10 遍的字节/帧数/拒收/去重/判活结果（2026-11-26） | ✅ 已验证（模拟裁判系统；真实电源管理模块待接） |
| [decisions/2026-11-26-裁判系统接入/](decisions/2026-11-26-裁判系统接入/README.md) | 2027 裁判系统协议 V1.0.0 的接入方案：四条链路与分层、帧层/消息层/topic/发送调度、R1–R6 分期、可用功能清单、风险与待核对项；附[协议摘录](decisions/2026-11-26-裁判系统接入/协议摘录.md) | 📄 Accepted（2026-11-26；R1、R2 已实施并验证） |
| [decisions/2026-11-01-F2-外设上板检查清单.md](decisions/2026-11-01-F2-外设上板检查清单.md) | hal 契约 v1 与 bringup 外设检查的上板检查清单：烧录前备份、探测脚本的判定、人工检查 | 🟡 待负责人执行 |
| [decisions/2026-10-31-F2-启动入口上板验证/](decisions/2026-10-31-F2-启动入口上板验证/README.md)、[decisions/2026-10-31-F2-bringup上板验证/](decisions/2026-10-31-F2-bringup上板验证/README.md) | F2 第 4 步的上板验证记录 | ✅ 已验证 |
| [decisions/2026-10-25-迁移基线与对照.md](decisions/2026-10-25-迁移基线与对照.md) | 迁移基线数据、SHA、工具链版本、对照判据、P0 复现结果与芯片 Flash 存档记录；符号表在 `decisions/baseline-a2cfd16/` | ✅ P0 已复核 |
| [../assets/controller_code-架构图.png](../assets/controller_code-架构图.png) | 迁移源 ControllerCode 的既有架构图（人工绘制，不在本目录；PNG 内嵌 5 页：总览 / 附录A 分层明细 / 附录B 运行时 / 附录C 修订说明 / 附录D 待修项） | 📄 已归档 |
| [assets/controller_code-固件恢复可行性评估.md](assets/controller_code-固件恢复可行性评估.md) | 迁移源基线数据的来源文档（在 ControllerCode a2cfd16 中未入 git，**原样转存，未做内容修改**；含原机器的本机路径；按写作时间与风格判断为 AI 撰写） | 📄 已转存 |
| [decisions/2026-10-26-P1-构建骨架/](decisions/2026-10-26-P1-构建骨架/README.md) | P1 根工程的构建方式、target 与源码归属、符号与编译选项对照、发现（`-Wall` 影响生成代码等）；归一化符号表（P2 的对照基准） | ✅ P1 已验收 |
| [decisions/2026-10-26-P2-机械搬迁/](decisions/2026-10-26-P2-机械搬迁/README.md) | P2 的搬迁规则、移动表、搬迁与 include 改写脚本、验证结果 | ✅ P2 已验收 |
| [decisions/2026-10-26-P2.5-拆分搬迁/](decisions/2026-10-26-P2.5-拆分搬迁/README.md) | P2.5 搬迁：`legacy/` 剩余源码的去向（含与计划不同的两处）、搬迁与改写脚本、目标文件逐项对照 | ✅ P2.5 已验收 |
| [decisions/2026-10-26-P2.5-去掉alg前缀/](decisions/2026-10-26-P2.5-去掉alg前缀/README.md) | `src/lib` 子目录与命名空间去掉 `alg_` 前缀：对照表、改名脚本、按改名表换算的符号对照 | ✅ 已完成 |
| [decisions/2026-10-26-P0.5-改名/](decisions/2026-10-26-P0.5-改名/README.md) | P0.5 命名统一的过程、复现命令、改名表、手工修正脚本与验证结果；改名后的符号表（与基线按地址一一对应） | ✅ P0.5 已验收 |
| [decisions/2026-10-26-丢失功能与恢复依据.md](decisions/2026-10-26-丢失功能与恢复依据.md) | `a2cfd16` 之后丢失的功能（L1–L6，含加热启动与超调优化）、原固件的行为证据与重做验收依据 | 🟡 持续更新 |
| `decisions/`（其余） | 评审决议、后续关键决策归档（P0 起） | 🟡 待补 |

仓库级文档（五件套）见根目录：[README.md](../../README.md)、[AGENTS.md](../../AGENTS.md)、[plan.md](../../plan.md)、[tree.md](../../tree.md)、[decision.md](../../decision.md)。

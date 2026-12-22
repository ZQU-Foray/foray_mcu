# 开发计划（foray_mcu）

> 本文件是进度与计划的唯一记录：现在做什么、接下来做什么、怎样验收。其他文档不写进度（Decision-20261204-02 第 7 条）。
> 架构见 [docs/ai/architecture.md](docs/ai/architecture.md)，决策见 [decision.md](decision.md)。
> 已完成阶段（R0、P0–P2.5、F1–F4，以及截至 2026-12-04 的阶段 A）的任务、验收与进度记录，存档在 [docs/ai/archive/2026-12-04-plan存档.md](docs/ai/archive/2026-12-04-plan存档.md)。

## 当前状态（2026-12-15）

- 台架上有四个节点固件，实车还没到：
  - 步兵：云台 `infantry_gimbal_dm_mc02`、底盘 `infantry_chassis_dm_mc02`（都是 DM-MC02）；
  - 哨兵：云台 `sentry_gimbal_dm_mc02`（DM-MC02），底盘 `sentry_chassis_dm_mc01`（DM-MC01，上板用 Release）。
- 负责人 2026-12-04 完成方向对齐（Decision-20261204-02，[记录](docs/ai/decisions/2026-12-04-负责人方向对齐/README.md)）：框架定位为通用电控中间件；先做阶段 G（框架优化），车到后上车优先，阶段 G 让路。
- 阶段 G：G1–G4、G5a 完成，余项是 G4 的 EmberProbe 流程（暂缓）、G5a 的 CAN2 收发、姿态解算单精度化的电机上电 CAN 回归；G5b、G5c 与阶段 B（F407）取消（Decision-20261215-03）；还没开始的只有 G4b（协议待定）。
- 云台：大小 yaw 都由云台主控控制，外挂陀螺仪测枪管指向（Decision-20261215-02），等外挂陀螺仪的型号与接口。
- CI（Decision-20261215-04）：`lint-c` 固定 clang-format 18.1.8，宿主测试、框架独立构建、八个固件的检查放回本仓 `ci.yml`；命名检查只在本地跑。
- 分支：每步一个功能分支，验证后快进合入 `dev` 并推送，分支随即删除（Decision-20261103-05）。

## 阶段 G：框架优化（2026-12-04 起，Decision-20261204-02）

> 目标：
>
> - 补齐"XRobot 类似物"缺的部分：OS 抽象与调度器、参数与录制服务、按厂商的板级适配；
> - 把硬件契约改成负责人定的写法（G2 自由函数，G2b 改为虚接口）；
> - 能力仍只有 `init`/`step`。
>
> 每一步的规矩：
>
> - **先登记接口再改代码**：破坏性变更先在 decision.md 登记。
> - **合入 `dev` 之前要过的检查**（Lead 先在本地跑，清单见 architecture.md §5.3；除命名外 CI 再跑一遍）：
>   - 宿主测试全过；
>   - 框架独立构建与 Cortex-M0+ 构建通过；
>   - 八个 profile 的固件（architecture.md §5.3）Debug 与 Release 都能构建，且没有告警；改动没碰到的 profile 至少确认 `.bin` 不变；
>   - `format.py`、`naming.py`、`arch_check.py` 通过；
>   - **受影响的节点在台架上回归**（调试器 `8D86347A76` 接 DM-MC02，`72000F4A76` 现在接 DM-MC01；两块 DM-MC02 都要测时换接），保证 `dev` 随时能上车。

- [x] **G1 清理**（不改固件行为）
  - [x] 登记方向对齐（Decision-20261204-02），15 条 Proposed 改状态（14 条 Accepted、1 条 Rejected）
  - [x] 文档减负：plan.md 存档后改写；AGENTS.md、tree.md、README.md、architecture.md §0、`docs/ai/README.md` 去掉进度描述
  - [x] 删除电机台架：`app/motor_bench` 与宿主测试 `motor_bench`（Decision-20261126-03 Rejected）
  - [x] `params.hpp` 改具名字段写法（三个 profile）：每组参数在 constexpr lambda 里按字段名赋值。验收：每个参数对象按固件编译选项编出后与改前逐字节一致；固件除 `boot_init` 外函数与对象大小不变
  - [x] 两块板台架冒烟：云台、底盘固件烧录后正常启动、两节点链路通、断线时底盘安全门按时锁住
- [x] **G2 硬件契约改写法**：命名空间 + 自由函数 + 不透明句柄（Decision-20261204-03；gpio、pwm、nvs、can、spi、uart、usb_cdc 各一个提交），port、mock、host_sim、驱动、能力、测试一起改；不改行为
  - [x] 七类外设改写；只有 platform 能读句柄编号，`arch_check.py scan` 加规则 19
  - [x] 文档：architecture.md §3.1、§5.2、§5.3（v2.17），框架使用指南、AGENTS.md、README.md、tree.md
  - [x] 验收：宿主测试全过；固件的函数与对象按新旧名字对应后，大小差异只来自句柄按值传递；两块板台架冒烟（bringup 探测、两节点链路）
- [x] **G2b 硬件契约改虚接口**：抽象类 + 平台实现类 + 对象注入（Decision-20261204-04；gpio、pwm、nvs、can、spi、uart、usb_cdc 各一个提交），port、mock、host_sim、驱动、能力、测试一起改；不改行为
  - [x] 七类外设改写：`src/hal` 改抽象类；port 实现类声明在 `board/peripherals.hpp`，`board.hpp` 定义对象；mock 改为替身对象
  - [x] 删 `hal/handle_access.hpp`；规则 19 改写（接口不写虚析构、只有 platform 派生接口；固件没有 `operator delete`、`__cxa_pure_virtual`），规则 1 扩到 `peripherals.hpp`
  - [x] 文档：architecture.md §1.1、§3.1、§5.2、§5.3，框架使用指南、AGENTS.md、README.md、tree.md
  - [x] 验收：宿主测试全过；固件对照 G2（`614466e`），差异只有外设对象、虚表、驱动里存外设的成员；两块板台架冒烟（bringup 探测、两节点链路）
    - [x] 宿主测试、构建、静态检查（见进度记录）
    - [x] 固件对照：另有两项差异超出预期，负责人 2026-12-05 接受（见进度记录）
    - [x] 台架冒烟（见进度记录）
- [x] **G3 OS 抽象与调度器进框架**（负责人写代码，AI 写实施指引、收尾文档与验收）
  - 登记 Decision-20261205-01：OS 契约补齐、FreeRTOS 与裸机实现、运行器进 `src/middleware/scheduler`、profile 选 OS
  - [x] 1. OS 契约四个头（thread、mutex、queue、timer），mock 实现，契约的宿主测试
  - [x] 2. `platform/os/baremetal`，接入框架构建与 M0+ 构建
  - [x] 3. `platform/os/freertos`（`Signal` 从 port 搬来，加新对象）
  - [x] 4. 运行器进框架，删除 `app/common`；规则 10 收紧、新增规则 20（能力不得使用线程、互斥、队列、定时器契约）。分两个提交：先原地改写，后搬家
  - [x] 5. profile 加 `OS` 项，新增 `bringup_baremetal_dm_mc02`，CI
  - [x] 6. 文档收尾（AI）：architecture.md v2.19，框架使用指南、AGENTS.md、README.md、tree.md、`test/host/README.md`；`bringup_probe.py` 认出裸机固件
  - 验收：
    - 两个节点固件台架回归，任务周期、topic 延迟、链路帧率不劣于改前；
    - bringup profile 用裸机实现在 DM-MC02 上按任务表运行；
    - Cortex-M0+ 裸机构建通过。
    - [x] 宿主测试、构建、静态检查、故意改坏（见进度记录）
    - [x] 固件对照（见进度记录）
    - [x] 验收发现的 3 处已改（`4a7d11d`），小处一并改（`4b8ae0d`）
    - [x] 台架：两个节点固件回归；bringup 的 FreeRTOS 版与裸机版上板（见进度记录）
- [x] **G4 外部 Flash、参数服务与录制缓冲（板内部分）、脚手架**（Decision-20261205-02；负责人写代码，AI 写实施指引、收尾文档与验收）
  - [x] 1. `hal::nvs` 契约修订（`BUSY`、`busy()`、`read()` 只在任务里）、mock、IMU 遇忙重试（仍用内部 Flash，行为不变）
  - [x] 2. DM-MC02 外部 Flash（OCTOSPI2）的 `hal::nvs` 实现（先只给 `NVS_TEST`）、bringup 自检与判定
  - [x] 3. 零偏记录搬到外部 Flash，加 `NVS_PARAM`，删除内部 Flash 的实现与 `overlay.ld` 的扇区断言
  - [x] 4. `middleware_param`：字段表与编译期核对、`Group`、`Registry`、`Store`
  - [x] 5. `middleware_record`：`Recorder`
  - [x] 6. 云台改用参数组与录制缓冲（删 `Tuning`、`Capture`）
  - [x] 7. 底盘改用（同上；力矩、转速上限不再在线可调）
  - [x] 8. 新增能力的脚手架 `tool/scaffold/new_capability.py`
  - [x] 9. 文档收尾（AI）
  - 验收：
    - 外部 Flash 自检通过；零偏记录存外部 Flash，复位后沿用；
    - 经调试器改参数、保存，复位与断电后保留，恢复默认可用；写 Flash 时各任务不错过周期，IMU 唤醒延迟不劣于 G3；
    - 台架上 EmberProbe 仍可用（新路径）；
    - 脚手架生成的能力能直接构建、通过检查。
    - [x] 宿主测试、构建、静态检查、故意改坏、脚手架（见进度记录）
    - [x] 固件对照（见进度记录）
    - [x] 验收发现的 2 处已改（`5e871c1`、`9c4f439`），小处一并改（`6cd5f71`）；台架上发现的底盘任务栈余量已改（`c3b3b9d`）
    - [x] 台架：外部 Flash 自检（bringup 的 FreeRTOS 版与裸机版）；零偏记录复位、断电后沿用；改参数、保存，复位、重刷、断电后保留，恢复默认；写 Flash 时不错过周期、IMU 唤醒延迟；参数任务的剩余栈；两节点回归（见进度记录）
    - [ ] EmberProbe 按新路径走一遍调参与录制：查看列表能展开新路径（负责人确认），完整流程负责人 2026-12-06 决定暂缓
- [ ] **姿态解算单精度化**（Decision-20261208-04）：所有芯片共用一份；同一分支另修 DM-MC02 收到 DLC 9–15 的 Classic 帧时写越界
  - [x] 代码与宿主测试（2026-12-08）
  - [x] 云台板静止（2026-12-08，电机没上电）：新旧两份解算同时吃同一路 IMU 数据 10 分钟，航向最多差 0.00006°、倾角 0.00003°、零偏 0.0004 °/s；正式固件 5 分钟各任务错过 0 次，IMU 任务单轮最长 141 µs（原版 140 µs）
  - [x] CAN 溢出（2026-12-08，FDCAN3 内部回环）：DLC 9、15、15 的 Classic 帧都被丢弃并计数，前后的正常帧内容正确，没有 fault
  - [x] 云台板手动转动（2026-12-08，最快 1382 °/s）：新旧两份的航向最多差 0.0008°、倾角 0.0002°；放回原位后倾角回到 0.1° 内，航向差 3.0°，新旧两份相同，不是这次改动引入的，原因见下一条
  - [x] 航向误差的来源（2026-12-08，云台板，调试器供电、没有 24 V，IMU 约 40 ℃，SWD 约 29 Hz 读姿态）：贴着桌面正反各转 3 圈、做两遍，四段分别为 -1080.48°、+1080.24°、+1078.19°、-1079.21°，竖直轴平均少算 0.04%（摆放误差折合约 ±0.05%）；实际采样率 1994.6 Hz 少算的 0.27% 被陀螺灵敏度的正偏差抵消，只改采样率会让竖直轴变差。桌面正转后提起、侧立快速倒转（最快 1656 °/s）两次，对齐放回后航向差 +9.2°、+11.4°，扣掉竖直轴后折合水平两轴少算约 1.2%、1.1%（假设两轴相同，没有单独测）。要修正就三个轴一起标定，等有 24 V、IMU 稳定在 50 ℃ 时做
  - [ ] 电机上电后的 CAN 收发回归；底盘板烧新固件跑一遍
- [ ] **G5 按厂商的板级适配**（负责人 2026-12-08 提前到 G4b 之前，Decision-20261208-01；G5b、G5c 于 2026-12-15 取消，Decision-20261215-03）
  - [ ] **G5a DM-MC01（STM32C593）裸机 bringup**：外设按"HAL2 共用实现 + 板级映射表"写；同厂商共用代码放 `platform/st/common`。
    - 验收：`src/`、`app/` 零改动；DM-MC02 四个固件逐字节不变；DM-MC01 固件零告警、检查通过；上板各项正常（清单见决策）。
    - [x] 代码与离板验收（2026-12-08）：`src/`、`app/` 零改动；DM-MC02 四个 profile 的 Debug、Release 共 8 份 `.bin` 与改动前逐字节相同；DM-MC01 固件 Debug、Release 零告警（Release：Flash 77.6 KB、RAM 32.6 KB）；宿主测试 179 项、框架独立构建、依赖规则、格式、命名检查通过
    - [x] FreeRTOS 版（离板验收 2026-12-08，检查项同上，Release：Flash 83.8 KB、RAM 38.1 KB）：`bringup_dm_mc01` 改跑 FreeRTOS，裸机版改名 `bringup_baremetal_dm_mc01`（Decision-20261208-02）
    - [x] 上板第一轮（2026-12-08，`bringup_dm_mc01` Debug，FreeRTOS，DAPLink + pyOCD 烧录，只接调试器）：
      - Flash 读回逐字节一致，断电重上电能自己启动，没有 fault；
      - 心跳 1 kHz，读到上电后约 144 s 时 14.4 万次无丢失，最大唤醒延迟 17 µs；各任务没有错过周期，剩余栈最少 114 字；
      - 两路 CAN、SBUS、两路 RS485 已启动；两路 RS485 各单独发送约 400 帧，没有失败（没接对端）；
      - 板上时基比主机快 0.58%：系统时钟是内部 RC（HSI，达妙例程相同）。CAN 的时钟由 8 MHz 晶振锁定，不受影响。
    - [x] 系统时钟改由外部晶振锁定（2026-12-08，Decision-20261208-03）：PSI 144 MHz 同时给系统与 CAN，重新导出只动了 `mx_rcc.c` 与两个 `mx_fdcan*.c`；上板读回寄存器一致，60 s 内板上时基与主机差 0.007%，6 万次心跳无丢失
    - [x] 两个 RS485 口对接（2026-12-08）：两个方向各跑 20 s、约 1 万个来回，丢帧、坏帧、串口错误都是 0，往返最长 3.02 ms
    - [x] 姿态解算耗时（2026-12-08，合成输入，不接 IMU）：Debug 固件里的 double 版 VQF 每个陀螺样本 9160 周期、每个加速度计样本 66230 周期，1000 Hz + 1600 Hz 合计占 144 MHz 的 80%，不能这样上车；已改成单精度（Decision-20261208-04，见上）。2026-12-15 在哨兵底盘固件上接真实 IMU 重测（PC 采样）：Release 下全板空闲约 63%，IMU 任务约占 20%；Debug（-O0）下全板空闲不到 2%，IMU 任务约占 60%，见哨兵底盘一项与进度记录
    - [x] 上板第二轮（2026-12-08，Debug；CAN1 接 M3508 + C620，ID 2；USART1 接电流计分电板；电机与电流计用不入库的测试固件，驱动是仓库里的 `DjiMotor`、`PowerMeter`）：
      - CAN1 收：0x202 每秒 1000 帧，丢帧 0。bringup 不发控制帧时 C620 也在发反馈；
      - CAN1 发：每秒 1000 帧；给 ±0.30 A，电调反馈 +0.299 / -0.301 A（电机不转）；转速闭环 ±300 rpm（转子）正反各 2 s，实测 +300 / -316 rpm；
      - 电流计：每秒 100 帧，坏帧 0；M2 路 23.96 V、0.055 A、1.31 W，电机转动时总功率 1.33 → 1.94 W；
      - 发现并修了：CAN 收发器由 PC14 控制的 5 V 供电，打开后约 3 ms 才能用，原来每次复位都进一次 Bus-Off；入口改为先打开 5 V、等 20 ms 再 `boot_init()`，复位 8 次（5 次先断 5 V 半秒）Bus-Off 都是 0；
      - 复位后收到约 55 个控制帧时，C620 会静默 8–9 ms（不发也不应答），之后自己恢复，只试了一台；
      - 测试固件有 7 个任务，默认任务（优先级 24）每秒一次的栈采样让优先级 22 的 1 ms 任务每秒错过 1 次（Debug）。做哨兵底盘的任务表时要留意；
      - 蜂鸣器正常（负责人确认）；裸机版 10 s 各项通过，单轮最长 102 µs（IMU 没接）。
    - [x] 外接 BMI088（2026-12-14 起在哨兵底盘固件上跑）：IMU 就绪，陀螺 998 Hz、加速度计 1618 Hz；2026-12-15 300 s 内传感器错误 0
    - [ ] 余项：CAN2 接设备收发。SBUS 不测：这块板做底盘主控（负责人 2026-12-08）
  - **G5b（DM-MC02 改成 HAL1 共用实现 + 映射表）、G5c（`board.hpp` 与映射表从 `.ioc`、`.ioc2` 生成）取消**（负责人 2026-12-15，Decision-20261215-03）：F407 不再考虑，DM-MC02 是唯一的 HAL1 板；以后有新的 ST 板时再提。G5 做完 G5a 的余项就收尾。
- [ ] **哨兵底盘节点**（DM-MC01，4 全向轮，Decision-20261214-01、-02）
  - [x] 两路 RS485 改 1 Mbps，与 DM-MC02 互通（2026-12-14）
  - [x] 抽出轮式底盘的共用部分，加全向轮策略与宿主测试（2026-12-14）
  - [x] `sentry_chassis_dm_mc01` 的 profile 与组合根；不接电机的启动与链路冒烟（2026-12-14）
  - [ ] 填实测值：轮径、轮子坐标、轮子方向（现在是占位）；核对 IMU 的 x 轴是否朝车头。已定（负责人 2026-12-14）：M3508 换 268:17 减速箱；电调 ID 从左上起逆时针 1–4；IMU z 轴朝上。负责人 2026-12-15 再确认：车头在 1、4 号轮之间，与代码的车体系（x 朝车头、y 朝左）一致；电流计与轮号倒序（1 号轮对电流计 4，见步兵 S1 的电流计一项）
  - [ ] 裁判系统（USART3）、电流计（USART1）接上后核对
  - [ ] 架空轮：逐轮标方向、整定轮速环，再开整车模式。开始前云台板要退出 PC 直控：它开机约 100 ms 就自动放开底盘安全门
  - [x] Debug 固件在 DM-MC01 上算力不够（2026-12-15）：-O0 下 CPU 满载，板间链路任务每秒错过约 430 次周期、底盘任务约 46 次，链路降到约 386 帧/s；Release 各任务不错过周期；只把 -O0 换成 -Og 也不错过周期（试验，见进度记录）。负责人 2026-12-15 定：DM-MC01 保持 Release 固件（带 -g3，gdb 与 EmberProbe 能展开结构体），编译选项不改
- [ ] **哨兵云台节点**（DM-MC02，Decision-20261215-01）：从步兵云台复制组合根（小 yaw + pitch），参数单独一份，操作输入用遥控
  - [x] `sentry_gimbal_dm_mc02` 的 profile、组合根与 preset；构建与检查（2026-12-15，见进度记录）
  - [x] 台架冒烟（2026-12-15）：链路无错误、IMU 就绪、没有遥控时两边的安全门都锁住；参数服务载入 0 个字段（外部 Flash 里步兵云台留下的是空快照），见进度记录
  - [ ] 装上哨兵后标定：电机 ID 与方向、在电机里设零点、小 yaw 与 pitch 的机械限位、IMU 安装方向、重力前馈；遥控换了要重新核对通道
  - [ ] 大 yaw、发射：与步兵云台的大小 yaw 一起做（大 yaw 由云台主控控制，外挂陀螺仪测枪管指向，Decision-20261215-02）
  - [ ] 导航的底盘速度：上位机快照里的 `chassis_vx/vy/wz` 已收到，仲裁还没用，自主导航前接上
- [ ] **G4b 参数通信口**：不接调试器读写参数（G4 的登记表接口）。协议开始前定：RoboLink v0.3 加参数消息，或别的；底盘走底盘板自己的 USB（负责人 2026-12-05）。
  - 验收：不接调试器能改参数，掉电后保留。

## 车到后：上车（阶段 A 余项）

- **底盘**（Decision-20261202-01，[设计](docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/README.md)）：
  - [ ] S1 装车标定（负责人上板）：
    - 8 个关节的方向与舵零位；
    - 电流计通道映射：负责人 2026-12-15 定，步兵与哨兵相同：轮子从左上起逆时针 1–4、车头在 1、4 号轮之间，受硬件设计所限，分电板通道与轮号倒序：1 号轮对电流计 4、2 对 3、3 对 2、4 对 1（代码已改成这个顺序；步兵 2026-12-17 架空逐轮转动，按电流计读数核对一致，哨兵装车后核对）；
    - 轮径与模块坐标；
    - 3508 逐台抽检；
    - 舵向环在机构上重新整定；
    - 底盘板朝向（IMU 安装方向）。
  - [ ] S2 上板：先架空轮，再落地低速（宿主部分与台架复核已完成）。
  - [ ] S3 整车辨识；S4 力控与功率；S5 MPC 离线评估；S6 MPC 上板。
- **板间链路**：[ ] 上车项（遥控开车、拔线刹停）；经滑环、电机全速时复测。
- **云台**（Decision-20261105-01、-20261106-01）：
  - [ ] 第 6 步调参验收：扰动与验收清单、放宽限幅。
  - [ ] LQR + ESO（`AxisLoop` 改写、上板调参、收尾）：实车有小 yaw、小 pitch 后做，云台扩到大 yaw + 小 yaw + 小 pitch。已定（Decision-20261215-02）：大小 yaw 都由云台主控控制；外挂陀螺仪与小 yaw、pitch 固连，用于枪管指向的闭环，板载 BMI088 与大 yaw 固连。开始前定：外挂陀螺仪的型号与接口、大 yaw 电机与是否经滑环。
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

## 阶段 B：F407 C 板（取消）

- 负责人 2026-12-15：F407 将被淘汰，不再考虑（Decision-20261215-03）。

## 阶段 E：框架提取与 MSPM0（第一个外部项目启动时）

- MSPM0 裸机 port 与最小示例（用 G3 的裸机实现）；`git subtree split` 把框架提成独立仓库并保留历史。

## 待负责人

- GitHub：给电控组本仓 Write 权限（否则 CODEOWNERS 不生效）；`main`、`dev` 的分支保护。
- `foray_interfaces`：提交 RoboLink v0.2 的改动（补丁在 `foray_mcu_archive/2026-11-03_foray_interfaces_pr/`）；与算法组合入控制快照的角加速度字段。
- 里程碑合并 `dev` → `main` 的时机。
- G4b 参数通信口用什么协议（RoboLink v0.3 加参数消息要与 `foray_interfaces` 的维护者一起改，或别的）。
- 云台大 yaw（Decision-20261215-02）：外挂陀螺仪的型号、接口与输出（只给角速度还是给姿态）；大 yaw 电机的型号、总线与 ID，是否经滑环无限旋转。

## 验收标准（总）

- [x] 换芯片不改上层：DM-MC01（G5a）`src/`、`app/` 零改动（F407 C 板取消，Decision-20261215-03）
- [x] 裸机与 RTOS 共用能力代码：同一 profile 在两种实现下运行（G3）
- [ ] 不接调试器调参并掉电保存（G4 + G4b）
- [ ] 实车：两节点联调、遥控开车、拔线刹停（上车）
- [x] 框架独立构建与 Cortex-M0+ 构建在 CI 中通过（F1）。2026-12-11 到 12-15 CI 没跑，12-15 放回（Decision-20261215-04）
- [x] CI 架构门禁：依赖方向、生成区、禁止 `file(GLOB)`、链路编解码只在一处。同上

## 进度记录

| 日期 | 阶段 | 内容 | 结果 |
|---|---|---|---|
| 2026-12-04 | G1 | 方向对齐登记（Decision-20261204-02）、15 条 Proposed 改状态、文档减负（plan.md 存档后改写） | 完成 |
| 2026-12-04 | G1 | 删除电机台架 `app/motor_bench` 与宿主测试 | 三个固件的 Debug、Release `.bin` 与 `c7ba042` 逐字节一致；宿主测试 156/156 |
| 2026-12-04 | G1 | `params.hpp` 改具名字段（三个 profile），指南里的示例同步 | 70 个参数对象（3 个 profile × Debug/Release）与改前逐字节一致；bringup 两个 `.bin` 逐字节一致；云台、底盘只有 `boot_init` 变了（编译器改为逐字段写入，Release 多 184/394 字节，Debug 多 256/1576 字节），其余函数与对象大小不变；宿主测试 156/156 |
| 2026-12-04 | G1 | 两块板台架冒烟（`8f8b6c3` 的 arm-debug：云台 `.bin` sha256 前 16 位 `9ba81315ca01dcb7`、底盘 `93f47c68c792395a`；两板不接 24 V 与电机，云台 PC 直控） | 烧录校验通过；两板没有停在故障处理函数，各任务不错过周期；链路 `--watch 180` 平均 479.9 帧/s（逐秒 422–501，随两板任务相位，S2 时 485.6）、超时与各类错误 0；注入后底盘指令逐字段一致；停住云台 1.5 s，底盘安全门在 49.1–52.3 ms 锁住、链路在 46.9–50.0 ms 判离线，恢复后仍锁住；云台 IMU 姿态有效、gimbal 任务约 1000 轮/s。未过两项是环境：没接遥控接收机、电机没上电 |
| 2026-12-04 | G2 | 硬件契约改为命名空间 + 自由函数 + 不透明句柄（Decision-20261204-03），按外设分 7 个提交，最后一个提交加规则 19 与文档 | 每个提交宿主测试 156/156、三个 Debug 固件 0 告警；最终：6 个固件（Debug/Release）、framework、framework-m0plus、host-sim 0 告警，format、naming、arch_check（含规则 19 反例自测）、M0+ 原子检查通过 |
| 2026-12-04 | G2 | 固件大小对照（基准 `8f8b6c3`，`nm -C` 去参数表、旧成员名映射到新自由函数名） | 数据段与 bss 全部不变；Release 符号数不变，代码段 −8～+8 B，变化都在调用 hal 的函数里（按值取句柄，单个 ±2–8 B）；Debug 多 7 个 `HandleAccess::index<…>` 实例（各 20 B，Debug 不内联），代码段 +256～+312 B；port 里改名的本地结构只换名字、大小不变 |
| 2026-12-04 | G2 | 两块板台架冒烟（G2 最终代码的 arm-debug；两板不接 24 V 与电机） | bringup（云台板）21/27：BMI088 SPI 异步与 GPIO 中断唤醒（最大延迟 70 µs）、加热、CAN2/3、SBUS、USB 正常，没停在故障处理函数；未过 6 项是达妙电机与 CAN1 发送，电机未上电、无节点应答，与 G1 相同。节点固件：链路 11/11（488 帧/s，错误 0）；注入逐字段一致；停住云台 1.5 s，底盘安全门在 47.0–50.7 ms 锁住、链路 47.9–51.6 ms 判离线，恢复后仍锁住 |
| 2026-12-05 | G2b | 硬件契约改为虚接口（Decision-20261204-04），按外设分 7 个提交，最后一个提交删 `handle_access.hpp`、改写规则 19、加 `arch_check.py interfaces`、改文档（`ed7b2a5`） | 每个提交宿主测试 156/156、三个 Debug 固件 0 告警；最终：6 个固件（Debug/Release）、framework、framework-m0plus、host-sim 0 告警，host_sim_link 通过，format、naming、scan、atomics、6 个固件的 callbacks 与 interfaces 通过；规则 19 反例自测：src/hal 写虚析构、app 里派生接口、app include `peripherals.hpp` 都被 scan 拦下，用虚析构构建的固件被 interfaces 拦下（`_ZdlPv`，还带进了 `malloc`、`_sbrk`） |
| 2026-12-05 | G2b | 固件大小对照（基准 `614466e`，Release；bringup / gimbal / chassis） | `.init_array` 不变，没有 `operator delete`、`__cxa_pure_virtual`。`.text` +664 / +2360 / +2216 B，`.rodata` +184 / +232 / +184 B（6 张虚表 176 B），`.data` +584 / +464 / +472 B，`.bss` −436 / −340 / −340 B；RAM +148 / +124 / +132 B，Flash +1432 / +3056 / +2872 B。两项超出预期：① 虚表引用了接口的全部成员函数，没调用的也不能被 gc-sections 丢掉，`.text` 增量里 534 / 约 2220 / 约 2110 B 是这类函数（gimbal、chassis 不用阻塞 SPI，也带上了 `HAL_SPI_TransmitReceive`、`HAL_SPI_Transmit` 与 port 的 `blocking()`，共 1614 B），调用点本身只变了约 +120～+132 B；② 原来存 0 号句柄的驱动对象（bringup 的 `g_can_1` 340 B、`g_sbus` 96 B）现在存非零地址，从 `.bss` 移到 `.data`，RAM 不变、初值占 Flash。Debug `.text` +1152 / +4256 / +4096 B |
| 2026-12-05 | G2b | 负责人确认固件对照 | 接受两项超出预期的差异（虚表保留未调用的接口函数、存外设地址的驱动对象移到 `.data`）：H723 上不到 Flash 的 0.3%；以后小 Flash 的芯片复用框架时再考虑拆接口 |
| 2026-12-05 | G2b | 两块板台架冒烟（`ed7b2a5` 的 arm-debug：bringup `.bin` sha256 前 16 位 `9902aae7c8f7ba04`、云台 `a1b6cd7dc53c355f`、底盘 `ccf297eb3b7508b9`；两板不接 24 V 与电机） | 烧录校验通过。bringup（云台板）21/27：BMI088 SPI 异步与 GPIO 中断唤醒（最大延迟 73 µs）、陀螺 1995/s、加速度计 1607/s、CAN2/3、SBUS、各任务栈正常，没停在故障处理函数；未过 6 项是达妙电机与 CAN1 发送，电机未上电，与 G1、G2 相同。节点固件：第一次判定 10/11，云台发 445 帧/s（门限 450）；逐秒看 469–477，复位底盘板换了任务相位后 498–501，复测 11/11（499.7 帧/s，往返最长 3697 µs，错误 0），是两板任务相位所致（G1 记录过逐秒 422–501）。注入逐字段一致、安全门放开；停住云台 1.5 s，底盘安全门在 48.6–51.9 ms 锁住、链路 46.2–49.6 ms 判离线，恢复后安全门仍锁住、链路重新在线 |
| 2026-12-05 | G3 | 负责人照实施指引写代码，6 个提交：`abb5963` 契约与 mock、`df4ac79` 裸机实现、`42ba6ee` FreeRTOS 实现、`c7cc317` 运行器原地改用 OS 契约、`faaf8d7` 运行器移入框架、`1f72f7c` profile 选 OS | 每个提交单独构建（`git archive` 出的副本）：宿主测试 164 / 165 / 165 / 165 / 167 / 167 全过，三个 Debug 固件 0 告警，arch_check scan 通过。`abb5963`、`df4ac79` 的三个 `.bin` 与 `bbff97e` 逐字节一致；`faaf8d7` 与 `c7cc317` 的符号名（`common::` 换成 `scheduler::`）与大小完全一致，只差断言里的函数名字符串 16 B；`1f72f7c` 的三个 `.bin` 与 `faaf8d7` 逐字节一致 |
| 2026-12-05 | G3 | AI 验收：干净构建与检查（`1f72f7c`） | 8 个固件（4 个 profile × Debug/Release）、host-tests、host-sim、framework、framework-m0plus（照 CI 只取框架文件）0 告警；宿主测试 167/167；format、naming（含裸机 bringup 的编译数据库）、arch_check scan、6 张依赖图（宿主、框架、4 个固件）、M0+ 原子检查（含 `libcheck_os_baremetal.a`）、8 个固件的 callbacks 与 interfaces 全过。故意改坏 20 处都被拦下：文本扫描 6 处（能力、驱动头、算法库、topic、`params.hpp` include OS 对象或运行器报规则 20，组合根 include `FreeRTOS.h` 报规则 10）；测试 9 处（运行器按表序不按优先级、周期点按 now 重算、取走通知不跑；裸机 `begin_main_loop` 不调钩子、定时器周期点按 now 重算、`PeriodicSleep` 错过也睡、队列不回绕；mock `PeriodicSleep` 错过也睡、互斥不查持有者）；编译 3 处（任务表优先级 32、栈 64 字报 `static_assert`；`Thread` 成员初值不是常量表达式时宿主测试的 constexpr 实例编不过）；固件对照 2 处（`Thread` 成员初值为对象地址时 `g_runner` 进 `.data`，Flash +14 KB；初值是 `reinterpret_cast` 时固件照样编过、多一个全局构造，只有宿主测试拦得住） |
| 2026-12-05 | G3 | 固件大小对照（基准 `bbff97e`，Release；bringup / gimbal / chassis） | `.data`、`.init_array` 不变，`g_runner` 仍在 `.bss`。`.text` +768 / +792 / +808 B，`.rodata` +24 / +16 / +16 B（裸机路径按优先级排好的下标表），`.bss` +316 / +256 / +260 B。代码的变化：`boot_init_rtos` 内联了运行器的两条路径（+352 / +380 / +380 B）；新链进来 `Thread::start`、`PeriodicSleep`、`threads_supported` 等，以及 `vTaskDelete` 与 `vListInsertEnd`（线程入口返回后删除任务，+202 B）。`g_runner` 每个任务多 48～52 B（线程存储 128 B 对 `StaticTask_t` 96 B，裸机路径的两个时刻）。裸机 bringup 比 FreeRTOS 版 `.text` 少 1504 B |
| 2026-12-05 | G3 | 验收发现的问题 | **要改 3 处**：① `platform/os/freertos/mutex.cpp` 的 `Mutex::unlock()` 把 `xSemaphoreGive` 写在 `configASSERT(...)` 里，`configASSERT` 定义为空的板（FreeRTOS 不定义时的默认）上锁永远放不掉；② `arch_check.py` 的 `ALLOWED["assembly"]` 还放行 `os` 层，依赖图拦不住组合根再链接 `os_freertos_<板>`（去掉后 4 个固件的依赖图仍通过）；③ 根 `CMakeLists.txt` 没查 `BASE` 指向同一块板的 profile（决策第 5 点）。**可选的小处**：`timer.hpp` 关于链表的说明改成"对象要是静态存储"；`config/CMakeLists.txt` 的"两个可执行文件里不能同时有"改成"一个固件里只能有一份"；裸机 `queue.cpp` 的 `send()` 注释说的是中断、查的是临界区；FreeRTOS 实现 4 个 .cpp 里没用到的 `#include <new>`；mock 一次推进里周期定时器多次到期时先收齐再回调，回调里 `stop()` 拦不住已收的几次；运行器没有 constexpr 实例守住常量初始化；`abb5963` 提交信息写宿主测试 165，实际 164 |
| 2026-12-05 | G3 | 改验收发现的问题（负责人让 AI 直接改）：`4a7d11d` 三处要改的（`Mutex::unlock()` 先放锁再断言；组合根不再放行 `os` 层；`BASE` 只能指向同一块板的 profile），`4b8ae0d` 小处（`timer.hpp` 要求静态存储、两处注释、FreeRTOS 实现去掉没用的 `<new>`、运行器宿主测试加 constexpr 实例）。没改的：mock 周期定时器先收齐再回调（只影响回调里 stop 的测试写法）、`abb5963` 提交信息里的测试数（不改历史） | 8 个固件、host-tests、host-sim、framework、framework-m0plus 0 告警；宿主测试 167/167；format、naming（7 个编译数据库）、arch_check scan、5 张依赖图、M0+ 原子检查、8 个固件的 callbacks 与 interfaces 全过。反例：组合根链接 `os_freertos_dm_mc02` 被依赖图拦下（改前的 arch_check 放行）；`BASE` 指向别的板时配置报错，同板的 `bringup_baremetal_dm_mc02` 照常配置 |
| 2026-12-05 | G3 | 台架回归（`4b8ae0d` 的 arm-debug：bringup `.bin` sha256 前 16 位 `2fd377fb138cd8ba`、裸机 bringup `0983a2c899e53bf2`、云台 `6c675794d737c93d`、底盘 `4de3324d42062de5`；两板不接 24 V 与电机） | 烧录校验通过。**bringup（FreeRTOS，云台板）21/27**，与 G2b 相同（未过 6 项是达妙电机与 CAN1 发送，电机未上电）：陀螺 1987/s、加速度计 1596/s，heartbeat 998 轮/s、不错过周期，各任务栈正常。IMU 唤醒最大延迟与基线（`bbff97e`，`.bin` 与 G2b 相同）交替烧录、每次复位后测，各 3 次：G3 88 / 111 / 95 µs，基线 89 / 198 / 73 µs，超过 200 µs 的都是 0 次——单次最大值随启动相位波动，G3 不劣于改前。**裸机 bringup（云台板）16/22**：heartbeat 1000 轮/s、不错过周期，monitor 收到全部心跳，陀螺 1997/s、加速度计 1604/s，IMU 唤醒最大延迟 147 µs（协作式，只记录），超过 200 µs 的 0 次，CAN2/3、SBUS 正常，没停在故障处理函数；栈水位不采样、没有 USB，未过 6 项同上。**两节点**：链路 11/11（10 s 平均 486.1 帧/s，`--watch 20` 逐秒 486→500，第 6 s 起 498–500；超时与错误 0；往返最长 3359 µs；两板 board_link 任务 1000 轮/s、不错过周期）；注入 3/3（逐字段一致，安全门放开）；停住云台 1.5 s 4/4（安全门 48.1–51.4 ms 锁住、链路 45.7–49.0 ms 判离线，超时都是 50 ms；恢复后安全门仍锁住、链路重新在线）；注入已关 |
| 2026-12-05 | — | CI 的 `lint-python` 自 G1 起在 `dev` 上一直失败（与 G3 无关） | ruff EXE001：5 个带 shebang 的脚本没有可执行位（`tool/referee/{replay,make_golden}.py`、`tool/debug/{link_check,board_link}_probe.py`、`tool/board_link/make_golden.py`）；本地 black 26.10 另有 5 个文件要重排（含 `tool/ci/arch_check.py`）。其余作业（lint-c、lint-naming、lint-arch、host-tests、framework、firmware）在 `dev` 上全绿。另开一步修 |
| 2026-12-06 | G4 | 负责人照实施指引写代码，17 个提交：`21059bb` nvs 契约与 mock、IMU 遇忙重试，`9c7d8fc` 外部 Flash 实现与 bringup 自检，`a4ea0fe` 零偏记录搬到外部 Flash、删内部 Flash 的实现，`dbaf015` `middleware_param`，`175344d` `middleware_record`，`399044f` 云台，`8cb774b` 底盘，`3d260f0` 脚手架；其余 9 个是改名、格式、测试与小修（`483e82e` 至 `a4c4583`） | 交给验收 |
| 2026-12-06 | G4 | AI 验收：构建与检查（`a4c4583` 加验收的修改，即 `6cd5f71`） | 8 个固件（4 个 profile × Debug/Release）、host-tests、host-sim、framework、framework-m0plus 0 告警；宿主测试 179/179；format、naming（arm-debug、arm-release、host-tests、framework 与云台、底盘的 arm-debug 6 个编译数据库）、arch_check scan、6 张依赖图（宿主、框架、4 个固件）、M0+ 原子检查、8 个固件的 callbacks 与 interfaces 全过；black 通过，pytest 11/11。ruff 只报 3 处 EXE002：工作区在 exFAT 上，所有文件都带可执行位，git 里是 100644，CI 不受影响。脚手架：在临时副本里生成一个能力（`power_limit`，接进底盘 profile），宿主测试与底盘固件构建、format、naming、arch_check 通过 |
| 2026-12-06 | G4 | AI 验收：故意改坏 | 18 处都被拦下。编译 3 处：云台字段表删一项、两项同偏移报 `check_fields` 的 `static_assert`；`Group` 的构造去掉 `constexpr` 时宿主测试的 constexpr 实例编不过。测试 14 处：mock 的 `write()` 不看强制忙；`BiasStore` 遇忙置为不可用；IMU 遇忙清掉待写记录、启动期不等；`reject()` 不改回 `pending_`；载入时接受没有 END 的快照、不核对 CRC、启动时读不出来当作写坏；不等各组生效就保存、一轮写两条、写满时运行期擦除、键不含类型、`add()` 放过重名的组；`Recorder` 忽略抽样。pytest 1 处：脚手架遇到已有目录照写。其中"接受没有 END 的快照"原来的用例抓不到（只写到 BEGIN），改用例后抓到 |
| 2026-12-06 | G4 | 固件对照（基准 `dev` 的 `0af8572`，arm-debug；bringup / 裸机 bringup / 云台 / 底盘） | `.init_array` 4 个固件都不变：参数组与录制缓冲常量初始化，`g_param` 在 `.bss`。bringup 两个：`.text` +7584 / +7568 B、`.rodata` +1016 B（外部 Flash 的实现与 HAL 的 OSPI 驱动、FlashCheck），`.data` +8 B，`.bss` +96 / +88 B。云台 / 底盘：`.text` +13848 / +14872 B（外部 Flash、两个服务、组合根的登记与参数任务）；`.rodata` +3872 / +7968 B（字段表与字段名，底盘 `TUNABLE_FIELDS` 1236 B）；`.data` +116 / +384 B（能力对象换成参数组与录制缓冲）；`.bss` +6336 B（`g_param` 4064 B，`g_runner` +2240 B：参数任务的栈 2 KB 与控制块）。DTCM 用到 113 / 111 KB（共 128 KB），Flash 约 360 KB（共 1 MB） |
| 2026-12-06 | G4 | 验收发现的问题（AI 直接改，`5e871c1`、`9c4f439`、`6cd5f71`） | **改了 2 处**：① `param::Store::open()` 启动扫描时读不出来（芯片不应答、一直忙）记为写坏，下次启动整区擦除，没读到快照却把存过的参数擦掉；改为这次上电不可用、不保存、不压缩，加用例 `unreadable_region_is_not_erased`，故意改回由它抓到；② 参数任务的栈 256 字不够：写一条要经 Store、外部 Flash 的 `write()`（读回检查用 256 B 缓冲）与 HAL，按 `-fstack-usage` 逐层累加 arm-debug 约 1.22 KB，加上切换保存的上下文超过 1 KB；改为 512 字。**小处**：`flash_check.cpp` 没用到的常量；`incomplete_snapshot_is_ignored` 改成写出 ENTRIES 再断电。**没改的**：没接外部 Flash 的板启动时最多多等 2.5 s（等 WIP 清零后才判"芯片不在"）；登记表的键表与条目重复存键（约 1 KB RAM）；调试器改了 `pending_` 但没加 `sequence_` 时请求保存，没生效的值会被存进去（保存读 `pending_`，平时它等于生效的值）。与实施指引不同的写法：控制块是 `g_param.control`（公开成员，不带下划线）；字段名最长 48；参数任务栈 512 字；规则 11 的文本扫描放行 `src/middleware/param`（决策已补记） |
| 2026-12-06 | G4 | 台架验收（arm-debug：bringup `.bin` sha256 前 16 位 `bc8b8dcd894cab75`、裸机 bringup `27e606fa2e708ab3`、云台 `844ae5f4b3824893`（`6cd5f71`）、底盘 `a0dfe126ec08649d`（`c3b3b9d`）；两板不接 24 V 与电机） | 烧录校验通过。**bringup（FreeRTOS，云台板）27/33**：新增的外部 Flash 6 项全过，未过 6 项同 G3（达妙电机与 CAN1，电机未上电）；JEDEC ID EF 40 17，状态寄存器 1/2/3 = 0x00/0x02/0x60（没有写保护，QE = 1）；自检写 64 条、读回一致 64 条，`write()` 返回时仍在编程 63 次；页编程典型 67 µs、最长 110 µs，64 KB 块擦除 0.29 s；IMU 唤醒最大延迟 70 µs（从上电累计，覆盖自检写 Flash 的时段），超过 200 µs 的 0 次；各任务栈正常。**裸机 bringup 22/28**：外部 Flash 6 项全过（返回时仍在编程 64 次，页编程最长 82 µs），IMU 唤醒最大 125 µs。**零偏记录**：两板第一次上电各写 1 条（遇忙 0）；复位后 `bias_source` 为 STORED；断电再上电（复位原因寄存器 0x00FA0000，有上电复位标志）仍为 STORED。**参数**：云台 `yaw.angle.kp` 8 → 9、底盘 `vehicle.align_tolerance_rad` 0.1 → 0.12，立即生效（拒绝 0）；保存 `last_save = 1`（3 条记录）；复位、重刷固件、断电后都载入（`loaded_fields = 1`，不压缩）；恢复默认立即生效并存一份空快照，复位后仍是默认值（`loaded_fields = 0`）。**写 Flash 时的计时**：两板各连续改参数并保存 31 次（11.5 s），各任务错过周期 0、超时运行 0，IMU 写零偏记录遇忙 0；参数任务单轮最长 403 / 367 µs，剩余栈 179 / 189 字（用掉约 1.3 KB，原来的 256 字不够）。**两节点**：链路 11/11（500.0 帧/s，往返最长 3723 µs，含压测时段，应答上限 4000 µs）；注入 3/3；停住云台 1.5 s 4/4（安全门 49.0–52.5 ms 锁住、链路 46.3–49.8 ms 判离线）；注入已关。**台架上发现并改了**：反复改参数后底盘任务（1024 字）只剩 98 字，`apply_parameters()` 栈帧 904 B；`c3b3b9d` 改为栈上只放一份参数（504 B），同样压测后剩 193 字。**EmberProbe 0.9.5**：带指针成员的对象在"ELF 全部变量"里按声明顺序最多列 200 条成员，`g_chassis`（约 1300 条）、`g_gimbal`（约 344 条）的 `parameters_`、`capture_` 列不出来也搜不到；把整个对象加进查看列表、在卡片里展开可用（负责人确认），写进 `tool/debug/README.md`。按新路径走一遍调参与录制，负责人决定暂缓。**合入前（`c3b3b9d`）全套检查重跑**：format、arch scan、7 张依赖图、宿主测试 179/179、host-sim、框架副本与 M0+ 原子检查、8 个固件（Debug、Release 各 4 个，0 告警）的回调与接口类检查、naming、全新 clone 里的 ruff / black / pytest 11/11 都通过；在另一个目录重新构建的 4 个 arm-debug `.bin` 与上板的逐字节一致 |
| 2026-12-05 | — | 修 `lint-python`：`4df33de` 给 5 个带 shebang 的脚本加可执行位（本仓 `core.fileMode=false`，本地 ruff 看不出来）；`371d027` black 26.10 格式化 5 个文件（ruff 一直失败，black 这一步没跑到，期间积下的长行），登记进 `.git-blame-ignore-revs`（`0af8572`） | 全新 clone 里用与 CI 相同的 ruff 0.17.6、black 26.10.1 检查通过；三个标准帧生成器 `--check` 一致；`dev` 的 CI（run 47509264423）8 个作业全绿 |
| 2026-12-14 | 哨兵底盘 | DM-MC02 ↔ DM-MC01 通讯（1 Mbps，bringup 的 LinkCheck，DM-MC02 USART2 发起、DM-MC01 USART2 应答，各 300 s） | DM-MC01 用 Debug：约 14.9 万次往返，DM-MC02 丢 12、坏帧 4、迟到 2，往返最长 5014 µs。错误只出现在 DM-MC01 链路任务错过周期的时段（Debug 下 2 次/s）：应答晚于 4 ms，与重发撞在一起，不是接线。DM-MC01 用 Release：丢包、坏帧、串口错误都是 0，往返最长 3105 µs，错过周期 0 |
| 2026-12-14 | 哨兵底盘 | 步兵底盘改用 `SwerveChassis` 的新旧对照 | 同一组随机输入 24 万拍，力矩、阶段、报告、录制逐位相同（-O0、-O2）；可调字段表 103 项相同；固件 Flash +336 B。没有上板回归 |
| 2026-12-14 | 哨兵底盘 | 构建与检查 | 宿主测试 185/185；固件 11 个构建（7 个 profile，裸机两个与 DM-MC02 bringup 只编了 Debug）0 告警；format、arch scan、依赖图、回调与接口类检查、framework 与 framework-m0plus 构建通过。命名：宿主编译库全量与新组合根通过，固件编译库的全量检查留给 CI |
| 2026-12-14 | 哨兵底盘 | 冒烟（DM-MC01 `sentry_chassis_dm_mc01` Release，`.bin` sha256 前 16 位 `5ED380CCDD61977F`；DM-MC02 `infantry_gimbal_dm_mc02` Debug `560467B01A88E82C`；没接电机、裁判系统、电流计，整车模式关） | 300 s：两端超时、序号跳变、CRC、串口错误都是 0；两板各任务错过周期 0，无 fault；IMU 就绪、陀螺 998 Hz；4 个轮子报离线、力矩为 0。重新烧录云台板期间安全门锁住过 1 次，云台板恢复后自动放开。链路平均 488.8 帧/s（前 10 s 是 500），不是丢包，原因没查 |
| 2026-12-15 | 哨兵底盘 | 台架：DM-MC01 Debug 固件与 DM-MC02 联跑（`f6c9a8e`，本机 Arm GNU 14.2 构建；DM-MC01 `sentry_chassis_dm_mc01` Debug，`.bin` sha256 前 16 位 `33516144BC665C42`；DM-MC02 `infantry_gimbal_dm_mc02` Debug `560467B01A88E82C`，与 12-14 相同；RS485 已接，没接电机、裁判系统、电流计，整车模式关；300 s，只读不停核） | 两板没有 fault；IMU 陀螺 998 Hz、加速度计 1618 Hz，传感器错误 0。**DM-MC01 CPU 满载**：各任务每秒错过周期 board_link 432.8、power_meter 163.4、referee 119.9、chassis 46.1，imu 0；单轮最长 board_link 2961 µs、chassis 1656 µs。链路 386.4 帧/s（两端收到的帧数相同，云台等应答所以发慢了）；300 s 内云台端超时 3，两端序号跳变各 1，云台端 CRC 1，底盘端串口错误 1、丢弃字节 25。PC 采样（DWT_PCSR 12000 次）：空闲 1.6%，IMU 任务约 60%，中断约 20%。12-14 bringup 上看到的错过周期是默认任务的栈采样挡住了优先级 22 的链路任务；哨兵固件的链路任务（26）已经排在默认任务（24）之上，这次是算力不够，不是任务排列 |
| 2026-12-15 | 哨兵底盘 | 对照：同一份源码只把 -O0 换成 -Og（另开构建目录，`CMAKE_BUILD_TYPE=Og`，`CMAKE_C_FLAGS_OG`、`CMAKE_CXX_FLAGS_OG` 为 `-Og -g3`，源码与 CMake 不改，不入库）；条件同上，300 s | `.text` 120088 B（Debug 223672 B、Release 102288 B）。各任务错过周期 0，单轮最长 chassis 298 µs、board_link 313 µs、imu 104 µs；链路 485.9 帧/s，两端超时、序号跳变、CRC、串口错误、丢弃字节都是 0。PC 采样：空闲 55.7%，IMU 任务约 26% |
| 2026-12-15 | 哨兵底盘 | 对照：Release（`75C917841CBA1883`，比 12-14 多了 `a131a15` 的参数）；条件同上，300 s；测完板上留的是这一份 | 各任务错过周期 0，单轮最长 chassis 239 µs、board_link 249 µs、imu 68 µs；链路 489.4 帧/s，两端超时、序号跳变、CRC、串口错误、丢弃字节都是 0。PC 采样：空闲 63.1%，IMU 任务约 20% |
| 2026-12-15 | 哨兵云台 | 构建与检查（`8074a8f`，本机 Arm GNU 14.2） | `sentry_gimbal_dm_mc02` Debug、Release 0 告警（Release Flash 144408 B、DTCM 114904 B）；固件依赖图、HAL 回调与接口类符号检查（Debug、Release）、`arch_check.py scan`、`format.py --check`（clang-format 18.1.8）通过；命名检查（clang-tidy 18.1.8，哨兵云台、哨兵底盘、步兵底盘的 Debug 编译库）287 个编译单元无命名问题，4 个测试头文件缺宿主测试的编译库没查。`infantry_gimbal_dm_mc02` Debug 的 `.bin` 与改前相同（`560467B01A88E82C`）。台架冒烟没做：两个调试器从 USB 上掉了 |
| 2026-12-15 | 哨兵云台 | 台架冒烟（DM-MC02 `sentry_gimbal_dm_mc02` Debug，`ed84777` 的代码，`.bin` sha256 前 16 位 `0B6EC8920914AFB0`；DM-MC01 `sentry_chassis_dm_mc01` Release `75C917841CBA1883`；RS485 已接，没接遥控接收机与电机；60 s，只读不停核） | 烧录后 `verify_image` 通过；两板没有 fault。链路 488.5 帧/s，云台端自启动以来超时、序号跳变、CRC、串口错误都是 0，底盘端 60 s 内也是 0；两板各任务错过周期 0。云台 IMU 就绪、陀螺 1995 Hz、传感器错误 0。没有遥控：仲裁 `input_connected` 0、`run` 0，云台安全门锁住、没放开过；底盘安全门锁住，60 s 内没有放开（底盘板开机后放开、锁住各 1 次：先连着的是换固件前的步兵云台，它的 PC 直控放开了底盘，换成哨兵云台后锁住）。参数服务：外部 Flash 里有步兵云台留下的快照（序号 33），载入字段 0、不认识的键 0。电机没接，两个关节离线 |
| 2026-12-15 | G5 | 登记 Decision-20261215-03：F407 C 板不再考虑，取消阶段 B，G5b、G5c 不做；总验收"换芯片不改上层"只看 DM-MC01，算完成 | plan.md、architecture.md（v2.24）、tree.md、README.md 同步；代码不改 |
| 2026-12-15 | 文档 | 全部文档对照现状更新；登记 Decision-20261215-04（CI 现状）。查 GitHub Actions：`dev` 自 `2a58e75`（#14）起连续 8 次失败，都是 `cxx / lint-c` 的格式检查——组织模板装 clang-format 23.1.5，`format.py` 要求 18 | plan.md 当前状态与合入检查、AGENTS.md §6、architecture.md §5.1、§5.3、§6（v2.25）、tree.md、框架使用指南 §7 与 §8、`test/host/README.md`、`platform/st/dm_mc01/README.md`；代码与 `ci.yml` 不改 |
| 2026-12-17 | 上车 S1 | 步兵底盘板单板：CAN1 接 4 台 M3508（C620，ID 1–4），电流计已接，接线按电流计通道与轮号倒序的约定；没有云台板、没有板间链路，安全门锁住。板上原有固件与本机各构建都对不上，改烧 `7df08c8` 的 `infantry_chassis_dm_mc02` Debug（Windows，Arm GNU 14.2，`.bin` sha256 前 16 位 `D88885E67A5F27A9`，烧录校验通过）；SWD 只读，按板上时间取 5.09 s | 4 台都在线：0x201–0x204 各 1003–1005 帧/s，关节 online、feedback_valid，fault 0，温度 21–22 ℃，转速 0，发出的指令 0。CAN1 收 4016 帧/s，无人认领 0、解不出的帧 0、别的主机的控制帧 0。电流计 100 帧/s，坏帧、丢弃字节 0，4 路 23.55–23.56 V、0.052–0.054 A（电机不出力，分不出通道与轮的对应，等双板放开安全门后核对）。6 个任务错过周期 0，没有停在故障处理函数。ID 与位置：负责人按 1–4 号轮（左上起逆时针）逐个手转约 1 圈，SWD 10 Hz 读多圈转子计数，依次动的是 ID 1、2、3、4，每段只有一台在动，与 `WHEEL_ESC_ID` 及代码的轮序一致；转子 −15.0、+16.4、−12.5、−11.7 圈（按 268:17 折合轮 −0.95、+1.04、−0.79、−0.74 圈）。这次没有约定手转方向，正负号不能用来标定轮子方向 |
| 2026-12-17 | 上车 S1 | 步兵两板联上：两个调试器换过位置，`72000F4A76` 接底盘板（仍是上一条的固件，读回一致），`8D86347A76` 接云台板（原有固件与本机构建对不上，改烧 `7df08c8` 的 `infantry_gimbal_dm_mc02` Debug，`.bin` sha256 前 16 位 `560467B01A88E82C`，PC 直控）；RS485 已接，没接遥控。然后电流计通道核对：车架空，经调试器写 `g_chassis.command_`，按 1–4 号轮逐个转速模式 5 rad/s 转 4 s、停 3 s，其余关节力矩 0，负责人在车旁看 | 链路 11/11（500 帧/s，往返最长 2795 µs，错误 0），底盘安全门放开 1 次、锁住 0 次。逐轮转动：只有被指令的轮有转速反馈；负责人目视确认依次是左上、左下、右下、右上，每次只有一个轮在转；电流计按轮序的读数也只有同一项升高：1–4 号轮依次 +5.55、+4.51、+4.86、+6.35 W（0.25–0.33 A，静止 0.055–0.059 A、1.28–1.37 W），其余三项不变，倒序映射（`channel_of_wheel` = 3、2、1、0）正确。指令生效 8 次、拒绝 0，结束时 `enable` = 0、模式与目标清零。顺带看到：轮速只到 3.5–4.2 rad/s（目标 5），输出约 0.9 N·m：速度环积分限幅 0.3 加 kp 0.5，架空时的摩擦力矩下稳态误差约 1.2 rad/s，留给 S1 的轮速环整定 |
| 2026-12-21 | 遥控 | SBUS 帧同步与丢帧断开（`fix/sbus-frame-sync`，从 `dev` 切出）：现在的接收机帧尾是 0x01–0x0F 循环序号，原解析器每 15 帧只收到一个对的，还收进错位的帧。改为只在线路空闲后认帧头、接受序号帧尾；连续丢帧标志超过 100 ms 按断开处理（接收机关机后约 1 s 才置失控保护）。加实测数据 `test/data/sbus`（[日志](docs/ai/log/2026-12-21-claude-遥控帧同步.md)） | 宿主测试 189/189；八个 profile 的 Debug、Release 零告警（丢帧断开只重编了链接 `app_remote` 的两个云台）。实物录 209.6 s：13956 帧全收、拒帧 0。上板（DM-MC02 `sentry_gimbal_dm_mc02` Debug，`.bin` sha256 前 16 位 `2B3B4E9D2263570D`，不接电机、不上 24 V）：约 70 帧/s、拒帧 0，任务错过周期 0；关遥控器、拔接收机都约 0.1 s 锁住安全门，恢复后要重新拨总开关才放开。待：接电机后的停车、经板间链路的底盘安全门 |

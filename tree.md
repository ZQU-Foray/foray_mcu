# 目录结构说明（foray_mcu）

> 本文件只描述目录与职责，不记进度（进度见 [plan.md](plan.md)，Decision-20261204-02 第 7 条）。
> 目标结构以 [docs/ai/architecture.md](docs/ai/architecture.md) 为准；"目标结构"一节里标了阶段的项还没落地。

## 当前结构

```text
foray_mcu/
├── .git/                     dev（日常开发）+ main（里程碑）；tag baseline/a2cfd16；origin = GitHub ZQU-Foray/foray_mcu；legacy remote（ControllerCode 历史）
├── .gitignore / .gitattributes / .clang-format / .clang-tidy   仓库规则、格式与命名配置
├── .git-blame-ignore-revs     git blame 忽略的纯格式/纯改名提交
├── .foray-layer / CODEOWNERS  组织合规件（layer: MCU；@ZQU-Foray/电控组）
├── .github/workflows/ci.yml   CI：lint-python、test-python、cxx / lint-c（组织仓的可复用工作流，clang-format 固定 18.1.8）；本仓作业 host-tests、framework、firmware
├── .github/actions/setup-arm-gcc/   framework、firmware 作业共用：安装 xPack Arm GNU 工具链与 Ninja
├── README.md / AGENTS.md / plan.md / tree.md / decision.md   五件套
├── .clangd                    clangd 设置（P2 从迁移源的 DM_MC02 移来）
├── CMakeLists.txt / CMakePresets.json   根工程（P1）：固件唯一开关 -DPROFILE；preset arm-debug、arm-release、host-tests、framework、framework-m0plus（框架独立构建，-DFRAMEWORK_ONLY=ON，F1）
├── cmake/
│   ├── toolchains/           arm-gcc-cortex-m7、arm-gcc-cortex-m33（DM-MC01）、arm-gcc-cortex-m4f、arm-gcc-cortex-m0plus、host（-m4f 现在没有板用，留给 TM4C 等 M4F 板；-m0plus 现只用于框架独立构建；host 的 Debug 构建开 libstdc++ 断言）
│   └── targets.cmake         严格告警、OBJECT 库目标文件传递、固件产物、烧录目标
├── src/                      框架（include 根：#include "hal/can.hpp"）
│   ├── CMakeLists.txt        框架的全部 target：hal、hal_os、boot、utils_*、middleware_*、lib_*、driver_*（框架库带 -Wdouble-promotion）
│   ├── README.md             迁移源 Libraries/README.md（正文为旧路径，F1 更新）
│   ├── hal/                  硬件契约（每类外设一个抽象接口类：can、gpio、nvs、pwm、spi、uart、usb_cdc；callback.hpp、init.hpp）；os/ 为 OS 契约（clock、critical_section、signal；thread、mutex、queue、timer 只给调度器，规则 20，G3）。nvs 是块设备契约（Decision-20261125-03；G4 改成不等待：`BUSY`、`busy()`、`wait_until_idle()`，Decision-20261205-02）
│   ├── boot/                 boot.h：生成区唯一调用的启动入口（F2）
│   ├── utils/                math、crc（F1 第 1 步由 lib 移入）、concurrency（spsc_queue、latest_value，F1 第 2 步）
│   ├── middleware/           fsm（F1 第 1 步由 lib 移入）、topic（topic.hpp，F1 第 4 步）、robolink（上位机链路协议，阶段 A）、scheduler（任务运行器 task_runner.hpp，G3 由 app/common 移入）、param（可调参数：field.hpp 字段表与编译期核对、group.hpp 参数组、registry 登记表、store Flash 快照存储）与 record（录制缓冲 recorder.hpp，只有头文件）（G4，Decision-20261205-02）
│   ├── lib/                  control（pid、slope、heater_control、state_feedback）、estimate（vqf、四元数 EKF、零偏标定、bias_store、eso）、filter、kinematics（omni/mecanum 的 Kinematics、四舵轮的 Swerve、四全向轮的 Omni）、component（目录名即命名空间名）
│   └── driver/               can_bus（CAN 总线分发）、motor（joint.hpp 关节；dji/、dm/ 品牌驱动与型号常量，Decision-20261102-03）、bmi088、buzzer、ws2812、protocol/{dji,dm,sbus}（构造时拿 hal 接口的引用，G2b）、protocol/referee（裁判系统帧层、命令表与接收解码，Decision-20261126-01）、protocol/power_meter（电流计分电板帧层与解码，Decision-20261128-04）、protocol/board_link（板间链路帧层：定界与组帧，Decision-20261202-02）、protocol/imu_link（外挂陀螺仪链路的消息编解码，帧层复用 board_link，Decision-20261221-01）
├── app/                      产品（include 根：#include "topics/bringup.hpp"）；固件与宿主构建都加入
│   ├── CMakeLists.txt        产品的全部 target：app_topics、app_actuator、app_imu、app_pc_link、app_referee、app_gimbal、app_remote、app_command、app_bringup、app_chassis、app_power_meter、app_board_link、app_imu_link
│   ├── topics/               topic 清单：bringup.hpp（heartbeat、imu_event、imu、sbus）、safety.hpp（stop）、imu.hpp（event、attitude）、pc_link.hpp（control）、operator_input.hpp（共用的操作输入类型）、remote.hpp（input）、command.hpp（gimbal、chassis）、gimbal.hpp（state）、chassis.hpp（state）、referee.hpp（match、self、power、ammo、team、field、events、link、map_command）、power.hpp（measurement）、all.hpp（topics::ALL）；约定见 README.md
│   ├── imu/                  IMU 能力 Imu：云台姿态 imu.attitude、上电快速零偏（0.5 s）与后台精确标定、Flash 零偏-温度记录、yaw 归零（Decision-20261103-01、20261125-02、20261125-03）
│   ├── pc_link/              上位机链路能力 PcLink：RoboLink v0.2 经 USB，姿态上传、控制快照发布到 pc_link.control（Decision-20261103-01）；快照的角加速度前馈见 Decision-20261126-02
│   ├── referee/              裁判系统常规链路能力 Referee：帧层定界、20 条命令解码、快照与派生量、0x0303/0x0206 去重、链路判活，发布 referee.* 9 个 topic（先只收，Decision-20261126-01）
│   ├── actuator/             安全门 SafetyGate：按 safety.stop 集中禁止关节出力（Decision-20261102-03）；PowerOutputs：板上可控 24 V 输出，从 bringup 移入（Decision-20261105-01）
│   ├── chassis/              轮式底盘能力 BasicChassis<策略>（Decision-20261214-02）：共用状态机、轮速环、手动模式、录制与指令整形 CommandShaper（command_shaper.*：钳位、云台系斜坡、按 θ 转到车体系），字段表在 fields.hpp 拼成。SwerveChassis：4 轮（M3508）+ 4 舵（GM6020），策略 swerve_drive.*（Swerve 逆解）。OmniChassis：4 个全向轮、没有舵，策略 omni_drive.*（Omni 逆解）。整车速度模式：command.chassis → 策略 → 轮速度环、舵角度环 + 舵速前馈（舵向可在线切到二阶 LADRC、轮速环可切到"力矩前馈 + 一阶 LADRC"，Decision-20261219-01），状态机 DISABLED → ALIGN → RUN；逐关节手动模式与在线调参（Decision-20261128-01；G4 起是 param::Group，力矩与转速上限不再在线可调，Decision-20261205-02）；录制、轮速里程计（Decision-20261204-01）；Status 发布 chassis.state（阶段、实测速度，wz 优先用 IMU，Decision-20261203-04、Decision-20261204-01）
│   ├── power_meter/          电流计分电板 PowerMeter：USART1 私有协议 → power.measurement（4 轮功率/电压/电流、有效位、总功率；通道映射在 profile）（Decision-20261128-04）
│   ├── board_link/           板间链路（RS485，USART2）：协议 v1 的消息与附加组、组轮换、云台端 GimbalEnd 与底盘端 ChassisEnd（收发，不接 topic；Decision-20261202-02）；接 topic 的两端 GimbalNode、ChassisNode（含调试器注入，Decision-20261203-04）
│   ├── imu_link/             外挂陀螺仪链路（RS485，USART3，单向只收）：ImuLink 校验姿态帧、判活与序号，按安装方向换算到云台头系 → imu.head_attitude（Decision-20261221-01）
│   ├── gimbal/               云台能力 Gimbal：IMU 闭环双轴串级、力矩模式、DISABLED/ENABLING/HOLD/TRACK、安全门（Decision-20261105-01）；axis_loop.hpp 是单轴控制律；fold_posture 是折叠云台的姿态管理（Decision-20261220-01），fold_gimbal 是步兵的四关节折叠云台能力（大 yaw、小 yaw、折叠、pitch，Decision-20261220-02），dual_yaw_gimbal 是哨兵的三关节云台能力（大 yaw、小 yaw、pitch），两者共用 yaw_split 的双 yaw 分配（Decision-20261221-02），每个关节在 AxisLoop 与 joint_lqr_eso（LQR + 一阶 ESO，b₀ 按折叠角查惯量表，Decision-20261220-05）之间在线可切；调试接口：录制与在线调参（Decision-20261106-01；G4 起是 record::Recorder 与 param::Group，Decision-20261205-02）；joint_excitation 是单关节激励与录制样本（标定、辨识用）
│   ├── remote/               遥控能力 Remote：SBUS → 统一的操作输入 remote.input（Decision-20261105-03）
│   ├── command/              仲裁 Arbiter：操作输入 → 功能（RUN/AUTO_AIM/FIRE/SPIN/FREE）与安全；发布 safety.stop、command.gimbal 与 command.chassis（Decision-20261105-03、Decision-20261203-03）
│   ├── host_sim/             宿主下位机的组合点（host-sim preset）：main.cpp 组装 app/pc_link 与 platform/host_sim，可执行目标 firmware_sim 在根 CMakeLists（Decision-20261113-01）
│   └── bringup/              框架验证用的能力：Heartbeat、Monitor（F2）；ImuCheck、CanCheck、SbusCheck、UsbReport、Indicator（外设检查，Decision-20261101-03）；DmCheck（CAN1 上的达妙电机，Decision-20261102-02）；LinkCheck（板间 RS485 一问一答的自检，Decision-20261202-02 L1）；FlashCheck（外部 Flash 擦写读回，Decision-20261205-02）
├── config/
│   ├── CMakeLists.txt        profile_<名称>、assembly_<名称>：组合根 assembly/<profile>.cpp，链接 CAPABILITIES 与 DRIVERS（组合根直接构造、能力不链接的驱动）；按 profile 的 OS 链接一份 OS 实现；有 BASE 时组合根与 params.hpp 用被继承的 profile 的（G3）
│   ├── assembly/             bringup_dm_mc02.cpp（任务表与 boot_*，F2）；bringup_dm_mc01.cpp（DM-MC01，G5a）；sentry_gimbal_dm_mc02.cpp（哨兵云台节点：结构同步兵云台，三关节云台 DualYawGimbal，CAN1 的 3 台达妙 4310 一拖四，Decision-20261215-01、20261221-02）；sentry_chassis_dm_mc01.cpp（哨兵底盘节点：CAN1 的 4 台 M3508 全向轮 + 底盘能力与录制 + IMU + 裁判系统 + 电流计 + 板间链路与安全门，Decision-20261214-02）；infantry_gimbal_dm_mc02.cpp（云台节点：IMU + 链路 + 遥控 + 仲裁 + 折叠云台，CAN1 的 4 台达妙 4310 一拖四，Decision-20261105-01、20261220-02）；infantry_chassis_dm_mc02.cpp（底盘节点：CAN1 的 4 台 M3508 + CAN2 的 4 台 GM6020 + 底盘能力与录制 + IMU + 裁判系统 + 电流计 + 板间链路与安全门，Decision-20261126-04、20261128-01、20261128-04、20261203-04、20261204-01）
│   └── profiles/             bringup_dm_mc02/（profile.cmake、params.hpp，preset 默认）；bringup_dm_mc01/（DM-MC01，preset arm-m33-*）、bringup_baremetal_dm_mc01/（它的裸机版）；sentry_gimbal_dm_mc02/（哨兵云台节点，DM-MC02，preset sentry-gimbal-*；gimbal_model.hpp 是整车模型生成的云台几何，零点与方向是占位）；sentry_chassis_dm_mc01/（哨兵底盘节点，DM-MC01，preset sentry-chassis-*）；infantry_gimbal_dm_mc02/（云台节点，-DPROFILE=infantry_gimbal_dm_mc02；gimbal_model.hpp 是整车模型生成的云台几何）；infantry_chassis_dm_mc02/（底盘节点：4 轮 + 4 舵电机组 + 裁判 + 电流计，-DPROFILE=infantry_chassis_dm_mc02）；bringup_baremetal_dm_mc02/（只有 profile.cmake：BASE bringup_dm_mc02、OS baremetal，G3）；profile.hpp.in 生成 profile.hpp
├── platform/                 厂商 / 板两级（Decision-20261101-04）
│   ├── st/common/            ST 各板共用，没有 target：board/stm32_peripherals.hpp（实现类的声明）、port/notifier.hpp、port/hal2/（HAL2 的外设实现）
│   ├── st/dm_mc01/           DM-MC01（STM32C593）：board.cmake + CMakeLists.txt（mx_generated、rtos、port、board、os_freertos；经 add_os_freertos 生成 os_freertos_impl）+ README.md（重新导出的办法）
│   ├── st/dm_mc02/           DM-MC02：board.cmake（板标识 dm_mc02、支持的 OS）+ CMakeLists.txt（mx_generated、rtos、usb、port、board、os_freertos；经 add_os_freertos 生成 os_freertos_impl）
│   │   ├── cubemx/           CubeMX 生成物：Core、Drivers、Middlewares、USB_DEVICE、.ioc、启动文件、链接脚本（冻结）
│   │   ├── port/             hal 接口与 hal/os 契约的 C++ 实现（每个外设一个 .cpp，实现 peripherals.hpp 声明的类）、port.hpp（外设初始化、中断通知）；external_flash.cpp 是外部 Flash（OCTOSPI2）上的 hal::nvs 实现与诊断量 g_external_flash（G4 起内部 Flash 不存数据，Decision-20261205-02）；os/ 是 hal/os 与芯片相关的部分（TIM2 时基、BASEPRI 临界区、OS 实现的两个板级钩子）；UsbCdc.h 被 USB 生成桩按名字 include（Q8 方案①：生成桩归板级实现）
│   │   └── board/            board.hpp：物理资源对象、外设个数、能力常量；peripherals.hpp：hal 接口实现类的声明（两个头只给组合根与 port）；overlay.ld：自定义段 .axi_bss 与"镜像不进 NVS 扇区"的链接期断言（Decision-20261106-02、20261125-03）
│   ├── os/                   OS 契约按 OS 的实现，与芯片无关（G3）：CMakeLists.txt（os_baremetal；add_os_freertos(<板>) 生成 os_freertos_impl_<板>）、os_port.hpp（板级钩子的声明）、freertos/（静态创建，Signal 由 port 移来）、baremetal/（单线程协作式）
│   ├── mock/                 platform_mock：hal 与 hal_os 的宿主替身（mock_hal.hpp 是各外设的替身类，测试建对象注入被测代码、注入输入、检查输出；mock_os.hpp 由测试推进时间；mock::nvs::Region 是 4 KB 的假 Flash 区，能模拟"忙"（后台编程、别的调用占着芯片）；线程、互斥、队列、定时器的替身在 mock_os_objects.cpp）
│   └── host_sim/             hal 与 hal_os 的宿主真实实现（host-sim preset）：时基、递归锁临界区、条件变量信号；host_usb_cdc.hpp 的 host_sim::usb_cdc::Port 落在 PTY 上（Decision-20261113-01）
├── legacy/                   迁移源的 README 与既有架构图（源码已在 P2、P2.5 全部搬出）
│   ├── .docs/images/         既有架构图
│   └── README.md
├── test/host/                宿主测试（由根工程 host-tests preset 引入，ctest；见 test/host/README.md）；`sil/` 是步兵与哨兵的整车软件在环程序（云台、底盘、力控对照、模拟电调和底盘参数快照，由 tool/robot_model 下的演示与批量脚本驱动）
├── test/host_sim/            宿主后端的联调测试（由 host-sim preset 引入）：自建 PTY 扮上位机，验握手、判活与断开（Decision-20261113-01）
├── test/framework/           框架独立构建用：template_check.cpp 显式实例化只有头文件的模板（F1，Decision-20261031-06）
├── test/data/imu/            真实 IMU 数据（原固件静态陀螺采集 ×2）
├── test/data/heater/         加热冷启动曲线：原固件（L6 的验收下限）、2026-11-01 旧 PI 与模型预测的对照
├── test/data/referee/        裁判系统标准帧 golden_v1_0_0.txt（39 条，由 tool/referee/make_golden.py 生成）
├── test/data/board_link/     板间链路标准帧 golden_v1.txt（31 条，由 tool/board_link/make_golden.py 生成）
├── test/data/imu_link/       外挂陀螺仪链路标准帧 golden_v1.txt（40 条，由 tool/imu_link/make_golden.py 生成）
├── test/data/chassis/        步兵底盘关节的架空辨识数据（舵、轮的力矩脉冲与舵的摩擦扫描，tool/control/identify_joint.py 用）
├── test/data/sbus/           SBUS 实测数据（2026-12-21，帧尾是循环序号的接收机；README 说明格式）
├── tool/debug/               SWD 只读轮询、bringup 上板探测（bringup_probe.py）、板间 RS485 双板探测（L1 自检 link_check_probe.py、L3 两个节点 board_link_probe.py）、云台调参探测（gimbal_probe.py）、底盘方向与零位标定（chassis_calibrate.py）、底盘关节的架空辨识采集（chassis_ident_probe.py）、DM-MC01 的 bringup 探测（dm_mc01_probe.py）、IMU 采集与加热日志解码（Python）；云台标定与激励采集（joint_calibrate.py、gimbal_ident_probe.py）
├── tool/robot_model/         步兵与哨兵的整车模型、参数导出、MuJoCo 软件在环演示、真遥控器开仿真和力控对照评测（见该目录 README.md）；realism.py 给仿真加摩擦、延迟、量化与噪声；board_pair.py 把哨兵两块板分成两个进程、走板间链路；blind_sentry.py 是哨兵从标定到开车的完整盲测
├── tool/control/             控制律的设计与辨识工具（lqr_design.py、identify_axis.py、identify_joint.py、identify_gimbal.py、gimbal_capture.py、models.py；Decision-20261106-01）
├── tool/robolink/            上位机链路的 PC 端探测与标准帧生成（link_probe.py、make_golden.py）
├── tool/referee/             裁判系统标准帧生成与串口回放（make_golden.py、replay.py；Decision-20261126-01）
├── tool/board_link/          板间链路标准帧生成（make_golden.py；Decision-20261202-02）
├── tool/imu_link/            外挂陀螺仪链路标准帧生成（make_golden.py；Decision-20261221-01）
├── tool/flash/               README.md（两块板的烧录办法）、openocd/（DM-MC02 + CMSIS-DAP 的配置）
├── tool/ci/                  format.py（格式）、naming.py（命名）、symbols.py（符号对照与段大小报告）、arch_check.py（依赖图、文本扫描、M0+ 原子与 HAL 回调检查）
├── tool/scaffold/            新增能力的脚手架 new_capability.py 与它的 pytest（Decision-20261205-02）
└── docs/
    ├── assets/controller_code-架构图.png                    迁移源架构图（人工绘制，PNG 内嵌 5 页）
    └── ai/                      AI 撰写的文档（Decision-20261026-03）
        ├── README.md                docs/ai 索引
        ├── architecture.md          分层判据、依赖规则、例外登记表
        ├── guide/框架使用指南.md     怎样新增外设、驱动、topic、能力、profile、板（F4）
        ├── guide/云台无遥控调试模式.md  无遥控 PC 直控（临时调试；行为、验证与回退步骤，Decision-20261129-01）
        ├── guide/PCAN_USB-CAN调试DM电机.md  用 PCAN-USB 兼容模块调试 DM 电机（SocketCAN/PCAN-Basic、帧格式、零点与上位机结构）
        ├── assets/controller_code-固件恢复可行性评估.md      迁移源基线证据（未入 git 的工作区文件转存）
        ├── reviews/2026-10-25-foray_mcu-架构评审报告.md      v1.0（已确认）
        ├── reviews/archive/                                  v0.1–v0.4 原文存档
        ├── log/                                             智能体日志：每篇写明哪个智能体、改了什么、定了什么，只追加（Decision-20261220-06）
        ├── archive/2026-12-04-plan存档.md                   2026-10-25 至 12-04 的 plan.md 原文（已完成阶段的任务、验收与进度记录）
        ├── decisions/2026-12-04-负责人方向对齐/              方向对齐确认表的问题、负责人的答案与 AI 的评估（Decision-20261204-02）
        ├── decisions/2026-10-25-迁移基线与对照.md           基线数据、SHA、工具链、P0 复核记录、芯片 Flash 存档记录
        ├── decisions/2026-10-26-丢失功能与恢复依据.md       丢失功能清单（L1–L6）与行为证据
        ├── decisions/2026-10-26-P0.5-改名/                  P0.5 改名过程、改名表、手工修正脚本、改名后符号表
        ├── decisions/2026-10-26-P1-构建骨架/                P1 过程与对照、归一化符号表（P2 起的对照基准）
        ├── decisions/2026-10-26-P2-机械搬迁/                P2 移动表、搬迁与改写脚本、验证记录
        ├── decisions/2026-10-26-P2.5-去掉alg前缀/          src/lib 去掉 alg_ 前缀：改名脚本、改名表（符号对照用）
        ├── decisions/2026-10-26-P2.5-拆分搬迁/              P2.5 搬迁脚本、去向与验证记录
        └── decisions/baseline-a2cfd16/                      基线符号表与段表（nm -S / size -A）、SHA256SUMS
```

**事实**：
- CMake 文件按层组织：手写的 `CMakeLists.txt` 共 11 个（根、`src/`、`app/`、`config/`、每块板一个、`platform/os`、`platform/mock`、`platform/host_sim`、`test/host`、`test/host_sim`），一层的全部 target 定义在该层的文件里（Decision-20261026-07）；
- 根工程按目标结构组织 target；P1–P2.5 期间固件 `firmware_baseline` 的符号集合与迁移源一致。旧能力代码与 `baseline` 已在 F2 归档到 tag `archive/pre-rebuild`（Decision-20261031-13），现在的固件是 `firmware_bringup_dm_mc02`；
- 源码已全部搬出 `legacy/`（P2、P2.5），`legacy/` 只剩迁移源 README 与架构图；迁移期过渡件（`hal_detail`、PortKit、`legacy_build_options`、DWT 时基）已在 F2 第 5 步删除；
- `src/utils`、`src/hal/os`、`src/middleware/topic` 已在 F1 建立；`platform/st/dm_mc02`（厂商 / 板两级，Decision-20261101-04）、`src/boot/boot.h`、`src/hal/init.hpp`、任务运行器、第一个 topic 与 bringup profile 在 F2 建立；hal 契约 v1、`board.hpp`、C++ port 与全部外设的替身在 F2 第 5 步建立；OS 契约的线程、互斥、队列、定时器，`platform/os` 的两套实现与 `src/middleware/scheduler` 在 G3 建立（`app/common` 删除）。

## 目标结构（架构 v2，Decision-20261027-01）

> 框架 = `src/` + `platform/` + `cmake/`（可独立构建、可裸机构建，供其他小项目复用）；产品 = `app/` + `config/`（本仓的 RM 下位机固件）。框架不得引用产品。各层职责与机制见 [docs/ai/architecture.md](docs/ai/architecture.md) v2。

```text
foray_mcu/
├── CMakeLists.txt                构建入口（顶层只做工具链检查、选项与组合）；唯一开关 -DPROFILE
├── CMakePresets.json             arm-debug、arm-release（profile bringup_dm_mc02）、arm-m33-debug、arm-m33-release（bringup_dm_mc01）、sentry-chassis-*（哨兵底盘）、sentry-gimbal-*（哨兵云台）、host-tests、host-sim、framework、framework-m0plus
├── cmake/
│   ├── toolchains/               arm-gcc-cortex-m7 / arm-gcc-cortex-m33 / arm-gcc-cortex-m4f / arm-gcc-cortex-m0plus / host；按需 cortex-r5
│   └── targets.cmake             严格告警、OBJECT 库目标文件传递、固件产物、烧录目标
├── src/                          框架：与产品、板都无关；零 RTOS
│   ├── hal/                      硬件契约（C++ 抽象接口类，阶段 G2b）：can、spi、uart、gpio、pwm、usb_cdc、nvs
│   │   └── os/                   OS 契约：临界区、单调时基、信号；线程、互斥、队列、定时器（G3；实现在 platform/os，能力不用）
│   ├── boot/                     启动入口 boot.h：boot_init / boot_init_rtos / boot_run（F2）
│   ├── utils/                    无领域含义的基础件：math、crc、concurrency（spsc_queue、latest_value）
│   ├── middleware/               给能力用的运行期机制与服务：topic、fsm、robolink、scheduler、param、record
│   │   ├── scheduler/            任务运行器：按组合根的任务表运行任务，有线程的实现建线程、裸机上轮询（G3）
│   │   ├── topic/                topic 机制：最新值、单发布者、中断发布、阻塞等待
│   │   ├── robolink/             上位机链路协议 RoboLink v0.2：wire（组帧、解析）、messages（8 条消息）、session（连接会话）
│   │   └── fsm/                  通用状态机
│   ├── lib/                      领域算法：control（pid、slope、heater_control、state_feedback）、estimate（vqf、eso 等）、filter、kinematics、component
│   ├── driver/                   设备驱动与设备协议：can_bus、motor（joint；dji、dm）、bmi088、buzzer、ws2812、protocol/{dji,dm,sbus}（F3 适配 hal v1）
│   └── third_party/              vendor 生成头（预留；RoboLink 没有生成器，Decision-20261103-01）
├── platform/                     厂商 / 板两级
│   ├── st/                       厂商：ST
│   │   ├── dm_mc02/              DM-MC02（STM32H723，F2）
│   │   │   ├── cubemx/           生成物（冻结；USER CODE 区只调 boot_*）
│   │   │   ├── port/             hal 接口与 hal/os 的 C++ 实现、HAL 回调（OBJECT）
│   │   │   ├── board/            board.hpp（物理资源对象、能力常量）、peripherals.hpp（实现类）、overlay.ld（OBJECT）
│   │   │   ├── board.cmake       板标识、CPU、支持的 OS、烧录配置
│   │   │   └── CMakeLists.txt    本板全部 target
│   │   ├── dm_mc01/              DM-MC01（STM32C593，G5a）：port/ 只有 board_map.hpp（映射表）、main.cpp 与 rtos/（FreeRTOS 的配置与接入）
│   │   └── common/               ST 各板共用：board/（实现类的声明）、port/（Notifier、hal2/ 的 HAL2 外设实现；DM-MC02 的 HAL1 实现留在本板）
│   ├── os/                       OS 契约按 OS 的实现：freertos/（每块板用自己的 FreeRTOS 头编一份）、baremetal/（G3）
│   └── mock/                     hal 替身类与 hal/os 的宿主替身（测试控制时间、注入输入、检查输出）
├── app/                          产品：RM 能力（按能力，不按兵种）
│   ├── topics/                   全部 topic 的清单（消息类型 + 实例），集中一处；以后由描述文件生成
│   └── imu/、chassis/、gimbal/、remote/、launch/、pc_link/……   能力：init/step，零 RTOS（阶段 A）
├── config/
│   ├── profiles/<兵种>_<角色>_<板>/   profile.cmake（板、角色、能力、OS）+ params.hpp（constexpr 参数，具名字段写法）；框架验证用 bringup_dm_mc02
│   └── assembly/<profile>.cpp    组合根：构造对象、注入参数、任务表、实现 boot_*
├── test/
│   ├── host/                     宿主单元测试（链接 platform/mock，ctest）
│   ├── host_sim/                 宿主后端联调测试（链接 platform/host_sim，ctest；Decision-20261113-01）
│   ├── framework/                框架独立构建用的检查（实例化只有头文件的模板）
│   └── data/                     录制数据（IMU、加热曲线等），回放回归
├── tool/
│   ├── control/                 控制律的设计与辨识（LQR 设计、单轴辨识、被控对象模型）
│   ├── robolink/                上位机链路的 PC 端探测与标准帧生成
│   ├── flash/                    OpenOCD 配置
│   ├── debug/                    SWD 读取、数据解码
│   ├── scaffold/                 新增能力的脚手架
│   └── ci/                       格式、命名、依赖图与文本扫描、M0+ 原子库调用、（F2 起）HAL 回调符号检查
├── docs/
│   ├── <人写的文档>              人工撰写的设计文档、手册、指南（F4 的使用指南放这里）
│   ├── assets/                   人工制作的图表等
│   └── ai/                       AI 撰写的文档（Decision-20261026-03）
├── legacy/                       迁移源 README 与架构图（只读）
├── .foray-layer                  layer: MCU / depends_on_layers: [X2]
├── CODEOWNERS                    @ZQU-Foray/电控组
└── .github/workflows/ci.yml
```

## 关键位置

| 要找什么 | 去哪 |
|---|---|
| 进度与计划 | `plan.md`（已完成阶段的存档在 `docs/ai/archive/`） |
| 架构判据、依赖规则、例外 | `docs/ai/architecture.md` |
| 决策 | `decision.md`；证据与上板记录在 `docs/ai/decisions/` |
| 智能体日志（谁改了什么、执行时定的做法、智能体之间的交流） | `docs/ai/log/` |
| 怎样新增外设、驱动、topic、能力、profile、板 | `docs/ai/guide/框架使用指南.md` |
| 硬件契约 / OS 契约 / 启动入口 | `src/hal/`、`src/hal/os/`、`src/boot/` |
| 基础件 / topic 机制 / 状态机 / 上位机链路协议 / 任务运行器 / 可调参数 / 录制缓冲 | `src/utils/`、`src/middleware/{topic,fsm,robolink,scheduler,param,record}/` |
| 领域算法 / 设备驱动与协议 | `src/lib/`、`src/driver/` |
| 板级（生成区、port、board） | `platform/<厂商>/<板>/{cubemx,port,board}`（生成区冻结） |
| OS 契约的实现（FreeRTOS、裸机） | `platform/os/{freertos,baremetal}/` |
| FreeRTOS 内核源码（生成工程不带内核的板用） | `platform/os/third_party/freertos/` |
| 宿主替身 | `platform/mock/`（测试）、`platform/host_sim/`（与仿真联调） |
| 能力 / topic 清单 | `app/<能力>/`、`app/topics/` |
| profile 与组合根 | `config/profiles/<兵种>_<角色>_<板>/`、`config/assembly/<profile>.cpp` |
| 链路协议的标准帧与生成器 | `test/data/{robolink,referee,board_link,imu_link}/`、`tool/{robolink,referee,board_link,imu_link}/` |
| 迁移基线证据 | `docs/ai/decisions/2026-10-25-迁移基线与对照.md`、`docs/ai/decisions/baseline-a2cfd16/` |
| 迁移源 README 与架构图 | `legacy/`（只读） |

## 迁移源对照（粗粒度）

> 左列来源路径都位于迁移源（`baseline/a2cfd16`）中。架构 v2 起，迁移源只作参考与零件来源：算法与驱动按新契约适配后复用，能力与启动部分按新结构重做。

| ControllerCode 现状 | 架构 v2 中的去向 |
|---|---|
| `Application/Entry.*` | `config/assembly/<profile>.cpp` 实现 `boot_*`（F2） |
| `Application/Task/TaskManager.*` | 任务表 → `config/assembly`；创建机制 → 任务运行器（F2 在 `app/common`，G3 移入 `src/middleware/scheduler`） |
| `Application/Task/*`、`Application/Imu/*`、`Application/Module/*` | 阶段 A 按能力重建（`app/<capability>`，init/step + topic） |
| `Libraries/Algorithm/*`、`Component/*` | `src/lib/`；math、crc → `src/utils/`，fsm → `src/middleware/`，slope → `src/lib/control`（F1 第 1 步） |
| `Libraries/Device/*`、`Protocol/*` | `src/driver/`，F3 适配 hal v1 |
| `Platform/Interface/*.hpp` + `Detail/*.h` | 由 `src/hal` 契约 v1 取代（F2） |
| `Platform/PortKit/*` | 队列 → `src/utils/concurrency/spsc_queue.hpp`（F1 ✅）；临界区 → `src/hal/os` 契约（F1 ✅）+ port 实现（F2） |
| `Platform/STM32H7/DM_MC02/{Core,Drivers,Middlewares,USB_DEVICE,startup,.ld,.ioc}` | `platform/st/dm_mc02/cubemx/`（Decision-20261101-04） |
| `Platform/STM32H7/DM_MC02/Port/*` | `platform/st/dm_mc02/port/`，F2 已用 C++ 重写 |
| `Tests/`（历史，`fd1edbb`） | `test/host/` |
| `Tools/`、`scripts/`（被 ignore/丢失） | `tool/`（必须入库） |

## 记录约束

MUST NOT 记录以下内容：

- `build/`、`.git/` 等依赖与产物目录；
- STM32 HAL 驱动的逐文件清单（属第三方，只记 `platform/**/cubemx/` 一层即可）；
- 临时文件、缓存文件、日志文件；
- 未评审通过、尚未实施的结构（必须在标题/状态中明确标注"规划中"）。

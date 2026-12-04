# 目录结构说明（foray_mcu）

> 状态：**P0–P2.5 已验收（2026-10-26）；2026-10-27 起按架构 v2 重建（Decision-20261027-01）；F1 各项完成、待验收；F2 第 1–5 步与 F3 的代码完成并已上板验证（2026-11-01，Decision-20261101-01～03），待验收**。本文件描述"目标结构"与"当前实际状态"的差异。
> 目标结构以 [docs/ai/architecture.md](docs/ai/architecture.md) v2 为准（评审报告 v1.0 是历史记录）；"目标位置"按阶段落地，是否已落地以状态图例为准。

## 当前实际结构（2026-11-01，F2 第 5 步与 F3 完成）

```text
foray_mcu/
├── .git/                     dev（日常开发）+ main（里程碑）；tag baseline/a2cfd16；origin = GitHub ZQU-Foray/foray_mcu；legacy remote（ControllerCode 历史）
├── .gitignore / .gitattributes / .clang-format / .clang-tidy   仓库规则、格式与命名配置
├── .git-blame-ignore-revs     git blame 忽略的纯格式/纯改名提交
├── .foray-layer / CODEOWNERS  组织合规件（layer: MCU；@ZQU-Foray/电控组）
├── .github/workflows/ci.yml   CI：lint-python、lint-c、lint-naming、lint-arch、host-tests、framework（框架独立构建、M0+ 原子检查）、firmware（段大小报告、HAL 回调检查）
├── .github/actions/setup-arm-gcc/   CI 共用：安装 xPack Arm GNU 工具链与 Ninja
├── README.md / AGENTS.md / plan.md / tree.md / decision.md   五件套
├── .clangd                    clangd 设置（P2 从迁移源的 DM_MC02 移来）
├── CMakeLists.txt / CMakePresets.json   根工程（P1）：固件唯一开关 -DPROFILE；preset arm-debug、arm-release、host-tests、framework、framework-m0plus（框架独立构建，-DFRAMEWORK_ONLY=ON，F1）
├── cmake/
│   ├── toolchains/           arm-gcc-cortex-m7、arm-gcc-cortex-m4f、arm-gcc-cortex-m0plus、host（-m4f 阶段 B 用；-m0plus 现只用于框架独立构建；host 的 Debug 构建开 libstdc++ 断言）
│   └── targets.cmake         严格告警、OBJECT 库目标文件传递、固件产物、烧录目标
├── src/                      框架（include 根：#include "hal/can.hpp"）
│   ├── CMakeLists.txt        框架的全部 target：hal、hal_os、boot、utils_*、middleware_*、lib_*、driver_*（框架库带 -Wdouble-promotion）
│   ├── README.md             迁移源 Libraries/README.md（正文为旧路径，F1 更新）
│   ├── hal/                  硬件契约（句柄类 can、gpio、nvs、pwm、spi、uart、usb_cdc，callback.hpp、init.hpp）；os/ 为最小 OS 契约（clock、critical_section、signal）。nvs 是块设备契约（Decision-20261125-03）
│   ├── boot/                 boot.h：生成区唯一调用的启动入口（F2）
│   ├── utils/                math、crc（F1 第 1 步由 lib 移入）、concurrency（spsc_queue、latest_value，F1 第 2 步）
│   ├── middleware/           fsm（F1 第 1 步由 lib 移入）、topic（topic.hpp，F1 第 4 步）、robolink（上位机链路协议，阶段 A）
│   ├── lib/                  control（pid、slope、heater_control、state_feedback）、estimate（vqf、四元数 EKF、零偏标定、bias_store、eso）、filter、kinematics（omni/mecanum 的 Kinematics、四舵轮的 Swerve）、component（目录名即命名空间名）
│   └── driver/               can_bus（CAN 总线分发）、motor（joint.hpp 关节；dji/、dm/ 品牌驱动与型号常量，Decision-20261102-03）、bmi088、buzzer、ws2812、protocol/{dji,dm,sbus}（构造时接收 hal 句柄，F2 第 5 步）、protocol/referee（裁判系统帧层、命令表与接收解码，Decision-20261126-01）、protocol/power_meter（电流计分电板帧层与解码，Decision-20261128-04）、protocol/board_link（板间链路帧层：定界与组帧，Decision-20261202-02）
├── app/                      产品（include 根：#include "topics/bringup.hpp"）；固件与宿主构建都加入
│   ├── CMakeLists.txt        产品的全部 target：app_topics、app_actuator、app_imu、app_pc_link、app_referee、app_gimbal、app_remote、app_command、app_bringup、app_motor_bench、app_chassis、app_power_meter、app_board_link、app_common（只在固件构建中）
│   ├── topics/               topic 清单：bringup.hpp（heartbeat、imu_event、imu、sbus）、safety.hpp（stop）、imu.hpp（event、attitude）、pc_link.hpp（control）、operator_input.hpp（共用的操作输入类型）、remote.hpp（input）、command.hpp（gimbal、chassis）、gimbal.hpp（state）、chassis.hpp（state）、referee.hpp（match、self、power、ammo、team、field、events、link、map_command）、power.hpp（measurement）、all.hpp（topics::ALL）；约定见 README.md
│   ├── imu/                  IMU 能力 Imu：云台姿态 imu.attitude、上电快速零偏（0.5 s）与后台精确标定、Flash 零偏-温度记录、yaw 归零（Decision-20261103-01、20261125-02、20261125-03）
│   ├── pc_link/              上位机链路能力 PcLink：RoboLink v0.2 经 USB，姿态上传、控制快照发布到 pc_link.control（Decision-20261103-01）；快照的角加速度前馈见 Decision-20261126-02
│   ├── referee/              裁判系统常规链路能力 Referee：帧层定界、20 条命令解码、快照与派生量、0x0303/0x0206 去重、链路判活，发布 referee.* 9 个 topic（先只收，Decision-20261126-01）
│   ├── actuator/             安全门 SafetyGate：按 safety.stop 集中禁止关节出力（Decision-20261102-03）；PowerOutputs：板上可控 24 V 输出，从 bringup 移入（Decision-20261105-01）
│   ├── chassis/              底盘能力 Chassis：4 轮（M3508，CAN1）+ 4 舵（GM6020，CAN2）。整车速度模式：command.chassis → Drive（drive.*：钳位、云台系斜坡、按 θ 转到车体系、Swerve 逆解）→ 轮速度环、舵角度环 + 舵速前馈，状态机 DISABLED → ALIGN → RUN；逐关节手动模式与在线调参（Decision-20261128-01）；录制、轮速里程计（Decision-20261204-01）；Status 发布 chassis.state（阶段、实测速度，wz 优先用 IMU，Decision-20261203-04、Decision-20261204-01）
│   ├── power_meter/          电流计分电板 PowerMeter：USART1 私有协议 → power.measurement（4 轮功率/电压/电流、有效位、总功率；通道映射在 profile）（Decision-20261128-04）
│   ├── board_link/           板间链路（RS485，USART2）：协议 v1 的消息与附加组、组轮换、云台端 GimbalEnd 与底盘端 ChassisEnd（收发，不接 topic；Decision-20261202-02）；接 topic 的两端 GimbalNode、ChassisNode（含调试器注入，Decision-20261203-04）
│   ├── motor_bench/          电机台架 MotorBench：两轴力矩/转速/位置闭环，EmberProbe 写指令与增益、读报告；3508/6020 上板验证用（Decision-20261126-03）；2026-11-28 起从底盘 profile 退役，保留作宿主回归
│   ├── gimbal/               云台能力 Gimbal：IMU 闭环双轴串级、力矩模式、DISABLED/ENABLING/HOLD/TRACK、安全门（Decision-20261105-01）；axis_loop.hpp 是单轴控制律；调试接口：录制与在线调参（Decision-20261106-01）
│   ├── remote/               遥控能力 Remote：SBUS → 统一的操作输入 remote.input（Decision-20261105-03）
│   ├── command/              仲裁 Arbiter：操作输入 → 功能（RUN/AUTO_AIM/FIRE/SPIN/FREE）与安全；发布 safety.stop、command.gimbal 与 command.chassis（Decision-20261105-03、Decision-20261203-03）
│   ├── host_sim/             宿主下位机的组合点（host-sim preset）：main.cpp 组装 app/pc_link 与 platform/host_sim，可执行目标 firmware_sim 在根 CMakeLists（Decision-20261113-01）
│   ├── bringup/              框架验证用的能力：Heartbeat、Monitor（F2）；ImuCheck、CanCheck、SbusCheck、UsbReport、Indicator（外设检查，Decision-20261101-03）；DmCheck（CAN1 上的达妙电机，Decision-20261102-02）；LinkCheck（板间 RS485 一问一答的自检，Decision-20261202-02 L1）
│   └── common/               task_runner.hpp：任务运行器（F2）
├── config/
│   ├── CMakeLists.txt        profile_<名称>、assembly_<名称>：组合根 assembly/<profile>.cpp，链接 CAPABILITIES 与 DRIVERS（组合根直接构造、能力不链接的驱动）
│   ├── assembly/             bringup_dm_mc02.cpp（任务表与 boot_*，F2）；infantry_gimbal_dm_mc02.cpp（云台节点：IMU + 链路 + 遥控 + 仲裁 + 云台，Decision-20261105-01）；infantry_chassis_dm_mc02.cpp（底盘节点：CAN1 的 4 台 M3508 + CAN2 的 4 台 GM6020 + 底盘能力与录制 + IMU + 裁判系统 + 电流计 + 板间链路与安全门，Decision-20261126-04、20261128-01、20261128-04、20261203-04、20261204-01）
│   └── profiles/             bringup_dm_mc02/（profile.cmake、params.hpp，preset 默认）；infantry_gimbal_dm_mc02/（云台节点，-DPROFILE=infantry_gimbal_dm_mc02）；infantry_chassis_dm_mc02/（底盘节点：4 轮 + 4 舵电机组 + 裁判 + 电流计，-DPROFILE=infantry_chassis_dm_mc02）；profile.hpp.in 生成 profile.hpp
├── platform/                 厂商 / 板两级（Decision-20261101-04）
│   ├── st/dm_mc02/           DM-MC02：board.cmake（板标识 dm_mc02）+ CMakeLists.txt（mx_generated、rtos、usb、port、board、os_freertos）
│   │   ├── cubemx/           CubeMX 生成物：Core、Drivers、Middlewares、USB_DEVICE、.ioc、启动文件、链接脚本（冻结）
│   │   ├── port/             hal 与 hal/os 契约的 C++ 实现（每个外设一个 .cpp）、port.hpp（外设初始化、中断通知）；nvs.cpp 用最后一个 Flash 扇区（Decision-20261125-03）；os/ 是 hal/os 的实现（TIM2、BASEPRI、任务通知槽）；UsbCdc.h 被 USB 生成桩按名字 include（Q8 方案①：生成桩归板级实现）
│   │   └── board/            board.hpp：物理资源句柄、外设个数、能力常量（只给组合根与 port）；overlay.ld：自定义段 .axi_bss 与"镜像不进 NVS 扇区"的链接期断言（Decision-20261106-02、20261125-03）
│   ├── mock/                 platform_mock：hal 与 hal_os 的宿主替身（mock_hal.hpp、mock_os.hpp：注入输入、检查输出、测试推进时间；mock_nvs 是 2 × 4 KB 的假 Flash 区）
│   └── host_sim/             hal 与 hal_os 的宿主真实实现（host-sim preset）：时基、递归锁临界区、条件变量信号；hal::UsbCdc 落在 PTY 上（Decision-20261113-01）
├── legacy/                   迁移源的 README 与既有架构图（源码已在 P2、P2.5 全部搬出）
│   ├── .docs/images/         既有架构图
│   └── README.md
├── test/host/                宿主测试（由根工程 host-tests preset 引入，136 项 ctest；来源 fd1edbb 与 F1–F4 新增，见 test/host/README.md）
├── test/host_sim/            宿主后端的联调测试（由 host-sim preset 引入）：自建 PTY 扮上位机，验握手、判活与断开（Decision-20261113-01）
├── test/framework/           框架独立构建用：template_check.cpp 显式实例化只有头文件的模板（F1，Decision-20261031-06）
├── test/data/imu/            真实 IMU 数据（原固件静态陀螺采集 ×2）
├── test/data/heater/         加热冷启动曲线：原固件（L6 的验收下限）、2026-11-01 旧 PI 与模型预测的对照
├── test/data/referee/        裁判系统标准帧 golden_v1_0_0.txt（39 条，由 tool/referee/make_golden.py 生成）
├── test/data/board_link/     板间链路标准帧 golden_v1.txt（31 条，由 tool/board_link/make_golden.py 生成）
├── tool/debug/               SWD 只读轮询、bringup 上板探测（bringup_probe.py）、板间 RS485 双板探测（L1 自检 link_check_probe.py、L3 两个节点 board_link_probe.py）、云台调参探测（gimbal_probe.py）、IMU 采集与加热日志解码（Python）
├── tool/control/             控制律的设计与辨识工具（lqr_design.py、identify_axis.py、models.py；Decision-20261106-01）
├── tool/robolink/            上位机链路的 PC 端探测与标准帧生成（link_probe.py、make_golden.py）
├── tool/referee/             裁判系统标准帧生成与串口回放（make_golden.py、replay.py；Decision-20261126-01）
├── tool/board_link/          板间链路标准帧生成（make_golden.py；Decision-20261202-02）
├── tool/flash/openocd/       OpenOCD 配置（DM-MC02 + CMSIS-DAP）
├── tool/ci/                  format.py（格式）、naming.py（命名）、symbols.py（符号对照与段大小报告）、arch_check.py（依赖图、文本扫描、M0+ 原子与 HAL 回调检查）
└── docs/
    ├── assets/controller_code-架构图.png                    迁移源架构图（人工绘制，PNG 内嵌 5 页）
    └── ai/                      AI 撰写的文档（Decision-20261026-03）
        ├── README.md                docs/ai 索引
        ├── architecture.md          分层判据、依赖规则、例外登记表（v2.10）
        ├── guide/框架使用指南.md     怎样新增外设、驱动、topic、能力、profile、板（F4）
        ├── guide/云台无遥控调试模式.md  无遥控 PC 直控（临时调试；行为、验证与回退步骤，Decision-20261129-01）
        ├── guide/PCAN_USB-CAN调试DM电机.md  用 PCAN-USB 兼容模块调试 DM 电机（SocketCAN/PCAN-Basic、帧格式、零点与上位机结构）
        ├── assets/controller_code-固件恢复可行性评估.md      迁移源基线证据（未入 git 的工作区文件转存）
        ├── reviews/2026-10-25-foray_mcu-架构评审报告.md      v1.0（已确认）
        ├── reviews/archive/                                  v0.1–v0.4 原文存档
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
- CMake 文件按层组织：手写的 `CMakeLists.txt` 共 9 个（根、`src/`、`app/`、`config/`、每块板一个、`platform/mock`、`platform/host_sim`、`test/host`、`test/host_sim`），一层的全部 target 定义在该层的文件里（Decision-20261026-07）；
- 根工程按目标结构组织 target；P1–P2.5 期间固件 `firmware_baseline` 的符号集合与迁移源一致。旧能力代码与 `baseline` 已在 F2 归档到 tag `archive/pre-rebuild`（Decision-20261031-13），现在的固件是 `firmware_bringup_dm_mc02`；
- 源码已全部搬出 `legacy/`（P2、P2.5），`legacy/` 只剩迁移源 README 与架构图；迁移期过渡件（`hal_detail`、PortKit、`legacy_build_options`、DWT 时基）已在 F2 第 5 步删除；
- `src/utils`、`src/hal/os`、`src/middleware/topic` 已在 F1 建立；`platform/st/dm_mc02`（厂商 / 板两级，Decision-20261101-04）、`src/boot/boot.h`、`src/hal/init.hpp`、任务运行器、第一个 topic 与 bringup profile 在 F2 建立；hal 契约 v1、`board.hpp`、C++ port 与全部外设的替身在 F2 第 5 步建立。

## 目标结构（架构 v2，Decision-20261027-01）

> 框架 = `src/` + `platform/` + `cmake/`（可独立构建、可裸机构建，供其他小项目复用）；产品 = `app/` + `config/`（本仓的 RM 下位机固件）。框架不得引用产品。各层职责与机制见 [docs/ai/architecture.md](docs/ai/architecture.md) v2。

```text
foray_mcu/
├── CMakeLists.txt                构建入口（顶层只做工具链检查、选项与组合）；唯一开关 -DPROFILE
├── CMakePresets.json             arm-debug、arm-release（profile bringup_dm_mc02）、host-tests、framework、framework-m0plus（阶段 B 起扩成 profile × Debug/Release 矩阵）
├── cmake/
│   ├── toolchains/               arm-gcc-cortex-m7 / arm-gcc-cortex-m4f / arm-gcc-cortex-m0plus / host；按需 cortex-r5
│   └── targets.cmake             严格告警、OBJECT 库目标文件传递、固件产物、烧录目标
├── src/                          框架：与产品、板都无关；零 RTOS
│   ├── hal/                      硬件契约（C++ 自由函数 + 不透明句柄）：can、spi、uart、gpio、pwm、time、usb_cdc（F2）
│   │   └── os/                   OS 契约：临界区、单调时基、信号（F1）
│   ├── boot/                     启动入口 boot.h：boot_init / boot_init_rtos / boot_run（F2）
│   ├── utils/                    无领域含义的基础件：math、crc、concurrency（spsc_queue、latest_value）
│   ├── middleware/               给能力用的运行期机制与服务：topic（F1）、fsm、robolink（阶段 A）；将来按需加调试遥测、参数存储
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
│   │   │   ├── port/             hal 与 hal/os 的 C++ 实现、HAL 回调（OBJECT）
│   │   │   ├── board/            board.hpp（物理资源句柄、能力常量）、overlay.ld（OBJECT）
│   │   │   ├── board.cmake       板标识、CPU、烧录配置
│   │   │   └── CMakeLists.txt    本板全部 target
│   │   └── <F407 C 板>/          阶段 B
│   └── mock/                     hal 与 hal/os 的宿主替身（测试控制时间、注入输入、检查输出）
├── app/                          产品：RM 能力（按能力，不按兵种）
│   ├── topics/                   全部 topic 的清单（消息类型 + 实例），集中一处；以后由描述文件生成
│   ├── common/                   任务运行器（FreeRTOS 原生 API，任务表驱动）
│   └── imu/、chassis/、gimbal/、remote/、launch/、pc_link/……   能力：init/step，零 RTOS（阶段 A）
├── config/
│   ├── profiles/<兵种>_<角色>_<板>/   profile.cmake（板、角色、能力）+ params.hpp（constexpr 参数）；框架验证用 bringup_dm_mc02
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

## 状态图例

| 标记 | 含义 |
|---|---|
| ✅ 已落地并验证 | 有代码/构建/测试证据 |
| 📄 已交付 | 文档/证据已落盘（不代表已评审通过） |
| 🟡 规划中 | 框架阶段（F1–F4）实施 |
| ⏳ 后续阶段 | 框架验收后实施（阶段 A、B、E） |
| ⛔ 冻结/禁止 | 生成区、组织契约、手写协议等 |

当前：五件套为 ✅；架构 v2 为 📄（2026-10-27，待审阅）；评审报告为历史记录；git 仓库、格式/命名配置、根工程构建骨架（P1）与源码搬迁（P2、P2.5）为 ✅；`legacy/`（迁移源 README 与架构图）与 `platform/**/cubemx/**`、`*.ioc`、`.mxproject` 为 ⛔。

## 关键位置（目标态，架构 v2）

| 要找什么 | 去哪（目标位置） | 当前状态 |
|---|---|---|
| 迁移源 README 与架构图 | `legacy/` | ⛔ 只读（源码已在 P2、P2.5 全部搬出） |
| 无领域含义的基础件 | `src/utils/` | ✅ math、crc 已移入（F1 第 1 步）；crc16、concurrency（spsc_queue、latest_value）已完成（F1 第 2 步） |
| topic 机制 / 产品的 topic 清单 | `src/middleware/topic/` / `app/topics/` | ✅ 机制（F1 第 4 步，Decision-20261031-05）；第一个 topic `bringup.heartbeat` 与 `topics::ALL`（F2，Decision-20261031-12） |
| OS 契约 | `src/hal/os/` | ✅ 契约 v1 与宿主替身（F1 第 3 步，Decision-20261031-01～03）；port 实现在 F2 |
| 硬件契约 v1 | `src/hal/` | ✅ 句柄类（F2 第 5 步，Decision-20261101-01）；宿主测试全绿，2026-11-01 已上板验证 |
| 启动入口 | `src/boot/` | ✅ `boot.h`，生成区只调 `boot_*`（F2 第 4 步，X-09 关闭）；每个 profile 的组合根实现一份 |
| 领域算法 | `src/lib/` | ✅ 已搬入（P2）、去掉 `alg_` 前缀（P2.5）；F1 调整 slope/fsm/crc 的归属 |
| 设备驱动与协议 | `src/driver/` | ✅ 已改用 hal v1，构造时接收句柄（F2 第 5 步与 F3 合排） |
| 板级（生成区、port、board） | `platform/<厂商>/<板>/{cubemx,port,board}` | ✅ 厂商 / 板两级（`platform/st/dm_mc02`，Decision-20261101-04）；port 全部为 C++、`board/board.hpp`（F2 第 5 步） |
| 任务运行器 | `app/common/` | ✅ `task_runner.hpp`（F2 第 4 步，Decision-20261031-12） |
| 能力 | `app/<capability>/` | 🚧 阶段 A 重建；旧代码已归档到 tag `archive/pre-rebuild`（F2，Decision-20261031-13）；`app/bringup` 是框架验证用的能力；`app/imu`（云台姿态、零偏标定）、`app/pc_link`（上位机链路）（Decision-20261103-01）；`app/gimbal`（云台）、`app/remote`（遥控输入）、`app/command`（仲裁）（Decision-20261105-01、Decision-20261105-03，待上板验收）；`app/motor_bench`（3508/6020 台架，Decision-20261126-03，已从 profile 退役）、`app/chassis`（4 轮 + 4 舵电机组，Decision-20261128-01）、`app/power_meter`（电流计分电板，Decision-20261128-04）、`app/board_link`（板间链路，Decision-20261202-02） |
| profile 与组合根 | `config/profiles/<兵种>_<角色>_<板>/`、`config/assembly/<profile>.cpp` | ✅ `bringup_dm_mc02`（F2，preset 默认）、`infantry_gimbal_dm_mc02`（云台节点：云台 + 遥控 + 链路，Decision-20261105-01）、`infantry_chassis_dm_mc02`（底盘节点：4 轮 + 4 舵电机组 + 裁判，Decision-20261126-04、20261128-01） |
| 宿主测试 | `test/host/` | ✅ 由根工程引入（27 项全绿）；外设经 `platform_mock` 的替身 |
| 框架使用指南 | `docs/ai/guide/框架使用指南.md` | 📄 F4（2026-11-01） |
| 组织合规件 | `.foray-layer`、`CODEOWNERS`、`.github/workflows/ci.yml` | ✅ 已落地 |
| 链路协议 RoboLink v0.2 | `src/middleware/robolink/`、标准帧 `test/data/robolink/`、生成器与 PC 端核对 `tool/robolink/` | 🚧 阶段 A：编解码完成（Decision-20261103-01）；会话、IMU 与链路能力进行中 |
| 裁判系统接入（2027 协议） | `src/driver/protocol/referee/`、`app/referee/`、`app/topics/referee.hpp`、标准帧 `test/data/referee/`、生成器与回放 `tool/referee/` | 🚧 R1、R2 完成（帧层、接收、9 个 topic、底盘节点 profile；2026-11-26，Decision-20261126-01）；HUD/发送与图传待做 |
| 板间链路（RS485） | `src/driver/protocol/board_link/`、`app/board_link/`、标准帧 `test/data/board_link/`、生成器 `tool/board_link/`、协议说明 `docs/ai/decisions/2026-12-02-底盘整车控制与板间链路/L2-协议说明.md` | 🚧 L1 物理层、L2 协议 v1、L3a 底盘指令 topic（`command.chassis`、`chassis.state`，仲裁发布底盘指令）、L3 两端接 topic 与双板联调（`GimbalNode`、`ChassisNode`，底盘节点加安全门；探测 `tool/debug/board_link_probe.py`）台架部分完成（2026-12-03，Decision-20261202-02、Decision-20261203-03、Decision-20261203-04）；上车复测待做 |
| 架构判据 | `docs/ai/architecture.md` | 📄 v2（2026-10-27，待审阅） |
| 架构评审 | `docs/ai/reviews/`（v1.0；旧版在 `archive/`） | 📄 历史记录，与 v2 冲突处以 v2 为准 |
| 迁移基线证据 | `docs/ai/decisions/2026-10-25-迁移基线与对照.md`、`docs/ai/decisions/baseline-a2cfd16/`、`docs/ai/assets/controller_code-固件恢复可行性评估.md` | ✅ P0 已复核 |
| 决策 | `docs/ai/decisions/`、`decision.md` | ✅ 随阶段登记 |

## 迁移源对照（粗粒度）

> 左列来源路径都位于迁移源（`baseline/a2cfd16`）中。架构 v2 起，迁移源只作参考与零件来源：算法与驱动按新契约适配后复用，能力与启动部分按新结构重做。

| ControllerCode 现状 | 架构 v2 中的去向 |
|---|---|
| `Application/Entry.*` | `config/assembly/<profile>.cpp` 实现 `boot_*`（F2） |
| `Application/Task/TaskManager.*` | 任务表 → `config/assembly`；创建机制 → `app/common` 任务运行器（F2） |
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

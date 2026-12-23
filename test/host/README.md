# 宿主测试（test/host）

在宿主机上编译被测代码，用 ctest 运行，不需要开发板。由根工程在宿主构建中引入（`host-tests` preset）。

- 单元测试直接链接被测 target：框架的 `lib_*`、`driver_*`、`middleware_*`，能力的 `app_*`（能力零 RTOS，`app/` 也加入宿主构建），以及 `platform_mock`。任务运行器 `middleware_scheduler` 在 mock 上测两条路径：`threads_supported()` 切成 false 时一步步走裸机路径，有线程的场景单独一个进程（结束时 `std::_Exit(0)`）；OS 契约的裸机实现 `os_baremetal` 不链接 `platform_mock`（两边都实现 `hal::os`），时基、临界区与板级钩子由 `unit/os_baremetal/fake_port.cpp` 提供；
- 外设与时间都经 `platform_mock` 的替身：测试建 `mock_hal.hpp` 里的替身对象（`mock::can::Bus`、`mock::spi::Device`、`mock::gpio::Pin` 等）注入被测代码，经替身的成员函数（`bus.inject(…)`、`device.set_responder(…)`、`pin.trigger_interrupt()`）注入输入、检查输出；新建的替身就是初始状态，测试之间不共享。用 `mock_os.hpp` 控制时间（Decision-20261101-01、Decision-20261204-04）。迁移期的 C ABI 桩已删除。被测代码的头文件随链接的 target 而来（`"driver/bmi088/bmi088.hpp"`、`"bringup/monitor.hpp"`）。
- 旧 app 的底盘集成测试已随旧 app 归档到 tag `archive/pre-rebuild`（Decision-20261031-13，例外 X-10 关闭）。

## 运行

需要 CMake ≥ 3.22、Ninja，以及 GCC 或 Clang（不支持 MSVC）。在仓库根执行：

```sh
cmake --preset host-tests
cmake --build --preset host-tests
ctest --preset host-tests
```

Windows 上用 MSYS2 UCRT64 的 gcc/g++：在 `CMakeUserPresets.json`（不入库）里继承 `host-tests` 并指定 `CMAKE_C_COMPILER`、`CMAKE_CXX_COMPILER`，或配置时加 `-DCMAKE_C_COMPILER=C:/msys64/ucrt64/bin/gcc.exe -DCMAKE_CXX_COMPILER=C:/msys64/ucrt64/bin/g++.exe`，并保证 `C:\msys64\ucrt64\bin` 在 `PATH` 中（运行测试需要它的运行库）。

CI 的 `host-tests` 作业（`.github/workflows/ci.yml`）在 GitHub Actions 的 Ubuntu 上运行同样的三条命令，并检查宿主构建的依赖图；合入 `dev` 前先在本地跑过。

宿主的 Debug 构建定义了 `_GLIBCXX_ASSERTIONS`（`cmake/toolchains/host.cmake`）：`std::array` 下标越界等当场中止，与固件一致——固件用的 GCC 15 在 `-O0` 下默认就开（Decision-20261203-02）。2026-12-03 之前配置的构建目录要加 `--fresh` 重新配置才会带上。

已验证环境：Ubuntu 24.04 + g++ 13.3.0 + CMake 3.28.3（2026-11-02，31/31 通过）；WSL Ubuntu 22.04 + g++ 11.4.0 + CMake 3.31.6（2026-10-29，17/17 通过）；Windows + MSYS2 UCRT64 g++ 16.2.0 + CMake 4.4.4（2026-10-26，14/14 通过；F1 新增的 `spsc_queue`、`latest_value` 于 2026-10-29 用同一编译器直接编译运行通过）。

## 测试清单

可执行文件名为 `test_<ctest 名称>`。

| ctest 名称 | 测试源码 | 被测 target 或源码 |
|---|---|---|
| `dji_protocol` | `unit/protocol/dji_esc_test.cpp` | `driver_protocol_dji`（含只管字节布局的 `decode_feedback_data()`、`encode_frame()`，Decision-20261102-03） |
| `dm_protocol` | `unit/protocol/dm_esc_test.cpp` | `driver_protocol_dm`（达妙协议：四种模式的控制帧与帧 ID、系统命令、寄存器读写与存储、应答与反馈的解码；样例按说明书手算，寄存器应答取自 DM-J4310 实测帧） |
| `dji_motor` | `unit/motor/dji_motor_test.cpp` | `driver_motor_dji` + `platform_mock`（经 CanBus 收帧、经关节控制，Decision-20261102-03：保活、反馈换算、多圈、力矩换算与饱和、第二组、反向机构、C610/C620/GM6020 混接、绝对位置、离线、ID 冲突、同一总线两个实例被拒、负载计算） |
| `angle_wrap` | `unit/motor/angle_wrap_test.cpp` | `driver_motor_dji` + `platform_mock`（转子多圈累计按不超过半圈解释） |
| `can_bus` | `unit/can_bus/can_bus_test.cpp` | `driver_can_bus` + `platform_mock`（按帧 ID 分发、区间重叠、兜底、没人认领、每周期回调顺序、总线占用、负载估算） |
| `joint` | `unit/motor/joint_test.cpp` | `driver_motor` + `platform_mock`（关节：绑定检查、机构换算、出力门控、指令超时、时间戳晚于 now、安全门禁止、全组使能，Decision-20261102-03） |
| `dm_motor` | `unit/motor/dm_motor_test.cpp` | `driver_motor_dm` + `platform_mock`（经 CanBus 收帧、经关节控制：启动核对的帧顺序、重发、各项不符、配置检查、清错与使能确认、指令超时、时间戳晚于本轮 now、使能失败、运行中故障与复位、离线、多圈位置与机构换算、阻抗的位置回绕、共用 MST_ID、同一 CanBus 上两组）。电机由 `unit/motor/dm_fake_motor.hpp` 按说明书的帧格式扮演 |
| `bmi088_acquisition` | `unit/imu_acquisition/bmi088_acquisition_test.cpp` | `driver_bmi088` + `platform_mock`（SPI 应答函数扮演 BMI088：初始化、进行中的数据就绪、共享 SPI、合并、有界队列、提前完成、时基回绕、DMA 错误） |
| `hal_gpio_pwm`、`hal_can`、`hal_spi`、`hal_uart`、`hal_usb_cdc`、`hal_nvs` | `unit/hal/*_test.cpp` | `platform_mock`：hal 契约 v1 在替身上的语义（参数检查、结果优先级、通知时机、能力分级、Uart 与 UsbCdc 同形；nvs 的"忙"：后台编程、别的调用占着芯片、`wait_until_idle()` 等到与等不到，Decision-20261205-02）。替身是驱动测试的依据 |
| `buzzer` | `unit/buzzer/buzzer_test.cpp` | `driver_buzzer` + `platform_mock` |
| `ws2812` | `unit/ws2812/ws2812_test.cpp` | `driver_ws2812` + `platform_mock`（波形编码、亮度、出错重发、不支持异步时的阻塞回退） |
| `heater_control` | `unit/control/heater_control_test.cpp` | `lib_control`（加热恒温控制接 DM-MC02 热模型仿真：加热器强度 ±25%、起点 25/37 ℃、4 种传感器相位下不过冲 0.25 ℃ 以上、16 s 内稳定；断电恢复；参数校验，Decision-20261101-05。热启动：热着复位、没 24 V 上电后来电不卡在目标下方；132 个场景的宽松扫描都稳到目标、过冲 ≤ 2.5 ℃，Decision-20261103-02） |
| `gyro_bias_calibration` | `unit/estimate/gyro_bias_calibration_test.cpp` | `lib_estimate`（上电零偏标定，Decision-20261103-01：温度门控与稳定门控、静止窗口的结果、被碰、缓慢转动、加速度模长、超时预算跨窗口累计、温度出带暂停预算、时间戳回绕、终态、参数检查） |
| `imu_ready` / `imu_degraded` / `imu_stored` / `imu_stored_moving` / `imu_heater` / `imu_busy_runtime` / `imu_busy_boot` / `imu_busy_boot_timeout` / `imu_bare` / `imu_reject` | `unit/imu/imu_test.cpp` | `app_imu` + `platform_mock`（IMU 能力，BMI088 由 SPI 替身扮演、中断按 2 kHz 触发；每个 topic 只能有一个发布者，按参数分进程：静止时 SETTLING → READY，零偏交给 VQF、角速度扣零偏、yaw 归零后不漂、转动时 yaw 增量；一直晃时超时进入 DEGRADED，安装方向换轴；参数检查；零偏记录遇忙：任务里留到下一拍、启动期等，等不到时不让启动失败，Decision-20261205-02；没有加热器与存储区时照样进 READY，Decision-20261214-02） |
| `pc_link` | `unit/pc_link/pc_link_test.cpp` | `app_pc_link` + `platform_mock`（上位机链路能力，USB 替身扮演主机：未打开串口不发、握手应答、完整状态、imu.attitude → GIMBAL_ATTITUDE、无效姿态清零、USB 忙时按最新值重组、控制快照发布到 pc_link.control、last_rx_control_seq、判活超时停发、重新握手不声明姿态、关串口） |
| `axis_mapping` | `unit/estimate/axis_mapping_test.cpp` | `lib_estimate`（传感器 → 机体的轴映射） |
| `vqf` | `unit/estimate/vqf_test.cpp` | `lib_estimate`（姿态解算：已知真值的合成轨迹，陀螺 1000、2000 Hz，静止与运动；快照续算、参数检查） |
| `butterworth_low_pass` | `unit/filter/butterworth_low_pass_test.cpp` | `lib_filter`（二阶低通：与双精度差分方程逐点对照、小阶跃没有死区、初始化平均、直通、快照、参数检查） |
| `hal_os_mock` | `unit/hal_os/mock_os_test.cpp` | `platform_mock`（hal_os 的宿主替身：时基由测试控制、换算辅助跨回绕、临界区嵌套与两线程互斥） |
| `signal` | `unit/hal_os/signal_test.cpp` | `platform_mock`（`Signal`：通知不丢、多次合并、超时按测试推进的时间且跨回绕、跨线程唤醒、一个线程先后等多个、多个线程轮流等、先检查后等待的写法在 20 万次通知下不丢唤醒） |
| `signal_misuse_notify_in_critical` / `signal_misuse_wait_in_critical` / `signal_misuse_two_waiters` | `unit/hal_os/signal_misuse_test.cpp` | `platform_mock` 的误用检查：每个场景都应打印原因并 `abort()`，按输出判定 |
| `crc16` | `unit/crc/crc16_test.cpp` | `utils_crc`（CRC-16/MCRF4XX：标准校验值、与逐位实现对照、裁判系统帧尾的小端约定） |
| `crc32` | `unit/crc/crc32_test.cpp` | `utils_crc`（CRC-32/ISO-HDLC：标准校验值；`crc32_update()` 分段计算与一次算相同；空缓冲的约定） |
| `robolink_wire` | `unit/robolink/wire_test.cpp` | `middleware_robolink`（RoboLink v0.2 帧层与槽位层，Decision-20261103-01：对照 `test/data/robolink/golden_v0_2.txt` 逐字节组帧、逐条核对拒收原因；字节流解析的分块喂入、假同步、最长帧、末尾 0xD3、CRC 错整帧丢弃、缓冲区满） |
| `robolink_session` | `unit/robolink/session_test.cpp` | `middleware_robolink`（MCU 端连接会话，测试扮演 PC：握手应答对照标准帧、忙时重发、完整状态、200 Hz 状态与姿态同帧、诊断尾部顺延姿态、保活、判活边界、重新握手序号归零、拒绝的 HELLO、控制快照、断开重连、每轮最多 8 帧、开机时长跨回绕、时刻稍早于上次发出） |
| `robolink_messages` | `unit/robolink/messages_test.cpp` | `middleware_robolink`（8 条消息的载荷：解码标准帧逐字段核对，协议规定的拒收与改写，末尾追加字段按长度截断，编码长度） |
| `spsc_queue` | `unit/concurrency/spsc_queue_test.cpp` | `utils_concurrency`（SPSC 队列：空与满、下标绕回、批量截断与绕回、`clear`、容量 1、计数器跨过 2^32；生产者、消费者、旁观者三线程压力；`-O2`） |
| `latest_value` | `unit/concurrency/latest_value_test.cpp` | `utils_concurrency`（最新值邮箱：初值、覆盖、大小不是 4 的倍数、版本号按 2^31 回绕；一写三读的一致性压力；`-O2`） |
| `topic` | `unit/topic/topic_test.cpp` | `middleware_topic` + `platform_mock`（常量初始化与清单写法、单发布者、新数据判断与丢失计数、观测计数、发布只进一次临界区、`wait()` 立即返回、跨线程唤醒、超时跨回绕、旧通知不提前结束等待、等待槽上限、直接登记的 `Signal`、一次发布叫醒全部等待者；一个发布线程对阻塞等待、轮询、模拟中断三个订阅者的压力测试；`-O2`） |
| `bringup` | `unit/bringup/bringup_test.cpp` | `app_bringup` + `platform_mock`（Heartbeat 单发布者与序号；Monitor 的收到、丢失、延迟超限、延迟跨回绕；`topics::ALL`） |
| `bringup_imu` | `unit/bringup/imu_check_test.cpp` | `app_bringup` + `platform_mock`（ImuCheck：中断里发布 `bringup.imu_event`、驱动初始化、样本换算与 VQF、限频发布、加热、延迟超限） |
| `bringup_io` | `unit/bringup/io_checks_test.cpp` | `app_bringup` + `platform_mock`（CanCheck 只收、SbusCheck 跨段拼帧与失控保护、UsbReport 状态行与回显、Indicator 两声与灯的状态、TextLine 定点格式化） |
| `sbus` | `unit/protocol/sbus_test.cpp` | `driver_protocol_sbus`（帧边界只靠线路空闲认：帧尾取值、任意分段、坏帧尾与缺字节后等下一次空闲；`test/data/sbus` 实测数据从任意字节开始收） |
| `bringup_dm` | `unit/bringup/dm_check_test.cpp` | `app_bringup` + `platform_mock`（达妙电机检查，Decision-20261102-02：整个流程、跳过转动、没有电机、核对不符、使能失败；模拟电机含通讯超时与按指令的转速） |
| `bringup_link` | `unit/bringup/link_check_test.cpp` | `app_bringup` + `platform_mock`（板间 RS485 自检 LinkCheck，Decision-20261202-02 L1：两个 LinkCheck 经替身 UART 对接——往返与时间格、没接线、回声、应答或请求丢失、坏帧与跨段重同步、一轮收到两帧、数据错、只清零时在等的应答照收、角色切换与发送忙） |
| `safety_gate` | `unit/actuator/safety_gate_test.cpp` | `app_actuator` + `platform_mock`（安全门：上电锁住、确认后放开、急停锁住、解除后要再确认、发布者超时锁住，Decision-20261102-03） |
| `power_outputs` | `unit/actuator/power_outputs_test.cpp` | `app_actuator` + `platform_mock`（电源输出：按参数打开、低电平打开的板、有一路不是输出引脚、空参数；从 bringup 移入 `app/actuator`，Decision-20261105-01） |
| `basic_math` | `unit/math/basic_math_test.cpp` | `utils_math`（`wrap_pi`：±π 边界与右开区间、几圈以外的角度、整段扫描、非有限值；`AngleUnwrapper`：正反两个方向跨 ±π、复位、非法值，以及一直朝一个方向转 60 万拍与 double 真值的偏差 < 1e-3 rad，Decision-20261105-01、Decision-20261105-02） |
| `axis_loop` | `unit/gimbal/axis_loop_test.cpp` + `unit/gimbal/axis_law_scenarios.hpp` | `app_gimbal`（单轴串级在宿主机上闭环：被控对象 J·ω̇ = τ − b·ω − 摩擦 − 重力、力矩晚一拍。通用场景（与控制器类型无关的模板）在 `axis_law_scenarios.hpp`：符号、阶跃收敛与超调、重力积分与前馈、总限幅削完放开、`apply()` 传实际力矩与传控制律算出的力矩轨迹一致、带前馈跟斜坡、reset、非有限输入、跨 ±π 连续；PID 特有的在高斯、参数检查、`rate_target` 诊断与 `retune()`（不清积分、无效参数不改行为）在 `axis_loop_test.cpp`，Decision-20261105-01、Decision-20261105-02、Decision-20261106-01） |
| `arbiter_run_baseline` / `arbiter_failsafe` / `arbiter_input_timeout` / `arbiter_auto_aim` / `arbiter_no_engage` / `arbiter_pc_invalid` / `arbiter_manual` / `arbiter_engage_range` / `arbiter_engage_wrap` / `arbiter_engage_jump` / `arbiter_toggle` / `arbiter_toggle_initial` / `arbiter_manual_clamp` / `arbiter_idle` / `arbiter_chassis_drive` / `arbiter_chassis_modes` / `arbiter_chassis_clamp` / `arbiter_chassis_disabled` / `arbiter_chassis_pc_direct` / `arbiter_reject` | `unit/command/arbiter_test.cpp` | `app_command` + `platform_mock`（仲裁：remote.input、pc_link.control 与 gimbal.state 由测试发布；按场景分进程：上电取基线、拨回再拨上、失控保护与消息超时后重连要重新拨、自瞄接管的条件（自瞄开着 + 按住开火 + PC 目标有效）、没开火/没开自瞄、PC 目标过期或 bit1/bit3、手动角速度与断开为 0、接管范围（含跨 ±π 的 yaw 差、视觉跳到远处目标）、TOGGLE（按一下翻转、重连时按着不翻转、上电第一拍就按着也不翻转）、手动角速度钳上限、不在运行 HOLD、参数检查，Decision-20261105-03；底盘指令 `command.chassis`：摇杆 → 云台系速度、SPIN → FREE → FOLLOW 的优先级、合速度等比例缩、θ 与 θ̇ 的转发与回绕、θ 不可信与没在运行、遥控断开、PC 直控时 DISABLED，Decision-20261203-03） |
| `fold_posture` | `unit/gimbal/fold_posture_test.cpp` | `app_gimbal`（折叠云台的姿态管理，四连杆用步兵整车模型的参数，关节按理想跟随：参数检查、上电判定、展开的准备与梯形曲线、收起前等底盘停转、过渡中掉头、只在展开锁止后批准小陀螺、跟随窗口与小 yaw 补偿、大 yaw 目标的速度与加速度限制与窗口边缘提前刹车、退出小陀螺时窗口从刹车位置起只收不放、大 yaw 多圈、锁止的确认与撤销、pitch 只在展开锁止后跟瞄准（收起停在承托位、折叠变化中保持水平）与折叠移动时跟踪不上就停，Decision-20261220-01） |
| `fold_gimbal` | `unit/gimbal/fold_gimbal_test.cpp` | `app_gimbal` + `platform_mock`（折叠云台能力，断流场景另接真的 `DjiMotor`：四个关节经 `JointLink` 接假电机，场景按参数分进程：使能与撤销、重力前馈的方向（底盘倾斜、折叠电机乘传动比）、世界系俯仰扣倾角、`spin_permitted`、`RATE` 的 yaw 领先上限与 pitch 写回、pitch 只在展开锁止后跟瞄准、往展开范围端点走时提前减速、单关节激励只在展开锁止后让 pitch 摆（`excitation_posture`）、在线调参、参数检查，Decision-20261220-02；`lqr`：LQR + ESO 使能只出重力前馈、惯量表插值与钳位、在线切换控制律清状态、law 与 LQR 参数检查，Decision-20261220-05） |
| `dual_yaw_gimbal_enable` / `_gravity` / `_tilt` / `_follow` / `_spin_permitted` / `_rate_limits` / `_approach_range` / `_tuning` / `_reject` / `_lqr` / `_feedback_loss` | `unit/gimbal/dual_yaw_gimbal_test.cpp`、`unit/gimbal/feedback_loss_scenario.hpp`（与 `fold_gimbal` 共用：反馈经 mock CAN 进真的 `DjiMotor`，没有反馈不使能，断一路整组归零，恢复后从当时的角度开始） | `app_gimbal` + `platform_mock`（哨兵的三关节云台能力 `DualYawGimbal`（大 yaw、小 yaw、pitch），Decision-20261221-02：使能与撤销、重力前馈按链与底盘倾斜、世界系俯仰扣倾角、跟随窗口钳住大 yaw 时小 yaw 补偿、`spin_permitted` 只看是否在出力、`RATE` 的 yaw 领先上限与 pitch 写回、pitch 目标往范围端点走时按剩余距离提前减速（`approach_range`）、在线调参、参数检查、LQR + ESO 使能只出重力前馈） |
| `sentry_gimbal_model` | `unit/kinematics/sentry_gimbal_model_test.cpp` + `sentry_gimbal_model.hpp` | `lib_kinematics`（哨兵云台的链与 MuJoCo 整车模型对照：16 组随机关节角与底盘倾斜下重力矩差 < 1e-3 N·m、外挂陀螺仪位置差 < 1e-5 m，等效惯量的量级；头文件由 `tool/robot_model/export_sentry_gimbal.py` 生成） |
| `joint_lqr_eso_step` / `_mismatch` / `_disturbance` / `_saturation` / `_retune` / `_friction` / `_invalid` / `_reset` | `unit/gimbal/joint_lqr_eso_test.cpp` | `app_gimbal`（单关节控制律 `gimbal::JointLqrEso`，对象是 J + 粘滞 + 库仑 + 重力的单轴，延迟一拍、角度与角速度量化，Decision-20261220-05：阶跃的上升与超调、b₀ 偏 ×0.5 与 ×2、常值扰动的峰值与补偿符号、限幅时 ESO 用限幅后的力矩（f̂ 不跑飞）、在线换参数无跳变、摩擦前馈降低跟踪误差、非法参数与非有限输入、reset） |
| `infantry_force` | `sil/force_test.cpp` | 整车力控、不可达方向、力矩限幅、误差修正及 300 组带界分配的最优性 |
| `infantry_sil_chassis`、`infantry_sil_params` | `sil/infantry_sil.cpp`、`sil/chassis_test.py`、`tool/robot_model/export_chassis.py` | CMake 找到 Python 时检查各组命令（PL 的轮力矩与 P、舵力矩与 A0 逐拍相同；L 的舵力矩与 PL 相同、轮侧 f̂ 来自固件）、反馈隔离、失能、复位和参数快照。可执行程序 `test_infantry_sil` 复用 FoldGimbal、SwerveChassis、SafetyGate、DjiMotor、Mock CAN 和 ESO。MuJoCo 联动与多地面对照另见[模型说明](../../tool/robot_model/README.md) |
| `sentry_sil_protocol` | `sil/sentry_sil.cpp`、`sil/sentry_sil_test.py` | CMake 找到 Python 时检查哨兵 SIL 的协议、云台使能与 pitch 重力前馈的方向、前进时四个全向轮的方向、逐轮扰动、失能、复位后安全门锁住、轮 LADRC 与 PID 的差别（云台输出不受影响）。可执行程序 `test_sentry_sil` 复用 DualYawGimbal、OmniChassis、SafetyGate、DjiMotor 与 Mock CAN；底盘参数快照 `sil/sentry_chassis_params.hpp` 由 `export_chassis.py` 生成，同步由 `infantry_sil_params` 一并检查。MuJoCo 联动见[模型说明](../../tool/robot_model/README.md) |
| `sentry_sil_remote` | `sil/sentry_sil.cpp`、`sil/sentry_remote_test.py` | 哨兵 SIL 的遥控模式：合成 SBUS 字节，经固件的 `Remote`、`Arbiter`、`SafetyGate` 到力矩。上电时总开关开着也不放开、推杆方向、停发 / 丢帧标志 / 失控保护都锁住且恢复后要重新确认、锁住时七个关节力矩为 0。参数快照 `sil/sentry_operator_params.hpp` 由 `export_chassis.py` 生成，同步由 `infantry_sil_params` 检查 |
| `sentry_sil_link` | `sil/sentry_sil.cpp`、`sil/sentry_link_test.py` | 哨兵 SIL 的分板模式：云台板、底盘板两个进程经板间链路的字节相连。正常时无超时、无跳号；断线约 50 ms 底盘锁住、云台照常，接回来与任一块板重启后都要重新拨总开关；丢帧、坏字节各 5% 不误锁；实车装配与固件默认不同时，`setup` 给对方向、零位、电调 ID 后关节角与力矩方向正确 |
| `gimbal_settling` / `gimbal_locked` / `gimbal_enable` / `gimbal_track` / `gimbal_estop` / `gimbal_fault` / `gimbal_attitude_timeout` / `gimbal_command_timeout` / `gimbal_pitch_limit` / `gimbal_yaw_limit` / `gimbal_yaw_limit_wide` / `gimbal_pitch_feedforward` / `gimbal_enable_timeout` / `gimbal_attitude_ahead` / `gimbal_attitude_gap` / `gimbal_yaw_cross_pi` / `gimbal_manual_rate` / `gimbal_manual_clamp` / `gimbal_manual_drop` / `gimbal_fault_beats_drop` / `gimbal_absolute_rate_limit` / `gimbal_state` / `gimbal_reject` / `gimbal_capture` / `gimbal_capture_off` / `gimbal_tuning` / `gimbal_tuning_reject` / `gimbal_tuning_idle` | `unit/gimbal/gimbal_test.cpp` | `app_gimbal` + `app_actuator` + `driver_motor_dm` + `platform_mock`（云台能力：两台达妙电机、CanBus、DmMotor、安全门都是真的，IMU 与 command.gimbal 由测试发布；每个 topic 只能有一个发布者，按参数分进程：SETTLING 与安全门锁住时不出力、放开后两台都使能且不甩、yaw 力矩方向与回绕、急停当轮撤销、一台报故障两台都撤销、姿态超时、指令超时回 HOLD 且目标不变、pitch 目标钳位、yaw 偏移不为 0 时先在关节角里回绕再钳位、限位总宽超过半圈时走远路、yaw 跨 ±π 时力矩连续且目标按连续 yaw 算、手动 RATE 的积分与限位写回、MANUAL 中一台电机失能两台一起撤销（原因是出力中掉了，掉出来的原因保留到下次使能）、一台掉了另一台报故障时报故障、目标转动速度上限、gimbal.state 与 Report 一致（含 yaw 关节角速度与有效位：电机回第一帧反馈之前不可信）、目标被钳时清掉该轴的角速度前馈、ENABLING 超时、采样时刻晚于本轮 now 不算过期、没有新姿态时不重复积分、参数检查（负的重力前馈合法、限位总宽不超过 2π、目标速度上限为正）、调试接口（录制：request 开始录、每份新姿态一条、录到条数或容量就停、再请求从头录、没有新姿态不录、没有存储时请求无效；在线调参：下一份新姿态生效、积分不清、没有新姿态的轮次不处理、任何一项无效时整块拒绝并改回当前生效的值、重力前馈超过总限幅被拒、安全门锁着（DISABLED）时也当场处理且使能后参数还在），Decision-20261105-01、Decision-20261105-03、Decision-20261106-01） |
| `remote_input` / `remote_reject` / `remote_frame_lost` / `remote_capture_burst` / `remote_capture_bytes` | `unit/remote/remote_test.cpp` | `app_remote` + `platform_mock`（遥控：摇杆归一化（中位、两端、反向）、死区与死区外重新拉伸、拨杆门限与三档、没有的通道填 NONE、失控保护与超时保持上一份正常值且 `connected` 为假、消息里的时刻是最近一帧正常帧、参数检查；安全那条（拨杆上升沿、arm_sequence）已经搬到仲裁，Decision-20261105-03；`frame_lost`：偶尔丢帧不断，连续丢帧到超时断开；`capture_*`：实测 SBUS 数据按 14.2 ms 一帧、5 ms 一轮回放，整块或逐字节交付，连上后不断、没有错位的值） |
| `referee_frame` | `unit/referee/frame_test.cpp` | `driver_protocol_referee` + `utils_crc`（裁判系统帧层，Decision-20261126-01：对照 `test/data/referee/golden_v1_0_0.txt` 逐条核对 39 条标准帧；CRC-8/MAXIM 锚点、半帧、粘包、按 1 字节喂、噪声、假 SOF、未知命令、缓冲溢出、重置） |
| `referee_messages` | `unit/referee/messages_test.cpp` | `driver_protocol_referee`（20 条接收命令的解码：标准帧逐字段核对、长度不符与空指针被拒且 `out` 不变、命令表的长度与下标） |
| `referee_receive` / `referee_timeout` / `referee_dedup` / `referee_reject` / `referee_partial` / `referee_fixed_id` | `unit/referee/referee_test.cpp` | `app_referee` + `platform_mock`（裁判系统能力：UART 替身注入标准帧；9 个 topic 的字段与派生量、链路判活与 1 s 周期发布、0x0303 按内容去重、0x0206 按命中序号去重、拒收统计、半帧、参数优先的自身 ID、参数检查；每个 topic 只能有一个发布者，按场景分进程） |
| `board_link_frame` | `unit/board_link/frame_test.cpp` | `driver_protocol_board_link` + `utils_crc`（板间链路帧层，Decision-20261202-02 L2：对照 `test/data/board_link/golden_v1.txt` 逐条核对 31 条标准帧；组帧一致、按 1 字节喂、粘包、半帧、帧头第二字节未到、噪声重同步、假帧头、长度越界、缓冲溢出、组帧参数检查、重置） |
| `board_link_messages` | `unit/board_link/messages_test.cpp` | `app_board_link` + `driver_protocol_board_link`（协议 v1 的消息：指令与状态的标准帧逐字段核对与重新编码、该拒的向量结果一致且输出不变、消息层不管版本、四个状态组、不认识的组号、组里的浮点不合格、默认值、`check_*` 的边界、组轮换） |
| `board_link_ends` | `unit/board_link/ends_test.cpp` | `app_board_link` + `platform_mock`（云台端 `GimbalEnd` 与底盘端 `ChassisEnd` 经替身 UART 对接：往返与组轮换、上电默认值、没接线、判离线的边界、丢指令与丢状态、迟到的应答、回声、两端的版本不符、不合格的指令与 `set_command`/`set_state`、一轮两帧、7 万个来回的序号回绕、杂字节、发送忙） |
| `board_link_nodes_gimbal_power_on` / `board_link_nodes_gimbal_forward` / `board_link_nodes_gimbal_input_timeout` / `board_link_nodes_gimbal_clamp` / `board_link_nodes_gimbal_injection` / `board_link_nodes_gimbal_mirror` / `board_link_nodes_chassis_forward` / `board_link_nodes_chassis_silent` / `board_link_nodes_chassis_state` / `board_link_nodes_chassis_groups` / `board_link_nodes_reject` | `unit/board_link/nodes_test.cpp` | `app_board_link` + `platform_mock`（L3 接 topic 的两端，Decision-20261203-04：被测的一端接 topic，对面用 L2 的 `GimbalEnd`/`ChassisEnd` 扮另一块板，经两个替身 UART 对接。云台端：上电默认急停、`safety.stop` 与 `command.chassis` 逐字段转发、输入过期发急停（边界）、钳到协议范围、非有限值改发急停、调试器注入（覆盖 stop 与 arm_sequence、拒绝不合格的、关掉后回到组成的指令）、状态镜像发布 `chassis.state` 与附加组；底盘端：每帧有效指令发布一次 `safety.stop` 与 `command.chassis`、没有指令不发布、状态的转换与钳位、`chassis.state` 过期发默认状态（边界）、附加组由裁判系统与电流计的 topic 组成且只轮有来源的组；参数检查。每个 topic 只能有一个发布者，按场景分进程） |
| `chassis` | `unit/chassis/chassis_test.cpp` | `app_chassis` + `driver_motor_dji` + `platform_mock`（底盘的逐关节手动模式，经 DjiMotor 与 mock CAN，Decision-20261128-01、-03；整车模式在这里关着。录制，Decision-20261204-01：每 2 拍一条、请求的那一拍录第一条、容量钳位、decimation 0 按 1、录到一半再请求从头录、没有存储时请求无效） |
| `chassis_swerve_drive` | `unit/chassis/swerve_drive_test.cpp` | `app_chassis`（`chassis::SwerveDrive`，纯计算，Decision-20261204-01：转到车体系与 180° 翻转、θ 外推（限 10 ms）与回绕、FOLLOW、SPIN/FREE 与钳位、平移合速度钳位、两轴斜坡、斜坡在云台系（θ 边走边转）、角速度斜坡、对位不走斜坡且轮速为 0、零速保持原样还回参考、多圈参考的就近展开、轮角速度、非法输入时输出与斜坡都不动、参数检查、retune 保留斜坡、里程计） |
| `chassis_vehicle_straight` / `_lateral` / `_gimbal_frame` / `_spin` / `_spin_translate` / `_follow` / `_stop` / `_restart` / `_hold` / `_timeout` / `_drive_failed` / `_disabled` / `_no_command` / `_vehicle_off` / `_gate` / `_joint_fault` / `_wrap` / `_manual` / `_capture` / `_reject` | `unit/chassis/vehicle_test.cpp` + `unit/chassis/vehicle_sim.hpp` | `app_chassis` + `platform_mock`（底盘整车模式在宿主上闭环，Decision-20261204-01：8 个关节由测试经 JointLink 扮演驱动，车体是 `vehicle_sim.hpp` 的四舵轮 + 线性轮胎 + 刚体三自由度（double，10 个子步/ms），`command.chassis` 由测试每 2 ms 发布一次，θ = 云台 yaw − 车体 yaw。场景：直行与横移的稳态速度、ALIGN 期间轮力矩精确为 0、云台朝左时向前就是车往左、小陀螺、小陀螺加平移（加速度 1 m/s²，世界系位移与舵误差最大值）、跟随不超调、停车不出 RUN 且舵目标不变、再起步的轮速等于逆解值乘 cos 舵误差、舵受扰动后回到原角、指令超时 30 ms 的边界、停下后报告清零与恢复、指令换算不了时不进 ALIGN（关节不被使能一下又撤销）、指令 DISABLED、没有指令、总开关关着、安全门禁止、关节离线、舵角多 1000 圈、手动优先与退回、录制与报告一致、无效参数被拒。门限取自同一模型的 Python 仿真。每个 topic 只能有一个发布者，按场景分进程） |
| `omni` | `unit/kinematics/omni_test.cpp` | `lib_kinematics`（四全向轮，Decision-20261214-02：45° 布置的手算值、正逆解互逆、对顶的冗余维不影响正解、饱和等比缩放、任意布置、退化布置与非法输入被拒） |
| `chassis_steer_ladrc_step` / `_wrap` / `_saturation` / `_disturbance` / `_retune` / `_switch` / `_reenable` / `_reject` / `_track` | `unit/chassis/steer_ladrc_test.cpp` | `app_chassis` + `platform_mock`（舵向二阶 LADRC，Decision-20261219-01：四个舵是 J + 粘滞 + 库仑带静摩擦的单轴，延迟一拍、8192 格与 1 rpm 量化，经 JointLink 接到底盘。阶跃、跨 ±π、限幅时 f̂ 有界、外力矩扰动、在线换参数、PID 与 LADRC 来回切换清状态、重新使能、非法参数被拒、FREE 模式下摆动航向的跟踪与摩擦前馈） |
| `chassis_wheel_ladrc_step` / `_landed` / `_load` / `_feedforward` / `_correction` / `_saturation` / `_switch` / `_position` / `_reject` / `_vehicle` | `unit/chassis/wheel_ladrc_test.cpp` | `app_chassis` + `platform_mock`（轮的"力矩前馈 + 一阶 LADRC"，Decision-20261219-01 第 2、8、10 条：轮是架空辨识的 J、黏性、库仑带静摩擦的单轴，延迟两拍、按转子 1 rpm 量化。架空阶跃、落地惯量下 b₀ 偏小与按落地取、反向负载、前馈不送进 ESO（匀速无稳态误差）与正弦跟踪、修正量限幅 max(c₀, k·\|τ_ff\|)、顶速度环输出上限时 f̂ 有界、PID 与 LADRC 来回切换清状态、位置模式的内环、非法参数被拒、整车模式对位时不出力与录制里的 f̂） |
| `chassis_omni_drive` | `unit/chassis/omni_drive_test.cpp` | `app_chassis`（`chassis::OmniDrive`，纯计算，Decision-20261214-02：平移、按云台朝向走、自转与跟随的轮速，使能那一拍轮速为 0，调参保留斜坡，里程计，非法输入与没填几何被拒） |
| `chassis_omni_vehicle` | `unit/chassis/omni_vehicle_test.cpp` | `app_chassis` + `platform_mock`（全向轮底盘整车模式在宿主上闭环，Decision-20261214-02：车体是四全向轮 + 线性轮胎 + 刚体三自由度。没有舵时使能那一拍就进 RUN、直行、横移、按云台朝向走、小陀螺、边转边走、跟随；断链、轮子离线、安全门、指令 DISABLED 都整车停；整车模式关着不动、逐关节手动、参数检查；`chassis.state` 的里程计与故障位） |
| `chassis_status` | `unit/chassis/status_test.cpp` | `app_chassis` + `platform_mock`（底盘的 `chassis.state`，Decision-20261203-04、Decision-20261204-01：缺关节、舵的个数对不上或底盘报告的指针为空被拒、关节故障的位序（离线、报故障）、任一关节被禁止算安全门锁住、裁判系统在线跟着 `referee.link`、电流计在线的边界（49 ms 还算、50 ms 不算）；阶段取底盘的报告（手动发 DISABLED），vx、vy 取里程计，wz 在 IMU 有效、不在 SETTLING、20 ms 内收到过时取 IMU（19 ms 还用、20 ms 退回里程计）） |
| `bias_store` | `unit/estimate/bias_store_test.cpp` | `lib_estimate`（零偏-温度记录，存储后端是测试自己的假块设备：空区、一个与两个温度的拟合与钳位、按窗口长度加权、斜率过大退回常数、写坏的记录停止扫描并压缩、写满时启动压缩、擦到一半的恢复、跨实例保留、写返回 BUSY 时 `record()` 原样交回什么都不动、配置与输入检查、存储不可用或出错时照常运行） |
| `flash_check` | `unit/bringup/flash_check_test.cpp` | `app_bringup` + `platform_mock`（外部 Flash 自检 FlashCheck，Decision-20261205-02：擦写读回通过、写返回后仍在编程、读回不一致进 FAILED、擦除失败只记下照常启动、写失败、参数检查） |
| `param_fields` | `unit/param/field_test.cpp` | `middleware_param`（字段表的编译期核对；"不该编过"的反例在 CMakeLists 的 `check_compiles`：漏一项、同偏移、不对齐、重名、大写） |
| `param_group` | `unit/param/group_test.cpp` | `middleware_param` + `platform_mock`（参数组：`take()` 只在 `sequence_` 变了时拿到、接受与拒绝、拒绝前又有新修改时不改回；`constexpr` 实例） |
| `param_registry` | `unit/param/registry_test.cpp` | `middleware_param` + `platform_mock`（登记表：组名非法、重名、超过上限、`load()` 之后 `add()`；FNV-1a 键冲突（`costarring` / `liquid`）；`find`、`get`、`set`、`commit` 的往返；没有存储时报不可用） |
| `param_store` | `unit/param/store_test.cpp` | `middleware_param` + `platform_mock`（Flash 存储：保存与重启后载入、默认值改了没调过的字段跟着变、恢复默认、写到一半被忽略、CRC 不对退回上一份并压缩、不认识的键、写满拒绝与下次启动压缩、每轮最多写一条、遇忙重试、只保存已生效的值、写的途中作废、载入值被拒、启动时读不出来不压缩） |
| `param_gimbal` / `param_chassis` | `unit/param/param_{gimbal,chassis}_test.cpp` | `app_gimbal` / `app_chassis` + `platform_mock`（组合流程：改参数 → 能力生效 → 保存 → 模拟重启 → 载入 → 第一拍生效） |
| `record` | `unit/record/recorder_test.cpp` | `middleware_record`（录制缓冲：没请求不录、录满停、超过容量按容量、抽样、0 按 1、中途重来、没有缓冲时不录） |

并发测试（`spsc_queue`、`latest_value`、`hal_os_mock`、`signal`、`topic`）可以加 `-fsanitize=thread` 在本地用 ThreadSanitizer 运行，CI 不跑。GCC 12 起会对 `LatestValue` 里的 `atomic_thread_fence` 报 `-Wtsan`，与 `-Werror` 一起用时加 `-Wno-tsan`。`spsc_queue`、`latest_value` 的回绕部分分别要读写 2^32 个字节、写 2^31 次，用 ThreadSanitizer 跑时先把轮数改小。ThreadSanitizer 程序启动即报 "unexpected memory mapping" 时（WSL 与 Ubuntu 24.04 都遇到过），用 `setarch $(uname -m) -R ./test_xxx` 运行。

配置阶段另有两类断言，失败会直接中止配置：

- **边界检查**：通用电机头（`joint.hpp`）不得引用具体电机协议或驱动：能力只用关节（Decision-20261102-03）。
- **topic 的消息约束**：正好 `MAX_MESSAGE_SIZE` 字节的消息能编译（对照）；大 1 字节的、不可平凡拷贝的都必须被拒绝。

## 目录

```text
test/host/
├── CMakeLists.txt
└── unit/{protocol,motor,imu_acquisition,hal,hal_os,crc,concurrency,topic,robolink,estimate,imu,pc_link,buzzer,ws2812,bringup}/ 单元测试
```

## 来源与适配记录

> F2–F4（2026-11-01）：hal 契约 v1（Decision-20261101-01）——电机与 BMI088 的测试改用 `platform_mock`，删除 `support/dji_platform_stub.hpp`；新增 `hal_*`、`buzzer`、`ws2812`；`axis_mapping`（Decision-20261101-02）；`bringup_imu`、`bringup_io`（Decision-20261101-03）。
> F2（2026-10-31）：归档旧 app（Decision-20261031-13）——删除底盘集成测试 `chassis_controller`、`controller_equivalence`、`mock_*`（6 项）及其支持文件；`bmi088_acquisition` 去掉测旧 app 的两段；`bringup` 改为链接 `app_bringup`；`host_test()` 去掉 `MOCK_BACKEND`。
> F2（2026-10-31）：新增 `bringup`（测 `app/bringup` 的 Heartbeat、Monitor，测试里直接编译其源码，旧 app 归档后改为链接 `app_bringup`）；`topic` 补直接登记 `Signal` 的用例（Decision-20261031-12）。
> F1（2026-10-31）：新增 `topic` 与消息约束的配置期检查，测 F1 第 4 步的 `middleware_topic`，不来自 `fd1edbb`。
> F1（2026-10-31）：`hal_os_mock` 随 hal/os 契约 v1 改写（时基改为 1 µs，补多线程互斥），新增 `signal`、`signal_misuse`，不来自 `fd1edbb`。
> F1（2026-10-28、10-29）：新增 `crc16`、`spsc_queue`、`latest_value`，测 F1 新写的 utils 代码，不来自 `fd1edbb`。
> P2.5（2026-10-26）：`Application/Imu` 搬到 `app/imu/` 后，测试改为 `#include "imu/imu_diagnostics.cpp"`，不再链接 `legacy_include`（Decision-20261026-10）。
> P2（2026-10-26）：测试与支持文件名改为 snake_case，影子头随被替换的头文件改到 `shadow/driver/...`；include 改为相对层根目录的写法（Decision-20261026-08）。
> P1（2026-10-26）：宿主测试改由根工程引入，`foray_host_test()` 改名为 `host_test()`（Decision-20261026-06），框架单元测试改为链接被测 target，新增 `hal_os_mock`。
> P0.5（2026-10-26）把测试与被测代码中的 C++ 标识符按 ROS 2 命名统一改名（如 `SetEnabled` → `set_enabled`，`canStub` → `g_can_stub`）。下表是 P0 时的适配记录，保留当时的名字；新旧名字对照见 [P0.5 改名表](../../docs/ai/decisions/2026-10-26-P0.5-改名/改名表.tsv)，文件名对照见 [P2 移动表](../../docs/ai/decisions/2026-10-26-P2-机械搬迁/移动表.tsv)。

全部测试来自 ControllerCode 提交 `fd1edbb` 的 `Tests/`。提交 `21f78d6` 原样放入（blob 哈希与 `fd1edbb` 逐一一致），随后的提交只做以下适配，**未改动 `legacy/` 中任何文件**：

| 文件 | 改动 | 原因 |
|---|---|---|
| `CMakeLists.txt` | 重写：三个旧工程合为一个；被测源码与边界清单显式列出；include 路径与编译选项按 target 设置；编译期检查每次配置都重新运行，并加两项对照检查 | 组织规则禁止 `file(GLOB)` 收集源码与全局 `include_directories()`；旧工程按旧目录写死相对路径 |
| `unit/motor/{DjiMotorAdapter,AngleWrap,MotorGroup}Test.cpp`、`support/shadow/.../DjiMotorModelMap.hpp`、`integration/chassis/chassis_mock_test.cpp` | include 路径从 `Tests/Motor/Support/...` 改为 `support/...` | 目录布局变化 |
| `unit/motor/dji_motor_adapter_test.cpp` | 离线判定时刻由写死的 110 改为 `100U + DjiMotor::LinkTimeoutMs` | `a2cfd16` 把离线超时从 10 ms 调为 50 ms；仍验证"恰好到超时即离线" |
| `support/MockMotor.{hpp,cpp}` | 新增 `MaximumTorqueNewtonMeter()`，默认 1.8 N·m，未就绪返回 0 | `a2cfd16` 的 `MotorGroup` 要求适配器提供该接口（与 `DjiMotorAdapter` 同语义） |
| `integration/chassis/chassis_mock_test.cpp` | 启动任务前调用 `ChassisTask::SetEnabled(true)` | `a2cfd16` 起底盘上电默认失能，`Run` 不再自行使能 |

## 未恢复与已知缺口

- **`Tests/ImuStream`（待重写）**：被测模块 `Application/Imu/ImuStream.hpp`、`Libraries/Protocol/imu/ImuFrame.hpp` 在 `a2cfd16` 中已不存在。原文件可用 `git show fd1edbb:Tests/ImuStream/<文件>` 取回，供重写时参考。
- **底盘力矩能力检查未覆盖**：`ChassisTask::Init` 在 `a2cfd16` 新增"控制器限幅不得超过电机能力"的检查，现有场景没有覆盖能力不足时的失败路径。
- **发现（不在 P0 修复）**：`a2cfd16` 中没有任何代码调用 `ChassisTask::SetEnabled(true)`，该版本固件的底盘不会输出力矩。丢失的遥控任务（见 `docs/ai/decisions/2026-10-25-迁移基线与对照.md` §8）可能承担使能职责，P3b 重做时处理。
- `unit/motor/VALIDATION.md` 与 `unit/imu_acquisition/README.md` 是迁移源时期的历史记录，其中的路径、命令和资源数据对应旧工程。

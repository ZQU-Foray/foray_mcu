# 调试工具（tool/debug）

通过 SWD 读取运行中的固件，不停核、不复位、不写入目标（`board_link_probe.py` 的 `--inject`、`--reset`、`--cut` 与 `chassis_ident_probe.py`、`chassis_manual_probe.py`、`gimbal_ident_probe.py` 除外，见下表）。需要 OpenOCD 0.12 与 CMSIS-DAP 调试器（默认配置：`interface/cmsis-dap.cfg` + `target/stm32h7x.cfg`）；Python 3.10+，只用标准库。

| 工具 | 用途 |
|---|---|
| `bringup_probe.py` | bringup 固件的上板检查：从 ELF 算出各能力统计的地址（gdb，不连目标），隔 1 s 读两次，打印增量与判定（Decision-20261101-03，清单见 `docs/ai/decisions/2026-11-01-F2-外设上板检查清单.md`）；需要 arm-none-eabi-gdb |
| `dm_mc01_probe.py` | DM-MC01 的 bringup 固件（FreeRTOS 版与裸机版）的上板检查：先认 CPUID，再隔几秒读两次任务与外设统计并判定；接了 BMI088 加 `--imu`。全程只读 |
| `gimbal_probe.py` | 云台固件（`infantry_gimbal_dm_mc02`）的上板调参：读云台的模式、目标、力矩与补偿力矩，安全门与遥控的状态，达妙统计与 gimbal 任务的轮数/耗时（Decision-20261105-01）；与 `bringup_probe.py` 共用读内存的代码 |
| `board_link_probe.py` | 板间链路（L3）的双板探测：云台、底盘两个固件同时读，按调试器序列号区分两块板（Decision-20261203-04）。默认隔 10 s 读两次并判定（帧率、应答、往返、错误合计、链路与底盘任务的周期）；`--watch N` 逐秒列出；`--inject` 写云台的 `g_board_link.injection_` 注入一条指令（含 stop 与 arm_sequence，全是对齐的 32 位量），再读底盘端发布的指令逐字段核对；`--reset` 配合 `--watch` 复位一块板；`--cut` 停住一块板的内核 1.5 s 再放开（对另一块板就是拔线），连续读另一块板，夹出安全门锁住、链路判离线离最后一次收到的时间。底盘的任务统计按 `BOARDS` 里的名单读（S2 起末尾有 `imu`，Decision-20261204-01）。与 `bringup_probe.py`、`link_check_probe.py` 共用读内存的代码 |
| `imu_mount_probe.py` | 核对板载 IMU 的安装方向（`mounting.source`/`sign`）：读 `g_imu` 的加速度、角速度与固件里的映射，换回传感器轴，按"静止 → 车头压低 → 左转"三段推断正确的映射，与 profile 的 `params.hpp` 对照；只插一个调试器时可以不给 `--serial`。全程只读 |
| `swd_poll.py` | 周期读取若干内存区域写成文本日志；可先等目标断电、上电后立即开始（记录冷启动过程）；结束后可整块转储内存 |
| `chassis_ident_probe.py` | 底盘关节的架空辨识采集（**会写目标、会让关节转**）：经 `g_chassis.command_` 的手动模式给被测关节一正一负两个力矩脉冲（`--speed` 时改为转速闭环 ±1、±2 rad/s 的匀速段），其余关节 0 力矩，同时用 `g_chassis.capture_` 录 1 kHz，读出写成 CSV；转速超过 `--abort` 即清零，等待时每 100 ms 续租（底盘手动指令的租期见下面底盘一节），板上作废了手动指令（采集中安全门锁过）就停，结束时总把手动指令清零。拟合用 `tool/control/identify_joint.py`（用法见 `tool/control/README.md`）；需要 arm-none-eabi-gdb |
| `chassis_manual_probe.py` | 底盘单关节手动出力（**会写目标、会让关节转**）：给一个关节写力矩、转速或位置目标，保持 `--seconds`，期间每 100 ms 续租；转速超过 `--abort`、板上作废了手动指令或到时间就停，结束时总清零。代替在 EmberProbe 里手写手动指令；需要 arm-none-eabi-gdb |
| `joint_calibrate.py` | 云台关节的方向、零点与行程标定：按提示用手摆关节，算出要填进 `params.hpp` 的值。全程只读，云台在出力时拒绝读（流程见 `docs/ai/guide/整车标定与辨识流程.md`） |
| `chassis_calibrate.py` | 底盘的电调 ID、方向与舵零位标定：架空后按提示用手转轮子，算出要填进 `params.hpp` 的值。哨兵（DM-MC01）四个轮，步兵（DM-MC02）四舵四轮。全程只读，底盘在出力时拒绝读 |
| `gimbal_ident_probe.py` | 云台单关节激励与录制（**会写目标、会让关节转**）：`limp` 松开、`pulse` 核对力矩方向、`swing` 按预设走两段摆动、两段匀速往返并录 1 kHz。波形在板上生成，调试器断开也会自己停。拟合用 `tool/control/identify_gimbal.py` |
| `imu_capture_decode.py` | 解码 `ImuDiagnostics` 的陀螺采集结构（Capture 版本 2），输出统计摘要、原始样本 CSV 与原始结构体 |
| `heater_log_decode.py` | 解析 `swd_poll.py` 记录的 BMI088 加热器日志，输出逐行 CSV 与升温指标（到温时间、过冲、稳定时间、稳态波动） |

## 示例

```sh
# bringup 固件：读出各能力的统计并判定（ELF 必须是板上正在跑的那一个）
python3 tool/debug/bringup_probe.py --elf build/arm-debug/firmware_bringup_dm_mc02.elf \
    --gdb /opt/xpack-arm-none-eabi-gcc-15.2.1-1.1/bin/arm-none-eabi-gdb

# 云台固件：调参时读云台、安全门、遥控与任务统计
python3 tool/debug/gimbal_probe.py --elf build/arm-debug-gimbal/firmware_infantry_gimbal_dm_mc02.elf \
    --gdb /opt/xpack-arm-none-eabi-gcc-15.2.1-1.1/bin/arm-none-eabi-gdb --interval 0.5
```

```sh
# 板间链路：两块板同时读（云台板、底盘板的调试器序列号）；底盘的安全门要 arm 变化才放开，台架上用注入
P="python3 tool/debug/board_link_probe.py --gimbal Vllink.Basic2.8D86347A76 --chassis Vllink.Basic2.72000F4A76"
$P --inject mode=1,stop=0,arm=2,vx=0.5,vy=-0.25,wz=0,joint=0.3,rate=1
$P --interval 600 --log board_link.log          # 10 分钟长测
$P --cut gimbal                                 # 停住云台 1.5 s：底盘安全门几 ms 锁住、恢复后仍锁住
$P --watch 10 --reset chassis --reset-at 3      # 第 3 s 复位底盘板
```

底盘节点从 L3 起有安全门：底盘单板用 EmberProbe 调电机时，要云台板连着、并且放开过安全门（云台 PC 直控时上电后自动放开；底盘板后复位的，要 arm_sequence 再变一次，用上面的注入）。

在 WSL 中调用 Windows 版 OpenOCD 时，用 `--openocd` 指向 `openocd.exe`，并用 `--cwd /mnt/c` 让它在 Windows 路径下运行。

```sh
# 记录一次冷启动：断电后上电，5 Hz 读取 DWT 计数、加热器对象与陀螺采集头部 15 分钟，结束后转储 AXI SRAM
python3 tool/debug/swd_poll.py --openocd <openocd 路径> \
    --region 0xE0001004:1 --region 0x2400490c:40 --region 0x24000788:18 \
    --rate 5 --duration 900 --wait-power-cycle --out heater.log \
    --dump 0x24000000:0x50000:axi_after.bin

# 解析加热器日志（区域顺序：CYCCNT、加热器对象、采集头部）
python3 tool/debug/heater_log_decode.py heater.log --csv heater.csv --json metrics.json

# 在 RAM 快照中查找并解码陀螺采集
python3 tool/debug/imu_capture_decode.py axi_after.bin --base 0x24000000 --find
python3 tool/debug/imu_capture_decode.py axi_after.bin --base 0x24000000 \
    --address 0x24000788 --csv samples.csv --json summary.json
```

上例中的地址属于芯片原固件（见 `docs/ai/decisions/2026-10-26-丢失功能与恢复依据.md`）；`a2cfd16` 的地址可从 `docs/ai/decisions/baseline-a2cfd16/Debug.nm.txt` 查到。

注意：

- 日志第一列是主机单调时间，只表示到达先后（OpenOCD 输出可能成批到达）；精确时间请把 DWT_CYCCNT（`0xE0001004`）作为一个区域一起读取，以它为准。
- OpenOCD 连接时会写调试寄存器（DBGMCU），这些寄存器断电即恢复，不影响 Flash 与应用状态。

## 上板调参与取数：EmberProbe（VS Code 插件）

在线调参、看波形、触发录制、把录制缓冲导出成 CSV 用 EmberProbe（`bakesheep.emberprobe` 0.9.5，
经 SWD、不停核），比本目录的轮询工具更适合这几件事；本目录的工具留着写日志、脚本化与冷启动记录。

**在线调参**（PID 点亮时就能用；参数组的机制见架构 §3.10）：

1. 在侧栏"ELF 全部变量"里点 `g_gimbal` 那一行的 **+**，把整个对象加进查看列表，在**查看列表的卡片里**
   展开到要调的项（如 `parameters_.pending_.pitch.angle.kp`）与 `parameters_.sequence_`，右键加入写入列表
   （为什么不在"ELF 全部变量"里展开或搜索，见下面"限制与注意"）；
2. 波形窗口加 `g_gimbal.report_` 里的 `pitch_rad`、`pitch_target_rad`、`pitch_torque_newton_meter`、
   `pitch_diagnostics.compensation_newton_meter`，采样 100–200 Hz；
3. 改数值，再把 `sequence_` 加 1；`applied_sequence_` 跟上、`rejected_count_` 没涨就是生效了
   （被拒时 `pending_` 会改回当前生效的值）；
4. 调好了要保存：把 `g_param.control.save_request` 加 1，看 `g_param.report_.last_save` 变成 1（已保存）。
   保存的是与 `params.hpp` 不同的字段，存在外部 Flash，复位、断电、重刷固件都还在；
   恢复默认：`g_param.control.reset_request` 加 1。改好的值最终仍要抄回 `params.hpp`。

**录制**（一段 4 s、1 kHz；一条 40 字节）：

1. 写 `g_gimbal.capture_.control_.request = 4000`（要抽样先写 `control_.decimation`）；
2. 等 `g_gimbal.capture_.control_.count` 到 4000；
3. 按 `g_gimbal_capture[0:99]`、`[100:199]`……分片导出到 `build/capture/<段名>/`（一次最多读 4096 字节，
   一片约 100 条；4000 条约 40 片）；
4. `tool/control/identify_axis.py build/capture/<段名> --axis pitch` 辨识。

**电机台架**：`g_bench` 已由底盘能力取代（Decision-20261128-01），用下面的底盘一节；
历史记录见[台架记录](../../docs/ai/decisions/2026-11-26-电机台架/README.md)。

**底盘**（`infantry_chassis_dm_mc02`，`g_chassis`，Decision-20261128-01、Decision-20261204-01；关节 0–3 轮、4–7 舵，左上、左下、右下、右上；下面的成员都先把 `g_chassis` 整个加进查看列表，再在卡片里展开）：

1. 逐关节手动：写 `g_chassis.command_.mode[i]`（0 力矩 / 1 转速 / 2 位置）、`target[i]`、`enable = 1`，
   最后 `g_chassis.command_.sequence += 1`；`report_.applied_sequence` 跟上、`rejected_count` 没涨就是生效。
   停：`enable = 0` 再 `sequence += 1`。手动开着时整车模式让路（`report_.phase` 为 3）。
   手动指令有租期（profile 的 `manual_lease_us`，300 ms）：没有新的 `sequence` 就作废，安全门锁过也作废，
   有关节新掉线或出错、要动的关节（转速、位置模式，或力矩不为 0）反馈无效时同样作废：写给已经掉线的关节当场作废，
   恢复后也不会接着跑；一直没接的关节只要不让它动就不挡。
   作废时板上把 `command_.enable` 清成 0、`report_.manual_revoked_count` 加 1，要重新写 `enable = 1` 再加 sequence。
   在 EmberProbe 里手写只能动 0.3 s，手动转关节用 `chassis_manual_probe.py`（它按时续租）；
2. 整车模式：profile 默认关着（`tunable.vehicle.enabled = 0`）。开：写
   `g_chassis.parameters_.pending_.vehicle.enabled = 1`，再 `parameters_.sequence_ += 1`。指令来自 `command.chassis`
   （遥控或 `board_link_probe.py --inject`）。看 `report_.phase`（0 DISABLED、1 ALIGN、2 RUN）、
   `report_.vehicle.reason`（为什么不出力：1 总开关关着、2 手动、3 没有指令、4 指令超时、5 指令 DISABLED、
   6 安全门、7 关节故障、8 关节不可用、9 使能失败、10 换算失败、11 下发失败）、`stop_reason`、
   `report_.odometry`；
3. 调参：可调的是 `g_chassis.parameters_.pending_` 里的增益、`default_dt_seconds`、`drive`、`vehicle`，
   改完 `parameters_.sequence_ += 1`；关节力矩、转速上限是安全参数，只从 `params.hpp` 来（G4 起不再能在线改）。
   保存与恢复默认同云台（`g_param.control`）；
4. 录制（1 kHz，舵向底盘每条 180 B（含四个轮、四个舵的 f̂），最多 1024 条）：先写 `g_chassis.capture_.control_.decimation`（每几拍一条，0 按 1），
   再写 `capture_.control_.request`（条数）；等 `control_.count` 到 `control_.target`，按 `g_chassis_capture[0:24]`、
   `[25:49]`……分片导出（一次最多 4096 字节，约 27 条）。

底盘的安全门要云台板放开（见上面板间链路一节）。

**限制与注意**：

- 运行中只写对齐的 32 位量（`float` / `std::uint32_t`）；写 `bool`、`uint8_t`、枚举会短暂停核，
  CAN 指令会断、加热 PWM 可能卡在高电平；
- 一个探针同一时刻只能有一个 OpenOCD：用本目录的 `*_probe.py` 或 `tool/flash` 之前，先在 EmberProbe
  里停止采样；反过来也一样；
- 名字有歧义时写成 `infantry_gimbal_dm_mc02.cpp::g_gimbal.parameters_.sequence_` 这种带文件名的形式；
- ELF 必须与板上固件一致（用 EmberProbe 烧录一次，读写结果会标 `match`）；Release 从 2026-11-06 起
  带调试信息（`-Os -g3`），EmberProbe 能展开 `g_gimbal.report_`、`g_gimbal.parameters_`；
- 一次读取最多 4096 字节、大数组按切片读（`LIVE_READ_BUDGET_EXCEEDED` 就是这个限制）；
- 带指针成员的对象（`g_gimbal`、`g_chassis` 等能力对象都是）在侧栏"ELF 全部变量"里展开或搜索成员时，
  0.9.5 按成员声明顺序最多列 200 条（`src/webview/runtime.js` 的 `runtimeSelection`），后面的成员不显示也搜不到：
  `g_chassis` 全展开约 1300 条，只列到 `parameters_.defaults_`；`g_gimbal` 约 344 条，`parameters_`、`capture_`
  排在最后。办法：点对象那一行的 **+** 把整个对象加进查看列表，在查看列表的卡片里展开（不受这个限制），
  再右键加入写入列表（2026-12-06 台架确认）；
- 写入前先在对话里确认变量、旧值、新值；超时的写入算"结果未知"，先读回再决定，不自动重发；
- `.axi_bss` 是 `NOLOAD`、启动时不清零：录制只读自己写过的部分；以后开 D-cache 要用 MPU 把这一段
  设成不缓存，否则调试器读到旧数据。

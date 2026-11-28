# 电机台架：M3508 / GM6020（2026-11-26）

> Decision-20261126-03。先完成 3508 与 6020 的驱动、方向、零点和闭环验证，再划分云台/底盘业务。台架是底盘节点的第一段（`infantry_chassis_dm_mc02`），不影响云台节点 `infantry_gimbal_dm_mc02`。

## 1. 现状

- `device::DjiMotor` 已支持 M3508（C620）与 GM6020 电流模式：型号档案、反馈换算、力矩换算、混接与 ID 冲突检查都在驱动里，宿主测试 `dji_motor` 覆盖（保活、多圈、绝对位置、C610/C620/GM6020 混接、离线、负载计算）。
- 缺的是**应用层闭环**（转速/位置）和**上板台架**：云台节点 `infantry_gimbal_dm_mc02` 的 CAN1 是两台达妙，把台架塞进去会让启动依赖云台电机在线。
- 旧的 `component::AxisController` 是 deg/rpm、原子量、未接入新架构，不能直接复用。

## 2. 台架组成

| 项 | 内容 |
|---|---|
| profile | `infantry_chassis_dm_mc02`（`CAPABILITIES=actuator motor_bench referee`，`DRIVERS=motor_dji`） |
| 能力 | `app/motor_bench`：两轴，力矩 / 转速 / 位置三种模式 |
| 总线 | CAN1：M3508；CAN2：GM6020；各一个 `CanBus` + `DjiMotor`，1 kHz |
| 电机 | M3508 + C620，CAN1，ID 2（反馈 0x202）；GM6020 电流模式，CAN2，ID 2（反馈 0x206） |
| 控制帧 | C620 0x200 第 2 格；GM6020 电流模式 0x1FE 第 2 格 |
| 电源 | 板上 `POWER_24V_0` / `POWER_24V_1` 两路 24 V |
| 任务 | `motor_bench` 1 kHz：两个 `CanBus` 各 `receive` → `MotorBench::step` → 各 `transmit`；另有 `referee` 2 ms（`board::UART_10`，优先级 23），台架不消费它 |

**GM6020 必须先在 Assistant 里设成电流环**（固件 ≥ 1.0.11.2）；选电压模式时 `DjiMotor::init()` 会因为档案没有电流满量程而失败。

## 3. 控制

每个轴：

```text
TORQUE   : 目标 N·m → 总限幅 → 输出
SPEED    : 目标 rad/s → 转速环（rad/s → N·m）→ 总限幅
POSITION : 目标 rad → 角度环（rad → rad/s）→ 转速环（rad/s → N·m）→ 总限幅
```

- `Parameters`：**每轴一组**——转速环、角度环各一组 `kp/ki/kd/integral_limit/output_limit`，加每轴最大力矩、最大转速，以及共用的 `default_dt`（两轴的电机、传动和负载不同）。
- 录制：`MotorBench::Capture`（`axis`/`stride`/`request`/`count`/`target`/`sequence`），缓冲 4096 条放在 `.axi_bss`（AXI SRAM 128 KB，DTCM 放不下）；1 kHz 下 4 s，`stride=10` 时 40 s。
- 默认参数在 `config/profiles/infantry_chassis_dm_mc02/params.hpp`，**每轴一组**：
  - 轴 0（M3508）：转速环 PI 0.5/2.5，积分限 0.3 N·m、输出限 2.46 N·m；位置环 P+D；总限 3.69 N·m；最大转速 30 rad/s。
  - 轴 1（GM6020）：转速环 PI 0.03/0.15，积分限 0.6 N·m、输出限 1.0 N·m；位置环 P+D 8/0.2、输出限 5 rad/s；总限 1.5 N·m。
- 上电默认不使能；`enable=1` 才 `Joint::enable()`。台架没有仲裁/安全门，靠**关节的指令超时 3 ms**：任务停住时驱动按 0 力矩发。
- 非有限目标/非法模式整条指令被拒，立即回不使能，`rejected_count` 加 1。

## 4. EmberProbe 操作

1. 烧 `firmware_infantry_chassis_dm_mc02.elf`（`build/arm-debug-chassis/`），接 CAN1、24 V、调试器。
2. 写指令（都是 32 位量，写完整数再改 `sequence`）：
   - `g_bench.command_.enable = 1`；
   - `g_bench.command_.mode[0] = 1`（0 力矩 / 1 转速 / 2 位置），`g_bench.command_.target[0] = 5.0`（rad/s）；
   - `g_bench.command_.mode[1] = 0`，`g_bench.command_.target[1] = 0.5`（N·m）；
   - 最后 `g_bench.command_.sequence += 1`。
3. 看结果：
   - `g_bench.report_.axes[0].status`（0 DISABLED / 1 ACTIVE / 2 FEEDBACK_INVALID / 3 COMMAND_REJECTED / 4 UNAVAILABLE / 5 OUTPUT_FAILED / 6 LOOP_FAILED）；
   - `position_rad`、`velocity_rad_per_second`、`torque_newton_meter`、`output_newton_meter`、`temperature_celsius`、`feedback_count`；
   - `g_bench.report_.axes[0].enabled/online/feedback_valid`。
4. 调参（每轴一组）：
   - 写 `g_bench.tuning_.parameters.speed[0].kp`（轴 0，M3508）或 `speed[1].kp`（轴 1，GM6020）等，再 `g_bench.tuning_.sequence += 1`；
   - 限幅同理：`maximum_torque_newton_meter[0/1]`、`maximum_speed_rad_per_second[0/1]`；
   - `g_bench.tuning_.applied_sequence` 跟上、`rejected_count` 没涨就是生效；
   - 无效参数（负增益、`output_limit` 超过最大力矩/转速等）整块拒绝，旧参数继续用。
4.1 录制（1 kHz）：
   - 先写 `g_bench.capture_.axis`（0/1，上电复位为 0，录台架轴前必须写 1）、`g_bench.capture_.stride`（1 = 1 kHz），再把 `g_bench.capture_.request` 写成要录的条数；
   - 下一拍开始录，`g_bench.capture_.sequence` 加 1，`count`/`target` 看进度；
   - 样本在 `g_bench_capture[i]`：`time_us`、`mode`、`target`、`position_rad`、`velocity_rad_per_second`、`output_newton_meter`、`feedback_torque_newton_meter`、`temperature_celsius`；
   - 缓冲启动时不清零（NOLOAD），只读 `count` 条以内的。
5. 停：`g_bench.command_.enable = 0` 再 `sequence += 1`；或者断电。

**注意**：EmberProbe 只写对齐的 32 位量（`uint32_t`/`float`）。写 `bool`/`uint8_t`/枚举会短暂停核，CAN 会断、关节会按超时归零。

## 5. 上板检查清单

按顺序做，每步记录：

1. **只收**：不使能，两条总线分别确认 `feedback_count` 在涨、`online=1`、`temperature` 合理、`position` 随手动转动变化；M3508 位置从第一帧起算（不是绝对），GM6020 是绝对位置。
2. **方向**：力矩模式给小目标（0.2 N·m），确认正方向与机械定义一致；不一致改 `JointMechanics::direction`。
3. **转速方向与量级**：转速模式给 ±2 rad/s，确认 `velocity` 跟随、`output` 在限幅内；M3508 的反馈是转子 rpm，驱动按 268:17（15.7647）折算到输出轴。
4. **位置**：位置模式给小角度（0.1 rad），确认不冲过头；需要时加 `kd` 或降 `kp`。
5. **电流/温度**：持续给力矩，看 `temperature` 与电源电流；C620 有温度反馈，C610 没有。
6. **失联**：拔掉 CAN 或停任务，确认 `online=0`、输出 0；重新接上后要重新使能。
7. **GM6020 电流模式**：确认不是电压模式；电压模式下驱动初始化会失败。
8. **总线负载**：组合根已有 `static_assert`（2 台 × 1 kHz ≤ 80%）；上板看 `CanBus` 统计的 `unclaimed`/`tx_result`。

记录写回本文第 6 节。

## 6. 结果（2026-11-27 上板）

**硬件**：M3508 + C620（CAN1，ID 2，反馈 0x202）+ 268:17 减速箱；台架空轴，几乎没有负载。

**驱动/链路**：`rejected_frame_count=0`、`foreign_control_frame_count=0`、`unclaimed=0`；反馈计数稳定增长；烧录后 `firmwareConsistency=match`。

**转速环扫速**（kp 0.5 / ki 2.5 / 积分限 0.3，目标 0.2–20 rad/s，5 ms × 60 点）：

| 目标 rad/s | 均值 | 误差 | std | 相对纹波 |
|---|---|---|---|---|
| 0.2 | 0.241 | +20% | 0.328 | 164% |
| 0.5 | 0.490 / 0.479（两轮） | −2% / −4% | 0.332 / 0.337 | 66% |
| 1.0 | 0.992 | −0.8% | 0.312 | 31% |
| 2.0 | 2.014 | +0.7% | 0.318 | 16% |
| 5.0 | 5.044 | +0.9% | 0.226 | 4.5% |
| 10.0 | 10.004 | +0.04% | 0.190 | 1.9% |
| 20.0 | 19.978 | −0.1% | 0.181 | 0.9% |

对照与其它观测：

- 原参数（kp 1 / ki 0.5 / 限 1.0）在 10 rad/s 均值 10.046、std 0.189，与推荐参数等效；
- kp 1→0.5（ki=0）在 0.5 rad/s 的 std 都是 0.33——**纹波不随外环增益变**；
- 恒定 0.1 / 0.18 N·m 推不动（轮侧静摩擦 >0.18 N·m）；0.3 N·m 下加速到 61.2 rad/s（约 584 rpm，手册空载 587 rpm）。

**结论**：

- 0.5 rad/s 以上均值误差 ≤4%；纹波绝对幅值 0.18–0.33 rad/s、几乎不随转速变，所以相对纹波随速度下降（0.5 时 66%、20 时 0.9%）。
- 残余纹波约 35 Hz、是真实转速（位置差分确认），与 kp/ki 无关；只在出力时出现，空载高速（电流≈0）消失——指向电调电流环/传动，不是速度环能消的。
- 0.2 rad/s 以下由静摩擦支配（爬行/跳变），当前不追求。
- 力矩上限按厂家手册收紧到 2.46 N·m 连续 / 3.69 N·m 短时，见 [手册与力矩上限记录](../2026-11-27-M3508减速箱手册与力矩上限/README.md)。

**GM6020（2026-11-27，CAN2 / ID 2 / 0x206，1 kHz 录制）**：

- 首次按共用参数（kp 0.2）上电，打满 ±2 N·m、速度 ±35 rad/s 的 ~50 Hz 极限环：6020 的转子惯量比 3508 的轮侧反射惯量小约两个量级，同样的 kp 对它是约 100 倍激进；
- 整定值：转速环 **kp 0.03 / ki 0.15 / 积分限 0.6 N·m / 输出限 1.0 N·m**；位置环 **kp 8 / kd 0.2 / 输出限 5 rad/s**；总限 1.5 N·m；
- 扫速（每点 1 kHz × 1 s，统计在固件里算）：

| 目标 rad/s | 均值 | 误差 | std | 范围 |
|---|---|---|---|---|
| 0.5 | 0.547 | +9.5% | 0.309 | 0 – 1.47 |
| 1 | 0.902 | −9.8% | 0.329 | 0.42 – 2.20 |
| 2 | 1.995 | −0.3% | 0.417 | 1.26 – 3.14 |
| 5 | 5.015 | +0.3% | 0.852 | 2.93 – 7.54 |
| 10 | 10.003 | +0.03% | 0.675 | 8.48 – 11.83 |
| 20 | 20.008 | +0.04% | 0.699 | 18.54 – 21.78 |
| −5 | −4.994 | −0.1% | 0.701 | −6.81 – −2.93 |

- 0→5 rad/s 阶跃（1 kHz）：约 11 ms 到 4.82，随后 0.84↔4.82 的 ~30–50 Hz 极限环；纹波来自 1 rpm 速度字量化（0.105 rad/s LSB、估计值会跳 15–20 rpm）与齿槽，P+I 消不掉；
- 位置阶跃（+0.5 rad，500 Hz × 0.3 s）：4.142 → 4.645，单调上升，10–90% 约 0.3 s；0.3 s 窗口内到 4.575，0.5 s 时 4.653（超调 0.008 rad ≈ 1.6%）；0.5 s 误差 0.008 rad，2 s 后 <0.001 rad。速度峰值 3.35 rad/s（kd 0.2 把指令从 4 压到约 3.4），平均约 1.4 rad/s，受速度环纹波影响上升偏慢；
- **决定不加低通**（2026-11-27）：舵向主要用位置环，速度环只做内环；滤波引入的相位滞后收益不抵代价；
- 位置环：kp 2 时 0.04 rad 残差要 3 s 才收敛一半；**kp 8 / kd 0.2** 后 ±0.5 rad 阶跃稳态误差 <0.001 rad、保持力矩 0.01–0.07 N·m；
- 单圈绝对：上电 `position_rad` 就是绝对角；`zero_offset_rad` 标定一次即可，行程 < 一圈时不需要上电回零流程；
- 注意：CAN1 的过滤器是**精确 ID**，6020 插在 CAN1 时反馈全部 unclaimed（`received == unclaimed`），不是 ID 对不对的问题，是总线接错。

**未做**：GM6020 的 1 kHz 阶跃录制（`MotorBench` 没有录制缓冲，5 ms 采样只能看统计量）；装到舵向机构后的复核（惯量/摩擦与台架空轴不同）。

## 7. 下一步

1. 6020（CAN2，ID 2）：速度/位置环已在台架空轴整定（见 §6）；下一步装到舵向机构上复核惯量/摩擦，`zero_offset_rad` 标定一次写进 `GM6020_MECHANICS`，回零/对中留给底盘状态机。
2. 3508 个体抽检：杠杆法测 10 A 点（应 2.46 N·m），见 [手册记录](../2026-11-27-M3508减速箱手册与力矩上限/README.md) §7。
3. ~~加 1 kHz 录制缓冲~~ 已加（2026-11-27，`MotorBench::Capture`，4096 条 / 4 s）；待电机上电后补速度阶跃、位置阶跃的波形。
4. 台架验证通过后，底盘能力直接加在 `infantry_chassis_dm_mc02` 这条节点线上；台架能力保留作以后新电机/新参数的回归台。
5. **台架从 profile 退役（2026-11-28）**：底盘节点 `infantry_chassis_dm_mc02` 改为 4 轮 + 4 舵的电机组（`app/chassis`），`app/motor_bench` 不再进固件；代码与宿主测试保留，作新电机/新参数的回归台。板上的单电机测试改由底盘的逐关节手动模式（`g_chassis.command_`）承担，见 [Decision-20261128-01](../../../decision.md)。

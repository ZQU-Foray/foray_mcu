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
| 电机 | M3508 + C620，CAN1，ID 1（反馈 0x201）；GM6020 电流模式，CAN2，ID 1（反馈 0x205） |
| 控制帧 | C620 0x200 第 1 格；GM6020 电流模式 0x1FE 第 1 格 |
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

- `Parameters`：转速环、角度环各一组 `kp/ki/kd/integral_limit/output_limit`，加最大力矩、最大转速、`default_dt`。
- 默认参数在 `config/profiles/infantry_chassis_dm_mc02/params.hpp`：转速环纯 P（判断方向用），角度环 P + D，最大力矩 2 N·m（低于 GM6020 的 2.223 N·m），最大转速 30 rad/s。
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
4. 调参：
   - 写 `g_bench.tuning_.parameters.speed.kp` 等，再 `g_bench.tuning_.sequence += 1`；
   - `g_bench.tuning_.applied_sequence` 跟上、`rejected_count` 没涨就是生效；
   - 无效参数（负增益、`output_limit` 超过最大力矩/转速等）整块拒绝，旧参数继续用。
5. 停：`g_bench.command_.enable = 0` 再 `sequence += 1`；或者断电。

**注意**：EmberProbe 只写对齐的 32 位量（`uint32_t`/`float`）。写 `bool`/`uint8_t`/枚举会短暂停核，CAN 会断、关节会按超时归零。

## 5. 上板检查清单

按顺序做，每步记录：

1. **只收**：不使能，两条总线分别确认 `feedback_count` 在涨、`online=1`、`temperature` 合理、`position` 随手动转动变化；M3508 位置从第一帧起算（不是绝对），GM6020 是绝对位置。
2. **方向**：力矩模式给小目标（0.2 N·m），确认正方向与机械定义一致；不一致改 `JointMechanics::direction`。
3. **转速方向与量级**：转速模式给 ±2 rad/s，确认 `velocity` 跟随、`output` 在限幅内；M3508 的反馈是转子 rpm，驱动已按 19.2 折算到输出轴。
4. **位置**：位置模式给小角度（0.1 rad），确认不冲过头；需要时加 `kd` 或降 `kp`。
5. **电流/温度**：持续给力矩，看 `temperature` 与电源电流；C620 有温度反馈，C610 没有。
6. **失联**：拔掉 CAN 或停任务，确认 `online=0`、输出 0；重新接上后要重新使能。
7. **GM6020 电流模式**：确认不是电压模式；电压模式下驱动初始化会失败。
8. **总线负载**：组合根已有 `static_assert`（2 台 × 1 kHz ≤ 80%）；上板看 `CanBus` 统计的 `unclaimed`/`tx_result`。

记录写回本文第 6 节。

## 6. 结果

待上板。

## 7. 下一步

1. 3508（CAN1，4 台）：把转速环从纯 P 调成 PI，记录阶跃响应；确定 wheel 半径、减速比和最大轮速。
2. 6020（CAN2，4 台舵机或云台 yaw）：位置环整定；确认最终用途。
3. 台架验证通过后，底盘能力直接加在 `infantry_chassis_dm_mc02` 这条节点线上；台架能力保留作以后新电机/新参数的回归台。

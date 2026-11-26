# 控制快照追加角加速度前馈（2026-11-26）

> Decision-20261126-02。协议正文在 `foray_interfaces`，本仓只记录要应用的文本与落地方式；协议合入前本仓的生成器按本文的字段表编写（规则 11：改协议先改生成器）。

## 1. 背景

[LQR 与 ESO 框架指引](../../../../notes/LQR与ESO框架指引.md) §3.8 的仿真结论：没有角加速度前馈时，跟踪运动目标的误差约为 `αr / k₁`；3 Hz、0.15 rad 的目标 `αr ≈ 53 rad/s²`，误差约 60 mrad（3°+），打小陀螺正好吃这个亏。前馈由上位机的规划器给（方案一），经 RoboLink 的 `CONTROL_SNAPSHOT` 下达。

协议 v0.2（@`5973436`）§4.7 末尾已经写了"需要角加速度前馈时，按 §7.1 在载荷末尾追加 `gimbal_yaw_accel` / `gimbal_pitch_accel`"，§7.1 也规定旧接收方按 Payload Length 截断读取。也就是说**兼容规则已经定好，缺的是正式字段表、载荷长度与高频通道的整帧上限**。

## 2. 协议改动（在 `foray_interfaces` 应用）

### 2.1 §3.1 消息表

原文：

```text
| 0x20 | CONTROL_SNAPSHOT | PC → MCU | LATEST | 48 B（§4.7） | 1 kHz（开发起步值，阶段 3 实测后冻结） |
```

改为：

```text
| 0x20 | CONTROL_SNAPSHOT | PC → MCU | LATEST | 48 B 核心 + 8 B 可选角加速度（§4.7） | 1 kHz（开发起步值，阶段 3 实测后冻结） |
```

### 2.2 §4.7 标题与字段表

标题 `### 4.7 CONTROL_SNAPSHOT（48 B）` 改为 `### 4.7 CONTROL_SNAPSHOT（48 B 核心 + 8 B 可选尾部）`。

在 `46..47 reserved` 一行之后追加：

```text
| 48..51 | gimbal_yaw_accel | yaw 目标角加速度前馈：`gimbal_yaw_rate` 对时间的导数（世界系） | f32 / (rad/s²) | 有限值；0 表示不加前馈 | 载荷 < 56 B 时忽略（按 0）；bit1=0 时忽略 |
| 52..55 | gimbal_pitch_accel | pitch 目标角加速度前馈：`gimbal_pitch_rate` 对时间的导数（世界系） | f32 / (rad/s²) | 同上 | 同上 |
```

字段表下方"云台目标的跟踪方式"一段的**最后一句**替换为：

```text
角加速度前馈作为可选的末尾字段定义（48..55）。接收方按"载荷 ≥ 56 B"判断两个字段是否存在；
49–55 B 的半个尾部视为不存在（两个都按 0），不因此拒收整帧。发送方总是发 56 B。
```

### 2.3 §6 配额与带宽

原文：

```text
| 高频通道整帧上限 | ≤ 72 B（CONTROL_SNAPSHOT 常态帧；STATUS/LATEST 类常态不得超过） |
```

改为：

```text
| 高频通道整帧上限 | ≤ 80 B（CONTROL_SNAPSHOT 带角加速度时整帧 80 B；STATUS/LATEST 类常态不得超过） |
```

常态带宽预算里 `下行 CONTROL_SNAPSHOT 1 kHz × 72 B ≈ 72 KB/s` 改为 `1 kHz × 80 B = 80 KB/s`。80 KB/s 仍低于 §8 的"稳态每方向 ≤ 100 KB/s"，相对实测 690 KB/s 余量约 8.6 倍。

### 2.4 修订记录

文档头"v0.2 修订"列表追加：

```text
> v0.2 修订（2026-11-26）：`CONTROL_SNAPSHOT` 末尾追加 `gimbal_yaw_accel` / `gimbal_pitch_accel`
> （56 B），高频通道整帧上限 72 → 80 B。
```

**主版本不变**（仍 `0x02`）：这是 §7.1 的末尾追加，不是字段语义变更，不需要新的 MsgType。

### 2.5 为什么不用 `reserved`

§7.1 优先原地扩展 `reserved`，但 §4.7 只剩偏移 46 的 2 B，装不下两个 float32；只能末尾追加。

## 3. 线上格式

| 偏移 | 字段 | 类型 | 单位 | 说明 |
|---|---|---|---|---|
| 48..51 | `gimbal_yaw_accel` | f32 | rad/s² | 世界系，向左为正，与 `gimbal_yaw`、`gimbal_yaw_rate` 同向 |
| 52..55 | `gimbal_pitch_accel` | f32 | rad/s² | 世界系，低头为正，与 `gimbal_pitch`、`gimbal_pitch_rate` 同向 |

整帧：14 B 帧头 + 6 B 槽位头 + 56 B 载荷 + 4 B CRC = **80 B**。

## 4. 兼容与缺失语义

| 发送方 → 接收方 | 结果 |
|---|---|
| 旧 PC（48 B）→ 新 MCU | 两个字段按 0；其余照常 |
| 新 PC（56 B）→ 旧 MCU | 旧 MCU 只查 `length ≥ 48`，忽略尾部；其余照常，只是没前馈 |
| 新 PC（56 B）→ 新 MCU | 正常 |
| 尾部只有 49–55 B | 两个字段都按"不存在"（0），不拒收 |

数值：`flags.bit1`（云台使能）置位时必须是有限值，否则拒收整条消息——与现有 4 个云台字段一致；`bit1=0` 时忽略并解成 0。`0` 表示不加前馈。

谁填：上位机的规划器。没有规划加速度时填 0；MCU 不对陀螺做差分。

## 5. 本仓落地

每层一个提交，顺序即依赖顺序：

1. 生成器与标准帧：`tool/robolink/make_golden.py` 的 `control()` 支持可选角加速度，新增 56 B 向量、保留 48 B 向量与 52 B 的半个尾部向量。
2. 编解码：`robolink::ControlSnapshot` 两个字段 + `has_gimbal_acceleration`，编码 56 B、解码 `length ≥ 56` 才读。
3. topic：`topics::pc_link::Control` 两个 float（52 → 60 B，离 `MAX_MESSAGE_SIZE` 64 只剩 4 B）；`pc_link` 原样透传。
4. 仲裁：`topics::command::Gimbal` 两个 float（24 → 32 B）；只有 ABSOLUTE 透传，RATE/HOLD/超时为 0。
5. 云台与控制律：`AxisLoop::Reference::acceleration`（PID 忽略）；`Gimbal` 在被限位钳住、平滑途中清零。
6. 工具：`link_probe.py --sweep` 同时发解析的角加速度（`−A·ω²·sin`），加 `--no-acceleration` 做上板对比。

**本版只做前馈，不改目标外推**：`Arbiter` 仍按 `θ + ω·age` 做一阶外推。二阶外推 `θ + ω·t + ½·α·t²`（50 ms、50 rad/s² 时差 3.6°）单独评估，不夹在本次改动里。

## 6. 验证

- `tool/robolink/make_golden.py --check` 一致；
- 宿主测试全绿，新增用例见 `test/host/`：编解码两种长度、旧快照按 0、半个尾部按 0、NaN 按使能位拒收/忽略；`pc_link` 透传；仲裁只在 ABSOLUTE 透传；云台在钳住/平滑时为 0；`AxisLoop` 非有限 `acceleration` 输出 0、PID 不改变力矩；
- 故意改坏：解码只认 56 B、α 符号反、平滑途中不清零、RATE 也透传，四处都应被抓到。

（实际结果在实现完成后补到本文第 7 节与 `decision.md`。）

## 7. 结果（2026-11-26，`feat/robolink-acceleration`）

- 生成器与标准帧：38 个向量，新增 56 B 与 52 B 各一条；`--check` 一致。
- 编解码：48 / 52 / 56 三种长度都有用例；NaN 按 `flags.bit1` 拒收或忽略。
- topic：`pc_link.control` 60 B、`command.gimbal` 32 B（编译期实测）。
- 仲裁：ABSOLUTE 透传、RATE/HOLD/超时为 0；外推仍是一阶。
- 云台：钳住、平滑途中为 0，到位后与指令一致；`Report` 可观测。
- 工具：`--sweep` 发解析的角加速度，`--no-acceleration` 关闭。
- `ctest --preset host-tests` 106/106。四处故意改坏都被抓到：解码只认 56 B；编码把 yaw 角加速度符号弄反；平滑途中不清零；仲裁在 RATE 也漏角加速度。

## 8. 待办（本仓之外）

- `foray_interfaces`：应用 §2 的协议改动，合入后更新本仓 `tool/robolink/README.md`、`make_golden.py` 头注释与 `docs/ai/guide/上位机接入现状.md` 里引用的提交号。
- `foray_platform`：`ControlSnapshot` 与编码器支持 56 B（PC 端现在要求正好 48 B，`pc_crosscheck` 已经把它记为差异）；改完重跑 `pc_crosscheck`、`pc_session_check`。
- 上板：`link_probe.py --sweep 0.15,F`（F = 1、3、5 Hz）各录"带 α / `--no-acceleration`"两段，对比跟踪误差，写进 `docs/records/`。

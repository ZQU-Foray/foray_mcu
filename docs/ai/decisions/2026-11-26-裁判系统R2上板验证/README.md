# 裁判系统 R2 上板验证（2026-11-26，模拟裁判系统）

> 2026-11-26 收敛：验证时的固件 profile 是 `referee_dm_mc02`，现并入 `infantry_chassis_dm_mc02`（Decision-20261126-04）；下表的固件名与 SHA 是当时的值，合并台架后需重新烧录复测。

> 目的：没有电源管理模块时，用烧录器自带的串口把标准帧灌进板子的 USART10，验证 R2 的接收链路、去重、
> 拒收与判活。对应 Decision-20261126-01、plan.md 的 R2。
> 结论：**接收链路在板子上工作正常**；接真实裁判系统后还要再看一次实际帧率与丢包（见文末）。

## 环境

| 项 | 值 |
|---|---|
| 板卡 | DM-MC02（STM32H723），Cortex-M7，UID `002C00383233510F31333635` |
| 固件 | `referee_dm_mc02` Release（现并入 `infantry_chassis_dm_mc02`），`build/arm-release-referee/firmware_referee_dm_mc02.elf`，SHA-256 `31c6527734f4350c3d8f6a696459e8a966f1f965149d2c5cd1272c5d92b6c962` |
| 烧录 | EmberProbe，CMSIS-DAP（`Vllink.Basic2.72000F4A76`）→ `stm32h7x.cfg`，程序 + 校验通过，复位运行 |
| 串口链路 | 烧录器自带串口（`/dev/ttyACM0`，DAPLink `if03`）→ 板子 USART10（PE2/PE3），8N1、115200 |
| 发送端 | `tool/referee/replay.py`，读 `test/data/referee/golden_v1_0_0.txt`（39 条标准帧，独立生成） |
| 观测 | EmberProbe 读 `g_referee.report_` 与 `g_referee.snapshot_`（工作区 ELF 切成同一份固件，一致性 `match`） |

## 过程与结果

### 1. 单帧：帧层、CRC、解码

```bash
python3 tool/referee/replay.py --port /dev/ttyACM0 --name game_status --rate 2
```

- `frames` 0 → 1，`received_bytes` 0 → 20，`rejected` 0，`unknown_commands` 0；
- `snapshot_.game_status`：`game_type` 1、`game_progress` 4、`stage_remain_time_s` 200、`sync_timestamp_s` 1764200000，
  与生成器的输入一致。

### 2. 全部标准帧 × 10 遍（20 Hz，12,000 B）

```bash
python3 tool/referee/replay.py --port /dev/ttyACM0 --rate 20 --repeat 10
```

| 计数 | 值 | 说明 |
|---|---|---|
| `frames` | **331** | 10 × 33 帧 + 之前的 1 帧；`noise_then_status` 的 3 个噪声字节被跳过 |
| `received_bytes` | **12,020** | 12,000 + 20，一个字节不差 |
| `rejected` | **0** | CRC8、CRC16、长度都没有误判 |
| `unknown_commands` | **0** | |
| `decode_failures` | **0** | 20 条接收解码全部成功 |
| `discarded_bytes` | **30** | 正好是 10 遍 × 3 个噪声字节 |
| `overflow_bytes` | **0** | 2 ms 轮询下队列没有溢出 |
| `duplicate_map_commands` | **9** | 0x0303 内容相同，10 遍只接受 1 次 |
| `duplicate_hits` | **9** | 0x0206 命中序号相同，10 遍只接受 1 次 |
| `snapshot_.hit_count` / `shoot_count` | **1** / **10** | 命中按序号去重、射击每次都计数 |
| `snapshot_.map_sequence` | **1** | |
| `snapshot_.robot_id` | **3** | 从 0x0201 学到；`robot_status`、`power_heat` 各字段与生成器一致 |

### 3. 坏帧：只计数、不进快照

```bash
python3 tool/referee/replay.py --port /dev/ttyACM0 --rate 5 \
  --name crc8_bad --name crc16_bad --name length_mismatch --name unknown_command
```

- `rejected` 0 → **3**（CRC8、CRC16、长度各 1），`unknown_commands` 0 → **1**；
- `frames` 保持 331 不变（坏帧不当作有效帧），`received_bytes` 到 12,094（+74）；
- `connected` 仍为 0：坏帧不算链路活着。

### 4. 判活：500 ms 超时与恢复

以 1 Hz 发 `game_status`（`--rate 1 --repeat 20`），按 200 ms 采样 `connected`：

```text
connected: 0 1 1 1 0 0 1 1 1 0 0 1
frames:   341 342 342 342 342 342 343 343 343 343 343 344
```

每收到一帧后 `connected` 拉高约 0.6 s，随后掉回 0——与 `link_timeout_us = 500 ms` 一致；下一帧又恢复 1。
停止发送 1.2 s 后读：`connected = 0`，`frames = 351` 不再增长，`published_topics` 仍按 1 Hz 增长（链路 topic）。

## 备注

- 这个 profile 只有 `actuator + imu + pc_link + referee`，没有云台/遥控/仲裁；验证时车不要动。
- 烧录器串口的 TX 接的是 USART10 的 RX（PE2/PE3），即设计文档 §6 的 K1 在本板上成立；K2 的电平与共地随这次
  连接一并验证（3.3 V TTL、共地）。
- `replay.py` 用 20 Hz 时的接收速率远低于 115200 的实际带宽，队列与解析器没有压力；真实裁判系统的
  1 kB/s、0x0303 5 连发要等接上电源管理模块再测。

# tool/referee：裁判系统标准帧与回放

裁判系统串口协议 V1.0.0（2027，官方 2026-10-29 发布）在本仓只有一处编解码：`src/driver/protocol/referee`。字段表在
[docs/ai/decisions/2026-11-26-裁判系统接入/协议摘录.md](../../docs/ai/decisions/2026-11-26-裁判系统接入/协议摘录.md)，
防止两端漂移靠两份独立的实现对同一批标准帧（Decision-20261126-01）：

| 文件 | 作用 |
|---|---|
| `make_golden.py` | 只照协议原文的帧格式与长度表，用逐位 CRC（不读本仓的 C++）生成标准帧 `test/data/referee/golden_v1_0_0.txt` |
| `replay.py` | 把标准帧经 USB-TTL 灌进板子：没有电源管理模块时也能验证接收链路，`--name` 可只发某几条（含故意发坏帧） |

MCU 端的宿主测试 `referee_frame`、`referee_messages`、`referee_receive` 等逐字节对照标准帧。

## 改协议

1. 先改 [协议摘录](../../docs/ai/decisions/2026-11-26-裁判系统接入/协议摘录.md) 与 `make_golden.py`（照新的协议文本），重新生成：

   ```bash
   tool/referee/make_golden.py            # 写 test/data/referee/golden_v1_0_0.txt
   tool/referee/make_golden.py --check    # 只核对文件与脚本一致
   ```

2. 再改 `src/driver/protocol/referee` 与 `app/referee`，直到宿主测试通过。

## 上板（没有裁判系统时）

板子烧 `infantry_chassis_dm_mc02` 固件（`-DPROFILE=infantry_chassis_dm_mc02`），USB-TTL 接板子的裁判系统串口：
适配器 **TX → 板子 RX**、**GND ↔ GND**，8N1、115200。先确认板子上是哪一个 USART（见设计文档 §6 的 K1）。

```bash
tool/referee/replay.py --port /dev/ttyUSB0                     # 全部 ok 帧，10 Hz
tool/referee/replay.py --port /dev/ttyUSB0 --rate 50 --repeat 10
tool/referee/replay.py --port /dev/ttyUSB0 --name game_status --name robot_status
tool/referee/replay.py --port /dev/ttyUSB0 --name crc8_bad     # 故意发一条坏帧
```

板子上用 EmberProbe 读 `g_referee.report()`（帧数、拒收、未知命令）与 `g_referee.snapshot()`；接上真的电源管理模块后，
每秒应有约 1 kB、40–50 帧，稳定后 `rejected` 不再增长。裁判系统离线时 0x0301 也发不出去，不能靠选手端 HUD 提示。

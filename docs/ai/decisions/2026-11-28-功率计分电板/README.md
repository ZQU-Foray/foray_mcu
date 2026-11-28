# 电流计分电板接入（2026-11-28）

## 协议

- 串口：115200 8N1，100 帧/s；帧间无分隔符，靠 `AA 55` 与 CRC 重同步。
- 帧：`AA 55 | flags | count | count × (状态 + 1~3 个 int32 小端) | CRC-8`。
- `flags`：bit0 电压（mV）、bit1 电流（µA）、bit2 功率（mW）；每路字段按 bit 从小到大排列。
- 每路字节 = `1 + 4 × flags 置位数`；整帧 = `4 + count × 每路字节 + 1`，不要写死 45/77/109。
- 状态 0 正常、非 0 失败（数据填 `0x7FFFFFFF` 哨兵），先看状态再用值。
- CRC-8：poly `0x07`、初值 0、MSB first、xorout 0，校验范围是整帧除最后一字节。

## 实抓（2026-11-28）

- 接线：USART1（PA9/PA10），一个 M3508 + C620（CAN ID 2）接在分电板 M3。
- 板子实际配置：`flags=0x04`、`count=4`、整帧 25 B；2048 B = 81 帧 + 23 B 残帧，CRC 0 错、状态全 0。
- M1/M2/M4 噪声底 0–11 mW；M3 约 **1.22 W**（C620 待机）。
- 原始字节：[test/data/power_meter/capture_2026-11-28.hex](../../../test/data/power_meter/capture_2026-11-28.hex)。

## 接入

- `src/driver/protocol/power_meter`：帧层 + 解码（支持任意 flags 组合与 count 1–8），复用 `utils_crc` 的 `crc8_calc`。
- `app/power_meter`：USART1 轮询（2 ms 任务），发布 `topics::power::measurement`（4 个轮、有效位、总功率、flags、时间戳）。
- 通道 → 轮的映射在 profile 的 `PowerMeter::Parameters::channel_of_wheel`（`0xFF` = 未接）；现在按 M1–M4 顺序占位，按实际接线改参数即可，不动代码。
- 后续：让分电板发 `flags=0x07`（V+I+P，count=4 时 57 B/帧，约 5.7 kB/s），用于 `P=V×I` 与诊断；功率控制策略（总量 → 力矩上限）另做，`Chassis::Limit` 已就绪。

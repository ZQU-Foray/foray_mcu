#!/usr/bin/env python3
"""裁判系统串口协议 V1.0.0 的标准帧（黄金向量）生成器。

只照官方协议原文的表写，不读本仓的 C++ 实现：

- 帧头 CRC-8/MAXIM：生成多项式 x^8+x^5+x^4+1（0x31 反射成 0x8C），init 0xFF，xorout 0；
- 帧尾 CRC-16/MCRF4XX：poly 0x8408（0x1021 反射），init 0xFFFF，xorout 0，低字节在前；
- 整数字段小端，浮点按 IEEE-754 小端。

宿主测试（test/host/unit/referee）逐字节对照本脚本的输出，两份独立实现对同一份
协议文本互相校验；`--check` 只核对文件与脚本输出是否一致。

输出 test/data/referee/golden_v1_0_0.txt，每行 `<名称> <期望> <十六进制字节>`：
期望为 ok（能定界出一帧），或帧被拒的计数：crc8、crc16、length、unknown。
`#` 开头的行是注释。

用法：
    tool/referee/make_golden.py            # 重新生成
    tool/referee/make_golden.py --check    # 只核对文件与脚本输出一致
"""

from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path

OUTPUT = (
    Path(__file__).resolve().parents[2]
    / "test"
    / "data"
    / "referee"
    / "golden_v1_0_0.txt"
)

START_BYTE = 0xA5
CRC8_INITIAL = 0xFF
CRC16_INITIAL = 0xFFFF


def crc8_maxim(data: bytes, initial: int = CRC8_INITIAL) -> int:
    """CRC-8/MAXIM：反射多项式 0x8C，逐位右移。"""
    crc = initial
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8C if crc & 1 else crc >> 1
    return crc


def crc16_mcrf4xx(data: bytes, initial: int = CRC16_INITIAL) -> int:
    """CRC-16/MCRF4XX：反射多项式 0x8408，逐位右移。"""
    crc = initial
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def build_frame(command: int, data: bytes, sequence: int) -> bytes:
    """帧头（SOF、data_length、seq、CRC8）+ 命令码 + 数据段 + CRC16。"""
    header = (
        bytes([START_BYTE]) + struct.pack("<H", len(data)) + bytes([sequence & 0xFF])
    )
    header += bytes([crc8_maxim(header)])
    frame = header + struct.pack("<H", command) + data
    return frame + struct.pack("<H", crc16_mcrf4xx(frame))


def u16(value: int) -> bytes:
    return struct.pack("<H", value & 0xFFFF)


def i16(value: int) -> bytes:
    return struct.pack("<h", value)


def u32(value: int) -> bytes:
    return struct.pack("<I", value & 0xFFFFFFFF)


def u64(value: int) -> bytes:
    return struct.pack("<Q", value & 0xFFFFFFFFFFFFFFFF)


def f32(value: float) -> bytes:
    return struct.pack("<f", value)


def pattern(length: int, step: int = 1) -> bytes:
    """0、step、2*step……按字节回绕的填充，用来核对长度与不改动的字节。"""
    return bytes((index * step) & 0xFF for index in range(length))


# 各命令的数据段。字段值与 C++ 宿主测试里的期望值一一对应（测试按名字取标准帧）。
GAME_STATUS = bytes([0x41]) + u16(200) + u64(1764200000)
GAME_RESULT = bytes([2])
TEAM_HEALTH = (
    u16(1500)
    + u16(0)
    + u16(1200)
    + u16(1100)
    + i16(-30)
    + u16(800)
    + u16(900)
    + u16(1000)
    + u16(850)
    + u16(700)
    + u16(45)
    + u16(30)
)
FIELD_EVENT = u32(0x12345678) + u32(0x0ABCDEF0)
REFEREE_WARNING = bytes([2, 3, 1])
DART_INFO = bytes([120]) + u16(0x0123)
ROBOT_STATUS = (
    bytes([3, 2])
    + u16(400)
    + u16(500)
    + u16(40)
    + u16(200)
    + u16(80)
    + f32(30.0)
    + bytes([0x07])
)
POWER_HEAT = u16(0) + u16(0) + f32(0.0) + u16(60) + u16(120) + u16(7)
ROBOT_POSITION = f32(1.5) + f32(-2.25) + f32(90.0)
ROBOT_BUFF = bytes([10]) + u16(20) + bytes([50, 30]) + u16(15)
HURT = bytes([0x03]) + u16(77) + i16(-12) + i16(34)
SHOOT = bytes([1, 1, 20]) + f32(25.0)
PROJECTILE_ALLOWANCE = u16(200) + u16(0) + u16(150) + u16(50)
RFID = u32(0x0000000D) + u16(0x0001)
DART_CLIENT = bytes([1, 0]) + u16(10) + u16(20)
GROUND_ROBOTS = (
    f32(1.0)
    + f32(2.0)
    + f32(0.0)
    + f32(0.0)
    + f32(3.0)
    + f32(4.0)
    + f32(5.0)
    + f32(6.0)
    + f32(0.0)
    + f32(0.0)
)
RADAR_MARK = u16(0x0A0A)
SENTRY_INFO = u32(0x12345678) + u16(0x0ABC) + u64(0x1122334455667788)
RADAR_INFO = bytes([0x2D, 0x0B]) + u16(100) + u16(200) + u16(300)
INTERACTION = u16(0x0101) + u16(3) + u16(0x0103) + pattern(15)
MAP_COMMAND = f32(1.25) + f32(-3.5) + bytes([0x0B, 103]) + u16(0x0103)
MAP_ROBOTS = pattern(48)
MAP_PATH = pattern(105)
CUSTOM_MESSAGE = u16(3) + u16(0x0103) + pattern(30)
CUSTOM_DATA = pattern(300)
CUSTOM_CONTROL = pattern(60, step=3)
RADAR_POSITION = pattern(24)
RADAR_HEALTH = pattern(12)
RADAR_AMMO = pattern(10)
RADAR_STATUS = pattern(12)
RADAR_BUFFS = pattern(47)
RADAR_KEY = b"ABCDEF"


def main() -> int:
    vectors: list[tuple[str, str, bytes]] = []
    sequence = 0

    def add(name: str, expect: str, command: int, data: bytes) -> None:
        nonlocal sequence
        vectors.append((name, expect, build_frame(command, data, sequence)))
        sequence += 1

    # 能定界的一帧：每条命令一条，值见上
    add("game_status", "ok", 0x0001, GAME_STATUS)
    add("game_result", "ok", 0x0002, GAME_RESULT)
    add("team_health", "ok", 0x0003, TEAM_HEALTH)
    add("field_event", "ok", 0x0101, FIELD_EVENT)
    add("referee_warning", "ok", 0x0104, REFEREE_WARNING)
    add("dart_info", "ok", 0x0105, DART_INFO)
    add("robot_status", "ok", 0x0201, ROBOT_STATUS)
    add("power_heat", "ok", 0x0202, POWER_HEAT)
    add("robot_position", "ok", 0x0203, ROBOT_POSITION)
    add("robot_buff", "ok", 0x0204, ROBOT_BUFF)
    add("hurt", "ok", 0x0206, HURT)
    add("shoot", "ok", 0x0207, SHOOT)
    add("projectile_allowance", "ok", 0x0208, PROJECTILE_ALLOWANCE)
    add("rfid", "ok", 0x0209, RFID)
    add("dart_client", "ok", 0x020A, DART_CLIENT)
    add("ground_robots", "ok", 0x020B, GROUND_ROBOTS)
    add("radar_mark", "ok", 0x020C, RADAR_MARK)
    add("sentry_info", "ok", 0x020D, SENTRY_INFO)
    add("radar_info", "ok", 0x020E, RADAR_INFO)
    add("interaction", "ok", 0x0301, INTERACTION)
    add("map_command", "ok", 0x0303, MAP_COMMAND)
    add("map_robots", "ok", 0x0305, MAP_ROBOTS)
    add("map_path", "ok", 0x0307, MAP_PATH)
    add("custom_message", "ok", 0x0308, CUSTOM_MESSAGE)
    add("custom_data", "ok", 0x0310, CUSTOM_DATA)
    add("custom_control", "ok", 0x0311, CUSTOM_CONTROL)
    add("radar_position", "ok", 0x0A01, RADAR_POSITION)
    add("radar_health", "ok", 0x0A02, RADAR_HEALTH)
    add("radar_ammo", "ok", 0x0A03, RADAR_AMMO)
    add("radar_status", "ok", 0x0A04, RADAR_STATUS)
    add("radar_buffs", "ok", 0x0A05, RADAR_BUFFS)
    add("radar_key", "ok", 0x0A06, RADAR_KEY)

    # 噪声在前：丢掉 3 字节后仍能找到 SOF
    vectors.append(
        (
            "noise_then_status",
            "ok",
            bytes([0x00, 0x11, 0x22]) + build_frame(0x0001, GAME_STATUS, sequence),
        )
    )

    # 帧头 CRC8 错：翻转第 4 字节
    bad_crc8 = bytearray(build_frame(0x0001, GAME_STATUS, sequence))
    bad_crc8[4] ^= 0xFF
    vectors.append(("crc8_bad", "crc8", bytes(bad_crc8)))

    # 帧尾 CRC16 错：翻转最后一个字节
    bad_crc16 = bytearray(build_frame(0x0001, GAME_STATUS, sequence))
    bad_crc16[-1] ^= 0xFF
    vectors.append(("crc16_bad", "crc16", bytes(bad_crc16)))

    # 命令长度不符：0x0001 应该是 11 字节
    vectors.append(
        (
            "length_mismatch",
            "length",
            build_frame(0x0001, GAME_STATUS + b"\x00", sequence),
        )
    )

    # 数据段超过 300 字节：帧层在帧头就拒绝（只给 5 字节帧头，完整帧超过解析缓冲）
    oversize_header = bytes([START_BYTE]) + struct.pack("<H", 301) + bytes([0])
    oversize_header += bytes([crc8_maxim(oversize_header)])
    vectors.append(("oversize_header", "length", oversize_header))

    # CRC 正确但命令不在表里
    vectors.append(
        (
            "unknown_command",
            "unknown",
            build_frame(0x7777, b"\x01\x02\x03\x04", sequence),
        )
    )

    # 第一个字节不是 SOF：长度与 CRC 都对，整帧仍要被逐字节丢掉
    no_start = bytearray(build_frame(0x0001, GAME_STATUS, sequence))
    no_start[0] = 0x00
    no_start[4] = crc8_maxim(bytes(no_start[0:4]))
    no_start = no_start[:-2]
    no_start += struct.pack("<H", crc16_mcrf4xx(bytes(no_start)))
    vectors.append(("no_start_byte", "discarded", bytes(no_start)))

    lines = [
        "# 裁判系统串口协议 V1.0.0 的标准帧：由 tool/referee/make_golden.py 生成，不要手改。",
        "# 每行：<名称> <期望> <十六进制字节>；期望为 ok 或 crc8/crc16/length/unknown。",
    ]
    for name, expect, frame in vectors:
        lines.append(f"{name} {expect} {frame.hex()}")
    content = "\n".join(lines) + "\n"

    if arguments.check:
        if not OUTPUT.exists():
            print(f"缺少 {OUTPUT}", file=sys.stderr)
            return 1
        if OUTPUT.read_text(encoding="utf-8") != content:
            print(f"{OUTPUT} 与生成器不一致，重新运行 make_golden.py", file=sys.stderr)
            return 1
        print(f"{OUTPUT} 一致（{len(vectors)} 条）")
        return 0

    OUTPUT.parent.mkdir(parents=True, exist_ok=True)
    OUTPUT.write_text(content, encoding="utf-8")
    print(f"写入 {OUTPUT}（{len(vectors)} 条）")
    return 0


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="只核对文件与生成器一致")
    arguments = parser.parse_args()
    raise SystemExit(main())

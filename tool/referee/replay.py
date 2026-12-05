#!/usr/bin/env python3
"""把标准帧经串口灌进板子：没有裁判系统（电源管理模块）时也能验证接收链路。

读 test/data/referee/golden_v1_0_0.txt（由 tool/referee/make_golden.py 生成），
按 `--rate` 逐帧写到串口。板子上跑 infantry_chassis_dm_mc02 profile 时，用 EmberProbe 看
`g_referee.report()` 的帧数、拒收与 `snapshot_`，或用 `--name` 只发几条来定位问题。

用法：
    tool/referee/replay.py --port /dev/ttyUSB0                     # 115200，全部 ok 帧，10 Hz
    tool/referee/replay.py --port /dev/ttyUSB0 --rate 50 --repeat 10
    tool/referee/replay.py --port /dev/ttyUSB0 --name game_status --name robot_status
    tool/referee/replay.py --port /dev/ttyUSB0 --name crc8_bad     # 故意发坏帧

接线：USB-TTL 的 TX 接板子的裁判系统串口 RX、GND 接 GND；板子按 8N1、115200 收。
没有 pyserial 也能用（termios）；串口读写权限不足时见 tool/robolink/link_probe.py 的说明。
"""

from __future__ import annotations

import argparse
import os
import sys
import termios
import time
import tty
from pathlib import Path

GOLDEN = (
    Path(__file__).resolve().parents[2]
    / "test"
    / "data"
    / "referee"
    / "golden_v1_0_0.txt"
)


def load_vectors() -> dict[str, tuple[str, bytes]]:
    vectors: dict[str, tuple[str, bytes]] = {}
    for line in GOLDEN.read_text(encoding="utf-8").splitlines():
        if not line or line.startswith("#"):
            continue
        name, expect, hex_bytes = line.split()
        vectors[name] = (expect, bytes.fromhex(hex_bytes))
    return vectors


def open_port(path: str, baud: int) -> int:
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY)
    tty.setraw(fd)  # cooked tty 会改写二进制字节
    attributes = termios.tcgetattr(fd)
    speed = getattr(termios, f"B{baud}", None)
    if speed is None:
        raise SystemExit(f"不支持 {baud} 波特率")
    attributes[4] = speed
    attributes[5] = speed
    attributes[6][termios.VMIN] = 0
    attributes[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attributes)
    return fd


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", required=True, help="串口设备，如 /dev/ttyUSB0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--rate", type=float, default=10.0, help="每秒帧数（默认 10）")
    parser.add_argument("--repeat", type=int, default=1, help="把选中的帧重复几遍")
    parser.add_argument(
        "--name", action="append", default=[], help="只发这些标准帧，可重复"
    )
    arguments = parser.parse_args()

    vectors = load_vectors()
    if arguments.name:
        missing = [name for name in arguments.name if name not in vectors]
        if missing:
            print(f"标准帧里没有：{', '.join(missing)}", file=sys.stderr)
            return 1
        selected = [(name, vectors[name]) for name in arguments.name]
    else:
        selected = [
            (name, vector) for name, vector in vectors.items() if vector[0] == "ok"
        ]

    fd = open_port(arguments.port, arguments.baud)
    period = 1.0 / arguments.rate if arguments.rate > 0 else 0.0
    written = 0
    try:
        for _ in range(max(arguments.repeat, 1)):
            for name, (expect, frame) in selected:
                os.write(fd, frame)
                written += len(frame)
                print(f"{name:24s} {expect:5s} {len(frame):3d} B")
                if period:
                    time.sleep(period)
    finally:
        os.close(fd)
    print(f"共发送 {written} 字节")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

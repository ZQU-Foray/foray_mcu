#!/usr/bin/env python3
"""板间链路协议 v1 的标准帧（黄金向量）生成器。

只照《L2 板间协议说明》§2–§4 与附录 A 的字节表写，不读本仓的 C++ 实现：

- 帧头 `5A A5`、版本、类型、长度、u16 序号（小端）、载荷；
- CRC-16/MCRF4XX：poly 0x8408（0x1021 反射），init 0xFFFF，xorout 0，覆盖第 0 到 6+N 字节，低字节在前；
- 整数字段小端，浮点是 IEEE-754 binary32 小端（`struct.pack("<f", …)`）。

宿主测试（test/host/unit/board_link）逐字节对照本脚本的输出，两份独立实现对同一份
协议文本互相校验；`--check` 只核对文件与脚本输出是否一致。

输出 test/data/board_link/golden_v1.txt，每行 `<名称> <期望> <十六进制字节>`：
期望为 ok（帧层定界出一帧），或帧层拒收的计数 crc、length。
`#` 开头的行是注释。

用法：
    tool/board_link/make_golden.py            # 重新生成
    tool/board_link/make_golden.py --check    # 只核对文件与脚本输出一致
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
    / "board_link"
    / "golden_v1.txt"
)

MAGIC = b"\x5a\xa5"
TYPE_COMMAND = 0x01
TYPE_STATE = 0x02
HEADER_SIZE = 7
MAX_PAYLOAD_SIZE = 48


def crc16_mcrf4xx(data: bytes, initial: int = 0xFFFF) -> int:
    """CRC-16/MCRF4XX：反射多项式 0x8408，逐位右移。"""
    crc = initial
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc & 0xFFFF


def build_frame(version: int, frame_type: int, sequence: int, payload: bytes) -> bytes:
    """帧头（5A A5、版本、类型、长度、序号）+ 载荷 + CRC16（低字节在前）。

    长度字节就是载荷长度：越界向量故意给 49 字节的载荷，帧层要在长度字节就拒绝。
    """
    assert len(payload) <= 0xFF
    header = MAGIC + bytes([version & 0xFF, frame_type & 0xFF, len(payload)])
    header += struct.pack("<H", sequence & 0xFFFF)
    frame = header + payload
    return frame + struct.pack("<H", crc16_mcrf4xx(frame))


def pattern(length: int, step: int = 1, start: int = 0) -> bytes:
    """start、start + step……按字节回绕的填充。"""
    return bytes((start + index * step) & 0xFF for index in range(length))


def main() -> int:
    vectors: list[tuple[str, str, bytes]] = []

    def add(name: str, expect: str, frame: bytes) -> None:
        vectors.append((name, expect, frame))

    # 帧：类型与载荷任意，测帧层
    add("frame_empty", "ok", build_frame(1, TYPE_COMMAND, 0, b""))
    add(
        "frame_max", "ok", build_frame(1, TYPE_STATE, 0x1234, pattern(MAX_PAYLOAD_SIZE))
    )
    add(
        "frame_fake_magic",
        "ok",
        build_frame(
            1, TYPE_COMMAND, 7, bytes([0x5A, 0xA5, 0x01, 0x01, 0x30, 0x00, 0x00])
        ),
    )

    # 长度 49 超过上限：CRC 按实际字节算对，帧层仍要在长度字节就拒绝
    add(
        "frame_too_long",
        "length",
        build_frame(1, TYPE_COMMAND, 1, pattern(MAX_PAYLOAD_SIZE + 1)),
    )

    # 最后 1 字节错、载荷第 10 字节错：CRC 都不过
    bad_crc = bytearray(build_frame(1, TYPE_STATE, 0x1234, pattern(MAX_PAYLOAD_SIZE)))
    bad_crc[-1] ^= 0xFF
    add("frame_bad_crc", "crc", bytes(bad_crc))
    bad_payload = bytearray(
        build_frame(1, TYPE_STATE, 0x1234, pattern(MAX_PAYLOAD_SIZE))
    )
    bad_payload[HEADER_SIZE + 10] ^= 0x01
    add("frame_bad_payload", "crc", bytes(bad_payload))

    lines = [
        "# 板间链路协议 v1 的标准帧：由 tool/board_link/make_golden.py 生成，不要手改。",
        "# 每行：<名称> <期望> <十六进制字节>；期望为 ok，或帧层拒收的 crc、length。",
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

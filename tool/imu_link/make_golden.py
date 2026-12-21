#!/usr/bin/env python3
"""按《外挂陀螺仪链路协议说明》§2–§4 独立生成 v1 标准帧。"""

import argparse
import math
import struct
from pathlib import Path

OUTPUT = Path(__file__).resolve().parents[2] / "test/data/imu_link/golden_v1.txt"


def frame(payload, kind=0x10, version=1):
    data = struct.pack("<2sBBBH", b"\x5a\xa5", version, kind, len(payload), 1) + payload
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0x8408 if crc & 1 else 0)
    return data + struct.pack("<H", crc)


def attitude(index=1, q=(1, 0, 0, 0), gyro=(0, 0, 0), age=200, flags=0x0E):
    return struct.pack("<I4f3fHH", index, *q, *gyro, age, flags)


def status(
    temperatures=(45, 45, 45),
    setpoint=45,
    duty=0.3,
    bias=(0.001, -0.002, 0.0005),
    flags=0x0E,
    errors=0,
):
    return struct.pack(
        "<IHH3fff3fHH",
        1000,
        0x0100,
        1000,
        *temperatures,
        setpoint,
        duty,
        *bias,
        flags,
        errors,
    )


def vectors():
    default = frame(attitude())
    yield "frame_attitude", "ok", default
    damaged = bytearray(default)
    damaged[-2] ^= 0xFF
    yield "frame_bad_crc", "crc", damaged
    yield "frame_too_long", "length", frame(bytes(49))

    for name, expected, payload in [
        ("default", "ok", attitude()),
        (
            "typical",
            "ok",
            attitude(123456, (0.9238795, 0, 0.3826834, 0), (0.5, -1.25, 3), 350),
        ),
        ("index_wrap", "ok", attitude(index=0xFFFFFFFF)),
        ("settling", "ok", attitude(flags=0x0D)),
        ("single_imu", "ok", attitude(flags=0x26)),
        ("init", "ok", attitude(flags=0)),
        ("fault", "ok", attitude(flags=0x33)),
        ("reserved_bits", "ok", attitude(flags=0x800E)),
        ("rate_edge", "ok", attitude(gyro=(40, 0, 0))),
        ("norm_edge", "ok", attitude(q=(1.0099, 0, 0, 0))),
        ("nan_quaternion", "not_finite", attitude(q=(math.nan, 0, 0, 0))),
        ("inf_rate", "not_finite", attitude(gyro=(0, 0, math.inf))),
        ("norm_low", "out_of_range", attitude(q=(0.98, 0, 0, 0))),
        ("rate_over", "out_of_range", attitude(gyro=(0, -40.01, 0))),
        ("ready_none_used", "inconsistent", attitude(flags=2)),
        ("used_but_fault", "inconsistent", attitude(flags=0x1E)),
        ("icm_fault", "inconsistent", attitude(flags=0x29)),
        # 同时超范围又不一致：范围检查在一致性之前
        (
            "range_before_consistency",
            "out_of_range",
            attitude(q=(0.98, 0, 0, 0), flags=2),
        ),
        ("short", "wrong_length", attitude()[:-1]),
    ]:
        yield f"attitude_{name}", expected, frame(payload)
    yield "attitude_version_2", "version", frame(attitude(), version=2)

    for name, expected, payload in [
        ("default", "ok", status()),
        ("cold", "ok", status((-40, -40, -40), duty=1, flags=0x4D)),
        ("distinct", "ok", status((10, 25, 125), 43, 0, (-0.2, 0, 0.2), 0x86, 0x1234)),
        ("nan_temperature", "not_finite", status((45, 45, math.nan))),
        ("inf_bias", "not_finite", status(duty=-1, bias=(0, math.inf, 0))),
        ("duty_over", "out_of_range", status(duty=1.01)),
        ("bias_over", "out_of_range", status(bias=(0.21, 0, 0))),
        ("hot", "out_of_range", status((45, 125.5, 45))),
        ("setpoint_low", "out_of_range", status(setpoint=-41)),
        ("none_used", "inconsistent", status(flags=1)),
        ("range_before_consistency", "out_of_range", status(duty=1.01, flags=1)),
        ("long", "wrong_length", status() + b"\x00"),
    ]:
        yield f"status_{name}", expected, frame(payload, 0x11)
    yield "status_as_attitude", "wrong_length", frame(status())
    yield "unknown_type", "wrong_type", frame(attitude(), 0x12)
    yield "board_link_command", "wrong_type", frame(bytes(39), 0x01)
    yield "type_before_version", "wrong_type", frame(b"", 0x18, 2)
    yield "version_before_length", "version", frame(b"", 0x11, 2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="只核对，不写文件")
    args = parser.parse_args()
    lines = [
        "# 外挂陀螺仪链路 v1 标准帧，由 tool/imu_link/make_golden.py 生成，请勿手改。"
    ]
    lines.extend(f"{name} {expect} {data.hex()}" for name, expect, data in vectors())
    content = ("\n".join(lines) + "\n").encode("utf-8")
    if args.check:
        if not OUTPUT.is_file() or OUTPUT.read_bytes() != content:
            parser.error(f"{OUTPUT} 与生成器不一致")
    else:
        OUTPUT.parent.mkdir(parents=True, exist_ok=True)
        OUTPUT.write_bytes(content)
    print(f"{OUTPUT}（{len(lines) - 1} 条）")


if __name__ == "__main__":
    main()

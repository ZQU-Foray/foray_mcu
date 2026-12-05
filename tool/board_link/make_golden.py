#!/usr/bin/env python3
"""板间链路协议 v1 的标准帧（黄金向量）生成器。

只照《L2 板间协议说明》§2–§4 与附录 A 的字节表写，不读本仓的 C++ 实现：

- 帧头 `5A A5`、版本、类型、长度、u16 序号（小端）、载荷；
- CRC-16/MCRF4XX：poly 0x8408（0x1021 反射），init 0xFFFF，xorout 0，覆盖第 0 到 6+N 字节，低字节在前；
- 整数字段小端，浮点是 IEEE-754 binary32 小端（`struct.pack("<f", …)`）。

宿主测试（test/host/unit/board_link）逐字节对照本脚本的输出，两份独立实现对同一份
协议文本互相校验；`--check` 只核对文件与脚本输出是否一致。

输出 test/data/board_link/golden_v1.txt，每行 `<名称> <期望> <十六进制字节>`：
期望为 ok（帧层定界出一帧、消息解码合格），帧层拒收的计数 crc、length，
或消息层的结果 wrong_length、bad_enum、not_finite、out_of_range、version。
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
VERSION = 1
TYPE_COMMAND = 0x01
TYPE_STATE = 0x02
HEADER_SIZE = 7
MAX_PAYLOAD_SIZE = 48

COMMAND_PAYLOAD_SIZE = 39
STATE_PAYLOAD_SIZE = 30
GROUP_DATA_SIZE = 12

COMMAND_STOP = 0x01
STATE_SAFETY_LOCKED = 0x01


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


def u16(value: int) -> bytes:
    return struct.pack("<H", value & 0xFFFF)


def u32(value: int) -> bytes:
    return struct.pack("<I", value & 0xFFFFFFFF)


def f32(value: float) -> bytes:
    return struct.pack("<f", value)


def pattern(length: int, step: int = 1, start: int = 0) -> bytes:
    """start、start + step……按字节回绕的填充。"""
    return bytes((start + index * step) & 0xFF for index in range(length))


def group_data(data: bytes) -> bytes:
    """附加组内容补 0 到 12 字节。"""
    assert len(data) <= GROUP_DATA_SIZE
    return data + bytes(GROUP_DATA_SIZE - len(data))


def command_payload(
    mode: int = 0,
    flags: int = 0,
    arm_sequence: int = 0,
    vx: float = 0.0,
    vy: float = 0.0,
    wz: float = 0.0,
    yaw_joint: float = 0.0,
    yaw_joint_rate: float = 0.0,
    group: int = 0,
    data: bytes = b"",
) -> bytes:
    """指令载荷 39 字节（附录 A.2）。"""
    payload = (
        bytes([mode, flags])
        + u32(arm_sequence)
        + f32(vx)
        + f32(vy)
        + f32(wz)
        + f32(yaw_joint)
        + f32(yaw_joint_rate)
        + bytes([group])
        + group_data(data)
    )
    assert len(payload) == COMMAND_PAYLOAD_SIZE
    return payload


def state_payload(
    command_sequence: int = 0,
    state: int = 0,
    flags: int = 0,
    joint_fault: int = 0,
    vx: float = 0.0,
    vy: float = 0.0,
    wz: float = 0.0,
    group: int = 0,
    data: bytes = b"",
) -> bytes:
    """状态载荷 30 字节（附录 A.2）。"""
    payload = (
        u16(command_sequence)
        + bytes([state, flags, joint_fault])
        + f32(vx)
        + f32(vy)
        + f32(wz)
        + bytes([group])
        + group_data(data)
    )
    assert len(payload) == STATE_PAYLOAD_SIZE
    return payload


def shooter_group(
    heat_17mm: int = 0,
    heat_limit: int = 0,
    cooling_per_s: int = 0,
    bullet_speed_limit_mps: float = 0.0,
    output_24v: bool = False,
) -> bytes:
    """附加组 1：发射（附录 A.3）。"""
    return (
        u16(heat_17mm)
        + u16(heat_limit)
        + u16(cooling_per_s)
        + f32(bullet_speed_limit_mps)
        + bytes([1 if output_24v else 0, 0])
    )


def match_group(
    robot_id: int = 0,
    level: int = 0,
    game_progress: int = 0,
    gimbal_24v: bool = False,
    chassis_24v: bool = False,
    stage_remain_time_s: int = 0,
    current_hp: int = 0,
    maximum_hp: int = 0,
    allowance_17mm: int = 0,
) -> bytes:
    """附加组 2：比赛与机器人（附录 A.3）。"""
    flags = (1 if gimbal_24v else 0) | (2 if chassis_24v else 0)
    return (
        bytes([robot_id, level, game_progress, flags])
        + u16(stage_remain_time_s)
        + u16(current_hp)
        + u16(maximum_hp)
        + u16(allowance_17mm)
    )


def power_group(
    chassis_power_limit_w: int = 0, buffer_energy_j: int = 0, total_power_w: float = 0.0
) -> bytes:
    """附加组 3：功率（附录 A.3）。"""
    return (
        u16(chassis_power_limit_w)
        + u16(buffer_energy_j)
        + f32(total_power_w)
        + bytes(4)
    )


def map_group(
    sequence: int = 0,
    target_x_m: float = 0.0,
    target_y_m: float = 0.0,
    target_robot_id: int = 0,
    keyboard: int = 0,
) -> bytes:
    """附加组 4：地图点选（附录 A.3）。"""
    return (
        u16(sequence)
        + f32(target_x_m)
        + f32(target_y_m)
        + bytes([target_robot_id, keyboard])
    )


def main() -> int:
    vectors: list[tuple[str, str, bytes]] = []

    def add(name: str, expect: str, frame: bytes) -> None:
        vectors.append((name, expect, frame))

    # ---- 帧：类型与载荷任意，测帧层 ----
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

    # ---- 指令（类型 1、版本 1，除非另写）----
    # 默认值就是"刚上电"该发的指令：急停、不出力
    add(
        "command_default",
        "ok",
        build_frame(VERSION, TYPE_COMMAND, 0, command_payload(flags=COMMAND_STOP)),
    )

    follow = {
        "mode": 1,
        "arm_sequence": 7,
        "vx": 1.5,
        "vy": -0.75,
        "wz": 0.0,
        "yaw_joint": 0.5,
        "yaw_joint_rate": -2.25,
    }
    add(
        "command_follow",
        "ok",
        build_frame(VERSION, TYPE_COMMAND, 1, command_payload(**follow)),
    )
    add(
        "command_spin",
        "ok",
        build_frame(
            VERSION,
            TYPE_COMMAND,
            2,
            command_payload(
                mode=2,
                arm_sequence=8,
                vx=0.25,
                vy=2.0,
                wz=12.5,
                yaw_joint=-3.140625,
                yaw_joint_rate=20.0,
            ),
        ),
    )
    add(
        "command_limits",
        "ok",
        build_frame(
            VERSION,
            TYPE_COMMAND,
            65535,
            command_payload(
                mode=3,
                arm_sequence=0xFFFFFFFF,
                vx=10.0,
                vy=-10.0,
                wz=-60.0,
                yaw_joint=3.15,
                yaw_joint_rate=60.0,
            ),
        ),
    )
    add(
        "command_group",
        "ok",
        build_frame(
            VERSION,
            TYPE_COMMAND,
            100,
            command_payload(
                mode=3,
                arm_sequence=9,
                vx=-1.0,
                vy=0.5,
                wz=3.0,
                yaw_joint=1.0,
                yaw_joint_rate=0.0,
                group=1,
                data=pattern(GROUP_DATA_SIZE, start=0x10),
            ),
        ),
    )
    add(
        "command_vx_over",
        "out_of_range",
        build_frame(
            VERSION,
            TYPE_COMMAND,
            3,
            command_payload(**{**follow, "vx": 10.0009765625}),
        ),
    )
    add(
        "command_rate_over",
        "out_of_range",
        build_frame(
            VERSION,
            TYPE_COMMAND,
            4,
            command_payload(**{**follow, "yaw_joint_rate": 60.5}),
        ),
    )
    add(
        "command_yaw_over",
        "out_of_range",
        build_frame(
            VERSION,
            TYPE_COMMAND,
            5,
            command_payload(**{**follow, "yaw_joint": 3.25}),
        ),
    )
    add(
        "command_nan",
        "not_finite",
        build_frame(
            VERSION, TYPE_COMMAND, 6, command_payload(**{**follow, "vy": float("nan")})
        ),
    )
    add(
        "command_inf",
        "not_finite",
        build_frame(
            VERSION, TYPE_COMMAND, 7, command_payload(**{**follow, "wz": float("inf")})
        ),
    )
    add(
        "command_bad_mode",
        "bad_enum",
        build_frame(VERSION, TYPE_COMMAND, 8, command_payload(**{**follow, "mode": 4})),
    )
    # 载荷少 1 字节：长度 38
    add(
        "command_short",
        "wrong_length",
        build_frame(VERSION, TYPE_COMMAND, 9, command_payload(**follow)[:-1]),
    )
    # 版本 2：载荷不变，消息层不管版本
    add(
        "command_version_2",
        "version",
        build_frame(2, TYPE_COMMAND, 10, command_payload(**follow)),
    )

    # ---- 状态（类型 2、版本 1）----
    # 默认值是"底盘还什么都不知道"：锁住、关节全按故障
    add(
        "state_default",
        "ok",
        build_frame(
            VERSION,
            TYPE_STATE,
            0,
            state_payload(flags=STATE_SAFETY_LOCKED, joint_fault=0xFF),
        ),
    )

    shooter = shooter_group(
        heat_17mm=120,
        heat_limit=240,
        cooling_per_s=40,
        bullet_speed_limit_mps=25.0,
        output_24v=True,
    )
    shooter_state = {
        "command_sequence": 1,
        "state": 2,
        "flags": 0x02,
        "vx": 1.25,
        "vy": -0.5,
        "wz": 0.75,
        "group": 1,
    }
    add(
        "state_shooter",
        "ok",
        build_frame(
            VERSION, TYPE_STATE, 1, state_payload(**shooter_state, data=shooter)
        ),
    )
    add(
        "state_match",
        "ok",
        build_frame(
            VERSION,
            TYPE_STATE,
            2,
            state_payload(
                command_sequence=2,
                state=2,
                flags=0x06,
                group=2,
                data=match_group(
                    robot_id=3,
                    level=2,
                    game_progress=4,
                    gimbal_24v=True,
                    chassis_24v=True,
                    stage_remain_time_s=299,
                    current_hp=150,
                    maximum_hp=200,
                    allowance_17mm=300,
                ),
            ),
        ),
    )
    add(
        "state_power",
        "ok",
        build_frame(
            VERSION,
            TYPE_STATE,
            3,
            state_payload(
                command_sequence=3,
                state=1,
                flags=0x0E,
                joint_fault=0x10,
                group=3,
                data=power_group(
                    chassis_power_limit_w=80,
                    buffer_energy_j=60,
                    total_power_w=72.5,
                ),
            ),
        ),
    )
    add(
        "state_map",
        "ok",
        build_frame(
            VERSION,
            TYPE_STATE,
            4,
            state_payload(
                command_sequence=4,
                state=2,
                flags=0x02,
                group=4,
                data=map_group(
                    sequence=5,
                    target_x_m=12.5,
                    target_y_m=-3.75,
                    target_robot_id=7,
                    keyboard=0x51,
                ),
            ),
        ),
    )
    add(
        "state_locked",
        "ok",
        build_frame(
            VERSION,
            TYPE_STATE,
            5,
            state_payload(
                command_sequence=0xFFFF,
                state=0,
                flags=0x0F,
                joint_fault=0xA5,
                vx=-10.0,
                vy=10.0,
                wz=60.0,
            ),
        ),
    )
    add(
        "state_unknown_group",
        "ok",
        build_frame(
            VERSION,
            TYPE_STATE,
            6,
            state_payload(
                command_sequence=6,
                state=2,
                group=9,
                data=bytes([0xAA]) * GROUP_DATA_SIZE,
            ),
        ),
    )
    add(
        "state_group_nan",
        "ok",
        build_frame(
            VERSION,
            TYPE_STATE,
            7,
            state_payload(
                command_sequence=7,
                state=2,
                group=1,
                data=shooter_group(
                    heat_17mm=120,
                    heat_limit=240,
                    cooling_per_s=40,
                    bullet_speed_limit_mps=float("nan"),
                    output_24v=True,
                ),
            ),
        ),
    )
    add(
        "state_bad_state",
        "bad_enum",
        build_frame(
            VERSION,
            TYPE_STATE,
            8,
            state_payload(**{**shooter_state, "state": 3}, data=shooter),
        ),
    )
    add(
        "state_nan",
        "not_finite",
        build_frame(
            VERSION,
            TYPE_STATE,
            9,
            state_payload(**{**shooter_state, "wz": float("nan")}, data=shooter),
        ),
    )
    add(
        "state_over",
        "out_of_range",
        build_frame(
            VERSION,
            TYPE_STATE,
            10,
            state_payload(**{**shooter_state, "vx": 10.5}, data=shooter),
        ),
    )
    add(
        "state_long",
        "wrong_length",
        build_frame(
            VERSION,
            TYPE_STATE,
            11,
            state_payload(**shooter_state, data=shooter) + b"\x00",
        ),
    )

    lines = [
        "# 板间链路协议 v1 的标准帧：由 tool/board_link/make_golden.py 生成，不要手改。",
        "# 每行：<名称> <期望> <十六进制字节>；期望为 ok、crc、length 或消息层的结果。",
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

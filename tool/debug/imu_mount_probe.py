#!/usr/bin/env python3
"""核对板载 IMU 的安装方向（mounting.source/sign）：SWD 只读采集，按"静止、低头、左转"三段推断正确的映射。

用法：一次核对一块板。开始后按顺序做三件事，节奏自己掌握：
  1. 放好、保持静止 3 s 以上；
  2. 把"车头"往下压约 30°（前沿向下，绕车体 y 轴），再放回、静止 1 s；
  3. 绕竖直轴向左（俯视逆时针）转约 90°，再转回。
板子要按它在车上的实际朝向摆（云台板按大 yaw 为 0 时的朝向）。"车头"指车体 x 方向。

工具读固件里 IMU 的 latest_accel_、latest_gyro_（已经按固件里的映射转到车体系）与该映射本身，
先换回传感器轴，再推断：静止时重力 → 车体 z；低头 → 车体 y（低头为正）；x = y × z；左转核对 z 的正负。
推断结果与 params.hpp 里的映射对照。全程只读，不停核、不复位。

    python tool/debug/imu_mount_probe.py [--serial <调试器序列号>] --elf <板上固件的 ELF> \\
        --params config/profiles/infantry_chassis_dm_mc02/params.hpp [--seconds 40]
"""

from __future__ import annotations

import argparse
import csv
import math
import re
import struct
import subprocess
import sys
import tempfile
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bringup_probe as probe  # 同目录的工具：gdb 取地址
import link_check_probe as l1  # 同目录的工具：OpenOCD 命令行

AXES = "xyz"
STILL_RATE = 0.05  # rad/s：低于它算静止
MOVE_RATE = 0.3  # rad/s：连续 3 个点高于它算在转
GRAVITY = 9.80665


@dataclass
class Sample:
    t: float  # s
    accel: tuple[float, float, float]  # 传感器轴，m/s²
    gyro: tuple[float, float, float]  # 传感器轴，rad/s


def resolve(gdb: str, elf: Path) -> dict[str, int]:
    imu = "'(anonymous namespace)::g_imu'"  # 组合根里的 IMU 对象
    names = {
        "accel": f"{imu}.latest_accel_",
        "gyro": f"{imu}.latest_gyro_",
        "mounting": f"{imu}.config_.parameters.mounting",
        "sensor_ready": f"{imu}.report_.sensor_ready",
    }
    outputs = probe.gdb_query(gdb, elf, [f"print/x &({e})" for e in names.values()])
    addresses = {}
    for key, text in zip(names, outputs):
        match = re.search(r"0x[0-9a-fA-F]+", text)
        if not match:
            raise SystemExit(f"ELF 里找不到 {names[key]}：{text.strip()}")
        addresses[key] = int(match.group(0), 16)
    return addresses


def capture_tcl(addresses: dict[str, int], count: int, period_ms: int) -> str:
    return "\n".join(
        [
            "init",
            f'echo "M [read_memory {addresses["mounting"]:#x} 8 6]"',
            f'echo "R [read_memory {addresses["sensor_ready"]:#x} 8 1]"',
            f"for {{set i 0}} {{$i < {count}}} {{incr i}} {{",
            (
                f'  echo "S [ms] [read_memory {addresses["accel"]:#x} 32 3]'
                f' [read_memory {addresses["gyro"]:#x} 32 3]"'
            ),
            f"  sleep {period_ms}",
            "}",
            "shutdown",
            "",
        ]
    )


def openocd_command(openocd: str, serial: str | None, script: str) -> list[str]:
    command = l1.openocd_command(openocd, serial or "", script)
    if serial is None:  # 去掉 "-c adapter serial"：用插着的那一个调试器
        index = command.index("adapter serial ")
        del command[index - 1 : index + 1]
    return command


def as_float(word: int) -> float:
    return struct.unpack("<f", struct.pack("<I", word & 0xFFFFFFFF))[0]


def signed_byte(value: int) -> int:
    return value - 256 if value > 127 else value


def to_sensor(body, source, sign) -> tuple[float, float, float]:
    """固件：body[i] = sign[i] * sensor[source[i]]，反过来求 sensor。"""
    sensor = [0.0, 0.0, 0.0]
    for i in range(3):
        sensor[source[i]] = sign[i] * body[i]
    return tuple(sensor)


def apply(mapping, sensor) -> tuple[float, float, float]:
    source, sign = mapping
    return tuple(sign[i] * sensor[source[i]] for i in range(3))


def parse_params(path: Path) -> tuple[list[int], list[int]]:
    text = path.read_text(encoding="utf-8")
    block = text[text.index("imu::Imu::Parameters IMU") :]
    source = re.search(r"mounting\.source\s*=\s*\{([^}]*)\}", block).group(1)
    sign = re.search(r"mounting\.sign\s*=\s*\{([^}]*)\}", block).group(1)
    return (
        [int(v.strip().rstrip("Uu")) for v in source.split(",")],
        [int(v) for v in sign.split(",")],
    )


def runs(flags: list[bool], minimum: int) -> list[tuple[int, int]]:
    """flags 里连续为真的区间 [起, 止)，至少 minimum 个点。"""
    spans, start = [], None
    for index, flag in enumerate(flags + [False]):
        if flag and start is None:
            start = index
        elif not flag and start is not None:
            if index - start >= minimum:
                spans.append((start, index))
            start = None
    return spans


def dominant(vector) -> tuple[int, float]:
    index = max(range(3), key=lambda i: abs(vector[i]))
    return index, vector[index]


def unit(index: int, sign: float) -> list[float]:
    vector = [0.0, 0.0, 0.0]
    vector[index] = math.copysign(1.0, sign)
    return vector


def cross(a, b) -> list[float]:
    return [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]


def rotation_events(samples: list[Sample]) -> list[dict]:
    """在转的段：主轴（传感器轴）、第一下的转角（积分峰值，带符号）。"""
    rates = [math.sqrt(sum(g * g for g in s.gyro)) for s in samples]
    spans = runs([r > MOVE_RATE for r in rates], 3)
    merged: list[list[int]] = []
    for start, stop in spans:  # 间隔不到 0.3 s 的并成一段（往返之间的停顿）
        if merged and samples[start].t - samples[merged[-1][1] - 1].t < 0.3:
            merged[-1][1] = stop
        else:
            merged.append([start, stop])
    events = []
    for start, stop in merged:
        stop = min(stop + 1, len(samples))
        totals = [0.0, 0.0, 0.0]
        for a, b in zip(samples[start:stop], samples[start + 1 : stop]):
            for axis in range(3):
                totals[axis] += abs(b.gyro[axis]) * (b.t - a.t)
        axis = max(range(3), key=lambda i: totals[i])
        running, peak = 0.0, 0.0
        for a, b in zip(samples[start:stop], samples[start + 1 : stop]):
            running += b.gyro[axis] * (b.t - a.t)
            if abs(running) > abs(peak):
                peak = running
        share = totals[axis] / max(sum(totals), 1e-9)
        events.append(
            {
                "start": samples[start].t,
                "stop": samples[stop - 1].t,
                "axis": axis,
                "angle": peak,
                "share": share,
            }
        )
    return events


def mapping_text(mapping) -> str:
    source, sign = mapping
    return (
        "source {" + ", ".join(str(s) for s in source) + "}，"
        "sign {" + ", ".join(str(s) for s in sign) + "}"
    )


def describe(mapping) -> str:
    source, sign = mapping
    return "，".join(
        f"车体 {AXES[i]} = {'+' if sign[i] > 0 else '−'}传感器 {AXES[source[i]]}"
        for i in range(3)
    )


def smoothed_rates(samples: list[Sample], half: int = 5) -> list[float]:
    """角速度模长，先逐轴做前后各 half 个点的滑动平均（单个样本的噪声可达 0.06 rad/s）。"""
    rates = []
    for index in range(len(samples)):
        window = samples[max(0, index - half) : index + half + 1]
        mean = [sum(s.gyro[i] for s in window) / len(window) for i in range(3)]
        rates.append(math.sqrt(sum(m * m for m in mean)))
    return rates


def remove_bias(samples: list[Sample]) -> list[Sample]:
    """扣掉陀螺零偏：取整段的逐轴中位数（采集大部分时间是静止的；没接 24V 不加热时零偏可达 0.1 rad/s）。"""
    bias = [sorted(s.gyro[i] for s in samples)[len(samples) // 2] for i in range(3)]
    print(
        f"陀螺零偏（整段中位数）：({bias[0]:+.3f}, {bias[1]:+.3f}, {bias[2]:+.3f}) rad/s，已扣掉"
    )
    return [
        Sample(s.t, s.accel, tuple(s.gyro[i] - bias[i] for i in range(3)))
        for s in samples
    ]


def analyze(samples: list[Sample], expected) -> int:
    failures = []
    samples = remove_bias(samples)
    rates = smoothed_rates(samples)
    still = runs([r < STILL_RATE for r in rates], 10)
    if not still:
        print("没有找到静止段（陀螺一直高于 0.05 rad/s）：放稳再采一次")
        return 1
    start, stop = max(still, key=lambda span: span[1] - span[0])
    count = stop - start
    gravity = [sum(s.accel[i] for s in samples[start:stop]) / count for i in range(3)]
    norm = math.sqrt(sum(g * g for g in gravity))
    z_axis, z_value = dominant(gravity)
    tilt = math.degrees(math.acos(min(1.0, abs(z_value) / max(norm, 1e-9))))
    print(
        f"静止段 {samples[start].t:.1f}–{samples[stop - 1].t:.1f} s：传感器轴的加速度 "
        f"({gravity[0]:+.2f}, {gravity[1]:+.2f}, {gravity[2]:+.2f}) m/s²，模长 {norm:.2f}；"
        f"竖直的是传感器 {'+' if z_value > 0 else '−'}{AXES[z_axis]}（偏 {tilt:.1f}°）"
    )
    if abs(norm - GRAVITY) > 0.8:
        failures.append(
            f"静止时加速度模长 {norm:.2f}，离 9.8 太远：板子没在静止或加速度计有问题"
        )
    if tilt > 15.0:
        failures.append(f"竖直方向离传感器轴偏 {tilt:.0f}°：板子没摆正，推断不可靠")
    ez = unit(z_axis, z_value)  # 静止时加速度计读 +g 的方向是车体 +z

    events = rotation_events(samples)
    for event in events:
        kind = "绕竖直轴" if event["axis"] == z_axis else "绕水平轴"
        print(
            f"转动 {event['start']:.1f}–{event['stop']:.1f} s：{kind}，主轴传感器 {AXES[event['axis']]}"
            f"（占 {event['share'] * 100:.0f}%），第一下 {math.degrees(event['angle']):+.0f}°"
        )
    tilts = [
        e for e in events if e["axis"] != z_axis and abs(e["angle"]) > math.radians(10)
    ]
    yaws = [
        e for e in events if e["axis"] == z_axis and abs(e["angle"]) > math.radians(20)
    ]
    if not tilts:
        failures.append("没有找到低头（绕水平轴转过 10° 以上）的一段：车体 y 定不下来")
        for failure in failures:
            print("失败：" + failure)
        return 1
    first = tilts[0]
    ey = unit(first["axis"], first["angle"])  # 低头 = 绕车体 +y 正转
    ex = cross(ey, ez)
    x_axis, x_value = dominant(ex)
    inferred = (
        [x_axis, first["axis"], z_axis],
        [
            int(math.copysign(1, x_value)),
            int(math.copysign(1, first["angle"])),
            int(math.copysign(1, z_value)),
        ],
    )
    if yaws:
        turn = yaws[0]["angle"] * (1 if z_value > 0 else -1)  # 换到车体 z 上
        ok = turn > 0
        print(
            f"左转核对：第一下绕车体 z {math.degrees(turn):+.0f}°（左转应为正）{'✓' if ok else '✗'}"
        )
        if not ok:
            failures.append(
                "左转时车体 z 的角速度为负：先转的是右边，或者上下装反了，重采一次"
            )
    else:
        print("没有找到左转（绕竖直轴转过 20° 以上）的一段，跳过 z 正负的核对")

    print(f"推断的映射：{mapping_text(inferred)}（{describe(inferred)}）")
    print(f"params.hpp：{mapping_text(expected)}（{describe(expected)}）")
    # 推断的映射下，静止重力应在 +z；按 params 的映射算一遍给出对照
    as_expected = apply(expected, gravity)
    print(
        f"按 params 的映射，静止时车体系加速度 ({as_expected[0]:+.2f}, {as_expected[1]:+.2f}, "
        f"{as_expected[2]:+.2f})（应约为 (0, 0, +9.8)）"
    )
    if [list(inferred[0]), list(inferred[1])] != [list(expected[0]), list(expected[1])]:
        failures.append("推断的映射与 params.hpp 不一致：按上面推断的值改 params.hpp")
    for failure in failures:
        print("失败：" + failure)
    if not failures:
        print("一致：params.hpp 里的安装方向是对的")
    return 1 if failures else 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--serial", help="调试器序列号（adapter serial）；只插了一个调试器时可以不给"
    )
    parser.add_argument(
        "--elf", type=Path, required=True, help="板上正在运行的固件 ELF"
    )
    parser.add_argument(
        "--params", type=Path, required=True, help="要核对的 profile 的 params.hpp"
    )
    parser.add_argument(
        "--seconds", type=float, default=40.0, help="采集时长，默认 40 s"
    )
    parser.add_argument(
        "--period-ms", type=int, default=20, help="采样间隔，默认 20 ms"
    )
    parser.add_argument("--openocd", default="openocd")
    parser.add_argument("--gdb", default="arm-none-eabi-gdb")
    parser.add_argument("--csv", type=Path, help="把采到的传感器轴数据写成 CSV")
    args = parser.parse_args()

    expected = parse_params(args.params)
    addresses = resolve(args.gdb, args.elf)
    count = max(1, int(args.seconds * 1000 / args.period_ms))
    with tempfile.NamedTemporaryFile("w", suffix=".tcl", delete=False) as script:
        script.write(capture_tcl(addresses, count, args.period_ms))
    print(
        f"采集 {args.seconds:.0f} s：静止 3 s → 车头往下压约 30° 再放回 → 向左转约 90° 再转回",
        flush=True,
    )
    result = subprocess.run(
        openocd_command(args.openocd, args.serial, script.name),
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        check=False,
    )
    Path(script.name).unlink(missing_ok=True)

    mounting, ready, samples, first_ms = None, None, [], None
    for line in result.stdout.splitlines():
        tokens = line.split()
        if not tokens:
            continue
        if tokens[0] == "M" and len(tokens) == 7:
            raw = [int(t, 0) for t in tokens[1:]]
            mounting = (raw[:3], [signed_byte(v) for v in raw[3:]])
        elif tokens[0] == "R" and len(tokens) == 2:
            ready = int(tokens[1], 0) != 0
        elif tokens[0] == "S" and len(tokens) == 8:
            ms = int(tokens[1])
            first_ms = ms if first_ms is None else first_ms
            words = [as_float(int(t, 0)) for t in tokens[2:]]
            samples.append(
                Sample((ms - first_ms) / 1000.0, tuple(words[:3]), tuple(words[3:]))
            )
    if mounting is None or not samples:
        print(result.stdout[-2000:])
        print("没读到数据：看上面 OpenOCD 的输出（序列号、接线、板子是否上电）")
        return 2
    print(
        f"固件里现在的映射：{mapping_text(mounting)}；BMI088 就绪：{'是' if ready else '否'}；{len(samples)} 个样本"
    )
    if not ready:
        print("BMI088 没就绪，读到的数据不可信")
        return 2
    source, sign = mounting
    sensor = [
        Sample(s.t, to_sensor(s.accel, source, sign), to_sensor(s.gyro, source, sign))
        for s in samples
    ]
    if args.csv:
        with args.csv.open("w", newline="", encoding="utf-8") as file:
            writer = csv.writer(file)
            writer.writerow(["t_s", "ax", "ay", "az", "gx", "gy", "gz"])
            for s in sensor:
                writer.writerow([f"{s.t:.3f}", *(f"{v:.4f}" for v in s.accel + s.gyro)])
    return analyze(sensor, expected)


if __name__ == "__main__":
    sys.exit(main())

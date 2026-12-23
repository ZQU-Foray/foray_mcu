#!/usr/bin/env python3
"""底盘关节的架空辨识采集：被测关节从静止给力矩脉冲，底盘自己的 1 kHz 录制缓冲录下来，存 CSV。

- 写目标内存：经 `g_chassis.command_` 用手动模式（被测关节力矩模式，其余关节 0 力矩），
  每段先给 +T、再给 −T 各一个脉冲（--pulse-ms），段里同时用 `g_chassis.capture_` 录 1024 条；
  录满后力矩清零、读出 `g_chassis_capture` 写成 CSV。拟合用 tool/control/identify_joint.py。
- 安全：任一拍 |转速| 超过 --abort 就把力矩清零并结束；不论中途怎样，最后都写 enable = 0、
  模式与目标清零（sequence 加 1 生效）。底盘的安全门要先放开（云台板经板间链路），否则什么都不动。
- 只写对齐的 32 位量（见 tool/debug/README.md 的"限制与注意"）。
- 地址与布局由 gdb 从 ELF 离线算出（不连目标），ELF 必须是板上正在跑的那一个。
- OpenOCD 的 Jim Tcl 没有浮点乘方：转速比较用"浮点位 → 单调整数键"，阈值在这里算好。

开关激励（按位置或转速来回换向）试过：大部分时间在恒速段，减速段只有十几毫秒，J 估不准，所以只做脉冲。

- 匀速段（--speed）：被测关节转速闭环，依次 ±1、±2 rad/s，每档转稳 0.5 s 后录一段，存 <关节>_s<段>.csv。
  轮子的库仑与黏滞只靠脉冲分不开，要摩擦就再采一次匀速段（identify_joint.py --steady）。
用法（车架空；舵脉冲约转 0.3 rad，轮会转小半圈到一圈）：
    chassis_ident_probe.py --elf build/arm-debug-chassis/firmware_infantry_chassis_dm_mc02.elf \\
        --serial Vllink.Basic2.72000F4A76 --joint steer3 --torque 0.4 --pulse-ms 40 --abort 12 \\
        --windows 2 --out build/ident
    chassis_ident_probe.py ... --joint wheel1 --torque 1.0 --pulse-ms 80 --abort 20
    chassis_ident_probe.py --board dm_mc01 --elf <哨兵底盘.elf> --joint wheel1 --torque 1.0 --pulse-ms 80 --abort 20
    chassis_ident_probe.py ... --joint wheel1 --speed --abort 20        # 匀速段
    chassis_ident_probe.py ... --dry-run          # 只解析 ELF，打印地址与脚本，不连目标
"""

from __future__ import annotations

import argparse
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bringup_probe as probe  # 同目录的工具：gdb 取地址、OpenOCD 的默认配置
from gimbal_target import SETUPS

CHASSIS = "'(anonymous namespace)::g_chassis'"
CAPTURE = "'(anonymous namespace)::g_chassis_capture'"
SAFETY = "'(anonymous namespace)::g_safety_gate'"
WHEEL_COUNT = 4  # 舵轮（步兵）是 4 轮 + 4 舵，全向轮（哨兵）只有 4 轮；关节数从 ELF 取
CHUNK = 22  # 每次读多少条录制（舵向底盘一条 180 B，22 条 3960 B，在一次读不超过 4096 B 的习惯上限之内）
# Tcl 里只用 ASCII（Windows 上 OpenOCD 的输出编码不定），这里翻译
MESSAGES = {
    "OVERSPEED": "转速超过 --abort，力矩已清零",
    "GATE_LOCKED": "底盘安全门锁着（拨杆 0 拨下再拨上，或检查云台板与板间链路）",
    "REVOKED": "板上作废了手动指令（安全门锁过、关节掉线或出错、被测关节反馈无效，或续租断了超过 manual_lease_us）：查明原因后重采",
}
# 段内时刻（ms）：两个脉冲的起点，段长
PULSE_STARTS = (50, 550)
WINDOW_MS = 1150
# 匀速段（--speed）：转速闭环先转稳再录一段；轮子的摩擦用 ±1、±2 rad/s 四段
STEADY_SPEEDS = (1.0, -1.0, 2.0, -2.0)
STEADY_SETTLE_MS = 500
KEEPALIVE_MS = 100  # 续租间隔，要比底盘的 manual_lease_us（300 ms）短得多
SPEED_MODE = 1  # chassis::Mode::SPEED


def f2u(value: float) -> int:
    return struct.unpack("<I", struct.pack("<f", value))[0]


def u2f(value: int) -> float:
    return struct.unpack("<f", struct.pack("<I", value & 0xFFFFFFFF))[0]


def key(value: float) -> int:
    """浮点数 → 与大小顺序一致的整数（Tcl 里按整数比较）。"""
    bits = f2u(value)
    return -(bits & 0x7FFFFFFF) if bits >> 31 else bits


def joint_index(name: str) -> int:
    match = re.fullmatch(r"(steer|wheel)([1-4])", name)
    if match is None:
        raise SystemExit(
            "--joint 取 steer1–4 或 wheel1–4（1 左上、2 左下、3 右下、4 右上）"
        )
    number = int(match.group(2))
    return WHEEL_COUNT + number - 1 if match.group(1) == "steer" else number - 1


def resolve(gdb: str, elf: Path, joint: int) -> dict[str, int]:
    """要读写的成员地址；录制一条的布局按成员地址减首地址算。"""
    names = {
        "sequence": f"{CHASSIS}.command_.sequence",
        "enable": f"{CHASSIS}.command_.enable",
        "mode": f"{CHASSIS}.command_.mode._M_elems[0]",
        "target": f"{CHASSIS}.command_.target._M_elems[0]",
        "applied": f"{CHASSIS}.report_.applied_sequence",
        "rejected": f"{CHASSIS}.report_.rejected_count",
        "revoked": f"{CHASSIS}.report_.manual_revoked_count",
        "velocity": f"{CHASSIS}.report_.axes._M_elems[{joint}].velocity_rad_per_second",
        "position": f"{CHASSIS}.report_.axes._M_elems[{joint}].position_rad",
        "request": f"{CHASSIS}.capture_.control_.request",
        "decimation": f"{CHASSIS}.capture_.control_.decimation",
        "count": f"{CHASSIS}.capture_.control_.count",
        "gate": f"{SAFETY}.report_.state",  # 一个字节的枚举，按字节读
        "capture": f"{CAPTURE}._M_elems[0]",
        "time": f"{CAPTURE}._M_elems[0].time_us",
        "sample_target": f"{CAPTURE}._M_elems[0].target._M_elems[{joint}]",
        "sample_position": f"{CAPTURE}._M_elems[0].position._M_elems[{joint}]",
        "sample_velocity": f"{CAPTURE}._M_elems[0].velocity._M_elems[{joint}]",
        "sample_output": f"{CAPTURE}._M_elems[0].output._M_elems[{joint}]",
        "next": f"{CAPTURE}._M_elems[1]",
    }
    commands = [f"print/x &({expression})" for expression in names.values()]
    commands += [
        f"print sizeof({CAPTURE})",
        f"print sizeof({CHASSIS}.command_.mode._M_elems[0])",
        f"print sizeof({CHASSIS}.command_.mode)",
    ]
    outputs = probe.gdb_query(gdb, elf, commands)
    addresses = {}
    for name, text in zip(names, outputs):
        match = re.search(r"0x[0-9a-fA-F]+", text)
        if match is None:
            raise SystemExit(
                f"gdb 取不到 {names[name]}：{text.strip()}（ELF 对不对？）"
            )
        addresses[name] = int(match.group(0), 16)
    stride = addresses["next"] - addresses["capture"]
    if stride % 4 != 0:
        raise SystemExit(f"录制一条 {stride} B，不是 4 的倍数")
    capacity = int(re.search(r"= (\d+)", outputs[len(names)]).group(1)) // stride
    if int(re.search(r"= (\d+)", outputs[len(names) + 1]).group(1)) != 4:
        raise SystemExit("command_.mode 的元素不是 32 位")
    addresses["joints"] = (
        int(re.search(r"= (\d+)", outputs[len(names) + 2]).group(1)) // 4
    )
    if joint >= addresses["joints"]:
        raise SystemExit("这个底盘没有舵，--joint 取 wheel1–4")
    addresses["stride"] = stride
    addresses["capacity"] = capacity
    return addresses


def preamble(a: dict[str, int], joint: int, abort: float) -> list[str]:
    """公用的 Tcl：清零、续租（bump）、等待时查超速与作废并按时续租。chassis_manual_probe.py 也用。"""
    target = a["target"] + 4 * joint
    guard = [
        f"        set v [key [read_memory {a['velocity']:#x} 32 1]]",
        f"        if {{$v > {key(abort)} || $v < {key(-abort)}}} {{",
        f"            mww {target:#x} 0; bump; error OVERSPEED",
        "        }",
        # 安全门锁过或租期到了，板上已经作废了手动指令：不再续写，整段停下
        f"        if {{[read_memory {a['revoked']:#x} 32 1] != $::revoked}} {{ error REVOKED }}",
    ]
    return [
        "init",
        "proc key {w} { if {($w >> 31) & 1} { return [expr {-($w & 0x7fffffff)}] } else { return $w } }",
        "proc clear_all {} {",
        f"    mww {a['enable']:#x} 0",
        *[f"    mww {a['mode'] + 4 * k:#x} 0" for k in range(a["joints"])],
        *[f"    mww {a['target'] + 4 * k:#x} 0" for k in range(a["joints"])],
        "}",
        "set last_bump [ms]",
        f"set revoked [read_memory {a['revoked']:#x} 32 1]",
        "proc bump {} {",
        f"    mww {a['sequence']:#x} [expr {{[read_memory {a['sequence']:#x} 32 1] + 1}}]",
        "    set ::last_bump [ms]",
        "}",
        # 底盘的手动指令有租期（profile 的 manual_lease_us）：等的时候每 KEEPALIVE_MS 续一次
        "proc wait_until {t0 at} {",
        "    while {[expr {[ms] - $t0}] < $at} {",
        *guard,
        f"        if {{[ms] - $::last_bump >= {KEEPALIVE_MS}}} {{ bump }}",
        "    }",
        "}",
    ]


def build_tcl(a: dict[str, int], joint: int, args: argparse.Namespace) -> str:
    target = a["target"] + 4 * joint
    words = a["stride"] // 4
    count = min(1024, a["capacity"])
    lines = preamble(a, joint, args.abort)
    if args.speed:
        # 匀速段：被测关节转速闭环，转稳以后再录
        lines += [
            "proc window {index speed} {",
            "    clear_all",
            f"    mww {a['mode'] + 4 * joint:#x} {SPEED_MODE}",
            f"    mww {target:#x} $speed",
            f"    mww {a['enable']:#x} 1",
            "    bump",
            "    set t0 [ms]",
            f"    wait_until $t0 {STEADY_SETTLE_MS}",
            f"    mww {a['decimation']:#x} 1",
            f"    mww {a['request']:#x} {count}",
            "    set t0 [ms]",
        ]
        runs = [f"    window {k} {f2u(v):#x}" for k, v in enumerate(STEADY_SPEEDS)]
    else:
        lines += [
            "proc window {index} {",
            "    clear_all",
            f"    mww {a['enable']:#x} 1",
            "    bump",
            "    wait_until [ms] 100",
            f"    mww {a['decimation']:#x} 1",
            f"    mww {a['request']:#x} {count}",
            "    set t0 [ms]",
        ]
        for start, value in zip(PULSE_STARTS, (args.torque, -args.torque)):
            lines += [
                f"    wait_until $t0 {start}",
                f"    mww {target:#x} {f2u(value):#x}; bump",
                f"    wait_until $t0 {start + args.pulse_ms}",
                f"    mww {target:#x} 0; bump",
            ]
        runs = [f"    window {index}" for index in range(args.windows)]
    lines += [
        f"    wait_until $t0 {WINDOW_MS}",
        f'    echo "W $index [read_memory {a["applied"]:#x} 32 1] [read_memory {a["rejected"]:#x} 32 1]"',
        f"    set n [read_memory {a['count']:#x} 32 1]",
        f"    for {{set i 0}} {{$i < $n}} {{incr i {CHUNK}}} {{",
        f"        set m [expr {{$n - $i}}]; if {{$m > {CHUNK}}} {{ set m {CHUNK} }}",
        f"        set address [expr {{{a['capture']:#x} + $i * {a['stride']}}}]",
        f'        echo "D $index $i [read_memory $address 32 [expr {{$m * {words}}}]]"',
        "    }",
        "}",
        "proc run_all {} {",
        f'    if {{[read_memory {a["gate"]:#x} 8 1] == 0}} {{ error GATE_LOCKED }}',
        *runs,
        "}",
        'if {[catch run_all message]} { echo "ERR $message" }',
        "clear_all",
        "bump",
        "shutdown",
    ]
    return "\n".join(lines) + "\n"


def write_csv(path: Path, rows: list[tuple[int, float, float, float, float]]) -> None:
    """一段录制：时刻 us、目标、位置、速度、力矩。identify_joint.py 读它。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as handle:
        handle.write("time_us,target,position_rad,velocity_rad_s,output_nm\n")
        for time_us, target, position, velocity, output in rows:
            handle.write(
                f"{time_us},{target:.6g},{position:.7g},{velocity:.6g},{output:.6g}\n"
            )


def same_sign(rows: list[tuple[int, float, float, float, float]]) -> bool | None:
    """第一个脉冲期间，力矩与转动方向是不是同号；几乎没动返回 None。反号不能闭环。"""
    active = [k for k, row in enumerate(rows) if row[4] > 0.0]
    if not active:
        return None
    first = active[0]
    last = next((k for k in active if k + 1 not in active), active[-1])
    moved = rows[min(last + 5, len(rows) - 1)][2] - rows[first][2]
    return None if abs(moved) < 0.02 else moved > 0.0


def write_segments(stdout: str, a: dict[str, int], args: argparse.Namespace) -> int:
    words_per_sample = a["stride"] // 4
    offset = {
        name: (a[name] - a["capture"]) // 4
        for name in (
            "time",
            "sample_target",
            "sample_position",
            "sample_velocity",
            "sample_output",
        )
    }
    data: dict[int, list[int]] = {}
    for line in stdout.splitlines():
        if line.startswith("ERR"):
            reason = line.split(maxsplit=1)[-1]
            print("中止：" + MESSAGES.get(reason, reason))
        if line.startswith("W "):
            _, index, applied, rejected = line.split()
            print(
                f"段 {index}：指令生效到第 {int(applied, 0)} 次，被拒累计 {int(rejected, 0)} 次"
            )
        if line.startswith("D "):
            parts = line.split()
            data.setdefault(int(parts[1]), []).extend(
                int(token, 0) for token in parts[3:]
            )
    if not data:
        return 0
    for index, words in sorted(data.items()):
        samples = [
            words[k : k + words_per_sample]
            for k in range(0, len(words) - words_per_sample + 1, words_per_sample)
        ]
        kind = "s" if args.speed else "w"
        path = args.out / f"{args.joint}_{kind}{index}.csv"
        rows = [
            (
                sample[offset["time"]],
                u2f(sample[offset["sample_target"]]),
                u2f(sample[offset["sample_position"]]),
                u2f(sample[offset["sample_velocity"]]),
                u2f(sample[offset["sample_output"]]),
            )
            for sample in samples
        ]
        write_csv(path, rows)
        if args.speed:
            speed = sum(row[3] for row in rows) / max(len(rows), 1)
            torque = sum(row[4] for row in rows) / max(len(rows), 1)
            print(
                f"段 {index}：平均转速 {speed:+.2f} rad/s、平均力矩 {torque:+.4f} N·m"
            )
        else:
            verdict = {
                True: "同号：可以闭环",
                False: "反号：不能闭环，先查",
                None: "几乎没动，加大力矩",
            }
            print(f"段 {index}：力矩与转动方向{verdict[same_sign(rows)]}")
        print(f"段 {index}：{len(samples)} 条 → {path}")
    return len(data)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--elf", type=Path, required=True, help="板上正在运行的底盘固件 ELF"
    )
    parser.add_argument("--serial", help="调试器序列号（接了几个调试器时必给）")
    parser.add_argument(
        "--board",
        choices=tuple(SETUPS),
        default="dm_mc02",
        help="步兵底盘 dm_mc02，哨兵底盘 dm_mc01",
    )
    parser.add_argument("--joint", required=True, help="steer1–4 或 wheel1–4")
    parser.add_argument("--torque", type=float, help="脉冲力矩 N·m（关节侧）")
    parser.add_argument(
        "--speed",
        action="store_true",
        help="改采匀速段：转速闭环 ±1、±2 rad/s 各一段（不用 --torque、--pulse-ms、--windows）",
    )
    parser.add_argument("--pulse-ms", type=int, default=40, help="每个脉冲多长（ms）")
    parser.add_argument(
        "--abort", type=float, required=True, help="|转速| 超过它立即清零（rad/s）"
    )
    parser.add_argument(
        "--windows", type=int, default=2, help="几段（每段一正一负两个脉冲）"
    )
    parser.add_argument(
        "--out", type=Path, default=Path("build/ident"), help="CSV 输出目录"
    )
    parser.add_argument("--gdb", default="arm-none-eabi-gdb")
    parser.add_argument("--openocd", default="openocd")
    parser.add_argument(
        "--dry-run", action="store_true", help="只解析 ELF，打印地址与脚本"
    )
    args = parser.parse_args()

    if not 0.0 < args.abort <= 40.0:
        parser.error("--abort 取 (0, 40] rad/s")
    if args.speed and max(abs(v) for v in STEADY_SPEEDS) >= args.abort:
        parser.error(
            f"--abort 要大于匀速段的 {max(abs(v) for v in STEADY_SPEEDS)} rad/s"
        )
    if not args.speed and (args.torque is None or not 0.0 < args.torque <= 3.0):
        parser.error("--torque 取 (0, 3] N·m（--speed 时不用）")
    if not 5 <= args.pulse_ms <= PULSE_STARTS[1] - PULSE_STARTS[0] - 100:
        parser.error(f"--pulse-ms 取 5–{PULSE_STARTS[1] - PULSE_STARTS[0] - 100}")
    joint = joint_index(args.joint)
    addresses = resolve(args.gdb, args.elf, joint)
    script_text = build_tcl(addresses, joint, args)
    if args.dry_run:
        for name, value in addresses.items():
            print(f"{name:16} {value:#x}")
        print(script_text)
        return 0

    with tempfile.NamedTemporaryFile(
        "w", suffix=".tcl", delete=False, encoding="utf-8"
    ) as script:
        script.write(script_text)
    setup = list(SETUPS[args.board])
    if args.serial:
        setup += ["-c", f"adapter serial {args.serial}"]
    result = subprocess.run(
        [args.openocd, *setup, "-f", script.name],
        check=False,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    Path(script.name).unlink(missing_ok=True)
    written = write_segments(result.stdout, addresses, args)
    if written == 0:
        print(result.stdout[-3000:])
        return 2
    return 0 if "ERR" not in result.stdout else 1


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""云台单关节激励与录制：让一个关节按预设来回摆，读出 1 kHz 录制存成 CSV（**会写目标、会让关节转**）。

用于哨兵 DualYawGimbal 与步兵 FoldGimbal（DM-MC02）。拟合用 tool/control/identify_gimbal.py。
- 波形在板上生成：调试器中途断开也会走完自己停；超过角速度、行程上限或锁上安全门立刻停。
- 激励期间仲裁给底盘 DISABLED；车还是要架稳，否则底盘被带着转，yaw 的惯量会偏小。
- 顺序：先松开（limp on）用 joint_calibrate.py 标方向与零点 → 重新烧录 → 松开后用 pulse 核对力矩方向
  → limp off → 逐个关节 swing。步兵的 pitch 在展开位做（收起时枪管压在承托位上，固件拒绝）：
  脉冲时手把折叠扶到展开位、枪管扶平；摆动在展开锁止后。其余关节在收起位做。

    gimbal_ident_probe.py --elf <固件.elf> limp on|off
    gimbal_ident_probe.py --elf <固件.elf> pulse --joint pitch
    gimbal_ident_probe.py --elf <固件.elf> swing --joint pitch --out build/ident
    gimbal_ident_probe.py --elf <固件.elf> --dry-run swing --joint pitch   # 不连目标，只打印脚本
"""

from __future__ import annotations

import argparse
import struct
import sys

import gimbal_target as target
from gimbal_target import CAPTURE, GIMBAL, SAFETY, f2u, u2f

import gimbal_capture as capture  # isort: skip  在 tool/control，路径由 gimbal_target 加

CHUNK_WORDS = 1000  # 一次读不超过约 4 KB
COMMAND = (
    "limp",
    "joint",
    "waveform",
    "amplitude",
    "period_s",
    "cycles",
    "abort_rate",
    "abort_travel",
)
FLOATS = ("amplitude", "period_s", "abort_rate", "abort_travel")
MARGIN_TRAVEL = 0.3  # rad：摆动的行程上限 = 幅度 + 它
UNCALIBRATED = 11  # 云台停机原因 DisableReason::UNCALIBRATED
MESSAGES = {
    "GATE_LOCKED": "安全门锁着：总开关先关再开",
    "NOT_RUNNING": "云台没在出力，看 g_gimbal.report_.last_disable_reason",
    "UNCALIBRATED": "关节还没标定：params.hpp 的 joints_calibrated 是 false（先 joint_calibrate.py，填好重新烧录）",
    "TIMEOUT": "等不到结果：云台任务在跑吗？",
}


def resolve(args: argparse.Namespace) -> tuple[dict[str, int], int]:
    joint_bytes, stride, total = target.sizes(
        args.gdb,
        args.elf,
        [f"{GIMBAL}.report_.joint_rad", f"{CAPTURE}._M_elems[0]", CAPTURE],
    )
    joints = joint_bytes // 4
    if joints not in capture.JOINTS or stride != 4 * capture.words_per_sample(joints):
        raise SystemExit(
            f"录制的布局不认识：{joints} 个关节、一条 {stride} B（固件与工具版本不一致？）"
        )
    if total // stride < capture.CAPACITY:
        raise SystemExit(f"录制缓冲只有 {total // stride} 条")
    names = {
        "sequence": f"{GIMBAL}.excitation_.command_.sequence",
        **{name: f"{GIMBAL}.excitation_.command_.{name}" for name in COMMAND},
        "applied": f"{GIMBAL}.excitation_.report_.applied_sequence",
        "actual_limp": f"{GIMBAL}.excitation_.report_.limp",
        "result": f"{GIMBAL}.excitation_.report_.result",
        "peak_rate": f"{GIMBAL}.excitation_.report_.peak_rate",
        "peak_travel": f"{GIMBAL}.excitation_.report_.peak_travel",
        "start": f"{GIMBAL}.excitation_.report_.start_rad",
        "mode": f"{GIMBAL}.report_.mode",
        "reason": f"{GIMBAL}.report_.last_disable_reason",
        "gate": f"{SAFETY}.report_.state",
        "request": f"{GIMBAL}.capture_.control_.request",
        "decimation": f"{GIMBAL}.capture_.control_.decimation",
        "count": f"{GIMBAL}.capture_.control_.count",
        "capture": f"{CAPTURE}._M_elems[0]",
        "mass": f"{GIMBAL}.config_.parameters.chain.links._M_elems[{joints - 1}].mass_kg",
        "inertia": f"{GIMBAL}.config_.parameters.inertia",
    }
    return target.addresses(args.gdb, args.elf, names), joints


def write_command(a: dict[str, int], values: dict[str, float]) -> list[str]:
    lines = []
    for name in COMMAND:
        value = values.get(name, 0)
        word = f2u(float(value)) if name in FLOATS else int(value)
        lines.append(f"mww {a[name]:#x} {word:#x}")
    lines += [
        f"set next [expr {{([read_memory {a['sequence']:#x} 32 1] + 1) & 0xffffffff}}]",
        f"mww {a['sequence']:#x} $next",
    ]
    return lines


def excite_script(
    a: dict[str, int], values: dict[str, float], seconds: float, words: int
) -> str:
    """检查 → 开录 → 发起 → 等结束 → 读录制。结果行：R 结果 起点 峰值角速度 峰值行程，D 偏移 数据。"""
    total = capture.CAPACITY * words
    summary = " ".join(
        f"[read_memory {a[name]:#x} 32 1]"
        for name in ("start", "peak_rate", "peak_travel")
    )
    wait_ms = int(1000 * max(seconds, capture.CAPACITY / 1000)) + 500
    return "\n".join(
        [
            "proc run_all {} {",
            f"if {{[read_memory {a['gate']:#x} 8 1] != 1}} {{ error GATE_LOCKED }}",
            f"if {{[read_memory {a['mode']:#x} 8 1] != 2}} {{",
            f"  if {{[read_memory {a['reason']:#x} 8 1] == {UNCALIBRATED}}} {{ error UNCALIBRATED }}",
            "  error NOT_RUNNING",
            "}",
            f"mww {a['decimation']:#x} 1",
            f"mww {a['request']:#x} {capture.CAPACITY}",
            *write_command(a, values),
            "set t0 [ms]",
            "while 1 {",
            f"  set done [expr {{[read_memory {a['applied']:#x} 32 1] == $next}}]",
            f"  set result [read_memory {a['result']:#x} 32 1]",
            f"  set count [read_memory {a['count']:#x} 32 1]",
            f"  if {{$done && $result > 2 && $count >= {capture.CAPACITY}}} {{ break }}",
            f"  if {{[ms] - $t0 > {wait_ms}}} {{ error TIMEOUT }}",
            "  sleep 20",
            "}",
            f'echo "R $result {summary}"',
            f"for {{set i 0}} {{$i < {total}}} {{incr i {CHUNK_WORDS}}} {{",
            f"  set m [expr {{{total} - $i}}]; if {{$m > {CHUNK_WORDS}}} {{ set m {CHUNK_WORDS} }}",
            f'  echo "D $i [read_memory [expr {{{a["capture"]:#x} + 4 * $i}}] 32 $m]"',
            "}",
            "}",
            'if {[catch run_all message]} { echo "ERR $message" }',
        ]
    )


def model_meta(args: argparse.Namespace, a: dict[str, int], joints: int) -> dict:
    """板上在用的模型参数：最后一个刚体的质量，等效惯量（步兵是随折叠电机角变的表）。"""
    size = target.sizes(args.gdb, args.elf, [f"{GIMBAL}.config_.parameters.inertia"])[0]
    text = target.run_tcl(
        args,
        f'echo "M [read_memory {a["mass"]:#x} 32 1] [read_memory {a["inertia"]:#x} 32 {size // 4}]"',
    )
    line = next(line for line in text.splitlines() if line.startswith("M "))
    mass, *values = (u2f(int(token, 0)) for token in line.split()[1:])
    return {"link_mass_kg": mass, **inertia_meta(values, joints)}


def inertia_meta(values: list[float], joints: int) -> dict:
    if len(values) == joints:
        return {"inertia": values}
    knots = len(values) // (joints + 1)
    rows = [values[knots + k * joints : knots + (k + 1) * joints] for k in range(knots)]
    return {"motor_rad": values[:knots], "inertia_rows": rows}


def joint_meta(model: dict, index: int, name: str) -> dict:
    """identify_gimbal.py 要的形式：常值惯量，或折叠电机随自身角度变的表。"""
    meta = {"joint": name, "link_mass_kg": model["link_mass_kg"]}
    if "inertia" in model:
        meta["model_inertia"] = model["inertia"][index]
        return meta
    column = [row[index] for row in model["inertia_rows"]]
    # 步兵的 pitch 在展开位摆、其余在收起位摆：取收起位的值；pitch 的惯量与折叠无关，表里各行一样
    meta["model_inertia"] = column[0]
    if name == "fold":
        meta["inertia_table"] = {"angle_rad": model["motor_rad"], "inertia": column}
    return meta


def parse(stdout: str, words: int) -> tuple[int, list[float], list[list[float]]]:
    data: list[int] = []
    result: tuple[int, list[float]] | None = None
    for line in stdout.splitlines():
        if line.startswith("ERR"):
            reason = line.split(maxsplit=1)[-1]
            raise SystemExit("中止：" + MESSAGES.get(reason, reason))
        if line.startswith("R "):
            code, *rest = (int(token, 0) for token in line.split()[1:])
            result = code, [u2f(value) for value in rest]
        if line.startswith("D "):
            data += [int(token, 0) for token in line.split()[2:]]
    if result is None or len(data) != capture.CAPACITY * words:
        raise SystemExit(f"录制没读全（{len(data)} 字）：\n{stdout[-1500:]}")
    raw = struct.pack(f"<{len(data)}I", *data)
    layout = struct.Struct(f"<3I{words - 3}f")
    return (*result, [list(sample) for sample in layout.iter_unpack(raw)])


def excite(
    args: argparse.Namespace,
    a: dict[str, int],
    joints: int,
    values: dict[str, float],
    seconds: float,
) -> tuple[bool, list[list[float]]]:
    words = capture.words_per_sample(joints)
    script = excite_script(a, values, seconds, words)
    if args.dry_run:
        print(script)
        return True, []
    code, (start, rate, travel), rows = parse(target.run_tcl(args, script), words)
    text = capture.RESULTS[code] if code < len(capture.RESULTS) else str(code)
    print(
        f"{text}：起点 {start:+.3f} rad，最高 {rate:.2f} rad/s，最远 {travel:.3f} rad"
    )
    return code == capture.COMPLETED, rows


def pulse_verdict(
    rows: list[list[float]], joints: int, joint: str, torque: float
) -> tuple[bool, str]:
    """力矩脉冲之后关节往哪边动：与力矩同号才能闭环。"""
    column = capture.header(joints).index(f"{joint}_angle")
    active = [k for k, row in enumerate(rows) if row[2] == 2]
    if not active:
        return False, "录制里没有脉冲"
    # 脉冲结束后 20 ms 内的位移：静摩擦大时看不出来就加大力矩
    end = min(active[-1] + 20, len(rows) - 1)
    moved = rows[end][column] - rows[active[0]][column]
    if abs(moved) < 0.003:
        return False, f"几乎没动（{moved:+.4f} rad）：加大 --torque 或 --ms 再试"
    if moved * torque > 0.0:
        return True, f"力矩与角度同号（{moved:+.4f} rad）：可以闭环"
    return (
        False,
        f"力矩与角度反号（{moved:+.4f} rad）：不能闭环，先查电调协议的力矩方向",
    )


def run_pulse(args: argparse.Namespace, a: dict[str, int], joints: int) -> int:
    index = capture.JOINTS[joints].index(args.joint)
    if joints == 4 and args.joint == "pitch":
        print(
            "步兵的 pitch：手先把折叠扶到展开位、枪管扶平（折叠不在展开位时固件拒绝）"
        )
    values = {
        "limp": 1,
        "joint": index,
        "waveform": capture.TORQUE_PULSE,
        "amplitude": args.torque,
        "period_s": args.ms / 1000.0,
        "cycles": 1,
        "abort_rate": args.abort_rate,
        "abort_travel": args.abort_travel,
    }
    passed, rows = excite(args, a, joints, values, args.ms / 1000.0)
    if not rows:
        return 0 if passed else 1
    passed, text = pulse_verdict(rows, joints, args.joint, args.torque)
    print(text)
    return 0 if passed else 1


def run_swing(args: argparse.Namespace, a: dict[str, int], joints: int) -> int:
    index = capture.JOINTS[joints].index(args.joint)
    model = {} if args.dry_run else model_meta(args, a, joints)
    paths = []
    if joints == 4 and args.joint == "pitch":
        print(
            "步兵的 pitch：先拨第四个拨杆展开，等 report_.lock 变成 LOCKED 再摆（不然固件拒绝）"
        )
    for swing in capture.PRESETS[args.joint]:
        amplitude = swing.amplitude * args.scale
        values = {
            "joint": index,
            "waveform": swing.waveform,
            "amplitude": amplitude,
            "period_s": swing.period_s,
            "cycles": swing.cycles,
            "abort_rate": args.abort_rate,
            "abort_travel": abs(amplitude) + MARGIN_TRAVEL,
        }
        kind = "匀速往返" if swing.steady else "摆动"
        print(
            f"{args.joint} {swing.name}（{kind}）：{amplitude:+.2f} rad，{swing.period_s} s，最高 {swing.peak_rate * args.scale:.2f} rad/s"
        )
        passed, rows = excite(args, a, joints, values, swing.seconds)
        if not passed:
            return 1
        if rows:
            path = args.out / f"{args.joint}_{swing.name}.csv"
            meta = {**joint_meta(model, index, args.joint), **swing.meta(amplitude)}
            capture.write_csv(path, joints, rows, meta)
            paths.append(str(path))
    if paths:
        print("拟合：tool/control/identify_gimbal.py " + " ".join(paths))
    return 0


def run_limp(args: argparse.Namespace, a: dict[str, int]) -> int:
    script = "\n".join(write_command(a, {"limp": int(args.state == "on")}))
    script += (
        f'\nsleep 50\necho "L $next [read_memory {a["applied"]:#x} 32 1] '
        f'[read_memory {a["actual_limp"]:#x} 32 1] [read_memory {a["result"]:#x} 32 1]"'
    )
    if args.dry_run:
        print(script)
        return 0
    text = target.run_tcl(args, script)
    reply = next(
        (line.split()[1:] for line in text.splitlines() if line.startswith("L ")), []
    )
    if len(reply) != 4:
        print("未读到松开状态，不能确认命令生效")
        return 1
    try:
        sequence, applied, on, result = (int(word, 0) for word in reply)
    except ValueError:
        print("松开状态回读无效，不能确认命令生效")
        return 1
    if sequence != applied:
        print("固件尚未确认这条命令")
        return 1
    if on != int(args.state == "on") or (not on and result == capture.TRACKING_LOST):
        print(
            "命令未生效",
            capture.RESULTS[result] if 0 <= result < len(capture.RESULTS) else result,
        )
        return 1
    print(
        "已松开：全部关节 0 力矩（先扶住枪管再放开安全门）"
        if on
        else "已恢复闭环：安全门放开时从当前角度保持"
    )
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    target.add_arguments(parser)
    parser.add_argument("--dry-run", action="store_true", help="只解析 ELF、打印脚本")
    commands = parser.add_subparsers(dest="command", required=True)
    limp = commands.add_parser("limp", help="松开或恢复")
    limp.add_argument("state", choices=("on", "off"))
    pulse = commands.add_parser("pulse", help="松开时给一个力矩脉冲，核对力矩方向")
    pulse.add_argument(
        "--torque", type=float, help="N·m，关节侧；默认按关节取 gimbal_capture.PULSES"
    )
    pulse.add_argument("--ms", type=int, help="脉冲时长，默认同上")
    pulse.add_argument("--abort-travel", type=float, default=0.4)
    swing = commands.add_parser(
        "swing", help="走预设的慢、快两段摆动与两段匀速往返并录制"
    )
    swing.add_argument(
        "--scale", type=float, default=1.0, help="幅度缩放，第一次用 0.3"
    )
    swing.add_argument("--out", type=target.Path, default=target.Path("build/ident"))
    for item in (pulse, swing):
        item.add_argument("--joint", required=True, choices=capture.JOINTS[4])
        item.add_argument("--abort-rate", type=float, default=6.0)
    args = parser.parse_args()
    if args.command == "pulse":
        torque, ms = capture.PULSES[args.joint]
        args.torque = torque if args.torque is None else args.torque
        args.ms = ms if args.ms is None else args.ms
    if args.command == "pulse" and not (
        0.0 < abs(args.torque) <= 1.5 and 5 <= args.ms <= 200
    ):
        parser.error("--torque 取 ±1.5 N·m 以内，--ms 取 5–200")
    if args.command == "swing" and not 0.0 < args.scale <= 1.0:
        parser.error("--scale 取 (0, 1]")
    a, joints = resolve(args)
    if args.command == "limp":
        return run_limp(args, a)
    if args.joint not in capture.JOINTS[joints]:
        parser.error(f"这个固件的关节是 {'、'.join(capture.JOINTS[joints])}")
    return (run_pulse if args.command == "pulse" else run_swing)(args, a, joints)


if __name__ == "__main__":
    sys.exit(main())

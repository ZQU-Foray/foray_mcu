#!/usr/bin/env python3
"""云台关节的方向、零点与行程标定：按提示用手摆关节，读编码器，给出要填进 params.hpp 的值。

只读目标，不会让关节转。前提：关节没有力矩——安全门锁着，或先 `gimbal_ident_probe.py ... limp on`。
用于哨兵 DualYawGimbal 与步兵 FoldGimbal（DM-MC02）。标定过程中不要断电、不要复位（圈数从上电累计）。

步骤：摆零位 → 每个关节往正方向转一点 → 摆到两头的限位 → 回零位复查。
现在 params.hpp 里填的方向和零点对不对都没关系：先换算回电机角再算。

    joint_calibrate.py --elf <固件.elf> --serial <序列号>
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass

import gimbal_target as target
from gimbal_target import GIMBAL, JOINTS, u2f

import gimbal_capture as capture  # isort: skip  在 tool/control，路径由 gimbal_target 加

SAMPLES = 20
INTERVAL_MS = 20
STILL_RAD = 0.01  # 一次读数里的抖动上限
MINIMUM_MOVE_RAD = 0.1
REPEAT_RAD = 0.03  # 回零位的重复性
TURN_MARGIN = 0.9  # 电机行程不超过 0.9 圈，上电才认得准是哪一圈
LIMIT_MARGIN_RAD = 0.05
NAMES = {
    "big_yaw": "大 yaw",
    "small_yaw": "小 yaw",
    "fold": "折叠电机",
    "pitch": "pitch",
}
POSITIVE = {
    "big_yaw": "向左转（俯视逆时针）",
    "small_yaw": "向左转（俯视逆时针）",
    "fold": "往抬起（展开）的方向转",
    "pitch": "把枪管往下压（低头）",
}
ZERO_POSE = {
    3: "枪管朝正前方（与车头同向）、水平",
    4: "折叠完全收起，枪管朝正前方（与车头同向）、水平",
}
UNLIMITED = ("big_yaw",)
GIMBAL_HINT = "云台在出力：先锁上安全门，或 gimbal_ident_probe.py ... limp on"


@dataclass(frozen=True)
class Mechanics:
    direction: int
    gear_ratio: float
    zero_offset_rad: float

    def motor(self, joint_rad: float) -> float:
        """关节角 → 电机输出轴角（固件里换算的逆）。"""
        return self.zero_offset_rad + self.direction * self.gear_ratio * joint_rad


@dataclass(frozen=True)
class Result:
    direction: int
    zero_offset_rad: float
    minimum_rad: float | None = None
    maximum_rad: float | None = None

    @property
    def center_rad(self) -> float:
        if self.minimum_rad is None or self.maximum_rad is None:
            return 0.0
        return 0.5 * (self.minimum_rad + self.maximum_rad)


def solve(
    gear_ratio: float,
    zero: float,
    positive: float,
    limits: tuple[float, float] | None,
) -> Result:
    """输入都是电机角（上电后连续累计）。零点收进 [0, 2π)。数据不合理时抛 ValueError。"""
    move = positive - zero
    if abs(move) / gear_ratio < MINIMUM_MOVE_RAD:
        raise ValueError(
            f"往正方向只转了 {abs(move) / gear_ratio:.3f} rad，太小，重做这一步"
        )
    direction = 1 if move > 0.0 else -1
    offset = zero % (2.0 * math.pi)
    if limits is None:
        return Result(direction, offset)
    low, high = sorted(direction * (value - zero) / gear_ratio for value in limits)
    if not low - LIMIT_MARGIN_RAD <= 0.0 <= high + LIMIT_MARGIN_RAD:
        raise ValueError(f"零位不在两个限位之间（{low:+.3f}…{high:+.3f} rad），重做")
    if (high - low) * gear_ratio > TURN_MARGIN * 2.0 * math.pi:
        raise ValueError(
            f"电机行程 {(high - low) * gear_ratio:.2f} rad 接近或超过一圈：上电时认不出是哪一圈，机构要改"
        )
    return Result(direction, offset, low, high)


class Reader:
    """板上的一组关节：角度平均值与机构参数。只读。"""

    def __init__(
        self,
        args: argparse.Namespace,
        joints: list[str],
        torques: list[str],
        names: list[str],
        hint: str,
    ) -> None:
        self.args, self.names, self.hint = args, names, hint
        self.count = len(joints)
        table = {}
        for k, (joint, torque) in enumerate(zip(joints, torques)):
            table[f"position{k}"] = f"{joint}.state_.position_rad"
            table[f"online{k}"] = f"{joint}.state_.online"
            table[f"torque{k}"] = torque
            for field in ("direction", "gear_ratio", "zero_offset_rad"):
                table[f"{field}{k}"] = f"{joint}.mechanics_.{field}"
        self.addresses = target.addresses(args.gdb, args.elf, table)

    def read(self) -> tuple[list[float], list[Mechanics]]:
        a, joints = self.addresses, range(self.count)

        def words(names: list[str], bits: int = 32) -> str:
            return " ".join(f"[read_memory {a[name]:#x} {bits} 1]" for name in names)

        fields = ("direction", "gear_ratio", "zero_offset_rad")
        script = [
            f'echo "O {words([f"online{k}" for k in joints], 8)}"',
            f'echo "C {words([f"{field}{k}" for k in joints for field in fields])}"',
            f"for {{set i 0}} {{$i < {SAMPLES}}} {{incr i}} {{",
            f'  echo "P {words([f"position{k}" for k in joints])}"',
            f'  echo "T {words([f"torque{k}" for k in joints])}"',
            f"  sleep {INTERVAL_MS}",
            "}",
        ]
        text = target.run_tcl(self.args, "\n".join(script))
        return decode(text, self.names, self.hint)


class Target(Reader):
    """云台固件的全部关节。"""

    def __init__(self, args: argparse.Namespace) -> None:
        size, element = target.sizes(
            args.gdb, args.elf, [JOINTS, f"{JOINTS}._M_elems[0]"]
        )
        count = size // element
        if count not in capture.JOINTS:
            raise SystemExit(f"不认识的云台：{count} 个关节")
        torque = f"{GIMBAL}.report_.torque_newton_meter._M_elems"
        super().__init__(
            args,
            [f"{JOINTS}._M_elems[{k}]" for k in range(count)],
            [f"{torque}[{k}]" for k in range(count)],
            [NAMES[joint] for joint in capture.JOINTS[count]],
            GIMBAL_HINT,
        )


def decode(
    stdout: str, names: list[str], hint: str
) -> tuple[list[float], list[Mechanics]]:
    count = len(names)
    rows: dict[str, list[list[int]]] = {"O": [], "C": [], "P": [], "T": []}
    for line in stdout.splitlines():
        tag, _, rest = line.partition(" ")
        if tag in rows:
            rows[tag].append([int(token, 0) for token in rest.split()])
    if not rows["O"] or not rows["C"] or len(rows["P"]) != SAMPLES:
        raise SystemExit("没读到关节：\n" + stdout[-1500:])
    mechanics = []
    for k in range(count):
        direction, gear, zero = rows["C"][0][3 * k : 3 * k + 3]
        sign = -1 if direction >> 31 else 1
        mechanics.append(Mechanics(sign, u2f(gear), u2f(zero)))
    positions = [[u2f(word) for word in row] for row in rows["P"]]
    torques = [[u2f(word) for word in row] for row in rows["T"]]
    online = [word != 0 for word in rows["O"][0]]
    return average(online, positions, torques, mechanics, names, hint), mechanics


def average(
    online: list[bool],
    positions: list[list[float]],
    torques: list[list[float]],
    mechanics: list[Mechanics],
    names: list[str],
    hint: str,
) -> list[float]:
    """一次读数 → 各电机的平均角。离线、在出力时退出；没停稳抛 ValueError。"""
    offline = [name for name, value in zip(names, online) if not value]
    if offline:
        raise SystemExit(
            "没有反馈：" + "、".join(offline) + "（24 V、CAN 线、电调 ID）"
        )
    if any(value != 0.0 for row in torques for value in row):
        raise SystemExit(hint)
    means = []
    for k, name in enumerate(names):
        values = [row[k] for row in positions]
        if max(values) - min(values) > STILL_RAD:
            raise ValueError(f"{name} 还在动，停稳了再读")
        means.append(mechanics[k].motor(sum(values) / len(values)))
    return means


def ask(board: Reader, text: str) -> tuple[list[float], list[Mechanics]]:
    """提示一步，回车后读数；没停稳就再来一次。"""
    while True:
        input(f"\n{text}\n  摆好停稳后按回车…")
        try:
            return board.read()
        except ValueError as error:
            print(f"  {error}")


def calibrate(board: Reader) -> tuple[list[Result], list[Mechanics]]:
    joints = capture.JOINTS[board.count]
    zero, mechanics = ask(board, f"零位：{ZERO_POSE[board.count]}")
    results = []
    for k, joint in enumerate(joints):
        while True:
            positive, _ = ask(
                board, f"{NAMES[joint]}：{POSITIVE[joint]}，转 10°–40°，别的关节不管"
            )
            limits = None
            if joint not in UNLIMITED:
                first, _ = ask(board, f"{NAMES[joint]}：转到一头的限位（含线缆允许的）")
                second, _ = ask(board, f"{NAMES[joint]}：转到另一头的限位")
                limits = first[k], second[k]
            try:
                results.append(
                    solve(mechanics[k].gear_ratio, zero[k], positive[k], limits)
                )
                break
            except ValueError as error:
                print(f"  {error}")
    again, _ = ask(board, "复查：全部回到零位")
    for k, joint in enumerate(joints):
        error = (again[k] - zero[k]) / mechanics[k].gear_ratio
        # 大 yaw 可能多转了整圈，只看圈内
        turn = 2.0 * math.pi / mechanics[k].gear_ratio
        error -= turn * round(error / turn)
        note = (
            "" if abs(error) <= REPEAT_RAD else "  ← 太大：零位没摆准或皮带跳齿，重做"
        )
        print(f"  {NAMES[joint]} 回零位差 {error:+.4f} rad{note}")
    return results, mechanics


def format_params(joints: tuple[str, ...], results: list[Result]) -> str:
    lines = ["填进 params.hpp 的 GIMBAL_MECHANICS："]
    for k, (joint, r) in enumerate(zip(joints, results)):
        lines.append(f"    // {NAMES[joint]}")
        lines.append(f"    p[{k}].direction = {r.direction};")
        lines.append(f"    p[{k}].zero_offset_rad = {r.zero_offset_rad:.5f}F;")
        if joint not in UNLIMITED:
            lines.append(f"    p[{k}].travel_center_rad = {r.center_rad:.2f}F;")
    lines.append(f"实测行程（两头各收 {LIMIT_MARGIN_RAD} rad 再填进关节范围）：")
    for joint, r in zip(joints, results):
        if r.minimum_rad is not None and r.maximum_rad is not None:
            lines.append(
                f"    {NAMES[joint]} {r.minimum_rad:+.3f}…{r.maximum_rad:+.3f} rad"
            )
    lines.append(
        "再把 GIMBAL 里的 p.joints_calibrated 改成 true（还是 false 时云台不出力，报 UNCALIBRATED）。"
    )
    lines.append("改完重新编译、烧录，再摆一次零位：report_.joint_rad 应该都接近 0。")
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    target.add_arguments(parser)
    board = Target(parser.parse_args())
    results, _ = calibrate(board)
    print("\n" + format_params(capture.JOINTS[board.count], results))
    return 0


if __name__ == "__main__":
    sys.exit(main())

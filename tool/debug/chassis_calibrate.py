#!/usr/bin/env python3
"""底盘的电调 ID、方向与舵零位标定：架空，按提示用手转轮子，读编码器，给出要填进 params.hpp 的值。

只读目标，不会让关节转。前提：安全门锁着（总开关关）。标定过程中不要断电、不要复位。
哨兵（全向轮，DM-MC01）只有四个轮；步兵（舵轮，DM-MC02）先标四个舵再标四个轮。

哪个电调 ID 装在哪个位置也由它认：转左上轮时哪一路编码器在动，左上轮就是哪个 ID。
现在 params.hpp 里填的对不对都没关系。标完重新烧录，用 chassis_ident_probe.py 的力矩脉冲再核对一遍方向。

    chassis_calibrate.py --board dm_mc01 --elf <哨兵底盘.elf>
    chassis_calibrate.py --board dm_mc02 --elf <步兵底盘.elf>
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass

import gimbal_target as target
from joint_calibrate import Reader, ask

POSITIONS = ("左上", "左下", "右下", "右上")  # 代码里的角位顺序，车头在左上与右上之间
WHEELS = "'(anonymous namespace)::g_wheels'"
STEERS = "'(anonymous namespace)::g_steers'"
CHASSIS = "'(anonymous namespace)::g_chassis'"
DRIVERS = (
    "'(anonymous namespace)::g_dji_can_1'",
    "'(anonymous namespace)::g_dji_can_2'",
)
HINT = "底盘在出力：先把遥控器总开关关上"
WHEEL_MOVE_RAD = 1.5  # 至少转约四分之一圈
STEER_MOVE_RAD = 0.1
SHARE = 0.3  # 别的关节动得超过它的这么多倍，就分不清转的是哪个
OMNI_TURN = "站在车外、面对这个轮子，顺时针转半圈以上（四个轮都这样转，车会原地左转）"
SWERVE_TURN = "往前进的方向转半圈以上（轮子朝上的一侧往车头走）"


@dataclass(frozen=True)
class Found:
    esc_id: int
    direction: int
    zero_offset_rad: float = 0.0


def moved(before: list[float], after: list[float], minimum: float) -> tuple[int, int]:
    """哪一路动了、往哪边（电机角）。没动够或不止一路在动时抛 ValueError。"""
    changes = [b - a for a, b in zip(before, after)]
    order = sorted(range(len(changes)), key=lambda k: -abs(changes[k]))
    first, second = order[0], order[1]
    if abs(changes[first]) < minimum:
        raise ValueError(f"最多只转了 {abs(changes[first]):.2f} rad，太小，重做这一步")
    if abs(changes[second]) > SHARE * abs(changes[first]):
        raise ValueError("不止一个在动，按住别的轮子重做这一步")
    return first, 1 if changes[first] > 0.0 else -1


def identify(
    board: Reader,
    ids: list[int],
    offset: int,
    name: str,
    action: str,
    minimum: float,
    zeros: list[float] | None,
) -> list[Found]:
    """逐个位置转一下，认出 ID 与方向。offset：这一组关节在 board 里从第几个开始。"""
    results: list[Found] = []
    used: list[int] = []
    part = slice(offset, offset + len(POSITIONS))
    before, _ = ask(board, f"{name}：都停稳，先记一遍")
    for position in POSITIONS:
        while True:
            after, _ = ask(board, f"{position}{name}：{action}")
            try:
                index, direction = moved(before[part], after[part], minimum)
                if index in used:
                    raise ValueError("和前面某个位置是同一个电机，看清位置重做")
            except ValueError as error:
                print(f"  {error}")
                before = after
                continue
            before = after
            break
        used.append(index)
        zero = 0.0 if zeros is None else zeros[index] % (2.0 * math.pi)
        results.append(Found(ids[offset + index], direction, zero))
        print(f"  {position}{name}：电调 ID {ids[offset + index]}，方向 {direction:+d}")
    return results


def calibrate(board: Reader, ids: list[int]) -> dict[str, list[Found]]:
    """ids：固件里现在各关节对应的电调 ID，次序同 board 的关节。"""
    if board.count == len(POSITIONS):
        return {"WHEEL": identify(board, ids, 0, "轮", OMNI_TURN, WHEEL_MOVE_RAD, None)}
    zeros, _ = ask(
        board, "舵零位：四个舵摆正，直尺靠在同侧前后两轮的端面上，与车架平行"
    )
    steers = identify(
        board,
        ids,
        len(POSITIONS),
        "舵",
        "从车顶看逆时针转 10°–40°，别的舵不动",
        STEER_MOVE_RAD,
        zeros[len(POSITIONS) :],
    )
    wheels = identify(
        board,
        ids,
        0,
        "轮",
        "先把四个舵摆回零位；" + SWERVE_TURN,
        WHEEL_MOVE_RAD,
        None,
    )
    return {"WHEEL": wheels, "STEER": steers}


def format_params(results: dict[str, list[Found]]) -> str:
    lines = ["填进 params.hpp："]
    for group, found in results.items():
        ids = ", ".join(f"{item.esc_id}U" for item in found)
        lines.append(f"  {group}_ESC_ID{{{ids}}};")
        lines.append(f"  {group}_MECHANICS：")
        for k, (position, item) in enumerate(zip(POSITIONS, found)):
            lines.append(f"    p[{k}].direction = {item.direction}; // {position}")
            if group == "STEER":
                lines.append(
                    f"    p[{k}].zero_offset_rad = {item.zero_offset_rad:.5f}F;"
                )
    lines.append(
        "改完重新编译、烧录，再用 chassis_ident_probe.py 给力矩脉冲，核对方向同号。"
    )
    return "\n".join(lines)


def connect(args: argparse.Namespace) -> tuple[Reader, list[int]]:
    """从 ELF 认出是哪种底盘，读出现在的电调 ID。"""
    total = target.sizes(args.gdb, args.elf, [f"{CHASSIS}.command_.mode"])[0] // 4
    groups = [WHEELS] if total == len(POSITIONS) else [WHEELS, STEERS]
    if total != len(POSITIONS) * len(groups):
        raise SystemExit(f"不认识的底盘：{total} 个关节")
    joints = [f"{g}._M_elems[{k}]" for g in groups for k in range(len(POSITIONS))]
    names = [f"{p}{n}" for n in ("轮", "舵")[: len(groups)] for p in POSITIONS]
    torque = f"{CHASSIS}.report_.axes._M_elems"
    board = Reader(
        args,
        joints,
        [f"{torque}[{k}].output_newton_meter" for k in range(total)],
        names,
        HINT,
    )
    addresses = target.addresses(
        args.gdb,
        args.elf,
        {
            f"id{k}": f"{DRIVERS[k // 4]}.config_.motors._M_elems[{k % 4}].device_id"
            for k in range(total)
        },
    )
    words = " ".join(f"[read_memory {a:#x} 8 1]" for a in addresses.values())
    text = target.run_tcl(args, f'echo "I {words}"')
    line = next(line for line in text.splitlines() if line.startswith("I "))
    return board, [int(token, 0) for token in line.split()[1:]]


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    target.add_arguments(parser)
    parser.add_argument(
        "--board",
        choices=tuple(target.SETUPS),
        required=True,
        help="哨兵底盘 dm_mc01，步兵底盘 dm_mc02",
    )
    board, ids = connect(parser.parse_args())
    print("\n" + format_params(calibrate(board, ids)))
    return 0


if __name__ == "__main__":
    sys.exit(main())

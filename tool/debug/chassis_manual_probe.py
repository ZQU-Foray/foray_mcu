#!/usr/bin/env python3
"""底盘单关节手动出力：给一个关节写力矩、转速或位置目标，保持若干秒，期间按时续租，结束清零。

底盘的手动指令有租期（profile 的 `manual_lease_us`，300 ms）：调试器不把 `command_.sequence` 周期地加 1，
板上就作废，所以在 EmberProbe 里手写只能动 0.3 s。要手动转一个关节看方向、看反馈就用本脚本：

- 被测关节按 --mode 出力，其余关节 0 力矩；每 100 ms 续租一次（只加 sequence，内容不变）；
- |转速| 超过 --abort、板上作废了手动指令（安全门锁过）、或到了 --seconds，就停；
- 不论怎样结束，最后都写 enable = 0、模式与目标清零（sequence 加 1 生效）。中途拔掉调试器的，
  板上在租期到了以后自己停。
- 地址由 gdb 从 ELF 离线算出，ELF 必须是板上正在跑的那一个（与 chassis_ident_probe.py 相同）。

用法（车架空）：
    chassis_manual_probe.py --elf <底盘.elf> --joint wheel1 --mode speed --target 1.0 --seconds 5 --abort 5
    chassis_manual_probe.py --board dm_mc01 --elf <哨兵底盘.elf> --joint wheel2 --mode torque --target 0.3 --abort 8
    chassis_manual_probe.py ... --dry-run          # 只解析 ELF，打印脚本，不连目标
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import chassis_ident_probe as ident  # 同目录：地址解析与公用的 Tcl
from gimbal_target import SETUPS

MODES = {"torque": 0, "speed": 1, "position": 2}


def build_tcl(a: dict[str, int], joint: int, args: argparse.Namespace) -> str:
    target = a["target"] + 4 * joint
    lines = ident.preamble(a, joint, args.abort)
    lines += [
        "proc run_all {} {",
        f'    if {{[read_memory {a["gate"]:#x} 8 1] == 0}} {{ error GATE_LOCKED }}',
        "    clear_all",
        f"    mww {a['mode'] + 4 * joint:#x} {MODES[args.mode]}",
        f"    mww {target:#x} {ident.f2u(args.target):#x}",
        f"    mww {a['enable']:#x} 1",
        "    bump",
        f"    wait_until [ms] {round(args.seconds * 1000)}",
        "}",
        'if {[catch run_all message]} { echo "ERR $message" } else { echo "DONE" }',
        "clear_all",
        "bump",
        "shutdown",
    ]
    return "\n".join(lines) + "\n"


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
    parser.add_argument("--mode", choices=tuple(MODES), required=True)
    parser.add_argument(
        "--target", type=float, required=True, help="N·m / rad/s / rad（关节侧）"
    )
    parser.add_argument("--seconds", type=float, default=3.0, help="保持多久（s）")
    parser.add_argument(
        "--abort", type=float, required=True, help="|转速| 超过它立即清零（rad/s）"
    )
    parser.add_argument("--gdb", default="arm-none-eabi-gdb")
    parser.add_argument("--openocd", default="openocd")
    parser.add_argument("--dry-run", action="store_true", help="只解析 ELF，打印脚本")
    args = parser.parse_args()

    if not 0.0 < args.abort <= 40.0:
        parser.error("--abort 取 (0, 40] rad/s")
    if not 0.0 < args.seconds <= 60.0:
        parser.error("--seconds 取 (0, 60]")
    if args.mode == "torque" and not abs(args.target) <= 3.0:
        parser.error("力矩取 [-3, 3] N·m")
    if args.mode == "speed" and not abs(args.target) < args.abort:
        parser.error("转速目标要小于 --abort")
    joint = ident.joint_index(args.joint)
    addresses = ident.resolve(args.gdb, args.elf, joint)
    script_text = build_tcl(addresses, joint, args)
    if args.dry_run:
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
    for line in result.stdout.splitlines():
        if line.startswith("ERR"):
            reason = line.split(maxsplit=1)[-1]
            print("中止：" + ident.MESSAGES.get(reason, reason))
            return 1
        if line == "DONE":
            print(
                f"{args.joint} 按 {args.mode} {args.target:g} 保持了 {args.seconds:g} s，已清零"
            )
            return 0
    print(result.stdout[-3000:])
    return 2


if __name__ == "__main__":
    sys.exit(main())

"""云台、底盘固件的 SWD 读写公共部分：gdb 从 ELF 取地址（不连目标），OpenOCD 不停核读写。

ELF 必须是板上正在跑的那一个；只写对齐的 32 位量。
"""

from __future__ import annotations

import argparse
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent / "control")]
import bringup_probe as probe  # 同目录的工具：gdb 取地址、OpenOCD 的默认配置

GIMBAL = "'(anonymous namespace)::g_gimbal'"
CAPTURE = "'(anonymous namespace)::g_gimbal_capture'"
JOINTS = "'(anonymous namespace)::g_gimbal_joints'"
SAFETY = "'(anonymous namespace)::g_safety_gate'"


SETUPS = {
    "dm_mc02": probe.DEFAULT_SETUP,
    # OpenOCD 0.12 不认识 STM32C5，按内存访问端口直接读写（同 dm_mc01_probe.py；内核在 AP1）
    "dm_mc01": [
        item
        for command in (
            "source [find interface/cmsis-dap.cfg]",
            "transport select swd",
            "adapter speed 1000",
            "reset_config none",
            "swd newdap chip cpu -expected-id 0",
            "dap create chip.dap -chain-position chip.cpu",
            "target create chip.mem mem_ap -dap chip.dap -ap-num 1",
        )
        for item in ("-c", command)
    ],
}


def f2u(value: float) -> int:
    return struct.unpack("<I", struct.pack("<f", value))[0]


def u2f(value: int) -> float:
    return struct.unpack("<f", struct.pack("<I", value & 0xFFFFFFFF))[0]


def add_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument(
        "--elf", type=Path, required=True, help="板上正在运行的固件 ELF"
    )
    parser.add_argument("--serial", help="调试器序列号（接了几个调试器时必给）")
    parser.add_argument("--gdb", default="arm-none-eabi-gdb")
    parser.add_argument("--openocd", default="openocd")


def addresses(gdb: str, elf: Path, names: dict[str, str]) -> dict[str, int]:
    outputs = probe.gdb_query(
        gdb, elf, [f"print/x &({expression})" for expression in names.values()]
    )
    result = {}
    for (name, expression), text in zip(names.items(), outputs):
        match = re.search(r"0x[0-9a-fA-F]+", text)
        if match is None:
            raise SystemExit(f"gdb 取不到 {expression}：{text.strip()}（ELF 对不对？）")
        result[name] = int(match.group(0), 16)
    return result


def sizes(gdb: str, elf: Path, expressions: list[str]) -> list[int]:
    outputs = probe.gdb_query(gdb, elf, [f"print sizeof({e})" for e in expressions])
    result = []
    for expression, text in zip(expressions, outputs):
        match = re.search(r"= (\d+)", text)
        if match is None:
            raise SystemExit(f"gdb 取不到 {expression} 的大小：{text.strip()}")
        result.append(int(match.group(1)))
    return result


def run_tcl(args: argparse.Namespace, script: str) -> str:
    """在 OpenOCD 里跑一段脚本，返回它的输出。脚本只用 ASCII（Windows 上输出编码不定）。"""
    with tempfile.NamedTemporaryFile(
        "w", suffix=".tcl", delete=False, encoding="ascii"
    ) as handle:
        handle.write("init\n" + script + "\nshutdown\n")
    setup = list(SETUPS[getattr(args, "board", "dm_mc02")])
    if args.serial:
        setup += ["-c", f"adapter serial {args.serial}"]
    try:
        result = subprocess.run(
            [args.openocd, *setup, "-f", Path(handle.name).as_posix()],
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
            errors="replace",
        )
    finally:
        Path(handle.name).unlink(missing_ok=True)
    if "shutdown command invoked" not in result.stdout:
        raise SystemExit("OpenOCD 没有正常结束：\n" + result.stdout[-2000:])
    return result.stdout

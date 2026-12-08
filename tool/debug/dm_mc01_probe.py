#!/usr/bin/env python3
"""DM-MC01（STM32C593）bringup 固件的上板检查：不停核读出任务与外设统计，隔一段时间再读一次并判定。

- 只读：只建 DAP 与 mem_ap，不停核、不复位、不写目标内存。OpenOCD 0.12 能读 C593，不能烧录。
- 连上先读 CPUID，不是 Cortex-M33 就停：调试器会在几块板之间换着插，序列号认不出板。
- 地址与结构布局由 gdb 从 ELF 离线算出，ELF 必须是板上正在跑的那一个。
- CAN、SBUS、RS485 没接对端时计数为 0，只列出、不判定；BMI088 是外接的，接上后加 --imu 才判定。

用法：
    dm_mc01_probe.py --elf build/arm-m33-debug/firmware_bringup_dm_mc01.elf
    dm_mc01_probe.py --elf ... --imu --interval 10 --serial <调试器序列号>
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bringup_probe as probe  # 同目录的工具，复用 gdb 取地址与内存解码

ITEMS = [
    ("runner", probe.ANON.format("g_runner") + ".status_._M_elems[]"),
    ("monitor", probe.ANON.format("g_monitor") + ".report_"),
    ("imu", probe.ANON.format("g_imu_check") + ".report_"),
    ("can_1", probe.ANON.format("g_can_1") + ".report_"),
    ("can_2", probe.ANON.format("g_can_2") + ".report_"),
    ("sbus", probe.ANON.format("g_sbus") + ".report_"),
    ("link_1", probe.ANON.format("g_link_check_1") + ".report_"),
    ("link_2", probe.ANON.format("g_link_check_2") + ".report_"),
]
TASKS = ["imu", "monitor", "heartbeat", "io", "link"]  # 与组合根的任务表同序
HEARTBEAT = TASKS.index("heartbeat")
TIM5_CNT = 0x40000C24  # 时基，1 MHz
CORTEX_M33_PART = 0xD21  # CPUID 的 PARTNO
MIN_FREE_STACK_WORDS = 32


def build_tcl(regions: list[probe.Region], interval_ms: int) -> str:
    lines = [
        "init",
        'echo "CPUID [read_memory 0xE000ED00 32 1]"',
        f"if {{(([read_memory 0xE000ED00 32 1] >> 4) & 0xFFF) != {CORTEX_M33_PART}}} {{shutdown error}}",
    ]
    for sample in (0, 1):
        lines.append(f'echo "@@SAMPLE {sample}"')
        lines.append(f'echo "time W [read_memory {TIM5_CNT:#x} 32 1] [ms]"')
        lines.append('echo "fault W [read_memory 0xE000ED28 32 2]"')  # CFSR、HFSR
        for name, address, _, size in regions:
            label = name.replace("[", "\\[").replace("]", "\\]")
            words = (size + 3) // 4
            lines.append(f'echo "{label} W [read_memory {address:#x} 32 {words}]"')
        if sample == 0:
            lines.append(f"sleep {interval_ms}")
    lines.append("shutdown")
    return "\n".join(lines) + "\n"


def judge(
    first: dict, second: dict, baremetal: bool, imu: bool
) -> list[tuple[bool, str]]:
    def delta(key: str) -> int:
        return (second[key] - first[key]) & 0xFFFFFFFF

    seconds = delta("time_us") / 1e6
    ratio = delta("time_us") / (delta("host_ms") * 1000.0)
    heartbeat = delta(f"runner[{HEARTBEAT}].run_count") / seconds
    overruns = [second[f"runner[{i}].overrun_count"] for i in range(len(TASKS))]
    free = [second[f"runner[{i}].stack_free_words"] for i in range(len(TASKS))]
    longest = [second[f"runner[{i}].max_run_us"] for i in range(len(TASKS))]
    checks = [
        (second["cfsr"] == 0 and second["hfsr"] == 0, "没有 fault"),
        # 系统时钟由外部晶振锁定；余量留给两次读数的先后误差（间隔 2 s 时几毫秒）
        (abs(ratio - 1.0) < 0.003, f"时基与主机时钟之比 {ratio:.5f}"),
        (
            900 <= heartbeat <= 1100,
            f"heartbeat 任务每秒 {heartbeat:.0f} 轮（应约 1000）",
        ),
        (
            delta("monitor.received") > 0
            and second["monitor.lost"] == 0
            and second["monitor.out_of_order"] == 0,
            (
                f"monitor 收到 {delta('monitor.received')} 次心跳，丢失 {second['monitor.lost']}，"
                f"最大延迟 {second['monitor.max_latency_us']} µs"
            ),
        ),
        (
            baremetal or not any(overruns),
            f"各任务错过周期 {dict(zip(TASKS, overruns))}",
        ),
        (
            baremetal or min(free) >= MIN_FREE_STACK_WORDS,
            f"各任务剩余栈（字） {dict(zip(TASKS, free))}",
        ),
        (
            all(
                second[key]
                for key in (
                    "can_1.bus_ready",
                    "can_2.bus_ready",
                    "sbus.port_ready",
                    "link_1.port_ready",
                    "link_2.port_ready",
                )
            ),
            "两路 CAN、SBUS、两路 RS485 已启动",
        ),
        (True, f"记录：各任务单轮最长 µs {dict(zip(TASKS, longest))}"),
    ]
    if imu:
        gyro = delta("imu.gyro_samples") / seconds
        checks.append(
            (
                second["imu.ready"] and not second["imu.error"] and 900 <= gyro <= 1100,
                (
                    f"BMI088 就绪，陀螺样本每秒 {gyro:.0f}（应约 1000），"
                    f"超过延迟上限 {delta('imu.late')} 次"
                ),
            )
        )
    return checks


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--elf", type=Path, required=True, help="板上正在运行的 ELF")
    parser.add_argument("--serial", help="调试器序列号，接了几个调试器时要给")
    parser.add_argument("--gdb", default="arm-none-eabi-gdb")
    parser.add_argument("--openocd", default="openocd")
    parser.add_argument("--interval", type=float, default=2.0, help="间隔（s）")
    parser.add_argument("--imu", action="store_true", help="已接 BMI088，判定 IMU")
    args = parser.parse_args()

    regions, _ = probe.resolve(args.gdb, args.elf, ITEMS)
    commands = ["source [find interface/cmsis-dap.cfg]"]
    if args.serial:
        commands.append(f"adapter serial {args.serial}")
    commands += [
        "transport select swd",
        "adapter speed 1000",
        "reset_config none",
        "swd newdap chip cpu -expected-id 0",
        "dap create chip.dap -chain-position chip.cpu",
        "target create chip.mem mem_ap -dap chip.dap -ap-num 1",  # 内核在 AP1
    ]
    with tempfile.TemporaryDirectory() as directory:
        script = Path(directory) / "probe.tcl"
        script.write_text(
            "\n".join(commands) + "\n" + build_tcl(regions, int(args.interval * 1000)),
            encoding="utf-8",
        )
        output = subprocess.run(
            [args.openocd, "-f", str(script)],
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        ).stdout
    samples, _ = probe.parse_samples(output)
    if len(samples) != 2:
        print(output)
        cpuid = re.search(r"^CPUID (\S+)", output, re.MULTILINE)
        if cpuid:
            print(f"CPUID 是 {cpuid.group(1)}：不是 DM-MC01，或读到一半断开")
        return 2

    decoded = []
    for sample in samples:
        values = dict(zip(("time_us", "host_ms"), sample["time"]))
        values.update(zip(("cfsr", "hfsr"), sample["fault"]))
        for name, _, fields, size in regions:
            data = probe.region_bytes(sample, name)[:size]
            for field, value in probe.decode(fields, data).items():
                values[f"{name}.{field}"] = value
        decoded.append(values)
    first, second = decoded
    for key, value in second.items():
        print(f"{key:<46}{first[key]!s:>16}{value!s:>16}")

    baremetal = probe.is_baremetal(args.gdb, args.elf)
    print(f"\nOS 实现：{'裸机' if baremetal else 'FreeRTOS'}")
    checks = judge(first, second, baremetal, args.imu)
    for passed, text in checks:
        print(("通过 " if passed else "未过 ") + text)
    return 0 if all(passed for passed, _ in checks) else 1


if __name__ == "__main__":
    sys.exit(main())

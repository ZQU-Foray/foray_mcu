#!/usr/bin/env python3
"""板间 RS485 自检（bringup 固件的 LinkCheck）的双板探测：设好角色，两块板同时读两次，给出判定。

- 两块板都烧 bringup_dm_mc02，两个 CMSIS-DAP 调试器按序列号区分。
- 写目标内存的只有 g_link_check.request_（角色与清零序号）；其余只读，不停核、不复位。
- 地址与结构布局由 gdb 从 ELF 离线算出，ELF 必须是两块板上正在跑的那一个。
- 两块板各起一个 OpenOCD（关掉 gdb/telnet/tcl 端口，互不冲突），同时设角色、等 --settle 毫秒、
  隔 --interval 秒读两次；速率按各自板上的 TIM2 换算。

烧录（两块板各一次，序列号换成自己的）：
    openocd -f tool/flash/openocd/dm_mc02_cmsis_dap.cfg -c "adapter serial <序列号>" \\
        -c "program build/arm-debug/firmware_bringup_dm_mc02.elf verify reset exit"
用法：
    link_check_probe.py --initiator <发起端序列号> --responder <应答端序列号>
    link_check_probe.py --initiator ... --responder ... --interval 600   # 10 分钟长测
    link_check_probe.py --initiator ... --responder ... --watch 90       # 每秒一行，边拔线、反接边看
    link_check_probe.py --initiator ... --responder ... --keep           # 不改角色、不清零：看上次清零以来的累计
"""

from __future__ import annotations

import argparse
import re
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bringup_probe as probe  # 同目录的工具：gdb 取地址、布局解析与解码

REPO = Path(__file__).resolve().parents[2]
DEFAULT_ELF = REPO / "build/arm-debug/firmware_bringup_dm_mc02.elf"
ANON = "'(anonymous namespace)::{}'"
LINK = ANON.format("g_link_check")
ITEMS = [
    ("link", LINK + ".report_"),
    ("port", LINK + ".report_.ports._M_elems[]"),
    ("runner", ANON.format("g_runner") + ".status_._M_elems[]"),
]
LINK_TASK = probe.TASKS.index("link")
PORT_NAMES = ["A（USART2）", "B（USART3）"]
ROLES = {0: "应答端", 1: "发起端"}
EXPECTED_RATE = 500.0  # 发起端 2 ms 一帧


def resolve_request(gdb: str, elf: Path) -> tuple[int, int]:
    outputs = probe.gdb_query(
        gdb,
        elf,
        [
            f"print/x &({LINK}.request_.role)",
            f"print/x &({LINK}.request_.clear_sequence)",
        ],
    )
    role, clear = (
        int(re.search(r"0x[0-9a-fA-F]+", text).group(0), 16) for text in outputs
    )
    return role, clear


def openocd_command(openocd: str, serial: str, script: str) -> list[str]:
    return [
        openocd,
        "-f",
        "interface/cmsis-dap.cfg",
        "-c",
        f"adapter serial {serial}",
        "-c",
        "transport select swd",
        "-f",
        "target/stm32h7x.cfg",
        "-c",
        "gdb_port disabled",
        "-c",
        "telnet_port disabled",
        "-c",
        "tcl_port disabled",
        "-f",
        script,
    ]


def board_tcl(
    regions,
    role_address: int,
    clear_address: int,
    role: int,
    clear: int,
    settle_ms: int,
    interval_ms: int,
) -> str:
    sampling = probe.build_tcl(regions, interval_ms).splitlines()
    assert sampling[0] == "init"
    if role < 0:  # --keep：只读
        return "\n".join(sampling) + "\n"
    lines = [
        "init",
        f"mwb {role_address:#x} {role}",
        f"mww {clear_address:#x} {clear}",
        f"sleep {settle_ms}",
        *sampling[1:],
    ]
    return "\n".join(lines) + "\n"


def watch_tcl(
    regions,
    role_address: int,
    clear_address: int,
    role: int,
    clear: int,
    settle_ms: int,
    seconds: int,
) -> str:
    """每秒读一次，共 seconds + 1 组（不采 PC）。读数的命令与 bringup_probe 的相同。"""
    sampling = probe.build_tcl(regions, 1000).splitlines()
    reads = sampling[
        sampling.index('echo "@@SAMPLE 0"') + 1 : sampling.index("sleep 1000")
    ]
    lines = [
        "init",
        f"mwb {role_address:#x} {role}",
        f"mww {clear_address:#x} {clear}",
        f"sleep {settle_ms}",
    ]
    for index in range(seconds + 1):
        lines.append(f'echo "@@SAMPLE {index}"')
        lines += reads
        if index < seconds:
            lines.append("sleep 1000")
    lines.append("shutdown")
    return "\n".join(lines) + "\n"


ERROR_FIELDS = [
    "bad_frames",
    "lost",
    "unexpected",
    "payload_errors",
    "write_failed",
    "uart.error_event_count",
    "uart.dropped_byte_count",
]


def port_delta(first, second, port: int, field: str) -> int:
    return (
        int(second[f"port[{port}].{field}"]) - int(first[f"port[{port}].{field}"])
    ) & 0xFFFFFFFF


def watch(boards, decoded: dict[str, list], log) -> list[tuple[bool, str]]:
    """逐秒列出两块板两个口的有效帧、错误与丢弃字节；最后 5 s 没有错误、A 口约 500 帧/s 算已恢复。"""
    count = min(len(samples) for samples in decoded.values())
    header = "  t/s " + "".join(
        f" | {label}{PORT_NAMES[port][0]} 帧/s 错 弃"
        for label in boards
        for port in range(2)
    )
    log(header)
    tail: list[tuple[float, int]] = []
    totals = {label: [0] * 2 for label in boards}
    for index in range(1, count):
        cells = []
        a_frames, a_errors = 0.0, 0  # A 口：发起端收到的应答，两端的错误
        for label in boards:
            first, second = decoded[label][index - 1], decoded[label][index]
            seconds = (
                (int(second["TIM2"]) - int(first["TIM2"])) & 0xFFFFFFFF
            ) / 1e6 or 1.0
            for port in range(2):
                frames = port_delta(first, second, port, "frames") / seconds
                errors = sum(
                    port_delta(first, second, port, field) for field in ERROR_FIELDS
                )
                discarded = port_delta(first, second, port, "discarded_bytes")
                totals[label][port] += errors
                cells.append(f" | {frames:13.0f} {errors:3d} {discarded:3d}")
                if port == 0:
                    a_frames = frames if label == "发起端" else a_frames
                    a_errors += errors
        tail.append((a_frames, a_errors))
        log(f"  {index:4d} " + "".join(cells))
    recent = tail[-5:]
    recovered = len(recent) == 5 and all(
        errors == 0 and 0.9 * EXPECTED_RATE <= frames for frames, errors in recent
    )
    log()
    log(
        "  整段的错误合计（坏帧、丢失、意外、数据错、写失败、UART 错误与丢字节）："
        + "，".join(
            f"{label} A {totals[label][0]}、B {totals[label][1]}" for label in boards
        )
    )
    return [
        (
            recovered,
            (
                f"最后 5 s：A 口每秒 {', '.join(f'{frames:.0f}' for frames, _ in recent)} 个来回，"
                f"错误 {sum(errors for _, errors in recent)}（{'已恢复' if recovered else '没有恢复'}）"
            ),
        )
    ]


def run_board(
    openocd: str, serial: str, tcl: str, timeout_s: float, results: dict, key: str
) -> None:
    with tempfile.NamedTemporaryFile(
        "w", suffix=".tcl", delete=False, encoding="utf-8"
    ) as script:
        script.write(tcl)
    try:
        completed = subprocess.run(
            openocd_command(openocd, serial, script.name),
            check=False,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            timeout=timeout_s,
        )
        results[key] = completed.stdout
    except subprocess.TimeoutExpired as error:
        results[key] = (error.stdout or "") + "\n（OpenOCD 超时）"
    finally:
        Path(script.name).unlink(missing_ok=True)


def decode(regions, samples) -> list[dict[str, object]]:
    decoded = []
    for sample in samples:
        values: dict[str, object] = {"TIM2": sample.get("TIM2", [0])[0]}
        for name, _, fields, size in regions:
            data = probe.region_bytes(sample, name)[:size]
            for field, value in probe.decode(fields, data).items():
                values[f"{name}.{field}"] = value
        decoded.append(values)
    return decoded


def symbolize(addr2line: str, elf: Path, pcs: list[int]) -> str:
    """PC 采样按函数名计数（任务停了、卡在中断里时看它停在哪）。"""
    if not pcs:
        return "（没有 PC 采样）"
    result = subprocess.run(
        [addr2line, "-f", "-C", "-e", str(elf), *(f"{pc & ~1:#x}" for pc in pcs)],
        check=False,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )
    names = result.stdout.splitlines()[0::2]
    counts: dict[str, int] = {}
    for name in names:
        counts[name] = counts.get(name, 0) + 1
    return "，".join(
        f"{name} ×{count}"
        for name, count in sorted(counts.items(), key=lambda item: -item[1])
    )


def summarize(
    label: str, decoded, pcs, handlers, log, symbols
) -> tuple[list[tuple[bool, str]], dict[str, object]]:
    first, second = decoded
    seconds = ((int(second["TIM2"]) - int(first["TIM2"])) & 0xFFFFFFFF) / 1e6
    checks: list[tuple[bool, str]] = []
    role = int(second["link.role"])
    checks.append(
        (
            seconds > 0.0,
            f"{label}：TIM2 在走（两次读数相隔 {seconds:.3f} s）；角色 {ROLES.get(role, role)}",
        )
    )
    faulted = [pc for pc in pcs if (pc & ~1) in handlers.values()]
    checks.append(
        (
            not faulted,
            f"{label}：PC 采样 {len(pcs)} 次，{'停在故障处理函数里' if faulted else '没有停在故障处理函数里'}",
        )
    )
    runs = int(second[f"runner[{LINK_TASK}].run_count"]) - int(
        first[f"runner[{LINK_TASK}].run_count"]
    )
    overruns = int(second[f"runner[{LINK_TASK}].overrun_count"]) - int(
        first[f"runner[{LINK_TASK}].overrun_count"]
    )
    if seconds > 0.0:
        rates_text = "，".join(
            f"{name} {(int(second[f'runner[{index}].run_count']) - int(first[f'runner[{index}].run_count'])) / seconds:.0f}"
            for index, name in enumerate(probe.TASKS)
        )
        log(f"  {label}：各任务每秒轮数 {rates_text}")
        if runs == 0 or faulted:
            log(f"  {label}：PC 采样 {symbols(pcs)}")
        checks.append(
            (
                900.0 <= runs / seconds <= 1100.0 and overruns == 0,
                (
                    f"{label}：link 任务每秒 {runs / seconds:.0f} 轮，错过周期 {overruns} 次，单轮最长 "
                    f"{second[f'runner[{LINK_TASK}].max_run_us']} µs"
                ),
            )
        )

    def delta(port: int, field: str) -> int:
        return int(second[f"port[{port}].{field}"]) - int(
            first[f"port[{port}].{field}"]
        )

    rates: dict[str, object] = {"role": role, "seconds": seconds}
    log(
        f"  {label}（{ROLES.get(role, role)}，统计已清零 {second['link.clear_count']} 次）"
    )
    log(
        "    口           收字节/s  有效帧/s  回声/s  发出/s  坏帧  丢弃字节  丢失  意外  数据错  忙  写失败  "
        "UART错误  UART丢字节  对端口  往返(末/最大)µs"
    )

    def rate(port: int, field: str) -> float:
        return delta(port, field) / seconds if seconds > 0.0 else 0.0

    for port in range(2):
        peer = int(second[f"port[{port}].peer_port"])
        log(
            f"    {PORT_NAMES[port]:<11} {rate(port, 'rx_bytes'):9.0f} {rate(port, 'frames'):9.1f} "
            f"{rate(port, 'echo_frames'):7.1f} {rate(port, 'sent'):7.1f} {delta(port, 'bad_frames'):5d} "
            f"{delta(port, 'discarded_bytes'):9d} {delta(port, 'lost'):5d} {delta(port, 'unexpected'):5d} "
            f"{delta(port, 'payload_errors'):6d} {delta(port, 'write_busy'):3d} {delta(port, 'write_failed'):6d} "
            f"{delta(port, 'uart.error_event_count'):9d} {delta(port, 'uart.dropped_byte_count'):11d} "
            f"{chr(peer) if peer else '-':>6}  {second[f'port[{port}].rtt_last_us']}/{second[f'port[{port}].rtt_max_us']}"
        )
        log(
            f"    {'':<11} 清零以来累计：有效帧 {second[f'port[{port}].frames']}、回声 {second[f'port[{port}].echo_frames']}、"
            f"坏帧 {second[f'port[{port}].bad_frames']}、丢弃字节 {second[f'port[{port}].discarded_bytes']}、"
            f"丢失 {second[f'port[{port}].lost']}、意外 {second[f'port[{port}].unexpected']}、"
            f"数据错 {second[f'port[{port}].payload_errors']}；UART 上电以来：错误 {second[f'port[{port}].uart.error_event_count']}、"
            f"丢字节 {second[f'port[{port}].uart.dropped_byte_count']}"
        )
        rates[f"{port}.frames"] = rate(port, "frames")
        rates[f"{port}.echo"] = rate(port, "echo_frames")
        rates[f"{port}.sent"] = rate(port, "sent")
        rates[f"{port}.errors"] = (
            delta(port, "bad_frames")
            + delta(port, "lost")
            + delta(port, "unexpected")
            + delta(port, "payload_errors")
            + delta(port, "write_failed")
            + delta(port, "uart.error_event_count")
            + delta(port, "uart.dropped_byte_count")
        )
        rates[f"{port}.ready"] = bool(second[f"port[{port}].port_ready"])
        rates[f"{port}.peer"] = chr(peer) if peer else ""
        rates[f"{port}.rtt_max"] = int(second[f"port[{port}].rtt_max_us"])
    return checks, rates


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--initiator", required=True, help="设为发起端的那块板的调试器序列号"
    )
    parser.add_argument("--responder", required=True, help="应答端的调试器序列号")
    parser.add_argument("--elf", type=Path, default=DEFAULT_ELF)
    parser.add_argument("--gdb", default="arm-none-eabi-gdb")
    parser.add_argument("--openocd", default="openocd")
    parser.add_argument(
        "--interval", type=float, default=10.0, help="两次读数的间隔（s）"
    )
    parser.add_argument(
        "--settle", type=int, default=500, help="设好角色后等多久再读（ms）"
    )
    parser.add_argument(
        "--keep",
        action="store_true",
        help="不写角色、不清零，只读（看上次清零以来的累计）",
    )
    parser.add_argument(
        "--watch",
        type=int,
        default=0,
        help="改为每秒读一次、共这么多秒，逐秒列出（拔线、反接时用）",
    )
    parser.add_argument(
        "--log", type=Path, help="把结果与 OpenOCD 原始输出另存到这个文件"
    )
    args = parser.parse_args()
    if args.keep and args.watch:
        parser.error("--keep 与 --watch 不能同时用")

    regions, handlers = probe.resolve(args.gdb, args.elf, ITEMS)
    role_address, clear_address = resolve_request(args.gdb, args.elf)
    clear = int(time.time()) & 0xFFFFFFFF  # 每次运行都不同：两块板的统计都从这一刻清零
    interval_ms = int(args.interval * 1000)
    boards = {
        "发起端": (args.initiator, -1 if args.keep else 1),
        "应答端": (args.responder, -1 if args.keep else 0),
    }
    results: dict[str, str] = {}
    threads = [
        threading.Thread(
            target=run_board,
            args=(
                args.openocd,
                serial,
                (
                    watch_tcl(
                        regions,
                        role_address,
                        clear_address,
                        role,
                        clear,
                        args.settle,
                        args.watch,
                    )
                    if args.watch
                    else board_tcl(
                        regions,
                        role_address,
                        clear_address,
                        role,
                        clear,
                        args.settle,
                        interval_ms,
                    )
                ),
                (args.watch * 1.2 if args.watch else args.interval)
                + args.settle / 1000.0
                + 60.0,
                results,
                label,
            ),
        )
        for label, (serial, role) in boards.items()
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()

    lines: list[str] = []

    def log(text: str = "") -> None:
        print(text)
        lines.append(text)

    checks: list[tuple[bool, str]] = []
    rates: dict[str, dict[str, object]] = {}
    if args.watch:
        decoded = {}
        for label, (serial, _) in boards.items():
            samples, _ = probe.parse_samples(results.get(label, ""))
            if len(samples) < 2:
                log(f"  {label}（{serial}）读数失败，OpenOCD 输出的最后几行：")
                for line in results.get(label, "").strip().splitlines()[-10:]:
                    log(f"    {line}")
                return 1
            decoded[label] = decode(regions, samples)
        checks = watch(boards, decoded, log)
    for label, (serial, _) in ({} if args.watch else boards).items():
        samples, pcs = probe.parse_samples(results.get(label, ""))
        if len(samples) != 2:
            log(f"  {label}（{serial}）没读到两组数据，OpenOCD 输出的最后几行：")
            for line in results.get(label, "").strip().splitlines()[-10:]:
                log(f"    {line}")
            checks.append((False, f"{label}：读数失败"))
            continue
        board_checks, rates[label] = summarize(
            f"{label} {serial}",
            decode(regions, samples),
            pcs,
            handlers,
            log,
            lambda values: symbolize(
                args.gdb.removesuffix("gdb") + "addr2line", args.elf, values
            ),
        )
        checks += board_checks

    if len(rates) == 2:
        initiator, responder = rates["发起端"], rates["应答端"]
        checks.append(
            (
                initiator["role"] == 1 and responder["role"] == 0,
                "角色：一块发起、一块应答",
            )
        )
        for port in range(2):
            name = PORT_NAMES[port]
            linked = float(initiator[f"{port}.frames"]) > 0.0
            if not linked:
                checks.append(
                    (
                        port == 1,
                        (
                            f"{name}：发起端收不到应答（{'本次没接线' if port == 1 else '检查接线、A/B 线序与收发器供电'}）"
                            f"，应答端每秒收到 {float(responder[f'{port}.frames']):.1f} 帧"
                        ),
                    )
                )
                continue
            rate = float(initiator[f"{port}.frames"])
            checks.append(
                (
                    0.9 * EXPECTED_RATE <= rate <= 1.05 * EXPECTED_RATE,
                    f"{name}：每秒 {rate:.1f} 个来回（应约 {EXPECTED_RATE:.0f}），往返最长 {initiator[f'{port}.rtt_max']} µs",
                )
            )
            errors = int(initiator[f"{port}.errors"]) + int(responder[f"{port}.errors"])
            checks.append(
                (
                    errors == 0,
                    f"{name}：坏帧、丢失、意外、数据错、写失败与 UART 错误合计 {errors}",
                )
            )
            checks.append(
                (
                    True,
                    (
                        f"{name}：发起端 {name[0]} 口 ↔ 应答端 {initiator[f'{port}.peer']} 口；回声：发起端每秒 "
                        f"{float(initiator[f'{port}.echo']):.1f} 帧、应答端每秒 {float(responder[f'{port}.echo']):.1f} 帧"
                        f"（{'收发器发送时不关接收' if float(initiator[f'{port}.echo']) > 0.0 else '没有回声'}）"
                    ),
                )
            )
    log()
    failed = 0
    for passed, text in checks:
        log(("通过 " if passed else "未过 ") + text)
        failed += 0 if passed else 1
    log(f"\n{len(checks) - failed}/{len(checks)} 项通过")
    if args.log:
        raw = [f"==== {label} ====\n{text}" for label, text in results.items()]
        args.log.write_text(
            "\n".join(lines) + "\n\n" + "\n".join(raw), encoding="utf-8"
        )
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

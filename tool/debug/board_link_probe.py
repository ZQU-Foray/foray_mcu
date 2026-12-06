#!/usr/bin/env python3
"""板间链路（L3）的双板探测：云台节点与底盘节点同时读、给出判定；也能注入一条指令、复位一块板。

- 云台板烧 infantry_gimbal_dm_mc02，底盘板烧 infantry_chassis_dm_mc02，两个 CMSIS-DAP 调试器按序列号区分。
- 只有 --inject 写目标内存（云台板的 g_board_link.injection_）；--reset 用 OpenOCD 的 reset run 复位一块板；
  --cut 停住一块板的内核再放开（对另一块板来说就是拔线：帧断了）；其余只读，不停核。
- 地址与结构布局由 gdb 从 ELF 离线算出，ELF 必须是两块板上正在跑的那一个。

用法：
    board_link_probe.py --gimbal <云台调试器序列号> --chassis <底盘调试器序列号>      # 隔 10 s 读两次并判定
    board_link_probe.py ... --interval 600                                           # 10 分钟长测
    board_link_probe.py ... --watch 60                                               # 每秒一行（拔线时看）
    board_link_probe.py ... --watch 20 --reset chassis --reset-at 5                  # 第 5 s 复位底盘板
    board_link_probe.py ... --inject mode=1,stop=0,arm=2,vx=0.5,vy=-0.25,wz=0,joint=0.3,rate=1
    board_link_probe.py ... --inject off                                             # 关掉注入
    board_link_probe.py ... --cut gimbal          # 停住云台 1.5 s：底盘安全门几 ms 锁住、恢复后是否仍锁住
    board_link_probe.py ... --cut chassis         # 停住底盘 1.5 s：云台几 ms 判离线、恢复后是否重新在线
注入的键：mode（0 DISABLED、1 FOLLOW、2 SPIN、3 FREE）、stop（0/1）、arm、vx、vy、wz、joint（θ）、rate（θ̇）；
没给的取 mode=0、stop=1、arm=0、浮点 0。注入后读底盘端最近发布的指令，逐字段核对。
"""

from __future__ import annotations

import argparse
import re
import struct
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import bringup_probe as probe  # 同目录的工具：gdb 取地址、布局解析与解码
import link_check_probe as l1  # 同目录的工具：两块板各起一个 OpenOCD、解码、PC 采样符号化

REPO = Path(__file__).resolve().parents[2]
ANON = "'(anonymous namespace)::{}'"
LINK = ANON.format("g_board_link")
RUNNER = ANON.format("g_runner") + ".status_._M_elems[]"
GIMBAL = "云台"
CHASSIS = "底盘"
BOARDS = {
    GIMBAL: {
        "elf": REPO / "build/arm-debug-gimbal/firmware_infantry_gimbal_dm_mc02.elf",
        "items": [
            ("link", LINK + ".report_"),
            ("injection", LINK + ".injection_"),
            ("runner", RUNNER),
        ],
        "tasks": ["imu", "gimbal", "pc_link", "remote", "board_link", "param"],
    },
    CHASSIS: {
        "elf": REPO / "build/arm-debug-chassis/firmware_infantry_chassis_dm_mc02.elf",
        "items": [
            ("link", LINK + ".report_"),
            ("gate", ANON.format("g_safety_gate") + ".report_"),
            ("runner", RUNNER),
        ],
        "tasks": ["chassis", "referee", "power_meter", "board_link", "imu", "param"],
    },
}
EXPECTED_RATE = 500.0  # 云台 2 ms 一帧
REPLY_TIMEOUT_US = 4000
GATE_STATES = {0: "锁住", 1: "放开"}
ERROR_FIELDS = {
    GIMBAL: [
        "link.link.timeouts",
        "link.link.sequence_gaps",
        "link.link.version_mismatches",
        "link.link.rejected",
        "link.link.invalid_commands",
        "link.link.write_failed",
        "link.link.frame.rejected_crc",
        "link.link.frame.rejected_length",
        "link.link.uart.error_event_count",
        "link.link.uart.dropped_byte_count",
    ],
    CHASSIS: [
        "link.link.sequence_gaps",
        "link.link.version_mismatches",
        "link.link.rejected",
        "link.link.invalid_states",
        "link.link.write_failed",
        "link.link.frame.rejected_crc",
        "link.link.frame.rejected_length",
        "link.link.uart.error_event_count",
        "link.link.uart.dropped_byte_count",
    ],
}
INJECTION_FIELDS = [
    "enable",
    "mode",
    "stop",
    "arm_sequence",
    "vx",
    "vy",
    "wz",
    "yaw_joint",
    "yaw_joint_rate",
]
INJECTION_KEYS = {
    "mode": "mode",
    "stop": "stop",
    "arm": "arm_sequence",
    "vx": "vx",
    "vy": "vy",
    "wz": "wz",
    "joint": "yaw_joint",
    "rate": "yaw_joint_rate",
}
FLOAT_FIELDS = {"vx", "vy", "wz", "yaw_joint", "yaw_joint_rate"}


def float_bits(value: float) -> int:
    return struct.unpack("<I", struct.pack("<f", value))[0]


def parse_injection(text: str) -> dict[str, float | int]:
    """--inject 的值：off，或 键=值 用逗号隔开。"""
    if text == "off":
        return {"enable": 0}
    values: dict[str, float | int] = {
        "enable": 1,
        "mode": 0,
        "stop": 1,
        "arm_sequence": 0,
        **{field: 0.0 for field in FLOAT_FIELDS},
    }
    for item in text.split(","):
        key, _, value = item.partition("=")
        field = INJECTION_KEYS.get(key.strip())
        if field is None:
            raise ValueError(f"不认识的键：{key}")
        values[field] = (
            float(value) if field in FLOAT_FIELDS else int(value, 0) & 0xFFFFFFFF
        )
    return values


def injection_addresses(gdb: str, elf: Path) -> dict[str, int]:
    fields = ["sequence", *INJECTION_FIELDS]
    outputs = probe.gdb_query(
        gdb, elf, [f"print/x &({LINK}.injection_.{field})" for field in fields]
    )
    return {
        field: int(re.search(r"0x[0-9a-fA-F]+", text).group(0), 16)
        for field, text in zip(fields, outputs)
    }


def inject_tcl(
    regions, addresses: dict[str, int], values: dict[str, float | int]
) -> str:
    """写注入的字段，最后把 sequence 加 1；之后隔 300 ms 读两次。"""
    lines = ["init"]
    for field, value in values.items():
        word = float_bits(float(value)) if field in FLOAT_FIELDS else int(value)
        lines.append(f"mww {addresses[field]:#x} {word:#x}")
    sequence = addresses["sequence"]
    lines.append(f"set sequence [lindex [read_memory {sequence:#x} 32 1] 0]")
    lines.append(f"mww {sequence:#x} [expr {{($sequence + 1) & 0xffffffff}}]")
    lines.append("sleep 300")
    sampling = probe.build_tcl(regions, 300).splitlines()
    return "\n".join(lines + sampling[1:]) + "\n"


def watch_tcl(regions, seconds: int, reset_at: int | None) -> str:
    """每秒读一次，共 seconds + 1 组；reset_at 给了就在那一组之前 reset run。"""
    sampling = probe.build_tcl(regions, 1000).splitlines()
    reads = sampling[
        sampling.index('echo "@@SAMPLE 0"') + 1 : sampling.index("sleep 1000")
    ]
    lines = ["init"]
    for index in range(seconds + 1):
        if reset_at is not None and index == reset_at:
            lines.append("reset run")
        lines.append(f'echo "@@SAMPLE {index}"')
        lines += reads
        if index < seconds:
            lines.append("sleep 1000")
    lines.append("shutdown")
    return "\n".join(lines) + "\n"


def run_boards(openocd: str, jobs: dict[str, tuple[str, str, float]]) -> dict[str, str]:
    """jobs：板名 → (序列号, Tcl, 超时 s)，各起一个 OpenOCD 同时跑。"""
    results: dict[str, str] = {}
    threads = [
        threading.Thread(
            target=l1.run_board,
            args=(openocd, serial, tcl, timeout_s, results, label),
        )
        for label, (serial, tcl, timeout_s) in jobs.items()
    ]
    for thread in threads:
        thread.start()
    for thread in threads:
        thread.join()
    return results


def delta(first, second, field: str) -> int:
    return (int(second[field]) - int(first[field])) & 0xFFFFFFFF


def seconds_between(first, second) -> float:
    return ((int(second["TIM2"]) - int(first["TIM2"])) & 0xFFFFFFFF) / 1e6


def summarize(
    label: str, info, decoded, pcs, handlers, log, symbols
) -> tuple[list[tuple[bool, str]], dict]:
    first, second = decoded
    seconds = seconds_between(first, second)
    checks: list[tuple[bool, str]] = [
        (seconds > 0.0, f"{label}：TIM2 在走（两次读数相隔 {seconds:.3f} s）")
    ]
    faulted = [pc for pc in pcs if (pc & ~1) in handlers.values()]
    checks.append(
        (
            not faulted,
            f"{label}：PC 采样 {len(pcs)} 次，{'停在故障处理函数里' if faulted else '没有停在故障处理函数里'}",
        )
    )
    if seconds <= 0.0:
        return checks, {}
    tasks = info["tasks"]
    rates = {
        name: delta(first, second, f"runner[{index}].run_count") / seconds
        for index, name in enumerate(tasks)
    }
    log(
        f"  {label}：各任务每秒轮数 "
        + "，".join(f"{name} {rate:.0f}" for name, rate in rates.items())
    )
    if faulted or rates["board_link"] == 0.0:
        log(f"  {label}：PC 采样 {symbols(pcs)}")
    periodic = ["board_link"] + (["chassis"] if label == CHASSIS else [])
    for name in periodic:
        index = tasks.index(name)
        overruns = delta(first, second, f"runner[{index}].overrun_count")
        checks.append(
            (
                900.0 <= rates[name] <= 1100.0 and overruns == 0,
                (
                    f"{label}：{name} 任务每秒 {rates[name]:.0f} 轮，错过周期 {overruns} 次，单轮最长 "
                    f"{second[f'runner[{index}].max_run_us']} µs"
                ),
            )
        )

    def rate(field: str) -> float:
        return delta(first, second, field) / seconds

    errors = {field: delta(first, second, field) for field in ERROR_FIELDS[label]}
    error_total = sum(errors.values())
    if label == GIMBAL:
        log(
            f"  {label}：发 {rate('link.link.sent'):.1f}/s、应答 {rate('link.link.replies'):.1f}/s、"
            f"迟到 {delta(first, second, 'link.link.late_replies')}、超时 {errors['link.link.timeouts']}、"
            f"忙 {delta(first, second, 'link.link.write_busy')}；往返 末 {second['link.link.rtt_last_us']} µs、"
            f"最长 {second['link.link.rtt_max_us']} µs；在线 {bool(second['link.link.online'])}；"
            f"输入新鲜 stop {bool(second['link.stop_fresh'])}、chassis {bool(second['link.chassis_fresh'])}；"
            f"注入 {bool(second['link.injecting'])}；镜像 {rate('link.states_published'):.1f}/s；"
            f"附加组 收 {delta(first, second, 'link.groups.received')}、拒 {delta(first, second, 'link.groups.rejected')}、"
            f"不认识 {delta(first, second, 'link.groups.unknown')}"
        )
    else:
        log(
            f"  {label}：收指令 {rate('link.link.commands'):.1f}/s、应答 {rate('link.link.replies'):.1f}/s、"
            f"覆盖 {delta(first, second, 'link.link.overwritten')}、发布 {rate('link.commands_published'):.1f}/s；"
            f"在线 {bool(second['link.link.online'])}；chassis.state 新鲜 {bool(second['link.state_fresh'])}；"
            f"附加组 {int(second['link.groups_present']):#04x}；安全门 {GATE_STATES.get(int(second['gate.state']), second['gate.state'])}"
            f"（锁住 {second['gate.lock_count']} 次，其中超时 {second['gate.timeout_count']}，放开 {second['gate.release_count']}）"
        )
    nonzero = {field: value for field, value in errors.items() if value}
    log(
        f"  {label}：错误 {error_total}"
        + (
            (
                "（"
                + "，".join(f"{field} {value}" for field, value in nonzero.items())
                + "）"
            )
            if nonzero
            else ""
        )
    )
    summary = {
        "seconds": seconds,
        "errors": error_total,
        "sent": rate("link.link.sent") if label == GIMBAL else 0.0,
        "replies": rate("link.link.replies"),
        "commands": rate("link.link.commands") if label == CHASSIS else 0.0,
        "rtt_max": int(second["link.link.rtt_max_us"]) if label == GIMBAL else 0,
    }
    return checks, summary


def watch(decoded: dict[str, list], log) -> None:
    """逐秒列出两块板：云台的发、应答、超时、读数时最近一次往返、在线；底盘的收、发布、安全门。
    计数变小说明那块板复位了。"""
    count = min(len(samples) for samples in decoded.values())
    log(
        "  t/s |  云台 发/s 应答/s 超时 往返/µs 在线 |  底盘 收/s 发布/s 安全门 锁住 超时锁住 在线"
    )
    for index in range(1, count):
        gimbal = decoded[GIMBAL][index - 1], decoded[GIMBAL][index]
        chassis = decoded[CHASSIS][index - 1], decoded[CHASSIS][index]
        cells = []
        for (first, second), fields in (
            (gimbal, ["link.link.sent", "link.link.replies", "link.link.timeouts"]),
            (chassis, ["link.link.commands", "link.commands_published"]),
        ):
            seconds = seconds_between(first, second) or 1.0
            reset = any(int(second[field]) < int(first[field]) for field in fields)
            if reset:
                cells.append("        复位" + " " * 18)
                continue
            values = [delta(first, second, field) for field in fields]
            if len(values) == 3:
                cells.append(
                    f"{values[0] / seconds:9.0f} {values[1] / seconds:7.0f} {values[2]:4d} "
                    f"{int(second['link.link.rtt_last_us']):7d} "
                    f"{'是' if second['link.link.online'] else '否':>3}"
                )
            else:
                cells.append(
                    f"{values[0] / seconds:9.0f} {values[1] / seconds:7.0f} "
                    f"{GATE_STATES.get(int(second['gate.state']), '?'):>5} {int(second['gate.lock_count']):4d} "
                    f"{int(second['gate.timeout_count']):8d} {'是' if second['link.link.online'] else '否':>3}"
                )
        log(f"  {index:4d} | {cells[0]} | {cells[1]}")


def check_injection(
    values: dict[str, float | int], gimbal, chassis
) -> list[tuple[bool, str]]:
    if int(gimbal["link.injection_applied"]) != int(gimbal["injection.sequence"]):
        return [
            (
                True,
                (
                    f"云台拒绝了这次注入（内容不合格，共拒绝 {gimbal['link.injection_rejected']} 次），"
                    f"沿用第 {gimbal['link.injection_applied']} 次的；注入"
                    f"{'生效' if gimbal['link.injecting'] else '关闭'}"
                ),
            )
        ]
    checks = [
        (
            int(gimbal["link.injecting"]) == int(values["enable"]),
            f"云台：注入{'生效' if gimbal['link.injecting'] else '关闭'}（拒绝 {gimbal['link.injection_rejected']} 次）",
        )
    ]
    if not values["enable"]:
        return checks
    received = {
        "mode": int(chassis["link.last_command.mode"]),
        "stop": int(chassis["link.last_command.flags"]) & 1,
        "arm_sequence": int(chassis["link.last_command.arm_sequence"]),
        **{
            field: float(chassis[f"link.last_command.{field}"])
            for field in FLOAT_FIELDS
        },
    }
    mismatches = [
        f"{field} 注入 {values[field]}、底盘 {received[field]}"
        for field in received
        if (
            float_bits(float(values[field])) != float_bits(received[field])
            if field in FLOAT_FIELDS
            else int(values[field]) != received[field]
        )
    ]
    checks.append(
        (
            not mismatches,
            (
                "底盘端发布的指令与注入逐字段一致"
                if not mismatches
                else "底盘端发布的指令与注入不一致：" + "；".join(mismatches)
            ),
        )
    )
    checks.append(
        (
            True,
            (
                f"底盘安全门：{GATE_STATES.get(int(chassis['gate.state']), chassis['gate.state'])}"
                f"（锁住 {chassis['gate.lock_count']} 次、放开 {chassis['gate.release_count']} 次）"
            ),
        )
    )
    return checks


# --cut：另一块板上连续读的量（名字、表达式），以及判定用的超时（ms）
GATE = ANON.format("g_safety_gate") + ".report_"
CUT_FIELDS = {
    CHASSIS: [
        ("gate", GATE + ".state"),
        ("gate_last", GATE + ".last_message_us"),
        ("online", LINK + ".end_.report_.online"),
        ("online_last", LINK + ".end_.report_.last_command_us"),
    ],
    GIMBAL: [
        ("online", LINK + ".end_.report_.online"),
        ("online_last", LINK + ".end_.report_.last_state_us"),
    ],
}
CUT_LIMITS_MS = {("gate", CHASSIS): 50, ("online", CHASSIS): 50, ("online", GIMBAL): 20}
CUT_HALT_AT_MS = 800
CUT_HALT_FOR_MS = 1500
CUT_SAMPLE_MS = 3500


def field_addresses(gdb: str, elf: Path, fields) -> list[tuple[str, int, int]]:
    """(名字, 地址, 字节数)。"""
    queries = []
    for _, expression in fields:
        queries += [f"print/x &({expression})", f"print sizeof({expression})"]
    outputs = probe.gdb_query(gdb, elf, queries)
    result = []
    for index, (name, _) in enumerate(fields):
        address = re.search(r"0x[0-9a-fA-F]+", outputs[2 * index].split("=")[-1])
        size = re.search(r"=\s*(\d+)", outputs[2 * index + 1])
        if address is None or size is None:
            raise RuntimeError(f"gdb 算不出 {fields[index][1]}：{outputs[2 * index]}")
        result.append((name, int(address.group(0), 16), int(size.group(1))))
    return result


def cut_observer_tcl(fields: list[tuple[str, int, int]]) -> str:
    reads = " ".join(
        f"[read_memory {address:#x} {32 if size == 4 else 8} 1]"
        for _, address, size in fields
    )
    return (
        "init\n"
        f"set end [expr {{[ms] + {CUT_SAMPLE_MS}}}]\n"
        "while {[ms] < $end} {\n"
        f'    echo "C [read_memory {probe.TIM2_CNT:#x} 32 1] {reads}"\n'
        "}\n"
        "shutdown\n"
    )


def cut_halted_tcl() -> str:
    return (
        f"init\nsleep {CUT_HALT_AT_MS}\nhalt\n"
        f"sleep {CUT_HALT_FOR_MS}\nresume\nshutdown\n"
    )


def check_cut(
    observer: str, fields: list[tuple[str, int, int]], text: str, log
) -> list[tuple[bool, str]]:
    """找出观察的板上“放开→锁住”“在线→离线”的那一刻，用前后两次读数夹出离最后一次收到消息的时间。"""
    samples = []
    for line in text.splitlines():
        parts = line.split()
        if len(parts) == len(fields) + 2 and parts[0] == "C":
            try:
                values = [int(token, 0) for token in parts[1:]]
            except ValueError:
                continue
            samples.append(
                (
                    values[0],
                    {name: value for (name, _, _), value in zip(fields, values[1:])},
                )
            )
    if len(samples) < 10:
        return [(False, f"{observer}：连续读数只有 {len(samples)} 组")]
    spacing = (
        ((samples[-1][0] - samples[0][0]) & 0xFFFFFFFF) / (len(samples) - 1) / 1000.0
    )
    log(f"  {observer}：连续读了 {len(samples)} 组，平均每 {spacing:.1f} ms 一组")
    checks = []
    for name in ("gate", "online"):
        if name not in samples[0][1]:
            continue
        label = "安全门锁住" if name == "gate" else "链路判离线"
        limit = CUT_LIMITS_MS[(name, observer)]
        edge = next(
            (
                index
                for index in range(1, len(samples))
                if samples[index - 1][1][name] == 1 and samples[index][1][name] == 0
            ),
            None,
        )
        if edge is None:
            hint = (
                "先用 --inject 改 arm 放开安全门再测"
                if name == "gate"
                else "先确认两块板在通信"
            )
            checks.append((False, f"{observer}：没看到{label}（{hint}）"))
            continue
        last = samples[edge][1][name + "_last"]
        low = ((samples[edge - 1][0] - last) & 0xFFFFFFFF) / 1000.0
        high = ((samples[edge][0] - last) & 0xFFFFFFFF) / 1000.0
        recovered = samples[-1][1][name] == 1
        checks.append(
            (
                low <= limit + 1.0,
                f"{observer}：{label}发生在最后一次收到之后 {low:.1f}–{high:.1f} ms 之间（超时 {limit} ms）",
            )
        )
        if name == "online":
            checks.append(
                (
                    recovered,
                    f"{observer}：对端恢复后链路{'重新在线' if recovered else '没有恢复'}",
                )
            )
        else:
            checks.append(
                (
                    not recovered,
                    f"{observer}：对端恢复后安全门{'仍锁住（要 arm_sequence 变化才放开）' if not recovered else '自己放开了'}",
                )
            )
    return checks


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--gimbal", required=True, help="云台板的调试器序列号")
    parser.add_argument("--chassis", required=True, help="底盘板的调试器序列号")
    parser.add_argument("--gimbal-elf", type=Path, default=BOARDS[GIMBAL]["elf"])
    parser.add_argument("--chassis-elf", type=Path, default=BOARDS[CHASSIS]["elf"])
    parser.add_argument("--gdb", default="arm-none-eabi-gdb")
    parser.add_argument("--openocd", default="openocd")
    parser.add_argument(
        "--interval", type=float, default=10.0, help="两次读数的间隔（s）"
    )
    parser.add_argument(
        "--watch", type=int, default=0, help="改为每秒读一次、共这么多秒"
    )
    parser.add_argument(
        "--reset", choices=["gimbal", "chassis"], help="--watch 时复位这块板"
    )
    parser.add_argument("--reset-at", type=int, default=5, help="第几秒复位（--reset）")
    parser.add_argument("--inject", help="注入一条指令（见上面的用法），或 off 关掉")
    parser.add_argument(
        "--cut",
        choices=["gimbal", "chassis"],
        help="停住这块板的内核 1.5 s 再放开（相当于拔线），连续读另一块板",
    )
    parser.add_argument(
        "--log", type=Path, help="把结果与 OpenOCD 原始输出另存到这个文件"
    )
    args = parser.parse_args()
    if args.reset and not args.watch:
        parser.error("--reset 要和 --watch 一起用")
    if sum(bool(value) for value in (args.inject, args.watch, args.cut)) > 1:
        parser.error("--inject、--watch、--cut 只能用一个")

    serials = {GIMBAL: args.gimbal, CHASSIS: args.chassis}
    elves = {GIMBAL: args.gimbal_elf, CHASSIS: args.chassis_elf}
    resolved = {
        label: probe.resolve(args.gdb, elves[label], BOARDS[label]["items"])
        for label in BOARDS
    }
    lines: list[str] = []

    def log(text: str = "") -> None:
        print(text)
        lines.append(text)

    checks: list[tuple[bool, str]] = []
    results: dict[str, str] = {}
    if args.inject:
        values = parse_injection(args.inject)
        addresses = injection_addresses(args.gdb, elves[GIMBAL])
        regions = {label: resolved[label][0] for label in BOARDS}
        # 先写云台、读回云台；再读底盘（底盘端最近发布的指令）
        results.update(
            run_boards(
                args.openocd,
                {
                    GIMBAL: (
                        serials[GIMBAL],
                        inject_tcl(regions[GIMBAL], addresses, values),
                        60.0,
                    )
                },
            )
        )
        results.update(
            run_boards(
                args.openocd,
                {
                    CHASSIS: (
                        serials[CHASSIS],
                        probe.build_tcl(regions[CHASSIS], 300),
                        60.0,
                    )
                },
            )
        )
        decoded = {}
        for label in BOARDS:
            samples, _ = probe.parse_samples(results.get(label, ""))
            if len(samples) != 2:
                log(f"  {label}（{serials[label]}）读数失败，OpenOCD 输出的最后几行：")
                for line in results.get(label, "").strip().splitlines()[-10:]:
                    log(f"    {line}")
                return 1
            decoded[label] = l1.decode(regions[label], samples)[-1]
        checks = check_injection(values, decoded[GIMBAL], decoded[CHASSIS])
    elif args.cut:
        halted = {"gimbal": GIMBAL, "chassis": CHASSIS}[args.cut]
        observer = CHASSIS if halted == GIMBAL else GIMBAL
        fields = field_addresses(args.gdb, elves[observer], CUT_FIELDS[observer])
        results = run_boards(
            args.openocd,
            {
                halted: (serials[halted], cut_halted_tcl(), 60.0),
                observer: (serials[observer], cut_observer_tcl(fields), 60.0),
            },
        )
        log(f"  停住{halted}板 {CUT_HALT_FOR_MS} ms，连续读{observer}板")
        checks = check_cut(observer, fields, results.get(observer, ""), log)
    elif args.watch:
        reset_label = {"gimbal": GIMBAL, "chassis": CHASSIS}.get(args.reset or "")
        jobs = {
            label: (
                serials[label],
                watch_tcl(
                    resolved[label][0],
                    args.watch,
                    args.reset_at if label == reset_label else None,
                ),
                args.watch * 1.5 + 60.0,
            )
            for label in BOARDS
        }
        results = run_boards(args.openocd, jobs)
        decoded = {}
        for label in BOARDS:
            samples, _ = probe.parse_samples(results.get(label, ""))
            if len(samples) < 2:
                log(f"  {label}（{serials[label]}）读数失败，OpenOCD 输出的最后几行：")
                for line in results.get(label, "").strip().splitlines()[-10:]:
                    log(f"    {line}")
                return 1
            decoded[label] = l1.decode(resolved[label][0], samples)
        watch(decoded, log)
    else:
        interval_ms = int(args.interval * 1000)
        jobs = {
            label: (
                serials[label],
                probe.build_tcl(resolved[label][0], interval_ms),
                args.interval + 60.0,
            )
            for label in BOARDS
        }
        started = time.time()
        results = run_boards(args.openocd, jobs)
        summaries = {}
        for label, info in BOARDS.items():
            regions, handlers = resolved[label]
            samples, pcs = probe.parse_samples(results.get(label, ""))
            if len(samples) != 2:
                log(
                    f"  {label}（{serials[label]}）没读到两组数据，OpenOCD 输出的最后几行："
                )
                for line in results.get(label, "").strip().splitlines()[-10:]:
                    log(f"    {line}")
                checks.append((False, f"{label}：读数失败"))
                continue
            board_checks, summaries[label] = summarize(
                f"{label}",
                info,
                l1.decode(regions, samples),
                pcs,
                handlers,
                log,
                lambda values, elf=elves[label]: l1.symbolize(
                    args.gdb.removesuffix("gdb") + "addr2line", elf, values
                ),
            )
            checks += board_checks
        if len(summaries) == 2 and summaries[GIMBAL] and summaries[CHASSIS]:
            gimbal, chassis = summaries[GIMBAL], summaries[CHASSIS]
            checks.append(
                (
                    0.9 * EXPECTED_RATE <= gimbal["sent"] <= 1.05 * EXPECTED_RATE,
                    f"云台每秒发 {gimbal['sent']:.1f} 帧（应约 {EXPECTED_RATE:.0f}）",
                )
            )
            checks.append(
                (
                    gimbal["sent"] > 0.0
                    and gimbal["replies"] >= 0.999 * gimbal["sent"],
                    f"应答 {gimbal['replies']:.1f}/s、底盘收指令 {chassis['commands']:.1f}/s",
                )
            )
            checks.append(
                (
                    gimbal["rtt_max"] < REPLY_TIMEOUT_US,
                    f"往返最长 {gimbal['rtt_max']} µs（等应答 {REPLY_TIMEOUT_US} µs）",
                )
            )
            checks.append(
                (
                    gimbal["errors"] + chassis["errors"] == 0,
                    f"超时、跳号、版本不符、拒收、CRC 与长度错、写失败、UART 错误合计 {gimbal['errors'] + chassis['errors']}",
                )
            )
        log(f"  （用时 {time.time() - started:.0f} s）")
    log()
    failed = 0
    for passed, text in checks:
        log(("通过 " if passed else "未过 ") + text)
        failed += 0 if passed else 1
    if checks:
        log(f"\n{len(checks) - failed}/{len(checks)} 项通过")
    if args.log:
        raw = [f"==== {label} ====\n{text}" for label, text in results.items()]
        args.log.write_text(
            "\n".join(lines) + "\n\n" + "\n".join(raw), encoding="utf-8"
        )
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())

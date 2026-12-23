"""把一台车的两块板放在两个进程里跑，中间只传板间链路（RS485）的字节。只用标准库。

每块板是一个 test_sentry_sil 或 test_infantry_sil 进程（init 的 gimbal、chassis 角色），跑固件的 GimbalNode、
ChassisNode。两台车 step 的字段不同，由 Layout 说明。
BoardPair.ask() 的用法与单进程相同，调用方不用知道有两块板。

- 时序：1 Mbps、每字节 10 位；一帧在发出后的下一拍（或发完的那一拍）整帧交给对方。
- 可以注入故障：整帧丢失（loss）、改坏一个字节（corruption）、断线（cuts，单位秒）、一块板重启（restart()）。
- 没有模拟：半双工冲突、收发切换、两块板的时钟偏差。
"""

from __future__ import annotations

import math
import random
import subprocess
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path

BYTE_SECONDS = 10 / 1_000_000
TICK_SECONDS = 0.001
CHASSIS_GATE = 14  # remote 回答里底盘安全门的位置（两台车相同）


@dataclass(frozen=True)
class Layout:
    """一台车的 step：输入字段数、输入里姿态四元数与角速度的位置；回答里哪段来自云台板、哪段来自底盘板。"""

    fields: int
    imu: slice
    gimbal_row: slice
    chassis_row: slice


# 哨兵：回答是云台报告、力矩与目标，底盘指令、状态、轮力矩与扰动
SENTRY = Layout(29, slice(8, 15), slice(0, 10), slice(10, 23))
# 步兵：回答是云台报告（含折叠）、力矩与目标，底盘指令、状态、四轮四舵力矩与诊断
INFANTRY = Layout(44, slice(9, 16), slice(0, 16), slice(16, 69))


class Process:
    """一个仿真进程：一行请求，一行回答。"""

    def __init__(
        self, path: Path, options: str, expected: str, setup: tuple[str, ...] = ()
    ) -> None:
        self.process = subprocess.Popen(
            [str(path)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            bufsize=1,
        )
        for line in setup:
            self.ask(f"setup {line}")
        reply = self.ask(f"init {options}")
        if reply != expected:
            self.close()
            raise SystemExit(f"SIL 协议不匹配，请重新编译 {path.name}：{reply}")

    def send(self, line: str) -> None:
        assert self.process.stdin is not None
        self.process.stdin.write(line + "\n")
        self.process.stdin.flush()

    def receive(self) -> str:
        assert self.process.stdout is not None
        reply = self.process.stdout.readline().strip()
        if not reply or reply.startswith("error"):
            raise SystemExit(f"C++ 回答出错：{reply!r}")
        return reply

    def ask(self, line: str) -> str:
        self.send(line)
        return self.receive()

    def close(self) -> None:
        if self.process.poll() is None:
            self.send("quit")
            self.process.wait(timeout=5)


@dataclass
class Faults:
    loss: float = 0.0  # 每帧丢掉的概率
    corruption: float = 0.0  # 每帧改坏一个字节的概率
    cuts: list[tuple[float, float]] = field(default_factory=list)  # 断线的起止时刻
    seed: int = 1


@dataclass
class Board:
    """一块板的安全门与链路计数，字段次序同 write_board()。"""

    released: int
    online: int
    received: int
    sent: int
    timeouts: int
    gaps: int
    rejected: int
    rtt_max_us: int


class Wire:
    """一个方向的线。"""

    def __init__(self) -> None:
        self.frames: deque[tuple[int, bytes]] = deque()

    def put(self, tick: int, data: bytes) -> None:
        delay = math.ceil(len(data) * BYTE_SECONDS / TICK_SECONDS)
        self.frames.append((tick + max(1, delay), data))

    def take(self, tick: int) -> bytes:
        data = b""
        while self.frames and self.frames[0][0] <= tick:
            data += self.frames.popleft()[1]
        return data


class BoardPair:
    def __init__(
        self,
        path: Path,
        law: str,
        faults: Faults | None = None,
        setup: dict[str, tuple[str, ...]] | None = None,
        layout: Layout = SENTRY,
    ) -> None:
        """setup：gimbal、chassis 各自的固件参数（SIL 的 setup 命令），相当于烧录时的 params.hpp。"""
        self.layout = layout
        self.setup = setup or {}
        self.faults = faults or Faults()
        self.random = random.Random(self.faults.seed)
        self.path, self.law = path, law
        self.gimbal = self._start("gimbal")
        self.chassis = self._start("chassis")
        self.to_gimbal, self.to_chassis = Wire(), Wire()
        self.tick = 0
        # 底盘板的 IMU（四元数 wxyz、角速度），由调用方每拍更新；默认水平静止
        self.chassis_imu: list[float] = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]

    def _start(self, board: str) -> Process:
        return Process(
            self.path,
            f"{self.law} {board}",
            f"ok {self.layout.fields}",
            self.setup.get(board, ()),
        )

    def restart(self, board: str) -> None:
        """一块板掉电重启（gimbal 或 chassis），另一块照常；重启不占时间，是最难发现的情形。"""
        getattr(self, board).close()
        setattr(self, board, self._start(board))

    @property
    def cut(self) -> bool:
        now = self.tick * TICK_SECONDS
        return any(start <= now < end for start, end in self.faults.cuts)

    def ask(self, line: str) -> str:
        if line.startswith("step "):
            return self._step(line)
        if line == "remote":
            values = self.gimbal.ask(line).split()
            values[CHASSIS_GATE] = str(self.boards()[1].released)
            return " ".join(values)
        return self.gimbal.ask(line)

    def boards(self) -> tuple[Board, Board]:
        self.gimbal.send("board")
        self.chassis.send("board")
        gimbal, chassis = (
            Board(*map(int, p.receive().split())) for p in (self.gimbal, self.chassis)
        )
        return gimbal, chassis

    def _step(self, line: str) -> str:
        values = line.split()[1:]
        other = values.copy()
        other[self.layout.imu] = [f"{x:.9g}" for x in self.chassis_imu]
        # 两块板同时算：先都发出去，再收
        for process, wire, row in (
            (self.gimbal, self.to_gimbal, values),
            (self.chassis, self.to_chassis, other),
        ):
            process.send(f"step {' '.join(row)} link {wire.take(self.tick).hex()}")
        gimbal, out = self._split(self.gimbal.receive())
        chassis, back = self._split(self.chassis.receive())
        self._transmit(self.to_chassis, out)
        self._transmit(self.to_gimbal, back)
        self.tick += 1
        layout = self.layout
        return " ".join(gimbal[layout.gimbal_row] + chassis[layout.chassis_row])

    @staticmethod
    def _split(reply: str) -> tuple[list[str], bytes]:
        row, _, data = reply.partition(" link")
        return row.split(), bytes.fromhex(data)

    def _transmit(self, wire: Wire, data: bytes) -> None:
        if not data or self.cut or self.random.random() < self.faults.loss:
            return
        if self.random.random() < self.faults.corruption:
            index = self.random.randrange(len(data))
            broken = data[index] ^ self.random.randrange(1, 256)
            data = data[:index] + bytes([broken]) + data[index + 1 :]
        wire.put(self.tick, data)

    def close(self) -> None:
        self.gimbal.close()
        self.chassis.close()

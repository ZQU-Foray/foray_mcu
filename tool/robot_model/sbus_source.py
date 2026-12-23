#!/usr/bin/env python3
"""遥控接收机的 SBUS 字节来源：DM-MC02 透传固件的 USB 串口（实时），或录下来的文件（回放）。

固件靠帧间空闲（约 11 ms）认帧边界，所以字节要按原来的先后间隔交给仿真，不能攒成一堆一起给。
实时来源在单独的进程里读串口、打时间戳，仿真晚 DELAY_S 秒再取，画面卡一下也不会把两帧粘在一起。

直接运行本文件就是那个读串口的进程，也可以用来录数据（每行：微秒 十六进制）：
    python tool/robot_model/sbus_source.py COM5 > capture.txt
"""

from __future__ import annotations

import subprocess
import sys
import threading
import time
from collections import deque
from pathlib import Path

USB_ID = (0x0483, 0x5740)  # DM-MC02 的 USB CDC
DELAY_S = 0.03
STALE_S = 0.02


def find_port() -> str:
    from serial.tools.list_ports import comports

    ports = [p.device for p in comports() if (p.vid, p.pid) == USB_ID]
    if len(ports) != 1:
        raise SystemExit(
            f"需要正好一个 MC02 串口，找到 {ports or '0 个'}；用 --port 指定"
        )
    return ports[0]


def parse(line: str) -> tuple[float, bytes]:
    stamp, data = line.split()
    return int(stamp) * 1e-6, bytes.fromhex(data)


class Replay:
    """回放文件。时间从 start 秒处算起。"""

    def __init__(self, path: Path, start: float = 0.0) -> None:
        chunks = [parse(x) for x in path.read_text().splitlines() if x.strip()]
        self.chunks = deque((t - start, data) for t, data in chunks if t >= start)
        self.duration = self.chunks[-1][0] if self.chunks else 0.0

    def take(self, t: float) -> bytes:
        """仿真时刻 t（秒）为止该到的字节。"""
        data = b""
        while self.chunks and self.chunks[0][0] <= t:
            data += self.chunks.popleft()[1]
        return data

    def close(self) -> None:
        pass


LOW, CENTER, HIGH = 321, 992, 1663  # 摇杆两端与回中
# 通道从 0 起，与云台 profile 的遥控布局一致：四根摇杆，再是四个三档拨杆（运行、底盘、瞄准、第四个）。
# 摇杆：右摇杆往右、左摇杆往上、左摇杆往右是 HIGH，右摇杆往上是 LOW。拨杆拨到最上面是 LOW
RIGHT_X, RIGHT_Y, LEFT_Y, LEFT_X = 0, 1, 2, 3
RUN, CHASSIS, AIM, FOURTH = 4, 5, 6, 7
SWITCH_UP, SWITCH_MIDDLE, SWITCH_DOWN = LOW, CENTER, HIGH
# 拨杆不动时的位置：运行下档（停止）、底盘上档（跟随）、瞄准下档（手动）、第四个下档
REST = {RUN: SWITCH_DOWN, CHASSIS: SWITCH_UP, AIM: SWITCH_DOWN, FOURTH: SWITCH_DOWN}
FRAME_S = 0.014


class Scripted(Replay):
    """没有遥控器时的操作剧本，合成与现在的接收机同样格式的帧（帧尾是 1–15 循环的序号）。

    上电时运行拨杆已经在上档 → 下、上 → 四根摇杆逐个推到两端 → 底盘拨杆下档（小陀螺）→ 推着左摇杆断开 1 s → 恢复 → 重新下、上
    → 推着左摇杆时板间链路断 0.5 s（cut，只在分板仿真里有）→ 恢复 → 重新下、上。
    fold（步兵）：右摇杆上下不在收起时推；在小陀螺之前，第四个拨杆上档展开 → 右摇杆上下 → 小陀螺 → 不跟随 → 跟随
    → 回下档收起。
    """

    def __init__(self, fold: bool = False) -> None:
        # (持续秒数, 与静止不同的通道)；None 是接收机不发数据
        on = {RUN: SWITCH_UP}
        steps: list[tuple[float, dict[int, int] | None]] = [(1.0, on), (0.5, {})]
        steps.append((1.0, on))
        # 步兵收起时 pitch 锁着，右摇杆上下留到展开之后再推
        sticks = (
            (LEFT_Y, LEFT_X, RIGHT_X) if fold else (LEFT_Y, LEFT_X, RIGHT_X, RIGHT_Y)
        )
        for channel in sticks:
            for value in (LOW, HIGH):
                steps += [(1.0, {**on, channel: value}), (2.0, on)]
        if fold:
            deployed = {**on, FOURTH: SWITCH_UP}
            steps += [(4.0, deployed)]
            for value in (LOW, HIGH):
                steps += [(1.0, {**deployed, RIGHT_Y: value}), (2.0, deployed)]
            steps += [(4.0, {**deployed, CHASSIS: SWITCH_DOWN})]
            steps += [(2.0, {**deployed, CHASSIS: SWITCH_MIDDLE}), (2.0, deployed)]
            steps += [(5.0, on)]
        steps += [(4.0, {**on, CHASSIS: SWITCH_DOWN}), (3.0, on)]
        steps += [(1.0, {**on, LEFT_Y: HIGH}), (1.0, None), (2.0, on)]
        steps += [(0.5, {}), (2.0, on)]
        cut = sum(seconds for seconds, _ in steps) + 1.0
        self.cut = (cut, cut + 0.5)
        steps += [(2.0, {**on, LEFT_Y: HIGH}), (1.5, on), (0.5, {}), (2.0, on)]
        self.chunks = deque()
        t = 0.0
        for seconds, changed in steps:
            end = t + seconds
            while t < end:
                if changed is not None:
                    self.chunks.append((t, self.frame(changed, len(self.chunks))))
                t += FRAME_S
        self.duration = t

    @staticmethod
    def frame(changed: dict[int, int], index: int) -> bytes:
        channels = [CENTER] * 16
        for channel, value in {**REST, **changed}.items():
            channels[channel] = value
        bits = sum(value << (11 * i) for i, value in enumerate(channels))
        sequence = index % 15 + 1
        frame = bytes([0x0F]) + bits.to_bytes(22, "little") + bytes([0, sequence])
        return frame + (b"\0\0\0" if sequence == 1 else b"")


class Live(Replay):
    """实时读串口。align() 说明仿真的 0 时刻对应 time.perf_counter() 的哪一刻。"""

    def __init__(self, port: str | None) -> None:
        self.port = port or find_port()
        self.chunks = deque()
        self.origin = time.perf_counter()
        self.process = subprocess.Popen(
            [sys.executable, "-u", str(Path(__file__).resolve()), self.port],
            stdout=subprocess.PIPE,
            text=True,
        )
        self.thread = threading.Thread(target=self._pump, daemon=True)
        self.thread.start()

    def _pump(self) -> None:
        assert self.process.stdout is not None
        for line in self.process.stdout:
            self.chunks.append(parse(line))

    def align(self, origin: float) -> None:
        self.origin = origin

    def take(self, t: float) -> bytes:
        now = self.origin + t - DELAY_S
        # 启动之前、画面卡住时攒下的旧字节不补：一次全给会把帧粘在一起，还会撑满串口的接收队列
        while self.chunks and self.chunks[0][0] < now - STALE_S:
            self.chunks.popleft()
        return super().take(now)

    def alive(self) -> bool:
        return self.process.poll() is None

    def close(self) -> None:
        self.process.terminate()
        self.process.wait(timeout=5)


def main() -> int:
    import serial

    # 只读：不往串口写任何东西。perf_counter 在各进程之间是同一个时钟
    with serial.Serial(sys.argv[1], 115200, timeout=0.02) as port:
        port.reset_input_buffer()
        while True:
            data = port.read(max(1, port.in_waiting))
            if data:
                print(int(time.perf_counter() * 1e6), data.hex(), flush=True)


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(0)

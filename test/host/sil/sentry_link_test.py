"""哨兵 SIL 的分板模式：两个进程经板间链路的字节相连，合成 SBUS 输入，不需要 MuJoCo。"""

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[2] / "tool" / "robot_model")]
from board_pair import BoardPair, Faults, Process
from sentry_remote_test import (
    CENTER,
    FOLLOW,
    FRAME_TICKS,
    HIGH,
    LEFT_Y,
    LOW,
    RUN,
    SPIN,
    SPRING,
    THREE_WAY,
    encode,
)

PATH = Path(sys.argv[1])


class Rig:
    def __init__(self, faults=None):
        self.pair = BoardPair(PATH, "P", faults)
        self.channels = [CENTER] * 16
        self.channels[RUN] = self.channels[SPRING] = LOW
        self.frames = 0

    def run(self, ticks):
        """整车静止、水平、云台在零位。"""
        for _ in range(ticks):
            if self.pair.tick % FRAME_TICKS == 0:
                frame = encode(self.channels, self.frames % 15 + 1)
                assert self.pair.ask("uart " + frame.hex()) == "ok"
                self.frames += 1
            fields = [0] * 8 + [1, 0, 0, 0] + [0] * 17
            reply = self.pair.ask("step " + " ".join(map(str, fields)))
            self.row = list(map(float, reply.split()))
            assert len(self.row) == 23 and all(map(math.isfinite, self.row))
        self.gimbal, self.chassis = self.pair.boards()
        if not self.chassis.released:
            assert not any(self.row[15:19])
        return self

    def gates(self):
        return self.gimbal.released, self.chassis.released

    def arm(self):
        self.channels[RUN] = LOW
        self.run(100)
        self.channels[RUN] = HIGH
        assert self.run(200).gates() == (1, 1)


def normal():
    rig = Rig()
    rig.channels[RUN] = HIGH
    # 上电时总开关已经开着：链路通了，两块板都不放开
    assert rig.run(300).gates() == (0, 0)
    assert rig.gimbal.online and rig.chassis.online
    rig.arm()
    assert rig.row[1] == FOLLOW and rig.row[13] == 2
    rig.channels[LEFT_Y] = LOW
    rig.run(500)
    assert rig.row[10] > 0.3 and any(rig.row[15:19])  # 指令经链路到了底盘
    rig.channels[LEFT_Y] = CENTER
    rig.channels[THREE_WAY] = LOW
    assert rig.run(500).row[1] == SPIN and rig.row[12] > 1.0
    assert rig.chassis.received > 0.95 * rig.pair.tick / 2  # 2 ms 一帧
    for board in (rig.gimbal, rig.chassis):
        assert board.timeouts == board.gaps == board.rejected == 0
    assert 0 < rig.gimbal.rtt_max_us <= 3000
    # 总开关一关，两块板都锁
    rig.channels[RUN] = LOW
    assert rig.run(40).gates() == (0, 0)
    rig.pair.close()


def cut():
    rig = Rig()
    rig.run(100)
    rig.arm()
    rig.channels[LEFT_Y] = LOW
    rig.run(500)
    start = rig.pair.tick / 1000
    rig.pair.faults.cuts.append((start, start + 0.5))
    # 断线：底盘约 50 ms 锁住，云台不受影响
    assert rig.run(40).gates() == (1, 1)
    assert rig.run(20).gates() == (1, 0)
    assert not rig.gimbal.online
    # 接回来：底盘保持锁住，重新拨总开关才放开
    assert rig.run(640).gates() == (1, 0)
    assert rig.gimbal.online and rig.chassis.online
    rig.channels[LEFT_Y] = CENTER
    rig.arm()
    rig.pair.close()


def noisy():
    # 5% 丢帧、5% 坏字节：不误锁，坏帧都被校验挡下
    rig = Rig(Faults(loss=0.05, corruption=0.05))
    rig.run(100)
    rig.arm()
    rig.channels[LEFT_Y] = LOW
    for _ in range(40):
        assert rig.run(50).gates() == (1, 1)
    assert rig.row[10] > 0.3
    assert rig.gimbal.timeouts > 0 and rig.chassis.gaps > 0
    assert rig.gimbal.rejected + rig.chassis.rejected > 0
    rig.pair.close()


def restart():
    # 任一块板单独重启，总开关一直开着：底盘锁住，不自己放开；重新拨总开关才放开。
    # 云台板重启后确认序号从头数，可能与底盘记着的相同，也不能误放或放不开
    for board in ("gimbal", "chassis"):
        for arms in (1, 2):
            rig = Rig()
            rig.run(100)
            for _ in range(arms):
                rig.arm()
            rig.channels[LEFT_Y] = LOW
            rig.run(300)
            rig.pair.restart(board)
            for _ in range(20):
                assert rig.run(20).gates()[1] == 0, (board, arms)
            assert rig.gates()[0] == (board == "chassis")
            rig.channels[LEFT_Y] = CENTER
            rig.arm()
            rig.pair.close()


def misuse():
    whole = Process(PATH, "P remote", "ok 29")
    whole.send("board")
    assert whole.process.stdout.readline().startswith("error")
    whole.close()


for scenario in (normal, cut, noisy, restart, misuse):
    scenario()

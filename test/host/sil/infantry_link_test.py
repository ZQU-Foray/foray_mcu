"""步兵 SIL 的分板模式：两个进程经板间链路的字节相连，合成 SBUS 输入，不需要 MuJoCo。"""

import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parents[2] / "tool" / "robot_model")]
from board_pair import INFANTRY, BoardPair, Faults, Process
from sentry_remote_test import (
    CENTER,
    DOWN,
    FRAME_TICKS,
    FREE,
    HIGH,
    LEFT_Y,
    REST,
    RUN,
    UP,
    encode,
)

PATH = Path()  # SIL 可执行文件，main 里从命令行取（pytest 收集时只导入、不运行）
REPLY = 69
VALID, MODE = 0, 3
TARGET = slice(12, 16)
VX = 16
CHASSIS_TORQUE = slice(21, 29)
PITCH_RATIO = 48 / 22


class Rig:
    def __init__(self, faults=None, setup=None):
        self.pair = BoardPair(PATH, "PL truth", faults, setup, INFANTRY)
        self.motor = [0.0] * 4  # 云台四个电机（或关节）的角度
        self.follow = False  # 云台关节理想地跟住目标（不给 gimbal setup 时才用）
        self.channels = [CENTER] * 16
        for channel, value in REST.items():
            self.channels[channel] = value
        self.frames = 0

    def run(self, ticks):
        """整车静止、水平。"""
        for _ in range(ticks):
            if self.pair.tick % FRAME_TICKS == 0:
                frame = encode(self.channels, self.frames % 15 + 1)
                assert self.pair.ask("uart " + frame.hex()) == "ok"
                self.frames += 1
            fields = [0] * 9 + [1, 0, 0, 0, 0, 0, 0] + self.motor + [0] * 24
            reply = self.pair.ask("step " + " ".join(map(str, fields)))
            self.row = list(map(float, reply.split()))
            assert len(self.row) == REPLY and all(map(math.isfinite, self.row))
            if self.follow and self.row[VALID]:
                self.motor = self.row[TARGET]
        self.gimbal, self.chassis = self.pair.boards()
        if not self.chassis.released:
            assert not any(self.row[CHASSIS_TORQUE])
        return self

    def gates(self):
        return self.gimbal.released, self.chassis.released

    def arm(self):
        self.channels[RUN] = DOWN
        self.run(400)  # 下档要停够 300 ms，拨上才算
        self.channels[RUN] = UP
        assert self.run(200).gates() == (1, 1)


def normal():
    rig = Rig()
    rig.follow = True
    rig.channels[RUN] = UP
    # 上电时运行拨杆已经在上档：链路通了，两块板都不放开
    assert rig.run(300).gates() == (0, 0)
    assert rig.gimbal.online and rig.chassis.online
    rig.arm()
    # 收起：大小 yaw 在零位稳住 0.15 s 后是收纳转向（FREE）
    assert rig.row[VALID] == 1 and rig.run(300).row[MODE] == FREE
    rig.channels[LEFT_Y] = HIGH
    rig.run(500)
    assert rig.row[VX] > 0.3 and any(rig.row[CHASSIS_TORQUE])  # 指令经链路到了底盘
    rig.channels[LEFT_Y] = CENTER
    # 运行拨杆中档：云台照常，底盘指令 DISABLED，两块板的安全门都放开
    rig.channels[RUN] = CENTER
    assert rig.run(100).gates() == (1, 1) and rig.row[MODE] == 0
    rig.channels[RUN] = UP
    assert rig.chassis.received > 0.95 * rig.pair.tick / 2  # 2 ms 一帧
    for board in (rig.gimbal, rig.chassis):
        assert board.timeouts == board.gaps == board.rejected == 0
    assert 0 < rig.gimbal.rtt_max_us <= 3000
    # 运行拨杆一拨到下档，两块板都锁
    rig.channels[RUN] = DOWN
    assert rig.run(40).gates() == (0, 0)
    rig.pair.close()


def cut():
    rig = Rig()
    rig.run(100)
    rig.arm()
    rig.channels[LEFT_Y] = HIGH
    rig.run(500)
    start = rig.pair.tick / 1000
    rig.pair.faults.cuts.append((start, start + 0.5))
    # 断线：底盘约 50 ms 锁住，云台不受影响
    assert rig.run(40).gates() == (1, 1)
    assert rig.run(20).gates() == (1, 0)
    assert not rig.gimbal.online
    # 接回来：底盘保持锁住，重新拨运行拨杆才放开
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
    rig.channels[LEFT_Y] = HIGH
    for _ in range(40):
        assert rig.run(50).gates() == (1, 1)
    assert rig.row[VX] > 0.3
    assert rig.gimbal.timeouts > 0 and rig.chassis.gaps > 0
    assert rig.gimbal.rejected + rig.chassis.rejected > 0
    rig.pair.close()


def restart():
    # 任一块板单独重启，运行拨杆一直在上档：底盘锁住，不自己放开；重新拨运行拨杆才放开
    for board in ("gimbal", "chassis"):
        rig = Rig()
        rig.run(100)
        rig.arm()
        rig.channels[LEFT_Y] = HIGH
        rig.run(300)
        rig.pair.restart(board)
        for _ in range(20):
            assert rig.run(20).gates()[1] == 0, board
        assert rig.gates()[0] == (board == "chassis")
        rig.channels[LEFT_Y] = CENTER
        rig.arm()
        rig.pair.close()


def assembly():
    # 实车装配与固件默认不同：setup 给对了方向、零位、电调 ID，关节角与力矩方向就对。
    # 云台四个关节是"方向 零点 行程中点"，pitch 的 48:22 在固件里，电机角 = 零点 + 方向 × 减速比 × 关节角
    gimbal = [(-1, 2.0, 0.0), (1, 6.0, 0.0), (-1, 0.5, 1.34), (1, 1.0, -0.65)]
    ratio = [1.0, 1.0, 1.0, PITCH_RATIO]
    wheels = [(3, -1), (1, 1), (4, -1), (2, 1)]  # 左上、左下、右下、右上的电调 ID、方向
    steers = [(2, 1, 0.7), (4, -1, 4.9), (1, 1, 3.9), (3, -1, 0.8)]
    pose = [0.3, -0.5, 1.2, -0.4]
    setup = {
        "gimbal": (
            "gimbal " + " ".join(f"{d} {z} {c}" for d, z, c in gimbal),
            "calibrated",
        ),
        "chassis": (
            "wheel " + " ".join(f"{i} {d}" for i, d in wheels),
            "steer " + " ".join(f"{i} {d} {z}" for i, d, z in steers),
            "manual",
        ),
    }
    rig = Rig(setup=setup)
    rig.motor = [z + d * r * q for (d, z, _), r, q in zip(gimbal, ratio, pose)]
    rig.run(100)
    joints = list(map(float, rig.pair.gimbal.ask("joints").split()))
    assert joints[0::3] == [1, 1, 1, 1]
    assert all(abs(a - b) < 1e-3 for a, b in zip(joints[1::3], pose)), joints[1::3]
    chassis = list(map(float, rig.pair.chassis.ask("joints").split()))
    assert chassis[0::3] == [1] * 8
    rig.arm()
    for index, (esc_id, direction) in enumerate(
        wheels + [(i, d) for i, d, _ in steers]
    ):
        torque = [0.5 * (k == index) for k in range(8)]
        assert rig.pair.chassis.ask("manual " + " ".join(map(str, torque))) == "ok"
        rig.run(5)
        # 输出按电调 ID 排（先四轮、后四舵）、是电机侧的方向
        base = 0 if index < 4 else 4
        sent = [0.0] * 8
        sent[base + esc_id - 1] = 0.5 * direction
        assert all(abs(a - b) < 1e-3 for a, b in zip(rig.row[CHASSIS_TORQUE], sent))
    rig.pair.close()


def misuse():
    whole = Process(PATH, "PL truth remote", "ok 44")
    whole.send("board")
    assert whole.process.stdout.readline().startswith("error")
    whole.close()


def main():
    global PATH
    PATH = Path(sys.argv[1])
    for scenario in (normal, cut, noisy, restart, assembly, misuse):
        scenario()


if __name__ == "__main__":
    main()

"""步兵 SIL 的遥控模式：合成 SBUS 字节，经固件的 Remote、Arbiter、SafetyGate 到力矩，不需要 MuJoCo。

整车静止、水平；云台四个关节理想地跟住上一拍的目标（这样折叠走得完），底盘关节不动。
"""

import math
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from sentry_remote_test import (
    CENTER,
    CHASSIS,
    DISABLED,
    DOWN,
    FOLLOW,
    FOURTH,
    FRAME_TICKS,
    FREE,
    HIGH,
    LEFT_X,
    LEFT_Y,
    LOW,
    REST,
    RIGHT_X,
    RIGHT_Y,
    RUN,
    SPIN,
    UP,
    encode,
)

FIELDS = 44
REPLY = 69
DEPLOYED = 2  # 回答里折叠状态：收起、展开中、展开、收起中
# 回答里的位置：有效、折叠状态、阶段、底盘模式、在瞄准，后面是浮点
VALID, FOLD, MODE = 0, 1, 3
TARGET = slice(12, 16)  # 四个关节的目标
SMALL_YAW_TARGET, PITCH_TARGET = 13, 15
VX, VY, WZ = 16, 17, 18
CHASSIS_TORQUE = slice(21, 29)


class Rig:
    def __init__(self, options, setup=()):
        self.process = subprocess.Popen(
            [sys.argv[1]],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            encoding="utf-8",
        )
        for line in setup:
            assert self.ask(f"setup {line}") == "ok"
        assert self.ask(f"init {options}") == f"ok {FIELDS}"
        self.channels = [CENTER] * 16
        for channel, value in REST.items():
            self.channels[channel] = value
        self.on = True
        self.flags = 0
        self.tick = self.frames = 0
        self.joints = [0.0] * 4  # 云台关节角，理想地跟住目标

    def ask(self, line):
        self.process.stdin.write(line + "\n")
        self.process.stdin.flush()
        return self.process.stdout.readline().strip()

    def run(self, ticks):
        for _ in range(ticks):
            if self.on and self.tick % FRAME_TICKS == 0:
                frame = encode(self.channels, self.frames % 15 + 1, self.flags)
                assert self.ask("uart " + frame.hex()) == "ok"
                self.frames += 1
            self.tick += 1
            fields = [0] * 9 + [1, 0, 0, 0, 0, 0, 0] + self.joints + [0] * 24
            reply = self.ask("step " + " ".join(map(str, fields))).split()
            assert len(reply) == REPLY, reply
            row = list(map(float, reply))
            assert all(map(math.isfinite, row))
            if row[VALID]:
                self.joints = row[TARGET]
        status = list(map(float, self.ask("remote").split()))
        assert len(status) == 17
        self.row, self.status = row, status
        return self

    def released(self):
        """云台、底盘两个安全门要一致；锁住时四个云台关节与八个底盘关节都不出力。"""
        gimbal, chassis = self.status[13], self.status[14]
        assert gimbal == chassis
        if not gimbal:
            assert not any(self.row[8:12]) and not any(self.row[CHASSIS_TORQUE])
        return bool(gimbal)

    def hold(self, channel, value, ticks=500):
        self.channels[channel] = value
        self.run(ticks)
        self.channels[channel] = CENTER
        return self.row

    def arm(self):
        self.channels[RUN] = DOWN
        self.run(400)  # 下档要停够 300 ms，拨上才算
        self.channels[RUN] = UP
        assert self.run(300).released()

    def close(self):
        self.process.communicate("quit\n", timeout=5)


def hold_fold(rig, motor, ticks, pitch=None):
    """每拍把折叠电机的反馈固定在 motor（其余关节照常理想跟随），返回第一次进入 SPIN 的拍号。"""
    first = None
    for tick in range(ticks):
        rig.joints[2] = motor
        if pitch is not None:
            rig.joints[3] = pitch
        rig.run(1)
        if first is None and rig.row[MODE] == SPIN:
            first = tick
    return first


def toggle_spin(rig, motor, pitch=None):
    """底盘拨杆从小陀螺档拨开再拨回来（重新请求）。"""
    rig.channels[CHASSIS] = UP
    hold_fold(rig, motor, 50, pitch)
    rig.channels[CHASSIS] = DOWN


def fold_lock():
    """折叠的锁止要按实时测量确认：重新使能、偏离展开位都不能直接批准小陀螺（Codex 复审的 A、B 两条）。"""
    deployed = 2.6616
    # A：重新使能时已经请求了展开与小陀螺
    for motor in (2.61, deployed):
        rig = Rig("PL truth remote")
        rig.channels[FOURTH] = UP
        rig.channels[CHASSIS] = DOWN
        rig.channels[RUN] = DOWN
        rig.joints = [0.0, 0.0, motor, -1.06]
        rig.run(400)
        rig.channels[RUN] = UP
        # 2.61 离展开位 0.052 rad，确认不了锁止；展开位上也不接着上电前就拨着的小陀螺
        assert hold_fold(rig, motor, 400, -1.06) is None, motor
        toggle_spin(rig, motor, -1.06)
        first = hold_fold(rig, motor, 400, -1.06)
        assert (first is None) == (motor != deployed), (motor, first)
        rig.close()

    # B：正常展开之后折叠偏离
    rig = Rig("PL truth remote")
    rig.arm()
    rig.channels[FOURTH] = UP
    rig.run(2500)
    assert rig.row[FOLD] == DEPLOYED and rig.row[MODE] == FOLLOW
    hold_fold(rig, 2.40, 300)
    rig.channels[CHASSIS] = DOWN
    assert hold_fold(rig, 2.40, 400) is None  # 偏离时新的小陀螺请求不批准
    rig.channels[CHASSIS] = UP
    hold_fold(rig, deployed, 300)  # 回到展开位，重新确认锁止
    rig.channels[CHASSIS] = DOWN
    assert hold_fold(rig, deployed, 300) is not None
    hold_fold(rig, 2.40, 400)  # 自转中偏离：退出小陀螺
    assert rig.row[MODE] == FOLLOW
    assert hold_fold(rig, deployed, 500) is None  # 回到展开位也不自己重新开始
    toggle_spin(rig, deployed)
    assert hold_fold(rig, deployed, 400) is not None
    # 越过展开侧的界限（2.6854，死点之前）：撤销，退出小陀螺
    hold_fold(rig, 2.70, 300)
    assert rig.row[MODE] == FOLLOW
    hold_fold(rig, deployed, 300)
    toggle_spin(rig, deployed)
    assert hold_fold(rig, deployed, 300) is not None
    # 反馈在撤销阈值（展开位 −0.06）附近来回：照样撤销
    ticks = 0
    while rig.row[MODE] == SPIN and ticks < 1200:
        hold_fold(rig, 2.594 + 0.012 * math.sin(2 * math.pi * ticks / 160.0), 1)
        ticks += 1
    assert rig.row[MODE] == FOLLOW and ticks < 600, ticks
    rig.close()

    # 展开途中拨的小陀螺：等展开完直接转，不用重新拨
    rig = Rig("PL truth remote")
    rig.arm()
    rig.channels[FOURTH] = UP
    rig.run(200)
    rig.channels[CHASSIS] = DOWN
    first = None
    for tick in range(3000):
        rig.run(1)
        assert rig.row[MODE] != SPIN or rig.row[FOLD] == DEPLOYED
        if first is None and rig.row[MODE] == SPIN:
            first = tick
    assert first is not None
    rig.close()


def main():
    rig = Rig("PL truth remote")
    # 上电时运行拨杆已经在上档：连上了也不放开，要拨回下档再拨上
    rig.channels[RUN] = UP
    assert not rig.run(300).released() and rig.status[0] == 1
    rig.arm()
    # 收起：大小 yaw 稳在零位后是收纳转向（FREE，右摇杆 x 给 wz）
    assert rig.row[VALID] == 1 and rig.row[MODE] == FREE and rig.row[WZ] == 0.0
    # 运行拨杆中档：只开云台，底盘锁住；拨回上档不用重新确认
    rig.channels[RUN] = CENTER
    assert rig.run(100).released() and rig.row[MODE] == DISABLED and rig.row[VALID]
    rig.channels[RUN] = UP
    assert rig.run(100).released() and rig.row[MODE] == FREE

    # 左摇杆：上 → 前进，右 → 往右（vy 向左为正）；松手回零
    # （底盘按加速度上限约 1 m/s² 爬升、回落）
    row = rig.hold(LEFT_Y, HIGH)
    assert row[VX] > 0.3 and abs(row[VY]) < 0.05
    rig.run(700)
    row = rig.hold(LEFT_X, HIGH)
    assert row[VY] < -0.3 and abs(row[VX]) < 0.1
    row = rig.run(1500).row
    assert abs(row[VX]) < 0.01 and abs(row[VY]) < 0.01
    # 右摇杆 x：收起时转底盘，右 → 右转（wz 逆时针为正，按 4 rad/s² 爬升），大小 yaw 目标留在零位；
    # 收起时 pitch 锁在承托位 0，推上推下都不动
    row = rig.hold(RIGHT_X, HIGH, 200)
    assert row[MODE] == FREE and row[WZ] < -0.5, row[WZ]
    assert abs(row[TARGET][0]) < 1e-4 and abs(row[SMALL_YAW_TARGET]) < 1e-4
    assert abs(rig.run(700).row[WZ]) < 0.01  # 松手回零
    for value in (LOW, HIGH):
        assert abs(rig.hold(RIGHT_Y, value, 300)[PITCH_TARGET]) < 1e-4
    rig.run(100)

    # 收起时拨小陀螺：云台不许可，仍是收纳转向
    rig.channels[CHASSIS] = DOWN
    assert rig.run(300).row[MODE] == FREE
    rig.channels[CHASSIS] = UP
    # 第四个拨杆上档展开，展开锁止后才许可小陀螺
    rig.channels[FOURTH] = UP
    for _ in range(40):
        if rig.run(100).row[FOLD] == DEPLOYED:
            break
    assert rig.row[FOLD] == DEPLOYED
    # 展开锁止后 pitch 跟摇杆：上 → 抬头（pitch 低头为正，减小）
    rig.run(200)
    before = rig.row[PITCH_TARGET]
    assert rig.hold(RIGHT_Y, LOW, 100)[PITCH_TARGET] < before - 0.05
    rig.channels[CHASSIS] = DOWN
    assert rig.run(100).row[MODE] == SPIN
    # 自转指令从跟随时的 wz（这时大 yaw 偏着，约 −2 rad/s）按 4 rad/s² 爬到 2 rad/s
    assert rig.run(1200).row[WZ] > 1.9
    rig.channels[CHASSIS] = UP
    assert rig.run(100).row[MODE] == FOLLOW
    # 第四个拨杆回下档：收起
    rig.channels[FOURTH] = DOWN
    for _ in range(40):
        if rig.run(100).row[FOLD] == 0:
            break
    assert rig.row[FOLD] == 0

    # 推着摇杆断开：接收机不再发约 100 ms 锁住；连发丢帧标志第 3 帧、失控保护第 1 帧就锁住；
    # 恢复后保持锁住，重新拨才放开
    for cut in ("silent", "lost", "failsafe"):
        rig.channels[LEFT_Y] = HIGH
        assert rig.run(200).released()
        rig.on = cut != "silent"
        rig.flags = {"silent": 0, "lost": 0x04, "failsafe": 0x0C}[cut]
        assert rig.run(60).released() == (cut == "silent")
        assert not rig.run(70).released()
        rig.on, rig.flags = True, 0
        rig.channels[LEFT_Y] = CENTER
        assert not rig.run(300).released() and rig.status[0] == 1
        rig.arm()
    assert rig.status[2] == 0  # 一帧都没有拒收
    assert rig.ask("reset").startswith("error")
    rig.close()

    fold_lock()

    # 云台零点没标定（给了电机侧的占位参数、没给 calibrated）：放开安全门后云台不出力，
    # 大 yaw 角不可信，底盘也不跟随（指令 DISABLED，八个关节不出力）
    rig = Rig("PL truth remote", ("gimbal 1 0 0 1 0 0 1 0 1.34 1 0 -0.65",))
    rig.joints = [
        1.0,
        0.0,
        0.0,
        0.0,
    ]  # 大 yaw 电机角 1 rad，固件按占位零点当成关节角 1 rad
    rig.arm()
    assert rig.row[VALID] == 0 and rig.row[MODE] == DISABLED
    assert not any(rig.row[8:12]) and not any(rig.row[CHASSIS_TORQUE])
    rig.close()

    # 剧本模式不接受串口字节；力控分配组不能进遥控模式
    result = subprocess.run(
        [sys.argv[1]],
        input="init P truth\nuart 0F\nremote\ninit A0 truth remote\nquit\n",
        text=True,
        capture_output=True,
        check=True,
        encoding="utf-8",
    )
    assert [line.split()[0] for line in result.stdout.splitlines()] == [
        "ok",
        "error",
        "error",
        "error",
    ]


if __name__ == "__main__":
    main()

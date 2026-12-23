"""哨兵 SIL 的遥控模式：合成 SBUS 字节，经固件的 Remote、Arbiter、SafetyGate 到力矩，不需要 MuJoCo。"""

import math
import subprocess
import sys

FRAME_TICKS = 14  # 接收机约 14 ms 一帧
LOW, CENTER, HIGH = 353, 1024, 1694
DISABLED, FOLLOW, SPIN, FREE = 0, 1, 2, 3
# 通道从 0 起（哨兵云台 profile 的遥控布局）：四根摇杆，再是四个三档拨杆
RIGHT_X, RIGHT_Y, LEFT_Y, LEFT_X = 0, 1, 2, 3
RUN, CHASSIS, AIM, FOURTH = 4, 5, 6, 7
# 摇杆：右往右、左往上、左往右是 HIGH，右往上是 LOW；拨杆拨到最上面是 LOW（ET16S 实测）
UP, DOWN = LOW, HIGH
# 拨杆不动时：运行下档（停止）、底盘上档（跟随）、瞄准下档（手动）、第四个下档
REST = {RUN: DOWN, CHASSIS: UP, AIM: DOWN, FOURTH: DOWN}


def encode(channels, sequence, flags=0):
    """一帧 SBUS；帧尾是 1–15 循环的序号，与现在的接收机相同，序号 1 的帧后多三个 0。"""
    bits = sum(value << (11 * i) for i, value in enumerate(channels))
    frame = bytes([0x0F]) + bits.to_bytes(22, "little") + bytes([flags, sequence])
    return frame + (b"\0\0\0" if sequence == 1 else b"")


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
        assert self.ask(f"init {options}") == "ok 29"
        self.channels = [CENTER] * 16
        for channel, value in REST.items():
            self.channels[channel] = value
        self.on = True
        self.flags = 0
        self.tick = self.frames = 0

    def ask(self, line):
        self.process.stdin.write(line + "\n")
        self.process.stdin.flush()
        return self.process.stdout.readline().strip()

    def run(self, ticks):
        """整车静止、水平、云台在零位；返回最后一拍的输出与遥控状态。"""
        for _ in range(ticks):
            if self.on and self.tick % FRAME_TICKS == 0:
                frame = encode(self.channels, self.frames % 15 + 1, self.flags)
                assert self.ask("uart " + frame.hex()) == "ok"
                self.frames += 1
            self.tick += 1
            fields = [0] * 8 + [1, 0, 0, 0] + [0] * 17
            row = list(
                map(float, self.ask("step " + " ".join(map(str, fields))).split())
            )
            assert len(row) == 23 and all(map(math.isfinite, row))
        status = list(map(float, self.ask("remote").split()))
        assert len(status) == 17
        self.row, self.status = row, status
        return self

    def released(self):
        """云台、底盘两个安全门要一致；锁住时七个关节都不出力。"""
        gimbal, chassis = self.status[13], self.status[14]
        assert gimbal == chassis
        if not gimbal:
            assert not any(self.row[4:7]) and not any(self.row[15:19])
        return bool(gimbal)

    def hold(self, channel, value, ticks=500):
        self.channels[channel] = value
        self.run(ticks)
        self.channels[channel] = CENTER
        return self.row

    def close(self):
        self.process.communicate("quit\n", timeout=5)


def main():
    rig = Rig("P remote")
    # 上电时运行拨杆已经在上档：连上了也不放开，要拨回下档再拨上
    rig.channels[RUN] = UP
    assert not rig.run(300).released() and rig.status[0] == 1
    # 接收机一帧异常的下档：之前没停够，回到上档也不算拨上
    rig.channels[RUN] = DOWN
    rig.run(FRAME_TICKS)
    rig.channels[RUN] = UP
    assert not rig.run(300).released()
    # 用到的通道全是 0（接收机出错）：当坏帧扔掉，不会被当成上档；断开后要重新停够
    rig.channels[RUN] = DOWN
    rig.run(400)
    saved = rig.channels[:8]
    rig.channels[:8] = [0] * 8
    assert not rig.run(300).released() and rig.status[0] == 0
    rig.channels[:8] = saved
    rig.channels[RUN] = DOWN
    assert not rig.run(400).released()  # 下档要停够 300 ms，拨上才算
    rig.channels[RUN] = UP
    assert rig.run(200).released()
    assert rig.row[0] == 1 and rig.row[1] == FOLLOW and rig.row[13] == 2
    # 运行拨杆中档：只开云台，底盘锁住；拨回上档不用重新确认
    rig.channels[RUN] = CENTER
    assert rig.run(100).released() and rig.row[1] == DISABLED
    rig.channels[RUN] = UP
    assert rig.run(100).released() and rig.row[1] == FOLLOW

    # 左摇杆：上 → 前进，右 → 往右（vy 向左为正）；松手回零。底盘按加速度上限（约 1 m/s²）爬升
    row = rig.hold(LEFT_Y, HIGH)
    assert row[10] > 0.3 and abs(row[11]) < 0.05
    rig.run(700)
    row = rig.hold(LEFT_X, HIGH)
    assert row[11] < -0.3 and abs(row[10]) < 0.1
    row = rig.run(1500).row
    assert abs(row[10]) < 0.01 and abs(row[11]) < 0.01
    # 右摇杆：右 → 枪管往右（yaw 减小），上 → 抬头（pitch 低头为正，减小）
    assert rig.hold(RIGHT_X, HIGH)[8] < -0.05
    assert rig.hold(RIGHT_Y, LOW)[9] < -0.05
    rig.run(100)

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
        rig.channels[RUN] = DOWN
        rig.run(400)
        rig.channels[RUN] = UP
        assert rig.run(200).released()
    assert rig.status[2] == 0  # 一帧都没有拒收
    assert rig.ask("reset").startswith("error")
    # 底盘拨杆（两档）：下档小陀螺，上档跟随；中档没有绑定（遥控上没有不跟随），按跟随处理
    assert rig.row[1] == FOLLOW
    rig.channels[CHASSIS] = DOWN
    assert rig.run(500).row[1] == SPIN and rig.row[12] > 1.0
    rig.channels[CHASSIS] = CENTER
    assert rig.run(100).row[1] == FOLLOW
    rig.channels[CHASSIS] = UP
    assert rig.run(100).row[1] == FOLLOW
    rig.close()

    # 云台零点没标定（给了电机侧的占位参数、没给 calibrated）：放开安全门后云台不出力，
    # 大 yaw 角不可信，底盘也不跟随（指令 DISABLED，轮不出力）
    rig = Rig("P remote", ("gimbal 1 0 0 1 0 0 1 0 -0.3",))
    rig.channels[RUN] = DOWN
    rig.run(400)
    rig.channels[RUN] = UP
    assert rig.run(300).released()
    assert rig.row[0] == 0 and rig.row[1] == DISABLED
    assert not any(rig.row[4:7]) and not any(rig.row[15:19])
    rig.close()

    # 剧本模式不接受串口字节
    result = subprocess.run(
        [sys.argv[1]],
        input="init P\nuart 0F\nremote\nquit\n",
        text=True,
        encoding="utf-8",
        capture_output=True,
        check=True,
    )
    assert [line.split()[0] for line in result.stdout.splitlines()] == [
        "ok",
        "error",
        "error",
    ]


if __name__ == "__main__":
    main()

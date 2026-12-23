"""验证哨兵 SIL 的协议、云台使能与重力前馈、底盘方向、失能与复位，不需要 MuJoCo。"""

import math
import subprocess
import sys

FIELDS = 29  # 输入：8 个指令 + 4 + 3 姿态 + 3 + 3 云台关节 + 4 + 4 轮
COLUMNS = 23  # 输出：4 个云台状态 + 3 力矩 + 3 目标 + 3 底盘指令 + 相位、原因 + 4 轮力矩 + 4 轮 f̂
WHEEL = slice(15, 19)


def simulate(law):
    lines = [f"init {law}"]

    # 静止、水平、云台在零位；vx 0.4 m/s 前进（FREE，wz 0），wheel 给一个轮扰动转速
    def step(mode=3, vx=0.4, spin_axis=None):
        wheel_rate = [0.0] * 4
        if spin_axis is not None:
            wheel_rate[spin_axis] = 10.0
        fields = (
            [mode, 0, 0, 0, 0, vx, 0, 0]
            + [1, 0, 0, 0]
            + [0] * 3
            + [0] * 6
            + [0] * 4
            + wheel_rate
        )
        assert len(fields) == FIELDS
        lines.append("step " + " ".join(map(str, fields)))

    for _ in range(100):
        step()
    for i in range(4):
        step(spin_axis=i)
    step(mode=0)
    step(mode=0)
    step()
    lines.append("reset")
    step()
    step()
    step()
    result = subprocess.run(
        [sys.argv[1]],
        input="\n".join(lines + ["quit", ""]),
        text=True,
        encoding="utf-8",
        capture_output=True,
        check=True,
    )
    replies = result.stdout.splitlines()
    assert replies.pop(0) == f"ok {FIELDS}"
    assert replies.pop(-4) == "ok"
    rows = [list(map(float, line.split())) for line in replies]
    assert len(rows) == 110
    for row in rows:
        assert len(row) == COLUMNS and all(map(math.isfinite, row))
        assert max(map(abs, row[4:7])) <= 7.0
        assert max(map(abs, row[WHEEL])) <= 2.46
    return rows


def main():
    rows = simulate("P")
    # 云台：一使能就出力；零位、水平时 pitch 只有重力前馈：发射机构质心在轴前，重力往低头（正）方向拉，
    # 保持力矩往抬头方向给。FREE 时跟随窗口放开到 π
    running = rows[50]
    assert running[0] == 1 and abs(running[3] - math.pi) < 1e-5
    assert running[6] < -0.5 and abs(running[4]) < 0.05
    # 底盘：前进 0.4 m/s。全向轮按逆时针切向为正，左侧两轮（135°、−135°）反转、右侧两轮正转
    assert running[13] == 2 and running[10] > 0
    assert running[15] < 0 and running[16] < 0 and running[17] > 0 and running[18] > 0
    # 逐轮扰动：被扰动的那个轮的力矩往回拉
    for i, row in enumerate(rows[100:104]):
        assert row[15 + i] < -0.1
    # 指令 DISABLED：底盘不出力；复位：云台撤销一拍、底盘被安全门锁住
    assert rows[105][13] == 0 and not any(rows[105][WHEEL])
    assert rows[107][0] == 0 and rows[107][14] == 6 and not any(rows[107][WHEEL])
    assert rows[-1][0] == 1
    assert not any(rows[50][19:23])  # PID 时轮 f̂ 为 0

    lad = simulate("L")
    assert lad[50][WHEEL] != rows[50][WHEEL] and any(lad[50][19:23])
    assert [r[4:10] for r in lad] == [r[4:10] for r in rows]  # 云台不受轮控制律影响


if __name__ == "__main__":
    main()

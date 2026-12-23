"""验证步兵 SIL 的指令周期、关节映射、对位和复位，不需要 MuJoCo。"""

import math
import subprocess
import sys


def simulate(group, feedback, pose=(0, 0, 0, 0)):
    lines = [f"init {group} {feedback}"]

    # 底盘按轮 1–4、舵 1–4 排列。直行时先让一个舵偏离，回正后逐个扰动速度。
    def step(axis=None, offset=False, mode=3):
        angles = [0.0] * 8
        rates = [0.0] * 8
        if offset:
            angles[5] = 0.4
        if axis is not None:
            rates[axis] = 15.0
        fields = (
            [0, mode, 0, 0, 0, 0, 0.4, 0, 0, 1] + [0] * 14 + angles + rates + list(pose)
        )
        lines.append("step " + " ".join(map(str, fields)))

    for _ in range(10):
        step(offset=True)
    for _ in range(100):
        step()
    for i in range(8):
        step(i)
    step()  # 第 118 拍采样，下一拍的失能请求到 120 拍才生效
    step(mode=0)
    step(mode=0)
    step()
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
    assert replies.pop(0) == "ok 44"
    assert replies.pop(-4) == "ok"
    rows = [list(map(float, line.split())) for line in replies]
    assert len(rows) == 126
    for row in rows:
        assert len(row) == 69 and all(map(math.isfinite, row))
        assert max(map(abs, row[21:25])) <= 2.46
        assert max(map(abs, row[25:29])) <= 1.0
    assert rows[9][19] == 1 and rows[9][26] < 0
    assert not any(rows[9][21:25])
    assert rows[109][19] == 2 and min(rows[109][21:25]) > 0
    assert rows[119][19] == 2
    assert rows[120][20] == 5 and rows[123][20] == 6  # 指令失能、复位锁门
    for row in (rows[120], rows[123]):
        assert row[19] == 0 and not any(row[21:29])
    assert rows[-1][19] == 2
    return [row[:-1] for row in rows]  # 排除宿主机计时


def main():
    rows = simulate("P", "truth")
    for i, row in enumerate(rows[110:118]):
        assert row[19] == 2 and row[21 + i] < -0.1
        if i < 4:
            assert sum(value < 0 for value in row[21:25]) == 1

    # PL 只换舵向：轮力矩与 P 逐拍相同；舵向走固件 LADRC，与 A0 逐拍相同（测量是脚本给的，
    # 舵力矩不受轮子影响），力控诊断全为 0。P 的舵向 ESO 诊断为 0，PL 运行时不为 0。
    pl = simulate("PL", "truth")
    reference = simulate("A0", "truth")
    for row, p_row, a_row in zip(pl, rows, reference):
        assert row[21:25] == p_row[21:25]
        assert row[25:29] == a_row[25:29]
        assert not any(row[29:59])
        assert not any(p_row[59:63])
    assert pl[109][25:29] != rows[109][25:29]
    assert any(pl[109][59:63])

    # L 再把轮换成固件 LADRC：舵力矩与 PL 逐拍相同，轮力矩与 P 不同；力控诊断为 0，
    # 轮侧 f̂ 一列是固件轮 ESO 的估计，运行时不为 0。
    lad = simulate("L", "truth")
    for row, pl_row in zip(lad, pl):
        assert row[25:29] == pl_row[25:29]
        assert not any(row[29:55])
    assert lad[109][21:25] != rows[109][21:25]
    assert any(lad[109][55:59])
    assert not any(pl[109][55:59])

    for group in ("A0", "A1", "B0", "B1"):
        rows = simulate(group, "sensors")
        # 伪造平移速度和航向，传感器档应逐拍不变。真值档对平移速度敏感。
        fake = (-1, 1, 0, 0.25)
        assert rows == simulate(group, "sensors", fake)
        assert rows[109][29:32] != simulate(group, "truth", fake)[109][29:32]
        assert any(rows[109][51:55]) == group.endswith("1")
        for row in rows:
            assert not row[67]
            if row[19] != 2:
                assert not any(row[21:25] + row[29:59])
            for i in range(4):
                assert abs(row[21 + i] - row[47 + i] - row[51 + i]) < 0.00031


if __name__ == "__main__":
    main()

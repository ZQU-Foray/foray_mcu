"""从本目录的台架记录复现 README 里的结论（2026-12-22，达妙 4310 一拖四，四台散放在台架上）。

    python analyze.py

记录由同目录的 .tcl 经 OpenOCD 产生：bytes、dir、drive 运行时暂停云台固件、直接往 FDCAN1 写 0x3FE 控制帧；
rec 只读，固件照常运行。每行 "<编号>:<角度>,<转速原始值>,<电流原始值>,<温度>,<状态>[:<累计帧数>]"。
accel、accel2 是空转加速：一台电机给一个指令保持 20 ms 或 60 ms，再发零电流滑行；"F" 行是被测电机按到达顺序的每一帧
（每 1 ms 一帧，帧序号当时钟），格式 "F <段> <RXTS，未开启恒为 0> <角度> <转速原始值> <电流原始值> <状态>"。
"""

from itertools import pairwise
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
COUNTS = 8192


def fields(parts):
    """把 '769:6185,0,-4,19,1:1592' 这样的字段解析成 {电机编号: (角度, 转速, 电流, 状态)}。"""
    out = {}
    for part in parts:
        name, values, *_ = part.split(":")
        v = [int(x) for x in values.split(",")]
        out[int(name) - 0x300] = (v[0], v[1], v[2], v[-1])
    return out


def wrap(delta):
    return (delta + COUNTS // 2) % COUNTS - COUNTS // 2


def byte_order():
    print("== 字节序（bytes.txt）：只给 1 号发一帧，最长 50 ms")
    for line in (HERE / "bytes.txt").read_text(encoding="utf-8").splitlines():
        if line.startswith("T "):
            tag, *rest = line.split()[1:]
            meaning = {
                "T0001": "字节 00 01：高字节在前为 1，低字节在前为 256",
                "T0100": "字节 01 00：高字节在前为 256，低字节在前为 1",
            }
            print(f"  {meaning[tag]} -> {' '.join(rest)}")


def big_endian_pulse():
    print(
        "== 按高字节在前发 +300（drive.txt）：电机读成 11265，保护约 5 ms 内改发零电流"
    )
    for line in (HERE / "drive.txt").read_text(encoding="utf-8").splitlines():
        parts = line.split()
        if line.startswith("R B") and "-drive-" in parts[1] and parts[2] != "acc=0":
            motor = int(parts[1][1])
            _, speed, current, _ = fields(parts[4:])[motor]
            print(f"  电机 {motor}：反馈电流 {current}，转速原始值 {speed}")


def segments():
    """dir.txt：±256 点动（转速原始值 100 封顶）与给 120 后停发。"""
    rows = {}
    for line in (HERE / "dir.txt").read_text(encoding="utf-8").splitlines():
        parts = line.split()
        if not line.startswith("R ") or parts[1] == "idle":
            continue
        tag = parts[1]
        motor = int(tag[1])
        key = tag.rsplit(":", 1)[0] if tag.startswith("H") else tag
        rows.setdefault(key, []).append((int(parts[3]), fields(parts[4:])[motor]))
    return rows


def direction_and_timeout():
    rows = segments()
    print("== 方向（dir.txt）：正指令时反馈的电流、转速、角度都往负走")
    for key in ("H1:256", "H1:-256", "H3:256", "H3:-256"):
        data = rows[key]
        currents = [r[2] for _, r in data]
        travel = sum(wrap(b[1][0] - a[1][0]) for a, b in pairwise(data))
        print(
            f"  {key:8s} 电流 [{min(currents)}, {max(currents)}]  角度变化 {travel:+d} 计数"
        )
    print("== 停发（dir.txt）：给 120 约 100 ms 后不再发帧")
    for motor in (1, 3):
        off = rows[f"D{motor}-off"]
        start = off[0][0]
        lost = next(t for t, r in off if r[3] == 13)
        held = [r[2] for t, r in off if t - start < lost - start - 20]
        print(
            f"  电机 {motor}：停发后电流保持 {min(held)}…{max(held)}，{lost - start} ms 时状态变 13、电流 {dict(off)[lost][2]}"
        )


def hand_turn():
    print("== 手转一圈（rec.txt，只读）：输出轴逆时针一整圈")
    samples = []
    for line in (HERE / "rec.txt").read_text(encoding="utf-8").splitlines():
        if line.startswith("S "):
            parts = line.split()
            samples.append((int(parts[1]), fields(parts[2:])))
    for motor in (1, 2, 3, 4):
        travel = integral = 0.0
        for (t0, a), (t1, b) in pairwise(samples):
            if motor in a and motor in b:
                step = wrap(b[motor][0] - a[motor][0])
                travel += step if abs(step) < 600 else 0  # 读到一半被写的槽
                integral += a[motor][1] * (t1 - t0) / 60000.0
        print(
            f"  电机 {motor}：角度 {travel:+.0f} 计数（{travel / COUNTS:+.3f} 圈），转速原始值积分 {integral:+.1f}"
        )


# 调试助手"参数设置"页里各台的转子惯量（转子侧，kg·m²）；折到输出轴乘减速比 10 的平方
ROTOR_INERTIA = {1: 2.69387e-5, 2: 2.34921e-5, 3: 2.47252e-5, 4: 2.59173e-5}


def frames(name):
    seg = {}
    for line in (HERE / name).read_text(encoding="utf-8").splitlines():
        if line.startswith("F "):
            p = line.split()
            seg.setdefault(p[1], []).append((int(p[3]), int(p[4]), int(p[5])))
    return seg


def angle_rad(samples):
    out = [0]
    for a, b in pairwise(samples):
        out.append(out[-1] + wrap(b[0] - a[0]))
    return np.array(out) * 2.0 * np.pi / COUNTS


def acceleration(t, theta, part):
    return 2.0 * np.polyfit(t[part], theta[part], 2)[0]


def torque_scale():
    """力矩 = 输出轴惯量 × (加速段角加速度 − 滑行段角加速度)：滑行段只有摩擦，相减扣掉摩擦。
    只算了转子惯量（不含齿轮），所以是下限。"""
    print("== 空转加速（accel.txt、accel2.txt）：力矩是下限")
    for name, windows in (
        ("accel.txt", ((8, None),)),
        ("accel2.txt", ((8, 25), (25, 42), (42, None))),
    ):
        for key, on in frames(name).items():
            if not key.endswith(":on"):
                continue
            motor, command = int(key[1]), int(key.split(":")[1])
            coast = frames(name)[key.replace(":on", ":coast")]
            samples = on + coast
            t = np.arange(len(samples)) * 1e-3
            theta = angle_rad(samples)
            down = acceleration(t, theta, slice(len(on) + 12, len(on) + 72))
            inertia = ROTOR_INERTIA[motor] * 100.0
            for lo, hi in windows:
                part = slice(lo, hi if hi else len(on))
                torque = inertia * (acceleration(t, theta, part) - down)
                current = np.mean([s[2] for s in samples[part]])
                print(
                    f"  {name:10s} 电机 {motor} 指令 {command:+5d} 第 {lo}–{hi or len(on)} 帧："
                    f"力矩 {torque:+.3f} N·m（每计数 {abs(torque / command) * 1000:.2f} mN·m），反馈电流均值 {current:+.0f}"
                )


if __name__ == "__main__":
    byte_order()
    big_endian_pulse()
    direction_and_timeout()
    hand_turn()
    torque_scale()

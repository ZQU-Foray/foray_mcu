#!/usr/bin/env python3
"""云台单关节辨识：摆动与匀速往返时录的 CSV → J、摩擦、重力与延迟，并给出要填进 params.hpp 的值。

有匀速往返段时分两步，交替迭代到惯量与延迟不变（一般两轮）：
1. 摩擦：只用匀速段里的样本（转速有两档），τ[k−d] − J·ω̇ = B·ω + Fc·sign(ω) + 重力项。匀速段里惯性力很小，
   但大惯量的关节从加速段过渡过来还在晃，所以按上一轮的 J、d 扣掉；
2. 惯量：摆动段扣掉第 1 步的摩擦，τ[k−d] − B·ω − Fc·sign(ω) = J·ω̇ + 重力项，延迟 d 取 R² 最大的一拍。
第一轮的 J、d 取摆动段一步拟合的结果。摆动时转速一直在变，B 与 Fc 在一个回归里互相顶替（库仑摩擦会估小
10–20%），所以摩擦不从摆动段取。
没有匀速段时（旧录制）退回一步拟合（τ 是下发的总力矩，只用在动的样本；同一个关节的多段合起来拟合）：
    τ[k−d] = J·ω̇ + B·ω + Fc·sign(ω) + 重力项
重力项按关节取：
- pitch：C·cos θ + S·sin θ，θ 是枪管的世界系俯仰（低头为正）→ 最后一个刚体的质心；
- fold：k·τ_模型 + c（四连杆的传动比随角度变，用固件算的重力前馈当形状）；它的等效惯量也随角度变，
  .json 里有惯量表时按表的形状拟合：J 换成 s·J表(q)，并带上 ½·s·J表′(q)·ω²；
- 大小 yaw：常数 c（线缆之类）。底盘要水平。
ω、ω̇ 由编码器角度做 Savitzky–Golay 求得，不用电机报的转速，力矩也过同一个窗口（两边滤波一致）；延迟 d 取 R² 最大的一拍。
B 只作参考（固件只用 Fc）。

用法：
    tool/control/identify_gimbal.py build/ident/pitch_*.csv      # 慢、快两段摆动与两段匀速往返一起给
    tool/control/identify_gimbal.py --selftest
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import gimbal_capture as capture
import numpy as np
from scipy.signal import savgol_filter

SAMPLE_SECONDS = 0.001
WINDOW = 31
RIPPLE_LIMIT = 0.1  # N·m，力矩的窄带纹波超过它就算振荡
POLY = 3
MOVING_SPEED = 0.15
MAX_DELAY = 12
GRAVITY = 9.80665
CHASSIS_MOVING = 0.05  # rad/s
STEADY_SETTLE_S = 0.05  # 匀速段开始后这么久才用：控制回路从加速段过渡过来


@dataclass
class Segment:
    torque: np.ndarray
    rate: np.ndarray
    acceleration: np.ndarray
    gravity: np.ndarray  # 固件算的重力前馈
    barrel_pitch: np.ndarray
    active: np.ndarray
    chassis_rate: float
    shape: np.ndarray  # 惯量随角度的形状，常值惯量时为 1
    slope: np.ndarray  # 它对角度的导数
    ripple: tuple[float, float, float]  # 见 oscillation()
    steady: np.ndarray  # 匀速段里可用的样本；摆动段全为 False


def segment(columns: dict[str, list[float]], joint: str, meta: dict) -> Segment:
    """重采样到均匀的 1 ms；力矩是阶梯量，取"上一条"。"""
    raw = np.array(columns["time_us"])
    time_s = np.concatenate(([0.0], np.cumsum(np.mod(np.diff(raw), 2.0**32)))) * 1e-6
    grid = np.arange(0.0, time_s[-1], SAMPLE_SECONDS)
    held = np.searchsorted(time_s, grid + 1e-9, side="right") - 1

    def smooth(name: str) -> np.ndarray:
        return np.interp(grid, time_s, np.array(columns[name]))

    def step(name: str) -> np.ndarray:
        return np.array(columns[name])[held]

    angle = smooth(f"{joint}_angle")
    shape, slope = np.ones(len(grid)), np.zeros(len(grid))
    table = meta.get("inertia_table")
    if table:
        knots, values = np.array(table["angle_rad"]), np.array(table["inertia"])
        shape = np.interp(angle, knots, values)
        cell = np.clip(np.searchsorted(knots, angle) - 1, 0, len(knots) - 2)
        slope = (np.diff(values) / np.diff(knots))[cell]
    torque = step(f"{joint}_torque")
    active = (step("mode") == 2) & (step("excitation") == 2)
    steady = np.zeros(len(grid), dtype=bool)
    swing = capture.Swing.from_meta(meta)
    if swing is not None and swing.steady and active.any():
        since = grid - grid[int(np.argmax(active))]
        steady = active & np.array([swing.cruising(t, STEADY_SETTLE_S) for t in since])
    return Segment(
        torque=savgol_filter(torque, WINDOW, POLY),
        rate=savgol_filter(angle, WINDOW, POLY, deriv=1, delta=SAMPLE_SECONDS),
        acceleration=savgol_filter(angle, WINDOW, POLY, deriv=2, delta=SAMPLE_SECONDS),
        gravity=step(f"{joint}_gravity"),
        barrel_pitch=smooth("barrel_pitch_rad"),
        active=active,
        ripple=oscillation(torque, active),
        chassis_rate=float(np.max(np.abs(columns["chassis_yaw_rate"]))),
        shape=shape,
        slope=slope,
        steady=steady,
    )


def oscillation(torque: np.ndarray, active: np.ndarray) -> tuple[float, float, float]:
    """激励期间力矩里最强的 15 Hz 以上窄带成分：频率（Hz）、纹波均方根（N·m）、它占纹波功率的比例。"""
    ripple = (torque - np.convolve(torque, np.ones(51) / 51.0, "same"))[active]
    if len(ripple) < 200:
        return 0.0, 0.0, 0.0
    power = np.abs(np.fft.rfft(ripple * np.hanning(len(ripple)))) ** 2
    frequency = np.fft.rfftfreq(len(ripple), SAMPLE_SECONDS)
    peak = int(np.argmax(np.where(frequency > 15.0, power, 0.0)))
    share = power[max(peak - 3, 0) : peak + 4].sum() / max(power.sum(), 1e-12)
    return float(frequency[peak]), float(ripple.std()), float(share)


def gravity_columns(joint: str, s: Segment, index: np.ndarray) -> list[np.ndarray]:
    if joint == "pitch":
        return [np.cos(s.barrel_pitch[index]), np.sin(s.barrel_pitch[index])]
    if joint == "fold":
        return [s.gravity[index], np.ones(len(index))]
    return [np.ones(len(index))]


def solve(a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """最小二乘：系数、标准差（残差前后相关，样本数按求导窗口折算）、残差。"""
    x, *_ = np.linalg.lstsq(a, b, rcond=None)
    residual = b - a @ x
    variance = residual.var() * WINDOW / len(b)
    sigma = np.sqrt(np.diag(np.linalg.pinv(a.T @ a / len(b))) * variance)
    return x, sigma, residual


def fit_friction(
    segments: list[Segment], joint: str, inertia: float, delay: int
) -> dict:
    """匀速段：τ[k−d] − J·ω̇ = B·ω + Fc·sign(ω) + 重力项，J、d 由调用方给。"""
    design, target, speeds = [], [], []
    for s in segments:
        index = np.flatnonzero(s.steady)
        index = index[(index >= WINDOW + delay) & (index < len(s.torque) - WINDOW)]
        rate = s.rate[index]
        acceleration = (
            s.shape[index] * s.acceleration[index] + 0.5 * s.slope[index] * rate**2
        )
        design.append(
            np.column_stack([rate, np.sign(rate)] + gravity_columns(joint, s, index))
        )
        target.append(s.torque[index - delay] - inertia * acceleration)
        if len(index):
            speeds.append(float(np.median(np.abs(rate))))
    a, b = np.vstack(design), np.concatenate(target)
    if len(b) < 100 or len(speeds) < 2 or max(speeds) < 1.5 * min(speeds):
        raise SystemExit(
            "匀速段的样本太少，或两段转速差得不够：慢、快两段匀速往返都给了吗？"
        )
    x, sigma, residual = solve(a, b)
    return {
        "viscous": float(x[0]),
        "coulomb": float(x[1]),
        "coulomb_sigma": float(sigma[1]),
        "friction_samples": len(b),
        "friction_speeds": sorted(speeds),
        "friction_residual": float(residual.std()),
    }


def fit(
    segments: list[Segment], joint: str, delay: int, friction: dict | None = None
) -> dict:
    """摆动段。给了 friction 时摩擦按它扣掉，只拟合惯量与重力项。"""
    design, target = [], []
    for s in segments:
        index = np.arange(WINDOW + delay, len(s.torque) - WINDOW)
        index = index[
            (np.abs(s.rate[index]) > MOVING_SPEED)
            & s.active[index]
            & s.active[index - delay]
        ]
        rate = s.rate[index]
        inertia = (
            s.shape[index] * s.acceleration[index] + 0.5 * s.slope[index] * rate**2
        )
        torque = s.torque[index - delay]
        if friction is None:
            columns = [inertia, rate, np.sign(rate)]
        else:
            columns = [inertia]
            torque = (
                torque
                - friction["viscous"] * rate
                - friction["coulomb"] * np.sign(rate)
            )
        design.append(np.column_stack(columns + gravity_columns(joint, s, index)))
        target.append(torque)
    a, b = np.vstack(design), np.concatenate(target)
    if len(b) < 100:
        raise SystemExit("在动的样本太少：关节动了吗？云台在出力吗？")
    x, sigma, residual = solve(a, b)
    gravity = 3 if friction is None else 1
    result = {
        "delay": delay,
        "inertia": float(x[0]),
        "gravity": [float(v) for v in x[gravity:]],
        "inertia_sigma": float(sigma[0]),
        "r2": float(1.0 - residual.var() / b.var()),
        "residual": float(residual.std()),
        "samples": len(b),
        "peak_rate": max(
            float(np.max(np.abs(s.rate[WINDOW:-WINDOW]))) for s in segments
        ),
        "peak_acceleration": max(
            float(np.max(np.abs(s.acceleration[WINDOW:-WINDOW]))) for s in segments
        ),
    }
    if friction is None:
        result.update(
            viscous=float(x[1]), coulomb=float(x[2]), coulomb_sigma=float(sigma[2])
        )
    else:
        result.update(friction)
    return result


def best_fit(swings: list[Segment], joint: str, friction: dict | None) -> dict:
    return max(
        (fit(swings, joint, d, friction) for d in range(MAX_DELAY + 1)),
        key=lambda r: r["r2"],
    )


def identify(segments: list[Segment], joint: str) -> dict:
    steady = [s for s in segments if s.steady.any()]
    swings = [s for s in segments if not s.steady.any()]
    if not swings:
        raise SystemExit("没有摆动段：惯量要从摆动段拟合")
    best = best_fit(swings, joint, None)
    if steady:
        for _ in range(5):
            friction = fit_friction(steady, joint, best["inertia"], best["delay"])
            previous, best = best, best_fit(swings, joint, friction)
            if (
                previous["delay"] == best["delay"]
                and abs(best["inertia"] / previous["inertia"] - 1.0) < 1e-3
            ):
                break
    best["ripple"] = max((s.ripple for s in segments), key=lambda r: r[1] * r[2])
    return best


def oscillating(r: dict) -> bool:
    _, rms, share = r["ripple"]
    return rms > RIPPLE_LIMIT and share > 0.5


def inertia_scale(r: dict, meta: dict) -> float | None:
    """辨识的惯量 / 模型的惯量；有惯量表时拟合出来的就是它。"""
    if meta.get("inertia_table"):
        return r["inertia"]
    model = meta.get("model_inertia")
    return r["inertia"] / model if model else None


def report(r: dict, joint: str, meta: dict) -> None:
    print(
        f"样本 {r['samples']}，最高 {r['peak_rate']:.2f} rad/s、{r['peak_acceleration']:.0f} rad/s²；"
        f"R² {r['r2']:.4f}，残差 {r['residual']:.4f} N·m，延迟约 {r['delay']} 拍（摆动激励分不细，只作参考）"
    )
    if oscillating(r):
        print(
            f"注意：力矩在 {r['ripple'][0]:.0f} Hz 振荡（均方根 {r['ripple'][1]:.2f} N·m），"
            "结果不可信：先降带宽（或换回 PID）再采"
        )
    if r["delay"] == MAX_DELAY:
        print("注意：延迟落在扫描上限，结果不可信")
    table = meta.get("inertia_table")
    if table:
        print(
            f"J  = {r['inertia']:.3f} ± {2 * r['inertia_sigma']:.3f} × 模型惯量表"
            f"（起点 {r['inertia'] * table['inertia'][0]:.5f} kg·m²）"
        )
    else:
        print(f"J  = {r['inertia']:.5f} ± {2 * r['inertia_sigma']:.5f} kg·m²")
    print(f"Fc = {r['coulomb']:.4f} ± {2 * r['coulomb_sigma']:.4f} N·m", end="")
    if "friction_speeds" in r:
        speeds = "、".join(f"{v:.2f}" for v in r["friction_speeds"])
        print(f"（匀速段 {r['friction_samples']} 个样本，转速 {speeds} rad/s）")
    else:
        print("（没有匀速段：从摆动段估的，会偏小）")
    print(f"B  = {r['viscous']:.4f} N·m·s/rad（参考）")
    if r["inertia"] <= 0.0 or r["coulomb"] < 0.0:
        print("注意：J 或 Fc 是负的，数据不对，不要回填")
        return
    print("回填 params.hpp：")
    scale = inertia_scale(r, meta)
    if scale is not None:
        print(f"  tunable.lqr[{joint}].inertia_scale = {scale:.3f}F;")
    print(f"  tunable.lqr[{joint}].friction_newton_meter = {r['coulomb']:.3f}F;")
    if joint == "pitch":
        cosine, sine = r["gravity"]
        print(f"重力：C {cosine:+.4f}、S {sine:+.4f} N·m")
        mass = meta.get("link_mass_kg")
        if mass:
            print(
                "  chain.links 最后一个的 center_of_mass："
                f"x = {-cosine / (mass * GRAVITY):.4f}F，z = {-sine / (mass * GRAVITY):.4f}F（质量按 {mass:.3f} kg）"
            )
    elif joint == "fold":
        print(
            f"重力：实测 / 模型 = {r['gravity'][0]:.3f}，常值 {r['gravity'][1]:+.4f} N·m"
        )
    else:
        print(f"常值力矩 c = {r['gravity'][0]:+.4f} N·m（线缆；底盘不水平时含重力）")


# ---- 仿真自检 ----

TRUTH = {
    # 关节：(J, B, Fc, C 或 c, S, 延迟拍)
    "big_yaw": (0.18, 0.02, 0.20, 0.05, 0.0, 2),
    "small_yaw": (0.018, 0.01, 0.12, -0.03, 0.0, 2),
    "pitch": (0.014, 0.01, 0.10, -0.78, -0.10, 2),
}


SHAKING = capture.PRESETS["small_yaw"][0]


def simulate(
    joint: str, swing: capture.Swing, seed: int, bandwidth: float = 50.0
) -> dict[str, list[float]]:
    """PD 加不准的重力前馈跟踪同一条激励曲线；位置按编码器量化，时刻有抖动。"""
    inertia, viscous, coulomb, cosine, sine, delay = TRUTH[joint]
    rng = np.random.default_rng(seed)
    kp, kd = inertia * bandwidth**2, inertia * 2.0 * bandwidth
    angle = rate = 0.0
    history = [0.0] * (delay + 1)
    rows: dict[str, list[float]] = {
        name: []
        for name in (
            "time_us",
            "mode",
            "excitation",
            "barrel_pitch_rad",
            "chassis_yaw_rate",
            f"{joint}_angle",
            f"{joint}_torque",
            f"{joint}_gravity",
        )
    }

    def load(q: float) -> float:
        return cosine * math.cos(q) + sine * math.sin(q) if joint == "pitch" else cosine

    quantum = 2.0 * math.pi / 8192.0
    for k in range(1950):
        t = k * SAMPLE_SECONDS
        target, target_rate = swing.target(t)  # 走完以后停在起点
        measured = round(angle / quantum) * quantum
        feedforward = 0.7 * load(measured)
        torque = kp * (target - measured) + kd * (target_rate - rate) + feedforward
        history.append(torque)
        rows["time_us"].append(t * 1e6 + rng.uniform(-50.0, 50.0))
        rows["mode"].append(2.0)
        rows["excitation"].append(2.0 if t < swing.seconds else 3.0)
        rows["barrel_pitch_rad"].append(measured)
        rows["chassis_yaw_rate"].append(0.0)
        rows[f"{joint}_angle"].append(measured)
        rows[f"{joint}_torque"].append(torque)
        rows[f"{joint}_gravity"].append(feedforward)
        applied = history[-1 - delay]
        for _ in range(10):
            friction = coulomb * math.tanh(rate / 0.005)
            rate += (applied - viscous * rate - friction - load(angle)) / inertia * 1e-4
            angle += rate * 1e-4
    return rows


def selftest() -> int:
    failures = 0
    for joint, (inertia, _, coulomb, cosine, sine, delay) in TRUTH.items():
        segments = [
            segment(simulate(joint, swing, seed), joint, swing.meta())
            for seed, swing in enumerate(capture.PRESETS[joint])
        ]
        r = identify(segments, joint)
        print(f"== {joint}（真值 J {inertia}、Fc {coulomb}、延迟 {delay} 拍）")
        report(r, joint, {"model_inertia": inertia})
        checks = [
            (abs(r["inertia"] / inertia - 1.0) < 0.08, "J ±8%"),
            (abs(r["coulomb"] - coulomb) < 0.015, "Fc ±0.015 N·m"),
            (abs(r["gravity"][0] - cosine) < 0.04, "重力/常值 ±0.04 N·m"),
            (abs(r["delay"] - delay) <= 2, "延迟 ±2 拍"),
            (not oscillating(r), "没有误报振荡"),
        ]
        if joint == "pitch":
            checks.append((abs(r["gravity"][1] - sine) < 0.08, "S ±0.08 N·m"))
        for passed, text in checks:
            print(("通过 " if passed else "未过 ") + text)
            failures += not passed
    # 带宽高到自己振起来：要报振荡
    shaking = segment(simulate("small_yaw", SHAKING, 0, 260.0), "small_yaw", {})
    print(f"== 高带宽：纹波（Hz、N·m、占比）{np.round(shaking.ripple, 2)}")
    if not oscillating({"ripple": shaking.ripple}):
        print("未过 振荡没有报出来")
        failures += 1
    print("自检通过" if failures == 0 else f"自检有 {failures} 项未过")
    return int(failures != 0)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "csv", nargs="*", type=Path, help="同一个关节的录制，慢、快两段一起给"
    )
    parser.add_argument("--joint", help="不给时取 .json 里记的")
    parser.add_argument("--selftest", action="store_true")
    args = parser.parse_args()
    if args.selftest:
        return selftest()
    if not args.csv:
        parser.error("给 CSV，或 --selftest")
    loaded = [capture.read_csv(path) for path in args.csv]
    joints = {args.joint or meta.get("joint") for _, meta in loaded}
    if len(joints) != 1 or None in joints:
        parser.error(f"这些录制不是同一个关节（{joints}），或缺 .json：用 --joint 指定")
    joint = joints.pop()
    segments = [segment(columns, joint, meta) for columns, meta in loaded]
    print(f"{joint}：" + "、".join(path.name for path in args.csv))
    report(identify(segments, joint), joint, loaded[0][1])
    moving = max(s.chassis_rate for s in segments)
    if moving > CHASSIS_MOVING:
        print(
            f"注意：录制时底盘在转（最大 {moving:.2f} rad/s），yaw 的 J 会偏小：把车架稳再录"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())

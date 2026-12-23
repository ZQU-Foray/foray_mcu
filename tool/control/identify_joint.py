#!/usr/bin/env python3
"""底盘关节（舵、轮）的架空辨识：chassis_ident_probe.py 录的力矩脉冲 CSV → J、b₀、摩擦与延迟。

回归式（τ 是下发的力矩，只用在动的样本）：
    τ[k−d] = J·ω̇[k] + B·ω[k] + Fc·sign(ω[k]) + c
ω、ω̇ 由位置做 Savitzky–Golay（默认 15 点、3 次）求得，不用电调报的转速（GM6020 只到 1 rpm，
约 0.105 rad/s 一档）；位置按 time_us 线性插值到均匀的 1 ms，力矩按"上一条"取值（阶梯，不插值）。
只用 |ω| > --moving 的样本：静摩擦区（ω≈0）里力矩与运动无关，混进来会把 Fc 拉偏。
延迟 d 在 0–--max-delay 拍里取 R² 最大的；落在上限上时提示加大。
正反向的摩擦分开报：正向 Fc + c、反向 Fc − c（c 是两向不对称的部分，如线缆、偏紧的轴承）。
B 与 Fc 在窄的转速范围里分不太开，B 只作参考。

匀速段（--steady，chassis_ident_probe.py --speed 录的转速闭环段）：转稳以后下发的力矩就是这个转速下的
总阻力，每段取平均，按 τ = B·ω + Fc·sign(ω) + c 拟合；给了匀速段时摩擦以它为准，脉冲只拟合 J 与延迟。
轮子的 Fc、B 只靠脉冲分不开（两者之和在有的轮上也差到一成半以上），要摩擦就采匀速段：±1、±2 rad/s 各一段。

为什么用脉冲：开关激励（来回换向）大部分时间在恒速段，减速段只有十几毫秒，J 估不准。
脉冲从静止起，加速段与滑行段都有几十毫秒（轮子 J/B 约 13 ms，靠回归而不是分段二次拟合）。

用法：
    tool/control/identify_joint.py build/ident/steer3_w*.csv
    tool/control/identify_joint.py build/ident/wheel1_w*.csv --max-delay 10
    tool/control/identify_joint.py build/ident/wheel1_w*.csv --steady build/ident/wheel1_s*.csv
    tool/control/identify_joint.py --selftest
"""

from __future__ import annotations

import argparse
import csv
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.signal import savgol_filter

SAMPLE_SECONDS = 0.001
SAVGOL_WINDOW = 15
SAVGOL_POLY = 3
MOVING_SPEED = 0.5
MAX_DELAY_SAMPLES = 8
# 摩擦已知时，J 只用滤波窗口里 ω̇ 连续的样本再拟合一次；剩下的不到这么多就退回全部样本
MIN_SMOOTH_SAMPLES = 100
STEP_TOLERANCE = 1e-6  # 力矩在窗口里变了这么多就算跳变（N·m，CSV 写 6 位有效数字）


@dataclass
class Segment:
    """一段录制，已重采样到均匀的 1 ms。"""

    position: np.ndarray
    torque: np.ndarray
    rate: np.ndarray
    acceleration: np.ndarray


def prepare(
    time_s: np.ndarray, position: np.ndarray, torque: np.ndarray, window: int
) -> Segment:
    """重采样到 1 ms，位置求 ω、ω̇。"""
    time_s = time_s - time_s[0]
    grid = np.arange(0.0, time_s[-1], SAMPLE_SECONDS)
    held = np.searchsorted(time_s, grid, side="right") - 1
    uniform = np.interp(grid, time_s, position)
    rate = savgol_filter(uniform, window, SAVGOL_POLY, deriv=1, delta=SAMPLE_SECONDS)
    acceleration = savgol_filter(
        uniform, window, SAVGOL_POLY, deriv=2, delta=SAMPLE_SECONDS
    )
    return Segment(uniform, torque[held], rate, acceleration)


def load(path: Path, window: int) -> Segment:
    with path.open(encoding="utf-8") as handle:
        rows = list(csv.DictReader(handle))
    if len(rows) < 4 * window:
        raise SystemExit(f"{path}：只有 {len(rows)} 条，太短")
    try:
        time_s = np.array([int(row["time_us"]) for row in rows], dtype=float) * 1e-6
        position = np.array([float(row["position_rad"]) for row in rows])
        torque = np.array([float(row["output_nm"]) for row in rows])
    except KeyError as error:
        raise SystemExit(
            f"{path}：缺列 {error}（要 time_us、position_rad、output_nm）"
        ) from None
    # time_us 是 32 位微秒计数，可能在段内回绕
    time_s = np.concatenate(([0.0], np.cumsum(np.mod(np.diff(time_s), 2.0**32 * 1e-6))))
    return prepare(time_s, position, torque, window)


def fit(segments: list[Segment], delay: int, moving: float, window: int) -> dict | None:
    rows, target = [], []
    for segment in segments:
        for k in range(window + delay, len(segment.torque) - window):
            rate = segment.rate[k]
            if abs(rate) > moving:
                rows.append(
                    [segment.acceleration[k], rate, math.copysign(1.0, rate), 1.0]
                )
                target.append(segment.torque[k - delay])
    if len(rows) < 20:
        return None
    design = np.array(rows)
    values = np.array(target)
    solution, *_ = np.linalg.lstsq(design, values, rcond=None)
    residual = values - design @ solution
    inertia, viscous, coulomb, constant = (float(x) for x in solution)
    return {
        "delay": delay,
        "inertia": inertia,
        "viscous": viscous,
        "coulomb": coulomb,
        "constant": constant,
        "r2": float(1.0 - residual.var() / values.var()),
        "residual": float(residual.std()),
        "samples": len(values),
        "peak_rate": float(np.max(np.abs(design[:, 1]))),
    }


def fit_steady(segments: list[Segment], window: int) -> dict:
    """匀速段：每段转稳以后的平均转速与平均力矩，拟合 τ = B·ω + Fc·sign(ω) + c。"""
    points = []
    for segment in segments:
        rate = segment.rate[window:-window]
        torque = segment.torque[window:-window]
        mean_rate = float(np.mean(rate))
        if abs(mean_rate) < 0.1 or np.std(rate) > 0.25 * abs(mean_rate):
            raise SystemExit(
                f"匀速段没转稳（平均 {mean_rate:.2f} rad/s、波动 {np.std(rate):.2f}）："
                "转速闭环跟上了吗？先等它转稳再录"
            )
        points.append((mean_rate, float(np.mean(torque))))
    speeds = sorted({round(abs(r), 1) for r, _ in points})
    signs = {math.copysign(1.0, r) for r, _ in points}
    if len(points) < 3 or len(speeds) < 2 or len(signs) < 2:
        raise SystemExit(
            "匀速段不够：正反两个方向、至少两档转速（±1、±2 rad/s 各一段）"
        )
    design = np.array([[r, math.copysign(1.0, r), 1.0] for r, _ in points])
    values = np.array([t for _, t in points])
    solution, *_ = np.linalg.lstsq(design, values, rcond=None)
    viscous, coulomb, constant = (float(x) for x in solution)
    return {
        "viscous": viscous,
        "coulomb": coulomb,
        "constant": constant,
        "steady_points": points,
        "steady_residual": float(np.std(values - design @ solution)),
    }


def smooth_window(
    segment: Segment, k: int, delay: int, moving: float, window: int
) -> bool:
    """k 的滤波窗口里 ω̇ 连续：没有力矩跳变（脉冲起止），也没有停转（库仑摩擦把轮卡住）。
    Savitzky–Golay 跨过这两种突变求出的 ω̇ 被抹平、偏小，拟合出的 J 偏大。"""
    half = window // 2
    torque = segment.torque[k - delay - half : k - delay + half + 1]
    rate = segment.rate[k - half : k + half + 1]
    return bool(np.ptp(torque) <= STEP_TOLERANCE and np.min(np.abs(rate)) > moving)


def fit_inertia(
    segments: list[Segment],
    delay: int,
    moving: float,
    window: int,
    friction: dict,
    smooth: bool = False,
) -> dict | None:
    """摩擦已知（匀速段）：τ[k−d] − (B·ω + Fc·sign(ω) + c) = J·ω̇，只拟合 J。
    smooth 时只用 smooth_window 的样本，并按 ω̇ 对力矩回归。"""
    rows, target = [], []
    for segment in segments:
        for k in range(window + delay, len(segment.torque) - window):
            rate = segment.rate[k]
            if abs(rate) > moving and (
                not smooth or smooth_window(segment, k, delay, moving, window)
            ):
                drag = (
                    friction["viscous"] * rate
                    + friction["coulomb"] * math.copysign(1.0, rate)
                    + friction["constant"]
                )
                rows.append(segment.acceleration[k])
                target.append(segment.torque[k - delay] - drag)
    if len(rows) < 20:
        return None
    acceleration = np.array(rows)
    values = np.array(target)
    if smooth:
        # 窗口里力矩不变，真 ω̇ 变化小，求导的噪声与它相当：拿力矩去回归 ω̇ 会被噪声压小（变量含误差），
        # 反过来拿 ω̇ 回归力矩，噪声落在因变量上
        if acceleration @ values <= 0.0:
            return None
        inertia = float(values @ values / (acceleration @ values))
    else:
        inertia = float(acceleration @ values / (acceleration @ acceleration))
    residual = values - inertia * acceleration
    return {
        "delay": delay,
        "inertia": inertia,
        "viscous": friction["viscous"],
        "coulomb": friction["coulomb"],
        "constant": friction["constant"],
        "friction_from": "steady",
        "steady_points": friction["steady_points"],
        "r2": float(1.0 - residual.var() / values.var()),
        "residual": float(residual.std()),
        "samples": len(values),
        "peak_rate": max(float(np.max(np.abs(s.rate))) for s in segments),
    }


def identify(
    segments: list[Segment],
    max_delay: int,
    moving: float,
    window: int,
    friction: dict | None = None,
) -> tuple[dict, list[dict]]:
    """friction 给了（fit_steady 的结果）时摩擦以它为准，脉冲只拟合 J 与延迟：
    延迟按全部样本的 R² 取（窗口里力矩不变的样本定不出延迟），J 再只用 ω̇ 连续的样本拟合。"""
    if friction is None:
        scans = [fit(segments, delay, moving, window) for delay in range(max_delay + 1)]
    else:
        scans = [
            fit_inertia(segments, delay, moving, window, friction)
            for delay in range(max_delay + 1)
        ]
    scans = [scan for scan in scans if scan is not None]
    if not scans:
        raise SystemExit(
            f"没有在动的样本（|ω| > {moving} rad/s）：关节动了吗？安全门放开了吗？"
        )
    best = max(scans, key=lambda scan: scan["r2"])
    if friction is not None:
        smooth = fit_inertia(segments, best["delay"], moving, window, friction, True)
        if smooth is not None and smooth["samples"] >= MIN_SMOOTH_SAMPLES:
            smooth["all_inertia"] = best["inertia"]
            smooth["all_samples"] = best["samples"]
            best = smooth
        else:
            best["smooth_samples"] = 0 if smooth is None else smooth["samples"]
    return best, scans


def report(best: dict, scans: list[dict], max_delay: int) -> None:
    print(
        "各延迟的 R²："
        + "、".join(f"{scan['delay']}:{scan['r2']:.4f}" for scan in scans)
    )
    if best["delay"] == max_delay:
        print(f"注意：延迟取在上限 {max_delay} 拍上，加大 --max-delay 再看")
    if best["inertia"] <= 0.0:
        print("注意：J 不是正数，数据里没有足够的加减速（脉冲太小或太短？）")
    print(f"在动的样本 {best['samples']} 个，最高转速 {best['peak_rate']:.2f} rad/s")
    if "all_inertia" in best:
        print(
            f"J 只用滤波窗口里没有力矩跳变、没有停转的样本（{best['samples']}/{best['all_samples']} 个）；"
            f"用全部样本是 {best['all_inertia']:.6f}"
        )
    elif "smooth_samples" in best:
        print(
            f"注意：没有力矩跳变、没有停转的样本只有 {best['smooth_samples']} 个"
            f"（要 {MIN_SMOOTH_SAMPLES}），J 用了全部样本，可能偏大：脉冲加长再采"
        )
    print(f"延迟 d = {best['delay']} 拍（{best['delay']} ms）")
    print(f"J  = {best['inertia']:.6f} kg·m²（b₀ = 1/J = {1.0 / best['inertia']:.0f}）")
    print(
        f"Fc = {best['coulomb']:.4f} N·m（正向 {best['coulomb'] + best['constant']:.4f}、"
        f"反向 {best['coulomb'] - best['constant']:.4f}）"
    )
    print(f"c  = {best['constant']:+.4f} N·m")
    if best.get("friction_from") == "steady":
        print(
            "摩擦取自匀速段："
            + "、".join(
                f"{r:+.2f} rad/s {t:+.4f} N·m" for r, t in best["steady_points"]
            )
        )
        print(f"B  = {best['viscous']:.5f} N·m·s/rad")
    else:
        print(
            f"B  = {best['viscous']:.5f} N·m·s/rad（与 Fc 分不太开，参考；要准就采匀速段）"
        )
    print(f"R² = {best['r2']:.4f}，残差标准差 {best['residual']:.4f} N·m")


# ---- 仿真自检 ----

PRESETS = {
    # 名称：(J, B, Fc, c, 延迟拍, 每圈计数, 脉冲力矩, 脉冲 ms)
    "steer": (0.001, 0.015, 0.15, 0.01, 1, 8192, 0.4, 40),
    "wheel": (0.0032, 0.22, 0.13, 0.02, 2, 8192 * 268 / 17, 1.0, 80),
}


def simulate(preset: str, seed: int) -> list[Segment]:
    """按 chassis_ident_probe.py 的激励仿真两段：1 kHz 控制、电调反馈的时刻随机，位置按编码器量化。"""
    inertia, viscous, coulomb, constant, delay, counts, torque_amplitude, pulse_ms = (
        PRESETS[preset]
    )
    rng = np.random.default_rng(seed)
    step = 1e-4
    segments = []
    for _ in range(2):
        command = np.zeros(1024)
        command[50 : 50 + pulse_ms] = torque_amplitude
        command[550 : 550 + pulse_ms] = -torque_amplitude
        rate = position = 0.0
        phase = rng.uniform(0.0, 1e-3)  # 反馈相对控制拍的相位
        positions, times = [], []
        sub = round(1e-3 / step)
        for k in range(1024):
            applied = command[k - delay] if k >= delay else 0.0
            for _ in range(sub):
                drive = applied - viscous * rate - constant
                if abs(rate) < 1e-6 and abs(drive) <= coulomb:
                    rate = 0.0
                    continue
                friction = coulomb * math.copysign(1.0, rate if rate != 0.0 else drive)
                rate += (drive - friction) / inertia * step
                position += rate * step
            quantum = 2.0 * math.pi / counts
            positions.append(round(position / quantum) * quantum)
            times.append(k * 1e-3 + phase + rng.uniform(-2e-4, 2e-4))
        segments.append(
            prepare(np.array(times), np.array(positions), command, SAVGOL_WINDOW)
        )
    return segments


def selftest(seed: int) -> int:
    failures = 0
    for preset, truth in PRESETS.items():
        inertia, _, coulomb, constant, delay, *_ = truth
        best, scans = identify(
            simulate(preset, seed), MAX_DELAY_SAMPLES, MOVING_SPEED, SAVGOL_WINDOW
        )
        print(
            f"== {preset}（真值 J {inertia}、Fc {coulomb}、c {constant}、延迟 {delay} 拍）"
        )
        report(best, scans, MAX_DELAY_SAMPLES)
        checks = [
            (
                abs(best["inertia"] / inertia - 1.0) < 0.15,
                f"J 误差 {best['inertia'] / inertia - 1.0:+.1%}",
            ),
            (
                abs(best["coulomb"] - coulomb) < 0.03,
                f"Fc 误差 {best['coulomb'] - coulomb:+.3f}",
            ),
            (
                abs(best["constant"] - constant) < 0.02,
                f"c 误差 {best['constant'] - constant:+.3f}",
            ),
            (abs(best["delay"] - delay) <= 1, f"延迟差 {best['delay'] - delay:+d} 拍"),
        ]
        for passed, text in checks:
            print(("通过 " if passed else "未过 ") + text)
            failures += 0 if passed else 1
    print("自检通过" if failures == 0 else f"自检有 {failures} 项未过")
    return 0 if failures == 0 else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "csv", nargs="*", type=Path, help="chassis_ident_probe.py 输出的 CSV（可多段）"
    )
    parser.add_argument(
        "--steady",
        nargs="*",
        type=Path,
        default=[],
        help="匀速段 CSV（chassis_ident_probe.py --speed 录的）：摩擦以它为准",
    )
    parser.add_argument(
        "--window", type=int, default=SAVGOL_WINDOW, help="SG 窗口（奇数）"
    )
    parser.add_argument(
        "--moving", type=float, default=MOVING_SPEED, help="在动的门限 rad/s"
    )
    parser.add_argument("--max-delay", type=int, default=MAX_DELAY_SAMPLES)
    parser.add_argument(
        "--selftest", action="store_true", help="仿真舵、轮各一组，检查能还原真值"
    )
    parser.add_argument("--seed", type=int, default=1)
    args = parser.parse_args()
    if args.selftest:
        return selftest(args.seed)
    if not args.csv:
        parser.error("给 CSV，或 --selftest")
    if args.window % 2 == 0 or args.window <= SAVGOL_POLY + 2:
        parser.error(f"--window 取大于 {SAVGOL_POLY + 2} 的奇数")
    segments = [load(path, args.window) for path in args.csv]
    friction = (
        fit_steady([load(path, args.window) for path in args.steady], args.window)
        if args.steady
        else None
    )
    best, scans = identify(segments, args.max_delay, args.moving, args.window, friction)
    print(f"{len(segments)} 段：" + "、".join(path.name for path in args.csv))
    report(best, scans, args.max_delay)
    return 0


if __name__ == "__main__":
    sys.exit(main())

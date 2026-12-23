"""云台单关节激励与录制的公共部分：关节名、激励的预设、录制 CSV 的读写。只用标准库。

一条录制对应固件的 `gimbal::JointCaptureSample`：前三个字是 32 位整数，其余是 float，
后面六组数组各有"关节数"个，顺序就是云台的关节顺序。上板采集（tool/debug/gimbal_ident_probe.py）与
仿真（tool/robot_model/ident_gimbal.py）写同一种 CSV，辨识用 identify_gimbal.py。
"""

from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path

JOINTS = {
    3: ("big_yaw", "small_yaw", "pitch"),  # 哨兵 DualYawGimbal
    4: ("big_yaw", "small_yaw", "fold", "pitch"),  # 步兵 FoldGimbal
}
INTEGERS = ("time_us", "mode", "excitation")
SCALARS = ("barrel_pitch_rad", "tilt_rad", "chassis_yaw_rate")
ARRAYS = ("angle", "rate", "target", "torque", "gravity", "feedback")
CAPACITY = 2048
TORQUE_PULSE = 1
POSITION_SWING = 2
CONSTANT_SPEED = 3
RAMP_FRACTION = (
    0.2  # 匀速往返每半个周期里加速、减速各占的比例，同 JointExcitation::RAMP_FRACTION
)
RESULTS = (
    "无",
    "等底盘停下",
    "进行中",
    "走完",
    "被停止",
    "指令无效（范围、上限或与 limp 不配）",
    "云台没在出力",
    "底盘一直没停",
    "超过角速度上限",
    "超过行程上限",
    "云台中途退出出力",
    "当前姿态不许激励这个关节（步兵折叠摆动要求枪管接近水平，pitch 摆动要求展开锁止，pitch 脉冲要求展开到位 0.15 s）",
    "折叠辨识跟踪丢失，已锁存。停止重试，检查 pitch，按标定指南松开、确认活动与收起到位后再恢复",
)
COMPLETED = 3
TRACKING_LOST = 12


@dataclass(frozen=True)
class Swing:
    """一段激励：幅度 rad（符号是方向）、一个来回的时间 s、来回数、波形（摆动或匀速往返）。"""

    name: str
    amplitude: float
    period_s: float
    cycles: int
    waveform: int = POSITION_SWING

    @property
    def steady(self) -> bool:
        return self.waveform == CONSTANT_SPEED

    @property
    def peak_rate(self) -> float:
        if self.steady:
            return abs(self.amplitude) / (0.5 * self.period_s * (1.0 - RAMP_FRACTION))
        return abs(self.amplitude) * math.pi / self.period_s

    @property
    def seconds(self) -> float:
        return self.period_s * self.cycles

    def target(self, t: float) -> tuple[float, float]:
        """开始后 t 秒的目标（离起点）与目标转速，同固件；走完以后停在起点。"""
        if t >= self.seconds or t < 0.0:
            return 0.0, 0.0
        time = math.fmod(t, self.period_s)
        if not self.steady:
            omega = 2.0 * math.pi / self.period_s
            return (
                0.5 * self.amplitude * (1.0 - math.cos(omega * time)),
                0.5 * self.amplitude * omega * math.sin(omega * time),
            )
        half = 0.5 * self.period_s
        ramp = RAMP_FRACTION * half
        speed = self.amplitude / (half - ramp)
        back = time >= half
        tau = time - half if back else time
        if tau < ramp:
            offset, rate = 0.5 * speed * tau * tau / ramp, speed * tau / ramp
        elif tau <= half - ramp:
            offset, rate = 0.5 * speed * ramp + speed * (tau - ramp), speed
        else:
            left = half - tau
            offset, rate = (
                self.amplitude - 0.5 * speed * left * left / ramp,
                speed * left / ramp,
            )
        return (self.amplitude - offset, -rate) if back else (offset, rate)

    def cruising(self, t: float, settle_s: float) -> bool:
        """t 落在匀速段里、且离匀速段开始已经 settle_s（控制回路的过渡走完）。摆动一律 False。"""
        if not self.steady or t < 0.0 or t >= self.seconds:
            return False
        half = 0.5 * self.period_s
        ramp = RAMP_FRACTION * half
        tau = math.fmod(t, half)
        return ramp + settle_s <= tau <= half - ramp

    def meta(self, amplitude: float | None = None) -> dict:
        """写进录制 .json 的激励参数（幅度按实际下发的）；辨识按它挑匀速段。"""
        return {
            "waveform": self.waveform,
            "amplitude": self.amplitude if amplitude is None else amplitude,
            "period_s": self.period_s,
            "cycles": self.cycles,
        }

    @staticmethod
    def from_meta(meta: dict) -> Swing | None:
        if "waveform" not in meta:
            return None
        return Swing(
            "",
            float(meta["amplitude"]),
            float(meta["period_s"]),
            int(meta["cycles"]),
            int(meta["waveform"]),
        )


def steady_pair(
    sign: float, fast_amplitude: float, fast_period: float, fast_cycles: int
) -> tuple[Swing, Swing]:
    """匀速往返两档：慢档 0.4 rad/s 走 0.3 rad；快档按关节给（大 yaw 惯量大，快档慢一些）。"""
    return (
        Swing("steady_slow", sign * 0.3, 1.875, 1, CONSTANT_SPEED),
        Swing(
            "steady_fast",
            sign * fast_amplitude,
            fast_period,
            fast_cycles,
            CONSTANT_SPEED,
        ),
    )


# 每个关节四段，都在 2 s 录制以内，力矩按板上的 3 N·m 上限留了余量：
# - 两段摆动：慢的分出重力，快的分出惯量；
# - 两段匀速往返（0.4 与 0.9–1.2 rad/s）：匀速时没有惯性力，粘性与库仑摩擦才分得开（摆动时转速一直在变，
#   两者在回归里互相顶替，库仑摩擦会估小 10–20%）。
PRESETS = {
    "big_yaw": (
        Swing("slow", 0.8, 1.9, 1),
        Swing("fast", 0.45, 1.0, 2),
        *steady_pair(1.0, 0.45, 1.25, 1),
    ),
    "small_yaw": (
        Swing("slow", 0.5, 1.9, 1),
        Swing("fast", 0.3, 0.45, 4),
        *steady_pair(1.0, 0.45, 0.9375, 2),
    ),
    "fold": (
        Swing("slow", 0.8, 1.9, 1),
        Swing("fast", 0.4, 0.45, 4),
        *steady_pair(1.0, 0.45, 0.9375, 2),
    ),
    "pitch": (
        Swing("slow", -0.5, 1.9, 1),
        Swing("fast", -0.25, 0.45, 4),
        *steady_pair(-1.0, 0.45, 0.9375, 2),
    ),
}

# 核对力矩方向的脉冲：力矩 N·m、时长 ms。要推得过 0.25 N·m 的静摩擦；大 yaw 惯量是别的 10 倍，要更大更长；
# 步兵折叠电机在收起位还要顶住约 0.27 N·m 的重力（整车模型算的），0.5 N·m 时会被重力拉着往下沉、误报反号
PULSES = {
    "big_yaw": (1.0, 80),
    "small_yaw": (0.5, 40),
    "fold": (0.8, 40),
    "pitch": (0.5, 40),
}


def words_per_sample(joints: int) -> int:
    return len(INTEGERS) + len(SCALARS) + len(ARRAYS) * joints


def header(joints: int) -> list[str]:
    return [
        *INTEGERS,
        *SCALARS,
        *(f"{joint}_{name}" for name in ARRAYS for joint in JOINTS[joints]),
    ]


def write_csv(path: Path, joints: int, rows: list[list[float]], meta: dict) -> None:
    """写 CSV，同名 .json 记下激励与模型参数（辨识时对照）。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(header(joints))
        for row in rows:
            writer.writerow(
                [int(x) for x in row[: len(INTEGERS)]]
                + [f"{x:.7g}" for x in row[len(INTEGERS) :]]
            )
    path.with_suffix(".json").write_text(
        json.dumps(meta, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"
    )


def read_csv(path: Path) -> tuple[dict[str, list[float]], dict]:
    with path.open(encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        rows = list(reader)
    if not rows:
        raise SystemExit(f"{path}：没有数据")
    columns = {name: [float(row[name]) for row in rows] for name in rows[0]}
    meta_path = path.with_suffix(".json")
    meta = (
        json.loads(meta_path.read_text(encoding="utf-8")) if meta_path.exists() else {}
    )
    return columns, meta

#!/usr/bin/env python3
"""从哨兵整车模型的网格量小 yaw、pitch 的转动范围（零件之间的干涉，不含线缆）。

做法：
- 每个刚体的网格表面按约 2 mm 的间距均匀取点，MuJoCo 给出各关节角下的位姿；
- 关节零位或 CAD 位姿时就贴在一起的点（轴承、轴套、带轮与同步带）不算，其余点有 10 个以上离别的刚体小于 1 mm 记为碰到；
- 从 0 往两边先按 1° 走、碰到后按 0.1° 细找，最后一个没碰到的角度就是这一侧的机械范围。pitch 在小 yaw 的若干角度、大 yaw 的若干角度
  下各扫一遍，取最窄的；小 yaw 在 pitch 为 0 与两端时各扫一遍。

点之间的距离代替面之间的距离，误差约为取点间距（2 mm），所以结果按"约"读。网格用 CAD 导出的原始网格
（要有 sentry/cad_export/），不用减面后的。线缆、滑环引线、限位块的橡胶等不在模型里，实车范围只会更窄。

先跑 build_sentry.py，再在装了 MuJoCo 的机器上跑：
    python tool/robot_model/clearance_sentry.py                  # 量小 yaw 的两端，pitch 按这两端扫
    python tool/robot_model/clearance_sentry.py --small-yaw 1.2  # pitch 按小 yaw 用 ±1.2 rad 扫
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np
import trimesh
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))

from cad_export import CadExport

HERE = Path(__file__).resolve().parent
OUT = HERE / "sentry"
SPACING = 0.002
TOUCH = 0.001
# 至少这么多点（约 40 mm²）在 TOUCH 以内才算碰到：同步带、细杆上会零星有几个点贴近（pitch 从 −12° 到 −40°
# 一直只有 1–4 个点），真碰上时点数几度之内就到几百
MIN_POINTS = 10
RESTING = (
    0.003  # 零位或 CAD 位姿时离别的刚体这么近的点当作轴承、轴套、带轮，转动时一直贴着
)
COARSE = math.radians(1.0)
STEP = math.radians(0.1)
LIMIT = math.radians(180.0)


CAD_ANGLE = {}  # 关节在 CAD 位姿里的角度，读自 model.json


class Scene:
    def __init__(self) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(OUT / "sentry.xml"))
        self.data = mujoco.MjData(self.model)
        model = json.loads((OUT / "model.json").read_text(encoding="utf-8"))
        CAD_ANGLE.update(model["cad_angle_rad"])
        # 用 CAD 的原始网格：减面后的圆盘边缘是多边形，转起来顶点会扫出 1–2 mm，把贴着转的面误判成碰到
        cad = CadExport(OUT / "cad_export")
        rng = np.random.default_rng(20261221)
        self.points: dict[str, np.ndarray] = {}
        for body in ("chassis", "big_yaw", "small_yaw", "pitch"):
            shape = cad.mesh(cad.find(".", body)[0])
            samples = int(shape.area / SPACING**2)
            points, _ = trimesh.sample.sample_surface(shape, samples, seed=rng)
            transform = np.array(
                model["bodies"][body]["geometry_transform"]
            )  # CAD → 刚体系（q = 0）
            self.points[body] = points @ transform[:3, :3].T + transform[:3, 3]

    def pose(self, big_yaw=0.0, small_yaw=0.0, pitch=0.0) -> None:
        self.data.qpos[:] = self.model.qpos0
        for name, value in (
            ("big_yaw", big_yaw),
            ("small_yaw", small_yaw),
            ("pitch", pitch),
        ):
            self.data.qpos[self.model.jnt_qposadr[self.model.joint(name).id]] = value
        mujoco.mj_kinematics(self.model, self.data)

    def world(self, bodies) -> np.ndarray:
        parts = []
        for body in bodies:
            index = self.model.body(body).id
            rotation = self.data.xmat[index].reshape(3, 3)
            parts.append(self.points[body] @ rotation.T + self.data.xpos[index])
        return np.vstack(parts)


def sweep(scene: Scene, moving, fixed, joint: str, others: dict) -> tuple[float, float]:
    """moving 绕 joint 转，从 0 往两边走到第一次碰到 fixed；others 是另外两个关节的角度。"""
    scene.pose(**others)
    pivot = scene.data.xanchor[scene.model.joint(joint).id].copy()
    start = scene.world(moving)
    reach = np.linalg.norm(start - pivot, axis=1).max() + TOUCH
    # 扫描时固定的刚体不动，树只建一次；只留运动部分转得到的球里的点
    fixed_points = scene.world(fixed)
    fixed_points = fixed_points[np.linalg.norm(fixed_points - pivot, axis=1) < reach]
    tree = cKDTree(fixed_points)
    free = tree.query(start)[0] > RESTING
    # CAD 位姿下贴着的也算设计上的接触（带轮与同步带的齿：模型里带轮随关节转、皮带不动，转一点齿就"穿"进去）
    scene.pose(**{**others, joint: CAD_ANGLE[joint]})
    free &= tree.query(scene.world(moving))[0] > RESTING

    def touching(angle: float) -> bool:
        scene.pose(**{**others, joint: angle})
        distance = tree.query(scene.world(moving)[free], distance_upper_bound=TOUCH)[0]
        return int(np.isfinite(distance).sum()) >= MIN_POINTS

    ends = []
    for sign in (-1.0, 1.0):
        angle = 0.0
        while abs(angle) < LIMIT and not touching(angle + sign * COARSE):
            angle += sign * COARSE
        while abs(angle) < LIMIT and not touching(angle + sign * STEP):
            angle += sign * STEP
        ends.append(angle)  # 最后一个没碰到的角度
    return ends[0], ends[1]


def degrees(pair) -> str:
    return f"{math.degrees(pair[0]):+.1f}° … {math.degrees(pair[1]):+.1f}°"


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--small-yaw",
        type=float,
        help="小 yaw 的使用范围 ±rad：pitch 按它两端扫（默认用量出的小 yaw 两端）",
    )
    args = parser.parse_args()
    scene = Scene()
    print(
        "取点：" + "，".join(f"{b} {len(p)}" for b, p in scene.points.items()),
        flush=True,
    )

    # pitch 先在小 yaw 为 0 时扫一遍，小 yaw 再在 pitch 的两端（往里收 2°）与 0 各扫一遍，最后 pitch 在小 yaw 的
    # 两端与 0、大 yaw 朝前与朝后时各扫一遍（大 yaw 转到不同方向时枪管下面的底盘不一样）
    first = sweep(scene, ("pitch",), ("small_yaw", "big_yaw", "chassis"), "pitch", {})
    print(f"pitch（小 yaw 0）：{degrees(first)}", flush=True)
    inside = math.radians(2.0)
    small_yaw = []
    for pitch in (0.0, first[0] + inside, first[1] - inside):
        span = sweep(
            scene,
            ("small_yaw", "pitch"),
            ("big_yaw", "chassis"),
            "small_yaw",
            {"pitch": pitch},
        )
        small_yaw.append(span)
        print(
            f"小 yaw（pitch {math.degrees(pitch):+.0f}°）：{degrees(span)}", flush=True
        )
    small = (max(s[0] for s in small_yaw), min(s[1] for s in small_yaw))
    print(f"小 yaw 取最窄：{degrees(small)}（{small[0]:+.3f} … {small[1]:+.3f} rad）")

    if args.small_yaw is not None:
        small = (-args.small_yaw, args.small_yaw)
        print(f"pitch 按小 yaw 的使用范围 {degrees(small)} 扫")
    pitch_spans = [first]
    for yaw in (small[0], 0.0, small[1]):
        for big in np.radians([0.0, 180.0]):
            span = sweep(
                scene,
                ("pitch",),
                ("small_yaw", "big_yaw", "chassis"),
                "pitch",
                {"small_yaw": float(yaw), "big_yaw": float(big)},
            )
            pitch_spans.append(span)
            print(
                f"pitch（小 yaw {math.degrees(yaw):+.0f}°，大 yaw {math.degrees(big):.0f}°）：{degrees(span)}",
                flush=True,
            )
    pitch = (max(s[0] for s in pitch_spans), min(s[1] for s in pitch_spans))
    print(
        f"pitch 取最窄：{degrees(pitch)}（{pitch[0]:+.3f} … {pitch[1]:+.3f} rad，低头为正）"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())

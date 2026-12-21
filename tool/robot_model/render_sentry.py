#!/usr/bin/env python3
"""加载 sentry.xml，云台保持在零位静置一段，渲染几张图，核对模型与零位。

用法：
    python tool/robot_model/render_sentry.py              # 静置 2 s，打印状态，出图到 sentry/render/
    python tool/robot_model/render_sentry.py --viewer     # 打开 MuJoCo 交互窗口
    python tool/robot_model/render_sentry.py --cad-pose   # 云台停在 CAD 位姿（核对零位换算）
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
MODEL = HERE / "sentry" / "sentry.xml"
RENDER = HERE / "sentry" / "render"
GIMBAL = ("big_yaw", "small_yaw", "pitch")


def settle(model, data, seconds: float, target: dict[str, float]) -> None:
    """云台关节用 PD 保持在 target，轮子不出力，静置。"""
    steps = int(seconds / model.opt.timestep)
    for _ in range(steps):
        for name in GIMBAL:
            j = model.joint(name)
            q = data.qpos[model.jnt_qposadr[j.id]]
            v = data.qvel[model.jnt_dofadr[j.id]]
            data.ctrl[model.actuator(name).id] = -40.0 * (q - target[name]) - 1.0 * v
        mujoco.mj_step(model, data)


def render(model, data, name: str, azimuth: float, elevation: float) -> Path:
    RENDER.mkdir(parents=True, exist_ok=True)
    renderer = mujoco.Renderer(model, 900, 1200)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = data.subtree_com[model.body("chassis").id]
    camera.distance = 1.3
    camera.azimuth = azimuth
    camera.elevation = elevation
    option = mujoco.MjvOption()
    option.geomgroup[:] = [1, 1, 0, 0, 0, 0]
    option.frame = mujoco.mjtFrame.mjFRAME_NONE
    renderer.update_scene(data, camera, option)
    path = RENDER / f"{name}.png"
    from PIL import Image

    Image.fromarray(renderer.render()).save(path)
    renderer.close()
    return path


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--viewer", action="store_true")
    parser.add_argument("--cad-pose", action="store_true")
    parser.add_argument("--seconds", type=float, default=2.0)
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(MODEL))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    print(
        f"自由度 {model.nv}、刚体 {model.nbody}、几何 {model.ngeom}、执行器 {model.nu}"
    )
    print(f"总质量 {np.sum(model.body_mass):.3f} kg")
    if args.viewer:
        from mujoco import viewer

        viewer.launch(model, data)
        return 0
    target = {name: 0.0 for name in GIMBAL}
    suffix = ""
    if args.cad_pose:
        info = json.loads((MODEL.parent / "model.json").read_text(encoding="utf-8"))
        target = {name: info["cad_angle_rad"][name] for name in GIMBAL}
        suffix = "_cad"
    for name in GIMBAL:
        data.qpos[model.jnt_qposadr[model.joint(name).id]] = target[name]
    settle(model, data, args.seconds, target)
    chassis = model.body("chassis").id
    print(f"静置 {args.seconds} s 后底盘原点高度 {data.xpos[chassis][2]:.4f} m")
    print(f"整车质心 {np.round(data.subtree_com[chassis], 4).tolist()} m")
    for name in GIMBAL:
        print(
            f"  {name}: {data.qpos[model.jnt_qposadr[model.joint(name).id]]:+.4f} rad"
        )
    for name, azimuth, elevation in (
        ("iso", 135, -25),
        ("side", 90, 0),
        ("front", 180, 0),
        ("top", 90, -89),
    ):
        print(render(model, data, name + suffix, azimuth, elevation))
    return 0


if __name__ == "__main__":
    sys.exit(main())

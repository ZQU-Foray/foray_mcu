#!/usr/bin/env python3
"""加载 infantry.xml，静置仿真一段，渲染几张图，核对模型能用。

用法：
    python tool/robot_model/render_infantry.py              # 静置 2 s，打印状态，出图到 infantry/render/
    python tool/robot_model/render_infantry.py --viewer     # 打开 MuJoCo 交互窗口
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import mujoco
import numpy as np

HERE = Path(__file__).resolve().parent
MODEL = HERE / "infantry" / "infantry.xml"
RENDER = HERE / "infantry" / "render"


def joint_qpos(model, data, name) -> float:
    return float(data.qpos[model.jnt_qposadr[model.joint(name).id]])


def settle(model, data, seconds: float) -> None:
    """云台关节用 PD 保持在 0，底盘关节不出力，静置。"""
    hold = {
        "big_yaw": "big_yaw",
        "small_yaw": "small_yaw",
        "fold": "fold_motor",
        "pitch": "pitch",
    }
    steps = int(seconds / model.opt.timestep)
    for _ in range(steps):
        for actuator, joint in hold.items():
            j = model.joint(joint)
            q = data.qpos[model.jnt_qposadr[j.id]]
            v = data.qvel[model.jnt_dofadr[j.id]]
            data.ctrl[model.actuator(actuator).id] = -20.0 * q - 0.5 * v
        mujoco.mj_step(model, data)


def render(model, data, name: str, azimuth: float, elevation: float) -> Path:
    RENDER.mkdir(parents=True, exist_ok=True)
    renderer = mujoco.Renderer(model, 900, 1200)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = data.subtree_com[model.body("chassis").id]
    camera.distance = 1.4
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
    settle(model, data, args.seconds)
    chassis = model.body("chassis").id
    print(f"静置 {args.seconds} s 后底盘高度 {data.xpos[chassis][2]:.4f} m")
    for name in (
        "suspension_1",
        "suspension_2",
        "suspension_3",
        "suspension_4",
        "fold",
    ):
        print(f"  {name}: {joint_qpos(model, data, name):+.4f}")
    if model.neq:
        print(f"  闭环约束残差 {np.linalg.norm(data.efc_pos[: data.ne]):.2e} m")
    print(f"整车质心 {np.round(data.subtree_com[chassis], 4).tolist()} m")
    for name, azimuth, elevation in (
        ("iso", 135, -25),
        ("side", 90, 0),
        ("front", 180, 0),
        ("top", 90, -89),
    ):
        print(render(model, data, name, azimuth, elevation))
    return 0


if __name__ == "__main__":
    sys.exit(main())

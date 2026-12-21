#!/usr/bin/env python3
"""从哨兵整车模型导出云台的链参数与等效惯量，并生成 MuJoCo 对照数据，写成宿主测试的头文件。

- 链：大 yaw → 小 yaw → pitch，基座是底盘系（`kinematics::SerialChain<3>`）。哨兵模型里各刚体系与车体系同向，
  关节系的旋转都是单位阵。
- 对照数据：随机姿态、随机底盘倾斜下 MuJoCo 的 qfrc_bias（平衡重力的力矩）与外挂陀螺仪的位置。
- 等效惯量：三个关节在零位（小 yaw 0、pitch 0）的质量矩阵对角元，含转子 armature，给 LQR + ESO 的 b₀ = 1/J；
  另打印小 yaw、pitch 走全行程时惯量的变化（哨兵没有折叠，惯量不查表）。

先跑 build_sentry.py，再在装了 MuJoCo 的机器上跑本脚本：
    python tool/robot_model/export_sentry_gimbal.py
写两个头文件，之后跑一次 `python tool/ci/format.py --fix`：
- test/host/unit/kinematics/sentry_gimbal_model.hpp：链、惯量与对照数据，宿主测试用；
- config/profiles/sentry_gimbal_dm_mc02/gimbal_model.hpp：链与惯量，固件的参数用（测试不能依赖 config，
  所以两份由同一段代码生成）。
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))

from export_gimbal import f, vector

HERE = Path(__file__).resolve().parent
OUT = HERE / "sentry"
HEADER = HERE.parents[1] / "test/host/unit/kinematics/sentry_gimbal_model.hpp"
PROFILE_HEADER = (
    HERE.parents[1] / "config/profiles/sentry_gimbal_dm_mc02/gimbal_model.hpp"
)
CHAIN = ("big_yaw", "small_yaw", "pitch")
SAMPLES = 16
SEED = 20261221
MAX_TILT_RAD = 0.35
G = 9.81
# 与 config/profiles/sentry_gimbal_dm_mc02/params.hpp、test/host/sil/sentry_sil.cpp 的范围一致
SMALL_YAW_RANGE = (-1.2, 1.2)
PITCH_RANGE = (-0.76, 0.16)


def chain_config(model: dict) -> list[dict]:
    """每个关节：位置、旋转（单位阵）、轴、质量、质心（刚体系）。"""
    return [
        {
            "body": body,
            "position": np.array(model["bodies"][body]["pos_in_parent"]),
            "rotation": np.eye(3),
            "axis": np.array(model["bodies"][body]["axis"]),
            "mass": model["bodies"][body]["mass_kg"],
            "com": np.array(model["bodies"][body]["com_m"]),
        }
        for body in CHAIN
    ]


def load():
    model = mujoco.MjModel.from_xml_path(str(OUT / "sentry.xml"))
    data = mujoco.MjData(model)

    def joint(name):
        index = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        return model.jnt_qposadr[index], model.jnt_dofadr[index]

    return model, data, [joint(name) for name in CHAIN]


def mujoco_vectors() -> list[dict]:
    model, data, joints = load()
    rng = np.random.default_rng(SEED)
    chassis = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    gyro = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "external_gyro")
    ranges = ((-math.pi, math.pi), SMALL_YAW_RANGE, PITCH_RANGE)
    vectors = []
    for index in range(SAMPLES):
        q = [rng.uniform(*r) for r in ranges] if index > 0 else [0.0, 0.0, 0.0]
        tilt = rng.uniform(-MAX_TILT_RAD, MAX_TILT_RAD, size=2) if index > 1 else (0, 0)
        # 底盘倾斜（世界系里的姿态）→ 重力在底盘系里的方向
        gravity = Rotation.from_euler("xy", tilt).inv().apply([0.0, 0.0, -G])
        model.opt.gravity[:] = gravity
        mujoco.mj_resetData(model, data)
        for (address, _), value in zip(joints, q):
            data.qpos[address] = value
        mujoco.mj_forward(model, data)
        rotation = data.xmat[chassis].reshape(3, 3)
        vectors.append(
            {
                "q": q,
                "gravity": gravity.tolist(),
                "torque": [float(data.qfrc_bias[dof]) for _, dof in joints],
                "gyro": (
                    rotation.T @ (data.site_xpos[gyro] - data.xpos[chassis])
                ).tolist(),
            }
        )
    return vectors


def inertias() -> tuple[list[float], list[float]]:
    """(零位时三个关节的等效惯量, 小 yaw 与 pitch 走全行程时各关节惯量的最大相对变化)。"""
    model, data, joints = load()

    def diagonal(small_yaw: float, pitch: float) -> list[float]:
        mujoco.mj_resetData(model, data)
        data.qpos[joints[1][0]] = small_yaw
        data.qpos[joints[2][0]] = pitch
        mujoco.mj_forward(model, data)
        full = np.zeros((model.nv, model.nv))
        mujoco.mj_fullM(model, data, full)
        return [float(full[dof, dof]) for _, dof in joints]

    nominal = diagonal(0.0, 0.0)
    spread = [0.0] * len(CHAIN)
    for small_yaw in np.linspace(*SMALL_YAW_RANGE, 7):
        for pitch in np.linspace(*PITCH_RANGE, 7):
            values = diagonal(float(small_yaw), float(pitch))
            for i, value in enumerate(values):
                spread[i] = max(spread[i], abs(value / nominal[i] - 1.0))
    return nominal, spread


def chain_lines(joints) -> list[str]:
    """`Chain::Config config` 的逐字段赋值（缩进 4 格），旋转是单位阵、不写。"""
    lines = []
    for i, joint in enumerate(joints):
        lines += [
            f"    // {joint['body']}",
            f"    config.joints[{i}].position = {vector(joint['position'])};",
            f"    config.joints[{i}].axis = {vector(joint['axis'])};",
            (
                f"    config.links[{i}] = kinematics::ChainLink{{{f(joint['mass'])}, "
                f"{vector(joint['com'])}}};"
            ),
        ]
    return lines


def write_profile_header(joints, inertia) -> None:
    lines = [
        "#ifndef GIMBAL_MODEL_HPP",
        "#define GIMBAL_MODEL_HPP",
        "",
        "// 由 tool/robot_model/export_sentry_gimbal.py 从整车模型生成，不要手改。",
        "// sentry_gimbal_dm_mc02 的云台几何：链（大 yaw、小 yaw、pitch，基座是底盘系，x 向前、z 向上）与三个关节的",
        "// 等效惯量。质量是 SolidWorks 导出值（tool/robot_model/sentry/mass_table.csv）。",
        "",
        '#include "gimbal/dual_yaw_gimbal.hpp"',
        "",
        "#include <array>",
        "",
        "namespace params",
        "{",
        "",
        "inline constexpr gimbal::DualYawGimbal::Chain::Config GIMBAL_CHAIN = []",
        "{",
        "    gimbal::DualYawGimbal::Chain::Config config{};",
    ]
    lines += chain_lines(joints)
    lines += [
        "    return config;",
        "}();",
        "",
        "// 三个关节在零位的等效惯量（kg·m²，含转子）：LQR + ESO 的 b₀ = 1/J",
        "inline constexpr std::array<float, gimbal::DualYawGimbal::JOINT_COUNT> GIMBAL_INERTIA"
        + f"{{{vector(inertia)}}};",
        "",
        "} // namespace params",
        "",
        "#endif",
    ]
    PROFILE_HEADER.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def write_header(model: dict, joints, vectors, inertia) -> None:
    gyro_local = model["sites"]["external_gyro"]["pos"]
    lines = [
        "// 由 tool/robot_model/export_sentry_gimbal.py 从整车模型生成，不要手改。",
        "// 哨兵云台的链参数、等效惯量，以及 MuJoCo 算出的对照数据。",
        "// 质量是 SolidWorks 导出值（tool/robot_model/sentry/mass_table.csv），这里只核对库与导出是否一致。",
        "#ifndef TEST_HOST_UNIT_KINEMATICS_SENTRY_GIMBAL_MODEL_HPP",
        "#define TEST_HOST_UNIT_KINEMATICS_SENTRY_GIMBAL_MODEL_HPP",
        "",
        '#include "lib/kinematics/serial_chain.hpp"',
        "",
        "#include <array>",
        "#include <cstddef>",
        "",
        "namespace sentry_gimbal",
        "{",
        "",
        "// 关节顺序：大 yaw、小 yaw、pitch；基座是底盘系（x 向前、z 向上）",
        "inline constexpr std::size_t JOINT_COUNT{3U};",
        "using Chain = kinematics::SerialChain<JOINT_COUNT>;",
        "",
        "inline Chain::Config chain()",
        "{",
        "    Chain::Config config{};",
    ]
    lines += chain_lines(joints)
    lines += [
        "    return config;",
        "}",
        "",
        "// 外挂陀螺仪在 pitch 刚体系里的位置",
        f"inline constexpr math::Vector3 EXTERNAL_GYRO = {vector(gyro_local)};",
        "",
        "// 三个关节在零位的等效惯量（kg·m²，含转子）",
        f"inline constexpr std::array<float, JOINT_COUNT> INERTIA{{{vector(inertia)}}};",
        "",
        "struct ChainVector",
        "{",
        "    std::array<float, JOINT_COUNT> joint_rad;",
        "    math::Vector3 gravity;                    // 底盘系，m/s²",
        "    std::array<float, JOINT_COUNT> torque;    // MuJoCo qfrc_bias，N·m",
        "    math::Vector3 external_gyro;              // 底盘系，m",
        "};",
        "",
        f"inline constexpr std::array<ChainVector, {len(vectors)}U> CHAIN_VECTORS{{{{",
    ]
    for v in vectors:
        lines.append(
            f"    {{{vector(v['q'])}, {vector(v['gravity'])}, {vector(v['torque'])}, "
            f"{vector(v['gyro'])}}},"
        )
    lines += [
        "}};",
        "",
        "} // namespace sentry_gimbal",
        "",
        "#endif // TEST_HOST_UNIT_KINEMATICS_SENTRY_GIMBAL_MODEL_HPP",
    ]
    HEADER.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def main() -> int:
    model = json.loads((OUT / "model.json").read_text(encoding="utf-8"))
    joints = chain_config(model)
    vectors = mujoco_vectors()
    inertia, spread = inertias()
    write_header(model, joints, vectors, inertia)
    write_profile_header(joints, inertia)
    print(HEADER)
    print(PROFILE_HEADER)
    print(f"对照 {len(vectors)} 组")
    for i, name in enumerate(("大 yaw", "小 yaw", "pitch")):
        print(
            f"{name}：零位等效惯量 {inertia[i] * 1e3:.3f} g·m²，"
            f"小 yaw 与 pitch 走全行程时最多变 {spread[i] * 100:.0f}%"
        )
    holding = vectors[0]["torque"]
    print(
        "零位、底盘水平时的重力矩：" + "、".join(f"{t:+.3f}" for t in holding) + " N·m"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())

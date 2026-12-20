#!/usr/bin/env python3
"""从整车模型导出步兵云台的链参数与四连杆参数，并生成 MuJoCo 对照数据，写成宿主测试的头文件。

- 链：大 yaw → 小 yaw → 折叠 → pitch，基座是底盘系（`kinematics::SerialChain<4>`）。四连杆的曲柄、
  连杆按 CAD 位姿并进小 yaw（它们在 MuJoCo 里另有关节，导出对照数据时停在 CAD 位姿，两边一致）。
- 四连杆：小 yaw 上的折叠电机 → 折叠臂（`kinematics::FourBar`），平面取 xz（关节绕 +y，关节角 = −平面角）。
- 对照数据：随机姿态、随机底盘倾斜下 MuJoCo 的 qfrc_bias（平衡重力的力矩）与外挂陀螺仪的位置；
  四连杆按 linkage.py 的扫描取样。

先跑 build_infantry.py，再在装了 MuJoCo 的机器上跑本脚本：
    python tool/robot_model/export_gimbal.py
写两个头文件，之后跑一次 `python tool/ci/format.py --fix`：
- test/host/unit/kinematics/infantry_gimbal_model.hpp：链、四连杆与对照数据，宿主测试用；
- config/profiles/infantry_gimbal_dm_mc02/gimbal_model.hpp：链与四连杆，固件的参数用（测试不能依赖 config，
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

from linkage import circle_intersections, four_bar, xz

HERE = Path(__file__).resolve().parent
OUT = HERE / "infantry"
HEADER = HERE.parents[1] / "test/host/unit/kinematics/infantry_gimbal_model.hpp"
PROFILE_HEADER = (
    HERE.parents[1] / "config/profiles/infantry_gimbal_dm_mc02/gimbal_model.hpp"
)
CHAIN = ("big_yaw", "small_yaw", "fold", "pitch")
MERGED_INTO_SMALL_YAW = ("fold_crank", "fold_coupler")
SAMPLES = 16
SEED = 20261219
MAX_TILT_RAD = 0.35
FOUR_BAR_SAMPLES = 13
G = 9.81


def f(value: float) -> str:
    text = f"{value:.9g}"
    if "e" not in text and "." not in text:
        text += ".0"
    return text + "F"


def vector(values) -> str:
    return "{" + ", ".join(f(v) for v in values) + "}"


def matrix(rotation) -> str:
    return (
        "math::Matrix3{{" + ", ".join(f(v) for v in np.asarray(rotation).ravel()) + "}}"
    )


def body_pose(model: dict, body: str) -> np.ndarray:
    entry = model["bodies"][body]
    pose = np.eye(4)
    w, x, y, z = entry["quat_in_parent"]
    pose[:3, :3] = Rotation.from_quat([x, y, z, w]).as_matrix()
    pose[:3, 3] = entry["pos_in_parent"]
    return pose


def chain_config(model: dict) -> list[dict]:
    """每个关节：位置、旋转、轴、质量、质心（刚体系）。"""
    joints = []
    for body in CHAIN:
        entry = model["bodies"][body]
        pose = body_pose(model, body)
        mass = entry["mass_kg"]
        com = np.array(entry["com_m"]) * mass
        if body == "small_yaw":
            # 曲柄、连杆停在 CAD 位姿：质心换到小 yaw 系后并进去
            to_small_yaw = np.eye(4)
            for extra in MERGED_INTO_SMALL_YAW:
                to_small_yaw = to_small_yaw @ body_pose(model, extra)
                extra_entry = model["bodies"][extra]
                point = to_small_yaw @ np.append(extra_entry["com_m"], 1.0)
                mass += extra_entry["mass_kg"]
                com = com + point[:3] * extra_entry["mass_kg"]
        joints.append(
            {
                "body": body,
                "position": pose[:3, 3],
                "rotation": pose[:3, :3],
                "axis": np.array(entry["axis"]),
                "mass": mass,
                "com": com / mass,
            }
        )
    return joints


def planar_angle(v) -> float:
    return math.atan2(v[1], v[0])


def four_bar_config(model: dict) -> dict:
    """平面坐标以折叠轴为原点（xz）；分支按 CAD 位姿选。"""
    geometry = model["geometry"]["four_bar"]
    origin = xz(geometry["fold_axis_m"])
    o2 = xz(geometry["motor_axis_m"]) - origin
    o4 = np.zeros(2)
    a = xz(geometry["crank_pin_m"]) - origin
    b = xz(geometry["rocker_pin_m"]) - origin
    r2, r3, r4 = np.linalg.norm(a - o2), np.linalg.norm(b - a), np.linalg.norm(b - o4)

    def branch(p, rp, q, rq, target):
        first, second = circle_intersections(p, rp, q, rq)
        # linkage.circle_intersections 的第一个解是 mid + h·perp，与 C++ 的 branch = +1 相同
        return (
            1.0
            if np.linalg.norm(first - target) < np.linalg.norm(second - target)
            else -1.0
        )

    return {
        "o2": o2,
        "o4": o4,
        "lengths": (r2, r3, r4),
        "input_zero": planar_angle(a - o2),
        "output_zero": planar_angle(b - o4),
        "output_branch": branch(a, r3, o4, r4, b),
        "input_branch": branch(b, r3, o2, r2, a),
        "points": (o2, a, b, o4),
    }


def four_bar_vectors(config: dict) -> list[tuple[float, float, float]]:
    """(电机关节角, 折叠关节角, 传动比)，在包含 CAD 位姿的工作段里均匀取。"""
    o2, a, b, o4 = config["points"]
    sweep = four_bar(o2, a, b, o4)
    motor = -sweep["input"]
    fold = -sweep["output"]
    ratio = np.gradient(fold, motor)
    # 工作段：传动角在 30°–150°，且离锁止位还有距离（锁止位附近传动比 → 0，反解按设计返回 false）
    good = (
        (sweep["transmission_deg"] > 30)
        & (sweep["transmission_deg"] < 150)
        & (ratio > 0.15)
    )
    # 只取包含 CAD 位姿的那一段连续区间
    centre = int(np.argmin(np.abs(motor)))
    low = centre
    while low > 0 and good[low - 1]:
        low -= 1
    high = centre
    while high < len(motor) - 1 and good[high + 1]:
        high += 1
    picks = np.linspace(low + 5, high - 5, FOUR_BAR_SAMPLES).round().astype(int)
    return [(float(motor[i]), float(fold[i]), float(ratio[i])) for i in picks]


def mujoco_vectors() -> list[dict]:
    model = mujoco.MjModel.from_xml_path(str(OUT / "infantry.xml"))
    data = mujoco.MjData(model)
    rng = np.random.default_rng(SEED)
    chassis = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "chassis")
    gyro = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, "external_gyro")
    addresses = [
        model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]
        for j in CHAIN
    ]
    dofs = [
        model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, j)]
        for j in CHAIN
    ]
    ranges = ((-math.pi, math.pi), (-1.5, 1.5), (-0.5, 0.6), (-0.6, 0.6))
    vectors = []
    for index in range(SAMPLES):
        q = [rng.uniform(*r) for r in ranges]
        if index == 0:
            q = [0.0, 0.0, 0.0, 0.0]
        tilt = rng.uniform(-MAX_TILT_RAD, MAX_TILT_RAD, size=2) if index > 1 else (0, 0)
        # 底盘倾斜（世界系里的姿态）→ 重力在底盘系里的方向
        attitude = Rotation.from_euler("xy", tilt)
        gravity = attitude.inv().apply([0.0, 0.0, -G])
        model.opt.gravity[:] = gravity
        mujoco.mj_resetData(model, data)
        for address, value in zip(addresses, q):
            data.qpos[address] = value
        mujoco.mj_forward(model, data)
        rotation = data.xmat[chassis].reshape(3, 3)
        gyro_position = rotation.T @ (data.site_xpos[gyro] - data.xpos[chassis])
        vectors.append(
            {
                "q": q,
                "gravity": gravity.tolist(),
                "torque": [float(data.qfrc_bias[d]) for d in dofs],
                "gyro": gyro_position.tolist(),
            }
        )
    return vectors


def chain_lines(joints) -> list[str]:
    """`Chain::Config config` 的逐字段赋值（缩进 4 格）。"""
    lines = []
    for i, joint in enumerate(joints):
        lines += [
            f"    // {joint['body']}",
            f"    config.joints[{i}].position = {vector(joint['position'])};",
            f"    config.joints[{i}].rotation = {matrix(joint['rotation'])};",
            f"    config.joints[{i}].axis = {vector(joint['axis'])};",
            (
                f"    config.links[{i}] = kinematics::ChainLink{{{f(joint['mass'])}, "
                f"{vector(joint['com'])}}};"
            ),
        ]
    return lines


def fold_lines(fold) -> list[str]:
    """`FourBar::Config config` 的逐字段赋值（缩进 4 格）。"""
    r2, r3, r4 = fold["lengths"]
    return [
        f"    config.input_pivot = {vector(fold['o2'])};",
        f"    config.output_pivot = {vector(fold['o4'])};",
        f"    config.input_length_m = {f(r2)};",
        f"    config.coupler_length_m = {f(r3)};",
        f"    config.output_length_m = {f(r4)};",
        f"    config.input_zero_rad = {f(fold['input_zero'])};",
        f"    config.output_zero_rad = {f(fold['output_zero'])};",
        "    config.input_sign = -1.0F;",
        "    config.output_sign = -1.0F;",
        f"    config.output_branch = {f(fold['output_branch'])};",
        f"    config.input_branch = {f(fold['input_branch'])};",
    ]


def write_profile_header(joints, fold) -> None:
    lines = [
        "#ifndef GIMBAL_MODEL_HPP",
        "#define GIMBAL_MODEL_HPP",
        "",
        "// 由 tool/robot_model/export_gimbal.py 从整车模型生成，不要手改。",
        "// infantry_gimbal_dm_mc02 的云台几何：链（大 yaw、小 yaw、折叠、pitch，基座是底盘系，x 向前、z 向上）",
        "// 与折叠四连杆（输入是折叠电机的关节角，输出是折叠角）。质量是估计值",
        "// （tool/robot_model/infantry/mass_table.csv），称重后重新生成。",
        "",
        '#include "gimbal/fold_gimbal.hpp"',
        "",
        "namespace params",
        "{",
        "",
        "inline constexpr gimbal::FoldGimbal::Chain::Config GIMBAL_CHAIN = []",
        "{",
        "    gimbal::FoldGimbal::Chain::Config config{};",
    ]
    lines += chain_lines(joints)
    lines += [
        "    return config;",
        "}();",
        "",
        "inline constexpr kinematics::FourBar::Config GIMBAL_FOLD = []",
        "{",
        "    kinematics::FourBar::Config config{};",
    ]
    lines += fold_lines(fold)
    lines += [
        "    return config;",
        "}();",
        "",
        "} // namespace params",
        "",
        "#endif",
    ]
    PROFILE_HEADER.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def write_header(model: dict, joints, fold, fold_vectors, vectors) -> None:
    gyro_local = model["sites"]["external_gyro"]["pos"]
    lines = [
        "// 由 tool/robot_model/export_gimbal.py 从整车模型生成，不要手改。",
        "// 步兵云台的链参数、折叠四连杆参数，以及 MuJoCo 与 linkage.py 算出的对照数据。",
        "// 质量是估计值（tool/robot_model/infantry/mass_table.csv），只用来核对库与导出是否一致。",
        "#ifndef TEST_HOST_UNIT_KINEMATICS_INFANTRY_GIMBAL_MODEL_HPP",
        "#define TEST_HOST_UNIT_KINEMATICS_INFANTRY_GIMBAL_MODEL_HPP",
        "",
        '#include "lib/kinematics/four_bar.hpp"',
        '#include "lib/kinematics/serial_chain.hpp"',
        "",
        "#include <array>",
        "#include <cstddef>",
        "",
        "namespace infantry_gimbal",
        "{",
        "",
        "// 关节顺序：大 yaw、小 yaw、折叠、pitch；基座是底盘系（x 向前、z 向上）",
        "inline constexpr std::size_t JOINT_COUNT{4U};",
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
        "// 折叠：输入是小 yaw 上 4310 的模型关节角，输出是折叠关节角；平面 xz，原点在折叠轴",
        "inline kinematics::FourBar::Config fold()",
        "{",
        "    kinematics::FourBar::Config config{};",
    ]
    lines += fold_lines(fold)
    lines += [
        "    return config;",
        "}",
        "",
        "struct FoldVector",
        "{",
        "    float motor_rad;",
        "    float fold_rad;",
        "    float ratio;",
        "};",
        "",
        f"inline constexpr std::array<FoldVector, {len(fold_vectors)}U> FOLD_VECTORS{{{{",
    ]
    lines += [f"    {{{f(m)}, {f(o)}, {f(r)}}}," for m, o, r in fold_vectors]
    lines += [
        "}};",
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
        "} // namespace infantry_gimbal",
        "",
        "#endif // TEST_HOST_UNIT_KINEMATICS_INFANTRY_GIMBAL_MODEL_HPP",
    ]
    HEADER.write_text("\n".join(lines) + "\n", encoding="utf-8", newline="\n")


def main() -> int:
    model = json.loads((OUT / "model.json").read_text(encoding="utf-8"))
    joints = chain_config(model)
    fold = four_bar_config(model)
    fold_vectors = four_bar_vectors(fold)
    vectors = mujoco_vectors()
    write_header(model, joints, fold, fold_vectors, vectors)
    write_profile_header(joints, fold)
    print(HEADER)
    print(PROFILE_HEADER)
    print(
        f"四连杆：r2 {fold['lengths'][0] * 1000:.2f} mm、r3 {fold['lengths'][1] * 1000:.2f} mm、"
        f"r4 {fold['lengths'][2] * 1000:.2f} mm，分支 out {fold['output_branch']:+g} / "
        f"in {fold['input_branch']:+g}；对照 {len(fold_vectors)} + {len(vectors)} 组"
    )
    return 0


if __name__ == "__main__":
    sys.exit(main())

#!/usr/bin/env python3
"""哨兵整车模型：SolidWorks 导出的 URDF（全 fixed、按子装配合并网格、带质量）→ 可动的 URDF 与 MJCF。

做的事：
1. 质量、质心、惯量直接用导出值（SolidWorks 按材料算的，含电池）；
2. 关节轴从相邻两块网格的接触处量：大 yaw 是底盘与大 yaw 的接触圆，小 yaw 是大 yaw 与小 yaw 的接触圆，
   pitch 是两侧轴承处的接触圆连线；全向轮的轴是轮子网格的对称轴；
3. 网格减到每个 2 万面以内写到 sentry/meshes；
4. 写 `sentry.urdf`（全向轮用圆柱碰撞体）、`sentry.xml`（MuJoCo：自由体底盘、每个全向轮两排共 22 个
   被动滚子、执行器与 IMU 站点）、`model.json`（分析与导出脚本用）、`mass_table.csv`（各刚体质量）。

零位约定（q = 0）：
- 车体系 x 朝车头、y 朝左、z 朝上，原点在大 yaw 轴上、CAD 的 z = 0 处；
- 轮：正转时轮心沿逆时针切向走（与固件 OmniDrive 的 direction_rad 一致，方向 +1）；
- 大 yaw 朝车头、小 yaw 朝大 yaw 正前、枪管水平；yaw 绕 +z 逆时针为正，pitch 绕 +y，低头为正。
  CAD 位姿里各关节的角度见 model.json 的 cad_angle_rad（sentry_spec 的假设，待核对）。

用法：
    python tool/robot_model/build_sentry.py      # 读 sentry/cad_export，写 sentry/
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import fast_simplification
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))

import sentry_spec as spec
from cad_export import CadExport, radial_extent, symmetry_axis

HERE = Path(__file__).resolve().parent
OUT = HERE / "sentry"
SIM_MESHES = OUT / "meshes"
MAX_FACES = 20000
CONTACT_TOLERANCE_M = 0.0008


def fmt(values, digits=6) -> str:
    return " ".join(f"{v:.{digits}g}" if abs(v) > 1e-12 else "0" for v in values)


def quat_of(rotation: np.ndarray) -> list[float]:
    x, y, z, w = Rotation.from_matrix(rotation).as_quat()
    return [w, x, y, z]


def rpy_of(rotation: np.ndarray) -> list[float]:
    return Rotation.from_matrix(rotation).as_euler("xyz").tolist()


def read_inertials(urdf: Path) -> tuple[dict, dict]:
    """导出的每个 link 的质量、质心、惯量（CAD 基座系），以及 visual 的 rpy。"""
    root = ET.parse(urdf).getroot()
    inertials, rpys = {}, {}
    for link in root.findall("link"):
        inertial = link.find("inertial")
        if inertial is None:
            continue
        origin = inertial.find("origin")
        tensor = inertial.find("inertia")
        i = {
            k: float(tensor.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")
        }
        inertials[link.get("name")] = {
            "mass_kg": float(inertial.find("mass").get("value")),
            "com": np.array([float(v) for v in origin.get("xyz").split()]),
            "inertia": np.array(
                [
                    [i["ixx"], i["ixy"], i["ixz"]],
                    [i["ixy"], i["iyy"], i["iyz"]],
                    [i["ixz"], i["iyz"], i["izz"]],
                ]
            ),
        }
        visual = link.find("visual/origin")
        rpys[link.get("name")] = [float(v) for v in visual.get("rpy").split()]
    return inertials, rpys


def contact_points(
    cad: CadExport, a: str, b: str, tolerance: float = CONTACT_TOLERANCE_M
) -> np.ndarray:
    """刚体 a、b 的网格顶点里，离对方的顶点不到 tolerance 的那些（两边都取，CAD 基座系）。"""
    va = cad.mesh(cad.find(".", a)[0]).vertices
    vb = cad.mesh(cad.find(".", b)[0]).vertices
    near_a, _ = cKDTree(vb).query(va, distance_upper_bound=tolerance)
    near_b, _ = cKDTree(va).query(vb, distance_upper_bound=tolerance)
    return np.vstack([va[np.isfinite(near_a)], vb[np.isfinite(near_b)]])


def fit_circle(points: np.ndarray) -> tuple[np.ndarray, float, float]:
    """平面点的代数圆拟合：圆心、半径、最大残差。"""
    matrix = np.c_[2 * points, np.ones(len(points))]
    solution, *_ = np.linalg.lstsq(matrix, (points**2).sum(1), rcond=None)
    center = solution[:2]
    radius = math.sqrt(solution[2] + center @ center)
    residual = np.abs(np.linalg.norm(points - center, axis=1) - radius)
    return center, radius, float(residual.max())


def robust_circle(points: np.ndarray):
    """去掉离群点的圆拟合：反复拟合、只留残差 0.5 mm 以内的点。留下的不到一半或不到 15 个返回 None。"""
    keep = points
    for _ in range(4):
        if len(keep) < 15:
            return None
        center, radius, _ = fit_circle(keep)
        keep = keep[np.abs(np.linalg.norm(keep - center, axis=1) - radius) < 0.0005]
    if len(keep) < 15 or len(keep) < 0.5 * len(points):
        return None
    center, radius, _ = fit_circle(keep)
    return center, radius


def layered_circles(points, axis_index: int, plane: tuple[int, int], tolerance: float):
    """按某个坐标分层，每层拟合一个圆；只留点数够、残差小的层。返回 [(层坐标, 圆心, 半径, 点数)]。"""
    layers = []
    for level in np.unique(np.round(points[:, axis_index], 3)):
        selected = points[np.abs(points[:, axis_index] - level) < 0.0006]
        if len(selected) < 15:
            continue
        center, radius, residual = fit_circle(selected[:, list(plane)])
        if residual < tolerance:
            layers.append((float(level), center, radius, len(selected)))
    return layers


def measure_axes(cad: CadExport) -> dict:
    """在 CAD 基座系里量三个云台关节的轴（点 + 方向）。"""
    up = np.array(spec.CAD_UP, dtype=float)
    notes = []
    # 大 yaw：底盘与大 yaw 的接触圆（竖直轴）
    layers = layered_circles(
        contact_points(cad, "big_yaw", "chassis"), 2, (0, 1), 0.001
    )
    if not layers:
        raise RuntimeError("大 yaw 与底盘之间没有找到接触圆")
    big = np.mean([c for _, c, _, _ in layers], axis=0)
    notes.append(
        f"大 yaw 轴：CAD ({big[0]:.4f}, {big[1]:.4f})，{len(layers)} 层接触圆，半径 "
        + "、".join(f"{r * 1000:.1f}" for _, _, r, _ in layers)
        + " mm"
    )
    # pitch：小 yaw 与发射部分在两侧轴承处接触。每侧拟合平面（法向约是轴向），沿法向分层做去离群的
    # 圆拟合；两侧所有合格层的圆心都在 pitch 轴上，对它们拟合直线
    points = contact_points(cad, "pitch", "small_yaw", 0.003)
    split = 0.5 * (points[:, 0].min() + points[:, 0].max())
    centers = []
    for side in (points[points[:, 0] < split], points[points[:, 0] >= split]):
        mean = side.mean(axis=0)
        _, _, vt = np.linalg.svd(side - mean)
        normal, plane = vt[2], vt[:2]
        level = (side - mean) @ normal
        found = 0
        for value in np.unique(np.round(level, 3)):
            circle = robust_circle(
                (side[np.abs(level - value) < 0.0006] - mean) @ plane.T
            )
            if circle is not None:
                centers.append(mean + circle[0] @ plane + value * normal)
                found += 1
        if found == 0:
            raise RuntimeError("pitch 一侧轴承处没有找到接触圆")
    centers = np.array(centers)
    middle = centers.mean(axis=0)
    _, _, vt = np.linalg.svd(centers - middle)
    pitch_direction = (
        vt[0] - (vt[0] @ up) * up
    )  # 投到水平面：各圆心高度差在 0.1 mm 以内
    pitch_direction /= np.linalg.norm(pitch_direction)
    along = (centers - middle) @ pitch_direction
    middle = (
        middle + 0.5 * (along.min() + along.max()) * pitch_direction
    )  # 两侧之间的中点
    notes.append(
        f"pitch 轴：{len(centers)} 个轴承圆心，过 CAD ({middle[0]:.4f}, {middle[1]:.4f}, {middle[2]:.4f})，"
        f"水平方向 {math.degrees(math.atan2(pitch_direction[1], pitch_direction[0])):.2f}°，"
        f"圆心离轴最远 {np.max(np.linalg.norm(np.cross(centers - middle, pitch_direction), axis=1)) * 1000:.2f} mm"
    )
    # 小 yaw：大 yaw 与小 yaw 的接触圆（残差小的层）；pitch 两侧轴承的中点只作参考
    layers = layered_circles(
        contact_points(cad, "small_yaw", "big_yaw"), 2, (0, 1), 0.003
    )
    if layers:
        small = np.mean([c for _, c, _, _ in layers], axis=0)
        notes.append(
            f"小 yaw 轴：接触圆 CAD ({small[0]:.4f}, {small[1]:.4f})，pitch 两侧轴承中点 "
            f"({middle[0]:.4f}, {middle[1]:.4f})，差 "
            f"{np.linalg.norm(small - middle[:2]) * 1000:.1f} mm（两侧轴承不必对称）；取接触圆"
        )
    else:
        small = middle[:2]
        notes.append("小 yaw 轴：没有好的接触圆，取 pitch 两侧轴承的中点")
    # pitch 轴上离小 yaw 轴最近的点
    pitch_point = (
        middle - ((middle[:2] - small) @ pitch_direction[:2]) * pitch_direction
    )
    return {
        "big_yaw": (np.array([big[0], big[1], 0.0]), up),
        "small_yaw": (np.array([small[0], small[1], 0.0]), up),
        "pitch": (pitch_point, pitch_direction),
        "notes": notes,
    }


def base_transform(origin_cad: np.ndarray) -> np.ndarray:
    """CAD 基座系 → 车体系的 4×4 变换：x 朝车头、z 朝上，原点在大 yaw 轴上。"""
    forward = np.array(spec.CAD_FORWARD, dtype=float)
    up = np.array(spec.CAD_UP, dtype=float)
    left = np.cross(up, forward)
    rotation = np.vstack([forward, left, up])  # 行是车体系的三个轴在 CAD 里的方向
    transform = np.eye(4)
    transform[:3, :3] = rotation
    transform[:3, 3] = -rotation @ origin_cad
    return transform


def rotation_about(point: np.ndarray, axis: np.ndarray, angle: float) -> np.ndarray:
    transform = np.eye(4)
    rotation = Rotation.from_rotvec(axis / np.linalg.norm(axis) * angle).as_matrix()
    transform[:3, :3] = rotation
    transform[:3, 3] = point - rotation @ point
    return transform


def descendants(body: str) -> list[str]:
    result = [body]
    for child, (parent, _, _) in spec.BODIES.items():
        if parent == body:
            result.extend(descendants(child))
    return result


def cluster_vertices(mesh: trimesh.Trimesh, grid: float):
    """把落在同一个 grid 立方格里的顶点合成一个（取平均），去掉退化与重复的面。"""
    cells, inverse = np.unique(
        np.floor(mesh.vertices / grid).astype(np.int64), axis=0, return_inverse=True
    )
    inverse = inverse.reshape(-1)
    counts = np.bincount(inverse, minlength=len(cells)).astype(float)
    vertices = np.zeros((len(cells), 3))
    for k in range(3):
        vertices[:, k] = np.bincount(inverse, mesh.vertices[:, k], len(cells)) / counts
    faces = inverse[mesh.faces]
    keep = (
        (faces[:, 0] != faces[:, 1])
        & (faces[:, 1] != faces[:, 2])
        & (faces[:, 0] != faces[:, 2])
    )
    faces = faces[keep]
    _, first = np.unique(np.sort(faces, axis=1), axis=0, return_index=True)
    return vertices, faces[np.sort(first)]


def write_sim_meshes(cad: CadExport) -> None:
    """导出网格减到 MAX_FACES 面以内，写成二进制 STL；已是最新的跳过。"""
    SIM_MESHES.mkdir(parents=True, exist_ok=True)
    for mesh_file in sorted({p.mesh_file for p in cad.parts}):
        source = cad.directory / mesh_file
        target = SIM_MESHES / source.name
        if target.exists() and target.stat().st_mtime >= source.stat().st_mtime:
            continue
        mesh = cad.raw_mesh(mesh_file)
        # 合并网格有大量非流形边，二次减面压不到目标：先按网格尺寸合并顶点（只用于显示，1 mm 级够了），
        # 网格逐次加粗，直到再减一次面能压到目标
        grid = 0.0005
        while len(mesh.faces) > MAX_FACES:
            vertices, faces = cluster_vertices(cad.raw_mesh(mesh_file), grid)
            vertices, faces = fast_simplification.simplify(
                vertices, faces, target_count=MAX_FACES, agg=7
            )
            mesh = trimesh.Trimesh(vertices, faces, process=True)
            grid *= 1.5
        mesh.export(target, file_type="stl")


def build(cad_dir: Path) -> dict:
    cad = CadExport(cad_dir)
    write_sim_meshes(cad)
    inertials_cad, rpys = read_inertials(cad.urdf_path)
    axes_cad = measure_axes(cad)
    base = base_transform(axes_cad["big_yaw"][0])

    # 关节在 CAD 位姿里的角度
    cad_angle = {"big_yaw": spec.BIG_YAW_CAD_ANGLE}
    for joint, index in spec.CAD_ANGLE_FROM_PART_RPY.items():
        raw = rpys[joint][index]
        if joint == "small_yaw":
            raw = math.remainder(raw, math.pi / 2)  # 零件系可能整 90° 地摆放
        cad_angle[joint] = spec.CAD_ANGLE_SIGN[joint] * raw

    # 各刚体从 CAD 位姿到 q = 0 的变换（车体系里）：从根往下，每个关节绕自己（已修正的）轴转回 −CAD 角
    to_zero = {body: base.copy() for body in spec.BODIES}
    anchor = {}
    axis = {}
    for joint in ("big_yaw", "small_yaw", "pitch"):
        point_cad, direction_cad = axes_cad[joint]
        m = to_zero[joint]
        point = (m @ np.append(point_cad, 1.0))[:3]
        direction = m[:3, :3] @ direction_cad
        if joint == "pitch":
            # 低头为正：轴取车体系 +y 一侧（q = 0 时枪管朝 +x，绕 +y 正转是低头）
            direction = direction if direction[1] >= 0 else -direction
        correction = rotation_about(point, direction, -cad_angle[joint])
        for body in descendants(joint):
            to_zero[body] = correction @ to_zero[body]
        anchor[joint] = (correction @ np.append(point, 1.0))[:3]
        axis[joint] = correction[:3, :3] @ direction

    # 全向轮：轴是网格对称轴，正转 = 逆时针切向（轴取指向车体中心的方向）
    wheels = {}
    for i in spec.MODULES:
        mesh = cad.mesh(cad.find(".", f"wheel_{i}")[0])
        center_cad, direction_cad, asymmetry = symmetry_axis(mesh)
        radius, width = radial_extent(mesh, center_cad, direction_cad)
        # 网格里还有轮毂、联轴器，质心不在轮缘中间：轮心取最外圈（两排滚子的外缘）沿轴的中点
        relative = mesh.vertices - center_cad
        along = relative @ direction_cad
        radial = np.linalg.norm(relative - np.outer(along, direction_cad), axis=1)
        crown = along[radial > radius - 0.001]
        center_cad = center_cad + 0.5 * (crown.min() + crown.max()) * direction_cad
        center = (base @ np.append(center_cad, 1.0))[:3]
        direction = base[:3, :3] @ direction_cad
        inward = -np.array([center[0], center[1], 0.0])
        direction = direction if direction @ inward >= 0 else -direction
        rolling = np.cross(direction, [0.0, 0.0, 1.0])
        wheels[i] = {
            "center_m": center.tolist(),
            "axis": direction.tolist(),
            "direction_rad": math.atan2(rolling[1], rolling[0]),
            "radius_m": radius,
            "width_m": width,
            "asymmetry": asymmetry,
        }
        anchor[f"wheel_{i}"] = center
        axis[f"wheel_{i}"] = direction

    # 质量：导出值转到车体系（q = 0）
    bodies = {}
    for body in spec.BODIES:
        source = inertials_cad[body]
        m = to_zero[body]
        rotation = m[:3, :3]
        bodies[body] = {
            "mass_kg": source["mass_kg"],
            "com_m": (m @ np.append(source["com"], 1.0))[:3],
            "inertia_kg_m2": rotation @ source["inertia"] @ rotation.T,
        }
    battery_note = "电池：750 g，已含在导出的底盘质量里"

    # 刚体系：原点在关节锚点（底盘在车体系原点），方向与车体系相同
    frames = {}
    for body, (parent, joint, _) in spec.BODIES.items():
        frame = np.eye(4)
        if joint is not None:
            frame[:3, 3] = anchor[joint]
        frames[body] = frame

    model = {
        "source": cad.urdf_path.name,
        "notes": axes_cad["notes"] + [battery_note],
        "cad_angle_rad": cad_angle,
        "base_from_cad": base.tolist(),
        "wheels": {str(i): w for i, w in wheels.items()},
        "rollers": {
            "per_row": spec.ROLLERS_PER_ROW,
            "row_spacing_m": spec.ROLLER_ROW_SPACING_M,
            "radius_m": spec.ROLLER_RADIUS_M,
            "mass_kg": spec.ROLLER_MASS_KG,
        },
        "bodies": {},
        "armature": {},
        "sites": {},
    }
    total = 0.0
    for body, (parent, joint, kind) in spec.BODIES.items():
        entry = bodies[body]
        frame = frames[body]
        inverse = np.linalg.inv(frame)
        record = {
            "parent": parent,
            "joint": joint,
            "joint_type": kind,
            "mass_kg": entry["mass_kg"],
            "com_m": (inverse @ np.append(entry["com_m"], 1.0))[:3].tolist(),
            "inertia_kg_m2": entry["inertia_kg_m2"].tolist(),
            "frame_in_base": frame[:3, 3].tolist(),
            "geometry_transform": (inverse @ to_zero[body]).tolist(),
        }
        if parent is not None:
            record["pos_in_parent"] = (frame[:3, 3] - frames[parent][:3, 3]).tolist()
            record["axis"] = axis[joint].tolist()
        model["bodies"][body] = record
        total += entry["mass_kg"]
    model["total_mass_kg"] = total
    for i in spec.MODULES:
        model["armature"][f"wheel_{i}"] = spec.M3508_268_ARMATURE
    for joint, ratio in spec.GIMBAL_MOTOR_RATIO.items():
        model["armature"][joint] = spec.J4310_OUTPUT_ARMATURE * ratio**2
    for site, (body, position) in spec.IMU_SITES.items():
        if position is None:
            position = anchor["pitch"]  # 枪管在 pitch 轴与小 yaw 轴的交点附近
        local = np.asarray(position) - frames[body][:3, 3]
        model["sites"][site] = {"body": body, "pos": local.tolist()}

    write_mjcf(cad, model)
    write_urdf(cad, model)
    write_mass_table(model)
    with (OUT / "model.json").open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(model, stream, ensure_ascii=False, indent=1)
    return model


def full_inertia(matrix, mass) -> list[float]:
    m = np.array(matrix) + np.eye(3) * 1e-9
    if mass <= 0:
        m = np.eye(3) * 1e-8
    return [m[0, 0], m[1, 1], m[2, 2], m[0, 1], m[0, 2], m[1, 2]]


def roller_layout(wheel: dict):
    """一个全向轮的滚子：(轮系下的中心, 滚子转轴)。轮系原点在轮心、方向同车体系。"""
    axis = np.array(wheel["axis"])
    u = np.cross(axis, [0.0, 0.0, 1.0])
    u /= np.linalg.norm(u)
    w = np.cross(axis, u)
    pitch = 2 * math.pi / spec.ROLLERS_PER_ROW
    rollers = []
    for row, offset in enumerate(
        (-0.5 * spec.ROLLER_ROW_SPACING_M, 0.5 * spec.ROLLER_ROW_SPACING_M)
    ):
        for k in range(spec.ROLLERS_PER_ROW):
            angle = (k + 0.5 * row) * pitch
            radial = math.cos(angle) * u + math.sin(angle) * w
            tangent = np.cross(axis, radial)
            center = offset * axis + (wheel["radius_m"] - spec.ROLLER_RADIUS_M) * radial
            rollers.append((center, tangent / np.linalg.norm(tangent)))
    return rollers


def write_mjcf(cad: CadExport, model) -> None:
    root = ET.Element("mujoco", model="sentry")
    ET.SubElement(
        root,
        "compiler",
        angle="radian",
        meshdir=SIM_MESHES.name,
        inertiafromgeom="false",
    )
    ET.SubElement(root, "option", timestep="0.0005", integrator="implicitfast")
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth="1600", offheight="1200")
    default = ET.SubElement(root, "default")
    ET.SubElement(
        default,
        "geom",
        contype="0",
        conaffinity="0",
        group="1",
        density="0",
        rgba=".7 .7 .7 1",
    )
    asset = ET.SubElement(root, "asset")
    ET.SubElement(
        asset,
        "texture",
        name="grid",
        type="2d",
        builtin="checker",
        width="512",
        height="512",
        rgb1=".2 .3 .4",
        rgb2=".3 .4 .5",
    )
    ET.SubElement(asset, "material", name="grid", texture="grid", texrepeat="8 8")
    mesh_names = {}
    for part in cad.parts:
        if part.mesh_file not in mesh_names:
            mesh_names[part.mesh_file] = f"m{len(mesh_names)}"
            ET.SubElement(
                asset,
                "mesh",
                name=mesh_names[part.mesh_file],
                file=part.mesh_file.split("/")[-1],
                inertia="shell",
            )

    world = ET.SubElement(root, "worldbody")
    ET.SubElement(world, "light", pos="0 0 3", dir="0 0 -1", directional="true")
    ET.SubElement(
        world,
        "geom",
        name="floor",
        type="plane",
        size="5 5 0.1",
        material="grid",
        contype="2",
        conaffinity="1",
        group="0",
    )
    ride = max(
        w["radius_m"] - w["center_m"][2] for w in model["wheels"].values()
    )  # 原点离地高度
    colors = {
        "chassis": ".55 .6 .65 1",
        "big_yaw": ".85 .6 .3 1",
        "small_yaw": ".4 .7 .4 1",
        "pitch": ".85 .35 .35 1",
    }
    elements: dict[str, ET.Element] = {}
    for body, entry in model["bodies"].items():
        parent = entry["parent"]
        roller_mass = 0.0
        if body.startswith("wheel_"):
            roller_mass = 2 * spec.ROLLERS_PER_ROW * spec.ROLLER_MASS_KG
        if parent is None:
            element = ET.SubElement(
                world, "body", name=body, pos=fmt([0, 0, ride + 0.002])
            )
            ET.SubElement(element, "freejoint", name="root")
        else:
            element = ET.SubElement(
                elements[parent], "body", name=body, pos=fmt(entry["pos_in_parent"])
            )
            attributes = {
                "name": entry["joint"],
                "axis": fmt(entry["axis"]),
                "armature": f"{model['armature'].get(entry['joint'], 0.0):.6g}",
                "damping": "0.01",
            }
            ET.SubElement(element, "joint", attributes)
        elements[body] = element
        mass = entry["mass_kg"] - roller_mass
        scale = mass / entry["mass_kg"]
        ET.SubElement(
            element,
            "inertial",
            pos=fmt(entry["com_m"]),
            mass=f"{mass:.6g}",
            fullinertia=fmt(
                full_inertia(np.array(entry["inertia_kg_m2"]) * scale, mass)
            ),
        )
        transform = np.array(entry["geometry_transform"])
        for part in cad.find(".", body):
            local = transform @ part.pose
            attributes = {
                "type": "mesh",
                "mesh": mesh_names[part.mesh_file],
                "pos": fmt(local[:3, 3]),
                "quat": fmt(quat_of(local[:3, :3])),
            }
            if body in colors:
                attributes["rgba"] = colors[body]
            ET.SubElement(element, "geom", attributes)

    # 全向轮的滚子：椭球，长轴沿滚子转轴；只有滚子与地面碰
    half_length = spec.ROLLER_RADIUS_M  # 截面半径
    for i in spec.MODULES:
        wheel = model["wheels"][str(i)]
        tangent_half = wheel["radius_m"] * math.sin(math.pi / spec.ROLLERS_PER_ROW)
        inertia = spec.ROLLER_MASS_KG * half_length**2 * 0.4
        for k, (center, roller_axis) in enumerate(roller_layout(wheel)):
            body = ET.SubElement(
                elements[f"wheel_{i}"], "body", name=f"roller_{i}_{k}", pos=fmt(center)
            )
            ET.SubElement(
                body,
                "joint",
                name=f"roller_{i}_{k}",
                axis=fmt(roller_axis),
                damping=f"{spec.ROLLER_DAMPING:.3g}",
                armature="1e-6",
            )
            ET.SubElement(
                body,
                "inertial",
                pos="0 0 0",
                mass=f"{spec.ROLLER_MASS_KG:.6g}",
                diaginertia=fmt([inertia, inertia, inertia]),
            )
            # 椭球的 z 轴对准滚子转轴
            z = np.array([0.0, 0.0, 1.0])
            rotation, _ = Rotation.align_vectors([roller_axis], [z])
            ET.SubElement(
                body,
                "geom",
                name=f"roller_{i}_{k}",
                type="ellipsoid",
                size=fmt([half_length, half_length, tangent_half]),
                quat=fmt(quat_of(rotation.as_matrix())),
                contype="1",
                conaffinity="2",
                group="3",
                friction="0.9 0.01 0.001",
                condim="3",
                rgba=".1 .1 .1 .5",
            )
    ET.SubElement(
        elements["chassis"],
        "geom",
        name="chassis_box",
        type="box",
        pos="0 0 0.01",
        size="0.15 0.15 0.03",
        contype="1",
        conaffinity="2",
        group="3",
        rgba=".5 .5 .5 .3",
    )

    for site, data in model["sites"].items():
        ET.SubElement(
            elements[data["body"]],
            "site",
            name=site,
            pos=fmt(data["pos"]),
            size="0.008",
        )

    actuator = ET.SubElement(root, "actuator")
    peak = spec.MOTOR_PEAK_TORQUE
    for i in spec.MODULES:
        limit = peak["M3508"] * spec.WHEEL_RATIO
        ET.SubElement(
            actuator,
            "motor",
            name=f"wheel_{i}",
            joint=f"wheel_{i}",
            ctrlrange=fmt([-limit, limit]),
        )
    for joint, motor in spec.GIMBAL_MOTORS.items():
        limit = peak[motor] * spec.GIMBAL_MOTOR_RATIO[joint]
        ET.SubElement(
            actuator, "motor", name=joint, joint=joint, ctrlrange=fmt([-limit, limit])
        )

    sensor = ET.SubElement(root, "sensor")
    for site in model["sites"]:
        ET.SubElement(sensor, "gyro", name=f"{site}_gyro", site=site)
        ET.SubElement(sensor, "accelerometer", name=f"{site}_accel", site=site)
        ET.SubElement(
            sensor, "framequat", name=f"{site}_quat", objtype="site", objname=site
        )

    ET.indent(root)
    (OUT / "sentry.xml").write_text(
        "<!-- 由 tool/robot_model/build_sentry.py 生成，不要手改 -->\n"
        + ET.tostring(root, encoding="unicode")
        + "\n",
        encoding="utf-8",
        newline="\n",
    )


def write_urdf(cad: CadExport, model) -> None:
    """URDF：全向轮的滚子不展开，碰撞体是圆柱（只给外形与质量，不能用来算全向轮的侧滑）。"""
    root = ET.Element("robot", name="sentry")
    for body, entry in model["bodies"].items():
        element = ET.SubElement(root, "link", name=body)
        inertial = ET.SubElement(element, "inertial")
        ET.SubElement(inertial, "origin", xyz=fmt(entry["com_m"]), rpy="0 0 0")
        ET.SubElement(inertial, "mass", value=f"{entry['mass_kg']:.6g}")
        values = full_inertia(entry["inertia_kg_m2"], entry["mass_kg"])
        ET.SubElement(
            inertial,
            "inertia",
            ixx=f"{values[0]:.6g}",
            iyy=f"{values[1]:.6g}",
            izz=f"{values[2]:.6g}",
            ixy=f"{values[3]:.6g}",
            ixz=f"{values[4]:.6g}",
            iyz=f"{values[5]:.6g}",
        )
        transform = np.array(entry["geometry_transform"])
        for part in cad.find(".", body):
            local = transform @ part.pose
            visual = ET.SubElement(element, "visual")
            ET.SubElement(
                visual, "origin", xyz=fmt(local[:3, 3]), rpy=fmt(rpy_of(local[:3, :3]))
            )
            geom = ET.SubElement(visual, "geometry")
            ET.SubElement(
                geom,
                "mesh",
                filename=f"{SIM_MESHES.name}/{part.mesh_file.split('/')[-1]}",
            )
        if body.startswith("wheel_"):
            wheel = model["wheels"][body.split("_")[1]]
            rotation, _ = Rotation.align_vectors([wheel["axis"]], [[0.0, 0.0, 1.0]])
            collision = ET.SubElement(element, "collision")
            ET.SubElement(
                collision, "origin", xyz="0 0 0", rpy=fmt(rpy_of(rotation.as_matrix()))
            )
            geom = ET.SubElement(collision, "geometry")
            ET.SubElement(
                geom,
                "cylinder",
                radius=f"{wheel['radius_m']:.5g}",
                length=f"{2 * spec.ROLLER_RADIUS_M + spec.ROLLER_ROW_SPACING_M:.5g}",
            )
    for body, entry in model["bodies"].items():
        if entry["parent"] is None:
            continue
        joint = ET.SubElement(root, "joint", name=entry["joint"], type="continuous")
        ET.SubElement(joint, "parent", link=entry["parent"])
        ET.SubElement(joint, "child", link=body)
        ET.SubElement(joint, "origin", xyz=fmt(entry["pos_in_parent"]), rpy="0 0 0")
        ET.SubElement(joint, "axis", xyz=fmt(entry["axis"]))
    ET.indent(root)
    (OUT / "sentry.urdf").write_text(
        '<?xml version="1.0" encoding="utf-8"?>\n'
        "<!-- 由 tool/robot_model/build_sentry.py 生成，不要手改 -->\n"
        + ET.tostring(root, encoding="unicode")
        + "\n",
        encoding="utf-8",
        newline="\n",
    )


def write_mass_table(model) -> None:
    with (OUT / "mass_table.csv").open("w", encoding="utf-8", newline="\n") as stream:
        writer = csv.writer(stream, lineterminator="\n")
        writer.writerow(["刚体", "质量_kg", "质心_车体系_m（q = 0）", "来源"])
        for body, entry in model["bodies"].items():
            com = np.array(entry["com_m"]) + np.array(entry["frame_in_base"])
            writer.writerow(
                [body, f"{entry['mass_kg']:.4f}", fmt(com, 4), "SolidWorks 导出"]
            )
        writer.writerow(["合计", f"{model['total_mass_kg']:.4f}", "", ""])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--cad", type=Path, default=OUT / "cad_export", help="导出目录")
    args = parser.parse_args()
    model = build(args.cad)
    print(f"总质量 {model['total_mass_kg']:.3f} kg（SolidWorks 导出）")
    for body, entry in model["bodies"].items():
        print(f"  {body:10s} {entry['mass_kg']:7.3f} kg")
    for i, wheel in model["wheels"].items():
        c = wheel["center_m"]
        print(
            f"  轮 {i}：轮心 ({c[0]:.4f}, {c[1]:.4f}, {c[2]:.4f})，半径 {wheel['radius_m'] * 1000:.1f} mm，"
            f"滚动方向 {math.degrees(wheel['direction_rad']):.1f}°"
        )
    for joint, angle in model["cad_angle_rad"].items():
        print(f"  CAD 位姿的 {joint} = {angle:+.4f} rad")
    for note in model["notes"]:
        print("  " + note)
    return 0


if __name__ == "__main__":
    sys.exit(main())

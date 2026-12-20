#!/usr/bin/env python3
"""步兵整车模型：SolidWorks 导出的 URDF（全 fixed、无质量）→ 可动、有质量的 URDF 与 MJCF。

做的事：
1. 按 infantry_spec.RULES 把零件重新分到刚体（舵、悬挂、轮、大 yaw、小 yaw、折叠臂、四连杆、pitch）；
2. 关节轴从零件网格量出来（轴承、轮胎的对称轴与中心），不手填；
3. 网格减到每个 2 万面以内写到 infantry/meshes（MuJoCo 每个 STL 最多 20 万面）；
4. 质量：零件体积 × 材料密度，外购件用规格值；`mass_table.csv` 里填了"给定质量_g"的零件以它为准；
5. 写 `infantry.urdf`（四连杆并进小 yaw，折叠做成普通转动关节）、`infantry.xml`
   （MuJoCo：自由体底盘、四连杆闭环、悬挂弹簧、执行器与 IMU 站点）、`model.json`（分析脚本用）。

零位约定（q = 0）：
- 舵：轮子朝车体 +x 滚（轮轴沿 +y），逆时针为正；CAD 里的舵角记在 model.json；
- 轮：绕轮轴 +y 正转时模块朝 +x 走；悬挂：向上为正，0 是 CAD 位姿；
- 云台各关节：0 就是 CAD 位姿；yaw 绕 +z 逆时针为正，折叠与 pitch 绕 +y，低头为正。

用法：
    python tool/robot_model/build_infantry.py                 # 读 infantry/cad_export，写 infantry/
    python tool/robot_model/build_infantry.py --init-mass-table   # 只重写质量表（保留已填的给定质量）
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import sys
import xml.etree.ElementTree as ET
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parent))

import infantry_spec as spec
from cad_export import (
    CadExport,
    Part,
    mass_properties,
    radial_extent,
    symmetry_axis,
)
from linkage import spring_curve, static_point, suspension
from spiral_plate import torsional_stiffness

HERE = Path(__file__).resolve().parent
OUT = HERE / "infantry"
SIM_MESHES = (
    OUT / "meshes"
)  # 减面后的网格（MuJoCo 每个 STL 最多 20 万面），由导出网格生成
MAX_FACES = 20000
MASS_TABLE = OUT / "mass_table.csv"
MASS_COLUMNS = (
    "零件",
    "数量",
    "材料",
    "密度_g_cm3",
    "单件体积_cm3",
    "单件估计质量_g",
    "给定质量_g",
    "来源",
)


# ----------------------------------------------------------------------------- 归属


def _where_ok(part_center_mm: np.ndarray, where: str | None) -> bool:
    if where is None:
        return True
    match = re.fullmatch(r"\s*([xyz])\s*([<>])\s*(-?[0-9.]+)\s*", where)
    if match is None:
        raise ValueError(f'位置条件只支持 "x < 数" 这种写法：{where}')
    value = part_center_mm["xyz".index(match.group(1))]
    limit = float(match.group(3))
    return bool(value < limit if match.group(2) == "<" else value > limit)


def assign_bodies(cad: CadExport) -> dict[str, str]:
    """零件 key → 刚体名。紧固件归到同一来源 link 里最近的非紧固件所在刚体。"""
    result: dict[str, str] = {}
    deferred: list[tuple[Part, list[str]]] = []
    for part in cad.parts:
        if part.is_fastener:
            continue
        module = re.search(r"wheelset_(\d)", part.link)
        center = cad.mesh(part).centroid * 1000.0
        for rule in spec.RULES:
            if not re.search(rule.link, part.link) or not re.search(
                rule.name, part.name
            ):
                continue
            if not _where_ok(center, rule.where):
                continue
            if rule.target.startswith("nearest:"):
                deferred.append((part, rule.target[len("nearest:") :].split("|")))
            else:
                target = rule.target
                if module:
                    target = target.replace("{i}", module.group(1))
                result[part.key] = target
            break
        else:
            raise ValueError(f"{part.key} {part.name} 没有规则命中")
    for part, patterns in deferred:
        best = None
        for other in cad.parts:
            if other.link != part.link or other.key not in result:
                continue
            if not any(re.search(p, other.name) for p in patterns):
                continue
            distance = cad.distance(part, other)
            if best is None or distance < best[0]:
                best = (distance, other)
        if best is None:
            raise ValueError(f"{part.key} 找不到 {patterns}")
        result[part.key] = result[best[1].key]
    for part in cad.parts:
        if not part.is_fastener:
            continue
        lo, hi = cad.mesh(part).bounds
        best = None
        for other in cad.parts:
            if other.link != part.link or other.is_fastener or other.key not in result:
                continue
            olo, ohi = cad.mesh(other).bounds
            if np.any(ohi < lo - 0.003) or np.any(olo > hi + 0.003):
                continue
            distance = cad.distance(part, other)
            if best is None or distance < best[0]:
                best = (distance, other)
        if best is None:  # 孤立的紧固件：按来源 link 的默认刚体
            fallback = [r for r in spec.RULES if re.search(r.link, part.link)][
                -1
            ].target
            module = re.search(r"wheelset_(\d)", part.link)
            result[part.key] = fallback.replace(
                "{i}", module.group(1) if module else ""
            )
        else:
            result[part.key] = result[best[1].key]
    return result


# ----------------------------------------------------------------------------- 质量


def material_of(name: str) -> tuple[str, float]:
    for pattern, material, density in spec.MATERIALS:
        if re.search(pattern, name):
            return material, density
    raise ValueError(name)


def load_overrides() -> dict[str, float]:
    if not MASS_TABLE.exists():
        return {}
    overrides = {}
    raw = MASS_TABLE.read_bytes()
    try:
        text = raw.decode("utf-8-sig")
    except UnicodeDecodeError:  # 用 WPS / Excel 另存后可能是 GBK
        text = raw.decode("gb18030")
    for row in csv.DictReader(text.splitlines()):
        value = (row.get("给定质量_g") or "").strip()
        if value:
            overrides[row["零件"]] = float(value)
    return overrides


def part_masses(cad: CadExport, overrides: dict[str, float]):
    """每个零件：质量 kg、质心、绕质心惯量（基座系），以及质量表的行。"""
    per_part = {}
    rows: dict[str, dict] = {}
    for part in cad.parts:
        volume, center, unit_inertia, closed = mass_properties(cad.mesh(part))
        material, density = material_of(part.name)
        estimate_g = volume * 1e6 * density
        source = material if closed else f"{material}；网格不封闭，用凸包"
        mass_g = estimate_g
        if part.name in spec.PURCHASED_MASS_G:
            mass_g, source = spec.PURCHASED_MASS_G[part.name]
        if any(re.search(pattern, part.name) for pattern in spec.IGNORED_MASS):
            mass_g, source = 0.0, "不计（负责人）"
        if part.name in overrides:
            mass_g, source = overrides[part.name], "给定"
        mass = mass_g / 1000.0
        inertia = unit_inertia * (mass / volume)
        per_part[part.key] = (mass, center, inertia)
        row = rows.setdefault(
            part.name,
            {
                "零件": part.name,
                "数量": 0,
                "材料": material,
                "密度_g_cm3": f"{density:.2f}",
                "单件体积_cm3": f"{volume * 1e6:.3f}",
                "单件估计质量_g": f"{mass_g if source != '给定' else estimate_g:.1f}",
                "给定质量_g": (
                    f"{overrides[part.name]:g}" if part.name in overrides else ""
                ),
                "来源": source if source != "给定" else "给定",
            },
        )
        row["数量"] += 1
    return per_part, rows


def write_mass_table(rows: dict[str, dict]) -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    ordered = sorted(
        rows.values(), key=lambda r: -float(r["单件估计质量_g"]) * r["数量"]
    )
    # 带 BOM：WPS / Excel 直接打开不乱码
    with MASS_TABLE.open("w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=MASS_COLUMNS, lineterminator="\n")
        writer.writeheader()
        writer.writerows(ordered)


def combine(items):
    """[(质量, 质心, 绕自身质心惯量)] → 总质量、总质心、绕总质心惯量（同一坐标系）。"""
    total = sum(m for m, _, _ in items)
    if total <= 0:
        return 0.0, np.zeros(3), np.zeros((3, 3))
    com = sum(m * c for m, c, _ in items) / total
    inertia = np.zeros((3, 3))
    for m, c, i in items:
        d = c - com
        inertia += i + m * (np.dot(d, d) * np.eye(3) - np.outer(d, d))
    return total, com, inertia


# ----------------------------------------------------------------------------- 几何


def frame(position, rotation=None) -> np.ndarray:
    transform = np.eye(4)
    transform[:3, 3] = position
    if rotation is not None:
        transform[:3, :3] = rotation
    return transform


def snap_axis(direction: np.ndarray, name: str, notes: list[str]) -> np.ndarray:
    """量出来的轴向贴到最近的坐标轴，偏差写进 notes。"""
    index = int(np.argmax(np.abs(direction)))
    snapped = np.zeros(3)
    snapped[index] = 1.0
    error = math.degrees(math.acos(min(1.0, abs(direction[index]))))
    notes.append(
        f"{name} 轴向 {np.round(direction, 4).tolist()}，与坐标轴差 {error:.3f}°"
    )
    return snapped


def single(parts: list[Part], what: str) -> Part:
    if len(parts) != 1:
        raise ValueError(f"{what}：应找到 1 个零件，实际 {len(parts)}")
    return parts[0]


def measure_geometry(cad: CadExport, bodies_of: dict[str, str]):
    """关节锚点、轴向与各刚体的 CAD 位姿系、q=0 位姿系（都在基座系）。"""
    notes: list[str] = []
    cad_frame: dict[str, np.ndarray] = {"chassis": np.eye(4)}
    zero_frame: dict[str, np.ndarray] = {"chassis": np.eye(4)}
    axes: dict[str, np.ndarray] = {}
    info: dict = {"modules": {}}

    for i in spec.MODULES:
        link = f"wheelset_{i}"
        bearing = single(cad.find(r"K09008", link), f"{link} 舵向轴承")
        steer_point, steer_dir, _ = symmetry_axis(cad.mesh(bearing))
        snap_axis(steer_dir, f"舵 {i}", notes)
        tire = single(cad.find(r"轮毂包胶", link), f"{link} 轮胎")
        wheel_point, axle, _ = symmetry_axis(cad.mesh(tire))
        radius, width = radial_extent(cad.mesh(tire), wheel_point, axle)
        # 舵角：轮轴沿 +y 时为 0，CAD 里的舵角 = 轮轴方向角 − 90°，折到 (−90°, 90°]
        psi = math.atan2(axle[1], axle[0]) - math.pi / 2
        psi = (psi + math.pi / 2) % math.pi - math.pi / 2
        rotation = Rotation.from_euler("z", psi).as_matrix()
        steer_anchor = np.array([steer_point[0], steer_point[1], steer_point[2]])
        zero_frame[f"steer_{i}"] = frame(steer_anchor)
        cad_frame[f"steer_{i}"] = frame(steer_anchor, rotation)
        cad_frame[f"wheel_frame_{i}"] = frame(wheel_point, rotation)
        cad_frame[f"wheel_{i}"] = frame(wheel_point, rotation)
        axes[f"steer_{i}"] = np.array([0.0, 0.0, 1.0])
        axes[f"suspension_{i}"] = np.array([0.0, 0.0, 1.0])
        axes[f"wheel_{i}"] = np.array([0.0, 1.0, 0.0])
        offset = wheel_point[:2] - steer_point[:2]
        info["modules"][i] = {
            "steer_axis_xy_m": steer_point[:2].tolist(),
            "wheel_center_m": wheel_point.tolist(),
            "wheel_radius_m": radius,
            "tire_width_m": width,
            "contact_z_m": float(wheel_point[2] - radius),
            "wheel_center_offset_from_steer_axis_m": offset.tolist(),
            "cad_steer_rad": psi,
        }

    def hinge(name, body, point, direction):
        # 云台各刚体系与基座系同向，关节轴直接用基座系的方向
        axes[name] = snap_axis(direction, name, notes)
        cad_frame[body] = frame(point)
        zero_frame[body] = frame(point)

    yaw_bearing = single(cad.find(r"RA7008", "big_yaw"), "大 yaw 轴承")
    point, direction, _ = symmetry_axis(cad.mesh(yaw_bearing))
    hinge("big_yaw", "big_yaw", point, direction)

    small_bearing = single(cad.find(r"CRBTF205", "big_pitch"), "小 yaw 轴承")
    point, direction, _ = symmetry_axis(cad.mesh(small_bearing))
    hinge("small_yaw", "small_yaw", point, direction)

    fold_bearings = cad.find(r"薄壁深沟球轴承_25_32_7", "big_pitch")
    centers = [symmetry_axis(cad.mesh(p))[0] for p in fold_bearings]
    direction = centers[1] - centers[0]
    hinge(
        "fold", "fold", np.mean(centers, axis=0), direction / np.linalg.norm(direction)
    )

    pitch_bearings = cad.find(r"薄壁深沟球轴承_25_32_7", "pitch")
    centers = [symmetry_axis(cad.mesh(p))[0] for p in pitch_bearings]
    direction = centers[1] - centers[0]
    hinge(
        "pitch",
        "pitch",
        np.mean(centers, axis=0),
        direction / np.linalg.norm(direction),
    )

    # 四连杆：机架 = 小 yaw（电机轴、折叠轴），曲柄 = 主动杆，连杆，摇杆 = 折叠臂
    fold_motor = [
        p for p in cad.find(r"DM_J4310", "big_pitch") if bodies_of[p.key] == "small_yaw"
    ]
    motor_point, motor_dir, _ = symmetry_axis(cad.mesh(single(fold_motor, "折叠电机")))
    pins = cad.find(r"F695ZZ", "big_pitch")
    crank_pin = np.mean(
        [
            symmetry_axis(cad.mesh(p))[0]
            for p in pins
            if bodies_of[p.key] == "fold_crank"
        ],
        axis=0,
    )
    rocker_pin = np.mean(
        [symmetry_axis(cad.mesh(p))[0] for p in pins if bodies_of[p.key] == "fold"],
        axis=0,
    )
    hinge("fold_motor", "fold_crank", motor_point, motor_dir)
    hinge("fold_coupler", "fold_coupler", crank_pin, np.array([0.0, 1.0, 0.0]))
    fold_point = cad_frame["fold"][:3, 3]
    info["four_bar"] = {
        "motor_axis_m": motor_point.tolist(),
        "fold_axis_m": fold_point.tolist(),
        "crank_pin_m": crank_pin.tolist(),
        "rocker_pin_m": rocker_pin.tolist(),
    }
    info["axis_notes"] = notes
    return cad_frame, zero_frame, axes, info


# ----------------------------------------------------------------------------- 输出


def write_sim_meshes(cad: CadExport) -> None:
    """导出网格减到 MAX_FACES 面以内，写成二进制 STL；已是最新的跳过。"""
    SIM_MESHES.mkdir(parents=True, exist_ok=True)
    for mesh_file in sorted({p.mesh_file for p in cad.parts}):
        source = cad.directory / mesh_file
        target = SIM_MESHES / source.name
        if target.exists() and target.stat().st_mtime >= source.stat().st_mtime:
            continue
        mesh = cad.raw_mesh(mesh_file)
        if len(mesh.faces) > MAX_FACES:
            mesh = mesh.simplify_quadric_decimation(face_count=MAX_FACES)
        mesh.export(target, file_type="stl")


def rpy_of(rotation: np.ndarray) -> list[float]:
    return Rotation.from_matrix(rotation).as_euler("xyz").tolist()


def quat_of(rotation: np.ndarray) -> list[float]:
    x, y, z, w = Rotation.from_matrix(rotation).as_quat()
    return [w, x, y, z]


def fmt(values, digits=6) -> str:
    return " ".join(f"{v:.{digits}g}" if abs(v) > 1e-12 else "0" for v in values)


def build(cad_dir: Path, mesh_prefix: str) -> dict:
    cad = CadExport(cad_dir)
    write_sim_meshes(cad)
    bodies_of = assign_bodies(cad)
    overrides = load_overrides()
    per_part, rows = part_masses(cad, overrides)
    write_mass_table(rows)
    cad_frame, zero_frame, axes, info = measure_geometry(cad, bodies_of)

    # 各刚体的惯性参数（刚体 CAD 位姿系下）
    body_parts: dict[str, list[Part]] = defaultdict(list)
    for part in cad.parts:
        body_parts[bodies_of[part.key]].append(part)
    inertials = {}
    for body in spec.BODIES:
        items = [per_part[p.key] for p in body_parts[body]]
        mass, com, inertia = combine(items)
        inverse = np.linalg.inv(cad_frame[body])
        rotation = inverse[:3, :3]
        inertials[body] = {
            "mass_kg": mass,
            "com_m": (inverse @ np.append(com, 1.0))[:3].tolist(),
            "inertia_kg_m2": (rotation @ inertia @ rotation.T).tolist(),
            "parts": sorted({p.name for p in body_parts[body]}),
        }

    # 父子相对位姿（q = 0）：子刚体 q=0 时的系表达在父刚体系里。刚体系就是它的 CAD 位姿系，
    # 只有舵不同：舵体系的 x 是轮子滚动方向，CAD 里转了舵角 psi，q=0 时让它与车体 x 对齐
    relative = {}
    for body, (parent, _, _) in spec.BODIES.items():
        if parent is not None:
            child = zero_frame.get(body, cad_frame[body])
            relative[body] = np.linalg.inv(cad_frame[parent]) @ child

    total_mass = sum(v["mass_kg"] for v in inertials.values())
    model = {
        "source": cad.urdf_path.name,
        "total_mass_kg": total_mass,
        "bodies": {},
        "geometry": info,
        "joints": {},
        "assignment": {p.key: [p.name, bodies_of[p.key]] for p in cad.parts},
    }
    for body, (parent, joint, kind) in spec.BODIES.items():
        entry = dict(inertials[body])
        entry["parent"] = parent
        entry["joint"] = joint
        entry["joint_type"] = kind
        entry["cad_frame"] = cad_frame[body].tolist()
        if parent is not None:
            rel = relative[body]
            entry["pos_in_parent"] = rel[:3, 3].tolist()
            entry["quat_in_parent"] = quat_of(rel[:3, :3])
            entry["rpy_in_parent"] = rpy_of(rel[:3, :3])
            entry["axis"] = axes[joint].tolist()
        model["bodies"][body] = entry

    # CAD 位姿下的舵角（q 值）：把舵关节设成它就回到 CAD 位姿
    model["cad_steer_rad"] = {
        f"steer_{i}": info["modules"][i]["cad_steer_rad"] for i in spec.MODULES
    }

    # 舵、轮的转子惯量：辨识的 J 减去模型里能算的部分，记为 armature
    armature = {}
    for k, i in enumerate(spec.MODULES):
        wheel = inertials[f"wheel_{i}"]
        wheel_j = np.array(wheel["inertia_kg_m2"])[1, 1]
        armature[f"wheel_{i}"] = max(0.0, spec.WHEEL_IDENTIFIED_J[k] - wheel_j)
        steer_j = steer_axis_inertia(inertials, cad_frame, i)
        armature[f"steer_{i}"] = max(0.0, spec.STEER_IDENTIFIED_J[k] - steer_j)
        model["bodies"][f"steer_{i}"]["model_axis_inertia_kg_m2"] = steer_j
        model["bodies"][f"wheel_{i}"]["model_axis_inertia_kg_m2"] = wheel_j
    for joint, ratio in spec.GIMBAL_MOTOR_RATIO.items():
        armature[joint] = spec.J4310_OUTPUT_ARMATURE * ratio**2
    model["armature"] = armature
    model["suspension"] = suspension_model(cad, bodies_of, info, total_mass)
    model["spiral_plate"] = spiral_plate_model(cad)

    sites = {}
    for site, (body, pattern, link) in spec.IMU_SITES.items():
        part = single(cad.find(pattern, link), site)
        center = cad.mesh(part).centroid
        local = np.linalg.inv(cad_frame[body]) @ np.append(center, 1.0)
        sites[site] = {
            "body": body,
            "pos": local[:3].tolist(),
            "base_pos_cad": center.tolist(),
        }
    model["sites"] = sites

    write_mjcf(cad, model, body_parts, mesh_prefix)
    write_urdf(cad, model, body_parts, mesh_prefix)
    with (OUT / "model.json").open("w", encoding="utf-8", newline="\n") as stream:
        json.dump(model, stream, ensure_ascii=False, indent=1)
    return model


def spiral_plate_model(cad: CadExport) -> dict:
    """舵向蚊香板的扭转刚度：两种网格尺寸各算一次，差值当离散误差。四块板同图，只算 1 号。"""
    fine = torsional_stiffness(
        cad,
        "wheelset_1",
        spec.CARBON_PLATE_MODULUS_PA,
        spec.CARBON_PLATE_POISSON,
        pitch=0.1e-3,
    )
    coarse = torsional_stiffness(
        cad,
        "wheelset_1",
        spec.CARBON_PLATE_MODULUS_PA,
        spec.CARBON_PLATE_POISSON,
        pitch=0.2e-3,
    )
    fine["coarse_stiffness_nm_per_rad"] = coarse["stiffness_nm_per_rad"]
    fine["modulus_pa"] = spec.CARBON_PLATE_MODULUS_PA
    fine["poisson"] = spec.CARBON_PLATE_POISSON
    return fine


def suspension_model(cad: CadExport, bodies_of, info, total_mass: float) -> dict:
    """每个模块：减震器弹簧换到轮心的力-行程曲线，按四分之一车重取线性化的刚度。

    关节 q 向上为正（轮相对舵体上升 = 压缩），q = 0 是 CAD 位姿（减震器全伸长）。
    MuJoCo 的弹簧力 −k (q − springref)：在静载点 q0 处与曲线的力和斜率一致。
    """
    load = total_mass * 9.81 / 4
    result = {}
    for i in spec.MODULES:
        geometry = info["modules"][i]
        sus = suspension(
            cad,
            f"wheelset_{i}",
            bodies_of,
            geometry["steer_axis_xy_m"],
            geometry["cad_steer_rad"],
            geometry["wheel_center_m"],
        )
        curve = spring_curve(
            sus, spec.SHOCK_SPRING_N_PER_M, spec.SHOCK_STROKE_M, spec.SHOCK_PRELOAD_M
        )
        q0, bottomed = static_point(curve, load)
        slope = float(
            np.interp(q0, curve["z"], np.gradient(curve["force"], curve["z"]))
        )
        force0 = min(load, curve["force_at_bottom"])
        result[str(i)] = {
            "wheel_travel_max_m": curve["z_max"],
            "force_at_bottom_n": curve["force_at_bottom"],
            "lever_range": [float(curve["lever"].min()), float(curve["lever"].max())],
            "static_load_n": load,
            "static_travel_m": q0,
            "bottomed": bottomed,
            "stiffness_n_per_m": slope,
            "springref_m": q0 - force0 / slope,
            "curve_z_m": curve["z"][::10].tolist(),
            "curve_force_n": curve["force"][::10].tolist(),
        }
    return result


def steer_axis_inertia(inertials, cad_frame, i) -> float:
    """舵体 + 悬挂 + 轮 绕舵轴的转动惯量（模型部分，不含 6020 转子）。"""
    axis_point = cad_frame[f"steer_{i}"][:3, 3]
    total = 0.0
    for body in (f"steer_{i}", f"wheel_frame_{i}", f"wheel_{i}"):
        data = inertials[body]
        rotation = cad_frame[body][:3, :3]
        inertia = rotation @ np.array(data["inertia_kg_m2"]) @ rotation.T
        com = cad_frame[body] @ np.append(data["com_m"], 1.0)
        d = com[:2] - axis_point[:2]
        total += inertia[2, 2] + data["mass_kg"] * float(d @ d)
    return total


def geometry_transform(model, body: str) -> np.ndarray:
    """基座系的零件位姿左乘它，得到零件在刚体系里的位姿。"""
    return np.linalg.inv(np.array(model["bodies"][body]["cad_frame"]))


def write_mjcf(cad: CadExport, model, body_parts, mesh_prefix: str) -> None:
    root = ET.Element("mujoco", model="infantry")
    ET.SubElement(
        root, "compiler", angle="radian", meshdir=mesh_prefix, inertiafromgeom="false"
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
            name = f"m{len(mesh_names)}"
            mesh_names[part.mesh_file] = name
            ET.SubElement(
                asset,
                "mesh",
                name=name,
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

    geometry = model["geometry"]["modules"]
    ride = max(-m["contact_z_m"] for m in geometry.values())
    colors = {
        "chassis": ".55 .6 .65 1",
        "big_yaw": ".85 .6 .3 1",
        "small_yaw": ".4 .7 .4 1",
        "fold": ".3 .5 .85 1",
        "pitch": ".85 .35 .35 1",
    }
    elements: dict[str, ET.Element] = {}
    for body, entry in model["bodies"].items():
        parent = entry["parent"]
        if parent is None:
            element = ET.SubElement(
                world, "body", name=body, pos=fmt([0, 0, ride + 0.002])
            )
            ET.SubElement(element, "freejoint", name="root")
        else:
            element = ET.SubElement(
                elements[parent],
                "body",
                name=body,
                pos=fmt(entry["pos_in_parent"]),
                quat=fmt(entry["quat_in_parent"]),
            )
            add_joint(element, body, entry, model)
        elements[body] = element
        ET.SubElement(
            element,
            "inertial",
            pos=fmt(entry["com_m"]),
            mass=f"{max(entry['mass_kg'], 1e-4):.6g}",
            fullinertia=fmt(full_inertia(entry["inertia_kg_m2"], entry["mass_kg"])),
        )
        transform = geometry_transform(model, body)
        rgba = colors.get(re.sub(r"_\d$", "", body).replace("wheel_frame", "chassis"))
        for part in body_parts[body]:
            local = transform @ part.pose
            attributes = {
                "type": "mesh",
                "mesh": mesh_names[part.mesh_file],
                "pos": fmt(local[:3, 3]),
                "quat": fmt(quat_of(local[:3, :3])),
            }
            if rgba:
                attributes["rgba"] = rgba
            ET.SubElement(element, "geom", attributes)

    # 碰撞体：轮子用圆柱，车架用盒子；只与地面碰
    for i in spec.MODULES:
        module = geometry[i]
        ET.SubElement(
            elements[f"wheel_{i}"],
            "geom",
            name=f"tire_{i}",
            type="cylinder",
            size=fmt([module["wheel_radius_m"], module["tire_width_m"] / 2]),
            quat="0.707107 -0.707107 0 0",
            contype="1",
            conaffinity="2",
            group="3",
            friction="1.0 0.02 0.001",
            condim="6",
            rgba=".1 .1 .1 .4",
        )
    ET.SubElement(
        elements["chassis"],
        "geom",
        name="chassis_box",
        type="box",
        pos="0 0 -0.012",
        size="0.14 0.14 0.016",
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
    fb = model["geometry"]["four_bar"]
    ET.SubElement(
        elements["fold_coupler"],
        "site",
        name="coupler_end",
        pos=fmt(np.subtract(fb["rocker_pin_m"], fb["crank_pin_m"])),
        size="0.004",
    )

    equality = ET.SubElement(root, "equality")
    ET.SubElement(
        equality,
        "connect",
        name="four_bar",
        body1="fold_coupler",
        body2="fold",
        anchor=fmt(np.subtract(fb["rocker_pin_m"], fb["crank_pin_m"])),
        solref="0.002 1",
    )

    actuator = ET.SubElement(root, "actuator")
    peak = spec.MOTOR_PEAK_TORQUE
    for i in spec.MODULES:
        ET.SubElement(
            actuator,
            "motor",
            name=f"steer_{i}",
            joint=f"steer_{i}",
            ctrlrange=fmt([-peak["GM6020"], peak["GM6020"]]),
        )
        limit = peak["M3508"] * spec.WHEEL_RATIO
        ET.SubElement(
            actuator,
            "motor",
            name=f"wheel_{i}",
            joint=f"wheel_{i}",
            ctrlrange=fmt([-limit, limit]),
        )
    for name, joint, ratio in (
        ("big_yaw", "big_yaw", spec.BIG_YAW_RATIO),
        ("small_yaw", "small_yaw", spec.SMALL_YAW_RATIO),
        ("fold", "fold_motor", 1.0),
        ("pitch", "pitch", spec.PITCH_RATIO),
    ):
        limit = peak["DM_J4310"] * ratio
        ET.SubElement(
            actuator, "motor", name=name, joint=joint, ctrlrange=fmt([-limit, limit])
        )

    sensor = ET.SubElement(root, "sensor")
    for site in model["sites"]:
        ET.SubElement(sensor, "gyro", name=f"{site}_gyro", site=site)
        ET.SubElement(sensor, "accelerometer", name=f"{site}_accel", site=site)
        ET.SubElement(
            sensor, "framequat", name=f"{site}_quat", objtype="site", objname=site
        )

    ET.indent(root)
    (OUT / "infantry.xml").write_text(
        "<!-- 由 tool/robot_model/build_infantry.py 生成，不要手改 -->\n"
        + ET.tostring(root, encoding="unicode")
        + "\n",
        encoding="utf-8",
        newline="\n",
    )


def full_inertia(matrix, mass) -> list[float]:
    m = np.array(matrix)
    if mass <= 0:
        m = np.eye(3) * 1e-8
    m = m + np.eye(3) * 1e-9  # 极小的刚体保持正定
    return [m[0, 0], m[1, 1], m[2, 2], m[0, 1], m[0, 2], m[1, 2]]


def add_joint(element: ET.Element, body: str, entry, model) -> None:
    joint = entry["joint"]
    attributes = {"name": joint, "axis": fmt(entry["axis"])}
    if entry["joint_type"] == "slide":
        # q 向上为正（压缩）；q = 0 是减震器全伸长，上限是减震器行程用完
        sus = model["suspension"][joint.rsplit("_", 1)[1]]
        attributes.update(
            type="slide",
            range=fmt([0.0, sus["wheel_travel_max_m"]]),
            limited="true",
            stiffness=f"{sus['stiffness_n_per_m']:.5g}",
            springref=f"{sus['springref_m']:.5g}",
            damping=f"{spec.SUSPENSION_DAMPING:g}",
        )
    else:
        attributes["type"] = "hinge"
        attributes["damping"] = "0.001"
        if joint in model["armature"]:
            attributes["armature"] = f"{model['armature'][joint]:.6g}"
    ET.SubElement(element, "joint", attributes)


def write_urdf(cad: CadExport, model, body_parts, mesh_prefix: str) -> None:
    """URDF：四连杆的两根杆并进小 yaw（URDF 不能闭环），折叠是普通转动关节。"""
    root = ET.Element("robot", name="infantry")
    merged = {"fold_crank": "small_yaw", "fold_coupler": "small_yaw"}
    links: dict[str, list] = defaultdict(list)
    for body in model["bodies"]:
        links[merged.get(body, body)].append(body)
    geometry = model["geometry"]["modules"]
    for link, members in links.items():
        element = ET.SubElement(root, "link", name=link)
        items = []
        for body in members:
            entry = model["bodies"][body]
            to_link = np.linalg.inv(
                np.array(model["bodies"][link]["cad_frame"])
            ) @ np.array(entry["cad_frame"])
            rotation = to_link[:3, :3]
            com = (to_link @ np.append(entry["com_m"], 1.0))[:3]
            inertia = rotation @ np.array(entry["inertia_kg_m2"]) @ rotation.T
            items.append((entry["mass_kg"], com, inertia))
        mass, com, inertia = combine(items)
        inertial = ET.SubElement(element, "inertial")
        ET.SubElement(inertial, "origin", xyz=fmt(com), rpy="0 0 0")
        ET.SubElement(inertial, "mass", value=f"{max(mass, 1e-4):.6g}")
        values = full_inertia(inertia, mass)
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
        transform = geometry_transform(model, link)
        for body in members:
            for part in body_parts[body]:
                local = transform @ part.pose
                visual = ET.SubElement(element, "visual")
                ET.SubElement(
                    visual,
                    "origin",
                    xyz=fmt(local[:3, 3]),
                    rpy=fmt(rpy_of(local[:3, :3])),
                )
                geom = ET.SubElement(visual, "geometry")
                ET.SubElement(
                    geom,
                    "mesh",
                    filename=f"{mesh_prefix}/{part.mesh_file.split('/')[-1]}",
                )
        if link.startswith("wheel_") and not link.startswith("wheel_frame"):
            module = geometry[int(link.split("_")[1])]
            collision = ET.SubElement(element, "collision")
            ET.SubElement(
                collision, "origin", xyz="0 0 0", rpy=fmt([math.pi / 2, 0, 0])
            )
            geom = ET.SubElement(collision, "geometry")
            ET.SubElement(
                geom,
                "cylinder",
                radius=f"{module['wheel_radius_m']:.5g}",
                length=f"{module['tire_width_m']:.5g}",
            )
        if link == "chassis":
            collision = ET.SubElement(element, "collision")
            ET.SubElement(collision, "origin", xyz="0 0 -0.012", rpy="0 0 0")
            geom = ET.SubElement(collision, "geometry")
            ET.SubElement(geom, "box", size="0.28 0.28 0.032")
    kinds = {"hinge": "continuous", "slide": "prismatic"}
    for body, entry in model["bodies"].items():
        if entry["parent"] is None or body in merged:
            continue
        kind = kinds[entry["joint_type"]]
        joint = ET.SubElement(root, "joint", name=entry["joint"], type=kind)
        ET.SubElement(
            joint, "parent", link=merged.get(entry["parent"], entry["parent"])
        )
        ET.SubElement(joint, "child", link=body)
        ET.SubElement(
            joint,
            "origin",
            xyz=fmt(entry["pos_in_parent"]),
            rpy=fmt(entry["rpy_in_parent"]),
        )
        ET.SubElement(joint, "axis", xyz=fmt(entry["axis"]))
        if kind == "prismatic":
            sus = model["suspension"][entry["joint"].rsplit("_", 1)[1]]
            ET.SubElement(
                joint,
                "limit",
                lower="0",
                upper=f"{sus['wheel_travel_max_m']:.5g}",
                effort="1000",
                velocity="5",
            )
    ET.indent(root)
    (OUT / "infantry.urdf").write_text(
        '<?xml version="1.0" encoding="utf-8"?>\n'
        "<!-- 由 tool/robot_model/build_infantry.py 生成，不要手改 -->\n"
        + ET.tostring(root, encoding="unicode")
        + "\n",
        encoding="utf-8",
        newline="\n",
    )


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--cad", type=Path, default=OUT / "cad_export", help="导出目录")
    parser.add_argument("--init-mass-table", action="store_true", help="只重写质量表")
    args = parser.parse_args()
    if args.init_mass_table:
        cad = CadExport(args.cad)
        _, rows = part_masses(cad, load_overrides())
        write_mass_table(rows)
        print(f"已写 {MASS_TABLE}")
        return 0
    model = build(args.cad, SIM_MESHES.name)
    print(f"总质量 {model['total_mass_kg']:.3f} kg（估计，见 {MASS_TABLE.name}）")
    for body, entry in model["bodies"].items():
        print(
            f"  {body:16s} {entry['mass_kg']:7.3f} kg  {len(entry['parts']):3d} 种零件"
        )
    for note in model["geometry"]["axis_notes"]:
        print("  " + note)
    return 0


if __name__ == "__main__":
    sys.exit(main())

"""舵向"蚊香板"（平面螺旋弹簧片）的扭转刚度：中面截面按像素划分四节点平面应力单元求解。

板的结构（步兵 2026-12 的 CAD）：内盘用螺栓接 6020 转子，外环用螺栓接舵向传动件，
两者之间只靠两条螺旋槽隔出的两条细臂相连。边界条件按槽的位置定：半径小于两条槽最内点的
部分随转子转（内盘当刚体），大于最外点的部分固定（外环当刚体），之间的环带按平面应力求解。
给内盘一个小转角，算反力矩，k = T / θ。单元是正方形像素，细臂里要有足够多的单元，
所以同时给出两种网格尺寸的结果看收敛。
"""

from __future__ import annotations

import math

import numpy as np
import shapely
from cad_export import CadExport, symmetry_axis
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve

# 判为"槽"的内孔：绕中心覆盖的角度超过它（螺栓孔只占十几度，螺旋槽绕大半圈）
SLOT_MIN_COVERAGE_DEG = 90.0


def _element_stiffness(modulus: float, poisson: float, thickness: float, h: float):
    """边长 h 的正方形四节点平面应力单元（2×2 高斯积分），节点逆时针从左下起。"""
    d = (
        modulus
        / (1 - poisson**2)
        * np.array([[1, poisson, 0], [poisson, 1, 0], [0, 0, (1 - poisson) / 2]])
    )
    k = np.zeros((8, 8))
    corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1]])
    g = 1 / math.sqrt(3)
    for xi in (-g, g):
        for eta in (-g, g):
            dn = np.array(
                [
                    [c[0] * (1 + c[1] * eta) / 4 for c in corners],
                    [c[1] * (1 + c[0] * xi) / 4 for c in corners],
                ]
            ) * (2 / h)
            b = np.zeros((3, 8))
            b[0, 0::2] = dn[0]
            b[1, 1::2] = dn[1]
            b[2, 0::2] = dn[1]
            b[2, 1::2] = dn[0]
            k += b.T @ d @ b * thickness * (h / 2) ** 2
    return k


def plate_section(cad: CadExport, link: str):
    """板的中面截面：shapely 区域（以板中心为原点、m）、厚度、螺旋槽的内外半径、槽数。"""
    plate = cad.find(r"蚊香板", link)[0]
    mesh = cad.mesh(plate)
    center, axis, _ = symmetry_axis(mesh)
    if abs(axis[2]) < 0.999:
        raise ValueError("蚊香板不是水平的，平面应力网格只按 xy 平面写")
    z_low, z_high = mesh.bounds[:, 2]
    section = mesh.section(
        plane_origin=[*center[:2], (z_low + z_high) / 2], plane_normal=[0, 0, 1]
    )
    loops = [shapely.Polygon(points[:, :2] - center[:2]) for points in section.discrete]
    outer = max(loops, key=lambda p: p.area)
    holes = [p for p in loops if p is not outer]
    region = outer.difference(shapely.unary_union(holes))
    slots = []
    for hole in holes:
        xy = np.asarray(hole.exterior.coords)
        radial = np.linalg.norm(xy, axis=1)
        if hole.contains(shapely.Point(0.0, 0.0)):
            continue  # 中心孔
        bins = np.unique(
            np.floor(np.degrees(np.arctan2(xy[:, 1], xy[:, 0]))).astype(int)
        )
        if len(bins) >= SLOT_MIN_COVERAGE_DEG:
            slots.append((radial.min(), radial.max()))
    if not slots:
        raise ValueError("截面里没找到螺旋槽")
    r_in = min(s[0] for s in slots)
    r_out = max(s[1] for s in slots)
    return region, float(z_high - z_low), float(r_in), float(r_out), len(slots)


def torsional_stiffness(
    cad: CadExport,
    link: str,
    modulus: float,
    poisson: float,
    pitch: float = 0.1e-3,
) -> dict:
    """返回扭转刚度（N·m/rad）与用到的几何量。"""
    region, thickness, r_in, r_out, slot_count = plate_section(cad, link)
    margin = 1.0e-3
    r_lo, r_hi = r_in - margin, r_out + margin
    n = math.ceil(2 * r_hi / pitch)
    grid = (np.arange(n) + 0.5) * pitch - r_hi
    gx, gy = np.meshgrid(grid, grid, indexing="ij")
    xy = np.column_stack([gx.ravel(), gy.ravel()])
    radial = np.linalg.norm(xy, axis=1)
    inside = (radial >= r_lo) & (radial <= r_hi)
    inside[inside] = shapely.contains_xy(region, xy[inside, 0], xy[inside, 1])
    cells = np.argwhere(inside.reshape(n, n))
    corners = np.array([[0, 0], [1, 0], [1, 1], [0, 1]])
    node_ij = (cells[:, None, :] + corners[None, :, :]).reshape(-1, 2)
    unique, inverse = np.unique(
        node_ij[:, 0] * (n + 1) + node_ij[:, 1], return_inverse=True
    )
    connectivity = inverse.reshape(-1, 4)
    node_xy = np.column_stack([unique // (n + 1), unique % (n + 1)]) * pitch - r_hi
    node_r = np.linalg.norm(node_xy, axis=1)
    ke = _element_stiffness(modulus, poisson, thickness, pitch)
    dofs = np.column_stack([2 * connectivity, 2 * connectivity + 1])[
        :, [0, 4, 1, 5, 2, 6, 3, 7]
    ]
    rows = np.repeat(dofs, 8, axis=1).ravel()
    cols = np.tile(dofs, (1, 8)).ravel()
    values = np.tile(ke.ravel(), len(cells))
    size = 2 * len(unique)
    stiffness = coo_matrix((values, (rows, cols)), shape=(size, size)).tocsr()
    driven = np.flatnonzero(node_r <= r_in)
    fixed = np.flatnonzero(node_r >= r_out)
    theta = 1e-3
    prescribed = np.zeros(size)
    prescribed[2 * driven] = -theta * node_xy[driven, 1]
    prescribed[2 * driven + 1] = theta * node_xy[driven, 0]
    known = np.zeros(size, dtype=bool)
    known[np.concatenate([2 * driven, 2 * driven + 1, 2 * fixed, 2 * fixed + 1])] = True
    free = ~known
    displacement = prescribed.copy()
    rhs = -(stiffness[free][:, known] @ prescribed[known])
    displacement[free] = spsolve(stiffness[free][:, free].tocsc(), rhs)
    force = stiffness @ displacement
    torque = np.sum(
        node_xy[driven, 0] * force[2 * driven + 1]
        - node_xy[driven, 1] * force[2 * driven]
    )
    return {
        "stiffness_nm_per_rad": float(torque / theta),
        "thickness_m": thickness,
        "slot_radius_m": (r_in, r_out),
        "slots": slot_count,
        "elements": len(cells),
        "pitch_m": pitch,
    }

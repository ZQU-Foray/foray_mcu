"""平面连杆：四连杆扫描、霍肯连杆悬挂、减震器弹簧换算到轮心。

只用 numpy 与 cad_export；build_infantry.py（悬挂刚度、行程）与 analyze_infantry.py（报告）共用。
"""

from __future__ import annotations

import math

import numpy as np
from cad_export import CadExport, symmetry_axis

# ----------------------------------------------------------------------------- 平面四连杆


def circle_intersections(c0, r0, c1, r1):
    d = np.linalg.norm(c1 - c0)
    if d < 1e-12 or d > r0 + r1 or d < abs(r0 - r1):
        return None
    a = (r0 * r0 - r1 * r1 + d * d) / (2 * d)
    h = math.sqrt(max(r0 * r0 - a * a, 0.0))
    mid = c0 + a * (c1 - c0) / d
    perp = np.array([-(c1 - c0)[1], (c1 - c0)[0]]) / d
    return mid + h * perp, mid - h * perp


def angle(v) -> float:
    return math.atan2(v[1], v[0])


def wrap(value: float) -> float:
    return (value + math.pi) % (2 * math.pi) - math.pi


FOUR_BAR_STEP = math.radians(0.1)


def four_bar(o2, a0, b0, o4, step=FOUR_BAR_STEP):
    """o2 输入铰、a 输入杆端、b 输出杆端、o4 输出铰（平面坐标）。

    从装配位姿出发向两侧扫输入角，直到无解（死点），连续取与上一步最近的解。
    返回按输入角排序的数组：输入角变化、输出角变化、A、B、传动角（°）。
    平面坐标的角度增量；换成绕 +y 的关节角要取负（见 joint_angle）。
    """
    r2 = np.linalg.norm(a0 - o2)
    r3 = np.linalg.norm(b0 - a0)
    r4 = np.linalg.norm(b0 - o4)
    alpha0 = angle(a0 - o2)
    beta0 = angle(b0 - o4)
    rows = []
    for direction in (1, -1):
        previous = b0
        theta = 0.0
        while abs(theta) < 2 * math.pi:
            a = o2 + r2 * np.array([math.cos(alpha0 + theta), math.sin(alpha0 + theta)])
            solutions = circle_intersections(a, r3, o4, r4)
            if solutions is None:
                break
            b = min(solutions, key=lambda s: np.linalg.norm(s - previous))
            if np.linalg.norm(b - previous) > 0.01:  # 跳支
                break
            previous = b
            coupler = b - a
            rocker = b - o4
            cosine = (
                coupler @ rocker / (np.linalg.norm(coupler) * np.linalg.norm(rocker))
            )
            transmission = math.degrees(math.acos(np.clip(cosine, -1, 1)))
            rows.append((theta, wrap(angle(rocker) - beta0), a, b, transmission))
            theta += direction * step
    rows.sort(key=lambda r: r[0])
    unique = []
    for row in rows:
        if not unique or row[0] - unique[-1][0] > 1e-9:
            unique.append(row)
    theta = np.array([r[0] for r in unique])
    output = np.unwrap(np.array([r[1] for r in unique]))
    return {
        "lengths": (r2, r3, r4, np.linalg.norm(o4 - o2)),
        "input": theta,
        "output": output,
        "a": np.array([r[2] for r in unique]),
        "b": np.array([r[3] for r in unique]),
        "transmission_deg": np.array([r[4] for r in unique]),
    }


def joint_angle(planar_delta):
    """xz 平面里的角度增量 → 绕 +y 的关节角（右手：x 转向 −z 为正）。"""
    return -np.asarray(planar_delta)


def xz(point) -> np.ndarray:
    return np.array([point[0], point[2]])


def grashof(lengths) -> str:
    s, p, q, longest = sorted(lengths)
    if s + longest < p + q:
        return "满足 Grashof（最短杆能整周转）"
    if math.isclose(s + longest, p + q, rel_tol=1e-3):
        return "Grashof 临界"
    return "不满足 Grashof（三摇杆：没有杆能整周转，输入有两个死点）"


# ----------------------------------------------------------------------------- 悬挂


def suspension(
    cad: CadExport,
    link: str,
    body_of: dict[str, str],
    steer_xy,
    steer_rad: float,
    wheel_center,
):
    """霍肯连杆悬挂：轮心随行程的水平漂移、减震器长度。

    在舵体的竖直平面里算（u 沿 CAD 位姿下的滚动方向、z 向上）。body_of 是零件 key → 刚体名，
    用来分辨铰点装在舵体（steer_*）还是轮架（wheel_frame_*）上。
    """
    roll = np.array([math.cos(steer_rad), math.sin(steer_rad), 0.0])
    origin = np.array([*steer_xy, 0.0])

    def plane(point):
        return np.array([(point - origin) @ roll, point[2]])

    def pivots(pattern):
        clusters = []
        for part in cad.find(pattern, link):
            center = plane(symmetry_axis(cad.mesh(part))[0])
            body = body_of[part.key]
            for cluster in clusters:
                if np.linalg.norm(cluster[0] - center) < 0.002 and cluster[1] == body:
                    break
            else:
                clusters.append((center, body))
        return clusters

    joints = pivots(r"MF106ZZ")
    eyes = pivots(r"MF85ZZ")
    links = {}
    for name in ("大摇杆", "小摇杆"):
        rocker = cad.find(name, link)[0]
        points = np.array([plane(p) for p in cad.points(rocker)])

        def gap(center, pts=points):
            return float(np.min(np.linalg.norm(pts - center, axis=1)))

        ground = min(
            (j for j in joints if j[1].startswith("steer")), key=lambda j: gap(j[0])
        )
        moving = min(
            (j for j in joints if j[1].startswith("wheel_frame")),
            key=lambda j: gap(j[0]),
        )
        links[name] = (ground[0], moving[0])
    g1, w1 = links["大摇杆"]
    g2, w2 = links["小摇杆"]
    upper = next(e[0] for e in eyes if e[1].startswith("steer"))
    lower = next(e[0] for e in eyes if e[1].startswith("wheel_frame"))
    center = plane(np.asarray(wheel_center))
    sweep = four_bar(g1, w1, w2, g2)
    rows = []
    for a, b in zip(sweep["a"], sweep["b"]):
        rotation = angle(b - a) - angle(w2 - w1)
        c, s = math.cos(rotation), math.sin(rotation)
        r = np.array([[c, -s], [s, c]])
        wheel = a + r @ (center - w1)
        eye = a + r @ (lower - w1)
        rows.append(
            (wheel[0] - center[0], wheel[1] - center[1], np.linalg.norm(eye - upper))
        )
    rows = np.array(rows)
    return {
        "ground": (g1, g2),
        "moving": (w1, w2),
        "lengths": sweep["lengths"],
        "drift_u": rows[:, 0],
        "travel_z": rows[:, 1],
        "shock_length": rows[:, 2],
        "shock_cad": float(np.linalg.norm(lower - upper)),
    }


def compression_branch(sus: dict) -> tuple[np.ndarray, np.ndarray]:
    """从 CAD 位姿（行程 0）沿轮心上升的方向走，直到上升或减震器缩短不再单调。

    连杆扫描会绕过整个可动范围，只有 CAD 位姿所在的这一段是车上真的会出现的。
    返回按行程递增的 (行程, 减震器长度)。
    """
    z = sus["travel_z"]
    length = sus["shock_length"]
    start = int(np.argmin(np.abs(z) + np.abs(length - sus["shock_cad"])))
    step = 1 if start + 1 < len(z) and z[start + 1] > z[start] else -1
    end = start
    while 0 <= end + step < len(z):
        nxt = end + step
        if z[nxt] <= z[end] or length[nxt] >= length[end]:
            break
        end = nxt
    index = np.arange(start, end + step, step)
    return z[index], length[index]


def spring_curve(sus: dict, spring: float, stroke: float, preload: float) -> dict:
    """减震器弹簧（刚度 N/m、行程 m、预压 m）→ 轮心处的力与行程，只看压缩一侧。

    CAD 位姿当作减震器全伸长（轮心行程 0）。轮心力按虚功：F轮 = F簧 × |dL/dz|。
    """
    z, length = compression_branch(sus)
    compression = sus["shock_cad"] - length
    lever = np.abs(np.gradient(length, z))
    force = spring * (compression + preload) * lever
    if compression.max() >= stroke:
        z_max = float(np.interp(stroke, compression, z))
    else:
        z_max = float(z.max())
    inside = z <= z_max
    return {
        "z": z[inside],
        "compression": compression[inside],
        "lever": lever[inside],
        "force": force[inside],
        "z_max": z_max,
        "force_at_bottom": float(np.interp(z_max, z, force)),
    }


def static_point(curve: dict, load: float) -> tuple[float, bool]:
    """静载 load（N）下的轮心行程；载荷超过行程末端的力时返回 (末端, True) 表示压到底。"""
    if load >= curve["force_at_bottom"]:
        return curve["z_max"], True
    return float(np.interp(load, curve["force"], curve["z"])), False

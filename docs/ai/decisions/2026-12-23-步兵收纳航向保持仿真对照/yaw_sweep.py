"""收起形态下大 yaw 转一整圈，逐角度查上装（大 yaw 子树）与下装（其余）的三角网格距离。

从工程根目录启动：python yaw_sweep.py [步长度数] [小yaw弧度] [pitch弧度]
包围盒相距 30 mm 以内的几何体对才算距离；整圈距离几乎不变的对（轴承、滑环这类回转件）单独列出、不计入干涉。
"""

import math
import sys
from collections import defaultdict
from pathlib import Path

import fcl
import mujoco
import numpy as np

NEAR = 0.03
m = mujoco.MjModel.from_xml_path(str(Path("tool/robot_model/infantry/infantry.xml")))
d = mujoco.MjData(m)
step = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
small = float(sys.argv[2]) if len(sys.argv) > 2 else 0.0
pitch = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
big = m.body("big_yaw").id


def under(body, root):
    while body != 0:
        if body == root:
            return True
        body = m.body_parentid[body]
    return False


def bvh(mesh_id):
    a, b = m.mesh_vertadr[mesh_id], m.mesh_faceadr[mesh_id]
    v = m.mesh_vert[a : a + m.mesh_vertnum[mesh_id]].astype(float)
    f = m.mesh_face[b : b + m.mesh_facenum[mesh_id]].astype(np.int32)
    model = fcl.BVHModel()
    model.beginModel(len(v), len(f))
    model.addSubModel(v, f)
    model.endModel()
    return model, v


objects, verts, upper, lower = {}, {}, [], []
for i in range(m.ngeom):
    if m.geom_type[i] != mujoco.mjtGeom.mjGEOM_MESH:
        continue
    model, v = bvh(m.geom_dataid[i])
    objects[i] = fcl.CollisionObject(model)
    verts[i] = v
    (upper if under(m.geom_bodyid[i], big) else lower).append(i)


def name(i):
    return m.body(m.geom_bodyid[i]).name + "/" + m.mesh(m.geom_dataid[i]).name


def boxes(ids):
    lo, hi = [], []
    for i in ids:
        w = verts[i] @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i]
        lo.append(w.min(axis=0))
        hi.append(w.max(axis=0))
    return np.array(lo), np.array(hi)


qadr = {j: m.jnt_qposadr[m.joint(j).id] for j in ("big_yaw", "small_yaw", "pitch")}
pairs = defaultdict(dict)  # (上, 下) -> {角度: 距离}
angles = []
angle = -180.0
while angle < 180.0 - 1e-9:
    angles.append(angle)
    mujoco.mj_resetData(m, d)
    d.qpos[qadr["big_yaw"]] = math.radians(angle)
    d.qpos[qadr["small_yaw"]] = small
    d.qpos[qadr["pitch"]] = pitch
    mujoco.mj_kinematics(m, d)
    for i, obj in objects.items():
        obj.setTransform(
            fcl.Transform(d.geom_xmat[i].reshape(3, 3).copy(), d.geom_xpos[i].copy())
        )
    ulo, uhi = boxes(upper)
    llo, lhi = boxes(lower)
    gap = np.maximum(
        np.maximum(
            llo[None, :, :] - uhi[:, None, :], ulo[:, None, :] - lhi[None, :, :]
        ),
        0.0,
    )
    near = np.argwhere(np.linalg.norm(gap, axis=2) < NEAR)
    for a, b in near:
        i, j = upper[a], lower[b]
        dist = fcl.distance(
            objects[i], objects[j], fcl.DistanceRequest(), fcl.DistanceResult()
        )
        pairs[(i, j)][angle] = max(dist, 0.0)
    angle += step

# 回转件：每个角度都在 NEAR 以内且距离变化不到 0.5 mm
rotary = {
    k
    for k, v in pairs.items()
    if len(v) == len(angles) and max(v.values()) - min(v.values()) < 0.0005
}
print(
    f"上装 {len(upper)}、下装 {len(lower)} 个网格；步长 {step}°，小 yaw {small}，pitch {pitch}"
)
print("回转件（不计入）：")
for k in sorted(rotary, key=lambda k: min(pairs[k].values())):
    print(f"  {name(k[0])} <-> {name(k[1])}  {min(pairs[k].values()) * 1000:.2f} mm")
print("各角度最近的非回转件：")
overall = (1.0, None, None)
for a in angles:
    best = (NEAR, None)
    for k, v in pairs.items():
        if k not in rotary and a in v and v[a] < best[0]:
            best = (v[a], k)
    label = (
        f"{name(best[1][0])} <-> {name(best[1][1])}"
        if best[1]
        else f"> {NEAR * 1000:.0f} mm"
    )
    print(f"  {a:7.1f}°  {best[0] * 1000:7.2f} mm  {label}")
    if best[0] < overall[0]:
        overall = (best[0], a, best[1])
if overall[2]:
    print(
        f"整圈最小 {overall[0] * 1000:.2f} mm，在 {overall[1]}°：{name(overall[2][0])} <-> {name(overall[2][1])}"
    )
else:
    print(f"整圈最小 > {NEAR * 1000:.0f} mm")

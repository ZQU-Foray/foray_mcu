"""收纳航向保持的安全工况。从工程根目录启动：python hold_safety.py CASE/SEED ...

path : 收起时边开边推右摇杆 x（大 yaw 转朝向、底盘跟随）→ 转着请求展开 → 展开后转着请求收起 → 收起后继续转；
       全程逐 5 ms 查上装与装甲板的网格间隙。
kick : 收起转向时给大 yaw 连杆加 5 N·m 外力矩 0.3 s（超过电机力矩上限），看 |θ| 与恢复。
bump : 收起、摇杆不动时给底盘加 30 N·m 的 yaw 外力矩 0.3 s（模拟撞击），看枪管世界系朝向保持住多少。
stop : 收起转向时运行拨杆拨到下档（急停）。
cut  : 收起转向时板间链路断 0.5 s。
"""

import math
import sys
from pathlib import Path

import fcl
import mujoco
import numpy as np

sys.path.insert(0, str(Path("tool/robot_model").resolve()))
import drive_infantry as sim
import realism
from board_pair import Faults
from sbus_source import FOURTH, HIGH, LEFT_Y, LOW, RIGHT_X, RUN, Scripted

UP, DOWN = LOW, HIGH


def meshes(m, name):
    mesh = m.mesh(name)
    a, b = mesh.vertadr[0], mesh.faceadr[0]
    v = m.mesh_vert[a : a + mesh.vertnum[0]].astype(float)
    faces = m.mesh_face[b : b + mesh.facenum[0]].astype(np.int32)
    assert faces.min() >= 0 and faces.max() < len(v)
    bvh = fcl.BVHModel()
    bvh.beginModel(len(v), len(faces))
    bvh.addSubModel(v, faces)
    bvh.endModel()
    return {
        i: fcl.CollisionObject(bvh)
        for i in range(m.ngeom)
        if m.geom_type[i] == mujoco.mjtGeom.mjGEOM_MESH and m.geom_dataid[i] == mesh.id
    }


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def trial(case, seed):
    def channels(k):
        c = {RUN: UP if k >= 500 else DOWN}
        if case == "path":
            if k >= 1500:
                c.update({RIGHT_X: HIGH, LEFT_Y: HIGH})
            if 3500 <= k < 6500:
                c[FOURTH] = UP
        elif case in ("kick", "stop", "cut"):
            if k >= 1500:
                c.update({RIGHT_X: HIGH, LEFT_Y: HIGH})
            if case == "stop" and k >= 4000:
                c[RUN] = DOWN
        return c

    class Source:
        def take(self, t):
            k = round(t * 1000)
            if k % 14:
                return b""
            return Scripted.frame(channels(k), k // 14)

    link = Faults(seed=seed)
    if case == "cut":
        link.cuts = [(4.0, 4.5)]
    d = sim.RemoteDemo(
        Path("build/host-tests/test/host/test_infantry_sil"),
        "PL",
        realism.create("infantry", False, seed),
        Source(),
        link,
        realism.create("infantry", False, seed + 1),
    )
    m = d.model
    probe = mujoco.MjData(m)
    plates = meshes(m, "m112")
    ((ti, top),) = meshes(m, "m157").items()
    big = m.body("big_yaw").id
    chassis_body = m.body("chassis").id
    minimum = 1.0
    hit = None
    rows = []
    total = {"path": 11000, "kick": 7000, "bump": 7000, "stop": 6000, "cut": 7000}[case]
    try:
        for k in range(total):
            if case == "kick":
                d.data.xfrc_applied[big, :] = 0.0
                if 4000 <= k < 4300:
                    d.data.xfrc_applied[big, 5] = 5.0
            if case == "bump":
                d.data.xfrc_applied[chassis_body, :] = 0.0
                if 4000 <= k < 4300:
                    d.data.xfrc_applied[chassis_body, 5] = 30.0
            r = d.step()
            w = d.chassis_velocity()[2]
            rows.append(
                (
                    k,
                    r.mode,
                    r.fold,
                    r.stage,
                    w,
                    wrap(d.q("big_yaw")),
                    d.q("small_yaw"),
                    max(map(abs, r.torque)),
                    max(map(abs, r.chassis_torque)),
                    r.chassis[2],
                    int(r.valid),
                    d.pointing()[0],
                    d.yaw_unwrapped,
                )
            )
            if case == "path" and k >= 1400 and k % 5 == 0 and hit is None:
                probe.qpos[:] = d.data.qpos
                mujoco.mj_fwdPosition(m, probe)
                for i, plate in plates.items():
                    plate.setTransform(
                        fcl.Transform(
                            probe.geom_xmat[i].reshape(3, 3).copy(),
                            probe.geom_xpos[i].copy(),
                        )
                    )
                top.setTransform(
                    fcl.Transform(
                        probe.geom_xmat[ti].reshape(3, 3).copy(),
                        probe.geom_xpos[ti].copy(),
                    )
                )
                for i, plate in plates.items():
                    dist = fcl.distance(
                        top, plate, fcl.DistanceRequest(), fcl.DistanceResult()
                    )
                    minimum = min(minimum, dist)
                    if dist <= 0:
                        hit = (k, i)
            assert all(map(math.isfinite, rows[-1][4:]))
    finally:
        d.sil.close()

    def seg(a0, a1):
        return [z for z in rows if a0 <= z[0] < a1]

    def peak(a, i):
        return round(max((abs(z[i]) for z in a), default=0.0), 4)

    def holding(z):
        return z[2] == 0 and z[3] == 0 and z[1] == 1 and z[10] == 1

    def steering(z):
        return holding(z) and abs(z[4]) > 0.3

    hold = [z for z in rows if holding(z)]
    steer = [z for z in rows if steering(z)]
    move = [z for z in rows if z[3] == 2]
    changes = [
        (z[0], z[1], z[2], z[3])
        for i, z in enumerate(rows)
        if i == 0 or rows[i - 1][1:4] != z[1:4]
    ]
    print(
        case,
        seed,
        "hold_ms",
        len(hold),
        "hold_theta,small",
        peak(hold, 5),
        peak(hold, 6),
        "steer_ms",
        len(steer),
        "steer_small,w",
        peak(steer, 6),
        peak(steer, 4),
        "move_ms",
        len(move),
        "move_w",
        peak(move, 4),
        "move_ms_w>0.6",
        sum(abs(z[4]) > 0.6 for z in move),
        "move_big,small",
        peak(move, 5),
        peak(move, 6),
        "tq_g,tq_c",
        peak(rows[1500:], 7),
        peak(rows[1500:], 8),
    )
    print("  changes", changes[:40])
    if case == "path":
        print("  clearance_mm", round(max(0.0, minimum) * 1000, 3), "hit", hit)
    if case == "kick":
        after = seg(4000, 7000)
        back = next((z[0] for z in after if z[0] >= 4300 and steering(z)), None)
        print(
            "  kick theta_max",
            peak(after, 5),
            "modes",
            sorted({z[1] for z in after}),
            "w_max",
            peak(after, 4),
            "steer_back_at",
            back,
            "theta_after_0.5s",
            peak(seg(4800, 7000), 5),
            "last_out_of_window_ms",
            max((z[0] for z in after if abs(z[5]) > 0.62), default=None),
            "theta_at",
            [
                (t, round(seg(t, t + 1)[0][5], 3))
                for t in (4300, 4500, 4800, 5000, 5300, 5600)
            ],
            "end_theta,small",
            round(rows[-1][5], 4),
            round(rows[-1][6], 4),
        )
    if case == "bump":
        before = rows[3999]
        after = seg(4000, 7000)
        heading = [z[11] - before[11] for z in after]
        chassis = [z[12] - before[12] for z in after]
        print(
            "  bump barrel_dev_max_deg",
            round(math.degrees(max(map(abs, heading))), 2),
            "chassis_turn_max_deg",
            round(math.degrees(max(map(abs, chassis))), 2),
            "theta_max",
            peak(after, 5),
            "modes",
            sorted({z[1] for z in after}),
            "end_barrel_dev_deg",
            round(math.degrees(heading[-1]), 2),
            "end_theta",
            round(rows[-1][5], 4),
            "end_chassis_turn_deg",
            round(math.degrees(chassis[-1]), 2),
        )
    if case == "stop":
        after = seg(4100, 6000)
        print(
            "  stop modes",
            sorted({z[1] for z in after}),
            "tq_c_after",
            peak(seg(4100, 6000), 8),
            "w_end",
            round(rows[-1][4], 4),
            "valid_end",
            rows[-1][10],
        )
    if case == "cut":
        during = seg(4060, 4500)
        print(
            "  cut tq_c",
            peak(during, 8),
            "w_at_4.5",
            round(seg(4499, 4500)[0][4], 4),
            "modes_after",
            sorted({z[1] for z in seg(4600, 7000)}),
            "tq_c_after",
            peak(seg(4600, 7000), 8),
            "w_end",
            round(rows[-1][4], 4),
        )


for spec in sys.argv[1:]:
    case, seed = spec.split("/")
    trial(case, int(seed))

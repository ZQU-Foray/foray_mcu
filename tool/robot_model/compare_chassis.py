"""步兵底盘控制对照（P、PL、L 与四个力控组）。每个场景启动全新控制器，接触参数和真值日志仅在 Python 端使用。"""

import argparse
import csv
import hashlib
import json
import math
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path

import demo_infantry as sim
import mujoco
import numpy as np

# 轮子走固件速度环的组：没有整车力分配，分配残差、接触残差与求解耗时不适用。
WHEEL_PID = ("P", "PL", "L")  # 不经力分配层的组：没有分配残差
# 滑动、扭转。滚动摩擦保持 MJCF 的值。
SURFACES = {
    "G0": (1.0, 0.02),
    "G1": (0.35, 0.02),
    "G2": (1.0, 0.005),
    "G3": (0.35, 0.005),
    "split": (0.35, 0.02),
}
AXES = {"forward": (0.4, 0.0, 0.0), "side": (0.0, 0.4, 0.0), "spin": (0.0, 0.0, 1.0)}
DEFAULT = [
    "G0",
    "G1",
    "G2",
    "G3",
    "switch",
    "split",
    "brake",
    *AXES,
    "side_G1",
    "side_G2",
    "side_G3",
]
FIELDS = {
    "velocity": 3,
    "command": 3,
    "state": 6,
    "wheel_rate": 4,
    "steer": 4,
    "torque": 8,
    "request": 3,
    "allocated": 3,
    "force": 4,
    "reference": 4,
    "inertia": 4,
    "forward": 4,
    "correction": 4,
    "wheel_eso": 4,
    "steer_eso": 4,
    "target": 4,
    "solver": 2,
    "contact": 3,
    "normal": 4,
    "longitudinal": 4,
    "lateral": 4,
    "friction": 8,
}


@lru_cache(maxsize=1)
def model():
    # 每个工作进程复用网格。新场景重设全部摩擦参数、MjData 与 C++ 子进程。
    return mujoco.MjModel.from_xml_path(str(sim.OUT / "infantry.xml"))


def surface(m, label):
    mu, spin = SURFACES[label]
    m.geom("floor").friction[:2] = (mu, spin)
    for i in sim.MODULES:
        m.geom(f"tire_{i}").friction[:2] = (
            1.0 if label == "split" and i >= 3 else mu,
            spin,
        )


def contacts(demo, tires, floor, angles):
    """末个物理子步的接触力，转到车体系，含接触力矩并移到车架原点。"""
    data = demo.data
    rotation = demo.rotation()
    origin = data.xpos[demo.chassis]
    forces = np.zeros((4, 3))
    friction = np.zeros((4, 2))
    moment = 0.0
    raw = np.empty(6)
    for j, c in enumerate(data.contact):
        if c.geom1 == floor:
            tire, sign = c.geom2, 1
        elif c.geom2 == floor:
            tire, sign = c.geom1, -1
        else:
            continue
        if tire not in tires:
            continue
        i = tires[tire]
        mujoco.mj_contactForce(demo.model, data, j, raw)
        # 接触系三根轴按行存储，力作用于第二个几何体。
        basis = c.frame.reshape(3, 3) @ rotation
        f = sign * (raw[:3] @ basis)
        forces[i] += f
        p = (c.pos - origin) @ rotation
        moment += p[0] * f[1] - p[1] * f[0] + sign * (raw[3:] @ basis[:, 2])
        friction[i] = (c.friction[0], c.friction[2])
    x, y, z = forces.T
    cs, sn = np.cos(angles), np.sin(angles)
    return [
        x.sum(),
        y.sum(),
        moment,
        *z,
        *(x * cs + y * sn),
        *(y * cs - x * sn),
        *friction.flat,
    ]


def run(job):
    path, folder, group, feedback, scene, resume = job
    trace = folder / f"{feedback}-{group}-{scene}.npz"
    if resume and trace.exists():
        with np.load(trace) as saved:
            return summarize(dict(saved), group, feedback, scene)
    axis = scene.split("_")[0]
    ticks = 80000 if scene in ("G0", "G1", "G2", "G3") else 22000
    if axis in AXES:
        ticks = 20000 if scene == "side_G1" else 8000
    if scene == "brake":
        ticks = 6000
    m = model()
    surface(m, scene if scene in SURFACES else scene.partition("_")[2] or "G0")
    tires = {m.geom(f"tire_{i}").id: i - 1 for i in sim.MODULES}
    floor = m.geom("floor").id
    demo = sim.Demo(path, group, feedback, m)
    rows = np.empty((ticks, sum(FIELDS.values())), dtype=np.float32)
    start = None
    try:
        for tick in range(ticks):
            if scene == "switch" and tick in (15000, 19000):
                surface(m, "G3" if tick == 15000 else "G0")
            if scene == "brake" and tick in (2000, 4000):
                surface(m, "G1" if tick == 2000 else "G0")
            req = None
            if axis in AXES:
                req = sim.Request(False, sim.FREE, 0.0, 0.0, *AXES[axis])
            elif scene == "brake":
                req = sim.Request(
                    False, sim.FREE, 0.0, 0.0, 0.4 if tick < 2000 else -0.4
                )
            else:
                phase = demo.t % sim.CYCLE_S
                demo.push = (
                    sim.PUSH_N
                    if any(t <= phase < t + 0.2 for t in sim.PUSHES.values())
                    else 0.0
                )
                if demo.t >= sim.RESET_AT and demo.resets == 0:
                    mujoco.mj_resetData(m, demo.data)
                    mujoco.mj_forward(m, demo.data)
            reply = demo.step(req)
            if start is None and reply.phase == sim.RUN:
                start = tick
            angles = [demo.q(f"steer_{i}") for i in sim.MODULES]
            rows[tick] = [
                *demo.chassis_velocity(),
                *reply.chassis,
                reply.phase,
                reply.reason,
                reply.theta,
                reply.mode,
                reply.fold,
                demo.resets,
                *(demo.v(f"wheel_{i}") for i in sim.MODULES),
                *angles,
                *reply.chassis_torque,
                *reply.diagnostics,
                *contacts(demo, tires, floor, angles),
            ]
            if axis in AXES and start is not None and tick >= start + 2999:
                break
    finally:
        demo.sil.close()
    data = dict(
        zip(
            FIELDS,
            np.split(rows[: tick + 1], np.cumsum(list(FIELDS.values()))[:-1], axis=1),
        )
    )
    # 轮心与舵轴共线。评测用模型几何，纵向滑移不回送控制器。
    vx, vy, wz = data["velocity"].T
    x = np.array([1, -1, -1, 1]) * 0.201
    y = np.array([1, 1, -1, -1]) * 0.201
    data["slip"] = (
        0.055 * data["wheel_rate"]
        - np.cos(data["steer"]) * (vx[:, None] - wz[:, None] * y)
        - np.sin(data["steer"]) * (vy[:, None] + wz[:, None] * x)
    )
    data["power"] = data["wheel_rate"] * data["torque"][:, :4]
    temp = trace.with_suffix(".tmp.npz")
    np.savez(temp, **data)
    temp.replace(trace)
    return summarize(data, group, feedback, scene)


def rms(x):
    return float(np.sqrt(np.mean(np.square(x, dtype=np.float64))))


def summarize(d, group, feedback, scene):
    phase, reason, theta, mode, fold, resets = d["state"].T
    t = np.arange(len(phase))
    run = np.flatnonzero(phase == sim.RUN)
    recovery = np.flatnonzero((resets == 1) & (phase == sim.RUN))
    first = int(run[0]) if run.size else -1
    reset_tick = int(np.argmax(resets)) if resets.any() else 58000
    errors = []
    if not all(np.isfinite(v).all() for v in d.values()):
        errors.append("非有限值")
    if (
        not run.size
        or np.any((phase == sim.DISABLED) & (t != 0) & (t != reset_tick))
        or np.any((phase == sim.RUN) & (reason != 0))
    ):
        errors.append("状态异常")
    if len(t) > 58000 and (
        not recovery.size or phase[reset_tick] != sim.DISABLED or resets[-1] != 1
    ):
        errors.append("复位异常")
    tau = d["torque"]
    if np.any(tau[phase == sim.DISABLED]) or np.any(tau[phase == sim.ALIGN, :4]):
        errors.append("禁止期出力")
    if abs(tau[:, :4]).max() > 2.46001 or abs(tau[:, 4:]).max() > 1.00001:
        errors.append("力矩超限")
    if np.any((mode == sim.SPIN) & (fold != 2) & (phase == sim.RUN)):
        errors.append("小陀螺联锁")
    if np.any(d["solver"][:, 0]):
        errors.append("分配回退")
    if group in ("A0", "B0") and np.any(d["correction"]):
        errors.append("修正未关闭")
    axis = scene.split("_")[0]
    vel = d["velocity"]
    diff = vel - d["command"]
    if axis in AXES:
        diff = vel - AXES[axis]
        if first < 0 or first + 3000 > 8000:
            errors.append("8秒窗口超时")
        if first >= 0 and (
            len(t) < first + 3000
            or not np.allclose(
                vel[-1000:].mean(axis=0), AXES[axis], atol=[0.08, 0.08, 0.2], rtol=0
            )
        ):
            errors.append("单轴跟踪")
    f = d["friction"].reshape(len(t), 4, 2)
    expected = np.empty_like(f)
    expected[:] = SURFACES.get(
        scene, SURFACES.get(scene.partition("_")[2], SURFACES["G0"])
    )
    if scene == "split":
        expected[:, 2:, 0] = 1.0
    if scene == "switch":
        expected[15000:19000] = SURFACES["G3"]
    if scene == "brake":
        expected[2000:4000] = SURFACES["G1"]
    touching = f[:, :, 0] > 0
    if (
        not np.allclose(f[touching], expected[touching])
        or not touching.any(axis=0).all()
    ):
        errors.append("地面不符")
    power = d["power"]
    weight = [1, 1, math.hypot(0.201, 0.201)]
    err = (d["request"] - d["allocated"]) / weight
    # 上拍末舵角近似本拍分配时的轮向。不把修正折算值当作地面接触力。
    angles = np.roll(d["steer"], 1, axis=0)
    angles[0] = 0
    delta = d["correction"] / 0.055
    fx, fy = delta * np.cos(angles), delta * np.sin(angles)
    moment = 0.201 * (fy @ [1, -1, -1, 1] - fx @ [1, 1, -1, -1])
    change = np.column_stack((fx.sum(1), fy.sum(1), moment))
    residual = (d["request"] - d["contact"]) / weight
    averaged = residual[: len(t) // 20 * 20].reshape(-1, 20, 3).mean(axis=1)
    return {
        "group": group,
        "feedback": feedback,
        "scene": scene,
        "status": ",".join(errors) or "通过",
        "first_ms": first,
        "reset_ms": int(recovery[0] - reset_tick) if recovery.size else None,
        "xy_rmse": math.hypot(rms(diff[:, 0]), rms(diff[:, 1])),
        "yaw_rmse": rms(diff[:, 2]),
        "forward": (
            float(
                np.mean(
                    vel[10000:12000, 0] * np.cos(theta[10000:12000])
                    + vel[10000:12000, 1] * np.sin(theta[10000:12000])
                )
            )
            if len(t) > 21000
            else None
        ),
        "spin": float(vel[14000:21000, 2].mean()) if len(t) > 21000 else None,
        "alloc_rmse": (
            rms(np.linalg.norm(err, axis=1)) if group not in WHEEL_PID else None
        ),
        "corrected_rmse": (
            rms(np.linalg.norm(err - change / weight, axis=1))
            if group not in WHEEL_PID
            else None
        ),
        "contact_rmse_20ms": (
            rms(np.linalg.norm(averaged, axis=1)) if group not in WHEEL_PID else None
        ),
        "slip_rms": rms(d["slip"]),
        "wheel_peak": float(abs(tau[:, :4]).max()),
        "saturation_ms": int(np.any(abs(tau[:, :4]) >= 2.459, axis=1).sum()),
        "energy_j": float(np.maximum(power, 0).sum() * 0.001),
        "braking_j": float(-np.minimum(power, 0).sum() * 0.001),
        "correction_rms": rms(d["correction"]),
        "fallback": int(d["solver"][:, 0].sum()),
        "control_us_p99": (
            float(np.percentile(d["solver"][:, 1], 99) / 1000)
            if group not in WHEEL_PID
            else None
        ),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sil")
    parser.add_argument(
        "--out", type=Path, default=sim.ROOT / "build" / "force-results"
    )
    parser.add_argument("--jobs", type=int, default=3)
    parser.add_argument(
        "--resume",
        action="store_true",
        help="校验运行配置，重算已有记录的指标并补跑缺失项",
    )
    parser.add_argument("--scenes", nargs="+", choices=DEFAULT, default=DEFAULT)
    parser.add_argument(
        "--feedback", nargs="+", choices=sim.FEEDBACK, default=sim.FEEDBACK
    )
    parser.add_argument("--groups", nargs="+", choices=sim.GROUPS, default=sim.GROUPS)
    args = parser.parse_args()
    path = sim.find_sil(args.sil).resolve()
    folder = args.out.resolve()
    folder.mkdir(parents=True, exist_ok=True)
    meta = {
        "mujoco": mujoco.__version__,
        "dt": sim.CONTROL_DT,
        "scenes": args.scenes,
        "feedback": list(args.feedback),
        "groups": list(args.groups),
        "sha256": {
            f.name: hashlib.sha256(f.read_bytes()).hexdigest()
            for f in (
                path,
                sim.OUT / "infantry.xml",
                sim.ROOT / "test/host/sil/infantry_chassis_params.hpp",
                sim.ROOT / "test/host/sil/force_control.hpp",
                sim.ROOT / "test/host/sil/force_allocation.hpp",
                sim.HERE / "demo_infantry.py",
            )
        },
    }
    manifest = folder / "run.json"
    if args.resume:
        if (
            not manifest.exists()
            or json.loads(manifest.read_text(encoding="utf-8")) != meta
        ):
            parser.error("缺少运行记录或配置不一致，请使用新目录重跑")
    elif manifest.exists() or any(folder.glob("*.npz")):
        parser.error("输出目录已有试验记录，请更换 --out 或用 --resume 续跑")
    else:
        manifest.write_text(json.dumps(meta, indent=2), encoding="utf-8")
    jobs = [
        (path, folder, g, f, s, args.resume)
        for f in args.feedback
        for s in args.scenes
        for g in args.groups
    ]
    bad = 0
    with ProcessPoolExecutor(max_workers=args.jobs) as pool, (
        folder / "summary.csv"
    ).open("w", newline="", encoding="utf-8") as file:
        for idx, row in enumerate(pool.map(run, jobs)):
            if idx == 0:
                writer = csv.DictWriter(file, fieldnames=row, lineterminator="\n")
                writer.writeheader()
            writer.writerow(row)
            file.flush()
            bad += row["status"] != "通过"
            print(
                idx + 1,
                len(jobs),
                row["feedback"],
                row["scene"],
                row["group"],
                row["status"],
                flush=True,
            )
    return int(bad > 0)


if __name__ == "__main__":
    raise SystemExit(main())

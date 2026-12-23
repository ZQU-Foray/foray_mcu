#!/usr/bin/env python3
"""云台辨识的盲测：把模型的惯量、质心、摩擦改掉，加上延迟、量化与噪声，只用上车那套激励、录制与拟合找回来。

- 物理是 MuJoCo，控制是固件的 C++（test_sentry_sil / test_infantry_sil），激励与录制走固件的 JointExcitation，
  CSV 与上板采集（tool/debug/gimbal_ident_probe.py）相同，拟合用 tool/control/identify_gimbal.py。
- 底盘锁死（相当于车架稳、不通底盘的电）。真值只用来最后对照，拟合时不看。
- 每个关节拟合后把 inertia_scale、friction 写回固件，再走一段没用来拟合的摆动，比较回填前后的跟踪误差。

    python tool/robot_model/ident_gimbal.py --robot sentry            # 需要 mujoco、numpy、scipy
    python tool/robot_model/ident_gimbal.py --robot infantry --seed 3 --out build/ident-sim
"""

from __future__ import annotations

import argparse
import importlib
import os
import re
import sys
from dataclasses import replace
from pathlib import Path

import mujoco
import numpy as np
import realism as real

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "control"))
import gimbal_capture as capture
import identify_gimbal as identify

ROOT_ARMATURE = 1.0e6  # 底盘自由关节上加的惯量：等于架稳
# 没参加拟合的一段，用来看回填的效果
VALIDATION = {
    "big_yaw": capture.Swing("check", -0.6, 1.1, 1),
    "small_yaw": capture.Swing("check", -0.4, 0.6, 2),
    "fold": capture.Swing("check", 0.5, 0.6, 2),
    "pitch": capture.Swing("check", -0.35, 0.6, 2),
}


def fold_table(joints: tuple[str, ...], index: int) -> dict | None:
    """折叠电机的等效惯量随角度变：固件用的惯量表（测试里那份，与 profile 由同一个脚本导出）。"""
    if joints[index] != "fold":
        return None
    header = Path(__file__).resolve().parents[2] / (
        "test/host/unit/kinematics/infantry_gimbal_model.hpp"
    )
    text = header.read_text(encoding="utf-8")
    body = re.search(
        r"INERTIA_MOTOR_RAD\{(.*?)\};.*?INERTIA\{\{(.*?)\}\};", text, re.DOTALL
    )
    assert body is not None
    number = r"-?\d+\.?\d*(?:e-?\d+)?(?=F)"
    angles = [float(x) for x in re.findall(number, body.group(1))]
    values = np.array([float(x) for x in re.findall(number, body.group(2))])
    rows = values.reshape(len(angles), len(joints))
    return {"angle_rad": angles, "inertia": rows[:, index].tolist()}


def joint_inertia(model: mujoco.MjModel, data: mujoco.MjData, name: str) -> float:
    """其余关节锁住时这个关节的等效惯量；折叠电机带着四连杆，按约束求从动关节的速度比。

    折叠电机动的时候 pitch 随折叠反着转（枪管不转，固件的收展与折叠激励都这样），pitch 的力矩由 pitch 电机出：
    折叠电机看到的是 环内速度 · M · 含 pitch 反转的速度，与固件惯量表（export_gimbal.py）的算法相同。
    """
    full = np.zeros((model.nv, model.nv))
    mujoco.mj_fullM(model, data, full)
    dof = model.jnt_dofadr[model.joint(name).id]
    velocity = np.zeros(model.nv)
    velocity[dof] = 1.0
    if name == "fold_motor":
        passive = [
            model.jnt_dofadr[model.joint(j).id] for j in ("fold", "fold_coupler")
        ]
        # 连杆销钉：曲柄端与折叠臂端是同一点，两个刚体在那一点的速度相等
        equality = model.equality("four_bar").id
        pins = model.eq_obj1id[equality], model.eq_obj2id[equality]
        rotation = data.xmat[pins[0]].reshape(3, 3)
        anchor = data.xpos[pins[0]] + rotation @ model.eq_data[equality, :3]
        sides = [np.zeros((3, model.nv)) for _ in pins]
        for side, body in zip(sides, pins):
            mujoco.mj_jac(model, data, side, None, anchor, body)
        jacobian = sides[0] - sides[1]
        solution, *_ = np.linalg.lstsq(
            jacobian[:, passive], -jacobian[:, dof], rcond=None
        )
        velocity[passive] = solution
        moving = velocity.copy()
        pitch = model.jnt_dofadr[model.joint("pitch").id]
        moving[pitch] = -velocity[passive[0]]  # passive[0] 是折叠关节
        return float(velocity @ full @ moving)
    return float(velocity @ full @ velocity)


class Bench:
    """底盘锁死的整车：惯量、质心、摩擦改成真值，其余非理想项取 realism.py 的默认。"""

    def __init__(self, robot: str, sil: str | None, seed: int) -> None:
        demo = importlib.import_module(f"demo_{robot}")
        self.module = demo
        path = demo.find_sil(sil)
        model = mujoco.MjModel.from_xml_path(str(demo.OUT / f"{robot}.xml"))
        self.names = demo.GIMBAL
        self.joints = capture.JOINTS[len(self.names)]
        root = model.jnt_dofadr[model.joint("root").id]
        model.dof_armature[root : root + 6] = ROOT_ARMATURE
        nominal = mujoco.MjData(model)
        mujoco.mj_forward(model, nominal)
        self.nominal = [self.inertia(model, nominal, j) for j in self.names]
        self.perturb(model, np.random.default_rng(seed))
        effects = dict(real.ROBOTS[robot])
        for name, friction in zip(self.names, self.friction):
            effects[name] = replace(effects[name], coulomb=friction)
        self.demo = demo.Demo(path, model=model, realism=real.Realism(effects, seed))
        self.request = demo.Request(
            **({"deploy": False} if robot == "infantry" else {}),
            mode=0,
            aim_yaw=0.0,
            aim_pitch=0.0,
        )
        self.truth = [self.inertia(model, self.demo.data, j) for j in self.names]

    def table(self, index: int) -> dict | None:
        return fold_table(self.joints, index)

    def perturb(self, model: mujoco.MjModel, rng: np.random.Generator) -> None:
        """真值：摩擦 0.05–0.25 N·m，惯量加 5%–35%，枪管质心挪几毫米到十几毫米。"""
        self.friction = []
        for name, inertia in zip(self.names, self.nominal):
            dof = model.jnt_dofadr[model.joint(name).id]
            friction = float(rng.uniform(0.05, 0.25))
            model.dof_armature[dof] += inertia * rng.uniform(0.05, 0.35)
            self.friction.append(friction)
        pitch = model.body("pitch").id
        model.body_ipos[pitch, 0] += rng.uniform(-0.015, 0.015)
        model.body_ipos[pitch, 2] += rng.uniform(-0.010, 0.010)
        mujoco.mj_setConst(model, mujoco.MjData(model))
        self.mass = float(model.body_mass[pitch])
        self.center = (
            float(model.body_ipos[pitch, 0]),
            float(model.body_ipos[pitch, 2]),
        )

    def inertia(self, model: mujoco.MjModel, data: mujoco.MjData, name: str) -> float:
        return joint_inertia(model, data, name)

    def run(self, seconds: float) -> None:
        for _ in range(round(seconds * 1000)):
            self.demo.step(self.request)

    def deploy(self) -> None:
        """步兵：展开并等锁止（固件只在展开锁止后让 pitch 摆）。"""
        self.request.deploy = True
        for _ in range(10000):
            reply = self.demo.step(self.request)
            if reply.fold == self.module.FOLD_DEPLOYED and reply.stage == 0:
                self.run(0.3)  # 锁止要在到位窗口里停够 0.15 s
                return
        raise SystemExit("10 s 内没有展开到位")

    def record(self, index: int, swing: capture.Swing) -> list[list[float]]:
        """走一段摆动，返回录制；没走完就退出并说原因。"""
        ask = self.demo.sil.ask
        ask(f"capture {capture.CAPACITY}")
        ask(
            f"excite 0 {index} {swing.waveform} {swing.amplitude} {swing.period_s} {swing.cycles} "
            f"8 {abs(swing.amplitude) + 0.3}"
        )
        self.run(capture.CAPACITY / 1000 + 0.01)
        result, _, rate, travel = (float(x) for x in ask("excitation").split())
        if result != capture.COMPLETED:
            raise SystemExit(
                f"{self.joints[index]} {swing.name}：{capture.RESULTS[int(result)]}"
                f"（最高 {rate:.2f} rad/s，最远 {travel:.2f} rad）"
            )
        count, words, *values = ask("samples").split()
        if int(words) != capture.words_per_sample(len(self.joints)):
            raise SystemExit("录制的布局与 gimbal_capture.py 不一致")
        rows = np.array(values, dtype=float).reshape(int(count), int(words))
        self.run(0.4)
        return rows.tolist()

    def tracking(self, index: int) -> float:
        """没参加拟合的一段：目标与实测的均方根差，rad。"""
        rows = np.array(self.record(index, VALIDATION[self.joints[index]]))
        count = len(self.joints)
        offset = len(capture.INTEGERS) + len(capture.SCALARS)
        error = rows[:, offset + 2 * count + index] - rows[:, offset + index]
        moving = rows[:, 2] == 2
        return float(np.sqrt(np.mean(error[moving] ** 2)))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--robot", choices=("sentry", "infantry"), default="sentry")
    parser.add_argument("--sil", help="C++ 程序的位置")
    parser.add_argument("--seed", type=int, default=1, help="真值怎么改")
    parser.add_argument("--out", type=Path, default=Path("build/ident-sim"))
    parser.add_argument(
        "--law",
        choices=("pid", "lqr"),
        default="pid",
        help="采集时的控制律；固件默认是 PID，LQR + ESO 要按实测延迟定完带宽再用",
    )
    args = parser.parse_args()
    os.environ["FORAY_SIL_GIMBAL_LAW"] = args.law  # C++ 程序启动时读
    bench = Bench(args.robot, args.sil, args.seed)
    bench.run(0.8)
    failures = 0
    for index, joint in enumerate(bench.joints):
        if args.robot == "infantry" and joint == "pitch":
            bench.deploy()  # pitch 在展开位摆，别的关节在收起位
        meta = {
            "robot": args.robot,
            "joint": joint,
            "model_inertia": bench.nominal[index],
            "link_mass_kg": bench.mass,
        }
        table = bench.table(index)
        if table:
            meta["inertia_table"] = table
        segments = []
        before = bench.tracking(index)
        for swing in capture.PRESETS[joint]:
            path = args.out / f"{args.robot}_{joint}_{swing.name}.csv"
            segment_meta = {**meta, **swing.meta()}
            capture.write_csv(
                path, len(bench.joints), bench.record(index, swing), segment_meta
            )
            columns, _ = capture.read_csv(path)
            segments.append(identify.segment(columns, joint, segment_meta))
        found = identify.identify(segments, joint)
        print(f"== {args.robot} {joint}")
        identify.report(found, joint, meta)
        scale = identify.inertia_scale(found, meta)
        bench.demo.sil.ask(
            f"retune {index} {scale:.4f} {max(found['coulomb'], 0.0):.4f}"
        )
        after = bench.tracking(index)
        inertia, friction = bench.truth[index], bench.friction[index]
        measured = found["inertia"]
        if table:
            # 真值在零位比模型多了一个常数，换到摆动行程的中点再比
            middle = capture.PRESETS[joint][1].amplitude / 2.0  # 快的那段摆动
            model = float(np.interp(middle, table["angle_rad"], table["inertia"]))
            inertia += model - bench.nominal[index]
            measured *= model
        print(f"真值：J {inertia:.5f}、Fc {friction:.4f}")
        print(
            f"回填前后的跟踪误差（没参加拟合的一段）：{before * 1e3:.2f} → {after * 1e3:.2f} mrad"
        )
        checks = [
            (
                abs(measured / inertia - 1.0) < 0.10,
                f"J 误差 {measured / inertia - 1.0:+.1%}（±10%）",
            ),
            (
                abs(found["coulomb"] - friction) < 0.04,
                f"Fc 误差 {found['coulomb'] - friction:+.3f} N·m（±0.04）",
            ),
        ]
        if args.law == "lqr":  # PID 不用这两个参数
            checks.append((after < 1.1 * before, "回填后跟踪不变差"))
        if joint == "pitch":
            weight = bench.mass * identify.GRAVITY
            error = [
                1e3 * (-value / weight - truth)
                for value, truth in zip(found["gravity"], bench.center)
            ]
            checks.append(
                (
                    abs(error[0]) < 3.0 and abs(error[1]) < 6.0,
                    f"质心误差 x {error[0]:+.1f}、z {error[1]:+.1f} mm（±3、±6）",
                )
            )
        for passed, text in checks:
            print(("通过 " if passed else "未过 ") + text)
            failures += not passed
    bench.demo.sil.close()
    print("盲测通过" if failures == 0 else f"盲测有 {failures} 项未过")
    return int(failures != 0)


if __name__ == "__main__":
    sys.exit(main())

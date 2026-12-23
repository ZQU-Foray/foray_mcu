#!/usr/bin/env python3
"""步兵的完整盲测：一台"刚装好、没标定"的车，只用现场工具标定、辨识、回填，最后用遥控器开起来。

藏起来的真值（只在最后对照）：四个云台关节的方向与零点，四个轮、四个舵的电调 ID 装在哪、方向，舵的零位，
云台关节与车轮的惯量和摩擦，枪管质心。固件一侧从占位参数开始，云台板、底盘板各一个进程，经板间链路相连，
遥控是合成的 SBUS 字节。做法同哨兵（blind_sentry.py），步骤同 docs/ai/guide/整车标定与辨识流程.md：
1. 锁着安全门，手摆云台：joint_calibrate.calibrate；摆正舵、转舵、转轮：chassis_calibrate.calibrate
2. "重新烧录"（重启两块板并换参数），复查零位；松开云台给力矩脉冲：gimbal_ident_probe.pulse_verdict
3. 闭环（收起状态），逐关节摆动：identify_gimbal；枪管质心回填。架空给车轮力矩脉冲：identify_joint
4. "重新烧录"，落地，按 drive_infantry.py 的剧本核对推杆方向、展开与小陀螺、断开与重新确认

手摆有误差（零位约 0.3°）。没有覆盖：IMU 的安装方向、OpenOCD 读写、达妙一拖四的真实行为、关节 ID 设错、
舵的辨识（步兵 8 个关节的架空辨识在实车上做过）。

    python tool/robot_model/blind_infantry.py --seed 1
    python tool/robot_model/blind_infantry.py --seed 1 --skip-calibration   # 对照：不标定就开，应当不通过
"""

from __future__ import annotations

import argparse
import math
import re
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path

import blind_sentry as common
import demo_infantry as sim
import drive_infantry as drive
import ident_gimbal
import mujoco
import numpy as np
import realism as real
from board_pair import Faults
from sbus_source import Scripted

import chassis_calibrate  # isort: skip  在 tool/debug，路径由 blind_sentry 加
import chassis_ident_probe as wheel_probe  # isort: skip
import gimbal_capture as capture  # isort: skip
import gimbal_ident_probe as gimbal_probe  # isort: skip
import identify_gimbal  # isort: skip
import identify_joint  # isort: skip
import joint_calibrate  # isort: skip

WHEELS = tuple(f"wheel_{k}" for k in sim.MODULES)
STEERS = tuple(f"steer_{k}" for k in sim.MODULES)
CAPTURE_NAMES = dict(
    zip(sim.GIMBAL, capture.JOINTS[4])
)  # MuJoCo 关节名 → 固件里的关节名
RATIO = {j: drive.Assembly.ratio(j) for j in sim.GIMBAL}
POSITIVE = {"big_yaw": 0.4, "small_yaw": 0.4, "fold_motor": 0.4, "pitch": 0.15}
STEER_NAMES = [f"{p}舵" for p in chassis_calibrate.POSITIONS]
CHASSIS_JOINTS_PER_SAMPLE = 8
PROFILE = (
    Path(__file__).resolve().parents[2]
    / "config/profiles/infantry_gimbal_dm_mc02/params.hpp"
)


def deployed_motor_rad() -> float:
    """profile 里的展开位（折叠电机角）：pitch 的力矩脉冲要在这里做。"""
    found = re.search(
        r"deployed_motor_rad\s*=\s*([-0-9.]+)F", PROFILE.read_text(encoding="utf-8")
    )
    if found is None:
        raise SystemExit(f"{PROFILE} 里找不到 deployed_motor_rad")
    return float(found.group(1))


@dataclass
class Firmware:
    """两块板烧进去的参数。初值是占位。"""

    gimbal: list[tuple[int, float, float]] = field(
        default_factory=lambda: [
            (1, 0.0, 0.0),
            (1, 0.0, 0.0),
            (1, 0.0, 1.34),
            (1, 0.0, -0.65),
        ]
    )  # 方向、零点、行程中点
    wheels: list[tuple[int, int]] = field(
        default_factory=lambda: [(k, 1) for k in range(1, 5)]
    )  # 电调 ID、方向
    steers: list[tuple[int, int, float]] = field(
        default_factory=lambda: [(k, 1, 0.0) for k in range(1, 5)]
    )  # 电调 ID、方向、零位
    barrel: tuple[float, float] | None = None
    calibrated: bool = False  # 云台 profile 的 joints_calibrated
    manual: bool = True  # 整车模式关着

    def setup(self) -> dict[str, tuple[str, ...]]:
        gimbal = [
            "gimbal " + " ".join(f"{d} {z:.6f} {c:.4f}" for d, z, c in self.gimbal)
        ]
        if self.barrel is not None:
            gimbal.append(f"barrel {self.barrel[0]:.6f} {self.barrel[1]:.6f}")
        if self.calibrated:
            gimbal.append("calibrated")
        chassis = [
            "wheel " + " ".join(f"{i} {d}" for i, d in self.wheels),
            "steer " + " ".join(f"{i} {d} {z:.6f}" for i, d, z in self.steers),
        ]
        if self.manual:
            chassis.append("manual")
        return {"gimbal": tuple(gimbal), "chassis": tuple(chassis)}


class Truth:
    """藏起来的那台车。"""

    def __init__(self, seed: int) -> None:
        rng = np.random.default_rng(seed)
        self.model = model = mujoco.MjModel.from_xml_path(str(sim.OUT / "infantry.xml"))
        root = model.jnt_dofadr[model.joint("root").id]
        locked = model.dof_armature[root : root + 6].copy()
        model.dof_armature[root : root + 6] = common.ROOT_ARMATURE  # 等效惯量按架稳算
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        self.nominal = [ident_gimbal.joint_inertia(model, data, j) for j in sim.GIMBAL]
        self.effects = dict(real.ROBOTS["infantry"])
        for joint in (*sim.GIMBAL, *WHEELS):
            dof = model.jnt_dofadr[model.joint(joint).id]
            gimbal = joint in sim.GIMBAL
            model.dof_armature[dof] += ident_gimbal.joint_inertia(
                model, data, joint
            ) * (rng.uniform(0.05, 0.35) if gimbal else rng.uniform(-0.15, 0.35))
            effect = self.effects[joint]
            friction = rng.uniform(0.05, 0.25) if gimbal else rng.uniform(0.08, 0.2)
            self.effects[joint] = replace(effect, coulomb=float(friction))
        pitch = model.body("pitch").id
        model.body_ipos[pitch, 0] += rng.uniform(-0.015, 0.015)
        model.body_ipos[pitch, 2] += rng.uniform(-0.010, 0.010)
        self.mass = float(model.body_mass[pitch])
        self.barrel = float(model.body_ipos[pitch, 0]), float(model.body_ipos[pitch, 2])
        mujoco.mj_setConst(model, mujoco.MjData(model))
        joints = (*sim.GIMBAL, *WHEELS, *STEERS)
        self.assembly = drive.Assembly(
            direction={j: int(rng.choice((-1, 1))) for j in joints},
            zero={
                j: float(rng.uniform(0.0, 2.0 * math.pi))
                for j in (*sim.GIMBAL, *STEERS)
            },
            wheels=tuple(str(w) for w in rng.permutation(WHEELS)),
            steers=tuple(str(s) for s in rng.permutation(STEERS)),
        )
        self.data = mujoco.MjData(model)
        mujoco.mj_forward(model, self.data)
        self.locked = {
            j: ident_gimbal.joint_inertia(model, self.data, j) for j in joints
        }
        model.dof_armature[root : root + 6] = locked
        mujoco.mj_setConst(model, mujoco.MjData(model))

    def inertia(self, joint: str) -> float:
        """底盘架稳时这个关节的等效惯量（折叠电机带着四连杆）。"""
        return self.locked[joint]


class Bench(drive.RemoteDemo):
    """架空的车：底盘钉在半空；手可以把关节摆到某个角度，也可以让它自由。"""

    def __init__(self, sil: Path, truth: Truth, firmware: Firmware, seed: int) -> None:
        self.held: dict[str, float] = {}
        self.panel = common.Panel()
        super().__init__(
            sil,
            "PL",
            real.Realism(truth.effects, seed),
            self.panel,
            Faults(seed=seed),
            real.create("infantry", seed=seed + 1),
            model=truth.model,
            assembly=truth.assembly,
            setup=firmware.setup(),
        )
        self.status_dt = math.inf  # 台架上不看遥控状态
        root = self.model.jnt_dofadr[self.model.joint("root").id]
        self.root = slice(root, root + 6)
        self.root_armature = self.model.dof_armature[self.root].copy()
        self.model.dof_armature[self.root] = common.ROOT_ARMATURE
        self.data.qpos[2] += common.LIFT_M
        self.home = self.data.qpos[:7].copy()

    def step(self, request=None):
        self.data.qpos[:7] = self.home
        self.data.qvel[:6] = 0.0
        for joint, angle in self.held.items():
            # 手是慢慢转的：瞬移会让电机编码器数漏圈
            now = self.data.qpos[self._positions[joint]]
            step = float(
                np.clip(angle - now, -common.HAND_STEP_RAD, common.HAND_STEP_RAD)
            )
            self.data.qpos[self._positions[joint]] = now + step
            self.data.qvel[self._rates[joint]] = step * 1000.0
        return super().step(request)

    # 定时跑、等手摆好、重新烧录、拨运行拨杆：与哨兵相同（这几个不用 super()）
    run = common.Bench.run
    settle = common.Bench.settle
    flash = common.Bench.flash
    arm = common.Bench.arm

    def close(self) -> None:
        self.model.dof_armature[self.root] = self.root_armature
        self.sil.close()


def fold(bench: Bench, deploy: bool) -> None:
    """拨第四个拨杆展开或收起，等折叠到位（展开时再等锁止的 0.15 s）。"""
    bench.panel.deploy = deploy
    goal = drive.DEPLOYED if deploy else drive.STOWED
    for _ in range(10000):
        reply = bench.step()
        if reply.fold == goal and reply.stage == 0:
            bench.run(0.3)
            return
    raise SystemExit("10 s 内没有" + ("展开" if deploy else "收起") + "到位")


class Blind:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.sil = sim.find_sil(args.sil)
        self.rng = np.random.default_rng(args.seed + 1000)  # 手的误差
        self.truth = Truth(args.seed)
        self.firmware = Firmware()
        self.failures: list[str] = []

    def expect(self, passed: bool, text: str) -> None:
        print(("通过 " if passed else "未过 ") + text)
        if not passed:
            self.failures.append(text)

    def by_hand(self, angle: float) -> float:
        return angle + float(self.rng.normal(0.0, common.HAND_RAD))

    # 1. 方向、零点、电调 ID、舵零位
    def calibrate(self, bench: Bench) -> None:
        # 先误拨一次运行拨杆：固件里还没标定，云台不该出力
        bench.arm()
        bench.run(0.5)
        torques = [float(x) for x in bench.sil.gimbal.ask("joints").split()][2::3]
        self.expect(
            max(map(abs, torques)) == 0.0,
            "标定之前放开安全门，云台力矩 " + " ".join(f"{x:+.3f}" for x in torques),
        )
        bench.panel.run = False
        bench.run(0.1)

        zero = {j: 0.0 for j in sim.GIMBAL}
        poses = [{j: self.by_hand(0.0) for j in zero}]
        for joint in sim.GIMBAL:
            poses.append({joint: self.by_hand(POSITIVE[joint])})
            if joint in drive.STOPS:
                poses += [{joint: self.by_hand(x)} for x in drive.STOPS[joint]]
        poses.append({j: self.by_hand(0.0) for j in zero})
        hand = common.Hand(
            bench,
            bench.sil.gimbal,
            [
                joint_calibrate.Mechanics(d, RATIO[j], z)
                for j, (d, z, _) in zip(sim.GIMBAL, self.firmware.gimbal)
            ],
            [joint_calibrate.NAMES[CAPTURE_NAMES[j]] for j in sim.GIMBAL],
            poses,
        )
        with hand.at_the_car():
            results, _ = joint_calibrate.calibrate(hand)
        print(joint_calibrate.format_params(capture.JOINTS[4], results))
        self.firmware.gimbal = [
            (r.direction, r.zero_offset_rad, r.center_rad) for r in results
        ]
        self.firmware.calibrated = True

        # 底盘：舵摆正 → 逐个转舵 → 舵回正、逐个往前转轮
        steer_zero = {s: self.by_hand(0.0) for s in STEERS}
        poses = [{**steer_zero, **{w: 0.3 for w in WHEELS}}, {}]
        poses += [{s: 0.3} for s in STEERS]
        poses.append(dict(steer_zero))
        poses += [{w: 4.3} for w in WHEELS]  # 轮轴正方向就是往前滚
        hand = common.Hand(
            bench,
            bench.sil.chassis,
            [joint_calibrate.Mechanics(d, 1.0, 0.0) for _, d in self.firmware.wheels]
            + [
                joint_calibrate.Mechanics(d, 1.0, z) for _, d, z in self.firmware.steers
            ],
            common.WHEEL_NAMES + STEER_NAMES,
            poses,
        )
        ids = [i for i, _ in self.firmware.wheels] + [
            i for i, _, _ in self.firmware.steers
        ]
        with hand.at_the_car():
            found = chassis_calibrate.calibrate(hand, ids)
        print(chassis_calibrate.format_params(found))
        self.firmware.wheels = [(f.esc_id, f.direction) for f in found["WHEEL"]]
        self.firmware.steers = [
            (f.esc_id, f.direction, f.zero_offset_rad) for f in found["STEER"]
        ]

        assembly = self.truth.assembly
        for joint, r in zip(sim.GIMBAL, results):
            error = math.remainder(
                r.zero_offset_rad - assembly.zero[joint], 2 * math.pi
            )
            self.expect(
                r.direction == assembly.direction[joint] and abs(error) < 0.03,
                f"{joint} 方向 {r.direction:+d}，零点误差 {math.degrees(error):+.2f}°（±1.7°，电机侧）",
            )
        wanted = [(assembly.wheels.index(w) + 1, assembly.direction[w]) for w in WHEELS]
        self.expect(
            self.firmware.wheels == wanted,
            f"车轮的电调 ID 与方向 {self.firmware.wheels}",
        )
        for steer, (esc_id, direction, zero_rad) in zip(STEERS, self.firmware.steers):
            error = math.remainder(zero_rad - assembly.zero[steer], 2 * math.pi)
            self.expect(
                esc_id == assembly.steers.index(steer) + 1
                and direction == assembly.direction[steer]
                and abs(error) < 0.03,
                f"{steer} 电调 ID {esc_id}、方向 {direction:+d}，零位误差 {math.degrees(error):+.2f}°（±1.7°）",
            )

    # 2. 复查零位，核对力矩方向
    def verify(self, bench: Bench) -> None:
        bench.panel.run = False
        bench.held = {j: 0.0 for j in sim.GIMBAL}
        bench.settle()
        bench.flash(self.firmware)
        bench.run(0.3)
        angles = [float(x) for x in bench.sil.gimbal.ask("joints").split()][1::3]
        self.expect(
            max(map(abs, angles)) < 0.03,
            "重新烧录后摆零位，关节角 " + " ".join(f"{x:+.4f}" for x in angles),
        )
        bench.sil.gimbal.ask("excite 1 0 0 0 0 0 0 0")  # limp on
        bench.arm()
        for index, joint in enumerate(sim.GIMBAL):
            name = CAPTURE_NAMES[joint]
            pose = {j: 0.0 for j in sim.GIMBAL}
            if joint == "pitch":
                # pitch 在展开位做（收起时枪管压在承托位上，固件拒绝）：手把折叠扶到展开位，枪管扶平再放开
                pose["fold_motor"] = deployed_motor_rad()
                pose["pitch"] = -1.0
                bench.held = pose
                bench.settle()
                pose["pitch"] = -bench.q("fold")
                bench.held = pose
                bench.settle()
            bench.held = {j: angle for j, angle in pose.items() if j != joint}
            torque, ms = capture.PULSES[name]
            rows = self.excite(
                bench, 1, index, capture.TORQUE_PULSE, torque, ms / 1000, 1, 0.4
            )
            if rows:
                passed, text = gimbal_probe.pulse_verdict(rows, 4, name, torque)
                self.expect(passed, f"{name} {text}")
            if joint == "pitch":
                # 先收折叠、枪管跟着抬，再把 pitch 放回零位：不让枪管朝下扫过车体
                bench.held = {**pose, "fold_motor": 0.0, "pitch": bench.q("pitch")}
                bench.settle()
            bench.held = {j: 0.0 for j in sim.GIMBAL}
            bench.settle()

    def excite(
        self, bench: Bench, limp, joint, waveform, amplitude, period, cycles, travel
    ) -> list[list[float]]:
        """同 gimbal_ident_probe.excite：开录 → 发起 → 等走完 → 读录制。"""
        ask = bench.sil.gimbal.ask
        ask(f"capture {capture.CAPACITY}")
        ask(
            f"excite {limp} {joint} {waveform} {amplitude} {period} {cycles} 8 {travel}"
        )
        bench.run(capture.CAPACITY / 1000 + 0.1)
        result, *_ = ask("excitation").split()
        name = capture.JOINTS[4][joint]
        if int(result) != capture.COMPLETED:
            self.expect(False, f"{name} 的激励：{capture.RESULTS[int(result)]}")
            return []
        count, words, *values = ask("samples").split()
        return np.array(values, dtype=float).reshape(int(count), int(words)).tolist()

    # 3. 辨识
    def identify(self, bench: Bench) -> None:
        bench.sil.gimbal.ask("excite 0 0 0 0 0 0 0 0")  # limp off
        bench.held = {}
        bench.arm()
        bench.run(0.8)
        for index, joint in enumerate(sim.GIMBAL):
            if joint == "pitch":
                fold(bench, True)  # pitch 在展开锁止后摆，别的关节在收起位
            self.identify_gimbal(bench, index, joint)
        fold(bench, False)
        bench.held = {s: 0.0 for s in STEERS}  # 辨识车轮时把舵扶正
        for index, wheel in enumerate(WHEELS):
            self.identify_wheel(bench, index, wheel)

    def identify_gimbal(self, bench: Bench, index: int, joint: str) -> None:
        name = CAPTURE_NAMES[joint]
        meta = {
            "robot": "infantry",
            "joint": name,
            "model_inertia": self.truth.nominal[index],
            "link_mass_kg": self.truth.mass,
        }
        table = ident_gimbal.fold_table(capture.JOINTS[4], index)
        if table:
            meta["inertia_table"] = table
        segments = []
        for swing in capture.PRESETS[name]:
            rows = self.excite(
                bench,
                0,
                index,
                swing.waveform,
                swing.amplitude,
                swing.period_s,
                swing.cycles,
                abs(swing.amplitude) + gimbal_probe.MARGIN_TRAVEL,
            )
            if not rows:
                return
            path = self.args.out / f"{name}_{swing.name}.csv"
            segment_meta = {**meta, **swing.meta()}
            capture.write_csv(path, 4, rows, segment_meta)
            columns, _ = capture.read_csv(path)
            segments.append(identify_gimbal.segment(columns, name, segment_meta))
            bench.run(0.4)
        found = identify_gimbal.identify(segments, name)
        inertia = self.truth.inertia(joint)
        measured = found["inertia"]
        if table:
            # 真值在零位比模型多了一个常数，换到摆动行程的中点再比（同 ident_gimbal.py）
            middle = capture.PRESETS[name][1].amplitude / 2.0  # 快的那段摆动
            model = float(np.interp(middle, table["angle_rad"], table["inertia"]))
            inertia += model - self.truth.nominal[index]
            measured *= model
        friction = self.truth.effects[joint].coulomb
        self.expect(
            not identify_gimbal.oscillating(found)
            and abs(measured / inertia - 1.0) < 0.10
            and abs(found["coulomb"] - friction) < 0.04,
            f"{name} J 误差 {measured / inertia - 1.0:+.1%}（±10%），"
            f"Fc 误差 {found['coulomb'] - friction:+.3f} N·m（±0.04）",
        )
        if name == "pitch":
            weight = self.truth.mass * identify_gimbal.GRAVITY
            x, z = (-value / weight for value in found["gravity"])
            self.firmware.barrel = x, z
            error = [1e3 * (a - b) for a, b in zip((x, z), self.truth.barrel)]
            self.expect(
                abs(error[0]) < 3.0 and abs(error[1]) < 6.0,
                f"枪管质心误差 x {error[0]:+.1f}、z {error[1]:+.1f} mm（±3、±6）",
            )

    def identify_wheel(self, bench: Bench, index: int, wheel: str) -> None:
        """同 chassis_ident_probe：一段里一正一负两个脉冲，采两段。舵不出力。"""
        torque, pulse_ms, _ = common.WHEEL_PULSE
        ask = bench.sil.chassis.ask
        joints = CHASSIS_JOINTS_PER_SAMPLE

        def push(value: float) -> None:
            ask(
                "manual "
                + " ".join(str(value if k == index else 0.0) for k in range(joints))
            )

        paths, verdicts = [], []
        for window in range(2):
            push(0.0)
            bench.run(0.1)
            ask("chassis_capture")
            t = 0
            for start, value in zip(wheel_probe.PULSE_STARTS, (torque, -torque)):
                bench.run((start - t) / 1000)
                push(value)
                bench.run(pulse_ms / 1000)
                push(0.0)
                t = start + pulse_ms
            bench.run((wheel_probe.WINDOW_MS - t) / 1000)
            count, *values = ask("chassis_samples").split()
            table = np.array(values, dtype=float).reshape(int(count), 1 + 4 * joints)
            rows = [
                (int(row[0]), *(float(row[1 + joints * k + index]) for k in range(4)))
                for row in table
            ]
            path = self.args.out / f"{wheel}_w{window}.csv"
            wheel_probe.write_csv(path, rows)
            paths.append(path)
            verdicts.append(wheel_probe.same_sign(rows))
        window = identify_joint.SAVGOL_WINDOW
        found, _ = identify_joint.identify(
            [identify_joint.load(path, window) for path in paths],
            identify_joint.MAX_DELAY_SAMPLES,
            identify_joint.MOVING_SPEED,
            window,
        )
        inertia = self.truth.inertia(wheel)
        # 脉冲激励分不开库仑与黏滞（identify_joint.py 的说明），比两者之和
        effect = self.truth.effects[wheel]
        dof = self.truth.model.jnt_dofadr[self.truth.model.joint(wheel).id]
        viscous = effect.viscous + float(self.truth.model.dof_damping[dof])
        drag = [
            (found["coulomb"] + found["viscous"] * rate)
            / (effect.coulomb + viscous * rate)
            - 1.0
            for rate in (1.0, 2.0)
        ]
        self.expect(
            all(v is True for v in verdicts)
            and abs(found["inertia"] / inertia - 1.0) < 0.15
            and max(map(abs, drag)) < 0.10,
            f"{wheel} 力矩同号，J 误差 {found['inertia'] / inertia - 1.0:+.1%}（±15%），"
            f"1、2 rad/s 的总阻力误差 {drag[0]:+.1%}、{drag[1]:+.1%}（±10%）",
        )

    # 4. 落地，用遥控器开
    def drive(self) -> None:
        self.firmware.manual = False
        source = Scripted(fold=True)
        seed = self.args.seed
        demo = drive.RemoteDemo(
            self.sil,
            "PL",
            real.Realism(self.truth.effects, seed),
            source,
            Faults(seed=seed, cuts=[source.cut]),
            real.create("infantry", seed=seed + 1),
            model=self.truth.model,
            assembly=self.truth.assembly,
            setup=self.firmware.setup(),
        )
        try:
            self.expect(
                drive.check(demo, source.duration, True) == 0,
                "落地后按剧本遥控，全部核对通过",
            )
            values = [float(x) for x in demo.sil.ask("remote").split()]
            _, pitch = demo.pointing()
            error = math.degrees(pitch - values[16])
            self.expect(
                abs(error) < 2.0, f"枪管俯仰的实际与固件所报差 {error:+.2f}°（±2°）"
            )
        finally:
            demo.sil.close()

    def run(self) -> int:
        if not self.args.skip_calibration:
            bench = Bench(self.sil, self.truth, self.firmware, self.args.seed)
            try:
                bench.held = {j: 0.2 for j in sim.GIMBAL}
                bench.settle()
                for title, stage in (
                    ("标定", self.calibrate),
                    ("复查与力矩方向", self.verify),
                    ("辨识", self.identify),
                ):
                    print(f"== {title}")
                    stage(bench)
                    if self.failures:
                        break  # 现场也不能带着错往下走
            finally:
                bench.close()
        if not self.failures:
            print("== 落地遥控")
            self.drive()
        for text in self.failures:
            print("失败：" + text)
        print("完整盲测" + ("没有通过" if self.failures else "通过"))
        return int(bool(self.failures))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--sil", help="test_infantry_sil 的路径")
    parser.add_argument("--seed", type=int, default=1, help="藏一台什么样的车")
    parser.add_argument("--out", type=Path, default=Path("build/blind-infantry"))
    parser.add_argument(
        "--skip-calibration", action="store_true", help="对照：不标定，直接落地开"
    )
    return Blind(parser.parse_args()).run()


if __name__ == "__main__":
    sys.exit(main())

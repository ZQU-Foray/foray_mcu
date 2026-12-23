#!/usr/bin/env python3
"""哨兵的完整盲测：一台"刚装好、没标定"的车，只用现场工具标定、辨识、回填，最后用遥控器开起来。

藏起来的真值（只在最后对照）：三个云台关节的方向与零点，四个轮的电调 ID 装在哪、方向，全部关节的惯量与摩擦，枪管质心。
固件一侧从 profile 的占位参数开始，云台板、底盘板各一个进程，经板间链路相连，遥控是合成的 SBUS 字节。

步骤同 docs/ai/guide/整车标定与辨识流程.md，计算用的就是现场工具的代码：
1. 锁着安全门，手摆云台：joint_calibrate.calibrate；手转车轮：chassis_calibrate.calibrate
2. "重新烧录"（重启两块板并换参数），复查零位；松开云台给力矩脉冲：gimbal_ident_probe.pulse_verdict
3. 闭环，逐关节摆动：identify_gimbal；枪管质心回填。架空给车轮力矩脉冲：identify_joint
4. "重新烧录"，落地，按 drive_sentry.py 的剧本核对推杆方向、小陀螺、断开与重新确认

手摆有误差（零位约 0.3°）。没有覆盖：IMU 的安装方向、OpenOCD 读写、达妙一拖四的真实行为、关节 ID 设错。

    python tool/robot_model/blind_sentry.py --seed 1
    python tool/robot_model/blind_sentry.py --seed 1 --skip-calibration   # 对照：不标定就开，应当不通过
"""

from __future__ import annotations

import argparse
import builtins
import contextlib
import math
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path

import demo_sentry as sim
import drive_sentry as drive
import mujoco
import numpy as np
import realism as real
from board_pair import BoardPair, Faults
from sbus_source import FOURTH, FRAME_S, RUN, SWITCH_DOWN, SWITCH_UP, Replay, Scripted

TOOL = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(TOOL / "debug"), str(TOOL / "control")]
import chassis_calibrate
import chassis_ident_probe as wheel_probe
import gimbal_capture as capture
import gimbal_ident_probe as gimbal_probe
import identify_gimbal
import identify_joint
import joint_calibrate

LIFT_M = 0.15  # 架空的高度
ROOT_ARMATURE = 1.0e6
HAND_STEP_RAD = 0.004  # 每毫秒最多转这么多（4 rad/s）
HAND_RAD = math.radians(0.3)  # 手摆零位的误差（标准差）
WHEEL_PULSE = (1.0, 80, 20.0)  # N·m、ms、转速上限，同流程文档给的命令


def chassis_rows(ask, index: int, joints: int) -> list[tuple]:
    """底盘录制里这个关节的 (time_us, target, position, velocity, output)。"""
    count, *values = ask("chassis_samples").split()
    table = np.array(values, dtype=float).reshape(int(count), 1 + 4 * joints)
    return [
        (int(row[0]), *(float(row[1 + joints * k + index]) for k in range(4)))
        for row in table
    ]


def wheel_steady(bench, index: int, joints: int, out: Path, wheel: str) -> list[Path]:
    """匀速段：转速闭环 ±1、±2 rad/s 各一段，转稳后录一段（同 chassis_ident_probe.py --speed）。"""
    ask = bench.sil.chassis.ask
    paths = []
    for number, speed in enumerate(wheel_probe.STEADY_SPEEDS):
        ask(f"speed {index} {speed}")
        bench.run(wheel_probe.STEADY_SETTLE_MS / 1000)
        ask("chassis_capture")
        bench.run(wheel_probe.WINDOW_MS / 1000)
        path = out / f"{wheel}_s{number}.csv"
        wheel_probe.write_csv(path, chassis_rows(ask, index, joints))
        paths.append(path)
    ask("manual " + " ".join("0.0" for _ in range(joints)))
    bench.run(0.5)
    return paths


WHEEL_NAMES = [f"{p}轮" for p in chassis_calibrate.POSITIONS]


class Panel(Replay):
    """台架上用的遥控器：摇杆回中，只拨运行拨杆（步兵另拨第四个拨杆展开）。"""

    def __init__(self) -> None:
        self.run = False
        self.deploy = False
        self.next = 0.0
        self.count = 0

    def take(self, t: float) -> bytes:
        data = b""
        while self.next <= t:
            switches = {RUN: SWITCH_UP if self.run else SWITCH_DOWN}
            if self.deploy:
                switches[FOURTH] = SWITCH_UP
            data += Scripted.frame(switches, self.count)
            self.count += 1
            self.next += FRAME_S
        return data


@dataclass
class Firmware:
    """两块板烧进去的参数。初值是 profile 的占位。"""

    gimbal: list[tuple[int, float, float]] = field(
        default_factory=lambda: [(1, 0.0, 0.0), (1, 0.0, 0.0), (1, 0.0, -0.3)]
    )  # 方向、零点、行程中点
    wheels: list[tuple[int, int]] = field(
        default_factory=lambda: [(k, 1) for k in range(1, 5)]
    )  # 电调 ID、方向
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
        chassis = ["wheel " + " ".join(f"{i} {d}" for i, d in self.wheels)]
        if self.manual:
            chassis.append("manual")
        return {"gimbal": tuple(gimbal), "chassis": tuple(chassis)}


class Truth:
    """藏起来的那台车。"""

    def __init__(self, seed: int) -> None:
        rng = np.random.default_rng(seed)
        self.model = model = mujoco.MjModel.from_xml_path(str(sim.OUT / "sentry.xml"))
        data = mujoco.MjData(model)
        mujoco.mj_forward(model, data)
        self.nominal = [self.inertia(data, j) for j in sim.GIMBAL]
        self.effects = dict(real.ROBOTS["sentry"])
        for joint in (*sim.GIMBAL, *sim.WHEELS):
            dof = model.jnt_dofadr[model.joint(joint).id]
            gimbal = joint in sim.GIMBAL
            model.dof_armature[dof] += self.inertia(data, joint) * (
                rng.uniform(0.05, 0.35) if gimbal else rng.uniform(-0.15, 0.35)
            )
            effect = self.effects[joint]
            friction = rng.uniform(0.05, 0.25) if gimbal else rng.uniform(0.08, 0.2)
            self.effects[joint] = replace(effect, coulomb=float(friction))
        pitch = model.body("pitch").id
        model.body_ipos[pitch, 0] += rng.uniform(-0.015, 0.015)
        model.body_ipos[pitch, 2] += rng.uniform(-0.010, 0.010)
        self.mass = float(model.body_mass[pitch])
        self.barrel = float(model.body_ipos[pitch, 0]), float(model.body_ipos[pitch, 2])
        mujoco.mj_setConst(model, mujoco.MjData(model))
        joints = (*sim.GIMBAL, *sim.WHEELS)
        self.assembly = drive.Assembly(
            direction={j: int(rng.choice((-1, 1))) for j in joints},
            zero={j: float(rng.uniform(0.0, 2.0 * math.pi)) for j in joints},
            wheels=tuple(str(w) for w in rng.permutation(sim.WHEELS)),
        )
        self.data = mujoco.MjData(model)
        mujoco.mj_forward(model, self.data)

    def inertia(self, data: mujoco.MjData, joint: str) -> float:
        full = np.zeros((self.model.nv, self.model.nv))
        mujoco.mj_fullM(self.model, data, full)
        dof = self.model.jnt_dofadr[self.model.joint(joint).id]
        return float(full[dof, dof])


class Bench(drive.RemoteDemo):
    """架空的车：底盘钉在半空；手可以把关节摆到某个角度，也可以让它自由。"""

    def __init__(self, sil: Path, truth: Truth, firmware: Firmware, seed: int) -> None:
        self.held: dict[str, float] = {}
        self.panel = Panel()
        super().__init__(
            sil,
            "P",
            real.Realism(truth.effects, seed),
            self.panel,
            Faults(seed=seed),
            real.create("sentry", seed=seed + 1),
            model=truth.model,
            assembly=truth.assembly,
            setup=firmware.setup(),
        )
        self.status_dt = math.inf  # 台架上不看遥控状态
        # 底盘锁死：加很大的惯量，每拍再放回原位。只放回的话，拍内是自由落体，测不出重力与反作用
        root = self.model.jnt_dofadr[self.model.joint("root").id]
        self.root = slice(root, root + 6)
        self.root_armature = self.model.dof_armature[self.root].copy()
        self.model.dof_armature[self.root] = ROOT_ARMATURE
        self.data.qpos[2] += LIFT_M
        self.home = self.data.qpos[:7].copy()

    def step(self, request=None):
        self.data.qpos[:7] = self.home
        self.data.qvel[:6] = 0.0
        for joint, angle in self.held.items():
            # 手是慢慢转的：瞬移会让电机编码器数漏圈
            now = self.data.qpos[self._positions[joint]]
            step = float(np.clip(angle - now, -HAND_STEP_RAD, HAND_STEP_RAD))
            self.data.qpos[self._positions[joint]] = now + step
            self.data.qvel[self._rates[joint]] = step * 1000.0
        return super().step(request)

    def run(self, seconds: float) -> None:
        for _ in range(round(seconds * 1000)):
            self.step()

    def close(self) -> None:
        self.model.dof_armature[self.root] = self.root_armature
        self.sil.close()

    def settle(self) -> None:
        """手把关节都摆到位，再停一会儿。"""
        while any(abs(self.q(j) - angle) > 1e-3 for j, angle in self.held.items()):
            self.step()
        self.run(0.1)

    def flash(self, firmware: Firmware) -> None:
        """重新烧录：两块板都重启。"""
        assert isinstance(self.sil, BoardPair)
        self.sil.close()
        self.setup = firmware.setup()
        self.sil = self.start_sil()
        self.realism.reset()

    def arm(self) -> None:
        self.panel.run = False
        self.run(0.4)  # 下档要连续停够 0.3 s，拨上才算
        self.panel.run = True
        self.run(0.4)
        gimbal, chassis = self.sil.boards()
        if not (gimbal.released and chassis.released):
            raise SystemExit("重新拨运行拨杆之后安全门没有放开")


class Hand:
    """代替站在车旁的人：现场工具每次等回车，就把车摆成下一个姿势。同时是工具的读数来源。"""

    def __init__(
        self,
        bench: Bench,
        process,
        mechanics: list[joint_calibrate.Mechanics],
        names: list[str],
        poses: list[dict[str, float]],
    ) -> None:
        self.bench, self.process = bench, process
        self.mechanics, self.names = mechanics, names
        self.count = len(names)
        self.poses = iter(poses)

    def read(self):
        rows = []
        for _ in range(joint_calibrate.SAMPLES):
            self.bench.run(joint_calibrate.INTERVAL_MS / 1000)
            values = [float(x) for x in self.process.ask("joints").split()]
            rows.append([values[k : k + 3] for k in range(0, len(values), 3)])
        means = joint_calibrate.average(
            [all(row[k][0] == 1 for row in rows) for k in range(self.count)],
            [[item[1] for item in row] for row in rows],
            [[item[2] for item in row] for row in rows],
            self.mechanics,
            self.names,
            "标定时关节在出力",
        )
        return means, self.mechanics

    @contextlib.contextmanager
    def at_the_car(self):
        def press_enter(prompt: str = "") -> str:
            print(prompt.strip().splitlines()[0])
            self.bench.held.update(next(self.poses))
            self.bench.settle()
            return ""

        original, builtins.input = builtins.input, press_enter
        try:
            yield self
        finally:
            builtins.input = original
        if next(self.poses, None) is not None:
            raise SystemExit("现场工具的步骤与盲测的剧本对不上")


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
        return angle + float(self.rng.normal(0.0, HAND_RAD))

    # 1. 方向、零点、电调 ID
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
            poses.append({joint: self.by_hand(0.4 if joint != "pitch" else 0.15)})
            if joint in drive.STOPS:
                poses += [{joint: self.by_hand(x)} for x in drive.STOPS[joint]]
        poses.append({j: self.by_hand(0.0) for j in zero})
        hand = Hand(
            bench,
            bench.sil.gimbal,
            [joint_calibrate.Mechanics(d, 1.0, z) for d, z, _ in self.firmware.gimbal],
            [joint_calibrate.NAMES[j] for j in sim.GIMBAL],
            poses,
        )
        with hand.at_the_car():
            results, _ = joint_calibrate.calibrate(hand)
        print(joint_calibrate.format_params(sim.GIMBAL, results))
        self.firmware.gimbal = [
            (r.direction, r.zero_offset_rad, r.center_rad) for r in results
        ]
        self.firmware.calibrated = True

        poses = [{w: 0.3 for w in sim.WHEELS}] + [{w: 4.3} for w in sim.WHEELS]
        # 站在车外看顺时针 = 轮子正转（模型里轮轴的正方向）
        hand = Hand(
            bench,
            bench.sil.chassis,
            [joint_calibrate.Mechanics(d, 1.0, 0.0) for _, d in self.firmware.wheels],
            WHEEL_NAMES,
            poses,
        )
        with hand.at_the_car():
            found = chassis_calibrate.calibrate(
                hand, [i for i, _ in self.firmware.wheels]
            )
        print(chassis_calibrate.format_params(found))
        self.firmware.wheels = [(f.esc_id, f.direction) for f in found["WHEEL"]]

        assembly = self.truth.assembly
        for joint, r in zip(sim.GIMBAL, results):
            error = math.remainder(
                r.zero_offset_rad - assembly.zero[joint], 2 * math.pi
            )
            self.expect(
                r.direction == assembly.direction[joint] and abs(error) < 0.03,
                f"{joint} 方向 {r.direction:+d}，零点误差 {math.degrees(error):+.2f}°（±1.7°）",
            )
        wanted = [
            (assembly.wheels.index(w) + 1, assembly.direction[w]) for w in sim.WHEELS
        ]
        self.expect(
            self.firmware.wheels == wanted,
            f"车轮的电调 ID 与方向 {self.firmware.wheels}",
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
            bench.held = {j: 0.0 for j in sim.GIMBAL if j != joint}
            torque, ms = capture.PULSES[joint]
            rows = self.excite(
                bench, 1, index, capture.TORQUE_PULSE, torque, ms / 1000, 1, 0.4
            )
            if rows:
                passed, text = gimbal_probe.pulse_verdict(rows, 3, joint, torque)
                self.expect(passed, f"{joint} {text}")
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
        name = capture.JOINTS[3][joint]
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
            self.identify_gimbal(bench, index, joint)
        bench.held = {}
        for index, wheel in enumerate(sim.WHEELS):
            self.identify_wheel(bench, index, wheel)

    def identify_gimbal(self, bench: Bench, index: int, joint: str) -> None:
        meta = {
            "joint": joint,
            "model_inertia": self.truth.nominal[index],
            "link_mass_kg": self.truth.mass,
        }
        segments = []
        for swing in capture.PRESETS[joint]:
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
            path = self.args.out / f"{joint}_{swing.name}.csv"
            segment_meta = {**meta, **swing.meta()}
            capture.write_csv(path, 3, rows, segment_meta)
            columns, _ = capture.read_csv(path)
            segments.append(identify_gimbal.segment(columns, joint, segment_meta))
        found = identify_gimbal.identify(segments, joint)
        inertia = self.truth.inertia(self.truth.data, joint)
        friction = self.truth.effects[joint].coulomb
        self.expect(
            not identify_gimbal.oscillating(found)
            and abs(found["inertia"] / inertia - 1.0) < 0.10
            and abs(found["coulomb"] - friction) < 0.04,
            f"{joint} J 误差 {found['inertia'] / inertia - 1.0:+.1%}（±10%），"
            f"Fc 误差 {found['coulomb'] - friction:+.3f} N·m（±0.04）",
        )
        if joint == "pitch":
            weight = self.truth.mass * identify_gimbal.GRAVITY
            x, z = (-value / weight for value in found["gravity"])
            self.firmware.barrel = x, z
            error = [1e3 * (a - b) for a, b in zip((x, z), self.truth.barrel)]
            self.expect(
                abs(error[0]) < 3.0 and abs(error[1]) < 6.0,
                f"枪管质心误差 x {error[0]:+.1f}、z {error[1]:+.1f} mm（±3、±6）",
            )

    def identify_wheel(self, bench: Bench, index: int, wheel: str) -> None:
        """同 chassis_ident_probe：一段里一正一负两个脉冲，采两段。"""
        torque, pulse_ms, _ = WHEEL_PULSE
        ask = bench.sil.chassis.ask

        def push(value: float) -> None:
            ask(
                "manual "
                + " ".join(str(value if k == index else 0.0) for k in range(4))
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
            rows = chassis_rows(ask, index, 4)
            path = self.args.out / f"{wheel}_w{window}.csv"
            wheel_probe.write_csv(path, rows)
            paths.append(path)
            verdicts.append(wheel_probe.same_sign(rows))
        steady = wheel_steady(bench, index, 4, self.args.out, wheel)
        window = identify_joint.SAVGOL_WINDOW
        friction = identify_joint.fit_steady(
            [identify_joint.load(path, window) for path in steady], window
        )
        found, _ = identify_joint.identify(
            [identify_joint.load(path, window) for path in paths],
            identify_joint.MAX_DELAY_SAMPLES,
            identify_joint.MOVING_SPEED,
            window,
            friction,
        )
        inertia = self.truth.inertia(self.truth.data, wheel)
        # 摩擦取自匀速段；比 1、2 rad/s 的总阻力（库仑与黏滞之和）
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
        source = Scripted()
        seed = self.args.seed
        demo = drive.RemoteDemo(
            self.sil,
            "P",
            real.Realism(self.truth.effects, seed),
            source,
            Faults(seed=seed, cuts=[source.cut]),
            real.create("sentry", seed=seed + 1),
            model=self.truth.model,
            assembly=self.truth.assembly,
            setup=self.firmware.setup(),
        )
        try:
            self.expect(
                drive.check(demo, source.duration) == 0,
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
    parser.add_argument("--sil", help="test_sentry_sil 的路径")
    parser.add_argument("--seed", type=int, default=1, help="藏一台什么样的车")
    parser.add_argument("--out", type=Path, default=Path("build/blind-sentry"))
    parser.add_argument(
        "--skip-calibration", action="store_true", help="对照：不标定，直接落地开"
    )
    return Blind(parser.parse_args()).run()


if __name__ == "__main__":
    sys.exit(main())

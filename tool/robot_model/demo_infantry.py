#!/usr/bin/env python3
"""步兵整车模型的软件在环演示：MuJoCo 算物理，上车用的 C++ 逻辑算控制。

Python 这边只做两件事：
- 当"操作手"：按剧本给请求（展开/收起、底盘模式、世界系瞄准方向、云台系平移速度）；
- 当"底层"：把 MuJoCo 的测量交给 C++，把 C++ 回的关节力矩写进执行器。

每 1 ms 运行固件的 FoldGimbal、SwerveChassis 和两路 DjiMotor。底盘指令每 2 ms 更新。
MuJoCo 提供大 yaw 刚体的姿态与角速度、十二个关节的角度与角速度，接收关节侧力矩。

剧本一个循环 40 s：
   0–4  s  收起：收纳航向保持，小 yaw 在零位、pitch 在承托位，只有大 yaw 跟瞄准角速度积出的朝向，
           底盘跟随过来；2 s 起请求小陀螺（应被拒绝）
   4–8  s  请求展开：等底盘停转、大 yaw 回到零位，枪管保持水平（pitch 随折叠反着转），折叠抬到锁止位
   8–12 s  展开、跟随；瞄准突然左转 1.5 rad，大 yaw 被窗口钳住等底盘；云台系向前平移
  12–22 s  小陀螺；瞄准固定在世界系，边转边平移
  22–26 s  退出小陀螺：跟随窗口从当前夹角起收紧
  26–32 s  请求收起（底盘停转、大 yaw 回到零位后才动折叠）；收起后再请求小陀螺（应被拒绝）
  32–40 s  收起、航向保持，瞄准角速度慢摆（俯仰请求同样被忽略）

用法（先编出 C++ 程序 test_infantry_sil，见 README）：
    python tool/robot_model/demo_infantry.py            # 打开窗口（关掉窗口结束）
    python tool/robot_model/demo_infantry.py --check    # 不开窗口，跑两个循环，检查行为并打印误差
    python tool/robot_model/demo_infantry.py --sil 路径  # 指定 C++ 程序的位置
"""

from __future__ import annotations

import argparse
import math
import os
import subprocess
import sys
import tempfile
import time
from dataclasses import dataclass
from pathlib import Path

import mujoco
import numpy as np
import realism as real

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
OUT = HERE / "infantry"
CYCLE_S = 40.0
CONTROL_DT = 0.001
MODULES = (1, 2, 3, 4)
GIMBAL = ("big_yaw", "small_yaw", "fold_motor", "pitch")
ACTUATOR = {
    "big_yaw": "big_yaw",
    "small_yaw": "small_yaw",
    "fold_motor": "fold",
    "pitch": "pitch",
}
CHASSIS_JOINTS = tuple(f"{kind}_{i}" for kind in ("wheel", "steer") for i in MODULES)
DISABLED, ALIGN, RUN = 0, 1, 2
CHASSIS_PHASES = ("失能", "对位", "运行", "手动")

FOLLOW, SPIN, FREE = 1, 2, 3
FOLD_NAMES = ("收起", "展开中", "展开", "收起中")
FOLD_DEPLOYED = 2  # FoldPosture::Fold::DEPLOYED
MODE_NAMES = {0: "失能", FOLLOW: "跟随", SPIN: "小陀螺", FREE: "不跟随"}
SPIN_RATE = 2.0  # 底盘 profile 的自转上限就是 2 rad/s
STOWED_RATE = 1.2  # 收起时瞄准角速度的幅值，rad/s（云台侧限 1.5 rad/s、3 rad/s²）
STOWED_WINDOW = 0.6  # 收纳窗口：收起时大 yaw 相对底盘的上限，rad（profile 的 stowed_yaw_window_rad）
STOWED_SMALL_LIMIT = 0.02  # 收起时小 yaw 离零位最多多少，rad
# 刚度检查：在 pitch 头的质心上向下推 10 N、0.2 s，看枪管被压低多少（剧本里两段都在稳态瞄准）
PUSH_N = 10.0
PUSHES = {"收起": 35.0, "展开": 10.5}
ENABLE_GRACE_TICKS = (
    20  # 上电或复位后云台使能（DISABLED → ENABLING → RUNNING）允许的拍数，与实车一样
)
RESET_AT = 58.0  # 第二个循环的小陀螺中途模拟点一次窗口的 Reset（大 yaw 已累计好几圈）


def wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def smooth(x: float) -> float:
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


@dataclass
class Request:
    deploy: bool
    mode: int
    aim_yaw: float
    aim_pitch: float
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    aim_yaw_rate: float = 0.0  # 收起时云台只跟角速度（收纳航向保持不接绝对目标）


def script(t: float) -> Request:
    """操作手的剧本：世界系瞄准、云台系平移。"""
    phase = t % CYCLE_S
    nod = 0.12 * math.sin(2 * math.pi * phase / 3.0)
    if phase < 4.0:
        rate = STOWED_RATE * math.sin(2 * math.pi * phase / 4.0)
        return Request(
            False, SPIN if phase >= 2.0 else FOLLOW, 0.0, nod, aim_yaw_rate=rate
        )
    if phase < 8.0:
        return Request(True, FOLLOW, 0.0, 0.0)
    if phase < 12.0:
        yaw = 1.5 * smooth((phase - 8.5) / 0.3)
        return Request(True, FOLLOW, yaw, nod, vx=0.4 * smooth(phase - 9.0))
    if phase < 22.0:
        ramp = smooth((phase - 12.0) / 0.5) * smooth((22.0 - phase) / 0.5)
        angle = 2 * math.pi * (phase - 12.0) / 10.0
        return Request(
            True,
            SPIN,
            1.5,
            nod,
            vx=0.4 * ramp * math.cos(angle),
            vy=0.4 * ramp * math.sin(angle),
            wz=SPIN_RATE,
        )
    if phase < 26.0:
        return Request(True, FOLLOW, 1.5, 0.0)
    if phase < 32.0:
        return Request(False, SPIN if phase >= 30.0 else FOLLOW, 1.5, 0.0)
    rate = 0.5 * STOWED_RATE * math.sin(2 * math.pi * (phase - 32.0) / 8.0)
    return Request(False, FOLLOW, 1.5, nod, aim_yaw_rate=rate)


def find_sil(explicit: str | None) -> Path:
    candidates = []
    if explicit:
        candidates.append(Path(explicit))
    if os.environ.get("FORAY_SIL"):
        candidates.append(Path(os.environ["FORAY_SIL"]))
    for build in (
        Path(tempfile.gettempdir()) / "foray_host_tests",
        ROOT / "build" / "host-tests",
        ROOT / "build" / "infantry-sil",
    ):
        candidates += [
            build / "test" / "host" / name
            for name in ("test_infantry_sil.exe", "test_infantry_sil")
        ]
    for path in candidates:
        if path.is_file():
            return path
    raise SystemExit(
        "找不到 test_infantry_sil：先按 README 编出来，或用 --sil / 环境变量 FORAY_SIL 指定"
    )


GROUPS = ("P", "PL", "L", "A0", "A1", "B0", "B1")
FEEDBACK = ("truth", "sensors")


class Sil:
    """C++ 程序：一行请求，一行回答。"""

    def __init__(self, path: Path, group: str, feedback: str) -> None:
        self.process = subprocess.Popen(
            [str(path)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            encoding="utf-8",
            bufsize=1,
        )
        reply = self.ask(f"init {group} {feedback}")
        if reply != "ok 44":
            self.close()
            raise SystemExit(f"SIL 协议不匹配，请重新编译 test_infantry_sil：{reply}")

    def ask(self, line: str) -> str:
        assert self.process.stdin is not None and self.process.stdout is not None
        self.process.stdin.write(line + "\n")
        self.process.stdin.flush()
        reply = self.process.stdout.readline().strip()
        if not reply or reply.startswith("error"):
            raise SystemExit(f"C++ 回答出错：{reply!r}")
        return reply

    def close(self) -> None:
        if self.process.poll() is None:
            assert self.process.stdin is not None
            self.process.stdin.write("quit\n")
            self.process.stdin.flush()
            self.process.wait(timeout=5)


@dataclass
class Reply:
    valid: bool
    fold: int
    stage: int
    mode: int
    aiming: bool
    theta: float
    bound: float
    fold_rad: float
    torque: list[float]
    target: list[float]
    chassis: tuple[float, float, float]
    phase: int
    reason: int
    chassis_torque: list[float]  # 四轮、四舵，各按 1–4 排列，N·m

    diagnostics: list[float]

    @staticmethod
    def parse(line: str) -> Reply:
        v = line.split()
        f = [float(x) for x in v[5:]]
        if len(v) != 69 or not all(map(math.isfinite, f)):
            raise ValueError(f"SIL 输出异常：{line}")
        return Reply(
            valid=v[0] == "1",
            fold=int(v[1]),
            stage=int(v[2]),
            mode=int(v[3]),
            aiming=v[4] == "1",
            theta=f[0],
            bound=f[1],
            fold_rad=f[2],
            torque=f[3:7],
            target=f[7:11],
            chassis=(f[11], f[12], f[13]),
            phase=int(v[19]),
            reason=int(v[20]),
            chassis_torque=f[16:24],
            diagnostics=f[24:],
        )


class Demo:
    def __init__(
        self,
        sil_path: Path,
        group="P",
        feedback="truth",
        model=None,
        realism: real.Realism | None = None,
    ) -> None:
        self.model = (
            model
            if model is not None
            else mujoco.MjModel.from_xml_path(str(OUT / "infantry.xml"))
        )
        self.data = mujoco.MjData(self.model)
        self.sil_path, self.group = sil_path, group
        self.feedback = feedback
        self.sil = self.start_sil()
        self._positions = {
            j: self.model.jnt_qposadr[self.model.joint(j).id]
            for j in (*GIMBAL, *CHASSIS_JOINTS, "fold")
        }
        self._rates = {
            j: self.model.jnt_dofadr[self.model.joint(j).id] for j in self._positions
        }
        self._actuators = {self.model.actuator(i).name: i for i in range(self.model.nu)}
        self.chassis = self.model.body("chassis").id
        self.big_yaw = self.model.body("big_yaw").id  # 板载 IMU 与它固连
        self.substeps = max(1, round(CONTROL_DT / self.model.opt.timestep))
        self.yaw_unwrapped = 0.0
        self.last_yaw = 0.0
        self.t = 0.0
        self.last_sim_time = 0.0
        self.resets = 0
        self.request = script(0.0)
        self.reply: Reply | None = None
        self.pitch_head = self.model.body("pitch").id
        self.push = 0.0  # 向下推 pitch 头的力，N
        self.realism = realism
        if realism is not None:
            realism.attach(self.model)
        mujoco.mj_forward(self.model, self.data)

    def start_sil(self):
        return Sil(self.sil_path, self.group, self.feedback)

    # ------------------------------------------------------------------ 读写
    def q(self, joint: str) -> float:
        return float(self.data.qpos[self._positions[joint]])

    def v(self, joint: str) -> float:
        return float(self.data.qvel[self._rates[joint]])

    def actuate(self, actuator: str, torque: float) -> None:
        index = self._actuators[actuator]
        low, high = self.model.actuator_ctrlrange[index]
        self.data.ctrl[index] = min(max(torque, low), high)

    def rotation(self) -> np.ndarray:
        return self.data.xmat[self.chassis].reshape(3, 3)  # 车体系 → 世界系

    def chassis_yaw(self) -> float:
        w, x, y, z = self.data.xquat[self.chassis]
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        self.yaw_unwrapped += wrap(yaw - self.last_yaw)
        self.last_yaw = yaw
        return self.yaw_unwrapped

    def chassis_velocity(self) -> np.ndarray:
        """物理模型车体系的 vx、vy、wz，用于独立核对运动。"""
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(
            self.model, self.data, mujoco.mjtObj.mjOBJ_XBODY, self.chassis, velocity, 1
        )
        return velocity[[3, 4, 2]]

    def imu(self) -> tuple[np.ndarray, np.ndarray]:
        """板载 IMU（与大 yaw 固连）：大 yaw 系 → 世界系的四元数 wxyz，大 yaw 系的角速度。"""
        # mjOBJ_XBODY 是刚体系（与 xquat 同一个系）；mjOBJ_BODY 是惯性主轴系，轴向不同
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(
            self.model, self.data, mujoco.mjtObj.mjOBJ_XBODY, self.big_yaw, velocity, 1
        )
        return self.data.xquat[self.big_yaw].copy(), velocity[:3].copy()

    # 控制看到的测量与实际生效的力矩；不加非理想项时就是真值
    def sense(self, joints) -> list[float]:
        """各关节的角度，接着是各关节的角速度。"""
        angles, rates = [self.q(j) for j in joints], [self.v(j) for j in joints]
        if self.realism is not None:
            angles = [self.realism.position(j, x) for j, x in zip(joints, angles)]
            rates = [self.realism.velocity(j, x) for j, x in zip(joints, rates)]
        return angles + rates

    def drive(self, joint: str, actuator: str, torque: float) -> None:
        if self.realism is not None:
            torque = self.realism.torque(joint, torque)
        self.actuate(actuator, torque)

    # ------------------------------------------------------------------ 一拍
    def control(self, request: Request) -> Reply:
        r = self.request = request
        self.chassis_yaw()  # 只为 pointing() 记连续的底盘 yaw；C++ 自己由 IMU 与大 yaw 关节角算
        attitude, gyro = self.imu()
        if self.realism is not None:
            attitude, gyro = self.realism.imu(attitude, gyro)
        vx, vy, wz = self.chassis_velocity()
        yaw = self.last_yaw
        if self.feedback == "sensors":
            # 只传递模拟陀螺的 z 轴（±2000 °/s，16 位）。车速由 C++ 里程计提供。
            vx = vy = yaw = 0.0
            if self.realism is not None:
                wz = float(self.realism.gyro(wz))
            lsb = math.radians(2000) / 32768
            wz = max(-32768, min(32767, round(wz / lsb))) * lsb
        values = [
            1.0 if r.deploy else 0.0,
            float(r.mode),
            r.aim_yaw,
            r.aim_pitch,
            r.aim_yaw_rate,
            0.0,
            r.vx,
            r.vy,
            r.wz,
            *attitude,
            *gyro,
            *self.sense(GIMBAL),
            *self.sense(CHASSIS_JOINTS),
            vx,
            vy,
            wz,
            yaw,
        ]
        reply = Reply.parse(
            self.sil.ask("step " + " ".join(f"{x:.9g}" for x in values))
        )
        self.reply = reply
        for joint, torque in zip(GIMBAL, reply.torque):
            self.drive(joint, ACTUATOR[joint], torque if reply.valid else 0.0)
        for joint, torque in zip(CHASSIS_JOINTS, reply.chassis_torque):
            self.drive(joint, joint, torque)
        return reply

    def step(self, request: Request | None = None) -> Reply:
        if self.data.time < self.last_sim_time - 1e-9:
            # 窗口里点了 Reset：物理状态回到初始，C++ 这边也要像实车重新使能一样复位，
            # 否则大 yaw 的目标曲线还停在复位前累计的圈数上
            self.sil.ask("reset")
            self.yaw_unwrapped = self.last_yaw = 0.0
            if self.realism is not None:
                self.realism.reset()
            self.resets += 1
        reply = self.control(request if request is not None else script(self.t))
        self.data.xfrc_applied[self.pitch_head, :] = 0.0
        self.data.xfrc_applied[self.pitch_head, 2] = -self.push
        if self.realism is not None:
            self.realism.apply(self.data)
        for _ in range(self.substeps):
            mujoco.mj_step(self.model, self.data)
        self.last_sim_time = self.data.time
        self.t += CONTROL_DT
        return reply

    def pointing(self) -> tuple[float, float]:
        """枪管的世界系 yaw（连续，由关节角算）与世界系俯仰（低头为正）。

        关节角全为 0 时 pitch 刚体系与底盘系同向、枪管沿 x，所以枪管方向是 pitch 刚体系的 x 轴。
        """
        yaw = self.yaw_unwrapped + self.q("big_yaw") + self.q("small_yaw")
        barrel = self.data.xmat[self.pitch_head].reshape(3, 3)[:, 0]
        return yaw, -math.asin(float(np.clip(barrel[2], -1.0, 1.0)))


# ---------------------------------------------------------------------- 检查
def check_chassis(
    sil_path: Path, group: str, feedback: str, ideal: bool, seed: int
) -> list[str]:
    """从静止分别施加三个单轴指令。等待对位，取进入 RUN 后第 3 秒的均值。"""
    failures = []
    for name, target in (
        ("直行", (0.4, 0.0, 0.0)),
        ("横移", (0.0, 0.4, 0.0)),
        ("自转", (0.0, 0.0, 1.0)),
    ):
        demo = Demo(
            sil_path, group, feedback, realism=real.create("infantry", ideal, seed)
        )
        request = Request(False, FREE, 0.0, 0.0, *target)
        samples = []
        run_at = None
        try:
            for tick in range(8000):
                reply = demo.step(request)
                if reply.phase == ALIGN and any(reply.chassis_torque[:4]):
                    failures.append(f"{name}对位中车轮出力")
                    break
                if reply.phase != RUN:
                    if run_at is not None or (tick and reply.phase != ALIGN):
                        failures.append(f"{name}异常停机，原因 {reply.reason}")
                        break
                    continue
                if run_at is None:
                    run_at = tick
                if tick - run_at >= 2000:
                    samples.append(demo.chassis_velocity())
                    if len(samples) == 1000:
                        break
        finally:
            demo.sil.close()
        if len(samples) != 1000:
            failures.append(f"{name}未在 8 s 内完成对位和运行")
            continue
        mean = np.mean(samples, axis=0)
        print(
            f"{name}：第 {run_at} ms 进入 RUN，车体系均值 vx、vy、wz = {np.round(mean, 3)}"
        )
        if not np.allclose(mean, target, atol=[0.08, 0.08, 0.2], rtol=0):
            failures.append(f"{name}速度或方向异常")
    return failures


def check(sil_path: Path, group: str, feedback: str, ideal: bool, seed: int) -> int:
    failures = check_chassis(sil_path, group, feedback, ideal, seed)
    demo = Demo(sil_path, group, feedback, realism=real.create("infantry", ideal, seed))
    spin_while_not_deployed = 0
    theta_excess = 0.0
    target_excess = 0.0
    target_excess_at = 0.0
    window = None
    worst_aim = {"收起": [0.0, 0.0], "展开": [0.0, 0.0]}
    fold_rest = {"收起": 0.0, "展开": 0.0}
    transitions: list[tuple[float, str]] = []
    last_fold = None
    worst_ratchet_growth = 0.0
    last_bound = None
    pushed = {name: 0.0 for name in PUSHES}
    transition_tilt = 0.0  # 折叠过渡中枪管俯仰偏离水平最多多少
    reset_done = False
    after_reset = 0.0  # 复位后 3 s 内大 yaw 的最大角速度
    not_running = 0  # 连续几拍云台没在出力
    enable_ticks = 0  # 最长的一段使能等待，拍
    recovered = False
    align_ticks = 0
    peak = np.zeros(8)
    spin_rates = []
    forward_speeds = []
    spin_aim = []  # 小陀螺稳态时枪管指向误差（yaw、俯仰）
    stowed_extent = [0.0, 0.0]  # 收纳航向保持时 |θ|、|小 yaw| 最多多少
    hold_ticks = 0  # 收纳航向保持（收起、空闲）的拍数
    hold_reference = (
        None  # 枪管该朝的世界系 yaw：进入保持时取实测，之后按请求的角速度积分
    )
    hold_errors = []  # 收纳航向保持时枪管世界系 yaw 与 hold_reference 之差
    stowed_turn = 0.0  # 收纳航向保持时底盘转过的角度
    transition_turn = 0.0  # 折叠电机在动时底盘实测角速度最大多少
    started = time.perf_counter()
    try:
        while demo.t < 2 * CYCLE_S:
            phase = demo.t % CYCLE_S
            pushing = next(
                (n for n, at in PUSHES.items() if at <= phase < at + 0.2), None
            )
            demo.push = PUSH_N if pushing else 0.0
            if not reset_done and demo.t >= RESET_AT:
                mujoco.mj_resetData(demo.model, demo.data)
                mujoco.mj_forward(demo.model, demo.data)
                reset_done = True
            resets = demo.resets
            reply = demo.step()
            if demo.resets != resets:
                if reply.phase != DISABLED or any(reply.chassis_torque):
                    failures.append("复位时底盘没有撤销全部力矩")
            elif reply.phase == ALIGN and reset_done and not recovered:
                align_ticks += 1
                if any(reply.chassis_torque[:4]) or reply.reason:
                    failures.append("复位对位时车轮出力或底盘异常")
                    break
            elif demo.t > 0.002 and (reply.phase != RUN or reply.reason):
                failures.append(
                    f"t = {demo.t:.3f} s：底盘退出 RUN，阶段 {reply.phase}，原因 {reply.reason}"
                )
                break
            elif reset_done and reply.phase == RUN:
                recovered = True
            peak = np.maximum(peak, np.abs(reply.chassis_torque))
            # 用物理模型车体系速度核对实际运动，避开加速与复位。
            if 10 < demo.t < 12 or 14 < demo.t < 21:
                vx, vy, wz = demo.chassis_velocity()
                if demo.t < 12:
                    forward_speeds.append(
                        vx * math.cos(reply.theta) + vy * math.sin(reply.theta)
                    )
                else:
                    spin_rates.append(wz)
            if reset_done and demo.t < RESET_AT + 3.0:
                after_reset = max(after_reset, abs(demo.v("big_yaw")))
            if pushing or any(at + 0.2 <= phase < at + 1.0 for at in PUSHES.values()):
                # 推的时候与松开后 0.8 s：俯仰偏了多少
                name = pushing or next(
                    n for n, at in PUSHES.items() if at + 0.2 <= phase < at + 1.0
                )
                _, pitch = demo.pointing()
                aim_pitch = (
                    demo.request.aim_pitch if name == "展开" else 0.0
                )  # 收起时 pitch 锁着
                pushed[name] = max(pushed[name], abs(pitch - aim_pitch))
            if not reply.valid:
                not_running += 1
                enable_ticks = max(enable_ticks, not_running)
                if not_running > ENABLE_GRACE_TICKS:
                    failures.append(
                        f"t = {demo.t:.3f} s：云台超过 {ENABLE_GRACE_TICKS} 拍没在出力"
                    )
                    break
                continue
            not_running = 0
            name = FOLD_NAMES[reply.fold]
            if name != last_fold:
                transitions.append((demo.t, name))
                last_fold = name
            # 折叠电机在动（MOVE、SETTLE）；PREPARE 时枪管正从瞄准转回水平
            if reply.stage in (2, 3):
                transition_tilt = max(transition_tilt, abs(demo.pointing()[1]))
                transition_turn = max(transition_turn, abs(demo.chassis_velocity()[2]))
            # 收纳航向保持：小 yaw 锁零，大 yaw 不出收纳窗口，枪管跟着积分的朝向转，底盘跟过来
            if reply.fold == 0 and reply.stage == 0 and reply.valid:
                hold_ticks += 1
                stowed_extent[0] = max(stowed_extent[0], abs(wrap(demo.q("big_yaw"))))
                stowed_extent[1] = max(stowed_extent[1], abs(demo.q("small_yaw")))
                stowed_turn += abs(demo.chassis_velocity()[2]) * CONTROL_DT
                barrel = demo.pointing()[0]
                if hold_reference is None:
                    hold_reference = barrel
                hold_reference += demo.request.aim_yaw_rate * CONTROL_DT
                # 避开推 pitch 头与剧本切换、复位后 1 s
                if min(abs(phase - edge) for edge in (0, 4, 32, 40)) > 1.0 and not any(
                    at <= phase < at + 1.0 for at in PUSHES.values()
                ):
                    hold_errors.append(wrap(barrel - hold_reference))
            else:
                hold_reference = None
            if reply.mode == SPIN and reply.fold != 2:
                spin_while_not_deployed += 1
            if reply.mode == FOLLOW:
                theta_excess = max(theta_excess, abs(reply.theta) - reply.bound)
                excess = abs(wrap(reply.target[0])) - reply.bound
                if excess > target_excess:
                    target_excess, target_excess_at = excess, demo.t
                if last_bound is not None:
                    worst_ratchet_growth = max(
                        worst_ratchet_growth, reply.bound - last_bound
                    )
                last_bound = reply.bound
                window = reply.bound if window is None else min(window, reply.bound)
            else:
                last_bound = None
            # 稳态（形态到位 1 s 以上、在瞄准、离剧本切换 1 s 以上、没在推）：枪管指向误差与折叠位置
            steady = (
                reply.aiming
                and reply.fold in (0, 2)
                and demo.t - transitions[-1][0] > 1.0
                and min(abs(phase - edge) for edge in (0, 4, 8, 12, 22, 26, 32, 40))
                > 1.0
                and not any(at <= phase < at + 1.0 for at in PUSHES.values())
            )
            # 瞄准在大 yaw 窗口加小 yaw 行程以内（够得着）才比指向
            reachable = abs(wrap(demo.request.aim_yaw - demo.yaw_unwrapped)) < 0.6 + 0.6
            if steady and reply.mode == FOLLOW and reachable:
                yaw, pitch = demo.pointing()
                entry = worst_aim[name]
                entry[0] = max(entry[0], abs(wrap(yaw - demo.request.aim_yaw)))
                aim_pitch = (
                    demo.request.aim_pitch if name == "展开" else 0.0
                )  # 收起时 pitch 锁着
                entry[1] = max(entry[1], abs(pitch - aim_pitch))
            if steady and reply.mode == SPIN:
                yaw, pitch = demo.pointing()
                spin_aim.append(
                    (wrap(yaw - demo.request.aim_yaw), pitch - demo.request.aim_pitch)
                )
            # 形态到位 1 s 以上、离剧本切换 1 s 以上、没在推：折叠位置（收起时不瞄准，单独判）
            settled = (
                reply.fold in (0, 2)
                and (reply.aiming or reply.fold == 0)
                and demo.t - transitions[-1][0] > 1.0
                and min(abs(phase - edge) for edge in (0, 4, 8, 12, 22, 26, 32, 40))
                > 1.0
                and not any(at <= phase < at + 1.0 for at in PUSHES.values())
            )
            if settled:
                goal = 0.0 if reply.fold == 0 else 1.0678
                fold_rest[name] = max(fold_rest[name], abs(demo.q("fold") - goal))
    finally:
        demo.sil.close()
    elapsed = time.perf_counter() - started

    print(
        f"跑了 {demo.t:.3f} s 仿真，用时 {elapsed:.1f} s（{elapsed / demo.t:.3f} ms/仿真 ms）"
    )
    print("折叠状态的变化：" + "，".join(f"{t:.2f} s {n}" for t, n in transitions))
    print(f"未展开时批准小陀螺的拍数：{spin_while_not_deployed}")
    print(
        f"跟随时大 yaw 目标超出允许范围最多：{math.degrees(max(target_excess, 0.0)):.3f}°"
        f"（应为 0；最多处在 {target_excess_at:.2f} s）"
    )
    print(
        f"跟随时实测 |θ| 超出允许范围最多：{math.degrees(max(theta_excess, 0.0)):.2f}°"
        "（大 yaw 的跟踪误差，窗口要留这么多余量）"
    )
    print(
        f"跟随时允许范围最多放大：{math.degrees(worst_ratchet_growth):.3f}°（应为 0，只收不放）"
    )
    for name, (yaw, pitch) in worst_aim.items():
        if name == "收起":
            continue  # 收起时不跟绝对目标（收纳航向保持），见下面的收纳航向保持
        print(
            f"{name}稳态：枪管 yaw 误差 {math.degrees(yaw):.2f}°，俯仰误差 {math.degrees(pitch):.2f}°"
        )
    hold_rms = (
        math.sqrt(sum(e * e for e in hold_errors) / len(hold_errors))
        if hold_errors
        else math.nan
    )
    hold_worst = max((abs(e) for e in hold_errors), default=math.nan)
    print(
        f"收纳航向保持 {hold_ticks} 拍：|θ| 最多 {math.degrees(stowed_extent[0]):.2f}°"
        f"（窗口 {math.degrees(STOWED_WINDOW):.1f}°），小 yaw 离零位最多 {math.degrees(stowed_extent[1]):.2f}°；"
        f"枪管朝向误差 RMS {math.degrees(hold_rms):.2f}°、最大 {math.degrees(hold_worst):.2f}°；"
        f"底盘跟着转了 {stowed_turn:.2f} rad"
    )
    print(f"折叠电机在动时底盘角速度最大：{transition_turn:.3f} rad/s")
    if spin_aim:
        errors = np.degrees(np.array(spin_aim))
        rms = np.sqrt(np.mean(errors**2, axis=0))
        worst = np.max(np.abs(errors), axis=0)
        print(
            f"小陀螺稳态：枪管 yaw 误差 RMS {rms[0]:.2f}°、最大 {worst[0]:.2f}°，"
            f"俯仰误差 RMS {rms[1]:.2f}°、最大 {worst[1]:.2f}°"
        )
    for name, value in fold_rest.items():
        print(f"{name}稳态：折叠角偏离形态 {math.degrees(value):.2f}°")
    print(
        f"折叠过渡中枪管俯仰偏离水平最多：{math.degrees(transition_tilt):.2f}°（过渡时枪管保持水平）"
    )
    for name, value in pushed.items():
        print(
            f"{name}：pitch 头向下推 {PUSH_N:.0f} N、0.2 s，枪管俯仰最多偏 {math.degrees(value):.2f}°"
        )
    print(f"上电与复位后云台使能最长等了 {enable_ticks} 拍")
    print(
        f"模拟 Reset 后 3 s 内大 yaw 最大角速度：{after_reset:.2f} rad/s（C++ 收到复位 {demo.resets} 次）"
    )
    print(f"复位后底盘对位 {align_ticks} 拍")
    print("四轮、四舵峰值力矩（N·m）：", np.round(peak, 3))
    if not recovered:
        failures.append("复位后未恢复 RUN")
    if demo.resets != 1 or min(peak) <= 0:
        failures.append("未覆盖复位或有底盘关节从未出力")
    for name, samples, target in (
        ("跟随时云台系前进速度（m/s）", forward_speeds, 0.4),
        ("小陀螺角速度（rad/s）", spin_rates, SPIN_RATE),
    ):
        mean = float(np.mean(samples)) if samples else math.nan
        print(f"{name}：均值 {mean:.3f}，请求 {target:.3f}")
        if not 0.5 * target < mean < 1.5 * target:
            failures.append(f"{name}偏离请求过大")
    if after_reset > 8.0:
        failures.append("Reset 后大 yaw 转得太快")
    if spin_while_not_deployed:
        failures.append("未展开时批准了小陀螺")
    if hold_ticks < 4000 or stowed_turn < 2.0:
        failures.append("收纳航向保持没有覆盖剧本里的收起段，或底盘没跟着转")
    if stowed_extent[0] > STOWED_WINDOW + 0.02:
        failures.append("收纳航向保持时大 yaw 超出了收纳窗口")
    if stowed_extent[1] > STOWED_SMALL_LIMIT:
        failures.append("收纳航向保持时小 yaw 离开了零位")
    if not hold_worst < math.radians(5.0):
        failures.append("收纳航向保持时枪管没跟上请求的朝向")
    if transition_turn > 0.6:
        failures.append("折叠电机在动时底盘转得太快")
    if target_excess > 1e-5:
        failures.append("跟随时大 yaw 目标超出允许范围")
    if worst_ratchet_growth > 1e-6:
        failures.append("跟随窗口放大了")
    if [n for _, n in transitions[:5]] != ["收起", "展开中", "展开", "收起中", "收起"]:
        failures.append("折叠状态的顺序不对")
    for failure in failures:
        print("失败：" + failure)
    return 1 if failures else 0


def interactive(
    sil_path: Path, group: str, feedback: str, ideal: bool, seed: int
) -> int:
    from mujoco import viewer

    demo = Demo(sil_path, group, feedback, realism=real.create("infantry", ideal, seed))
    last_print = -1.0
    try:
        with viewer.launch_passive(demo.model, demo.data) as handle:
            handle.cam.lookat[:] = demo.data.xpos[demo.chassis]
            handle.cam.distance = 1.6
            handle.cam.azimuth = 135
            handle.cam.elevation = -20
            handle.opt.geomgroup[:] = [1, 1, 0, 0, 0, 0]
            wall_start = time.perf_counter()
            while handle.is_running():
                target = time.perf_counter() - wall_start
                while demo.t < target:
                    demo.step()
                if demo.reply is not None and demo.t - last_print >= 0.5:
                    last_print = demo.t
                    r, q = demo.reply, demo.request
                    print(
                        f"{group} {feedback} t = {demo.t % CYCLE_S:5.1f} s  {FOLD_NAMES[r.fold]:<4s} "
                        f"底盘 {CHASSIS_PHASES[r.phase]:<4s} 请求 {MODE_NAMES[q.mode]:<4s} 批准 {MODE_NAMES[r.mode]:<4s} "
                        f"θ = {math.degrees(r.theta):+6.1f}°（允许 ±{math.degrees(r.bound):5.1f}°）",
                        flush=True,
                    )
                handle.cam.lookat[:] = demo.data.xpos[demo.chassis]
                handle.sync()
                time.sleep(1 / 60)
    finally:
        demo.sil.close()
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--sil", help="test_infantry_sil 的路径")
    parser.add_argument(
        "--group",
        choices=GROUPS,
        default="PL",
        help="PL 轮速 PID + LADRC 舵向（profile 默认），P 舵向也用 PID，L 轮与舵都用固件 LADRC，A 解析，B 约束优化，1 打开轮侧误差修正",
    )
    parser.add_argument("--feedback", choices=FEEDBACK, default="truth")
    real.add_arguments(parser)
    args = parser.parse_args()
    sil = find_sil(args.sil)
    return (check if args.check else interactive)(
        sil, args.group, args.feedback, args.ideal, args.seed
    )


if __name__ == "__main__":
    sys.exit(main())

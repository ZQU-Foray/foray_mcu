#!/usr/bin/env python3
"""哨兵整车模型的软件在环演示：MuJoCo 算物理，上车用的 C++ 逻辑算控制。

Python 这边只做两件事：
- 当"操作手"：按剧本给请求（底盘模式、世界系瞄准方向、云台系平移速度）；
- 当"底层"：把 MuJoCo 的测量交给 C++，把 C++ 回的关节力矩写进执行器。

每 1 ms 运行固件的 DualYawGimbal、OmniChassis 和一路 DjiMotor。底盘指令每 2 ms 更新。
MuJoCo 提供大 yaw 刚体的姿态与角速度、三个云台关节与四个轮的角度与角速度，接收关节侧力矩；
全向轮的滚子是被动关节，与地面的接触由 MuJoCo 算。
默认加上关节摩擦、力矩延迟、量化与陀螺噪声（realism.py），--ideal 关掉。

剧本一个循环 30 s：
   0–4  s  跟随；瞄准左右摆，大 yaw 被钳在跟随窗口里、小 yaw 补、底盘跟着转
   4–8  s  跟随；瞄准突然左转 1.5 rad，大 yaw 被窗口钳住等底盘；云台系向前平移
   8–18 s  小陀螺；瞄准固定在世界系，边转边平移
  18–22 s  退出小陀螺：跟随窗口从当前夹角起收紧
  22–30 s  跟随，瞄准慢摆、点头

用法（先编出 C++ 程序 test_sentry_sil，见 README）：
    python tool/robot_model/demo_sentry.py            # 打开窗口（关掉窗口结束）
    python tool/robot_model/demo_sentry.py --check    # 不开窗口，跑两个循环，检查行为并打印误差
    python tool/robot_model/demo_sentry.py --sil 路径  # 指定 C++ 程序的位置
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
OUT = HERE / "sentry"
CYCLE_S = 30.0
CONTROL_DT = 0.001
GIMBAL = ("big_yaw", "small_yaw", "pitch")
WHEELS = tuple(f"wheel_{i}" for i in (1, 2, 3, 4))
DISABLED, ALIGN, RUN = 0, 1, 2
CHASSIS_PHASES = ("失能", "对位", "运行", "手动")
FOLLOW, SPIN, FREE = 1, 2, 3
MODE_NAMES = {0: "失能", FOLLOW: "跟随", SPIN: "小陀螺", FREE: "不跟随"}
SPIN_RATE = 2.0  # 底盘 profile 的自转上限就是 2 rad/s
INPUT_FIELDS = 29
OUTPUT_FIELDS = 23
# 与 test/host/sil/sentry_sil.cpp 的参数一致
FOLLOW_WINDOW = 0.6
SMALL_YAW_LIMIT = 1.2
# 刚度检查：在 pitch 头的质心上向下推 10 N、0.2 s，看枪管被压低多少（剧本里在稳态瞄准）
PUSH_N = 10.0
PUSH_AT = 27.0
ENABLE_GRACE_TICKS = (
    20  # 上电或复位后云台使能（DISABLED → ENABLING → RUNNING）允许的拍数
)
RESET_AT = 43.0  # 第二个循环的小陀螺中途模拟点一次窗口的 Reset（大 yaw 已累计好几圈）
EDGES = (0.0, 4.0, 8.0, 18.0, 22.0, 30.0)


def wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


def smooth(x: float) -> float:
    x = min(1.0, max(0.0, x))
    return x * x * (3.0 - 2.0 * x)


@dataclass
class Request:
    mode: int
    aim_yaw: float
    aim_pitch: float
    vx: float = 0.0
    vy: float = 0.0
    wz: float = 0.0
    aim_yaw_rate: float = 0.0  # 瞄准的角速度前馈（自瞄会给），由剧本数值微分得到
    aim_pitch_rate: float = 0.0


def script(t: float) -> Request:
    """操作手的剧本，带瞄准角速度（中心差分）。循环首尾的瞄准跳变不算角速度。"""
    h = 0.5 * CONTROL_DT
    request = aim(t)
    before, after = aim(max(t - h, 0.0)), aim(t + h)
    yaw_rate = wrap(after.aim_yaw - before.aim_yaw) / (2 * h)
    pitch_rate = (after.aim_pitch - before.aim_pitch) / (2 * h)
    if abs(yaw_rate) < 20.0 and abs(pitch_rate) < 20.0:
        request.aim_yaw_rate = yaw_rate
        request.aim_pitch_rate = pitch_rate
    return request


def aim(t: float) -> Request:
    """操作手的剧本：世界系瞄准、云台系平移。"""
    phase = t % CYCLE_S
    nod = 0.12 * math.sin(2 * math.pi * phase / 3.0)
    if phase < 4.0:
        return Request(FOLLOW, 0.9 * math.sin(2 * math.pi * phase / 4.0), nod)
    if phase < 8.0:
        yaw = 1.5 * smooth((phase - 4.5) / 0.3)
        return Request(FOLLOW, yaw, nod, vx=0.4 * smooth(phase - 5.0))
    if phase < 18.0:
        ramp = smooth((phase - 8.0) / 0.5) * smooth((18.0 - phase) / 0.5)
        angle = 2 * math.pi * (phase - 8.0) / 10.0
        return Request(
            SPIN,
            1.5,
            nod,
            vx=0.4 * ramp * math.cos(angle),
            vy=0.4 * ramp * math.sin(angle),
            wz=SPIN_RATE,
        )
    if phase < 22.0:
        return Request(FOLLOW, 1.5, 0.0)
    yaw = 1.5 + 0.5 * math.sin(2 * math.pi * (phase - 22.0) / 8.0)
    return Request(FOLLOW, yaw, nod)


def find_sil(explicit: str | None) -> Path:
    candidates = []
    if explicit:
        candidates.append(Path(explicit))
    if os.environ.get("FORAY_SENTRY_SIL"):
        candidates.append(Path(os.environ["FORAY_SENTRY_SIL"]))
    for build in (
        Path(tempfile.gettempdir()) / "foray_host_tests",
        ROOT / "build" / "host-tests",
    ):
        candidates += [
            build / "test" / "host" / name
            for name in ("test_sentry_sil.exe", "test_sentry_sil")
        ]
    for path in candidates:
        if path.is_file():
            return path
    raise SystemExit(
        "找不到 test_sentry_sil：先按 README 编出来，或用 --sil / 环境变量 FORAY_SENTRY_SIL 指定"
    )


class Sil:
    """C++ 程序：一行请求，一行回答。"""

    def __init__(self, path: Path, law: str) -> None:
        self.process = subprocess.Popen(
            [str(path)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            text=True,
            bufsize=1,
        )
        reply = self.ask(f"init {law}")
        if reply != f"ok {INPUT_FIELDS}":
            self.close()
            raise SystemExit(f"SIL 协议不匹配，请重新编译 test_sentry_sil：{reply}")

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
    mode: int
    theta: float
    bound: float
    torque: list[float]
    target: list[float]
    chassis: tuple[float, float, float]
    phase: int
    reason: int
    wheel_torque: list[float]
    wheel_disturbance: list[float]

    @staticmethod
    def parse(line: str) -> Reply:
        v = line.split()
        f = [float(x) for x in v]
        if len(v) != OUTPUT_FIELDS or not all(map(math.isfinite, f)):
            raise ValueError(f"SIL 输出异常：{line}")
        return Reply(
            valid=v[0] == "1",
            mode=int(v[1]),
            theta=f[2],
            bound=f[3],
            torque=f[4:7],
            target=f[7:10],
            chassis=(f[10], f[11], f[12]),
            phase=int(v[13]),
            reason=int(v[14]),
            wheel_torque=f[15:19],
            wheel_disturbance=f[19:23],
        )


class Demo:
    def __init__(
        self,
        sil_path: Path,
        law="P",
        model=None,
        realism: real.Realism | None = None,
    ) -> None:
        self.model = (
            model
            if model is not None
            else mujoco.MjModel.from_xml_path(str(OUT / "sentry.xml"))
        )
        self.data = mujoco.MjData(self.model)
        self.sil = Sil(sil_path, law)
        self._positions = {
            j: self.model.jnt_qposadr[self.model.joint(j).id]
            for j in (*GIMBAL, *WHEELS)
        }
        self._rates = {
            j: self.model.jnt_dofadr[self.model.joint(j).id] for j in self._positions
        }
        self._actuators = {self.model.actuator(i).name: i for i in range(self.model.nu)}
        self.chassis = self.model.body("chassis").id
        self.big_yaw = self.model.body("big_yaw").id  # 板载 IMU 与它固连
        self.pitch_head = self.model.body("pitch").id
        self.substeps = max(1, round(CONTROL_DT / self.model.opt.timestep))
        self.yaw_unwrapped = 0.0
        self.last_yaw = 0.0
        self.t = 0.0
        self.last_sim_time = 0.0
        self.resets = 0
        self.request = script(0.0)
        self.reply: Reply | None = None
        self.push = 0.0  # 向下推 pitch 头的力，N
        self.realism = realism
        if realism is not None:
            realism.attach(self.model)
        mujoco.mj_forward(self.model, self.data)

    def q(self, joint: str) -> float:
        return float(self.data.qpos[self._positions[joint]])

    def v(self, joint: str) -> float:
        return float(self.data.qvel[self._rates[joint]])

    def actuate(self, actuator: str, torque: float) -> None:
        index = self._actuators[actuator]
        low, high = self.model.actuator_ctrlrange[index]
        self.data.ctrl[index] = min(max(torque, low), high)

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

    def control(self, request: Request) -> Reply:
        r = self.request = request
        self.chassis_yaw()  # 只为 pointing() 记连续的底盘 yaw；C++ 自己由 IMU 与大 yaw 关节角算
        attitude, gyro = self.imu()
        if self.realism is not None:
            attitude, gyro = self.realism.imu(attitude, gyro)
        values = [
            float(r.mode),
            r.aim_yaw,
            r.aim_pitch,
            r.aim_yaw_rate,
            r.aim_pitch_rate,
            r.vx,
            r.vy,
            r.wz,
            *attitude,
            *gyro,
            *self.sense(GIMBAL),
            *self.sense(WHEELS),
        ]
        reply = Reply.parse(
            self.sil.ask("step " + " ".join(f"{x:.9g}" for x in values))
        )
        self.reply = reply
        for joint, torque in zip(GIMBAL, reply.torque):
            self.drive(joint, joint, torque if reply.valid else 0.0)
        for joint, torque in zip(WHEELS, reply.wheel_torque):
            self.drive(joint, joint, torque)
        return reply

    def step(self, request: Request | None = None) -> Reply:
        if self.data.time < self.last_sim_time - 1e-9:
            # 窗口里点了 Reset：物理状态回到初始，C++ 这边也要像实车重新使能一样复位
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
def check_chassis(sil_path: Path, law: str, ideal: bool, seed: int) -> list[str]:
    """从静止分别施加三个单轴指令（不跟随），取进入 RUN 后第 3 秒的均值。全向轮没有对位。"""
    failures = []
    for name, target in (
        ("直行", (0.4, 0.0, 0.0)),
        ("横移", (0.0, 0.4, 0.0)),
        ("自转", (0.0, 0.0, 1.0)),
    ):
        demo = Demo(sil_path, law, realism=real.create("sentry", ideal, seed))
        request = Request(FREE, 0.0, 0.0, *target)  # 不带瞄准角速度
        samples = []
        run_at = None
        try:
            for tick in range(6000):
                reply = demo.step(request)
                if reply.phase != RUN:
                    if run_at is not None or tick > 2:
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
            failures.append(f"{name}未在 6 s 内进入并保持运行")
            continue
        mean = np.mean(samples, axis=0)
        print(
            f"{name}：第 {run_at} ms 进入 RUN，车体系均值 vx、vy、wz = {np.round(mean, 3)}"
        )
        if not np.allclose(mean, target, atol=[0.08, 0.08, 0.2], rtol=0):
            failures.append(f"{name}速度或方向异常")
    return failures


def check(sil_path: Path, law: str, ideal: bool, seed: int) -> int:
    failures = check_chassis(sil_path, law, ideal, seed)
    demo = Demo(sil_path, law, realism=real.create("sentry", ideal, seed))
    theta_excess = 0.0
    target_excess = 0.0
    target_excess_at = 0.0
    worst_ratchet_growth = 0.0
    last_bound = None
    worst_aim = [0.0, 0.0]
    spin_aim = []
    pushed = 0.0
    reset_done = False
    recovered = False
    after_reset = 0.0
    not_running = 0
    enable_ticks = 0
    peak = np.zeros(4)
    gimbal_peak = np.zeros(3)
    spin_rates = []
    forward_speeds = []
    bounce = 0.0  # 底盘离地高度的起伏（全向轮滚子交替接地）
    started = time.perf_counter()
    try:
        while demo.t < 2 * CYCLE_S:
            phase = demo.t % CYCLE_S
            pushing = PUSH_AT <= phase < PUSH_AT + 0.2
            demo.push = PUSH_N if pushing else 0.0
            if not reset_done and demo.t >= RESET_AT:
                mujoco.mj_resetData(demo.model, demo.data)
                mujoco.mj_forward(demo.model, demo.data)
                reset_done = True
            resets = demo.resets
            reply = demo.step()
            if demo.resets != resets:
                if reply.phase != DISABLED or any(reply.wheel_torque):
                    failures.append("复位时底盘没有撤销全部力矩")
            elif demo.t > 0.002 and (reply.phase != RUN or reply.reason):
                failures.append(
                    f"t = {demo.t:.3f} s：底盘退出 RUN，阶段 {reply.phase}，原因 {reply.reason}"
                )
                break
            elif reset_done and reply.phase == RUN:
                recovered = True
            peak = np.maximum(peak, np.abs(reply.wheel_torque))
            gimbal_peak = np.maximum(gimbal_peak, np.abs(reply.torque))
            if 1.0 < demo.t < 29.0:
                bounce = max(bounce, abs(demo.data.xpos[demo.chassis][2] - 0.0606))
            # 用物理模型车体系速度核对实际运动，避开加速与复位
            if 6.5 < demo.t < 8 or 10 < demo.t < 17:
                vx, vy, wz = demo.chassis_velocity()
                if demo.t < 8:
                    forward_speeds.append(
                        vx * math.cos(reply.theta) + vy * math.sin(reply.theta)
                    )
                else:
                    spin_rates.append(wz)
            if reset_done and demo.t < RESET_AT + 3.0:
                after_reset = max(after_reset, abs(demo.v("big_yaw")))
            if PUSH_AT <= phase < PUSH_AT + 1.0:
                _, pitch = demo.pointing()
                pushed = max(pushed, abs(pitch - demo.request.aim_pitch))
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
            else:
                last_bound = None
            steady = (
                min(abs(phase - edge) for edge in EDGES) > 1.0
                and abs(demo.t - RESET_AT) > 2.0
                and not PUSH_AT <= phase < PUSH_AT + 1.0
            )
            reachable = (
                abs(wrap(demo.request.aim_yaw - demo.yaw_unwrapped))
                < FOLLOW_WINDOW + SMALL_YAW_LIMIT
            )
            if steady and reply.mode == FOLLOW and reachable:
                yaw, pitch = demo.pointing()
                worst_aim[0] = max(worst_aim[0], abs(wrap(yaw - demo.request.aim_yaw)))
                worst_aim[1] = max(worst_aim[1], abs(pitch - demo.request.aim_pitch))
            if steady and reply.mode == SPIN:
                yaw, pitch = demo.pointing()
                spin_aim.append(
                    (wrap(yaw - demo.request.aim_yaw), pitch - demo.request.aim_pitch)
                )
    finally:
        demo.sil.close()
    elapsed = time.perf_counter() - started

    print(
        f"跑了 {demo.t:.3f} s 仿真，用时 {elapsed:.1f} s（{elapsed / demo.t:.3f} ms/仿真 ms）"
    )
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
    print(
        f"跟随稳态：枪管 yaw 误差 {math.degrees(worst_aim[0]):.2f}°，"
        f"俯仰误差 {math.degrees(worst_aim[1]):.2f}°"
    )
    if spin_aim:
        errors = np.degrees(np.array(spin_aim))
        rms = np.sqrt(np.mean(errors**2, axis=0))
        worst = np.max(np.abs(errors), axis=0)
        print(
            f"小陀螺稳态：枪管 yaw 误差 RMS {rms[0]:.2f}°、最大 {worst[0]:.2f}°，"
            f"俯仰误差 RMS {rms[1]:.2f}°、最大 {worst[1]:.2f}°"
        )
    print(
        f"pitch 头向下推 {PUSH_N:.0f} N、0.2 s，枪管俯仰最多偏 {math.degrees(pushed):.2f}°"
    )
    print(f"上电与复位后云台使能最长等了 {enable_ticks} 拍")
    print(
        f"模拟 Reset 后 3 s 内大 yaw 最大角速度：{after_reset:.2f} rad/s（C++ 收到复位 {demo.resets} 次）"
    )
    print(f"底盘高度起伏最多 {bounce * 1000:.1f} mm（全向轮滚子交替接地）")
    print("四轮峰值力矩（N·m）：", np.round(peak, 3))
    print("大 yaw、小 yaw、pitch 峰值力矩（N·m）：", np.round(gimbal_peak, 3))
    if not recovered:
        failures.append("复位后未恢复 RUN")
    if demo.resets != 1 or min(peak) <= 0:
        failures.append("未覆盖复位或有轮子从未出力")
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
    if target_excess > 1e-5:
        failures.append("跟随时大 yaw 目标超出允许范围")
    if worst_ratchet_growth > 1e-6:
        failures.append("跟随窗口放大了")
    if worst_aim[0] > math.radians(3.0) or worst_aim[1] > math.radians(3.0):
        failures.append("跟随稳态指向误差超过 3°")
    for failure in failures:
        print("失败：" + failure)
    return 1 if failures else 0


def interactive(sil_path: Path, law: str, ideal: bool, seed: int) -> int:
    from mujoco import viewer

    demo = Demo(sil_path, law, realism=real.create("sentry", ideal, seed))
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
                        f"{law} t = {demo.t % CYCLE_S:5.1f} s  底盘 {CHASSIS_PHASES[r.phase]:<4s} "
                        f"请求 {MODE_NAMES[q.mode]:<4s} 批准 {MODE_NAMES[r.mode]:<4s} "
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
    parser.add_argument("--sil", help="test_sentry_sil 的路径")
    parser.add_argument(
        "--law",
        choices=("P", "L"),
        default="P",
        help="P 轮速 PID（profile 默认），L 轮用固件的 LADRC",
    )
    real.add_arguments(parser)
    args = parser.parse_args()
    sil = find_sil(args.sil)
    return (check if args.check else interactive)(sil, args.law, args.ideal, args.seed)


if __name__ == "__main__":
    sys.exit(main())

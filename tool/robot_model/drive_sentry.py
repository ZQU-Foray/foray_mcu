#!/usr/bin/env python3
"""用真遥控器开仿真里的哨兵：遥控器 → 接收机 → DM-MC02 透传固件 → USB → 固件的 C++ 逻辑 → MuJoCo。

C++（test_sentry_sil 的遥控模式）跑固件的 Remote、Arbiter、SafetyGate、DualYawGimbal、OmniChassis，
通道标定与拨杆绑定是哨兵云台 profile 的快照。云台板、底盘板各一个进程，中间走固件的板间链路（board_pair.py），
--no-link 换回一个进程、底盘直接收指令。云台三个关节走模拟 CAN 与
DjiMotor，参数是 profile 的默认（PID、3 N·m）。没有经过：达妙一拖四的真实行为、板上的任务时序、485 的收发切换。

    python tool/robot_model/drive_sentry.py                      # 自动找 MC02 的串口，打开窗口
    python tool/robot_model/drive_sentry.py --replay capture.txt # 回放录下的字节（sbus_source.py 录）
    python tool/robot_model/drive_sentry.py --check              # 不开窗口、不用遥控器：按内置剧本核对方向与断开
    python tool/robot_model/drive_sentry.py --check --replay capture.txt  # 同上，用录下的字节
    python tool/robot_model/drive_sentry.py --link-loss 0.05     # 板间链路丢 5% 的帧

操作：运行拨杆先拨到下档再拨上才放开安全门（上档全部运行，中档只开云台）；左摇杆平移，右摇杆转云台，底盘拨杆下档是小陀螺。
默认加上关节摩擦、力矩延迟、量化与陀螺噪声（realism.py），--ideal 关掉。窗口里点 Reset 相当于整车断电重启。
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from dataclasses import dataclass
from pathlib import Path

import demo_sentry as sim
import mujoco
import numpy as np
import realism as real
from board_pair import BoardPair, Faults, Process
from sbus_source import Live, Replay, Scripted

STICKS = ("右x", "右y", "左x", "左y")
RIGHT_X, RIGHT_Y, LEFT_X, LEFT_Y = range(4)
POSITIONS = ("无", "上", "中", "下")
IDLE = sim.Request(0, 0.0, 0.0)  # 遥控模式不用这一部分输入
STATUS_DT = 0.01
# 撞块（clearance_sentry.py 量出）：模型文件里没有限位，断电时枪管会一直垂下去，这里补上
STOPS = {
    "small_yaw": (math.radians(-76.0), math.radians(76.0)),
    "pitch": (math.radians(-46.4), math.radians(12.2)),
}
LINK_LOCK_S = 0.06  # 板间链路断开后底盘锁住的期限：安全门 50 ms，加收发与任务的几拍
LINK_FOLLOW_S = 0.01  # 链路正常时，底盘安全门比云台晚这么久以内
MAXIMUM_LAG_S = 0.25  # 仿真落后真实时间超过这么多就跳过去，不追


@dataclass
class Status:
    connected: bool
    frames: int
    rejected: int
    sticks: list[float]
    switches: list[int]
    run: bool
    gates: tuple[bool, bool]  # 云台、底盘的安全门放开

    @staticmethod
    def parse(line: str) -> Status:
        v = [float(x) for x in line.split()]
        if len(v) != 17:
            raise ValueError(f"遥控状态异常：{line}")
        return Status(
            connected=v[0] == 1,
            frames=int(v[1]),
            rejected=int(v[2]),
            sticks=v[4:8],
            switches=[int(x) for x in v[8:11]],
            run=v[11] == 1,
            gates=(v[13] == 1, v[14] == 1),
        )


@dataclass
class Assembly:
    """实车是怎么装的：固件不知道，要靠标定找回来。电机角 = 零点 + 方向 × 关节角（各关节都是 1:1）。

    wheels[k] 是电调 ID k + 1 实际装在哪个车轮上。
    """

    direction: dict[str, int]
    zero: dict[str, float]
    wheels: tuple[str, ...]

    def motor(self, joints, values: list[float]) -> list[float]:
        """关节坐标的角度、角速度 → 电机坐标；车轮按电调 ID 排。"""
        count = len(joints)
        angle, rate = dict(zip(joints, values)), dict(zip(joints, values[count:]))
        order = self.wheels if joints[0] in self.wheels else joints
        return [self.zero[j] + self.direction[j] * angle[j] for j in order] + [
            self.direction[j] * rate[j] for j in order
        ]

    def joint(self, slot: str, torque: float) -> tuple[str, float]:
        """第几路电机的力矩 → 实际转的关节与关节侧力矩。"""
        name = self.wheels[sim.WHEELS.index(slot)] if slot in sim.WHEELS else slot
        return name, self.direction[name] * torque


class RemoteDemo(sim.Demo):
    def __init__(
        self,
        sil_path: Path,
        law: str,
        realism: real.Realism | None,
        source: Replay,
        link: Faults | None = None,
        chassis_imu: real.Realism | None = None,
        model: mujoco.MjModel | None = None,
        assembly: Assembly | None = None,
        setup: dict[str, tuple[str, ...]] | None = None,
    ) -> None:
        self.assembly = assembly  # None：实车与固件参数一致
        self.setup = setup
        self.source = source
        self.link = link  # None：不分板，底盘直接收指令
        self.chassis_imu = chassis_imu  # 底盘板的 IMU 另有一份噪声
        super().__init__(sil_path, law, model=model, realism=realism)
        for joint, stops in STOPS.items():
            index = self.model.joint(joint).id
            self.model.jnt_limited[index] = 1
            self.model.jnt_range[index] = stops
        self.status_dt = STATUS_DT
        self.status = Status.parse(self.sil.ask("remote"))
        self.next_status = 0.0

    def start_sil(self) -> Process | BoardPair:
        if self.link is not None:
            return BoardPair(self.sil_path, self.law, self.link, self.setup)
        return sim.Sil(self.sil_path, f"{self.law} remote")

    def sense(self, joints) -> list[float]:
        values = super().sense(joints)
        return values if self.assembly is None else self.assembly.motor(joints, values)

    def drive(self, joint: str, actuator: str, torque: float) -> None:
        if self.assembly is not None:
            joint, torque = self.assembly.joint(joint, torque)
            actuator = joint
        super().drive(joint, actuator, torque)

    def read_chassis_imu(self) -> list[float]:
        velocity = np.zeros(6)
        mujoco.mj_objectVelocity(
            self.model, self.data, mujoco.mjtObj.mjOBJ_XBODY, self.chassis, velocity, 1
        )
        attitude, gyro = self.data.xquat[self.chassis].copy(), velocity[:3].copy()
        if self.chassis_imu is not None:
            attitude, gyro = self.chassis_imu.imu(attitude, gyro)
        return [*attitude, *gyro]

    def step(self, request: sim.Request | None = None) -> sim.Reply:
        if self.data.time < self.last_sim_time - 1e-9:
            self.sil.close()  # 窗口里点了 Reset：整车断电重启，要重新拨运行拨杆
            self.sil = self.start_sil()
            if self.chassis_imu is not None:
                self.chassis_imu.reset()
            self.yaw_unwrapped = self.last_yaw = 0.0
            if self.realism is not None:
                self.realism.reset()
            self.resets += 1
        data = self.source.take(self.t)
        if data:
            self.sil.ask("uart " + data.hex())
        if isinstance(self.sil, BoardPair):
            self.sil.chassis_imu = self.read_chassis_imu()
        self.last_sim_time = self.data.time
        reply = super().step(IDLE)
        if self.t >= self.next_status:
            self.next_status = self.t + self.status_dt
            self.status = Status.parse(self.sil.ask("remote"))
        return reply

    def velocity(self) -> np.ndarray:
        """物理模型里底盘的速度，换到云台系（大 yaw 系）：vx 向前、vy 向左；wz 逆时针。"""
        vx, vy, wz = self.chassis_velocity()
        c, s = math.cos(self.q("big_yaw")), math.sin(self.q("big_yaw"))
        return np.array([c * vx + s * vy, -s * vx + c * vy, wz])

    def describe(self) -> str:
        s, r = self.status, self.reply
        assert r is not None
        vx, vy, wz = self.velocity()
        yaw, pitch = self.pointing()
        sticks = " ".join(f"{n}{v:+.2f}" for n, v in zip(STICKS, s.sticks))
        return (
            f"{self.t:6.1f}s 遥控{'连着' if s.connected else '断开'} "
            f"运行{POSITIONS[s.switches[0]]} 底盘{POSITIONS[s.switches[1]]} "
            f"安全门{'放开' if all(s.gates) else '锁住'} {sim.MODE_NAMES[r.mode]} | {sticks} | "
            f"前{vx:+.2f} 左{vy:+.2f} m/s 转{wz:+.2f} rad/s | "
            f"枪管 yaw{math.degrees(yaw):+7.1f}° 俯仰{math.degrees(pitch):+6.1f}°"
        )


def interactive(demo: RemoteDemo) -> int:
    from mujoco import viewer

    live = demo.source if isinstance(demo.source, Live) else None
    last_print = -1.0
    with viewer.launch_passive(demo.model, demo.data) as handle:
        handle.cam.lookat[:] = demo.data.xpos[demo.chassis]
        handle.cam.distance = 2.2
        handle.cam.azimuth = 180  # 从车尾往前看：推杆方向与画面一致
        handle.cam.elevation = -25
        handle.opt.geomgroup[:] = [1, 1, 0, 0, 0, 0]
        origin = time.perf_counter() - demo.t
        while handle.is_running():
            if live is not None and not live.alive():
                print("读串口的进程退出了：检查 USB 和有没有别的程序占着串口")
                return 1
            target = time.perf_counter() - origin
            if target - demo.t > MAXIMUM_LAG_S:
                origin += target - demo.t
                target = demo.t
            if live is not None:
                live.align(origin)
            while demo.t < target:
                demo.step()
            if demo.t - last_print >= 0.5:
                last_print = demo.t
                print(demo.describe(), flush=True)
            handle.cam.lookat[:] = demo.data.xpos[demo.chassis]
            handle.sync()
            time.sleep(1 / 60)
    return 0


@dataclass
class Hold:
    """一段"只推一根摇杆、推到底"。"""

    stick: int
    sign: float
    start: float
    velocity: np.ndarray
    yaw: float
    pitch: float


def chassis_torque(reply) -> list[float]:
    """底盘各关节的力矩：哨兵是四个轮，步兵是四轮四舵。"""
    return (
        reply.chassis_torque if hasattr(reply, "chassis_torque") else reply.wheel_torque
    )


def check(demo: RemoteDemo, seconds: float) -> int:
    """回放一遍，核对：推杆方向与物理运动一致；锁住的关节不出力；断开、恢复与重新确认。

    分板时还核对：链路正常时两块板的安全门同步，链路断开后底盘按时锁住、接回来不自己放开。
    """
    demo.status_dt = 0.0  # 每拍都取：力矩与安全门要按同一拍比
    failures: list[str] = []
    counts = {name: [0, 0] for name in STICKS}
    hold: Hold | None = None
    was = (demo.status.connected, demo.status.run, demo.status.gates, -1)
    armed = False  # 锁住之后运行拨杆有没有回到过关
    started = time.perf_counter()
    peak_locked = 0.0
    cuts = demo.link.cuts if demo.link is not None else []
    apart = 0.0  # 两个安全门从什么时候起不一致；0 是一致
    link_lock: float | None = None  # 链路断开后多久底盘锁住
    while demo.t < seconds:
        reply = demo.step()
        s = demo.status
        now = (s.connected, s.run, s.gates, reply.mode)
        if now != was:
            print(demo.describe())
            if not all(was[2]) and all(s.gates) and not armed:
                failures.append(f"{demo.t:.2f} s：没有重新拨运行拨杆，安全门就放开了")
            if all(was[2]) and not all(s.gates):
                armed = False
            was = now
        if s.connected and s.switches[0] == 3:
            armed = True
        if s.gates[0] == s.gates[1]:
            apart = 0.0
        elif not apart:
            apart = demo.t
            started_cut = [a for a, _ in cuts if a <= demo.t]
            if started_cut and link_lock is None and not s.gates[1]:
                link_lock = demo.t - started_cut[0]
                apart = math.inf  # 断线造成的：直到重新确认都不一致，是对的
        elif demo.t - apart > (LINK_FOLLOW_S if demo.link is not None else 0.0):
            failures.append(f"{demo.t:.2f} s：两个安全门不一致")
            apart = math.inf  # 只报一次
        if not s.gates[0]:
            peak_locked = max(peak_locked, *map(abs, reply.torque))
        if not s.gates[1]:
            peak_locked = max(peak_locked, *map(abs, chassis_torque(reply)))
        pushed = [i for i, v in enumerate(s.sticks) if abs(v) > 0.02]
        full = pushed[0] if len(pushed) == 1 and abs(s.sticks[pushed[0]]) > 0.9 else -1
        if hold is not None and (full != hold.stick or not all(s.gates)):
            if all(s.gates) and demo.t - hold.start > 0.4:
                judge(demo, hold, failures, counts)
            hold = None
        if hold is None and full >= 0 and all(s.gates):
            yaw, pitch = demo.pointing()
            sign = math.copysign(1.0, s.sticks[full])
            hold = Hold(full, sign, demo.t, demo.velocity(), yaw, pitch)
    if peak_locked > 0.0:
        failures.append(f"安全门锁住时还有 {peak_locked:.3f} N·m 的力矩")
    if cuts:
        if link_lock is None or link_lock > LINK_LOCK_S:
            failures.append(f"板间链路断开后底盘没有按时锁住：{link_lock}")
        else:
            print(f"板间链路断开后 {link_lock * 1000:.0f} ms 底盘锁住")
    if isinstance(demo.sil, BoardPair):
        for name, board in zip(("云台板", "底盘板"), demo.sil.boards()):
            print(name, board)
            if not demo.link.loss and not cuts and (board.timeouts or board.gaps):
                failures.append(f"{name}：链路正常却有超时或跳号")
    speed = demo.t / (time.perf_counter() - started)
    print(
        f"收 {demo.status.frames} 帧，拒收 {demo.status.rejected}；{speed:.1f} 倍实时"
    )
    print("推杆核对（对/总）：", {k: f"{a}/{b}" for k, (a, b) in counts.items()})
    for failure in failures:
        print("失败：" + failure)
    return 1 if failures else 0


def judge(demo: RemoteDemo, hold: Hold, failures: list[str], counts: dict) -> None:
    """松杆的那一刻：看推杆期间物理模型往哪边动。向右、向上为正。"""
    change = demo.velocity() - hold.velocity
    yaw, pitch = demo.pointing()
    moved = {
        LEFT_Y: change[0],  # 上 → 前进
        LEFT_X: -change[1],  # 右 → 往右（vy 向左为正）
        RIGHT_X: hold.yaw - yaw,  # 右 → 枪管往右（yaw 左转为正）
        RIGHT_Y: hold.pitch - pitch,  # 上 → 抬头（俯仰低头为正）
    }[hold.stick] * hold.sign
    name = STICKS[hold.stick]
    ok = moved > 0.1
    counts[name][0] += ok
    counts[name][1] += 1
    unit = "m/s" if hold.stick in (LEFT_X, LEFT_Y) else "rad"
    text = f"{demo.t:6.1f}s 推{name}{'正' if hold.sign > 0 else '负'} {demo.t - hold.start:.1f} s，同向变化 {moved:+.2f} {unit}"
    print(text)
    if not ok:
        failures.append(text)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--port", help="MC02 的串口，默认按 USB ID 自动找")
    parser.add_argument("--replay", type=Path, help="回放录下的字节")
    parser.add_argument("--start", type=float, default=0.0, help="从第几秒开始回放")
    parser.add_argument("--seconds", type=float, help="回放多久，默认到文件末尾")
    parser.add_argument(
        "--check",
        action="store_true",
        help="不开窗口，核对行为；不给 --replay 就用内置剧本",
    )
    parser.add_argument(
        "--spin", action="store_true", help="不再需要：固件已把小陀螺绑到底盘拨杆的下档"
    )
    parser.add_argument("--sil", help="test_sentry_sil 的路径")
    parser.add_argument(
        "--law", choices=("P", "L"), default="P", help="轮速 PID 或 LADRC"
    )
    parser.add_argument(
        "--no-link", action="store_true", help="不分板：底盘直接收仲裁的指令"
    )
    parser.add_argument(
        "--link-loss", type=float, default=0.0, help="板间链路每帧丢掉的概率"
    )
    real.add_arguments(parser)
    args = parser.parse_args()
    path = sim.find_sil(args.sil)
    source = (
        Replay(args.replay, args.start)
        if args.replay
        else Scripted() if args.check else Live(args.port)
    )
    link = None if args.no_link else Faults(loss=args.link_loss, seed=args.seed)
    if link is not None and isinstance(source, Scripted):
        link.cuts.append(source.cut)
    try:
        demo = RemoteDemo(
            path,
            args.law,
            real.create("sentry", args.ideal, args.seed),
            source,
            link,
            real.create("sentry", args.ideal, args.seed + 1),
        )
        try:
            if args.check:
                return check(demo, args.seconds or source.duration)
            return interactive(demo)
        finally:
            demo.sil.close()
    finally:
        source.close()


if __name__ == "__main__":
    sys.exit(main())

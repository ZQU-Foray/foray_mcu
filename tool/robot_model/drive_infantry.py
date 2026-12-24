#!/usr/bin/env python3
"""用真遥控器开仿真里的步兵：遥控器 → 接收机 → DM-MC02 透传固件 → USB → 固件的 C++ 逻辑 → MuJoCo。

C++（test_infantry_sil 的遥控模式）跑固件的 Remote、Arbiter、SafetyGate、FoldGimbal、SwerveChassis，
通道标定与拨杆绑定是步兵云台 profile 的快照。云台板、底盘板各一个进程，中间走固件的板间链路（board_pair.py），
--no-link 换回一个进程、底盘直接收指令。分板时云台四个关节走模拟 CAN 与 DjiMotor，参数是 profile 的默认
（PID、3 N·m）。没有经过：达妙一拖四的真实行为、板上的任务时序、485 的收发切换。

    python tool/robot_model/drive_infantry.py                      # 自动找 MC02 的串口，打开窗口
    python tool/robot_model/drive_infantry.py --replay capture.txt # 回放录下的字节（sbus_source.py 录）
    python tool/robot_model/drive_infantry.py --check              # 不开窗口、不用遥控器：按内置剧本核对
    python tool/robot_model/drive_infantry.py --link-loss 0.05     # 板间链路丢 5% 的帧

操作同哨兵（drive_sentry.py），另外第四个拨杆上档展开、下档收起；小陀螺要先展开。
内置剧本在哨兵的基础上加了：展开 → 小陀螺 → 跟随 → 收起，--check 核对展开后批准小陀螺、收起时拒绝；
收起时右摇杆 x 转大 yaw 的朝向、底盘跟随过来（收纳航向保持），核对底盘转起来、大 yaw 不出收纳窗口、小 yaw 留在零位。
默认加上关节摩擦、力矩延迟、量化与陀螺噪声（realism.py），--ideal 关掉。窗口里点 Reset 相当于整车断电重启。
"""

from __future__ import annotations

import argparse
import math
import sys
from dataclasses import dataclass
from pathlib import Path

import demo_infantry as sim
import drive_sentry as common
import mujoco
import numpy as np
import realism as real
from board_pair import INFANTRY, BoardPair, Faults, Process
from sbus_source import Live, Replay, Scripted

IDLE = sim.Request(False, 0, 0.0, 0.0)  # 遥控模式不用这一部分输入
# 撞块：模型文件里没有限位，断电时枪管会一直垂下去，这里补上。范围取 profile 的机构范围，两头各放宽一点；
# pitch 是收起、展开两种形态的并集（形态之间的范围由姿态管理管）
STOPS = {
    "small_yaw": (-0.65, 0.65),
    "fold_motor": (-0.05, 2.69),  # 上限在输出死点（154.36°）之前，同报告的要求
    "pitch": (-1.8, 0.5),
}
PITCH_RATIO = 48 / 22
DEPLOYED, STOWED = 2, 0


@dataclass
class Assembly:
    """实车是怎么装的：固件不知道，要靠标定找回来。

    云台：电机角 = 零点 + 方向 × 减速比 × 关节角（pitch 经 22T:48T，其余 1:1）。
    底盘：wheels[k]、steers[k] 是电调 ID k + 1 实际装在哪个模块上；舵的电机角 = 零位 + 方向 × 舵角，轮只有方向。
    """

    direction: dict[str, int]
    zero: dict[str, float]
    wheels: tuple[str, ...]
    steers: tuple[str, ...]

    @staticmethod
    def ratio(joint: str) -> float:
        return PITCH_RATIO if joint == "pitch" else 1.0

    def motor(self, joints, values: list[float]) -> list[float]:
        """关节坐标的角度、角速度 → 电机坐标；车轮、舵按电调 ID 排。"""
        count = len(joints)
        angle, rate = dict(zip(joints, values)), dict(zip(joints, values[count:]))
        if joints[0] in sim.GIMBAL:
            order = list(joints)
        else:
            order = [*self.wheels, *self.steers]
        return [
            self.zero.get(j, 0.0) + self.direction[j] * self.ratio(j) * angle[j]
            for j in order
        ] + [self.direction[j] * self.ratio(j) * rate[j] for j in order]

    def joint(self, slot: str, torque: float) -> tuple[str, float]:
        """第几路电机的力矩 → 实际转的关节与关节侧力矩。"""
        name = slot
        if slot.startswith("wheel_"):
            name = self.wheels[int(slot[-1]) - 1]
        elif slot.startswith("steer_"):
            name = self.steers[int(slot[-1]) - 1]
        return name, self.direction[name] * self.ratio(name) * torque


class RemoteDemo(sim.Demo):
    def __init__(
        self,
        sil_path: Path,
        group: str,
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
        super().__init__(sil_path, group, "truth", model=model, realism=realism)
        for joint, stops in STOPS.items():
            index = self.model.joint(joint).id
            self.model.jnt_limited[index] = 1
            self.model.jnt_range[index] = stops
        self.status_dt = common.STATUS_DT
        self.status = common.Status.parse(self.sil.ask("remote"))
        self.next_status = 0.0
        # 折叠与小陀螺：剧本里要看到"展开后批准小陀螺"和"收起时拒绝"
        self.deployed_spin = 0.0
        self.stowed_spin = 0.0
        self.deployed_seen = False
        # 收纳航向保持：收起时右摇杆 x 转大 yaw 的朝向，底盘跟随；|θ|、|小 yaw| 最多多少
        self.stowed_extent = [0.0, 0.0]
        self.stowed_turn = 0.0

    def start_sil(self) -> Process | BoardPair:
        if self.link is not None:
            return BoardPair(
                self.sil_path, f"{self.group} truth", self.link, self.setup, INFANTRY
            )
        setup = (self.setup or {}).get("gimbal", ()) + (self.setup or {}).get(
            "chassis", ()
        )
        return Process(self.sil_path, f"{self.group} truth remote", "ok 44", setup)

    def sense(self, joints) -> list[float]:
        values = super().sense(joints)
        return values if self.assembly is None else self.assembly.motor(joints, values)

    def drive(self, joint: str, actuator: str, torque: float) -> None:
        if self.assembly is not None:
            joint, torque = self.assembly.joint(joint, torque)
            actuator = sim.ACTUATOR.get(joint, joint)
        super().drive(joint, actuator, torque)

    def velocity(self) -> np.ndarray:
        """物理模型里底盘的速度，换到云台系（大 yaw 系）：vx 向前、vy 向左；wz 逆时针。"""
        vx, vy, wz = self.chassis_velocity()
        c, s = math.cos(self.q("big_yaw")), math.sin(self.q("big_yaw"))
        return np.array([c * vx + s * vy, -s * vx + c * vy, wz])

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
            self.status = common.Status.parse(self.sil.ask("remote"))
        _, _, wz = self.chassis_velocity()
        if reply.fold == DEPLOYED:
            self.deployed_seen = True
            if reply.mode == sim.SPIN:
                self.deployed_spin = max(self.deployed_spin, abs(wz))
        elif reply.fold == STOWED and self.status.switches[1] == 3:
            self.stowed_spin = max(self.stowed_spin, float(reply.mode == sim.SPIN))
        # 收纳航向保持：收起、空闲、正在出力
        if reply.fold == STOWED and reply.stage == 0 and reply.valid:
            self.stowed_extent[0] = max(
                self.stowed_extent[0], abs(sim.wrap(self.q("big_yaw")))
            )
            # 小 yaw 只看底盘在转的时候：使能后小 yaw 从掉电时漂到的位置回中，那段不算
            if reply.mode == sim.FOLLOW and abs(wz) > 0.3:
                self.stowed_extent[1] = max(
                    self.stowed_extent[1], abs(self.q("small_yaw"))
                )
            if reply.mode == sim.FOLLOW:
                self.stowed_turn = max(self.stowed_turn, abs(wz))
        return reply

    def describe(self) -> str:
        s, r = self.status, self.reply
        assert r is not None
        vx, vy, wz = self.velocity()
        yaw, pitch = self.pointing()
        sticks = " ".join(f"{n}{v:+.2f}" for n, v in zip(common.STICKS, s.sticks))
        return (
            f"{self.t:6.1f}s 遥控{'连着' if s.connected else '断开'} "
            f"运行{common.POSITIONS[s.switches[0]]} 底盘{common.POSITIONS[s.switches[1]]} "
            f"安全门{'放开' if all(s.gates) else '锁住'} {sim.FOLD_NAMES[r.fold]} "
            f"{sim.MODE_NAMES[r.mode]} | {sticks} | "
            f"前{vx:+.2f} 左{vy:+.2f} m/s 转{wz:+.2f} rad/s | "
            f"枪管 yaw{math.degrees(yaw):+7.1f}° 俯仰{math.degrees(pitch):+6.1f}°"
        )


def check(demo: RemoteDemo, seconds: float, fold: bool) -> int:
    """哨兵的核对（推杆方向、锁住不出力、断开与重新确认、链路），再加折叠与小陀螺的联锁。"""
    failures = common.check(demo, seconds)
    if fold:
        problems = []
        if not demo.deployed_seen:
            problems.append("第四个拨杆上档，云台没有展开")
        elif demo.deployed_spin < 1.0:
            problems.append(f"展开后小陀螺转得太慢：{demo.deployed_spin:.2f} rad/s")
        if demo.stowed_spin:
            problems.append("收起时批准了小陀螺")
        if demo.stowed_turn < 0.5:
            problems.append(
                f"收起时推右摇杆 x，底盘没跟着转起来：{demo.stowed_turn:.2f} rad/s"
            )
        if demo.stowed_extent[0] > sim.STOWED_WINDOW + 0.02:
            problems.append("收纳航向保持时大 yaw 超出了收纳窗口")
        if demo.stowed_extent[1] > sim.STOWED_SMALL_LIMIT:
            problems.append("收纳航向保持时小 yaw 离开了零位")
        print(
            f"展开后小陀螺最快 {demo.deployed_spin:.2f} rad/s；收起时请求小陀螺"
            f"{'被批准' if demo.stowed_spin else '被拒绝'}；收起时底盘跟着转最快 {demo.stowed_turn:.2f} rad/s，"
            f"|θ| 最多 {math.degrees(demo.stowed_extent[0]):.2f}°、"
            f"小 yaw 离零位最多 {math.degrees(demo.stowed_extent[1]):.2f}°"
        )
        for problem in problems:
            print("失败：" + problem)
        failures = failures or int(bool(problems))
    return failures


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
    parser.add_argument("--sil", help="test_infantry_sil 的路径")
    parser.add_argument(
        "--group",
        choices=("PL", "P", "L"),
        default="PL",
        help="底盘控制律：PL 是 profile 的默认（舵 LADRC、轮 PID）",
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
    scripted = args.check and not args.replay
    source = (
        Replay(args.replay, args.start)
        if args.replay
        else Scripted(fold=True) if args.check else Live(args.port)
    )
    link = None if args.no_link else Faults(loss=args.link_loss, seed=args.seed)
    if link is not None and isinstance(source, Scripted):
        link.cuts.append(source.cut)
    try:
        demo = RemoteDemo(
            path,
            args.group,
            real.create("infantry", args.ideal, args.seed),
            source,
            link,
            real.create("infantry", args.ideal, args.seed + 1),
        )
        try:
            if args.check:
                return check(demo, args.seconds or source.duration, scripted)
            return common.interactive(demo)
        finally:
            demo.sil.close()
    finally:
        source.close()


if __name__ == "__main__":
    sys.exit(main())

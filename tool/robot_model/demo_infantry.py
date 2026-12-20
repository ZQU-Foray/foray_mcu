#!/usr/bin/env python3
"""步兵整车模型的演示：云台动起来、底盘平移与小陀螺，在 MuJoCo 窗口里实时看。

控制都是演示用的简单写法（不是固件里的控制律）：
- 云台：各关节 PD + 重力前馈（前馈取 MuJoCo 算的平衡力矩，与 kinematics::SerialChain 算的一致）；
  折叠的目标先按四连杆换成电机角，再对电机做 PD；pitch 随折叠反转，枪管保持水平再上下点头；
- 底盘：舵轮逆解（就近转舵、超过 90° 就反转轮子），舵 PD、轮速比例控制。

一个循环 30 s：
  0–10 s  底盘不动；大 yaw、小 yaw 摆动，折叠抬起再收回，pitch 点头
  10–20 s 底盘画圆平移（车头朝向不变），云台慢摆
  20–30 s 小陀螺 4 rad/s，大 yaw 反转，枪管保持朝世界系 +x

用法：
    python tool/robot_model/demo_infantry.py            # 打开窗口（关掉窗口结束）
    python tool/robot_model/demo_infantry.py --check    # 不开窗口，跑一个循环，打印底盘位移与跟踪误差
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

from export_gimbal import four_bar_config
from linkage import four_bar

HERE = Path(__file__).resolve().parent
OUT = HERE / "infantry"
CYCLE_S = 30.0
MODULES = (1, 2, 3, 4)
GIMBAL_GAINS = {  # 关节：(kp, kd)，关节侧
    "big_yaw": (40.0, 3.0),
    "small_yaw": (25.0, 1.0),
    "fold_motor": (25.0, 0.8),
    "pitch": (30.0, 0.8),
}
# 经滑环连续转的关节：误差按 (−π, π] 折算，走最近的方向（否则小陀螺转了几圈后，
# 目标一换就会把累计的圈数以最大力矩倒转回去）
CONTINUOUS = ("big_yaw",)
STEER_GAINS = (8.0, 0.15)
WHEEL_GAIN = 1.5


def wrap(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


class Demo:
    def __init__(self) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(OUT / "infantry.xml"))
        self.data = mujoco.MjData(self.model)
        info = json.loads((OUT / "model.json").read_text(encoding="utf-8"))
        geometry = info["geometry"]["modules"]
        self.positions = {
            i: np.array(geometry[str(i)]["steer_axis_xy_m"]) for i in MODULES
        }
        self.radius = float(
            np.mean([geometry[str(i)]["wheel_radius_m"] for i in MODULES])
        )
        # 折叠：折叠角 → 电机角（工作段里单调，插值）
        o2, a, b, o4 = four_bar_config(info)["points"]
        sweep = four_bar(o2, a, b, o4)
        motor, fold = -sweep["input"], -sweep["output"]
        ratio = np.gradient(fold, motor)
        centre = int(np.argmin(np.abs(motor)))
        low = high = centre
        while low > 0 and ratio[low - 1] > 0.05:
            low -= 1
        while high < len(motor) - 1 and ratio[high + 1] > 0.05:
            high += 1
        # np.interp 要求自变量递增：按折叠角排序（扫描是按输入角排的，折叠角在这一段里递减）
        order = np.argsort(fold[low : high + 1])
        self.fold_table = (fold[low : high + 1][order], motor[low : high + 1][order])
        assert np.all(np.diff(self.fold_table[0]) > 0), "折叠角在工作段里应单调"
        self.fold_target = 0.0
        self.nod_target = 0.0
        self.chassis = self.model.body("chassis").id
        self.yaw_unwrapped = 0.0
        self.last_yaw = 0.0
        self.last_targets: dict[str, float] | None = None
        self.last_time = 0.0
        self.spin_start_yaw: float | None = None
        self.big_offset = 0.0
        self.last_big = 0.0
        mujoco.mj_forward(self.model, self.data)

    # ------------------------------------------------------------------ 读写
    def q(self, joint: str) -> float:
        return float(self.data.qpos[self.model.jnt_qposadr[self.model.joint(joint).id]])

    def v(self, joint: str) -> float:
        return float(self.data.qvel[self.model.jnt_dofadr[self.model.joint(joint).id]])

    def bias(self, joint: str) -> float:
        return float(
            self.data.qfrc_bias[self.model.jnt_dofadr[self.model.joint(joint).id]]
        )

    def actuate(self, actuator: str, torque: float) -> None:
        index = self.model.actuator(actuator).id
        low, high = self.model.actuator_ctrlrange[index]
        self.data.ctrl[index] = float(np.clip(torque, low, high))

    def chassis_yaw(self) -> float:
        w, x, y, z = self.data.xquat[self.chassis]
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        delta = (yaw - self.last_yaw + math.pi) % (2 * math.pi) - math.pi
        self.yaw_unwrapped += delta
        self.last_yaw = yaw
        return self.yaw_unwrapped

    # ------------------------------------------------------------------ 目标
    def targets(self, t: float, chassis_yaw: float):
        """返回 云台目标 {关节: 角}、底盘速度 (vx, vy, wz)（车体系）。"""
        phase = t % CYCLE_S
        fold = 0.0
        pitch_nod = 0.0
        if phase < 20.0 and self.spin_start_yaw is not None:
            # 刚从小陀螺出来：大 yaw 停在"保持朝向"的角上，与相对车头 0 差一个不到半圈的余数，
            # 下一段开头 3 s 把它平滑衰减掉（误差按整圈折算，所以只走这个余数）
            self.big_offset = wrap(self.last_big)
            self.spin_start_yaw = None
        if phase < 10.0:
            s = phase / 10.0
            big = 0.8 * math.sin(2 * math.pi * s)
            small = 0.6 * math.sin(4 * math.pi * s)
            fold = 0.85 * math.sin(math.pi * s) ** 2  # 抬起再收回（锁止位约 1.07 rad）
            pitch_nod = 0.25 * math.sin(6 * math.pi * s)
            velocity = (0.0, 0.0, 0.0)
        elif phase < 20.0:
            s = (phase - 10.0) / 10.0
            big = 0.3 * math.sin(2 * math.pi * s)
            small = 0.0
            fold = 0.4 * math.sin(math.pi * s)
            angle = 2 * math.pi * s
            velocity = (0.8 * math.cos(angle), 0.8 * math.sin(angle), 0.0)
        else:
            # 小陀螺：大 yaw 反着转，让枪管保持进入小陀螺时的世界朝向
            small = 0.0
            fold = 0.3 * math.sin(math.pi * (phase - 20.0) / 10.0)
            if self.spin_start_yaw is None:
                self.spin_start_yaw = chassis_yaw
            big = -(chassis_yaw - self.spin_start_yaw)
            ramp = min(1.0, (phase - 20.0) / 1.5) * min(1.0, (CYCLE_S - phase) / 1.5)
            velocity = (0.0, 0.0, 4.0 * ramp)
        if phase < 20.0:
            decay = min(1.0, phase / 3.0)
            big += self.big_offset * (1.0 - decay * decay * (3.0 - 2.0 * decay))
        self.last_big = big
        motor = float(np.interp(fold, *self.fold_table))
        self.fold_target, self.nod_target = fold, pitch_nod
        # pitch 与折叠同轴向：pitch = −折叠 时枪管保持水平
        targets = {
            "big_yaw": big,
            "small_yaw": small,
            "fold_motor": motor,
            "pitch": -fold + pitch_nod,
        }
        return targets, velocity

    # ------------------------------------------------------------------ 控制
    @staticmethod
    def difference(joint: str, first: float, second: float) -> float:
        delta = first - second
        return wrap(delta) if joint in CONTINUOUS else delta

    def control(self, t: float) -> dict:
        yaw = self.chassis_yaw()
        targets, (vx, vy, wz) = self.targets(t, yaw)
        errors = {}
        # 目标的角速度（数值微分）当速度前馈，D 项作用在速度误差上
        dt = t - self.last_time
        rates = {
            joint: (
                float(
                    np.clip(
                        self.difference(joint, targets[joint], self.last_targets[joint])
                        / dt,
                        -8,
                        8,
                    )
                )
                if self.last_targets is not None and dt > 0
                else 0.0
            )
            for joint in GIMBAL_GAINS
        }
        self.last_targets, self.last_time = targets, t
        for joint, (kp, kd) in GIMBAL_GAINS.items():
            error = self.difference(joint, targets[joint], self.q(joint))
            errors[joint] = error
            actuator = {"fold_motor": "fold"}.get(joint, joint)
            feedforward = self.bias(joint) if joint != "fold_motor" else 0.0
            self.actuate(
                actuator, kp * error + kd * (rates[joint] - self.v(joint)) + feedforward
            )
        # 舵轮逆解
        for i in MODULES:
            x, y = self.positions[i]
            mx, my = vx - wz * y, vy + wz * x
            speed = math.hypot(mx, my)
            steer = self.q(f"steer_{i}")
            if speed > 0.02:
                target = math.atan2(my, mx)
                delta = (target - steer + math.pi) % (2 * math.pi) - math.pi
                if abs(delta) > math.pi / 2:  # 反转轮子，舵少转半圈
                    delta -= math.copysign(math.pi, delta)
                    speed = -speed
            else:
                delta, speed = 0.0, 0.0
            kp, kd = STEER_GAINS
            self.actuate(f"steer_{i}", kp * delta - kd * self.v(f"steer_{i}"))
            # 轮关节的正向沿舵向 +x 滚动（--check 实测）
            wheel_target = speed / self.radius
            self.actuate(
                f"wheel_{i}", WHEEL_GAIN * (wheel_target - self.v(f"wheel_{i}"))
            )
        # 直接核对机构的结果：折叠角，以及枪管相对底盘的仰角（折叠 + pitch）
        errors["fold"] = self.fold_target - self.q("fold")
        errors["fold+pitch"] = self.nod_target - (self.q("fold") + self.q("pitch"))
        return errors

    def step(self, t: float) -> dict:
        errors = self.control(t)
        mujoco.mj_step(self.model, self.data)
        return errors


def check() -> int:
    demo = Demo()
    dt = demo.model.opt.timestep
    start = demo.data.xpos[demo.chassis].copy()
    worst: dict[str, float] = {}
    marks = {}
    fastest: dict[str, float] = {}
    residual = 0.0
    equality = demo.model.eq("four_bar").id
    t = 0.0
    # 跑两个循环：循环接缝（30 s）与第二次进小陀螺（50 s）都要过
    while t < 2 * CYCLE_S:
        errors = demo.step(t)
        t += dt
        if t > 1.0:
            for joint, error in errors.items():
                worst[joint] = max(worst.get(joint, 0.0), abs(error))
            for joint in GIMBAL_GAINS:
                fastest[joint] = max(fastest.get(joint, 0.0), abs(demo.v(joint)))
            rows = demo.data.efc_id[: demo.data.nefc] == equality
            types = (
                demo.data.efc_type[: demo.data.nefc]
                == mujoco.mjtConstraint.mjCNSTR_EQUALITY
            )
            if np.any(rows & types):
                residual = max(
                    residual,
                    float(
                        np.abs(demo.data.efc_pos[: demo.data.nefc][rows & types]).max()
                    ),
                )
        for mark in (10.0, 12.5, 20.0, 30.0, 50.0, 60.0):
            if mark not in marks and t >= mark - dt / 2:
                marks[mark] = (
                    demo.data.xpos[demo.chassis].copy() - start,
                    demo.yaw_unwrapped,
                )
    for mark, (position, yaw) in marks.items():
        print(
            f"t = {mark:4.1f} s：底盘位移 ({position[0]:+.3f}, {position[1]:+.3f}, "
            f"{position[2]:+.3f}) m，车头 {math.degrees(yaw):+.0f}°"
        )
    for joint, value in worst.items():
        print(f"{joint:10s} 最大跟踪误差 {math.degrees(value):5.1f}°")
    for joint, value in fastest.items():
        print(f"{joint:10s} 最大角速度 {value:5.2f} rad/s")
    print(f"四连杆闭环约束最大残差 {residual * 1000:.3f} mm")
    return 0


def interactive() -> int:
    from mujoco import viewer

    demo = Demo()
    dt = demo.model.opt.timestep
    with viewer.launch_passive(demo.model, demo.data) as handle:
        handle.cam.lookat[:] = demo.data.xpos[demo.chassis]
        handle.cam.distance = 1.6
        handle.cam.azimuth = 135
        handle.cam.elevation = -20
        handle.opt.geomgroup[:] = [1, 1, 0, 0, 0, 0]
        wall_start = time.perf_counter()
        t = 0.0
        while handle.is_running():
            target = time.perf_counter() - wall_start
            while t < target:
                demo.step(t)
                t += dt
            handle.cam.lookat[:] = demo.data.xpos[demo.chassis]
            handle.sync()
            time.sleep(1 / 60)
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    return check() if args.check else interactive()


if __name__ == "__main__":
    sys.exit(main())

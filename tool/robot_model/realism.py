"""给 MuJoCo 整车加上理想模型没有的东西：关节摩擦、力矩延迟、编码器与转速的量化、陀螺噪声。

两台车的演示、遥控仿真与辨识盲测共用。数值尽量取自实测，没有实测的标"假设"，上车辨识后在这里改：

| 项 | 数值 | 来源 |
|---|---|---|
| 轮摩擦、延迟 | 库仑 0.087–0.185 N·m，黏滞 0.16–0.28，2 拍 | test/data/chassis（步兵架空）；哨兵同型电机，假设相同 |
| 舵摩擦、延迟 | 库仑 0.11–0.15 N·m，黏滞 0.015，1 拍 | 同上，3 号舵取理顺线缆后的值 |
| 云台摩擦 | 库仑 0.09 N·m，黏滞 0.02 | 2026-11-06 旧两轴云台的 DM-J4310；新机构与同步带是假设 |
| 云台延迟 | 4 拍 | 旧云台 pitch 实测约 4.2 ms；一拖四固件是假设 |
| 陀螺噪声 | 每个样本 0.065 rad/s，拍间不相关 | test/data/imu：0.057–0.071 rad/s，功率几乎全在 500 Hz 以上 |
| 姿态噪声、IMU 延迟 | 0.0002 rad，1 拍 | 假设 |

轮的黏滞只在 5 rad/s 以内测过，更快时按 5 rad/s 的值封顶，不往外推。
没有做的：齿隙、同步带弹性、丢帧、电流环动态、陀螺零偏与姿态漂移。
"""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass

import mujoco
import numpy as np

ENCODER_LSB = 2.0 * math.pi / 8192.0
RPM = 2.0 * math.pi / 60.0
WHEEL_GEAR = 268.0 / 17.0  # 轮电机的转速按转子 1 rpm 量化
DRAG_SPEED_LIMIT = 5.0  # rad/s
GYRO_NOISE = 0.065  # rad/s
ATTITUDE_NOISE = 0.0002  # rad
IMU_DELAY = 1  # 拍


@dataclass(frozen=True)
class Effect:
    """一个关节的非理想项，都在关节侧。"""

    coulomb: float  # N·m
    viscous: float  # N·m·s/rad
    delay: int  # 拍，力矩晚多久生效
    encoder: float = ENCODER_LSB
    speed: float = RPM


GIMBAL = Effect(0.09, 0.02, 4)
WHEEL_FRICTION = ((0.122, 0.24), (0.185, 0.16), (0.087, 0.20), (0.154, 0.28))
STEER_FRICTION = ((0.135, 0.015), (0.113, 0.015), (0.154, 0.015), (0.154, 0.015))
WHEELS = {
    f"wheel_{i}": Effect(
        fc, b, 2, encoder=ENCODER_LSB / WHEEL_GEAR, speed=RPM / WHEEL_GEAR
    )
    for i, (fc, b) in enumerate(WHEEL_FRICTION, 1)
}
STEERS = {f"steer_{i}": Effect(fc, b, 1) for i, (fc, b) in enumerate(STEER_FRICTION, 1)}
ROBOTS = {
    "sentry": {**{j: GIMBAL for j in ("big_yaw", "small_yaw", "pitch")}, **WHEELS},
    "infantry": {
        **{j: GIMBAL for j in ("big_yaw", "small_yaw", "fold_motor", "pitch")},
        **WHEELS,
        **STEERS,
    },
}


def quantize(value: float, step: float) -> float:
    return round(value / step) * step


class Realism:
    """一台车的非理想项。同一个种子给同样的噪声。

    测量经 position、velocity、imu 出去，力矩经 torque 进来，每拍各调一次；apply 每拍在积分前调。
    """

    def __init__(
        self, effects: dict[str, Effect], seed: int = 1, gyro_noise: float = GYRO_NOISE
    ) -> None:
        self.effects = effects
        self.gyro_noise = gyro_noise
        self.rng = np.random.default_rng(seed)
        self.dofs: dict[str, int] = {}
        self.reset()

    def attach(self, model: mujoco.MjModel) -> None:
        """库仑摩擦交给 MuJoCo 的约束求解（静止时真的能卡住），黏滞由 apply 加。"""
        for joint, effect in self.effects.items():
            self.dofs[joint] = int(model.jnt_dofadr[model.joint(joint).id])
            model.dof_frictionloss[self.dofs[joint]] = effect.coulomb

    def reset(self) -> None:
        self.torques = {
            joint: deque([0.0] * effect.delay) for joint, effect in self.effects.items()
        }
        self.samples: deque[tuple[np.ndarray, np.ndarray]] = deque()

    def position(self, joint: str, value: float) -> float:
        return quantize(value, self.effects[joint].encoder)

    def velocity(self, joint: str, value: float) -> float:
        return quantize(value, self.effects[joint].speed)

    def torque(self, joint: str, value: float) -> float:
        queue = self.torques[joint]
        queue.append(value)
        return queue.popleft()

    def gyro(self, value: np.ndarray) -> np.ndarray:
        return value + self.rng.normal(0.0, self.gyro_noise, np.shape(value))

    def imu(
        self, attitude: np.ndarray, gyro: np.ndarray
    ) -> tuple[np.ndarray, np.ndarray]:
        half = 0.5 * self.rng.normal(0.0, ATTITUDE_NOISE, 3)
        noisy = np.zeros(4)
        mujoco.mju_mulQuat(noisy, attitude, np.array([1.0, *half]))
        self.samples.append((noisy / np.linalg.norm(noisy), self.gyro(gyro)))
        # 刚开始还没有旧样本，先给最早的一个
        return (
            self.samples.popleft() if len(self.samples) > IMU_DELAY else self.samples[0]
        )

    def apply(self, data: mujoco.MjData) -> None:
        for joint, effect in self.effects.items():
            dof = self.dofs[joint]
            rate = float(np.clip(data.qvel[dof], -DRAG_SPEED_LIMIT, DRAG_SPEED_LIMIT))
            data.qfrc_applied[dof] = -effect.viscous * rate


def create(robot: str, ideal: bool = False, seed: int = 1) -> Realism | None:
    return None if ideal else Realism(ROBOTS[robot], seed)


def add_arguments(parser) -> None:
    parser.add_argument(
        "--ideal",
        action="store_true",
        help="关掉摩擦、延迟、量化与噪声（默认加，数值见 realism.py）",
    )
    parser.add_argument("--seed", type=int, default=1, help="噪声的种子")

"""哨兵（全向轮底盘 + 大 yaw + 小 yaw + pitch，无折叠）的建模约定。

与步兵不同，哨兵的导出按子装配合并网格（每个 link 一个 STL），并且带 SolidWorks 算的质量与惯量，
所以不做逐零件归属与密度估计：质量、质心、惯量直接用导出值，关节轴从相邻两块网格的接触处量。

负责人 2026-12-21 确认：CAD 的 +y 是车头；关节零位是大小 yaw 朝前、pitch 水平；导出质量基本可信，电池（750 g，
在底盘）已含在底盘质量里；轮 link 含 M3508；三个云台关节都是 DM-J4310 经同步带 48T:48T（1:1）。
仍写着"待核对"的取值是假设，见 README 的"待核对（哨兵）"。
"""

from __future__ import annotations

MODULES = (1, 2, 3, 4)  # 与固件的电调 ID 同序：左前 1、左后 2、右后 3、右前 4

# 导出里的 link 名 → 刚体名（相同）。刚体树：名字 → (父刚体, 关节名, 关节类型)
BODIES: dict[str, tuple[str | None, str | None, str | None]] = {
    "chassis": (None, None, None),
    "wheel_1": ("chassis", "wheel_1", "hinge"),
    "wheel_2": ("chassis", "wheel_2", "hinge"),
    "wheel_3": ("chassis", "wheel_3", "hinge"),
    "wheel_4": ("chassis", "wheel_4", "hinge"),
    "big_yaw": ("chassis", "big_yaw", "hinge"),
    "small_yaw": ("big_yaw", "small_yaw", "hinge"),
    "pitch": ("small_yaw", "pitch", "hinge"),
}

# ---- 坐标：CAD 的 +y 是车头、+z 向上（负责人确认）。
# 车体系 x 朝车头、y 朝左、z 朝上，原点在大 yaw 轴上、CAD 的 z = 0 处（轮心高度附近）。
CAD_FORWARD = (0.0, 1.0, 0.0)
CAD_UP = (0.0, 0.0, 1.0)

# ---- 关节在 CAD 位姿里的角度（q 值）：q = 0 时大小 yaw 朝车头、枪管水平（负责人确认，也是上电出力后的初始姿态）。
# 小 yaw、pitch 的子装配在导出里分别绕 z 转了 0.1355 rad、绕自身横轴转了 0.0574 rad（两者的零件系
# 互相一致，pitch 轴承连线的方向也与 0.1355 相符），取这两个角为 CAD 角度、建模时转回 0；
# 大 yaw 在 CAD 位姿里正对车头（负责人确认；它的零件系差 −0.772 rad 只是建模时的零件朝向）。
CAD_ANGLE_FROM_PART_RPY = {"small_yaw": 2, "pitch": 1}  # 取 visual rpy 的哪一个分量
CAD_ANGLE_SIGN = {
    "small_yaw": 1.0,
    "pitch": -1.0,
}  # pitch 低头为正，零件抬头 0.0574 → q = −0.0574
BIG_YAW_CAD_ANGLE = 0.0

# ---- 全向轮：两排、每排 11 个滚子（从网格的外径随转角的起伏数出）。滚子用椭球近似 ----
ROLLERS_PER_ROW = 11
ROLLER_ROW_SPACING_M = (
    0.021  # 两排滚子中心沿轮轴的间距（网格量）；两排的中点取轮缘最外圈的中点
)
ROLLER_RADIUS_M = 0.0093  # 滚子截面半径（排宽约 18.5 mm）
ROLLER_MASS_KG = 0.004  # 每个滚子（从轮子的导出质量里扣出来）
ROLLER_DAMPING = 2e-5  # 滚子轴承的阻尼，N·m·s/rad，占位

# ---- 电池 750 g，在底盘，已含在导出的底盘质量里（负责人 2026-12-21），不另加 ----

# ---- 传动（关节侧 = 电机侧 × 比）。云台三个关节都是同步带 48T:48T（负责人 2026-12-21） ----
BIG_YAW_RATIO = 1.0
SMALL_YAW_RATIO = 1.0
PITCH_RATIO = 1.0
WHEEL_RATIO = 268 / 17  # 固件 params：M3508 换 268:17

# ---- 电机力矩上限（电机侧，N·m）与转子惯量 ----
MOTOR_PEAK_TORQUE = {"DM_J4310": 7.0, "M3508": 0.3}
GIMBAL_MOTORS = {"big_yaw": "DM_J4310", "small_yaw": "DM_J4310", "pitch": "DM_J4310"}
J4310_OUTPUT_ARMATURE = 0.002  # 同步兵的估计值，待辨识
# M3508（268:17）的转子惯量折到轮轴：步兵架空辨识的 J 减去步兵轮子的模型惯量（约 0.0029），同型号沿用
M3508_268_ARMATURE = 0.0029
GIMBAL_MOTOR_RATIO = {
    "big_yaw": BIG_YAW_RATIO,
    "small_yaw": SMALL_YAW_RATIO,
    "pitch": PITCH_RATIO,
}

# ---- 惯性测量的安装位置（刚体, 车体系下的位置 m）。云台主控在大 yaw 上、外挂陀螺仪在 pitch 上（负责人 2026-12-21）；
# 导出是合并网格，板子的具体位置量不出来，先放在关节附近（角速度与位置无关，只影响加速度计的杆臂） ----
IMU_SITES = {
    "chassis_imu": ("chassis", (0.0, 0.0, 0.03)),
    "gimbal_board_imu": ("big_yaw", (0.0, 0.0, 0.10)),
    "external_gyro": ("pitch", None),  # None：放在 pitch 轴与小 yaw 轴的交点
}

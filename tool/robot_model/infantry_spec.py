"""步兵（折叠舵步）的建模约定：零件归属、关节、材料与外购件质量。

零件归属按"来源 link + 零件名（+ 位置）"写规则，不按导出序号，重新导出后仍然适用。
规则逐条匹配，第一条命中的生效；target 写 "nearest:正则A|正则B" 时，归到同一来源 link 里
离它最近的那个零件所在的刚体（用于两端都接触的轴承、紧固件）。

这里的归属是按零件名与接触关系推出来的（2026-12-19），待负责人与设计者核对，见 README。
"""

from __future__ import annotations

from dataclasses import dataclass

MODULES = (1, 2, 3, 4)


@dataclass(frozen=True)
class Rule:
    link: str  # 来源 link 的正则
    name: str  # 零件名的正则
    target: str  # 刚体名，{i} 换成模块号；或 "nearest:..."
    where: str | None = None  # 可选：对质心（mm）的条件，如 "x < 0"


RULES: tuple[Rule, ...] = (
    # ---- 舵轮模块：wheelset_i → steer_i / wheel_frame_i / wheel_i，6020 定子在车架上 ----
    Rule(r"^wheelset_", r"GM6020", "chassis"),
    Rule(r"^wheelset_", r"轮毂", "wheel_{i}"),
    Rule(r"^wheelset_", r"霍肯连杆轮架|M3508|避震器下端轴套", "wheel_frame_{i}"),
    Rule(r"^wheelset_", r"MF106ZZ|MF85ZZ", "nearest:霍肯连杆_机架|霍肯连杆轮架"),
    Rule(r"^wheelset_", r".", "steer_{i}"),
    # ---- 云台：外挂陀螺仪与它的壳、通信板贴在发射下板上（随 pitch） ----
    Rule(r"^big_yaw$", r"^陀螺仪_|陀螺仪保护外壳|^通信_", "pitch"),
    Rule(r"^big_yaw$", r".", "big_yaw"),
    # big_pitch 里混着小 yaw、折叠臂、四连杆与 pitch 头
    Rule(r"^big_pitch$", r"四连杆_主动杆", "fold_crank"),
    Rule(r"^big_pitch$", r"四连杆_连杆", "fold_coupler"),
    Rule(r"^big_pitch$", r"F695ZZ", "fold_crank", "z < 100"),
    Rule(r"^big_pitch$", r"F695ZZ", "fold"),
    Rule(r"^big_pitch$", r"小pitch支撑件|小pitch传动件_默认", "pitch"),
    Rule(r"^big_pitch$", r"DM_J4310", "pitch", "x < 0"),
    Rule(
        r"^big_pitch$",
        r"连架杆|侧供弹链支撑板|大小pitch轴承座|侧供弹链内板|侧供弹链外板|微型轴承"
        r"|侧供弹链连接件|薄壁深沟球轴承",
        "fold",
    ),
    Rule(r"^big_pitch$", r".", "small_yaw"),
    # pitch 头：48T 从动轮与 pitch 侧的轴承座固定在折叠臂上（电机随 pitch 头转）
    Rule(r"^pitch$", r"从动轮48T|大小pitch轴承座", "fold"),
    Rule(r"^pitch$", r".", "pitch"),
    Rule(r"^chassis$", r".", "chassis"),
)

# 刚体树：名字 → (父刚体, 关节名, 关节类型)。chassis 是根（MuJoCo 里是自由体）。
BODIES: dict[str, tuple[str | None, str | None, str | None]] = {
    "chassis": (None, None, None)
}
for _i in MODULES:
    BODIES[f"steer_{_i}"] = ("chassis", f"steer_{_i}", "hinge")
    BODIES[f"wheel_frame_{_i}"] = (f"steer_{_i}", f"suspension_{_i}", "slide")
    BODIES[f"wheel_{_i}"] = (f"wheel_frame_{_i}", f"wheel_{_i}", "hinge")
BODIES.update(
    {
        "big_yaw": ("chassis", "big_yaw", "hinge"),
        "small_yaw": ("big_yaw", "small_yaw", "hinge"),
        "fold": ("small_yaw", "fold", "hinge"),
        "pitch": ("fold", "pitch", "hinge"),
        "fold_crank": ("small_yaw", "fold_motor", "hinge"),
        "fold_coupler": ("fold_crank", "fold_coupler", "hinge"),
    }
)

# ---- 传动（关节侧 = 电机侧 × 比；齿数负责人 2026-12-19 确认，正负号待上车核对） ----
BIG_YAW_RATIO = 44 / 44  # 4310 → S5M 44T : 44T
SMALL_YAW_RATIO = 44 / 44  # 4310 → S5M 44T : 44T
PITCH_RATIO = 48 / 22  # 4310 随 pitch 头，22T 绕固定在折叠臂（抬升）上的 48T
WHEEL_RATIO = 268 / 17  # M3508 换 268:17 减速箱

# ---- 悬挂（负责人 2026-12-19：弹簧 4 kN/m、行程 13 mm） ----
# 是减震器弹簧本身的刚度与行程，无预压（负责人确认）；CAD 里减震器长度按全伸长。
# 轮心处的刚度由霍肯连杆的杠杆比换算（build 时按网格算）。
SHOCK_SPRING_N_PER_M = 4000.0
SHOCK_STROKE_M = 0.013
SHOCK_PRELOAD_M = 0.0  # 预压缩量，没给，按 0
SUSPENSION_DAMPING = 60.0  # N·s/m（轮心处），负责人也没有数据，占位

# ---- 架空辨识的 J（关节侧，test/data/chassis/README.md），用来补模型里没有的转子惯量 ----
STEER_IDENTIFIED_J = (0.001005, 0.000948, 0.001073, 0.000968)
WHEEL_IDENTIFIED_J = (0.003290, 0.003061, 0.003204, 0.003231)

# ---- 电机力矩上限（关节侧之前的电机侧，N·m；规格值，待核对） ----
MOTOR_PEAK_TORQUE = {"DM_J4310": 7.0, "GM6020": 1.2, "M3508": 0.3}

# DM-J4310 的转子惯量折到它的输出轴（kg·m²）：没有厂家数据，按量级估计，待辨识。
# 不能省：折叠电机这个自由度上只挂着 37 g 的曲柄，没有转子惯量时仿真里的 PD 会高频抖振
J4310_OUTPUT_ARMATURE = 0.002
# 云台关节 → 驱动它的 4310 到关节的传动比（armature 按比的平方折到关节侧）
GIMBAL_MOTOR_RATIO = {
    "big_yaw": BIG_YAW_RATIO,
    "small_yaw": SMALL_YAW_RATIO,
    "fold_motor": 1.0,
    "pitch": PITCH_RATIO,
}

# ---- 材料：零件名前缀 → (材料, 密度 g/cm³)。按实心体积算 ----
MATERIALS: tuple[tuple[str, str, float], ...] = (
    (r"^PL_\d+_CF", "碳纤维板", 1.60),
    (r"^PL_\d+_PMMA", "亚克力", 1.19),
    (r"^PETG_CF", "PETG-CF 打印件（按实心）", 1.30),
    (r"^CNC_", "铝合金", 2.70),
    (r"^ALSQ", "铝方管", 2.70),
    (r"^(PU|PU45A|TPU95A)_", "聚氨酯 / TPU", 1.20),
    (r"^STD_.*(导轮|PU)", "聚氨酯导轮", 1.20),
    (r"^STD_.*皮带", "橡胶同步带", 1.20),
    (r"^STD_铝柱", "铝柱", 2.70),
    (r"^STD_", "钢（标准件）", 7.85),
    (r"电池", "电池（凸包 × 2.0 粗估）", 2.00),
    (r".", "外购件（体积 × 1.5 粗估）", 1.50),
)

# 不计质量的零件（负责人 2026-12-19：四个装甲板忽略不计）
IGNORED_MASS = (r"^新装甲板_",)

# 碳板的面内弹性（舵向"蚊香板"的扭转刚度用；负责人 2026-12-19：按同厚度碳板、性能与其他碳板相同）。
# 仓库里没有碳板的模量数据，按常见 3K 斜纹正交铺层碳板取值
CARBON_PLATE_MODULUS_PA = 60e9
CARBON_PLATE_POISSON = 0.1

# 外购件的质量（g），优先于体积估计。电机是负责人 2026-12-23 称重的实测值
PURCHASED_MASS_G: dict[str, tuple[float, str]] = {
    "RoBoMaster_GM6020_默认": (471.6, "GM6020 实测"),
    # 实测 379.3 g 是电机、268:17 减速箱与 C620 电调的合重。C620 在 CAD 里是单独的零件（随舵转），
    # 按体积估计的 17.7 g 固定下来，电机取差值，两者合计就是实测值
    "RoboMaster_M3508_改268_17__默认": (
        361.6,
        "M3508 + 268:17 减速箱（实测含电调 379.3，减 C620 估计 17.7）",
    ),
    "RoBoMaster_C620电调_无线版": (17.7, "C620 体积估计（含在 M3508 的实测合重里）"),
    "DM_J4310_2EC_默认": (303.3, "DM-J4310-2EC 实测"),
}

# 惯性测量的安装位置：站点名 → (刚体, 零件名正则, 来源 link)
IMU_SITES = {
    "chassis_imu": ("chassis", r"^喵板_", "chassis"),
    "gimbal_board_imu": ("big_yaw", r"^喵板_", "big_yaw"),
    "external_gyro": ("pitch", r"^陀螺仪_", "big_yaw"),
}

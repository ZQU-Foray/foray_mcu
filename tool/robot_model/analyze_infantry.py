#!/usr/bin/env python3
"""步兵整车模型的分析：底盘几何、悬挂轨迹、折叠四连杆、重力矩、惯量、质心与 IMU 位置。

先跑 build_infantry.py 生成 infantry/model.json 与 infantry.xml，再跑本脚本，写
infantry/report.md 与几张图（infantry/report_*.png）。质量是估计值（见 mass_table.csv），
重力矩、惯量、质心随质量表变；几何量（轴线、杆长、轮径）只来自网格，不受质量影响。

用法：
    python tool/robot_model/analyze_infantry.py
"""

from __future__ import annotations

import json
import math
import re
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))

import infantry_spec as spec
from cad_export import CadExport, symmetry_axis
from linkage import (
    angle,
    compression_branch,
    four_bar,
    grashof,
    joint_angle,
    spring_curve,
    suspension,
    wrap,
    xz,
)

HERE = Path(__file__).resolve().parent
OUT = HERE / "infantry"
G = 9.81
PARAMS_HPP = HERE.parents[1] / "config/profiles/infantry_chassis_dm_mc02/params.hpp"


# ----------------------------------------------------------------------------- MuJoCo


class Sim:
    def __init__(self) -> None:
        self.model = mujoco.MjModel.from_xml_path(str(OUT / "infantry.xml"))
        self.data = mujoco.MjData(self.model)

    def dof(self, joint: str) -> int:
        return int(self.model.jnt_dofadr[self.model.joint(joint).id])

    def set(self, values: dict) -> None:
        mujoco.mj_resetData(self.model, self.data)
        for joint, value in values.items():
            self.data.qpos[self.model.jnt_qposadr[self.model.joint(joint).id]] = value
        mujoco.mj_forward(self.model, self.data)

    def gravity(self, joint: str) -> float:
        """静止时保持该关节需要的关节力矩（qfrc_bias，正向与关节同向）。"""
        return float(self.data.qfrc_bias[self.dof(joint)])

    def inertia(self, joint: str) -> float:
        full = np.zeros((self.model.nv, self.model.nv))
        if hasattr(self.data, "qM"):  # MuJoCo 3
            mujoco.mj_fullM(self.model, full, self.data.qM)
        else:  # MuJoCo 4：mj_fullM(m, d, dst)
            mujoco.mj_fullM(self.model, self.data, full)
        index = self.dof(joint)
        return float(full[index, index])

    def com(self) -> np.ndarray:
        return self.data.subtree_com[self.model.body("chassis").id].copy()


# ----------------------------------------------------------------------------- 报告


def table(header, rows) -> str:
    lines = ["| " + " | ".join(header) + " |", "|" + "---|" * len(header)]
    lines += ["| " + " | ".join(str(c) for c in row) + " |" for row in rows]
    return "\n".join(lines)


def mm(value) -> str:
    return f"{value * 1000:.1f}"


def params_value(pattern: str) -> str:
    if not PARAMS_HPP.exists():
        return "?"
    match = re.search(pattern, PARAMS_HPP.read_text(encoding="utf-8"))
    return match.group(1) if match else "?"


def main() -> int:
    model = json.loads((OUT / "model.json").read_text(encoding="utf-8"))
    cad = CadExport(OUT / "cad_export")
    sim = Sim()
    report: list[str] = []
    figures = {}
    say = report.append

    say("# 步兵整车模型分析（自动生成）\n")
    say(
        "> 由 `tool/robot_model/analyze_infantry.py` 生成，不要手改。几何量来自 CAD 网格；"
        "**质量是估计值**（`mass_table.csv`，材料按零件名前缀猜、打印件按实心、外购件多为体积粗估），"
        "凡是带质量的结论（质心、重力矩、惯量）在设计者核对质量表之前只看量级。\n"
    )
    say(
        f"- 来源：`{model['source']}`；估计总质量 **{model['total_mass_kg']:.2f} kg**\n"
    )

    # ---- 底盘几何
    say("## 1. 底盘几何（对照 `infantry_chassis_dm_mc02/params.hpp`）\n")
    rows = []
    for key, m in model["geometry"]["modules"].items():
        offset = np.linalg.norm(m["wheel_center_offset_from_steer_axis_m"])
        rows.append(
            (
                key,
                f"({mm(m['steer_axis_xy_m'][0])}, {mm(m['steer_axis_xy_m'][1])})",
                mm(m["wheel_radius_m"]),
                mm(m["tire_width_m"]),
                mm(offset),
                f"{math.degrees(m['cad_steer_rad']):+.1f}",
            )
        )
    say(
        table(
            (
                "模块",
                "舵轴 x, y（mm）",
                "轮半径（mm）",
                "胎宽（mm）",
                "轮心偏离舵轴（mm）",
                "CAD 舵角（°）",
            ),
            rows,
        )
    )
    module_param = params_value(r"modules\[0\] = \{([0-9.]+)F")
    radius_param = params_value(r"wheel_radius_m = ([0-9.]+)F")
    say(
        f"\n- `params.hpp` 里现在是：模块坐标 ±{module_param} m、轮半径 {radius_param} m"
        "（与上表不同时以上表为准）。"
        "轮半径是 CAD 里包胶的外径，实车按胶的压缩与磨损用直线跑距离复核。\n"
        "- 轮心在舵轴正下方（偏离为 0），舵向转动时接地点不平移，现有舵轮逆解不用加偏置修正。\n"
        "- 模块序号与车体系：CAD 的 +x 是车头（负责人确认），wheelset_1 在 (+x, +y)，"
        "逆时针 1–4，与代码的车体系一致。\n"
    )

    # ---- 舵轮模块
    say("## 2. 舵轮模块\n")
    geometry = model["geometry"]["modules"]["1"]
    body_of = {key: value[1] for key, value in model["assignment"].items()}
    sus = suspension(
        cad,
        "wheelset_1",
        body_of,
        geometry["steer_axis_xy_m"],
        geometry["cad_steer_rad"],
        geometry["wheel_center_m"],
    )
    branch_z, branch_length = compression_branch(sus)
    drift = np.interp(
        branch_z,
        sus["travel_z"][np.argsort(sus["travel_z"])],
        sus["drift_u"][np.argsort(sus["travel_z"])],
    )
    l1, l2, l3, l4 = sus["lengths"]
    spring = model["suspension"]["1"]
    plate = model["spiral_plate"]
    k_plate = plate["stiffness_nm_per_rad"]
    steer_peak = spec.MOTOR_PEAK_TORQUE["GM6020"]
    plate_hz = math.sqrt(k_plate / spec.STEER_IDENTIFIED_J[0]) / (2 * math.pi)
    say(
        "- **舵向传动里串了一块碳板\u201c蚊香板\u201d**（`PL_3_CF_舵向传动蚊香板`）：内盘接 6020 转子，"
        f"外环接舵向传动件，中间只靠 {plate['slots']} 条螺旋槽隔出的细臂相连，是串在 6020 与舵之间的扭簧。"
        "6020 编码器测的是转子角，**舵的实际角度 = 转子角 − 蚊香板的扭转**。\n"
        f"  - 扭转刚度（平面应力有限元，厚 {mm(plate['thickness_m'])} mm，碳板面内模量按 "
        f"{plate['modulus_pa'] / 1e9:.0f} GPa、泊松比 {plate['poisson']:g}）：**{k_plate:.0f} N·m/rad**"
        f"（{k_plate * math.pi / 180:.1f} N·m/°；网格放大一倍时 {plate['coarse_stiffness_nm_per_rad']:.0f}）。"
        "刚度与模量成正比，换了板材按模量比例缩放；\n"
        f"  - 6020 出满 {steer_peak:g} N·m 时扭转 {math.degrees(steer_peak / k_plate):.2f}°；"
        "常用力矩下更小。静差本身不大，影响主要在动态（下一条）；\n"
        f"  - 舵侧惯量按辨识的 {spec.STEER_IDENTIFIED_J[0]:.4f} kg·m²、转子按刚性锁住估，扭转共振约 "
        f"**{plate_hz:.0f} Hz**。舵向环带宽留在它的几分之一以下；架空辨识的扫频若到这一段，"
        "会看到一个共振峰。\n"
        "- **每个模块有霍肯连杆悬挂**（大摇杆、小摇杆、轮架 + 星骏 85 mm 减震器）：轮架连同 M3508"
        f"、轮毂上下浮动。连杆长度：大摇杆 {mm(l1)} mm、轮架上两铰 {mm(l2)} mm、小摇杆 {mm(l3)} mm、"
        f"机架两铰 {mm(l4)} mm。\n"
        f"  - 减震器行程内轮心沿滚动方向漂移 {mm(np.abs(drift[branch_z <= spring['wheel_travel_max_m']]).max())} mm 以内，直线性很好，"
        "不影响舵轮运动学；\n"
        f"  - 减震器：弹簧 {spec.SHOCK_SPRING_N_PER_M / 1000:g} kN/m、行程 {spec.SHOCK_STROKE_M * 1000:g} mm"
        f"（负责人确认是减震器弹簧本身的刚度、无预压；CAD 的 {mm(sus['shock_cad'])} mm 当全伸长）。"
        f"轮心每上移 1 mm 减震器缩短 {spring['lever_range'][0]:.2f} – {spring['lever_range'][1]:.2f} mm，"
        f"所以**轮心总行程 {mm(spring['wheel_travel_max_m'])} mm**，压到底时轮心处的力 "
        f"{spring['force_at_bottom_n']:.1f} N；\n"
        f"  - 四分之一车重 {spring['static_load_n']:.1f} N 下，轮心上移 {mm(spring['static_travel_m'])} mm，"
        f"**只剩 {mm(spring['wheel_travel_max_m'] - spring['static_travel_m'])} mm 就压到底**"
        f"（静载已是压到底的力的 {100 * spring['static_load_n'] / spring['force_at_bottom_n']:.0f}%）。"
        "加速、刹车、过坎时的载荷转移会让悬挂频繁撞到底，等于没有悬挂，还会把冲击直接传到车体与 IMU。"
        "**弹簧偏软，需要换硬弹簧或加预压**，改法见下表；\n"
        f"  - 模型里每个悬挂按静载点线性化：刚度 {spring['stiffness_n_per_m']:.0f} N/m（轮心处），"
        f"行程 0 – {mm(spring['wheel_travel_max_m'])} mm；阻尼不知道，仍是占位 "
        f"{spec.SUSPENSION_DAMPING:g} N·s/m。\n"
        "- **M3508 装在轮毂里**，随悬挂上下动；C620 装在舵体上，随舵转，24 V 与 CAN 经 18 路微型滑环"
        "（电流余量负责人已确认）。\n"
    )
    figures["suspension"] = (branch_z, branch_length, drift, spring)

    # 改法：静载下轮心只用掉 1/3 行程（留 2/3 给载荷转移与过坎）
    unit = spring_curve(sus, 1.0, spec.SHOCK_STROKE_M, 0.0)
    load = spring["static_load_n"]
    sprung = (
        model["total_mass_kg"]
        - sum(
            model["bodies"][f"{b}_{i}"]["mass_kg"]
            for i in spec.MODULES
            for b in ("wheel_frame", "wheel")
        )
    ) / 4
    rows = []
    for share in (1 / 3, 1 / 2):
        z = share * unit["z_max"]
        c = float(np.interp(z, unit["z"], unit["compression"]))
        lever = float(np.interp(z, unit["z"], unit["lever"]))
        lever_end = float(unit["lever"][-1])
        k_new = load / (c * lever)
        preload = load / (spec.SHOCK_SPRING_N_PER_M * lever) - c
        rate_new = k_new * lever**2
        rate_pre = spec.SHOCK_SPRING_N_PER_M * lever**2
        rows.append(
            (
                f"{100 * share:.0f}%（{mm(z)} mm）",
                (
                    f"{k_new / 1000:.1f} kN/m，压到底 "
                    f"{k_new * spec.SHOCK_STROKE_M * lever_end:.0f} N，"
                    f"{math.sqrt(rate_new / sprung) / (2 * math.pi):.1f} Hz"
                ),
                (
                    f"预压 {mm(preload)} mm，压到底 "
                    f"{spec.SHOCK_SPRING_N_PER_M * (spec.SHOCK_STROKE_M + preload) * lever_end:.0f}"
                    f" N，{math.sqrt(rate_pre / sprung) / (2 * math.pi):.1f} Hz"
                ),
            )
        )
    say(
        "\n悬挂的两种改法（四分之一车重 "
        f"{load:.1f} N、每角簧上质量约 {sprung:.1f} kg；频率是簧上质量在轮心刚度上的垂向固有频率，"
        "选阻尼用；不计轮胎）：\n"
    )
    say(table(("静载用掉的行程", "换弹簧（无预压）", "保留 4 kN/m、加预压"), rows))
    say(
        "\n- 加预压的前提是减震器有预压调节或能换更短的限位；预压量要小于弹簧本身允许的压缩余量。\n"
        "- 阻尼没有数据。按临界阻尼的 0.3 估，轮心处约 2 × 0.3 × √(k m)，"
        "换算到减震器要除以杠杆比的平方。\n"
    )
    for key in ("1", "2", "3", "4"):
        k = int(key) - 1
        steer_j = model["bodies"][f"steer_{key}"]["model_axis_inertia_kg_m2"]
        wheel_j = model["bodies"][f"wheel_{key}"]["model_axis_inertia_kg_m2"]
        rotor = (spec.WHEEL_IDENTIFIED_J[k] - wheel_j) / spec.WHEEL_RATIO**2
        say(
            f"- 模块 {key}：舵体 + 悬挂 + 轮绕舵轴，模型 {steer_j:.6f} kg·m²，架空辨识 "
            f"{spec.STEER_IDENTIFIED_J[k]:.6f}（辨识值还含 6020 转子）；"
            f"轮毂 + 胎绕轮轴 {wheel_j:.6f}，辨识 {spec.WHEEL_IDENTIFIED_J[k]:.6f}，"
            f"差值折回电机侧是 3508 转子 {rotor:.2e} kg·m²（模型里记作轮关节的 armature）"
        )
    steer_model = model["bodies"]["steer_1"]["model_axis_inertia_kg_m2"]
    excess = steer_model / spec.STEER_IDENTIFIED_J[0] - 1
    if excess > 0:
        verdict = (
            f"模型（不含 6020 转子）已经比辨识值大 {100 * excess:.0f}%，"
            "说明舵体质量估大了（打印件按实心、材料按名字猜）"
        )
    else:
        verdict = (
            f"模型比辨识值小 {-100 * excess:.0f}%，差值可归于 6020 转子与漏算的零件"
        )
    say(f"\n- 舵向：{verdict}。质量表核对后再比一次，这是检验质量表的一个实测对照。\n")

    # ---- 云台运动链
    say("## 3. 云台运动链（CAD 位姿，基座系）\n")
    bodies = model["bodies"]
    chain = []
    for body, note in (
        (
            "big_yaw",
            f"4310 在底盘上，S5M 44T:44T 同步带，比 {spec.BIG_YAW_RATIO:g}；24 线 2 A 滑环，可整周转",
        ),
        ("small_yaw", f"4310 在大 yaw 上，S5M 44T:44T，比 {spec.SMALL_YAW_RATIO:g}"),
        ("fold", "4310 在小 yaw 上，经四连杆驱动（见第 4 节）"),
        (
            "pitch",
            f"4310 随 pitch 头转，22T 绕折叠臂上固定的 48T，比 {spec.PITCH_RATIO:.4f}",
        ),
    ):
        frame = np.array(bodies[body]["cad_frame"])
        parent = np.array(bodies[bodies[body]["parent"]]["cad_frame"])
        relative = np.linalg.inv(parent) @ frame
        chain.append(
            (
                body,
                bodies[body]["parent"],
                f"({mm(frame[0, 3])}, {mm(frame[1, 3])}, {mm(frame[2, 3])})",
                f"({mm(relative[0, 3])}, {mm(relative[1, 3])}, {mm(relative[2, 3])})",
                str(bodies[body]["axis"]),
                note,
            )
        )
    say(
        table(
            ("关节", "父", "轴上一点（基座，mm）", "相对父关节（mm）", "轴向", "传动"),
            chain,
        )
    )
    fold_axis = xz(model["geometry"]["four_bar"]["fold_axis_m"])
    pitch_axis = xz(np.array(bodies["pitch"]["cad_frame"])[:3, 3])
    arm = pitch_axis - fold_axis
    elevation = 180.0 - math.degrees(angle(arm))
    muzzle = cad.find(r"测速模块17mm", "pitch")[0]
    lens = cad.find(r"MVL_HF0628M", "pitch")[0]
    barrel = cad.find(r"17mm枪管", "pitch")[0]
    barrel_center, _, _ = symmetry_axis(cad.mesh(barrel))
    muzzle_tip = cad.mesh(muzzle).bounds[1][0]
    lens_center = cad.mesh(lens).centroid
    pitch_origin = np.array(bodies["pitch"]["cad_frame"])[:3, 3]
    say(
        f"\n- 折叠臂（折叠轴 → pitch 轴）长 {mm(np.linalg.norm(arm))} mm；CAD 位姿里臂朝后上方，"
        f"与水平面夹 {elevation:.1f}°（折叠关节正转时臂抬起）。CAD 位姿是**折叠收起**的状态。\n"
        f"- 枪管轴线比 pitch 轴高 {mm(barrel_center[2] - pitch_origin[2])} mm、横向偏 "
        f"{mm(barrel_center[1] - pitch_origin[1])} mm；测速模块前端（近似枪口）在 pitch 轴前 "
        f"{mm(muzzle_tip - pitch_origin[0])} mm。\n"
        f"- 相机镜头中心相对 pitch 轴：前 {mm(lens_center[0] - pitch_origin[0])}、左 "
        f"{mm(lens_center[1] - pitch_origin[1])}、上 {mm(lens_center[2] - pitch_origin[2])} mm，"
        "镜头朝 +x。相机在枪管左侧约 5 cm，自瞄的相机—枪口外参按这个初值，再标定。\n"
        "- 大 yaw 与小 yaw 的轴相距 "
        f"{mm(np.linalg.norm(np.array(bodies['small_yaw']['cad_frame'])[:2, 3]))} mm："
        "小 yaw 转动时枪口在大 yaw 系里画圆，不是原地转；"
        "底盘跟随用的 θ = 大 yaw + 小 yaw 只代表枪管朝向，不代表枪口位置。\n"
    )

    # ---- 四连杆
    say("## 4. 折叠四连杆\n")
    fb = model["geometry"]["four_bar"]
    o2, a0, b0, o4 = (
        xz(fb[k])
        for k in ("motor_axis_m", "crank_pin_m", "rocker_pin_m", "fold_axis_m")
    )
    sweep = four_bar(o2, a0, b0, o4)
    order = np.argsort(joint_angle(sweep["input"]))
    motor_all = joint_angle(sweep["input"])[order]
    fold_all = joint_angle(sweep["output"])[order]
    gain_all = np.gradient(fold_all, motor_all)  # dφ折叠 / dφ电机
    # 工作段：含 CAD 位姿、传动比同号的一段（越过输出死点后折叠角会往回走）
    cad_index = int(np.argmin(np.abs(motor_all)))
    sign = np.sign(gain_all[cad_index])
    low = cad_index
    while low > 0 and np.sign(gain_all[low - 1]) == sign:
        low -= 1
    high = cad_index
    while high < len(order) - 1 and np.sign(gain_all[high + 1]) == sign:
        high += 1
    segment = np.arange(low, high + 1)
    motor = motor_all[segment]
    fold = fold_all[segment]
    gain = gain_all[segment]
    transmission = sweep["transmission_deg"][order][segment]
    good = (transmission >= 40) & (transmission <= 140)
    crank, coupler, rocker, ground = sweep["lengths"]
    say(
        table(
            ("杆", "长度（mm）"),
            (
                ("曲柄（主动杆，电机轴 → 连杆铰）", mm(crank)),
                ("连杆", mm(coupler)),
                ("摇杆（折叠轴 → 连杆铰，在折叠臂上）", mm(rocker)),
                ("机架（电机轴 → 折叠轴）", mm(ground)),
            ),
        )
    )
    top = fold.max()
    say(
        f"\n- {grashof(sweep['lengths'])}。\n"
        f"- 工作段（含 CAD 位姿、折叠角随电机角单调）：电机相对 CAD "
        f"{math.degrees(motor.min()):+.1f}° – {math.degrees(motor.max()):+.1f}°，折叠角 "
        f"{math.degrees(fold.min()):+.1f}° – {math.degrees(top):+.1f}°（运动学，未查干涉）。\n"
        f"- **折叠角到 {math.degrees(top):+.1f}° 时曲柄与连杆共线（输出死点）**：折叠臂此时"
        f"与水平面约 {180.0 - math.degrees(angle(xz(np.array(bodies['pitch']['cad_frame'])[:3, 3]) - fold_axis)) + math.degrees(top):.0f}°，"
        "接近竖直，重力不能反推电机，电机不出力也撑得住，这是设计的\u201c展开锁止\u201d位"
        "（负责人确认）。越过这一点折叠臂会往回落，电机侧的限位要放在它之前。\n"
        f"- 另一端（折叠角 {math.degrees(fold.min()):+.1f}°）是输入死点：传动比趋于无穷，"
        "电机要出的力矩成比例放大，传动角趋于 0。收起位（CAD，折叠角 0）离它还远。\n"
        f"- 传动比 dφ折叠/dφ电机 **非线性**：CAD 位姿 {gain[motor.searchsorted(0.0)]:+.3f}，"
        f"工作段里传动角在 40°–140° 的部分为折叠角 {math.degrees(fold[good].min()):+.1f}° – "
        f"{math.degrees(fold[good].max()):+.1f}°，其中传动比 {gain[good].min():.3f} – "
        f"{gain[good].max():.3f}。\n"
        "- 板上要做：折叠关节角 = f(电机角) 的查表或解析式（零位用收起位标定），"
        "力矩前馈按 τ电机 = τ折叠 × dφ折叠/dφ电机 换算。\n"
    )

    def pose(index: int, pitch_world: float = 0.0) -> dict:
        """工作段第 index 个点的四连杆关节角；pitch 让枪管的世界仰角为 −pitch_world。"""
        idx = order[segment[index]]
        a = sweep["a"][idx]
        b = sweep["b"][idx]
        values = {
            "fold_motor": float(joint_angle(sweep["input"][idx])),
            "fold_coupler": float(
                joint_angle(wrap(angle(b - a) - angle(b0 - a0)) - sweep["input"][idx])
            ),
            "fold": float(joint_angle(sweep["output"][idx])),
        }
        values["pitch"] = pitch_world - values["fold"]
        return values

    cad_in_segment = int(np.argmin(np.abs(motor)))
    top_in_segment = int(np.argmax(fold))
    samples = np.linspace(0, len(segment) - 1, 81).astype(int)
    fold_torque, motor_torque, com_z, com_x, pitch_height = [], [], [], [], []
    pitch_joint = sim.model.joint("pitch").id
    for index in samples:
        sim.set(pose(index))
        tau = sim.gravity("fold")
        fold_torque.append(tau)
        motor_torque.append(tau * gain[index])
        com = sim.com()
        com_x.append(com[0])
        com_z.append(com[2])
        pitch_height.append(sim.data.xanchor[pitch_joint][2])
    fold_torque = np.array(fold_torque)
    motor_torque = np.array(motor_torque)
    in_good = good[samples]
    peak = spec.MOTOR_PEAK_TORQUE["DM_J4310"]
    ground_z = -min(m["contact_z_m"] for m in model["geometry"]["modules"].values())
    chassis_z = sim.data.xpos[sim.model.body("chassis").id][2]
    sim.set(pose(cad_in_segment))
    folded_height = sim.data.xanchor[pitch_joint][2]
    sim.set(pose(top_in_segment))
    raised_height = sim.data.xanchor[pitch_joint][2]
    say(
        "- 重力矩（枪管保持水平）：折叠关节 "
        f"{fold_torque.min():+.2f} – {fold_torque.max():+.2f} N·m；折到电机侧，"
        f"传动角在 40°–140° 的范围里 {motor_torque[in_good].min():+.2f} – "
        f"{motor_torque[in_good].max():+.2f} N·m（4310 峰值按 {peak:g} N·m 计，规格待核对），"
        "余量充足。质量是估计值。\n"
        f"- pitch 轴离地：收起 {mm(folded_height - chassis_z + ground_z)} mm，"
        f"折叠角 {math.degrees(top):+.0f}° 时 {mm(raised_height - chassis_z + ground_z)} mm"
        "（按 CAD 的车身高度，未计悬挂下沉）。\n"
    )
    figures["fold"] = (
        motor,
        fold,
        gain,
        transmission,
        samples,
        fold_torque,
        motor_torque,
    )

    # ---- pitch 重力矩
    say("## 5. pitch 重力矩\n")
    torques = []
    for elevation_deg in (-30, -15, 0, 15, 30):
        sim.set(pose(cad_in_segment, math.radians(-elevation_deg)))
        torques.append(sim.gravity("pitch"))
    check = []
    for index in (0, top_in_segment):
        sim.set(pose(index))
        check.append(sim.gravity("pitch"))
    sim.set(pose(cad_in_segment))
    pitch_body = sim.model.body("pitch").id
    arm_x = sim.data.xipos[pitch_body][0] - sim.data.xanchor[pitch_joint][0]
    say(
        table(
            ("枪管仰角（°）", "−30", "−15", "0", "15", "30"),
            [
                (
                    "pitch 关节重力矩（N·m，正 = 低头方向）",
                    *(f"{t:+.3f}" for t in torques),
                )
            ],
        )
    )
    say(
        f"\n- pitch 头（{sim.model.body_mass[pitch_body]:.2f} kg，含随它转的 4310）质心在 pitch 轴前 "
        f"{mm(arm_x)} mm；电机侧最大 {np.abs(torques).max() / spec.PITCH_RATIO:.3f} N·m。\n"
        "- **重力矩只取决于枪管的世界仰角，与折叠角无关**（枪管水平时，折叠角在工作段两端算得 "
        + " / ".join(f"{t:+.3f}" for t in check)
        + " N·m，与收起位相同）：重力前馈按外挂陀螺仪给的枪管仰角算 τg·cos(仰角) 即可，"
        "不需要折叠角；现有云台的 τg 要按实车重新标定。\n"
    )

    # ---- 惯量
    say("## 6. 惯量（给 LADRC 的 b₀ 初值，b₀ = 1/J，关节侧）\n")
    rows = []
    for index in (0, cad_in_segment, top_in_segment):
        sim.set(pose(index))
        rows.append(
            (
                f"{math.degrees(fold[index]):+.1f}",
                *(f"{sim.inertia(j):.5f}" for j in ("big_yaw", "small_yaw", "pitch")),
            )
        )
    say(table(("折叠角（°）", "大 yaw J（kg·m²）", "小 yaw J", "pitch J"), rows))
    say(
        f"\n- 枪管水平；含 4310 转子惯量（估计 {spec.J4310_OUTPUT_ARMATURE:g} kg·m²，折到关节侧乘传动比平方，pitch 是 (48/22)² ≈ 4.8 倍），待辨识。"
        "大 yaw 的 J 还随小 yaw 角变（小 yaw 轴偏 115 mm）。\n"
        "- 大小 yaw 都经 44T:44T 同步带，pitch 经 22T:48T 同步带（负责人确认齿数），"
        "都是弹性环节，辨识时留意共振。\n"
    )

    # ---- 质心与载荷
    say("## 7. 质心、轮荷与侧翻\n")
    sim.set({})
    com = sim.com()
    contacts = [
        np.array(m["steer_axis_xy_m"]) for m in model["geometry"]["modules"].values()
    ]
    half = np.mean([abs(c[0]) for c in contacts])
    loads = [
        model["total_mass_kg"]
        * G
        * (0.25 + com[0] * c[0] / (4 * half**2) + com[1] * c[1] / (4 * half**2))
        for c in contacts
    ]
    transfer = model["total_mass_kg"] * com[2] / (2 * 2 * half)
    margin = min(
        model["suspension"][k]["force_at_bottom_n"] - f
        for k, f in zip(model["geometry"]["modules"], loads)
    )
    height = com[2]
    say(
        f"- CAD 位姿（折叠收起），整车质心 x {mm(com[0])}、y {mm(com[1])} mm，离地 {mm(height)} mm；"
        f"折叠从下限到上限，质心 x {mm(min(com_x))} – {mm(max(com_x))} mm、高 {mm(min(com_z))} – "
        f"{mm(max(com_z))} mm。\n"
        "- 静态轮荷（四个悬挂刚度相同、车身刚性）："
        + "、".join(
            f"{k} 号 {f:.1f} N" for k, f in zip(model["geometry"]["modules"], loads)
        )
        + "。\n"
        "- 对照悬挂：压到底的力是 "
        f"{model['suspension']['1']['force_at_bottom_n']:.1f} N，"
        + "、".join(
            f"{k} 号余 {model['suspension'][k]['force_at_bottom_n'] - f:.1f} N"
            for k, f in zip(model["geometry"]["modules"], loads)
        )
        + "（负数就是静止时已经压到底）。按下面的载荷转移，纵向加速度约 "
        f"**{max(margin, 0.0) / transfer:.1f} m/s²** 就有一对轮子压到底（未计舵轮底盘的冲击与过坎）。\n"
        f"- 侧翻加速度（质心高 {mm(height)} mm、半轴距 {mm(half)} mm）：向前 "
        f"{G * (half - com[0]) / height:.1f}、向后 {G * (half + com[0]) / height:.1f}、侧向 "
        f"{G * (half - abs(com[1])) / height:.1f} m/s²；质心低，侧翻不是问题，"
        "先打滑。每 1 m/s² 的纵向加速度，前后各一对轮子的载荷转移 "
        f"{model['total_mass_kg'] * height / (2 * 2 * half):.2f} N。\n"
    )

    # ---- IMU
    say("## 8. 惯性测量的安装位置\n")
    sites = model["sites"]
    chassis_imu = np.array(sites["chassis_imu"]["pos"])
    radius = np.linalg.norm(chassis_imu[:2])
    board = np.array(sites["gimbal_board_imu"]["pos"])
    gyro = np.array(sites["external_gyro"]["pos"])
    small_axis = np.array(bodies["small_yaw"]["cad_frame"])[:3, 3]
    gyro_base = np.array(sites["external_gyro"]["base_pos_cad"])
    say(
        f"- 底盘板（喵板）在车体系 ({mm(chassis_imu[0])}, {mm(chassis_imu[1])}) mm，"
        f"离车体中心 {mm(radius)} mm。小陀螺时向心加速度 ω²r："
        + "、".join(f"{w} rad/s → {w * w * radius:.1f} m/s²" for w in (6, 10, 15))
        + "。底盘姿态解算的加速度计修正会被它带偏，小陀螺时要扣掉 ω²r（或暂停修正）。\n"
        f"- 云台主控（大 yaw 上）离大 yaw 轴 {mm(np.linalg.norm(board[:2]))} mm。\n"
        f"- 外挂陀螺仪贴在 pitch 头的发射下板下面，离 pitch 轴 {mm(np.linalg.norm(gyro[[0, 2]]))} mm、"
        f"CAD 位姿下离小 yaw 轴 {mm(np.linalg.norm(gyro_base[:2] - small_axis[:2]))} mm，"
        "与 Decision-20261215-02（外挂陀螺仪与小 yaw、pitch 固连）一致。"
        "原导出里它被分到 big_yaw，本模型改到 pitch。\n"
    )

    # ---- 轴线核对
    say("## 9. 关节轴的量取\n")
    for note in model["geometry"]["axis_notes"]:
        say(f"- {note}")
    say(
        "\n（折叠电机的轴按 4310 外壳的对称轴量，外壳有接线端，偏 2° 是外壳不对称，"
        "模型里取 +y。）\n"
    )

    (OUT / "report.md").write_text(
        "\n".join(report) + "\n", encoding="utf-8", newline="\n"
    )
    plot(figures)
    print((OUT / "report.md").read_text(encoding="utf-8"))
    return 0


def plot(figures) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    plt.rcParams["font.sans-serif"] = [
        "Microsoft YaHei",
        "Noto Sans CJK SC",
        "SimHei",
        "sans-serif",
    ]
    plt.rcParams["axes.unicode_minus"] = False
    motor, fold, gain, transmission, samples, fold_torque, motor_torque = figures[
        "fold"
    ]
    figure, axes = plt.subplots(2, 2, figsize=(11, 8))
    axes[0, 0].plot(np.degrees(motor), np.degrees(fold))
    axes[0, 0].set(
        xlabel="电机角（相对 CAD，°）", ylabel="折叠角（°）", title="折叠角 = f(电机角)"
    )
    axes[0, 1].plot(np.degrees(motor), gain)
    axes[0, 1].set(
        xlabel="电机角（°）", ylabel="dφ折叠/dφ电机", title="传动比", ylim=(-5, 5)
    )
    axes[1, 0].plot(np.degrees(motor), transmission)
    axes[1, 0].axhspan(40, 140, color="g", alpha=0.1)
    axes[1, 0].set(
        xlabel="电机角（°）", ylabel="传动角（°）", title="传动角（绿区 40°–140°）"
    )
    axes[1, 1].plot(np.degrees(fold[samples]), fold_torque, label="折叠关节")
    axes[1, 1].plot(np.degrees(fold[samples]), motor_torque, label="折到电机侧")
    axes[1, 1].set(
        xlabel="折叠角（°）",
        ylabel="N·m",
        title="重力矩（枪管水平，质量为估计）",
        ylim=(-10, 10),
    )
    axes[1, 1].legend()
    for axis in axes.flat:
        axis.axvline(0, color="k", lw=0.5)
        axis.grid(alpha=0.3)
    figure.tight_layout()
    figure.savefig(OUT / "report_fold.png", dpi=110)
    plt.close(figure)

    z, length, drift, spring = figures["suspension"]
    figure, axes = plt.subplots(1, 3, figsize=(14, 4))
    axes[0].plot(z * 1000, drift * 1000)
    axes[0].set(
        xlabel="轮心上移（mm）",
        ylabel="轮心沿滚动方向（mm）",
        title="悬挂轨迹（压缩段）",
    )
    axes[1].plot(z * 1000, length * 1000)
    axes[1].set(xlabel="轮心上移（mm）", ylabel="减震器长度（mm）", title="减震器长度")
    axes[2].plot(np.array(spring["curve_z_m"]) * 1000, spring["curve_force_n"])
    axes[2].axhline(spring["static_load_n"], color="r", lw=0.8, label="四分之一车重")
    axes[2].axvline(
        spring["wheel_travel_max_m"] * 1000, color="k", lw=0.8, label="压到底"
    )
    axes[2].set(xlabel="轮心上移（mm）", ylabel="轮心处的力（N）", title="弹簧换到轮心")
    axes[2].legend()
    for axis in axes:
        axis.grid(alpha=0.3)
    figure.tight_layout()
    figure.savefig(OUT / "report_suspension.png", dpi=110)
    plt.close(figure)


if __name__ == "__main__":
    sys.exit(main())

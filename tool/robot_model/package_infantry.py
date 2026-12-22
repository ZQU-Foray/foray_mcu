#!/usr/bin/env python3
"""把步兵整车模型打成一个可以发给别人的仿真包（不含控制程序）。

包里有：
- infantry.xml（MuJoCo MJCF，含折叠四连杆的闭链）与 infantry.urdf（四连杆简化成一个折叠关节）；
- meshes/：两份模型引用到的减面网格，文件名改成 ASCII（mesh_000.stl …），对照表在 meshes/index.csv；
- 质量表、分析报告与图、model.json（量取的几何与参数）；
- 使用说明.md：坐标系、关节与执行器表、正负号、哪些是估计值。

先跑 build_infantry.py，再：
    python tool/robot_model/package_infantry.py [--out 目录]
默认写到 build/robot_model/，生成 infantry_sim_<日期>_<提交>/ 与同名 .zip。
"""

from __future__ import annotations

import argparse
import csv
import datetime
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
MODEL = HERE / "infantry"
EXTRAS = (
    "mass_table.csv",
    "model.json",
    "report.md",
    "report_fold.png",
    "report_suspension.png",
)

# 关节的含义与正方向（与固件、整车模型的约定一致；关节角 0 = CAD 收起位姿）
MEANING = {
    "big_yaw": "大 yaw，左转为正",
    "small_yaw": "小 yaw，左转为正",
    "fold_motor": "折叠电机（经四连杆抬起折叠臂），MJCF 专有",
    "fold_coupler": "折叠四连杆的连杆，MJCF 专有、无驱动",
    "fold": "折叠臂，抬起为正（URDF 里直接驱动；MJCF 里由四连杆带动、无驱动）",
    "pitch": "pitch，低头为正（关节侧，电机经 22T:48T）",
}
for i in range(1, 5):
    MEANING[f"steer_{i}"] = f"{i} 号舵向（GM6020），逆时针为正"
    MEANING[f"suspension_{i}"] = (
        f"{i} 号悬挂，换算到轮心的竖直行程，0 = 压到底，向上为正"
    )
    MEANING[f"wheel_{i}"] = f"{i} 号轮（M3508 换 268:17），沿舵向 +x 滚动为正"


def git_short() -> str:
    try:
        return subprocess.run(
            ["git", "-C", str(ROOT), "rev-parse", "--short", "HEAD"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def collect_meshes() -> list[str]:
    """两份模型引用到的网格文件名（按首次出现的顺序）。"""
    names: list[str] = []
    xml = (MODEL / "infantry.xml").read_text(encoding="utf-8")
    urdf = (MODEL / "infantry.urdf").read_text(encoding="utf-8")
    found = re.findall(r'<mesh [^>]*file="([^"]+)"', xml) + [
        Path(f).name for f in re.findall(r'filename="([^"]+)"', urdf)
    ]
    for name in found:
        if name not in names:
            names.append(name)
    return names


def rewrite(text: str, mapping: dict[str, str]) -> str:
    """把 MJCF 的 <mesh file> 与 URDF 的 filename 换成 ASCII 文件名。"""
    text = re.sub(
        r'(<mesh [^>]*?file=")([^"]+)(")',
        lambda m: m.group(1) + mapping[m.group(2)] + m.group(3),
        text,
    )
    return re.sub(
        r'filename="([^"]+)"',
        lambda m: f'filename="meshes/{mapping[Path(m.group(1)).name]}"',
        text,
    )


def joint_table() -> list[str]:
    tree = ET.parse(MODEL / "infantry.xml")
    rows = [
        "| 关节 | 类型 | 轴（父刚体系） | 范围 | 含义与正方向 |",
        "|---|---|---|---|---|",
    ]
    for joint in tree.iter("joint"):
        name = joint.get("name", "")
        kind = joint.get("type", "hinge")
        axis = joint.get("axis", "0 0 1")
        span = joint.get("range", "—") if joint.get("limited") == "true" else "—"
        rows.append(
            f"| `{name}` | {kind} | {axis} | {span} | {MEANING.get(name, '')} |"
        )
    root = tree.getroot()
    for free in root.iter("freejoint"):
        rows.append(
            f"| `{free.get('name')}` | free | — | — | 底盘的自由关节（只在 MJCF 里） |"
        )
    rows += [
        "",
        "| 执行器（MJCF `motor`，力矩） | 关节 | 力矩范围 N·m |",
        "|---|---|---|",
    ]
    for motor in root.iter("motor"):
        rows.append(
            f"| `{motor.get('name')}` | `{motor.get('joint')}` | {motor.get('ctrlrange')} |"
        )
    return rows


def readme(commit: str, today: str, mesh_count: int) -> str:
    lines = [
        "# 步兵整车仿真模型（折叠云台、四舵轮）",
        "",
        f"- 生成：{today}，foray_mcu 提交 `{commit}`（`tool/robot_model/package_infantry.py`）",
        "- 来源：SolidWorks 导出的 URDF，经 `build_infantry.py` 重新分组、补惯量与机构参数。",
        f"- 网格：{mesh_count} 个减面 STL，单位 m；原文件名见 `meshes/index.csv`。",
        "",
        "## 打开看看",
        "",
        "```sh",
        "pip install mujoco",
        "python -m mujoco.viewer --mjcf infantry.xml",
        "```",
        "",
        "模型里没有控制器：直接打开时各关节没有力矩，云台会在重力下转动、下垂，悬挂按弹簧静置。",
        "执行器是力矩电机（`motor`），往 `data.ctrl` 写力矩即可驱动。",
        "",
        "## 两份模型的区别",
        "",
        (
            "- `infantry.xml`（MuJoCo）：完整模型。底盘带自由关节；折叠机构是闭链四连杆"
            "（`fold_motor` 驱动曲柄，`fold_coupler` 是连杆，用 `equality/connect` 闭合到折叠臂），"
            "地面、灯光、IMU 安装点（`site`）都在里面；云台关节带 4310 的转子惯量（armature，估计值）。"
        ),
        (
            "- `infantry.urdf`：URDF 不能表示闭链，折叠机构简化成一个直接驱动的 `fold` 关节（没有曲柄、连杆）；"
            "没有底盘自由关节、地面与 armature。网格路径是相对路径 `meshes/…`，"
            "ROS 下要用 `package://` 时自行替换。"
        ),
        "- 碰撞：MJCF 里只有轮胎与地面参与碰撞，其他零件只显示（零件之间不检测碰撞）。",
        "",
        "## 约定",
        "",
        "- 单位：m、kg、rad、N·m。",
        "- 底盘系：x 向车头，y 向左，z 向上。",
        "- 关节角 0 = CAD 装配位姿 = 云台收起。云台关节的正方向：yaw 左转、折叠抬起、pitch 低头。",
        "- 折叠（MJCF）：`fold_motor` 约 2.68 rad（153.5°）时折叠臂到展开锁止位（折叠约 61°）；电机角 154.3° 是四连杆的死点，别越过。",
        "- 舵轮 1–4：左前、左后、右后、右前。",
        "",
        "## 关节与执行器",
        "",
    ]
    lines += joint_table()
    lines += [
        "",
        "## 哪些是估计值",
        "",
        (
            "- 质量：电池（667.3 g）是称重值，装甲板忽略，其余零件是估计值；整车约 21.8 kg。"
            "逐件见 `mass_table.csv`。"
        ),
        (
            "- 悬挂：弹簧 4 kN/m、行程 13 mm、无预压，经霍肯连杆换算到轮心；阻尼是占位值。"
            "按这组参数静载已用掉约 92% 行程（见 `report.md` §2），弹簧待改。"
        ),
        "- 电机：力矩范围按 4310 7 N·m、GM6020 1.2 N·m、M3508 换算到轮；4310 转子惯量 0.002 kg·m² 是估计值。",
        "- 蚊香板（舵向的扭转弹性）只在报告里算了刚度，模型里舵向是刚性的。",
        "",
        "## 其他文件",
        "",
        "- `report.md`：底盘几何、舵轮模块、云台运动链、折叠四连杆、重力矩、惯量、质心与轮荷、IMU 安装位置。",
        "- `model.json`：建模脚本量取的几何与参数（机器可读）。",
        "",
    ]
    return "\n".join(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--out", type=Path, default=ROOT / "build" / "robot_model")
    args = parser.parse_args()

    for name in ("infantry.xml", "infantry.urdf"):
        if not (MODEL / name).exists():
            print(f"缺 {MODEL / name}，先跑 build_infantry.py", file=sys.stderr)
            return 1
    names = collect_meshes()
    missing = [n for n in names if not (MODEL / "meshes" / n).exists()]
    if missing:
        print(
            f"缺 {len(missing)} 个网格（例如 {missing[0]}），先跑 build_infantry.py",
            file=sys.stderr,
        )
        return 1

    commit = git_short()
    today = datetime.date.today().isoformat()
    package = args.out / f"infantry_sim_{today}_{commit}"
    if package.exists():
        shutil.rmtree(package)
    (package / "meshes").mkdir(parents=True)

    mapping = {name: f"mesh_{i:03d}.stl" for i, name in enumerate(names)}
    with (package / "meshes" / "index.csv").open(
        "w", encoding="utf-8-sig", newline=""
    ) as file:
        writer = csv.writer(file)
        writer.writerow(["file", "original"])
        for name, ascii_name in mapping.items():
            shutil.copyfile(MODEL / "meshes" / name, package / "meshes" / ascii_name)
            writer.writerow([ascii_name, name])
    for name in ("infantry.xml", "infantry.urdf"):
        text = (MODEL / name).read_text(encoding="utf-8")
        (package / name).write_text(
            rewrite(text, mapping), encoding="utf-8", newline="\n"
        )
    for name in EXTRAS:
        shutil.copyfile(MODEL / name, package / name)
    (package / "使用说明.md").write_text(
        readme(commit, today, len(names)), encoding="utf-8", newline="\n"
    )

    archive = package.with_suffix(".zip")
    with zipfile.ZipFile(archive, "w", zipfile.ZIP_DEFLATED) as zipped:
        for path in sorted(package.rglob("*")):
            if path.is_file():
                zipped.write(path, Path(package.name) / path.relative_to(package))
    size = archive.stat().st_size / 1e6
    print(f"{package}")
    print(f"{archive}（{size:.1f} MB，网格 {len(names)} 个）")
    return 0


if __name__ == "__main__":
    sys.exit(main())

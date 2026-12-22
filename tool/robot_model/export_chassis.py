"""导出底盘的电机与控制参数、哨兵云台的参数、遥控标定与仲裁绑定快照，宿主测试不用链接产品配置。"""

import argparse
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
# 名称 → (profile, 快照, 命名空间, 说明, 起始标记, 结束标记所在的定义, 要用的头文件)
ROBOTS = {
    "infantry": (
        "config/profiles/infantry_chassis_dm_mc02/params.hpp",
        "test/host/sil/infantry_chassis_params.hpp",
        "infantry_chassis",
        "步兵底盘",
        "inline constexpr std::array<std::uint8_t, 4> WHEEL_ESC_ID",
        "inline constexpr chassis::SwerveChassis::Parameters CHASSIS",
        ("chassis/chassis.hpp",),
    ),
    "sentry": (
        "config/profiles/sentry_chassis_dm_mc01/params.hpp",
        "test/host/sil/sentry_chassis_params.hpp",
        "sentry_chassis",
        "哨兵底盘",
        "inline constexpr std::array<std::uint8_t, 4> WHEEL_ESC_ID",
        "inline constexpr chassis::OmniChassis::Parameters CHASSIS",
        ("chassis/chassis.hpp",),
    ),
    "sentry_gimbal": (
        "config/profiles/sentry_gimbal_dm_mc02/params.hpp",
        "test/host/sil/sentry_gimbal_params.hpp",
        "sentry_gimbal_profile",
        "哨兵云台",
        "inline constexpr std::array<std::uint8_t, 3> GIMBAL_ESC_ID",
        "inline constexpr gimbal::DualYawGimbal::Parameters GIMBAL",
        ("driver/motor/joint.hpp", "gimbal/dual_yaw_gimbal.hpp"),
    ),
    "infantry_gimbal": (
        "config/profiles/infantry_gimbal_dm_mc02/params.hpp",
        "test/host/sil/infantry_gimbal_params.hpp",
        "infantry_gimbal_profile",
        "步兵云台",
        "inline constexpr std::array<std::uint8_t, 4> GIMBAL_ESC_ID",
        "inline constexpr gimbal::FoldGimbal::Parameters GIMBAL",
        ("driver/motor/joint.hpp", "gimbal/fold_gimbal.hpp"),
    ),
    "infantry_operator": (
        "config/profiles/infantry_gimbal_dm_mc02/params.hpp",
        "test/host/sil/infantry_operator_params.hpp",
        "infantry_operator",
        "步兵云台",
        "inline constexpr command::Parameters COMMAND",
        "inline constexpr remote::Remote::Parameters REMOTE",
        ("command/arbiter.hpp", "remote/remote.hpp"),
    ),
    "sentry_operator": (
        "config/profiles/sentry_gimbal_dm_mc02/params.hpp",
        "test/host/sil/sentry_operator_params.hpp",
        "sentry_operator",
        "哨兵云台",
        "inline constexpr command::Parameters COMMAND",
        "inline constexpr remote::Remote::Parameters REMOTE",
        ("command/arbiter.hpp", "remote/remote.hpp"),
    ),
}


def snapshot(robot: str) -> tuple[Path, str]:
    profile, output, namespace, name, first, last, headers = ROBOTS[robot]
    includes = "\n".join(f'#include "{header}"' for header in headers)
    source = (ROOT / profile).read_text(encoding="utf-8")
    start = source.index(first)
    end = source.index("}();", source.index(last, start))
    guard = f"SIL_{namespace.upper()}_PARAMS_HPP"
    header = f"""// 由 tool/robot_model/export_chassis.py 从{name} profile 导出，不要手改。
#ifndef {guard}
#define {guard}

{includes}

#include <array>
#include <cstddef>
#include <cstdint>

namespace {namespace}
{{

{source[start : end + 4]}

}} // namespace {namespace}

#endif
"""
    return ROOT / output, header


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--robot", choices=[*ROBOTS, "all"], default="all")
    args = parser.parse_args()
    robots = list(ROBOTS) if args.robot == "all" else [args.robot]
    for robot in robots:
        output, header = snapshot(robot)
        if args.check:
            if output.read_text(encoding="utf-8") != header:
                raise SystemExit(
                    f"{ROBOTS[robot][3]}的参数已变化，请运行 "
                    "python tool/robot_model/export_chassis.py 并重新编译"
                )
        else:
            output.write_bytes(header.encode("utf-8"))


if __name__ == "__main__":
    main()

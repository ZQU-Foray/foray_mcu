"""导出步兵、哨兵底盘的电机与控制参数快照，宿主测试不用链接产品配置。"""

import argparse
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
# 车 → (profile, 快照, 命名空间, 说明, 起始标记, 结束标记所在的定义)
ROBOTS = {
    "infantry": (
        "config/profiles/infantry_chassis_dm_mc02/params.hpp",
        "test/host/sil/infantry_chassis_params.hpp",
        "infantry_chassis",
        "步兵",
        "inline constexpr std::array<std::uint8_t, 4> WHEEL_ESC_ID",
        "inline constexpr chassis::SwerveChassis::Parameters CHASSIS",
    ),
    "sentry": (
        "config/profiles/sentry_chassis_dm_mc01/params.hpp",
        "test/host/sil/sentry_chassis_params.hpp",
        "sentry_chassis",
        "哨兵",
        "inline constexpr std::array<std::uint8_t, 4> WHEEL_ESC_ID",
        "inline constexpr chassis::OmniChassis::Parameters CHASSIS",
    ),
}


def snapshot(robot: str) -> tuple[Path, str]:
    profile, output, namespace, name, first, last = ROBOTS[robot]
    source = (ROOT / profile).read_text(encoding="utf-8")
    start = source.index(first)
    end = source.index("}();", source.index(last, start))
    guard = f"SIL_{namespace.upper()}_PARAMS_HPP"
    header = f"""// 由 tool/robot_model/export_chassis.py 从{name}底盘 profile 导出，不要手改。
#ifndef {guard}
#define {guard}

#include "chassis/chassis.hpp"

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
                    f"{ROBOTS[robot][3]}底盘参数已变化，请运行 "
                    "python tool/robot_model/export_chassis.py 并重新编译"
                )
        else:
            output.write_bytes(header.encode("utf-8"))


if __name__ == "__main__":
    main()

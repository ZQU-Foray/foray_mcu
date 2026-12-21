"""导出步兵底盘的电机与控制参数快照，宿主测试不用链接产品配置。"""

import argparse
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
PROFILE = ROOT / "config/profiles/infantry_chassis_dm_mc02/params.hpp"
OUTPUT = ROOT / "test/host/sil/infantry_chassis_params.hpp"


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true")
    args = parser.parse_args()
    source = PROFILE.read_text(encoding="utf-8")
    start = source.index("inline constexpr std::array<std::uint8_t, 4> WHEEL_ESC_ID")
    end = source.index(
        "}();",
        source.index(
            "inline constexpr chassis::SwerveChassis::Parameters CHASSIS", start
        ),
    )
    header = (
        """// 由 tool/robot_model/export_chassis.py 从步兵底盘 profile 导出，不要手改。
#ifndef SIL_INFANTRY_CHASSIS_PARAMS_HPP
#define SIL_INFANTRY_CHASSIS_PARAMS_HPP

#include "chassis/chassis.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

namespace infantry_chassis
{

"""
        + source[start : end + 4]
        + """

} // namespace infantry_chassis

#endif
"""
    )
    if args.check:
        if OUTPUT.read_text(encoding="utf-8") != header:
            raise SystemExit(
                "底盘参数已变化，请运行 python tool/robot_model/export_chassis.py 并重新编译"
            )
    else:
        OUTPUT.write_bytes(header.encode("utf-8"))


if __name__ == "__main__":
    main()

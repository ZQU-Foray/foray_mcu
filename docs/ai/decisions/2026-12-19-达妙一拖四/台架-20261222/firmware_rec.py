"""固件照常运行时只读录制云台各关节的位置与角速度，原始每 10 ms 一行。

firmware.txt、sentry_firmware.txt 由它录制后缩减。

    python firmware_rec.py --elf <固件.elf> [--joints 3] [--seconds 420]

步兵四个关节（默认），哨兵三个。

当前目录出现 rec.stop 就停，输出写到当前目录的 rec.out。
"""

import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[5] / "tool/debug"))
import gimbal_target as target
from gimbal_target import JOINTS

parser = argparse.ArgumentParser()
target.add_arguments(parser)
parser.add_argument("--joints", type=int, default=4)
parser.add_argument("--seconds", type=int, default=420)
args = parser.parse_args()
names = {}
for k in range(args.joints):
    names[f"pos{k}"] = f"{JOINTS}._M_elems[{k}].state_.position_rad"
    names[f"vel{k}"] = f"{JOINTS}._M_elems[{k}].state_.velocity_rad_per_second"
a = target.addresses(args.gdb, args.elf, names)
reads = " ".join(
    f"[read_memory {a[f'pos{k}']:#x} 32 1] [read_memory {a[f'vel{k}']:#x} 32 1]"
    for k in range(args.joints)
)
stop = (Path.cwd() / "rec.stop").as_posix()
script = f"""set t0 [ms]
while {{[ms] - $t0 < {args.seconds * 1000}}} {{
  if {{[file exists {stop}]}} break
  echo "R [expr {{[ms] - $t0}}] {reads}"
  sleep 10
}}
echo DONE"""
(Path.cwd() / "rec.out").write_text(target.run_tcl(args, script), encoding="utf-8")

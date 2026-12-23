"""云台标定、激励采集工具的离线测试：假的编码器与假的 OpenOCD 输出，不连目标、不要 gdb。"""

from __future__ import annotations

import argparse
import math
import struct
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import chassis_calibrate as chassis
import chassis_ident_probe as wheel_probe
import gimbal_ident_probe as ident
import joint_calibrate as calibrate
from gimbal_target import f2u, u2f

import gimbal_capture as capture  # isort: skip


@pytest.mark.parametrize(
    ("state", "reply", "expected"),
    [
        ("off", "L 5 5 0x0 4", 0),
        ("on", "L 5 5 0x1 12", 0),
        ("off", "L 5 5 0x1 12", 1),
        ("off", "L 5 5 0x0 12", 1),
        ("off", "L 5 bad 0 4", 1),
        ("off", "L 5 4 0 4", 1),
        ("off", "", 1),
    ],
)
def test_limp_checks_applied_state(monkeypatch, state, reply, expected):
    """恢复命令可能被故障锁存拒绝，不能只看调试器刚写下的值。"""
    addresses = dict.fromkeys(ident.COMMAND, 0)
    addresses.update(sequence=4, applied=8, actual_limp=12, result=16)

    def fake_target(args, script):
        assert "read_memory 0xc 32 1" in script
        return reply

    monkeypatch.setattr(ident.target, "run_tcl", fake_target)
    args = argparse.Namespace(state=state, dry_run=False)
    assert ident.run_limp(args, addresses) == expected


TURN = 2.0 * math.pi


class FakeBoard:
    """真的方向、零点藏在里面，固件里填的是错的；只按"固件报的关节角"回答。"""

    def __init__(self, joints: int, truth, gears) -> None:
        self.count = joints
        self.truth = truth  # (方向, 零点)
        self.configured = [calibrate.Mechanics(1, g, 0.7) for g in gears]
        self.pose = [0.0] * joints

    def read(self):
        lines = ["O " + " ".join("0x1" for _ in range(self.count))]
        lines.append(
            "C "
            + " ".join(
                f"{m.direction} {f2u(m.gear_ratio):#x} {f2u(m.zero_offset_rad):#x}"
                for m in self.configured
            )
        )
        words = []
        for (direction, zero), m, q in zip(self.truth, self.configured, self.pose):
            motor = zero + direction * m.gear_ratio * q
            words.append(f"{f2u((motor - m.zero_offset_rad) / m.gear_ratio):#x}")
        for _ in range(calibrate.SAMPLES):
            lines += ["P " + " ".join(words), "T " + " ".join("0x0" for _ in words)]
        names = [f"关节 {k}" for k in range(self.count)]
        return calibrate.decode("\n".join(lines), names, "云台在出力")


@pytest.mark.parametrize(
    ("truth", "gears", "limits"),
    [
        (
            [(-1, 5.5), (1, 0.1), (-1, 3.2)],
            [1.0, 1.0, 1.0],
            [None, (-1.3, 1.3), (-0.8, 0.2)],
        ),
        (
            [(1, 2.0), (-1, 6.2), (-1, 0.05), (1, 4.0)],
            [1.0, 1.0, 1.0, 48.0 / 22.0],
            [None, (-0.6, 0.6), (0.0, 2.68), (-1.75, 0.45)],
        ),
    ],
)
def test_calibrate_recovers_hidden_mechanics(
    monkeypatch, capsys, truth, gears, limits
) -> None:
    board = FakeBoard(len(truth), truth, gears)
    poses = [[0.0] * board.count]
    for k, limit in enumerate(limits):
        for value in (0.3, *(limit or ())):
            pose = [0.0] * board.count
            pose[k] = value
            poses.append(pose)
    poses.append([0.0] * board.count)
    script = iter(poses)

    def press_enter(_prompt: str) -> str:
        board.pose = next(script)
        return ""

    monkeypatch.setattr("builtins.input", press_enter)
    results, _ = calibrate.calibrate(board)
    for result, (direction, zero), limit in zip(results, truth, limits):
        assert result.direction == direction
        assert math.isclose(result.zero_offset_rad, zero, abs_tol=1e-4)
        if limit is not None:
            assert math.isclose(result.minimum_rad, limit[0], abs_tol=1e-4)
            assert math.isclose(result.maximum_rad, limit[1], abs_tol=1e-4)
    assert "太大" not in capsys.readouterr().out
    text = calibrate.format_params(capture.JOINTS[board.count], results)
    assert text.count("zero_offset_rad") == board.count
    assert "p.joints_calibrated 改成 true" in text


@pytest.mark.parametrize("swerve", [False, True])
def test_chassis_calibrate_finds_ids_directions_and_zeros(monkeypatch, swerve) -> None:
    # 每个位置的真值：(电调 ID, 方向, 零点)；固件里填的是 1–4、全 +1、零点 0.7
    wheels = [(3, -1, 0.4), (1, 1, 2.0), (4, -1, 5.0), (2, -1, 1.0)]
    steers = [(2, -1, 0.75), (4, 1, 4.93), (1, -1, 3.9), (3, -1, 0.1)]
    groups = [wheels, steers] if swerve else [wheels]
    truth = [(0, 0.0)] * (4 * len(groups))
    where = {}
    for g, group in enumerate(groups):
        for k, (esc_id, direction, zero) in enumerate(group):
            truth[4 * g + esc_id - 1] = (direction, zero)
            where[g, k] = 4 * g + esc_id - 1
    board = FakeBoard(len(truth), truth, [1.0] * len(truth))
    turns = [None]
    if swerve:
        turns += [None, *((1, k, 0.4) for k in range(4)), None]
    turns += [(0, k, 4.0) for k in range(4)]
    script = iter(turns)

    def press_enter(_prompt: str) -> str:
        turn = next(script)
        if turn is not None:
            board.pose[where[turn[0], turn[1]]] += turn[2]
        return ""

    monkeypatch.setattr("builtins.input", press_enter)
    results = chassis.calibrate(board, [1, 2, 3, 4] * len(groups))
    assert [(r.esc_id, r.direction) for r in results["WHEEL"]] == [
        w[:2] for w in wheels
    ]
    if swerve:
        for found, (esc_id, direction, zero) in zip(results["STEER"], steers):
            assert (found.esc_id, found.direction) == (esc_id, direction)
            assert math.isclose(found.zero_offset_rad, zero, abs_tol=1e-4)
    assert "WHEEL_ESC_ID{3U, 1U, 4U, 2U};" in chassis.format_params(results)
    with pytest.raises(StopIteration):
        next(script)


def test_chassis_calibrate_rejects_unclear_moves() -> None:
    with pytest.raises(ValueError, match="太小"):
        chassis.moved([0.0] * 4, [0.0, 0.2, 0.0, 0.0], 1.5)
    with pytest.raises(ValueError, match="不止一个"):
        chassis.moved([0.0] * 4, [0.0, 3.0, -2.0, 0.0], 1.5)


def test_wheel_pulse_sign() -> None:
    def rows(sign: float):
        moving = [0.0] * 50 + [0.02 * k for k in range(80)] + [1.6] * 100
        torque = [0.0] * 50 + [1.0] * 80 + [0.0] * 100
        return [
            (k, t, sign * x, 0.0, t) for k, (x, t) in enumerate(zip(moving, torque))
        ]

    assert wheel_probe.same_sign(rows(1.0)) is True
    assert wheel_probe.same_sign(rows(-1.0)) is False
    assert wheel_probe.same_sign(rows(0.0)) is None


def test_wheel_steady_segments_fix_friction() -> None:
    """匀速段直接给出总阻力；扣掉它以后脉冲只拟合 J。"""
    np = pytest.importorskip("numpy")
    pytest.importorskip("scipy")
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "control"))
    import identify_joint as joint  # isort: skip

    inertia, viscous, coulomb, constant, delay, *_ = joint.PRESETS["wheel"]
    window = joint.SAVGOL_WINDOW
    steady = []
    for speed in wheel_probe.STEADY_SPEEDS:
        time_s = [k * 1e-3 for k in range(1024)]
        drag = viscous * speed + math.copysign(coulomb, speed) + constant
        position = [speed * t for t in time_s]
        steady.append(
            joint.prepare(
                np.array(time_s), np.array(position), np.full(1024, drag), window
            )
        )
    friction = joint.fit_steady(steady, window)
    assert friction["viscous"] == pytest.approx(viscous, abs=1e-6)
    assert friction["coulomb"] == pytest.approx(coulomb, abs=1e-6)
    assert friction["constant"] == pytest.approx(constant, abs=1e-6)
    best, _ = joint.identify(
        joint.simulate("wheel", 1),
        joint.MAX_DELAY_SAMPLES,
        joint.MOVING_SPEED,
        window,
        friction,
    )
    assert best["friction_from"] == "steady"
    assert abs(best["inertia"] / inertia - 1.0) < 0.15
    assert abs(best["delay"] - delay) <= 1
    with pytest.raises(SystemExit):
        joint.fit_steady(steady[:2], window)  # 只有一档转速


def test_wheel_inertia_skips_steps_and_stops(monkeypatch) -> None:
    """库仑摩擦大的轮：J 只用滤波窗口里没有力矩跳变、没有停转的样本，误差不随摩擦变大。"""
    pytest.importorskip("numpy")
    pytest.importorskip("scipy")
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "control"))
    import identify_joint as joint  # isort: skip

    inertia, viscous, _, constant, *rest = joint.PRESETS["wheel"]
    for coulomb in (0.13, 0.4):
        monkeypatch.setitem(
            joint.PRESETS, "sticky", (inertia, viscous, coulomb, constant, *rest)
        )
        friction = {
            "viscous": viscous,
            "coulomb": coulomb,
            "constant": constant,
            "steady_points": [],
        }
        for seed in (1, 2, 3):
            best, _ = joint.identify(
                joint.simulate("sticky", seed),
                joint.MAX_DELAY_SAMPLES,
                joint.MOVING_SPEED,
                joint.SAVGOL_WINDOW,
                friction,
            )
            assert best["samples"] < best["all_samples"]
            assert abs(best["inertia"] / inertia - 1.0) < 0.05


def test_solve_rejects_bad_data() -> None:
    with pytest.raises(ValueError, match="太小"):
        calibrate.solve(1.0, 1.0, 1.05, None)
    with pytest.raises(ValueError, match="不在两个限位之间"):
        calibrate.solve(1.0, 0.0, 0.3, (0.5, 1.0))
    with pytest.raises(ValueError, match="一圈"):
        calibrate.solve(48.0 / 22.0, 0.0, 0.5, (-3.3, 3.3))  # 电机角


def test_decode_refuses_offline_or_driven_joints() -> None:
    lines = ["O 0x1 0x0 0x1", "C " + " ".join(["1 0x3f800000 0x0"] * 3)]
    lines += ["P 0x0 0x0 0x0", "T 0x0 0x0 0x0"] * calibrate.SAMPLES
    with pytest.raises(SystemExit, match="小 yaw"):
        calibrate.decode("\n".join(lines), ["大 yaw", "小 yaw", "pitch"], "云台在出力")
    lines[0] = "O 0x1 0x1 0x1"
    lines[-1] = f"T 0x0 {f2u(0.5):#x} 0x0"
    with pytest.raises(SystemExit, match="在出力"):
        calibrate.decode("\n".join(lines), ["大 yaw", "小 yaw", "pitch"], "云台在出力")


def test_capture_words_round_trip(tmp_path) -> None:
    words = capture.words_per_sample(3)
    samples = [
        [1000 * k, 2, 2, *(0.001 * k + 0.1 * n for n in range(words - 3))]
        for k in range(capture.CAPACITY)
    ]
    raw = b"".join(struct.pack(f"<3I{words - 3}f", *row) for row in samples)
    data = struct.unpack(f"<{len(raw) // 4}I", raw)
    lines = [f"R 0x3 {f2u(0.1):#x} {f2u(2.0):#x} {f2u(0.3):#x}"]
    for start in range(0, len(data), ident.CHUNK_WORDS):
        chunk = data[start : start + ident.CHUNK_WORDS]
        lines.append(f"D {start} " + " ".join(hex(word) for word in chunk))
    code, summary, rows = ident.parse("\n".join(lines), words)
    assert code == capture.COMPLETED and summary[1] == 2.0
    path = tmp_path / "pitch_slow.csv"
    capture.write_csv(path, 3, rows, {"joint": "pitch"})
    columns, meta = capture.read_csv(path)
    assert meta["joint"] == "pitch" and len(columns["time_us"]) == capture.CAPACITY
    assert columns["time_us"][5] == 5000.0
    # 角度排在 6 个标量之后，第三个关节是 pitch
    assert math.isclose(columns["pitch_angle"][0], 0.1 * 5, abs_tol=1e-6)
    with pytest.raises(SystemExit, match="总开关"):
        ident.parse("ERR GATE_LOCKED", words)


def test_presets_stay_inside_limits() -> None:
    for joint, swings in capture.PRESETS.items():
        for swing in swings:
            assert swing.seconds <= capture.CAPACITY / 1000, joint
            assert swing.peak_rate < 6.0, joint


def test_inertia_table_of_both_gimbals() -> None:
    model = {"link_mass_kg": 0.9, **ident.inertia_meta([0.18, 0.018, 0.014], 3)}
    assert ident.joint_meta(model, 2, "pitch")["model_inertia"] == 0.014
    table = [0.0, 1.0, 2.0] + [float(k) for k in range(12)]
    model = {"link_mass_kg": 1.2, **ident.inertia_meta(table, 4)}
    fold = ident.joint_meta(model, 2, "fold")
    assert fold["inertia_table"] == {
        "angle_rad": [0.0, 1.0, 2.0],
        "inertia": [2.0, 6.0, 10.0],
    }
    assert "inertia_table" not in ident.joint_meta(model, 3, "pitch")
    assert u2f(f2u(-1.5)) == -1.5

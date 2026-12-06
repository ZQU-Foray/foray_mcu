# ruff: noqa: EXE002, RUF100
# 部分工作区把文件标成可执行（git 索引未必跟随）；pytest 模块没有 shebang，放行 EXE002。
"""tool/scaffold/new_capability.py 的 pytest。

用 tmp_path 建一个最小的假仓库（从真仓库拷接触点文件，相对路径不变），
用 subprocess 调脚本，覆盖生成、dry-run、拒绝与 topic/profile 的改动。
"""

from __future__ import annotations

import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

# 本文件在 <仓库根>/tool/scaffold/ 下：往上三级是仓库根。
REPO_ROOT = Path(__file__).resolve().parents[2]
SCRIPT = REPO_ROOT / "tool" / "scaffold" / "new_capability.py"
ANCHOR = "# ---- 新能力加在这一行之前（tool/scaffold/new_capability.py 按它定位） ----"
CAPABILITY = "power_limit"
CLASS = "PowerLimit"
PROFILE = "infantry_chassis_dm_mc02"

# 脚本会读写的接触点；假仓库里保持同样的相对路径。
FILES = (
    "app/CMakeLists.txt",
    "test/host/CMakeLists.txt",
    "tool/ci/arch_check.py",
    "app/topics/all.hpp",
    "test/host/unit/bringup/bringup_test.cpp",
    f"config/profiles/{PROFILE}/profile.cmake",
    f"config/profiles/{PROFILE}/params.hpp",
)


@pytest.fixture()
def fake_root(tmp_path: Path) -> Path:
    """最小的假仓库：拷脚本关心的文件，目录结构不变。"""
    root = tmp_path / "repo"
    for relative in FILES:
        source = REPO_ROOT / relative
        destination = root / relative
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, destination)
    return root


def run(root: Path, *args: str) -> subprocess.CompletedProcess[str]:
    """用同一个解释器跑脚本，--root 指向假仓库。"""
    return subprocess.run(
        [sys.executable, str(SCRIPT), *args, "--root", str(root)],
        capture_output=True,
        text=True,
        encoding="utf-8",
        check=False,
    )


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def snapshot(root: Path) -> dict[str, bytes]:
    """假仓库里全部文件的内容，用来断言"什么都没改"。"""
    return {
        path.relative_to(root).as_posix(): path.read_bytes()
        for path in sorted(root.rglob("*"))
        if path.is_file()
    }


def before_anchor(path: Path) -> str:
    text = read(path)
    assert ANCHOR in text, f"{path} 里没有锚点"
    return text[: text.index(ANCHOR)]


def app_topics_block(path: Path) -> str:
    text = read(path)
    start = text.index("add_library(app_topics INTERFACE")
    return text[start : text.index(")", start) + 1]


def all_count(path: Path) -> int:
    match = re.search(r"std::array<const topic::TopicBase \*, (\d+)>", read(path))
    assert match is not None
    return int(match.group(1))


def test_generates_files_and_contact_points(fake_root: Path) -> None:
    result = run(fake_root, CAPABILITY)
    assert result.returncode == 0, result.stderr

    header = fake_root / f"app/{CAPABILITY}/{CAPABILITY}.hpp"
    source = fake_root / f"app/{CAPABILITY}/{CAPABILITY}.cpp"
    test_source = fake_root / f"test/host/unit/{CAPABILITY}/{CAPABILITY}_test.cpp"
    for path in (header, source, test_source):
        assert path.is_file(), path

    # 头文件：保护宏、命名空间、类名、init/step/Report 都在，末尾有换行。
    header_text = read(header)
    assert "#ifndef POWER_LIMIT_POWER_LIMIT_HPP" in header_text
    assert "#define POWER_LIMIT_POWER_LIMIT_HPP" in header_text
    assert f"namespace {CAPABILITY}" in header_text
    assert f"class {CLASS} final" in header_text
    assert "struct Parameters" in header_text
    assert "struct Config" in header_text
    assert "struct Report" in header_text
    assert "bool init(const Config &config) noexcept;" in header_text
    assert "void step(hal::os::Microseconds now) noexcept;" in header_text
    assert 'include "hal/os/clock.hpp"' in header_text
    for path in (header, source, test_source):
        assert read(path).endswith("\n")
        assert "\r" not in read(path)

    # app/CMakeLists.txt：能力 target 与链接写在锚点之前，锚点还在。
    app_cmake = fake_root / "app/CMakeLists.txt"
    prefix = before_anchor(app_cmake)
    assert f"app_library(app_{CAPABILITY}" in prefix
    assert f"target_link_libraries(app_{CAPABILITY} PUBLIC" in prefix
    assert "app_topics" in prefix
    assert "hal_os" in prefix
    assert prefix.index(f"app_library(app_{CAPABILITY}") < prefix.index(
        f"target_link_libraries(app_{CAPABILITY}"
    )

    # test/host/CMakeLists.txt：host_test 写在锚点之前。
    host_prefix = before_anchor(fake_root / "test/host/CMakeLists.txt")
    assert f"host_test({CAPABILITY}" in host_prefix
    assert f"SOURCES unit/{CAPABILITY}/{CAPABILITY}_test.cpp" in host_prefix
    assert f"LINK app_{CAPABILITY}" in host_prefix

    # arch_check.py：WHITELIST["app"] 里多了一项。
    arch_text = read(fake_root / "tool/ci/arch_check.py")
    assert arch_text.count(f'"{CAPABILITY}",') == 1
    app_block_start = arch_text.index('"app": {')
    app_block_end = arch_text.index("},", app_block_start)
    assert f'"{CAPABILITY}",' in arch_text[app_block_start:app_block_end]


def test_dry_run_changes_nothing(fake_root: Path) -> None:
    before = snapshot(fake_root)
    result = run(
        fake_root,
        CAPABILITY,
        "--topic",
        "test_topic",
        "--profile",
        PROFILE,
        "--dry-run",
    )
    assert result.returncode == 0, result.stderr
    assert snapshot(fake_root) == before
    assert not (fake_root / "app" / CAPABILITY).exists()
    assert not (fake_root / "app" / "topics" / "test_topic.hpp").exists()
    # 打印里要能看到要新建、要改的文件与组合根代码。
    assert f"app/{CAPABILITY}/{CAPABILITY}.hpp" in result.stdout
    assert "app/topics/test_topic.hpp" in result.stdout
    assert "app/CMakeLists.txt" in result.stdout
    assert f"g_{CAPABILITY}" in result.stdout


def test_existing_capability_is_rejected(fake_root: Path) -> None:
    capability_dir = fake_root / "app" / CAPABILITY
    capability_dir.mkdir(parents=True)
    marker = capability_dir / "keep.txt"
    marker.write_text("已有目录不能被碰\n", encoding="utf-8")
    before = snapshot(fake_root)

    result = run(fake_root, CAPABILITY)

    assert result.returncode != 0
    assert result.stderr
    assert snapshot(fake_root) == before
    assert not (capability_dir / f"{CAPABILITY}.hpp").exists()


@pytest.mark.parametrize("name", ["Foo", "1x", "class"])
def test_invalid_name_is_rejected(fake_root: Path, name: str) -> None:
    before = snapshot(fake_root)
    result = run(fake_root, name)
    assert result.returncode != 0
    assert result.stderr
    assert snapshot(fake_root) == before
    assert not (fake_root / "app" / name).exists()


def test_topic_adds_header_and_all_entry(fake_root: Path) -> None:
    before_count = all_count(fake_root / "app/topics/all.hpp")
    result = run(fake_root, CAPABILITY, "--topic", "test_topic")
    assert result.returncode == 0, result.stderr

    topic_header = fake_root / "app/topics/test_topic.hpp"
    assert topic_header.is_file()
    topic_text = read(topic_header)
    assert "#ifndef TOPICS_TEST_TOPIC_HPP" in topic_text
    assert "namespace topics::test_topic" in topic_text
    assert "struct Sample" in topic_text
    assert 'inline topic::Topic<Sample> sample{"test_topic.sample"};' in topic_text

    # ALL 清单：include、项与长度都改了。
    all_text = read(fake_root / "app/topics/all.hpp")
    assert '#include "topics/test_topic.hpp"' in all_text
    assert "&test_topic::sample" in all_text
    assert all_count(fake_root / "app/topics/all.hpp") == before_count + 1
    assert all_text.count("&test_topic::sample") == 1

    # app_topics 的文件列表里也加了。
    assert "topics/test_topic.hpp" in app_topics_block(fake_root / "app/CMakeLists.txt")

    # bringup 的宿主测试按个数核对 ALL：计数也要 +1，否则全量宿主测试会挂。
    bringup_test = read(fake_root / "test/host/unit/bringup/bringup_test.cpp")
    assert f"topics::ALL.size() == {before_count + 1}U" in bringup_test


def test_profile_adds_capability_and_parameters(fake_root: Path) -> None:
    result = run(fake_root, CAPABILITY, "--profile", PROFILE)
    assert result.returncode == 0, result.stderr

    profile_text = read(fake_root / f"config/profiles/{PROFILE}/profile.cmake")
    match = re.search(r"^set\(CAPABILITIES ([^)]*)\)$", profile_text, re.MULTILINE)
    assert match is not None
    items = match.group(1).split()
    assert items[-1] == CAPABILITY
    assert items.count(CAPABILITY) == 1

    params_text = read(fake_root / f"config/profiles/{PROFILE}/params.hpp")
    assert f'#include "{CAPABILITY}/{CAPABILITY}.hpp"' in params_text
    assert (
        f"inline constexpr {CAPABILITY}::{CLASS}::Parameters {CAPABILITY.upper()}{{}};"
        in params_text
    )
    assert params_text.endswith("\n")


def test_tunable_generates_param_group(fake_root: Path) -> None:
    result = run(fake_root, CAPABILITY, "--tunable")
    assert result.returncode == 0, result.stderr

    header_text = read(fake_root / f"app/{CAPABILITY}/{CAPABILITY}.hpp")
    assert '#include "middleware/param/field.hpp"' in header_text
    assert '#include "middleware/param/group.hpp"' in header_text
    assert "struct Tunable" in header_text
    assert "float gain;" in header_text
    assert "TUNABLE_FIELDS" in header_text
    assert "static_assert(param::check_fields<Tunable>(TUNABLE_FIELDS)" in header_text
    assert "param::Group<Tunable> parameters_{TUNABLE_FIELDS};" in header_text
    assert "param::Group<Tunable> &parameters() noexcept" in header_text
    assert "Tunable tunable;" in header_text

    source_text = read(fake_root / f"app/{CAPABILITY}/{CAPABILITY}.cpp")
    assert "parameters_.init(config.parameters.tunable);" in source_text
    assert "parameters_.take(candidate)" in source_text
    assert "parameters_.accept();" in source_text

    test_text = read(fake_root / f"test/host/unit/{CAPABILITY}/{CAPABILITY}_test.cpp")
    assert f"request({CAPABILITY}::Tunable{{2.0F}})" in test_text
    assert "applied_sequence() == capability.parameters().sequence()" in test_text

    # 链接加了 middleware_param；可调参数组用 hal::os 的临界区，宿主测试要链接 platform_mock。
    assert "middleware_param" in before_anchor(fake_root / "app/CMakeLists.txt")
    host_prefix = before_anchor(fake_root / "test/host/CMakeLists.txt")
    assert f"LINK app_{CAPABILITY} platform_mock" in host_prefix
    assert f'g_param.add("{CAPABILITY}", g_{CAPABILITY}.parameters())' in result.stdout


def test_second_run_is_rejected(fake_root: Path) -> None:
    first = run(fake_root, CAPABILITY)
    assert first.returncode == 0, first.stderr
    before = snapshot(fake_root)

    second = run(fake_root, CAPABILITY)

    assert second.returncode != 0
    assert second.stderr
    assert snapshot(fake_root) == before
    assert read(fake_root / "tool/ci/arch_check.py").count(f'"{CAPABILITY}",') == 1


def test_missing_anchor_is_rejected(fake_root: Path) -> None:
    app_cmake = fake_root / "app/CMakeLists.txt"
    text = read(app_cmake)
    assert ANCHOR in text
    app_cmake.write_bytes(text.replace(ANCHOR + "\n", "").encode("utf-8"))
    before = snapshot(fake_root)

    result = run(fake_root, CAPABILITY)

    assert result.returncode != 0
    assert "锚点" in result.stderr
    assert snapshot(fake_root) == before
    assert not (fake_root / "app" / CAPABILITY).exists()

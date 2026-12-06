# ruff: noqa: EXE002, RUF100
# 部分工作区把文件标成可执行（git 索引未必跟随）；脚本按 python3 调用，放行 EXE002。
"""新增能力的脚手架：生成能力、宿主测试、topic 与各接触点的改动。

用法：
    python3 tool/scaffold/new_capability.py <名字> [--tunable] [--topic <名字>]
        [--profile <profile>] [--dry-run] [--root <仓库根>]

生成（只新建，不覆盖已有文件）：
    app/<名字>/<名字>.hpp、app/<名字>/<名字>.cpp、test/host/unit/<名字>/<名字>_test.cpp
    --topic <名字> 再加 app/topics/<名字>.hpp

修改接触点（找不到锚点就报错退出，什么都不改）：
    app/CMakeLists.txt、tool/ci/arch_check.py、test/host/CMakeLists.txt
    --topic 再改 app/CMakeLists.txt 的 app_topics 文件列表、app/topics/all.hpp
        与 test/host/unit/bringup/bringup_test.cpp 的 ALL 计数
    --profile 再改 config/profiles/<profile>/{profile.cmake,params.hpp}

组合根（config/assembly/<profile>.cpp）不改，最后打印要加的代码。
--dry-run 只打印，不写任何文件。
"""

from __future__ import annotations

import argparse
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from string import Template

NAME_PATTERN = re.compile(r"^[a-z][a-z0-9_]*$")
PROFILE_PATTERN = re.compile(r"^[A-Za-z0-9_]+$")
ANCHOR = "# ---- 新能力加在这一行之前（tool/scaffold/new_capability.py 按它定位） ----"

# C++ 关键字（含 C++20 的保留字与替代记号）：名字不能与它们重名。
CXX_KEYWORDS = frozenset(
    {
        "alignas",
        "alignof",
        "and",
        "and_eq",
        "asm",
        "auto",
        "bitand",
        "bitor",
        "bool",
        "break",
        "case",
        "catch",
        "char",
        "char8_t",
        "char16_t",
        "char32_t",
        "class",
        "co_await",
        "co_return",
        "co_yield",
        "compl",
        "concept",
        "const",
        "consteval",
        "constexpr",
        "constinit",
        "const_cast",
        "continue",
        "decltype",
        "default",
        "delete",
        "do",
        "double",
        "dynamic_cast",
        "else",
        "enum",
        "explicit",
        "export",
        "extern",
        "false",
        "float",
        "for",
        "friend",
        "goto",
        "if",
        "inline",
        "int",
        "long",
        "mutable",
        "namespace",
        "new",
        "noexcept",
        "not",
        "not_eq",
        "nullptr",
        "operator",
        "or",
        "or_eq",
        "private",
        "protected",
        "public",
        "register",
        "reinterpret_cast",
        "requires",
        "return",
        "short",
        "signed",
        "sizeof",
        "static",
        "static_assert",
        "static_cast",
        "struct",
        "switch",
        "template",
        "this",
        "thread_local",
        "throw",
        "true",
        "try",
        "typedef",
        "typeid",
        "typename",
        "union",
        "unsigned",
        "using",
        "virtual",
        "void",
        "volatile",
        "wchar_t",
        "while",
        "xor",
        "xor_eq",
    }
)

# ---- C++ 模板（照现有能力的写法；clang-format 18 已核对，生成后不用再格式化） ----

HEADER_TEMPLATE = Template("""#ifndef $guard
#define $guard

#include "hal/os/clock.hpp"

#include <cstdint>

// $name：能力骨架（由 tool/scaffold/new_capability.py 生成）。能力零 RTOS，只提供 init()/step()，
// 线程、周期与优先级由组合根的任务表决定。
//
// 骨架里没有依赖；需要硬件时把契约指针放进 Config，由组合根注入。
// 参数放进 Parameters，由 profile 的 params.hpp 给出。

namespace $name
{

/**
 * @brief 能力骨架。
 * @note init() 检查参数并取得需要的句柄；step() 每拍调用一次，不做阻塞操作。
 */
class $class final
{
  public:
    /** 参数：骨架里留空，按需要加字段（只用 32 位量）。 */
    struct Parameters
    {
    };

    struct Config
    {
        Parameters parameters;
    };

    /** 运行期的计数，供调试器与测试查看。 */
    struct Report
    {
        std::uint32_t steps{0U};
        hal::os::Microseconds last_step_us{0U};
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    void step(hal::os::Microseconds now) noexcept;

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    Parameters parameters_{};
    Report report_{};
};

} // namespace $name

#endif // $guard
""")

TUNABLE_HEADER_TEMPLATE = Template("""#ifndef $guard
#define $guard

#include "hal/os/clock.hpp"
#include "middleware/param/field.hpp"
#include "middleware/param/group.hpp"

#include <array>
#include <cstddef>
#include <cstdint>

// $name：能力骨架（由 tool/scaffold/new_capability.py 生成）。能力零 RTOS，只提供 init()/step()，
// 线程、周期与优先级由组合根的任务表决定。
//
// 骨架里没有依赖；需要硬件时把契约指针放进 Config，由组合根注入。
// 可调参数由 param::Group 管理：调试器改 pending 再要求生效，step() 里 take() 后 accept()。

namespace $name
{

/** 可调参数：字段表 TUNABLE_FIELDS 逐项对应这里的字段，全部是 32 位量。 */
struct Tunable
{
    float gain;
};

/** 字段表：名字相对组名写，偏移是字段在 Tunable 里的字节偏移；加字段时同步加一项。 */
inline constexpr std::array<param::Field, 1> TUNABLE_FIELDS{
    {{"gain", param::FieldType::FLOAT, offsetof(Tunable, gain)}}};

/**
 * @brief 能力骨架。
 * @note init() 检查参数并取得需要的句柄；step() 每拍调用一次，不做阻塞操作。
 */
class $class final
{
  public:
    /** 参数：可调部分之外的安全参数放这里；骨架里先只有可调部分。 */
    struct Parameters
    {
        Tunable tunable;
    };

    struct Config
    {
        Parameters parameters;
    };

    /** 运行期的计数，供调试器与测试查看。 */
    struct Report
    {
        std::uint32_t steps{0U};
        hal::os::Microseconds last_step_us{0U};
    };

    [[nodiscard]] bool init(const Config &config) noexcept;

    void step(hal::os::Microseconds now) noexcept;

    /** 登记表与测试用：可调参数组。 */
    [[nodiscard]] param::Group<Tunable> &parameters() noexcept
    {
        return parameters_;
    }

    [[nodiscard]] const Report &report() const noexcept
    {
        return report_;
    }

  private:
    param::Group<Tunable> parameters_{TUNABLE_FIELDS};
    Report report_{};
};

static_assert(param::check_fields<Tunable>(TUNABLE_FIELDS), "$name 的字段表要覆盖 Tunable 的每个字段");

} // namespace $name

#endif // $guard
""")

SOURCE_TEMPLATE = Template("""#include "$name/$name.hpp"

namespace $name
{

bool $class::init(const Config &config) noexcept
{
    // 骨架：Parameters 还没有字段；加了字段后在这里检查，不合法时返回 false。
    parameters_ = config.parameters;
    report_ = Report{};
    return true;
}

void $class::step(hal::os::Microseconds now) noexcept
{
    ++report_.steps;
    report_.last_step_us = now;
}

} // namespace $name
""")

TUNABLE_SOURCE_TEMPLATE = Template("""#include "$name/$name.hpp"

namespace $name
{

bool $class::init(const Config &config) noexcept
{
    // 可调参数的默认值与待生效值都设为 profile 给的值。
    parameters_.init(config.parameters.tunable);
    report_ = Report{};
    return true;
}

void $class::step(hal::os::Microseconds now) noexcept
{
    ++report_.steps;
    report_.last_step_us = now;

    // 有人改过可调参数才 take()；检查通过再 accept()，不通过就 parameters_.reject(...)。
    Tunable candidate{};
    if (parameters_.take(candidate))
    {
        parameters_.accept();
    }
}

} // namespace $name
""")

TEST_TEMPLATE = Template(
    """// $name：能力骨架的宿主测试（由 tool/scaffold/new_capability.py 生成）。
#include "$name/$name.hpp"

#include <cassert>

int main()
{
    $name::$class capability;
    assert(capability.init($name::$class::Config{}));

    capability.step(1000U);
    capability.step(2000U);
    assert(capability.report().steps == 2U);
    assert(capability.report().last_step_us == 2000U);
    return 0;
}
"""
)

TUNABLE_TEST_TEMPLATE = Template(
    """// $name：能力骨架的宿主测试（由 tool/scaffold/new_capability.py 生成）。
#include "$name/$name.hpp"

#include <cassert>

int main()
{
    $name::$class capability;
    assert(capability.init($name::$class::Config{}));

    capability.step(1000U);
    assert(capability.report().steps == 1U);

    // 请求一组可调参数：下一次 step() 取走并换上。
    capability.parameters().request($name::Tunable{2.0F});
    capability.step(2000U);
    assert(capability.parameters().applied_sequence() == capability.parameters().sequence());
    assert(capability.report().steps == 2U);
    return 0;
}
"""
)

TOPIC_TEMPLATE = Template("""#ifndef TOPICS_${upper}_HPP
#define TOPICS_${upper}_HPP

#include "hal/os/clock.hpp"
#include "middleware/topic/topic.hpp"

#include <cstdint>

// $topic：能力发布的 topic 骨架（由 tool/scaffold/new_capability.py 生成）。
// 消息可平凡拷贝、只用 32 位量，总大小不超过 topic::MAX_MESSAGE_SIZE。

namespace topics::$topic
{

/** 示例消息：序号 + 发布时刻，共 8 B；以后换成真正的字段。 */
struct Sample
{
    std::uint32_t sequence;             // 从 1 开始，每次发布加 1
    hal::os::Microseconds timestamp_us; // 发布时刻
};

inline topic::Topic<Sample> sample{"$topic.sample"};

} // namespace topics::$topic

#endif // TOPICS_${upper}_HPP
""")

APP_CMAKE_TEMPLATE = Template(
    """# app_$name：$class 能力（由 tool/scaffold/new_capability.py 生成）。
app_library(app_$name
    $name/$name.cpp
    $name/$name.hpp)
target_link_libraries(app_$name PUBLIC
$links)
"""
)

HOST_CMAKE_TEMPLATE = Template(
    """# $name：$class 能力（由 tool/scaffold/new_capability.py 生成）。
host_test($name
    SOURCES unit/$name/${name}_test.cpp
    LINK $links)
"""
)


class ScaffoldError(Exception):
    """脚手架拒绝执行的原因（打印成中文错误信息后退出）。"""


@dataclass(frozen=True)
class NewFile:
    """要新建的文件。"""

    path: Path
    content: str


@dataclass(frozen=True)
class ChangedFile:
    """要改的文件（content 是改完后的全文）。"""

    path: Path
    content: str


@dataclass
class Plan:
    """一次生成的全部改动；--dry-run 只打印它。"""

    new_files: list[NewFile] = field(default_factory=list)
    changed_files: list[ChangedFile] = field(default_factory=list)
    root_integration: str = ""


# ---- 小工具 ----


def class_name(name: str) -> str:
    """power_limit -> PowerLimit。"""
    return "".join(part.capitalize() for part in name.split("_") if part)


def validate_name(name: str, what: str) -> None:
    if not NAME_PATTERN.fullmatch(name):
        raise ScaffoldError(f"{what}“{name}”不合法：要匹配 [a-z][a-z0-9_]*")
    if name in CXX_KEYWORDS:
        raise ScaffoldError(f"{what}“{name}”是 C++ 关键字，不能做标识符")


def require_file(path: Path) -> Path:
    if not path.is_file():
        raise ScaffoldError(f"找不到文件：{path}")
    return path


def read_text(path: Path) -> str:
    return require_file(path).read_text(encoding="utf-8")


def shown(path: Path, root: Path) -> str:
    """打印用的相对路径；不在仓库里就原样打印。"""
    try:
        return path.relative_to(root).as_posix()
    except ValueError:
        return str(path)


def insert_before_anchor(text: str, anchor: str, block: str, path: Path) -> str:
    """把 block 插在锚点行之前，锚点前后各留一个空行。"""
    count = text.count(anchor)
    if count == 0:
        raise ScaffoldError(f"{path} 里找不到锚点：{anchor}")
    if count > 1:
        raise ScaffoldError(f"{path} 里的锚点出现了 {count} 次，无法确定插入位置")
    index = text.index(anchor)
    before = text[:index].rstrip("\n")
    after = text[index:]
    return f"{before}\n\n{block.rstrip()}\n\n{after}"


def insert_quoted_include(text: str, header: str) -> str:
    """按字母序把 #include "header" 插进已有的引号 include 之间。"""
    line = f'#include "{header}"'
    lines = text.split("\n")
    last_include = None
    for index, existing in enumerate(lines):
        match = re.fullmatch(r'#include "([^"]+)"', existing)
        if match is None:
            continue
        if match.group(1) == header:
            raise ScaffoldError(f"已经 include 了 {header}")
        if match.group(1) > header:
            lines.insert(index, line)
            return "\n".join(lines)
        last_include = index
    if last_include is None:
        raise ScaffoldError(f'找不到可以插入 #include "{header}" 的位置')
    lines.insert(last_include + 1, line)
    return "\n".join(lines)


def matching_brace(text: str, start: int) -> int:
    """从 start 处的 { 找配对的 }，跳过字符串与 # 注释。"""
    depth = 0
    index = start
    in_string = False
    in_comment = False
    while index < len(text):
        char = text[index]
        if in_comment:
            if char == "\n":
                in_comment = False
        elif in_string:
            if char == "\\":
                index += 1
            elif char == '"':
                in_string = False
        elif char == "#":
            in_comment = True
        elif char == '"':
            in_string = True
        elif char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return index
        index += 1
    raise ScaffoldError("括号不配对：找不到 WHITELIST 里 app 段的右花括号")


def add_whitelist_item(text: str, name: str, path: Path) -> str:
    """在 WHITELIST["app"] 的右花括号前加一项。"""
    match = re.search(r'"app"\s*:\s*\{', text)
    if match is None:
        raise ScaffoldError(f'{path} 里找不到 WHITELIST 的 "app": {{ 段')
    open_index = text.index("{", match.start())
    close_index = matching_brace(text, open_index)
    block = text[open_index + 1 : close_index]
    entry_pattern = re.compile(
        r'^[ \t]*"' + re.escape(name) + r'",[ \t]*$', re.MULTILINE
    )
    if entry_pattern.search(block):
        raise ScaffoldError(f'{path} 的 WHITELIST["app"] 里已经有 "{name}"')
    indent_match = re.search(r'\n([ \t]+)"', block)
    if indent_match is None:
        raise ScaffoldError(f"{path} 的 WHITELIST 里 app 段没有可参照的缩进")
    indent = indent_match.group(1)
    line_start = text.rfind("\n", 0, close_index) + 1
    if text[line_start:close_index].strip():
        raise ScaffoldError(f"{path} 的 WHITELIST 里 app 段的右花括号不在行首")
    entry = f'{indent}"{name}",\n'
    return text[:line_start] + entry + text[line_start:]


def add_topic_to_app_topics(text: str, topic: str, path: Path) -> str:
    """把 topics/<topic>.hpp 按字母序加进 app_topics 的文件列表。"""
    lines = text.split("\n")
    start = None
    for index, line in enumerate(lines):
        if line.startswith("add_library(app_topics INTERFACE"):
            start = index
            break
    if start is None:
        raise ScaffoldError(f"{path} 里找不到 add_library(app_topics INTERFACE")
    end = None
    for index in range(start + 1, len(lines)):
        if lines[index].rstrip().endswith(")"):
            end = index
            break
    if end is None:
        raise ScaffoldError(f"{path} 里 app_topics 的文件列表没有右括号")
    last = lines[end].rstrip()
    items = [line.strip() for line in lines[start + 1 : end]]
    items.append(last[:-1].strip())
    item = f"topics/{topic}.hpp"
    if item in items:
        raise ScaffoldError(f"{path} 的 app_topics 里已经有 {item}")
    items.append(item)
    block = [f"    {entry}" for entry in sorted(items)]
    block[-1] += ")"
    lines[start + 1 : end + 1] = block
    return "\n".join(lines)


# ---- app/topics/all.hpp 的 ALL 数组：按 clang-format 18 的列布局重新排版 ----
#
# clang-format 的规则（clang/lib/Format/FormatToken.cpp，18.1.8）：
# - C++11 花括号列表在元素少于 19 项时一项一行，不做列布局；
# - 否则在列宽不超过 120、且任一非末列的最长与最短项相差不超过 10 的前提下，
#   选行数最少的列布局（同列数时取列数少的）；
# - 每列按最长的一项补空格对齐，行内项之间一个空格。

ALL_PATTERN = re.compile(
    r"(inline constexpr std::array<const topic::TopicBase \*, )(?P<count>\d+)"
    r"(> ALL\{\n)(?P<body>.*?)(\n\};)",
    re.DOTALL,
)
ALL_ITEM_PATTERN = re.compile(r"&[A-Za-z_][A-Za-z0-9_:]*")
# bringup 的宿主测试按个数核对 topics::ALL 是否列全：新增 topic 时它也要 +1
ALL_SIZE_PATTERN = re.compile(r"topics::ALL\.size\(\) == (\d+)U")
COLUMN_LIMIT = 120
ALL_INDENT = "    "


def column_formats(item_lengths: list[int]) -> list[tuple[int, list[int], int, int]]:
    """枚举候选列布局：(列数, 每列最宽的项, 总宽, 行数)，按列数升序。"""
    formats: list[tuple[int, list[int], int, int]] = []
    for columns in range(1, COLUMN_LIMIT // 3 + 1):
        sizes = [0] * columns
        mins = [COLUMN_LIMIT] * columns
        line_count = 1
        column = 0
        has_full_row = False
        for length in item_lengths:
            if column == columns:
                line_count += 1
                column = 0
            if column == columns - 1:
                has_full_row = True
            sizes[column] = max(sizes[column], length)
            mins[column] = min(mins[column], length)
            column += 1
        if not has_full_row:
            break
        total_width = columns - 1 + sum(sizes)
        # 某一非末列的长短差太大时不采用这一列数（避免大片空格）。
        if any(sizes[index] - mins[index] > 10 for index in range(columns - 1)):
            continue
        if total_width > COLUMN_LIMIT and columns > 1:
            continue
        formats.append((columns, sizes, total_width, line_count))
    return formats


def choose_column_format(
    formats: list[tuple[int, list[int], int, int]], remaining: int
) -> tuple[int, list[int], int, int]:
    """选列数：在放得下的布局里取行数最少的，行数相同时取列数少的。"""
    best: tuple[int, list[int], int, int] | None = None
    for candidate in reversed(formats):
        columns, _sizes, total_width, line_count = candidate
        if total_width <= remaining or columns == 1:
            if best is not None and line_count > best[3]:
                break
            best = candidate
    if best is None:
        raise ScaffoldError("无法为 topics::ALL 选择列布局")
    return best


def format_all_items(items: list[str]) -> str:
    """把 ALL 数组的元素排成 clang-format 18 的输出（不含首尾的括号行）。"""
    cells = [f"{item}," for item in items]
    if len(cells) < 19:
        return "\n".join(ALL_INDENT + cell for cell in cells)
    formats = column_formats([len(cell) for cell in cells])
    columns, sizes, _total_width, _line_count = choose_column_format(
        formats, COLUMN_LIMIT - len(ALL_INDENT)
    )
    lines = []
    for start in range(0, len(cells), columns):
        row = cells[start : start + columns]
        parts = [ALL_INDENT]
        for index, cell in enumerate(row):
            parts.append(cell)
            if index + 1 < len(row):
                parts.append(" " * (sizes[index] - len(cell) + 1))
        lines.append("".join(parts))
    return "\n".join(lines)


def bump_all_size_assertion(text: str, path: Path) -> str:
    """把 bringup 宿主测试里 topics::ALL.size() == N U 的 N 加 1（找不到或不止一处就报错）。"""
    matches = list(ALL_SIZE_PATTERN.finditer(text))
    if len(matches) != 1:
        raise ScaffoldError(
            f"{path} 里应该恰好有一处 topics::ALL.size() == …（实际 {len(matches)} 处）"
        )
    match = matches[0]
    return text[: match.start(1)] + str(int(match.group(1)) + 1) + text[match.end(1) :]


def add_all_entry(text: str, topic: str, path: Path) -> str:
    """往 topics::ALL 末尾加 &<topic>::sample，并把数组长度 +1。"""
    match = ALL_PATTERN.search(text)
    if match is None:
        raise ScaffoldError(f"{path} 里找不到 topics::ALL 的数组定义")
    count = int(match.group("count"))
    items = ALL_ITEM_PATTERN.findall(match.group("body"))
    if len(items) != count:
        raise ScaffoldError(
            f"{path} 的 topics::ALL 声明有 {count} 项，实际解析出 {len(items)} 项"
        )
    item = f"&{topic}::sample"
    if item in items:
        raise ScaffoldError(f"{path} 的 topics::ALL 里已经有 {item}")
    body = format_all_items([*items, item])
    replacement = f"{match.group(1)}{count + 1}{match.group(3)}{body}{match.group(5)}"
    return text[: match.start()] + replacement + text[match.end() :]


# ---- 生成内容 ----


def capability_header(name: str, cls: str, tunable: bool) -> str:
    template = TUNABLE_HEADER_TEMPLATE if tunable else HEADER_TEMPLATE
    return template.substitute(
        {"name": name, "class": cls, "guard": f"{name.upper()}_{name.upper()}_HPP"}
    )


def capability_source(name: str, cls: str, tunable: bool) -> str:
    template = TUNABLE_SOURCE_TEMPLATE if tunable else SOURCE_TEMPLATE
    return template.substitute({"name": name, "class": cls})


def capability_test(name: str, cls: str, tunable: bool) -> str:
    template = TUNABLE_TEST_TEMPLATE if tunable else TEST_TEMPLATE
    return template.substitute({"name": name, "class": cls})


def topic_header(topic: str) -> str:
    return TOPIC_TEMPLATE.substitute(topic=topic, upper=topic.upper())


def app_cmake_block(name: str, cls: str, tunable: bool) -> str:
    links = ["app_topics", "hal_os"]
    if tunable:
        links.append("middleware_param")
    link_lines = "\n".join(f"    {link}" for link in links)
    return APP_CMAKE_TEMPLATE.substitute(
        {"name": name, "class": cls, "links": link_lines}
    )


def host_cmake_block(name: str, cls: str, tunable: bool) -> str:
    # 可调参数组用 hal::os 的临界区：测试要链接 platform_mock 提供实现
    links = f"app_{name} platform_mock" if tunable else f"app_{name}"
    return HOST_CMAKE_TEMPLATE.substitute({"name": name, "class": cls, "links": links})


def profile_params_block(name: str, cls: str) -> str:
    return (
        f"// {name}：{cls} 能力的参数（由 tool/scaffold/new_capability.py 生成）。\n"
        f"inline constexpr {name}::{cls}::Parameters {name.upper()}{{}};"
    )


def add_profile_capability(text: str, name: str, path: Path) -> str:
    pattern = re.compile(r"^set\(CAPABILITIES[^)\n]*\)[ \t]*$", re.MULTILINE)
    match = pattern.search(text)
    if match is None:
        raise ScaffoldError(f"{path} 里找不到 set(CAPABILITIES ...) 行")
    items = match.group(0)[len("set(CAPABILITIES") : -1].split()
    if name in items:
        raise ScaffoldError(f"{path} 的 CAPABILITIES 里已经有 {name}")
    replacement = match.group(0)[:-1] + f" {name})"
    return text[: match.start()] + replacement + text[match.end() :]


def add_profile_params(text: str, name: str, cls: str, path: Path) -> str:
    text = insert_quoted_include(text, f"{name}/{name}.hpp")
    marker = "} // namespace params"
    if text.count(marker) != 1:
        raise ScaffoldError(f"{path} 里找不到唯一的 {marker}")
    before = text[: text.index(marker)].rstrip("\n")
    after = text[text.index(marker) :]
    return f"{before}\n\n{profile_params_block(name, cls)}\n\n{after}"


def root_integration(name: str, cls: str, profile: str | None, tunable: bool) -> str:
    if profile is None:
        config = f"{name}::{cls}::Parameters{{}}"
    else:
        config = f"params::{name.upper()}"
    lines = [
        f'#include "{name}/{name}.hpp"',
        "",
        f"{name}::{cls} g_{name};",
        "",
        f"void {name}_step(hal::os::Microseconds now)",
        "{",
        f"    g_{name}.step(now);",
        "}",
        "",
        "// boot_init()：各能力 init() 之后、g_runner.init() 之前",
        f"g_{name}.init({name}::{cls}::Config{{{config}}}) &&",
    ]
    if tunable:
        lines.append(f'g_param.add("{name}", g_{name}.parameters()) &&')
    lines += [
        "",
        "// TASKS 数组长度 +1，并加一行（周期与优先级按需要改）",
        f'{{"{name}", 512U, 10U, scheduler::every_ms(10U), {{{name}_step}}}},',
    ]
    return "\n".join(lines)


# ---- 规划与写入 ----


def build_plan(root: Path, args: argparse.Namespace) -> Plan:
    name: str = args.name
    validate_name(name, "能力名")
    app_dir = root / "app" / name
    if app_dir.exists():
        raise ScaffoldError(f"app/{name} 已存在，拒绝覆盖")
    test_file = root / "test" / "host" / "unit" / name / f"{name}_test.cpp"
    if test_file.exists():
        raise ScaffoldError(f"test/host/unit/{name}/{name}_test.cpp 已存在，拒绝覆盖")
    if args.topic is not None:
        validate_name(args.topic, "topic 名")
        topic_file = root / "app" / "topics" / f"{args.topic}.hpp"
        if topic_file.exists():
            raise ScaffoldError(f"app/topics/{args.topic}.hpp 已存在，拒绝覆盖")
    if args.profile is not None:
        if not PROFILE_PATTERN.fullmatch(args.profile):
            raise ScaffoldError(f"profile 名“{args.profile}”不合法")
        profile_dir = root / "config" / "profiles" / args.profile
        if not profile_dir.is_dir():
            raise ScaffoldError(f"找不到 profile：config/profiles/{args.profile}")
    if not (root / "app").is_dir():
        raise ScaffoldError(f"{root} 不像仓库根：没有 app/ 目录")

    cls = class_name(name)
    plan = Plan(
        root_integration=root_integration(name, cls, args.profile, args.tunable)
    )

    # 新建的文件。
    plan.new_files.append(
        NewFile(
            root / "app" / name / f"{name}.hpp",
            capability_header(name, cls, args.tunable),
        )
    )
    plan.new_files.append(
        NewFile(
            root / "app" / name / f"{name}.cpp",
            capability_source(name, cls, args.tunable),
        )
    )
    plan.new_files.append(NewFile(test_file, capability_test(name, cls, args.tunable)))
    if args.topic is not None:
        plan.new_files.append(
            NewFile(
                root / "app" / "topics" / f"{args.topic}.hpp", topic_header(args.topic)
            )
        )

    # app/CMakeLists.txt：能力 target（与 topic 文件列表）。
    app_cmake_path = root / "app" / "CMakeLists.txt"
    app_cmake = read_text(app_cmake_path)
    app_cmake = insert_before_anchor(
        app_cmake, ANCHOR, app_cmake_block(name, cls, args.tunable), app_cmake_path
    )
    if args.topic is not None:
        app_cmake = add_topic_to_app_topics(app_cmake, args.topic, app_cmake_path)
    plan.changed_files.append(ChangedFile(app_cmake_path, app_cmake))

    # tool/ci/arch_check.py：能力目录白名单。
    arch_path = root / "tool" / "ci" / "arch_check.py"
    plan.changed_files.append(
        ChangedFile(
            arch_path, add_whitelist_item(read_text(arch_path), name, arch_path)
        )
    )

    # test/host/CMakeLists.txt：宿主测试。
    host_cmake_path = root / "test" / "host" / "CMakeLists.txt"
    plan.changed_files.append(
        ChangedFile(
            host_cmake_path,
            insert_before_anchor(
                read_text(host_cmake_path),
                ANCHOR,
                host_cmake_block(name, cls, args.tunable),
                host_cmake_path,
            ),
        )
    )

    # app/topics/all.hpp：include 与 ALL 清单。
    if args.topic is not None:
        all_path = root / "app" / "topics" / "all.hpp"
        all_text = read_text(all_path)
        all_text = insert_quoted_include(all_text, f"topics/{args.topic}.hpp")
        all_text = add_all_entry(all_text, args.topic, all_path)
        plan.changed_files.append(ChangedFile(all_path, all_text))
        bringup_test_path = (
            root / "test" / "host" / "unit" / "bringup" / "bringup_test.cpp"
        )
        plan.changed_files.append(
            ChangedFile(
                bringup_test_path,
                bump_all_size_assertion(
                    read_text(bringup_test_path), bringup_test_path
                ),
            )
        )

    # profile：能力清单与参数。
    if args.profile is not None:
        profile_dir = root / "config" / "profiles" / args.profile
        profile_path = profile_dir / "profile.cmake"
        plan.changed_files.append(
            ChangedFile(
                profile_path,
                add_profile_capability(read_text(profile_path), name, profile_path),
            )
        )
        params_path = profile_dir / "params.hpp"
        plan.changed_files.append(
            ChangedFile(
                params_path,
                add_profile_params(read_text(params_path), name, cls, params_path),
            )
        )

    return plan


def write_plan(plan: Plan) -> None:
    """先写新文件，再改接触点；内容都是 UTF-8、LF、以换行结尾。"""
    for new_file in plan.new_files:
        new_file.path.parent.mkdir(parents=True, exist_ok=True)
        new_file.path.write_bytes(new_file.content.encode("utf-8"))
    for changed in plan.changed_files:
        changed.path.write_bytes(changed.content.encode("utf-8"))


def print_plan(plan: Plan, root: Path, dry_run: bool) -> None:
    if dry_run:
        print("（dry-run：不写文件）")
    for new_file in plan.new_files:
        print(f"新建：{shown(new_file.path, root)}")
    for changed in plan.changed_files:
        print(f"修改：{shown(changed.path, root)}")
    print()
    print("组合根（config/assembly/<profile>.cpp）要加的代码：")
    print(plan.root_integration)


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="新增能力的脚手架：生成能力、宿主测试、topic 与接触点的改动。",
    )
    parser.add_argument("name", help="能力名（小写字母、数字与下划线，如 power_limit）")
    parser.add_argument(
        "--tunable", action="store_true", help="同时生成 param::Group 可调参数骨架"
    )
    parser.add_argument(
        "--topic", metavar="名字", help="生成 app/topics/<名字>.hpp 并加入 ALL 清单"
    )
    parser.add_argument(
        "--profile", metavar="profile", help="改 config/profiles/<profile> 的清单与参数"
    )
    parser.add_argument(
        "--dry-run", action="store_true", help="只打印要新建、要改的文件，不写"
    )
    parser.add_argument(
        "--root", type=Path, default=None, help="仓库根；默认由脚本位置推算"
    )
    return parser.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.root is None:
        root = Path(__file__).resolve().parents[2]
    else:
        root = args.root
    root = root.resolve()
    try:
        plan = build_plan(root, args)
    except ScaffoldError as error:
        print(f"错误：{error}", file=sys.stderr)
        return 1
    print_plan(plan, root, args.dry_run)
    if not args.dry_run:
        write_plan(plan)
    return 0


if __name__ == "__main__":
    sys.exit(main())

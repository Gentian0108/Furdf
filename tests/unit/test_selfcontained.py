import ast
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from fakes.scenes import library
from furdf.core import launcher
from helpers.tools import TOOL

OUTSIDE = re.compile(r"(?<![A-Za-z0-9_])(?<!spec/)(docs|examples|tools|tests|skill)/")


def strings_pointing_outside(path) -> list[str]:
    """文件里全部字符串常量（含文档字符串）中，指到 Furdf/ 外面的（命中 OUTSIDE 或含 "../"），按出现顺序。"""
    tree = ast.parse(Path(path).read_text(encoding="utf-8"))
    found = [n for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str) and (OUTSIDE.search(n.value) or "../" in n.value)]
    found.sort(key=lambda n: (n.lineno, n.col_offset))
    return [n.value for n in found]


def copy_tool(tmp_path) -> Path:
    dest = tmp_path / "elsewhere" / "Furdf"
    shutil.copytree(TOOL, dest, ignore=shutil.ignore_patterns("__pycache__"))
    return dest


def test_detector(tmp_path):
    f = tmp_path / "x.py"
    f.write_text('A = "见 docs/usage.md"\nB = "cache/build/plan.json"\nC = "../tools/t"\nD = "spec/examples/arm_3dof.toml"\nE = "selftest/"\n', encoding="utf-8")
    assert strings_pointing_outside(f) == ["见 docs/usage.md", "../tools/t"]


def test_no_string_in_the_tool_folder_points_outside_it():
    assert [(str(f.relative_to(TOOL)), s) for f in sorted(TOOL.rglob("*.py")) for s in strings_pointing_outside(f)] == []


RUN_ALONE = """
import sys
from pathlib import Path
tool, work = Path(sys.argv[1]), sys.argv[2]
sys.path.insert(0, str(tool))
import furdf
assert Path(furdf.__file__).resolve().is_relative_to(tool.resolve()), furdf.__file__
from furdf.core import cli
sys.exit(cli.main(["materials", "--work", work]) or cli.main(["build", "--work", work, "--until", "urdf"]))
"""


def test_copied_tool_folder_works_alone(tmp_path):
    tool, work = copy_tool(tmp_path), tmp_path / "工作 文件夹"
    library.write_work("arm3", work)
    # -I：不读 PYTHONPATH 和当前目录；只有拷出来的那一份 Furdf 在 sys.path 里
    r = subprocess.run([sys.executable, "-I", "-c", RUN_ALONE, str(tool), str(work)], cwd=tmp_path, capture_output=True, text=True,
                       encoding="utf-8", errors="replace")
    assert r.returncode == 0, r.stdout + r.stderr
    assert [n for n in ("structure.txt", "prompt.md", "furdf_format.md", "config_template.toml") if not (work / n).is_file()] == []
    assert list(work.glob("*.urdf")) != []


@pytest.mark.blender
def test_copied_tool_folder_passes_selftest_in_blender(tmp_path):
    blender, _searched = launcher.find_blender(None)
    if blender is None:
        pytest.skip("本机没有 Blender")
    r = subprocess.run([str(blender), "-b", "--factory-startup", "-P", str(copy_tool(tmp_path) / "blender_main.py"), "--", "selftest"],
                       cwd=tmp_path, capture_output=True, text=True, encoding="utf-8", errors="replace",
                       env={**os.environ, "FURDF_HOME": str(tmp_path / "home")})  # 自检记录不落到 ~/.furdf
    assert r.returncode == 0, r.stdout[-2000:] + r.stderr[-2000:]

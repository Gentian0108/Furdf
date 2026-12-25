import re
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]


def test_version():
    import furdf
    assert furdf.__version__ == "0.8.0"


def test_package_is_the_one_inside_Furdf():
    import furdf
    assert Path(furdf.__file__).resolve() == REPO / "Furdf" / "furdf" / "__init__.py"


def test_three_layers_importable():
    import furdf.core, furdf.fusion, furdf.blender  # noqa: F401


def test_entry_folder_and_package_differ_only_by_case():
    # 按目录列表里的确切名字比：macOS、Windows 的文件系统不分大小写，.exists() 会把 Furdf.py 当成 furdf.py
    assert "Furdf" in {p.name for p in REPO.iterdir()}                          # 脚本文件夹首字母大写
    names = {p.name for p in (REPO / "Furdf").iterdir()}
    assert sorted(n for n in names if n.lower() == "furdf") == ["furdf"]         # 代码包小写，且只有它一个
    assert "furdf.py" not in names                                              # 不许有和代码包完全同名的入口（Furdf.py 是 Fusion 要的入口，可以有）


def test_exact_name_check_tells_Furdf_py_from_furdf_py(tmp_path):
    (tmp_path / "Furdf.py").write_text("", encoding="utf-8")
    assert "furdf.py" not in {p.name for p in tmp_path.iterdir()}
    (tmp_path / "furdf.py").write_text("", encoding="utf-8")   # 不分大小写的文件系统上这是同一个文件，只剩一个名字
    assert {p.name for p in tmp_path.iterdir()} & {"furdf.py", "Furdf.py"}


def test_tests_see_only_this_python():
    import sys
    # sys.path 里路径写了 pythonX.Y 的，必须是当前这个版本（Windows 的路径不带版本号，自然不受影响）
    me = f"python{sys.version_info[0]}.{sys.version_info[1]}"
    other = [p for p in sys.path if any(re.fullmatch(r"python\d+\.\d+", part) and part != me for part in Path(p).parts)]
    assert other == []


def test_specs_travel_with_repo():
    if not (REPO / "docs" / "superpowers").is_dir():
        pytest.skip("公开版已删 docs/superpowers/")
    specs = REPO / "docs" / "superpowers" / "specs"
    assert (specs / "2026-12-07-fusion-urdf-config-design.md").is_file()
    assert (specs / "2026-12-07-fusion-urdf-config-code-structure.md").is_file()
    assert (REPO / "docs" / "superpowers" / "plans" / "2026-12-07-furdf-plan-0-overview.md").is_file()

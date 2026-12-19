import json
import shutil

from fakes.scenes import library
from furdf.core import launcher
from helpers.blender_run import run_furdf, run_in_blender
from helpers.build import REPO


def test_check_runs_through_blender_main(tmp_path):
    cfg = library.write_work("arm3", tmp_path)
    r = run_furdf("check", "--config", str(cfg))
    assert r.returncode == 0 and "Traceback" not in r.stdout, r.stdout[-2000:]


def test_exit_codes(tmp_path):
    assert run_furdf("check", "--config", str(tmp_path / "没有.toml")).returncode == 1      # E702
    assert run_furdf("no-such-command").returncode == 2


def test_tool_folder_is_self_contained_and_survives_odd_paths(tmp_path):
    tool, work = tmp_path / "工具 目录#1" / "Furdf", tmp_path / "工作 文件夹"
    shutil.copytree(REPO / "Furdf", tool, ignore=shutil.ignore_patterns("__pycache__"))
    work.mkdir()
    r = run_furdf("check", "--config", str(library.write_work("gantry", work)), tool_dir=tool)
    assert r.returncode == 0, r.stdout[-2000:]


def test_old_blender_writes_error_status(tmp_path):
    cfg = library.write_work("arm3", tmp_path)
    launcher.reset_status(tmp_path / "cache" / "build", state="ok", summary="上一轮：全部完成")   # 模拟双击 rerun 前留下的上一轮
    out = run_in_blender(r'''
import runpy
from furdf.blender import compat
compat.MIN_VERSION = (99, 0, 0)                                       # 假装本机 Blender 太旧
emit({"rc": runpy.run_path(ARGS[1], run_name="furdf_not_main")["main"](["build", "--config", ARGS[0]])})
''', str(cfg), str(REPO / "Furdf" / "blender_main.py"))
    st = json.loads((tmp_path / "cache" / "build" / "status.json").read_text(encoding="utf-8"))
    assert out["rc"] == 1 and st["state"] == "error" and "E708" in st["error"]
    assert st["summary"] is None                                          # 整份重写，上一轮的 summary 不残留


def test_compat_version_gate_and_helpers():
    out = run_in_blender(r'''
import bpy
from furdf.blender import compat
from furdf.core.diag import Diagnostics
old = Diagnostics()
gate = [compat.check_version(old, (4, 1, 9)), compat.check_version(Diagnostics(), (4, 2, 0)), compat.check_version(Diagnostics())]
compat.reset_scene()                     # 先重置：重置之后，之前拿到的 bpy 对象全部作废
m = compat.new_material("m", (0.9, 0.2, 0.1, 1.0))
compat.set_png_output(bpy.context.scene, 1600, 1200)
r = bpy.context.scene.render
emit({"gate": gate, "codes": old.codes(), "msg": old.items[0].message, "objects": len(bpy.data.objects),
      "res": [r.resolution_x, r.resolution_y, r.resolution_percentage], "fmt": r.image_settings.file_format,
      "rgba": [round(c, 3) for c in m.diffuse_color], "min": list(compat.MIN_VERSION)})
''')
    assert out["gate"] == [False, True, True] and out["codes"] == ["E708"]
    assert "4.2" in out["msg"] and "4.1.9" in out["msg"] and out["min"] == [4, 2, 0]
    assert out["objects"] == 0 and out["res"] == [1600, 1200, 100] and out["fmt"] == "PNG"
    assert out["rgba"] == [0.9, 0.2, 0.1, 1.0]

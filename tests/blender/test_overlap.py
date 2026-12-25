import json
import time

import pytest

from fakes.scenes.extra import write_extra
from helpers.blender_run import run_furdf, run_in_blender


def build(cfg, *extra):
    return run_furdf("build", "--config", str(cfg), "--until", "overlap", *extra)


def test_find_overlaps_two_cubes():
    out = run_in_blender('''
from furdf.blender import overlap
def cube(c, s=10.0):
    h = s / 2; v = [(c[0] + x * h, c[1] + y * h, c[2] + z * h) for x in (-1, 1) for y in (-1, 1) for z in (-1, 1)]
    f = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return v, f
emit(overlap.find_overlaps({"a": cube((0, 0, 0)), "b": cube((5, 0, 0)), "c": cube((50, 0, 0))}, {frozenset(("a", "b"))}))
''')
    assert [(p["a"], p["b"], p["adjacent"]) for p in out] == [("a", "b", True)] and out[0]["tri_pairs"] > 0


def test_clash_scene_reports_adjacent_and_other(tmp_path):
    r = build(write_extra("clash", tmp_path))
    assert r.returncode == 0, r.stdout[-3000:]
    data = json.loads((tmp_path / "cache" / "build" / "overlap.json").read_text(encoding="utf-8"))
    assert (data["format"], data["version"], data["pose"], data["links"]) == ("furdf.overlap", 1, "cad", 3) and data["seconds"] >= 0
    assert [(p["a"], p["b"], p["adjacent"]) for p in data["pairs"]] == [("arm_link", "base_link", True), ("base_link", "tool_link", False)]
    assert "I803" in r.stdout and "W806" in r.stdout


def test_collision_off_skips_overlap_and_removes_stale_file(tmp_path):     # Review Focus 4
    cfg = write_extra("clash", tmp_path)
    assert build(cfg).returncode == 0
    stale = tmp_path / "cache" / "build" / "overlap.json"
    assert stale.exists()
    cfg.write_text(cfg.read_text(encoding="utf-8").replace("[robot]\n", "[robot]\ncollision = false\n", 1), encoding="utf-8")
    r = build(cfg)
    assert r.returncode == 0 and not stale.exists() and "<collision>" not in (tmp_path / "clash.urdf").read_text(encoding="utf-8")

    def stamps():
        return json.loads((tmp_path / "cache" / "build" / "stamps.json").read_text(encoding="utf-8"))["overlap"]
    before = stamps()
    time.sleep(1.1)                                             # at 只精确到秒：隔开一秒，重跑了就看得出来
    assert build(cfg).returncode == 0 and stamps() == before    # 输入没变、没有要求的输出：跳过，不会每次都重跑


def test_all_fixed_robot_has_a_cad_pose(tmp_path):              # 没有活动关节时 sample_poses 里没有 "cad"
    r = build(write_extra("brick", tmp_path))
    assert r.returncode == 0, r.stdout[-3000:]
    data = json.loads((tmp_path / "cache" / "build" / "overlap.json").read_text(encoding="utf-8"))
    assert data["pairs"] == [] and data["links"] == 1


CALIB_LIFT_ARM_20MM = """[[frame]]
frame = "arm_link"
relative_to = "base_link"
xyz_mm = [0, 0, 45]
rpy_deg = [0, 0, 0]
joint_positions = { arm_joint = 0 }
source = "测试：把 arm_link 比设计抬高 20 mm"
"""


def test_overlap_uses_fk_not_raw_design_coordinates(tmp_path):          # Review Focus 5
    cfg = write_extra("clash", tmp_path)
    (tmp_path / "calib.toml").write_text(CALIB_LIFT_ARM_20MM, encoding="utf-8")
    r = build(cfg)
    assert r.returncode == 0, r.stdout[-3000:]
    data = json.loads((tmp_path / "cache" / "build" / "overlap.json").read_text(encoding="utf-8"))
    assert data["pairs"] == []                                   # 标定把 arm（连着 tool）抬高 20 mm，CAD 姿态下都离开了底板


def test_failed_overlap_step_removes_the_previous_result(tmp_path):    # 步骤一开始就删旧文件
    out = run_in_blender('''
import sys
from pathlib import Path
from furdf.core.diag import Diagnostics
from furdf.blender import overlap
build = Path(ARGS[0]); (build / "overlap.json").write_text("{}", encoding="utf-8")
class Ctx:
    build_dir = build; diags = Diagnostics()
    def progress(self, *a): pass
try:
    overlap.run(Ctx())
except Exception as e:
    pass
emit({"exists": (build / "overlap.json").exists()})
''', str(tmp_path))
    assert out == {"exists": False}


def test_per_link_collision_false_skips_link_and_preserves_non_adjacency(tmp_path):
    cfg = write_extra("clash", tmp_path)
    # arm_link 在 base_link 和 tool_link 中间：关掉 arm_link 的碰撞体后，arm_link 自身不参与穿插检查，
    # 且 base_link 与 tool_link 仍保持不相邻（报 W806，不误报为相邻 I803）
    text = cfg.read_text(encoding="utf-8").replace('name = "arm_link"\n', 'name = "arm_link"\ncollision = false\n', 1)
    cfg.write_text(text, encoding="utf-8")
    r = build(cfg)
    assert r.returncode == 0, r.stdout[-3000:]
    data = json.loads((tmp_path / "cache" / "build" / "overlap.json").read_text(encoding="utf-8"))
    assert data["links"] == 2
    assert [(p["a"], p["b"], p["adjacent"]) for p in data["pairs"]] == [("base_link", "tool_link", False)]
    assert "W806" in r.stdout and "I803" not in r.stdout
    urdf_xml = (tmp_path / "clash.urdf").read_text(encoding="utf-8")
    assert urdf_xml.count("<visual>") == 3 and urdf_xml.count("<collision>") == 2

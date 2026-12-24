import json
import math

import pytest

from fakes.scenes import library
from fakes.scenes.extra import write_extra
from furdf.core import urdf, vec
from furdf.core.vec import Frame
from helpers.blender_run import run_furdf, run_in_blender
from helpers.build import write_motor
from helpers.outputs import shift_urdf


def build(cfg, *extra):
    return run_furdf("build", "--config", str(cfg), "--until", "fk_check", *extra)


NAN_AND_LONG_NAMES = r"""
import bpy
from pathlib import Path
from furdf.blender import compat, fk_check, preview
from furdf.core import model, urdf
work = Path(ARGS[0])
compat.open_blend(work / "hinge_preview.blend")
robot = model.load_model(work / "cache" / "build" / "model.json")
doc = urdf.read_urdf(work / "hinge.urdf")
info = preview.scan_scene()
for ob, _ in info.meshes:
    ob.name = "长" * 40 + ob.name                  # 超过 63 字节，Blender 会截断；DAE 名必须来自自定义属性
good = fk_check.check(robot, doc, info, work / "meshes")
real = preview.world_matrix
def broken(ob):
    M = real(ob)
    if ob.get("furdf_kind") == "mesh":
        M[0][3] = float("nan")
    return M
preview.world_matrix = broken
bad = fk_check.check(robot, doc, info, work / "meshes")
emit({"good": [good["ok"], good["problems"], len(info.meshes)], "bad": [bad["ok"], bad["problems"], bad["mesh_max_mm"]]})
"""


def fk(work):
    return json.loads((work / "cache" / "build" / "fk_check.json").read_text(encoding="utf-8"))


@pytest.mark.parametrize("scene", library.SCENE_NAMES)                 # 六个，含 messy
def test_every_scene_passes(tmp_path, scene):
    r = build(library.write_work(scene, tmp_path))
    assert r.returncode == 0, r.stdout[-3000:]
    out = fk(tmp_path)
    assert (out["format"], out["version"], out["threshold"], out["ok"]) == ("furdf.fk_check", 1, 0.01, True)
    assert [p["name"] for p in out["poses"]] in (["zero"], ["zero", "cad", "a", "b"])
    assert max(p["max_pos_mm"] for p in out["poses"]) < 0.01 and max(p["max_ang_deg"] for p in out["poses"]) < 0.01
    assert out["mesh_max_mm"] < 0.01 and out["cad_pose_mesh_max_mm"] < 0.01 and out["problems"] == []


def test_wheel_with_motor_is_sampled_off_zero(tmp_path):   # 带型号的轮子走完整条流水线（含 URDF 和 MJCF 的结构比对 E901）
    cfg = library.write_work("wheeled", tmp_path)
    write_motor(tmp_path)
    text = cfg.read_text(encoding="utf-8")
    assert text.count('name = "wheel_1_joint"\n') == 1
    cfg.write_text(text.replace('name = "wheel_1_joint"\n', 'name = "wheel_1_joint"\nmotor = "test_servo"\n'), encoding="utf-8")
    r = build(cfg)
    assert r.returncode == 0, r.stdout[-3000:]
    out = fk(tmp_path)
    poses = {p["name"]: p["q"] for p in out["poses"]}
    assert out["ok"] is True and abs(poses["a"]["wheel_1_joint"]) > 0.1 and abs(poses["b"]["wheel_1_joint"]) > 0.1
    assert 'effort="2.94"' in (tmp_path / "wheeled.urdf").read_text(encoding="utf-8")


def test_cad_pose_check_uses_zero_offset(tmp_path):
    cfg = write_extra("hinge", tmp_path)                    # arm_joint 零位 30°，slide_joint 零位 12 mm
    assert build(cfg).returncode == 0
    out = fk(tmp_path)
    poses = {p["name"]: p["q"] for p in out["poses"]}
    assert poses["cad"] == pytest.approx({"arm_joint": math.radians(30), "slide_joint": 12.0})
    assert poses["a"] == pytest.approx({"arm_joint": math.radians(-90 + 0.3 * 180), "slide_joint": 0.3 * 50})
    assert poses["b"] == pytest.approx({"arm_joint": math.radians(-90 + 0.85 * 180), "slide_joint": 0.85 * 50})
    assert out["ok"] is True and sorted(out["cad_pose_links"]) == ["arm_link", "base_link", "slide_link"]
    res = run_in_blender(NAN_AND_LONG_NAMES, str(tmp_path))
    assert res["good"][:2] == [True, []] and res["good"][2] > 0           # 对象名被截断，照样按 furdf_name 找到 DAE
    assert res["bad"][0] is False and res["bad"][2] >= 1e6 and any("不是有限数字" in x for x in res["bad"][1])   # NaN 不再被 max 吞掉
    # 独立再算一遍：按写出来的 URDF，关节读数等于零位时，每个 link 的网格正好回到设计坐标（根 link 的坐标系就是设计坐标系）
    doc = urdf.read_urdf(tmp_path / "hinge.urdf")
    j, v = {x.name: x for x in doc.joints}, {x.link: x for x in doc.visuals}
    mm = lambda p: vec.mul(p, 1000.0)
    J1 = Frame.from_xyz_rpy(mm(j["arm_joint"].xyz), j["arm_joint"].rpy)
    arm = J1.rotated(J1.direction(j["arm_joint"].axis), math.radians(30))
    J2 = arm.compose(Frame.from_xyz_rpy(mm(j["slide_joint"].xyz), j["slide_joint"].rpy))
    slide = J2.translated(vec.mul(J2.direction(j["slide_joint"].axis), 12.0))
    for link, frame in (("arm_link", arm), ("slide_link", slide)):
        back = frame.compose(Frame.from_xyz_rpy(mm(v[link].xyz), v[link].rpy))
        assert vec.length(back.origin) < 0.01
        assert max(vec.angle_deg(back.x, (1.0, 0.0, 0.0)), vec.angle_deg(back.z, (0.0, 0.0, 1.0))) < 0.01
    assert abs(v["arm_link"].rpy[2]) == pytest.approx(math.radians(30), abs=1e-6)        # 零位确实体现在 URDF 里


@pytest.mark.parametrize("xpath, field", [("joint[@name='arm_joint']/origin", "pose"), ("link[@name='arm_link']/visual/origin", "mesh")])
def test_check_catches_a_shifted_joint_and_a_shifted_mesh(tmp_path, xpath, field):
    cfg = write_extra("hinge", tmp_path)
    assert build(cfg).returncode == 0 and fk(tmp_path)["ok"] is True
    shift_urdf(tmp_path / "hinge.urdf", xpath, 0.00005)      # 挪 0.05 mm；urdf 步骤的输入没变，不会把它改回去
    build(cfg)
    out = fk(tmp_path)
    assert out["ok"] is False
    pose_max = max(p["max_pos_mm"] for p in out["poses"])
    if field == "pose":
        assert pose_max == pytest.approx(0.05, abs=0.002)
    else:
        assert pose_max < 0.01 and out["mesh_max_mm"] == pytest.approx(0.05, abs=0.002) and out["cad_pose_mesh_max_mm"] == pytest.approx(0.05, abs=0.002)

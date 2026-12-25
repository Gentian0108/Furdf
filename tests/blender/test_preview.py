import pytest

from fakes.scenes import library
from furdf.core import urdf
from helpers.blender_run import run_furdf, run_in_blender
from helpers.outputs import dae

INSPECT = r"""
import bpy
from pathlib import Path
from mathutils import Euler, Matrix, Vector
from furdf.core import urdf
bpy.ops.wm.open_mainfile(filepath=ARGS[0], use_scripts=False)       # 和用户双击打开一样：不许自动运行脚本
doc = urdf.read_urdf(Path(ARGS[1]))
by = {(o["furdf_kind"], o["furdf_name"]): o for o in bpy.data.objects if "furdf_kind" in o}
meshes = {}
for o in bpy.data.objects:
    if o.get("furdf_kind") == "mesh":
        meshes.setdefault(o["furdf_name"], []).append(o)


def locks(o):
    return [list(o.lock_location), list(o.lock_rotation), list(o.lock_scale)]


def world(o):
    return o.evaluated_get(bpy.context.evaluated_depsgraph_get()).matrix_world.copy()


def value(o):
    return o.rotation_euler[2] if o["furdf_dof"] == "rot" else o.location[2]


def put(o, q):
    if o["furdf_dof"] == "rot":
        o.rotation_euler[2] = q
    else:
        o.location[2] = q
    bpy.context.view_layer.update()


def pname(o):
    return o.parent["furdf_name"] if o.parent else None


def drivers(o):
    return list(o.animation_data.drivers) if o.animation_data else []


out = {"links": {}, "joints": {}, "guides": {}, "drivers": [], "meshes": {}, "motion": {}}
for (kind, name), o in by.items():
    if kind == "link":
        out["links"][name] = {"locks": locks(o), "parent": pname(o), "display": o.empty_display_type}
    elif kind == "joint":
        ds = drivers(o)
        out["joints"][name] = {"locks": locks(o), "dof": o["furdf_dof"], "parent": pname(o), "driven": len(ds), "display": o.empty_display_type}
        out["drivers"] += [[f.driver.is_simple_expression, f.driver.is_valid] for f in ds]
    elif kind == "joint_guide":
        out["guides"][name] = {"locks": locks(o), "dof": o["furdf_dof"], "parent": pname(o),
                               "flags": [o.hide_render, o.hide_select, o.show_in_front]}
for link, obs in meshes.items():
    assert len(obs) == 1, link
    m = obs[0]
    out["meshes"][link] = [len(m.data.vertices), len(m.data.polygons), m.data.has_custom_normals, locks(m), pname(m)]
for j in doc.joints:                 # 每个独立活动关节单独动一下，和按 URDF 自己算的比
    if j.type == "fixed" or j.mimic:
        continue
    o = by[("joint", j.name)]
    q = 0.3 if o["furdf_dof"] == "rot" else 0.01
    put(o, q)
    a = Vector(j.axis).normalized()
    move = Matrix.Rotation(q, 4, a) if o["furdf_dof"] == "rot" else Matrix.Translation(a * q)
    want = world(by[("link", j.parent)]) @ Matrix.Translation(j.xyz) @ Euler(j.rpy, "XYZ").to_matrix().to_4x4() @ move
    got = world(by[("link", j.child)])
    followers = [f for f in doc.joints if f.mimic and f.mimic["joint"] == j.name]
    out["motion"][j.name] = {"err": max(abs(want[r][c] - got[r][c]) for r in range(4) for c in range(4)),
                             "got": {f.name: value(by[("joint", f.name)]) for f in followers},
                             "want": {f.name: f.mimic["multiplier"] * q + f.mimic["offset"] for f in followers}}
    put(o, 0.0)
emit(out)
"""
LOCKED = [True, True, True]


@pytest.mark.parametrize("scene", ["arm3", "gripper", "gantry"])       # 斜轴的转动；滑动 + mimic；三级滑动
def test_preview_structure_and_degrees_of_freedom(tmp_path, scene):
    r = run_furdf("build", "--config", str(library.write_work(scene, tmp_path)), "--until", "preview")
    assert r.returncode == 0, r.stdout[-3000:]
    doc = urdf.read_urdf(next(tmp_path.glob("*.urdf")))
    out = run_in_blender(INSPECT, str(tmp_path / f"{doc.name}_preview.blend"), str(tmp_path / f"{doc.name}.urdf"))
    assert all(v["locks"] == [LOCKED, LOCKED, LOCKED] and v["display"] == "ARROWS" for v in out["links"].values())
    for j in doc.joints:
        if j.type == "fixed":
            assert out["links"][j.child]["parent"] == j.parent
            continue
        info = out["joints"][j.name]
        assert info["parent"] == j.parent and out["links"][j.child]["parent"] == j.name and info["display"] == "SINGLE_ARROW"
        assert info["dof"] == {"revolute": "rot", "continuous": "rot", "prismatic": "trans"}[j.type]
        free = j.mimic is None                                         # 从动关节由驱动器管，全锁
        assert info["locks"] == [[True, True, not (free and info["dof"] == "trans")], [True, True, not (free and info["dof"] == "rot")], LOCKED]
        assert info["driven"] == (1 if j.mimic else 0)
        assert out["guides"][j.name] == {"locks": [LOCKED, LOCKED, LOCKED], "dof": info["dof"], "parent": j.name, "flags": [True, True, True]}
    assert set(out["guides"]) == set(out["joints"])
    assert out["drivers"] == [[True, True]] * sum(1 for j in doc.joints if j.mimic)          # 简单表达式：不靠 Python
    assert sorted(out["motion"]) == sorted(j.name for j in doc.joints if j.type != "fixed" and not j.mimic)
    for m in out["motion"].values():
        assert m["err"] < 1e-6                                          # 米；只绕（沿）关节轴动
        assert m["got"] == pytest.approx(m["want"], abs=1e-7)           # 从动关节 = multiplier × q + offset
    if scene == "gripper":
        assert sum(len(m["got"]) for m in out["motion"].values()) == 1
    assert sorted(out["meshes"]) == sorted(v.link for v in doc.visuals)
    for v in doc.visuals:
        P, _N, T, _ = dae(tmp_path / "meshes" / f"{v.link}.dae")
        assert out["meshes"][v.link] == [len(P), len(T), True, [LOCKED, LOCKED, LOCKED], v.link]     # 网格读自刚写出的 DAE，带它的法向

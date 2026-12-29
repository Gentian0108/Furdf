"""0.9.9 [isaac] 配置校验、[[loop]] 闭环运动学约束解析/镜像展开与真 MuJoCo 四连杆物理闭环测试。"""
from __future__ import annotations

import ast
import math
import sys
import tomllib
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import mjcf, mjcheck, model, schema, urdf
from furdf.core.diag import Diagnostics
from furdf.core.meshfmt import DaeWriter, dae_triangles, write_stl
from furdf.core.model import MeshRef
from furdf.core.symmetry import expand_mirrors
from furdf.core.vec import Frame, Vec, mat4_identity
from helpers.build import MINI, REPO, cfg, model_of, near, plan_of
from helpers.imports import CORE_ORDER, imported_modules
from helpers.private import private_words, sensor_words

STDLIB = set(sys.stdlib_module_names)
REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("Part:1",), True)
BOX_FACES = ((4, 6, 7, 5), (0, 1, 3, 2), (2, 3, 7, 6), (0, 4, 5, 1), (1, 5, 7, 3), (0, 2, 6, 4))
BOX_NORMS = ((1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (0.0, 0.0, -1.0))


def _sub(tmp_path: Path, name: str) -> Path:
    p = tmp_path / name
    p.mkdir(parents=True, exist_ok=True)
    return p


def _write_box_dae(path: Path, size_mm: tuple[float, float, float], center_mm: Vec,
                   rgba: tuple[float, float, float, float] = (0.3, 0.35, 0.4, 1.0)) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    hx, hy, hz = size_mm[0] * 0.5, size_mm[1] * 0.5, size_mm[2] * 0.5
    verts = [(center_mm[0] + sx, center_mm[1] + sy, center_mm[2] + sz)
             for sx in (-hx, hx) for sy in (-hy, hy) for sz in (-hz, hz)]
    tris = []
    for ni, (a, b, c, d) in enumerate(BOX_FACES):
        tris.extend((((a, ni), (b, ni), (c, ni)), ((a, ni), (c, ni), (d, ni))))
    with DaeWriter(path, rgba, 0.001) as w:
        w.add(verts, list(BOX_NORMS), tris, rgba=rgba)
        w.close()


def _fourbar_scene() -> object:
    """平面平行四边形四连杆场景：base(0..120, 0, 20) -> crank(长 100) -> coupler(长 120) <- rocker(长 100)。"""
    b = SceneBuilder()
    b.place(b.component("BasePlate", [box((200.0, 60.0, 20.0))]), xyz=(60.0, 0.0, 10.0))
    b.place(b.component("CrankBar", [box((16.0, 16.0, 100.0))]), xyz=(0.0, 0.0, 70.0))
    b.place(
        b.component(
            "CouplerBar",
            [box((120.0, 16.0, 16.0)), cyl(6.0, 22.0, axis="y", center=(60.0, 0.0, 0.0))],
        ),
        xyz=(60.0, 0.0, 120.0),
    )
    b.place(b.component("RockerBar", [box((16.0, 16.0, 100.0))]), xyz=(120.0, 0.0, 70.0))
    return b.build()


FOURBAR_BASE_TOML = '''
[robot]
name = "fourbar_bot"
front = "+X"
up = "+Z"

[base]
link = "base_link"

[[link]]
name = "base_link"
parts = ["BasePlate"]

[[link]]
name = "crank"
parts = ["CrankBar"]

[[link]]
name = "coupler"
parts = ["CouplerBar"]

[[link]]
name = "rocker"
parts = ["RockerBar"]

[[joint]]
name = "crank_joint"
type = "revolute"
parent = "base_link"
child = "crank"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 0, 20] }
limit = { lower_deg = -80, upper_deg = 80, effort = 40, velocity_deg_s = 180 }
damping = 0.05

[[joint]]
name = "coupler_joint"
type = "revolute"
parent = "crank"
child = "coupler"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 0, 120] }
axes = { x = "front", z = "up" }
limit = { lower_deg = -80, upper_deg = 80, effort = 40, velocity_deg_s = 180 }
damping = 0.05

[[joint]]
name = "rocker_joint"
type = "revolute"
parent = "base_link"
child = "rocker"
axis = "+Y"
origin = { feature = "point", xyz_mm = [120, 0, 20] }
limit = { lower_deg = -80, upper_deg = 80, effort = 40, velocity_deg_s = 180 }
damping = 0.05
'''


# ================================================================ 1. 模块边界与架构守卫自检

def test_loops_module_guardrails_and_line_ceilings():
    loops_path = REPO / "Furdf" / "furdf" / "core" / "loops.py"
    assert loops_path.is_file()
    allowed_core = set(CORE_ORDER[: CORE_ORDER.index("resolve")])
    text = loops_path.read_text(encoding="utf-8")
    tree = ast.parse(text)
    mods = imported_modules(loops_path)
    for m in mods:
        if m.split(".")[0] in STDLIB:
            continue
        assert m == "furdf.core" or m.startswith("furdf.core."), f"禁止依赖 core 之外的模块: {m}"
        if m != "furdf.core":
            sub = m.split(".")[2]
            assert sub in allowed_core, f"loops.py 只能依赖 resolve 之前的模块，实际导入了 {m}"
    str_consts = [n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)]
    assert not [s for s in str_consts if any(p in s for p in ("/Applications", "~/Library", "/Users/", "/opt/homebrew"))]
    assert private_words(text) == [] and sensor_words(text) == []

    ceilings = {
        "schema.py": 340,
        "config.py": 935,
        "model.py": 390,
        "loops.py": 350,
        "symmetry.py": 860,
        "resolve.py": 940,
        "mjcf.py": 750,
        "mjcf_read.py": 620,
    }
    for fname, limit in ceilings.items():
        fpath = REPO / "Furdf" / "furdf" / "core" / fname
        nlines = len(fpath.read_text(encoding="utf-8").splitlines())
        assert nlines <= limit, f"{fname} 行数 {nlines} 超过上限 {limit}"


# ================================================================ 2. [isaac] Schema、Config 解析与 plan.json 字节级兼容

def test_isaac_schema_defaults_parsing_and_golden_plan_omission(tmp_path):
    assert schema.ISAAC_VISUAL_MESHES == ("obj", "dae")
    assert {k.name for k in schema.ISAAC_KEYS} == {
        "enabled", "visual_mesh", "fix_base", "merge_fixed_joints", "self_collisions", "export_usd",
    }

    # 1) 未写 [isaac] 时默认字段值正确，且 plan.json 完全省略 "isaac" 与 "loops" 键（100% 向后兼容）
    r_def, d_def = plan_of(_sub(tmp_path, "def"), _fourbar_scene(), FOURBAR_BASE_TOML)
    assert r_def is not None and not d_def.has_errors, d_def.format_text()
    assert r_def.plan.isaac == {
        "enabled": False,
        "visual_mesh": "obj",
        "fix_base": None,
        "merge_fixed_joints": True,
        "self_collisions": False,
        "export_usd": False,
    }
    assert r_def.plan.loops == []
    raw_json_def = r_def.plan.to_json()
    assert "isaac" not in raw_json_def
    assert "loops" not in raw_json_def

    # 显式写全默认值的 [isaac] 时，plan.json 与未写 [isaac] 逐字节完全相同
    explicit_default_isaac = '''
[isaac]
enabled = false
visual_mesh = "obj"
merge_fixed_joints = true
self_collisions = false
'''
    r_exp, d_exp = plan_of(_sub(tmp_path, "exp"), _fourbar_scene(), FOURBAR_BASE_TOML + explicit_default_isaac)
    assert r_exp is not None and not d_exp.has_errors
    p_def_file = tmp_path / "plan_def.json"
    p_exp_file = tmp_path / "plan_exp.json"
    model.save_plan(r_def.plan, p_def_file)
    model.save_plan(r_exp.plan, p_exp_file)
    assert p_def_file.read_bytes() == p_exp_file.read_bytes()

    # 2) 非默认 [isaac] 配置完整解析并在 plan.json / model.json 中无损往返
    custom_isaac = '''
[isaac]
enabled = true
visual_mesh = "dae"
fix_base = false
merge_fixed_joints = false
self_collisions = true
'''
    m_cus, d_cus = model_of(_sub(tmp_path, "cus"), _fourbar_scene(), FOURBAR_BASE_TOML + custom_isaac)
    assert m_cus is not None and not d_cus.has_errors, d_cus.format_text()
    want_isaac = {
        "enabled": True,
        "visual_mesh": "dae",
        "fix_base": False,
        "merge_fixed_joints": False,
        "self_collisions": True,
        "export_usd": False,
    }
    assert m_cus.plan.isaac == want_isaac
    assert "isaac" in m_cus.plan.to_json()
    p_cus_file = tmp_path / "plan_cus.json"
    m_cus_file = tmp_path / "model_cus.json"
    model.save_plan(m_cus.plan, p_cus_file)
    model.save_model(m_cus, m_cus_file)
    assert model.load_plan(p_cus_file).isaac == want_isaac
    assert model.load_model(m_cus_file).plan.isaac == want_isaac


@pytest.mark.parametrize("isaac_toml, expected_code, expected_where", [
    ('[[isaac]]\nenabled = true\n', "E111", "isaac"),
    ('[isaac]\nvisual_mesh = "stl"\n', "E108", "isaac.visual_mesh"),
    ('[isaac]\nvisual_mesh = "glb"\n', "E108", "isaac.visual_mesh"),
    ('[isaac]\nvisual_mesh = 123\n', "E111", "isaac.visual_mesh"),
    ('[isaac]\nenabled = "yes"\n', "E111", "isaac.enabled"),
    ('[isaac]\nfix_base = "auto"\n', "E111", "isaac.fix_base"),
    ('[isaac]\nmerge_fixed_joints = 1\n', "E111", "isaac.merge_fixed_joints"),
    ('[isaac]\nself_collisions = 0\n', "E111", "isaac.self_collisions"),
    ('[isaac]\nvisual_meshes = "obj"\n', "E103", "isaac.visual_meshes"),
    ('[isaack]\nenabled = true\n', "E103", "isaack"),
])
def test_isaac_config_validation_errors(tmp_path, isaac_toml, expected_code, expected_where):
    base = MINI + '[base]\nlink = "b"\n[[link]]\nname = "b"\nparts = ["*"]\n'
    c, d = cfg(_sub(tmp_path, expected_where.replace(".", "_")), base + isaac_toml)
    assert c is None
    assert (expected_code, expected_where) in [(i.code, i.where) for i in d.items], d.format_text()
    if expected_code == "E108" and expected_where == "isaac.visual_mesh":
        hit = next(i for i in d.items if i.code == "E108" and i.where == "isaac.visual_mesh")
        assert list(hit.candidates) == ["obj", "dae"]


# ================================================================ 3. [[loop]] Schema、Config 与 Resolve 校验

def test_loop_schema_and_config_parsing(tmp_path):
    assert schema.LOOP_KINDS == ("connect", "hinge", "weld")
    assert {k.name for k in schema.LOOP_KEYS} == {
        "name", "kind", "link1", "link2", "anchor", "anchor2", "axis", "solref",
    }
    text = FOURBAR_BASE_TOML + '''
[[loop]]
link1 = "coupler"
link2 = "rocker"
anchor = { point_mm = [120, 0, 120] }

[[loop]]
name = "pin_hinge"
kind = "hinge"
link1 = "coupler"
link2 = "rocker"
anchor = { feature = "largest_cylinder", part = "CouplerBar" }
anchor2 = { point_m = [0.12, 0.0, 0.12] }
axis = { feature = "largest_cylinder", part = "CouplerBar" }
solref = [0.004, 1.0]

[[loop]]
name = "rigid_lock"
kind = "weld"
link1 = "crank"
link2 = "rocker"
anchor = { feature = "point", xyz_mm = [60, 0, 70] }
'''
    r, d = plan_of(tmp_path, _fourbar_scene(), text)
    assert r is not None and not d.has_errors, d.format_text()
    assert [lp.name for lp in r.plan.loops] == ["loop_1", "pin_hinge", "rigid_lock"]
    lp0, lp1, lp2 = r.plan.loops
    assert lp0.kind == "connect" and lp0.axis_cad is None and lp0.local_axis1 is None and lp0.solref is None
    assert near(lp0.anchor1_mm, (120.0, 0.0, 120.0)) and near(lp0.anchor2_mm, (120.0, 0.0, 120.0))
    # coupler 原点 (0, 0, 120) -> 局部 (0.12, 0, 0) m；rocker 原点 (120, 0, 20) -> 局部 (0, 0, 0.10) m
    assert near(lp0.local_anchor1_m, (0.12, 0.0, 0.0))
    assert near(lp0.local_anchor2_m, (0.0, 0.0, 0.10))

    assert lp1.kind == "hinge" and lp1.solref == (0.004, 1.0)
    assert lp1.axis_cad is not None and abs(lp1.axis_cad[1]) == pytest.approx(1.0)
    assert lp1.local_axis1 is not None and abs(lp1.local_axis1[1]) == pytest.approx(1.0)
    assert lp1.local_axis2 is not None and abs(lp1.local_axis2[1]) == pytest.approx(1.0)

    assert lp2.kind == "weld" and lp2.axis_cad is None

    # plan.json / model.json 往返不丢任何 LoopModel 字段
    pf = tmp_path / "plan.json"
    model.save_plan(r.plan, pf)
    loaded = model.load_plan(pf)
    assert loaded.loops == r.plan.loops


@pytest.mark.parametrize("loop_toml, expected_code", [
    ('[loop]\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\n', "E111"),
    ('[[loop]]\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\nbad_key = 1\n', "E103"),
    ('[[loop]]\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\n', "E110"),
    ('[[loop]]\nlink1 = "coupler"\nanchor = { point_mm = [0, 0, 0] }\n', "E110"),
    ('[[loop]]\nlink1 = "coupler"\nlink2 = "rocker"\n', "E110"),
    ('[[loop]]\nname = "bad-name"\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\n', "E105"),
    ('[[loop]]\nname = "dup"\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\n'
     '[[loop]]\nname = "DUP"\nlink1 = "crank"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\n', "E109"),
    ('[[loop]]\nname = "loop_2"\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\n'
     '[[loop]]\nlink1 = "crank"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\n', "E109"),
    ('[[loop]]\nkind = "ball"\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\n', "E108"),
    ('[[loop]]\nlink1 = "coupler"\nlink2 = "coupler"\nanchor = { point_mm = [0, 0, 0] }\n', "E108"),
    ('[[loop]]\nkind = "hinge"\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\n', "E110"),
    ('[[loop]]\nkind = "connect"\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\naxis = { vector = [0, 1, 0] }\n', "E108"),
    ('[[loop]]\nkind = "weld"\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\naxis = "+Y"\n', "E108"),
    ('[[loop]]\nkind = "hinge"\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\naxis = [0, 1, 0]\n', "E111"),
    ('[[loop]]\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\nsolref = [0.02]\n', "E111"),
    ('[[loop]]\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\nsolref = [0.0, 1.0]\n', "E111"),
    ('[[loop]]\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\nsolref = [0.02, -1.0]\n', "E111"),
    ('[[loop]]\nlink1 = "coupler"\nlink2 = "rocker"\nanchor = { point_mm = [0, 0, 0] }\nsolref = [true, 1.0]\n', "E111"),
])
def test_loop_config_errors(tmp_path, loop_toml, expected_code):
    c, d = cfg(tmp_path, FOURBAR_BASE_TOML + loop_toml)
    assert c is None and expected_code in d.codes(), d.format_text()


def test_loop_resolve_missing_link_e301_same_link_and_on_axis_at(tmp_path):
    scene = _fourbar_scene()

    # 1) 不存在的 link -> E301 并给出近似候选名
    bad_missing = FOURBAR_BASE_TOML + '''
[[loop]]
name = "bad_lk"
kind = "connect"
link1 = "couplre"
link2 = "rockr"
anchor = { point_mm = [120, 0, 120] }
'''
    r, d = plan_of(_sub(tmp_path, "missing"), scene, bad_missing)
    assert r is None
    e301 = [i for i in d.items if i.code == "E301"]
    assert len(e301) == 2
    assert "coupler" in e301[0].candidates
    assert "rocker" in e301[1].candidates

    # 2) point 锚点缺少单位 -> E106
    bad_unit = FOURBAR_BASE_TOML + '''
[[loop]]
link1 = "coupler"
link2 = "rocker"
anchor = { point = [120, 0, 120] }
'''
    r_u, d_u = plan_of(_sub(tmp_path, "unit"), scene, bad_unit)
    assert r_u is None and "E106" in d_u.codes()

    # 3) on_axis_at 借助 hinge 的圆柱轴线自动投影到铰链中心线上
    good_on_axis = FOURBAR_BASE_TOML + '''
[[loop]]
name = "proj_pin"
kind = "hinge"
link1 = "coupler"
link2 = "rocker"
anchor = { on_axis_at = { feature = "point", xyz_mm = [120, 25, 135] } }
axis = { feature = "largest_cylinder", part = "CouplerBar" }
'''
    r_oa, d_oa = plan_of(_sub(tmp_path, "on_axis"), scene, good_on_axis)
    assert r_oa is not None and not d_oa.has_errors, d_oa.format_text()
    assert near(r_oa.plan.loops[0].anchor1_mm, (120.0, 25.0, 120.0))

    # 4) base_footprint 或 [[site]] 不能作为闭合约束刚体端点 -> E108；toward 轴向也可正常解析
    fp_site_toml = FOURBAR_BASE_TOML.replace(
        '[base]\nlink = "base_link"',
        '[base]\nlink = "base_link"\nfootprint = true\nground = { height_mm = 0.0 }',
    ) + '''
[[site]]
name = "tip_site"
parent = "coupler"
origin = { feature = "point", xyz_mm = [120, 0, 120] }
'''
    for bad_end in ("base_footprint", "tip_site"):
        r_bad, d_bad = plan_of(
            _sub(tmp_path, f"bad_{bad_end}"),
            scene,
            fp_site_toml + f'[[loop]]\nlink1 = "{bad_end}"\nlink2 = "rocker"\nanchor = {{ point_mm = [120, 0, 120] }}\n',
        )
        assert r_bad is None and "E108" in d_bad.codes()

    toward_toml = FOURBAR_BASE_TOML + '''
[[loop]]
name = "tw_pin"
kind = "hinge"
link1 = "coupler"
link2 = "rocker"
anchor = { point_mm = [120, -20, 120] }
axis = { toward = { feature = "point", xyz_mm = [120, 30, 120] } }
'''
    r_tw, d_tw = plan_of(_sub(tmp_path, "toward"), scene, toward_toml)
    assert r_tw is not None and not d_tw.has_errors, d_tw.format_text()
    assert near(r_tw.plan.loops[0].axis_cad, (0.0, 1.0, 0.0))


# ================================================================ 4. [[mirror]] 对称四连杆腿镜像展开

def test_mirror_expands_symmetric_fourbar_legs_and_shared_base_loops(tmp_path):
    b = SceneBuilder()
    b.place(b.component("Torso", [box((200.0, 160.0, 40.0))]), xyz=(0.0, 0.0, 220.0))
    for pfx, sy in (("L", 1.0), ("R", -1.0)):
        y0 = 100.0 * sy
        b.place(b.component(f"{pfx}_Thigh", [box((20.0, 16.0, 100.0))]), xyz=(0.0, y0, 150.0))
        b.place(
            b.component(
                f"{pfx}_Calf",
                [box((80.0, 16.0, 20.0)), cyl(5.0, 18.0, axis="y", center=(40.0, 0.0, 0.0))],
            ),
            xyz=(40.0, y0, 100.0),
        )
        b.place(b.component(f"{pfx}_Rod", [box((20.0, 16.0, 100.0))]), xyz=(80.0, y0, 150.0))
    scene = b.build()

    toml_sym = '''
[robot]
name = "biped_4bar"
front = "+X"
up = "+Z"

[base]
link = "torso_link"

[[link]]
name = "torso_link"
parts = ["Torso"]

[[link]]
name = "l_thigh"
parts = ["L_Thigh"]

[[link]]
name = "l_calf"
parts = ["L_Calf"]

[[link]]
name = "l_rod"
parts = ["L_Rod"]

[[joint]]
name = "l_hip_pitch"
type = "revolute"
parent = "torso_link"
child = "l_thigh"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 100, 200] }
limit = { lower_deg = -60, upper_deg = 60, effort = 30, velocity_deg_s = 180 }

[[joint]]
name = "l_knee_pitch"
type = "revolute"
parent = "l_thigh"
child = "l_calf"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 100, 100] }
limit = { lower_deg = -90, upper_deg = 90, effort = 30, velocity_deg_s = 180 }

[[joint]]
name = "l_rod_pitch"
type = "revolute"
parent = "torso_link"
child = "l_rod"
axis = "+Y"
origin = { feature = "point", xyz_mm = [80, 100, 200] }
limit = { lower_deg = -60, upper_deg = 60, effort = 30, velocity_deg_s = 180 }

[[loop]]
name = "l_ankle_loop"
kind = "hinge"
link1 = "l_calf"
link2 = "l_rod"
anchor = { feature = "largest_cylinder", part = "L_Calf" }
anchor2 = { point_mm = [80, 100, 100] }
axis = { vector = [0, 1, 0] }
solref = [0.005, 1.0]

[[mirror]]
across = "left_right"
from = "l_"
to = "r_"
part_replace = [["L_", "R_"]]
'''
    m, d = model_of(tmp_path, scene, toml_sym)
    assert m is not None and not d.has_errors, d.format_text()
    by_name = {lp.name: lp for lp in m.plan.loops}
    assert set(by_name) == {"l_ankle_loop", "r_ankle_loop"}
    lp_l, lp_r = by_name["l_ankle_loop"], by_name["r_ankle_loop"]
    assert (lp_l.link1, lp_l.link2) == ("l_calf", "l_rod")
    assert (lp_r.link1, lp_r.link2) == ("r_calf", "r_rod")
    assert near(lp_l.anchor1_mm, (80.0, 100.0, 100.0))
    assert near(lp_r.anchor1_mm, (80.0, -100.0, 100.0))
    assert near(lp_r.anchor2_mm, (80.0, -100.0, 100.0))
    assert near(lp_l.local_anchor1_m, (0.08, 0.0, 0.0))
    assert near(lp_r.local_anchor1_m, (0.08, 0.0, 0.0))
    assert near(lp_l.local_anchor2_m, (0.0, 0.0, -0.10))
    assert near(lp_r.local_anchor2_m, (0.0, 0.0, -0.10))

    # 单端在镜像腿、另一端挂在公共 base_link，且未含 l_ 前缀的显式 name 自动派生不撞名
    raw_one = tomllib.loads('''
[robot]
name = "one_end"
front = "+X"
up = "+Z"
[[link]]
name = "l_strut"
[[loop]]
name = " damper_pin "
kind = "connect"
link1 = "l_strut"
link2 = "base_link"
anchor = { point_mm = [50, 90, 120] }
[[mirror]]
across = "left_right"
from = "l_"
to = "r_"
'''.replace('" damper_pin "', '"damper_pin"'))
    d_one = Diagnostics()
    exp_one = expand_mirrors(raw_one, d_one)
    assert not d_one.has_errors
    assert [(x["name"], x["link1"], x["link2"], x["anchor"]["point_mm"]) for x in exp_one["loop"]] == [
        ("damper_pin", "l_strut", "base_link", [50, 90, 120]),
        ("damper_pin_r", "r_strut", "base_link", [50, -90, 120]),
    ]


# ================================================================ 5. MJCF XML 生成、接触排除与 URDF 零污染

def test_mjcf_loop_sites_equality_excludes_and_urdf_clean_tree(tmp_path):
    loop_toml = FOURBAR_BASE_TOML + '''
[[loop]]
name = "fourbar_pin"
kind = "hinge"
link1 = "coupler"
link2 = "rocker"
anchor = { feature = "largest_cylinder", part = "CouplerBar" }
axis = "+Y"
solref = [0.005, 1.0]
'''
    m, d = model_of(tmp_path, _fourbar_scene(), loop_toml)
    assert m is not None and not d.has_errors, d.format_text()

    # 1) URDF 保持 100% 合法开链树，与无 [[loop]] 逐字节一致
    m_noloop, _ = model_of(_sub(tmp_path, "noloop"), _fourbar_scene(), FOURBAR_BASE_TOML)
    urdf_loop = urdf.urdf_text(m, tmp_path)
    assert urdf_loop == urdf.urdf_text(m_noloop, tmp_path)
    assert "fourbar_pin" not in urdf_loop and "_loop_" not in urdf_loop

    # 2) MJCF 含隐藏辅助 <site>（group="4" size="0.002"，±0.020 m 沿轴偏移）、双 <connect> 与 <exclude>
    xml_text = mjcf.mjcf_text(m, d, output_dir=tmp_path)
    assert not d.has_errors, d.format_text()
    root = ET.fromstring(xml_text.encode("utf-8"))

    coupler_sites = {s.get("name"): s for s in root.findall(".//body[@name='coupler']/site")}
    rocker_sites = {s.get("name"): s for s in root.findall(".//body[@name='rocker']/site")}
    assert "_loop_fourbar_pin_1a" in coupler_sites and "_loop_fourbar_pin_1b" in coupler_sites
    assert "_loop_fourbar_pin_2a" in rocker_sites and "_loop_fourbar_pin_2b" in rocker_sites
    for s in (*coupler_sites.values(), *rocker_sites.values()):
        assert s.get("group") == "4" and s.get("size") == "0.002"

    conns = root.findall("equality/connect")
    assert [(c.get("name"), c.get("site1"), c.get("site2"), c.get("solref")) for c in conns] == [
        ("fourbar_pin_a", "_loop_fourbar_pin_1a", "_loop_fourbar_pin_2a", "0.005 1"),
        ("fourbar_pin_b", "_loop_fourbar_pin_1b", "_loop_fourbar_pin_2b", "0.005 1"),
    ]
    excludes = {frozenset((e.get("body1"), e.get("body2"))) for e in root.findall("contact/exclude")}
    assert frozenset(("coupler", "rocker")) in excludes

    # 3) read_mjcf / structure_diffs 忽略闭环辅助 site：零 E901 结构差异
    xml_file = tmp_path / "fourbar_bot.xml"
    xml_file.write_text(xml_text, encoding="utf-8")
    assert mjcf.structure_diffs(mjcf.read_mjcf(xml_file), urdf.read_urdf_text(urdf_loop)) == []


# ================================================================ 6. 真 MuJoCo 4.2.0 四连杆闭环物理验证（含 zero_offset != 0）

def _write_fourbar_assets(m: model.RobotModel, out_dir: Path) -> None:
    specs = {
        "base_link": ((200.0, 60.0, 20.0), (60.0, 0.0, 10.0)),
        "crank": ((16.0, 16.0, 100.0), (0.0, 0.0, 70.0)),
        "coupler": ((120.0, 16.0, 16.0), (60.0, 0.0, 120.0)),
        "rocker": ((16.0, 16.0, 100.0), (120.0, 0.0, 70.0)),
    }
    for lname, (sz, ctr) in specs.items():
        m.plan.meshes[lname] = [REF]
        dae = out_dir / "meshes" / f"{lname}.dae"
        _write_box_dae(dae, sz, ctr)
        verts, tris = dae_triangles(dae)
        write_stl(dae.with_suffix(".stl"), ((verts[a], verts[b], verts[c]) for a, b, c in tris))
    robot = m.plan.robot
    (out_dir / f"{robot}.urdf").write_text(urdf.urdf_text(m, out_dir), encoding="utf-8")
    d = Diagnostics()
    (out_dir / f"{robot}.xml").write_text(mjcf.mjcf_text(m, d, output_dir=out_dir), encoding="utf-8")
    assert not d.has_errors, d.format_text()
    boxes = mjcf.link_boxes(m, out_dir)
    fz = mjcf.floor_height_m(m, boxes)[0]
    (out_dir / "scene.xml").write_text(mjcf.scene_text(m, fz, boxes), encoding="utf-8")


@pytest.mark.real_mujoco
@pytest.mark.parametrize("zero_deg", [0.0, 18.0])
def test_real_mujoco_parallelogram_fourbar_hinge_with_zero_offset(tmp_path, zero_deg):
    mujoco = pytest.importorskip("mujoco")
    work = _sub(tmp_path, f"z_{int(zero_deg)}")
    out_dir = _sub(work, "out")

    toml_txt = FOURBAR_BASE_TOML
    if zero_deg != 0.0:
        # crank 与 rocker 均设非零 zero_offset_deg = 18°，而 coupler 保持 zero_offset = 0°：
        # 在 qpos0 (q=0) 下第 4 个销轴在开链树中错开 > 37 mm，检验 site1/site2 局部锚点依然精确闭合成平行四边形！
        toml_txt = toml_txt.replace(
            'name = "crank_joint"\ntype = "revolute"',
            f'name = "crank_joint"\ntype = "revolute"\nzero_offset_deg = {zero_deg}',
        ).replace(
            'name = "rocker_joint"\ntype = "revolute"',
            f'name = "rocker_joint"\ntype = "revolute"\nzero_offset_deg = {zero_deg}',
        )
    toml_txt += '''
[[mujoco.actuator]]
joint = "crank_joint"
kp = 260.0

[[loop]]
name = "pin4"
kind = "hinge"
link1 = "coupler"
link2 = "rocker"
anchor = { feature = "largest_cylinder", part = "CouplerBar" }
axis = { feature = "largest_cylinder", part = "CouplerBar" }
solref = [0.004, 1.0]
'''
    m, d = model_of(work, _fourbar_scene(), toml_txt)
    assert m is not None and not d.has_errors, d.format_text()
    _write_fourbar_assets(m, out_dir)

    # 1) E901 结构比对零差异 + mjcheck 2 秒双起点稳定性检查 0 警告（零 W903、零 E901、零 E902）
    assert mjcf.structure_diffs(
        mjcf.read_mjcf(out_dir / "fourbar_bot.xml"),
        urdf.read_urdf(out_dir / "fourbar_bot.urdf"),
    ) == []
    chk_diags = Diagnostics()
    chk = mjcheck.run_check(m, out_dir, work / "build", chk_diags, find=lambda tried=None, tick=None: [sys.executable])
    assert chk["status"] == "ok", (chk["messages"], chk_diags.format_text())
    assert not [i for i in chk_diags.items if i.code in ("W903", "E901", "E902")], chk_diags.format_text()

    # 2) 直接加载未经改动的原始 scene.xml 驱动 crank -> 0.5 rad 仿真 2 秒，再验证纯被动 coupler/rocker
    mdl_raw = mujoco.MjModel.from_xml_path(str(out_dir / "scene.xml"))
    dat_raw = mujoco.MjData(mdl_raw)
    a_crank_raw = mujoco.mj_name2id(mdl_raw, mujoco.mjtObj.mjOBJ_ACTUATOR, "crank_joint")
    j_crank_raw = mujoco.mj_name2id(mdl_raw, mujoco.mjtObj.mjOBJ_JOINT, "crank_joint")
    j_rocker_raw = mujoco.mj_name2id(mdl_raw, mujoco.mjtObj.mjOBJ_JOINT, "rocker_joint")
    b_coupler_raw = mujoco.mj_name2id(mdl_raw, mujoco.mjtObj.mjOBJ_BODY, "coupler")
    for _ in range(int(round(2.0 / mdl_raw.opt.timestep))):
        dat_raw.ctrl[a_crank_raw] = 0.5
        mujoco.mj_step(mdl_raw, dat_raw)
    qc_raw = float(dat_raw.qpos[mdl_raw.jnt_qposadr[j_crank_raw]])
    qr_raw = float(dat_raw.qpos[mdl_raw.jnt_qposadr[j_rocker_raw]])
    assert abs(qr_raw - qc_raw) < 0.02
    assert abs(float(dat_raw.xmat[b_coupler_raw].reshape(3, 3)[2, 0])) < 0.01

    mdl = mujoco.MjModel.from_xml_path(str(out_dir / "scene.xml"))
    a_crank = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "crank_joint")
    for a_other_nm in ("coupler_joint", "rocker_joint"):
        aid = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, a_other_nm)
        if aid >= 0:
            mdl.actuator_gainprm[aid, :] = 0.0
            mdl.actuator_biasprm[aid, :] = 0.0

    dat = mujoco.MjData(mdl)
    j_crank = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "crank_joint")
    j_rocker = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "rocker_joint")
    b_coupler = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "coupler")
    s1a = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_SITE, "_loop_pin4_1a")
    s2a = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_SITE, "_loop_pin4_2a")
    s1b = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_SITE, "_loop_pin4_1b")
    s2b = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_SITE, "_loop_pin4_2b")

    steps = int(round(2.0 / mdl.opt.timestep))
    for _ in range(steps):
        dat.ctrl[a_crank] = 0.5
        mujoco.mj_step(mdl, dat)

    warned = [(mujoco.mjtWarning(i).name, int(dat.warning[i].number))
              for i in range(len(dat.warning)) if dat.warning[i].number > 0]
    assert warned == [], f"MuJoCo 仿真警告：{warned}"

    q_crank = float(dat.qpos[mdl.jnt_qposadr[j_crank]])
    q_rocker = float(dat.qpos[mdl.jnt_qposadr[j_rocker]])
    assert abs(q_crank - 0.5) < 0.01
    assert abs(q_rocker - q_crank) < 0.02

    # coupler 在世界坐标系中保持水平：局部 +X 轴贴合世界 +X，局部 +Z 轴贴合世界 +Z
    xmat = dat.xmat[b_coupler].reshape(3, 3)
    assert abs(float(xmat[2, 0])) < 0.005  # pitch < 0.005 rad
    assert float(xmat[2, 2]) > 0.9999

    # 双 <connect> 铰链两端辅助 site 重合误差 < 0.5 mm
    err_a = math.sqrt(sum(float(dat.site_xpos[s1a][k] - dat.site_xpos[s2a][k]) ** 2 for k in range(3)))
    err_b = math.sqrt(sum(float(dat.site_xpos[s1b][k] - dat.site_xpos[s2b][k]) ** 2 for k in range(3)))
    assert err_a < 5e-4 and err_b < 5e-4


@pytest.mark.real_mujoco
def test_real_mujoco_connect_anchor2_open_cad_and_weld_zero_offset(tmp_path):
    mujoco = pytest.importorskip("mujoco")

    # 1) CAD 以张开姿态绘制时，通过 anchor + anchor2 指定两端配对点，由 connect 闭合
    open_toml = FOURBAR_BASE_TOML + '''
[mujoco]
actuators = "none"

[[loop]]
name = "open_ball"
kind = "connect"
link1 = "coupler"
link2 = "rocker"
anchor = { point_mm = [120, 0, 120] }
anchor2 = { point_mm = [120, 0, 110] }
'''
    m_open, d_open = model_of(_sub(tmp_path, "open"), _fourbar_scene(), open_toml)
    assert m_open is not None and not d_open.has_errors
    xml_open = mjcf.mjcf_text(m_open, Diagnostics())
    mdl_open = mujoco.MjModel.from_xml_string(xml_open)
    dat_open = mujoco.MjData(mdl_open)
    for _ in range(int(round(1.0 / mdl_open.opt.timestep))):
        mujoco.mj_step(mdl_open, dat_open)
    s1 = mujoco.mj_name2id(mdl_open, mujoco.mjtObj.mjOBJ_SITE, "_loop_open_ball_1")
    s2 = mujoco.mj_name2id(mdl_open, mujoco.mjtObj.mjOBJ_SITE, "_loop_open_ball_2")
    dist = math.sqrt(sum(float(dat_open.site_xpos[s1][k] - dat_open.site_xpos[s2][k]) ** 2 for k in range(3)))
    assert dist < 1e-3

    # 2) kind = "weld" 在 zero_offset != 0 且 link 坐标系带旋转时，依靠 quat 精确锁死 CAD 相对位姿
    weld_toml = FOURBAR_BASE_TOML.replace(
        'name = "crank_joint"\ntype = "revolute"',
        'name = "crank_joint"\ntype = "revolute"\nzero_offset_deg = 25',
    ) + '''
[mujoco]
actuators = "none"

[[loop]]
name = "rigid_bridge"
kind = "weld"
link1 = "coupler"
link2 = "rocker"
anchor = { point_mm = [120, 0, 120] }
solref = [0.004, 1.0]
'''
    m_weld, d_weld = model_of(_sub(tmp_path, "weld"), _fourbar_scene(), weld_toml)
    assert m_weld is not None and not d_weld.has_errors
    xml_weld = mjcf.mjcf_text(m_weld, Diagnostics())
    mdl_weld = mujoco.MjModel.from_xml_string(xml_weld)
    dat_weld = mujoco.MjData(mdl_weld)
    for _ in range(int(round(1.5 / mdl_weld.opt.timestep))):
        mujoco.mj_step(mdl_weld, dat_weld)
    ws1 = mujoco.mj_name2id(mdl_weld, mujoco.mjtObj.mjOBJ_SITE, "_loop_rigid_bridge_1")
    ws2 = mujoco.mj_name2id(mdl_weld, mujoco.mjtObj.mjOBJ_SITE, "_loop_rigid_bridge_2")
    w_dist = math.sqrt(sum(float(dat_weld.site_xpos[ws1][k] - dat_weld.site_xpos[ws2][k]) ** 2 for k in range(3)))
    assert w_dist < 1e-3
    for idx in range(9):
        assert abs(float(dat_weld.site_xmat[ws1][idx] - dat_weld.site_xmat[ws2][idx])) < 5e-3

    # 同时覆盖 frame_quat_wxyz 的四个分支（tr > 0、r00 最大、r11 最大、r22 最大）
    for rpy in ((0.0, 0.0, 0.0), (math.pi, 0.0, 0.0), (0.0, math.pi, 0.0), (0.0, 0.0, math.pi), (0.7, -1.1, 2.3)):
        fr = Frame.from_xyz_rpy((0.0, 0.0, 0.0), rpy)
        qw, qx, qy, qz = mjcf.frame_quat_wxyz(fr)
        assert math.hypot(qw, qx, qy, qz) == pytest.approx(1.0) and qw >= 0.0

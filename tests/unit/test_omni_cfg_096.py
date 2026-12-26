from __future__ import annotations

import math
import tomllib

import pytest

from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import config, model, schema, urdf
from furdf.core.diag import Diagnostics
from furdf.core.symmetry import expand_mirrors
from helpers.build import MINI, cfg, model_of, plan_of


def _sub(tmp_path, name: str):
    p = tmp_path / name
    p.mkdir(parents=True, exist_ok=True)
    return p


def _chassis_scene(offset_xyz=(0.0, 0.0, 0.0), yup: bool = False):
    """四轮底盘测试场景：支持整体平移偏心以及 Y-up (+Z 前, +Y 上) 坐标系。"""
    ox, oy, oz = offset_xyz
    b = SceneBuilder()
    if not yup:
        b.place(b.component("Chassis", [box((400, 240, 60))]), xyz=(ox, oy, oz + 80.0))
        for pfx, sx, sy in (("FL", 1.0, 1.0), ("FR", 1.0, -1.0), ("RL", -1.0, 1.0), ("RR", -1.0, -1.0)):
            b.place(
                b.component(
                    f"{pfx}_Wheel",
                    [cyl(50.0, 40.0, axis="y"), cyl(15.0, 20.0, axis="y", center=(0.0, -25.0 * sy, 0.0))],
                ),
                xyz=(ox + 150.0 * sx, oy + 140.0 * sy, oz + 50.0),
            )
    else:
        # front = +Z, up = +Y => left = norm(cross(+Y, +Z)) = +X
        b.place(b.component("Chassis", [box((240, 60, 400))]), xyz=(ox, oy + 80.0, oz))
        for pfx, sf, sl in (("FL", 1.0, 1.0), ("FR", 1.0, -1.0), ("RL", -1.0, 1.0), ("RR", -1.0, -1.0)):
            b.place(
                b.component(
                    f"{pfx}_Wheel",
                    [cyl(50.0, 40.0, axis="x"), cyl(15.0, 20.0, axis="x", center=(-25.0 * sl, 0.0, 0.0))],
                ),
                xyz=(ox + 140.0 * sl, oy + 50.0, oz + 150.0 * sf),
            )
    return b.build()


CHASSIS_4W_TOML = '''
[robot]
name = "mecanum_bot"
front = "+X"
up = "+Z"

[base]
link = "base_link"
footprint = true
ground = { height_mm = 0.0 }

[[link]]
name = "base_link"
parts = ["Chassis"]

[[link]]
name = "fl_wheel"
parts = ["FL_Wheel*"]

[[link]]
name = "fr_wheel"
parts = ["FR_Wheel*"]

[[link]]
name = "rl_wheel"
parts = ["RL_Wheel*"]

[[link]]
name = "rr_wheel"
parts = ["RR_Wheel*"]

[[joint]]
name = "fl_wheel_joint"
type = "continuous"
parent = "base_link"
child = "fl_wheel"
axis = { feature = "cylinder", part = "FL_Wheel*", sense = "outward", pick = "largest" }

[[joint]]
name = "fr_wheel_joint"
type = "continuous"
parent = "base_link"
child = "fr_wheel"
axis = { feature = "cylinder", part = "FR_Wheel*", sense = "outward", pick = "largest" }

[[joint]]
name = "rl_wheel_joint"
type = "continuous"
parent = "base_link"
child = "rl_wheel"
axis = { feature = "cylinder", part = "RL_Wheel*", sense = "outward", pick = "largest" }

[[joint]]
name = "rr_wheel_joint"
type = "continuous"
parent = "base_link"
child = "rr_wheel"
axis = { feature = "cylinder", part = "RR_Wheel*", sense = "outward", pick = "largest" }
'''


CHASSIS_1W_MIRROR_TOML = '''
[robot]
name = "mirrored_mecanum"
front = "+X"
up = "+Z"

[base]
link = "base_link"
footprint = true
ground = { height_mm = 0.0 }

[[link]]
name = "base_link"
parts = ["Chassis"]

[[link]]
name = "fl_wheel"
parts = ["FL_Wheel*"]

[[joint]]
name = "fl_wheel_joint"
type = "continuous"
parent = "base_link"
child = "fl_wheel"
axis = { feature = "cylinder", part = "FL_Wheel*", sense = "outward", pick = "largest" }
'''


# ── 1. [mujoco] base = "planar"：配置、保留名 E104 与执行器覆盖 E903 ──

def test_planar_base_constants_and_config(tmp_path):
    assert config.PLANAR_JOINTS == ("planar_x", "planar_y", "planar_yaw")
    text = MINI + '[base]\nlink = "b"\n[[link]]\nname = "b"\nparts = ["*"]\n[mujoco]\nbase = "planar"\n'
    c, d = cfg(tmp_path, text)
    assert c is not None and not d.has_errors, d.format_text()
    assert c.mujoco.base == "planar"


@pytest.mark.parametrize("bad_jname", ["planar_x", "planar_y", "planar_yaw", "Planar_X", "PLANAR_YAW"])
def test_planar_base_reserves_joint_names_e104(tmp_path, bad_jname):
    text = MINI + f'''
[base]
link = "base_link"
[[link]]
name = "base_link"
[[link]]
name = "child_link"
[[joint]]
name = "{bad_jname}"
type = "revolute"
parent = "base_link"
child = "child_link"
axis = "+Z"
limit = {{ lower_deg = -30, upper_deg = 30, effort = 5, velocity_deg_s = 90 }}
[mujoco]
base = "planar"
'''
    c, d = cfg(tmp_path, text)
    assert c is None
    e104 = [i for i in d.items if i.code == "E104"]
    assert len(e104) == 1 and e104[0].where == f"joint[{bad_jname}].name"
    assert 'base = "planar"' in e104[0].message

    # [mujoco] enabled = false 时不保留，允许同名用户关节
    c_off, d_off = cfg(tmp_path, text + "enabled = false\n")
    assert c_off is not None and not d_off.has_errors, d_off.format_text()

    # base != "planar" 时也不保留
    c_free, d_free = cfg(tmp_path, text.replace('base = "planar"', 'base = "free"'))
    assert c_free is not None and not d_free.has_errors, d_free.format_text()


def test_planar_base_mirror_generated_joint_collision_is_e104():
    raw = tomllib.loads('''
[robot]
name = "bot"
front = "+X"
up = "+Z"
[base]
link = "base_link"
[[link]]
name = "base_link"
[[link]]
name = "src_x_link"
[[joint]]
name = "src_x"
type = "continuous"
parent = "base_link"
child = "src_x_link"
axis = "+Z"
[mujoco]
base = "planar"
[[mirror]]
across = "left_right"
from = "src_"
to = "planar_"
''')
    d = Diagnostics()
    expand_mirrors(raw, d)
    assert "E104" in d.codes()


def test_planar_actuator_overrides_kv_allowed_kp_or_non_planar_e903(tmp_path):
    scene = _chassis_scene()
    good_mj = '''
[mujoco]
base = "planar"

[[mujoco.actuator]]
joint = "planar_x"
kv = 120.0

[[mujoco.actuator]]
joint = "planar_y"
kv = 115.0

[[mujoco.actuator]]
joint = "planar_yaw"
kv = 0.0
'''
    r, d = plan_of(_sub(tmp_path, "ok"), scene, CHASSIS_4W_TOML + good_mj)
    assert r is not None and not d.has_errors, d.format_text()
    assert r.plan.mujoco["base"] == "planar"
    assert r.plan.mujoco["overrides"] == {
        "planar_x": {"kv": 120.0},
        "planar_y": {"kv": 115.0},
        "planar_yaw": {"kv": 0.0},
    }

    # planar 关节写 kp -> E903
    for jn in ("planar_x", "planar_y", "planar_yaw"):
        bad_kp = f'\n[mujoco]\nbase = "planar"\n[[mujoco.actuator]]\njoint = "{jn}"\nkp = 50.0\n'
        r_kp, d_kp = plan_of(_sub(tmp_path, f"kp_{jn}"), scene, CHASSIS_4W_TOML + bad_kp)
        assert r_kp is None
        assert [(i.code, i.where) for i in d_kp.items if i.code == "E903"] == [("E903", f"mujoco.actuator[{jn}]")]

    # base != "planar" 时写 planar_x -> 当作未知关节报 E903
    for non_planar in ("auto", "free", "fixed"):
        bad_base = f'\n[mujoco]\nbase = "{non_planar}"\n[[mujoco.actuator]]\njoint = "planar_x"\nkv = 80.0\n'
        r_nb, d_nb = plan_of(_sub(tmp_path, f"nb_{non_planar}"), scene, CHASSIS_4W_TOML + bad_base)
        assert r_nb is None
        assert [(i.code, i.where) for i in d_nb.items if i.code == "E903"] == [("E903", "mujoco.actuator[planar_x]")]


# ── 2. [[mujoco.wheel]] Schema 与 Config 解析校验 ──

def test_wheel_schema_exports_and_parsing_units(tmp_path):
    assert schema.WHEEL_KINDS == ("omni", "mecanum")
    key_names = {k.name for k in schema.MUJOCO_WHEEL_KEYS}
    assert key_names == {"link", "links", "kind", "rollers", "radius", "roller_radius", "roller_angle"}

    text = MINI + '''
[base]
link = "b"
[[link]]
name = "b"
[[link]]
name = "w1"
[[link]]
name = "w2"
[[link]]
name = "w3"

[[mujoco.wheel]]
link = "w1"
kind = "omni"
rollers = 6
radius_m = 0.06
roller_radius_mm = 9.5
roller_angle_deg = 0

[[mujoco.wheel]]
links = ["w2", "w3"]
kind = "mecanum"
rollers = 32
radius_mm = 50.0
roller_radius_m = 0.008
roller_angle_rad = 0.7853981633974483
'''
    c, d = cfg(tmp_path, text)
    assert c is not None and not d.has_errors, d.format_text()
    assert len(c.mujoco.wheels) == 3
    w1, w2, w3 = c.mujoco.wheels
    assert w1 == {
        "link": "w1",
        "kind": "omni",
        "rollers": 6,
        "radius_mm": pytest.approx(60.0),
        "roller_radius_mm": pytest.approx(9.5),
        "roller_angle_deg": 0.0,
        "where": "mujoco.wheel[w1]",
    }
    for wk, nm in ((w2, "w2"), (w3, "w3")):
        assert wk["link"] == nm
        assert wk["kind"] == "mecanum"
        assert wk["rollers"] == 32
        assert wk["radius_mm"] == pytest.approx(50.0)
        assert wk["roller_radius_mm"] == pytest.approx(8.0)
        assert wk["roller_angle_deg"] == pytest.approx(45.0)


def test_wheel_defaults_when_optional_fields_omitted(tmp_path):
    text = MINI + '''
[base]
link = "b"
[[link]]
name = "b"
[[link]]
name = "w1"
[[mujoco.wheel]]
link = "w1"
kind = "mecanum"
'''
    c, d = cfg(tmp_path, text)
    assert c is not None and not d.has_errors, d.format_text()
    assert c.mujoco.wheels == [{
        "link": "w1",
        "kind": "mecanum",
        "rollers": 12,
        "radius_mm": None,
        "roller_radius_mm": None,
        "roller_angle_deg": None,
        "where": "mujoco.wheel[w1]",
    }]


@pytest.mark.parametrize("mj_toml, expected_code, expected_cands", [
    ('[mujoco.wheel]\nlink = "w1"\nkind = "omni"\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "omni"\nraduis_mm = 50\n', "E103", ("radius_mm",)),
    ('[[mujoco.wheel]]\nlink = "w1"\n', "E110", ()),
    ('[[mujoco.wheel]]\nkind = "omni"\n', "E110", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nlinks = ["w2"]\nkind = "omni"\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = ""\nkind = "omni"\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = 123\nkind = "omni"\n', "E111", ()),
    ('[[mujoco.wheel]]\nlinks = []\nkind = "omni"\n', "E111", ()),
    ('[[mujoco.wheel]]\nlinks = ["w1", ""]\nkind = "omni"\n', "E111", ()),
    ('[[mujoco.wheel]]\nlinks = "w1"\nkind = "omni"\n', "E111", ()),
    ('[[mujoco.wheel]]\nlinks = [123]\nkind = "omni"\n', "E111", ()),
    ('[[mujoco.wheel]]\nlinks = ["w1", "w1"]\nkind = "omni"\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "omni"\n[[mujoco.wheel]]\nlinks = ["w2", "w1"]\nkind = "mecanum"\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "swerve"\n', "E108", ("omni", "mecanum")),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = 42\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "omni"\nrollers = 5\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "omni"\nrollers = 33\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "omni"\nrollers = 12.0\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "omni"\nrollers = true\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "omni"\nradius = 50\n', "E106", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "omni"\nradius_mm = 0\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "omni"\nradius_m = -0.05\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "omni"\nroller_radius_mm = 0\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "omni"\nradius_mm = 40\nroller_radius_mm = 40\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "omni"\nradius_mm = 40\nroller_radius_mm = 45\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "mecanum"\nroller_angle = 45\n', "E106", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "mecanum"\nroller_angle_deg = 85.0\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "mecanum"\nroller_angle_deg = -85.0\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "mecanum"\nroller_angle_deg = 90\n', "E111", ()),
    ('[[mujoco.wheel]]\nlink = "w1"\nkind = "mecanum"\nroller_angle_rad = -1.5707963\n', "E111", ()),
])
def test_wheel_config_errors(tmp_path, mj_toml, expected_code, expected_cands):
    base = MINI + '[base]\nlink = "b"\n[[link]]\nname = "b"\n[[link]]\nname = "w1"\n[[link]]\nname = "w2"\n'
    c, d = cfg(tmp_path, base + mj_toml)
    assert c is None and expected_code in d.codes(), d.format_text()
    if expected_cands:
        hit = next(i for i in d.items if i.code == expected_code)
        for cand in expected_cands:
            assert cand in hit.candidates


def test_wheel_roller_angle_near_85_open_interval_ok_and_90_mentions_limit(tmp_path):
    base = MINI + '[base]\nlink = "b"\n[[link]]\nname = "b"\n[[link]]\nname = "w1"\n'
    for ok_ang in ("84.9", "-84.9"):
        c, d = cfg(tmp_path, base + f'[[mujoco.wheel]]\nlink = "w1"\nkind = "mecanum"\nroller_angle_deg = {ok_ang}\n')
        assert c is not None and not d.has_errors
    _, d_bad = cfg(tmp_path, base + '[[mujoco.wheel]]\nlink = "w1"\nkind = "mecanum"\nroller_angle_deg = 90\n')
    msg = d_bad.items[0].message + d_bad.items[0].hint
    assert "90" in msg


# ── 3. [[mirror]] 对 [[mujoco.wheel]] 的镜像展开与显式角度取反 ──

@pytest.mark.parametrize("order", ["lr_then_fb", "fb_then_lr"])
def test_mirror_expands_single_wheel_and_negates_explicit_roller_angle(tmp_path, order):
    mirrors = (
        '''
[[mirror]]
across = "left_right"
from = "fl_"
to = "fr_"
part_replace = [["FL_", "FR_"]]

[[mirror]]
across = "front_back"
pairs = [["fl_", "rl_"], ["fr_", "rr_"]]
part_replace = [["FL_", "RL_"], ["FR_", "RR_"]]
'''
        if order == "lr_then_fb"
        else '''
[[mirror]]
across = "front_back"
from = "fl_"
to = "rl_"
part_replace = [["FL_", "RL_"]]

[[mirror]]
across = "left_right"
pairs = [["fl_", "fr_"], ["rl_", "rr_"]]
part_replace = [["FL_", "FR_"], ["RL_", "RR_"]]
'''
    )
    toml_deg = CHASSIS_1W_MIRROR_TOML + '''
[[mujoco.wheel]]
link = "fl_wheel"
kind = "mecanum"
rollers = 14
radius_mm = 50.0
roller_radius_mm = 8.0
roller_angle_deg = 45.0
''' + mirrors

    r, d = plan_of(_sub(tmp_path, f"deg_{order}"), _chassis_scene(), toml_deg)
    assert r is not None and not d.has_errors, d.format_text()
    by_link = {w["link"]: w for w in r.plan.mujoco["wheels"]}
    assert set(by_link) == {"fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel"}
    assert by_link["fl_wheel"]["roller_angle_deg"] == pytest.approx(45.0)
    assert by_link["fr_wheel"]["roller_angle_deg"] == pytest.approx(-45.0)
    assert by_link["rl_wheel"]["roller_angle_deg"] == pytest.approx(-45.0)
    assert by_link["rr_wheel"]["roller_angle_deg"] == pytest.approx(45.0)

    # roller_angle_rad 同样取反
    toml_rad = toml_deg.replace("roller_angle_deg = 45.0", f"roller_angle_rad = {math.pi / 4:.15f}")
    r_rad, d_rad = plan_of(_sub(tmp_path, f"rad_{order}"), _chassis_scene(), toml_rad)
    assert r_rad is not None and not d_rad.has_errors, d_rad.format_text()
    by_rad = {w["link"]: w["roller_angle_deg"] for w in r_rad.plan.mujoco["wheels"]}
    assert by_rad == pytest.approx({"fl_wheel": 45.0, "fr_wheel": -45.0, "rl_wheel": -45.0, "rr_wheel": 45.0})


def test_mirror_expands_links_list_and_avoids_duplicates(tmp_path):
    # 1) links = ["fl_wheel"] 经两次镜像展开为 4 个轮子（隐式角度由象限自动推断）
    toml_implicit = CHASSIS_1W_MIRROR_TOML + '''
[[mujoco.wheel]]
links = ["fl_wheel"]
kind = "mecanum"
rollers = 10

[[mirror]]
across = "left_right"
from = "fl_"
to = "fr_"
part_replace = [["FL_", "FR_"]]

[[mirror]]
across = "front_back"
pairs = [["fl_", "rl_"], ["fr_", "rr_"]]
part_replace = [["FL_", "RL_"], ["FR_", "RR_"]]
'''
    r, d = plan_of(_sub(tmp_path, "imp"), _chassis_scene(), toml_implicit)
    assert r is not None and not d.has_errors, d.format_text()
    by_link = {w["link"]: w for w in r.plan.mujoco["wheels"]}
    assert {k: v["roller_angle_deg"] for k, v in by_link.items()} == {
        "fl_wheel": 45.0,
        "fr_wheel": -45.0,
        "rl_wheel": -45.0,
        "rr_wheel": 45.0,
    }
    assert all(v["rollers"] == 10 for v in by_link.values())

    # 2) 用户在 [[mujoco.wheel]] 里已经预先把 4 个轮子写全了：镜像 link/joint 时不能重复生成导致 E111
    toml_prelisted = toml_implicit.replace(
        'links = ["fl_wheel"]',
        'links = ["fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel"]',
    )
    r2, d2 = plan_of(_sub(tmp_path, "pre"), _chassis_scene(), toml_prelisted)
    assert r2 is not None and not d2.has_errors, d2.format_text()
    assert [w["link"] for w in r2.plan.mujoco["wheels"]] == ["fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel"]

    # 3) 对角同手性对 links = ["fl_wheel", "rr_wheel"] 带显式 +35° 经 left_right 镜像得到 ["fr_wheel", "rl_wheel"] (-35°)
    raw_diag = tomllib.loads('''
[robot]
name = "diag_bot"
front = "+X"
up = "+Z"
[[mujoco.wheel]]
links = ["fl_wheel", "rr_wheel"]
kind = "mecanum"
roller_angle_deg = 35
[[mirror]]
across = "left_right"
pairs = [["fl_", "fr_"], ["rr_", "rl_"]]
''')
    d_diag = Diagnostics()
    expanded = expand_mirrors(raw_diag, d_diag)
    assert not d_diag.has_errors, d_diag.format_text()
    assert expanded["mujoco"]["wheel"] == [
        {"links": ["fl_wheel", "rr_wheel"], "kind": "mecanum", "roller_angle_deg": 35},
        {"links": ["fr_wheel", "rl_wheel"], "kind": "mecanum", "roller_angle_deg": -35},
    ]


# ── 4. resolve.py 语义校验、Mecanum 自动象限 ±45° 与 plan.mujoco["wheels"] 契约 ──

def test_resolve_mecanum_auto_quadrants_shifted_origin_and_yup(tmp_path):
    # 偏心 CAD 原点 (+800, -500, +120)，且关节轴 sense = "outward"（左轮 +Y，右轮 -Y）
    mj_wheels = '''
[[mujoco.wheel]]
links = ["rr_wheel", "rl_wheel", "fr_wheel", "fl_wheel"]
kind = "mecanum"
rollers = 16
radius_mm = 50.0
roller_radius_mm = 8.5
'''
    r, d = plan_of(_sub(tmp_path, "shifted"), _chassis_scene(offset_xyz=(800.0, -500.0, 120.0)), CHASSIS_4W_TOML + mj_wheels)
    assert r is not None and not d.has_errors, d.format_text()
    wheels = r.plan.mujoco["wheels"]
    # 严格保持配置里的顺序
    assert [w["link"] for w in wheels] == ["rr_wheel", "rl_wheel", "fr_wheel", "fl_wheel"]
    expected_keys = {"link", "joint", "kind", "rollers", "radius_mm", "roller_radius_mm", "roller_angle_deg"}
    for w in wheels:
        assert set(w.keys()) == expected_keys
    by_lk = {w["link"]: w for w in wheels}
    assert by_lk["fl_wheel"]["joint"] == "fl_wheel_joint" and by_lk["fl_wheel"]["roller_angle_deg"] == 45.0
    assert by_lk["fr_wheel"]["joint"] == "fr_wheel_joint" and by_lk["fr_wheel"]["roller_angle_deg"] == -45.0
    assert by_lk["rl_wheel"]["joint"] == "rl_wheel_joint" and by_lk["rl_wheel"]["roller_angle_deg"] == -45.0
    assert by_lk["rr_wheel"]["joint"] == "rr_wheel_joint" and by_lk["rr_wheel"]["roller_angle_deg"] == 45.0

    # Y-up 坐标系 (front = "+Z", up = "+Y") 同样按 (front, left) 象限精确赋 ±45°
    yup_toml = CHASSIS_4W_TOML.replace('front = "+X"\nup = "+Z"', 'front = "+Z"\nup = "+Y"') + mj_wheels
    r_y, d_y = plan_of(_sub(tmp_path, "yup"), _chassis_scene(offset_xyz=(-200.0, 40.0, 300.0), yup=True), yup_toml)
    assert r_y is not None and not d_y.has_errors, d_y.format_text()
    assert {w["link"]: w["roller_angle_deg"] for w in r_y.plan.mujoco["wheels"]} == {
        "fl_wheel": 45.0,
        "fr_wheel": -45.0,
        "rl_wheel": -45.0,
        "rr_wheel": 45.0,
    }


def test_resolve_omni_default_zero_and_single_mecanum_wheel_vs_base(tmp_path):
    # omni 默认 0.0°；revolute 轮子关节同样支持；单轮 mecanum 以 base.origin 为中心判象限
    mj_omni = '''
[[mujoco.wheel]]
links = ["fl_wheel", "fr_wheel"]
kind = "omni"
[[mujoco.wheel]]
link = "rl_wheel"
kind = "omni"
roller_angle_deg = 12.5
'''
    rev_toml = CHASSIS_4W_TOML.replace(
        'name = "fl_wheel_joint"\ntype = "continuous"',
        'name = "fl_wheel_joint"\ntype = "revolute"\nlimit = { lower_deg = -180, upper_deg = 180, effort = 10, velocity_deg_s = 360 }',
    )
    r, d = plan_of(_sub(tmp_path, "omni"), _chassis_scene(), rev_toml + mj_omni)
    assert r is not None and not d.has_errors, d.format_text()
    assert {w["link"]: w["roller_angle_deg"] for w in r.plan.mujoco["wheels"]} == {
        "fl_wheel": 0.0,
        "fr_wheel": 0.0,
        "rl_wheel": 12.5,
    }

    # 单个 mecanum 轮：相对 base_origin (+X, -Y) => FR 象限 => -45.0°
    r_fr, d_fr = plan_of(_sub(tmp_path, "single_fr"), _chassis_scene(), CHASSIS_4W_TOML + '[[mujoco.wheel]]\nlink = "fr_wheel"\nkind = "mecanum"\n')
    assert r_fr is not None and not d_fr.has_errors
    assert r_fr.plan.mujoco["wheels"][0]["roller_angle_deg"] == -45.0

    # 单个 mecanum 轮：相对 base_origin (+X, +Y) => FL 象限 => +45.0°
    r_fl, d_fl = plan_of(_sub(tmp_path, "single_fl"), _chassis_scene(), CHASSIS_4W_TOML + '[[mujoco.wheel]]\nlink = "fl_wheel"\nkind = "mecanum"\n')
    assert r_fl is not None and not d_fl.has_errors
    assert r_fl.plan.mujoco["wheels"][0]["roller_angle_deg"] == 45.0


def test_resolve_wheel_errors_footprint_unknown_root_fixed_prismatic_site(tmp_path):
    extra_links_toml = CHASSIS_4W_TOML + '''
[[link]]
name = "bumper_link"
[[joint]]
name = "bumper_joint"
type = "fixed"
parent = "base_link"
child = "bumper_link"

[[link]]
name = "lift_link"
[[joint]]
name = "lift_joint"
type = "prismatic"
parent = "base_link"
child = "lift_link"
axis = "+Z"
origin = { feature = "point", xyz_mm = [0, 0, 100] }
limit = { lower_mm = 0, upper_mm = 50, effort = 20, velocity_mm_s = 100 }

[[site]]
name = "contact_tip"
parent = "base_link"
origin = { feature = "point", xyz_mm = [200, 0, 80] }
'''
    scene = _chassis_scene()

    # 1) base_footprint -> E111
    r, d = plan_of(_sub(tmp_path, "fp"), scene, extra_links_toml + '[[mujoco.wheel]]\nlink = "base_footprint"\nkind = "omni"\n')
    assert r is None and "E111" in d.codes()

    # 2) 不存在的 link -> E404 + similar 候选
    r, d = plan_of(_sub(tmp_path, "missing"), scene, extra_links_toml + '[[mujoco.wheel]]\nlink = "fl_whel"\nkind = "omni"\n')
    assert r is None
    e404 = [i for i in d.items if i.code == "E404"]
    assert len(e404) == 1 and "fl_wheel" in e404[0].candidates

    # 3) 根 link / fixed / prismatic / site -> E111
    for bad_link in ("base_link", "bumper_link", "lift_link", "contact_tip"):
        r_b, d_b = plan_of(_sub(tmp_path, f"bad_{bad_link}"), scene, extra_links_toml + f'[[mujoco.wheel]]\nlink = "{bad_link}"\nkind = "omni"\n')
        assert r_b is None and "E111" in d_b.codes(), (bad_link, d_b.format_text())


# ── 5. plan.json / model.json 序列化往返 & URDF 100% 零改动验证 ──

def test_plan_roundtrip_and_urdf_100_percent_untouched(tmp_path):
    scene = _chassis_scene()
    m_plain, d_plain = model_of(_sub(tmp_path, "plain"), scene, CHASSIS_4W_TOML)
    assert m_plain is not None and not d_plain.has_errors, d_plain.format_text()

    omni_mj = '''
[mujoco]
base = "planar"

[[mujoco.actuator]]
joint = "planar_x"
kv = 100.0

[[mujoco.actuator]]
joint = "planar_y"
kv = 100.0

[[mujoco.actuator]]
joint = "planar_yaw"
kv = 15.0

[[mujoco.wheel]]
links = ["fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel"]
kind = "mecanum"
rollers = 12
radius_mm = 50.0
roller_radius_mm = 8.0
'''
    m_omni, d_omni = model_of(_sub(tmp_path, "omni"), scene, CHASSIS_4W_TOML + omni_mj)
    assert m_omni is not None and not d_omni.has_errors, d_omni.format_text()

    # URDF 输出逐字节完全一致（零虚拟关节、零辊子 body/joint 泄漏）
    urdf_plain = urdf.write_urdf(m_plain, _sub(tmp_path, "u_plain")).read_text(encoding="utf-8")
    urdf_omni = urdf.write_urdf(m_omni, _sub(tmp_path, "u_omni")).read_text(encoding="utf-8")
    assert urdf_omni == urdf_plain
    for forbidden in ("planar_x", "planar_y", "planar_yaw", ".r0", ".rj0"):
        assert forbidden not in urdf_omni

    # plan.json 与 model.json 往返不丢任何字段
    plan_file = tmp_path / "plan.json"
    model_file = tmp_path / "model.json"
    model.save_plan(m_omni.plan, plan_file)
    model.save_model(m_omni, model_file)
    assert model.load_plan(plan_file).mujoco == m_omni.plan.mujoco
    assert model.load_model(model_file).plan.mujoco == m_omni.plan.mujoco

import json
import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from fakes.scenes.builder import SceneBuilder, box
from furdf.core import cli, config, mjcf, model, report, tree, urdf
from furdf.core.diag import Diagnostics
from furdf.core.vec import length
from helpers.build import MINI, cfg, model_of, near, plan_of


BASE_SCENE_TOML = MINI + """[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["Base"]
[[link]]
name = "calf_link"
parts = ["Calf", "FootPad"]
[[link]]
name = "wrist_link"
parts = ["Wrist", "LeftFinger", "RightFinger"]
[[joint]]
name = "knee_joint"
type = "revolute"
parent = "base_link"
child = "calf_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 0, 200] }
zero_offset_deg = 30
limit = { lower_deg = -90, upper_deg = 90, effort = 30, velocity_deg_s = 180 }
[[joint]]
name = "wrist_joint"
type = "revolute"
parent = "base_link"
child = "wrist_link"
axis = "+Z"
origin = { feature = "point", xyz_mm = [150, 0, 300] }
limit = { lower_deg = -180, upper_deg = 180, effort = 15, velocity_deg_s = 180 }
"""


def _make_site_scene():
    sb = SceneBuilder("site_rig")
    sb.place(sb.component("Base", [box((120, 120, 40))]), xyz=(0, 0, 200))
    sb.place(sb.component("Calf", [box((24, 24, 160))]), xyz=(0, 0, 110))
    sb.place(sb.component("FootPad", [box((30, 30, 20))]), xyz=(0, 0, 10))
    sb.place(sb.component("Wrist", [box((40, 40, 30))]), xyz=(150, 0, 300))
    sb.place(sb.component("LeftFinger", [box((20, 8, 30))]), xyz=(210, 25, 300))
    sb.place(sb.component("RightFinger", [box((20, 8, 30))]), xyz=(210, -25, 300))
    return sb.build()


def _found(d: Diagnostics) -> list[tuple[str, str]]:
    return [(i.code, i.where) for i in d.items]


# ---------------------------------------------------------------- 1. TOML [[site]] Schema & Diagnostics

def test_site_toml_defaults_and_units(tmp_path):
    toml = BASE_SCENE_TOML + """
[[site]]
name = "grasp_center"
parent = "wrist_link"
origin = { from = "centroid", of = { feature = "bbox_center", parts = ["LeftFinger*", "RightFinger*"] } }

[[site]]
name = "fl_foot"
parent = "calf_link"
kind = "touch"
origin = { feature = "bbox_center", part = "FootPad*", bbox_face = "-z" }

[[site]]
name = "wrist_ft"
parent = "wrist_link"
kind = "force"
radius_m = 0.012
origin = { feature = "point", xyz_mm = [150, 0, 300] }
axes = { x = "front", z = "down" }
offset = { xyz_mm = [5, 0, -2], rpy_deg = [0, 0, 90] }
"""
    c, d = cfg(tmp_path, toml)
    assert c is not None and not d.has_errors, d.format_text()
    assert len(c.sites) == 3
    s0, s1, s2 = c.sites
    assert (s0.name, s0.parent, s0.kind, s0.radius_mm, s0.axes, s0.offset) == (
        "grasp_center", "wrist_link", "point", 5.0, None, None
    )
    assert (s1.name, s1.parent, s1.kind, s1.radius_mm) == ("fl_foot", "calf_link", "touch", 15.0)
    assert (s2.name, s2.parent, s2.kind) == ("wrist_ft", "wrist_link", "force")
    assert s2.radius_mm == pytest.approx(12.0)
    assert s2.axes == {"x": "front", "z": "down"}
    assert s2.offset[0] == pytest.approx((5.0, 0.0, -2.0))
    assert s2.offset[1] == pytest.approx((0.0, 0.0, math.pi / 2))


@pytest.mark.parametrize("snippet, code, where, cands", [
    ('[site]\nname = "a"\nparent = "base_link"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E111", "site", ()),
    ('[[site]]\nparent = "base_link"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E110", "site[#1].name", ()),
    ('[[site]]\nname = "s1"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E110", "site[s1].parent", ()),
    ('[[site]]\nname = "s1"\nparent = "base_link"\n',
     "E110", "site[s1].origin", ()),
    ('[[site]]\nname = "bad-name"\nparent = "base_link"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E105", "site[bad-name].name", ()),
    ('[[site]]\nname = "world"\nparent = "base_link"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E105", "site[world].name", ()),
    ('[[site]]\nname = "Calf_Link"\nparent = "base_link"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E104", "site[Calf_Link].name", ()),
    ('[[site]]\nname = "knee"\nparent = "base_link"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E104", "site[knee].name", ()),
    ('[[site]]\nname = "knee_link"\nparent = "base_link"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E104", "site[knee_link].name", ()),
    ('[[site]]\nname = "s1"\nparent = "base_link"\nkind = "contact"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E108", "site[s1].kind", ("point", "touch", "force")),
    ('[[site]]\nname = "s1"\nparent = "base_link"\nradius = 10\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E106", "site[s1].radius", ()),
    ('[[site]]\nname = "s1"\nparent = "base_link"\nradius_deg = 10\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E106", "site[s1].radius_deg", ()),
    ('[[site]]\nname = "s1"\nparent = "base_link"\nradius_mm = 0\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E111", "site[s1].radius_mm", ()),
    ('[[site]]\nname = "s1"\nparent = "base_link"\nradius_m = -0.005\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E111", "site[s1].radius_m", ()),
    ('[[site]]\nname = "s1"\nparent = "base_link"\nextra_key = 1\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E103", "site[s1].extra_key", ()),
])
def test_site_config_validation_errors(tmp_path, snippet, code, where, cands):
    c, d = cfg(tmp_path, BASE_SCENE_TOML + "\n" + snippet)
    assert c is None
    assert (code, where) in _found(d), d.format_text()
    if cands:
        item = next(i for i in d.items if (i.code, i.where) == (code, where))
        assert tuple(item.candidates) == cands


def test_site_name_collisions_with_sensor_footprint_and_other_site(tmp_path):
    with_sensor = BASE_SCENE_TOML + """
[[sensor]]
name = "imu_link"
parent = "base_link"
origin = { feature = "point", xyz_mm = [0, 0, 200] }
axes = { x = "front", z = "up" }
[[site]]
name = "IMU_LINK"
parent = "base_link"
origin = { feature = "point", xyz_mm = [0, 0, 200] }
"""
    c, d = cfg(tmp_path, with_sensor)
    assert c is None and ("E104", "site[IMU_LINK].name") in _found(d)

    dup_sites = BASE_SCENE_TOML + """
[[site]]
name = "tcp"
parent = "wrist_link"
origin = { feature = "point", xyz_mm = [0, 0, 0] }
[[site]]
name = "TCP"
parent = "wrist_link"
origin = { feature = "point", xyz_mm = [0, 0, 10] }
"""
    c, d = cfg(tmp_path, dup_sites)
    assert c is None and ("E104", "site[TCP].name") in _found(d)

    fp_toml = BASE_SCENE_TOML.replace(
        'link = "base_link"',
        'link = "base_link"\nfootprint = true\nground = "lowest_point"',
    ) + '\n[[site]]\nname = "Base_Footprint"\nparent = "base_link"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n'
    c, d = cfg(tmp_path, fp_toml)
    assert c is None and ("E104", "site[Base_Footprint].name") in _found(d)


# ---------------------------------------------------------------- 2. Model Round-Trip & Resolve Semantics

def test_model_version_2_backward_compat_and_site_roundtrip(tmp_path):
    assert model.VERSION == 2
    st = _make_site_scene()
    toml = BASE_SCENE_TOML + """
[[site]]
name = "fl_foot"
parent = "calf_link"
kind = "touch"
radius_mm = 18.5
origin = { feature = "bbox_center", part = "FootPad*", bbox_face = "-z" }
[[site]]
name = "grasp_center"
parent = "wrist_link"
kind = "point"
origin = { from = "centroid", of = { feature = "bbox_center", parts = ["LeftFinger*", "RightFinger*"] } }
"""
    m, d = model_of(tmp_path, st, toml)
    assert m is not None and not d.has_errors, d.format_text()

    plan_path = tmp_path / "plan.json"
    model_path = tmp_path / "model.json"
    model.save_plan(m.plan, plan_path)
    model.save_model(m, model_path)

    raw_plan = json.loads(plan_path.read_text(encoding="utf-8"))
    assert raw_plan["version"] == 2
    foot_json = next(x for x in raw_plan["links"] if x["name"] == "fl_foot")
    assert foot_json["site_kind"] == "touch" and foot_json["site_radius_mm"] == pytest.approx(18.5)
    base_json = next(x for x in raw_plan["links"] if x["name"] == "base_link")
    assert "site_kind" not in base_json and "site_radius_mm" not in base_json

    assert model.load_plan(plan_path) == m.plan
    assert model.load_model(model_path) == m

    # Old plan JSON without site_kind / site_radius_mm still loads cleanly with None
    foot_json.pop("site_kind")
    foot_json.pop("site_radius_mm")
    old_path = tmp_path / "old_plan.json"
    old_path.write_text(json.dumps(raw_plan), encoding="utf-8")
    loaded_old = model.load_plan(old_path)
    old_foot = next(k for k in loaded_old.links if k.name == "fl_foot")
    assert old_foot.site_kind is None and old_foot.site_radius_mm is None


def test_resolve_parent_inheritance_axes_offset_and_calib(tmp_path):
    st = _make_site_scene()
    toml = BASE_SCENE_TOML + """
[[site]]
name = "fl_foot"
parent = "calf_link"
kind = "touch"
origin = { feature = "bbox_center", part = "FootPad*", bbox_face = "-z" }

[[site]]
name = "grasp_center"
parent = "wrist_link"
kind = "point"
origin = { from = "centroid", of = { feature = "bbox_center", parts = ["LeftFinger*", "RightFinger*"] } }
offset = { xyz_mm = [10, 0, 0] }

[[site]]
name = "wrist_ft"
parent = "wrist_link"
kind = "force"
origin = { feature = "point", xyz_mm = [150, 0, 300] }
axes = { x = "front", z = "down" }
"""
    m, d = model_of(tmp_path, st, toml)
    assert m is not None and not d.has_errors, d.format_text()
    links = {k.name: k for k in m.links}
    joints = {j.name: j for j in m.joints}

    # FootPad center is (0, 0, 10) with size (30, 30, 20) -> -z face is (0, 0, 0)
    # knee_joint has zero_offset_deg = 30 about +Y, so calf_link's CAD frame is rotated +30 deg about +Y!
    # Because fl_foot omits `axes`, it MUST inherit calf_link's rotated CAD axes!
    calf_fr = links["calf_link"].cad_frame
    foot_fr = links["fl_foot"].cad_frame
    assert near(foot_fr.origin, (0.0, 0.0, 0.0), 1e-9)
    assert near(foot_fr.x, calf_fr.x, 1e-12)
    assert near(foot_fr.y, calf_fr.y, 1e-12)
    assert near(foot_fr.z, calf_fr.z, 1e-12)
    assert joints["fl_foot_joint"].type == "fixed" and joints["fl_foot_joint"].parent == "calf_link"
    assert near(joints["fl_foot_joint"].origin.xyz_rpy()[1], (0.0, 0.0, 0.0), 1e-12)

    # Centroid of LeftFinger (210, 25, 300) & RightFinger (210, -25, 300) is (210, 0, 300), plus +10 mm x offset -> (220, 0, 300)
    assert near(links["grasp_center"].cad_frame.origin, (220.0, 0.0, 300.0), 1e-9)
    assert near(joints["grasp_center_joint"].origin.origin, (70.0, 0.0, 0.0), 1e-9)

    # wrist_ft has custom axes x = front (+X), z = down (-Z) -> y = z x x = (0, -1, 0)
    ft_fr = links["wrist_ft"].cad_frame
    assert near(ft_fr.origin, (150.0, 0.0, 300.0), 1e-9)
    assert near(ft_fr.x, (1.0, 0.0, 0.0), 1e-12)
    assert near(ft_fr.y, (0.0, -1.0, 0.0), 1e-12)
    assert near(ft_fr.z, (0.0, 0.0, -1.0), 1e-12)

    # Calibrating a [[site]] frame works via calib.toml
    calib_txt = (
        '[[frame]]\nframe = "grasp_center"\nrelative_to = "wrist_link"\n'
        'xyz_mm = [72.5, -1.0, 0.5]\nrpy_deg = [0, 0, 0]\n'
    )
    (tmp_path / "cal").mkdir(exist_ok=True)
    mc, dc = model_of(tmp_path / "cal", st, toml, calib_text=calib_txt)
    assert mc is not None and not dc.has_errors, dc.format_text()
    j_cal = next(j for j in mc.joints if j.name == "grasp_center_joint")
    assert j_cal.calibrated is True
    assert near(j_cal.origin.origin, (72.5, -1.0, 0.5), 1e-9)


@pytest.mark.parametrize("extra_toml, code, where", [
    ('[[site]]\nname = "bad_p"\nparent = "no_such_link"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E404", "site[bad_p].parent"),
    ('[[site]]\nname = "bad_fp"\nparent = "base_footprint"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n',
     "E109", "site[bad_fp].parent"),
    ('[[site]]\nname = "s1"\nparent = "wrist_link"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n'
     '[[site]]\nname = "s2"\nparent = "s1"\norigin = { feature = "point", xyz_mm = [0, 0, 10] }\n',
     "E109", "site[s2].parent"),
    ('[[site]]\nname = "s1"\nparent = "wrist_link"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\n'
     '[[pose]]\nname = "home"\njoints = { s1_joint = 10 }\n',
     "E111", "pose[home].joints.s1_joint"),
])
def test_resolve_site_errors(tmp_path, extra_toml, code, where):
    st = _make_site_scene()
    base = BASE_SCENE_TOML.replace(
        'link = "base_link"',
        'link = "base_link"\nfootprint = true\nground = { height_mm = 0 }',
    )
    r, d = plan_of(tmp_path, st, base + "\n" + extra_toml)
    assert r is None
    assert (code, where) in _found(d), d.format_text()


# ---------------------------------------------------------------- 3. URDF, MJCF, structure_diffs & Unique <site> Names

def test_urdf_fk_and_mjcf_structure_and_unique_site_names(tmp_path):
    st = _make_site_scene()
    # Include adversarial naming:
    # - [[link]] marker (frame_only) -> wants marker_site
    # - [[site]] marker_site -> claims "marker_site" directly on parent!
    # - [[site]] tcp AND [[site]] tcp_site -> tcp wants tcp_site on child body, tcp_site wants tcp_site on parent!
    # - [[site]] camera_aim (kind="point") -> must NOT emit <camera>!
    toml = BASE_SCENE_TOML + """
[[link]]
name = "marker"
[[joint]]
name = "marker_joint"
type = "fixed"
parent = "base_link"
child = "marker"

[[site]]
name = "marker_site"
parent = "wrist_link"
kind = "point"
origin = { feature = "point", xyz_mm = [160, 0, 300] }

[[site]]
name = "tcp"
parent = "wrist_link"
kind = "point"
origin = { from = "centroid", of = { feature = "bbox_center", parts = ["LeftFinger*", "RightFinger*"] } }

[[site]]
name = "tcp_site"
parent = "wrist_link"
kind = "force"
origin = { feature = "point", xyz_mm = [150, 0, 300] }

[[site]]
name = "fl_foot"
parent = "calf_link"
kind = "touch"
origin = { feature = "bbox_center", part = "FootPad*", bbox_face = "-z" }

[[site]]
name = "camera_aim"
parent = "wrist_link"
kind = "point"
origin = { feature = "point", xyz_mm = [250, 0, 300] }
"""
    m, d = model_of(tmp_path, st, toml)
    assert m is not None and not d.has_errors, d.format_text()

    urdf_path = urdf.write_urdf(m, tmp_path)
    mjcf_path = tmp_path / "t.xml"
    mjcf_xml = mjcf.mjcf_text(m, Diagnostics())
    mjcf_path.write_text(mjcf_xml, encoding="utf-8")

    ur_doc = urdf.read_urdf(urdf_path)
    mj_doc = mjcf.read_mjcf(mjcf_path)
    assert mjcf.structure_diffs(mj_doc, ur_doc, mjcf.min_mass_links(m)) == []

    # Verify URDF FK queries fl_foot and tcp directly at non-zero joint angles and matches tree.fk
    q_rad = {"knee_joint": -0.4, "wrist_joint": 0.75}
    fk_urdf = urdf.urdf_fk(ur_doc, q_rad)
    fk_tree = tree.fk(m.joints, m.root, q_rad)
    for sname in ("fl_foot", "tcp", "tcp_site", "marker_site", "camera_aim"):
        pos_urdf_mm = tuple(c * 1000.0 for c in fk_urdf[sname].origin)
        assert math.dist(pos_urdf_mm, fk_tree[sname].origin) < 1e-3, sname

    # Verify MJCF XML invariants
    root = ET.fromstring(mjcf_xml.encode("utf-8"))
    all_sites = list(root.iter("site"))
    site_names = [s.get("name") for s in all_sites]
    assert len(site_names) == len(set(site_names)), f"Duplicate <site> names: {site_names}"

    # No bogus <camera> from camera_aim site
    assert list(root.iter("camera")) == []

    # Direct sites live on parent bodies with group="4" and type="sphere"
    calf_body = next(b for b in root.iter("body") if b.get("name") == "calf_link")
    fl_direct = next(s for s in calf_body.findall("site") if s.get("name") == "fl_foot")
    assert (fl_direct.get("type"), fl_direct.get("size"), fl_direct.get("group")) == ("sphere", "0.015", "4")
    assert fl_direct.get("rgba") == "0.15 0.85 0.45 0.35"

    wrist_body = next(b for b in root.iter("body") if b.get("name") == "wrist_link")
    wrist_direct = {s.get("name"): s for s in wrist_body.findall("site")}
    assert {"tcp", "tcp_site", "marker_site", "camera_aim"} <= set(wrist_direct)
    assert wrist_direct["tcp"].get("rgba") == "0.95 0.35 0.65 0.6" and wrist_direct["tcp"].get("size") == "0.005"

    # <sensor> bindings
    sensors = [(e.tag, e.get("name"), e.get("site")) for e in root.findall("sensor/*")]
    assert ("touch", "fl_foot_touch", "fl_foot") in sensors
    assert ("force", "tcp_site_force", "tcp_site") in sensors
    assert ("torque", "tcp_site_torque", "tcp_site") in sensors


# ---------------------------------------------------------------- 4. End-to-End Build, Report & Real MuJoCo 4.2.0 Physics

def _write_quad_manip_workspace(work: Path) -> Path:
    """构建带四足球形脚垫（touch）、手腕悬臂负载（force）与双指夹爪（point）的完整工程。"""
    sb = SceneBuilder("quad_manip")
    # 躯干（离地 220 mm）
    sb.place(sb.component("Torso", [box((240, 160, 60))]), xyz=(0, 0, 220))
    # 四条小腿：球形脚垫中心在 z = 20 mm，半径 20 mm（包围盒 40x40x40，最低点正好贴在地面 z = 0！）
    legs = (("fl", 110, 75), ("fr", 110, -75), ("rl", -110, 75), ("rr", -110, -75))
    for tag, lx, ly in legs:
        sb.place(sb.component(f"Pad_{tag}", [box((40, 40, 40))]), xyz=(lx, ly, 20))
    # 手腕与前伸 100 mm 的重物 + 左右指尖
    sb.place(sb.component("WristBlock", [box((30, 30, 30))]), xyz=(120, 0, 270))
    sb.place(sb.component("PayloadBlock", [box((40, 40, 40))]), xyz=(220, 0, 270))
    sb.place(sb.component("FingerL", [box((24, 8, 20))]), xyz=(180, 30, 270))
    sb.place(sb.component("FingerR", [box((24, 8, 20))]), xyz=(180, -30, 270))

    work.mkdir(parents=True, exist_ok=True)
    sb.write_cache(work / "cache")

    import struct
    from helpers.build import CUBE_TRIS, cube_dae
    from furdf.core.meshfmt import REC

    def write_cube_dae_and_stl(link_name: str, center_mm: tuple[float, float, float], size_mm: float) -> None:
        cube_dae(work / "meshes" / f"{link_name}.dae", center=center_mm, size=size_mm, solid=True)
        h = size_mm * 0.5
        verts_m = [
            ((center_mm[0] + dx) * 0.001, (center_mm[1] + dy) * 0.001, (center_mm[2] + dz) * 0.001)
            for dx in (-h, h) for dy in (-h, h) for dz in (-h, h)
        ]
        buf = bytearray(80) + struct.pack("<I", len(CUBE_TRIS))
        for a, b, c in CUBE_TRIS:
            buf += REC.pack(0.0, 0.0, 1.0, *verts_m[a], *verts_m[b], *verts_m[c], 0)
        (work / "meshes" / f"{link_name}.stl").write_bytes(bytes(buf))

    # 写出每个 link 的 DAE 与 STL 到 work/meshes，使 fit_primitive 与 MuJoCo 网格加载都能精确工作
    write_cube_dae_and_stl("base_link", (0.0, 0.0, 220.0), 60.0)
    for tag, lx, ly in legs:
        # 用内接于半径 20 mm 球的正方体顶点（边长 40/sqrt(3)），使 sphere 拟合半径精确等于 20.0 mm、球底恰好在 z = 0！
        write_cube_dae_and_stl(f"{tag}_calf", (float(lx), float(ly), 20.0), 40.0 / math.sqrt(3.0))
    write_cube_dae_and_stl("wrist_link", (120.0, 0.0, 270.0), 30.0)
    write_cube_dae_and_stl("payload_link", (220.0, 0.0, 270.0), 40.0)

    leg_blocks = []
    for tag, lx, ly in legs:
        leg_blocks.append(f"""
[[link]]
name = "{tag}_calf"
parts = ["Pad_{tag}"]
collision = "sphere"

[[joint]]
name = "{tag}_hip_joint"
type = "revolute"
parent = "base_link"
child = "{tag}_calf"
axis = "+Y"
origin = {{ feature = "point", xyz_mm = [{lx}, {ly}, 180] }}
limit = {{ lower_deg = -45, upper_deg = 45, effort = 80, velocity_deg_s = 180 }}

[[mass]]
parts = ["Pad_{tag}"]
mass_g = 500
source = "test"

[[site]]
name = "{tag}_foot"
parent = "{tag}_calf"
kind = "touch"
radius_mm = 18
origin = {{ feature = "bbox_center", part = "Pad_{tag}", bbox_face = "-z" }}
""")

    cfg_text = f"""[robot]
name = "quad_manip"
front = "+X"
up = "+Z"

[base]
link = "base_link"
footprint = true
ground = {{ height_mm = 0 }}

[mujoco]
base = "free"
response_hz = 12

[[link]]
name = "base_link"
parts = ["Torso"]
collision = "box"

[[mass]]
parts = ["Torso"]
mass_kg = 4.0
source = "test"

{"".join(leg_blocks)}

[[link]]
name = "wrist_link"
parts = ["WristBlock", "FingerL", "FingerR"]
collision = false

[[joint]]
name = "wrist_pitch_joint"
type = "revolute"
parent = "base_link"
child = "wrist_link"
axis = "+Y"
origin = {{ feature = "point", xyz_mm = [120, 0, 270] }}
limit = {{ lower_deg = -60, upper_deg = 60, effort = 60, velocity_deg_s = 180 }}

[[mass]]
parts = ["WristBlock"]
mass_g = 160
source = "test"
[[mass]]
parts = ["FingerL"]
mass_g = 20
source = "test"
[[mass]]
parts = ["FingerR"]
mass_g = 20
source = "test"

[[link]]
name = "payload_link"
parts = ["PayloadBlock"]
collision = false

[[joint]]
name = "payload_weld"
type = "fixed"
parent = "wrist_link"
child = "payload_link"

[[mass]]
parts = ["PayloadBlock"]
mass_kg = 1.3
source = "test"

[[site]]
name = "wrist_ft"
parent = "wrist_link"
kind = "force"
radius_mm = 8
origin = {{ feature = "point", xyz_mm = [120, 0, 270] }}
axes = {{ x = "front", z = "down" }}

[[site]]
name = "grasp_center"
parent = "wrist_link"
kind = "point"
radius_mm = 6
origin = {{ from = "centroid", of = {{ feature = "bbox_center", parts = ["FingerL", "FingerR"] }} }}
"""
    cfg_path = work / "quad_manip.toml"
    cfg_path.write_text(cfg_text, encoding="utf-8")
    return cfg_path


def test_full_build_report_and_structure_diffs(tmp_path):
    cfg_path = _write_quad_manip_workspace(tmp_path)
    rc = cli.main(["build", "--config", str(cfg_path)])
    assert rc == 0

    ur_doc = urdf.read_urdf(tmp_path / "quad_manip.urdf")
    mj_doc = mjcf.read_mjcf(tmp_path / "quad_manip.xml")
    assert mjcf.structure_diffs(mj_doc, ur_doc) == []

    rep = json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))
    assert rep["ok"] is True
    sites_by_name = {s["name"]: s for s in rep["sites"]}
    assert set(sites_by_name) == {"fl_foot", "fr_foot", "rl_foot", "rr_foot", "wrist_ft", "grasp_center"}
    assert sites_by_name["fl_foot"]["kind"] == "touch" and sites_by_name["fl_foot"]["radius_mm"] == 18.0
    assert sites_by_name["fl_foot"]["cad_xyz_mm"] == [110.0, 75.0, 0.0]
    assert sites_by_name["wrist_ft"]["kind"] == "force" and sites_by_name["wrist_ft"]["parent"] == "wrist_link"
    assert sites_by_name["grasp_center"]["kind"] == "point" and sites_by_name["grasp_center"]["cad_xyz_mm"] == [180.0, 0.0, 270.0]

    md = (tmp_path / "report.md").read_text(encoding="utf-8")
    sec5 = md[md.index("## 5. 传感器"):md.index("## 6. 网格")]
    assert "感应点与功能点位（[[site]]）：" in sec5
    for must in ("fl_foot（touch（触觉），挂在 fl_calf 上，半径 18 mm）",
                 "wrist_ft（force（六维力/力矩），挂在 wrist_link 上，半径 8 mm）",
                 "grasp_center（point（点位），挂在 wrist_link 上，半径 6 mm）"):
        assert must in sec5, must
    assert "None" not in md
    assert not re.search(r"\d\.\d{6,}", md)


def test_real_mujoco_touch_and_force_physics_sensordata(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    cfg_path = _write_quad_manip_workspace(tmp_path)
    assert cli.main(["build", "--config", str(cfg_path)]) == 0

    scene_path = tmp_path / "scene.xml"
    m = mujoco.MjModel.from_xml_path(str(scene_path))
    d = mujoco.MjData(m)

    # All 6 [[site]] names exist directly as mjOBJ_SITE without _site suffix!
    for sname in ("fl_foot", "fr_foot", "rl_foot", "rr_foot", "wrist_ft", "grasp_center"):
        sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, sname)
        assert sid >= 0, f"Missing direct MuJoCo site {sname}"

    # Verify grasp_center site world position at q=0 matches URDF FK to < 0.01 mm
    mujoco.mj_forward(m, d)
    ur_doc = urdf.read_urdf(tmp_path / "quad_manip.urdf")
    ur_grasp = urdf.urdf_fk(ur_doc, {})["grasp_center"].origin
    gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "grasp_center")
    mj_grasp = tuple(float(c) for c in d.site_xpos[gid])
    assert math.dist(ur_grasp, mj_grasp) * 1000.0 < 0.01

    # Step real MuJoCo physics for 3.0 s until robot settles in static equilibrium on the floor
    n_steps = int(round(3.0 / m.opt.timestep))
    for _ in range(n_steps):
        mujoco.mj_step(m, d)

    # Total mass = 4.0 (torso) + 4 * 0.5 (legs) + 0.2 (wrist+fingers) + 1.3 (payload) = 7.5 kg
    g = 9.81
    total_weight_n = 7.5 * g
    foot_forces = {leg: float(d.sensor(f"{leg}_foot_touch").data[0]) for leg in ("fl", "fr", "rl", "rr")}
    for leg, fn in foot_forces.items():
        assert fn > 5.0, f"{leg}_foot_touch read zero or too small: {foot_forces}"
    # Front legs carry slightly more than rear legs due to forward overhanging payload, sum == total weight m * g!
    assert foot_forces["fl"] + foot_forces["fr"] > foot_forces["rl"] + foot_forces["rr"]
    assert sum(foot_forces.values()) == pytest.approx(total_weight_n, rel=0.01)

    # Wrist force/torque sensor: wrist subtree mass = 0.2 + 1.3 = 1.5 kg -> ~ 14.715 N!
    # wrist_ft has axes { x = "front", z = "down" }, so upward reaction force (+Z world) projects onto -Z of wrist_ft!
    wrist_mass_kg = 0.2 + 1.3
    expected_force_n = wrist_mass_kg * g
    f_vec = tuple(float(c) for c in d.sensor("wrist_ft_force").data)
    t_vec = tuple(float(c) for c in d.sensor("wrist_ft_torque").data)
    f_norm = length(f_vec)
    t_norm = length(t_vec)

    assert f_norm > 0.0
    assert f_norm == pytest.approx(expected_force_n, rel=0.01)
    assert f_vec[2] < -0.95 * expected_force_n  # z = "down" in wrist_ft frame

    # Overhanging 1.3 kg payload is 0.10 m (+X) ahead of wrist_ft -> gravity torque ~ 1.3 * 9.81 * 0.10 = 1.2753 N*m!
    expected_torque_nm = 1.3 * g * 0.10
    assert t_norm == pytest.approx(expected_torque_nm, rel=0.03)
    print(f"REAL_MUJOCO_SENSORDATA foot_forces={foot_forces} sum={sum(foot_forces.values()):.4f}N "
          f"wrist_ft_force={f_vec} norm={f_norm:.4f}N wrist_ft_torque={t_vec} norm={t_norm:.4f}Nm")


BLENDER_SITE_CHECK = r"""
from pathlib import Path
import bpy
import numpy as np
from furdf.blender import compat, preview, render
from furdf.core import pipeline
from furdf.core.diag import Diagnostics

work = Path(ARGS[0])
tool = Path(ARGS[1])
ctx = pipeline.BuildContext(
    config_path=work / "quad_manip.toml",
    work_dir=work,
    cache_dir=work / "cache",
    build_dir=work / "cache" / "build",
    output_dir=work,
    tool_dir=tool,
    diags=Diagnostics(),
    in_blender=True,
)
preview.run(ctx)
assert not ctx.diags.has_errors, ctx.diags.format_text()

compat.reset_scene()
info = preview.ensure_scene(ctx)
site_guides = {}
for o in bpy.context.scene.objects:
    if o.get("furdf_kind") == "site_guide":
        co = np.empty(len(o.data.vertices) * 3, dtype=np.float32)
        o.data.vertices.foreach_get("co", co)
        rad = float(np.linalg.norm(co.reshape(-1, 3), axis=1).max())
        site_guides[o["furdf_name"]] = {
            "kind": o["furdf_dof"],
            "parent": o.parent["furdf_name"] if o.parent else None,
            "flags": [bool(o.hide_render), bool(o.hide_select), bool(o.show_in_front)],
            "radius_m": rad,
        }

gray = compat.new_material("neutral_gray_check", (0.45, 0.45, 0.47, 1.0))
for ob, _ in info.meshes:
    ob.data.materials.clear()
    ob.data.materials.append(gray)

rdir = work / "renders"
written = render.render_all(info, rdir, {"wrist_pitch_joint": 0.3}, has_cad_colors=False)
leaks = {}
for p in written:
    img = bpy.data.images.load(str(p))
    w, h = img.size
    px = np.empty(w * h * img.channels, dtype=np.float32)
    img.pixels.foreach_get(px)
    rgb = px.reshape(h, w, img.channels)[:, :, :3]
    vivid = (rgb.max(axis=2) - rgb.min(axis=2)) > 0.12
    leaks[p.name] = int(vivid.sum())

emit({
    "scan_meshes": sorted(name for _, name in info.meshes),
    "site_guides": site_guides,
    "leaks": leaks,
    "link_displays": {name: ob.empty_display_type for name, ob in info.links.items()},
})
"""


def test_blender_preview_site_markers_and_zero_render_clutter(tmp_path):
    from helpers.blender_run import BLENDER, REPO, run_in_blender
    if BLENDER is None:
        pytest.skip("Blender not installed")
    cfg_path = _write_quad_manip_workspace(tmp_path)
    assert cli.main(["build", "--config", str(cfg_path)]) == 0
    out = run_in_blender(BLENDER_SITE_CHECK, str(tmp_path), str(REPO / "Furdf"))
    assert all(d == "ARROWS" for d in out["link_displays"].values())
    assert out["scan_meshes"] == ["base_link", "fl_calf", "fr_calf", "payload_link", "rl_calf", "rr_calf", "wrist_link"]
    sg = out["site_guides"]
    assert set(sg) == {"fl_foot", "fr_foot", "rl_foot", "rr_foot", "wrist_ft", "grasp_center"}
    for sname, expected_kind, expected_r in (
        ("fl_foot", "touch", 0.018),
        ("wrist_ft", "force", 0.008),
        ("grasp_center", "point", 0.006),
    ):
        assert sg[sname]["kind"] == expected_kind
        assert sg[sname]["parent"] == sname
        assert sg[sname]["flags"] == [True, True, True]
        assert sg[sname]["radius_m"] == pytest.approx(expected_r, rel=1e-4)
    assert all(v == 0 for v in out["leaks"].values()), out["leaks"]


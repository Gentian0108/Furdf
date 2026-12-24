import ast
import dataclasses
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest
from fakes.scenes import extra, library as L
from furdf.core import mjcf
from furdf.core.diag import Diagnostics
from furdf.core.kinds.joint_types import Limit
from furdf.core.model import Inertial, MeshRef, Mimic, MotorUse
from furdf.core.urdf import read_urdf, urdf_text
from furdf.core.vec import Frame, mat4_identity
from helpers.build import cube_dae, model_of

REPO = Path(__file__).resolve().parents[2]
INERT = {"base_link": Inertial(1.0, (1.0, 2.0, 3.0), (200.0, 250.0, 300.0, 7.0, 11.0, 13.0)),
         "shoulder_link": Inertial(0.5, (0.0, 0.0, 10.0), (50.0, 60.0, 70.0, -3.0, 5.0, -2.0)),
         "slide_link": Inertial(0.2, (5.0, 0.0, 0.0), (20.0, 25.0, 30.0, 1.0, 2.0, 3.0)),
         "wheel_link": Inertial(0.3, (0.0, 0.0, 0.0), (40.0, 40.0, 60.0, 0.0, 0.0, 0.0)),
         "tool_link": Inertial(0.05, (0.0, 0.0, 0.0), (1.0, 1.0, 1.0, 0.0, 0.0, 0.0))}
REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("底盘:1",), True)


def mix(tmp_path, inertials=True, meshes=("base_link", "wheel_link")):
    tmp_path.mkdir(parents=True, exist_ok=True)
    b, text = extra._mj_mix()
    m, d = model_of(tmp_path, b.build(), text)
    assert m is not None, d.format_text()
    m.plan.inertials.clear()
    if inertials:
        m.plan.inertials.update(INERT)
    for n in meshes:
        m.plan.meshes[n] = [REF]
    return m


def mkd(p):
    p.mkdir(parents=True, exist_ok=True)
    return p


def parse(m, diags=None):
    return ET.fromstring(mjcf.mjcf_text(m, diags or Diagnostics()).encode("utf-8"))


def body(root, name):
    return next(e for e in root.iter("body") if e.get("name") == name)


def nums(s):
    return [float(v) for v in s.split()]


def docs(m, tmp_path):
    (tmp_path / "o").mkdir(exist_ok=True)
    (tmp_path / "o" / "r.urdf").write_text(urdf_text(m, tmp_path / "o"), encoding="utf-8")
    (tmp_path / "o" / "r.xml").write_text(mjcf.mjcf_text(m, Diagnostics()), encoding="utf-8")
    return mjcf.read_mjcf(tmp_path / "o" / "r.xml"), read_urdf(tmp_path / "o" / "r.urdf")


def test_round_trip_structure_matches_urdf(tmp_path):
    m = mix(tmp_path)
    mj, ur = docs(m, tmp_path)
    assert mjcf.structure_diffs(mj, ur, mjcf.min_mass_links(m)) == []
    assert {j.child for j in mj.joints} == {j.child for j in ur.joints}
    assert mj.links[0] == ur.links[0] == "base_link"


def test_option_line_follows_compiler_and_is_ignored_by_the_comparison(tmp_path):
    m = mix(tmp_path)
    lines = mjcf.mjcf_text(m, Diagnostics()).splitlines()
    i = next(k for k, ln in enumerate(lines) if ln.startswith("  <compiler "))
    assert lines[i + 1] == '  <option integrator="implicitfast" cone="elliptic" impratio="10"/>'
    mj, ur = docs(m, tmp_path)
    assert mjcf.structure_diffs(mj, ur, mjcf.min_mass_links(m)) == []


def test_only_links_without_inertial_get_massless_geoms(tmp_path):
    # include 是把内容贴进外层文件：compiler 上写 inertiafromgeom="false" 会让用户自己加的、没写惯量的物体也没有质量，编译报错
    m = mix(tmp_path, meshes=("base_link", "wheel_link", "tool_link"))
    del m.plan.inertials["tool_link"]                                               # 固定在 wheel 上、没有质量的 link
    root = ET.fromstring(mjcf.mjcf_text(m, Diagnostics(), pieces={"base_link": 1, "wheel_link": 1, "tool_link": 2}))
    assert "inertiafromgeom" not in root.find("compiler").attrib
    assert [g.get("mass") for g in body(root, "tool_link").findall("geom")] == ["0", "0", "0"]     # 显示网格和两块碰撞体
    assert {g.get("mass") for n in ("base_link", "wheel_link") for g in body(root, n).findall("geom")} == {None}
    assert body(root, "tool_link").find("inertial") is None


def test_fullinertia_order_round_trips(tmp_path):
    m = mix(tmp_path)
    e = body(parse(m), "base_link").find("inertial")
    assert e.get("fullinertia") == "0.0002 0.00025 0.0003 7e-06 1.3e-05 1.1e-05"      # ixx iyy izz ixy ixz iyz
    mj, ur = docs(m, tmp_path)
    assert mj.inertials["base_link"].inertia == ur.inertials["base_link"].inertia
    assert mj.inertials["shoulder_link"].inertia == ur.inertials["shoulder_link"].inertia
    assert mj.inertials["base_link"].xyz == ur.inertials["base_link"].xyz


def test_mimic_polycoef_units_match_urdf(tmp_path):
    m = mix(tmp_path)
    root = parse(m)
    poly = {e.get("joint1"): (e.get("joint2"), nums(e.get("polycoef"))) for e in root.findall("equality/joint")}
    assert poly["mimic_ss_joint"][0] == "slide_joint" and poly["mimic_ss_joint"][1] == pytest.approx([0.0015, -2, 0, 0, 0], abs=1e-12)      # 滑-滑
    assert poly["mimic_rs_joint"][1] == pytest.approx([math.radians(3), 0.5 * math.radians(1) / 0.001, 0, 0, 0], rel=1e-6)                 # 滑带转
    assert poly["mimic_sr_joint"][1] == pytest.approx([0.002, 4 / math.radians(1) * 0.001, 0, 0, 0], rel=1e-6)                             # 转带滑
    mj, ur = docs(m, tmp_path)
    for j in ur.joints:
        if j.mimic is not None:
            assert {k.name: k for k in mj.joints}[j.name].mimic == j.mimic


def test_continuous_has_no_range_and_velocity_actuator(tmp_path):
    root = parse(mix(tmp_path))
    j = root.find(".//body[@name='wheel_link']/joint")
    assert j.get("type") == "hinge" and j.get("range") is None and j.get("limited") == "false"
    act = root.find("actuator/velocity")
    assert act.get("joint") == "wheel_joint" and act.get("name") == "wheel_joint" and act.get("kv") and act.get("ctrlrange") is None


def test_fixed_joint_is_welded_body_with_same_frame(tmp_path):
    m = mix(tmp_path)
    root = parse(m)
    tool = body(root, "tool_link")
    assert tool.find("joint") is None and tool.find("freejoint") is None
    assert [b.get("name") for b in body(root, "slide_link").findall("body")] == ["tool_link"]
    mj, ur = docs(m, tmp_path)
    a, b = ({j.child: j for j in d.joints}["tool_link"] for d in (mj, ur))
    assert a.type == b.type == "fixed" and a.xyz == b.xyz and a.rpy == b.rpy


def test_frame_only_link_is_empty_body(tmp_path):
    root = parse(mix(tmp_path))
    b = body(root, "marker_link")
    assert b.get("pos") is not None and not [e for e in b if e.tag != "site"]


def test_footprint_root_gets_freejoint_auto(tmp_path):
    s, text, _ = L.wheeled()
    m, d = model_of(tmp_path, s, text, ground_lowest_mm=2.0)
    assert mjcf.base_kind(m)[0] == "free" and mjcf.base_kind(m)[1]
    root = parse(m)
    fp = body(root, "base_footprint")
    assert fp.find("freejoint") is not None and fp.find("freejoint").get("name") is None and fp[0].tag == "freejoint"
    assert len(root.findall("worldbody/body")) == 1


def test_no_footprint_is_fixed_auto(tmp_path):
    m = mix(tmp_path)
    assert mjcf.base_kind(m)[0] == "fixed"
    assert body(parse(m), "base_link").find("freejoint") is None


def test_base_override(tmp_path):
    m = mix(tmp_path)
    m.plan.mujoco["base"] = "free"
    assert mjcf.base_kind(m)[0] == "free" and body(parse(m), "base_link").find("freejoint") is not None
    s, text, _ = L.wheeled()
    w, _ = model_of(mkd(tmp_path / "w"), s, text, ground_lowest_mm=2.0)
    w.plan.mujoco["base"] = "fixed"
    assert mjcf.base_kind(w)[0] == "fixed" and body(parse(w), "base_footprint").find("freejoint") is None


def test_collision_false_sets_contype_zero(tmp_path):
    m = mix(tmp_path)
    g = body(parse(m), "base_link").find("geom")
    assert g.get("type") == "mesh" and g.get("mesh") == "base_link" and g.get("contype") is None
    m.plan.collision = False
    g = body(parse(m), "base_link").find("geom")
    assert g.get("contype") == "0" and g.get("conaffinity") == "0"
    assert parse(m).find("asset/mesh").get("file") == "base_link.stl"


def geoms(root, name):
    return body(root, name).findall("geom")


def pieces_text(m, pieces):
    return mjcf.mjcf_text(m, Diagnostics(), pieces=pieces)


def test_display_geom_group2_no_contact_and_pieces_group3(tmp_path):
    m = mix(tmp_path)
    root = ET.fromstring(pieces_text(m, {"base_link": 3, "wheel_link": 1}).encode("utf-8"))
    gs = geoms(root, "base_link")
    assert len(gs) == 4
    d = gs[0]
    assert (d.get("mesh"), d.get("contype"), d.get("conaffinity"), d.get("group")) == ("base_link", "0", "0", "2")
    for i, g in enumerate(gs[1:]):
        assert g.get("mesh") == f"base_link.c{i}" and g.get("group") == "3" and g.get("contype") is None
    assert len(geoms(root, "wheel_link")) == 2
    files = {e.get("name"): e.get("file") for e in root.iterfind("asset/mesh")}
    assert files["base_link.c2"] == "collision/base_link.c2.stl" and files["base_link"] == "base_link.stl"
    names = list(files)
    assert names == ["base_link", "wheel_link", "base_link.c0", "base_link.c1", "base_link.c2", "wheel_link.c0"]


def test_piece_geoms_share_display_pose_and_color(tmp_path):
    m = mix(tmp_path)
    root = ET.fromstring(pieces_text(m, {"base_link": 2}).encode("utf-8"))
    gs = geoms(root, "base_link")
    for g in gs[1:]:
        for a in ("pos", "euler", "rgba"):
            assert g.get(a) == gs[0].get(a) and g.get(a) is not None


def test_piece_names_never_clash_with_link_meshes():
    assert mjcf.piece_name("arm", 0) == "arm.c0" and mjcf.piece_file("arm", 0) == "collision/arm.c0.stl"
    assert mjcf.PIECE_DIR == "collision"
    links = ["arm", "arm_c0", "arm_0"]
    names = [n for k in links for n in [k] + [mjcf.piece_name(k, i) for i in range(3)]]
    files = [f"{k}.stl" for k in links] + [mjcf.piece_file(k, i) for k in links for i in range(3)]
    assert len(set(names)) == len(names) and len(set(files)) == len(files)


def test_pieces_none_is_04_output(tmp_path):
    m = mix(tmp_path)
    assert m.plan.collision
    text = mjcf.mjcf_text(m, Diagnostics())
    assert 'group=' not in text and 'contype' not in text and "collision/" not in text
    assert text == mjcf.mjcf_text(m, Diagnostics(), pieces=None)


def test_collision_false_output_is_04(tmp_path):
    m = mix(tmp_path)
    m.plan.collision = False
    assert mjcf.mjcf_text(m, Diagnostics()) == pieces_text(m, {"base_link": 3}) == pieces_text(m, {})


def test_empty_pieces_dict_still_marks_display_geom(tmp_path):
    m = mix(tmp_path)
    g = geoms(ET.fromstring(pieces_text(m, {}).encode("utf-8")), "base_link")
    assert len(g) == 1 and g[0].get("group") == "2" and g[0].get("contype") == "0"


def test_read_mjcf_ignores_collision_group(tmp_path):
    m = mix(tmp_path)
    (tmp_path / "o").mkdir(exist_ok=True)
    (tmp_path / "o" / "r.urdf").write_text(urdf_text(m, tmp_path / "o"), encoding="utf-8")
    (tmp_path / "o" / "r.xml").write_text(pieces_text(m, {"base_link": 3, "wheel_link": 2}), encoding="utf-8")
    mj, ur = mjcf.read_mjcf(tmp_path / "o" / "r.xml"), read_urdf(tmp_path / "o" / "r.urdf")
    assert len(mj.visuals) == 2 and not any("collision" in v.filename for v in mj.visuals)
    assert mjcf.structure_diffs(mj, ur, mjcf.min_mass_links(m)) == []


def rod(tmp_path):
    m = mix(tmp_path, inertials=False)
    m.plan.inertials["shoulder_link"] = Inertial(2.0, (150.0, 0.0, 0.0), (100.0, 15000.0, 15000.0, 0.0, 0.0, 0.0))
    return m


DEG = math.radians(1)


def row_of(m, joint):
    return next(r for r in mjcf.actuator_table(m, Diagnostics()) if r["joint"] == joint)


def test_kp_holds_rod_against_gravity_and_slide_weight(tmp_path):
    m = rod(tmp_path)
    assert next(j for j in m.joints if j.name == "shoulder_joint").axis == (0.0, 0.0, 1.0)
    # 杆：I = 0.015 + 2·0.15² = 0.06 kg·m²；G = 2·9.81·0.15 N·m。5 Hz 时 I·ω² ≈ 59，撑住要 G/1° ≈ 169
    assert mjcf.joint_load(m, "shoulder_joint") == pytest.approx((0.06, 2.0 * 9.81 * 0.15), rel=1e-9)
    row = row_of(m, "shoulder_joint")
    kp = 2.0 * 9.81 * 0.15 / DEG
    assert row["kind"] == "position" and row["source"] == "gravity"
    assert row["kp"] == pytest.approx(kp, rel=1e-9) and row["kv"] == pytest.approx(2 * math.sqrt(kp * 0.06), rel=1e-9)
    assert mjcf.joint_load(m, "slide_joint") == (0.0, 0.0)       # 子树没质量
    m.plan.inertials["slide_link"] = Inertial(0.2, (0, 0, 0), (1, 1, 1, 0, 0, 0))
    assert mjcf.joint_load(m, "slide_joint") == pytest.approx((0.2, 0.2 * 9.81))      # 滑动：质量和重量
    m.plan.mujoco["response_hz"] = 10.0                          # 0.2·ω² ≈ 790 < 1962 N/m（1 mm）
    row = row_of(m, "slide_joint")
    assert row["source"] == "gravity" and row["kp"] == pytest.approx(0.2 * 9.81 / 0.001, rel=1e-9)
    assert row["kv"] == pytest.approx(2 * math.sqrt(row["kp"] * 0.2), rel=1e-9)


def test_high_response_hz_lets_inertia_win(tmp_path):
    m = rod(tmp_path)
    m.plan.inertials["slide_link"] = Inertial(0.2, (0, 0, 0), (1, 1, 1, 0, 0, 0))
    m.plan.mujoco["response_hz"] = 20.0
    w = 2 * math.pi * 20.0
    for joint in ("shoulder_joint", "slide_joint"):
        inertia = mjcf.joint_load(m, joint)[0]
        row = row_of(m, joint)
        assert row["source"] == "inertia" and row["kp"] == pytest.approx(inertia * w * w, rel=1e-9)
        assert row["kv"] == pytest.approx(2 * inertia * w, rel=1e-9)


def linked(m, *specs):
    """换掉场景的关节树。specs：(关节名, 类型, 父, 子, 原点 mm, 限位)；轴：转动 +Z，滑动 +X。"""
    base = next(j for j in m.joints if j.name == "shoulder_joint")
    m.joints[:] = [dataclasses.replace(base, name=n, type=t, parent=p, child=c, mimic=None, zero_offset=0.0,
                                       origin=Frame.identity().translated(o), limit=lim,
                                       axis=None if t == "fixed" else (1.0, 0.0, 0.0) if t == "prismatic" else (0.0, 0.0, 1.0))
                   for n, t, p, c, o, lim in specs]
    names = {"base_link"} | {j.child for j in m.joints}
    m.links[:] = [k for k in m.links if k.name in names]
    return m


TURN = Limit(-3.0, 3.0, 10.0, 1.0, False)


def chain(tmp_path):
    """肩 → 肘（300 mm 外，前臂在读数 0 时折回来）→ 腕（从肘往回 400 mm）。"""
    m = linked(mix(tmp_path, inertials=False),
               ("shoulder_joint", "revolute", "base_link", "shoulder_link", (0.0, 0.0, 0.0), TURN),
               ("elbow", "revolute", "shoulder_link", "wheel_link", (300.0, 0.0, 50.0), TURN),
               ("wrist", "revolute", "wheel_link", "slide_link", (-400.0, 0.0, 0.0), TURN))
    m.plan.inertials["shoulder_link"] = Inertial(1.0, (100.0, 0.0, 0.0), (10.0, 20.0, 30.0, 0.0, 0.0, 0.0))
    m.plan.inertials["wheel_link"] = Inertial(0.5, (-200.0, 0.0, 0.0), (40.0, 50.0, 60.0, 0.0, 0.0, 0.0))
    m.plan.inertials["slide_link"] = Inertial(0.2, (0.0, 60.0, 80.0), (20.0, 25.0, 30.0, 0.0, 0.0, 0.0))
    return m


def test_two_and_three_link_chain_takes_the_stretched_pose(tmp_path):
    m = chain(tmp_path)
    # 肩：上臂刚性（垂直距离 100，uᵀTu = 30）。肘原点离轴 300（z 偏移不算），前臂最远 300+200 = 500，惯量取迹的一半 75；
    #     腕原点最远 300+400 = 700，手最远 700+100 = 800，迹的一半 37.5
    i1 = (30 + 1.0 * 100 ** 2) + (75 + 0.5 * 500 ** 2) + (37.5 + 0.2 * 800 ** 2)
    g1 = 9.81 * (1.0 * 0.1 + 0.5 * 0.5 + 0.2 * 0.8)
    assert mjcf.joint_load(m, "shoulder_joint") == pytest.approx((i1 * 1e-6, g1), rel=1e-9)
    # 肘：前臂刚性（200，izz = 60）；腕原点离肘轴 400（精确），手最远 500
    i2 = (60 + 0.5 * 200 ** 2) + (37.5 + 0.2 * 500 ** 2)
    g2 = 9.81 * (0.5 * 0.2 + 0.2 * 0.5)
    assert mjcf.joint_load(m, "elbow") == pytest.approx((i2 * 1e-6, g2), rel=1e-9)
    m.plan.mujoco["overrides"] = {"shoulder_joint": {"kp": 12.0}}       # 写了 kp：阻尼也按最不利惯量配
    row = row_of(m, "shoulder_joint")
    assert row["source"] == "config" and row["kv"] == pytest.approx(2 * math.sqrt(12.0 * i1 * 1e-6), rel=1e-9)


def test_slide_inside_the_chain_counts_its_travel(tmp_path):
    m = linked(mix(tmp_path, inertials=False),
               ("shoulder_joint", "revolute", "base_link", "shoulder_link", (0.0, 0.0, 0.0), TURN),
               ("slide_joint", "prismatic", "shoulder_link", "slide_link", (300.0, 0.0, 0.0), Limit(-40.0, 25.0, 10.0, 1.0, False)))
    m.plan.inertials["shoulder_link"] = Inertial(1.0, (100.0, 0.0, 0.0), (10.0, 20.0, 30.0, 0.0, 0.0, 0.0))
    m.plan.inertials["slide_link"] = Inertial(0.2, (0.0, 120.0, 160.0), (20.0, 25.0, 30.0, 0.0, 0.0, 0.0))
    # 滑块原点最远 300 + 40（两头里大的行程），质心再加 200 → 540
    i = (30 + 1.0 * 100 ** 2) + (37.5 + 0.2 * 540 ** 2)
    assert mjcf.joint_load(m, "shoulder_joint") == pytest.approx((i * 1e-6, 9.81 * (0.1 + 0.2 * 0.54)), rel=1e-9)


def mimicked(m, follower, mult, com, inertia):
    """把场景里的一个从动关节挪到底座上（不在主动关节的子树里），给它的 link 质量。"""
    k = next(i for i, j in enumerate(m.joints) if j.name == follower)
    j = m.joints[k]
    m.joints[k] = dataclasses.replace(j, parent="base_link", origin=Frame.identity(), mimic=dataclasses.replace(j.mimic, multiplier=mult),
                                      axis=(0.0, 0.0, 1.0) if j.type == "revolute" else j.axis)
    m.plan.inertials[j.child] = Inertial(0.1, com, inertia)


def test_mimic_follower_adds_to_the_master(tmp_path):
    m = rod(tmp_path)                                            # 转动主动 + 滑动从动：mimic_sr 跟 shoulder_joint
    mimicked(m, "mimic_sr_joint", -4.0, (0.0, 0.0, 0.0), (1.0, 1.0, 1.0, 0.0, 0.0, 0.0))
    k = 4.0 / math.radians(1) * 0.001                            # 主动转 1 rad，从动走 k 米
    want = (0.06 + k * k * 0.1, 2.0 * 9.81 * 0.15 + k * 0.1 * 9.81)
    assert mjcf.joint_load(m, "shoulder_joint") == pytest.approx(want, rel=1e-9)
    assert nums(next(e for e in parse(m).iter("joint") if e.get("joint1") == "mimic_sr_joint").get("polycoef"))[1] == pytest.approx(-k, rel=1e-6)
    m.plan.inertials["slide_link"] = Inertial(0.2, (0, 0, 0), (1, 1, 1, 0, 0, 0))     # 滑动主动 + 转动从动：mimic_rs 跟 slide_joint
    mimicked(m, "mimic_rs_joint", 0.5, (30.0, 40.0, 0.0), (0.0, 0.0, 100.0, 0.0, 0.0, 0.0))
    k = 0.5 * math.radians(1) / 0.001                            # 主动走 1 m，从动转 k rad
    i_f, g_f = (100 + 0.1 * 50 ** 2) * 1e-6, 0.1 * 9.81 * 0.05
    assert mjcf.joint_load(m, "slide_joint") == pytest.approx((0.2 + k * k * i_f, 0.2 * 9.81 + k * g_f), rel=1e-9)


def follow(m, name, master, mult):
    k = next(i for i, j in enumerate(m.joints) if j.name == name)
    m.joints[k] = dataclasses.replace(m.joints[k], mimic=Mimic(master, mult, 0.0))


def test_coupled_chain_inertia_covers_the_cross_terms(tmp_path):
    m = chain(tmp_path)                                          # 肘跟肩、腕跟肘（连着跟：腕相对肩的倍数是 -2）
    follow(m, "elbow", "shoulder_joint", 1.0)
    follow(m, "wrist", "elbow", -2.0)
    i1 = (30 + 1.0 * 100 ** 2) + (75 + 0.5 * 500 ** 2) + (37.5 + 0.2 * 800 ** 2)
    i2 = (60 + 0.5 * 200 ** 2) + (37.5 + 0.2 * 500 ** 2)
    i3 = 30 + 0.2 * 60 ** 2
    g = 9.81 * ((1.0 * 0.1 + 0.5 * 0.5 + 0.2 * 0.8) + (0.5 * 0.2 + 0.2 * 0.5) + 2 * 0.2 * 0.06)
    # 三个关节一串：惯量矩阵有交叉项，上界是 (Σ|k|·√I)²，不是 Σk²·I
    want = (math.sqrt(i1) + math.sqrt(i2) + 2 * math.sqrt(i3)) ** 2 * 1e-6
    assert mjcf.joint_load(m, "shoulder_joint") == pytest.approx((want, g), rel=1e-9)


def test_balanced_welded_parts_need_no_holding_torque(tmp_path):
    m = linked(mix(tmp_path, inertials=False),
               ("shoulder_joint", "revolute", "base_link", "shoulder_link", (0.0, 0.0, 0.0), TURN),
               ("weld", "fixed", "shoulder_link", "wheel_link", (0.0, 0.0, 0.0), None))
    m.plan.inertials["shoulder_link"] = Inertial(1.0, (0.0, 150.0, 0.0), (1.0, 1.0, 1.0, 0.0, 0.0, 0.0))
    m.plan.inertials["wheel_link"] = Inertial(1.0, (0.0, -150.0, 0.0), (1.0, 1.0, 1.0, 0.0, 0.0, 0.0))
    inertia, gravity = mjcf.joint_load(m, "shoulder_joint")      # 合起来的质心在轴上
    assert inertia == pytest.approx(2 * (1 + 150 ** 2) * 1e-6, rel=1e-9) and gravity == pytest.approx(0.0, abs=1e-12)
    assert row_of(m, "shoulder_joint")["source"] == "inertia"


def test_floored_row_keeps_floor_source_when_gravity_sets_kp(tmp_path):
    m = mix(tmp_path, inertials=False)
    m.plan.inertials["shoulder_link"] = Inertial(0.0005, (10.0, 10.0, 0.0), (0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    row = row_of(m, "shoulder_joint")
    assert row["kp"] > mjcf.MIN_INERTIA * (2 * math.pi * 5.0) ** 2 and row["source"] == "floor"


def test_velocity_actuator_ignores_gravity(tmp_path):
    m = rod(tmp_path)
    k = next(i for i, j in enumerate(m.joints) if j.name == "shoulder_joint")
    m.joints[k] = dataclasses.replace(m.joints[k], type="continuous", limit=None)
    row = row_of(m, "shoulder_joint")
    assert row["source"] == "inertia" and row["kp"] is None and row["kv"] == pytest.approx(0.06 * 2 * math.pi * 5.0, rel=1e-9)


def siblings(tmp_path, master_kg, follower_kg, mult=2.0):
    """两个并排挂在底座上的关节，第二个跟第一个（惯量只看 izz，质心在轴上）。"""
    m = linked(mix(tmp_path, inertials=False),
               ("shoulder_joint", "revolute", "base_link", "shoulder_link", (0.0, 0.0, 0.0), TURN),
               ("other", "revolute", "base_link", "wheel_link", (0.0, 100.0, 0.0), TURN))
    follow(m, "other", "shoulder_joint", mult)
    m.plan.inertials["shoulder_link"] = Inertial(master_kg, (0.0, 0.0, 0.0), (1.0, 1.0, 1000.0 * master_kg, 0.0, 0.0, 0.0))
    m.plan.inertials["wheel_link"] = Inertial(follower_kg, (0.0, 0.0, 0.0), (1.0, 1.0, 1000.0 * follower_kg, 0.0, 0.0, 0.0))
    return m


def master_joint(m):
    return next(e for e in parse(m).iter("joint") if e.get("name") == "shoulder_joint" and e.get("type"))


def test_light_master_with_heavy_follower_gets_armature(tmp_path):
    m = siblings(tmp_path / "heavy", 0.05, 0.3)                  # 主 5e-5，从 4·3e-4，合 1.25e-3
    total, own = 1.25e-3, 5e-5
    assert float(master_joint(m).get("armature")) == pytest.approx(total - own, rel=1e-5)      # 从动部分有多重就补多重
    row = row_of(m, "shoulder_joint")
    assert row["armature"] == pytest.approx({"shoulder_joint": total - own})
    assert row["kv"] == pytest.approx(2 * math.sqrt(row["kp"] * (total + total - own)))        # 补的也要靠执行器带
    m.plan.mujoco["actuators"] = "none"
    assert master_joint(m).get("armature") is None               # 没有执行器就不用补
    m = siblings(tmp_path / "jaws", 0.3, 0.3, mult=-1.0)         # 对称夹爪：补一根手指的
    assert float(master_joint(m).get("armature")) == pytest.approx(mjcf._own_load(m, "shoulder_joint")[0], rel=1e-5)
    assert "armature" not in row_of(rod(tmp_path / "rod"), "shoulder_joint") and 'armature' not in mjcf.mjcf_text(rod(tmp_path / "rod2"), Diagnostics())      # 没有从动就不补


def test_forcerange_only_when_effort_not_placeholder(tmp_path):
    m = mix(tmp_path)
    rows = {r["joint"]: r for r in mjcf.actuator_table(m, Diagnostics())}
    assert rows["shoulder_joint"]["forcerange"] == [-10.0, 10.0] and rows["slide_joint"]["forcerange"] is None
    root = parse(m)
    act = {e.get("joint"): e for e in root.findall("actuator/position")}
    assert act["shoulder_joint"].get("forcerange") is not None and act["slide_joint"].get("forcerange") is None
    assert nums(act["shoulder_joint"].get("ctrlrange")) == pytest.approx([-math.pi / 2, math.pi / 2], abs=1e-7)


def test_override_kp_wins_and_source_is_config(tmp_path):
    m = rod(tmp_path)
    m.plan.mujoco["overrides"] = {"shoulder_joint": {"kp": 12.0}, "wheel_joint": {"kv": 0.5}}
    rows = {r["joint"]: r for r in mjcf.actuator_table(m, Diagnostics())}
    assert rows["shoulder_joint"]["kp"] == 12.0 and rows["shoulder_joint"]["source"] == "config"
    assert rows["shoulder_joint"]["kv"] == pytest.approx(2 * math.sqrt(12.0 * 0.06), rel=1e-9)
    assert rows["wheel_joint"]["kv"] == 0.5 and rows["wheel_joint"]["source"] == "config" and rows["wheel_joint"]["kind"] == "velocity"


def test_mimic_follower_has_no_actuator(tmp_path):
    m = mix(tmp_path)
    assert [r["joint"] for r in mjcf.actuator_table(m, Diagnostics())] == ["shoulder_joint", "slide_joint", "wheel_joint"]
    m.plan.mujoco["actuators"] = "none"
    assert mjcf.actuator_table(m, Diagnostics()) == [] and parse(m).find("actuator") is None


def test_continuous_wheel_table_row_has_no_ranges(tmp_path):
    row = next(r for r in mjcf.actuator_table(mix(tmp_path), Diagnostics()) if r["joint"] == "wheel_joint")
    assert row["ctrlrange"] is None and row["forcerange"] is None


def test_min_mass_rule(tmp_path):
    m = mix(tmp_path)
    assert mjcf.min_mass_links(m) == ["mimic_ss_link", "mimic_rs_link", "mimic_sr_link"]
    del m.plan.inertials["shoulder_link"]
    assert "shoulder_link" in mjcf.min_mass_links(m)                 # 两个关节之间的无质量 link
    assert "tool_link" not in mjcf.min_mass_links(m)                 # 焊在有质量的 slide_link 下面
    none = mix(tmp_path / "n", inertials=False)
    assert "base_link" not in mjcf.min_mass_links(none) and "marker_link" not in mjcf.min_mass_links(none)   # 固定底座焊在世界上
    s, text, _ = L.wheeled()
    w, _ = model_of(mkd(tmp_path / "w"), s, text, ground_lowest_mm=2.0)
    w.plan.inertials.clear()
    assert "base_footprint" in mjcf.min_mass_links(w)                # 整个焊接组都没质量
    w.plan.inertials["base_link"] = Inertial(5.0, (0, 0, 0), (1, 1, 1, 0, 0, 0))
    assert "base_footprint" not in mjcf.min_mass_links(w) and "base_link" not in mjcf.min_mass_links(w)
    assert "wheel_1" in mjcf.min_mass_links(w)


def test_min_mass_link_written_w902_and_skipped_in_diffs(tmp_path):
    m = mix(tmp_path)
    d = Diagnostics()
    root = parse(m, d)
    e = body(root, "mimic_ss_link").find("inertial")
    assert e.get("mass") == "0.001" and e.get("diaginertia") == "1e-9 1e-9 1e-9"
    assert d.codes().count("W902") == 3
    mj, ur = docs(m, tmp_path)
    assert mjcf.structure_diffs(mj, ur, mjcf.min_mass_links(m)) == []
    assert mjcf.structure_diffs(mj, ur) != []


def test_tiny_inertia_uses_floor_w904(tmp_path):
    m = mix(tmp_path, inertials=False)
    m.plan.inertials["shoulder_link"] = Inertial(0.5, (0, 0, 0), (1e-5, 1e-5, 1e-5, 0, 0, 0))
    d = Diagnostics()
    row = next(r for r in mjcf.actuator_table(m, d) if r["joint"] == "shoulder_joint")
    w = 2 * math.pi * 5.0
    assert row["source"] == "floor" and row["kp"] == pytest.approx(1e-6 * w * w, rel=1e-9)
    assert "W904" in d.codes()


def test_missing_color_uses_gray_same_as_dae(tmp_path):
    src = (REPO / "Furdf" / "furdf" / "blender" / "link_meshes.py").read_text(encoding="utf-8")
    gray = next(ast.literal_eval(n.value) for n in ast.parse(src).body if isinstance(n, ast.Assign) and n.targets[0].id == "_GRAY")
    assert tuple(gray) == mjcf.GRAY
    m = mix(tmp_path)
    next(k for k in m.links if k.name == "base_link").color = None
    assert body(parse(m), "base_link").find("geom").get("rgba") == "0.7 0.7 0.7 1"
    next(k for k in m.links if k.name == "wheel_link").color = (0.1, 0.2, 0.3, 1.0)
    assert body(parse(m), "wheel_link").find("geom").get("rgba") == "0.1 0.2 0.3 1"


def test_all_fixed_robot_has_no_actuators(tmp_path):
    m = mix(tmp_path)
    for j in m.joints:
        j.type, j.axis, j.limit, j.mimic = "fixed", None, None, None
    assert mjcf.actuator_table(m, Diagnostics()) == []
    t = mjcf.mjcf_text(m, Diagnostics())
    assert "<actuator" not in t and "<equality" not in t and "<joint " not in t
    ET.fromstring(t.encode("utf-8"))


BOXES = {"base_link": [-0.05, -0.05, 0.0, 0.05, 0.05, 0.02], "wheel_link": [0.9, 0.9, 0.9, 2.0, 2.0, 2.0]}


def test_scene_header_include_statistic_and_floor(tmp_path):
    m = mix(tmp_path)
    t = mjcf.scene_text(m, 0.015, BOXES)
    first = t.splitlines()[0]
    assert first.startswith("<!--") and "每次构建都会重写" in first and "include `mj_mix.xml`" in first
    root = ET.fromstring(t.encode("utf-8"))
    assert root.find("include").get("file") == "mj_mix.xml"
    st = root.find("statistic")
    assert nums(st.get("center")) == pytest.approx([0.975, 0.975, 1.0], abs=1e-6)
    assert float(st.get("extent")) == pytest.approx(math.sqrt(2 * 2.05 ** 2 + 2.0 ** 2) / 2, abs=1e-5)
    fl = root.find("worldbody/geom")
    assert fl.get("type") == "plane" and nums(fl.get("size")) == [0, 0, 0.05] and nums(fl.get("pos")) == pytest.approx([0, 0, 0.015])
    assert root.find("worldbody/light") is not None


def test_floor_height_sources(tmp_path):
    s, text, _ = L.wheeled()
    w, _ = model_of(mkd(tmp_path / "w"), s, text, ground_lowest_mm=2.0)
    z, src = mjcf.floor_height_m(w, BOXES)
    assert z == 0.0 and "footprint" in src
    m = mix(tmp_path)
    m.ground_height_mm = 15.0
    z, src = mjcf.floor_height_m(m, BOXES)
    assert z == pytest.approx(0.015) and "地面" in src
    m.ground_height_mm = None
    z, src = mjcf.floor_height_m(m, BOXES)
    assert z == 0.0 and "网格最低点" in src
    z, _ = mjcf.floor_height_m(m, {"a": [0, 0, -0.3, 1, 1, 1]})
    assert z == pytest.approx(-0.3)


def test_camera_orientation_matches_optical_frame(tmp_path):
    root = parse(mix(tmp_path))
    cam = body(root, "camera_link").find("camera")
    assert cam.get("name") == "camera_link_cam" and body(root, "camera_link").find("site").get("name") == "camera_link_site"
    f = Frame.from_xyz_rpy((0, 0, 0), tuple(nums(cam.get("euler"))))
    assert f.z == pytest.approx((0, 0, -1), abs=1e-7) and f.y == pytest.approx((0, -1, 0), abs=1e-7)    # 看向 +Z（朝前），画面上方 = −Y（光学系里 Y 朝下）
    assert not [e for e in root.iter("camera") if e.get("name") != "camera_link_cam"]


def test_prismatic_ctrlrange_in_meters(tmp_path):
    root = parse(mix(tmp_path))
    act = next(e for e in root.findall("actuator/position") if e.get("joint") == "slide_joint")
    assert nums(act.get("ctrlrange")) == [0.0, 0.04]
    assert nums(body(root, "slide_link").find("joint").get("range")) == [0.0, 0.04]
    assert body(root, "slide_link").find("joint").get("type") == "slide"


def test_structure_diffs_reports_each_kind(tmp_path):
    m = mix(tmp_path)
    mj, ur = docs(m, tmp_path)
    assert mjcf.structure_diffs(mj, ur, mjcf.min_mass_links(m)) == []
    skip = mjcf.min_mass_links(m)
    j = {x.name: x for x in mj.joints}
    j["wheel_joint"].name = "wheel_x"
    assert any("关节名" in d and "wheel" in d for d in mjcf.structure_diffs(mj, ur, skip))
    j["wheel_joint"].name = "wheel_joint"
    j["shoulder_joint"].axis = (0.0, 1.0, 0.0)
    assert any("shoulder_joint" in d and "轴" in d for d in mjcf.structure_diffs(mj, ur, skip))
    j["shoulder_joint"].axis = (0.0, 0.0, 1.0)
    j["slide_joint"].limit["upper"] += 0.001
    assert any("slide_joint" in d and "上限" in d for d in mjcf.structure_diffs(mj, ur, skip))
    j["slide_joint"].limit["upper"] -= 0.001
    mj.inertials["base_link"].mass = 2.0
    assert any("base_link" in d and "质量" in d for d in mjcf.structure_diffs(mj, ur, skip))
    mj.inertials["base_link"].mass = 1.0
    i = mj.inertials["base_link"].inertia
    mj.inertials["base_link"].inertia = (i[0], i[1], i[2], i[3], i[5], i[4])      # 积项换位
    assert any("base_link" in d and "惯量" in d for d in mjcf.structure_diffs(mj, ur, skip))
    mj.inertials["base_link"].inertia = i
    j["mimic_ss_joint"].mimic["multiplier"] = 3.0
    assert any("mimic_ss_joint" in d and "mimic" in d for d in mjcf.structure_diffs(mj, ur, skip))
    j["mimic_ss_joint"].mimic["multiplier"] = -2.0
    mj.links.append("extra_link")
    assert any("extra_link" in d for d in mjcf.structure_diffs(mj, ur, skip))


def test_frame_only_link_gets_site_but_footprint_does_not(tmp_path):
    root = parse(mix(tmp_path))
    assert body(root, "marker_link").find("site").get("name") == "marker_link_site" and body(root, "marker_link").find("camera") is None
    assert body(root, "base_link").find("site") is None and body(root, "wheel_link").find("site") is None
    s, text, _ = L.wheeled()
    w, _ = model_of(mkd(tmp_path / "w"), s, text, ground_lowest_mm=2.0)
    assert body(parse(w), "base_footprint").find("site") is None


def test_is_camera_skips_imu_mounts_and_moving_joints_but_keeps_custom_camera(tmp_path):
    from furdf.core.model import LinkModel
    m = mix(tmp_path)
    base_joint = next(j for j in m.joints if j.type == "fixed")
    rev_joint = next(j for j in m.joints if j.type == "revolute")
    specs = [
        ("camera_imu_link", True, None, base_joint, True, False),
        ("camera_imu1_link", True, None, base_joint, True, False),
        ("camera_mount_link", False, None, base_joint, False, False),
        ("camera_mount1_link", False, None, base_joint, False, False),
        ("camera_bracket_link", False, None, base_joint, False, False),
        ("camera_pitch_link", False, None, rev_joint, False, False),
        ("front_camera_link", False, None, base_joint, True, True),
        ("vision_link", False, "usb_camera", base_joint, True, True),
        ("imu_camera_link", False, "usb_camera", base_joint, True, True),
    ]
    for name, frame_only, sensor_type, proto_joint, _, _ in specs:
        m.links.append(LinkModel(name, Frame.identity(), None, frame_only, sensor_type))
        m.joints.append(dataclasses.replace(proto_joint, name=f"{name}_joint", parent="base_link", child=name, mimic=None))
    m.plan.meshes["front_camera_link"] = [REF]
    m.plan.meshes["camera_mount_link"] = [REF]
    m.plan.meshes["camera_mount1_link"] = [REF]
    m.plan.meshes["camera_bracket_link"] = [REF]
    m.plan.meshes["camera_pitch_link"] = [REF]
    root = parse(m)
    for name, _, _, _, want_site, want_cam in specs:
        b = body(root, name)
        assert (b.find("site") is not None) is want_site, name
        assert (b.find("camera") is not None) is want_cam, name


def test_joint_load_rotated_axis_welded_and_moving_descendants(tmp_path):
    m = mix(tmp_path)
    j = {x.name: x for x in m.joints}
    j["shoulder_joint"].axis = (0.6, 0.8, 0.0)                                   # 不沿坐标轴
    j["slide_joint"].zero_offset = 30.0                                          # CAD 里滑块画在读数 30 mm 的位置（结果和它无关）
    j["slide_joint"].origin = j["slide_joint"].origin.translated((-30.0, 0.0, 0.0))     # 读数 0 时的位置
    # 手算：轴过肩原点，方向 u = (0.6, 0.8, 0)，长度 mm
    #   肩（刚性）：m=0.5，质心 (0,0,10)，uᵀTu = 0.36·50 + 0.64·60 + 2·0.6·0.8·(-3) = 53.52，垂直距离² = 100
    #   滑动关节之后：滑块原点 (30,0,50)，d·u = 18，垂直² = 3400 − 324 = 3076，再加行程 40
    #     滑块：质心离它原点 5，惯量取迹的一半 37.5；工具焊在滑块上、和原点重合，迹的一半 1.5
    reach = math.sqrt(3076) + 40
    inertia = (53.52 + 0.5 * 100) + (37.5 + 0.2 * (reach + 5) ** 2) + (1.5 + 0.05 * reach ** 2)
    gravity = 9.81 * (0.5 * 10 + 0.2 * (reach + 5) + 0.05 * reach) * 1e-3
    assert mjcf.joint_load(m, "shoulder_joint") == pytest.approx((inertia * 1e-6, gravity), rel=1e-9)
    assert mjcf.joint_load(m, "slide_joint") == pytest.approx((0.25, 0.25 * 9.81))      # 滑动：子树质量（滑块 + 焊着的工具）
    j["slide_joint"].type = "fixed"                                              # 整个子树刚性：距离和惯量都是精确的（焊在读数 0 的位置）
    #   滑块质心 (35,0,50)：uᵀTu = 24.16，垂直² = 3725 − 441 = 3284；工具 (30,0,50)：uᵀTu = 1，垂直² = 3076
    inertia = 53.52 + 50 + 24.16 + 0.2 * 3284 + 1 + 0.05 * 3076
    #   重力按合起来的质量矩算：Σm·质心 = (8.5, 0, 17.5)，u·它 = 5.1
    gravity = 9.81 * math.sqrt(8.5 ** 2 + 17.5 ** 2 - 5.1 ** 2) * 1e-3
    assert mjcf.joint_load(m, "shoulder_joint") == pytest.approx((inertia * 1e-6, gravity), rel=1e-9)


def test_effort_without_velocity_still_gives_forcerange(tmp_path):
    m = mix(tmp_path)
    next(j for j in m.joints if j.name == "slide_joint").limit = Limit(0.0, 40.0, 7.0, 1000.0, True)
    row = next(r for r in mjcf.actuator_table(m, Diagnostics()) if r["joint"] == "slide_joint")
    assert row["forcerange"] == [-7.0, 7.0]


def test_w904_only_when_floor_feeds_a_used_gain(tmp_path):
    m = mix(tmp_path, inertials=False)
    d = Diagnostics()
    mjcf.actuator_table(m, d)
    assert [i.where for i in d.items if i.code == "W904"].count("joint[wheel_joint]") == 1
    m.plan.mujoco["overrides"] = {"wheel_joint": {"kv": 0.5}}
    d = Diagnostics()
    mjcf.actuator_table(m, d)
    assert "joint[wheel_joint]" not in [i.where for i in d.items if i.code == "W904"]


def test_link_boxes_follow_fk_and_visual_origin(tmp_path):
    m = mix(tmp_path, meshes=("shoulder_link", "mimic_rs_link", "slide_link"))
    j = {x.name: x for x in m.joints}
    theta = math.radians(25)
    for name in ("shoulder_joint", "mimic_rs_joint"):     # 读数 theta 时才是 CAD 里的样子：关节原点先反转 theta，zero_offset 再转回来；mimic 从动关节也一样
        x = j[name]
        x.origin = x.origin.rotated(x.origin.direction(x.axis or (0.0, 0.0, 1.0)), -theta)
        x.zero_offset = theta
    centers = {"shoulder_link": (10.0, 20.0, 90.0), "mimic_rs_link": (60.0, 50.0, 70.0), "slide_link": (80.0, 5.0, 70.0)}
    for n, c in centers.items():
        cube_dae(tmp_path / "meshes" / f"{n}.dae", center=c, size=10.0)
    boxes = mjcf.link_boxes(m, tmp_path)
    assert set(boxes) == set(centers)
    root = next(k for k in m.links if k.name == m.root)
    to_root = Frame.identity().express_in(root.cad_frame)
    for n, c in centers.items():                    # 独立算法：设计坐标里的方块直接变到根 link 的 CAD 坐标系，不经过关节
        pts = [to_root.point((c[0] + dx, c[1] + dy, c[2] + dz)) for dx in (-5, 5) for dy in (-5, 5) for dz in (-5, 5)]
        want = [min(p[i] for p in pts) * 0.001 for i in range(3)] + [max(p[i] for p in pts) * 0.001 for i in range(3)]
        assert boxes[n] == pytest.approx(want, abs=1e-9), n
    for x in (j["shoulder_joint"], j["mimic_rs_joint"]):       # 对照：按 q = 0 算会差很多（这个测试能分辨 CAD 姿态和 q = 0）
        x.zero_offset = 0.0
    assert mjcf.link_boxes(m, tmp_path)["shoulder_link"] != pytest.approx(boxes["shoulder_link"], abs=1e-4)


def test_link_boxes_skips_links_without_dae_or_meshes(tmp_path):
    m = mix(tmp_path, meshes=("base_link", "wheel_link"))
    cube_dae(tmp_path / "meshes" / "base_link.dae")
    cube_dae(tmp_path / "meshes" / "tool_link.dae")             # tool_link 在计划里没有网格：不算
    assert set(mjcf.link_boxes(m, tmp_path)) == {"base_link"}   # wheel_link 有网格但没有 DAE：不算


def test_obj_links_get_obj_files_others_stl(tmp_path):
    m = mix(tmp_path)
    files = {e.get("name"): e.get("file") for e in parse(m).iter("mesh")}
    assert files == {"base_link": "base_link.stl", "wheel_link": "wheel_link.stl"}
    root = ET.fromstring(mjcf.mjcf_text(m, Diagnostics(), obj_links={"wheel_link"}).encode("utf-8"))
    assert {e.get("name"): e.get("file") for e in root.iter("mesh")} == {"base_link": "base_link.stl", "wheel_link": "wheel_link.obj"}
    assert mjcf.mjcf_text(m, Diagnostics(), obj_links=()) == mjcf.mjcf_text(m, Diagnostics())


def test_obj_mesh_names_do_not_cause_structure_diffs(tmp_path):
    m = mix(tmp_path)
    (tmp_path / "o").mkdir(exist_ok=True)
    (tmp_path / "o" / "r.urdf").write_text(urdf_text(m, tmp_path / "o"), encoding="utf-8")
    (tmp_path / "o" / "r.xml").write_text(mjcf.mjcf_text(m, Diagnostics(), obj_links={"base_link", "wheel_link"}), encoding="utf-8")
    mj, ur = mjcf.read_mjcf(tmp_path / "o" / "r.xml"), read_urdf(tmp_path / "o" / "r.urdf")
    assert mjcf.structure_diffs(mj, ur, mjcf.min_mass_links(m)) == []


def test_stl_max_faces_is_muj_limit():
    assert mjcf.STL_MAX_FACES == 200000


def welded(tmp_path, collision=True):
    """base_link(根) -fixed-> tool_link；base_link -转动-> shoulder_link -fixed-> wheel_link。slide_link 没网格、也挂在根上（fixed）。"""
    m = mix(tmp_path, meshes=("base_link", "tool_link", "shoulder_link", "wheel_link"))
    sj = next(j for j in m.joints if j.name == "shoulder_joint")
    fx = dict(type="fixed", axis=None, limit=None, mimic=None)
    m.joints[:] = [sj, dataclasses.replace(sj, name="f0", parent="base_link", child="tool_link", **fx),
                   dataclasses.replace(sj, name="f1", parent="shoulder_link", child="wheel_link", **fx),
                   dataclasses.replace(sj, name="f2", parent="base_link", child="slide_link", **fx)]
    m.links[:] = [k for k in m.links if k.name in ("base_link", "shoulder_link", "slide_link", "wheel_link", "tool_link")]
    m.plan.collision = collision
    return m


def excludes(root):
    return [(e.get("body1"), e.get("body2")) for e in root.iterfind("contact/exclude")]


def test_fixed_base_excludes_first_link_from_root(tmp_path):
    m = mix(tmp_path, meshes=("base_link", "shoulder_link"))
    assert mjcf.base_kind(m)[0] == "fixed"
    assert excludes(parse(m)) == [("base_link", "shoulder_link")] == mjcf.contact_excludes(m)
    assert 'body1="base_link" body2="shoulder_link"' in mjcf.mjcf_text(m, Diagnostics())


def test_exclude_welded_groups_cross_product(tmp_path):
    m = welded(tmp_path)
    want = [("base_link", "shoulder_link"), ("base_link", "wheel_link"), ("tool_link", "shoulder_link"), ("tool_link", "wheel_link")]
    assert sorted(excludes(parse(m))) == sorted(want) and len(mjcf.contact_excludes(m)) == 4     # slide_link 没网格：不出现
    assert all("slide_link" not in p for p in mjcf.contact_excludes(m))
    root = parse(m)
    assert list(root).index(root.find("contact")) == list(root).index(root.find("worldbody")) + 1    # <contact> 紧跟 </worldbody>


def test_no_contact_for_free_base_or_collision_off(tmp_path):
    m = mix(tmp_path)
    m.plan.mujoco["base"] = "free"
    assert mjcf.base_kind(m)[0] == "free" and parse(m).find("contact") is None
    m = welded(tmp_path / "w", collision=False)
    assert mjcf.base_kind(m)[0] == "fixed" and parse(m).find("contact") is None


def test_contact_section_does_not_cause_structure_diffs(tmp_path):
    m = welded(tmp_path)
    mj, ur = docs(m, tmp_path)
    assert mjcf.structure_diffs(mj, ur, mjcf.min_mass_links(m)) == []


# ---------------------------------------------------------------- 电机型号

SERVO = MotorUse("test_servo", "verified", 2.94, math.radians(270), "motor", "motor", 0.028, "测试", "测试")
OMEGA = 2 * math.pi * 5.0


def motored(m, joint, motor=SERVO):
    next(j for j in m.joints if j.name == joint).motor = motor
    return m


def joint_xml(m, joint):
    return next(e for e in parse(m).iter("joint") if e.get("name") == joint and e.get("type"))


def test_gains_use_inertia_plus_rotor(tmp_path):
    m = motored(rod(tmp_path), "shoulder_joint")
    inertia, g = mjcf.joint_load(m, "shoulder_joint")
    inertia += 0.028
    row = row_of(m, "shoulder_joint")
    assert row["kp"] == pytest.approx(max(inertia * OMEGA ** 2, g / mjcf.SAG_ANGLE))
    assert row["kv"] == pytest.approx(2 * math.sqrt(row["kp"] * inertia))
    assert row["motor_armature"] == 0.028 and "armature" not in row
    assert float(joint_xml(m, "shoulder_joint").get("armature")) == pytest.approx(0.028)


def test_wheel_gains_and_ranges(tmp_path):
    m = motored(mix(tmp_path), "wheel_joint")
    row = row_of(m, "wheel_joint")
    assert row["kv"] == pytest.approx((mjcf.joint_load(m, "wheel_joint")[0] + 0.028) * OMEGA)
    assert row["ctrlrange"] == pytest.approx([-4.712389, 4.712389]) and row["forcerange"] == [-2.94, 2.94]
    act = parse(m).find("actuator/velocity")
    assert nums(act.get("ctrlrange")) == pytest.approx([-4.712389, 4.712389]) and nums(act.get("forcerange")) == [-2.94, 2.94]
    assert float(joint_xml(m, "wheel_joint").get("armature")) == pytest.approx(0.028)


def test_rotor_inertia_adds_to_mimic_compensation(tmp_path):
    m = motored(siblings(tmp_path, 0.05, 0.3), "shoulder_joint")
    comp = mjcf.joint_armature(m)["shoulder_joint"]
    assert float(joint_xml(m, "shoulder_joint").get("armature")) == pytest.approx(comp + 0.028, rel=1e-5)
    row = row_of(m, "shoulder_joint")
    assert row["armature"] == {"shoulder_joint": comp} and row["motor_armature"] == 0.028
    assert row["kv"] == pytest.approx(2 * math.sqrt(row["kp"] * (mjcf.joint_load(m, "shoulder_joint")[0] + comp + 0.028)))


def test_actuators_none_still_writes_rotor_inertia(tmp_path):
    m = motored(mix(tmp_path), "shoulder_joint")
    m.plan.mujoco["actuators"] = "none"
    assert mjcf.motor_armature(m) == {"shoulder_joint": 0.028}
    assert parse(m).find("actuator") is None and joint_xml(m, "shoulder_joint").get("armature") == "0.028"


def test_override_kp_uses_inertia_with_rotor(tmp_path):
    m = motored(rod(tmp_path), "shoulder_joint")
    m.plan.mujoco["overrides"] = {"shoulder_joint": {"kp": 100.0}}
    inertia = mjcf.joint_load(m, "shoulder_joint")[0] + 0.028
    assert row_of(m, "shoulder_joint")["kv"] == pytest.approx(2 * math.sqrt(100.0 * inertia))


def test_rotor_inertia_can_lift_the_floor(tmp_path):
    m = mix(tmp_path, inertials=False)
    d = Diagnostics()
    mjcf.actuator_table(m, d)
    assert "joint[shoulder_joint]" in [x.where for x in d.items if x.code == "W904"]
    d = Diagnostics()
    row = next(r for r in mjcf.actuator_table(motored(m, "shoulder_joint"), d) if r["joint"] == "shoulder_joint")
    assert "joint[shoulder_joint]" not in [x.where for x in d.items if x.code == "W904"]
    assert row["source"] == "inertia" and row["kp"] == pytest.approx(0.028 * OMEGA ** 2)


def test_motor_without_rotor_inertia_keeps_gains(tmp_path):
    plain = row_of(rod(tmp_path / "a"), "shoulder_joint")
    m = motored(rod(tmp_path / "b"), "shoulder_joint", dataclasses.replace(SERVO, armature=None, armature_source=None))
    row = row_of(m, "shoulder_joint")
    assert (row["kp"], row["kv"]) == (plain["kp"], plain["kv"]) and "motor_armature" not in row
    assert mjcf.motor_armature(m) == {} and "armature" not in mjcf.mjcf_text(m, Diagnostics())

import itertools
import math
import shutil
import xml.etree.ElementTree as ET
from pathlib import PureWindowsPath

import pytest
from fakes.scenes import library as L
from furdf.core.kinds.joint_types import Limit, Mimic
from furdf.core.meshfmt import read_dae_positions, write_stl
from furdf.core.model import Inertial, MeshRef, MotorUse
from furdf.core.urdf import compare_axes, compare_inertia, compare_frames, compare_meshes, file_uri, mesh_uri, read_urdf, urdf_text, write_urdf
from furdf.core.vec import add, axes_from_rpy, mat4_identity, mul
from helpers.build import cube_dae, model_of, near
from helpers.urdf_rules import lint_urdf_file

def made(tmp_path, scene, **kw):
    s, text, _ = scene(); m, d = model_of(tmp_path, s, text, **kw); assert m is not None, d.format_text()
    return m, urdf_text(m, tmp_path / "out")

def test_gripper_text(tmp_path):
    m, t = made(tmp_path, L.gripper)
    for line in ['<joint name="finger_right_joint" type="prismatic">',
                 '<parent link="palm"/><child link="finger_right"/>',
                 '<origin xyz="-0.025000 0.000000 0.050000" rpy="0.00000000 0.00000000 0.00000000"/>',
                 '<axis xyz="1.00000000 0.00000000 0.00000000"/>',
                 '<limit lower="-0.040000" upper="0.000000" effort="20" velocity="0.050000"/>',
                 '<mimic joint="finger_left_joint" multiplier="-1" offset="0.000000"/>',
                 '<joint name="finger_left_joint" type="prismatic">',
                 '<parent link="palm"/><child link="finger_left"/>',
                 '<origin xyz="0.025000 0.000000 0.050000" rpy="0.00000000 0.00000000 0.00000000"/>',
                 '<limit lower="0.000000" upper="0.040000" effort="20" velocity="0.050000"/>',
                 '<robot name="gripper">', '<link name="palm">']:
        assert line in t, line
    assert "<visual" not in t and t.endswith("</robot>\n")
    assert ET.fromstring(t.encode("utf-8")).get("name") == "gripper"

def test_arm3_text(tmp_path):
    m, t = made(tmp_path, L.arm3)
    for line in ['<limit lower="-1.57079633" upper="1.57079633" effort="50" velocity="3.14159265"/>',
                 '<origin xyz="0.129904 0.000000 0.075000" rpy="0.00000000 0.26179939 0.00000000"/>',
                 '<origin xyz="0.000000 0.000000 0.056569" rpy="0.00000000 0.00000000 1.57079633"/>']:
        assert line in t, line
    assert t.count("<axis") == 3 and t.count("<limit") == 3 and t.count("<link ") == 5
    assert "-0.000000" not in t and "-0.00000000" not in t

def test_wheeled_text_with_meshes(tmp_path):
    m, t0 = made(tmp_path, L.wheeled, ground_lowest_mm=2.0)
    assert "<visual" not in t0 and t0.count("<limit") == 0 and t0.count('type="continuous"') == 4
    ref = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("底盘:1",), True)
    for n in ("base_link", "wheel_1"):
        m.plan.meshes[n] = [ref]
    t = urdf_text(m, tmp_path / "out")
    assert t.count("<visual>") == 2
    assert ('    <visual><origin xyz="0.000000 0.000000 -0.060000" rpy="0.00000000 0.00000000 1.57079633"/><geometry>'
            '<mesh filename="meshes/base_link.dae" scale="1 1 1"/></geometry><material name="furdf_base_link">'
            '<color rgba="0.35 0.35 0.38 1"/></material></visual>') in t
    assert '<origin xyz="0.000000 0.000000 0.058000" rpy="0.00000000 0.00000000 0.00000000"/>' in t
    assert t.index('<link name="base_footprint"/>') < t.index('<link name="base_link">')
    assert str(tmp_path) not in t
    assert urdf_text(m, tmp_path / "out") == t

def test_mimic_cross_unit(tmp_path):
    m, _ = made(tmp_path, L.gripper)
    j = next(j for j in m.joints if j.name == "finger_right_joint")
    j.type = "revolute"; j.limit = Limit(-1.0, 1.0, 5.0, 2.0, False); j.mimic = Mimic("finger_left_joint", 2.0, math.radians(5))
    t = urdf_text(m, tmp_path)
    assert '<mimic joint="finger_left_joint" multiplier="34.906585" offset="0.08726646"/>' in t
    assert '<limit lower="-1.00000000" upper="1.00000000" effort="5" velocity="2.00000000"/>' in t

def test_mesh_uri_modes(tmp_path):
    m, _ = made(tmp_path, L.gripper); out = tmp_path / "输出 目录"
    assert mesh_uri(m, "palm", out) == "meshes/palm.dae"
    m.plan.mesh_uri = "file"
    p = (out.resolve() / "meshes" / "palm.dae").as_posix()
    assert mesh_uri(m, "palm", out) == "file://" + ("" if p.startswith("/") else "/") + p   # Windows 的盘符路径（C:/…）前面要多一个 /
    m.plan.mesh_uri = "http://host/robot/meshes/"
    assert mesh_uri(m, "palm", out) == "http://host/robot/meshes/palm.dae"
    assert file_uri(PureWindowsPath("C:/机器人/out/meshes/palm.dae")) == "file:///C:/机器人/out/meshes/palm.dae"

def test_write_urdf(tmp_path):
    m, t = made(tmp_path, L.gripper); out = tmp_path / "out"; p = write_urdf(m, out)
    assert p == out / "gripper.urdf" and p.read_text(encoding="utf-8") == t
    assert (out / "meshes").is_dir()

N = itertools.count()

def doc_of(tmp_path, scene=L.arm3, edit=lambda t: t, **kw):
    s, text, truth = scene(); m, d = model_of(tmp_path, s, edit(text), **kw); assert m is not None, d.format_text()
    p = write_urdf(m, tmp_path / f"o{next(N)}"); return read_urdf(p), truth, p

@pytest.mark.parametrize("scene, lowest", [(L.arm3, None), (L.gripper, None), (L.wheeled, 2.0), (L.drone_yup, None), (L.gantry, None), (L.messy, None)])
def test_roundtrip_matches_truth_and_passes_rules(tmp_path, scene, lowest):
    doc, truth, p = doc_of(tmp_path, scene, ground_lowest_mm=lowest)
    assert lint_urdf_file(p) == [] and {j.name for j in doc.joints} == set(truth["joints"]) and doc.visuals == []
    for j in doc.joints:
        t = truth["joints"][j.name]; want = axes_from_rpy(tuple(math.radians(v) for v in t["rpy_deg"]))
        assert near(mul(j.xyz, 1000), t["xyz_mm"], 1e-3) and near(axes_from_rpy(j.rpy)[0], want[0], 1e-7), j.name  # %.6f 米 = 1 µm
        assert (j.axis is None) == (t["axis"] is None) and (j.limit is not None) == (j.type in ("revolute", "prismatic")), j.name

def test_compare_frames_with_anchor(tmp_path):
    a, _, _ = doc_of(tmp_path, L.wheeled, ground_lowest_mm=2.0)
    b, _, _ = doc_of(tmp_path, L.wheeled, edit=lambda t: t.replace("footprint = true", "footprint = false").replace('"lowest_point"', '"none"'))
    rows = compare_frames(a, b)  # anchor 默认取 b 的根 base_link
    assert sorted(r["link"] for r in rows) == ["base_link", "wheel_1", "wheel_2", "wheel_3", "wheel_4"]
    assert max(r["d_pos_mm"] for r in rows) < 1e-9 and max(r["d_ang_deg"] for r in rows) < 1e-9
    with pytest.raises(ValueError): compare_frames(b, a)  # a 的根 base_footprint 在 b 里没有
    assert max(r["d_pos_mm"] for r in compare_frames(b, a, anchor="base_link")) < 1e-9
    b.joints[0].xyz = add(b.joints[0].xyz, (0.001, 0, 0))
    got = {r["link"]: r["d_pos_mm"] for r in compare_frames(a, b)}
    assert got[b.joints[0].child] == pytest.approx(1.0, abs=1e-9) and sum(v > 1e-6 for v in got.values()) == 1

def test_pose_reveals_reversed_axis_and_axes_mode_ignores_frame_convention(tmp_path):
    a, _, _ = doc_of(tmp_path); b, _, _ = doc_of(tmp_path)
    next(j for j in b.joints if j.name == "joint1").axis = (0.0, 0.0, -1.0)
    assert max(r["d_ang_deg"] for r in compare_frames(a, b)) < 1e-9  # 零位下看不出轴反了
    assert max(r["d_ang_deg"] for r in compare_frames(a, b, q={"joint1": 0.5})) == pytest.approx(math.degrees(1.0), abs=1e-6)  # 57.2957795°
    assert {r["joint"]: round(r["d_ang_deg"], 6) for r in compare_axes(a, b)} == {"joint1": 180.0, "joint2": 0.0, "joint3": 0.0}
    c, _, _ = doc_of(tmp_path, edit=lambda t: t.replace("zero_offset_deg = 30", 'zero_offset_deg = 30\nchild_axes = "z_along_axis"'))
    assert max(r["d_ang_deg"] for r in compare_frames(a, c)) == pytest.approx(90.0, abs=1e-5)  # link2 的坐标系换了摆法
    rows = compare_axes(a, c)
    assert [r["joint"] for r in rows] == ["joint1", "joint2", "joint3"] and max(r["d_dist_mm"] for r in rows) < 2e-3 and max(r["d_ang_deg"] for r in rows) < 1e-5

REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("x:1",), False)  # urdf_text 只看列表是否非空

def meshed(tmp_path, edit=lambda t: t):  # arm3 的 link2、link3 各配一个 10 mm 方块（设计坐标，放在 Forearm、Wrist 的中心）
    s, text, _ = L.arm3(); m, d = model_of(tmp_path, s, edit(text)); assert m is not None, d.format_text()
    out = tmp_path / f"o{next(N)}"; m.plan.meshes.update(link2=[REF], link3=[REF]); p = write_urdf(m, out)
    cube_dae(out / "meshes" / "link2.dae", (100, 0, 300)); cube_dae(out / "meshes" / "link3.dae", (195, 0, 300))
    return read_urdf(p), p  # filename 是 meshes/<link>.dae，相对 URDF 所在目录

def test_compare_meshes_offset_scale_and_missing_file(tmp_path):
    a, pa = meshed(tmp_path); b, pb = meshed(tmp_path)
    rows, skipped = compare_meshes(a, b, pa, pb)
    assert [r["link"] for r in rows] == ["link2", "link3"] and skipped == []
    assert max(r["d_center_mm"] for r in rows) < 1e-6 and max(r["d_size_mm"] for r in rows) < 1e-6
    v2, v3 = (next(v for v in b.visuals if v.link == k) for k in ("link2", "link3"))
    v2.xyz = add(v2.xyz, (0.001, 0, 0))  # 参考里 link2 的 <visual><origin> 挪 1 mm：整体平移，包围盒大小不变
    assert {r["link"]: round(r["d_center_mm"], 6) for r in compare_meshes(a, b, pa, pb)[0]} == {"link2": 1.0, "link3": 0.0}
    v3.scale = (2.0, 2.0, 2.0)  # 零位下 link3 的方块斜 30°，包围盒 13.660254 × 10 × 13.660254（10 × (cos 30° + sin 30°)），放大一倍后三边差的最大值也是 13.660254
    assert {r["link"]: round(r["d_size_mm"], 3) for r in compare_meshes(a, b, pa, pb)[0]} == {"link2": 0.0, "link3": 13.66}
    shutil.copytree(pb.parent / "meshes", pb.parent / "upstream" / "meshes"); v3.filename = "package://upstream/meshes/link3.dae"  # 按包名找：URDF 所在目录下名叫包名的子目录
    assert {r["link"]: round(r["d_size_mm"], 3) for r in compare_meshes(a, b, pa, pb)[0]} == {"link2": 0.0, "link3": 13.66}
    v2.filename = "meshes/nope.dae"  # 相对参考 URDF 所在目录，找不到
    rows, skipped = compare_meshes(a, b, pa, pb)
    assert [r["link"] for r in rows] == ["link3"] and skipped == ["link2"]
    corners = [tuple(c / 1000 for c in v) for v in read_dae_positions(pb.parent / "meshes" / "link3.dae")]  # 同一个方块的 8 个角点换成米
    write_stl(pb.parent / "meshes" / "link3.stl", [(corners[0], corners[1], corners[2]), (corners[3], corners[4], corners[5]), (corners[6], corners[7], corners[7])]); v3.scale = (1.0, 1.0, 1.0); v3.filename = "meshes/link3.stl"
    rows, skipped = compare_meshes(a, b, pa, pb)
    assert [r["link"] for r in rows] == ["link3"] and skipped == ["link2"] and rows[0]["d_center_mm"] < 1e-4 and rows[0]["d_size_mm"] < 1e-4  # STL 的数按米 × 1000；float32 舍入最多约 1.3e-5 mm

def test_compare_meshes_ignores_frame_convention(tmp_path):  # 参考的坐标系摆法不同：逐坐标系比报大角度，网格位置照样对得上
    a, pa = meshed(tmp_path); c, pc = meshed(tmp_path, edit=lambda t: t.replace("zero_offset_deg = 30", 'zero_offset_deg = 30\nchild_axes = "z_along_axis"'))
    assert max(r["d_ang_deg"] for r in compare_frames(a, c)) == pytest.approx(90.0, abs=1e-5)  # link2 的坐标系换了摆法
    rows, skipped = compare_meshes(a, c, pa, pc)
    assert skipped == [] and max(r["d_center_mm"] for r in rows) < 1e-3 and max(r["d_size_mm"] for r in rows) < 1e-3  # 只剩 %.6f / %.8f 的舍入


INERT = Inertial(0.5, (10.0, 0.0, -2.5), (1000.0, 2000.0, 3000.0, -10.0, 20.0, -30.0))
WANT = ('<inertial> <origin xyz="0.010000 0.000000 -0.002500" rpy="0 0 0"/> <mass value="0.5"/> '
        '<inertia ixx="0.001" ixy="-1e-05" ixz="-3e-05" iyy="0.002" iyz="2e-05" izz="0.003"/> </inertial>')
def flat(t): return " ".join(t.split())

def _with_inertial(tmp_path, inertia=INERT):
    m, _ = made(tmp_path, L.gripper)
    m.plan.inertials = {"palm": inertia}
    return m

def test_inertial_is_written_before_visual(tmp_path):
    m = _with_inertial(tmp_path)
    m.plan.meshes["palm"] = [MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("底盘:1",), True)]
    text = urdf_text(m, tmp_path / "out"); link = text[text.index('<link name="palm"'):]
    link = link[:link.index("</link>")]
    assert WANT in flat(link) and link.index("<inertial>") < link.index("<visual>")
    assert text.count("<inertial>") == 1 and "-0 " not in text and '"-0"' not in text
    assert lint_urdf_file(write_urdf(m, tmp_path / "out")) == []

def test_read_urdf_reads_inertial(tmp_path):
    doc = read_urdf(write_urdf(_with_inertial(tmp_path), tmp_path / "out"))
    got = doc.inertials["palm"]
    assert (got.mass, got.rpy) == (0.5, (0.0, 0.0, 0.0)) and got.xyz == pytest.approx((0.01, 0.0, -0.0025))
    assert got.inertia == pytest.approx((0.001, 0.002, 0.003, -1e-5, 2e-5, -3e-5))
    assert set(doc.inertials) == {"palm"}

def test_read_urdf_inertial_without_origin_is_zero(tmp_path):
    p = tmp_path / "x.urdf"
    p.write_text('<robot name="r"><link name="a"><inertial><mass value="2"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial></link></robot>', encoding="utf-8")
    got = read_urdf(p).inertials["a"]
    assert got.xyz == (0.0, 0.0, 0.0) and got.rpy == (0.0, 0.0, 0.0) and got.mass == 2.0

def test_compare_inertia(tmp_path):
    a = read_urdf(write_urdf(_with_inertial(tmp_path), tmp_path / "out"))
    assert compare_inertia(a, a) == [{"link": "palm", "mass_a": 0.5, "mass_b": 0.5, "d_mass_rel": 0.0, "d_com_mm": 0.0, "d_principal_rel": 0.0}]
    text = (tmp_path / "out" / "gripper.urdf").read_text(encoding="utf-8")
    b_path = tmp_path / "b.urdf"; b_path.write_text(text.replace('<mass value="0.5"/>', '<mass value="0.55"/>'), encoding="utf-8")
    row = compare_inertia(a, read_urdf(b_path))[0]
    assert row["d_mass_rel"] == pytest.approx(0.05 / 0.55)

def test_principal_moments_are_frame_independent(tmp_path):
    m = _with_inertial(tmp_path, Inertial(0.5, (0.0, 0.0, 0.0), (1000.0, 2000.0, 3000.0, 0.0, 0.0, 0.0)))
    a = read_urdf(write_urdf(m, tmp_path / "out"))
    text = (tmp_path / "out" / "gripper.urdf").read_text(encoding="utf-8")       # 同一个物体：绕 z 转 90° 写，xx 和 yy 互换
    b_path = tmp_path / "b.urdf"; b_path.write_text(text.replace('ixx="0.001"', 'ixx="0.002"').replace('iyy="0.002"', 'iyy="0.001"', 1), encoding="utf-8")
    assert compare_inertia(a, read_urdf(b_path))[0]["d_principal_rel"] == pytest.approx(0.0, abs=1e-12)

def test_compare_inertia_zero_in_b_is_none_and_missing_side_is_skipped(tmp_path):
    a = read_urdf(write_urdf(_with_inertial(tmp_path), tmp_path / "out"))
    text = (tmp_path / "out" / "gripper.urdf").read_text(encoding="utf-8")
    b_path = tmp_path / "b.urdf"; b_path.write_text(text.replace('<mass value="0.5"/>', '<mass value="0"/>'), encoding="utf-8")
    row = compare_inertia(a, read_urdf(b_path))[0]
    assert row["d_mass_rel"] is None
    (tmp_path / "o2").mkdir(); m2, _ = made(tmp_path / "o2", L.gripper); m2.plan.inertials = {}
    assert compare_inertia(a, read_urdf(write_urdf(m2, tmp_path / "o2"))) == []

def test_compare_inertia_com_is_relative_to_the_anchor(tmp_path):
    a = read_urdf(write_urdf(_with_inertial(tmp_path), tmp_path / "out"))
    text = (tmp_path / "out" / "gripper.urdf").read_text(encoding="utf-8")
    shifted = text.replace('<link name="palm">', '<link name="base_footprint"/><joint name="fp" type="fixed"><parent link="base_footprint"/><child link="palm"/>'
                           '<origin xyz="0.1 0 0" rpy="0 0 0"/></joint><link name="palm">', 1)
    b_path = tmp_path / "b.urdf"; b_path.write_text(shifted, encoding="utf-8")
    b = read_urdf(b_path)
    # 参考的 palm 不再是根：不给 anchor 时各自相对本方根 link，palm 的质心在参考里多出 100 mm
    assert compare_inertia(a, b)[0]["d_com_mm"] == pytest.approx(100.0)
    # 以 palm 为锚点：两边的质心都相对 palm 取，一致
    assert compare_inertia(a, b, anchor="palm")[0]["d_com_mm"] == pytest.approx(0.0, abs=1e-9)
    with pytest.raises(ValueError):
        compare_inertia(a, b, anchor="nope")


def link_block(text, name):
    s = text[text.index(f'<link name="{name}"'):]
    head = s[:s.index(">") + 1]
    return head if head.endswith("/>") else s[:s.index("</link>")]  # 自闭合的 link 没有内容

def meshed_model(tmp_path, scene=L.arm3, names=("link2", "link3")):
    m, _ = made(tmp_path, scene)
    for n in names:
        m.plan.meshes[n] = [REF]
    return m

def test_collision_copies_visual_origin_and_mesh(tmp_path):
    m = meshed_model(tmp_path)
    blk = link_block(urdf_text(m, tmp_path), "link2")
    vis, col = blk[blk.index("<visual>"):blk.index("</visual>")], blk[blk.index("<collision>"):blk.index("</collision>")]
    origin = lambda s: s[s.index("<origin"):s.index("/>", s.index("<origin")) + 2]
    geom = lambda s: s[s.index("<geometry>"):s.index("</geometry>")]
    assert origin(col) == origin(vis) and geom(col) == geom(vis) and "<material" not in col
    assert blk.index("</visual>") < blk.index("<collision>")

def test_collision_off_writes_none(tmp_path):
    m = meshed_model(tmp_path); m.plan.collision = False; m.plan.gazebo = {"mu1": 0.8}
    text = urdf_text(m, tmp_path)
    assert "<collision>" not in text and "<gazebo" not in text

def test_gazebo_only_given_keys_after_joints(tmp_path):
    m = meshed_model(tmp_path); m.plan.gazebo = {"mu1": 0.8, "self_collide": False}
    text = urdf_text(m, tmp_path); flat = " ".join(text.split())
    assert '<gazebo reference="link2"> <mu1>0.8</mu1> <selfCollide>false</selfCollide> </gazebo>' in flat
    assert "<mu2>" not in text and text.rindex("</joint>") < text.index("<gazebo")

def test_links_without_mesh_get_no_collision_or_gazebo(tmp_path):     # Review Focus 3
    m = meshed_model(tmp_path); m.plan.gazebo = {"mu1": 0.8}
    text = urdf_text(m, tmp_path)
    assert any(not m.plan.meshes.get(k.name, []) for k in m.links)
    for link in m.links:
        has_mesh = bool(m.plan.meshes.get(link.name, []))
        assert ("<collision>" in link_block(text, link.name)) == has_mesh
        assert (f'<gazebo reference="{link.name}">' in text) == has_mesh

def test_extra_xml_is_pasted_verbatim_before_robot_end(tmp_path):
    m = meshed_model(tmp_path); extra = '<!-- 我的 -->\n<gazebo><plugin name="x" filename="x.so"/></gazebo>'
    m.plan.extra_xml = extra
    text = urdf_text(m, tmp_path)
    assert text.rstrip().endswith(extra + "\n</robot>") and ET.fromstring(text.encode("utf-8")) is not None
    assert read_urdf(write_urdf(m, tmp_path)).links == [k.name for k in m.links]

def test_extra_xml_edge_blank_lines_are_not_pasted(tmp_path):
    m = meshed_model(tmp_path); m.plan.extra_xml = '\n\n  <gazebo/>\n\n\n'
    text = urdf_text(m, tmp_path)
    assert text.endswith("\n  <gazebo/>\n</robot>\n") and "\n\n\n" not in text


SERVO = MotorUse("test_servo", "verified", 2.94, math.radians(270), "motor", "motor", 0.028, "测试", "测试")

def wheels_with_motor(tmp_path):
    m, _ = made(tmp_path, L.wheeled, ground_lowest_mm=2.0)
    for j in m.joints:
        if j.type == "continuous":
            j.motor = SERVO
    return m

def test_continuous_with_motor_writes_effort_and_velocity_only(tmp_path):
    root = ET.fromstring(urdf_text(wheels_with_motor(tmp_path), tmp_path / "out").encode("utf-8"))
    wheels = [j for j in root.findall("joint") if j.get("type") == "continuous"]
    assert len(wheels) == 4
    for j in wheels:
        assert [e.tag for e in j][-2:] == ["axis", "limit"]                     # 紧跟在 <axis> 后面
        assert j.find("limit").attrib == {"effort": "2.94", "velocity": "4.71238898"}

def test_continuous_without_motor_has_no_limit(tmp_path):
    _, t = made(tmp_path, L.wheeled, ground_lowest_mm=2.0)
    assert t.count('type="continuous"') == 4 and "<limit" not in t

def test_read_urdf_accepts_limit_without_bounds(tmp_path):
    doc = read_urdf(write_urdf(wheels_with_motor(tmp_path), tmp_path / "out"))
    assert [set(j.limit) for j in doc.joints if j.type == "continuous"] == [{"effort", "velocity"}] * 4
    rows = compare_axes(doc, doc)
    assert len(rows) == 4 and all(r["d_ang_deg"] == 0.0 and r["d_dist_mm"] == pytest.approx(0.0, abs=1e-9) for r in rows)

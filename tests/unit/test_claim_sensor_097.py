from __future__ import annotations

import json
import re
import tomllib
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from fakes.scenes import library as L
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import claim as claim_mod
from furdf.core import config, decomp, mjcf, model, pipeline, schema, urdf
from furdf.core.diag import Diagnostics
from furdf.core.model import MeshRef
from furdf.core.vec import mat4_identity
from helpers.build import MINI, REPO, cfg, cube_dae, model_of, plan_of

OWNED_CORE_FILES = (
    "Furdf/furdf/core/schema.py",
    "Furdf/furdf/core/model.py",
    "Furdf/furdf/core/config.py",
    "Furdf/furdf/core/claim.py",
    "Furdf/furdf/core/resolve.py",
)

REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("p:1",), False)


def _sub(base: Path, name: str) -> Path:
    p = base / name
    p.mkdir(parents=True, exist_ok=True)
    return p


def _extract_inline_table(hint: str) -> str:
    m = re.search(r"\{\s*(?:path|instance)\s*=.*?\}", hint)
    assert m is not None, f"hint 缺少可复制的内联表写法: {hint!r}"
    snippet = m.group(0)
    parsed = tomllib.loads(f"part = {snippet}\n")
    assert isinstance(parsed["part"], dict)
    return snippet


# ── 1. WorkBuddy P1 #4: _toml_path_example 与 E203 / E202 可复制路径消歧提示 ──


def test_toml_path_example_formats_and_escapes_valid_toml():
    ex1 = claim_mod._toml_path_example(["MA01-02 (RS02 打印版):1", "RS00:1"])
    assert ex1 == '{ path = ["MA01-02 (RS02 打印版):1", "RS00:1"] }'
    assert tomllib.loads(f"p = {ex1}\n")["p"] == {"path": ["MA01-02 (RS02 打印版):1", "RS00:1"]}

    ex2 = claim_mod._toml_path_example(['子装 "A+B/1"\x7f:1', r"电机\腕部:2"], body_name='转子 "1"')
    parsed2 = tomllib.loads(f"p = {ex2}\n")["p"]
    assert parsed2 == {"path": ['子装 "A+B/1":1', r"电机\腕部:2"], "body": '转子 "1"'}


def _multi_parent_duplicate_scene():
    b = SceneBuilder()
    b.place(b.component("底板", [box((200, 200, 20))]))
    sub_a = b.place(b.component("MA01-02 (RS02 打印版)"), xyz=(100, 0, 50), index=1)
    sub_b = b.place(b.component("MA02-01 (手腕总成)"), xyz=(200, 0, 50), index=1)
    rs_comp = b.component("RS00", [cyl(25, 30, axis="z")])
    cam_comp = b.component("相机", [box((30, 20, 20))])
    m1 = b.place(rs_comp, parent=sub_a, index=1)
    m2 = b.place(rs_comp, parent=sub_b, xyz=(0, 0, 40), index=1)
    c1 = b.place(cam_comp, parent=sub_a, xyz=(20, 0, 0), index=1)
    c2 = b.place(cam_comp, parent=sub_b, xyz=(20, 0, 40), index=1)
    return b.build(), {"m1": m1, "m2": m2, "c1": c1, "c2": c2}


def test_e203_multi_parent_tie_gives_copy_pasteable_path_that_resolves_conflict(tmp_path):
    s, ids = _multi_parent_duplicate_scene()
    bad_toml = MINI + '''
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["*"]
[[link]]
name = "arm_a"
parts = ["RS00:1"]
[[link]]
name = "arm_b"
parts = ["RS00"]
'''
    c_bad, d_bad = cfg(_sub(tmp_path, "bad"), bad_toml)
    assert c_bad is not None
    claim_mod.claim(s, c_bad, {}, d_bad)
    e203 = [i for i in d_bad.items if i.code == "E203"]
    assert len(e203) == 2
    hints = [i.hint for i in e203]
    assert any('{ path = ["MA01-02 (RS02 打印版):1", "RS00:1"] }' in h for h in hints)
    assert any('{ path = ["MA02-01 (手腕总成):1", "RS00:1"] }' in h for h in hints)
    assert all(i.candidates for i in e203)

    # 直接从两条 E203 的 hint 提取内联表粘回配置，冲突彻底消除
    ex_a = next(_extract_inline_table(h) for h in hints if "MA01-02" in h)
    ex_b = next(_extract_inline_table(h) for h in hints if "MA02-01" in h)
    fixed_toml = (
        bad_toml
        .replace('parts = ["RS00:1"]', f"parts = [{ex_a}]")
        .replace('parts = ["RS00"]', f"parts = [{ex_b}]")
    )
    c_ok, d_ok = cfg(_sub(tmp_path, "ok"), fixed_toml)
    assert c_ok is not None
    res = claim_mod.claim(s, c_ok, {}, d_ok)
    assert not d_ok.has_errors, d_ok.format_text()
    assert res.owner[(ids["m1"], 0)] == "arm_a"
    assert res.owner[(ids["m2"], 0)] == "arm_b"


def test_e203_depth1_subassembly_and_multibody_give_deeper_copy_pasteable_hints(tmp_path):
    # 1) 深度 1 子装配冲突：提示深一层的子实例 { path = ["轮组:1", "轮毂:1"] }
    b1 = SceneBuilder()
    asm = b1.component("轮组")
    hub = b1.component("轮毂", [cyl(40, 20, axis="x")])
    w1 = b1.place(asm, index=1)
    h1 = b1.place(hub, parent=w1, index=1)
    s1 = b1.build()

    t1 = MINI + '''
[base]
link = "a"
[[link]]
name = "a"
parts = ["轮组"]
[[link]]
name = "b"
parts = ["轮组:1"]
'''
    c1, d1 = cfg(_sub(tmp_path, "sub_bad"), t1)
    claim_mod.claim(s1, c1, {}, d1)
    e1 = [i for i in d1.items if i.code == "E203"]
    assert len(e1) == 1
    ex1 = _extract_inline_table(e1[0].hint)
    assert ex1 == '{ path = ["轮组:1", "轮毂:1"] }'
    c1_ok, d1_ok = cfg(_sub(tmp_path, "sub_ok"), t1.replace('"轮组:1"', ex1))
    r1_ok = claim_mod.claim(s1, c1_ok, {}, d1_ok)
    assert not d1_ok.has_errors and r1_ok.owner[(h1, 0)] == "b"

    # 2) 深度 1 多实体零件冲突：提示 { instance = "电机:1", body = "定子" }
    b2 = SceneBuilder()
    mot = b2.component("电机", [box((40, 40, 20), name="定子"), cyl(15, 30, name="转子")])
    m_inst = b2.place(mot, index=1)
    s2 = b2.build()

    t2 = MINI + '''
[base]
link = "a"
[[link]]
name = "a"
parts = ["电机"]
[[link]]
name = "b"
parts = ["电机:1"]
'''
    c2, d2 = cfg(_sub(tmp_path, "mb_bad"), t2)
    claim_mod.claim(s2, c2, {}, d2)
    e2 = [i for i in d2.items if i.code == "E203"]
    assert len(e2) == 1
    ex2 = _extract_inline_table(e2[0].hint)
    assert ex2 == '{ instance = "电机:1", body = "定子" }'
    c2_ok, d2_ok = cfg(_sub(tmp_path, "mb_ok"), t2.replace('"电机:1"', ex2))
    r2_ok = claim_mod.claim(s2, c2_ok, {}, d2_ok)
    assert not d2_ok.has_errors
    assert r2_ok.owner[(m_inst, 0)] == "b" and r2_ok.owner[(m_inst, 1)] == "a"


def test_e202_sensor_and_joint_anchor_give_copy_pasteable_path_hint(tmp_path):
    s, _ = _multi_parent_duplicate_scene()
    ambiguous_toml = MINI + '''
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["*"]
[[link]]
name = "wrist_link"
parts = [{ path = ["MA02-01 (手腕总成):1", "RS00:1"] }]
[[joint]]
name = "wrist_joint"
type = "continuous"
parent = "base_link"
child = "wrist_link"
axis = { feature = "cylinder", part = "RS00:1" }
[[sensor]]
name = "cam_link"
parent = "base_link"
part = "相机:1"
origin = { feature = "part_origin" }
axes = { x = "+X", z = "+Z" }
'''
    r_bad, d_bad = plan_of(_sub(tmp_path, "e202_bad"), s, ambiguous_toml)
    assert r_bad is None
    e202 = {i.where: i for i in d_bad.items if i.code == "E202"}
    assert "sensor[cam_link].part" in e202
    assert "joint[wrist_joint].axis.part" in e202

    cam_err = e202["sensor[cam_link].part"]
    jnt_err = e202["joint[wrist_joint].axis.part"]
    assert '{ path = ["MA01-02 (RS02 打印版):1", "相机:1"] }' in cam_err.hint
    assert '{ path = ["MA01-02 (RS02 打印版):1", "RS00:1"] }' in jnt_err.hint
    assert len(cam_err.candidates) == 2 and len(jnt_err.candidates) == 2

    cam_ex = _extract_inline_table(cam_err.hint)
    jnt_ex = _extract_inline_table(jnt_err.hint)
    fixed_toml = (
        ambiguous_toml
        .replace('part = "相机:1"', f"part = {cam_ex}")
        .replace('part = "RS00:1"', f"part = {jnt_ex}")
    )
    r_ok, d_ok = plan_of(_sub(tmp_path, "e202_ok"), s, fixed_toml)
    assert r_ok is not None and not d_ok.has_errors, d_ok.format_text()


# ── 2. WorkBuddy P2 #8: [[sensor]] collision 配置键与几何体碰撞 / 跳过凸分解 ──


def _sensor_scene():
    b = SceneBuilder()
    b.place(b.component("底盘", [box((300, 200, 40))]))
    b.place(b.component("相机", [cyl(12, 48, axis="x")]), xyz=(120, 0, 60), index=1)
    L.add_lidar(b, xyz=(0, 0, 80), rpy_deg=(90, 0, 0))
    return b.build()


def test_sensor_schema_key_and_backward_compatible_defaults(tmp_path):
    key_map = {k.name: k for k in schema.SENSOR_KEYS}
    assert "collision" in key_map
    assert key_map["collision"] == schema.Key("collision", "any", default=True)
    assert config.SENSOR_KEYS is schema.SENSOR_KEYS

    toml_text = MINI + '''
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["底盘"]
[[sensor]]
name = "cam_link"
parent = "base_link"
part = "相机:1"
origin = { feature = "part_origin" }
axes = { x = "+X", z = "+Z" }
[[sensor]]
name = "lidar_link"
parent = "base_link"
part = "MID-360_4_ASM*"
type = "livox_mid360"
[[sensor]]
name = "virtual_frame"
parent = "base_link"
origin = { feature = "point", xyz_mm = [10, 0, 20] }
axes = { x = "+X", z = "+Z" }
'''
    s = _sensor_scene()
    c, dc = cfg(_sub(tmp_path, "cfg"), toml_text)
    assert c is not None and not dc.has_errors, dc.format_text()
    by_cfg = {sc.name: sc for sc in c.sensors}
    assert (by_cfg["cam_link"].collision, by_cfg["cam_link"].collision_shape) == (True, "mesh")
    assert (by_cfg["lidar_link"].collision, by_cfg["lidar_link"].collision_shape) == (True, "mesh")
    assert (by_cfg["virtual_frame"].collision, by_cfg["virtual_frame"].collision_shape) == (False, "none")

    m, dm = model_of(_sub(tmp_path, "mdl"), s, toml_text)
    assert m is not None and not dm.has_errors, dm.format_text()
    by_lk = {k.name: k for k in m.links}
    assert (by_lk["cam_link"].collision, by_lk["cam_link"].collision_shape, by_lk["cam_link"].frame_only) == (True, "mesh", False)
    assert (by_lk["lidar_link"].collision, by_lk["lidar_link"].collision_shape, by_lk["lidar_link"].frame_only) == (True, "mesh", False)
    assert (by_lk["virtual_frame"].collision, by_lk["virtual_frame"].collision_shape, by_lk["virtual_frame"].frame_only) == (False, "none", True)


def test_sensor_collision_false_keeps_visual_and_mass_while_omitting_collision_and_coacd(tmp_path):
    toml_text = MINI + '''
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["底盘"]
[[sensor]]
name = "cam_link"
parent = "base_link"
part = "相机:1"
collision = false
fovy_deg = 60
origin = { feature = "part_origin" }
axes = { x = "+X", z = "+Z" }
[[sensor]]
name = "lidar_link"
parent = "base_link"
part = "MID-360_4_ASM*"
type = "livox_mid360"
collision = false
[gazebo]
mu1 = 0.8
'''
    s = _sensor_scene()
    m, dm = model_of(_sub(tmp_path, "work"), s, toml_text)
    assert m is not None and not dm.has_errors, dm.format_text()

    # 1) 仍然认领零件并计算质量与惯量
    assert m.plan.claims.per_link["cam_link"] == 1
    assert m.plan.claims.per_link["lidar_link"] == 3
    assert "cam_link" in m.plan.inertials and m.plan.inertials["cam_link"].mass_kg > 0
    assert "lidar_link" in m.plan.inertials and m.plan.inertials["lidar_link"].mass_kg > 0

    by_lk = {k.name: k for k in m.links}
    assert (by_lk["cam_link"].collision, by_lk["cam_link"].collision_shape) == (False, "none")
    assert (by_lk["lidar_link"].collision, by_lk["lidar_link"].collision_shape) == (False, "none")

    # 2) 配上显示网格后，URDF 保留 <visual> 和 <inertial>，但省略 <collision> 和 <gazebo>
    out_dir = tmp_path / "out"
    for lname in ("base_link", "cam_link", "lidar_link"):
        m.plan.meshes[lname] = [REF]
        cube_dae(out_dir / "meshes" / f"{lname}.dae", (0, 0, 0))

    u_xml = urdf.urdf_text(m, out_dir)
    u_root = ET.fromstring(u_xml.encode("utf-8"))
    links_xml = {el.get("name"): el for el in u_root.findall("link")}
    assert links_xml["base_link"].find("visual") is not None
    assert links_xml["base_link"].find("collision") is not None
    for sname in ("cam_link", "lidar_link"):
        assert links_xml[sname].find("inertial") is not None
        assert links_xml[sname].find("visual") is not None
        assert links_xml[sname].find("collision") is None
    gz_refs = [el.get("reference") for el in u_root.findall("gazebo")]
    assert gz_refs == ["base_link"]

    # 3) pipeline._piece_links 与 decomp.decompose 只对 base_link 做凸分解，跳过 cam_link 与 lidar_link
    ctx = pipeline.make_context(tmp_path / "work" / "robot.toml", REPO / "Furdf", in_blender=False)
    ctx.output_dir = out_dir
    assert pipeline._piece_links(ctx, m) == ["base_link"]
    decomposed_jobs: list[str] = []

    def fake_run(cmd, **_kw):
        args = json.loads(Path(cmd[-2]).read_text(encoding="utf-8"))
        decomposed_jobs.append(Path(args["obj"]).name)
        Path(cmd[-1]).write_text(
            json.dumps({
                "coacd_version": "1.0",
                "mesh_m3": 1e-6,
                "seconds": 0.01,
                "pieces": [{"verts": [[0, 0, 0], [1, 0, 0], [0, 1, 0], [0, 0, 1]], "faces": [[0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3]], "m3": 1e-6}],
            }),
            encoding="utf-8",
        )
        return type("R", (), {"returncode": 0, "stdout": "", "stderr": ""})()

    dec_res = decomp.decompose(m, out_dir, tmp_path / "cache", tmp_path / "build", Diagnostics(),
                               find=lambda **_k: (["python3"], "1.0"), run=fake_run)
    assert dec_res is not None
    assert [row["link"] for row in dec_res["links"]] == ["base_link"]
    assert len(decomposed_jobs) == 1 and "base_link" in decomposed_jobs[0]

    # 4) MJCF 保留显示网格（contype=0 conaffinity=0），不挂碰撞块，且与 URDF 结构一致
    mj_xml = mjcf.mjcf_text(m, Diagnostics(), pieces={"base_link": 1}, output_dir=out_dir)
    mj_root = ET.fromstring(mj_xml.encode("utf-8"))
    for sname in ("cam_link", "lidar_link"):
        b_el = next(e for e in mj_root.iter("body") if e.get("name") == sname)
        geoms = b_el.findall("geom")
        assert len(geoms) == 1
        assert geoms[0].get("mesh") == sname
        assert geoms[0].get("contype") == "0" and geoms[0].get("conaffinity") == "0"

    (out_dir / "t.urdf").write_text(urdf.urdf_text(m, out_dir), encoding="utf-8")
    (out_dir / "t.xml").write_text(mj_xml, encoding="utf-8")
    assert mjcf.structure_diffs(mjcf.read_mjcf(out_dir / "t.xml"), urdf.read_urdf(out_dir / "t.urdf"), mjcf.min_mass_links(m)) == []


@pytest.mark.parametrize("shape, urdf_tag, mjcf_type", [
    ("box", "box", "box"),
    ("cylinder", "cylinder", "cylinder"),
    ("capsule", "cylinder", "capsule"),
    ("sphere", "sphere", "sphere"),
])
def test_sensor_primitive_collision_shapes_fit_in_urdf_and_mjcf_and_skip_coacd(tmp_path, shape, urdf_tag, mjcf_type):
    toml_text = MINI + f'''
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["底盘"]
[[sensor]]
name = "cam_link"
parent = "base_link"
part = "相机:1"
collision = "{shape}"
origin = {{ feature = "part_origin" }}
axes = {{ x = "+X", z = "+Z" }}
[[sensor]]
name = "lidar_link"
parent = "base_link"
part = "MID-360_4_ASM*"
type = "livox_mid360"
collision = false
'''
    s = _sensor_scene()
    m, dm = model_of(_sub(tmp_path, shape), s, toml_text)
    assert m is not None and not dm.has_errors, dm.format_text()
    cam_lk = next(k for k in m.links if k.name == "cam_link")
    assert cam_lk.collision is True and cam_lk.collision_shape == shape
    assert len(cam_lk.prim_points) > 0 and cam_lk.prim_axis is not None

    out_dir = tmp_path / f"out_{shape}"
    out_dir.mkdir(parents=True, exist_ok=True)
    m.plan.meshes["base_link"] = [REF]
    m.plan.meshes["cam_link"] = [REF]
    cube_dae(out_dir / "meshes" / "base_link.dae", (0, 0, 0))
    # 不写 cam_link.dae，专门验证 _resolve_sensor 产出的 prim_points / prim_axis 几何兜底即可拟合原语！
    prim = urdf.fit_primitive(m, cam_lk)
    assert prim is not None

    u_root = ET.fromstring(urdf.urdf_text(m, out_dir).encode("utf-8"))
    cam_el = next(el for el in u_root.findall("link") if el.get("name") == "cam_link")
    cols = cam_el.findall("collision")
    assert len(cols) == (3 if shape == "capsule" else 1)
    assert cols[0].find(f"geometry/{urdf_tag}") is not None

    mj_root = ET.fromstring(mjcf.mjcf_text(m, Diagnostics(), pieces={"base_link": 1}).encode("utf-8"))
    cam_body = next(e for e in mj_root.iter("body") if e.get("name") == "cam_link")
    geoms = cam_body.findall("geom")
    assert len(geoms) == 2
    assert geoms[0].get("type") == "mesh" and geoms[0].get("contype") == "0"
    assert geoms[1].get("type") == mjcf_type and geoms[1].get("group") == "3"

    cube_dae(out_dir / "meshes" / "cam_link.dae", (120, 0, 60))
    ctx = pipeline.make_context(tmp_path / shape / "robot.toml", REPO / "Furdf", in_blender=False)
    ctx.output_dir = out_dir
    assert pipeline._piece_links(ctx, m) == ["base_link"]


@pytest.mark.parametrize("sensor_extra, expected_code", [
    ('part = "相机"\ncollision = "cone"\n', "E108"),
    ('part = "相机"\ncollision = 123\n', "E111"),
    ('part = "相机"\ncollision = ["box"]\n', "E111"),
    ('collision = true\n', "E111"),
    ('collision = "mesh"\n', "E111"),
    ('collision = "box"\n', "E111"),
])
def test_sensor_collision_invalid_configs_report_exact_error(tmp_path, sensor_extra, expected_code):
    toml_text = MINI + f'''
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["*"]
[[sensor]]
name = "cam_link"
parent = "base_link"
{sensor_extra}origin = {{ feature = "point", xyz_mm = [0, 0, 0] }}
axes = {{ x = "+X", z = "+Z" }}
'''
    c, d = cfg(tmp_path, toml_text)
    assert c is None
    assert [(i.code, i.where) for i in d.items] == [(expected_code, "sensor[cam_link].collision")], d.format_text()
    if expected_code == "E108":
        assert list(d.items[0].candidates) == list(config.COLLISION_SHAPES)


def test_pure_frame_sensor_allows_explicit_collision_false(tmp_path):
    toml_text = MINI + '''
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["*"]
[[sensor]]
name = "virtual_cam"
parent = "base_link"
collision = false
origin = { feature = "point", xyz_mm = [0, 0, 0] }
axes = { x = "+X", z = "+Z" }
'''
    c, d = cfg(tmp_path, toml_text)
    assert c is not None and not d.has_errors, d.format_text()
    assert (c.sensors[0].collision, c.sensors[0].collision_shape) == (False, "none")


# ── 3. WorkBuddy P0 #3: LinkModel.is_sensor / sensor_part 元数据、镜像与 JSON 序列化兼容 ──


def test_link_model_sensor_metadata_across_all_link_kinds_and_mirror(tmp_path):
    b = SceneBuilder()
    b.place(b.component("底盘", [box((300, 200, 40))]))
    g_l = b.place(b.component("左支架"), xyz=(100, 60, 40), index=1)
    g_r = b.place(b.component("右支架"), xyz=(100, -60, 40), index=1)
    cam = b.component("相机", [box((24, 24, 24))])
    b.place(cam, parent=g_l, index=1)
    b.place(cam, parent=g_r, index=1)
    L.add_lidar(b, xyz=(0, 0, 80), rpy_deg=(90, 0, 0))
    s = b.build()

    toml_text = MINI + '''
[base]
link = "base_link"
footprint = true
ground = { height_mm = 0.0 }

[[link]]
name = "base_link"
parts = ["底盘"]

[[sensor]]
name = "lidar_link"
parent = "base_link"
part = "MID-360_4_ASM*"
type = "livox_mid360"

[[sensor]]
name = "left_cam_link"
parent = "base_link"
part = { path = ["左支架:1", "相机:1"] }
collision = false
origin = { feature = "part_origin" }
axes = { x = "+X", z = "+Z" }

[[sensor]]
name = "pure_imu_frame"
parent = "base_link"
imu = true
origin = { feature = "point", xyz_mm = [0, 0, 20] }
axes = { x = "+X", z = "+Z" }

[[site]]
name = "tcp_site"
parent = "base_link"
origin = { feature = "point", xyz_mm = [150, 0, 20] }

[[mirror]]
across = "left_right"
from = "left_"
to = "right_"
part_replace = [["左", "右"]]
'''
    m, d = model_of(_sub(tmp_path, "meta"), s, toml_text)
    assert m is not None and not d.has_errors, d.format_text()
    by_name = {k.name: k for k in m.links}

    # 非传感器 link：base_footprint、普通 [[link]]、传感器 extra_frame、[[site]]
    for non_sensor in ("base_footprint", "base_link", "lidar_imu_link", "tcp_site"):
        lk = by_name[non_sensor]
        assert lk.is_sensor is False and lk.sensor_part is None, non_sensor

    # 库传感器
    assert by_name["lidar_link"].is_sensor is True
    assert by_name["lidar_link"].sensor_type == "livox_mid360"
    assert by_name["lidar_link"].sensor_part == "MID-360_4_ASM*"

    # 自定义传感器（带内联表路径 part + collision = false）及镜像出来的传感器
    assert by_name["left_cam_link"].is_sensor is True
    assert by_name["left_cam_link"].sensor_type is None
    assert by_name["left_cam_link"].sensor_part == "左支架:1 / 相机:1"
    assert by_name["left_cam_link"].collision is False

    assert by_name["right_cam_link"].is_sensor is True
    assert by_name["right_cam_link"].sensor_type is None
    assert by_name["right_cam_link"].sensor_part == "右支架:1 / 相机:1"
    assert by_name["right_cam_link"].collision is False

    # 无 part 的纯坐标系 [[sensor]]
    assert by_name["pure_imu_frame"].is_sensor is True
    assert by_name["pure_imu_frame"].sensor_part is None
    assert by_name["pure_imu_frame"].frame_only is True
    assert by_name["pure_imu_frame"].collision is False

    # JSON 序列化 / 反序列化（仅当 is_sensor=True / sensor_part 非 None 时落盘，老 JSON 缺省兼容）
    plan_path = tmp_path / "meta" / "plan.json"
    model_path = tmp_path / "meta" / "model.json"
    model.save_plan(m.plan, plan_path)
    model.save_model(m, model_path)

    raw_model = json.loads(model_path.read_text(encoding="utf-8"))
    raw_links = {entry["name"]: entry for entry in raw_model["links"]}
    assert "is_sensor" not in raw_links["base_link"] and "sensor_part" not in raw_links["base_link"]
    assert "is_sensor" not in raw_links["lidar_imu_link"] and "sensor_part" not in raw_links["lidar_imu_link"]
    assert raw_links["lidar_link"]["is_sensor"] is True
    assert raw_links["lidar_link"]["sensor_part"] == "MID-360_4_ASM*"
    assert raw_links["left_cam_link"]["is_sensor"] is True
    assert raw_links["left_cam_link"]["sensor_part"] == "左支架:1 / 相机:1"
    assert raw_links["pure_imu_frame"]["is_sensor"] is True
    assert "sensor_part" not in raw_links["pure_imu_frame"]

    assert model.load_plan(plan_path) == m.plan
    assert model.load_model(model_path) == m

    # 模拟旧版 JSON（没有 is_sensor 和 sensor_part 键）仍能无损读取
    for entry in raw_model["links"]:
        entry.pop("is_sensor", None)
        entry.pop("sensor_part", None)
    for entry in raw_model["plan"]["links"]:
        entry.pop("is_sensor", None)
        entry.pop("sensor_part", None)
    legacy_path = tmp_path / "meta" / "legacy_model.json"
    legacy_path.write_text(json.dumps(raw_model, ensure_ascii=False), encoding="utf-8")
    loaded_legacy = model.load_model(legacy_path)
    assert all(k.is_sensor is False and k.sensor_part is None for k in loaded_legacy.links)


# ── 4. 维护性与格式守卫（行高 < 950、零行尾空白、零 Tab） ──


@pytest.mark.parametrize("rel_path", OWNED_CORE_FILES)
def test_owned_core_files_formatting_and_line_budget(rel_path):
    p = Path(REPO) / rel_path
    text = p.read_text(encoding="utf-8")
    lines = text.splitlines()
    assert len(lines) < 950, f"{rel_path} 行数 {len(lines)} >= 950"
    assert "\t" not in text, f"{rel_path} 含有 Tab 字符"
    trailing = [idx + 1 for idx, ln in enumerate(lines) if ln != ln.rstrip(" ")]
    assert trailing == [], f"{rel_path} 以下行存在行尾空格: {trailing}"

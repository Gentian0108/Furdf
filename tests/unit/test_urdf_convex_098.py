import json
from pathlib import Path
from types import SimpleNamespace
import xml.etree.ElementTree as ET

import pytest

import furdf
from fakes import coacd_fake
from fakes.scenes import library
from furdf.core import cli, config, decomp, meshfmt, model, pipeline, schema, urdf
from furdf.core.diag import Diagnostics
from furdf.core.model import MeshRef
from furdf.core.vec import Frame, mat4_identity
from helpers.build import cube_dae, model_of
from helpers.urdf_rules import lint_urdf_file, lint_urdf_text
from helpers.voxel import U_CELLS, write_mesh_dae

TOOL = Path(furdf.__file__).resolve().parents[1]
REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("x:1",), False)


def _two_half_probe(cmd, *, cwd=None, timeout=None, tick=None, platform=None, env=None):
    """把输入 OBJ 的包围盒沿 X 轴切成左右两块闭合凸盒，模拟多块 CoACD 凸分解输出（单位米）。"""
    coacd_fake.calls.append(list(cmd))
    args = json.loads(Path(cmd[-2]).read_text(encoding="utf-8"))
    verts, faces = coacd_fake.read_obj(args["obj"])
    lo = [min(v[i] for v in verts) for i in range(3)]
    hi = [max(v[i] for v in verts) for i in range(3)]
    mid_x = (lo[0] + hi[0]) * 0.5
    pieces = []
    for x0, x1 in ((lo[0], mid_x), (mid_x, hi[0])):
        b_lo = [x0, lo[1], lo[2]]
        b_hi = [x1, hi[1], hi[2]]
        box = [[(b_hi, b_lo)[1 - ((n >> (2 - i)) & 1)][i] for i in range(3)] for n in range(8)]
        m3 = (b_hi[0] - b_lo[0]) * (b_hi[1] - b_lo[1]) * (b_hi[2] - b_lo[2])
        pieces.append({"verts": box, "faces": coacd_fake.BOX_FACES, "m3": m3})
    mesh_m3, closed = coacd_fake.volume_and_closed(verts, faces)
    res = {
        "coacd_version": coacd_fake.FAKE_VERSION,
        "mesh_m3": mesh_m3 if closed else None,
        "seconds": 0.01,
        "pieces": pieces,
    }
    Path(cmd[-1]).write_text(json.dumps(res), encoding="utf-8")
    return SimpleNamespace(returncode=0, stdout="", stderr="")


def _arm_work(tmp_path: Path, *, urdf_collision: str | None = "convex", mujoco_enabled: bool = True) -> tuple[Path, list[str]]:
    cfg = library.write_work("arm3", tmp_path)
    txt = cfg.read_text(encoding="utf-8")
    if urdf_collision is not None:
        txt = txt.replace("[robot]\n", f'[robot]\nurdf_collision = "{urdf_collision}"\n', 1)
    if not mujoco_enabled:
        txt += "\n[mujoco]\nenabled = false\n"
    cfg.write_text(txt, encoding="utf-8")
    assert cli.main(["build", "--config", str(cfg), "--until", "urdf"]) == 0
    plan = model.load_plan(tmp_path / "cache" / "build" / "plan.json")
    links = [n for n, refs in plan.meshes.items() if refs]
    for idx, n in enumerate(links):
        cube_dae(tmp_path / "meshes" / f"{n}.dae", center=(100.0 + 15.0 * idx, -20.0 + 5.0 * idx, 250.0 + 10.0 * idx),
                 size=20.0, solid=True)
    return cfg, links


def _run_pipeline(cfg: Path, *, until: str | None = None, force: bool = False) -> tuple[bool, pipeline.BuildContext, list[tuple[str, str]]]:
    pipeline.reset()
    pipeline.register_core_steps()
    log: list[tuple[str, str]] = []
    ctx = pipeline.make_context(cfg, TOOL, False)
    ctx.progress = lambda name, _i, _n, msg: log.append((name, msg))
    ok = pipeline.run_pipeline(ctx, until=until, force=force)
    pipeline.reset()
    return ok, ctx, log


def test_schema_and_config_urdf_collision_validation(tmp_path):
    assert schema.URDF_COLLISIONS == ("visual", "convex")
    assert any(k.name == "urdf_collision" and k.default == "visual" for k in schema.ROBOT_KEYS)

    base_toml = '[robot]\nname = "arm"\nfront = "+X"\nup = "+Z"\n[base]\nlink = "base_link"\n[[link]]\nname = "base_link"\nparts = ["*"]\n'
    p = tmp_path / "robot.toml"
    p.write_text(base_toml, encoding="utf-8")
    d = Diagnostics()
    c0 = config.load_config(p, d)
    assert c0 is not None and not d.has_errors and c0.robot.urdf_collision == "visual"

    for mode in ("visual", "convex"):
        p.write_text(base_toml.replace("[robot]\n", f'[robot]\nurdf_collision = "{mode}"\n', 1), encoding="utf-8")
        d = Diagnostics()
        c = config.load_config(p, d)
        assert c is not None and not d.has_errors and c.robot.urdf_collision == mode

    p.write_text(base_toml.replace("[robot]\n", '[robot]\nurdf_collision = "hull"\n', 1), encoding="utf-8")
    d = Diagnostics()
    assert config.load_config(p, d) is None
    assert [(i.code, i.where) for i in d.items] == [("E108", "robot.urdf_collision")]
    assert d.items[0].candidates == ("visual", "convex") and "visual" in d.items[0].hint and "convex" in d.items[0].hint

    p.write_text(base_toml.replace("[robot]\n", "[robot]\nurdf_collision = true\n", 1), encoding="utf-8")
    d = Diagnostics()
    assert config.load_config(p, d) is None
    assert [(i.code, i.where) for i in d.items] == [("E111", "robot.urdf_collision")]


def test_model_and_resolve_roundtrip_and_default_byte_compatibility(tmp_path):
    s, text, _ = library.arm3()
    (tmp_path / "vis").mkdir()
    (tmp_path / "cvx").mkdir()
    m_vis, d_vis = model_of(tmp_path / "vis", s, text)
    assert m_vis is not None and not d_vis.has_errors
    assert m_vis.plan.urdf_collision == "visual"

    m_cvx, d_cvx = model_of(tmp_path / "cvx", s, text.replace("[robot]\n", '[robot]\nurdf_collision = "convex"\n', 1))
    assert m_cvx is not None and not d_cvx.has_errors
    assert m_cvx.plan.urdf_collision == "convex"

    p_vis = tmp_path / "plan_vis.json"
    p_cvx = tmp_path / "plan_cvx.json"
    model.save_plan(m_vis.plan, p_vis)
    model.save_plan(m_cvx.plan, p_cvx)
    assert p_vis.read_bytes() != p_cvx.read_bytes()
    assert model.load_plan(p_vis).urdf_collision == "visual"
    assert model.load_plan(p_cvx).urdf_collision == "convex"
    assert model.BuildPlan.from_json(m_cvx.plan.to_json()).urdf_collision == "convex"
    raw_no_key = m_cvx.plan.to_json()
    raw_no_key.pop("urdf_collision", None)
    assert model.BuildPlan.from_json(raw_no_key).urdf_collision == "visual"

    for n in ("link1", "link2"):
        m_vis.plan.meshes[n] = [REF]
    assert urdf.urdf_text(m_vis, tmp_path / "out") == urdf.urdf_text(m_vis, tmp_path / "out", pieces={"link1": 2, "link2": 3})


def test_urdf_convex_multi_piece_emission_primitives_and_uri_modes(tmp_path):
    s, text, _ = library.arm3()
    text = text.replace("[robot]\n", '[robot]\nurdf_collision = "convex"\n', 1)
    text = text.replace('name = "link1"\n', 'name = "link1"\ncollision = "box"\n', 1)
    text = text.replace('name = "link3"\n', 'name = "link3"\ncollision = false\n', 1)
    m, d = model_of(tmp_path, s, text)
    assert m is not None, d.format_text()
    out = tmp_path / "out"
    for n in ("base_link", "link1", "link2", "link3"):
        m.plan.meshes[n] = [REF]
        cube_dae(out / "meshes" / f"{n}.dae", center=(20.0, 0.0, 50.0), size=10.0, solid=True)

    pieces = {"base_link": 1, "link1": 4, "link2": 3, "link3": 2}
    xml_txt = urdf.urdf_xml(m, out, pieces=pieces)
    assert xml_txt == urdf.urdf_text(m, out, pieces=pieces)
    assert lint_urdf_text(xml_txt) == []

    doc = urdf.read_urdf(urdf.write_urdf(m, out, pieces=pieces))
    assert doc.has_collision() and doc.has_collision("link2") and not doc.has_collision("link3")
    c_base = doc.link_collisions("base_link")
    assert len(c_base) == 1 and c_base[0].name == "base_link_collision_0"
    assert c_base[0].filename == "meshes/collision/base_link.c0.stl" and c_base[0].scale == (1.0, 1.0, 1.0)

    c_link1 = doc.link_collisions("link1")
    assert len(c_link1) == 1 and c_link1[0].kind == "box"  # 几何原语保持不变

    c_link2 = doc.link_collisions("link2")
    assert [c.name for c in c_link2] == ["link2_collision_0", "link2_collision_1", "link2_collision_2"]
    assert [c.filename for c in c_link2] == [f"meshes/collision/link2.c{i}.stl" for i in range(3)]
    v_link2 = next(v for v in doc.visuals if v.link == "link2")
    for c in c_link2:
        assert c.xyz == v_link2.xyz and c.rpy == v_link2.rpy and c.scale == (1.0, 1.0, 1.0)

    # 缺块或 pieces=None 时回退到单块显示网格 .dae
    doc_fallback = urdf.read_urdf_text(urdf.urdf_xml(m, out, pieces=None))
    assert [c.filename for c in doc_fallback.link_collisions("link2")] == ["meshes/link2.dae"]

    # mesh_uri 三种模式都正确映射到 meshes/collision/<link>.c<i>.stl
    m.plan.mesh_uri = "file"
    doc_file = urdf.read_urdf_text(urdf.urdf_xml(m, out, pieces={"link2": 2}))
    want_prefix = urdf.file_uri(out.resolve() / "meshes" / "collision")
    assert [c.filename for c in doc_file.link_collisions("link2")] == [f"{want_prefix}/link2.c0.stl", f"{want_prefix}/link2.c1.stl"]

    m.plan.mesh_uri = "http://host/robot/meshes/"
    doc_http = urdf.read_urdf_text(urdf.urdf_xml(m, out, pieces={"link2": 2}))
    assert [c.filename for c in doc_http.link_collisions("link2")] == [
        "http://host/robot/meshes/collision/link2.c0.stl",
        "http://host/robot/meshes/collision/link2.c1.stl",
    ]


def _urdf_meter_bboxes(urdf_path: Path) -> dict[str, tuple[tuple[list[float], list[float]], tuple[list[float], list[float]]]]:
    """直接按 URDF XML 规范计算每个 link 在根坐标系（米）下的显示 .dae 包围盒与多凸块 .stl 联合包围盒。"""
    doc = urdf.read_urdf(urdf_path)
    fk_poses = urdf.urdf_fk(doc, {"joint1": 0.35, "joint2": -0.4, "joint3": 0.25})
    root = ET.parse(urdf_path).getroot()
    base = urdf_path.parent
    out = {}
    for link_el in root.findall("link"):
        lname = link_el.get("name") or ""
        vis_el = link_el.find("visual")
        col_els = link_el.findall("collision")
        if vis_el is None or not col_els:
            continue
        pose = fk_poses[lname]

        def transform_pts_m(el: ET.Element) -> list[tuple[float, float, float]]:
            o_el = el.find("origin")
            xyz = tuple(float(x) for x in (o_el.get("xyz", "0 0 0") if o_el is not None else "0 0 0").split())
            rpy = tuple(float(x) for x in (o_el.get("rpy", "0 0 0") if o_el is not None else "0 0 0").split())
            m_el = el.find("geometry/mesh")
            assert m_el is not None
            scale = tuple(float(x) for x in m_el.get("scale", "1 1 1").split())
            mesh_file = base / (m_el.get("filename") or "")
            if mesh_file.suffix.lower() == ".dae":
                raw_verts_m, _ = meshfmt.dae_triangles(mesh_file)
            else:
                recs = meshfmt.read_stl(mesh_file)
                raw_verts_m = [
                    (u[i], u[i + 1], u[i + 2])
                    for u in meshfmt.REC.iter_unpack(recs)
                    for i in (3, 6, 9)
                ]
            T = pose.compose(Frame.from_xyz_rpy(xyz, rpy))
            return [T.point((p[0] * scale[0], p[1] * scale[1], p[2] * scale[2])) for p in raw_verts_m]

        v_pts = transform_pts_m(vis_el)
        c_pts = [pt for c_el in col_els for pt in transform_pts_m(c_el)]
        v_bb = ([min(p[i] for p in v_pts) for i in range(3)], [max(p[i] for p in v_pts) for i in range(3)])
        c_bb = ([min(p[i] for p in c_pts) for i in range(3)], [max(p[i] for p in c_pts) for i in range(3)])
        out[lname] = (v_bb, c_bb)
    return out


def test_stl_to_dae_meter_space_bbox_alignment_under_0_01_mm(tmp_path, monkeypatch):
    coacd_fake.calls.clear()
    monkeypatch.setattr(decomp, "find_coacd", coacd_fake.fake_find)
    monkeypatch.setattr(decomp, "run_probe", _two_half_probe)

    cfg, links = _arm_work(tmp_path, urdf_collision="convex", mujoco_enabled=False)
    ok, ctx, _ = _run_pipeline(cfg)
    assert ok, ctx.diags.format_text()
    assert ctx.convex_pieces == {n: 2 for n in links}

    urdf_path = tmp_path / "arm3.urdf"
    assert lint_urdf_file(urdf_path) == []
    bboxes = _urdf_meter_bboxes(urdf_path)
    assert set(bboxes) == set(links)
    for lname, (v_bb, c_bb) in bboxes.items():
        for axis in range(3):
            d_min_mm = abs(v_bb[0][axis] - c_bb[0][axis]) * 1000.0
            d_max_mm = abs(v_bb[1][axis] - c_bb[1][axis]) * 1000.0
            assert d_min_mm < 0.01, f"{lname} axis {axis} min diff {d_min_mm} mm >= 0.01 mm"
            assert d_max_mm < 0.01, f"{lname} axis {axis} max diff {d_max_mm} mm >= 0.01 mm"


def test_pipeline_convex_urdf_with_mujoco_disabled_and_cached_reruns(tmp_path, monkeypatch):
    coacd_fake.calls.clear()
    monkeypatch.setattr(decomp, "find_coacd", coacd_fake.fake_find)
    monkeypatch.setattr(decomp, "run_probe", _two_half_probe)

    cfg, links = _arm_work(tmp_path, urdf_collision="convex", mujoco_enabled=False)
    ok, ctx, log = _run_pipeline(cfg)
    assert ok, ctx.diags.format_text()
    assert ("decompose", "完成") in log
    assert ctx.convex_pieces == {n: 2 for n in links}
    assert not (tmp_path / "arm3.xml").exists() and not (tmp_path / "scene.xml").exists()
    assert (tmp_path / "arm3_preview.html").is_file()
    for n in links:
        assert (tmp_path / "meshes" / "collision" / f"{n}.c0.stl").is_file()
        assert (tmp_path / "meshes" / "collision" / f"{n}.c1.stl").is_file()
    urdf_path = tmp_path / "arm3.urdf"
    doc = urdf.read_urdf(urdf_path)
    for n in links:
        assert len(doc.link_collisions(n)) == 2

    # 缓存重跑（decompose 跳过）：不重写未变的 URDF，且 ctx.convex_pieces 依然填充
    mtime0 = urdf_path.stat().st_mtime_ns
    ok2, ctx2, log2 = _run_pipeline(cfg)
    assert ok2 and ("decompose", "跳过：输入没变") in log2
    assert ctx2.convex_pieces == {n: 2 for n in links}
    assert urdf_path.stat().st_mtime_ns == mtime0

    # 只删掉 .urdf 再重跑（decompose 仍跳过）：写出的 .urdf 依然是多凸块碰撞
    urdf_path.unlink()
    ok3, ctx3, log3 = _run_pipeline(cfg)
    assert ok3 and ("urdf", "完成") in log3 and ("decompose", "跳过：输入没变") in log3
    assert ctx3.convex_pieces == {n: 2 for n in links}
    doc3 = urdf.read_urdf(urdf_path)
    for n in links:
        assert len(doc3.link_collisions(n)) == 2

    # 删掉其中一个碰撞块 STL：自动补回
    victim = tmp_path / "meshes" / "collision" / f"{links[0]}.c0.stl"
    victim.unlink()
    ok4, ctx4, _ = _run_pipeline(cfg)
    assert ok4 and victim.is_file() and ctx4.convex_pieces == {n: 2 for n in links}

    # 切回 urdf_collision = "visual"（且 mujoco 关着）：URDF 恢复 .dae 碰撞，清理旧碰撞块和 decompose.json
    cfg.write_text(cfg.read_text(encoding="utf-8").replace('urdf_collision = "convex"', 'urdf_collision = "visual"'), encoding="utf-8")
    ok5, ctx5, _ = _run_pipeline(cfg)
    assert ok5 and ctx5.convex_pieces == {}
    assert not (tmp_path / "meshes" / "collision").exists()
    assert not (tmp_path / "cache" / "build" / "decompose.json").exists()
    doc5 = urdf.read_urdf(urdf_path)
    for n in links:
        cols = doc5.link_collisions(n)
        assert len(cols) == 1 and cols[0].filename == f"meshes/{n}.dae"


def test_pipeline_until_urdf_writes_visual_then_full_run_upgrades_to_convex(tmp_path, monkeypatch):
    cfg, links = _arm_work(tmp_path, urdf_collision="convex", mujoco_enabled=False)
    # 即使本机没有 coacd，--until urdf 也照常成功并写出显示网格碰撞体
    monkeypatch.setattr(decomp, "find_coacd", lambda *a, **k: None)
    ok_u, ctx_u, _ = _run_pipeline(cfg, until="urdf", force=True)
    assert ok_u, ctx_u.diags.format_text()
    doc_u = urdf.read_urdf(tmp_path / "arm3.urdf")
    for n in links:
        cols = doc_u.link_collisions(n)
        assert len(cols) == 1 and cols[0].filename == f"meshes/{n}.dae"

    # 装好 coacd 后跑完整流程：升级成凸块碰撞；再次 --until urdf 后不加 force 跑完整流程也能升级回来
    monkeypatch.setattr(decomp, "find_coacd", coacd_fake.fake_find)
    monkeypatch.setattr(decomp, "run_probe", _two_half_probe)
    ok_full, ctx_full, _ = _run_pipeline(cfg)
    assert ok_full and ctx_full.convex_pieces == {n: 2 for n in links}
    assert len(urdf.read_urdf(tmp_path / "arm3.urdf").link_collisions(links[0])) == 2

    assert _run_pipeline(cfg, until="urdf", force=True)[0]
    assert urdf.read_urdf(tmp_path / "arm3.urdf").link_collisions(links[0])[0].filename == f"meshes/{links[0]}.dae"
    ok_resync, ctx_resync, log_resync = _run_pipeline(cfg)
    assert ok_resync and ("decompose", "跳过：输入没变") in log_resync
    assert len(urdf.read_urdf(tmp_path / "arm3.urdf").link_collisions(links[0])) == 2
    assert ctx_resync.convex_pieces == {n: 2 for n in links}


def test_pipeline_roller_wheel_decomposed_for_convex_urdf_while_mjcf_keeps_rollers(tmp_path, monkeypatch):
    coacd_fake.calls.clear()
    monkeypatch.setattr(decomp, "find_coacd", coacd_fake.fake_find)
    monkeypatch.setattr(decomp, "run_probe", _two_half_probe)

    cfg = library.write_work("wheeled", tmp_path)
    txt = cfg.read_text(encoding="utf-8").replace("[robot]\n", '[robot]\nurdf_collision = "convex"\n', 1)
    txt = txt.replace('ground = "lowest_point"', "ground = { height_mm = 2.0 }")
    txt += '\n[[mujoco.wheel]]\nlinks = ["wheel_1", "wheel_2", "wheel_3", "wheel_4"]\nkind = "omni"\nrollers = 8\n'
    cfg.write_text(txt, encoding="utf-8")

    assert _run_pipeline(cfg, until="urdf")[0]
    plan = model.load_plan(tmp_path / "cache" / "build" / "plan.json")
    links = [n for n, refs in plan.meshes.items() if refs]
    assert "wheel_1" in links and "base_link" in links
    for idx, n in enumerate(links):
        cube_dae(tmp_path / "meshes" / f"{n}.dae", center=(10.0 * idx, 0.0, 30.0), size=16.0, solid=True)

    ok, ctx, _ = _run_pipeline(cfg)
    assert ok and "E901" not in ctx.diags.codes(), ctx.diags.format_text()
    assert ctx.convex_pieces["wheel_1"] == 2 and ctx.convex_pieces["base_link"] == 2
    assert (tmp_path / "meshes" / "collision" / "wheel_1.c0.stl").is_file()
    assert (tmp_path / "meshes" / "collision" / "wheel_1.c1.stl").is_file()

    doc = urdf.read_urdf(tmp_path / "wheeled.urdf")
    assert [c.filename for c in doc.link_collisions("wheel_1")] == [
        "meshes/collision/wheel_1.c0.stl",
        "meshes/collision/wheel_1.c1.stl",
    ]
    mj_xml = (tmp_path / "wheeled.xml").read_text(encoding="utf-8")
    assert 'name="wheel_1.r0"' in mj_xml and 'collision/wheel_1.c0.stl' not in mj_xml
    assert 'collision/base_link.c0.stl' in mj_xml


@pytest.mark.real_coacd
def test_real_coacd_u_shape_convex_urdf_pipeline(tmp_path):
    pytest.importorskip("coacd")
    cfg, links = _arm_work(tmp_path, urdf_collision="convex", mujoco_enabled=False)
    write_mesh_dae(tmp_path / "meshes" / f"{links[0]}.dae", U_CELLS, size=10.0)
    ok, ctx, _ = _run_pipeline(cfg)
    assert ok, ctx.diags.format_text()
    assert ctx.convex_pieces[links[0]] >= 2
    urdf_path = tmp_path / "arm3.urdf"
    assert lint_urdf_file(urdf_path) == []
    bboxes = _urdf_meter_bboxes(urdf_path)
    v_bb, c_bb = bboxes[links[0]]
    for axis in range(3):
        assert abs(v_bb[0][axis] - c_bb[0][axis]) * 1000.0 < 0.01
        assert abs(v_bb[1][axis] - c_bb[1][axis]) * 1000.0 < 0.01

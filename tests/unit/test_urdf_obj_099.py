"""Unit tests for v0.9.9 multi-material Wavefront .obj + .mtl visual export and URDF visual_ext='obj'."""
from __future__ import annotations

import math
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path, PureWindowsPath

import pytest

from fakes.scenes import library
from furdf.core import meshfmt, urdf
from furdf.core.model import MeshRef
from furdf.core.vec import Vec, mat4_identity
from helpers.build import CUBE_TRIS, cube_dae, model_of
from helpers.urdf_rules import lint_urdf_file, lint_urdf_text

REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("part:1",), False)


def _bbox(verts: list[Vec]) -> tuple[Vec, Vec]:
    lo = (min(v[0] for v in verts), min(v[1] for v in verts), min(v[2] for v in verts))
    hi = (max(v[0] for v in verts), max(v[1] for v in verts), max(v[2] for v in verts))
    return lo, hi


def _box_batch(center_mm: Vec, size_mm: float) -> tuple[list[Vec], list[Vec], list[tuple[tuple[int, int], tuple[int, int], tuple[int, int]]]]:
    h = size_mm * 0.5
    pts = [(center_mm[0] + sx, center_mm[1] + sy, center_mm[2] + sz) for sx in (-h, h) for sy in (-h, h) for sz in (-h, h)]
    face_norms: list[Vec] = [(-1.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, -1.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, -1.0), (0.0, 0.0, 1.0)]
    tris = []
    for idx, (a, b, c) in enumerate(CUBE_TRIS):
        ni = idx // 2
        tris.append(((a, ni), (b, ni), (c, ni)))
    return pts, face_norms, tris


def test_multipart_daewriter_to_colored_obj_and_mtl_roundtrip(tmp_path: Path) -> None:
    nested = tmp_path / "输出 目录" / "meshes"
    nested.mkdir(parents=True)
    dae_path = nested / "arm_link.dae"

    c_red = (0.85, 0.18, 0.12, 1.0)
    c_green = (0.15, 0.72, 0.35, 1.0)
    c_glass = (0.20, 0.60, 0.92, 0.65)

    with meshfmt.DaeWriter(dae_path, c_red, 0.001) as w:
        p0, n0, t0 = _box_batch((0.0, 0.0, 0.0), 20.0)
        p1, n1, t1 = _box_batch((20.0, 0.0, 0.0), 20.0)  # shares boundary x = +10 mm (0.01 m) vertices & normals with box 0
        p2, n2, t2 = _box_batch((0.0, 35.0, -15.0), 14.0)
        w.add(p0, n0, t0, rgba=c_red)
        w.add(p1, n1, t1, rgba=c_green)
        w.add(p2, n2, t2, rgba=c_glass)
        assert w.close() == 36

    dae_verts, dae_tris = meshfmt.dae_triangles(dae_path)
    assert len(dae_tris) == 36

    c_verts, c_norms, c_groups = meshfmt.dae_colored_meshes(dae_path)
    assert meshfmt.read_dae_colored(dae_path) == (c_verts, c_norms, c_groups)
    assert [g[0] for g in c_groups] == [pytest.approx(c_red), pytest.approx(c_green), pytest.approx(c_glass)]
    assert [len(g[1]) for g in c_groups] == [12, 12, 12]

    obj_path, mtl_path, tri_count = meshfmt.dae_to_colored_obj(dae_path)
    assert obj_path == nested / "arm_link.obj"
    assert mtl_path == nested / "arm_link.mtl"
    assert tri_count == 36
    assert obj_path.is_file() and mtl_path.is_file()

    obj_lines = obj_path.read_text(encoding="utf-8").splitlines()
    mtllib_lines = [ln for ln in obj_lines if ln.startswith("mtllib ")]
    assert mtllib_lines == ["mtllib arm_link.mtl"]
    assert "/" not in mtllib_lines[0] and "\\" not in mtllib_lines[0]

    v_lines = [ln for ln in obj_lines if ln.startswith("v ")]
    vn_lines = [ln for ln in obj_lines if ln.startswith("vn ")]
    usemtl_lines = [ln for ln in obj_lines if ln.startswith("usemtl ")]
    f_lines = [ln for ln in obj_lines if ln.startswith("f ")]

    # 3 boxes have 24 raw vertices, 4 shared on x = 0.01 plane -> 20 unique vertices; 6 unique axis normals
    assert len(v_lines) == 20
    assert len(vn_lines) == 6
    assert usemtl_lines == ["usemtl mat_0", "usemtl mat_1", "usemtl mat_2"]
    assert len(f_lines) == 36
    for fl in f_lines:
        parts = fl.split()[1:]
        assert len(parts) == 3
        for corner in parts:
            assert "//" in corner
            vi_s, ni_s = corner.split("//")
            assert 1 <= int(vi_s) <= len(v_lines)
            assert 1 <= int(ni_s) <= len(vn_lines)

    mtl_text = mtl_path.read_text(encoding="utf-8")
    for idx, (r, g, b, a) in enumerate((c_red, c_green, c_glass)):
        assert f"newmtl mat_{idx}\n" in mtl_text
        assert f"Kd {r:.6g} {g:.6g} {b:.6g}\n" in mtl_text
        assert f"d {a:.6g}\n" in mtl_text
    assert mtl_text.count("Ka 0.1 0.1 0.1\n") == 3
    assert mtl_text.count("Ks 0.15 0.15 0.15\n") == 3
    assert mtl_text.count("Ns 32.0\n") == 3
    assert mtl_text.count("illum 2\n") == 3

    r_verts, r_norms, r_groups = meshfmt.read_obj_materials(obj_path)
    assert len(r_verts) == 20 and len(r_norms) == 6
    assert [g[0] for g in r_groups] == [pytest.approx(c_red), pytest.approx(c_green), pytest.approx(c_glass)]
    assert [len(g[1]) for g in r_groups] == [12, 12, 12]

    dae_lo, dae_hi = _bbox(dae_verts)
    obj_lo, obj_hi = _bbox(r_verts)
    for axis in range(3):
        assert abs(dae_lo[axis] - obj_lo[axis]) < 1e-6
        assert abs(dae_hi[axis] - obj_hi[axis]) < 1e-6


def test_polylist_missing_normals_default_rgba_and_node_transforms(tmp_path: Path) -> None:
    # COLLADA .dae with <unit meter="0.001"/>, <node><translate>, <polylist> (1 quad + 1 triangle), NO normals, and NO material color
    dae_xml = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="millimeter" meter="0.001"/><up_axis>Z_UP</up_axis></asset>
  <library_geometries>
    <geometry id="g0" name="g0">
      <mesh>
        <source id="p0">
          <float_array id="p0-a" count="15">0 0 0 100 0 0 100 200 0 0 200 0 50 100 50</float_array>
          <technique_common><accessor source="#p0-a" count="5" stride="3"/></technique_common>
        </source>
        <vertices id="v0"><input semantic="POSITION" source="#p0"/></vertices>
        <polylist count="2">
          <input semantic="VERTEX" source="#v0" offset="0"/>
          <vcount>4 3</vcount>
          <p>0 1 2 3 0 1 4</p>
        </polylist>
      </mesh>
    </geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="s"><node id="n"><translate>10 -20 30</translate><instance_geometry url="#g0"/></node></visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#s"/></scene>
</COLLADA>
"""
    dae_path = tmp_path / "poly_no_mat.dae"
    dae_path.write_text(dae_xml, encoding="utf-8")

    obj_path, mtl_path, tri_count = meshfmt.dae_to_colored_obj(dae_path, tmp_path / "sub" / "custom.obj")
    assert tri_count == 3  # quad (2 tris) + triangle (1 tri)
    assert obj_path.read_text(encoding="utf-8").splitlines()[0] == "mtllib custom.mtl"

    verts, norms, groups = meshfmt.read_obj_materials(obj_path)
    assert len(groups) == 1
    assert groups[0][0] == pytest.approx((0.75, 0.75, 0.75, 1.0))
    assert len(groups[0][1]) == 3
    for nv in norms:
        assert math.hypot(nv[0], nv[1], nv[2]) == pytest.approx(1.0, abs=1e-6)
    # First two triangles lie on XY plane -> normal +Z = (0, 0, 1)
    (_, n0), _, _ = groups[0][1][0]
    assert norms[n0] == pytest.approx((0.0, 0.0, 1.0), abs=1e-6)

    lo, hi = _bbox(verts)
    assert lo == pytest.approx((0.010, -0.020, 0.030), abs=1e-7)
    assert hi == pytest.approx((0.110, 0.180, 0.080), abs=1e-7)
    assert mtl_path.is_file()


def test_write_colored_obj_compacts_unused_and_preserves_legacy_write_obj(tmp_path: Path) -> None:
    verts = [(99.0, 99.0, 99.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (-88.0, 0.0, 0.0)]
    obj_c = tmp_path / "colored.obj"
    assert meshfmt.write_colored_obj(obj_c, verts, [], [((0.4, 0.5, 0.6, 1.0), [(1, 2, 3)])]) == 1
    rv, rn, rg = meshfmt.read_obj_materials(obj_c)
    assert rv == [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0)]
    assert rn == [(0.0, 0.0, 1.0)]
    assert len(rg) == 1 and rg[0][0] == pytest.approx((0.4, 0.5, 0.6, 1.0))

    # Rejects non-bare mtllib path
    bad_obj = tmp_path / "bad.obj"
    bad_obj.write_text("mtllib meshes/colored.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nf 1 2 3\n", encoding="utf-8")
    with pytest.raises(ValueError, match="bad.obj"):
        meshfmt.read_obj_materials(bad_obj)

    # Legacy geometry-only write_obj remains 100% unchanged (v and f only, no mtllib/vn/usemtl)
    plain_obj = tmp_path / "plain.obj"
    assert meshfmt.write_obj(plain_obj, verts, [(1, 2, 3)]) == 1
    plain_text = plain_obj.read_text(encoding="utf-8")
    assert "mtllib" not in plain_text and "vn " not in plain_text and "usemtl" not in plain_text
    assert "f 1 2 3\n" in plain_text


def test_urdf_visual_ext_obj_across_uri_modes_convex_collision_and_byte_identity(tmp_path: Path) -> None:
    s, text, _ = library.arm3()
    (tmp_path / "d0").mkdir()
    m_default, d0 = model_of(tmp_path / "d0", s, text)
    assert m_default is not None, d0.format_text()
    out_def = tmp_path / "out_def"
    for link_name in ("base_link", "link1", "link2", "link3"):
        m_default.plan.meshes[link_name] = [REF]
        dae_p = cube_dae(out_def / "meshes" / f"{link_name}.dae", center=(25.0, -10.0, 40.0), size=16.0, solid=True)
        meshfmt.dae_to_colored_obj(dae_p)

    # 1. Default write_urdf / urdf_text / urdf_xml / mesh_uri are 100% byte-for-byte identical
    assert urdf.mesh_uri(m_default, "base_link", out_def) == "meshes/base_link.dae"
    assert urdf.mesh_uri(m_default, "base_link", out_def, ext="obj") == "meshes/base_link.obj"
    txt_implicit = urdf.urdf_text(m_default, out_def)
    txt_explicit = urdf.urdf_text(m_default, out_def, visual_ext="dae")
    xml_implicit = urdf.urdf_xml(m_default, out_def)
    p_dae = urdf.write_urdf(m_default, out_def)
    assert p_dae == out_def / "arm3.urdf"
    assert txt_implicit == txt_explicit == xml_implicit
    assert p_dae.read_bytes() == txt_implicit.encode("utf-8")
    assert 'filename="meshes/base_link.dae"' in txt_implicit
    assert '<material name="furdf_base_link">' in txt_implicit

    # 2. visual_ext="obj" with default visual_colors="cad" and urdf_collision="visual"
    p_isaac_vis = urdf.write_urdf(m_default, out_def, visual_ext="obj", filename="arm3_isaac.urdf")
    assert p_isaac_vis == out_def / "arm3_isaac.urdf"
    assert lint_urdf_file(p_isaac_vis) == []
    isaac_vis_txt = p_isaac_vis.read_text(encoding="utf-8")
    assert ".dae" not in isaac_vis_txt
    assert "<material" not in isaac_vis_txt  # CAD .obj+.mtl colors unhindered by single-color override
    doc_dae = urdf.read_urdf(p_dae)
    doc_isaac_vis = urdf.read_urdf(p_isaac_vis)
    assert [v.filename for v in doc_isaac_vis.visuals] == [f"meshes/{n}.obj" for n in ("base_link", "link1", "link2", "link3")]
    assert all(v.scale == (1.0, 1.0, 1.0) for v in doc_isaac_vis.visuals)
    assert [c.filename for c in doc_isaac_vis.collisions] == [f"meshes/{n}.obj" for n in ("base_link", "link1", "link2", "link3")]

    rows, skipped = urdf.compare_meshes(doc_dae, doc_isaac_vis, p_dae, p_isaac_vis)
    assert skipped == [] and len(rows) == 4
    assert max(r["d_center_mm"] for r in rows) < 1e-3  # < 1e-6 m
    assert max(r["d_size_mm"] for r in rows) < 1e-3    # < 1e-6 m

    # When visual_colors == "links", link-level <material> IS emitted even for visual_ext="obj"
    m_default.plan.visual_colors = "links"
    links_obj_txt = urdf.urdf_text(m_default, out_def, visual_ext="obj")
    assert '<material name="furdf_base_link">' in links_obj_txt
    assert lint_urdf_text(links_obj_txt) == []

    # 3. visual_ext="obj" + urdf_collision="convex" across all 3 mesh_uri modes ("relative", "file", custom package URI)
    text_cvx = text.replace("[robot]\n", '[robot]\nurdf_collision = "convex"\n', 1)
    text_cvx = text_cvx.replace('name = "link3"\n', 'name = "link3"\ncollision = "box"\n', 1)
    (tmp_path / "cvx").mkdir()
    m_cvx, d_cvx = model_of(tmp_path / "cvx", s, text_cvx)
    assert m_cvx is not None, d_cvx.format_text()
    out_cvx = tmp_path / "out_cvx"
    shutil.copytree(out_def / "meshes", out_cvx / "meshes")
    # Verify primitive fitting also works when only .obj is present (remove link3.dae to exercise .obj fallback)
    (out_cvx / "meshes" / "link3.dae").unlink()
    for link_name in ("base_link", "link1", "link2", "link3"):
        m_cvx.plan.meshes[link_name] = [REF]
    pieces = {"base_link": 1, "link1": 2, "link2": 3}

    for mode in ("relative", "file", "package://arm_description/meshes"):
        m_cvx.plan.mesh_uri = mode
        p_out = urdf.write_urdf(m_cvx, out_cvx, pieces=pieces, visual_ext="obj", filename="arm_isaac.urdf")
        assert p_out == out_cvx / "arm_isaac.urdf"
        assert lint_urdf_file(p_out) == []
        raw_xml = p_out.read_text(encoding="utf-8")
        assert ET.fromstring(raw_xml.encode("utf-8")).get("name") == "arm3"
        assert ".dae" not in raw_xml and "<material" not in raw_xml

        doc = urdf.read_urdf(p_out)
        if mode == "relative":
            want_vis_prefix = "meshes"
        elif mode == "file":
            want_vis_prefix = urdf.file_uri(out_cvx.resolve() / "meshes")
        else:
            want_vis_prefix = "package://arm_description/meshes"

        assert [v.filename for v in doc.visuals] == [f"{want_vis_prefix}/{n}.obj" for n in ("base_link", "link1", "link2", "link3")]
        assert [c.filename for c in doc.link_collisions("link2")] == [f"{want_vis_prefix}/collision/link2.c{i}.stl" for i in range(3)]
        assert [c.kind for c in doc.link_collisions("link3")] == ["box"]

    assert urdf.file_uri(PureWindowsPath("C:/Isaac/robot/meshes/arm_link.obj")) == "file:///C:/Isaac/robot/meshes/arm_link.obj"
    with pytest.raises(ValueError, match="visual_ext"):
        urdf.urdf_text(m_default, out_def, visual_ext="stl")


def test_dae_3comp_color_polygons_mirrored_node_and_error_reporting(tmp_path: Path) -> None:
    dae_xml = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="cm" meter="0.01"/><up_axis>Z_UP</up_axis></asset>
  <library_effects>
    <effect id="fx0"><profile_COMMON><technique sid="common"><phong>
      <diffuse><color>0.3 0.5 0.7</color></diffuse>
    </phong></technique></profile_COMMON></effect>
  </library_effects>
  <library_materials>
    <material id="m0"><instance_effect url="#fx0"/></material>
  </library_materials>
  <library_geometries>
    <geometry id="g0"><mesh>
      <source id="pos"><float_array id="pos-a" count="9">0 0 0 10 0 0 0 20 0</float_array></source>
      <source id="nrm"><float_array id="nrm-a" count="9">0 0 1 0 0 1 0 0 1</float_array></source>
      <vertices id="vtx"><input semantic="POSITION" source="#pos"/><input semantic="NORMAL" source="#nrm"/></vertices>
      <polygons material="sym0" count="1">
        <input semantic="VERTEX" source="#vtx" offset="0"/>
        <p>0 1 2</p>
      </polygons>
    </mesh></geometry>
  </library_geometries>
  <library_visual_scenes>
    <visual_scene id="s"><node id="n">
      <scale>-1 1 1</scale>
      <instance_geometry url="#g0">
        <bind_material><technique_common><instance_material symbol="sym0" target="#m0"/></technique_common></bind_material>
      </instance_geometry>
    </node></visual_scene>
  </library_visual_scenes>
  <scene><instance_visual_scene url="#s"/></scene>
</COLLADA>
"""
    p = tmp_path / "mirrored.dae"
    p.write_text(dae_xml, encoding="utf-8")
    obj_p, mtl_p, n_tris = meshfmt.dae_to_colored_obj(p)
    assert n_tris == 1 and obj_p.is_file() and mtl_p.is_file()
    verts, norms, groups = meshfmt.read_obj_materials(obj_p)
    assert groups[0][0] == pytest.approx((0.3, 0.5, 0.7, 1.0))
    assert _bbox(verts) == (pytest.approx((-0.10, 0.0, 0.0)), pytest.approx((0.0, 0.20, 0.0)))
    assert norms == [pytest.approx((0.0, 0.0, 1.0))]
    # Mirrored X reversed (0, 1, 2) -> (0, 2, 1) so outward winding matches +Z normal
    (v0, _), (v1, _), (v2, _) = groups[0][1][0]
    ux, uy = verts[v1][0] - verts[v0][0], verts[v1][1] - verts[v0][1]
    vx, vy = verts[v2][0] - verts[v0][0], verts[v2][1] - verts[v0][1]
    assert ux * vy - uy * vx > 0.0

    with pytest.raises(ValueError, match="missing.dae"):
        meshfmt.dae_colored_meshes(tmp_path / "missing.dae")


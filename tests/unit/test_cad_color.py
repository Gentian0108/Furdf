from __future__ import annotations

import copy
from dataclasses import dataclass
import xml.etree.ElementTree as ET

import pytest

from fakes.adsk import build, core
from fakes.adsk.samples import demo, five
from fakes.scenes import library
from fakes.scenes.builder import SceneBuilder, box
from furdf.core import meshfmt, meshplan, structure
from furdf.core.diag import Diagnostics, FurdfError
from furdf.core.meshfmt import DaeWriter, dae_material_groups, dae_text_arrays, dae_triangles, read_dae_positions
from furdf.core.vec import Mat4
from helpers.build import plan_of
from helpers.structs import assert_structure_close


@pytest.fixture
def scan(fake_adsk):
    fake_adsk()
    from furdf.fusion import scan as mod
    return mod


def test_fake_appearance_surface_matches_real_fusion_api():
    api = build.real_api_dir()
    if api is None:
        pytest.skip("本机未安装 Fusion，跳过真接口核对")
    assert build.missing_in_real_api(api) == []


def test_fake_appearance_objects_are_strict_and_readonly(fake_adsk):
    d = demo()
    d["components"]["c1"]["bodies"][0]["color"] = [0.2, 0.4, 0.6, 1.0]
    d["instances"][1]["color"] = [0.8, 0.2, 0.2, 1.0]
    design = build.design_from_dict(d)
    fake_adsk(design)
    occ = design.rootComponent.occurrences.item(0)
    body = occ.component.bRepBodies.item(0)
    assert occ.appearance is not None and body.appearance is not None
    with pytest.raises(build.FakeReadOnlyError):
        occ.appearance = None
    with pytest.raises(build.FakeReadOnlyError):
        body.appearance = None
    col = core.Color.create(51, 102, 153, 255)
    assert col.getColor() == (True, 51, 102, 153, 255)
    cp = core.ColorProperty("surface_albedo", col, name="Albedo")
    props = core.Properties([cp])
    app = core.Appearance("Anodized", [cp])
    assert core.Color.cast(col) is col and core.Color.cast(cp) is None
    assert core.ColorProperty.cast(cp) is cp and core.Property.cast(cp) is cp
    assert core.Properties.cast(props) is props and core.Appearance.cast(app) is app
    assert props.count == 1 and props.item(0) is cp and props.itemById("surface_albedo") is cp and props.itemByName("Albedo") is cp
    for obj in (col, cp, props, app):
        with pytest.raises(AttributeError):
            setattr(obj, "noSuchAttr", 1)


def test_scan_extracts_body_and_occurrence_colors_and_prioritizes_albedo(scan):
    d = five()
    # k0 底板：无颜色；k1 实体 0：黑铝；k1 实体 1：白壳；k2 螺钉：银色，其中实例 3（螺钉:2）覆盖为红色阳极氧化
    black = [round(25 / 255, 4), round(25 / 255, 4), round(30 / 255, 4), 1.0]
    white = [round(240 / 255, 4), round(240 / 255, 4), round(242 / 255, 4), 1.0]
    silver = [round(192 / 255, 4), round(195 / 255, 4), round(200 / 255, 4), 1.0]
    red_override = [round(220 / 255, 4), round(40 / 255, 4), round(40 / 255, 4), round(200 / 255, 4)]
    d["components"]["c1"]["bodies"][0]["color"] = black
    d["components"]["c1"]["bodies"][1]["color"] = white
    d["components"]["c2"]["bodies"][0]["color"] = silver
    d["instances"][3]["color"] = red_override

    design = build.design_from_dict(d)
    got = scan.scan_design(design, design.parentDocument)
    assert_structure_close(got, d)

    by_key = {c["key"]: c for c in got["components"].values()}
    assert "color" not in by_key["k0"]["bodies"][0]
    assert by_key["k1"]["bodies"][0]["color"] == pytest.approx(black)
    assert by_key["k1"]["bodies"][1]["color"] == pytest.approx(white)
    assert by_key["k2"]["bodies"][0]["color"] == pytest.approx(silver)

    by_path = {tuple(i["path"]): i for i in got["instances"]}
    assert "color" not in by_path[("螺钉:1",)]
    assert by_path[("螺钉:2",)]["color"] == pytest.approx(red_override)
    assert "color" not in by_path[("支架:1",)]

    s = structure.loads(got)
    id_of = {i.path: i.id for i in s.instances}
    assert s.part_color(id_of[("螺钉:1",)], 0) == tuple(silver)
    assert s.part_color(id_of[("螺钉:2",)], 0) == tuple(red_override)
    assert s.part_color(id_of[("支架:1",)], 0) == tuple(black)
    assert s.part_color(id_of[("支架:1",)], 1) == tuple(white)
    assert s.part_color(0, 0) is None


def test_scan_appearance_property_priority_and_material_fallback(scan):
    sb = SceneBuilder("colors")
    c1 = sb.component("件1", [box((10, 10, 10), material="铝合金"), box((8, 8, 8), name="件2", material="ABS")])
    c2 = sb.component("件3", [box((6, 6, 6), material="铜"), box((4, 4, 4), name="件4", material="坏件")])
    sb.place(c1)
    sb.place(c2)
    design = build.design_from_dict(sb.to_dict())

    occs = list(design.rootComponent.occurrences)
    b10, b11 = list(occs[0].component.bRepBodies)
    b20, b21 = list(occs[1].component.bRepBodies)

    # b10：同时含非颜色属性、次级颜色和 opaque_albedo -> 优先取 opaque_albedo
    app_prio = core.Appearance("Paint", [
        core.Property("roughness", "Roughness"),
        core.ColorProperty("emission_color", core.Color.create(10, 20, 30, 255)),
        core.ColorProperty("metal_f0", core.Color.create(100, 100, 100, 255)),
        core.ColorProperty("opaque_albedo", core.Color.create(204, 51, 25, 255)),
    ])
    object.__setattr__(b10, "_appearance", app_prio)

    # b11：body.appearance 没有 ColorProperty（未上色），回退到 body.material.appearance（用自定义非标准 ID 的首个非空 ColorProperty）
    object.__setattr__(b11, "_appearance", core.Appearance("Empty", [core.Property("ior", "IOR")]))
    object.__setattr__(b11, "_mat_appearance", core.Appearance("ABS_Mat", [
        core.ColorProperty("custom_tint", None, values=[core.Color.create(51, 153, 204, 128)], has_multiple_values=True),
    ]))

    # b20：body.appearance 抛异常，回退到 body.material.appearance 的 metal_f0
    object.__setattr__(b20, "_appearance", lambda: (_ for _ in ()).throw(RuntimeError("no body appearance")))
    object.__setattr__(b20, "_mat_appearance", core.Appearance("Copper", [
        core.ColorProperty("metal_f0", core.Color.create(184, 115, 51, 255)),
    ]))

    # b21：各种损坏（越界 RGB、抛异常）-> 安全回退为无颜色，绝不中断扫描
    object.__setattr__(b21, "_appearance", core.Appearance("Bad", [
        core.ColorProperty("surface_albedo", core.Color.create(999, -5, 0, 255)),
    ]))
    object.__setattr__(b21, "_mat_appearance", lambda: (_ for _ in ()).throw(RuntimeError("bad mat appearance")))
    object.__setattr__(occs[1], "_appearance", lambda: (_ for _ in ()).throw(RuntimeError("bad occ appearance")))

    got = scan.scan_design(design, design.parentDocument)
    by_name = {c["name"]: c["bodies"] for c in got["components"].values()}
    assert by_name["件1"][0]["color"] == [0.8, 0.2, 0.098, 1.0]
    assert by_name["件1"][1]["color"] == [0.2, 0.6, 0.8, 0.502]
    assert by_name["件3"][0]["color"] == [0.7216, 0.451, 0.2, 1.0]
    assert "color" not in by_name["件3"][1]
    assert all("color" not in i for i in got["instances"])


def test_structure_color_roundtrip_and_backward_compatibility(tmp_path):
    sb = SceneBuilder("compat")
    c = sb.component("支架", [box((20, 20, 20))])
    sb.place(c)
    sb.place(c, xyz=(50, 0, 0))
    old = sb.to_dict()

    # 旧版 structure.json 没有 color 键：加载后默认 None，dumps 不多出 color 键
    s_old = structure.loads(old)
    assert s_old.components[c].bodies[0].color is None
    assert all(i.color is None for i in s_old.instances)
    assert structure.dumps(s_old) == old

    # 显式 color: None 同样兼容
    with_null = copy.deepcopy(old)
    with_null["components"][c]["bodies"][0]["color"] = None
    with_null["instances"][1]["color"] = None
    assert structure.dumps(structure.loads(with_null)) == old

    # 带实体颜色和实例覆盖颜色的完整往返
    colored = copy.deepcopy(old)
    colored["components"][c]["bodies"][0]["color"] = [0.15, 0.16, 0.18, 1.0]
    colored["instances"][2]["color"] = [0.85, 0.1, 0.1, 1.0]
    s = structure.loads(colored)
    assert s.part_color(1, 0) == (0.15, 0.16, 0.18, 1.0)
    assert s.part_color(2, 0) == (0.85, 0.1, 0.1, 1.0)
    assert s.to_dict() == colored
    p = tmp_path / "structure.json"
    structure.save(s, p)
    assert structure.load(p).to_dict() == colored

    # 非法颜色值报 E701
    for bad_col in ([1.0, 0.0, 0.0], [1.2, 0.0, 0.0, 1.0], [-0.01, 0.0, 0.0, 1.0], [True, 0.0, 0.0, 1.0], "red"):
        bad = copy.deepcopy(old)
        bad["components"][c]["bodies"][0]["color"] = bad_col
        with pytest.raises(FurdfError) as exc:
            structure.loads(bad)
        assert exc.value.diagnostics.codes() == ["E701"]


def test_plan_meshes_populates_meshref_color_when_field_exists(tmp_path, monkeypatch):
    b, text, _ = library.SCENES["wheeled"]()
    b.write_cache(tmp_path / "cache")
    raw = b.to_dict()
    # 给轮毂设银色、给第 3 组轮毂实例覆盖蓝色
    for comp in raw["components"].values():
        if comp["name"] == "轮毂":
            comp["bodies"][0]["color"] = [0.75, 0.75, 0.78, 1.0]
    for inst in raw["instances"]:
        if inst["path"] == ["轮组:3", "轮毂:1"]:
            inst["color"] = [0.1, 0.3, 0.9, 1.0]
    s = structure.loads(raw)
    r, d = plan_of(tmp_path, s, text)
    man = meshplan.load_manifest(tmp_path / "cache" / "meshes", d)

    # 独立分支：当前 MeshRef 无论是否已有 color 字段都能正常运行
    pm_default = meshplan.plan_meshes(s, r.owner, man, r.ground_targets, Diagnostics())
    assert len(pm_default["wheel_1"]) == 3 and len(pm_default["wheel_3"]) == 3

    # 模拟 @sim-pose 合入带 color 字段的 MeshRef：自动填入 part_color
    @dataclass
    class MeshRefWithColor:
        key: str
        body: int
        file: str
        unit_mm: float
        transform: Mat4
        mirrored: bool
        instance_path: tuple[str, ...]
        ground: bool
        color: tuple[float, float, float, float] | None = None

    monkeypatch.setattr(meshplan, "MeshRef", MeshRefWithColor)
    pm = meshplan.plan_meshes(s, r.owner, man, r.ground_targets, Diagnostics())
    assert pm["base_link"][0].color is None
    hub1 = next(m for m in pm["wheel_1"] if m.instance_path == ("轮组:1", "轮毂:1"))
    hub3 = next(m for m in pm["wheel_3"] if m.instance_path == ("轮组:3", "轮毂:1"))
    roller1 = next(m for m in pm["wheel_1"] if m.instance_path != ("轮组:1", "轮毂:1"))
    assert hub1.color == (0.75, 0.75, 0.78, 1.0)
    assert hub3.color == (0.1, 0.3, 0.9, 1.0)
    assert roller1.color is None


def test_daewriter_single_and_multi_material_roundtrip(tmp_path):
    # 1. 多次 add 传相同颜色：保持干净的单材质结构（effect id="fx", material id="mat"）
    single_p = tmp_path / "single.dae"
    c_black = (0.12, 0.12, 0.14, 1.0)
    with DaeWriter(single_p, (0.7, 0.7, 0.7, 1.0), 0.001) as w:
        w.add([(0, 0, 0), (10, 0, 0), (0, 10, 0)], [(0, 0, 1)], [((0, 0), (1, 0), (2, 0))], rgba=c_black)
        w.add([(0, 0, 5), (10, 0, 5), (0, 10, 5)], [(0, 0, 1)], [((0, 0), (1, 0), (2, 0))], rgba=c_black)
        assert w.close() == 2
    ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    s_root = ET.fromstring(single_p.read_text(encoding="utf-8"))
    assert [e.get("id") for e in s_root.findall("c:library_effects/c:effect", ns)] == ["fx"]
    assert [m.get("id") for m in s_root.findall("c:library_materials/c:material", ns)] == ["mat"]
    assert len(s_root.findall(".//c:triangles", ns)) == 1
    assert dae_material_groups(single_p) == [(c_black, slice(0, 2))]
    assert dae_text_arrays(single_p)[3] == c_black
    assert len(dae_triangles(single_p)[1]) == 2

    # 2. 多颜色（黑支架 2 面 + 银螺钉 1 面 + 白外壳 2 面 + 第二件黑支架 1 面归并到 mat_0）
    multi_p = tmp_path / "multi.dae"
    c_silver = (0.78, 0.8, 0.82, 1.0)
    c_white = (0.94, 0.94, 0.95, 1.0)
    with DaeWriter(multi_p, c_black, 0.001) as w:
        # 批次 0：黑支架（2 个三角形）
        w.add([(0, 0, 0), (100, 0, 0), (100, 100, 0), (0, 100, 0)], [(0, 0, 1)],
              [((0, 0), (1, 0), (2, 0)), ((0, 0), (2, 0), (3, 0))], rgba=c_black)
        # 批次 1：银螺钉（1 个三角形）
        w.add([(10, 10, 20), (20, 10, 20), (10, 20, 20)], [(0, 0, 1)],
              [((0, 0), (1, 0), (2, 0))], rgba=c_silver)
        # 批次 2：白外壳（2 个三角形）
        w.add([(0, 0, 50), (80, 0, 50), (80, 80, 50), (0, 80, 50)], [(0, 0, -1)],
              [((0, 0), (2, 0), (1, 0)), ((0, 0), (3, 0), (2, 0))], rgba=c_white)
        # 批次 3：又一件黑支架（1 个三角形，归并进 mat_0）
        w.add([(30, 30, 10), (40, 30, 10), (30, 40, 10)], [(0, 0, 1)],
              [((0, 0), (1, 0), (2, 0))], rgba=c_black)
        assert w.close() == 6

    m_root = ET.fromstring(multi_p.read_text(encoding="utf-8"))
    assert [e.get("id") for e in m_root.findall("c:library_effects/c:effect", ns)] == ["fx_0", "fx_1", "fx_2"]
    assert [m.get("id") for m in m_root.findall("c:library_materials/c:material", ns)] == ["mat_0", "mat_1", "mat_2"]
    tri_els = m_root.findall(".//c:triangles", ns)
    assert [(t.get("material"), int(t.get("count"))) for t in tri_els] == [("mat_0", 3), ("mat_1", 1), ("mat_2", 2)]
    binds = m_root.findall(".//c:instance_material", ns)
    assert [(b.get("symbol"), b.get("target")) for b in binds] == [("mat_0", "#mat_0"), ("mat_1", "#mat_1"), ("mat_2", "#mat_2")]

    groups = dae_material_groups(multi_p)
    assert groups == [(c_black, slice(0, 3)), (c_silver, slice(3, 4)), (c_white, slice(4, 6))]

    pos, nrm, idx, first_col, unit = dae_text_arrays(multi_p)
    assert first_col == c_black and unit == 1.0
    assert len(idx.split()) == 6 * 6
    verts, tris = dae_triangles(multi_p)
    assert len(verts) == 14 and len(tris) == 6
    # 核对每个材质分片里的三角形顶点确实落在该子零件的 z 平面（米）
    for z_m, sl in ((0.0, slice(0, 2)), (0.01, slice(2, 3)), (0.02, slice(3, 4)), (0.05, slice(4, 6))):
        for a, b, c in tris[sl]:
            assert verts[a][2] == pytest.approx(z_m)
            assert verts[b][2] == pytest.approx(z_m)
            assert verts[c][2] == pytest.approx(z_m)

    pts_mm = read_dae_positions(multi_p)
    assert len(pts_mm) == 14 and pts_mm[1] == pytest.approx((100.0, 0.0, 0.0))

    # 非法 rgba 自动中止并清理临时文件
    bad_p = tmp_path / "bad.dae"
    with pytest.raises(ValueError), DaeWriter(bad_p, c_black, 0.001) as w:
        w.add([(0, 0, 0), (1, 0, 0), (0, 1, 0)], [(0, 0, 1)], [((0, 0), (1, 0), (2, 0))], rgba=(1.0, 0.0))  # type: ignore[arg-type]
    assert not bad_p.exists() and not list(tmp_path.glob("bad.dae*"))

    with pytest.raises(ValueError, match="missing.dae"):
        dae_material_groups(tmp_path / "missing.dae")


def test_new_cad_color_test_files_specify_utf8_encoding():
    from pathlib import Path
    from unit.test_guards import calls_without_encoding
    repo = Path(__file__).resolve().parents[2]
    for rel in ("tests/unit/test_cad_color.py", "tests/blender/test_cad_color_blender.py"):
        p = repo / rel
        if p.is_file():
            assert calls_without_encoding(p) == [], rel

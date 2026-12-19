import copy

import pytest
from fakes.adsk import build
from fakes.scenes import library
from fakes.scenes.builder import SceneBuilder, box
from fakes.adsk.samples import demo
from furdf.core import structure
from helpers.structs import assert_structure_close

I4 = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]


@pytest.fixture
def scan(fake_adsk):
    fake_adsk()
    from furdf.fusion import scan as mod
    return mod


def run(scan, d, **kw):
    design = build.design_from_dict(d, **kw)
    return scan.scan_design(design, design.parentDocument), design


def body1(d):
    comp = next(c for c in d["components"].values() if c["key"] == "k1")
    return comp["bodies"][0]


def many_faces(n_cyl, n_plane):
    d = demo()
    b = d["components"]["c1"]["bodies"][0]
    b["cylinders"] = [{"radius": float(r), "origin": [5, 10, 0], "axis": [0, 0, 1], "t_min": 0.0, "t_max": 30.0, "area": 1.0}
                      for r in range(1, n_cyl + 1)]
    b["planes"] = [{"origin": [5, 10, 0], "normal": [0, 0, -1], "area": float(a)} for a in range(1, n_plane + 1)]
    return d


@pytest.mark.parametrize("scene", ["arm3", "wheeled", "messy", "gantry"])
@pytest.mark.parametrize("method", ["edges", "param_v"])
def test_library_scenes_round_trip(scan, monkeypatch, scene, method):
    monkeypatch.setattr(scan, "CYL_RANGE_METHOD", method)
    want = structure.dumps(getattr(library, scene)()[0])
    got, design = run(scan, want)
    assert_structure_close(got, want)                      # 含嵌套和镜像的实例、隐藏、带 \x7f 的名字、拆成两半的圆柱、朝里的平面法向
    assert set(design.fake.face_reads.values()) <= {1}     # 同一个组件引用多少次，几何都只扫一遍


def test_deep_nesting_is_not_cut(scan):                    # 旧脚本只扫到深度 3，这里 6 层都要在
    b = SceneBuilder("六层"); parent = 0
    for k in range(1, 7):
        bodies = [box((10, 20, 30), center=(1, 2, 3))] if k == 6 else []
        parent = b.place(b.component(f"层{k}", bodies), parent=parent, xyz=(10, 0, 0), rpy_deg=(0, 0, 90), index=1)
    got, _ = run(scan, b.to_dict())
    names = [f"层{k}:1" for k in range(1, 7)]
    assert [i["name"] for i in got["instances"]] == ["", *names]
    deepest = got["instances"][-1]
    assert deepest["path"] == names and len(deepest["path"]) == 6
    # 每层在父实例坐标里平移 (10, 0, 0)、绕 z 转 90°：6 层共转 540°（= 180°），原点依次 (10,0)(10,10)(0,10)(0,0)(10,0)(10,10)
    assert deepest["transform"] == pytest.approx([-1, 0, 0, 10, 0, -1, 0, 10, 0, 0, 1, 0, 0, 0, 0, 1], abs=1e-9)
    body = got["components"][deepest["component"]]["bodies"][0]
    assert [*body["bbox"][0], *body["bbox"][1]] == pytest.approx([-4, -8, -12, 6, 12, 18], abs=1e-9)   # 组件局部：中心 (1,2,3) ± (5,10,15)


def test_demo_comes_back_in_mm(scan):
    got, _ = run(scan, demo())
    assert_structure_close(got, demo())
    assert (got["format"], got["version"]) == ("furdf.structure", 2)
    assert got["instances"][1]["transform"] == pytest.approx([0, -1, 0, 100, 1, 0, 0, 0, 0, 0, 1, 50, 0, 0, 0, 1])
    b = body1(got)
    assert [*b["bbox"][1]] == pytest.approx([10, 20, 30]) and b["truncated"] is False
    c = b["cylinders"][0]
    assert (c["radius"], c["t_min"], c["t_max"], c["area"]) == pytest.approx((5.0, 0.0, 30.0, 942.4778))
    assert c["origin"] == pytest.approx([5, 10, 0]) and c["axis"] == pytest.approx([0, 0, 1])
    p = b["planes"][0]
    assert p["area"] == pytest.approx(200.0) and p["normal"] == pytest.approx([0, 0, -1])
    assert got["document"] == {"name": "demo", "saved": True, "dirty": False, "data_id": "urn:fake:1", "version_number": 12,
                               "fingerprint": structure.fingerprint(got), "default_material": None, "physics": None}
    structure.loads(got)


def test_caps_keep_the_largest_and_flag_truncated(scan):
    got, _ = run(scan, many_faces(70, 33))
    assert [c["radius"] for c in body1(got)["cylinders"]] == pytest.approx(list(range(70, 6, -1)))
    assert [p["area"] for p in body1(got)["planes"]] == pytest.approx(list(range(33, 1, -1)))
    assert body1(got)["truncated"] is True


def test_exactly_at_the_caps_is_not_truncated(scan):
    got, _ = run(scan, many_faces(64, 32))
    b = body1(got)
    assert (len(b["cylinders"]), len(b["planes"]), b["truncated"]) == (64, 32, False)


def test_same_radius_is_ordered_by_area(scan):
    d = demo()
    b = d["components"]["c1"]["bodies"][0]
    b["cylinders"] = [{"radius": 5.0, "origin": [5, 10, 0], "axis": [0, 0, 1], "t_min": 0.0, "t_max": 30.0, "area": 100.0},
                      {"radius": 5.0, "origin": [9, 9, 0], "axis": [0, 0, 1], "t_min": 0.0, "t_max": 30.0, "area": 300.0}]
    got, _ = run(scan, d)
    assert [c["area"] for c in body1(got)["cylinders"]] == pytest.approx([300.0, 100.0])


def test_visibility_including_the_bodies_folder(scan):
    d = demo()
    d["components"]["c2"] = {"key": "k2", "revision": "r2", "name": "盖板", "bodies": [dict(copy.deepcopy(d["components"]["c1"]["bodies"][0]), index=0)]}
    d["instances"][1]["visible"] = False
    d["instances"][1]["effective_visible"] = False
    d["instances"].append({"id": 2, "parent": 1, "component": "c2", "name": "盖板:1", "path": ["支架:1", "盖板:1"], "transform": list(I4),
                           "mirrored": False, "visible": True, "effective_visible": False})
    design = build.design_from_dict(d)
    design.fake.bodies_folder_off = {"k2"}
    got = scan.scan_design(design, design.parentDocument)
    by_name = {i["name"]: i for i in got["instances"]}
    assert (by_name["支架:1"]["visible"], by_name["支架:1"]["effective_visible"]) == (False, False)
    assert (by_name["盖板:1"]["visible"], by_name["盖板:1"]["effective_visible"]) == (True, False)
    k2 = next(c for c in got["components"].values() if c["key"] == "k2")
    assert k2["bodies"][0]["visible"] is False


def test_root_bodies_and_instance_zero(scan):
    d = demo()
    d["components"]["c0"]["bodies"] = [dict(copy.deepcopy(d["components"]["c1"]["bodies"][0]), index=0)]
    got, _ = run(scan, d)
    i0 = got["instances"][0]
    assert (i0["id"], i0["parent"], i0["component"], i0["name"], i0["path"]) == (0, None, "c0", "", [])
    assert i0["transform"] == I4
    assert (i0["mirrored"], i0["visible"], i0["effective_visible"]) == (False, True, True)
    assert got["components"]["c0"]["key"] == "k0" and len(got["components"]["c0"]["bodies"]) == 1
    assert [i["id"] for i in got["instances"]] == [0, 1] and got["instances"][1]["parent"] == 0


def test_unsaved_or_dirty_document(scan, monkeypatch):
    got, design = run(scan, demo(), saved=False, dirty=True)
    doc = got["document"]
    assert (doc["saved"], doc["dirty"], doc["data_id"], doc["version_number"]) == (False, True, None, None)
    assert scan.same_saved_version(demo()["document"], design.parentDocument) is False

    def boom(self):
        raise RuntimeError("no data file")
    design2 = build.design_from_dict(demo(), saved=False, dirty=True)
    monkeypatch.setattr(type(design2.parentDocument), "dataFile", property(boom))
    got2 = scan.scan_design(design2, design2.parentDocument)
    assert got2["document"] == doc | {"fingerprint": got2["document"]["fingerprint"]}


def test_same_saved_version(scan):
    design = build.design_from_dict(demo())
    cur = design.parentDocument
    old = demo()["document"]
    assert scan.same_saved_version(old, cur) is True
    assert scan.same_saved_version(dict(old, version_number=11), cur) is False
    assert scan.same_saved_version(dict(old, dirty=True), cur) is False
    assert scan.same_saved_version(None, cur) is False
    dirty = build.design_from_dict(demo(), dirty=True)
    assert scan.same_saved_version(old, dirty.parentDocument) is False


def test_phys_comes_back_in_mm(scan):
    b = SceneBuilder("t"); c = b.component("块", [box((10, 20, 30), center=(5, 7, -3), density_g_cm3=1.24, material="PLA")])
    b.place(c, xyz=(100, 0, 0), rpy_deg=(0, 0, 90)); b.place(c, xyz=(-100, 0, 0), mirror="x")
    want = b.to_dict(); got, _design = run(scan, want)
    assert_structure_close(got, want)
    ph = got["components"][c]["bodies"][0]["phys"]
    assert ph["material"] == "PLA" and all(abs(v) > 0.01 for v in ph["inertia"][3:])     # 三个积项都不是零，符号和 ×100 换算由往返固定


def test_phys_read_failure_is_null_and_scan_goes_on(scan):
    b = SceneBuilder("t"); c = b.component("块", [box((10, 10, 10)), box((5, 5, 5), name="实体2")]); b.place(c)
    want = b.to_dict(); want["components"][c]["bodies"][0]["phys"] = None
    got, _design = run(scan, want)
    assert got["components"][c]["bodies"][0]["phys"] is None and got["components"][c]["bodies"][1]["phys"] is not None


def test_unreadable_material_keeps_the_physical_properties(scan):
    b = SceneBuilder("t"); c = b.component("块", [box((10, 10, 10))]); b.place(c)
    want = b.to_dict(); want["components"][c]["bodies"][0]["phys"]["material"] = None      # 假 Fusion 读 material 会抛异常
    got, _design = run(scan, want)
    ph = got["components"][c]["bodies"][0]["phys"]
    assert ph is not None and ph["material"] is None and ph["mass_kg"] == pytest.approx(1000 * 7.85e-6) and ph["volume_mm3"] == pytest.approx(1000.0)


def test_document_default_material_and_physics(scan):
    b = SceneBuilder("t"); c = b.component("块", [box((10, 10, 10))]); b.place(c)
    b.set_physics(0.00785, (0.0, 0.0, 0.0), (0.13, 0.17, 0.21, -0.011, 0.007, -0.003))
    got, _design = run(scan, b.to_dict())
    assert got["document"]["default_material"] == "钢" and got["document"]["physics"]["mass_kg"] == pytest.approx(0.00785)
    assert got["document"]["physics"]["inertia"] == pytest.approx([0.13, 0.17, 0.21, -0.011, 0.007, -0.003])
    want = b.to_dict(); want["document"]["physics"] = None; want["document"]["default_material"] = None
    got, _design = run(scan, want)
    assert got["document"]["physics"] is None and got["document"]["default_material"] is None


def test_timings_record_phys_seconds(scan):
    b = SceneBuilder("t"); c = b.component("块", [box((10, 10, 10))]); b.place(c)
    design = build.design_from_dict(b.to_dict()); timings = {}
    scan.scan_design(design, design.parentDocument, timings)
    assert timings["phys_s"] >= 0.0

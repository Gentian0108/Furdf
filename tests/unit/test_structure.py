import copy
import math

import pytest
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import mass, structure, vec
from furdf.core.diag import FurdfError
from furdf.core.structure import Cylinder, Target
from helpers.geom import near


def scene():
    sb = SceneBuilder("台架")
    base = sb.component("底座", [box((200, 100, 20), center=(0, 0, 10))])
    arm = sb.component("臂", [box((100, 20, 20), center=(50, 0, 0)), cyl(8, 30, axis="y", name="销", split=True)])
    tip = sb.component("爪", [box((10, 10, 40), center=(0, 0, 20), name="指", visible=False)])
    sb.place(base)
    i_arm = sb.place(arm, xyz=(0, 0, 20), rpy_deg=(0, 0, 90))
    sb.place(tip, parent=i_arm, xyz=(100, 0, 0), rpy_deg=(0, 90, 0))
    sb.place(arm, xyz=(0, 0, 60), mirror="x")
    return sb


def test_builder_primitives():
    b = box((10, 20, 30), center=(5, 0, 0))
    assert b["bbox"] == [[0, -10, -15], [10, 10, 15]] and b["cylinders"] == [] and len(b["planes"]) == 6
    assert b["planes"][0] == {"origin": [10, 0, 0], "normal": [1, 0, 0], "area": 600} and b["planes"][5]["normal"] == [0, 0, -1]
    c = cyl(8, 30, axis="y", split=True)
    assert c["bbox"] == [[-8, -15, -8], [8, 15, 8]] and len(c["cylinders"]) == 2 and [p["origin"] for p in c["planes"]] == [[0, 15, 0], [0, -15, 0]]
    assert c["cylinders"][0] == {"radius": 8, "origin": [0, 0, 0], "axis": [0, 1, 0], "t_min": -15, "t_max": 15, "area": pytest.approx(math.pi * 8 * 30)}
    sb = SceneBuilder("s")
    k = sb.component("件", [b])
    hidden = sb.place(k, visible=False)
    child = sb.place(k, parent=hidden, index=7)
    s = sb.build()
    assert s.instances[child].name == "件:7" and s.instances[child].visible and not s.instances[child].effective_visible


def test_tree_queries():
    s = scene().build()
    assert [i.name for i in s.instances] == ["", "底座:1", "臂:1", "爪:1", "臂:2"]
    assert s.instances[3].path == ("臂:1", "爪:1") and s.depth(3) == 2 and s.depth(0) == 0
    assert s.children(0) == [1, 2, 4] and s.descendants(2) == [2, 3] and s.descendants(2, include_self=False) == [3]
    assert s.ancestors(3) == [2, 0] and s.comp_name(4) == "臂" and s.component_of(3).name == "爪"
    assert s.leaves(2) == [Target(2, 0), Target(2, 1), Target(3, 0)]
    assert [i.mirrored for i in s.instances] == [False, False, False, False, True]


def test_local_bbox_with_rotated_child_and_hidden_body():
    s = scene().build()
    lo, hi = s.local_bbox(Target(2, None))
    assert near(lo, (-8, -15, -10)) and near(hi, (140, 15, 10))
    assert near(s.local_bbox(Target(2, None), visible_only=True)[1], (100, 15, 10))
    assert near(s.size(Target(2, None)), (148, 30, 20))
    assert near(s.bbox_center(Target(2, None)), (0, 66, 20))
    assert near(s.local_bbox(Target(2, 1))[0], (-8, -15, -8)) and near(s.bbox_center(Target(2, 1)), (0, 0, 20))
    assert near(s.local_bbox(Target(0, None))[1], (100, 140, 70)) and SceneBuilder("空").build().local_bbox(Target(0, None)) is None
    sb = SceneBuilder("藏"); hid = sb.place(sb.component("壳"), visible=False)  # 目标自己隐藏、子实例里的实体可见：visible_only 仍有包围盒
    sb.place(sb.component("芯", [box((4, 4, 4))]), parent=hid)
    assert near(sb.build().local_bbox(Target(hid, None), visible_only=True)[1], (2, 2, 2))


def test_mirrored_instance_geometry():
    s = scene().build()
    f = s.frame(4)
    assert near(f.origin, (0, 0, 60)) and near(f.x, (-1, 0, 0)) and near(f.y, (0, 1, 0))
    assert near(s.bbox_center(Target(4, None)), (-46, 0, 60))
    c = s.cylinders(Target(4, None))[0]
    assert near(c.origin, (0, 0, 60)) and near(c.axis, (0, 1, 0)) and (c.t_min, c.t_max) == (-15, 15)
    px = s.planes(Target(4, 0))[0]
    assert near(px.origin, (-100, 0, 60)) and near(px.normal, (-1, 0, 0)) and px.area == 400


def test_split_cylinder_merges_and_transforms():
    s = scene().build()
    assert len(s.cylinders(Target(2, None), merged=False)) == 2
    (c,) = s.cylinders(Target(2, None))
    assert c.radius == 8 and near(c.origin, (0, 0, 20)) and near(c.axis, (-1, 0, 0))
    assert (c.t_min, c.t_max) == (-15, 15) and c.area == pytest.approx(2 * math.pi * 8 * 30)


def test_merge_cylinders_tolerances_flipped_axis_shifted_origin():
    tilted = vec.norm((0.0, math.sin(math.radians(0.02)), math.cos(math.radians(0.02))))
    a = Cylinder(5.0, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.0, 10.0, 100.0)
    b = Cylinder(5.004, (0.0, 0.0, 30.0), (0.0, 0.0, -1.0), 5.0, 12.0, 50.0)
    c = Cylinder(5.0, (0.02, 0.0, 0.0), (0.0, 0.0, 1.0), 0.0, 10.0, 70.0)
    d = Cylinder(5.02, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.0, 10.0, 60.0)
    e = Cylinder(5.0, (0.0, 0.0, 0.0), tilted, 0.0, 10.0, 40.0)
    out = structure.merge_cylinders([a, b, c, d, e])
    assert out[1:] == [c, d, e]
    assert out[0] == Cylinder(5.0, (0.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.0, 25.0, 150.0)


def test_dumps_loads_roundtrip_and_format_check():
    data = scene().to_dict()
    assert (data["format"], data["version"], data["instances"][0]["path"]) == ("furdf.structure", 2, [])
    assert structure.dumps(structure.loads(data)) == data
    no_instances = {k: v for k, v in data.items() if k != "instances"}
    for bad in [dict(data, format="furdf.plan"), dict(data, version=1), no_instances, [], dict(data, instances=data["instances"][1:])]:
        with pytest.raises(FurdfError) as e:
            structure.loads(bad)
        assert e.value.diagnostics.codes() == ["E701"]


def test_save_load_utf8(tmp_path):
    p = tmp_path / "中文 目录" / "structure.json"
    p.parent.mkdir()
    structure.save(scene().build(), p)
    assert "底座" in p.read_bytes().decode("utf-8")
    assert structure.dumps(structure.load(p)) == scene().to_dict()
    with pytest.raises(FurdfError) as e:
        structure.load(tmp_path / "没有.json")
    assert e.value.diagnostics.codes() == ["E702"]
    bad = tmp_path / "bad.json"; bad.write_bytes(b"\xff\xfe\x00bad")  # 不是 UTF-8
    with pytest.raises(FurdfError) as e:
        structure.load(bad)
    assert e.value.diagnostics.codes() == ["E701"] and "不是 UTF-8" in e.value.diagnostics.items[0].message
    (tmp_path / "dir.json").mkdir()  # 读一个文件夹：IsADirectoryError
    with pytest.raises(FurdfError) as e:
        structure.load(tmp_path / "dir.json")
    assert e.value.diagnostics.codes() == ["E702"] and "读不了结构清单" in e.value.diagnostics.items[0].message


def test_fingerprint():
    data = scene().to_dict()
    fp = structure.fingerprint(data)
    assert len(fp) == 40 and fp == data["document"]["fingerprint"] == structure.fingerprint(scene().to_dict())
    a, b, c, d, e = (copy.deepcopy(data) for _ in range(5))
    a["instances"][1]["transform"][3] += 0.00004  # 不到 4 位小数：不变
    b["instances"][1]["transform"][3] += 0.001
    c["instances"][1]["transform"][1] = -0.0  # −0.0 和 0.0 一样
    d["document"]["name"] = "别的名字"  # 文档信息不参与
    e["components"]["c1"]["name"] = "底座2"
    assert [structure.fingerprint(x) == fp for x in (a, b, c, d, e)] == [True, False, True, True, False]
    tiny = {"components": {"c1": {"name": "轮", "bodies": [{}, {}]}, "c0": {"name": "总装", "bodies": []}},
            "instances": [{"path": [], "transform": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]},
                          {"path": ["轮:1"], "transform": [1, 0, 0, 12.34567, 0, 1, 0, -0.00001, 0, 0, 1, 0, 0, 0, 0, 1]}]}
    assert structure.fingerprint(tiny) == "c4bc335b5d9f5cfabebdf538135cac503a71d38e"


def _one_box_scene():
    b = SceneBuilder("t")
    c = b.component("块", [box((10, 20, 30), center=(5, 0, 0)), box((10, 10, 10), solid=False, name="面"), box((10, 10, 10), density_g_cm3=0, name="零密度")])
    b.place(c)
    return b, c


def test_phys_is_read_and_written():
    b, c = _one_box_scene(); s = b.build()
    ph = s.components[c].bodies[0].phys; m = 6000 * 7.85e-6
    assert (ph.solid, ph.material, ph.density_g_cm3) == (True, "钢", 7.85) and ph.volume_mm3 == pytest.approx(6000.0)
    assert ph.props.mass_kg == pytest.approx(m) and ph.props.com == pytest.approx((5.0, 0.0, 0.0))
    assert ph.props.inertia == pytest.approx(mass.parallel(mass.box_inertia(m, (10, 20, 30)), m, (5, 0, 0)))
    face, zero = s.components[c].bodies[1].phys, s.components[c].bodies[2].phys
    assert not face.solid and face.volume_mm3 == 0 and face.props.mass_kg == 0
    assert zero.solid and zero.volume_mm3 == pytest.approx(1000.0) and zero.props == structure.MassProps(0.0, (0.0, 0.0, 0.0), (0.0,) * 6)
    d = structure.dumps(s)
    assert d["version"] == 2 and d["document"]["default_material"] == "钢" and d["document"]["physics"] is None
    assert structure.dumps(structure.loads(d)) == d


def test_phys_and_physics_may_be_null():
    b, c = _one_box_scene(); b.set_physics(1.0, (1.0, 2.0, 3.0), (1.0, 2.0, 3.0, 0.0, 0.0, 0.0))
    d = b.to_dict(); d["components"][c]["bodies"][0]["phys"] = None; d["document"]["default_material"] = None
    s = structure.loads(d)
    assert s.components[c].bodies[0].phys is None and s.document.default_material is None
    assert s.document.physics == structure.MassProps(1.0, (1.0, 2.0, 3.0), (1.0, 2.0, 3.0, 0.0, 0.0, 0.0))


def test_version_1_structure_is_e701_with_rescan_hint():         # Review Focus 5
    d = SceneBuilder("t").to_dict(); d["version"] = 1
    with pytest.raises(FurdfError) as e:
        structure.loads(d)
    item = e.value.diagnostics.items[0]
    assert e.value.diagnostics.codes() == ["E701"] and "版本 2" in item.message and "否（只生成填写材料）" in item.hint and "质量" in item.hint


@pytest.mark.parametrize("drop", ["phys", "default_material", "physics"])
def test_version_2_requires_the_new_keys(drop):
    b, c = _one_box_scene(); d = b.to_dict()
    if drop == "phys":
        del d["components"][c]["bodies"][0]["phys"]
    else:
        del d["document"][drop]
    with pytest.raises(FurdfError) as e:
        structure.loads(d)
    assert e.value.diagnostics.codes() == ["E701"]


def test_fingerprint_ignores_phys():
    b, c = _one_box_scene(); d = b.to_dict(); before = structure.fingerprint(d)
    d["components"][c]["bodies"][0]["phys"]["mass_kg"] = 99.0
    assert structure.fingerprint(d) == before


def test_largest_cylinders_prefilter_matches_full_merge(monkeypatch):
    sb = SceneBuilder("筛")
    small = [cyl(1.5 + 1.5 * k / 199, 10, center=(k * 5.0, 0, 0), name=f"s{k}") for k in range(200)]
    big_bodies = [
        *small[:100],
        cyl(20.004, 10, axis="z", center=(0, 0, 5), name="half_a"),
        cyl(19.997, 10, axis="z", center=(0, 0, -5), name="half_b"),
        cyl(19.996, 10, axis="z", center=(100, 0, 0), name="tie"),
        *small[100:],
    ]
    stair_bodies = [
        *small[:100],
        cyl(19.991, 10, axis="z", center=(0, 0, 5), name="w"),
        cyl(20.000, 10, axis="z", center=(0, 0, -5), name="c_top"),
        cyl(19.969, 10, axis="z", center=(100, 0, 0), name="z"),
        cyl(19.978, 10, axis="z", center=(100, 0, 10), name="x"),
        cyl(19.982, 10, axis="z", center=(100, 0, 20), name="y"),
        *small[100:],
    ]
    sb.place(sb.component("大件", big_bodies))
    sb.place(sb.component("无圆柱", [box((10, 10, 10))]))
    sb.place(sb.component("阶梯", stair_bodies))
    s = sb.build()

    def full_ref(target):
        full = sorted(structure.merge_cylinders(s.cylinders(target, merged=False)), key=lambda c: -c.radius)
        return [c for c in full if full[0].radius - c.radius < structure.TIE_TOL]

    ref = full_ref(Target(1, None))
    stair_ref = full_ref(Target(3, None))
    assert len(ref) == 2
    assert [c.radius for c in stair_ref] == [19.991, 19.982]

    real = structure.merge_cylinders
    seen = []

    def spy(cyls):
        seen.append(len(cyls))
        return real(cyls)

    monkeypatch.setattr(structure, "merge_cylinders", spy)
    assert s.largest_cylinders(Target(1, None)) == ref
    assert len(seen) == 1 and seen[0] <= 4
    assert s.largest_cylinders(Target(2, None)) == []
    assert len(seen) == 1
    assert s.largest_cylinders(Target(3, None)) == stair_ref
    assert seen == [3, 5]

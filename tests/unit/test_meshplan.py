import dataclasses
import json
import math
import pytest
from fakes.scenes import library as L
from fakes.scenes.builder import box
from furdf.core import structure
from furdf.core.diag import Diagnostics
from furdf.core.meshfmt import read_stl, stl_bbox, stl_tri_count
from furdf.core.meshplan import PALETTE, MeshEntry, assign_colors, check_cache, decimate_tolerance, load_manifest, plan_meshes
from furdf.core.model import LinkModel
from furdf.core.vec import Frame, mat4_apply, mat4_det3
from helpers.build import near, plan_of, signed_volume

def test_write_cache(tmp_path):
    b, _, _ = L.SCENES["wheeled"](); b.write_cache(tmp_path / "cache"); m = tmp_path / "cache" / "meshes"; d = Diagnostics()
    exp = json.loads((m / "export.json").read_text(encoding="utf-8"))
    assert exp["complete"] is True and exp["count"] == 3 and exp["fingerprint"] == structure.load(tmp_path / "cache" / "structure.json").document.fingerprint
    man = load_manifest(m, d)
    assert [e.file for e in man] == ["00001.stl", "00002.stl", "00003.stl"] and not d.codes()  # 底盘、轮毂、滚子：重复件只导一次
    hub = read_stl(m / "00002.stl"); lo, hi = stl_bbox(hub)
    assert stl_tri_count(hub) == 4 * 48 - 4 == man[1].tri and near(lo, (-15, -50, -50), 1e-4) and near(hi, (15, 50, 50), 1e-4)
    assert signed_volume(hub) == pytest.approx(0.5 * 48 * 50 ** 2 * math.sin(2 * math.pi / 48) * 30, rel=1e-5)  # 234947.146；为正 = 绕向朝外
    assert stl_tri_count(read_stl(m / "00001.stl")) == 12 and signed_volume(read_stl(m / "00001.stl")) == pytest.approx(300 * 400 * 60, rel=1e-6)

def test_plan_meshes_wheeled(tmp_path):
    b, text, _ = L.SCENES["wheeled"](); b.write_cache(tmp_path / "cache"); s = b.build()
    r, d = plan_of(tmp_path, s, text); man = load_manifest(tmp_path / "cache" / "meshes", d)
    pm = plan_meshes(s, r.owner, man, r.ground_targets, d)
    assert {k: len(v) for k, v in pm.items()} == {"base_link": 1, "wheel_1": 3, "wheel_2": 3, "wheel_3": 3, "wheel_4": 3}
    assert [m.mirrored for m in pm["wheel_1"]] == [False] * 3 and [m.mirrored for m in pm["wheel_3"]] == [True] * 3
    assert sorted({m.file for m in pm["wheel_3"]}) == ["00002.stl", "00003.stl"] and all(m.ground for v in pm.values() for m in v)
    hub3 = pm["wheel_3"][0]
    assert hub3.instance_path == ("轮组:3", "轮毂:1") and near(mat4_apply(hub3.transform, (15, 0, 0)), (-185, -150, 60), 1e-9) and mat4_det3(hub3.transform) < 0
    only = plan_meshes(s, r.owner, man, {k for k, v in r.owner.items() if v == "wheel_1"}, d)  # lowest_of 的情形
    assert sum(m.ground for v in only.values() for m in v) == 3 and not d.has_errors
    d2 = Diagnostics(); plan_meshes(s, r.owner, man[:-1], None, d2)
    assert d2.codes() == ["E707"] and len(d2.items[0].candidates) == 8  # 8 个滚子实例都缺网格

def test_incomplete_or_stale_cache(tmp_path):
    b, _, _ = L.SCENES["gripper"](); c = tmp_path / "cache"; b.write_cache(c); m = c / "meshes"; s = b.build()
    d = Diagnostics(); man = load_manifest(m, d)
    assert check_cache(m, man, s, 0.1, d) and not d.codes()
    assert not check_cache(m, man, s, 0.02, d) and d.codes() == ["E707"]  # 配置要 0.02，缓存本身就占了 0.02：精度不够
    b.place(b.component("Extra", [box((5, 5, 5))]), xyz=(0, 0, 99)); d = Diagnostics()  # Review Focus 5：CAD 改了，只重新生成了结构清单
    assert not check_cache(m, man, b.build(), 0.1, d) and d.codes() == ["E703"]
    exp = json.loads((m / "export.json").read_text(encoding="utf-8")); exp["complete"] = False
    (m / "export.json").write_text(json.dumps(exp), encoding="utf-8"); d = Diagnostics()
    assert load_manifest(m, d) is None and d.codes() == ["E707"]  # 导出中途断了
    (m / "export.json").unlink(); d = Diagnostics()
    assert load_manifest(m, d) is None and d.codes() == ["E707"]
    for raw in (b"{oops", b"\xff\xfe\x00", b"[]"):  # 坏 JSON、非 UTF-8、不是对象：都是 E707，不抛异常
        (m / "export.json").write_bytes(raw); d = Diagnostics()
        assert load_manifest(m, d) is None and d.codes() == ["E707"]
    exp["complete"] = True; (m / "export.json").write_text(json.dumps(exp), encoding="utf-8"); good = (m / "manifest.jsonl").read_bytes()
    for raw in (b'{"key": "k"}\n', b"\xff\n", b"not json\n"):  # 清单行缺字段、非 UTF-8、不是 JSON
        (m / "manifest.jsonl").write_bytes(raw); d = Diagnostics()
        assert load_manifest(m, d) is None and d.codes() == ["E707"]
    (m / "manifest.jsonl").write_bytes(good); assert load_manifest(m, Diagnostics()) is not None

def test_zero_triangle_entry_is_skipped_with_W704(tmp_path):
    b, text, _ = L.SCENES["wheeled"](); b.write_cache(tmp_path / "cache"); s = b.build(); m = tmp_path / "cache" / "meshes"
    rows = (m / "manifest.jsonl").read_text(encoding="utf-8").splitlines(); e = json.loads(rows[0]); e["tri"] = 0  # 底盘导不出网格
    (m / "manifest.jsonl").write_text("\n".join([json.dumps(e, ensure_ascii=False)] + rows[1:]) + "\n", encoding="utf-8")
    (m / "00001.stl").write_bytes(b"\0" * 84)  # 84 字节的空 STL
    r, d = plan_of(tmp_path, s, text); pm = plan_meshes(s, r.owner, load_manifest(m, d), r.ground_targets, d)
    w = [i for i in d.items if i.code == "W704"]
    assert "base_link" not in pm and len(pm["wheel_1"]) == 3 and "E707" not in d.codes()
    assert len(w) == 1 and w[0].where == "" and any("底盘" in c for c in w[0].candidates)
    assert "失败" in w[0].message and "隐藏" not in w[0].message

def test_hidden_zero_triangle_entry_says_hidden(tmp_path):
    b, text, _ = L.SCENES["wheeled"](); b.write_cache(tmp_path / "cache"); s = b.build(); m = tmp_path / "cache" / "meshes"
    rows = (m / "manifest.jsonl").read_text(encoding="utf-8").splitlines(); e = json.loads(rows[0]); e["tri"] = 0; e["visible"] = False  # 底盘实体自己的灯泡关着
    (m / "manifest.jsonl").write_text("\n".join([json.dumps(e, ensure_ascii=False)] + rows[1:]) + "\n", encoding="utf-8")
    (m / "00001.stl").write_bytes(b"\0" * 84)
    r, d = plan_of(tmp_path, s, text); pm = plan_meshes(s, r.owner, load_manifest(m, d), r.ground_targets, d)
    w = [i for i in d.items if i.code == "W704"]
    assert "base_link" not in pm and "E707" not in d.codes() and len(w) == 1
    assert "隐藏 1 个" in w[0].message and "失败" not in w[0].message and any("底盘" in c for c in w[0].candidates)

def test_tolerance_and_colors():
    e = MeshEntry("k", "r", 0, "00001.stl", 12, 1.0, "custom", 0.02, None, True)
    t, rel = decimate_tolerance(0.1, e)
    assert t == pytest.approx(0.08) and rel is False
    assert decimate_tolerance(0.1, dataclasses.replace(e, mode="preset", surface_deviation_mm=None, preset="high")) == (0.1, True)
    mk = lambda n, c=None, fo=False: LinkModel(n, Frame.identity(), c, fo, None)
    ls = [mk("a"), mk("b", (1, 0, 0, 1)), mk("tool", fo=True)] + [mk(f"l{k}") for k in range(8)]
    assign_colors(ls)
    assert ls[0].color == PALETTE[0] + (1.0,) and ls[1].color == (1, 0, 0, 1) and ls[2].color is None  # 纯坐标系不占颜色
    assert ls[3].color == PALETTE[1] + (1.0,) and ls[10].color == PALETTE[0] + (1.0,) and len(set(PALETTE)) == 8  # 第 9 个回到第一种

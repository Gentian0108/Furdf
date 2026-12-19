import json
import math

import pytest
from fakes.adsk import build, core, fusion
from fakes.adsk.samples import five
from furdf.core import meshfmt

MM = fusion.DistanceUnits.MillimeterDistanceUnits


@pytest.fixture
def export(fake_adsk):
    fake_adsk()
    from furdf.fusion import export as mod
    mod._install_fake_app = fake_adsk          # 只给测试用：把假 Application 接到这次的用户设计上
    return mod


def go(export, d, meshes, settings=None, design=None, cancel_at=None):
    design = design or build.design_from_dict(d)
    export._install_fake_app(design)
    seen = []

    def progress(done, total):
        seen.append((done, total))
        return cancel_at is None or len(seen) < cancel_at
    return export.export_meshes(design, d, meshes, progress, settings or export.export_settings(0.1)), design, seen


def rows(meshes):
    return [json.loads(line) for line in (meshes / "manifest.jsonl").read_text(encoding="utf-8").splitlines()]


def info(meshes):
    return json.loads((meshes / "export.json").read_text(encoding="utf-8"))


def k3_hidden(d):
    return {"key": "k3", "body": 0, "name": d["components"]["c3"]["bodies"][0]["name"]}


def test_body_that_cannot_be_meshed(export, tmp_path):               # Review Focus 2
    design = build.design_from_dict(five())
    design.fake.fail_bodies = {("k1", 1)}
    res, _, _ = go(export, five(), tmp_path, design=design)
    assert (res["exported"], res["complete"]) == (3, True)        # 五项 − 1 个导不出 − 1 个隐藏（k3 按设定跳过）
    assert [h["key"] for h in res["hidden"]] == ["k3"]
    assert res["failed"] == [{"key": "k1", "body": 1, "name": "实体2", "error": "没有生成文件"}]
    r = rows(tmp_path)[2]
    assert (r["key"], r["body"], r["tri"]) == ("k1", 1, 0) and (tmp_path / r["file"]).stat().st_size == 84
    res2, design2, _ = go(export, five(), tmp_path)                  # 下次只重试这一个
    assert (res2["exported"], res2["skipped"], res2["failed"]) == (1, 3, []) and len(design2.fake.calls) == 1


def test_full_export(export, tmp_path):
    d = five()
    res, design, seen = go(export, d, tmp_path)
    assert res == {"exported": 4, "skipped": 0, "failed": [], "hidden": [k3_hidden(d)], "complete": True}
    r = rows(tmp_path)
    assert [(x["key"], x["body"], x["file"]) for x in r] == [
        ("k0", 0, "00001.stl"), ("k1", 0, "00002.stl"), ("k1", 1, "00003.stl"), ("k2", 0, "00004.stl"), ("k3", 0, "00005.stl")]
    assert r[1] == {"key": "k1", "revision": "r1", "body": 0, "file": "00002.stl", "tri": 12, "unit_mm": 1.0, "mode": "custom",
                    "surface_deviation_mm": 0.02, "preset": None, "visible": True}
    assert r[4]["visible"] is False and r[4]["tri"] == 0 and (tmp_path / "00005.stl").stat().st_size == 84
    assert info(tmp_path) == {"format": "furdf.meshes", "version": 1, "complete": True, "fingerprint": "fp1", "count": 5}
    calls = design.fake.calls
    assert [c["key"] for c in calls] == ["k0", "k1", "k1", "k2"]
    assert seen[-1] == (5, 5)
    for c in calls:
        assert c["geometry"] == "temp_copy" and c["unitType"] == MM and c["docUnit"] == MM
        assert c["isBinaryFormat"] is True and c["sendToPrintUtility"] is False
        assert c["surfaceDeviation"] == pytest.approx(0.02)
    assert len(design.fake.warmup_calls) == 1
    assert design.fake.temp_docs == [{"closed": True, "saved": False, "bodies_alive": 0}]
    assert sorted(p.name for p in tmp_path.iterdir()) == [f"0000{i}.stl" for i in range(1, 6)] + ["export.json", "manifest.jsonl"]


def test_resume_after_crash(export, tmp_path):
    design = build.design_from_dict(five())
    design.fake.crash_on = 3
    with pytest.raises(build.FakeCrash):
        go(export, five(), tmp_path, design=design)
    assert [x["file"] for x in rows(tmp_path)] == ["00001.stl", "00002.stl"]
    assert info(tmp_path)["complete"] is False
    assert design.fake.temp_docs[-1]["closed"] is True
    with open(tmp_path / "manifest.jsonl", "a", encoding="utf-8") as fh:
        fh.write('{"key": "k1", "bo')
    (tmp_path / "_tmp").mkdir(exist_ok=True)
    (tmp_path / "_tmp" / "00099.stl").write_bytes(b"x" * 10)
    res, design2, _ = go(export, five(), tmp_path)
    assert (res["exported"], res["skipped"]) == (2, 2)
    assert [h["key"] for h in res["hidden"]] == ["k3"] and res["complete"] is True
    assert len(design2.fake.calls) == 2
    r = rows(tmp_path)
    assert sorted((x["key"], x["body"]) for x in r) == [("k0", 0), ("k1", 0), ("k1", 1), ("k2", 0), ("k3", 0)]
    assert len({x["file"] for x in r}) == 5
    assert not (tmp_path / "_tmp").exists()


def test_second_run_reuses_everything(export, tmp_path):
    d = five()
    _, design, _ = go(export, d, tmp_path)
    docs, warm = len(design.fake.temp_docs), len(design.fake.warmup_calls)
    res, design2, _ = go(export, d, tmp_path, design=design)
    assert res == {"exported": 0, "skipped": 4, "failed": [], "hidden": [k3_hidden(d)], "complete": True}
    assert design.fake.calls[4:] == []
    assert (len(design.fake.temp_docs), len(design.fake.warmup_calls)) == (docs, warm)


def test_changed_revision_removed_component_and_truncated_file(export, tmp_path):
    go(export, five(), tmp_path)
    d = five()
    d["components"]["c1"]["revision"] = "r1b"
    del d["components"]["c3"]
    d["instances"] = [i for i in d["instances"] if i["component"] != "c3"]
    with open(tmp_path / "00004.stl", "r+b") as fh:
        size = fh.seek(0, 2)
        fh.truncate(size - 30)
    res, _, _ = go(export, d, tmp_path)
    assert res == {"exported": 3, "skipped": 1, "failed": [], "hidden": [], "complete": True}
    assert [(x["key"], x["body"], x["file"]) for x in rows(tmp_path)] == [
        ("k0", 0, "00001.stl"), ("k1", 0, "00006.stl"), ("k1", 1, "00007.stl"), ("k2", 0, "00008.stl")]
    assert sorted(p.name for p in tmp_path.glob("*.stl")) == ["00001.stl", "00006.stl", "00007.stl", "00008.stl"]


def test_precision_rules(export, tmp_path):
    d = five()
    assert export.export_settings(0.1) == {"mode": "custom", "surface_deviation_mm": pytest.approx(0.02), "preset": None}
    assert export.export_settings(0.05)["surface_deviation_mm"] == pytest.approx(0.01)
    assert export.export_settings(1.0)["surface_deviation_mm"] == 0.02
    go(export, d, tmp_path, export.export_settings(0.1))
    res, design, _ = go(export, d, tmp_path, export.export_settings(0.05))
    assert (res["exported"], res["skipped"]) == (4, 0)
    for c in design.fake.calls:
        assert c["surfaceDeviation"] == pytest.approx(0.01) and c["docUnit"] == MM
    res, _, _ = go(export, d, tmp_path, export.export_settings(0.1))
    assert (res["exported"], res["skipped"]) == (0, 4)


def test_preset_mode(export, tmp_path):
    res, design, _ = go(export, five(), tmp_path, {"mode": "preset", "surface_deviation_mm": None, "preset": "high"})
    assert res["exported"] == 4
    for c in design.fake.calls:
        assert c["meshRefinement"] == fusion.MeshRefinementSettings.MeshRefinementHigh
        assert c["surfaceDeviation"] is None and c["unitType"] == MM and c["geometry"] == "temp_copy"
    assert {(x["mode"], x["surface_deviation_mm"], x["preset"]) for x in rows(tmp_path)} == {("preset", None, "high")}


def test_cancel_then_resume(export, tmp_path):
    d = five()
    res, design, seen = go(export, d, tmp_path, cancel_at=2)
    assert res == {"exported": 2, "skipped": 0, "failed": [], "hidden": [], "complete": False}
    assert seen == [(1, 5), (2, 5)]
    assert (info(tmp_path)["complete"], info(tmp_path)["count"]) == (False, 2)
    assert design.fake.temp_docs[-1]["closed"] is True
    res, _, _ = go(export, d, tmp_path)
    assert res == {"exported": 2, "skipped": 2, "failed": [], "hidden": [k3_hidden(d)], "complete": True}


def test_unit_guard(export, tmp_path):
    design = build.design_from_dict(five())
    design.fake.stl_unit = "cm"
    res, _, _ = go(export, five(), tmp_path, design=design)
    assert res["exported"] == 4 and res["failed"] == []
    assert all(x["unit_mm"] == 10.0 for x in rows(tmp_path) if x["tri"] > 0)
    assert len(design.fake.warmup_calls) == 1


def test_hidden_body_is_skipped_and_listed(export, tmp_path):
    d = five()
    res, design, _ = go(export, d, tmp_path)
    assert all(c["key"] != "k3" for c in design.fake.calls)
    r = rows(tmp_path)[4]
    assert (r["key"], r["body"], r["tri"], r["visible"]) == ("k3", 0, 0, False) and (tmp_path / r["file"]).stat().st_size == 84
    assert res["hidden"] == [k3_hidden(d)] and res["failed"] == []
    d["components"]["c3"]["bodies"][0]["visible"] = True
    res, _, _ = go(export, d, tmp_path)
    assert res["exported"] == 1 and res["hidden"] == []
    assert next(x for x in rows(tmp_path) if x["key"] == "k3")["tri"] == 12
    d["components"]["c1"]["bodies"][0]["visible"] = False
    res, design, _ = go(export, d, tmp_path)
    assert [h["key"] for h in res["hidden"]] == ["k1"] and design.fake.calls == []
    k1 = [x for x in rows(tmp_path) if (x["key"], x["body"]) == ("k1", 0)]
    assert len(k1) == 1 and k1[0]["tri"] == 0 and k1[0]["visible"] is False
    assert sorted(p.name for p in tmp_path.glob("*.stl")) == sorted(x["file"] for x in rows(tmp_path))


def test_warmup_retries_once_then_stops(export, tmp_path):
    res, design, _ = go(export, five(), tmp_path / "a")
    assert len(design.fake.warmup_calls) == 1
    res, design, _ = go(export, five(), tmp_path / "b", {"mode": "custom", "surface_deviation_mm": 0.0005, "preset": None})
    assert res["exported"] == 4 and len(design.fake.warmup_calls) == 1
    design = build.design_from_dict(five())
    design.fake.stl_ignore_deviation = 1
    res, design, _ = go(export, five(), tmp_path / "c", design=design)
    assert len(design.fake.warmup_calls) == 2 and res["exported"] == 4
    for name, settings in (("d", None), ("e", {"mode": "preset", "surface_deviation_mm": None, "preset": "high"})):
        design = build.design_from_dict(five())
        design.fake.stl_ignore_deviation = True
        with pytest.raises(export.PrecisionCheckFailed) as ei:
            go(export, five(), tmp_path / name, settings, design=design)
        assert "精度" in str(ei.value) and "精度" in ei.value.message
        assert len(design.fake.warmup_calls) == 2 and design.fake.calls == []
        assert design.fake.temp_docs[-1]["closed"] is True
        assert not (tmp_path / name / "manifest.jsonl").exists() or rows(tmp_path / name) == []


def _cylinder(path, radius, n=105, height=20.0):
    ring = [(radius * math.cos(2 * math.pi * i / n), radius * math.sin(2 * math.pi * i / n)) for i in range(n)]
    tris = []
    for i in range(n):
        (x0, y0), (x1, y1) = ring[i], ring[(i + 1) % n]
        tris += [((x0, y0, 0), (x1, y1, 0), (x1, y1, height)), ((x0, y0, 0), (x1, y1, height), (x0, y0, height)),
                 ((0, 0, 0), (x1, y1, 0), (x0, y0, 0)), ((0, 0, height), (x0, y0, height), (x1, y1, height))]
    meshfmt.write_stl(path, tris)


def test_warmup_reads_file_unit_from_radius(export, tmp_path):
    design = build.design_from_dict(five())
    design.fake.stl_unit = "cm"
    design.fake.stl_ignore_deviation = True
    with pytest.raises(export.PrecisionCheckFailed):
        go(export, five(), tmp_path / "a", design=design)
    assert len(design.fake.warmup_calls) == 2
    for name, r, unit in (("mm.stl", 50.0, 1.0), ("cm.stl", 5.0, 10.0), ("odd.stl", 20.0, 0.0)):
        _cylinder(tmp_path / name, r)
        sag, segs, file_unit = export._cylinder_sag_mm(tmp_path / name)
        assert segs == 105 and file_unit == unit
        if unit:
            assert sag == pytest.approx(0.02238, abs=1e-4)
    design = build.design_from_dict(five())
    design.fake.reference_radius_mm = 20
    with pytest.raises(export.PrecisionCheckFailed):
        go(export, five(), tmp_path / "b", design=design)
    assert len(design.fake.warmup_calls) == 2
    design = build.design_from_dict(five())
    design.fake.stl_unit = "cm"
    res, design, _ = go(export, five(), tmp_path / "c", design=design)
    assert len(design.fake.warmup_calls) == 1 and res["exported"] == 4


def test_temp_doc_is_closed_and_bodies_deleted(export, tmp_path):
    def check(design):
        assert design.fake.temp_docs
        for t in design.fake.temp_docs:
            assert (t["closed"], t["saved"], t["bodies_alive"]) == (True, False, 0)
        assert design.fake.max_bodies_alive <= 1
        assert core.Application.get().activeDocument is design.parentDocument
    _, design, _ = go(export, five(), tmp_path / "a")
    check(design)
    _, design, _ = go(export, five(), tmp_path / "b", cancel_at=2)
    check(design)
    design = build.design_from_dict(five())
    design.fake.crash_on = 2
    with pytest.raises(build.FakeCrash):
        go(export, five(), tmp_path / "c", design=design)
    check(design)
    design = build.design_from_dict(five())
    design.fake.fail_bodies = {("k1", 0)}
    _, design, _ = go(export, five(), tmp_path / "d", design=design)
    check(design)


def test_nothing_to_export_opens_no_temp_doc(export, tmp_path):
    d = five()
    _, design, _ = go(export, d, tmp_path)
    design2 = build.design_from_dict(d)
    go(export, d, tmp_path, design=design2)
    assert design2.fake.temp_docs == [] and design2.fake.warmup_calls == []
    d2 = five()
    for k in ("c0", "c1", "c2"):
        for b in d2["components"][k]["bodies"]:
            b["visible"] = False
    design3 = build.design_from_dict(d2)
    res, _, _ = go(export, d2, tmp_path / "x", design=design3)
    assert len(res["hidden"]) == 5 and res["exported"] == 0
    assert design3.fake.temp_docs == [] and design3.fake.warmup_calls == []

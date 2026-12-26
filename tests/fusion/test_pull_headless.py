import json
from pathlib import Path

import pytest

from fakes.adsk import build, core
from fakes.adsk.samples import five
from fakes.scenes import library
from fakes.scenes.builder import SceneBuilder, box
from furdf.core import launcher, structure


class _TrapUI:
    """Any attribute access on app.userInterface fails the test immediately."""

    def __getattr__(self, name: str):
        raise AssertionError(f"pull_headless 不许触碰 userInterface.{name}")


def _forbid_ui_and_blender(monkeypatch, blender_path: Path | None = Path("/fake/blender")):
    from furdf.fusion import app, ui as fui

    for attr in ("choose_mode", "pick_config", "pick_work_dir", "remember_folder", "show_text", "Progress"):
        monkeypatch.setattr(fui, attr, lambda *a, _n=attr, **k: pytest.fail(f"pull_headless 不许调用 fui.{_n}"))
    monkeypatch.setattr(launcher, "find_blender", lambda configured: (Path(configured) if configured else blender_path, []))
    monkeypatch.setattr(launcher, "start_blender", lambda *a, **k: pytest.fail("pull_headless 不许在 Fusion 内启动 Blender"))
    return app


def _mated_arm_dict(doc_name: str = "desk_arm.f3d") -> dict:
    sb = SceneBuilder(doc_name)
    base = sb.place(sb.component("Base", [box((120, 120, 20))]))
    link1 = sb.place(sb.component("Upper_Arm", [box((25, 25, 80))]), xyz=(0, 0, 20))
    link2 = sb.place(sb.component("Fore_Arm", [box((20, 20, 70))]), xyz=(0, 0, 100))
    sb.add_joint("shoulder", "revolute", base, link1, origin_mm=(0, 0, 20), axis=(0, 0, 1), limits=(-150, 150))
    sb.add_joint("elbow", "revolute", link1, link2, origin_mm=(0, 0, 100), axis=(0, 1, 0), limits=(-90, 90))
    return sb.to_dict()


def test_pull_headless_rejects_unknown_mode(fake_adsk, tmp_path, monkeypatch):
    fake_adsk(None, _TrapUI())
    app = _forbid_ui_and_blender(monkeypatch)
    with pytest.raises(ValueError):
        app.pull_headless(tmp_path / "work", mode="build")


def test_pull_headless_no_design_returns_structured_error_without_ui(fake_adsk, tmp_path, monkeypatch):
    fake_adsk(None, _TrapUI())
    app = _forbid_ui_and_blender(monkeypatch)
    work = tmp_path / "no_design_work"
    res = app.pull_headless(work)
    assert res == {
        "ok": False,
        "outcome": "no_design",
        "error": "Fusion 当前没有打开的三维设计文档",
    }
    assert not work.exists()


def test_pull_headless_materials_mode_writes_materials_draft_and_rerun_without_ui(fake_adsk, tmp_path, monkeypatch):
    design = build.design_from_dict(_mated_arm_dict("arm_assy.f3d"))
    fake_app = fake_adsk(design, _TrapUI())
    app = _forbid_ui_and_blender(monkeypatch)
    work = tmp_path / "mat_work"

    res = app.pull_headless(work, mode="materials")
    assert json.loads(json.dumps(res, ensure_ascii=False)) == res
    assert res == {
        "ok": True,
        "outcome": "materials",
        "document": design.parentDocument.name,
        "work_dir": str(work.resolve()),
        "instances": 4,
        "components": 4,
        "bodies": 3,
        "has_draft": True,
        "blender": str(Path("/fake/blender")),
        "doc_modified_changed": False,
    }
    for rel in (
        "cache/structure.json",
        "cache/fusion_run.json",
        "cache/rerun.json",
        "cache/rerun_boot.py",
        "structure.txt",
        "prompt.md",
        "furdf_format.md",
        "config_template.toml",
        "fusion_draft.toml",
        "rerun.command",
        "rerun.bat",
    ):
        assert (work / rel).is_file(), rel
    assert not (work / "cache" / "meshes").exists()
    assert not (work / "arm_assy.toml").exists()
    assert fake_app.documents.count == 1
    assert design.parentDocument.isModified is False
    run_rec = json.loads((work / "cache" / "fusion_run.json").read_text(encoding="utf-8"))
    assert run_rec["outcome"] == "materials" and run_rec["scanned"] is True


def test_pull_headless_export_mode_exports_meshes_reuses_cache_and_honors_force_scan(fake_adsk, tmp_path, monkeypatch):
    design = build.design_from_dict(five())
    fake_app = fake_adsk(design, _TrapUI())
    app = _forbid_ui_and_blender(monkeypatch, blender_path=None)
    work = tmp_path / "exp_work"

    res1 = app.pull_headless(work, mode="export")
    assert json.loads(json.dumps(res1, ensure_ascii=False)) == res1
    assert res1 == {
        "ok": True,
        "outcome": "exported",
        "document": design.parentDocument.name,
        "work_dir": str(work.resolve()),
        "instances": 7,
        "components": 4,
        "bodies": 5,
        "exported": 4,
        "skipped": 0,
        "hidden": 1,
        "failed": [],
        "has_draft": False,
        "blender": None,
        "doc_modified_changed": False,
    }
    assert fake_app.documents.count == 1
    assert json.loads((work / "cache" / "meshes" / "export.json").read_text(encoding="utf-8"))["complete"] is True
    assert (work / "structure.txt").is_file()

    # Second run without changes reuses cached scan & skips exported meshes; deleting structure.txt still restores it
    (work / "structure.txt").unlink()
    design.fake.face_reads.clear()
    design.fake.calls.clear()
    res2 = app.pull_headless(work, mode="export")
    assert res2["ok"] is True and res2["exported"] == 0 and res2["skipped"] == 4 and res2["hidden"] == 1
    assert design.fake.face_reads == {} and design.fake.calls == []
    assert (work / "structure.txt").is_file()
    assert json.loads((work / "cache" / "fusion_run.json").read_text(encoding="utf-8"))["scanned"] is False

    # force_scan=True forces re-scanning the Fusion design
    res3 = app.pull_headless(work, mode="export", force_scan=True)
    assert res3["ok"] is True and res3["skipped"] == 4
    assert design.fake.face_reads != {}
    assert json.loads((work / "cache" / "fusion_run.json").read_text(encoding="utf-8"))["scanned"] is True


def test_pull_headless_regenerates_missing_draft_when_reusing_cached_structure(fake_adsk, tmp_path, monkeypatch):
    d = _mated_arm_dict("cached_arm.f3d")
    work = tmp_path / "cached_work"
    (work / "cache").mkdir(parents=True)
    structure.write_json(d, work / "cache" / "structure.json")
    (work / "structure.txt").write_text("placeholder\n", encoding="utf-8")

    design = build.design_from_dict(d)
    fake_adsk(design, _TrapUI())
    app = _forbid_ui_and_blender(monkeypatch)

    res = app.pull_headless(work, mode="export")
    assert res["ok"] is True and res["has_draft"] is True
    assert (work / "fusion_draft.toml").is_file()
    assert json.loads((work / "cache" / "fusion_run.json").read_text(encoding="utf-8"))["scanned"] is False


def test_pull_headless_explicit_config_applies_settings_and_aborts_on_invalid_config(fake_adsk, tmp_path, monkeypatch):
    s, cfg_text, _ = library.arm3()
    design = build.design_from_dict(structure.dumps(s))
    fake_adsk(design, _TrapUI())
    app = _forbid_ui_and_blender(monkeypatch)

    work = tmp_path / "explicit_cfg"
    work.mkdir()
    bad_cfg = work / "broken.toml"
    bad_cfg.write_text("[robot\n", encoding="utf-8")

    err_res = app.pull_headless(work, mode="export", config_path=bad_cfg)
    assert err_res["ok"] is False and err_res["outcome"] == "config_error" and "E102" in err_res["error"]
    assert design.fake.face_reads == {} and design.fake.calls == []
    assert json.loads((work / "cache" / "fusion_run.json").read_text(encoding="utf-8"))["outcome"] == "config_error"

    good_cfg = work / "arm.toml"
    bad_cfg.unlink()
    good_cfg.write_text(
        cfg_text.replace("[robot]\n", '[robot]\nmesh_max_dev_mm = 0.02\nblender = "/opt/custom_blender"\n', 1),
        encoding="utf-8",
    )
    ok_res = app.pull_headless(work, mode="export", config_path=good_cfg)
    assert ok_res["ok"] is True and ok_res["outcome"] == "exported"
    assert ok_res["blender"] == str(Path("/opt/custom_blender"))
    assert json.loads((work / "cache" / "rerun.json").read_text(encoding="utf-8"))["config"] == "arm.toml"
    manifest_first = json.loads((work / "cache" / "meshes" / "manifest.jsonl").read_text(encoding="utf-8").splitlines()[0])
    assert manifest_first["surface_deviation_mm"] == pytest.approx(0.004)

    # Auto-discovered valid config in work_dir (config_path=None) + already-dirty document preserves isModified
    auto_work = tmp_path / "auto_cfg"
    auto_work.mkdir()
    (auto_work / "arm.toml").write_text(good_cfg.read_text(encoding="utf-8"), encoding="utf-8")
    dirty_design = build.design_from_dict(structure.dumps(s), dirty=True)
    fake_adsk(dirty_design, _TrapUI())
    auto_res = app.pull_headless(auto_work, mode="export")
    assert auto_res["ok"] is True and auto_res["blender"] == str(Path("/opt/custom_blender"))
    assert auto_res["doc_modified_changed"] is False and dirty_design.parentDocument.isModified is True
    assert json.loads((auto_work / "cache" / "rerun.json").read_text(encoding="utf-8"))["config"] == "arm.toml"


def test_pull_headless_survives_broken_toml_in_work_dir_when_config_path_is_none(fake_adsk, tmp_path, monkeypatch):
    design = build.design_from_dict(_mated_arm_dict("fixme_bot.f3d"))
    fake_adsk(design, _TrapUI())
    app = _forbid_ui_and_blender(monkeypatch)

    # Case 1: broken TOML syntax in work_dir (even when recorded in cache/rerun.json)
    work1 = tmp_path / "broken_syntax"
    (work1 / "cache").mkdir(parents=True)
    broken1 = work1 / "fixme_bot.toml"
    broken_syntax = "# agent mid-edit\n[robot\n"
    broken1.write_text(broken_syntax, encoding="utf-8")
    (work1 / "cache" / "rerun.json").write_text(
        json.dumps({"tool_dir": "x", "config": "fixme_bot.toml", "blender": None}),
        encoding="utf-8",
    )
    res1 = app.pull_headless(work1, mode="export")
    assert res1["ok"] is True and res1["outcome"] == "exported" and res1["exported"] == 3
    assert broken1.read_text(encoding="utf-8") == broken_syntax

    # Case 2: valid TOML syntax with [robot] table, but invalid schema values (e.g. front = "NOPE")
    work2 = tmp_path / "broken_schema"
    work2.mkdir()
    broken2 = work2 / "fixme_bot.toml"
    broken_schema = '[robot]\nname = "fixme_bot"\nfront = "NOPE"\nup = "+Z"\n'
    broken2.write_text(broken_schema, encoding="utf-8")
    res2 = app.pull_headless(work2, mode="export")
    assert res2["ok"] is True and res2["outcome"] == "exported" and res2["exported"] == 3
    assert broken2.read_text(encoding="utf-8") == broken_schema
    assert json.loads((work2 / "cache" / "rerun.json").read_text(encoding="utf-8"))["config"] == "fixme_bot.toml"


def test_pull_headless_handles_precision_check_failure(fake_adsk, tmp_path, monkeypatch):
    design = build.design_from_dict(five())
    design.fake.stl_ignore_deviation = True
    fake_app = fake_adsk(design, _TrapUI())
    app = _forbid_ui_and_blender(monkeypatch)
    work = tmp_path / "prec_fail"

    res = app.pull_headless(work, mode="export")
    assert res["ok"] is False and res["outcome"] == "export_error"
    assert "没按要求的精度出网格" in res["error"]
    assert fake_app.documents.count == 1
    assert json.loads((work / "cache" / "fusion_run.json").read_text(encoding="utf-8"))["outcome"] == "export_error"

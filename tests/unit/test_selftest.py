import json
import sys
import types
from pathlib import Path

import pytest

import furdf
from fakes.scenes import library
from furdf.core import cli, meshfmt, meshplan, model, selftest
from furdf.core.diag import Diagnostics

TOOL = Path(furdf.__file__).resolve().parents[1]


@pytest.fixture(autouse=True)
def home(tmp_path, monkeypatch):
    monkeypatch.setenv("FURDF_HOME", str(tmp_path / "home"))
    selftest.set_environment(None)


def test_tiny_work_resolves_to_known_numbers(tmp_path):
    cfg = selftest.make_tiny_work(tmp_path)
    assert cli.main(["build", "--config", str(cfg), "--until", "plan"]) == 0
    plan = model.load_plan(tmp_path / "cache" / "build" / "plan.json")
    j = {x.name: x for x in plan.joints}
    assert j["arm_joint"].origin.origin == pytest.approx((0.0, 0.0, 85.0), abs=1e-6) and j["arm_joint"].axis == pytest.approx((0.0, 0.0, 1.0))
    assert j["slide_joint"].origin.origin == pytest.approx((120.0, 0.0, 25.0), abs=1e-6) and j["slide_joint"].axis == pytest.approx((1.0, 0.0, 0.0))
    assert {k: len(v) for k, v in plan.meshes.items()} == {"base_link": 2, "arm_link": 1, "slider_link": 1}
    entries = meshplan.load_manifest(tmp_path / "cache" / "meshes", Diagnostics())
    assert sorted(e.tri for e in entries) == [12, 12, 12, 4 * 256 - 4]
    post = next(e for e in entries if e.tri == 1020)
    lo, hi = meshfmt.stl_bbox(meshfmt.read_stl(tmp_path / "cache" / "meshes" / post.file))
    assert lo == pytest.approx((-15.0, -15.0, -30.0), abs=1e-4) and hi == pytest.approx((15.0, 15.0, 30.0), abs=1e-4)


def test_selftest_outside_blender_runs_plan_only():
    r = selftest.run_selftest(TOOL)
    assert r["ok"] is True and r["blender"] is None and r["tool_version"] == furdf.__version__ and r["work_dir"] is None
    assert r["python"] == ".".join(str(n) for n in sys.version_info[:3])
    assert r["steps"] == {"plan": "ok", "mesh": "skipped", "model": "skipped", "urdf": "skipped",
                          "preview": "skipped", "fk_check": "skipped", "render": "skipped", "overlap": "skipped", "decompose": "skipped",
                          "mjcf": "skipped", "web_preview": "skipped", "mujoco_check": "skipped", "report": "skipped"}


def test_stamp_logic(tmp_path, monkeypatch):
    assert selftest.stamp_path() == tmp_path / "home" / "selftest.json" and selftest.needed() is True
    selftest.record({"ok": False})
    assert selftest.needed() is True                            # 没通过的不记
    selftest.record({"ok": True})
    assert selftest.needed() is False
    assert selftest.stamp_key() == "%s|none|%d.%d" % (furdf.__version__, *sys.version_info[:2])
    selftest.set_environment("9.9.9")
    assert selftest.needed() is True                            # Blender 版本变了
    selftest.set_environment(None)
    monkeypatch.setattr(furdf, "__version__", "9.9.9")
    assert selftest.needed() is True                            # 工具版本变了
    monkeypatch.delenv("FURDF_HOME")
    assert selftest.stamp_path() == Path.home() / ".furdf" / "selftest.json"


def test_ensure_reports_failure_and_runs_only_once_after_success(monkeypatch):
    monkeypatch.setattr(selftest, "run_selftest", lambda tool, progress=None: {"ok": False, "errors": ["减面结果是空的"], "work_dir": "x"})
    d = Diagnostics()
    assert selftest.ensure(TOOL, d) is False and d.codes() == ["E709"] and "减面结果是空的" in d.items[0].message
    assert selftest.needed() is True
    calls = []
    monkeypatch.setattr(selftest, "run_selftest", lambda tool, progress=None: calls.append(progress) or {"ok": True, "errors": []})
    seen = lambda *a: None
    assert selftest.ensure(TOOL, Diagnostics(), seen) is True and selftest.ensure(TOOL, Diagnostics()) is True and calls == [seen]   # progress 原样传下去


def test_build_in_blender_stops_when_selftest_fails(tmp_path, monkeypatch):
    cfg = library.write_work("arm3", tmp_path)
    monkeypatch.setitem(sys.modules, "bpy", types.ModuleType("bpy"))          # cli 只看 "bpy" in sys.modules
    monkeypatch.setattr(selftest, "ensure", lambda tool, diags, progress=None: diags.error("E709", "", "减面结果是空的") or False)
    assert cli.main(["build", "--config", str(cfg)]) == 1
    st = json.loads((tmp_path / "cache" / "build" / "status.json").read_text(encoding="utf-8"))
    assert st["state"] == "error" and "E709" in st["error"]


def test_selftest_steps_include_mjcf():
    r = selftest.run_selftest(TOOL)
    assert "mjcf" in r["steps"] and list(r["steps"]).index("mjcf") == list(r["steps"]).index("decompose") + 1


def test_selftest_config_needs_no_coacd(tmp_path):   # 自检失败会让整个构建退出，所以自检机器人不能要求装了 CoACD
    from furdf.core import config
    p = tmp_path / "selftest.toml"
    p.write_text(selftest._CONFIG, encoding="utf-8")
    d = Diagnostics()
    c = config.load_config(p, d)
    assert c is not None, d.format_text()
    assert c.mujoco.enabled is False

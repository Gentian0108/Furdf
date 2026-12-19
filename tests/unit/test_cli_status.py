import os
from fakes.scenes import library
from furdf.core import cli, launcher, structure


def work_from(tmp_path):
    s, cfg_text, _ = library.arm3()
    work = tmp_path / "工作 目录"; (work / "cache").mkdir(parents=True)
    structure.save(s, work / "cache" / "structure.json")
    (work / "arm.toml").write_text(cfg_text, encoding="utf-8")
    return work / "arm.toml", work / "cache" / "build"


def test_build_writes_final_ok_status(tmp_path):
    cfg, build_dir = work_from(tmp_path)
    assert cli.main(["build", "--config", str(cfg), "--until", "urdf"]) == 0
    st = launcher.read_status(build_dir)
    assert (st["state"], st["pid"], st["error"], st["step"]) == ("ok", os.getpid(), None, "urdf")
    assert st["done"] == st["total"] > 0 and st["summary"] is None      # --until urdf 不跑 report；开始时清掉了旧的


def test_new_build_clears_previous_summary(tmp_path):
    cfg, build_dir = work_from(tmp_path)
    launcher.write_status(build_dir, state="ok", summary="旧的")
    assert cli.main(["build", "--config", str(cfg), "--until", "urdf"]) == 0
    st = launcher.read_status(build_dir)
    assert st["summary"] is None and st["state"] == "ok"


def test_config_that_cannot_be_read_gives_error_status(tmp_path):
    cfg, build_dir = work_from(tmp_path); cfg.write_text("[robot\n", encoding="utf-8")
    assert cli.main(["build", "--config", str(cfg)]) == 1
    st = launcher.read_status(build_dir)
    assert st["state"] == "error" and "E102" in st["error"]


def test_crash_inside_the_pipeline_is_reported_not_left_running(tmp_path, monkeypatch):
    cfg, build_dir = work_from(tmp_path)
    monkeypatch.setattr("furdf.core.pipeline.run_pipeline", lambda *a, **k: 1 / 0)
    assert cli.main(["build", "--config", str(cfg)]) == 1
    st = launcher.read_status(build_dir)
    assert st["state"] == "error" and "ZeroDivisionError" in st["error"]


def test_check_does_not_touch_status(tmp_path):
    cfg, build_dir = work_from(tmp_path)
    cli.main(["check", "--config", str(cfg)])
    assert launcher.read_status(build_dir) is None

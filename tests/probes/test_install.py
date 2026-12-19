import importlib.util
import json
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("probe_install", REPO / "tools" / "probes" / "install.py")
install = importlib.util.module_from_spec(spec)
spec.loader.exec_module(install)


def test_install_copies_both_scripts_and_writes_request(tmp_path):
    scripts = tmp_path / "Scripts"
    scripts.mkdir()
    out = tmp_path / "raw"
    req = install.install(scripts, probes=["p01", "p02"], params={"p01": {"radius_mm": 50.0}}, run_id="r7", out_dir=out)
    assert (scripts / "FurdfProbe" / "FurdfProbe.py").is_file()
    assert (scripts / "FurdfProbe" / "FurdfProbe.manifest").is_file()
    assert (scripts / "FurdfProbe" / "fprobe_lib" / "harness.py").is_file()
    assert (scripts / "FurdfCase" / "furdfcase" / "inner.py").is_file()
    saved = json.loads((scripts / "FurdfProbe" / "request.json").read_text(encoding="utf-8"))
    assert saved == req
    assert saved["run_id"] == "r7" and saved["probes"] == ["p01", "p02"]
    assert Path(saved["out_dir"]) == out


def test_default_out_dir_is_docs_probes_raw():
    assert install.OUT_DIR == REPO / "docs" / "probes" / "raw"


def test_reinstall_replaces_old_copy(tmp_path):
    scripts = tmp_path / "Scripts"
    scripts.mkdir()
    install.install(scripts, probes=["p01"], params={}, run_id="a", out_dir=tmp_path)
    (scripts / "FurdfProbe" / "stale.py").write_text("x", encoding="utf-8")
    install.install(scripts, probes=["p02"], params={}, run_id="b", out_dir=tmp_path)
    assert not (scripts / "FurdfProbe" / "stale.py").exists()


def test_default_scripts_dir_is_under_home():
    d = install.default_scripts_dir()
    assert d.parts[-2:] == ("API", "Scripts") and str(d).startswith(str(Path.home()))


def test_case_request_file(tmp_path):
    scripts = tmp_path / "Scripts"
    scripts.mkdir()
    install.install(scripts, probes=["p10"], params={}, run_id="r", case_file="p10_run2.json", out_dir=tmp_path)
    saved = json.loads((scripts / "FurdfCase" / "request.json").read_text(encoding="utf-8"))
    assert saved["p10_file"] == "p10_run2.json" and Path(saved["out_dir"]) == tmp_path


def test_parse_params_rejects_missing_equals_or_dot():
    for bad in (["p01.x"], ["p01=1"], ["=1"], ["p01.=1"]):
        with pytest.raises(SystemExit):
            install._parse_params(bad)
    assert install._parse_params(["p01.x=2"]) == {"p01": {"x": 2}}


def test_install_clears_stale_done_and_crash_markers(tmp_path):
    scripts = tmp_path / "Scripts"
    scripts.mkdir()
    out = tmp_path / "raw"
    out.mkdir()
    for name in ("_done.json", "_crash.json", "p01.json"):
        (out / name).write_text("{}", encoding="utf-8")
    install.install(scripts, probes=["p01"], params={}, run_id="r", out_dir=out)
    assert not (out / "_done.json").exists() and not (out / "_crash.json").exists()
    assert (out / "p01.json").exists()   # 只清标记，不动结果


def test_install_rejects_missing_scripts_dir_unless_create(tmp_path):
    scripts = tmp_path / "no" / "Scripts"
    with pytest.raises(SystemExit):
        install.install(scripts, probes=["p01"], params={}, run_id="r", out_dir=tmp_path)
    assert not scripts.exists()
    install.install(scripts, probes=["p01"], params={}, run_id="r", out_dir=tmp_path, create=True)
    assert (scripts / "FurdfProbe" / "request.json").is_file()


@pytest.mark.parametrize("probes", [[], ["p1"], ["p01x1"], ["P01"], ["p01 p02"], ["../p01"]])
def test_install_rejects_empty_or_malformed_probe_names(tmp_path, probes):
    scripts = tmp_path / "Scripts"
    scripts.mkdir()
    with pytest.raises(SystemExit):
        install.install(scripts, probes=probes, params={}, run_id="r", out_dir=tmp_path)
    assert not (scripts / "FurdfProbe").exists()   # 拒绝时什么都没拷


def test_install_into_path_with_spaces_and_chinese(tmp_path):
    scripts = tmp_path / "含 空格 与 中文" / "Scripts"
    scripts.mkdir(parents=True)
    install.install(scripts, probes=["p06b", "p01"], params={}, run_id="r", out_dir=tmp_path / "输出 目录")
    saved = json.loads((scripts / "FurdfProbe" / "request.json").read_text(encoding="utf-8"))
    assert saved["probes"] == ["p06b", "p01"] and saved["out_dir"] == str(tmp_path / "输出 目录")

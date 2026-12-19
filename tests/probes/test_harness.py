import json
from fprobe_lib import harness


def run(tmp_path, registry, probes, params=None):
    req = {"run_id": "r1", "out_dir": str(tmp_path), "probes": probes, "params": params or {}}
    return harness.run_probes(req, registry, {"python": "x"})


def test_result_file_per_probe_and_done_marker(tmp_path):
    out = run(tmp_path, {"p01": lambda p: {"a": 1}}, ["p01"])
    assert out[0]["ok"] is True and out[0]["data"] == {"a": 1}
    saved = json.loads((tmp_path / "p01.json").read_text(encoding="utf-8"))
    assert saved["probe"] == "p01" and saved["run_id"] == "r1" and saved["env"] == {"python": "x"}
    assert json.loads((tmp_path / "_done.json").read_text(encoding="utf-8")) == {"run_id": "r1", "probes": ["p01"], "ok": [True]}


def test_exception_is_recorded_cleanup_runs_and_next_probe_still_runs(tmp_path):
    seen = []

    def bad(p):
        p.cleanup(lambda: seen.append("first"))
        p.cleanup(lambda: seen.append("second"))
        raise RuntimeError("炸了")

    out = run(tmp_path, {"p01": bad, "p02": lambda p: {"fine": True}}, ["p01", "p02"])
    assert out[0]["ok"] is False and "RuntimeError: 炸了" in out[0]["error"] and "Traceback" in out[0]["error"]
    assert seen == ["second", "first"]
    assert out[1]["ok"] is True


def test_cleanup_error_does_not_mask_result(tmp_path):
    def probe(p):
        p.cleanup(lambda: 1 / 0)
        return {"v": 2}

    out = run(tmp_path, {"p01": probe}, ["p01"])
    assert out[0]["ok"] is True and out[0]["data"] == {"v": 2}
    assert len(out[0]["cleanup_errors"]) == 1 and "ZeroDivisionError" in out[0]["cleanup_errors"][0]


def test_unknown_probe(tmp_path):
    out = run(tmp_path, {}, ["p99"])
    assert out[0]["ok"] is False and out[0]["error"] == "unknown probe"


def test_params_and_tmp_dir(tmp_path):
    def probe(p):
        (p.tmp_dir / "x.txt").write_text("1", encoding="utf-8")
        p.note("说明")
        return {"r": p.params["radius_mm"]}

    out = run(tmp_path, {"p01": probe}, ["p01"], {"p01": {"radius_mm": 50.0}})
    assert out[0]["data"] == {"r": 50.0} and out[0]["notes"] == ["说明"]
    assert (tmp_path / "tmp" / "p01" / "x.txt").is_file()


def test_json_is_utf8_and_tolerates_odd_values(tmp_path):
    class Odd:
        def __str__(self):
            return "<奇怪的对象>"

    run(tmp_path, {"p01": lambda p: {"名字": "轮\x7f组", "obj": Odd(), "t": (1, 2)}}, ["p01"])
    raw = (tmp_path / "p01.json").read_bytes().decode("utf-8")
    assert "名字" in raw                      # 中文没有被转义
    data = json.loads(raw)["data"]
    assert data == {"名字": "轮\x7f组", "obj": "<奇怪的对象>", "t": [1, 2]}


def test_source_hash_changes_with_content(tmp_path):
    (tmp_path / "a.py").write_text("x = 1\n", encoding="utf-8")
    h1 = harness.source_hash(tmp_path)
    (tmp_path / "a.py").write_text("x = 2\n", encoding="utf-8")
    assert harness.source_hash(tmp_path) != h1 and len(h1) == 40

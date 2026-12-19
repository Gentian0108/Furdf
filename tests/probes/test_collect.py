import importlib.util
import json
from pathlib import Path

from fprobe_lib import harness

REPO = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("probe_collect", REPO / "tools" / "probes" / "collect.py")
collect = importlib.util.module_from_spec(spec)
spec.loader.exec_module(collect)


def put(raw, name, source_hash):
    env = {"python": "3.14.0", "platform": "darwin", "fusion": "x", "source_hash": source_hash}
    (raw / f"{name}.json").write_text(json.dumps(
        {"probe": name, "run_id": "r1", "ok": True, "seconds": 1.0, "data": {}, "notes": [], "error": None,
         "cleanup_errors": [], "env": env}), encoding="utf-8")


def test_result_from_older_script_is_flagged(tmp_path):
    probe_dir = tmp_path / "FurdfProbe"
    probe_dir.mkdir()
    (probe_dir / "FurdfProbe.py").write_text("x = 1\n", encoding="utf-8")
    raw = tmp_path / "raw"
    raw.mkdir()
    put(raw, "p98", harness.source_hash(probe_dir))   # 和当前脚本一致
    put(raw, "p99", "0" * 40)                         # 装进 Fusion 的是旧脚本
    lines = collect.table(raw, probe_dir).splitlines()
    row = {name: next(l for l in lines if l.startswith(f"| {name} |")) for name in ("p98", "p99")}
    assert "用的是旧脚本" in row["p99"]
    assert "用的是旧脚本" not in row["p98"]

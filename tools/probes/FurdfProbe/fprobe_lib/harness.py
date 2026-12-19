"""实测调度：逐项运行、记录异常、执行清理、写结果文件。不依赖 adsk。"""
import hashlib
import json
import time
import traceback
from pathlib import Path


class Probe:
    """传给每个实测函数的工具。"""

    def __init__(self, params, tmp_dir):
        self.params = params
        self.tmp_dir = tmp_dir
        self._cleanups = []
        self._notes = []

    def cleanup(self, fn):
        self._cleanups.append(fn)

    def note(self, text):
        self._notes.append(str(text))


def to_jsonable(value):
    if value is None or isinstance(value, (str, int, float, bool)):
        return value
    if isinstance(value, dict):
        return {(k if isinstance(k, str) else str(k)): to_jsonable(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [to_jsonable(v) for v in value]
    return str(value)


def source_hash(folder):
    folder = Path(folder)
    h = hashlib.sha1()
    for f in sorted(folder.rglob("*.py"), key=lambda p: p.relative_to(folder).as_posix()):
        h.update(f.relative_to(folder).as_posix().encode("utf-8"))
        h.update(b"\0")
        h.update(f.read_bytes())
        h.update(b"\0")
    return h.hexdigest()


def _write_json(path, obj):
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as f:
        json.dump(obj, f, ensure_ascii=False, indent=1)
    tmp.replace(path)


def _run_cleanups(probe):
    errors = []
    for fn in reversed(probe._cleanups):
        try:
            fn()
        except BaseException:
            errors.append(traceback.format_exc())
    return errors


def run_probes(request, registry, env):
    out_dir = Path(request["out_dir"])
    out_dir.mkdir(parents=True, exist_ok=True)
    run_id = request["run_id"]
    params = request.get("params") or {}
    results = []
    for name in request["probes"]:
        started = time.time()
        result = {"probe": name, "run_id": run_id, "ok": False, "seconds": 0.0, "data": {}, "notes": [],
                  "error": None, "cleanup_errors": [], "env": env}
        fn = registry.get(name)
        if fn is None:
            result["error"] = "unknown probe"
        else:
            tmp_dir = out_dir / "tmp" / name
            tmp_dir.mkdir(parents=True, exist_ok=True)
            probe = Probe(params.get(name, {}), tmp_dir)
            try:
                result["data"] = fn(probe)
                result["ok"] = True
            except BaseException:
                result["error"] = traceback.format_exc()
            result["cleanup_errors"] = _run_cleanups(probe)
            result["notes"] = probe._notes
        result["seconds"] = round(time.time() - started, 3)
        result = to_jsonable(result)
        _write_json(out_dir / f"{name}.json", result)
        results.append(result)
    _write_json(out_dir / "_done.json", {"run_id": run_id, "probes": list(request["probes"]),
                                         "ok": [r["ok"] for r in results]})
    return results

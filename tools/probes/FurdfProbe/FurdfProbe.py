"""Fusion 入口：读旁边的 request.json，逐项运行实测，结果写到 out_dir。成功和失败都不弹窗。"""
import importlib
import json
import re
import sys
import traceback
from pathlib import Path

_PROBE_MODULES = ("p_export", "p_scan", "p_doc", "p_proc", "p_phys")


def _collect_registry():
    registry = {}
    for mod_name in _PROBE_MODULES:
        full = "fprobe_lib." + mod_name
        try:
            mod = importlib.import_module(full)
        except ModuleNotFoundError as e:
            if e.name == full:
                continue
            raise
        for attr in dir(mod):
            if re.fullmatch(r"p\d\d[a-z]?", attr) and callable(getattr(mod, attr)):
                registry[attr] = getattr(mod, attr)
    return registry


def run(context):
    here = Path(__file__).resolve().parent
    out_dir = here
    saved_path = list(sys.path)
    try:
        sys.path.insert(0, str(here))
        for key in [k for k in sys.modules if k == "fprobe_lib" or k.startswith("fprobe_lib.")]:
            del sys.modules[key]
        from fprobe_lib import harness
        request = json.loads((here / "request.json").read_text(encoding="utf-8-sig"))
        out_dir = Path(request["out_dir"])
        registry = _collect_registry()
        import adsk.core
        env = {"python": sys.version, "platform": sys.platform,
               "fusion": adsk.core.Application.get().version,
               "source_hash": harness.source_hash(here)}
        harness.run_probes(request, registry, env)
    except BaseException:
        try:
            out_dir.mkdir(parents=True, exist_ok=True)
            (out_dir / "_crash.json").write_text(
                json.dumps({"error": traceback.format_exc()}, ensure_ascii=False, indent=1), encoding="utf-8")
        except BaseException:
            pass
    finally:
        sys.path[:] = saved_path

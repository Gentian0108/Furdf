from helpers.blender_run import run_in_blender
from helpers.build import REPO

CODE = r'''
import importlib, runpy, sys, traceback
from pathlib import Path

root = Path(ARGS[0])
done, failed = [], {}
for p in sorted(root.rglob("*.py")):
    rel = p.relative_to(root).with_suffix("")
    key = "/".join(rel.parts)
    try:
        parts = list(rel.parts)
        if parts[0] == "furdf" and parts[1] in ("core", "blender") or parts == ["furdf", "__init__"]:
            if parts[-1] == "__init__":
                parts.pop()
            importlib.import_module(".".join(parts))
        elif parts == ["blender_main"]:
            runpy.run_path(str(p), run_name="furdf_not_main")
        else:
            compile(p.read_text(encoding="utf-8"), str(p), "exec")     # Fusion 层要 adsk，只查语法
        done.append(key)
    except Exception:
        failed[key] = traceback.format_exc()
emit({"done": done, "failed": failed, "python": list(sys.version_info[:2])})
'''


def test_every_file_loads_in_blender_python():
    out = run_in_blender(CODE, str(REPO / "Furdf"))
    assert out["failed"] == {}
    assert len(out["done"]) == len(list((REPO / "Furdf").rglob("*.py")))
    assert {"furdf/blender/compat", "furdf/blender/steps", "furdf/core/cli", "blender_main"} <= set(out["done"])
    assert out["python"] >= [3, 11]

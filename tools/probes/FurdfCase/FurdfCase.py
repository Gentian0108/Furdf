"""第 10 项：入口 FurdfCase 和代码包 furdfcase 只差大小写，在 Fusion 里会不会串。不弹窗：任何异常都写进结果文件。"""
import json
import sys
import traceback
from pathlib import Path


def run(context):
    saved_path = list(sys.path)
    out_file = None
    try:
        here = Path(__file__).resolve().parent
        request = json.loads((here / "request.json").read_text(encoding="utf-8-sig"))
        out_dir = Path(request["out_dir"])
        out_dir.mkdir(parents=True, exist_ok=True)
        out_file = out_dir / request["p10_file"]
        keys_before = sorted(k for k in sys.modules if k.lower() == "furdfcase" or k.lower().startswith("furdfcase."))
        for key in [k for k in sys.modules if k == "furdfcase" or k.startswith("furdfcase.")]:
            del sys.modules[key]
        sys.path.insert(0, str(here))
        import furdfcase.inner
        pkg = sys.modules["furdfcase"]
        result = {"entry_name": __name__, "entry_file": __file__, "keys_before": keys_before,
                  "pkg_file": pkg.__file__, "pkg_is_package": hasattr(pkg, "__path__"),
                  "value": furdfcase.inner.VALUE, "entry_still_in_modules": __name__ in sys.modules,
                  "python": sys.version}
    except BaseException:
        result = {"error": traceback.format_exc(), "python": sys.version}
    finally:
        sys.path[:] = saved_path
    try:
        if out_file is not None:
            out_file.write_text(json.dumps(result, ensure_ascii=False, indent=1), encoding="utf-8")
    except BaseException:
        pass

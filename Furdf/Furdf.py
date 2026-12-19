"""Fusion 入口：每次运行前清掉缓存的 furdf 模块，再加载旁边的代码包并运行。"""
import importlib
import sys
import traceback
from pathlib import Path

import adsk.core


def _show(text):
    try:
        adsk.core.Application.get().userInterface.messageBox(text)
    except Exception:
        pass


def run(context):
    here = Path(__file__).resolve().parent
    saved_path = list(sys.path)
    try:
        for name in [k for k in sys.modules if k == "furdf" or k.startswith("furdf.")]:
            del sys.modules[name]                 # Fusion 两次运行之间保留 sys.modules，不清的话改了代码要重启
        sys.path.insert(0, str(here))
        importlib.invalidate_caches()
        import furdf
        loaded = Path(furdf.__file__).resolve().parent
        expected = here / "furdf"
        if loaded != expected:
            _show("加载到的 furdf 不是入口旁边那一份。\n加载到：%s\n应该是：%s" % (loaded, expected))
            return
        from furdf.fusion import app
        app.run(context)
    except Exception:
        _show("Furdf 出错：\n" + traceback.format_exc())
    finally:
        sys.path[:] = saved_path

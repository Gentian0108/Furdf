import sys

import pytest


def _forget_furdf_fusion():
    for name in [n for n in sys.modules if n == "furdf.fusion" or n.startswith("furdf.fusion.")]:
        del sys.modules[name]
    pkg = sys.modules.get("furdf")
    if pkg is not None and hasattr(pkg, "fusion"):
        delattr(pkg, "fusion")


@pytest.fixture
def fake_adsk(monkeypatch, tmp_path_factory):
    """fake_adsk(design=None, ui=None) → 假 Application。sys.modules 的 adsk、adsk.core、adsk.fusion 指到假模块；
    装和拆时都清掉 sys.modules 里的 furdf.fusion.*（入口脚本在真 Fusion 里每次都要重新 import）。
    FURDF_HOME 也指到临时文件夹：Fusion 端会在那里记「上次用的文件夹」，测试不能写进真的 ~/.furdf。"""
    from fakes import adsk as fake_pkg
    from fakes.adsk import core, fusion

    monkeypatch.setenv("FURDF_HOME", str(tmp_path_factory.mktemp("furdf_home")))
    _forget_furdf_fusion()

    def install(design=None, ui=None):
        app = core.Application(design, ui)
        monkeypatch.setitem(sys.modules, "adsk", fake_pkg)
        monkeypatch.setitem(sys.modules, "adsk.core", core)
        monkeypatch.setitem(sys.modules, "adsk.fusion", fusion)
        monkeypatch.setattr(core.Application, "_current", app)
        return app

    yield install
    _forget_furdf_fusion()


class FusionEnv:
    """fusion_env：假 Fusion + 假 Blender 启动器 + 假时钟。run(design, ui) 跑一遍 furdf.fusion.app.run，返回最后一个弹窗的文字。"""

    def __init__(self, fake_adsk, tmp_path, monkeypatch):
        from pathlib import Path
        from furdf.core import launcher

        self._fake_adsk = fake_adsk
        self.work = tmp_path / "工作 目录"
        self.work.mkdir()
        self.launched = []
        self.statuses = []
        self.clock = [1000.0]
        self.blender = (Path("/fake/blender"), [])
        self.app = None
        monkeypatch.setattr(launcher, "find_blender", lambda configured: self.blender)

        def start(blender, tool_dir, work_dir, args):
            self.launched.append((blender, tool_dir, work_dir, list(args)))
            return 4321

        monkeypatch.setattr(launcher, "start_blender", start)

    def _tick(self, seconds):
        from furdf.core import launcher

        self.clock[0] += seconds
        if self.statuses:
            launcher.write_status(self.work / "cache" / "build", **{"heartbeat": self.clock[0], **self.statuses.pop(0)})

    def run(self, design, ui):
        self.app = self._fake_adsk(design, ui)
        from furdf.fusion import app

        app._now = lambda: self.clock[0]
        app._sleep = self._tick
        app.run({})
        return ui.boxes[-1]["text"]


@pytest.fixture
def fusion_env(fake_adsk, tmp_path, monkeypatch):
    return FusionEnv(fake_adsk, tmp_path, monkeypatch)

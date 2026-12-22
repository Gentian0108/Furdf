import sys

import pytest


def _forget_furdf_fusion():
    for name in [n for n in sys.modules if n == "furdf.fusion" or n.startswith("furdf.fusion.")]:
        del sys.modules[name]
    pkg = sys.modules.get("furdf")
    if pkg is not None and hasattr(pkg, "fusion"):
        delattr(pkg, "fusion")


@pytest.fixture(autouse=True)
def _no_mujoco_by_default(request, monkeypatch):
    """每个测试默认让 mujoco_check 步骤看到「没装 mujoco」（I901）：测试进程自己装了 mujoco（MJ=1）也一样，免得每个驱动流水线的测试都悄悄跑真的 MuJoCo。
    要真的去找的测试加 @pytest.mark.real_mujoco（real_coacd 也算：decomp 找 coacd 走的是同一个 find_python）。"""
    if request.node.get_closest_marker("real_mujoco") is None and request.node.get_closest_marker("real_coacd") is None:
        from furdf.core import mjcheck

        monkeypatch.setattr(mjcheck, "find_python", lambda *a, **k: None)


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


@pytest.fixture(autouse=True)
def _no_coacd_by_default(request, monkeypatch):
    """每个测试默认让 decompose 步骤看到「没找到 coacd」（E904）：本机装了 coacd（COACD=1）也一样，默认找不到就不能假装通过。
    要真的去找的测试加 @pytest.mark.real_coacd；要「构建成功」又不测 CoACD 本身的，用 fake_coacd 夹具。"""
    if request.node.get_closest_marker("real_coacd") is None:
        from furdf.core import decomp

        monkeypatch.setattr(decomp, "find_coacd", lambda *a, **k: None)


@pytest.fixture
def fake_coacd(monkeypatch):
    """把 decomp.find_coacd / run_probe 换成假的（每个 link 的包围盒当唯一一块，版本号 "0.0-fake"）；返回 coacd_fake 模块，calls 是调用记录。"""
    from fakes import coacd_fake
    from furdf.core import decomp

    coacd_fake.calls.clear()
    monkeypatch.setattr(decomp, "find_coacd", coacd_fake.fake_find)
    monkeypatch.setattr(decomp, "run_probe", coacd_fake.fake_run)
    return coacd_fake

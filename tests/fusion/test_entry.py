import importlib.util, json, shutil, sys, types
from pathlib import Path
import pytest

REPO = Path(__file__).resolve().parents[2]
ENTRY = REPO / "Furdf" / "Furdf.py"


def load(path):                                   # 像 Fusion 那样按文件加载入口；模块名学 Fusion 的写法（实测形如 "__main__%2F…%2FFurdf_py"），故意不叫 furdf
    spec = importlib.util.spec_from_file_location("__main__%2Ftmp%2FFurdf%2FFurdf_py", path)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod); return mod


@pytest.fixture
def clean():
    mine = lambda k: k == "furdf" or k.startswith("furdf.")
    path, mods = list(sys.path), {k: v for k, v in sys.modules.items() if mine(k)}
    yield
    for k in [k for k in sys.modules if mine(k)]:
        del sys.modules[k]
    sys.modules.update(mods); sys.path[:] = path


def tiny_tool(tmp_path, app_source):              # 一份只有入口和最小代码包的「另一处拷贝」
    tool = tmp_path / "别处" / "Furdf"; (tool / "furdf" / "fusion").mkdir(parents=True)
    shutil.copy(ENTRY, tool / "Furdf.py")
    for p in (tool / "furdf" / "__init__.py", tool / "furdf" / "fusion" / "__init__.py"):
        p.write_text("", encoding="utf-8")
    (tool / "furdf" / "fusion" / "app.py").write_text(app_source, encoding="utf-8")
    return tool


def test_reloads_the_package_next_to_it_on_every_run(fake_adsk, clean, tmp_path):
    fake_adsk(); seen = []
    tool = tiny_tool(tmp_path, "def run(context):\n    context.append('一')\n")
    entry = load(tool / "Furdf.py"); before = list(sys.path)
    sys.modules["Furdf"] = marker = types.ModuleType("Furdf")            # 入口自己在缓存里的样子：不许被清掉
    try:
        entry.run(seen)                                                   # 这时缓存里是仓库那份 furdf：必须被清掉
        (tool / "furdf" / "fusion" / "app.py").write_text("def run(context):\n    context.append('第二版')\n", encoding="utf-8")
        entry.run(seen)                                                   # 改了代码不用重启
        assert seen == ["一", "第二版"] and sys.path == before and sys.modules["Furdf"] is marker
        assert Path(sys.modules["furdf"].__file__).resolve() == (tool / "furdf" / "__init__.py").resolve()
    finally:
        del sys.modules["Furdf"]


def test_refuses_to_run_a_different_copy(fake_adsk, clean, tmp_path):
    app = fake_adsk(); before = list(sys.path)
    lonely = tmp_path / "孤零零" / "Furdf"; lonely.mkdir(parents=True)
    shutil.copy(ENTRY, lonely / "Furdf.py")
    load(lonely / "Furdf.py").run(None)
    assert len(app.userInterface.boxes) == 1
    text = app.userInterface.boxes[0]["text"]
    assert "不是入口旁边那一份" in text
    assert str((REPO / "Furdf" / "furdf").resolve()) in text
    assert str(lonely / "furdf") in text
    assert sys.path == before


def test_path_is_restored_and_error_shown_when_import_fails(fake_adsk, clean, tmp_path):
    app = fake_adsk(); before = list(sys.path)
    tool = tiny_tool(tmp_path, "raise RuntimeError('坏了')\n")
    load(tool / "Furdf.py").run(None)
    assert sys.path == before
    assert "RuntimeError: 坏了" in app.userInterface.boxes[-1]["text"]


def test_real_entry_runs_the_real_app(fake_adsk, clean):
    app = fake_adsk()
    load(ENTRY).run(None)
    assert "没有打开的设计" in app.userInterface.boxes[-1]["text"]


def test_manifest_and_names():
    mine = json.loads((REPO / "Furdf" / "Furdf.manifest").read_text(encoding="utf-8"))
    probe = json.loads((REPO / "tools" / "probes" / "FurdfProbe" / "FurdfProbe.manifest").read_text(encoding="utf-8"))
    assert (mine["type"], mine["supportedOS"], mine["autodeskProduct"]) == ("script", "windows|mac", probe["autodeskProduct"])
    assert mine["description"][""] == "Fusion 总装 → URDF（配置驱动）"
    assert sorted(p.name for p in (REPO / "Furdf").iterdir() if p.name.lower().startswith("furdf")) == ["Furdf.manifest", "Furdf.py", "furdf"]


def test_no_event_handlers_threads_or_process_killing():
    files = [ENTRY, *sorted((REPO / "Furdf" / "furdf" / "fusion").glob("*.py"))]
    for f in files:
        text = f.read_text(encoding="utf-8")
        for bad in ("EventHandler", "autoTerminate", "customEvent", "import threading", "os.kill"):
            assert bad not in text, (f, bad)

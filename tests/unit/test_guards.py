import ast
import re
import sys
from pathlib import Path

import pytest

from helpers.imports import CORE_ORDER, imported_modules
from helpers.private import ROBOT_WORDS, find_words, sensor_words

REPO = Path(__file__).resolve().parents[2]
PKG = REPO / "Furdf" / "furdf"
STDLIB = set(sys.stdlib_module_names)


def py_files(folder: Path) -> list[Path]:
    return sorted(p for p in folder.rglob("*.py"))


def top(mod: str) -> str:
    return mod.split(".")[0]


# ── helpers 自己 ──
def test_imported_modules_resolves_relative(tmp_path):
    pkg = tmp_path / "furdf" / "core"
    pkg.mkdir(parents=True)
    f = pkg / "claim.py"
    f.write_text("import json\nfrom . import vec\nfrom .kinds import anchors\nfrom ..fusion import scan\nfrom furdf.core.diag import Diagnostics\n", encoding="utf-8")
    assert imported_modules(f) == {"json", "furdf.core", "furdf.core.vec", "furdf.core.kinds", "furdf.core.kinds.anchors",
                                   "furdf.fusion", "furdf.fusion.scan", "furdf.core.diag", "furdf.core.diag.Diagnostics"}


def test_core_order_is_the_agreed_one():
    assert CORE_ORDER == ("vec", "diag", "names", "structure", "schema", "kinds", "symmetry", "config", "model", "frames", "claim",
                          "sensor_lib", "motor_lib", "tree", "calib", "mass", "loops", "resolve", "meshfmt", "urdf", "mjcf_read", "mjcf", "isaac", "mjcheck", "decomp", "meshplan", "web_preview_col_js", "web_preview_js", "web_preview_tpl", "web_preview", "motor_match", "mech_ledger", "step_materials", "draft_gen", "fill", "report_md", "report",
                          "launcher", "pipeline_isaac", "pipeline", "selftest", "fusion_mcp", "step_probe_src", "step_import", "doctor", "cli")


# ── 三层边界（逻辑都是「接收包根目录」的小函数，下面的自检用 tmp_path 里的好坏文件证明它们会失败）──
DYNAMIC_IMPORTERS = {"import_module", "__import__"}


def dynamic_imports(path: Path) -> set[str]:
    """importlib.import_module("x") / __import__("x") 里写死的模块名；静态扫描 import 语句看不到它们。"""
    out = set()
    for n in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(n, ast.Call) and n.args and isinstance(n.args[0], ast.Constant) and isinstance(n.args[0].value, str):
            fn = n.func
            name = fn.id if isinstance(fn, ast.Name) else fn.attr if isinstance(fn, ast.Attribute) else ""
            if name in DYNAMIC_IMPORTERS and not n.args[0].value.startswith("."):   # ".x" 是包内相对导入
                out.add(n.args[0].value)
    return out


def all_imports(path: Path) -> set[str]:
    return imported_modules(path) | dynamic_imports(path)


def under(mod: str, prefix: str) -> bool:
    return mod == prefix or mod.startswith(prefix + ".")   # 要有点边界：furdf.corelib 不算 furdf.core


def allowed(mod: str, extra_tops: set[str], own_prefixes: tuple[str, ...]) -> bool:
    return (top(mod) in STDLIB or top(mod) in extra_tops or mod == "furdf" or re.fullmatch(r"furdf\.__\w+__", mod) is not None
            or any(under(mod, p) for p in own_prefixes))   # from furdf import __version__ 合法


def layer_violations(root: Path, layer: str, extra_tops: set[str], own_prefixes: tuple[str, ...],
                     forbidden: tuple[str, ...] = ()) -> list[tuple[str, str]]:
    folder = root / layer
    assert folder.is_dir() and any(folder.rglob("*.py")), f"{folder} 不存在或里面没有 .py：守卫会空转"
    return [(f.relative_to(root).as_posix(), m) for f in py_files(folder) for m in sorted(all_imports(f))
            if not allowed(m, extra_tops, own_prefixes) or any(under(m, n) for n in forbidden)]


CORE_RULE = (set(), ("furdf.core",))
FUSION_RULE = ({"adsk"}, ("furdf.core", "furdf.fusion"))
NO_CONFIG = ("tomllib", "furdf.core.config")  # Blender 层不读配置文件，只按 plan.json / model.json 干活（计划 0 §2）
BLENDER_RULE = ({"bpy", "bmesh", "mathutils", "numpy"}, ("furdf.core", "furdf.blender"))


def core_violations(root: Path):
    return layer_violations(root, "core", *CORE_RULE)


def fusion_violations(root: Path):
    return layer_violations(root, "fusion", *FUSION_RULE)


def blender_violations(root: Path):
    return layer_violations(root, "blender", *BLENDER_RULE, forbidden=NO_CONFIG)


def order_violations(root: Path) -> list[tuple[str, str]]:
    """core 内部只许向前依赖：后面的模块可以 import 前面的（CORE_ORDER），反过来、或者文件不在约定顺序里，都算违规。"""
    rank = {name: i for i, name in enumerate(CORE_ORDER)}
    core = root / "core"
    assert core.is_dir() and any(core.rglob("*.py")), f"{core} 不存在或里面没有 .py：守卫会空转"
    bad = []
    for f in py_files(core):
        me = f.relative_to(core).with_suffix("").parts[0]
        if me == "__init__":
            continue
        if me not in rank:
            bad.append((me, "不在约定的顺序里：先改计划 0 §2"))
            continue
        for m in all_imports(f):
            if under(m, "furdf.core") and m != "furdf.core":
                other = m.split(".")[2]
                if other not in rank:
                    bad.append((me, f"未知模块 {other}"))
                elif other != me and rank[other] >= rank[me]:
                    bad.append((me, other))
    return sorted(set(bad))


def write_pkg(root: Path, files: dict[str, str]) -> Path:
    """在 root/furdf/ 下造一个小包，返回包根目录。"""
    pkg = root / "furdf"
    for rel, text in files.items():
        f = pkg / rel
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text(text, encoding="utf-8")
    return pkg


def test_core_uses_only_stdlib_and_itself():
    assert core_violations(PKG) == []


def test_fusion_layer_uses_only_adsk_and_core():
    assert fusion_violations(PKG) == []


def test_blender_layer_uses_only_bpy_numpy_and_core():
    assert blender_violations(PKG) == []


def test_core_internal_order():
    assert order_violations(PKG) == []


def test_real_layer_folders_exist():
    for layer in ("core", "fusion", "blender"):
        assert (PKG / layer).is_dir() and (PKG / layer / "__init__.py").is_file()


def test_layer_guard_core_catches_bad_imports(tmp_path):
    pkg = write_pkg(tmp_path, {
        "core/__init__.py": "",
        "core/good.py": "import json\nimport furdf\nfrom furdf import __version__\nfrom . import vec\nfrom furdf.core.diag import D\n",
        "core/bad.py": "import numpy\nimport adsk.core\nfrom furdf.fusion import scan\nimport furdf.corelib\n",
    })
    assert core_violations(pkg) == [("core/bad.py", m) for m in ("adsk.core", "furdf.corelib", "furdf.fusion", "furdf.fusion.scan", "numpy")]


def test_layer_guard_fusion_and_blender_catch_bad_imports(tmp_path):
    pkg = write_pkg(tmp_path, {
        "fusion/__init__.py": "",
        "fusion/good.py": "import adsk.fusion\nimport json\nfrom furdf.core import vec\nfrom . import scan\n",
        "fusion/bad.py": "import bpy\nimport furdf.blender.run\n",
        "blender/__init__.py": "",
        "blender/good.py": "import bpy\nimport numpy as np\nfrom mathutils import Vector\nfrom furdf.core import model\n",
        "blender/bad.py": "import adsk\nimport tomllib\nfrom furdf.core.config import load\nfrom furdf.core import config\nimport furdf.fusion\n",
    })
    assert fusion_violations(pkg) == [("fusion/bad.py", "bpy"), ("fusion/bad.py", "furdf.blender.run")]
    assert blender_violations(pkg) == [("blender/bad.py", m) for m in (
        "adsk", "furdf.core.config", "furdf.core.config.load", "furdf.fusion", "tomllib")]


def test_layer_guard_sees_dynamic_imports(tmp_path):
    pkg = write_pkg(tmp_path, {
        "core/__init__.py": "",
        "core/dyn.py": "import importlib\nm = importlib.import_module('numpy')\nn = __import__('adsk')\nk = importlib.import_module(name)\n"
                       "r = importlib.import_module('.kinds', __package__)\n",   # 以 . 开头 = 包内相对导入，不是外部模块
    })
    assert core_violations(pkg) == [("core/dyn.py", "adsk"), ("core/dyn.py", "numpy")]


def test_layer_guard_refuses_to_pass_vacuously(tmp_path):
    with pytest.raises(AssertionError):
        core_violations(write_pkg(tmp_path, {"fusion/__init__.py": ""}))     # 没有 core 文件夹
    (tmp_path / "furdf" / "core").mkdir()
    with pytest.raises(AssertionError):
        core_violations(tmp_path / "furdf")                                 # core 里没有 .py


def test_order_guard_catches_backwards_unknown_and_dynamic(tmp_path):
    pkg = write_pkg(tmp_path, {
        "core/__init__.py": "",
        "core/vec.py": "from furdf.core import diag\n",                      # 倒着 import
        "core/diag.py": "from . import vec\nimport furdf.core.vec\nimport furdf.core.diag\n",   # 向前、自己：都合法
        "core/names.py": "from furdf.core.zzz import q\nimport importlib\nimportlib.import_module('furdf.core.cli')\n",
        "core/mystery.py": "",
    })
    assert order_violations(pkg) == [("mystery", "不在约定的顺序里：先改计划 0 §2"), ("names", "cli"), ("names", "未知模块 zzz"), ("vec", "diag")]


def test_order_guard_accepts_forward_imports(tmp_path):
    pkg = write_pkg(tmp_path, {"core/__init__.py": "", "core/vec.py": "import json\n",
                               "core/diag.py": "from furdf.core import vec\n", "core/cli.py": "from furdf.core.diag import D\nfrom . import vec\n"})
    assert order_violations(pkg) == []


def test_no_mujoco_import_in_package():   # 构建不依赖 mujoco：Furdf/ 下任何文件都不许 import 它
    bad = [(f.relative_to(PKG).as_posix(), m) for f in py_files(PKG.parent) for m in sorted(all_imports(f)) if top(m) == "mujoco"]
    assert bad == []


def test_no_coacd_or_numpy_import_in_package():   # 构建不依赖 coacd / numpy：Furdf/ 下任何文件都不许 import 它们（Blender 层的 numpy 除外）
    bad = [(f.relative_to(PKG).as_posix(), m) for f in py_files(PKG.parent) for m in sorted(all_imports(f))
           if top(m) == "coacd" or (top(m) == "numpy" and "blender" not in f.relative_to(PKG).parts)]
    assert bad == []


def test_mujoco_import_guard_catches_it(tmp_path):
    f = tmp_path / "x.py"
    f.write_text("import mujoco\nfrom mujoco import MjModel\nimport importlib\nimportlib.import_module('mujoco')\n", encoding="utf-8")
    assert {top(m) for m in all_imports(f)} >= {"mujoco"}


# ── 不许出现具体机器人的内容（规则见计划 0 §2；Furdf/ 下所有文件，文件名也查）──
BINARY_SUFFIXES = {".stl", ".dae", ".npz", ".png", ".blend", ".pyc"}
SAMPLE_WORDS = ("zorbot", "ZX900", "Tern", "大Arm")   # 编出来的示例词，只用来测检测规则本身；真正的词表是 helpers.private.ROBOT_WORDS


def word_hits(root: Path, robot_words: tuple[str, ...] = ROBOT_WORDS) -> tuple[list[tuple[str, list[str]]], int]:
    """返回 (命中列表, 扫描的文件数)。root 是 Furdf/ 文件夹；只跳过已知二进制后缀和 __pycache__。robot_words 是要查的机器人词，默认用词表。"""
    bad, scanned = [], 0
    for f in sorted(root.rglob("*")):
        rel = f.relative_to(root)
        if "__pycache__" in rel.parts:
            continue
        if f.is_dir():
            if any(f.iterdir()):
                continue   # 非空目录的名字随里面的文件一起查；只有空目录要自己报
            text = ""
        elif f.suffix.lower() in BINARY_SUFFIXES:
            text = ""   # 二进制内容不读，但文件名和目录名照查
        else:
            scanned += 1
            text = f.read_bytes().decode("utf-8", errors="replace")
        own_sensors = rel.parts[0] in ("sensors", "spec")
        names = rel.parts   # 文件名和每一级目录名都查，规则一样
        words = find_words(text, robot_words) + [w for n in names for w in find_words(n, robot_words)] + (
            [] if own_sensors else sensor_words(text) + [w for n in names for w in sensor_words(n)])
        if words:
            bad.append((rel.as_posix(), words))
    return bad, scanned


def test_word_detectors():
    assert find_words('pattern = "internal"  # external', SAMPLE_WORDS) == []          # 夹在更长的英文单词里不算
    assert find_words('Tern1 的外壳，output = "~/zorbot_urdf"，zx900-12，大arm 关节', SAMPLE_WORDS) == ["zorbot", "ZX900", "Tern", "大Arm"]
    assert sensor_words('type = "livox_mid360"') == ["mid360"] and sensor_words('part = "MID-360_4_3*"') == ["mid-360"] and sensor_words("midi3600") == []


def test_no_robot_specific_words_in_package():
    bad, scanned = word_hits(REPO / "Furdf")
    assert scanned > 0
    assert bad == []


def test_word_scan_covers_every_text_type_and_file_names(tmp_path):
    root = tmp_path / "Furdf"
    (root / "sensors").mkdir(parents=True)
    (root / "__pycache__").mkdir()
    for name in ("run.bat", "a.command", "b.sh", "c.cfg", "d.xml", "e.urdf", "f.yaml", "NOEXT"):
        (root / name).write_text("robot = zorbot\n", encoding="utf-8")
    (root / "zorbot_arm.toml").write_text("x = 1\n", encoding="utf-8")         # 只有文件名有问题
    (root / "ok.py").write_text("x = 1\n", encoding="utf-8")
    (root / "mesh.stl").write_bytes(b"zorbot")                                  # 已知二进制，跳过
    (root / "__pycache__" / "x.py").write_text("zorbot", encoding="utf-8")      # 缓存，跳过
    (root / "sensors" / "lidar.toml").write_text('part = "mid360"\n', encoding="utf-8")   # sensors/ 里允许传感器词
    (root / "core.toml").write_text('part = "mid360"\n', encoding="utf-8")
    (root / "zorbot_parts").mkdir()                                              # 目录名有机器人词，里面的文件本身干净
    (root / "zorbot_parts" / "clean.py").write_text("x = 1\n", encoding="utf-8")
    (root / "zorbot_meshes").mkdir()                                             # 只有二进制文件的目录，目录名照样查
    (root / "zorbot_meshes" / "x.stl").write_bytes(b"")
    (root / "zorbot_body.stl").write_bytes(b"")                                  # 二进制文件自己的名字有机器人词
    (root / "zorbot_empty").mkdir()                                              # 空目录也要查
    bad, scanned = word_hits(root, SAMPLE_WORDS)
    assert sorted(r for r, _ in bad) == ["NOEXT", "a.command", "b.sh", "c.cfg", "core.toml", "d.xml", "e.urdf", "f.yaml",
                                         "run.bat", "zorbot_arm.toml", "zorbot_body.stl", "zorbot_empty", "zorbot_meshes/x.stl", "zorbot_parts/clean.py"]
    assert scanned == 13


# ── 打开文本文件必须写 encoding ──
NOT_PATH_ROOTS = {"os", "tarfile", "zipfile", "gzip", "webbrowser", "tempfile", "io", "shutil"}   # 这些模块的 .open 不是 Path.open；其余接收者都查
SUBPROCESS_FUNCS = {"run", "Popen", "check_output", "check_call", "call"}
TEMPFILE_FUNCS = {"NamedTemporaryFile", "TemporaryFile", "SpooledTemporaryFile"}


def _callee(fn: ast.expr) -> tuple[str, str]:
    """(接收者的名字或 ""，函数名)：open → ("", "open")；os.open → ("os", "open")；Path('a').open → ("", "open")。"""
    if isinstance(fn, ast.Name):
        return "", fn.id
    if isinstance(fn, ast.Attribute):
        v = fn.value
        return (v.id if isinstance(v, ast.Name) else v.attr if isinstance(v, ast.Attribute) else ""), fn.attr
    return "", ""


def _root_name(recv: ast.expr) -> str:
    """接收者最左边的名字：zipfile.ZipFile('a') → zipfile；self.cfg_path → self；(Path('a') / 'b') 经过 BinOp，没有 → ""。"""
    while True:
        if isinstance(recv, ast.Name):
            return recv.id
        if isinstance(recv, ast.Attribute | ast.Subscript):
            recv = recv.value
        elif isinstance(recv, ast.Call):
            recv = recv.func
        else:
            return ""


def _mode(node: ast.Call, pos: int):
    """open 的 mode：第 pos 个位置参数或 mode=；没写是 "r"；不是常量返回 None（看不出来，不判）。"""
    arg = node.args[pos] if len(node.args) > pos else next((k.value for k in node.keywords if k.arg == "mode"), None)
    if arg is None:
        return "r"
    return arg.value if isinstance(arg, ast.Constant) and isinstance(arg.value, str) else None


def _text_mode(mode) -> bool:
    return mode is not None and "b" not in mode


def _truthy_kw(node: ast.Call, *names: str) -> bool:
    return any(k.arg in names and isinstance(k.value, ast.Constant) and k.value.value is True for k in node.keywords)


def calls_without_encoding(path: Path) -> list[int]:
    tree = ast.parse(path.read_text(encoding="utf-8"))
    out = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        recv, name = _callee(node.func)
        kw = {k.arg for k in node.keywords}
        bare = isinstance(node.func, ast.Name)
        enc = "encoding" in kw
        if (bare and name == "open") or (recv == "io" and name == "open"):
            bad = _text_mode(_mode(node, 1)) and not enc and len(node.args) < 4
        elif recv == "codecs" and name == "open":
            bad = not enc and len(node.args) < 3
        elif isinstance(node.func, ast.Attribute) and name == "open" and _root_name(node.func.value) not in NOT_PATH_ROOTS:
            bad = _text_mode(_mode(node, 0)) and not enc and len(node.args) < 3   # Path.open(mode, buffering, encoding)
        elif name in {"read_text", "write_text"} and isinstance(node.func, ast.Attribute):
            bad = not enc and not (name == "read_text" and len(node.args) >= 1) and not (name == "write_text" and len(node.args) >= 2)
        elif recv == "subprocess" and name in SUBPROCESS_FUNCS:
            bad = _truthy_kw(node, "text", "universal_newlines") and not enc
        elif (recv == "tempfile" or bare) and name in TEMPFILE_FUNCS:
            mode = _mode(node, 0) if (node.args or "mode" in kw) else "b"   # 不写 mode 时默认是二进制 w+b
            bad = _text_mode(mode) and not enc
        elif name == "TextIOWrapper":
            bad = not enc and len(node.args) < 2
        else:
            bad = False
        if bad:
            out.append(node.lineno)
    return out


def test_detector_catches_missing_encoding(tmp_path):
    f = tmp_path / "x.py"
    f.write_text("open('a')\nopen('a', 'rb')\nopen('a', 'w', encoding='utf-8')\nfrom pathlib import Path\nPath('a').read_text()\nPath('a').write_text('x', encoding='utf-8')\n", encoding="utf-8")
    assert calls_without_encoding(f) == [1, 5]


def test_detector_has_no_false_positives_on_binary_and_non_builtin_open(tmp_path):
    f = tmp_path / "x.py"
    f.write_text("import os, tarfile, webbrowser, subprocess, tempfile, zipfile\nfrom pathlib import Path\n"
                 "Path('a').open('rb')\n"
                 "os.open('a', os.O_RDONLY)\n"
                 "tarfile.open('a.tgz', 'r:gz')\n"
                 "webbrowser.open(url)\n"
                 "zipfile.ZipFile('a').open('x')\n"
                 "open('a', mode)\n"
                 "open('a', 'wb')\n"
                 "subprocess.run(['x'], capture_output=True)\n"
                 "subprocess.run(['x'], text=True, encoding='utf-8')\n"
                 "tempfile.NamedTemporaryFile()\n"
                 "tempfile.NamedTemporaryFile(mode='w', encoding='utf-8')\n"
                 "(Path('a') / 'b').read_text('utf-8')\n"
                 "p.open('w', -1, 'utf-8')\n"                               # 第 3 个位置参数就是 encoding
                 "p.open('rb')\n", encoding="utf-8")
    assert calls_without_encoding(f) == []


def test_detector_catches_the_other_ways_to_get_the_locale_codec(tmp_path):
    f = tmp_path / "x.py"
    f.write_text("import io, codecs, subprocess, tempfile\nfrom pathlib import Path\n"
                 "Path('a').open()\n"                                         # 3
                 "Path('a').open('w')\n"                                      # 4
                 "(Path('a') / 'b').open('r')\n"                              # 5
                 "subprocess.run(['x'], text=True)\n"                         # 6
                 "subprocess.check_output(['x'], universal_newlines=True)\n"  # 7
                 "tempfile.NamedTemporaryFile(mode='w')\n"                    # 8
                 "codecs.open('a', 'r')\n"                                    # 9
                 "io.TextIOWrapper(buf)\n"                                    # 10
                 "io.open('a')\n"                                             # 11
                 "codecs.open('a', 'r', 'utf-8')\n"                           # 12 ok
                 "io.TextIOWrapper(buf, encoding='utf-8')\n"                  # 13 ok
                 "p.open('w')\n"                                             # 14
                 "cfg.open()\n"                                              # 15 旧的接收者白名单漏掉的
                 "codecs.open(name, 'r')\n"                                  # 16 文件名是变量
                 "codecs.open('bin.txt', 'r')\n", encoding="utf-8")          # 17 文件名里的 b 不是二进制模式
    assert calls_without_encoding(f) == [3, 4, 5, 6, 7, 8, 9, 10, 11, 14, 15, 16, 17]


@pytest.mark.parametrize("folder", ["Furdf", "tools"])
def test_text_files_opened_with_encoding(folder):
    assert any(py_files(REPO / folder))
    bad = [(str(f.relative_to(REPO)), n) for f in py_files(REPO / folder) for n in calls_without_encoding(f)]
    assert bad == []


# ── 不出现 Mac 专用路径（设计 §3 反目标；只看字符串常量，注释不算）──
MAC_PATHS = ("/Applications", "~/Library", "/Users/", "/opt/homebrew")
LAUNCHER = "Furdf/furdf/core/launcher.py"   # 计划 4：找 Blender 的默认位置只许写在这里
MJCHECK = "Furdf/furdf/core/mjcheck.py"     # 0.4：找装了 mujoco 的 Python 时，macOS 上多试 Homebrew 的两个位置（只在 darwin 分支里）


def str_consts(tree: ast.AST) -> list[str]:
    return [n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)]


def mac_paths(path: Path) -> list[str]:
    return sorted(s for s in str_consts(ast.parse(path.read_text(encoding="utf-8"))) if any(m in s for m in MAC_PATHS))


def platform_branches(path: Path) -> set[str]:
    # "win32"、"darwin" 两个分支各有判断；Linux 没有默认安装位置，靠 shutil.which 查 PATH（设计 §6），记作 "PATH"
    tree = ast.parse(path.read_text(encoding="utf-8"))
    which = any(isinstance(n, ast.Attribute) and n.attr == "which" for n in ast.walk(tree))
    return ({"win32", "darwin"} & set(str_consts(tree))) | ({"PATH"} if which else set())


def test_mac_path_detector(tmp_path):
    f = tmp_path / "x.py"
    f.write_text('import shutil, sys\na = "/Applications/Blender.app"\nb = f"~/Library/Fusion/{a}"\nc = "/opt/homebrew/bin/blender"\n'
                 'd = "/Users/me/w"\ne = "Applications/Blender.app"\ng = "$HOME/.local/bin"\n# "/Users/x" 在注释里不算\n'
                 'if sys.platform == "win32":\n    h = shutil.which("blender")\n', encoding="utf-8")
    assert mac_paths(f) == ["/Applications/Blender.app", "/Users/me/w", "/opt/homebrew/bin/blender", "~/Library/Fusion/"]
    assert platform_branches(f) == {"win32", "PATH"}  # 没有 darwin 分支
    g = tmp_path / "y.py"
    g.write_text('import os\np = os.path.join(os.environ.get("ProgramFiles", ""), "Blender Foundation")\n', encoding="utf-8")
    assert mac_paths(g) == [] and platform_branches(g) == set()


def test_no_mac_only_paths():
    hits = {f.relative_to(REPO).as_posix(): mac_paths(f) for f in py_files(REPO / "Furdf")}
    assert [(rel, h) for rel, h in hits.items() if h and rel not in (LAUNCHER, MJCHECK)] == []
    assert hits.get(MJCHECK) in (None, [], ["/opt/homebrew/bin/python3"], ["/opt/homebrew/bin/python3", "/usr/local/bin/python3"])   # 只许是这两个 Python 位置
    if (REPO / MJCHECK).exists():
        assert "darwin" in platform_branches(REPO / MJCHECK)       # Homebrew 位置只在 macOS 分支里用
    if (REPO / LAUNCHER).exists():   # 计划 4 才建；写了 Mac 默认位置的这个文件，必须也管 Windows 和 Linux
        assert platform_branches(REPO / LAUNCHER) == {"win32", "darwin", "PATH"}

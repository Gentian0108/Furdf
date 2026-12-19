"""真 Blender 测试工具：在本机 Blender 里跑一段脚本或整个入口，拿回结果。"""
import atexit
import json
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

import pytest

from furdf.core import launcher
from helpers.build import REPO

BLENDER: Path | None = launcher.find_blender(os.environ.get("FURDF_BLENDER") or None)[0]

_PRELUDE = '''import json, sys
sys.path[:0] = [{furdf!r}, {tests!r}]
_argv = sys.argv[sys.argv.index("--") + 1:]
_RESULT, ARGS = _argv[0], _argv[1:]
def emit(obj):
    with open(_RESULT, "w", encoding="utf-8") as f:
        json.dump(obj, f, ensure_ascii=False)
'''
_HOME: list[Path] = []


def _session_home() -> Path:
    if not _HOME:
        home = Path(tempfile.mkdtemp(prefix="furdf_home_"))
        atexit.register(shutil.rmtree, home, ignore_errors=True)
        _HOME.append(home)
    return _HOME[0]


def _env(home: Path | None = None) -> dict:
    env = dict(os.environ, PYTHONIOENCODING="utf-8")
    env.pop("PYTHONPATH", None)
    if home is not None:
        env["FURDF_HOME"] = str(home)
    return env


def _tail(text: str, n: int = 40) -> str:
    return "\n".join(text.splitlines()[-n:])


def run_in_blender(code: str, *args: str, timeout: float = 300.0) -> dict:
    """在 Blender 里跑 code；脚本里有 ARGS（传进来的参数）和 emit(obj)（把结果交回来）。退出码非 0 或没 emit 就 pytest.fail。"""
    assert BLENDER is not None, "本机找不到 Blender"
    with tempfile.TemporaryDirectory(prefix="furdf_bl_") as tmp:
        tmp = Path(tmp)
        script, result = tmp / "script.py", tmp / "result.json"
        script.write_text(_PRELUDE.format(furdf=str(REPO / "Furdf"), tests=str(REPO / "tests")) + code + "\n", encoding="utf-8")
        cmd = [str(BLENDER), "-b", "--factory-startup", "--python-exit-code", "1", "--python", str(script), "--", str(result), *args]
        r = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace",
                           timeout=timeout, env=_env(_session_home()))
        if r.returncode != 0:
            pytest.fail(f"Blender 脚本失败，退出码 {r.returncode}：\n{_tail(r.stdout)}")
        if not result.exists():
            pytest.fail(f"Blender 脚本没有结果（没调用 emit）：\n{_tail(r.stdout)}")
        return json.loads(result.read_text(encoding="utf-8"))


def run_furdf(*argv: str, tool_dir: Path | None = None, home: Path | None = None, timeout: float = 900.0) -> subprocess.CompletedProcess:
    """在 Blender 里运行 blender_main.py；输出合并进 .stdout。"""
    assert BLENDER is not None, "本机找不到 Blender"
    tool = Path(tool_dir) if tool_dir is not None else REPO / "Furdf"
    cmd = [str(BLENDER), "-b", "--factory-startup", "--python-exit-code", "1", "--python", str(tool / "blender_main.py"), "--", *argv]
    return subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace",
                          timeout=timeout, env=_env(home if home is not None else _session_home()))

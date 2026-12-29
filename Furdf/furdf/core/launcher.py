"""找 Blender、写重跑脚本、后台启动 Blender、读写 status.json。纯标准库。

接口见计划 0 §9.17，status.json / rerun.json 的格式见 §8.6。
"""
import json
import os
import re
import shutil
import subprocess
import sys
import time
import tomllib
from collections.abc import Mapping, Sequence
from pathlib import Path, PurePath

_MAC_EXE = "Contents/MacOS/Blender"
_STATUS_FIELDS = ("pid", "state", "step", "done", "total", "message", "heartbeat", "summary", "error")


# ---------------------------------------------------------------- 找 Blender

def _version_key(folder: str) -> tuple[int, ...]:
    return tuple(int(n) for n in re.findall(r"\d+", folder))


def _default_candidates(platform: str, env: Mapping[str, str], home: Path) -> list[Path]:
    """各系统的默认安装位置（PATH 兜底不在这里）。"""
    if platform == "win32":
        base = Path(env.get("ProgramFiles") or r"C:\Program Files") / "Blender Foundation"
        try:
            found = [p for p in base.glob("Blender */blender.exe")]
        except OSError:
            return []
        return sorted(found, key=lambda p: _version_key(p.parent.name), reverse=True)
    if platform == "darwin":
        return [Path("/Applications/Blender.app") / _MAC_EXE, home / "Applications" / "Blender.app" / _MAC_EXE]
    return []


def _expand(text: str) -> Path:
    p = Path(text).expanduser()
    return p / _MAC_EXE if p.name.lower().endswith(".app") else p


def find_blender(configured: str | None) -> tuple[Path | None, list[str]]:
    """顺序：配置 → $FURDF_BLENDER → 默认位置 → PATH。返回（找到的路径，找到之前试过但不存在的位置）。"""
    searched: list[str] = []
    cands: list[Path] = []
    if configured:
        cands.append(_expand(configured))
    if os.environ.get("FURDF_BLENDER"):
        cands.append(_expand(os.environ["FURDF_BLENDER"]))
    cands.extend(_default_candidates(sys.platform, os.environ, Path.home()))
    for c in cands:
        if c.is_file():
            return c, searched
        searched.append(str(c))
    on_path = shutil.which("blender")
    if on_path and Path(on_path).is_file():
        return Path(on_path), searched
    searched.append("PATH: blender")
    return None, searched


# ---------------------------------------------------------------- rerun 文件

_COMMAND_TEMPLATE = """#!/bin/sh
# Furdf rerun (ASCII only). Usage: rerun.command [build|check|compare ...]
DIR="$(cd "$(dirname "$0")" && pwd)"
BL=""
for c in "@CONFIG_BLENDER@" "$FURDF_BLENDER" "@FOUND_BLENDER@" "/Applications/Blender.app/Contents/MacOS/Blender" "$HOME/Applications/Blender.app/Contents/MacOS/Blender" "$(command -v blender 2>/dev/null)"; do
  if [ -n "$c" ] && [ -x "$c" ] && [ ! -d "$c" ]; then
    BL="$c"
    break
  fi
done
if [ -z "$BL" ]; then
  echo "Blender not found. Set FURDF_BLENDER to the Blender executable, or put blender on PATH."
  exit 1
fi
exec "$BL" -b --factory-startup -P "$DIR/cache/rerun_boot.py" -- "$@"
"""

_BAT_TEMPLATE = r"""@echo off
setlocal
set "DIR=%~dp0"
set "BL="
if not "@CONFIG_BLENDER@"=="" if exist "@CONFIG_BLENDER@" set "BL=@CONFIG_BLENDER@"
if not defined BL if defined FURDF_BLENDER if exist "%FURDF_BLENDER%" set "BL=%FURDF_BLENDER%"
if not defined BL if not "@FOUND_BLENDER@"=="" if exist "@FOUND_BLENDER@" set "BL=@FOUND_BLENDER@"
if not defined BL for /f "delims=" %%D in ('dir /b /ad /o-n "%ProgramFiles%\Blender Foundation\Blender *" 2^>nul') do if not defined BL if exist "%ProgramFiles%\Blender Foundation\%%D\blender.exe" set "BL=%ProgramFiles%\Blender Foundation\%%D\blender.exe"
if not defined BL for /f "delims=" %%P in ('where blender 2^>nul') do if not defined BL set "BL=%%P"
if not defined BL (
  echo Blender not found. Set FURDF_BLENDER to the full path of blender.exe, or add it to PATH.
  pause
  exit /b 1
)
"%BL%" -b --factory-startup -P "%DIR%cache\rerun_boot.py" -- %*
set "RC=%ERRORLEVEL%"
if "%~1"=="" pause
exit /b %RC%
"""

_BOOT_SCRIPT = '''"""Furdf 重跑入口（由 rerun.command / rerun.bat 经 Blender 调用）。"""
import json
import runpy
import sys
from pathlib import Path

here = Path(__file__).resolve().parent
work = here.parent
info = json.loads((here / "rerun.json").read_text(encoding="utf-8"))
tool = Path(info["tool_dir"])
if not tool.is_absolute():
    tool = work / tool
if not tool.is_dir():
    print(f"找不到工具文件夹：{tool}")
    sys.exit(2)
args = sys.argv[sys.argv.index("--") + 1:] if "--" in sys.argv else []
if "--config" not in args and "--work" not in args:
    args += ["--work", str(work)]
main = tool / "blender_main.py"
if main.is_file():
    sys.argv = [str(main), "--", *args]
    runpy.run_path(str(main), run_name="__main__")
else:
    root = tool if (tool / "furdf").is_dir() else (tool.parents[1] if len(tool.parents) > 1 and (tool.parents[1] / "furdf").is_dir() else tool)
    sys.path.insert(0, str(root))
    from furdf.core import cli
    sys.exit(cli.main(args))
'''


def _bakeable(text: str) -> str:
    """能安全写进脚本的路径文本：纯 ASCII，且没有会被 shell / cmd 解释的字符；否则返回空串。"""
    if text.isascii() and text.isprintable() and not any(ch in text for ch in '"$`%'):
        return text
    return ""


def _config_blender(config_path: Path | None) -> str:
    if config_path is None:
        return ""
    try:
        value = tomllib.loads(Path(config_path).read_text(encoding="utf-8-sig")).get("robot", {}).get("blender")
    except (OSError, ValueError, AttributeError):
        return ""
    return _bakeable(str(_expand(value))) if isinstance(value, str) and value else ""


def _rel_or_abs(target: PurePath, base: PurePath) -> str:
    """target 在 base 里面 → 相对路径，否则绝对路径；都用正斜杠。"""
    try:
        return target.relative_to(base).as_posix()
    except ValueError:
        return target.as_posix()


def write_rerun_files(work_dir: Path, tool_dir: Path, config_path: Path | None, blender: Path | None) -> None:
    work_dir = Path(work_dir)
    cache = work_dir / "cache"
    cache.mkdir(parents=True, exist_ok=True)
    fill = {"@CONFIG_BLENDER@": _config_blender(config_path), "@FOUND_BLENDER@": _bakeable(str(blender)) if blender else ""}

    def render(template: str) -> str:
        for k, v in fill.items():
            template = template.replace(k, v)
        return template

    cmd = work_dir / "rerun.command"
    cmd.write_bytes(render(_COMMAND_TEMPLATE).encode("ascii"))
    cmd.chmod(0o755)
    (work_dir / "rerun.bat").write_bytes(render(_BAT_TEMPLATE).replace("\n", "\r\n").encode("ascii"))
    info = {"tool_dir": _rel_or_abs(Path(tool_dir), work_dir),
            "config": _rel_or_abs(Path(config_path), work_dir) if config_path else None,
            "blender": _rel_or_abs(Path(blender), work_dir) if blender else None}
    (cache / "rerun.json").write_text(json.dumps(info, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    (cache / "rerun_boot.py").write_text(_BOOT_SCRIPT, encoding="utf-8")


# ---------------------------------------------------------------- 启动

def _popen_kwargs(platform: str) -> dict:
    if platform == "win32":
        return {"creationflags": 0x00000008 | 0x00000200}   # DETACHED_PROCESS | CREATE_NEW_PROCESS_GROUP
    return {"start_new_session": True}


def start_blender(blender: Path, tool_dir: Path, work_dir: Path, args: Sequence[str]) -> int:
    """后台启动 Blender（Fusion 退出后也继续跑），输出进 cache/build/blender.log，返回进程号。"""
    log_dir = Path(work_dir) / "cache" / "build"
    log_dir.mkdir(parents=True, exist_ok=True)
    cmd = [str(blender), "-b", "--factory-startup", "-P", str(Path(tool_dir) / "blender_main.py"), "--", *args]
    with open(str(log_dir / "blender.log"), "wb") as log:
        proc = subprocess.Popen(cmd, cwd=work_dir, stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                **_popen_kwargs(sys.platform))
    return proc.pid


# ---------------------------------------------------------------- 状态文件

def _status_path(build_dir: Path) -> Path:
    return Path(build_dir) / "status.json"


def _defaults() -> dict:
    return {"pid": os.getpid(), "state": "running", "step": "", "done": 0, "total": 0, "message": "",
            "heartbeat": time.time(), "summary": None, "error": None}


def read_status(build_dir: Path) -> dict | None:
    try:
        data = json.loads(_status_path(build_dir).read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def _check_fields(fields: dict) -> None:
    bad = sorted(set(fields) - set(_STATUS_FIELDS))
    if bad:
        raise TypeError(f"不认识的状态字段：{'、'.join(bad)}")


def _write(build_dir: Path, data: dict) -> None:
    path = _status_path(build_dir)
    tmp = path.with_name(path.name + ".tmp")
    path.parent.mkdir(parents=True, exist_ok=True)
    for attempt in range(3):
        try:
            tmp.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
            os.replace(tmp, path)
            return
        except PermissionError:
            if attempt < 2:
                time.sleep(0.05)
    try:
        tmp.unlink()
    except OSError:
        pass


def write_status(build_dir: Path, **fields) -> None:
    _check_fields(fields)
    data = _defaults()
    data.update(read_status(build_dir) or {})
    data.update(fields)
    _write(build_dir, data)


def reset_status(build_dir: Path, **fields) -> None:
    _check_fields(fields)
    _write(build_dir, {**_defaults(), **fields})


def is_alive(status: dict | None, now: float, timeout_s: float = 30.0) -> bool:
    if not status or status.get("state") != "running":
        return False
    beat = status.get("heartbeat")
    return isinstance(beat, (int, float)) and now - beat <= timeout_s

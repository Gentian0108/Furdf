"""双模式工具目录定位、环境健康诊断（furdf doctor）与 Fusion 脚本插件安装（furdf install-fusion）。纯标准库。"""
from __future__ import annotations

import os
import shutil
import socket
import subprocess
import sys
import urllib.parse
from collections.abc import Mapping
from pathlib import Path

import furdf

from . import decomp, fusion_mcp, launcher, mjcheck, motor_lib, sensor_lib, step_import
from .diag import Diagnostics

ENV_FUSION_SCRIPTS_DIR = "FURDF_FUSION_SCRIPTS_DIR"
DEFAULT_MCP_TIMEOUT_S = 0.35
BLENDER_VERSION_TIMEOUT_S = 3.0
MISSING_ADDIN_STATUS = "未安装（可运行 furdf install-fusion 一键安装）"

_FUSION_SCRIPTS_REL = ("Autodesk", "Autodesk Fusion 360", "API", "Scripts")
_IGNORE_PATTERNS = ("__pycache__", "*.pyc", "*.pyo", ".DS_Store", "*.egg-info", "_bundled")


def _package_dir() -> Path:
    return Path(__file__).resolve().parents[1]


def resolve_tool_dir() -> Path:
    """定位运行时资源目录：源码/可编辑/插件模式返回外层 Furdf/；Wheel 模式返回 furdf/_bundled/。"""
    pkg_dir = _package_dir()
    outer = pkg_dir.parent
    if (outer / "motors").is_dir() and (outer / "spec").is_dir():
        return outer
    bundled = pkg_dir / "_bundled"
    return bundled if bundled.is_dir() else outer


def tool_mode(tdir: Path | None = None) -> str:
    """返回 'source'（外层含完整 furdf 包目录）或 'bundled'（Wheel 包内 _bundled 模式）。"""
    resolved = resolve_tool_dir() if tdir is None else Path(tdir)
    return "source" if (resolved / "furdf").is_dir() else "bundled"


def default_fusion_scripts_dir(
    platform: str | None = None,
    env: Mapping[str, str] | None = None,
    home: Path | None = None,
) -> Path:
    """返回当前系统的标准 Autodesk Fusion Scripts 目录；若设置了 FURDF_FUSION_SCRIPTS_DIR 则优先采用。"""
    plat = sys.platform if platform is None else platform
    environ = os.environ if env is None else env
    override = (environ.get(ENV_FUSION_SCRIPTS_DIR) or "").strip()
    if override:
        return Path(override).expanduser()
    user_home = Path.home() if home is None else Path(home)
    if plat == "darwin":
        return user_home.joinpath("Library", "Application Support", *_FUSION_SCRIPTS_REL)
    if plat == "win32":
        appdata = (environ.get("APPDATA") or "").strip()
        base = Path(appdata) if appdata else user_home.joinpath("AppData", "Roaming")
        return base.joinpath(*_FUSION_SCRIPTS_REL)
    return user_home.joinpath(".local", "share", "Autodesk", "Fusion360", "API", "Scripts")


def _materialize_selfcontained(tdir: Path, pkg_dir: Path, dest: Path) -> None:
    ignore = shutil.ignore_patterns(*_IGNORE_PATTERNS)
    shutil.copytree(tdir, dest, ignore=ignore)
    if not (dest / "furdf").is_dir():
        shutil.copytree(pkg_dir, dest / "furdf", ignore=ignore)


def resolve_fusion_tool_dir() -> Path:
    """供 pull 子命令向 Fusion 内置 Python 注入自包含工具目录（含 furdf/ 与 motors/、sensors/、spec/）。"""
    tdir = resolve_tool_dir()
    if (tdir / "furdf").is_dir():
        return tdir
    addin = default_fusion_scripts_dir() / "Furdf"
    if (addin / "Furdf.manifest").is_file() and (addin / "furdf" / "__init__.py").is_file():
        return addin
    home_base = Path(os.environ.get("FURDF_HOME") or (Path.home() / ".furdf"))
    cached = home_base / "runtime" / furdf.__version__ / "Furdf"
    if not ((cached / "Furdf.manifest").is_file() and (cached / "furdf" / "__init__.py").is_file()):
        try:
            cached.parent.mkdir(parents=True, exist_ok=True)
            if cached.exists():
                shutil.rmtree(cached)
            _materialize_selfcontained(tdir, _package_dir(), cached)
        except OSError:
            return tdir
    return cached


def _probe_blender_version(blender_path: Path, timeout_s: float = BLENDER_VERSION_TIMEOUT_S) -> str | None:
    kw = {"creationflags": getattr(subprocess, "CREATE_NO_WINDOW", 0x08000000)} if sys.platform == "win32" else {}
    try:
        proc = subprocess.run([str(blender_path), "--version"], stdin=subprocess.DEVNULL, capture_output=True,
                              text=True, encoding="utf-8", errors="replace", timeout=timeout_s, check=False, **kw)
    except (OSError, subprocess.SubprocessError):
        return None
    if proc.returncode != 0:
        return None
    return next((ln.strip() for ln in proc.stdout.splitlines() if ln.strip()), None)


def probe_fusion_mcp(url: str | None = None, timeout_s: float = DEFAULT_MCP_TIMEOUT_S) -> dict:
    """非阻塞探测本机 Fusion MCP 端口（默认 0.35 秒超时，Fusion 未启动时毫秒级返回）。"""
    target_url = fusion_mcp.resolve_url(url)
    try:
        parsed = urllib.parse.urlsplit(target_url)
        scheme, host = parsed.scheme.lower(), parsed.hostname
        port = parsed.port or (443 if scheme == "https" else 80)
    except ValueError:
        scheme, host, port = "", None, None
    if scheme not in ("http", "https") or not host or port is None:
        return {"ok": False, "reachable": False, "url": target_url, "host": host, "port": port, "status": "MCP 地址格式无效"}
    try:
        with socket.create_connection((host, port), timeout=max(0.05, float(timeout_s))):
            reachable = True
    except OSError:
        reachable = False
    status = "已连通" if reachable else "未连通（Fusion 未打开或未开启 Fusion MCP Server）"
    return {"ok": reachable, "reachable": reachable, "url": target_url, "host": host, "port": port, "status": status}


def inspect_fusion_addin(scripts_dir: Path | None = None) -> dict:
    """检查 Autodesk Fusion Scripts 目录下是否已安装 Furdf（区分 symlink 与 copy）。"""
    base = default_fusion_scripts_dir() if scripts_dir is None else Path(scripts_dir).expanduser()
    addin = base / "Furdf"
    if addin.is_symlink():
        valid = (addin / "Furdf.py").is_file() and (addin / "Furdf.manifest").is_file()
        try:
            target = str(addin.resolve())
        except OSError:
            target = None
        if valid:
            st = f"已安装（符号链接 → {target}）" if target else "已安装（符号链接）"
            return {"ok": True, "installed": True, "kind": "symlink", "scripts_dir": str(base), "path": str(addin), "target": target, "status": st}
        st = "符号链接已失效（可运行 furdf install-fusion 重新安装）"
        return {"ok": False, "installed": False, "kind": "broken_symlink", "scripts_dir": str(base), "path": str(addin), "target": target, "status": st}
    if addin.is_dir() and (addin / "Furdf.py").is_file() and (addin / "Furdf.manifest").is_file():
        return {"ok": True, "installed": True, "kind": "copy", "scripts_dir": str(base), "path": str(addin), "target": None, "status": "已安装（独立副本）"}
    return {"ok": False, "installed": False, "kind": None, "scripts_dir": str(base), "path": str(addin), "target": None, "status": MISSING_ADDIN_STATUS}


def _cmd_display(cmd: list[str] | None) -> str | None:
    return None if not cmd else (cmd[0] if len(cmd) == 1 else " ".join(cmd))


def run_doctor(*, timeout_s: float = DEFAULT_MCP_TIMEOUT_S, fusion_scripts_dir: Path | None = None) -> dict:
    """汇总 Furdf 运行环境的完整健康报告。"""
    tdir = resolve_tool_dir()
    mode = tool_mode(tdir)
    motors = motor_lib.load_motors(tdir / "motors", None, Diagnostics())
    sensors = sensor_lib.load_library(tdir / "sensors", None, Diagnostics())
    tool_ok = (tdir / "motors").is_dir() and (tdir / "sensors").is_dir() and (tdir / "spec").is_dir() and bool(motors) and bool(sensors)

    blender_path, searched = launcher.find_blender(None)
    blender_ver = _probe_blender_version(blender_path) if blender_path is not None else None

    tried_coacd: list[str] = []
    found_coacd = decomp.find_coacd(tried=tried_coacd)
    coacd_cmd = list(found_coacd[0]) if found_coacd is not None else None

    tried_mj: list[str] = []
    found_mj = mjcheck.find_python(tried=tried_mj, module="mujoco")
    mj_cmd = list(found_mj) if found_mj is not None else None

    tried_ocp: list[str] = []
    found_ocp = step_import.find_ocp_python(tried=tried_ocp)
    ocp_cmd = list(found_ocp) if found_ocp is not None else None

    return {
        "version": furdf.__version__,
        "ok": bool(tool_ok and blender_path is not None),
        "tool_dir": {"ok": tool_ok, "path": str(tdir), "mode": mode, "motors": len(motors), "sensors": len(sensors)},
        "python": {"ok": True, "executable": sys.executable, "version": ".".join(str(x) for x in sys.version_info[:3])},
        "blender": {"ok": blender_path is not None, "path": str(blender_path) if blender_path is not None else None, "version": blender_ver, "searched": searched},
        "coacd": {"ok": found_coacd is not None, "executable": _cmd_display(coacd_cmd), "command": coacd_cmd,
                  "version": found_coacd[1] if found_coacd is not None else None,
                  "hint": None if found_coacd is not None else mjcheck.install_hint(tried_coacd, module="coacd")},
        "mujoco": {"ok": found_mj is not None, "executable": _cmd_display(mj_cmd), "command": mj_cmd,
                   "hint": None if found_mj is not None else mjcheck.install_hint(tried_mj, module="mujoco")},
        "ocp_step": {"ok": found_ocp is not None, "executable": _cmd_display(ocp_cmd), "command": ocp_cmd,
                     "hint": None if found_ocp is not None else step_import.E702_NO_OCP_HINT},
        "fusion_mcp": probe_fusion_mcp(timeout_s=timeout_s),
        "fusion_addin": inspect_fusion_addin(fusion_scripts_dir),
    }


def format_doctor_text(report: dict) -> str:
    t, py, bl = report["tool_dir"], report["python"], report["blender"]
    mode_cn = "源码目录 (source)" if t["mode"] == "source" else "打包内置 (bundled)"
    bl_text = f"{bl['path']}" + (f"（{bl['version']}）" if bl["version"] else "") if bl["ok"] else f"未找到（已查找：{'、'.join(bl['searched']) or '无'}）"
    co, mj, ocp = report["coacd"], report["mujoco"], report["ocp_step"]
    co_text = f"{co['executable']}（版本 {co['version']}）" if co["ok"] else f"未找到（{co['hint']}）"
    mj_text = f"{mj['executable']}" if mj["ok"] else f"未找到（{mj['hint']}）"
    ocp_text = f"{ocp['executable']}" if ocp["ok"] else f"未找到（{ocp['hint']}）"
    mcp, addin = report["fusion_mcp"], report["fusion_addin"]
    return "\n".join([
        f"Furdf 环境诊断（v{report['version']}）",
        f"  工具目录：{t['path']}（{mode_cn}；内置电机 {t['motors']} 款、传感器 {t['sensors']} 款）",
        f"  Python：{py['version']}（{py['executable']}）",
        f"  Blender：{bl_text}",
        f"  CoACD（凸分解）：{co_text}",
        f"  MuJoCo（仿真校验）：{mj_text}",
        f"  OpenCASCADE（STEP 导入）：{ocp_text}",
        f"  Fusion 本地 MCP：{mcp['url']} — {mcp['status']}",
        f"  Fusion 脚本插件：{addin['status']}（目录：{addin['path']}）",
    ])


def _unlink_symlink(path: Path) -> None:
    try:
        path.unlink()
    except OSError:
        os.rmdir(path)


def _inspect_dest(dest: Path, active_tool_dir: Path) -> str:
    if dest.is_symlink():
        return "symlink"
    if not dest.exists():
        return "absent"
    if dest.is_dir():
        try:
            if dest.resolve() == active_tool_dir.resolve():
                return "self"
        except OSError:
            pass
        return "furdf_copy" if (dest / "Furdf.manifest").is_file() else "foreign_dir"
    return "foreign_file"


def install_fusion(
    target_dir: Path | str | None = None,
    *,
    copy: bool = False,
    uninstall: bool = False,
    dry_run: bool = False,
) -> dict:
    """安装或卸载 Autodesk Fusion Scripts 目录下的 Furdf 插件。"""
    tdir = resolve_tool_dir()
    mode = tool_mode(tdir)
    scripts_dir = Path(target_dir).expanduser().resolve() if target_dir is not None else default_fusion_scripts_dir()
    dest = scripts_dir / "Furdf"
    state = _inspect_dest(dest, tdir)

    if uninstall:
        if state == "absent":
            return {"ok": True, "action": "uninstall", "removed": False, "dry_run": dry_run, "path": str(dest), "message": f"未安装，无需卸载：{dest}"}
        if state in ("foreign_dir", "foreign_file"):
            return {"ok": False, "action": "uninstall", "removed": False, "dry_run": dry_run, "path": str(dest),
                    "error": f"拒绝删除 {dest}：该路径不是 Furdf 插件目录（不是符号链接且缺少 Furdf.manifest）"}
        if state == "self":
            return {"ok": False, "action": "uninstall", "removed": False, "dry_run": dry_run, "path": str(dest),
                    "error": f"拒绝删除 {dest}：该目录就是当前正在运行的 Furdf 源码目录"}
        if dry_run:
            return {"ok": True, "action": "uninstall", "removed": False, "would_remove": True, "kind": state, "dry_run": True, "path": str(dest),
                    "message": f"[演练] 将卸载 Furdf 插件：{dest}"}
        _unlink_symlink(dest) if state == "symlink" else shutil.rmtree(dest)
        return {"ok": True, "action": "uninstall", "removed": True, "kind": state, "dry_run": False, "path": str(dest), "message": f"已卸载 Furdf 插件：{dest}"}

    if state in ("foreign_dir", "foreign_file"):
        return {"ok": False, "action": "install", "installed": False, "dry_run": dry_run, "path": str(dest),
                "error": f"拒绝覆盖 {dest}：目标已存在且不是 Furdf 插件目录（缺少 Furdf.manifest）"}
    if state == "self":
        return {"ok": True, "action": "install", "installed": True, "method": "inplace", "dry_run": dry_run, "path": str(dest),
                "source": str(tdir), "mode": mode, "message": f"目标路径已是当前 Furdf 目录本身：{dest}"}

    planned_method = "symlink" if (mode == "source" and not copy) else "copy"
    replaced = state in ("symlink", "furdf_copy")
    if dry_run:
        method_cn = "符号链接" if planned_method == "symlink" else "独立副本"
        return {"ok": True, "action": "install", "installed": False, "would_install": True, "replaced": replaced, "method": planned_method,
                "dry_run": True, "path": str(dest), "source": str(tdir), "mode": mode, "message": f"[演练] 将安装 Furdf 插件到 {dest}（方式：{method_cn}）"}

    scripts_dir.mkdir(parents=True, exist_ok=True)
    if state == "symlink":
        _unlink_symlink(dest)
    elif state == "furdf_copy":
        shutil.rmtree(dest)

    fallback = False
    if planned_method == "symlink":
        try:
            os.symlink(str(tdir), str(dest), target_is_directory=True)
            actual_method = "symlink"
        except (OSError, NotImplementedError):
            _materialize_selfcontained(tdir, _package_dir(), dest)
            actual_method, fallback = "copy", True
    else:
        _materialize_selfcontained(tdir, _package_dir(), dest)
        actual_method = "copy"

    method_cn = "符号链接" if actual_method == "symlink" else ("独立副本（符号链接受限，已自动回退为复制）" if fallback else "独立副本")
    return {"ok": True, "action": "install", "installed": True, "replaced": replaced, "method": actual_method,
            "fallback_from_symlink": fallback, "dry_run": False, "path": str(dest), "source": str(tdir), "mode": mode,
            "message": f"已安装 Furdf 插件到 {dest}（方式：{method_cn}）"}

"""可选的「真的用 MuJoCo 加载一遍」检查。构建本身不依赖 mujoco：这里只用标准库，检查脚本以字符串放在 PROBE_SRC 里，
写到 cache/build/mujoco_probe.py，再用「装了 mujoco 的 Python」起子进程跑；找不到这样的 Python 就跳过（I901）。

子进程的约定（只此一处）：
    <python> mujoco_probe.py <参数 json> <结果 json>      cwd = 输出文件夹（scene 写相对名 "scene.xml"：Windows 上非 ASCII 的绝对路径 MuJoCo 可能打不开）
参数 json：{"scene", "qpos": {关节: 值}, "ctrl": {关节: 值}, "boxes": {link: [xmin ymin zmin xmax ymax zmax]}, "seconds",
            "free_base", "root", "floor_z"}（长度米、角度弧度；qpos 和 ctrl 都是 CAD 姿态）。
结果 json：{"status": "ok"|"unstable"|"compile_error", "mujoco_version", "messages", "box_diffs_mm", "principal_inertia", "mass_kg", "sim", "sim_load"}
（sim：从 CAD 姿态起跑；sim_load：从加载状态——关节全 0、ctrl = 0，也就是 viewer 打开时的样子——起跑）。
退出码非 0、超时、或没写出结果 → crashed。
"""
from __future__ import annotations

import json
import ntpath
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace

from . import mjcf
from .diag import Diagnostics
from .model import RobotModel
from .urdf import MM, _is_rot

SECONDS = 2.0
TIMEOUT_S = 120.0
BOX_TOL_MM = 0.01
STDERR_LINES = 20
POLL_S = 1.0        # 轮询子进程的间隔
TICK_S = 2.0        # 轮询时至少隔这么久调一次 tick（构建锁和心跳靠它保持新鲜）
FIND_TIMEOUT_S = 60.0
PROBE_NAME = "mujoco_probe.py"
FILE_NAME = "mujoco_check.json"
I901_MESSAGE = "没找到 mujoco，`pip install mujoco` 后重新构建就会补做这项检查"

PROBE_SRC = '''"""由 Furdf 写出，用来真的加载 scene.xml 的检查脚本。用法：python mujoco_probe.py <参数 json> <结果 json>"""
import json
import math
import sys

import mujoco
import numpy as np

MAX_LINEAR = 10.0       # m/s
MAX_ANGULAR = 100.0     # rad/s
FALL_BELOW = 0.05       # 自由底座的根 body 低于地面多少米算掉下去


def fin(x):
    x = float(x)
    return x if math.isfinite(x) else None


def name_id(m, kind, name):
    return mujoco.mj_name2id(m, kind, name)


def set_pose(m, d, qpos):
    for name, v in qpos.items():
        j = name_id(m, mujoco.mjtObj.mjOBJ_JOINT, name)
        if j >= 0:
            d.qpos[m.jnt_qposadr[j]] = v


def simulate(m, d, args, prefix):
    """从 d 现在的状态起跑 args["seconds"] 秒。返回（问题清单，sim 字典）；问题前面加 prefix。"""
    obj = mujoco.mjtObj
    root = name_id(m, obj.mjOBJ_BODY, args["root"])
    start_z = float(d.xpos[root][2])
    bad = []
    for _ in range(int(round(args["seconds"] / m.opt.timestep))):
        mujoco.mj_step(m, d)
        if not (np.isfinite(d.qpos).all() and np.isfinite(d.qvel).all()):
            bad.append("出现 NaN")
            break
    warned = [(mujoco.mjtWarning(i).name, int(d.warning[i].number)) for i in range(len(d.warning)) if d.warning[i].number > 0]
    for nm, n in warned:
        bad.append(f"MuJoCo 报了警告 {nm}（{n} 次）")
    vel = np.zeros(6)
    max_lin = max_ang = 0.0
    for b in range(1, m.nbody):
        mujoco.mj_objectVelocity(m, d, obj.mjOBJ_BODY, b, vel, 0)
        ang, lin = float(np.linalg.norm(vel[:3])), float(np.linalg.norm(vel[3:]))
        name = mujoco.mj_id2name(m, obj.mjOBJ_BODY, b) or str(b)
        if lin > MAX_LINEAR or ang > MAX_ANGULAR:
            bad.append(f"{name} 末尾速度太大：线速度 {lin:.3g} m/s、角速度 {ang:.3g} rad/s")
        max_lin, max_ang = max(max_lin, lin), max(max_ang, ang)
    z = float(d.xpos[root][2])
    if args["free_base"] and z < args["floor_z"] - FALL_BELOW:
        bad.append(f"自由底座穿过了地面：根 body {args['root']} 比地面低 {args['floor_z'] - z:.3g} m")
    mujoco.mj_objectVelocity(m, d, obj.mjOBJ_BODY, root, vel, 0)
    sim = {"seconds": args["seconds"], "max_linear_mps": fin(max_lin) if math.isfinite(max_lin) else None,
           "max_angular_rps": fin(max_ang) if math.isfinite(max_ang) else None, "root_start_z_m": fin(start_z),
           "root_z_m": fin(z), "root_speed_mps": fin(np.linalg.norm(vel[3:]))}
    return [prefix + x for x in bad], sim


def main(args_path, out_path):
    with open(args_path, encoding="utf-8") as fh:
        args = json.load(fh)
    res = {"status": "ok", "mujoco_version": mujoco.__version__, "messages": [], "box_diffs_mm": {},
           "principal_inertia": {}, "mass_kg": {}, "sim": {}, "sim_load": {}}

    def finish():
        with open(out_path, "w", encoding="utf-8") as fh:
            json.dump(res, fh, ensure_ascii=False, indent=1)

    try:
        m = mujoco.MjModel.from_xml_path(args["scene"])
    except Exception as e:
        res["status"] = "compile_error"
        res["messages"] = [str(e).strip()]
        finish()
        return
    obj = mujoco.mjtObj
    d = mujoco.MjData(m)
    set_pose(m, d, args["qpos"])
    mujoco.mj_forward(m, d)
    for b in range(1, m.nbody):
        nm = mujoco.mj_id2name(m, obj.mjOBJ_BODY, b)
        if nm:
            res["principal_inertia"][nm] = sorted(float(v) for v in m.body_inertia[b])
            res["mass_kg"][nm] = float(m.body_mass[b])
    pts = {}
    for g in range(m.ngeom):
        if m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or m.geom_group[g] == 3:
            continue
        nm = mujoco.mj_id2name(m, obj.mjOBJ_BODY, int(m.geom_bodyid[g]))
        mesh = int(m.geom_dataid[g])
        adr, n = int(m.mesh_vertadr[mesh]), int(m.mesh_vertnum[mesh])
        v = np.asarray(m.mesh_vert[adr:adr + n], dtype=float)
        pts.setdefault(nm, []).append(v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
    for link, want in args["boxes"].items():
        if link not in pts:
            res["box_diffs_mm"][link] = None
            continue
        p = np.vstack(pts[link])
        got = np.concatenate([p.min(axis=0), p.max(axis=0)])
        res["box_diffs_mm"][link] = float(np.max(np.abs(got - np.asarray(want))) * 1000.0)
    mujoco.mj_resetData(m, d)
    set_pose(m, d, args["qpos"])
    for jname, v in args["ctrl"].items():
        j = name_id(m, obj.mjOBJ_JOINT, jname)
        for a in range(m.nu):
            if m.actuator_trntype[a] == mujoco.mjtTrn.mjTRN_JOINT and int(m.actuator_trnid[a][0]) == j:
                d.ctrl[a] = v
    mujoco.mj_forward(m, d)
    bad, res["sim"] = simulate(m, d, args, "")
    mujoco.mj_resetData(m, d)                       # 加载状态：qpos = qpos0、ctrl = 0，和 python -m mujoco.viewer 打开时一样
    mujoco.mj_forward(m, d)
    bad2, res["sim_load"] = simulate(m, d, args, "从加载状态（关节全 0）起跑：")
    bad += bad2
    if args.get("default_pose") and m.nkey > 0:
        mujoco.mj_resetDataKeyframe(m, d, 0)
        mujoco.mj_forward(m, d)
        bad3, res["sim_default_pose"] = simulate(m, d, args, f"从默认姿态 {args['default_pose']}（keyframe 0）起跑：")
        bad += bad3
    if bad:
        res["status"] = "unstable"
        res["messages"] = bad
    finish()


main(sys.argv[1], sys.argv[2])
'''


def _creationflags(platform: str | None) -> dict:
    """Windows 上不弹黑窗口（构建跑在没有控制台的进程里时，每个子进程都会闪一个）。"""
    return {"creationflags": getattr(subprocess, "CREATE_NO_WINDOW", 0x08000000)} if (platform or sys.platform) == "win32" else {}


def _run_polled(cmd, *, cwd=None, timeout: float = TIMEOUT_S, tick=None, platform: str | None = None, popen=subprocess.Popen,
                env: dict | None = None, clock=time.monotonic, poll_s: float = POLL_S, tick_s: float = TICK_S) -> SimpleNamespace:
    """起子进程并每秒轮询一次，至少每 tick_s 秒调一次 tick（构建靠它刷新锁和心跳）；超时就杀掉并抛 TimeoutExpired（带上已有的 stderr）。
    返回 returncode / stdout / stderr。子进程的输出一律要 UTF-8：中文 Windows 上默认是 GBK，报错里的中文按 UTF-8 读就成了乱码。"""
    env = {**(os.environ if env is None else env), "PYTHONIOENCODING": "utf-8:backslashreplace"}
    p = popen(cmd, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, encoding="utf-8", errors="replace", env=env, **_creationflags(platform))
    start = last = clock()
    while True:
        left = timeout - (clock() - start)
        try:
            out, err = p.communicate(timeout=max(0.0, min(poll_s, left)))
            return SimpleNamespace(returncode=p.returncode, stdout=out, stderr=err)
        except subprocess.TimeoutExpired:
            now = clock()
            if tick is not None and now - last >= tick_s:
                tick()
                last = now
            if now - start >= timeout:
                p.kill()
                out, err = p.communicate()
                raise subprocess.TimeoutExpired(cmd, timeout, output=out, stderr=err) from None


STUBS = ("/usr/bin/python3", "/usr/bin/python")                      # macOS 的桩：没装命令行工具时一运行就弹安装窗口
BREW = ("/opt/homebrew/bin/python3", "/usr/local/bin/python3")


def _xcode_ok() -> bool:
    try:
        return subprocess.run(["xcode-select", "-p"], capture_output=True, timeout=10).returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def _registered_pythons(exists=os.path.exists) -> list[str]:
    """Windows：登记在注册表里的 Python（PEP 514 的 PythonCore，python.org 的安装包都会登记），新版本在前。
    安装包默认不加进 PATH，用户平时用 `py` 启动它，只能这样找到。只读注册表，不运行 `py`。
    32 位、无 GIL 之类带后缀的版本排最后：coacd 没有给它们的安装包。"""
    try:
        import winreg
    except ImportError:                                               # 不是 Windows
        return []
    found: list[tuple[tuple, str]] = []
    for hive in (winreg.HKEY_CURRENT_USER, winreg.HKEY_LOCAL_MACHINE):
        try:
            with winreg.OpenKey(hive, r"Software\Python\PythonCore") as core:
                tags: list[str] = []
                try:
                    while True:
                        tags.append(winreg.EnumKey(core, len(tags)))
                except OSError:                                       # 列完了
                    pass
                for tag in tags:
                    exe = _registered_exe(winreg, core, tag)
                    m = re.match(r"(\d+)\.(\d+)", tag)
                    if m and exe and exists(exe):
                        found.append(((m.end() != len(tag), -int(m[1]), -int(m[2])), exe))
        except OSError:                                               # 这个根下没有登记
            continue
    return [exe for _, exe in sorted(found, key=lambda x: x[0])]      # 稳定排序：同一版本时当前用户的在前


def _registered_exe(winreg, core, tag: str) -> str | None:
    try:
        with winreg.OpenKey(core, tag + r"\InstallPath") as key:
            try:
                return str(winreg.QueryValueEx(key, "ExecutablePath")[0])
            except OSError:
                return ntpath.join(str(winreg.QueryValueEx(key, "")[0]), "python.exe")
    except OSError:
        return None


def _store_alias(exe: str) -> bool:
    """在微软商店的 WindowsApps 文件夹里：没从商店装 Python 时，这里的 python.exe / python3.exe 是占位程序，带参数运行只打印一句「没找到 Python」。"""
    return "\\microsoft\\windowsapps\\" in ntpath.normcase(exe)


def _identity(exe: str) -> tuple[str, str]:
    """两个路径是不是同一个 Python：真实路径，加上它所在的 venv（不在 venv 里就是空）。
    venv 里的 python 是指向母体的符号链接，文件相同但装的包不同，不能当成重复的丢掉。"""
    root = os.path.dirname(os.path.dirname(os.path.abspath(exe)))
    return os.path.realpath(exe), os.path.realpath(root) if os.path.isfile(os.path.join(root, "pyvenv.cfg")) else ""


def candidates(which=shutil.which, platform: str | None = None, xcode=_xcode_ok, exists=os.path.exists, registered=_registered_pythons) -> list[str]:
    """要试的 Python，按顺序：sys.executable（构建跑在 Blender 里时，这就是 Blender 自带的 Python）、PATH 上的 python3 和 python；
    macOS 再加 Homebrew 的两个位置（有就加），Windows 再加注册表里登记的。同一个 Python 只试一次（见 _identity）。macOS 上 /usr/bin 里的桩只在装了命令行工具时才试。"""
    platform = platform or sys.platform
    raw = [sys.executable, which("python3"), which("python")]
    if platform == "darwin":
        raw += [p for p in BREW if exists(p)]
    if platform == "win32":
        raw += registered()
    seen: set[tuple[str, str]] = set()
    out: list[str] = []
    clt: bool | None = None
    for exe in raw:
        if not exe or _identity(exe) in seen:
            continue
        if platform == "darwin" and exe in STUBS:
            clt = xcode() if clt is None else clt
            if not clt:
                continue
        seen.add(_identity(exe))
        out.append(exe)
    return out


_UV_PY_VERSIONS = ("3.11", "3.12", "3.13", "3.14", "3.10")


def find_python(which=shutil.which, run=None, platform: str | None = None, xcode=_xcode_ok, exists=os.path.exists, tick=None,
                tried: list[str] | None = None, module: str = "mujoco", registered=_registered_pythons,
                env: dict | None = None) -> list[str] | None:
    """依次试 FURDF_<MODULE>_PYTHON、candidates() 里的 Python、以及本机离线 uv 缓存环境，能 `import <module>`（默认 mujoco，凸分解找 coacd）的第一个返回。
    试过的 Python 追加进 tried（找到了就到它为止；失败的 uv 命令不进 tried）。
    微软商店的占位程序不进 tried：它不是 Python，安装提示不能点名它。真的 Python 没装这个包时退出码是 1，占位程序是别的数或者起不来。
    不加 -I / -s：用户 `pip install --user mujoco` 装的也要找得到。"""
    if run is None:
        run = _run_polled
    platform = platform or sys.platform
    raw_cfg = ((os.environ if env is None else env).get(f"FURDF_{module.upper()}_PYTHON") or "").strip()
    cfg = os.path.expanduser(raw_cfg) if raw_cfg else ""
    if cfg:
        if tried is not None:
            tried.append(cfg)
        try:
            code = run([cfg, "-c", f"import {module}"], timeout=FIND_TIMEOUT_S, tick=tick, platform=platform).returncode
        except (OSError, subprocess.SubprocessError):
            code = None
        if code == 0:
            return [cfg]
    for exe in candidates(which, platform, xcode, exists, registered):
        if cfg and exe == cfg:
            continue
        if tried is not None:
            tried.append(exe)
        try:
            code = run([exe, "-c", f"import {module}"], timeout=FIND_TIMEOUT_S, tick=tick, platform=platform).returncode
        except (OSError, subprocess.SubprocessError):
            code = None
        if code == 0:
            return [exe]
        if tried is not None and platform == "win32" and code != 1 and _store_alias(exe):
            tried.pop()
    uv_bin = which("uv")
    if uv_bin:
        for py_ver in _UV_PY_VERSIONS:
            cmd = [uv_bin, "run", "--offline", "--no-project", "--python", py_ver, "--with", module, "python"]
            try:
                code = run([*cmd, "-c", f"import {module}"], timeout=FIND_TIMEOUT_S, tick=tick, platform=platform).returncode
            except (OSError, subprocess.SubprocessError):
                code = None
            if code == 0:
                return cmd
    return None


def _homes() -> list[str]:
    """要找的家目录写法：原样的和解开软链接的（工作文件夹的路径是 resolve 过的），不重复，长的在前。"""
    try:
        home = Path.home()
    except RuntimeError:
        return []
    out = [str(home)]
    try:
        out.append(str(home.resolve()))
    except (OSError, RuntimeError):
        pass
    return sorted(dict.fromkeys(out), key=len, reverse=True)


def tilde(text: str, *, platform: str | None = None, home: str | None = None) -> str:
    """显示用：开头是家目录的换成 ~（不让用户名进报告）。Windows 上不分大小写，/ 和 \\ 都认。"""
    win = (platform or sys.platform) == "win32"
    for h in _homes() if home is None else [home]:
        a, b = (ntpath.normcase(text), ntpath.normcase(h)) if win else (text, h)
        if b and a.startswith(b) and (len(a) == len(b) or a[len(b)] in "/\\" or a[len(b)] == os.sep):
            return "~" + text[len(h):]
    return text


def hide_home(text: str, *, platform: str | None = None, home: str | None = None) -> str:
    """显示用：文字里任何位置的家目录都换成 ~（子进程的报错、异常文字里带着路径）。只在路径边界上换：ann 不动 anna；
    Windows 上不分大小写，/ 和 \\ 都认。命令行里要用户照抄的路径不走这里（install_hint 自己处理）。"""
    if home is None:
        for h in _homes():
            text = hide_home(text, platform=platform, home=h)
        return text
    win = (platform or sys.platform) == "win32"
    if win:
        parts = [x for x in re.split(r"[\\/]+", home) if x]
        body, flags = r"[\\/]+".join(re.escape(x) for x in parts), re.IGNORECASE
        body = (r"[\\/]+" if home[:1] in "/\\" else "") + body
    else:
        body, flags = re.escape(home.rstrip("/") or home), 0
    if not body.strip("\\/"):
        return text
    return re.sub(r"(?<![A-Za-z0-9_.\-])" + body + r"(?![A-Za-z0-9_\-]|\.[A-Za-z0-9_])", "~", text, flags=flags)


def install_hint(tried, *, platform: str | None = None, home: str | None = None, module: str = "mujoco", prefer: str | None = None) -> str:
    """I901 / E904 的提示：试过哪些 Python、一条照抄就能用的安装命令。点名哪个：先是 prefer（已经装了 coacd 的那个，这次也试过才算），
    再是第一个试过的 python3 / python，都没有就用 sys.executable。macOS 自带的 /usr/bin/python3 排最后：从 Fusion 启动时 PATH 里只有它，但那不是用户平时用的，版本也旧。
    路径始终加双引号；在家目录下的写成 $HOME（Windows 是 %USERPROFILE%，要在命令提示符里运行），这样用户名不进报告、命令也照样能跑。
    不加 --user：pip 在装不进系统目录时自己会退到用户目录，而 Homebrew 之类 PEP 668 的 Python 和 venv 都会拒绝 --user。"""
    tried = [x for x in tried or () if isinstance(x, str)]
    win = (platform or sys.platform) == "win32"
    base = ntpath.basename if win else os.path.basename
    named = [p for p in tried if p != sys.executable and base(p).lower().startswith("python")]
    if (platform or sys.platform) == "darwin":
        named.sort(key=lambda p: p in STUBS)      # 稳定排序：其余的顺序不变
    py = prefer if prefer in tried else next(iter(named), sys.executable)
    shown = tilde(py, platform=platform, home=home)
    under_home = shown != py
    path = shown[1:] if under_home else py
    if not win:
        path = "".join("\\" + c if c in '\\"$`' else c for c in path)
    cmd = '"' + (("%USERPROFILE%" if win else "$HOME") if under_home else "") + path + '"'
    head = "试过的 Python：" + "、".join(tilde(x, platform=platform, home=home) for x in tried) + "。" if tried else ""
    where = "在命令提示符（cmd，不是 PowerShell）里运行" if win else "在终端里运行"
    return (f"{head}装在你平时用的那个 Python 上：{where} {cmd} -m pip install {module}，然后重新构建；"
            "要是提示 externally-managed-environment（Homebrew 之类系统管着的 Python 会这样），"
            "在命令末尾加上 --break-system-packages 再运行一次，或者换一个自己装的 Python")


def _tail(text: str | bytes | None) -> list[str]:
    if isinstance(text, bytes):
        text = text.decode("utf-8", errors="replace")
    lines = [ln.rstrip() for ln in (text or "").splitlines()]
    return [ln for ln in lines if ln.strip()][-STDERR_LINES:]


def _cad_values(model: RobotModel) -> dict[str, float]:
    """每个会动的关节在 CAD 姿态下的值，换成 MuJoCo 的单位（滑动毫米换米，和 urdf._joint 一样；角度不变）。"""
    return {j.name: j.zero_offset * (1.0 if _is_rot(j) else MM) for j in model.joints if j.type != "fixed"}


def mujoco_diagnostics(data: dict) -> Diagnostics:
    """mujoco_check.json -> 诊断。run_check 和报告共用这一处措辞，报告在步骤被跳过时也靠它重新算。"""
    d = Diagnostics()
    if not isinstance(data, dict):
        return d
    status = data.get("status")
    msgs = [str(x) for x in data.get("messages") or [] if isinstance(x, str)]
    diffs = data.get("box_diffs_mm")
    for link, mm in (diffs.items() if isinstance(diffs, dict) else ()):
        if mm is None:
            d.error("E901", f"link[{link}]", f"MJCF 里 {link} 没有网格", "这是 Furdf 自己的问题：把 cache/build/mujoco_check.json 连同这条消息一起反馈")
        elif isinstance(mm, (int, float)) and not isinstance(mm, bool) and mm > BOX_TOL_MM:
            d.error("E901", f"link[{link}]", f"MJCF 里 {link} 的网格位置和 URDF 差 {mm:.3g} mm", "这是 Furdf 自己的问题：把 cache/build/mujoco_check.json 连同这条消息一起反馈")
    if status == "skipped":
        d.info("I901", "", I901_MESSAGE, install_hint(data.get("tried"), prefer=data.get("prefer")))
    elif status == "compile_error":
        d.error("E902", "", f"MuJoCo 编译 scene.xml 失败：{msgs[0] if msgs else '（没有报错原文）'}",
                "这是 Furdf 自己的问题：把这条消息和 cache/build/mujoco_check.json 一起反馈")
    elif status == "crashed":
        d.warn("W903", "", "MuJoCo 检查没有跑完：" + (msgs[0] if msgs else "崩溃") + ("\n" + "\n".join(msgs[1:]) if len(msgs) > 1 else ""),
               "构建的其他输出不受影响；确认 `mujoco` 装得完整，或把 cache/build/mujoco_check.json 反馈")
    elif status == "unstable":
        d.warn("W903", "", f"MuJoCo {SECONDS:g} 秒仿真不稳定：" + "；".join(msgs),
               "检查关节下面的质量和惯量是否合理、执行器 kp / kv 是否过大，以及网格碰撞体有没有互相穿插；两个零件本来就嵌在一起的，见使用说明的「两个零件一加载就互相顶」一节")
    return d


def _result(status: str, py: list[str] | None, version=None, messages=(), **extra) -> dict:
    data = {"format": "furdf.mujoco_check", "version": 1, "status": status, "python": py, "mujoco_version": version,
            "messages": list(messages), "box_diffs_mm": {}, "principal_inertia": {}}
    data.update(extra)
    return data


def run_check(model: RobotModel, output_dir: Path, build_dir: Path, diags: Diagnostics, *, find=find_python, run=_run_polled,
              timeout_s: float = TIMEOUT_S, tick=None, platform: str | None = None, prefer: str | None = None) -> dict:
    """真的加载 output_dir/scene.xml，从 CAD 姿态和从加载状态各跑 2 秒。写 build_dir/mujoco_check.json，诊断加进 diags，返回 json 的内容。
    子进程的 cwd 是输出文件夹、scene 用相对名（Windows 上非 ASCII 的绝对路径 MuJoCo 可能打不开）；tick 每隔几秒调一次，让构建锁和心跳保持新鲜。
    prefer：凸分解用的那个 Python，没找到 mujoco 时安装命令优先点名它。"""
    output_dir, build_dir = Path(output_dir), Path(build_dir)
    platform = platform or sys.platform
    tried: list[str] = []
    py = find(tried=tried, tick=tick)
    if py is None:
        data = _result("skipped", None, tried=tried, prefer=prefer)
    else:
        boxes = mjcf.link_boxes(model, output_dir)
        free = mjcf.base_kind(model)[0] in ("free", "planar")
        qpos = _cad_values(model)
        ctrl = {r["joint"]: 0.0 if r["kind"] == "velocity" else qpos.get(r["joint"], 0.0)
                for r in mjcf.actuator_table(model, Diagnostics())}
        default_pose = next((p.name for p in model.plan.poses if p.default), None)
        args = {"scene": "scene.xml", "qpos": qpos, "ctrl": ctrl, "boxes": boxes, "seconds": SECONDS, "free_base": free,
                "root": model.root, "floor_z": mjcf.floor_height_m(model, boxes)[0]}
        if default_pose is not None:
            args["default_pose"] = default_pose
        build_dir.mkdir(parents=True, exist_ok=True)
        probe, args_path, out_path = build_dir / PROBE_NAME, build_dir / "mujoco_probe_args.json", build_dir / "mujoco_probe_result.json"
        probe.write_text(PROBE_SRC, encoding="utf-8")
        args_path.write_text(json.dumps(args, ensure_ascii=False, indent=1), encoding="utf-8")
        out_path.unlink(missing_ok=True)
        data = _crashed(py, [], tried)
        try:
            r = run([*py, str(probe), str(args_path), str(out_path)], cwd=output_dir, timeout=timeout_s, tick=tick, platform=platform)
        except subprocess.TimeoutExpired as e:
            data = _crashed(py, [f"超时（{timeout_s:g} 秒）", *_tail(e.stderr)], tried)
        except (OSError, subprocess.SubprocessError) as e:
            data = _crashed(py, [f"起不了子进程：{e}"], tried)
        else:
            tail = _tail(r.stderr)
            got = _read_result(out_path)
            if r.returncode != 0:
                data = _crashed(py, [f"检查脚本退出码 {r.returncode}", *tail], tried)
            elif got is None:
                data = _crashed(py, ["检查脚本正常退出，却没有写出结果", *tail], tried)
            else:
                extra_res = {"sim_default_pose": got["sim_default_pose"]} if got.get("sim_default_pose") else {}
                data = _result(got["status"], py, got.get("mujoco_version"), got.get("messages") or [], tried=tried,
                               box_diffs_mm=got.get("box_diffs_mm") or {}, principal_inertia=got.get("principal_inertia") or {},
                               mass_kg=got.get("mass_kg") or {}, sim=got.get("sim") or {}, sim_load=got.get("sim_load") or {},
                               **extra_res)
    mine = mujoco_diagnostics(data)
    data["diagnostics"] = mine.to_json()
    build_dir.mkdir(parents=True, exist_ok=True)
    (build_dir / FILE_NAME).write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    diags.extend(mine)
    return data


def _crashed(py: list[str], messages: list[str], tried: list[str]) -> dict:
    return _result("crashed", py, None, [hide_home(x) for x in messages], tried=tried)      # 报错原文里的家目录写成 ~，用户名不进报告


def _read_result(path: Path) -> dict | None:
    try:
        got = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    return got if isinstance(got, dict) and got.get("status") in ("ok", "unstable", "compile_error") else None

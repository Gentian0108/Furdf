"""环境自检：现场生成一个很小的机器人，从头到尾建一遍；每个「工具版本 + Blender 版本 + Python 版本」组合只做一次。纯标准库。

接口见计划 0 §9.18，selftest.json 的位置和键见 stamp_path / stamp_key。
"""
import json
import math
import os
import shutil
import sys
import tempfile
import time
from collections.abc import Callable
from datetime import datetime
from pathlib import Path

import furdf
from . import mass, meshfmt, pipeline, structure, urdf, vec
from .diag import Diagnostics

Progress = Callable[[str, int, int, str], None]

ROBOT = "selftest"
SEGMENTS = 256                       # 圆柱的段数：1020 个三角形，够减面做一次实在的计算
NUMBER_TOL_M = 1e-6
GROUND_TOL_MM = 1e-3
LOWEST_MM = -25.0
CHECKS = ("urdf_numbers", "ground", "decimate", "fk_check", "files")
IMAGES = ("overview", "front", "left", "top", "moved")
DAES = ("base_link", "arm_link", "slider_link")

_blender: str | None = None


# ---------------------------------------------------------------- 小模型

def _box(size: tuple[float, float, float]) -> list:
    h = [s / 2.0 for s in size]
    c = [(x, y, z) for x in (-h[0], h[0]) for y in (-h[1], h[1]) for z in (-h[2], h[2])]
    quads = [(0, 4, 5, 1), (2, 3, 7, 6), (0, 1, 3, 2), (4, 6, 7, 5), (0, 2, 6, 4), (1, 5, 7, 3)]
    out = []
    for a, b, d, e in quads:
        for tri in ((c[a], c[b], c[d]), (c[a], c[d], c[e])):
            n = vec.cross(vec.sub(tri[1], tri[0]), vec.sub(tri[2], tri[0]))
            ctr = tuple(sum(p[k] for p in tri) / 3 for k in range(3))
            out.append(tri if vec.dot(n, ctr) > 0 else (tri[0], tri[2], tri[1]))     # 绕向朝外（中心在原点）
    return out


def _cylinder(radius: float, height: float, n: int) -> list:
    ring = []
    for i in range(n):
        t = 2 * math.pi * i / n
        ring.append((radius * math.cos(t), radius * math.sin(t)))
    lo, hi = -height / 2, height / 2
    out = []
    for i in range(n):
        j = (i + 1) % n
        (x0, y0), (x1, y1) = ring[i], ring[j]
        out += [((x0, y0, lo), (x1, y1, lo), (x1, y1, hi)), ((x0, y0, lo), (x1, y1, hi), (x0, y0, hi))]
    for i in range(1, n - 1):
        out.append(((*ring[0], hi), (*ring[i], hi), (*ring[i + 1], hi)))
        out.append(((*ring[0], lo), (*ring[i + 1], lo), (*ring[i], lo)))
    return out


DENSITY_G_CM3 = 7.85
MATERIAL = "钢"


def _phys(size: tuple[float, float, float], radius: float | None) -> dict:
    """组件局部坐标、中心在原点的钢实体的物理属性：方块用 box_inertia，沿 z 的圆柱绕轴 m r²/2、垂直轴 m(3r²+h²)/12。"""
    if radius is None:
        volume = size[0] * size[1] * size[2]
        inertia = mass.box_inertia(volume * DENSITY_G_CM3 * 1e-6, size)
    else:
        volume = math.pi * radius * radius * size[2]
        m = volume * DENSITY_G_CM3 * 1e-6
        perp = m * (3 * radius * radius + size[2] * size[2]) / 12.0
        inertia = (perp, perp, m * radius * radius / 2.0, 0.0, 0.0, 0.0)
    m = volume * DENSITY_G_CM3 * 1e-6
    return {"solid": True, "material": MATERIAL, "density_g_cm3": DENSITY_G_CM3, "volume_mm3": volume, "mass_kg": m,
            "com": [0.0, 0.0, 0.0], "inertia": list(mass.parallel(inertia, m, (0.0, 0.0, 0.0)))}


def _body(size: tuple[float, float, float], cylinder: dict | None = None, radius: float | None = None) -> dict:
    h = [s / 2.0 for s in size]
    return {"index": 0, "name": "实体1", "visible": True, "bbox": [[-v for v in h], list(h)], "cylinders": [cylinder] if cylinder else [],
            "planes": [], "truncated": False, "phys": _phys(size, radius)}


def _mat4(xyz: tuple[float, float, float]) -> list[float]:
    return [1.0, 0.0, 0.0, xyz[0], 0.0, 1.0, 0.0, xyz[1], 0.0, 0.0, 1.0, xyz[2], 0.0, 0.0, 0.0, 1.0]


# 名字、尺寸 (mm)、圆柱半径（None 不是圆柱）、实例平移 (mm)
_PARTS = (
    ("base", (200.0, 120.0, 40.0), None, (0.0, 0.0, -5.0)),
    ("post", (30.0, 30.0, 60.0), 15.0, (0.0, 0.0, 45.0)),
    ("arm", (150.0, 30.0, 20.0), None, (75.0, 0.0, 85.0)),
    ("slider", (30.0, 30.0, 30.0), None, (120.0, 0.0, 110.0)),
)

_CONFIG = f'''[robot]
name = "{ROBOT}"
front = "+X"
up = "+Z"
[base]
link = "base_link"
footprint = true
ground = "lowest_point"
[[link]]
name = "base_link"
parts = ["base", "post"]
[[link]]
name = "arm_link"
parts = ["arm"]
[[link]]
name = "slider_link"
parts = ["slider"]
[[joint]]
name = "arm_joint"
type = "revolute"
parent = "base_link"
child = "arm_link"
axis = {{ feature = "largest_cylinder", part = "post", direction = "up" }}
limit = {{ lower_deg = -90, upper_deg = 90, effort = 10, velocity_deg_s = 90 }}
[[joint]]
name = "slide_joint"
type = "prismatic"
parent = "arm_link"
child = "slider_link"
axis = "+X"
limit = {{ lower_mm = 0, upper_mm = 50, effort = 10, velocity_mm_s = 50 }}
[mujoco]
enabled = false
'''


def make_tiny_work(work_dir: Path) -> Path:
    """在 work_dir 里现场生成结构清单、网格缓存和配置；返回配置路径。"""
    work_dir = Path(work_dir)
    meshes = work_dir / "cache" / "meshes"
    meshes.mkdir(parents=True, exist_ok=True)
    components: dict = {"c0": {"key": "k-c0", "revision": "r1", "name": ROBOT, "bodies": []}}
    instances: list = [{"id": 0, "parent": None, "component": "c0", "name": "", "path": [], "transform": _mat4((0.0, 0.0, 0.0)),
                        "mirrored": False, "visible": True, "effective_visible": True}]
    rows = []
    for n, (name, size, radius, at) in enumerate(_PARTS, 1):
        cid = f"c{n}"
        cyl = None
        if radius is not None:
            cyl = {"radius": radius, "origin": [0.0, 0.0, 0.0], "axis": [0.0, 0.0, 1.0], "t_min": -size[2] / 2, "t_max": size[2] / 2,
                   "area": 2 * math.pi * radius * size[2]}
        components[cid] = {"key": f"k-{cid}", "revision": "r1", "name": name, "bodies": [_body(size, cyl, radius)]}
        inst = f"{name}:1"
        instances.append({"id": n, "parent": 0, "component": cid, "name": inst, "path": [inst], "transform": _mat4(at),
                          "mirrored": False, "visible": True, "effective_visible": True})
        tris = _cylinder(radius, size[2], SEGMENTS) if radius is not None else _box(size)
        file = f"{n:05d}.stl"
        count = meshfmt.write_stl(meshes / file, tris)
        rows.append({"key": f"k-{cid}", "revision": "r1", "body": 0, "file": file, "tri": count, "unit_mm": 1.0, "mode": "custom",
                     "surface_deviation_mm": 0.02, "preset": None, "visible": True})
    data = {"format": "furdf.structure", "version": structure.VERSION, "tool_version": furdf.__version__,
            "document": {"name": ROBOT, "saved": True, "dirty": False, "data_id": f"urn:{ROBOT}", "version_number": 1, "fingerprint": "",
                         "default_material": MATERIAL, "physics": None},
            "components": components, "instances": instances}
    data["document"]["fingerprint"] = structure.fingerprint(data)
    structure.write_json(data, work_dir / "cache" / "structure.json")
    (meshes / "manifest.jsonl").write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows), encoding="utf-8")
    (meshes / "export.json").write_text(json.dumps({"format": "furdf.meshes", "version": 1, "complete": True,
                                                    "fingerprint": data["document"]["fingerprint"], "count": len(rows)}), encoding="utf-8")
    cfg = work_dir / f"{ROBOT}.toml"
    cfg.write_text(_CONFIG, encoding="utf-8")
    return cfg


# ---------------------------------------------------------------- 记录

def set_environment(blender: str | None) -> None:
    global _blender
    _blender = blender


def stamp_path() -> Path:
    home = os.environ.get("FURDF_HOME")
    return (Path(home).expanduser() if home else Path.home() / ".furdf") / "selftest.json"


def stamp_key() -> str:
    return "%s|%s|%d.%d" % (furdf.__version__, _blender or "none", *sys.version_info[:2])


def _read_runs() -> dict:
    try:
        data = json.loads(stamp_path().read_text(encoding="utf-8"))
        runs = data["runs"] if data["format"] == "furdf.selftest" and data["version"] == 1 else {}
        return runs if isinstance(runs, dict) else {}
    except (OSError, ValueError, KeyError, TypeError):
        return {}


def needed() -> bool:
    run = _read_runs().get(stamp_key())
    return not (isinstance(run, dict) and run.get("ok") is True)


def record(result: dict) -> None:
    if result.get("ok") is not True:
        return
    runs = _read_runs()
    runs[stamp_key()] = dict(result, at=datetime.now().isoformat(timespec="seconds"))
    path = stamp_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps({"format": "furdf.selftest", "version": 1, "runs": runs}, ensure_ascii=False, indent=1), encoding="utf-8")


# ---------------------------------------------------------------- 运行

def _load(path: Path) -> dict:
    return json.loads(path.read_text(encoding="utf-8"))


def _checks(work: Path) -> dict[str, bool]:
    """Blender 里多做的五项核对；读不到的文件算没通过。"""
    out = dict.fromkeys(CHECKS, False)
    try:
        doc = urdf.read_urdf(work / f"{ROBOT}.urdf")
        j = {x.name: x.xyz for x in doc.joints}
        want = {"arm_joint": (0.0, 0.0, 0.085), "slide_joint": (0.12, 0.0, 0.025), "base_footprint_joint": (0.0, 0.0, 0.025)}
        out["urdf_numbers"] = all(k in j and vec.length(vec.sub(j[k], v)) < NUMBER_TOL_M for k, v in want.items())
    except (OSError, ValueError, KeyError, AttributeError):
        pass
    try:
        stats = _load(work / "cache" / "build" / "mesh_stats.json")
        low = stats["ground_lowest_mm"]
        out["ground"] = low is not None and abs(low - LOWEST_MM) < GROUND_TOL_MM
        post = [p for p in stats["parts"] if p["tri_in"] == 4 * SEGMENTS - 4]
        out["decimate"] = len(post) == 1 and post[0]["tri_out"] < post[0]["tri_in"] and post[0]["dev_max_mm"] <= post[0]["tol_mm"]
    except (OSError, ValueError, KeyError, TypeError):
        pass
    try:
        out["fk_check"] = _load(work / "cache" / "build" / "fk_check.json")["ok"] is True
    except (OSError, ValueError, KeyError):
        pass
    wanted = [work / "meshes" / f"{n}.dae" for n in DAES] + [work / f"{ROBOT}_preview.blend", work / "report.md"]
    wanted += [work / "renders" / f"{n}.png" for n in IMAGES]
    out["files"] = all(p.is_file() and p.stat().st_size > 0 for p in wanted)
    return out


def run_selftest(tool_dir: Path, progress: Progress | None = None) -> dict:
    t0 = time.time()
    work = Path(tempfile.mkdtemp(prefix="furdf_selftest_"))
    errors: list[str] = []
    steps = dict.fromkeys(pipeline.STEP_ORDER, "skipped")
    checks: dict[str, bool] = {}
    started: list[str] = []
    try:
        pipeline.register_core_steps()
        cfg = make_tiny_work(work)
        blender = "mesh" in pipeline.registered()
        ctx = pipeline.make_context(cfg, Path(tool_dir), blender)

        def track(step: str, done: int, total: int, message: str) -> None:
            if not started or started[-1] != step:
                started.append(step)
            if progress is not None:
                progress(step, done, total, message)

        ctx.progress = track
        until = None if blender else "plan"
        ok = pipeline.run_pipeline(ctx, until=until, force=True)
        last = pipeline.STEP_ORDER.index(until) if until else len(pipeline.STEP_ORDER) - 1
        failed = None if ok else (ctx.failed_step or (started[-1] if started else "plan"))
        for k, name in enumerate(pipeline.STEP_ORDER):
            if k > last:
                break
            steps[name] = "ok" if failed is None or k < pipeline.STEP_ORDER.index(failed) else "skipped"
        if failed is not None:
            steps[failed] = "error"
        errors += [f"{i.code} {i.message}" for i in ctx.diags.items if i.level.value == "error"]
        if blender and ok:
            checks = _checks(work)
            errors += [f"核对没通过：{k}" for k, v in checks.items() if not v]
    except Exception as e:  # 自检自己出了意外也算没通过，带着原因返回
        errors.append(f"{type(e).__name__}：{e}")
    good = not errors and "error" not in steps.values() and all(checks.values())
    if good:
        shutil.rmtree(work, ignore_errors=True)
    return {"ok": good, "python": ".".join(str(n) for n in sys.version_info[:3]), "blender": _blender, "tool_version": furdf.__version__,
            "seconds": round(time.time() - t0, 2), "steps": steps, "checks": checks, "errors": errors, "work_dir": None if good else str(work)}


def ensure(tool_dir: Path, diags: Diagnostics, progress: Progress | None = None) -> bool:
    if not needed():
        return True
    result = run_selftest(tool_dir, progress)
    if result.get("ok"):
        record(result)
        return True
    left = f"；现场留在 {result['work_dir']}" if result.get("work_dir") else ""
    diags.error("E709", "", "环境自检没通过：" + "；".join(result.get("errors") or ["原因不明"]) + left,
                "把这条消息连同 Blender 和 Python 版本一起反馈；自检只写临时目录，不影响你的文件")
    return False

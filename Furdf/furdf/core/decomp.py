"""MuJoCo 碰撞体的凸分解。构建本身不依赖 coacd：这里只用标准库，分解脚本以字符串放在 PROBE_SRC 里，
写到 cache/build/coacd_probe.py，再用「装了 coacd 的 Python」对每个 link 起一次子进程；结果按内容哈希缓存在 cache/coacd/。

子进程的约定（只此一处，测试里的假探针也照这个）：
    <python> coacd_probe.py <参数 json> <结果 json>      cwd = build 文件夹
参数 json：{"obj": 输入 OBJ 的绝对路径, "threshold": float, "seed": int}（OBJ 单位米；探针自己读 OBJ，Windows 上非 ASCII 路径才稳）。
结果 json：{"coacd_version", "mesh_m3": float|null（网格不封闭时为 null）, "seconds", "pieces": [{"verts", "faces", "m3"}]}。
退出码非 0、超时、或没写出结果 → 这个 link 失败（E905）。
"""
from __future__ import annotations

import hashlib
import json
import math
import os
import subprocess
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from pathlib import Path

from . import mjcheck
from .diag import Diagnostics
from .meshfmt import dae_triangles, write_obj
from .model import RobotModel
from .vec import Vec

SEED = 1
WORKERS = 2
MAX_WORKERS = min(4, max(2, (os.cpu_count() or 4) // 2))
COLLISION_MAX_TRIS = 12_000
COLLISION_MIN_CELL_M = 0.0008
FAT_THRESHOLD = 2.0
SLIVER_M3 = 1e-9                 # 1 mm³：比这小的块是薄片，丢掉
MJX_DEFAULT_MAX_HULLS = 8
MJX_TOTAL_HULL_BUDGET = 64
MJX_MIN_THRESHOLD = 0.08
TIMEOUT_S = 600.0                # 每个 link 的子进程
OMP_THREADS: str | None = "4"    # 不是 None 时给子进程设 OMP_NUM_THREADS
CACHE_VERSION = 1                # 缓存格式或参数语义变了才升，不跟 furdf.__version__ 绑
MAX_CACHE_FILES = 64
FILE_NAME = "decompose.json"
PROBE_NAME = "coacd_probe.py"
CACHE_SUBDIR = "coacd"
CACHE_FORMAT = "furdf.coacd_cache"
TAIL_LINES = 5

PROBE_SRC = '''"""由 Furdf 写出，用 CoACD 把一个网格分成若干凸块。用法：python coacd_probe.py <参数 json> <结果 json>"""
import importlib.metadata
import inspect
import json
import sys
import time

import coacd
import numpy as np


def read_obj(path):
    verts, faces = [], []
    with open(path, encoding="utf-8") as fh:
        for line in fh:
            t = line.split()
            if t and t[0] == "v":
                verts.append([float(x) for x in t[1:4]])
            elif t and t[0] == "f":
                faces.append([int(x.split("/")[0]) - 1 for x in t[1:4]])
    return np.asarray(verts, dtype=np.float64).reshape(-1, 3), np.asarray(faces, dtype=np.int32).reshape(-1, 3)


def volume(v, f):
    a, b, c = v[f[:, 0]], v[f[:, 1]], v[f[:, 2]]
    return float(abs(np.einsum("ij,ij->i", a, np.cross(b, c)).sum()) / 6.0)


def is_closed(f):
    if len(f) == 0:
        return False
    e = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    e.sort(axis=1)
    _, counts = np.unique(e, axis=0, return_counts=True)
    return bool((counts == 2).all())


def main(args_path, out_path):
    with open(args_path, encoding="utf-8") as fh:
        args = json.load(fh)
    coacd.set_log_level("error")
    v, f = read_obj(args["obj"])
    t0 = time.monotonic()
    kw = {"threshold": args["threshold"], "seed": args["seed"]}
    cap = args.get("max_convex_hull")
    if cap is not None:
        try:
            params = inspect.signature(coacd.run_coacd).parameters
            accepts = "max_convex_hull" in params or any(p.kind == inspect.Parameter.VAR_KEYWORD for p in params.values())
        except (TypeError, ValueError):
            accepts = True
        if accepts:
            kw["max_convex_hull"] = int(cap)
    parts = coacd.run_coacd(coacd.Mesh(v, f), **kw)
    try:
        version = importlib.metadata.version("coacd")
    except importlib.metadata.PackageNotFoundError:      # 没有包元数据的 coacd（find_coacd 也当 "unknown" 收）
        version = "unknown"
    res = {"coacd_version": version, "mesh_m3": volume(v, f) if is_closed(f) else None,
           "seconds": time.monotonic() - t0, "pieces": []}
    for pv, pf in parts:
        pv, pf = np.asarray(pv, dtype=np.float64), np.asarray(pf, dtype=np.int64)
        res["pieces"].append({"verts": pv.tolist(), "faces": pf.tolist(), "m3": volume(pv, pf)})
    with open(out_path, "w", encoding="utf-8") as fh:
        json.dump(res, fh)


main(sys.argv[1], sys.argv[2])
'''

run_probe = mjcheck._run_polled        # pipeline 按名字取、测试 monkeypatch 它


def find_coacd(tried: list[str] | None = None, tick=None) -> tuple[list[str], str] | None:
    """(能 import coacd 的 Python 命令, coacd 版本)；找不到返回 None，取不到版本记 "unknown"。"""
    py = mjcheck.find_python(tick=tick, tried=tried, module="coacd")
    if py is None:
        return None
    version = "unknown"
    try:
        r = mjcheck._run_polled([*py, "-c", "import importlib.metadata as m; print(m.version('coacd'))"], timeout=mjcheck.FIND_TIMEOUT_S, tick=tick)
        if r.returncode == 0 and r.stdout.strip():
            version = r.stdout.strip().splitlines()[-1].strip()
    except (OSError, subprocess.SubprocessError):
        pass
    return py, version


def cache_key(obj_bytes: bytes, threshold: float, coacd_version: str, max_hulls: int | None = None) -> str:
    h = hashlib.sha256(obj_bytes)
    extra = f"\0max_hulls={int(max_hulls)}" if max_hulls is not None else ""
    h.update(f"\0{threshold!r}\0{SEED}\0{coacd_version}\0{CACHE_VERSION}{extra}".encode("utf-8"))
    return h.hexdigest()


def _canon_tri(a: int, b: int, c: int) -> tuple[tuple[int, int, int], int]:
    """有向三角形的循环规范键与正反向标记：正向 (a,b,c) 与反向 (a,c,b) 映射到同一无向键并携带 +1 / -1。"""
    if a < b and a < c:
        return ((a, b, c), 1) if b < c else ((a, c, b), -1)
    if b < c:
        return ((b, c, a), 1) if c < a else ((b, a, c), -1)
    return ((c, a, b), 1) if a < b else ((c, b, a), -1)


def coarsen_for_collision(
    verts: list[Vec],
    tris: list[tuple[int, int, int]],
    max_tris: int = COLLISION_MAX_TRIS,
    min_cell_m: float = COLLISION_MIN_CELL_M,
) -> tuple[list[Vec], list[tuple[int, int, int]]]:
    """高模碰撞体确定性均匀三维网格预粗化（纯标准库）。面数 <= max_tris 时原样返回，保证已有小网格 OBJ 与缓存键零变化。"""
    if max_tris <= 0 or len(tris) <= max_tris or not verts:
        return verts, tris

    u_map: dict[Vec, int] = {}
    u_xs: list[float] = []
    u_ys: list[float] = []
    u_zs: list[float] = []
    u0: list[int] = []
    u1: list[int] = []
    u2: list[int] = []
    for a, b, c in tris:
        pa, pb, pc = verts[a], verts[b], verts[c]
        ia = u_map.get(pa)
        if ia is None:
            ia = len(u_xs)
            u_map[pa] = ia
            u_xs.append(pa[0])
            u_ys.append(pa[1])
            u_zs.append(pa[2])
        ib = u_map.get(pb)
        if ib is None:
            ib = len(u_xs)
            u_map[pb] = ib
            u_xs.append(pb[0])
            u_ys.append(pb[1])
            u_zs.append(pb[2])
        ic = u_map.get(pc)
        if ic is None:
            ic = len(u_xs)
            u_map[pc] = ic
            u_xs.append(pc[0])
            u_ys.append(pc[1])
            u_zs.append(pc[2])
        if ia != ib and ib != ic and ia != ic:
            u0.append(ia)
            u1.append(ib)
            u2.append(ic)

    if len(u0) < 4:
        return verts, tris
    min_x, max_x = min(u_xs), max(u_xs)
    min_y, max_y = min(u_ys), max(u_ys)
    min_z, max_z = min(u_zs), max(u_zs)
    dx, dy, dz = max_x - min_x, max_y - min_y, max_z - min_z
    diag = math.sqrt(dx * dx + dy * dy + dz * dz)
    if diag <= 1e-12:
        return verts, tris

    eps_x, eps_y, eps_z = max(1e-12, dx * 1e-9), max(1e-12, dy * 1e-9), max(1e-12, dz * 1e-9)
    lo_x, hi_x = min_x + eps_x, max_x - eps_x
    lo_y, hi_y = min_y + eps_y, max_y - eps_y
    lo_z, hi_z = min_z + eps_z, max_z - eps_z

    step = max(min_cell_m, diag / 140.0)
    nu = len(u_xs)
    nt_u = len(u0)
    best: tuple[list[Vec], list[tuple[int, int, int]]] | None = None

    for _ in range(6):
        inv = 1.0 / step
        pack_int = int(max(dx, dy, dz) * inv) + 2 < (1 << 21)
        cell_map: dict[int | tuple[int, int, int], int] = {}
        u_to_cell = [0] * nu
        sx_acc: list[float] = []
        sy_acc: list[float] = []
        sz_acc: list[float] = []
        cnt_acc: list[int] = []
        pin_x: list[int] = []
        pin_y: list[int] = []
        pin_z: list[int] = []

        for i in range(nu):
            x, y, z = u_xs[i], u_ys[i], u_zs[i]
            ix, iy, iz = int((x - min_x) * inv), int((y - min_y) * inv), int((z - min_z) * inv)
            ckey: int | tuple[int, int, int] = ((ix << 42) | (iy << 21) | iz) if pack_int else (ix, iy, iz)
            cid = cell_map.get(ckey)
            px = (-1 if x <= lo_x else 0) | (1 if x >= hi_x else 0)  # -1=min, 1=max, 0=内部, -1|1=-1 -> 用位掩码 1=min, 2=max, 3=跨越两端
            bx = (1 if x <= lo_x else 0) | (2 if x >= hi_x else 0)
            by = (1 if y <= lo_y else 0) | (2 if y >= hi_y else 0)
            bz = (1 if z <= lo_z else 0) | (2 if z >= hi_z else 0)
            del px
            if cid is None:
                cid = len(sx_acc)
                cell_map[ckey] = cid
                sx_acc.append(x)
                sy_acc.append(y)
                sz_acc.append(z)
                cnt_acc.append(1)
                pin_x.append(bx)
                pin_y.append(by)
                pin_z.append(bz)
            else:
                sx_acc[cid] += x
                sy_acc[cid] += y
                sz_acc[cid] += z
                cnt_acc[cid] += 1
                pin_x[cid] |= bx
                pin_y[cid] |= by
                pin_z[cid] |= bz
            u_to_cell[i] = cid

        n_cells = len(sx_acc)
        c_verts: list[Vec] = []
        for cid in range(n_cells):
            inv_c = 1.0 / cnt_acc[cid]
            bx, by, bz = pin_x[cid], pin_y[cid], pin_z[cid]
            cx = min_x if bx == 1 else (max_x if bx == 2 else sx_acc[cid] * inv_c)
            cy = min_y if by == 1 else (max_y if by == 2 else sy_acc[cid] * inv_c)
            cz = min_z if bz == 1 else (max_z if bz == 2 else sz_acc[cid] * inv_c)
            c_verts.append((cx, cy, cz))

        # 统计有向重数并抵消折叠出的正反双面薄片 (a,b,c)+(a,c,b)=0，保持封闭二维流形的边界恒为零
        net_count: dict[tuple[int, int, int], int] = {}
        raw_mapped: list[tuple[int, int, int, tuple[int, int, int], int]] = []
        for t in range(nt_u):
            ca, cb, cc = u_to_cell[u0[t]], u_to_cell[u1[t]], u_to_cell[u2[t]]
            if ca == cb or cb == cc or ca == cc:
                continue
            ukey, sgn = _canon_tri(ca, cb, cc)
            net_count[ukey] = net_count.get(ukey, 0) + sgn
            raw_mapped.append((ca, cb, cc, ukey, sgn))

        emitted: set[tuple[int, int, int]] = set()
        remap = [-1] * n_cells
        out_verts: list[Vec] = []
        out_tris: list[tuple[int, int, int]] = []
        for ca, cb, cc, ukey, sgn in raw_mapped:
            net = net_count.get(ukey, 0)
            if net == 0 or (net > 0 and sgn < 0) or (net < 0 and sgn > 0) or ukey in emitted:
                continue
            pa, pb, pc = c_verts[ca], c_verts[cb], c_verts[cc]
            ux, uy, uz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]
            vx, vy, vz = pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]
            nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            if nx * nx + ny * ny + nz * nz <= 1e-24:
                continue
            emitted.add(ukey)
            na = remap[ca]
            if na < 0:
                na = len(out_verts)
                remap[ca] = na
                out_verts.append(pa)
            nb = remap[cb]
            if nb < 0:
                nb = len(out_verts)
                remap[cb] = nb
                out_verts.append(pb)
            nc = remap[cc]
            if nc < 0:
                nc = len(out_verts)
                remap[cc] = nc
                out_verts.append(pc)
            out_tris.append((na, nb, nc))

        if len(out_tris) < 4:
            return best if best is not None else (verts, tris)
        best = (out_verts, out_tris)
        if len(out_tris) <= max_tris or len(out_tris) < 1000:
            return best
        step *= 1.35

    return best if best is not None else (verts, tris)


def _num(x) -> bool:
    return isinstance(x, (int, float)) and not isinstance(x, bool)


def _valid(entry) -> bool:
    """缓存条目 / 探针结果的形状是否可用。"""
    if not isinstance(entry, dict) or not isinstance(entry.get("coacd_version"), str) or not _num(entry.get("seconds")):
        return False
    if entry.get("mesh_m3") is not None and not _num(entry["mesh_m3"]):
        return False
    pieces = entry.get("pieces")
    return isinstance(pieces, list) and all(
        isinstance(p, dict) and isinstance(p.get("verts"), list) and isinstance(p.get("faces"), list) and _num(p.get("m3")) for p in pieces)


def kept_pieces(entry: dict) -> list[dict]:
    """体积不小于 SLIVER_M3 的块，保持原顺序。"""
    return [p for p in entry["pieces"] if p["m3"] >= SLIVER_M3]


def _cache_file(cache_dir: Path, key: str) -> Path:
    return Path(cache_dir) / CACHE_SUBDIR / f"{key}.json"


def _read_cache(cache_dir: Path, key: str) -> dict | None:
    path = _cache_file(cache_dir, key)
    try:
        entry = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None
    if not (_valid(entry) and entry.get("format") == CACHE_FORMAT):
        return None
    try:
        os.utime(path, None)
    except OSError:
        pass
    return entry


def _write_cache(cache_dir: Path, key: str, entry: dict) -> None:
    path = _cache_file(cache_dir, key)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f"{key}.{os.getpid()}.{threading.get_ident()}.tmp")
    try:
        tmp.write_text(json.dumps({"format": CACHE_FORMAT, "version": 1, **entry}), encoding="utf-8")
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def load_pieces(cache_dir: Path, key: str) -> list[tuple[list[Vec], list[tuple[int, int, int]]]]:
    """kept_pieces 的几何（顶点米、三角形序号），给 mjcf 步骤写 STL。缓存条目读不了就抛 ValueError。"""
    entry = _read_cache(cache_dir, key)
    if entry is None:
        raise ValueError(f"凸分解缓存 {key[:12]} 读不了，重新构建一次会重算")
    try:
        return [([(float(v[0]), float(v[1]), float(v[2])) for v in p["verts"]], [(int(f[0]), int(f[1]), int(f[2])) for f in p["faces"]])
                for p in kept_pieces(entry)]
    except (IndexError, TypeError):
        raise ValueError(f"凸分解缓存 {key[:12]} 读不了，重新构建一次会重算") from None


HINT_MESH = "这个 link 的网格有问题：先在 Fusion 里检查它的零件，再在 Fusion 里重新运行 Furdf，选「是（导出并构建）」"
HINT_SLIVER = "这个 link 太小或太薄，分出的块都不到 1 mm³；不需要它碰撞的话，可以在配置里把它的零件并进别的 link"


def _fail(diags: Diagnostics, link: str, reason: str, threshold: float, hint: str | None = None) -> None:
    diags.error("E905", f"link[{link}]", f"CoACD 分解 {link} 失败：{mjcheck.hide_home(reason)}",      # 报错原文里带路径：家目录写成 ~
                hint or f"可以把 [mujoco] coacd_threshold 调大一些再试（现在是 {threshold:g}），或者把这条消息反馈")


@dataclass(frozen=True)
class _Job:
    index: int
    link: str
    key: str
    tris: int
    obj: Path
    args_path: Path
    out_path: Path


def _make_row(link: str, key: str, entry: dict, *, cached: bool, seconds: float, threshold: float | None = None) -> dict:
    kept = kept_pieces(entry)
    pieces_m3 = sum(p["m3"] for p in kept)
    mesh_m3 = entry.get("mesh_m3")
    row = {"link": link, "key": key, "pieces": len(kept), "dropped": len(entry["pieces"]) - len(kept), "mesh_m3": mesh_m3,
           "pieces_m3": pieces_m3, "ratio": pieces_m3 / mesh_m3 if mesh_m3 else None, "cached": cached, "seconds": seconds}
    if threshold is not None:
        row["threshold"] = threshold
    return row


def _prune_cache(cache_dir: Path, used: set[str]) -> None:
    """保留本次用到的条目和按 mtime 最新的未命中条目，总数不超过 max(MAX_CACHE_FILES, len(used))。"""
    cdir = cache_dir / CACHE_SUBDIR
    if not cdir.is_dir():
        return
    files = list(cdir.glob("*.json"))
    limit = max(MAX_CACHE_FILES, len(used))
    if len(files) <= limit:
        return
    others: list[tuple[int, Path]] = []
    for f in files:
        if f.name in used:
            continue
        try:
            others.append((f.stat().st_mtime_ns, f))
        except OSError:
            continue
    others.sort(key=lambda item: (item[0], item[1].name), reverse=True)
    for _, f in others[limit - len(used):]:
        f.unlink(missing_ok=True)


def _probe_link(py, run, probe: Path, args_path: Path, out_path: Path, build_dir: Path, tick, platform, omp_threads: str | None = None):
    """跑一次探针。返回 (结果 dict, None) 或 (None, 失败原因)。"""
    out_path.unlink(missing_ok=True)
    eff_omp = OMP_THREADS if omp_threads is None and OMP_THREADS is not None else omp_threads
    if OMP_THREADS is None:
        eff_omp = None
    env = {**os.environ, "OMP_NUM_THREADS": eff_omp} if eff_omp is not None else None
    try:
        r = run([*py, str(probe), str(args_path), str(out_path)], cwd=build_dir, timeout=TIMEOUT_S, tick=tick, platform=platform, env=env)
    except subprocess.TimeoutExpired:
        return None, f"超时（{TIMEOUT_S:g} 秒）"
    except (OSError, subprocess.SubprocessError) as e:
        return None, f"起不了子进程：{e}"
    if r.returncode != 0:
        tail = mjcheck._tail(r.stderr)[-TAIL_LINES:]
        return None, f"子进程退出码 {r.returncode}" + ("：" + " | ".join(tail) if tail else "")
    try:
        res = json.loads(out_path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        res = None
    return (res, None) if _valid(res) else (None, "子进程正常退出，却没有写出可用的结果")


def _effective_workers(ordered: list[_Job]) -> int:
    if not ordered:
        return 1
    if WORKERS != 2:
        return max(1, min(WORKERS, len(ordered)))
    if len(ordered) >= 4 or sum(j.tris for j in ordered) >= 1000:
        return max(1, min(MAX_WORKERS, len(ordered)))
    return max(1, min(WORKERS, len(ordered)))


def _run_jobs(jobs: list[_Job], py, run, probe: Path, build_dir: Path,
              tick, starting, total_links: int, platform: str | None) -> tuple[dict[int, tuple[dict | None, str | None, str | None, float]], float]:
    """按面数降序并行跑未命中缓存的 link；starting/tick 经同一把锁串行调用，每个 job 结束必清理临时文件。"""
    if not jobs:
        return {}, 0.0
    cb_lock = threading.Lock()
    ordered = sorted(jobs, key=lambda job: (-job.tris, job.index))
    n_workers = _effective_workers(ordered)
    omp_per_worker = OMP_THREADS
    if omp_per_worker is not None and n_workers > 2 and omp_per_worker.isdigit():
        omp_per_worker = str(max(1, min(2, int(omp_per_worker))))

    def safe_tick() -> None:
        with cb_lock:
            tick()

    def work(job: _Job) -> tuple[dict | None, str | None, str | None, float]:
        try:
            if starting is not None:
                with cb_lock:
                    starting(job.index, total_links, job.link)      # 缓存里没有：真的要起子进程了
            t0, hint = time.monotonic(), None
            res, reason = _probe_link(py, run, probe, job.args_path, job.out_path, build_dir,
                                      safe_tick if tick is not None else None, platform, omp_per_worker)
        finally:
            job.obj.unlink(missing_ok=True)
            job.args_path.unlink(missing_ok=True)
            job.out_path.unlink(missing_ok=True)
        seconds = time.monotonic() - t0
        if res is not None:
            if not res["pieces"]:
                reason = "没有分出任何块"
            elif not kept_pieces(res):
                reason, hint = "分出的块都是体积小于 1 mm³ 的薄片", HINT_SLIVER
        return res, reason, hint, seconds

    batch_t0 = time.monotonic()
    with ThreadPoolExecutor(max_workers=n_workers) as pool:
        futs = [(job.index, pool.submit(work, job)) for job in ordered]
        results = {idx: fut.result() for idx, fut in futs}
    return results, time.monotonic() - batch_t0


def decompose(model: RobotModel, output_dir: Path, cache_dir: Path, build_dir: Path, diags: Diagnostics, *,
              find=find_coacd, run=run_probe, tick=None, progress=None, starting=None, platform: str | None = None) -> dict | None:
    """给每个带碰撞体的 link 做凸分解。成功：写 build_dir/decompose.json、胖度超标的 link 报 W901，返回 json 的内容；失败：诊断加进 diags，删掉旧的 decompose.json，返回 None。
    某个 link 失败后继续处理下一个，一次报出所有失败的 link。"""
    output_dir, cache_dir, build_dir = Path(output_dir), Path(cache_dir), Path(build_dir)
    build_dir.mkdir(parents=True, exist_ok=True)
    target = build_dir / FILE_NAME
    target.unlink(missing_ok=True)
    mj_cfg = model.plan.mujoco if isinstance(model.plan.mujoco, dict) else {}
    mjx = bool(mj_cfg.get("mjx", False))
    raw_cap = mj_cfg.get("max_hulls_per_link")
    cap = int(raw_cap) if isinstance(raw_cap, int) and not isinstance(raw_cap, bool) and raw_cap >= 1 else (MJX_DEFAULT_MAX_HULLS if mjx else None)
    base_threshold = float(mj_cfg.get("coacd_threshold", 0.05))
    threshold = max(base_threshold, MJX_MIN_THRESHOLD) if mjx else base_threshold
    colliding = [k for k in model.links if model.plan.collision and k.collision and k.collision_shape == "mesh" and model.plan.meshes.get(k.name)]
    names = [k.name for k in colliding]
    thr_of = {k.name: float(k.coacd_threshold) if k.coacd_threshold is not None else threshold for k in colliding}
    py, version = None, None
    if names:
        tried: list[str] = []
        found = find(tried=tried, tick=tick)
        if found is None:
            diags.error("E904", "", "没找到装了 coacd 的 Python，没有输出 MuJoCo 文件",
                        mjcheck.install_hint(tried, module="coacd") + "；不需要 MuJoCo 文件的话，在配置里写 [mujoco] enabled = false")
            return None
        py, version = found
    probe = build_dir / PROBE_NAME
    if names:
        probe.write_text(PROBE_SRC, encoding="utf-8")
    prepared: list[tuple[str, int, str, str | None, dict | str | int | None]] = []
    jobs: list[_Job] = []
    first_by_key: dict[str, int] = {}
    staged: list[Path] = []
    try:
        for k, link in enumerate(names, 1):
            eff_thr = thr_of[link]
            if progress is not None:
                progress(k, len(names), f"凸分解 {link}（{k}/{len(names)}）")
            dae = output_dir / "meshes" / f"{link}.dae"
            try:
                verts, tris = dae_triangles(dae)
            except (OSError, ValueError) as e:
                verts, tris = [], []
                reason = f"读不了 meshes/{link}.dae（{e}）"
            else:
                reason = f"meshes/{link}.dae 里没有三角形" if not tris else None
            if reason is not None:
                prepared.append(("err", k, link, None, reason))
                continue
            verts, tris = coarsen_for_collision(verts, tris)
            obj = build_dir / f"coacd_{k}_{link}.obj"
            staged.append(obj)
            write_obj(obj, verts, tris)
            key = cache_key(obj.read_bytes(), eff_thr, version, max_hulls=cap)
            entry = _read_cache(cache_dir, key)
            if entry is not None:
                obj.unlink(missing_ok=True)
                prepared.append(("cached", k, link, key, entry))
                continue
            first_idx = first_by_key.get(key)
            if first_idx is not None:
                obj.unlink(missing_ok=True)
                prepared.append(("dup", k, link, key, first_idx))
                continue
            first_by_key[key] = k
            args_path, out_path = build_dir / f"coacd_args_{k}.json", build_dir / f"coacd_result_{k}.json"
            staged.extend((args_path, out_path))
            probe_args: dict[str, object] = {"obj": str(obj.resolve()), "threshold": eff_thr, "seed": SEED}
            if cap is not None:
                probe_args["max_convex_hull"] = cap
            args_path.write_text(json.dumps(probe_args), encoding="utf-8")
            jobs.append(_Job(k, link, key, len(tris), obj, args_path, out_path))
            prepared.append(("job", k, link, key, None))
        results, total = _run_jobs(jobs, py, run, probe, build_dir, tick, starting, len(names), platform)
    finally:
        for p in staged:
            p.unlink(missing_ok=True)
    rows, failed = [], False
    outcomes: dict[int, tuple[dict | None, str | None, str | None]] = {}
    for kind, k, link, key, payload in prepared:
        eff_thr = thr_of[link]
        if kind == "err":
            _fail(diags, link, payload, eff_thr, HINT_MESH)
            failed = True
            continue
        if kind == "cached":
            rows.append(_make_row(link, key, payload, cached=True, seconds=0.0, threshold=eff_thr))
            continue
        if kind == "dup":
            entry, reason, hint = outcomes[payload]
            if reason is not None:
                _fail(diags, link, reason, eff_thr, hint)
                failed = True
                continue
            rows.append(_make_row(link, key, entry, cached=True, seconds=0.0, threshold=eff_thr))
            continue
        res, reason, hint, seconds = results[k]
        if reason is not None:
            _fail(diags, link, reason, eff_thr, hint)
            failed = True
            outcomes[k] = (None, reason, hint)
            continue
        entry = {"threshold": eff_thr, "seed": SEED, **({"max_convex_hull": cap} if cap is not None else {}), **res}
        _write_cache(cache_dir, key, entry)
        outcomes[k] = (entry, None, None)
        rows.append(_make_row(link, key, entry, cached=False, seconds=seconds, threshold=eff_thr))
    if failed:
        return None
    total_hulls = sum(r["pieces"] for r in rows)
    data = {"format": "furdf.decompose", "version": 1, "python": py, "coacd_version": version, "threshold": threshold, "seed": SEED,
            "fat_threshold": FAT_THRESHOLD, "sliver_m3": SLIVER_M3, "mjx": mjx, "max_hulls_per_link": cap,
            "total_hulls": total_hulls, "seconds": total, "links": rows}
    target.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    _prune_cache(cache_dir, {r["key"] + ".json" for r in rows})
    diags.extend(decompose_diagnostics(data))
    return data


def decompose_diagnostics(data: dict) -> Diagnostics:
    """decompose.json -> W901（胖度超过阈值，或超出 MJX / max_hulls_per_link 凸块预算）。步骤和报告共用这一处措辞，报告在步骤被跳过时也靠它重新算。"""
    d = Diagnostics()
    if not isinstance(data, dict):
        return d
    thr = data.get("fat_threshold")
    mjx = data.get("mjx") is True
    raw_cap = data.get("max_hulls_per_link")
    cap = int(raw_cap) if isinstance(raw_cap, int) and not isinstance(raw_cap, bool) and raw_cap >= 1 else (MJX_DEFAULT_MAX_HULLS if mjx else None)
    rows = data.get("links")
    total_pieces = 0
    for r in (rows if isinstance(rows, list) else ()):
        if not isinstance(r, dict):
            continue
        name, ratio, pieces = r.get("link"), r.get("ratio"), r.get("pieces")
        n_pieces = int(pieces) if isinstance(pieces, int) and not isinstance(pieces, bool) else 0
        total_pieces += n_pieces
        if isinstance(name, str) and _num(ratio) and _num(thr) and ratio > thr:
            d.warn("W901", f"link[{name}]", f"{name} 凸分解以后还是太胖：碰撞块体积是网格的 {ratio:.1f} 倍",
                   "块之间的重叠会被重复计入，胖度略偏大；还嫌粗可以把 [mujoco] coacd_threshold 调小")
        if isinstance(name, str) and cap is not None and n_pieces > cap:
            d.warn("W901", f"link[{name}]", f"{name} 凸分解生成了 {n_pieces} 个碰撞凸块，超过单 link 上限 {cap} 块",
                   "可调大该 [[link]] 或 [mujoco] 的 coacd_threshold、调高 max_hulls_per_link，或改用 box / cylinder / capsule / sphere 碰撞形状")
    raw_total = data.get("total_hulls")
    eff_total = int(raw_total) if isinstance(raw_total, int) and not isinstance(raw_total, bool) else total_pieces
    if mjx and eff_total > MJX_TOTAL_HULL_BUDGET:
        d.warn("W901", "mujoco.mjx", f"整机共生成 {eff_total} 个碰撞凸块，超过 MJX GPU 仿真建议上限 {MJX_TOTAL_HULL_BUDGET} 块",
               "可调小 [mujoco] max_hulls_per_link、调大 coacd_threshold，或把次要 link 的 collision 设为 box / cylinder / capsule / false")
    return d

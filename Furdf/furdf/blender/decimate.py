"""单个零件的限偏差减面和 npz 缓存。在 Blender 里跑（用 bpy 的 Decimate 修改器和 BVH 树量偏差）。"""
import hashlib
import json
import os
from pathlib import Path

import bpy
import numpy as np
from mathutils.bvhtree import BVHTree

from furdf.blender import compat
from furdf.core import meshfmt
from furdf.core.meshplan import MeshEntry

TRI_PER_MM = 15
TRI_MIN = 120
DEV_SAMPLES = 4000
MAX_TRIES = 8
SMOOTH_ANGLE_DEG = 30.0
CACHE_VERSION = 1

_REC = np.dtype([("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("a", "<u2")])      # 50 字节一条
_NORMAL_DECIMALS = 5


def _empty():
    return np.zeros((0, 3), np.float64), np.zeros((0, 3), np.int64)


def load_part(recs: bytes, unit_mm: float):
    """STL 记录 → (W, F)：W 去重后的顶点（float64，mm，组件局部坐标），F 是 n×3 的 int64；退化三角形已去掉。"""
    if len(recs) < _REC.itemsize:
        return _empty()
    rec = np.frombuffer(recs, dtype=_REC, count=len(recs) // _REC.itemsize)
    pts = rec["v"].reshape(-1, 3).astype(np.float64) * float(unit_mm)
    W, inv = np.unique(pts, axis=0, return_inverse=True)
    F = inv.reshape(-1, 3).astype(np.int64)
    a, b, c = (W[F[:, i]] for i in range(3))
    area2 = np.linalg.norm(np.cross(b - a, c - a), axis=1)
    keep = (F[:, 0] != F[:, 1]) & (F[:, 1] != F[:, 2]) & (F[:, 0] != F[:, 2]) & (area2 > 1e-12)
    F = F[keep]
    if len(F) == 0:
        return _empty()
    used, inv2 = np.unique(F, return_inverse=True)
    return W[used], inv2.reshape(-1, 3).astype(np.int64)


def _corner_normals(P, F, crease_rad: float):
    """每个三角形角点的法向：只平均同一顶点上、与本面夹角不超过折角的相邻面（面积加权）。返回 (3k, 3)。"""
    a, b, c = (P[F[:, i]] for i in range(3))
    cr = np.cross(b - a, c - a)
    area = np.linalg.norm(cr, axis=1)
    fn = cr / np.maximum(area, 1e-300)[:, None]
    k = len(F)
    vid = F.reshape(-1)                                  # 角点 i 属于三角形 i // 3
    order = np.argsort(vid, kind="stable")
    sv = vid[order]
    starts = np.searchsorted(sv, vid, side="left")
    counts = np.searchsorted(sv, vid, side="right") - starts
    ci = np.repeat(np.arange(3 * k), counts)
    offs = np.arange(counts.sum()) - np.repeat(np.cumsum(counts) - counts, counts)
    cj = order[np.repeat(starts, counts) + offs]
    fi, fj = ci // 3, cj // 3
    ok = np.einsum("ij,ij->i", fn[fi], fn[fj]) >= np.cos(crease_rad) - 1e-9
    w = (fn[fj] * area[fj][:, None])[ok]
    out = np.zeros((3 * k, 3))
    for d in range(3):
        out[:, d] = np.bincount(ci[ok], weights=w[:, d], minlength=3 * k)
    ln = np.linalg.norm(out, axis=1)
    bad = ln < 1e-12
    out[bad] = fn[np.arange(3 * k)[bad] // 3]
    ln[bad] = 1.0
    return out / ln[:, None]


def _pack_normals(P, F, crease_rad: float):
    cn = np.round(_corner_normals(P, F, crease_rad), _NORMAL_DECIMALS) + 0.0
    N, inv = np.unique(cn, axis=0, return_inverse=True)
    T = np.stack([F.astype(np.int32), inv.reshape(-1, 3).astype(np.int32)], axis=2)
    return P.astype(np.float64), N.astype(np.float32), T


def _collapse(W, F, target: int):
    """用 Blender 的 Decimate（折叠）把三角形减到约 target 个，返回 (顶点, 三角形)。"""
    me = bpy.data.meshes.new("furdf_decimate")
    obj = bpy.data.objects.new("furdf_decimate", me)
    bpy.context.scene.collection.objects.link(obj)
    out = None
    try:
        me.from_pydata(W.tolist(), [], F.tolist())
        mod = obj.modifiers.new("decimate", "DECIMATE")
        mod.decimate_type = "COLLAPSE"
        mod.ratio = min(1.0, max(1e-4, target / len(F)))
        mod.use_collapse_triangulate = True
        bpy.context.view_layer.update()
        out = bpy.data.meshes.new_from_object(obj.evaluated_get(bpy.context.evaluated_depsgraph_get()))
        out.calc_loop_triangles()
        nv, nt = len(out.vertices), len(out.loop_triangles)
        co = np.empty(nv * 3, np.float32)
        out.vertices.foreach_get("co", co)
        tri = np.empty(nt * 3, np.int32)
        out.loop_triangles.foreach_get("vertices", tri)
        return co.reshape(-1, 3).astype(np.float64), tri.reshape(-1, 3).astype(np.int64)
    finally:
        bpy.data.objects.remove(obj)
        bpy.data.meshes.remove(me)
        if out is not None:
            bpy.data.meshes.remove(out)


def decimate_once(W, F, target: int, crease_rad: float):
    """减到约 target 个三角形 → (P, N, T)：T 是 k×3×2，每个角 [顶点号, 法向号]。target 不小于三角形数时原样保留。"""
    if len(F) == 0:
        return np.zeros((0, 3)), np.zeros((0, 3), np.float32), np.zeros((0, 3, 2), np.int32)
    if target >= len(F):
        return _pack_normals(W, F, crease_rad)
    P, T = _collapse(W, F, target)
    a, b, c = (P[T[:, i]] for i in range(3))
    keep = (T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2]) & (np.linalg.norm(np.cross(b - a, c - a), axis=1) > 1e-12)
    T = T[keep]
    used, inv = np.unique(T, return_inverse=True)
    return _pack_normals(P[used], inv.reshape(-1, 3).astype(np.int64), crease_rad)


def deviation(W, P, T) -> tuple[float, float]:
    """原始顶点（最多抽 DEV_SAMPLES 个）到减面后表面的距离：（最大，99 分位）。"""
    if len(W) == 0 or len(T) == 0:
        return 0.0, 0.0
    if len(W) > DEV_SAMPLES:
        W = W[np.sort(np.random.default_rng(0).choice(len(W), DEV_SAMPLES, replace=False))]
    tree = BVHTree.FromPolygons([tuple(map(float, p)) for p in P], [tuple(int(i) for i in t) for t in T[:, :, 0]], all_triangles=True)
    d = np.array([tree.find_nearest(tuple(map(float, w)))[3] for w in W], dtype=np.float64)
    return float(d.max()), float(np.percentile(d, 99))


def decimate_part(W, F, tol_mm: float, crease_rad: float) -> dict:
    """目标三角形数从 max(TRI_MIN, 最大边长 × TRI_PER_MM) 起，偏差超限就翻倍重试，最多 MAX_TRIES 次；
    用完次数仍超限时返回最后一次的结果（dev_max 大于 tol_mm，由调用方报告）。"""
    if len(F) == 0:
        return {"P": np.zeros((0, 3)), "N": np.zeros((0, 3), np.float32), "T": np.zeros((0, 3, 2), np.int32),
                "dev_max": 0.0, "dev_p99": 0.0, "tries": 0, "target": 0}
    target = max(TRI_MIN, int(float(np.ptp(W, axis=0).max()) * TRI_PER_MM))
    for tries in range(1, MAX_TRIES + 1):
        P, N, T = decimate_once(W, F, target, crease_rad)
        dev_max, dev_p99 = (0.0, 0.0) if target >= len(F) else deviation(W, P, T)
        if dev_max <= tol_mm or target >= len(F) or tries == MAX_TRIES:
            break
        target *= 2
    return {"P": P, "N": N, "T": T, "dev_max": dev_max, "dev_p99": dev_p99, "tries": tries, "target": target}


def cache_key(entry: MeshEntry, file_size: int, tol_mm: float) -> str:
    """缓存键：不含文件名、可见性、摆放、link、颜色，所以改认领、坐标系都不用重新减面。"""
    parts = {"version": CACHE_VERSION, "key": entry.key, "revision": entry.revision, "body": entry.body, "tri": entry.tri,
             "unit_mm": entry.unit_mm, "mode": entry.mode, "surface_deviation_mm": entry.surface_deviation_mm, "preset": entry.preset,
             "size": int(file_size), "tol": round(float(tol_mm), 6),
             "consts": [TRI_PER_MM, TRI_MIN, DEV_SAMPLES, MAX_TRIES, SMOOTH_ANGLE_DEG], "blender": list(compat.version()[:2])}
    return hashlib.sha1(json.dumps(parts, sort_keys=True).encode("utf-8")).hexdigest()


def _read_cache(path: Path):
    try:
        with np.load(path, allow_pickle=False) as z:
            P, N, T = z["P"], z["N"], z["T"]
            meta = json.loads(str(z["meta"]))
        if P.ndim != 2 or P.shape[1] != 3 or N.ndim != 2 or N.shape[1] != 3 or T.ndim != 3 or T.shape[1:] != (3, 2):
            return None
        if len(T) and (T[:, :, 0].max() >= len(P) or T[:, :, 1].max() >= len(N) or T.min() < 0):
            return None
        return {"P": P.astype(np.float64), "N": N.astype(np.float32), "T": T.astype(np.int32), "dev_max": float(meta["dev_max"]),
                "dev_p99": float(meta["dev_p99"]), "tries": int(meta["tries"]), "target": int(meta["target"]), "tri_in": int(meta["tri_in"])}
    except Exception:
        return None


def decimate_cached(entry: MeshEntry, meshes_dir: Path, decimated_dir: Path, tol_mm: float) -> dict:
    """decimate_part 的结果，再加 tri_in、cached。缓存文件 decimated_dir/<键前 20 位>.npz；读不了就当没有，重算并覆盖。"""
    stl = Path(meshes_dir) / entry.file
    path = Path(decimated_dir) / (cache_key(entry, stl.stat().st_size, tol_mm)[:20] + ".npz")
    hit = _read_cache(path)
    if hit is not None:
        hit["cached"] = True
        return hit
    W, F = load_part(meshfmt.read_stl(stl), entry.unit_mm)
    res = decimate_part(W, F, tol_mm, np.radians(SMOOTH_ANGLE_DEG))
    res["tri_in"] = int(len(F))
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.stem + ".tmp.npz")
    meta = {k: res[k] for k in ("dev_max", "dev_p99", "tries", "target", "tri_in")}
    try:
        np.savez(tmp, P=res["P"], N=res["N"], T=res["T"], meta=np.array(json.dumps(meta)))
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)
    res["cached"] = False
    return res

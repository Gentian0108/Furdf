import math

import pytest

from fakes.scenes.extra import write_extra
from helpers.blender_run import run_in_blender

SHAPES = r'''
import dataclasses, math
import numpy as np
from pathlib import Path
from mathutils.bvhtree import BVHTree
from furdf.blender import decimate
from furdf.core import meshfmt, meshplan
from furdf.core.diag import Diagnostics
CREASE = math.radians(decimate.SMOOTH_ANGLE_DEG)


def cylinder(R, h, n):
    a = np.arange(n) * 2 * np.pi / n
    ring = np.stack([R * np.cos(a), R * np.sin(a)], axis=1)
    W = np.concatenate([np.column_stack([ring, np.full(n, -h / 2)]), np.column_stack([ring, np.full(n, h / 2)])])
    F = []
    for i in range(n):
        j = (i + 1) % n
        F += [[i, j, n + j], [i, n + j, n + i]]                 # 侧面，朝外
    for i in range(1, n - 1):
        F.append([0, i + 1, i])                                 # 底面，朝下
        F.append([n, n + i, n + i + 1])                         # 顶面，朝上
    return W.astype(np.float64), np.array(F, dtype=np.int64)


def uv_sphere(R, seg, rings):
    V = [[0.0, 0.0, R]]
    for r in range(1, rings):
        th = np.pi * r / rings
        for s in range(seg):
            ph = 2 * np.pi * s / seg
            V.append([R * np.sin(th) * np.cos(ph), R * np.sin(th) * np.sin(ph), R * np.cos(th)])
    V.append([0.0, 0.0, -R])
    south = len(V) - 1
    ring = lambda r, s: 1 + (r - 1) * seg + s % seg
    F = [[0, ring(1, s), ring(1, s + 1)] for s in range(seg)]
    for r in range(1, rings - 1):
        for s in range(seg):
            a, b, c, d = ring(r, s), ring(r + 1, s), ring(r + 1, s + 1), ring(r, s + 1)
            F += [[a, b, c], [a, c, d]]
    F += [[south, ring(rings - 1, s + 1), ring(rings - 1, s)] for s in range(seg)]
    return np.array(V, dtype=np.float64), np.array(F, dtype=np.int64)


def all_vertex_dev(W, r):
    tree = BVHTree.FromPolygons([tuple(p) for p in r["P"]], [tuple(int(i) for i in t) for t in r["T"][:, :, 0]], all_triangles=True)
    return max(tree.find_nearest(tuple(w))[3] for w in W)


def volume(r):
    a, b, c = (r["P"][r["T"][:, i, 0]] for i in range(3))
    return float(np.einsum("ij,ij->i", a, np.cross(b, c)).sum() / 6)
'''


def test_load_part_and_cache(tmp_path):
    write_extra("hinge", tmp_path)
    out = run_in_blender(SHAPES + r'''
meshes, dec = Path(ARGS[0]) / "cache" / "meshes", Path(ARGS[0]) / "cache" / "decimated"
e = next(x for x in meshplan.load_manifest(meshes, Diagnostics()) if x.tri == 12)      # 一个方块
size = (meshes / e.file).stat().st_size
W, F = decimate.load_part(meshfmt.read_stl(meshes / e.file), e.unit_mm)
W2, _ = decimate.load_part(meshfmt.read_stl(meshes / e.file), 25.4)
W0, F0 = decimate.load_part(b"", 1.0)
a = decimate.decimate_cached(e, meshes, dec, 0.08)
files = sorted(p.name for p in dec.iterdir())
calls, real = [], decimate.decimate_part
decimate.decimate_part = lambda *x, **k: calls.append(1) or real(*x, **k)
b = decimate.decimate_cached(e, meshes, dec, 0.08)                                     # 命中
hit_calls = len(calls)
c = decimate.decimate_cached(e, meshes, dec, 0.05)                                     # 容差变了
d = decimate.decimate_cached(dataclasses.replace(e, revision=e.revision + "x"), meshes, dec, 0.08)   # 重新导出过
miss_calls = len(calls)
(dec / files[0]).write_bytes((dec / files[0]).read_bytes()[:100])                      # 上次被强退留下的半个文件
f = decimate.decimate_cached(e, meshes, dec, 0.08)
g = decimate.decimate_cached(e, meshes, dec, 0.08)
key = decimate.cache_key(e, size, 0.08)
emit({"W": list(W.shape), "F": list(F.shape), "scale": float(np.ptp(W2, axis=0).max() / np.ptp(W, axis=0).max()), "empty": [list(W0.shape), list(F0.shape)],
      "a": [a["cached"], len(a["P"]), len(a["N"]), len(a["T"]), a["tri_in"], a["tries"], a["dev_max"]], "files": files, "key": key,
      "b": [b["cached"], hit_calls, bool(np.array_equal(a["P"], b["P"]) and np.array_equal(a["T"], b["T"]) and np.allclose(a["N"], b["N"]))],
      "cd": [c["cached"], d["cached"], miss_calls], "fg": [f["cached"], g["cached"]], "after": sorted(p.name for p in dec.iterdir()),
      "same": decimate.cache_key(dataclasses.replace(e, file="99999.stl", visible=False), size, 0.08) == key,
      "differ": [decimate.cache_key(x, s, t) != key for x, s, t in ((dataclasses.replace(e, body=e.body + 1), size, 0.08), (dataclasses.replace(e, tri=13), size, 0.08),
                 (dataclasses.replace(e, mode="preset"), size, 0.08), (dataclasses.replace(e, unit_mm=10.0), size, 0.08), (e, size + 50, 0.08), (e, size, 0.1))]})
''', str(tmp_path))
    assert out["W"] == [8, 3] and out["F"] == [12, 3] and out["scale"] == pytest.approx(25.4) and out["empty"] == [[0, 3], [0, 3]]
    assert out["a"] == [False, 8, 6, 12, 12, 1, 0.0]             # 12 个三角形 < TRI_MIN：原样留下；8 个共用顶点、6 个面法向
    assert out["files"] == [out["key"][:20] + ".npz"] and len(out["key"]) == 40
    assert out["b"] == [True, 0, True]                           # 命中时没有重算，结果一样
    assert out["cd"] == [False, False, 2]
    assert out["fg"] == [False, True]                            # 坏文件：重算并覆盖，下次又能命中
    assert len(out["after"]) == 3 and all(n.endswith(".npz") and ".tmp" not in n for n in out["after"])
    assert out["same"] is True and out["differ"] == [True] * 6


def test_cylinder_stays_within_tolerance_and_keeps_hard_edges():
    out = run_in_blender(SHAPES + r'''
W, F = cylinder(25.0, 40.0, 720)
r = decimate.decimate_part(W, F, 0.08, CREASE)
P, N = r["P"], r["N"]
radial = np.hypot(P[:, 0], P[:, 1])
emit({"consts": [decimate.TRI_PER_MM, decimate.TRI_MIN, decimate.DEV_SAMPLES, decimate.MAX_TRIES, decimate.SMOOTH_ANGLE_DEG],
      "tri_in": len(F), "tri_out": len(r["T"]), "target": r["target"], "tries": r["tries"], "dev_max": r["dev_max"], "dev_p99": r["dev_p99"],
      "all_dev": all_vertex_dev(W, r), "rmax": float(radial.max()), "z": [float(P[:, 2].min()), float(P[:, 2].max())], "vol": volume(r),
      "soft": int(((np.abs(N[:, 2]) > 0.01) & (np.abs(N[:, 2]) < 0.99)).sum()), "nlen": [float(np.linalg.norm(N, axis=1).min()), float(np.linalg.norm(N, axis=1).max())]})
''')
    assert out["consts"] == [15, 120, 4000, 8, 30.0]
    assert out["tri_in"] == 4 * 720 - 4
    assert out["target"] == max(120, 50 * 15) and out["tries"] == 1
    assert abs(out["tri_out"] - 750) <= 8
    assert out["dev_p99"] <= out["dev_max"] <= 0.08
    assert out["all_dev"] == pytest.approx(out["dev_max"], abs=1e-6)
    assert abs(out["rmax"] - 25.0) <= 0.08
    assert out["z"] == pytest.approx([-20.0, 20.0], abs=0.08)
    assert out["vol"] == pytest.approx(math.pi * 25.0 ** 2 * 40.0, rel=1e-3)
    assert out["soft"] == 0
    assert out["nlen"] == pytest.approx([1.0, 1.0], abs=1e-3)


def test_sphere_retries_until_within_tolerance():
    out = run_in_blender(SHAPES + r'''
W, F = uv_sphere(20.0, 80, 40)
res = []
for tol in (0.1, 0.08, 0.02):
    r = decimate.decimate_part(W, F, tol, CREASE)
    res.append({"tol": tol, "tries": r["tries"], "target": r["target"], "tri_out": len(r["T"]), "dev_max": r["dev_max"], "all_dev": all_vertex_dev(W, r),
                "rad": float(np.abs(np.linalg.norm(r["P"], axis=1) - 20.0).max()), "vol": volume(r)})
emit({"nv": len(W), "nf": len(F), "res": res})
''')
    assert out["nv"] == 2 + 39 * 80 and out["nf"] == 2 * 80 * 39
    for r in out["res"]:
        tol = r["tol"]
        assert r["tries"] >= 2
        assert r["target"] == 600 * 2 ** (r["tries"] - 1)
        assert r["tri_out"] < out["nf"]
        assert r["dev_max"] <= tol and r["all_dev"] <= tol
        assert r["rad"] <= tol
        assert r["vol"] == pytest.approx(4 / 3 * math.pi * 20.0 ** 3, rel=0.01)
    assert out["res"][2]["tri_out"] > out["res"][0]["tri_out"]

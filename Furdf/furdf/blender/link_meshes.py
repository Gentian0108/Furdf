"""把减面后的零件按计划拼成每个 link 一个 DAE，量地面最低点，写 mesh_stats.json。在 Blender 里跑（要 numpy）。"""
import json
import os
from collections.abc import Callable, Sequence
from pathlib import Path

import numpy as np

from furdf.blender import decimate
from furdf.core import meshfmt, meshplan, model
from furdf.core.diag import Diagnostics
from furdf.core.meshplan import MeshEntry
from furdf.core.model import BuildPlan, MeshRef
from furdf.core.pipeline import BuildContext
from furdf.core.vec import Vec

_HINT = "回 Fusion 里重新运行 Furdf，选「是（导出并构建）」"
_STL_VERTS = np.dtype([("n", "<f4", (3,)), ("v", "<f4", (3, 3)), ("a", "<u2")])
_GRAY = (0.7, 0.7, 0.7, 1.0)


def _mat(ref: MeshRef) -> np.ndarray:
    return np.array(ref.transform, dtype=np.float64).reshape(4, 4)


def place(result: dict, ref: MeshRef):
    """减面结果（局部坐标）→ 设计坐标里的 (P, N, T)，mm。镜像的实例把每个三角形的三个角倒序，让绕向仍朝外。"""
    M = _mat(ref)
    A, t = M[:3, :3], M[:3, 3]
    P = np.asarray(result["P"], dtype=np.float64) @ A.T + t
    N = np.asarray(result["N"], dtype=np.float64)
    if len(N):
        N = N @ np.linalg.inv(A)                         # 逆转置：行向量右乘逆矩阵
        ln = np.linalg.norm(N, axis=1)
        N = N / np.maximum(ln, 1e-300)[:, None]
    T = np.asarray(result["T"], dtype=np.int32)
    if ref.mirrored and len(T):
        T = T[:, ::-1, :]
    return P, N.astype(np.float32), np.ascontiguousarray(T)


def lowest_points(refs: Sequence[MeshRef], meshes_dir: Path, up: Vec,
                  progress: Callable[[int, int, str], None] | None = None) -> list[tuple[float, MeshRef]]:
    """只算 ref.ground 为真的；用未减面的顶点（含退化三角形的）；返回（沿 up 的最低高度 mm，ref），从低到高。空 STL 跳过。"""
    ground = [r for r in refs if r.ground]
    by_file: dict[str, list[MeshRef]] = {}
    for r in ground:
        by_file.setdefault(r.file, []).append(r)
    upv = np.asarray(up, dtype=np.float64)
    out: list[tuple[float, MeshRef]] = []
    for k, (file, group) in enumerate(by_file.items(), 1):
        recs = meshfmt.read_stl(Path(meshes_dir) / file)
        n = len(recs) // _STL_VERTS.itemsize
        if n:
            V = np.frombuffer(recs, dtype=_STL_VERTS, count=n)["v"].reshape(-1, 3).astype(np.float64)
            for r in group:
                M = _mat(r)
                w = M[:3, :3].T @ upv
                out.append((float((V @ w).min() * r.unit_mm + upv @ M[:3, 3]), r))
        if progress is not None:
            progress(k, len(by_file), f"量最低点 {k}/{len(by_file)}")
    out.sort(key=lambda x: x[0])
    return out


def _write_json(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1, allow_nan=False), encoding="utf-8")
    os.replace(tmp, path)


def _sweep(meshes_out: Path, keep: set[str]) -> None:
    if not meshes_out.is_dir():
        return
    for p in meshes_out.iterdir():
        if p.is_file() and p.name not in keep and (p.suffix == ".dae" or ".dae.new" in p.name):
            p.unlink(missing_ok=True)


def build_link_meshes(plan: BuildPlan, manifest: Sequence[MeshEntry], meshes_dir: Path, decimated_dir: Path, output_dir: Path,
                      progress: Callable[[int, int, str], None], diags: Diagnostics, stats_path: Path | None = None) -> dict:
    """逐零件减面 → 按 link 写 DAE → 统计。返回 mesh_stats.json 的内容；stats_path 给了就一并写出（出错时不写，并删掉旧的）。"""
    meshes_dir, output_dir = Path(meshes_dir), Path(output_dir)
    out_meshes = output_dir / "meshes"
    link_order = [k.name for k in plan.links] + [n for n in plan.meshes if n not in {k.name for k in plan.links}]
    colors = {k.name: k.color for k in plan.links}
    user_colors = {k.name: bool(getattr(k, "user_color", False)) for k in plan.links}
    visual_colors = getattr(plan, "visual_colors", "cad")
    link_refs = [(n, plan.meshes.get(n, [])) for n in link_order]
    link_refs = [(n, r) for n, r in link_refs if r]
    all_refs = [r for _, refs in link_refs for r in refs]
    groups: dict[tuple[str, int], MeshRef] = {}
    for r in all_refs:
        groups.setdefault((r.key, r.body), r)
    by_key = {(e.key, e.body): e for e in manifest}
    n_groups = len(groups)
    progress(0, n_groups, "开始拼 link 网格")

    results: dict[tuple[str, int], dict] = {}
    parts: list[dict] = []
    failed = False
    for k, (gk, ref) in enumerate(groups.items(), 1):
        entry = by_key.get(gk)
        if entry is None:
            diags.error("E707", "", f"网格缓存里没有 {ref.file}（{'/'.join(ref.instance_path)}）的清单条目", _HINT)
            failed = True
            continue
        tol, relative_only = meshplan.decimate_tolerance(plan.mesh_max_dev_mm, entry)
        try:
            res = decimate.decimate_cached(entry, meshes_dir, decimated_dir, tol)
        except (ValueError, OSError) as e:
            diags.error("E707", "", f"网格缓存里的 STL 读不了：{ref.file}（{e}）", _HINT)
            failed = True
            continue
        results[gk] = res
        parts.append({"key": entry.key, "body": entry.body, "tri_in": res["tri_in"], "tri_out": int(len(res["T"])),
                      "dev_max_mm": res["dev_max"], "dev_p99_mm": res["dev_p99"], "tries": res["tries"],
                      "tol_mm": tol, "relative_only": relative_only})
        progress(k, n_groups, f"减面 {k}/{n_groups}")
    if failed:
        return _fail(stats_path)

    empty = False
    for name, refs in link_refs:                              # 先查空 link：后面的 numpy 运算不怕空数组，但没有网格的 link 不该留文件
        if sum(len(results[(r.key, r.body)]["T"]) for r in refs) == 0:
            diags.error("E707", f"link[{name}]", f"link {name} 的网格是空的（{len(refs)} 个零件的 STL 里一个三角形都没有）", _HINT)
            empty = True
    if empty:
        return _fail(stats_path)

    progress(n_groups, n_groups, "量最低点")
    try:
        low = lowest_points(all_refs, meshes_dir, plan.up, lambda a, b, m: progress(n_groups, n_groups, m))
    except ValueError as e:
        diags.error("E707", "", f"网格缓存里的 STL 读不了：{e}", _HINT)
        return _fail(stats_path)
    progress(n_groups, n_groups, "最低点已量完")

    links_out: list[dict] = []
    kept: set[str] = set()
    out_meshes.mkdir(parents=True, exist_ok=True)
    for i, (name, refs) in enumerate(link_refs, 1):
        progress(n_groups, n_groups, f"写 DAE {i}/{len(link_refs)}：{name}")
        final = out_meshes / f"{name}.dae"
        tmp = out_meshes / f"{name}.dae.new"
        base_rgba = colors.get(name) or _GRAY
        use_cad = visual_colors == "cad" and not user_colors.get(name, False)
        with meshfmt.DaeWriter(tmp, base_rgba, 0.001) as w:
            for r in refs:
                P, N, T = place(results[(r.key, r.body)], r)
                part_rgba = (getattr(r, "color", None) or base_rgba) if use_cad else base_rgba
                w.add(P.tolist(), N.tolist(), T.tolist(), rgba=part_rgba)
            n = w.close()
        if n > 0:
            os.replace(tmp, final)
            kept.add(final.name)
            links_out.append({"name": name, "tri": int(n), "dae": f"meshes/{name}.dae"})
    _sweep(out_meshes, kept)
    stats = {"format": "furdf.mesh_stats", "version": 1, "parts": parts, "links": links_out,
             "ground_lowest_mm": low[0][0] if low else None,
             "lowest_parts": [{"instance_path": list(r.instance_path), "body": r.body, "height_mm": h} for h, r in low[:5]]}
    if stats_path is not None:
        _write_json(Path(stats_path), stats)
    progress(n_groups, n_groups, "完成")
    return stats


def _fail(stats_path: Path | None) -> dict:
    if stats_path is not None:
        Path(stats_path).unlink(missing_ok=True)             # 不留上一轮的结果被当成这一轮的
    return {}


def run(ctx: BuildContext) -> None:
    plan = model.load_plan(ctx.build_dir / "plan.json")
    manifest: list[MeshEntry] = []
    if any(plan.meshes.values()):
        loaded = meshplan.load_manifest(ctx.cache_dir / "meshes", ctx.diags)
        if loaded is None:
            return
        manifest = loaded
    build_link_meshes(plan, manifest, ctx.cache_dir / "meshes", ctx.cache_dir / "decimated", ctx.output_dir,
                      lambda done, total, msg: ctx.progress("mesh", done, total, msg), ctx.diags, ctx.build_dir / "mesh_stats.json")

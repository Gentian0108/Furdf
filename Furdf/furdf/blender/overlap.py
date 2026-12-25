"""穿插检查：CAD 姿态下，哪些 link 的网格互相穿插。在 Blender 里跑（要 mathutils、numpy）。"""
import json
import time
from pathlib import Path

import numpy as np
from mathutils.bvhtree import BVHTree

from furdf.blender import preview
from furdf.core import model, report, tree, urdf
from furdf.core.model import RobotModel
from furdf.core.pipeline import BuildContext

Tris = tuple[list[tuple[float, float, float]], list[tuple[int, int, int]]]


def _rot(f) -> np.ndarray:
    return np.array([f.x, f.y, f.z], dtype=np.float64).T


def find_overlaps(link_tris: dict[str, Tris], adjacent: set[frozenset[str]]) -> list[dict]:
    """两两比：先比轴对齐包围盒，不相交的跳过；相交的用 BVH 树查三角形相交。每个 link 的树只建一次。
    返回 [{"a", "b", "adjacent", "tri_pairs"}]，a < b，按 (a, b) 排序，只列 tri_pairs > 0 的。"""
    boxes: dict[str, tuple[np.ndarray, np.ndarray]] = {}
    for name, (verts, tris) in link_tris.items():
        if len(verts) and len(tris):
            v = np.asarray(verts, dtype=np.float64).reshape(-1, 3)
            boxes[name] = (v.min(axis=0), v.max(axis=0))
    trees: dict[str, BVHTree] = {}

    def tree_of(name: str) -> BVHTree:
        if name not in trees:
            verts, tris = link_tris[name]
            trees[name] = BVHTree.FromPolygons([tuple(map(float, v)) for v in verts], [tuple(map(int, t)) for t in tris], all_triangles=True)
        return trees[name]

    out = []
    names = sorted(boxes)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            (alo, ahi), (blo, bhi) = boxes[a], boxes[b]
            if np.any(ahi < blo) or np.any(bhi < alo):
                continue
            n = len(tree_of(a).overlap(tree_of(b)))
            if n > 0:
                out.append({"a": a, "b": b, "adjacent": frozenset((a, b)) in adjacent, "tri_pairs": n})
    return out


def link_triangles(robot: RobotModel, meshes_dir: Path, progress=None) -> dict[str, Tris]:
    """有碰撞体的 link：几何体碰撞形状按拟合后的闭合表面离散，网格碰撞按 DAE 顶点换到 link 局部，再按 CAD 姿态的正运动学摆到根 link 坐标系里。"""
    from furdf.blender import fk_check
    q = dict(fk_check.sample_poses(robot.joints)).get("cad", {})      # 全是固定关节的机器人没有 "cad" 这一组：CAD 姿态 = 零位
    frames = tree.fk(robot.joints, robot.root, q)
    cad_of = {k.name: k.cad_frame for k in robot.links}
    by_link = {k.name: k for k in robot.links}
    out_dir = Path(meshes_dir).parent
    todo = [
        k.name for k in robot.links
        if k.collision and (
            (k.collision_shape != "mesh" and bool(robot.plan.meshes.get(k.name)))
            or (k.collision_shape == "mesh" and (Path(meshes_dir) / f"{k.name}.dae").is_file())
        )
    ]
    out: dict[str, Tris] = {}
    for i, name in enumerate(todo):
        lk = by_link[name]
        f = frames[name]
        if lk.collision_shape != "mesh":
            prim = urdf.fit_primitive(robot, lk, out_dir)
            if prim is not None:
                v_mm, t_idx = urdf.primitive_triangles_mm(prim)
                world = np.asarray(v_mm, dtype=np.float64) @ _rot(f).T + np.array(f.origin)
                out[name] = ([tuple(v) for v in world.tolist()], t_idx)
        else:
            P, _N, T, _c, unit = preview.load_dae(Path(meshes_dir) / f"{name}.dae")
            inv = cad_of[name].inverse()
            local = (P * (unit * 1000.0)) @ _rot(inv).T + np.array(inv.origin)
            world = local @ _rot(f).T + np.array(f.origin)
            out[name] = ([tuple(v) for v in world.tolist()], [tuple(t) for t in T[:, :, 0].tolist()])
        if progress:
            progress(i + 1, len(todo), f"穿插检查：{name}")
    return out


def run(ctx: BuildContext) -> None:
    from furdf.blender import steps
    target = ctx.build_dir / "overlap.json"
    target.unlink(missing_ok=True)      # 先删旧的：这一步失败了也不会留下上一次的结果
    prog = lambda done, total, msg: ctx.progress("overlap", done, total, msg)  # noqa: E731
    try:
        robot = model.load_model(ctx.build_dir / "model.json")
        if not robot.plan.collision:
            return
        t0 = time.perf_counter()
        prog(0, 1, "穿插检查：读网格")
        meshes_dir = steps.robot_paths(ctx)["meshes"]
        tris = link_triangles(robot, meshes_dir, prog)
        all_meshed = {k.name for k in robot.links if (Path(meshes_dir) / f"{k.name}.dae").is_file()}
        adjacent = {frozenset(p) for p in tree.adjacent_pairs(robot.joints, all_meshed)}      # 中间隔着只有坐标系的 link 也算相邻；关掉碰撞的实体 link 仍隔开两端
        pairs = find_overlaps(tris, adjacent)
    except (OSError, ValueError, KeyError, AttributeError) as e:
        ctx.diags.error("E702", "", f"穿插检查读不了输入：{e}", "先重跑前面的步骤")
        return
    data = {"format": "furdf.overlap", "version": 1, "pose": "cad", "pairs": pairs, "links": len(tris),
            "seconds": round(time.perf_counter() - t0, 3)}
    target.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    ctx.diags.extend(report.overlap_diagnostics(data))
    prog(1, 1, "穿插检查：完成")

"""不需要 Blender 的 mesh 步骤替身：只量接地网格的最低点，写 mesh_stats.json（计划 0 §8.4）。"""
import json

from furdf.core import pipeline
from furdf.core.meshfmt import REC, read_stl
from furdf.core.model import load_plan
from furdf.core.vec import dot, mat4_apply


def _run(ctx):
    plan = load_plan(ctx.build_dir / "plan.json")
    lowest = None
    for refs in plan.meshes.values():
        for ref in refs:
            if not ref.ground:
                continue
            for t in REC.iter_unpack(read_stl(ctx.cache_dir / "meshes" / ref.file)):
                for k in (3, 6, 9):
                    p = mat4_apply(ref.transform, tuple(c * ref.unit_mm for c in t[k:k + 3]))
                    h = dot(p, plan.up)
                    lowest = h if lowest is None else min(lowest, h)
    body = {"format": "furdf.mesh_stats", "version": 1, "parts": [], "links": [], "ground_lowest_mm": lowest, "lowest_parts": []}
    (ctx.build_dir / "mesh_stats.json").write_text(json.dumps(body, ensure_ascii=False, indent=1), encoding="utf-8")


def register_fake_mesh() -> None:
    pipeline.register(pipeline.Step("mesh", _run, lambda c: [c.build_dir / "plan.json"], False, lambda c: [c.build_dir / "mesh_stats.json"]))

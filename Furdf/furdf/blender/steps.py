"""Blender 里的流程步骤。任务 3–6 各加一步；这一步只有登记入口和路径约定。"""
import json
from pathlib import Path

from furdf.blender import compat, decimate, fk_check, link_meshes, overlap, preview, render, usd_export
from furdf.core import model, pipeline
from furdf.core.pipeline import BuildContext, Step


def _mesh_part(ctx: BuildContext) -> str:
    """mesh 步骤真正读的 plan.json 部分；坐标系定义、关节、标定这些不在里面，所以只改它们不会重跑减面。"""
    try:
        d = json.loads((ctx.build_dir / "plan.json").read_text(encoding="utf-8"))
        part = {"meshes": d["meshes"], "mesh_max_dev_mm": d["mesh_max_dev_mm"], "up": d["up"],
                "links": [[k["name"], k["color"]] for k in d["links"]]}
    except (OSError, ValueError, KeyError, TypeError):
        return "missing"
    return json.dumps(part, sort_keys=True, ensure_ascii=False)


def _mesh_inputs(ctx: BuildContext) -> list[Path | str]:
    meshes = ctx.cache_dir / "meshes"
    consts = [decimate.TRI_PER_MM, decimate.TRI_MIN, decimate.DEV_SAMPLES, decimate.MAX_TRIES, decimate.SMOOTH_ANGLE_DEG, decimate.CACHE_VERSION]
    return [meshes / "manifest.jsonl", meshes / "export.json", _mesh_part(ctx), json.dumps(consts), json.dumps(list(compat.version()[:2]))]


def _mesh_outputs(ctx: BuildContext) -> list[Path]:
    """mesh_stats.json，加每个有网格的 link 的 DAE：DAE 被删了就不能跳过这一步。"""
    outs = [ctx.build_dir / "mesh_stats.json"]
    try:
        d = json.loads((ctx.build_dir / "plan.json").read_text(encoding="utf-8"))
        outs += [ctx.output_dir / "meshes" / f"{name}.dae" for name, refs in d["meshes"].items() if refs]
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        pass
    return outs


def _urdf_and_daes(ctx: BuildContext) -> list[Path]:
    paths = robot_paths(ctx)
    daes = sorted(paths["meshes"].glob("*.dae"), key=lambda p: p.name) if paths["meshes"].is_dir() else []
    return [paths["urdf"], *daes]


def _preview_inputs(ctx: BuildContext) -> list[Path | str]:
    return [*_urdf_and_daes(ctx), f"export_usd={usd_export.export_usd_enabled(ctx)}"]


def _preview_outputs(ctx: BuildContext) -> list[Path]:
    paths = robot_paths(ctx)
    return [paths["blend"], paths["usd"]] if usd_export.export_usd_enabled(ctx) else [paths["blend"]]


def _fk_inputs(ctx: BuildContext) -> list[Path | str]:
    return [ctx.build_dir / "model.json", *_urdf_and_daes(ctx)]


def _render_inputs(ctx: BuildContext) -> list[Path | str]:
    w, h = render.RESOLUTION
    return [ctx.build_dir / "model.json", *_urdf_and_daes(ctx), f"{w}x{h}:{render.MARGIN}"]


def _render_outputs(ctx: BuildContext) -> list[Path]:
    """每张图都要在；没有网格（没有 DAE）就一张图也不出。"""
    paths = robot_paths(ctx)
    if not (paths["meshes"].is_dir() and any(paths["meshes"].glob("*.dae"))):
        return []
    try:
        robot = model.load_model(ctx.build_dir / "model.json")
    except (OSError, ValueError, KeyError, AttributeError):
        return []
    return [paths["renders"] / n for n in render.image_names("a" in dict(fk_check.sample_poses(robot.joints)))]


def _overlap_inputs(ctx: BuildContext) -> list[Path | str]:
    paths = robot_paths(ctx)
    daes = sorted(paths["meshes"].glob("*.dae"), key=lambda p: p.name) if paths["meshes"].is_dir() else []
    return [ctx.build_dir / "model.json", *daes]


def _overlap_outputs(ctx: BuildContext) -> list[Path]:
    """plan.json 里 collision 为假就没有要求的输出（不然每次都会因为缺文件而重跑）。"""
    try:
        collision = model.load_plan(ctx.build_dir / "plan.json").collision
    except (OSError, ValueError, KeyError, AttributeError):
        return []
    return [ctx.build_dir / "overlap.json"] if collision else []


def register_all() -> None:
    pipeline.add_run_hook(compat.reset_scene)          # 每次构建开始前清空场景（自检跑过之后也一样）
    if "mesh" not in pipeline.registered():
        pipeline.register(Step("mesh", link_meshes.run, _mesh_inputs, True, _mesh_outputs))
    if "preview" not in pipeline.registered():
        pipeline.register(Step("preview", preview.run, _preview_inputs, True, _preview_outputs))
    if "fk_check" not in pipeline.registered():
        pipeline.register(Step("fk_check", fk_check.run, _fk_inputs, True, lambda c: [c.build_dir / "fk_check.json"]))
    if "render" not in pipeline.registered():
        pipeline.register(Step("render", render.run, _render_inputs, True, _render_outputs))
    if "overlap" not in pipeline.registered():
        pipeline.register(Step("overlap", overlap.run, _overlap_inputs, True, _overlap_outputs))


def robot_paths(ctx: BuildContext) -> dict[str, Path]:
    """输出文件的位置；机器人名取自 plan.json。"""
    robot = model.load_plan(ctx.build_dir / "plan.json").robot
    out = ctx.output_dir
    return {
        "urdf": out / f"{robot}.urdf",
        "blend": out / f"{robot}_preview.blend",
        "usd": out / f"{robot}.usdc",
        "meshes": out / "meshes",
        "renders": out / "renders",
    }

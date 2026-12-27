"""Isaac Lab / Sim2Sim 构建步骤同步、彩色 OBJ+MTL 网格导出、陈旧产物清理与碰撞块写出辅助。纯标准库。"""
from __future__ import annotations

from collections.abc import Collection, Sequence
import json
import os
from pathlib import Path, PurePosixPath, PureWindowsPath
from typing import Any

from . import decomp, isaac, meshfmt, mjcf, model, urdf
from .diag import Diagnostics

__all__ = ["FILE_NAME", "isaac_expected_outputs", "isaac_on_in_model_json", "recorded_files", "remove_isaac_outputs", "sync_isaac", "write_pieces"]

FILE_NAME = "isaac.json"


def _atomic_json(path: Path, data: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f"{path.name}.tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8", newline="\n")
    os.replace(tmp, path)


def _safe_rel_files(json_path: Path) -> list[str]:
    try:
        files = json.loads(json_path.read_text(encoding="utf-8"))["files"]
    except (OSError, ValueError, KeyError, TypeError):
        return []
    out: list[str] = []
    for f in files if isinstance(files, list) else ():
        if (not isinstance(f, str) or not f or PurePosixPath(f).is_absolute()
                or PureWindowsPath(f).is_absolute() or ".." in PurePosixPath(f.replace("\\", "/")).parts):
            continue
        out.append(f)
    return out


def recorded_files(json_path: Path, output_dir: Path) -> list[Path]:
    """读取构建中间 JSON 里记录的相对输出文件路径（忽略绝对路径和带 .. 的条目）。"""
    return [output_dir / f for f in _safe_rel_files(json_path)]


def remove_isaac_outputs(build_dir: Path, output_dir: Path, *, keep_rel_files: Collection[str] = ()) -> None:
    """按上次 isaac.json 记录的 files 清理陈旧 Isaac 输出（跳过 keep_rel_files），并删除 isaac.json。"""
    meta = build_dir / FILE_NAME
    keep = {f.replace("\\", "/") for f in keep_rel_files}
    for rel in _safe_rel_files(meta):
        if rel.replace("\\", "/") not in keep:
            (output_dir / rel).unlink(missing_ok=True)
    meta.unlink(missing_ok=True)


def isaac_on_in_model_json(build_dir: Path) -> tuple[str, dict[str, Any], list[str]] | None:
    """从 model.json 读取 (robot, isaac_cfg, link_names)；未启用或读取失败返回 None。"""
    try:
        raw = json.loads((build_dir / "model.json").read_text(encoding="utf-8"))
        plan = raw["plan"]
        robot = plan["robot"]
        icfg = plan.get("isaac", {})
        if not (isinstance(robot, str) and robot and isinstance(icfg, dict) and icfg.get("enabled", False) is True):
            return None
        links = [lk["name"] for lk in (raw.get("links") or ()) if isinstance(lk, dict) and isinstance(lk.get("name"), str)]
        return robot, icfg, links
    except (OSError, ValueError, KeyError, TypeError):
        return None


def isaac_expected_outputs(build_dir: Path, output_dir: Path) -> list[Path]:
    """当 [isaac] enabled = true 时返回该步骤必须存在的全部输出文件列表，缺失任一即触发重跑。"""
    got = isaac_on_in_model_json(build_dir)
    if got is None:
        return []
    robot, icfg, link_names = got
    outs: list[Path] = [output_dir / f"{robot}_isaac_lab.py", output_dir / f"{robot}_sim2sim.json", build_dir / FILE_NAME]
    if icfg.get("visual_mesh", "obj") == "obj":
        outs.append(output_dir / f"{robot}_isaac.urdf")
        meshes_dir = output_dir / "meshes"
        for name in link_names:
            if (meshes_dir / f"{name}.dae").is_file():
                outs.append(meshes_dir / f"{name}.obj")
                outs.append(meshes_dir / f"{name}.mtl")
    for p in recorded_files(build_dir / FILE_NAME, output_dir):
        if p not in outs:
            outs.append(p)
    return outs


def _fallback_piece_counts(build_dir: Path) -> dict[str, int]:
    try:
        rows = json.loads((build_dir / decomp.FILE_NAME).read_text(encoding="utf-8"))["links"]
    except (OSError, ValueError, KeyError, TypeError):
        return {}
    return {
        r["link"]: int(r["pieces"])
        for r in (rows if isinstance(rows, list) else ())
        if isinstance(r, dict) and isinstance(r.get("link"), str) and "pieces" in r
    }


def write_pieces(cache_dir: Path, build_dir: Path, output_dir: Path, piece_links: Sequence[str],
                 d: Diagnostics, *, skip_existing: bool = False) -> tuple[list[str], dict[str, int]]:
    """按 decompose.json 把每个 link 的碰撞块写成 meshes/collision/<link>.c<i>.stl；返回 (相对输出路径清单, link -> 块数)。"""
    try:
        rows = {r["link"]: r["key"] for r in json.loads((build_dir / decomp.FILE_NAME).read_text(encoding="utf-8"))["links"]}
    except (OSError, ValueError, KeyError, TypeError):
        rows = {}
    files: list[str] = []
    counts: dict[str, int] = {}
    col_dir = output_dir / "meshes" / mjcf.PIECE_DIR
    for name in piece_links:
        pieces = []
        if name in rows:
            try:
                pieces = decomp.load_pieces(cache_dir, rows[name])
            except ValueError as e:
                d.error("E701", "", str(e), "重新构建一次")
                (cache_dir / decomp.CACHE_SUBDIR / f"{rows[name]}.json").unlink(missing_ok=True)
                continue
        counts[name] = len(pieces)
        if not pieces:
            d.error("E901", "", f"MuJoCo 模型和同次构建的 URDF 对不上：{name} 没有碰撞块", "这是 Furdf 自己的问题：把 cache/build/decompose.json 连同这条消息一起反馈")
            continue
        want_rels = [mjcf.piece_file(name, i) for i in range(len(pieces))]
        if skip_existing and all((output_dir / "meshes" / rel).is_file() for rel in want_rels):
            if col_dir.is_dir():
                keep_names = {f"{name}.c{i}.stl" for i in range(len(pieces))}
                for p in col_dir.glob(f"{name}.c*.stl"):
                    if p.name not in keep_names:
                        p.unlink(missing_ok=True)
            files.extend(f"meshes/{rel}" for rel in want_rels)
            continue
        if col_dir.is_dir():
            for p in col_dir.glob(f"{name}.c*.stl"):
                p.unlink(missing_ok=True)
        for i, (verts, tris) in enumerate(pieces):
            rel = want_rels[i]
            path = output_dir / "meshes" / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            meshfmt.write_stl(path, ((verts[a], verts[b], verts[c]) for a, b, c in tris))
            files.append(f"meshes/{rel}")
    return files, counts


def sync_isaac(ctx: Any, m: model.RobotModel, *, keep_rel_files: Collection[str] = ()) -> None:
    """在 mjcf 步骤中同步生成或清理 Isaac Lab / Sim2Sim 产物与 cache/build/isaac.json。"""
    out, build_dir = Path(ctx.output_dir), Path(ctx.build_dir)
    icfg = m.plan.isaac if isinstance(getattr(m.plan, "isaac", None), dict) else {}
    if not icfg.get("enabled", False):
        remove_isaac_outputs(build_dir, out, keep_rel_files=keep_rel_files)
        return

    remove_isaac_outputs(build_dir, out, keep_rel_files=keep_rel_files)
    robot = m.plan.robot
    visual_mesh = str(icfg.get("visual_mesh", "obj"))
    files: list[str] = []
    urdf_filename: str | None = None

    if visual_mesh == "obj":
        ctx.progress("mjcf", 0, 1, "写 Isaac 彩色 OBJ 网格与 URDF")
        meshes_dir = out / "meshes"
        for k in m.links:
            dae_path = meshes_dir / f"{k.name}.dae"
            if dae_path.is_file():
                meshfmt.dae_to_colored_obj(dae_path)
                files.append(f"meshes/{k.name}.obj")
                files.append(f"meshes/{k.name}.mtl")
        urdf_convex = bool(m.plan.collision and getattr(m.plan, "urdf_collision", "visual") == "convex")
        pieces = ((ctx.convex_pieces or _fallback_piece_counts(build_dir)) or None) if urdf_convex else None
        urdf_filename = f"{robot}_isaac.urdf"
        urdf.write_urdf(m, out, pieces=pieces, visual_ext="obj", filename=urdf_filename)
        files.append(urdf_filename)

    mj_on = bool(m.plan.mujoco.get("enabled", True))
    d = Diagnostics()
    py_path, sim_path = isaac.write_isaac(m, out, diags=Diagnostics() if mj_on else d, urdf_filename=urdf_filename)
    files.extend([py_path.name, sim_path.name])

    spec = isaac.articulation_spec(m, out, urdf_filename=urdf_filename)
    s2s = isaac.sim2sim_map(m)
    meta = {
        "format": "furdf.isaac", "version": 1, "enabled": True, "robot": robot,
        "isaac_lab_py": py_path.name, "sim2sim_json": sim_path.name,
        "urdf_filename": spec["urdf_filename"], "visual_mesh": spec["visual_mesh"],
        "fix_base": spec["fix_base"], "merge_fixed_joints": spec["merge_fixed_joints"],
        "self_collisions": spec["self_collisions"], "collider_type": spec["collider_type"],
        "spawn_z_m": spec["spawn_z_m"],
        "bfs_differs_from_dfs": s2s["all_dof"]["isaac_joints"] != s2s["all_dof"]["mujoco_joints"],
        "isaac_joints": s2s["all_dof"]["isaac_joints"], "mujoco_joints": s2s["all_dof"]["mujoco_joints"],
        "actuated_count": s2s["actuated_dof"]["count"], "mimic_count": len(s2s["mimic_joints"]),
        "closed_loops_count": len(s2s["closed_loops"]), "files": files, "diagnostics": d.to_json(),
    }
    _atomic_json(build_dir / FILE_NAME, meta)
    if not mj_on:
        ctx.diags.extend(d)

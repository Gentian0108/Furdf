"""网格计划：核对 Fusion 导出的网格缓存、把缓存里的网格分给 link、给 link 配颜色。只用标准库。"""
from __future__ import annotations

import json
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

from .diag import Diagnostics
from .model import LinkModel, MeshRef
from .structure import Structure

PALETTE = ((0.35, 0.35, 0.38), (0.55, 0.45, 0.85), (0.10, 0.70, 0.50), (0.90, 0.55, 0.15),
           (0.20, 0.55, 0.90), (0.85, 0.30, 0.35), (0.60, 0.75, 0.20), (0.80, 0.50, 0.75))
_HINT = "回 Fusion 里重新运行 Furdf，选「是（导出并构建）」"


@dataclass(frozen=True)
class MeshEntry:
    key: str
    revision: str
    body: int
    file: str
    tri: int
    unit_mm: float
    mode: str
    surface_deviation_mm: float | None
    preset: str | None
    visible: bool


def _read_json(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def _entry(row: dict) -> MeshEntry:
    dev, pre = row["surface_deviation_mm"], row["preset"]
    if row["mode"] not in ("custom", "preset") or isinstance(row["body"], bool) or isinstance(row["tri"], bool):
        raise ValueError("mode / body / tri")
    return MeshEntry(str(row["key"]), str(row["revision"]), int(row["body"]), str(row["file"]), int(row["tri"]), float(row["unit_mm"]),
                     str(row["mode"]), None if dev is None else float(dev), None if pre is None else str(pre), bool(row["visible"]))


def load_manifest(meshes_dir: Path, diags: Diagnostics) -> list[MeshEntry] | None:
    meshes_dir = Path(meshes_dir)
    exp_path = meshes_dir / "export.json"
    try:
        exp = _read_json(exp_path)
        if not isinstance(exp, dict):
            raise ValueError("export.json")
        if exp.get("format") != "furdf.meshes" or exp.get("version") != 1:
            diags.error("E701", "", f"网格缓存的格式或版本不符：要 furdf.meshes 版本 1，实际是 {exp.get('format')} 版本 {exp.get('version')}", _HINT)
            return None
        if exp.get("complete") is not True:
            diags.error("E707", "", f"网格缓存没导完（{exp_path} 里 complete 不是真）", _HINT)
            return None
    except FileNotFoundError:
        diags.error("E707", "", f"找不到网格缓存的 export.json：{exp_path}", _HINT)
        return None
    except (OSError, ValueError):  # 含 UnicodeDecodeError、JSONDecodeError
        diags.error("E707", "", f"网格缓存的 export.json 读不了或内容不对：{exp_path}", _HINT)
        return None
    try:
        out = []
        for line in (meshes_dir / "manifest.jsonl").read_text(encoding="utf-8").splitlines():
            if line.strip():
                out.append(_entry(json.loads(line)))
    except (OSError, ValueError, KeyError, TypeError):
        diags.error("E707", "", f"网格缓存的 manifest.jsonl 读不了或有格式不对的行：{meshes_dir / 'manifest.jsonl'}", _HINT)
        return None
    return out


def check_cache(meshes_dir: Path, manifest: Sequence[MeshEntry], structure: Structure, mesh_max_dev_mm: float, diags: Diagnostics) -> bool:
    exp_path = Path(meshes_dir) / "export.json"
    try:
        fp = _read_json(exp_path)["fingerprint"]
    except (OSError, ValueError, KeyError, TypeError):
        diags.error("E707", "", f"网格缓存的 export.json 读不了：{exp_path}", _HINT)
        return False
    if fp != structure.document.fingerprint:
        diags.error("E703", "", "网格缓存和结构清单对不上（设计改过了，缓存是旧的）", _HINT)
        return False
    bad = [e.surface_deviation_mm for e in manifest if e.mode == "custom" and e.surface_deviation_mm is not None and e.surface_deviation_mm >= mesh_max_dev_mm]
    if bad:
        diags.error("E707", "", f"网格缓存精度不够：缓存的 Fusion 网格化偏差是 {max(bad):g} mm，配置的 mesh_max_dev_mm 是 {mesh_max_dev_mm:g} mm，前者必须更小",
                    "把 mesh_max_dev_mm 调大；或在 Fusion 里重新运行 Furdf，选「是（导出并构建）」，按现在的精度要求重新导网格")
        return False
    return True


def _label(structure: Structure, inst: int, body: int) -> str:
    comp = structure.component_of(inst)
    label = "/".join(structure.instances[inst].path) or comp.name
    return label if len(comp.bodies) == 1 else f"{label}（实体 {body}）"


def plan_meshes(structure: Structure, owner: dict[tuple[int, int], str], manifest: Sequence[MeshEntry],
                ground_targets: set[tuple[int, int]] | None, diags: Diagnostics) -> dict[str, list[MeshRef]]:
    by_key = {(e.key, e.body): e for e in manifest}
    out: dict[str, list[MeshRef]] = {}
    missing: list[str] = []
    hidden: list[str] = []
    failed: list[str] = []
    for inst_id, body in sorted(owner):
        inst = structure.instances[inst_id]
        e = by_key.get((structure.component_of(inst_id).key, body))
        if e is None:
            missing.append(_label(structure, inst_id, body))
        elif e.tri == 0:
            (failed if e.visible else hidden).append(_label(structure, inst_id, body))
        else:
            ground = ground_targets is None or (inst_id, body) in ground_targets
            c = structure.part_color(inst_id, body)
            kw = {"color": c} if "color" in MeshRef.__dataclass_fields__ else {}
            out.setdefault(owner[(inst_id, body)], []).append(MeshRef(e.key, body, e.file, e.unit_mm, inst.transform, inst.mirrored, inst.path, ground, **kw))
    if missing:
        diags.error("E707", "", f"网格缓存里缺 {len(missing)} 个实体的网格", _HINT, missing)
    if hidden or failed:
        why = "、".join(([f"隐藏 {len(hidden)} 个"] if hidden else []) + ([f"失败 {len(failed)} 个"] if failed else []))
        note = "隐藏的是实体自己的灯泡关着，按设定跳过；失败的是 Fusion 里导不出网格" if hidden and failed else \
            ("隐藏实体，按设定跳过" if hidden else "导出失败")
        diags.warn("W704", "", f"有实体没有网格，已跳过：{why}（{note}）", "导出失败的可以在 Fusion 里检查该实体，再在 Fusion 里重新运行 Furdf，选「是（导出并构建）」", hidden + failed)
    return out


def decimate_tolerance(mesh_max_dev_mm: float, entry: MeshEntry) -> tuple[float, bool]:
    if entry.mode == "custom" and entry.surface_deviation_mm is not None:
        return (mesh_max_dev_mm - entry.surface_deviation_mm, False)
    return (mesh_max_dev_mm, True)


def assign_colors(links: list[LinkModel]) -> None:
    n = 0
    for link in links:
        if link.frame_only or link.color is not None:
            continue
        link.color = PALETTE[n % len(PALETTE)] + (1.0,)
        n += 1

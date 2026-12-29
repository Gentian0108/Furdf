"""检查报告：把 plan / model / 网格 / FK 自查留下的中间文件汇成 report.json 和 report.md。纯标准库。

规则见计划 0 §9.18。出错补跑时，出错步骤及其后各步写的中间文件是上一次留下的，一律当作不存在。
Markdown 与摘要文本渲染见 report_md。
"""
from __future__ import annotations

import json
import math
import os
from datetime import datetime
from pathlib import Path

import furdf

from . import decomp, mjcf, mjcheck, model, urdf
from .diag import Diagnostics, FurdfError
from .report_md import (
    ACT_SOURCE, BASE_LABELS, LEVELS, LOOP_KIND_CN, MASS_LIST_MAX, MOTOR_FROM, NOT_BLENDER, NOT_REACHED, RELATIVE_NOTE,
    SITE_KIND_CN, WHEEL_KIND_CN, ZERO_REASONS, _claim_lines, _collision_lines, _dev_pair, _diag_lines, _dicts,
    _fk_lines, _ground_lines, _int, _isaac_lines, _joint_lines, _markdown, _mass_lines, _mesh_lines, _mirror_lines,
    _mujoco_lines, _num, _remind_lines, _sensor_lines, _shell_text, _tilde, render_report_md, summary_text,
)

__all__ = [
    "ACT_SOURCE", "BASE_LABELS", "BLENDER_FILES", "FILE_STEP", "HINTS", "LEVELS", "LOOP_KIND_CN", "MASS_LIST_MAX",
    "MOTOR_FROM", "NOT_BLENDER", "NOT_REACHED", "POSITIVE_ROT", "POSITIVE_TRANS", "RELATIVE_NOTE", "SITE_KIND_CN",
    "STEP_ORDER", "WHEEL_KIND_CN", "ZERO_REASONS", "_claim_lines", "_collision_lines", "_dev_pair", "_diag_lines",
    "_dicts", "_fk_lines", "_ground_lines", "_int", "_isaac_lines", "_joint_lines", "_markdown", "_mass_lines",
    "_mesh_lines", "_mirror_lines", "_mujoco_lines", "_name_table", "_new_diags", "_num", "_remind_lines",
    "_sensor_lines", "_shell_text", "_tilde", "build_report", "new_diagnostics", "overlap_diagnostics",
    "render_report_md", "summary_text", "write_report",
]

STEP_ORDER = ("plan", "mesh", "model", "urdf", "preview", "fk_check", "render", "overlap", "decompose", "mjcf", "web_preview", "mujoco_check", "report")  # 和 pipeline.STEP_ORDER 一致（报告在它前面，不能 import）
BLENDER_FILES = ("mesh_stats.json", "fk_check.json")
FILE_STEP = {"plan.json": "plan", "mesh_stats.json": "mesh", "model.json": "model", "fk_check.json": "fk_check", "overlap.json": "overlap", "decompose.json": "decompose", "mjcf.json": "mjcf", "isaac.json": "mjcf", "mujoco_check.json": "mujoco_check"}
HINTS = ["URDF 只能表达树，闭环机构要自己断开一个关节"]
POSITIVE_ROT = "从轴正方向看，逆时针为正"
POSITIVE_TRANS = "沿轴正方向为正"


# ---------------------------------------------------------------- 读中间文件

def _usable(name: str, failed_step: str | None) -> bool:
    """出错补跑时，出错步骤及其后各步的中间文件不算数。"""
    if failed_step is None or failed_step not in STEP_ORDER:
        return True
    return STEP_ORDER.index(FILE_STEP[name]) < STEP_ORDER.index(failed_step)


def _read_json(path: Path, new: Diagnostics) -> dict | None:
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        new.error("E701", "", f"{path.name} 读不了或不是 JSON：{e}", "删掉 cache/build 后重新构建")
        return None
    if not isinstance(data, dict):
        new.error("E701", "", f"{path.name} 不是 JSON 对象", "删掉 cache/build 后重新构建")
        return None
    return data


def _load(loader, path: Path, new: Diagnostics):
    if not path.is_file():
        return None
    try:
        return loader(path)
    except FurdfError as e:
        new.extend(e.diagnostics)
    except OSError as e:
        new.error("E702", "", f"读不了文件：{path}（{e.strerror}）")
    return None


def _hashable(v):
    return v if isinstance(v, (str, int, float, bool)) or v is None else str(v)


def _name_table(plan) -> dict:
    out: dict = {}
    if plan is None:
        return out
    bodies: dict = {}
    for refs in plan.meshes.values():
        for r in refs:
            bodies.setdefault(r.key, set()).add(r.body)
    for refs in plan.meshes.values():
        for r in refs:
            label = "/".join(r.instance_path)
            out.setdefault((r.key, r.body), f"{label}（实体 {r.body}）" if len(bodies[r.key]) > 1 else label)
    return out


# ---------------------------------------------------------------- 各节内容

def _joints(m) -> list[dict]:
    out = []
    for j in m.joints:
        rot = j.type in ("revolute", "continuous")
        prism = j.type == "prismatic"
        k = math.degrees(1.0) if rot else 1.0
        lim = None
        if j.limit is not None:
            lim = {"lower": j.limit.lower * k, "upper": j.limit.upper * k, "effort": j.limit.effort, "velocity": j.limit.velocity * k}
        out.append({"name": j.name, "type": j.type, "parent": j.parent, "child": j.child, "axis": None if j.axis is None else list(j.axis),
                    "positive": POSITIVE_ROT if rot else (POSITIVE_TRANS if prism else None),
                    "zero_offset": j.zero_offset * k, "zero_unit": "deg" if rot else ("mm" if prism else None),
                    "limit": lim, "placeholder": bool(j.limit.placeholder) if j.limit is not None else False,
                    "mimic": None if j.mimic is None else {"joint": j.mimic.joint, "multiplier": j.mimic.multiplier, "offset": j.mimic.offset},
                    "calibrated": j.calibrated, "notes": j.notes,
                    "anchor": {"axis": j.notes.get("axis_anchor"), "origin": j.notes.get("origin_anchor")}})
        if j.motor is not None:
            out[-1]["motor"] = {"model": j.motor.model, "effort": j.motor.effort, "velocity_deg_s": math.degrees(j.motor.velocity),
                                "effort_from": j.motor.effort_from, "velocity_from": j.motor.velocity_from}
        if j.damping is not None:
            out[-1]["damping"] = j.damping
        if j.friction is not None:
            out[-1]["friction"] = j.friction
    return out


def _motors(m) -> list[dict]:
    """用到的电机型号，一个型号一条，按第一次出现的关节排。"""
    out: dict = {}
    for j in m.joints:
        u = j.motor
        if u is not None:
            out.setdefault(u.model, {"model": u.model, "status": u.status, "armature_kg_m2": u.armature,
                                     "source": u.source, "armature_source": u.armature_source})
    return list(out.values())


def _claims(plan, stats: dict | None) -> dict:
    c = plan.claims
    tri = {}
    if stats is not None:
        tri = {x.get("name"): _int(x["tri"]) for x in _dicts(stats.get("links")) if isinstance(x.get("name"), str) and _num(x.get("tri")) is not None}
    return {"per_link": [{"link": k, "parts": n, "tri": tri.get(k)} for k, n in c.per_link.items()],
            "overridden": c.overridden, "spatial": c.spatial, "excluded": c.excluded, "zero_hit": c.zero_hit}


def _mesh(stats: dict | None, names: dict) -> dict | None:
    parts = _dicts(stats.get("parts")) if stats is not None else []
    if not parts:
        return None
    rows = []
    tri_in = tri_out = 0
    relative = False
    for p in parts:
        tri_in += _int(p.get("tri_in"))
        tri_out += _int(p.get("tri_out"))
        relative = relative or p.get("relative_only") is True
        key, body = _hashable(p.get("key")), _hashable(p.get("body"))
        rows.append({"name": names.get((key, body), str(key)), "key": key, "body": body,
                     "dev_max_mm": _num(p.get("dev_max_mm")) or 0.0, "dev_p99_mm": _num(p.get("dev_p99_mm")) or 0.0,
                     "tol_mm": _num(p.get("tol_mm")) or 0.0})
    ranked = sorted(rows, key=lambda r: -r["dev_max_mm"])
    return {"max_dev_mm": ranked[0]["dev_max_mm"], "relative_only": relative, "tri_in": tri_in, "tri_out": tri_out,
            "worst": ranked[:10], "over": [r for r in ranked if r["dev_max_mm"] > r["tol_mm"]]}


def _ground(m, stats: dict | None) -> dict | None:
    if m is None or m.ground_height_mm is None:
        return None
    h = float(m.ground_height_mm)
    near = []
    for p in _dicts(stats.get("lowest_parts")) if stats is not None else []:
        v = _num(p.get("height_mm"))
        path = p.get("instance_path")
        if v is not None:
            near.append({"name": "/".join(map(str, path)) if isinstance(path, list) else "", "body": _hashable(p.get("body")),
                         "clearance_mm": v - h})
    near.sort(key=lambda x: x["clearance_mm"])
    return {"height_mm": h, "nearest": near}


def _mirror(plan) -> dict:
    out = {}
    for link, refs in plan.meshes.items():
        n = sum(1 for r in refs if r.mirrored)
        if n:
            out[link] = n
    return out


def _fk(data: dict | None, stamps: dict) -> dict | None:
    if data is None:
        return None
    stale = False
    try:
        fk, ur = stamps["fk_check"]["at"], stamps["urdf"]["at"]
        stale = datetime.fromisoformat(fk) < datetime.fromisoformat(ur)
    except (KeyError, TypeError, ValueError):
        pass
    return dict(data, stale=stale)


def _new_diags(m, mesh, fk) -> Diagnostics:
    d = Diagnostics()
    if mesh is not None and mesh["over"]:
        over = mesh["over"]
        d.warn("W701", "", f"{len(over)} 个零件的网格偏差超过自己的容差（最大 {over[0]['dev_max_mm']:.4f} mm）",
               "把 [robot] 的 mesh_max_dev_mm 调大，或检查这些零件的曲面",
               ["{}（{} / {} mm）".format(o["name"], *_dev_pair(o["dev_max_mm"], o["tol_mm"])) for o in over])
    if m is not None:
        active = [j for j in m.joints if j.type != "fixed"]
        if active:
            d.info("I702", "", f"有 {len(active)} 个活动关节，需要有人发布关节状态", "运行时需要有程序给这些关节发送关节值",
                   [j.name for j in active if j.mimic is None])
    if fk is not None and fk.get("ok") is False:
        d.error("E710", "", f"URDF 和预览的自查没通过（网格最大差 {_num(fk.get('mesh_max_mm')) or 0.0:.4f} mm，阈值 {_num(fk.get('threshold')) or 0.0:g}）",
                "看 cache/build/fk_check.json 里哪个姿态、哪个 link 差得多",
                [str(x) for x in fk.get("problems", [])[:10]] if isinstance(fk.get("problems"), list) else ())
    return d


def overlap_diagnostics(data: dict) -> Diagnostics:
    """overlap.json 的穿插对 -> I803（相邻）/ W806（不相邻）。overlap 步骤和报告共用这一处措辞。"""
    d = Diagnostics()
    for p in _dicts(data.get("pairs") if isinstance(data, dict) else None):
        a, b, n = p.get("a"), p.get("b"), _int(p.get("tri_pairs"))
        if not isinstance(a, str) or not isinstance(b, str):
            continue
        msg = f"CAD 姿态下 {a} 和 {b} 的网格互相穿插（{n} 对三角形）"
        if p.get("adjacent") is True:
            d.info("I803", "", msg, "它们由关节直接相连，多半是装配本来就贴着；运动规划软件里可以把这一对设成不查碰撞")
        else:
            d.warn("W806", "", msg, "多半是零件认领错了，或模型本身有干涉；三角形对数很少时多是擦边，可以不管")
    return d


def _has_collision_links(plan) -> bool:
    return bool(plan is not None and plan.collision and (not any(plan.meshes.values()) or any(k.collision and plan.meshes.get(k.name) for k in plan.links)))


def _has_mesh_collision_links(plan) -> bool:
    if plan is None or not plan.collision:
        return False
    wheels = ({w["link"] for w in (plan.mujoco.get("wheels") or ()) if isinstance(w, dict) and isinstance(w.get("link"), str)}
              if isinstance(plan.mujoco, dict) else set())
    return bool(not any(plan.meshes.values())
                or any(k.collision and k.collision_shape == "mesh" and k.name not in wheels and plan.meshes.get(k.name) for k in plan.links))


def _parse_wheel_dicts(items) -> list[dict]:
    out: list[dict] = []
    for w in _dicts(items):
        if not isinstance(w.get("link"), str):
            continue
        row: dict = {
            "link": w["link"],
            "kind": w.get("kind") if isinstance(w.get("kind"), str) else "omni",
            "rollers": _int(w.get("rollers")) or 12,
            "radius_mm": _num(w.get("radius_mm")),
            "roller_angle_deg": _num(w.get("roller_angle_deg")) or 0.0,
        }
        if isinstance(w.get("joint"), str):
            row["joint"] = w["joint"]
        if _num(w.get("roller_radius_mm")) is not None:
            row["roller_radius_mm"] = _num(w.get("roller_radius_mm"))
        out.append(row)
    return out


def _wheel_rows(m, plan, mj_raw: dict | None, output_dir: Path) -> list[dict]:
    if plan is None or not isinstance(plan.mujoco, dict) or not plan.mujoco.get("enabled", True):
        return []
    if mj_raw is not None and isinstance(mj_raw.get("wheels"), list) and mj_raw["wheels"]:
        return _parse_wheel_dicts(mj_raw["wheels"])
    if m is not None:
        return mjcf.wheel_table(m, output_dir)
    return _parse_wheel_dicts(plan.mujoco.get("wheels"))


def _primitive_rows(plan, joints, output_dir: Path) -> list[dict]:
    if plan is None or not plan.collision:
        return []
    out: list[dict] = []
    for k in plan.links:
        if not k.collision or k.collision_shape in ("mesh", "none") or not plan.meshes.get(k.name):
            continue
        prim = urdf.fit_primitive_for_plan(plan, joints, k, output_dir)
        if prim is None:
            continue
        row: dict = {"link": k.name, "shape": prim.kind, "configured_shape": k.collision_shape}
        if prim.fallback_from:
            row["fallback_from"] = prim.fallback_from
        if prim.kind == "box":
            row["size_mm"] = [round(s * 1000.0, 4) for s in prim.size]
        elif prim.kind == "sphere":
            row["radius_mm"] = round(prim.size[0] * 1000.0, 4)
        elif prim.kind == "cylinder":
            row["radius_mm"] = round(prim.size[0] * 1000.0, 4)
            row["length_mm"] = round(prim.size[1] * 1000.0, 4)
        elif prim.kind == "capsule":
            r_mm, h_mm = prim.size[0] * 1000.0, prim.size[1] * 1000.0
            row["radius_mm"] = round(r_mm, 4)
            row["cylinder_length_mm"] = round(2.0 * h_mm, 4)
            row["total_length_mm"] = round(2.0 * (h_mm + r_mm), 4)
        out.append(row)
    return out


def _pose_rows(plan, joints) -> list[dict]:
    if plan is None or not getattr(plan, "poses", None):
        return []
    ordered = [p for p in plan.poses if p.default] + [p for p in plan.poses if not p.default]
    by_jn = {j.name: j for j in joints}
    out: list[dict] = []
    for idx, p in enumerate(ordered):
        jvals: dict[str, float] = {}
        for jname, v_int in p.joints.items():
            j = by_jn.get(jname)
            rot = j is not None and j.type in ("revolute", "continuous")
            jvals[jname] = round(math.degrees(v_int) if rot else float(v_int), 4)
        out.append({"keyframe": idx, "name": p.name, "default": p.default, "joints": jvals})
    return out


def _site_rows(links, joints) -> list[dict]:
    if not links:
        return []
    by_child = {j.child: j for j in joints}
    out: list[dict] = []
    for k in links:
        if getattr(k, "site_kind", None) is None:
            continue
        j = by_child.get(k.name)
        rad = k.site_radius_mm if k.site_radius_mm is not None else (15.0 if k.site_kind == "touch" else 5.0)
        xyz, rpy = j.origin.xyz_rpy() if j is not None else ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        out.append({
            "name": k.name,
            "parent": j.parent if j is not None else None,
            "kind": k.site_kind,
            "radius_mm": round(float(rad), 4),
            "xyz_mm": [round(float(c), 4) for c in xyz],
            "rpy_deg": [round(math.degrees(a), 4) for a in rpy],
            "cad_xyz_mm": [round(float(c), 4) for c in k.cad_frame.origin],
        })
    return out


def _loop_rows(plan) -> list[dict]:
    if plan is None or not getattr(plan, "loops", None):
        return []
    return [
        {"name": lp.name, "kind": lp.kind, "link1": lp.link1, "link2": lp.link2}
        for lp in plan.loops
    ]


def _isaac_summary(isaac_raw: dict | None, *, export_usd: bool = False, usd_file: str | None = None) -> dict | None:
    enabled = isaac_raw is not None and isaac_raw.get("enabled") is True
    if not enabled and not export_usd and usd_file is None:
        return None
    if not enabled:
        return {"enabled": False, "export_usd": bool(export_usd), "usd_file": usd_file, "files": [usd_file] if usd_file else []}
    files = [x for x in (isaac_raw.get("files") or ()) if isinstance(x, str)]
    if usd_file and usd_file not in files:
        files.append(usd_file)
    return {
        "enabled": True,
        "export_usd": bool(export_usd),
        "usd_file": usd_file,
        "isaac_lab_py": isaac_raw.get("isaac_lab_py") if isinstance(isaac_raw.get("isaac_lab_py"), str) else None,
        "urdf_filename": isaac_raw.get("urdf_filename") if isinstance(isaac_raw.get("urdf_filename"), str) else None,
        "sim2sim_json": isaac_raw.get("sim2sim_json") if isinstance(isaac_raw.get("sim2sim_json"), str) else None,
        "visual_mesh": isaac_raw.get("visual_mesh") if isinstance(isaac_raw.get("visual_mesh"), str) else "obj",
        "collider_type": isaac_raw.get("collider_type") if isinstance(isaac_raw.get("collider_type"), str) else None,
        "fix_base": bool(isaac_raw.get("fix_base", False)),
        "merge_fixed_joints": bool(isaac_raw.get("merge_fixed_joints", True)),
        "self_collisions": bool(isaac_raw.get("self_collisions", False)),
        "spawn_z_m": _num(isaac_raw.get("spawn_z_m")) or 0.0,
        "bfs_differs_from_dfs": bool(isaac_raw.get("bfs_differs_from_dfs", False)),
        "isaac_joints": [x for x in (isaac_raw.get("isaac_joints") or ()) if isinstance(x, str)],
        "mujoco_joints": [x for x in (isaac_raw.get("mujoco_joints") or ()) if isinstance(x, str)],
        "actuated_count": _int(isaac_raw.get("actuated_count")),
        "mimic_count": _int(isaac_raw.get("mimic_count")),
        "closed_loops_count": _int(isaac_raw.get("closed_loops_count")),
        "files": files,
    }


def _decompose_summary(dec_raw: dict | None, *, urdf_convex: bool = False) -> dict | None:
    if dec_raw is None:
        return None
    rows = [{"link": r["link"], "pieces": _int(r.get("pieces")), "dropped": _int(r.get("dropped")), "ratio": _num(r.get("ratio")), "cached": r.get("cached") is True}
            for r in _dicts(dec_raw.get("links")) if isinstance(r.get("link"), str)]
    rows.sort(key=lambda r: (r["ratio"] is None, -(r["ratio"] or 0.0)))
    py = dec_raw.get("python")
    pieces_total = sum(r["pieces"] for r in rows)
    out: dict = {
        "coacd_version": dec_raw.get("coacd_version") if isinstance(dec_raw.get("coacd_version"), str) else None,
        "python": _tilde(" ".join(x for x in py if isinstance(x, str))) if isinstance(py, list) and py else None,
        "threshold": _num(dec_raw.get("threshold")),
        "fat_threshold": _num(dec_raw.get("fat_threshold")),
        "seconds": _num(dec_raw.get("seconds")),
        "pieces_total": pieces_total,
        "links": rows,
    }
    mjx = dec_raw.get("mjx") is True
    raw_cap = dec_raw.get("max_hulls_per_link")
    cap = int(raw_cap) if isinstance(raw_cap, int) and not isinstance(raw_cap, bool) and raw_cap >= 1 else (decomp.MJX_DEFAULT_MAX_HULLS if mjx else None)
    if mjx or cap is not None:
        raw_tot = dec_raw.get("total_hulls")
        out["mjx"] = mjx
        out["max_hulls_per_link"] = cap
        out["total_hulls"] = int(raw_tot) if isinstance(raw_tot, int) and not isinstance(raw_tot, bool) else pieces_total
    if urdf_convex:
        out["urdf_collision"] = "convex"
    return out


def _collision(plan, ov_raw: dict | None, primitives: list[dict] | None = None,
               dec_summary: dict | None = None, *, urdf_convex: bool = False) -> dict | None:
    if plan is None:
        return None
    if not plan.collision:
        return {"enabled": False}
    out: dict = {"enabled": True, "links": sum(1 for k in plan.links if k.collision and plan.meshes.get(k.name)), "pairs": None}
    if urdf_convex:
        out["urdf_collision"] = "convex"
        if dec_summary is not None:
            out["decompose"] = dec_summary
    if primitives:
        out["primitives"] = primitives
    if ov_raw is not None:
        out["pairs"] = [p for p in _dicts(ov_raw.get("pairs")) if isinstance(p.get("a"), str) and isinstance(p.get("b"), str)]
        out["seconds"] = _num(ov_raw.get("seconds"))
    return out


def _mujoco(plan, mj_raw: dict | None, dec_summary: dict | None, chk_raw: dict | None,
            primitives: list[dict] | None = None, poses: list[dict] | None = None,
            wheels: list[dict] | None = None) -> dict | None:
    """报告里「MuJoCo」一节的数据。关掉输出时只有 enabled = false；三个中间文件的原样内容不进 report.json，只留要显示的字段。"""
    if plan is None:
        return None
    cfg = plan.mujoco if isinstance(plan.mujoco, dict) else {}
    if not cfg.get("enabled", True):
        return {"enabled": False}
    connects = [
        {"body1": c["body1"], "body2": c["body2"], "anchor_mm": [float(x) for x in c["anchor_mm"]]}
        for c in _dicts(cfg.get("connects"))
        if isinstance(c.get("body1"), str) and isinstance(c.get("body2"), str)
        and isinstance(c.get("anchor_mm"), (list, tuple)) and len(c["anchor_mm"]) == 3
        and all(_num(x) is not None for x in c["anchor_mm"])
    ]
    out: dict = {"enabled": True, "actuators_cfg": cfg.get("actuators", "auto"), "collision": _has_collision_links(plan),
                 "connects": connects, "wheels": list(wheels or ()), "mjcf": None, "decompose": dec_summary, "check": None}
    if dec_summary is not None and "mjx" in dec_summary:
        out["mjx"] = dec_summary["mjx"]
        out["max_hulls_per_link"] = dec_summary["max_hulls_per_link"]
        out["total_hulls"] = dec_summary["total_hulls"]
    if primitives:
        out["primitives"] = primitives
    if primitives or wheels:
        out["mesh_collision"] = _has_mesh_collision_links(plan)
    if poses:
        out["poses"] = poses
    if mj_raw is not None:
        out["mjcf"] = {k: mj_raw.get(k) for k in ("base", "base_reason", "floor_z_m", "floor_source")}
        out["mjcf"]["files"] = [x for x in mj_raw.get("files") or [] if isinstance(x, str)] if isinstance(mj_raw.get("files"), list) else []
        out["mjcf"]["obj_links"] = [x for x in mj_raw.get("obj_links") or [] if isinstance(x, str)] if isinstance(mj_raw.get("obj_links"), list) else []
        out["mjcf"]["min_mass_links"] = [x for x in mj_raw.get("min_mass_links") or [] if isinstance(x, str)] if isinstance(mj_raw.get("min_mass_links"), list) else []
        out["mjcf"]["actuators"] = _dicts(mj_raw.get("actuators"))
    if chk_raw is not None:
        diffs = [v for v in (chk_raw.get("box_diffs_mm") or {}).values() if isinstance(v, (int, float)) and not isinstance(v, bool)] \
            if isinstance(chk_raw.get("box_diffs_mm"), dict) else []
        py = chk_raw.get("python")
        out["check"] = {"status": chk_raw.get("status"), "mujoco_version": chk_raw.get("mujoco_version") if isinstance(chk_raw.get("mujoco_version"), str) else None,
                        "python": [x for x in py if isinstance(x, str)] if isinstance(py, list) else None,
                        "messages": [x for x in chk_raw.get("messages") or [] if isinstance(x, str)] if isinstance(chk_raw.get("messages"), list) else [],
                        "box_diff_max_mm": max(diffs, default=None),
                        "sim_seconds": _num((chk_raw.get("sim") or {}).get("seconds")) if isinstance(chk_raw.get("sim"), dict) else None,
                        "has_load": isinstance(chk_raw.get("sim_load"), dict) and bool(chk_raw["sim_load"]),
                        "has_default_pose": isinstance(chk_raw.get("sim_default_pose"), dict) and bool(chk_raw["sim_default_pose"]),
                        "tried": [x for x in chk_raw["tried"] if isinstance(x, str)] if isinstance(chk_raw.get("tried"), list) else None,
                        "prefer": chk_raw.get("prefer") if isinstance(chk_raw.get("prefer"), str) else None}
    return out


def _merge(*groups: list[dict]) -> list[dict]:
    seen, out = set(), []
    for g in groups:
        for x in g:
            key = (x["code"], x["where"], x["message"])
            if key not in seen:
                seen.add(key)
                out.append(x)
    return out


def build_report(build_dir: Path, output_dir: Path, run_diags: Diagnostics | None = None, failed_step: str | None = None) -> dict:
    build_dir, output_dir = Path(build_dir), Path(output_dir)
    new = Diagnostics()
    ok_file = {n: _usable(n, failed_step) for n in FILE_STEP}
    stamps = _read_json(build_dir / "stamps.json", Diagnostics()) or {}
    plan_file = _load(model.load_plan, build_dir / "plan.json", new) if ok_file["plan.json"] else None
    m = _load(model.load_model, build_dir / "model.json", new) if ok_file["model.json"] else None
    plan = m.plan if m is not None else plan_file
    stats = _read_json(build_dir / "mesh_stats.json", new) if ok_file["mesh_stats.json"] else None
    fk_raw = _read_json(build_dir / "fk_check.json", new) if ok_file["fk_check.json"] else None

    fk = _fk(fk_raw, stamps)
    mesh = _mesh(stats, _name_table(plan))
    base = plan.diagnostics.to_json() if plan is not None else []
    new.extend(_new_diags(m, mesh, fk))
    want_ov = ok_file["overlap.json"] and not (plan is not None and not plan.collision)
    ov_raw = _read_json(build_dir / "overlap.json", new) if want_ov else None
    ov = overlap_diagnostics(ov_raw).to_json() if ov_raw is not None else []
    want_mj = plan is not None and bool(plan.mujoco.get("enabled", True))
    want_isaac = bool(plan is not None and isinstance(getattr(plan, "isaac", None), dict) and plan.isaac.get("enabled", False))
    urdf_convex = bool(plan is not None and plan.collision and getattr(plan, "urdf_collision", "visual") == "convex")
    mj_raw = _read_json(build_dir / "mjcf.json", new) if want_mj and ok_file["mjcf.json"] else None
    isaac_raw = _read_json(build_dir / "isaac.json", new) if want_isaac and ok_file["isaac.json"] else None
    chk_raw = _read_json(build_dir / "mujoco_check.json", new) if want_mj and ok_file["mujoco_check.json"] else None
    want_dec = (want_mj or urdf_convex) and _has_collision_links(plan) and ok_file["decompose.json"]
    dec_raw = _read_json(build_dir / "decompose.json", new) if want_dec else None
    dec_summary = _decompose_summary(dec_raw, urdf_convex=urdf_convex)
    mj_diags = [*(mj_raw.get("diagnostics") or [] if mj_raw is not None and isinstance(mj_raw.get("diagnostics"), list) else []),
                *(isaac_raw.get("diagnostics") or [] if isaac_raw is not None and isinstance(isaac_raw.get("diagnostics"), list) else []),
                *(mjcheck.mujoco_diagnostics(chk_raw).to_json() if chk_raw is not None else []),
                *(decomp.decompose_diagnostics(dec_raw).to_json() if dec_raw is not None else [])]
    mj_diags = [x for x in mj_diags if isinstance(x, dict) and all(isinstance(x.get(k), str) for k in ("level", "code", "where", "message"))]
    diags = _merge(base, new.to_json(), run_diags.to_json() if run_diags is not None else [], ov, mj_diags)
    counts = {lv: sum(1 for x in diags if x["level"] == lv) for lv in ("error", "warning", "info")}
    sensors = None
    if m is not None:
        checks = plan.sensor_checks
        by_child = {j.child: j.parent for j in m.joints}
        sensors = [
            {
                "name": k.name,
                "sensor_type": k.sensor_type,
                "parent": by_child.get(k.name),
                "part": getattr(k, "sensor_part", None),
                "shell": (
                    next((c for c in checks if isinstance(c, dict) and c.get("sensor") == k.name), None)
                    if k.sensor_type
                    else None
                ),
            }
            for k in m.links
            if k.sensor_type or getattr(k, "is_sensor", False)
        ]
    renders_dir = output_dir / "renders"
    renders = sorted(p.name for p in renders_dir.glob("*.png")) if renders_dir.is_dir() else []
    wp_ok = failed_step is None or failed_step not in STEP_ORDER or STEP_ORDER.index("web_preview") < STEP_ORDER.index(failed_step)
    web_preview = f"{plan.robot}_preview.html" if (wp_ok and plan is not None and plan.robot and (output_dir / f"{plan.robot}_preview.html").is_file()) else None
    export_usd_cfg = bool(plan is not None and isinstance(getattr(plan, "isaac", None), dict) and plan.isaac.get("export_usd", False))
    pv_ok = failed_step is None or failed_step not in STEP_ORDER or STEP_ORDER.index("preview") < STEP_ORDER.index(failed_step)
    usd_file = f"{plan.robot}.usdc" if (pv_ok and export_usd_cfg and plan is not None and plan.robot and (output_dir / f"{plan.robot}.usdc").is_file()) else None
    motors = _motors(m) if m is not None else []
    links_for_meta = m.links if m is not None else (plan.links if plan is not None else [])
    joints_for_meta = m.joints if m is not None else (plan.joints if plan is not None else [])
    prims = _primitive_rows(plan, joints_for_meta, output_dir)
    poses = _pose_rows(plan, joints_for_meta)
    sites = _site_rows(links_for_meta, joints_for_meta)
    loops = _loop_rows(plan)
    isaac_rep = _isaac_summary(isaac_raw, export_usd=export_usd_cfg, usd_file=usd_file)
    wheels = _wheel_rows(m, plan, mj_raw, output_dir)
    return {
        "format": "furdf.report", "version": 1,
        "robot": plan.robot if plan is not None else None,
        "generated": datetime.now().isoformat(timespec="seconds"), "tool_version": furdf.__version__,
        "ok": failed_step is None and counts["error"] == 0 and (fk is None or fk.get("ok") is not False),
        "failed_step": failed_step, "counts": counts, "diagnostics": diags,
        "steps": {n: (stamps.get(n) or {}).get("at") if isinstance(stamps.get(n), dict) else None for n in STEP_ORDER},
        "fk_check": fk,
        "claims": _claims(plan, stats) if plan is not None else None,
        "joints": _joints(m) if m is not None else None,
        **({"motors": motors} if motors else {}),
        "sensors": sensors,
        **({"sites": sites} if sites else {}),
        "calib": plan.calib_diffs if plan is not None else None,
        "mesh": mesh, "ground": _ground(m, stats),
        "collision": _collision(plan, ov_raw, prims, dec_summary if urdf_convex else None, urdf_convex=urdf_convex),
        "mujoco": _mujoco(plan, mj_raw, dec_summary if want_mj else None, chk_raw, prims, poses, wheels),
        **({"isaac": isaac_rep} if isaac_rep is not None else {}),
        "mirror": _mirror(plan) if plan is not None else None,
        **({"loops": loops} if loops else {}),
        "mass": (plan.mass_report or None) if plan is not None else None, "hints": list(HINTS),
        "renders": renders,
        "web_preview": web_preview,
        "output_dir": str(output_dir),
        "_new": new.to_json(),
    }


def new_diagnostics(report: dict) -> Diagnostics:
    """本次报告新记的问题（W701、I702、E710，以及读不了中间文件的 E701 / E702），给 report 步骤并进 ctx.diags。"""
    return Diagnostics.from_json(report.get("_new", []))


def _atomic(path: Path, text: str) -> None:
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def _hidden(value):
    """报告内容里每个字符串的家目录都换成 ~，返回新的一份，原来的不动。"""
    if isinstance(value, str):
        return mjcheck.hide_home(value)
    if isinstance(value, dict):
        return {_hidden(k): _hidden(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_hidden(v) for v in value]
    return value


def write_report(report: dict, output_dir: Path) -> None:
    """写 report.json 和 report.md。文件可能发给别人看，里面的家目录写成 ~（用户名不进报告）。"""
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    body = {k: v for k, v in report.items() if not k.startswith("_")}
    _atomic(output_dir / "report.json", json.dumps(_hidden(body), ensure_ascii=False, indent=1) + "\n")
    _atomic(output_dir / "report.md", mjcheck.hide_home(_markdown(report)))

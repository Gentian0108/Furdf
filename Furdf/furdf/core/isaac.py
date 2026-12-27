"""生成 NVIDIA Isaac Lab 关节配置（<robot>_isaac_lab.py）与 Sim2Sim 关节序映射（<robot>_sim2sim.json）。纯标准库。"""
from __future__ import annotations

from collections import deque
from collections.abc import Mapping
from dataclasses import replace
import json
import math
import os
from pathlib import Path
import re
from typing import Any

import furdf

from . import mjcf
from .diag import Diagnostics
from .model import JointModel, LinkModel, RobotModel
from .tree import mimic_gain
from .urdf import MM, _fmt, _is_rot
from .vec import Frame, Vec, sub

__all__ = [
    "articulation_spec", "closed_loops_spec", "frame_quat_wxyz", "isaac_actuator_groups", "isaac_enabled",
    "isaac_joints", "isaac_lab_py", "isaac_output_paths", "mimic_joints", "mujoco_joints",
    "preserved_frame_offsets", "sim2sim_json_text", "sim2sim_map", "write_isaac",
]


def _clean_float(v: float, digits: int = 12) -> float:
    if not math.isfinite(v) or abs(v) < 1e-15:
        return 0.0
    r = round(float(v), digits)
    return 0.0 if r == 0.0 else r


def _sig_float(v: float) -> float:
    if not math.isfinite(v) or abs(v) < 1e-15:
        return 0.0
    r = float(_fmt("%.8g", float(v)))
    return 0.0 if r == 0.0 else r


def _ident(raw: str, fallback: str = "actuator") -> str:
    s = re.sub(r"[^a-z0-9_]+", "_", raw.lower()).strip("_")
    if not s:
        return fallback
    return f"_{s}" if s[0].isdigit() else s


def _robot_const_ident(raw: str) -> str:
    s = re.sub(r"[^A-Za-z0-9_]+", "_", raw).strip("_").upper()
    if not s:
        return "ROBOT"
    return f"ROBOT_{s}" if s[0].isdigit() else s


def _isaac_cfg(model: RobotModel) -> dict[str, Any]:
    raw = getattr(model.plan, "isaac", None)
    return dict(raw) if isinstance(raw, Mapping) else {}


def isaac_enabled(model: RobotModel) -> bool:
    return bool(_isaac_cfg(model).get("enabled", False))


def isaac_output_paths(robot: str, output_dir: Path) -> tuple[Path, Path]:
    out = Path(output_dir)
    return out / f"{robot}_isaac_lab.py", out / f"{robot}_sim2sim.json"


def _merge_fixed_flag(model: RobotModel, override: bool | None = None) -> bool:
    return override if isinstance(override, bool) else bool(_isaac_cfg(model).get("merge_fixed_joints", True))


def _kids_by_parent(model: RobotModel) -> dict[str, list[JointModel]]:
    out: dict[str, list[JointModel]] = {}
    for j in model.joints:
        out.setdefault(j.parent, []).append(j)
    return out


def mujoco_joints(model: RobotModel) -> list[JointModel]:
    """MuJoCo <worldbody> 深度优先递归顺序下的全部活动关节（与 MJCF qpos 顺序一致）。"""
    kids = _kids_by_parent(model)
    out: list[JointModel] = []
    seen: set[str] = set()

    def walk(link_name: str) -> None:
        if link_name in seen:
            return
        seen.add(link_name)
        for j in kids.get(link_name, ()):
            if j.type != "fixed":
                out.append(j)
            walk(j.child)

    if model.root:
        walk(model.root)
    return out


def isaac_joints(model: RobotModel, *, merge_fixed_joints: bool | None = None) -> list[JointModel]:
    """USD / PhysX 广度优先（按层并保持同层兄弟声明序）遍历下的全部活动关节。"""
    if not model.root:
        return []
    kids = _kids_by_parent(model)
    merge_fixed = _merge_fixed_flag(model, merge_fixed_joints)
    out: list[JointModel] = []
    if not merge_fixed:
        queue: deque[str] = deque([model.root])
        seen = {model.root}
        while queue:
            link_name = queue.popleft()
            for j in kids.get(link_name, ()):
                if j.type != "fixed":
                    out.append(j)
                if j.child not in seen:
                    seen.add(j.child)
                    queue.append(j.child)
        return out

    def direct_movable(link_name: str, visited: set[str]) -> list[JointModel]:
        found: list[JointModel] = []
        for j in kids.get(link_name, ()):
            if j.child in visited:
                continue
            visited.add(j.child)
            if j.type == "fixed":
                found.extend(direct_movable(j.child, visited))
            else:
                found.append(j)
        return found

    body_queue: deque[str] = deque([model.root])
    seen_bodies = {model.root}
    while body_queue:
        body = body_queue.popleft()
        for j in direct_movable(body, {body}):
            out.append(j)
            if j.child not in seen_bodies:
                seen_bodies.add(j.child)
                body_queue.append(j.child)
    return out


def frame_quat_wxyz(fr: Frame) -> tuple[float, float, float, float]:
    """正交右手坐标系 Frame 转单位四元数 (w, x, y, z)，规范化符号使首个非零分量为正。"""
    r00, r10, r20 = fr.x
    r01, r11, r21 = fr.y
    r02, r12, r22 = fr.z
    tr = r00 + r11 + r22
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        w, qx, qy, qz = 0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s
    elif r00 > r11 and r00 > r22:
        s = math.sqrt(max(0.0, 1.0 + r00 - r11 - r22)) * 2.0
        w, qx, qy, qz = (r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s
    elif r11 > r22:
        s = math.sqrt(max(0.0, 1.0 + r11 - r00 - r22)) * 2.0
        w, qx, qy, qz = (r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s
    else:
        s = math.sqrt(max(0.0, 1.0 + r22 - r00 - r11)) * 2.0
        w, qx, qy, qz = (r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s
    n = math.sqrt(w * w + qx * qx + qy * qy + qz * qz)
    if n <= 0.0:
        return (1.0, 0.0, 0.0, 0.0)
    w, qx, qy, qz = w / n, qx / n, qy / n, qz / n
    for c in (w, qx, qy, qz):
        if abs(c) > 1e-12:
            if c < 0.0:
                w, qx, qy, qz = -w, -qx, -qy, -qz
            break
    return (_clean_float(w), _clean_float(qx), _clean_float(qy), _clean_float(qz))


def _mimic_si(j: JointModel, by_name: Mapping[str, JointModel]) -> tuple[str, float, float] | None:
    m = j.mimic
    if m is None:
        return None
    master = by_name.get(m.joint)
    mult = (
        float(m.multiplier)
        if master is None
        else mimic_gain(j, master) * (1.0 if _is_rot(j) else MM) / (1.0 if _is_rot(master) else MM)
    )
    off = float(m.offset) if _is_rot(j) else float(m.offset) * MM
    return m.joint, _clean_float(mult), _clean_float(off)


def mimic_joints(model: RobotModel) -> dict[str, dict[str, Any]]:
    """全部 mimic 从动关节在国际单位制（rad / m）下的耦合系数表。"""
    by_name = {j.name: j for j in model.joints}
    out: dict[str, dict[str, Any]] = {}
    for j in isaac_joints(model):
        info = _mimic_si(j, by_name)
        if info is not None:
            out[j.name] = {"parent": info[0], "multiplier": info[1], "offset": info[2]}
    return out


def preserved_frame_offsets(model: RobotModel) -> dict[str, dict[str, Any]]:
    """计算每个传感器与 [[site]] 相对最近未合并祖先刚体（root 或非 fixed 关节子 link）的精确刚体变换。"""
    by_child = {j.child: j for j in model.joints}
    out: dict[str, dict[str, Any]] = {}
    for k in model.links:
        if k.site_kind is not None:
            kind = f"site:{k.site_kind}"
        elif k.is_sensor or k.sensor_type is not None or k.is_imu:
            kind = "sensor"
        else:
            continue
        rel = Frame.identity()
        cur = k.name
        seen = {cur}
        while cur != model.root and cur in by_child and by_child[cur].type == "fixed":
            j = by_child[cur]
            o = j.origin.origin
            rel = Frame((o[0] * MM, o[1] * MM, o[2] * MM), j.origin.x, j.origin.y, j.origin.z).compose(rel)
            if j.parent in seen:
                break
            seen.add(j.parent)
            cur = j.parent
        xyz, rpy = rel.xyz_rpy()
        out[k.name] = {
            "parent_body": cur,
            "kind": kind,
            "pos_m": [_clean_float(c) for c in xyz],
            "quat_wxyz": list(frame_quat_wxyz(rel)),
            "rpy_rad": [_clean_float(c) for c in rpy],
        }
    return out


def _actuator_source_model(model: RobotModel) -> RobotModel:
    if model.plan.mujoco.get("actuators", "auto") != "none":
        return model
    return replace(model, plan=replace(model.plan, mujoco={**model.plan.mujoco, "actuators": "auto"}))


def _joint_limits_si(j: JointModel, row: Mapping[str, Any] | None) -> tuple[float | None, float | None]:
    rot = _is_rot(j)
    if j.motor is not None:
        return _sig_float(j.motor.effort), _sig_float(j.motor.velocity if rot else j.motor.velocity * MM)
    if j.limit is not None:
        return _sig_float(j.limit.effort), _sig_float(j.limit.velocity if rot else j.limit.velocity * MM)
    fr = row.get("forcerange") if row is not None else None
    cr = row.get("ctrlrange") if row is not None else None
    eff = _sig_float(abs(fr[1])) if isinstance(fr, (list, tuple)) and len(fr) == 2 else None
    vel = (
        _sig_float(abs(cr[1]))
        if row is not None and row.get("kind") == "velocity" and isinstance(cr, (list, tuple)) and len(cr) == 2
        else None
    )
    return eff, vel


def _active_joint_drive(j: JointModel, rows_by_joint: Mapping[str, Mapping[str, Any]], arms: Mapping[str, float]) -> dict[str, Any]:
    row = rows_by_joint.get(j.name)
    kind = str(row["kind"]) if row is not None else ("velocity" if j.type == "continuous" else "position")
    kp = 0.0 if kind == "velocity" else (_sig_float(float(row["kp"])) if row is not None and row.get("kp") is not None else 0.0)
    kv = _sig_float(float(row["kv"])) if row is not None and row.get("kv") is not None else 0.0
    eff, vel = _joint_limits_si(j, row)
    return {
        "control_mode": "velocity" if kind == "velocity" else "position",
        "stiffness": kp,
        "damping": kv,
        "effort_limit_sim": eff,
        "velocity_limit_sim": vel,
        "armature": _sig_float(arms.get(j.name, 0.0)),
        "motor_model": j.motor.model if j.motor is not None else None,
    }


def _unique_group_name(base: str, first_joint: str, taken: set[str]) -> str:
    cand = base if base != "mimic_passive" else f"{base}_act"
    if cand not in taken:
        taken.add(cand)
        return cand
    with_joint = f"{cand}_{_ident(first_joint, 'j')}"
    if with_joint != "mimic_passive" and with_joint not in taken:
        taken.add(with_joint)
        return with_joint
    idx = 2
    while f"{cand}_{idx}" in taken or f"{cand}_{idx}" == "mimic_passive":
        idx += 1
    taken.add(f"{cand}_{idx}")
    return f"{cand}_{idx}"


def _rows_and_armatures(model: RobotModel, diags: Diagnostics | None) -> tuple[dict[str, Mapping[str, Any]], dict[str, float]]:
    src = _actuator_source_model(model)
    rows = mjcf.actuator_table(src, Diagnostics() if diags is None else diags)
    rows_by_joint = {r["joint"]: r for r in rows if isinstance(r.get("joint"), str)}
    arms = dict(mjcf.joint_armature(src))
    for jn, val in mjcf.motor_armature(src).items():
        arms[jn] = arms.get(jn, 0.0) + val
    return rows_by_joint, arms


def isaac_actuator_groups(model: RobotModel, diags: Diagnostics | None = None) -> dict[str, dict[str, Any]]:
    """按物理参数与电机型号聚合主动关节执行器组，并将 mimic 从动关节隔离到零刚度零阻尼的 mimic_passive 组。"""
    rows_by_joint, arms = _rows_and_armatures(model, diags)
    buckets: dict[tuple[Any, ...], dict[str, Any]] = {}
    mimic_names: list[str] = []
    for j in isaac_joints(model):
        if j.mimic is not None:
            mimic_names.append(j.name)
            continue
        drv = _active_joint_drive(j, rows_by_joint, arms)
        key = (drv["control_mode"], drv["stiffness"], drv["damping"], drv["effort_limit_sim"],
               drv["velocity_limit_sim"], drv["armature"], drv["motor_model"])
        if key not in buckets:
            buckets[key] = {**drv, "joint_names_expr": [j.name]}
        else:
            buckets[key]["joint_names_expr"].append(j.name)

    taken: set[str] = set()
    groups: dict[str, dict[str, Any]] = {}
    for entry in buckets.values():
        j0 = entry["joint_names_expr"][0]
        mname = entry["motor_model"]
        base = _ident(mname) if isinstance(mname, str) and mname else f"{_ident(j0, 'joint')}_act"
        groups[_unique_group_name(base, j0, taken)] = {
            "joint_names_expr": list(entry["joint_names_expr"]),
            "control_mode": entry["control_mode"],
            "stiffness": entry["stiffness"],
            "damping": entry["damping"],
            "effort_limit_sim": entry["effort_limit_sim"],
            "velocity_limit_sim": entry["velocity_limit_sim"],
            "armature": entry["armature"],
            "motor_model": mname,
        }
    if mimic_names:
        groups["mimic_passive"] = {
            "joint_names_expr": mimic_names, "control_mode": "passive_mimic",
            "stiffness": 0.0, "damping": 0.0, "effort_limit_sim": None,
            "velocity_limit_sim": None, "armature": 0.0, "motor_model": None,
        }
    return groups


def _default_pose_si(model: RobotModel) -> tuple[bool, dict[str, float]]:
    default_pose = next((p for p in model.plan.poses if p.default), None)
    by_name = {j.name: j for j in model.joints}
    if default_pose is not None:
        q_int = mjcf.pose_joint_values(model, default_pose)
        return True, {
            j.name: _clean_float(q_int.get(j.name, 0.0) if _is_rot(j) else q_int.get(j.name, 0.0) * MM)
            for j in isaac_joints(model)
        }
    return False, {j.name: (0.0 if (info := _mimic_si(j, by_name)) is None else info[2]) for j in isaac_joints(model)}


def _get_field(obj: Any, *names: str) -> Any:
    for n in names:
        val = obj.get(n) if isinstance(obj, Mapping) else getattr(obj, n, None)
        if val is not None:
            return val
    return None


def _vec3_float(raw: Any, scale: float = 1.0) -> list[float] | None:
    if not isinstance(raw, (list, tuple)) or len(raw) != 3:
        return None
    return [_clean_float(float(c) * scale) for c in raw]


def _cad_point_to_local_m(pt_mm: Vec, link: LinkModel | None) -> list[float]:
    loc_mm = pt_mm if link is None else link.cad_frame._local(sub(pt_mm, link.cad_frame.origin))
    return [_clean_float(c * MM) for c in loc_mm]


def _cad_axis_to_local(axis_cad: Vec, link: LinkModel | None) -> list[float]:
    loc = axis_cad if link is None else link.cad_frame._local(axis_cad)
    return [_clean_float(c) for c in loc]


def closed_loops_spec(model: RobotModel) -> list[dict[str, Any]]:
    """序列化 [[loop]] 闭环几何约束元数据（局部锚点单位为米），供 PhysX 闭环关节装配使用。"""
    raw_loops = getattr(model.plan, "loops", None) or ()
    links_map = {k.name: k for k in model.links}
    out: list[dict[str, Any]] = []
    for idx, lp in enumerate(raw_loops):
        name = str(_get_field(lp, "name") or f"loop_{idx + 1}")
        kind = str(_get_field(lp, "kind") or "connect")
        link1, link2 = str(_get_field(lp, "link1", "body1") or ""), str(_get_field(lp, "link2", "body2") or "")
        lk1, lk2 = links_map.get(link1), links_map.get(link2)

        anc1 = _vec3_float(_get_field(lp, "local_anchor1_m", "anchor1_m")) or _vec3_float(_get_field(lp, "local_anchor1_mm"), MM)
        if anc1 is None:
            cad1 = _vec3_float(_get_field(lp, "anchor1_mm", "anchor_mm"))
            anc1 = _cad_point_to_local_m((cad1[0], cad1[1], cad1[2]), lk1) if cad1 is not None else [0.0, 0.0, 0.0]

        anc2 = _vec3_float(_get_field(lp, "local_anchor2_m", "anchor2_m")) or _vec3_float(_get_field(lp, "local_anchor2_mm"), MM)
        if anc2 is None:
            cad2 = _vec3_float(_get_field(lp, "anchor2_mm", "anchor1_mm", "anchor_mm"))
            anc2 = _cad_point_to_local_m((cad2[0], cad2[1], cad2[2]), lk2) if cad2 is not None else [0.0, 0.0, 0.0]

        ax_cad = _vec3_float(_get_field(lp, "axis_cad"))
        ax1 = _vec3_float(_get_field(lp, "local_axis1", "axis1", "axis"))
        if ax1 is None and ax_cad is not None:
            ax1 = _cad_axis_to_local((ax_cad[0], ax_cad[1], ax_cad[2]), lk1)
        ax2 = _vec3_float(_get_field(lp, "local_axis2", "axis2"))
        if ax2 is None and ax_cad is not None:
            ax2 = _cad_axis_to_local((ax_cad[0], ax_cad[1], ax_cad[2]), lk2)
        if ax2 is None and ax1 is not None:
            ax2 = list(ax1)

        entry: dict[str, Any] = {
            "name": name, "kind": kind, "link1": link1, "link2": link2,
            "local_anchor1_m": anc1, "local_anchor2_m": anc2,
            "local_axis1": ax1, "local_axis2": ax2, "axis": ax1,
        }
        solref = _get_field(lp, "solref")
        if isinstance(solref, (list, tuple)) and len(solref) == 2:
            entry["solref"] = [_clean_float(float(solref[0])), _clean_float(float(solref[1]))]
        out.append(entry)
    return out


def _perm_pair(isaac_names: list[str], mujoco_names: list[str]) -> tuple[list[int], list[int]]:
    isaac_idx = {n: i for i, n in enumerate(isaac_names)}
    mujoco_idx = {n: i for i, n in enumerate(mujoco_names)}
    return [isaac_idx[n] for n in mujoco_names], [mujoco_idx[n] for n in isaac_names]


def sim2sim_map(model: RobotModel, *, diags: Diagnostics | None = None) -> dict[str, Any]:
    """构建 Isaac (PhysX BFS) 与 MuJoCo (DFS) 之间的双向关节序映射及完整关节物理元数据表。"""
    merge_fixed = _merge_fixed_flag(model)
    bfs = isaac_joints(model, merge_fixed_joints=merge_fixed)
    dfs = mujoco_joints(model)
    isaac_all, mujoco_all = [j.name for j in bfs], [j.name for j in dfs]
    i2m_all, m2i_all = _perm_pair(isaac_all, mujoco_all)
    isaac_act, mujoco_act = [j.name for j in bfs if j.mimic is None], [j.name for j in dfs if j.mimic is None]
    i2m_act, m2i_act = _perm_pair(isaac_act, mujoco_act)

    rows_by_joint, arms = _rows_and_armatures(model, diags)
    by_name = {j.name: j for j in model.joints}
    _has_pose, default_q = _default_pose_si(model)
    mj_idx_map = {n: i for i, n in enumerate(mujoco_all)}

    joint_table: list[dict[str, Any]] = []
    for isaac_idx, j in enumerate(bfs):
        scale = 1.0 if _is_rot(j) else MM
        lower = None if j.type == "continuous" or j.limit is None else _clean_float(j.limit.lower * scale)
        upper = None if j.type == "continuous" or j.limit is None else _clean_float(j.limit.upper * scale)
        mimic_info = _mimic_si(j, by_name)
        if mimic_info is not None:
            m_parent, m_mult, m_off = mimic_info
            eff, vel = _joint_limits_si(j, None)
            kp, kv, arm, ctrl_mode, motor_model = 0.0, 0.0, 0.0, "passive_mimic", None
        else:
            m_parent, m_mult, m_off = None, None, None
            drv = _active_joint_drive(j, rows_by_joint, arms)
            eff, vel = drv["effort_limit_sim"], drv["velocity_limit_sim"]
            kp, kv, arm = drv["stiffness"], drv["damping"], drv["armature"]
            ctrl_mode, motor_model = drv["control_mode"], drv["motor_model"]
        joint_table.append({
            "name": j.name, "type": j.type, "isaac_index": isaac_idx, "mujoco_index": mj_idx_map[j.name],
            "is_mimic": mimic_info is not None, "mimic_parent": m_parent,
            "mimic_multiplier": m_mult, "mimic_offset": m_off,
            "lower_rad_or_m": lower, "upper_rad_or_m": upper, "default_pos_rad_or_m": default_q.get(j.name, 0.0),
            "effort_limit": eff, "velocity_limit": vel, "kp": kp, "kv": kv, "armature": arm,
            "control_mode": ctrl_mode, "motor_model": motor_model,
        })

    return {
        "format": "furdf.sim2sim", "version": 1, "robot": model.plan.robot, "root_link": model.root,
        "base_kind": mjcf.base_kind(model)[0], "merge_fixed_joints": merge_fixed,
        "isaac_joints": isaac_all, "mujoco_joints": mujoco_all,
        "isaac_to_mujoco": i2m_all, "mujoco_to_isaac": m2i_all,
        "all_dof": {
            "count": len(isaac_all), "isaac_joints": isaac_all, "mujoco_joints": mujoco_all,
            "isaac_to_mujoco": i2m_all, "mujoco_to_isaac": m2i_all,
        },
        "actuated_dof": {
            "count": len(isaac_act), "isaac_joints": isaac_act, "mujoco_joints": mujoco_act,
            "isaac_to_mujoco": i2m_act, "mujoco_to_isaac": m2i_act,
        },
        "joints": joint_table,
        "mimic_joints": mimic_joints(model),
        "preserved_frames": preserved_frame_offsets(model),
        "closed_loops": closed_loops_spec(model),
    }


def articulation_spec(model: RobotModel, output_dir: Path | None = None, *, urdf_filename: str | None = None) -> dict[str, Any]:
    """生成 Isaac Lab ArticulationCfg 所需的顶层装配参数表。"""
    icfg = _isaac_cfg(model)
    robot = model.plan.robot
    raw_fb = icfg.get("fix_base")
    fix_base = raw_fb if isinstance(raw_fb, bool) else (mjcf.base_kind(model)[0] == "fixed")
    visual_mesh = str(icfg.get("visual_mesh", "obj"))
    if urdf_filename is not None:
        chosen_urdf = urdf_filename
    elif visual_mesh == "obj" and output_dir is not None and (Path(output_dir) / f"{robot}_isaac.urdf").is_file():
        chosen_urdf = f"{robot}_isaac.urdf"
    else:
        chosen_urdf = f"{robot}.urdf"
    collider_type = "convex_hull" if getattr(model.plan, "urdf_collision", "visual") == "convex" else "convex_decomposition"
    boxes = mjcf.link_boxes(model, Path(output_dir)) if output_dir is not None else {}
    spawn_z_m = _clean_float(max(0.0, -mjcf.floor_height_m(model, boxes)[0]))
    has_pose, default_q = _default_pose_si(model)
    return {
        "robot": robot, "root_link": model.root, "urdf_filename": chosen_urdf, "visual_mesh": visual_mesh,
        "fix_base": fix_base, "merge_fixed_joints": bool(icfg.get("merge_fixed_joints", True)),
        "self_collisions": bool(icfg.get("self_collisions", False)), "collider_type": collider_type,
        "spawn_z_m": spawn_z_m, "init_joint_pos": default_q if has_pose else {},
    }


def _py_literal(val: Any, indent: int = 0) -> str:
    if val is None or isinstance(val, (bool, int)):
        return repr(val)
    if isinstance(val, float):
        return repr(_clean_float(val))
    if isinstance(val, str):
        return repr(val)
    pad, inner = " " * indent, " " * (indent + 4)
    if isinstance(val, (list, tuple)):
        if not val:
            return "[]"
        if all(x is None or isinstance(x, (bool, int, float, str)) for x in val):
            inline = "[" + ", ".join(_py_literal(x) for x in val) + "]"
            if len(inline) + indent <= 96:
                return inline
        return "[\n" + "\n".join(f"{inner}{_py_literal(x, indent + 4)}," for x in val) + f"\n{pad}]"
    if isinstance(val, Mapping):
        if not val:
            return "{}"
        return "{\n" + "\n".join(f"{inner}{repr(str(k))}: {_py_literal(v, indent + 4)}," for k, v in val.items()) + f"\n{pad}}}"
    return repr(val)


def isaac_lab_py(model: RobotModel, output_dir: Path | None = None, *, diags: Diagnostics | None = None,
                 urdf_filename: str | None = None) -> str:
    """生成纯 Python 可直接导入、在 Isaac Lab 1.x / 2.x 中自动构建 ArticulationCfg 的 <robot>_isaac_lab.py 源码。"""
    spec = articulation_spec(model, output_dir, urdf_filename=urdf_filename)
    s2s = sim2sim_map(model)
    groups = isaac_actuator_groups(model, Diagnostics() if diags is None else diags)
    const_cfg = f"{_robot_const_ident(model.plan.robot)}_CFG"
    all_dof, act_dof = s2s["all_dof"], s2s["actuated_dof"]

    lines = [
        f'"""NVIDIA Isaac Lab articulation configuration and Sim2Sim joint mapping for {model.plan.robot}.',
        "",
        f"Generated by Furdf {furdf.__version__}. Re-run build after modifying configuration.",
        '"""',
        "from __future__ import annotations",
        "",
        "import importlib",
        "from pathlib import Path",
        "from typing import Any",
        "",
        "sim_utils: Any = None",
        "ArticulationCfg: Any = None",
        "ImplicitActuatorCfg: Any = None",
        "_ISAACLAB_AVAILABLE = False",
        "",
        'for _pkg in ("isaaclab", "omni.isaac.lab"):',
        "    try:",
        '        sim_utils = importlib.import_module(f"{_pkg}.sim")',
        '        ArticulationCfg = importlib.import_module(f"{_pkg}.assets").ArticulationCfg',
        '        ImplicitActuatorCfg = importlib.import_module(f"{_pkg}.actuators").ImplicitActuatorCfg',
        "        _ISAACLAB_AVAILABLE = True",
        "        break",
        "    except (ImportError, AttributeError):",
        "        sim_utils = ArticulationCfg = ImplicitActuatorCfg = None",
        "",
        f"ROBOT_NAME = {_py_literal(model.plan.robot)}",
        f"URDF_FILENAME = {_py_literal(spec['urdf_filename'])}",
        "URDF_PATH = Path(__file__).resolve().parent / URDF_FILENAME",
        "",
        f"ISAAC_JOINTS: list[str] = {_py_literal(all_dof['isaac_joints'])}",
        f"MUJOCO_JOINTS: list[str] = {_py_literal(all_dof['mujoco_joints'])}",
        f"ISAAC_TO_MUJOCO: list[int] = {_py_literal(all_dof['isaac_to_mujoco'])}",
        f"MUJOCO_TO_ISAAC: list[int] = {_py_literal(all_dof['mujoco_to_isaac'])}",
        "",
        f"ACTUATED_ISAAC_JOINTS: list[str] = {_py_literal(act_dof['isaac_joints'])}",
        f"ACTUATED_MUJOCO_JOINTS: list[str] = {_py_literal(act_dof['mujoco_joints'])}",
        f"ACTUATED_ISAAC_TO_MUJOCO: list[int] = {_py_literal(act_dof['isaac_to_mujoco'])}",
        f"ACTUATED_MUJOCO_TO_ISAAC: list[int] = {_py_literal(act_dof['mujoco_to_isaac'])}",
        "",
        f"ARTICULATION_SPEC: dict[str, Any] = {_py_literal(spec)}",
        f"ACTUATOR_GROUPS: dict[str, dict[str, Any]] = {_py_literal(groups)}",
        f"MIMIC_JOINTS: dict[str, dict[str, Any]] = {_py_literal(s2s['mimic_joints'])}",
        f"SENSOR_AND_SITE_FRAMES: dict[str, dict[str, Any]] = {_py_literal(s2s['preserved_frames'])}",
        f"CLOSED_LOOPS: list[dict[str, Any]] = {_py_literal(s2s['closed_loops'])}",
        "",
        "",
        "def _reorder(values: Any, perm: list[int]) -> Any:",
        '    shape = getattr(values, "shape", None)',
        "    if shape is not None:",
        "        if int(shape[-1]) != len(perm):",
        '            raise ValueError(f"Expected last dimension {len(perm)}, got {shape[-1]}")',
        "        return values[..., perm]",
        "    seq = list(values)",
        "    if len(seq) != len(perm):",
        '        raise ValueError(f"Expected {len(perm)} joint values, got {len(seq)}")',
        "    return [seq[i] for i in perm]",
        "",
        "",
        "def isaac_to_mujoco(values: Any, *, actuated_only: bool = False) -> Any:",
        '    """Reorder a joint vector or (*, dof) tensor from Isaac BFS order to MuJoCo DFS order."""',
        "    return _reorder(values, ACTUATED_ISAAC_TO_MUJOCO if actuated_only else ISAAC_TO_MUJOCO)",
        "",
        "",
        "def mujoco_to_isaac(values: Any, *, actuated_only: bool = False) -> Any:",
        '    """Reorder a joint vector or (*, dof) tensor from MuJoCo DFS order to Isaac BFS order."""',
        "    return _reorder(values, ACTUATED_MUJOCO_TO_ISAAC if actuated_only else MUJOCO_TO_ISAAC)",
        "",
        "",
        "def _make_actuator_cfg(group: dict[str, Any]) -> Any:",
        '    kw = {"joint_names_expr": list(group["joint_names_expr"]), "stiffness": group["stiffness"],',
        '          "damping": group["damping"], "armature": group["armature"]}',
        "    try:",
        '        return ImplicitActuatorCfg(**kw, effort_limit_sim=group["effort_limit_sim"],',
        '                                   velocity_limit_sim=group["velocity_limit_sim"])',
        "    except TypeError:",
        '        return ImplicitActuatorCfg(**kw, effort_limit=group["effort_limit_sim"],',
        '                                   velocity_limit=group["velocity_limit_sim"])',
        "",
        "",
        'def make_articulation_cfg(prim_path: str = "{ENV_REGEX_NS}/Robot", urdf_path: str | Path | None = None) -> Any:',
        '    """Build an Isaac Lab ArticulationCfg instance for this robot."""',
        "    if not _ISAACLAB_AVAILABLE:",
        '        raise RuntimeError("Isaac Lab (isaaclab or omni.isaac.lab) is not installed")',
        "    asset_path = str(Path(urdf_path).resolve() if urdf_path is not None else URDF_PATH)",
        "    urdf_kwargs: dict[str, Any] = {",
        '        "asset_path": asset_path, "fix_base": ARTICULATION_SPEC["fix_base"],',
        '        "merge_fixed_joints": ARTICULATION_SPEC["merge_fixed_joints"],',
        '        "self_collision": ARTICULATION_SPEC["self_collisions"],',
        '        "collider_type": ARTICULATION_SPEC["collider_type"], "activate_contact_sensors": True,',
        "    }",
        '    jd_cls = getattr(sim_utils.UrdfFileCfg, "JointDriveCfg", None)',
        "    if jd_cls is not None:",
        '        gains_cls = getattr(jd_cls, "PDGainsCfg", None)',
        '        urdf_kwargs["joint_drive"] = (',
        "            jd_cls(gains=gains_cls(stiffness=0.0, damping=0.0)) if gains_cls is not None",
        "            else jd_cls(stiffness=0.0, damping=0.0)",
        "        )",
        '    rigid_cls = getattr(sim_utils, "RigidBodyPropertiesCfg", None)',
        "    if rigid_cls is not None:",
        '        urdf_kwargs["rigid_props"] = rigid_cls(disable_gravity=False, max_depenetration_velocity=5.0)',
        '    art_cls = getattr(sim_utils, "ArticulationRootPropertiesCfg", None)',
        "    if art_cls is not None:",
        '        urdf_kwargs["articulation_props"] = art_cls(',
        '            enabled_self_collisions=ARTICULATION_SPEC["self_collisions"],',
        "            solver_position_iteration_count=8, solver_velocity_iteration_count=0,",
        "        )",
        "    spawn_cfg = sim_utils.UrdfFileCfg(**urdf_kwargs)",
        '    init_pos = (0.0, 0.0, float(ARTICULATION_SPEC["spawn_z_m"]))',
        '    init_jp = dict(ARTICULATION_SPEC["init_joint_pos"]) or ({".*": 0.0} if ISAAC_JOINTS else {})',
        '    init_cls = getattr(ArticulationCfg, "InitialStateCfg", None)',
        '    init_state = init_cls(pos=init_pos, joint_pos=init_jp) if init_cls is not None else {"pos": init_pos, "joint_pos": init_jp}',
        "    actuators = {name: _make_actuator_cfg(grp) for name, grp in ACTUATOR_GROUPS.items()}",
        "    return ArticulationCfg(prim_path=prim_path, spawn=spawn_cfg, init_state=init_state, actuators=actuators)",
        "",
        "",
        f"{const_cfg} = make_articulation_cfg() if _ISAACLAB_AVAILABLE else None",
        f"ROBOT_CFG = {const_cfg}",
    ]
    return "\n".join(line.rstrip() for line in lines) + "\n"


def sim2sim_json_text(model: RobotModel, *, diags: Diagnostics | None = None) -> str:
    return json.dumps(sim2sim_map(model, diags=diags), ensure_ascii=False, indent=2) + "\n"


def _atomic_write(path: Path, text: str) -> None:
    tmp = path.with_name(f"{path.name}.tmp")
    tmp.write_text(text, encoding="utf-8", newline="\n")
    os.replace(tmp, path)


def write_isaac(model: RobotModel, output_dir: Path, *, diags: Diagnostics | None = None,
                urdf_filename: str | None = None) -> tuple[Path, Path]:
    """写出 <robot>_isaac_lab.py 与 <robot>_sim2sim.json，返回 (py_path, json_path)。"""
    out = Path(output_dir)
    out.mkdir(parents=True, exist_ok=True)
    d = Diagnostics() if diags is None else diags
    py_path, json_path = isaac_output_paths(model.plan.robot, out)
    _atomic_write(py_path, isaac_lab_py(model, out, diags=d, urdf_filename=urdf_filename))
    _atomic_write(json_path, sim2sim_json_text(model))
    return py_path, json_path

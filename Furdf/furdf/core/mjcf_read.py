"""MJCF 几何/负载/滚子轮推算、MJCF XML 读回与 URDF 结构逐项比对。纯标准库。"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from collections.abc import Collection, Mapping
from dataclasses import replace
from pathlib import Path

from .diag import Diagnostics
from .kinds.joint_types import PLACEHOLDER_EFFORT
from .meshfmt import dae_triangles
from .model import JointModel, LinkModel, PoseModel, RobotModel
from .tree import fk, mimic_gain
from .urdf import (MM, UrdfDoc, UrdfInertial, UrdfJoint, UrdfVisual, _ang, _fit_along_axis, _is_rot, _len, _root_link,
                   axis_basis_vecs, canonical_axis, compare_axes, compare_frames, compare_inertia)
from .vec import Frame, Vec, add, cross, dot, length, mul, norm

__all__ = [
    "FRAME_TOL_DEG", "FRAME_TOL_MM", "G", "HINGE_HALF_SPAN_M", "LOOP_SITE_PREFIX", "MIN_INERTIA", "MIN_MASS",
    "PLANAR_JOINTS", "REL_TOL", "SAG_ANGLE", "SAG_SLIDE", "_cad_frames", "_coupled", "_kids", "_mimic_coef",
    "_own_load", "_planar_yaw_inertia", "_subtree", "_wheels_by_link", "actuator_table", "base_kind", "floor_height_m",
    "frame_quat_wxyz", "joint_armature", "joint_load", "link_boxes", "min_mass_links", "motor_armature",
    "ordered_poses", "plan_loop_mjcf", "pose_joint_values", "read_mjcf", "roller_wheel_links", "structure_diffs",
    "wheel_roller_ring", "wheel_table",
]

PLANAR_JOINTS = ("planar_x", "planar_y", "planar_yaw")
HINGE_HALF_SPAN_M = 0.020
LOOP_SITE_PREFIX = "_loop_"
MIN_MASS = 0.001  # kg
MIN_INERTIA = 1e-6  # kg·m²
G = 9.81                        # m/s²；默认执行器的刚度要在任何姿态、任何安装朝向下撑住自重
SAG_ANGLE = math.radians(1.0)   # 自重允许把转动关节压偏这么多（rad）
SAG_SLIDE = 0.001               # 滑动关节（m）
FRAME_TOL_MM = 0.001
FRAME_TOL_DEG = 0.001
REL_TOL = 1e-6
_TENSOR = ("xx", "yy", "zz", "xy", "yz", "xz")


def base_kind(model: RobotModel) -> tuple[str, str]:
    want = model.plan.mujoco.get("base", "auto")
    if want == "free":
        return "free", "配置写了 base = \"free\""
    if want == "fixed":
        return "fixed", "配置写了 base = \"fixed\""
    if want == "planar":
        return "planar", '配置写了 base = "planar"（虚拟平面三自由度底盘）'
    if model.plan.footprint:
        return "free", "配置里 footprint = true，按带轮底盘当自由底座"
    return "fixed", "没有 footprint，按机械臂当固定底座"


def _kids(model: RobotModel) -> dict[str, list[JointModel]]:
    out: dict[str, list[JointModel]] = {}
    for j in model.joints:
        out.setdefault(j.parent, []).append(j)
    return out


def _wheels_by_link(model: RobotModel) -> dict[str, dict]:
    known = {k.name for k in model.links}
    out: dict[str, dict] = {}
    for w in model.plan.mujoco.get("wheels", ()):
        if isinstance(w, Mapping) and isinstance(w.get("link"), str) and w["link"] in known:
            out[w["link"]] = dict(w)
    return out


def roller_wheel_links(model: RobotModel) -> set[str]:
    """配置了 [[mujoco.wheel]] 被动滚子环的轮子 link 名集合。"""
    return set(_wheels_by_link(model))


def _wheel_points_m(k: LinkModel, output_dir: Path | None) -> list[Vec]:
    if output_dir is not None:
        dae = Path(output_dir) / "meshes" / f"{k.name}.dae"
        if dae.is_file():
            verts, _ = dae_triangles(dae)
            if verts:
                ox, oy, oz = k.cad_frame.origin[0] * MM, k.cad_frame.origin[1] * MM, k.cad_frame.origin[2] * MM
                return [k.cad_frame._local((v[0] - ox, v[1] - oy, v[2] - oz)) for v in verts]
    if k.prim_points:
        return [(p[0] * MM, p[1] * MM, p[2] * MM) for p in k.prim_points]
    return []


def wheel_roller_ring(model: RobotModel, k: LinkModel, joint: JointModel, wcfg: Mapping,
                      output_dir: Path | None = None) -> dict:
    """按轮子转轴与包络尺寸生成 N 个被动胶囊滚子环（全部在 k 的 CAD 坐标系下，单位米）。"""
    raw_ax = (joint.axis if (joint.axis is not None and length(joint.axis) > 0)
              else (k.prim_axis if (k.prim_axis is not None and length(k.prim_axis) > 0) else (0.0, 1.0, 0.0)))
    u_raw = norm(raw_ax)
    cr = cross(model.plan.up, model.plan.front)
    if length(cr) > 1e-12:
        left = norm(cr)
        left_in_k = k.cad_frame.inverse().direction(left)
        if abs(dot(u_raw, left_in_k)) > 1e-6:
            u = mul(u_raw, -1.0) if dot(u_raw, left_in_k) < 0.0 else u_raw
        else:
            u = canonical_axis(u_raw)
    else:
        u = canonical_axis(u_raw)
    pts = _wheel_points_m(k, output_dir)
    if pts:
        center_m, _, width_m, fit_r_m = _fit_along_axis(pts, u)
    else:
        center_m, width_m, fit_r_m = (0.0, 0.0, 0.0), 0.02, 0.04
    R = float(wcfg["radius_mm"]) * MM if wcfg.get("radius_mm") is not None else max(fit_r_m, 0.005)
    r_rol = (float(wcfg["roller_radius_mm"]) * MM if wcfg.get("roller_radius_mm") is not None
             else max(0.002, min(0.20 * R, 0.45 * max(width_m, 0.008))))
    r_rol = min(r_rol, 0.48 * R)
    N = int(wcfg.get("rollers", 12))
    R_ring = R - r_rol
    gamma = math.radians(float(wcfg["roller_angle_deg"]) if wcfg.get("roller_angle_deg") is not None else 0.0)
    chord = 2.0 * R_ring * math.sin(math.pi / N)
    half_len = max(0.0015, min(0.42 * chord, 0.45 * max(width_m, 0.008) / max(abs(math.sin(gamma)), 0.35)))
    e1, _, _ = axis_basis_vecs(u)
    e2 = norm(cross(u, e1))
    rollers: list[dict] = []
    for i in range(N):
        th = 2.0 * math.pi * i / N
        ri = add(mul(e1, math.cos(th)), mul(e2, math.sin(th)))
        ti = cross(u, ri)
        ai = norm(add(mul(ti, math.cos(gamma)), mul(u, math.sin(gamma))))
        pos_i = add(center_m, mul(ri, R_ring))
        p1, p2 = mul(ai, -half_len), mul(ai, half_len)
        rollers.append({"index": i, "pos_m": pos_i, "axis": ai, "p1_m": p1, "p2_m": p2})
    return {
        "center_m": center_m,
        "axis_u": u,
        "radius_m": R,
        "width_m": width_m,
        "roller_radius_m": r_rol,
        "half_len_m": half_len,
        "rollers": rollers,
    }


def wheel_table(model: RobotModel, output_dir: Path | None = None) -> list[dict]:
    """[[mujoco.wheel]] 摘要表（写进 mjcf.json 并供报告使用）。"""
    links = {k.name: k for k in model.links}
    by_child = {j.child: j for j in model.joints}
    out: list[dict] = []
    for lname, wcfg in _wheels_by_link(model).items():
        k, j = links.get(lname), by_child.get(lname)
        if k is None or j is None:
            continue
        ring = wheel_roller_ring(model, k, j, wcfg, output_dir)
        ang = float(wcfg["roller_angle_deg"]) if wcfg.get("roller_angle_deg") is not None else 0.0
        out.append({
            "link": k.name,
            "joint": j.name,
            "kind": str(wcfg.get("kind") or "omni"),
            "rollers": len(ring["rollers"]),
            "radius_mm": round(ring["radius_m"] * 1000.0, 4),
            "roller_radius_mm": round(ring["roller_radius_m"] * 1000.0, 4),
            "roller_angle_deg": round(ang, 4),
        })
    return out


def min_mass_links(model: RobotModel) -> list[str]:
    """带关节（或自由/虚拟平面底座根）的 link，和用 fixed 焊在它下面的所有 link 合起来质量为 0 的，按 link 顺序。"""
    kids, parent = _kids(model), {j.child: j for j in model.joints}
    movable_root = base_kind(model)[0] in ("free", "planar")
    out = []
    for k in model.links:
        pj = parent.get(k.name)
        if not ((pj is not None and pj.type != "fixed") or (pj is None and movable_root)):
            continue
        stack, total = [k.name], 0.0
        while stack:
            n = stack.pop()
            i = model.plan.inertials.get(n)
            total += i.mass_kg if i is not None else 0.0
            stack.extend(j.child for j in kids.get(n, ()) if j.type == "fixed")
        if total <= 0.0:
            out.append(k.name)
    return out


def _cad_frames(model: RobotModel) -> dict[str, Frame]:
    """CAD 姿态下每个 link 相对根 link 的坐标系：每个关节取自己的零位读数 zero_offset（mimic 从动关节也一样，去掉 mimic，不按公式算）。"""
    return fk([replace(x, mimic=None) for x in model.joints], model.root, {x.name: x.zero_offset for x in model.joints})


def link_boxes(model: RobotModel, output_dir: Path, progress=None) -> dict[str, list[float]]:
    """每个有网格的 link 一项 [xmin, ymin, zmin, xmax, ymax, zmax]（米，根 link 坐标系，CAD 姿态）。读输出文件夹 meshes/<link>.dae；缺文件的 link 不出现。"""
    frames, out = _cad_frames(model), {}
    for k in model.links:
        path = Path(output_dir) / "meshes" / f"{k.name}.dae"
        if not model.plan.meshes.get(k.name) or not path.is_file():
            continue
        if progress is not None:
            progress(k.name)
        verts, _ = dae_triangles(path)
        if not verts:
            continue
        fr = frames[k.name].compose(Frame.identity().express_in(k.cad_frame))     # 设计坐标（毫米）→ 根 link 坐标系（毫米）
        pts = [fr.point((v[0] * 1000.0, v[1] * 1000.0, v[2] * 1000.0)) for v in verts]
        out[k.name] = [min(p[i] for p in pts) * MM for i in range(3)] + [max(p[i] for p in pts) * MM for i in range(3)]
    return out


def floor_height_m(model: RobotModel, boxes: dict[str, list[float]]) -> tuple[float, str]:
    if model.plan.footprint:
        return 0.0, "footprint 底盘着地，地面就是根坐标系的 z = 0"
    if model.ground_height_mm is not None:
        root = next(k for k in model.links if k.name == model.root)
        return (model.ground_height_mm - dot(root.cad_frame.origin, model.plan.up)) * MM, "构建时算出的地面高度"
    if boxes:
        return min(b[2] for b in boxes.values()), "网格最低点（ground = \"none\"，没有地面高度）"
    return 0.0, "没有网格可量，取根坐标系的 z = 0"


def _mimic_coef(j: JointModel, master: JointModel) -> float:
    """等式约束 polycoef 的一次项：主动关节走 1 个单位（rad 或 m），从动关节走多少（rad 或 m）。"""
    return mimic_gain(j, master) * (1.0 if _is_rot(j) else MM) / (1.0 if _is_rot(master) else MM)


def _own_load(model: RobotModel, joint: str) -> tuple[float, float]:
    """只算关节子树（不管 mimic）的 (惯量, 重力负载)，单位和算法见 joint_load。"""
    j = next(x for x in model.joints if x.name == joint)
    rot, kids = _is_rot(j), _kids(model)
    u = norm(j.axis or (0.0, 0.0, 1.0))      # 轴在子 link 坐标系里；轴过它的原点

    def off_axis(p) -> float:
        along = dot(p, u)
        return length(tuple(p[a] - along * u[a] for a in range(3)))

    inertia = gravity = 0.0
    moment = (0.0, 0.0, 0.0)                 # 本关节刚性组的质量矩 Σm·质心（kg·mm）：合起来的质心是确知的
    stack = [(j.child, Frame.identity(), None)]
    while stack:
        link, fr, reach = stack.pop()
        i = model.plan.inertials.get(link)
        if i is not None and not rot:
            inertia += i.mass_kg
            gravity += i.mass_kg * G
        elif i is not None:
            com = fr.point(i.com)
            xx, yy, zz, xy, yz, xz = i.inertia
            if reach is None:
                d = off_axis(com)
                v = (dot(fr.x, u), dot(fr.y, u), dot(fr.z, u))
                t = ((xx, xy, xz), (xy, yy, yz), (xz, yz, zz))
                own = sum(v[a] * t[a][b] * v[b] for a in range(3) for b in range(3))
                moment = tuple(moment[a] + i.mass_kg * com[a] for a in range(3))
            else:
                d, own = reach + length(com), (xx + yy + zz) / 2
                gravity += i.mass_kg * G * d * MM
            inertia += (own + i.mass_kg * d * d) * 1e-6
        for c in kids.get(link, ()):
            at = fr.compose(c.origin)
            if c.type == "fixed":
                stack.append((c.child, at, reach))
                continue
            travel = 0.0 if _is_rot(c) or c.limit is None else max(abs(c.limit.lower), abs(c.limit.upper))
            base = off_axis(at.origin) if reach is None else reach + length(at.origin)
            stack.append((c.child, Frame.identity(), base + travel))
    if rot:
        gravity += G * off_axis(moment) * MM
    return inertia, gravity


def _coupled(model: RobotModel, joint: str) -> list[tuple[str, float]]:
    """经等式约束挂在这个关节执行器上的所有关节（含自己，连着跟的也算）：(关节名, 主动走 1 个单位时它走多少)。"""
    j = next(x for x in model.joints if x.name == joint)
    out = [(joint, 1.0)]
    for f in model.joints:
        if f.mimic is not None and f.mimic.joint == joint:
            k = _mimic_coef(f, j)
            out += [(n, k * q) for n, q in _coupled(model, f.name)]
    return out


def _subtree(model: RobotModel, joint: str) -> set[str]:
    """关节带着走的 link 名。"""
    kids = _kids(model)
    out, stack = set(), [next(x for x in model.joints if x.name == joint).child]
    while stack:
        link = stack.pop()
        out.add(link)
        stack.extend(c.child for c in kids.get(link, ()))
    return out


def joint_load(model: RobotModel, joint: str) -> tuple[float, float]:
    """关节在所有姿态、所有安装朝向下最不利的负载（上界）：(惯量, 重力负载)。"""
    kids_of = {j.name: j.child for j in model.joints}
    groups: list[tuple[set[str], set[str], list[tuple[float, float]]]] = []
    gravity = 0.0
    for name, k in _coupled(model, joint):
        inertia, g = _own_load(model, name)
        gravity += abs(k) * g
        links, below, items = {kids_of[name]}, _subtree(model, name), [(abs(k), inertia)]
        for other in [x for x in groups if x[0] & below or links & x[1]]:
            groups.remove(other)
            links, below, items = links | other[0], below | other[1], items + other[2]
        groups.append((links, below, items))
    total = sum(items[0][0] ** 2 * items[0][1] if len(items) == 1 else sum(k * math.sqrt(i) for k, i in items) ** 2
                for _, _, items in groups)
    return total, gravity


def joint_armature(model: RobotModel) -> dict[str, float]:
    """要补 armature（关节处的附加转子惯量，kg·m² 或 kg）的关节 → 补多少。只在配了执行器、且有 mimic 从动时才会有。"""
    if model.plan.mujoco.get("actuators", "auto") == "none":
        return {}
    out = {}
    for name in sorted({f.mimic.joint for f in model.joints if f.mimic is not None}):
        j = next((x for x in model.joints if x.name == name), None)
        if j is None or j.type == "fixed":
            continue
        arm = joint_load(model, name)[0] - _own_load(model, name)[0]
        if arm > 1e-12:
            out[name] = arm
    return out


def motor_armature(model: RobotModel) -> dict[str, float]:
    """关节 → 电机型号给的转子惯量（kg·m²）。没写 motor 或条目里没有的不在里面。"""
    return {j.name: j.motor.armature for j in model.joints if j.motor is not None and j.motor.armature is not None}


def _planar_yaw_inertia(model: RobotModel) -> float:
    """CAD 姿态下整机绕根坐标系 Z 轴（过根原点）的转动惯量（kg·m²）。"""
    frames = _cad_frames(model)
    total = 0.0
    for link_name, i in model.plan.inertials.items():
        fr = frames.get(link_name)
        if fr is None:
            continue
        com = fr.point(i.com)
        d2 = com[0] * com[0] + com[1] * com[1]
        v = (fr.x[2], fr.y[2], fr.z[2])
        xx, yy, zz, xy, yz, xz = i.inertia
        t = ((xx, xy, xz), (xy, yy, yz), (xz, yz, zz))
        own = sum(v[a] * t[a][b] * v[b] for a in range(3) for b in range(3))
        total += (own + i.mass_kg * d2) * 1e-6
    return total


def actuator_table(model: RobotModel, diags: Diagnostics) -> list[dict]:
    cfg = model.plan.mujoco
    if cfg.get("actuators", "auto") == "none":
        return []
    omega = 2.0 * math.pi * float(cfg.get("response_hz", 5.0))
    arms, rotors = joint_armature(model), motor_armature(model)
    rows = []
    if base_kind(model)[0] == "planar":
        m_tot = max(MIN_MASS, sum(i.mass_kg for i in model.plan.inertials.values()))
        i_yaw = max(MIN_INERTIA, _planar_yaw_inertia(model))
        for jname, load in (("planar_x", m_tot), ("planar_y", m_tot), ("planar_yaw", i_yaw)):
            ov = cfg.get("overrides", {}).get(jname, {})
            kv = ov["kv"] if "kv" in ov else load * omega
            source = "config" if "kv" in ov else "inertia"
            rows.append({"joint": jname, "kind": "velocity", "kp": None, "kv": kv, "source": source,
                         "ctrlrange": None, "forcerange": None})
    for j in model.joints:
        if j.type == "fixed" or j.mimic is not None:
            continue
        ov = cfg.get("overrides", {}).get(j.name, {})
        rot, lim = _is_rot(j), j.limit
        floor = MIN_INERTIA if rot else MIN_MASS
        (inertia, gravity), source = joint_load(model, j.name), "inertia"
        coupled = _coupled(model, j.name)
        inertia += sum(k * k * arms.get(n, 0.0) for n, k in coupled)
        inertia += rotors.get(j.name, 0.0)
        floored = inertia < floor
        if floored:
            inertia, source = floor, "floor"
        kind = "velocity" if j.type == "continuous" else "position"
        if kind == "velocity":
            kp, kv = None, ov["kv"] if "kv" in ov else inertia * omega
        elif "kp" in ov:
            kp, kv = ov["kp"], 2.0 * math.sqrt(ov["kp"] * inertia)
        else:
            kp, hold = inertia * omega * omega, gravity / (SAG_ANGLE if rot else SAG_SLIDE)
            if hold > kp:
                kp, source = hold, source if floored else "gravity"
            kv = 2.0 * math.sqrt(kp * inertia)
        if ov:
            source = "config"
        if floored and (("kv" not in ov) if kind == "velocity" else True):
            diags.warn("W904", f"joint[{j.name}]", f"关节 {j.name} 带动的{'转动惯量' if rot else '质量'}几乎为 0，执行器参数用了下限 {floor:g}",
                       "给关节下面的零件配质量（[[mass]] 或 total_mass），或在 [[mujoco.actuator]] 里直接写 kp / kv")
        ctrlrange = None if kind == "velocity" or lim is None else \
            [float(_ang(lim.lower)) if rot else float(_len(lim.lower)), float(_ang(lim.upper)) if rot else float(_len(lim.upper))]
        forcerange = None if lim is None or (lim.placeholder and lim.effort == PLACEHOLDER_EFFORT) else [-float(lim.effort), float(lim.effort)]
        if kind == "velocity" and j.motor is not None:
            top = float(_ang(j.motor.velocity))
            ctrlrange, forcerange = [-top, top], [-float(j.motor.effort), float(j.motor.effort)]
        rows.append({"joint": j.name, "kind": kind, "kp": kp, "kv": kv, "source": source, "ctrlrange": ctrlrange, "forcerange": forcerange})
        if j.name in arms:
            rows[-1]["armature"] = {n: arms[n] for n, _ in coupled if n in arms}
        if j.name in rotors:
            rows[-1]["motor_armature"] = rotors[j.name]
    return rows


def ordered_poses(model: RobotModel) -> list[PoseModel]:
    poses = list(model.plan.poses)
    return [p for p in poses if p.default] + [p for p in poses if not p.default]


def pose_joint_values(model: RobotModel, pose: PoseModel) -> dict[str, float]:
    """姿态下所有非 fixed 关节的内部单位值（转动 rad，滑动 mm）：未写的主动关节取 0，mimic 从动关节按公式由主动算出。"""
    by_name = {j.name: j for j in model.joints}

    def val(j: JointModel, seen: tuple[str, ...] = ()) -> float:
        m = by_name.get(j.mimic.joint) if j.mimic is not None else None
        if m is None or j.name in seen:
            return float(pose.joints.get(j.name, 0.0))
        return mimic_gain(j, m) * val(m, seen + (j.name,)) + j.mimic.offset

    return {j.name: val(j) for j in model.joints if j.type != "fixed"}


def frame_quat_wxyz(fr: Frame) -> tuple[float, float, float, float]:
    """正交右手坐标系的三轴列向量 -> 单位四元数 (w, x, y, z)（w >= 0）。"""
    (r00, r10, r20), (r01, r11, r21), (r02, r12, r22) = fr.x, fr.y, fr.z
    tr = r00 + r11 + r22
    if tr > 0.0:
        s = math.sqrt(tr + 1.0) * 2.0
        q = (0.25 * s, (r21 - r12) / s, (r02 - r20) / s, (r10 - r01) / s)
    elif r00 > r11 and r00 > r22:
        s = math.sqrt(1.0 + r00 - r11 - r22) * 2.0
        q = ((r21 - r12) / s, 0.25 * s, (r01 + r10) / s, (r02 + r20) / s)
    elif r11 > r22:
        s = math.sqrt(1.0 + r11 - r00 - r22) * 2.0
        q = ((r02 - r20) / s, (r01 + r10) / s, 0.25 * s, (r12 + r21) / s)
    else:
        s = math.sqrt(1.0 + r22 - r00 - r11) * 2.0
        q = ((r10 - r01) / s, (r02 + r20) / s, (r12 + r21) / s, 0.25 * s)
    sgn = -1.0 if q[0] < 0.0 else 1.0
    n = math.sqrt(sum(c * c for c in q)) / sgn
    return (q[0] / n, q[1] / n, q[2] / n, q[3] / n)


def plan_loop_mjcf(model: RobotModel, taken_sites: Collection[str] = ()) -> tuple[dict[str, list[dict]], list[dict]]:
    """为 [[loop]] 规划附着在 link1/link2 上的隐藏辅助 <site> 与 <equality> 条目（无视 qpos0 / zero_offset 精确闭合）。"""
    loops = getattr(model.plan, "loops", ()) or ()
    if not loops:
        return {}, []
    links, used_sites, used_eq = {k.name: k for k in model.links}, set(taken_sites), set()
    sites_by_link: dict[str, list[dict]] = {}
    eq_rows: list[dict] = []

    def alloc(base: str, pool: set[str]) -> str:
        cand, idx = base, 2
        while cand in pool:
            cand, idx = f"{base}_{idx}", idx + 1
        pool.add(cand)
        return cand

    for lp in loops:
        gf = lp.get if isinstance(lp, Mapping) else lambda k, _lp=lp: getattr(_lp, k, None)
        name, kind, lk1, lk2 = str(gf("name") or "loop"), str(gf("kind") or "connect"), gf("link1"), gf("link2")
        if lk1 not in links or lk2 not in links:
            continue
        a1, a2 = tuple(float(c) for c in gf("local_anchor1_m")), tuple(float(c) for c in gf("local_anchor2_m"))
        sr = gf("solref")
        solref = None if sr is None else (float(sr[0]), float(sr[1]))
        if kind == "hinge":
            u1 = norm(tuple(float(c) for c in (gf("local_axis1") or (0.0, 0.0, 1.0))))
            u2 = norm(tuple(float(c) for c in (gf("local_axis2") or (0.0, 0.0, 1.0))))
            for suf, sgn in (("a", HINGE_HALF_SPAN_M), ("b", -HINGE_HALF_SPAN_M)):
                s1, s2 = alloc(f"{LOOP_SITE_PREFIX}{name}_1{suf}", used_sites), alloc(f"{LOOP_SITE_PREFIX}{name}_2{suf}", used_sites)
                sites_by_link.setdefault(lk1, []).append({"name": s1, "pos_m": add(a1, mul(u1, sgn)), "quat_wxyz": None})
                sites_by_link.setdefault(lk2, []).append({"name": s2, "pos_m": add(a2, mul(u2, sgn)), "quat_wxyz": None})
                eq_rows.append({"tag": "connect", "name": alloc(f"{name}_{suf}", used_eq), "site1": s1, "site2": s2, "solref": solref})
        else:
            q1 = frame_quat_wxyz(Frame.identity().express_in(links[lk1].cad_frame)) if kind == "weld" else None
            q2 = frame_quat_wxyz(Frame.identity().express_in(links[lk2].cad_frame)) if kind == "weld" else None
            s1, s2 = alloc(f"{LOOP_SITE_PREFIX}{name}_1", used_sites), alloc(f"{LOOP_SITE_PREFIX}{name}_2", used_sites)
            sites_by_link.setdefault(lk1, []).append({"name": s1, "pos_m": a1, "quat_wxyz": q1})
            sites_by_link.setdefault(lk2, []).append({"name": s2, "pos_m": a2, "quat_wxyz": q2})
            eq_rows.append({"tag": "weld" if kind == "weld" else "connect", "name": alloc(name, used_eq), "site1": s1, "site2": s2, "solref": solref})
    return sites_by_link, eq_rows


# ---------------------------------------------------------------- 读回和比较

def _vec(text: str | None, default: tuple) -> tuple:
    return default if text is None else tuple(float(c) for c in text.split())


def read_mjcf(path: Path) -> UrdfDoc:
    root = ET.parse(Path(path)).getroot()
    comp = root.find("compiler")
    if comp is not None and comp.get("eulerseq", "xyz") != "XYZ":
        raise ValueError("只读 eulerseq=\"XYZ\" 的 MJCF")
    meshes = {m.get("name") or "": (comp.get("meshdir") if comp is not None and comp.get("meshdir") else "") for m in root.iterfind("asset/mesh")}
    files = {m.get("name") or "": m.get("file") or "" for m in root.iterfind("asset/mesh")}
    links: list[str] = []
    joints: list[UrdfJoint] = []
    visuals: list[UrdfVisual] = []
    inertials: dict[str, UrdfInertial] = {}

    def walk(b, parent: str | None) -> None:
        name = b.get("name") or ""
        links.append(name)
        xyz, rpy = _vec(b.get("pos"), (0.0, 0.0, 0.0)), _vec(b.get("euler"), (0.0, 0.0, 0.0))
        if parent is not None:
            j = b.find("joint")
            if j is None:
                joints.append(UrdfJoint(f"{name}_fixed", "fixed", parent, name, xyz, rpy, None, None, None))
            else:
                rng = j.get("range")
                typ = "prismatic" if j.get("type") == "slide" else ("revolute" if rng is not None and j.get("limited") != "false" else "continuous")
                lim = None
                if rng is not None and typ != "continuous":
                    lo, hi = (float(c) for c in rng.split())
                    lim = {"lower": lo, "upper": hi}
                damping = float(j.get("damping")) if j.get("damping") is not None else None
                friction = float(j.get("frictionloss")) if j.get("frictionloss") is not None else None
                joints.append(UrdfJoint(j.get("name") or "", typ, parent, name, xyz, rpy, _vec(j.get("axis"), (0.0, 0.0, 1.0)), lim, None,
                                        damping, friction))
        i = b.find("inertial")
        if i is not None:
            if i.get("fullinertia") is not None:
                ixx, iyy, izz, ixy, ixz, iyz = _vec(i.get("fullinertia"), ())
                tensor = (ixx, iyy, izz, ixy, iyz, ixz)
            else:
                dx, dy, dz = _vec(i.get("diaginertia"), (0.0, 0.0, 0.0))
                tensor = (dx, dy, dz, 0.0, 0.0, 0.0)
            inertials[name] = UrdfInertial(name, float(i.get("mass", "0")), _vec(i.get("pos"), (0.0, 0.0, 0.0)), (0.0, 0.0, 0.0), tensor)
        for g in b.findall("geom"):
            if g.get("type") == "mesh" and g.get("group") != "3" and g.get("mesh") in files:
                gm = g.get("mesh") or ""
                visuals.append(UrdfVisual(name, f"{meshes[gm]}/{files[gm]}".lstrip("/"), _vec(g.get("pos"), (0.0, 0.0, 0.0)),
                                          _vec(g.get("euler"), (0.0, 0.0, 0.0)), (1.0, 1.0, 1.0)))
        for c in b.findall("body"):
            if "." in (c.get("name") or ""):
                continue
            walk(c, name)

    for b in root.findall("worldbody/body"):
        walk(b, None)
    by_name = {j.name: j for j in joints}
    for e in root.iterfind("equality/joint"):
        f = by_name.get(e.get("joint1") or "")
        if f is not None:
            c = _vec(e.get("polycoef"), (0.0, 1.0))
            f.mimic = {"joint": e.get("joint2") or "", "multiplier": c[1], "offset": c[0]}
    return UrdfDoc(root.get("model") or "", links, joints, visuals, inertials)


def structure_diffs(mj: UrdfDoc, ur: UrdfDoc, skip_mass: Collection[str] = ()) -> list[str]:
    """空表 = 一致。每条一句中文。固定关节按子 link 对应不比名字，活动关节、mimic、质量、质心、惯量逐项比。"""
    out: list[str] = []
    names = lambda s: "、".join(sorted(s)) or "无"  # noqa: E731
    a, b = set(mj.links), set(ur.links)
    if a != b:
        out.append(f"link 名对不上：MJCF 多了 {names(a - b)}，URDF 多了 {names(b - a)}")
    ja, jb = {j.child: j for j in mj.joints}, {j.child: j for j in ur.joints}
    if set(ja) != set(jb):
        out.append(f"关节对不上（按子 link 对应）：MJCF 多了 {names(set(ja) - set(jb))}，URDF 多了 {names(set(jb) - set(ja))}")
    for c in sorted(set(ja) & set(jb)):
        x, y = ja[c], jb[c]
        if x.type != y.type:
            out.append(f"关节 {y.name} 的类型对不上：MJCF 是 {x.type}，URDF 是 {y.type}")
            continue
        if x.type != "fixed" and x.name != y.name:
            out.append(f"关节名对不上：MJCF 是 {x.name}，URDF 是 {y.name}")
        if x.parent != y.parent:
            out.append(f"关节 {y.name} 的父 link 对不上：MJCF 是 {x.parent}，URDF 是 {y.parent}")
        if x.type in ("revolute", "prismatic") and x.limit and y.limit:
            for key, word in (("lower", "下限"), ("upper", "上限")):
                if abs(x.limit[key] - y.limit[key]) > 1e-9:
                    out.append(f"关节 {y.name} 的{word}对不上：MJCF 是 {x.limit[key]:.8g}，URDF 是 {y.limit[key]:.8g}")
        mx, my = x.mimic, y.mimic
        if (mx is None) != (my is None):
            out.append(f"关节 {y.name} 的 mimic 对不上：MJCF {'有' if mx else '没有'}，URDF {'有' if my else '没有'}")
        elif mx and my:
            if mx["joint"] != my["joint"]:
                out.append(f"关节 {y.name} 的 mimic 主动关节对不上：MJCF 是 {mx['joint']}，URDF 是 {my['joint']}")
            if abs(mx["multiplier"] - my["multiplier"]) > REL_TOL * max(abs(my["multiplier"]), 1e-12):
                out.append(f"关节 {y.name} 的 mimic 倍数对不上：MJCF 是 {mx['multiplier']:.8g}，URDF 是 {my['multiplier']:.8g}")
            if abs(mx["offset"] - my["offset"]) > 1e-9:
                out.append(f"关节 {y.name} 的 mimic 偏移对不上：MJCF 是 {mx['offset']:.8g}，URDF 是 {my['offset']:.8g}")
        if x.type != "fixed":
            for attr, word in (("damping", "阻尼"), ("friction", "静摩擦")):
                vx, vy = getattr(x, attr, None), getattr(y, attr, None)
                if (vx is None) != (vy is None):
                    out.append(f"关节 {y.name} 的{word}对不上：MJCF {'有' if vx is not None else '没有'}，URDF {'有' if vy is not None else '没有'}")
                elif vx is not None and vy is not None and abs(vx - vy) > REL_TOL * max(abs(vy), 1e-12) + 1e-9:
                    out.append(f"关节 {y.name} 的{word}对不上：MJCF 是 {vx:.8g}，URDF 是 {vy:.8g}")
    if a == b and _root_link(mj) == _root_link(ur) and _root_link(ur) is not None:
        for r in compare_frames(mj, ur):
            if r["d_pos_mm"] > FRAME_TOL_MM or r["d_ang_deg"] > FRAME_TOL_DEG:
                out.append(f"link {r['link']} 的坐标系对不上：位置差 {r['d_pos_mm']:.4g} mm，朝向差 {r['d_ang_deg']:.4g}°")
        for r in compare_axes(mj, ur):
            if r["d_dist_mm"] > FRAME_TOL_MM or r["d_ang_deg"] > FRAME_TOL_DEG:
                out.append(f"关节 {r['joint']} 的轴对不上：偏离 {r['d_dist_mm']:.4g} mm，夹角 {r['d_ang_deg']:.4g}°")
    skip = set(skip_mass)
    for n in sorted((set(mj.inertials) | set(ur.inertials)) - skip):
        x, y = mj.inertials.get(n), ur.inertials.get(n)
        if x is None or y is None:
            out.append(f"link {n} 的质量和惯量只有 {'MJCF' if y is None else 'URDF'} 里有")
            continue
        if abs(x.mass - y.mass) > REL_TOL * abs(y.mass):
            out.append(f"link {n} 的质量对不上：MJCF 是 {x.mass:.8g} kg，URDF 是 {y.mass:.8g} kg")
        floor = 1e-9 * (y.inertia[0] + y.inertia[1] + y.inertia[2])
        for lab, p, q in zip(_TENSOR, x.inertia, y.inertia):
            if abs(p - q) > REL_TOL * max(abs(p), abs(q)) + floor:
                out.append(f"link {n} 的惯量张量 i{lab} 对不上：MJCF 是 {p:.8g}，URDF 是 {q:.8g}")
    for r in compare_inertia(mj, ur):
        if r["link"] in skip:
            continue
        if r["d_com_mm"] > FRAME_TOL_MM:
            out.append(f"link {r['link']} 的质心对不上：差 {r['d_com_mm']:.4g} mm")
        if r["d_principal_rel"] is not None and r["d_principal_rel"] > REL_TOL:
            out.append(f"link {r['link']} 的主惯量对不上：相对差 {r['d_principal_rel']:.3g}")
    return out

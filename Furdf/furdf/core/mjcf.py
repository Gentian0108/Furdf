"""写 MuJoCo 的 MJCF 和场景文件：模型 → 文本。数值和 URDF 用同一套换算、同一套格式（读回来逐位相同）。读回与比对实现见 mjcf_read。"""
from __future__ import annotations

import math
import re
from collections.abc import Collection, Mapping
from dataclasses import replace
from pathlib import Path
from xml.sax.saxutils import quoteattr

import furdf

from .config import FOOTPRINT_LINK, sensor_prefix
from .diag import Diagnostics
from .meshfmt import dae_triangles
from .mjcf_read import (
    FRAME_TOL_DEG, FRAME_TOL_MM, G, HINGE_HALF_SPAN_M, LOOP_SITE_PREFIX, MIN_INERTIA, MIN_MASS, PLANAR_JOINTS, REL_TOL,
    SAG_ANGLE, SAG_SLIDE, _cad_frames, _coupled, _kids, _mimic_coef, _own_load, _planar_yaw_inertia, _subtree,
    _wheels_by_link, actuator_table, base_kind, floor_height_m, frame_quat_wxyz, joint_armature, joint_load, link_boxes,
    min_mass_links, motor_armature, ordered_poses, plan_loop_mjcf, pose_joint_values, read_mjcf, roller_wheel_links,
    structure_diffs, wheel_roller_ring, wheel_table,
)
from .model import JointModel, LinkModel, RobotModel
from .tree import fk
from .urdf import MM, PrimitiveFit, _ang, _fmt, _is_rot, _len, _xyz, axis_rpy, fit_primitive
from .vec import Frame, Vec, add, dot, mul, norm, sub

__all__ = [
    "COMPILER", "DEFAULT_SITE_RADIUS_MM", "FRAME_TOL_DEG", "FRAME_TOL_MM", "G", "GRAY", "HINGE_HALF_SPAN_M",
    "LOOP_SITE_PREFIX", "MIN_DIAG", "MIN_INERTIA", "MIN_MASS", "OPTION", "PIECE_DIR", "PLANAR_JOINTS", "REL_TOL",
    "SAG_ANGLE", "SAG_SLIDE", "SCENE_NOTE", "SITE_RGBA", "STL_MAX_FACES", "_cad_frames", "_coupled", "_kids",
    "_mimic_coef", "_own_load", "_planar_yaw_inertia", "_subtree", "_wheels_by_link", "actuator_table", "base_kind",
    "contact_excludes", "fit_primitive", "floor_height_m", "frame_quat_wxyz", "joint_armature", "joint_load",
    "link_boxes", "min_mass_links", "mjcf_text", "motor_armature", "ordered_poses", "piece_file", "piece_name",
    "plan_loop_mjcf", "pose_joint_values", "read_mjcf", "roller_wheel_links", "scene_text", "structure_diffs",
    "wheel_roller_ring", "wheel_table",
]

STL_MAX_FACES = 200000     # MuJoCo 的 STL 读取器对每个文件的硬限制（1–200000 个面）；超过的 link 改写 OBJ，OBJ 没有这个上限
GRAY = (0.7, 0.7, 0.7, 1.0)  # 和 blender/link_meshes._GRAY 相同
MIN_DIAG = "1e-9 1e-9 1e-9"
# 别的场景 include 这份文件时，下面两行会一起贴过去。所以 compiler 里不写 inertiafromgeom="false"：写了，用户自己加的、没写惯量的物体就没有质量，编译报错
COMPILER = '<compiler angle="radian" eulerseq="XYZ" meshdir="meshes" autolimits="true"/>'
# implicitfast（MuJoCo 2.3.3 起有）：默认的 Euler 把位置执行器的 kv 项显式积分，加载状态（关节全 0、ctrl = 0）下会振荡
# cone、impratio：默认的棱锥摩擦锥会让夹住的东西慢慢滑出去（SO-101 夹 10 g 的方块，10 秒内就掉了）；这样写，夹 200 g 过 10 秒只滑几毫米
OPTION = '<option integrator="implicitfast" cone="elliptic" impratio="10"/>'
PIECE_DIR = "collision"    # meshes/collision/：CoACD 分出的凸块 STL
SCENE_NOTE = "这个文件每次构建都会重写；要加东西，另建一个文件 include 它（只要机器人、不要地面和光源，就 include `{}`）"
_MOUNT_TOKENS = frozenset({"mount", "bracket", "holder", "plate", "stand", "support"})
DEFAULT_SITE_RADIUS_MM = {"touch": 15.0, "point": 5.0, "force": 5.0}
SITE_RGBA = {
    "touch": "0.15 0.85 0.45 0.35",
    "force": "0.95 0.55 0.15 0.45",
    "point": "0.95 0.35 0.65 0.6",
}


def piece_name(link: str, i: int) -> str:
    """碰撞块的网格资源名。链接名只含字母、数字、下划线（E105），所以 `.` 保证不和任何 link 的显示网格撞名。"""
    return f"{link}.c{i}"


def piece_file(link: str, i: int) -> str:
    """碰撞块 STL，相对 meshdir。"""
    return f"{PIECE_DIR}/{link}.c{i}.stl"


def _q(v: str) -> str:
    return quoteattr(v)


def _pos(fr: Frame) -> str:
    return _xyz(fr.origin, _len)


def _euler(fr: Frame) -> str:
    return _xyz(fr.xyz_rpy()[1], _ang)


def _g(v: float) -> str:
    return _fmt("%.6g", v)


def _actuator_xml(rows: list[dict]) -> str:
    out = "  <actuator>\n"
    for r in rows:
        extra = ""
        if r["ctrlrange"] is not None:
            extra += f' ctrlrange="{_fmt("%.8g", r["ctrlrange"][0])} {_fmt("%.8g", r["ctrlrange"][1])}"'
        if r["forcerange"] is not None:
            extra += f' forcerange="{_fmt("%.8g", r["forcerange"][0])} {_fmt("%.8g", r["forcerange"][1])}"'
        if r["kind"] == "position":
            out += f'    <position name={_q(r["joint"])} joint={_q(r["joint"])} kp="{_g(r["kp"])}" kv="{_g(r["kv"])}"{extra}/>\n'
        else:
            out += f'    <velocity name={_q(r["joint"])} joint={_q(r["joint"])} kv="{_g(r["kv"])}"{extra}/>\n'
    return out + "  </actuator>\n"


def _site_radius_m(k: LinkModel) -> str:
    r_mm = k.site_radius_mm if k.site_radius_mm is not None else DEFAULT_SITE_RADIUS_MM.get(k.site_kind or "point", 5.0)
    return _g(r_mm * MM)


def _plan_aux_site_names(model: RobotModel) -> dict[str, str]:
    """每个需要写子 body 辅助 <site> 的 link → 唯一 <site> 名；优先 <link>_site，若与 [[site]] 直写名冲突则避让。"""
    taken = {k.name for k in model.links if k.site_kind is not None}
    out: dict[str, str] = {}
    for k in model.links:
        cand = f"{k.name}_site"
        if cand in taken:
            cand = f"{k.name}_body_site"
            idx = 2
            while cand in taken:
                cand = f"{k.name}_body_site_{idx}"
                idx += 1
        taken.add(cand)
        out[k.name] = cand
    return out


def _is_camera(k: LinkModel, joint: JointModel | None = None) -> bool:
    if k.site_kind is not None:
        return False
    if k.fovy_deg is not None:
        return True
    if k.is_imu:
        return False
    low = k.name.lower()
    tokens = set(re.split(r"[^a-z]+", low))
    if "camera" not in (k.sensor_type or "").lower() and "imu" in tokens:
        return False
    if k.sensor_type is None:
        if tokens & _MOUNT_TOKENS:
            return False
        if joint is not None and joint.type != "fixed" and not k.frame_only:
            return False
    return "camera" in low or "camera" in (k.sensor_type or "").lower()


def _is_site(k: LinkModel, joint: JointModel | None = None) -> bool:
    """写 site 的 link：有 sensor_type 的传感器、标记了 is_imu 的传感器、纯坐标系 link（frame_only，footprint 除外）、相机 link。"""
    return k.is_imu or k.sensor_type is not None or (k.frame_only and k.name != FOOTPRINT_LINK) or _is_camera(k, joint)


def _joint_xml(j: JointModel, armature: float | None = None) -> str:
    arm = "" if armature is None else f' armature="{_g(armature)}"'
    dmp = "" if j.damping is None else f' damping="{_g(j.damping)}"'
    frc = "" if j.friction is None else f' frictionloss="{_g(j.friction)}"'
    ax = _xyz(j.axis or (0.0, 0.0, 1.0), _ang)
    if j.type == "continuous":
        return f'<joint name={_q(j.name)} type="hinge" axis="{ax}" limited="false"{arm}{dmp}{frc}/>'
    f = _ang if _is_rot(j) else _len
    rng = f' range="{f(j.limit.lower)} {f(j.limit.upper)}"' if j.limit is not None else ""
    return f'<joint name={_q(j.name)} type="{"hinge" if _is_rot(j) else "slide"}" axis="{ax}"{rng}{arm}{dmp}{frc}/>'


def _prim_geom_xml(prim: PrimitiveFit, rgba: str, massless: str) -> str:
    pos = " ".join(_fmt("%.6f", c) for c in prim.center)
    if prim.kind == "box":
        hx, hy, hz = (_fmt("%.6f", s * 0.5) for s in prim.size)
        return f'<geom type="box" size="{hx} {hy} {hz}" pos="{pos}" rgba="{rgba}" group="3"{massless}/>'
    if prim.kind == "sphere":
        r = _fmt("%.6f", prim.size[0])
        return f'<geom type="sphere" size="{r}" pos="{pos}" rgba="{rgba}" group="3"{massless}/>'
    eul = _xyz(axis_rpy(prim.axis), _ang)
    if prim.kind == "cylinder":
        r, hl = _fmt("%.6f", prim.size[0]), _fmt("%.6f", prim.size[1] * 0.5)
        return f'<geom type="cylinder" size="{r} {hl}" pos="{pos}" euler="{eul}" rgba="{rgba}" group="3"{massless}/>'
    r, hl = _fmt("%.6f", prim.size[0]), _fmt("%.6f", prim.size[1])
    return f'<geom type="capsule" size="{r} {hl}" pos="{pos}" euler="{eul}" rgba="{rgba}" group="3"{massless}/>'


def _body(model: RobotModel, k: LinkModel, joint: JointModel | None, kids: dict, links: dict, mins: set[str], free: bool,
          diags: Diagnostics, depth: int, pieces: Mapping[str, int] | None = None, arms: Mapping[str, float] | None = None,
          output_dir: Path | None = None, aux_sites: Mapping[str, str] | None = None, planar: bool = False,
          wheels_map: Mapping[str, Mapping] | None = None, loop_sites: Mapping[str, list[dict]] | None = None) -> str:
    ind = "  " * depth
    pos, eul = ("0 0 0", None) if joint is None else (_pos(joint.origin), _euler(joint.origin))
    out = f'{ind}<body name={_q(k.name)} pos="{pos}"' + (f' euler="{eul}"' if eul is not None else "") + ">\n"
    if joint is None and free:
        out += f"{ind}  <freejoint/>\n"
    elif joint is None and planar:
        out += (f'{ind}  <joint name="planar_x" type="slide" axis="1 0 0"/>\n'
                f'{ind}  <joint name="planar_y" type="slide" axis="0 1 0"/>\n'
                f'{ind}  <joint name="planar_yaw" type="hinge" axis="0 0 1"/>\n')
    elif joint is not None and joint.type != "fixed":
        out += f"{ind}  {_joint_xml(joint, (arms or {}).get(joint.name))}\n"
    inertial = model.plan.inertials.get(k.name)
    if k.name in mins:
        diags.warn("W902", f"link[{k.name}]", f"link {k.name} 会动但没有质量，MuJoCo 不接受零质量的会动 body：补了 {MIN_MASS:g} kg 和极小的惯量",
                   "给它的零件配质量（[[mass]] 或 total_mass）就不会补；补过的 link 不参与 MJCF 和 URDF 的质量比对")
        out += f'{ind}  <inertial pos="0 0 0" mass="{MIN_MASS:g}" diaginertia="{MIN_DIAG}"/>\n'
    elif inertial is not None:
        ixx, iyy, izz, ixy, iyz, ixz = (_g(c * 1e-6) for c in inertial.inertia)
        out += (f'{ind}  <inertial pos="{_xyz(inertial.com, _len)}" mass="{_g(inertial.mass_kg)}" '
                f'fullinertia="{ixx} {iyy} {izz} {ixy} {ixz} {iyz}"/>\n')
    is_wheel = bool(model.plan.collision and k.collision and joint is not None and wheels_map and k.name in wheels_map)
    if model.plan.meshes.get(k.name, []):
        design = Frame.identity().express_in(k.cad_frame)
        rgba = " ".join("%g" % c for c in (k.color or GRAY))
        has_col = model.plan.collision and k.collision
        is_prim = k.collision_shape != "mesh" and not is_wheel
        prim = fit_primitive(model, k, output_dir) if (has_col and is_prim) else None
        if is_wheel:
            flags = ' contype="0" conaffinity="0" group="2"'
        elif is_prim:
            flags = ' contype="0" conaffinity="0" group="2"' if prim is not None else ' contype="0" conaffinity="0"'
        else:
            split = pieces is not None and has_col
            flags = ' contype="0" conaffinity="0" group="2"' if split else ("" if has_col else ' contype="0" conaffinity="0"')
        pose = f'pos="{_pos(design)}" euler="{_euler(design)}"'
        massless = ' mass="0"' if inertial is None and k.name not in mins else ""
        out += f'{ind}  <geom type="mesh" mesh={_q(k.name)} rgba="{rgba}" {pose}{flags}{massless}/>\n'
        if prim is not None:
            out += f'{ind}  {_prim_geom_xml(prim, rgba, massless)}\n'
        elif not is_wheel and not is_prim and pieces is not None and has_col:
            for i in range(pieces.get(k.name, 0)):
                out += f'{ind}  <geom type="mesh" mesh={_q(piece_name(k.name, i))} rgba="{rgba}" {pose} group="3"{massless}/>\n'
    if _is_site(k, joint):
        aux_name = (aux_sites or {}).get(k.name, f"{k.name}_site")
        if k.site_kind is not None:
            out += f'{ind}  <site name={_q(aux_name)} pos="0 0 0" size="{_site_radius_m(k)}"/>\n'
        else:
            out += f'{ind}  <site name={_q(aux_name)} pos="0 0 0"/>\n'
        if _is_camera(k, joint):
            fovy = "" if k.fovy_deg is None else f' fovy="{_g(k.fovy_deg)}"'
            out += f'{ind}  <camera name={_q(k.name + "_cam")} pos="0 0 0" euler="{_ang(math.pi)} 0 0"{fovy}/>\n'
    for j in kids.get(k.name, ()):
        ck = links[j.child]
        if ck.site_kind is not None:
            rgba = SITE_RGBA.get(ck.site_kind, SITE_RGBA["point"])
            out += (f'{ind}  <site name={_q(ck.name)} pos="{_pos(j.origin)}" euler="{_euler(j.origin)}" '
                    f'type="sphere" size="{_site_radius_m(ck)}" rgba="{rgba}" group="4"/>\n')
    for st in (loop_sites or {}).get(k.name, ()):
        s_pos = " ".join(_fmt("%.8f", c) for c in st["pos_m"])
        s_quat = f' quat="{" ".join(_fmt("%.8f", c) for c in st["quat_wxyz"])}"' if st["quat_wxyz"] is not None else ""
        out += f'{ind}  <site name={_q(st["name"])} pos="{s_pos}"{s_quat} group="4" size="0.002"/>\n'
    if is_wheel and joint is not None and wheels_map is not None:
        ring = wheel_roller_ring(model, k, joint, wheels_map[k.name], output_dir)
        sz_s = _fmt("%.6f", ring["roller_radius_m"])
        for rol in ring["rollers"]:
            ri_idx = rol["index"]
            pos_s = " ".join(_fmt("%.6f", c) for c in rol["pos_m"])
            ax_s = _xyz(rol["axis"], _ang)
            ft_s = " ".join(_fmt("%.6f", c) for c in (*rol["p1_m"], *rol["p2_m"]))
            out += (f'{ind}  <body name={_q(f"{k.name}.r{ri_idx}")} pos="{pos_s}">\n'
                    f'{ind}    <joint name={_q(f"{k.name}.rj{ri_idx}")} type="hinge" axis="{ax_s}" limited="false" damping="0.0001"/>\n'
                    f'{ind}    <inertial pos="0 0 0" mass="0.0005" diaginertia="1e-7 1e-7 1e-7"/>\n'
                    f'{ind}    <geom name={_q(f"{k.name}.rg{ri_idx}")} type="capsule" fromto="{ft_s}" size="{sz_s}" '
                    f'contype="0" conaffinity="1" group="3" rgba="0.25 0.75 0.45 0.5"/>\n'
                    f'{ind}  </body>\n')
    for j in kids.get(k.name, ()):
        out += _body(model, links[j.child], j, kids, links, mins, free, diags, depth + 1, pieces, arms, output_dir,
                     aux_sites, planar, wheels_map, loop_sites)
    return out + f"{ind}</body>\n"


def contact_excludes(model: RobotModel) -> list[tuple[str, str]]:
    """要写的 <exclude> 对（无序对去重）：根焊接组、平面底盘与地面、[[mujoco.wheel]] 滚子与轮罩、[mujoco].exclude_contacts、[[mujoco.connect]]。"""
    out: list[tuple[str, str]] = []
    seen: set[frozenset[str]] = set()

    def add_pair(a: str, b: str) -> None:
        if a == b:
            return
        key = frozenset((a, b))
        if key not in seen:
            seen.add(key)
            out.append((a, b))

    bkind = base_kind(model)[0]
    wheels_map = _wheels_by_link(model)
    if model.plan.collision and (bkind in ("fixed", "planar") or wheels_map):
        kids = _kids(model)
        by_child = {j.child: j for j in model.joints}
        links_map = {k.name: k for k in model.links}

        def weld(start: str) -> list[str]:
            visited, stack = {start}, [start]
            while stack:
                for j in kids.get(stack.pop(), ()):
                    if j.type == "fixed" and j.child not in visited:
                        visited.add(j.child)
                        stack.append(j.child)
            return [k.name for k in model.links if k.name in visited]

        def weld_group(link_name: str) -> list[str]:
            cur = link_name
            while cur in by_child and by_child[cur].type == "fixed":
                cur = by_child[cur].parent
            return weld(cur)

        meshed = {k.name for k in model.links if k.collision and model.plan.meshes.get(k.name, [])}
        if bkind in ("fixed", "planar"):
            g0 = weld(model.root)
            in_g0 = set(g0)
            for j in model.joints:
                if j.parent in in_g0 and j.type != "fixed":
                    for a in g0:
                        if a in meshed:
                            for b in weld(j.child):
                                if b in meshed:
                                    add_pair(a, b)
            if bkind == "planar":
                for a in g0:
                    if a in meshed:
                        add_pair("world", a)
                for j in model.joints:
                    if j.parent in in_g0 and j.type == "continuous":
                        for b in weld(j.child):
                            if b in meshed or (b in wheels_map and links_map[b].collision):
                                add_pair("world", b)
                for w_link, wcfg in wheels_map.items():
                    add_pair("world", w_link)
                    wk = links_map[w_link]
                    if wk.collision and w_link in by_child:
                        for i in range(int(wcfg.get("rollers", 12))):
                            add_pair("world", f"{w_link}.r{i}")
        for w_link, wcfg in wheels_map.items():
            wk = links_map[w_link]
            j = by_child.get(w_link)
            if not wk.collision or j is None:
                continue
            n_rol = int(wcfg.get("rollers", 12))
            for p_body in weld_group(j.parent):
                if p_body in meshed:
                    for i in range(n_rol):
                        add_pair(p_body, f"{w_link}.r{i}")

    cfg = model.plan.mujoco
    for pair in cfg.get("exclude_contacts", ()):
        if isinstance(pair, (list, tuple)) and len(pair) == 2 and isinstance(pair[0], str) and isinstance(pair[1], str):
            add_pair(pair[0], pair[1])
    for conn in cfg.get("connects", ()):
        if isinstance(conn, dict) and isinstance(conn.get("body1"), str) and isinstance(conn.get("body2"), str):
            add_pair(conn["body1"], conn["body2"])
    for lp in getattr(model.plan, "loops", ()) or ():
        lk1 = lp.get("link1") if isinstance(lp, Mapping) else getattr(lp, "link1", None)
        lk2 = lp.get("link2") if isinstance(lp, Mapping) else getattr(lp, "link2", None)
        if isinstance(lk1, str) and isinstance(lk2, str):
            add_pair(lk1, lk2)
    return out


def _unique_sensor_name(base: str, used: set[str]) -> str:
    cand = base
    idx = 2
    while cand in used:
        cand = f"{base}_{idx}"
        idx += 1
    used.add(cand)
    return cand


def _sensor_xml(imu_links: list[LinkModel], site_links: Collection[LinkModel] = (),
                aux_sites: Mapping[str, str] | None = None) -> str:
    out = "  <sensor>\n"
    used_pfx: set[str] = set()
    used_names: set[str] = set()
    for k in imu_links:
        pfx = sensor_prefix(k.name)
        if pfx in used_pfx:
            pfx = k.name
        used_pfx.add(pfx)
        site = (aux_sites or {}).get(k.name, f"{k.name}_site")
        na = _unique_sensor_name(f"{pfx}_accel", used_names)
        ng = _unique_sensor_name(f"{pfx}_gyro", used_names)
        nq = _unique_sensor_name(f"{pfx}_quat", used_names)
        out += (f"    <accelerometer name={_q(na)} site={_q(site)}/>\n"
                f"    <gyro name={_q(ng)} site={_q(site)}/>\n"
                f"    <framequat name={_q(nq)} objtype=\"site\" objname={_q(site)}/>\n")
    for k in site_links:
        if k.site_kind == "touch":
            nt = _unique_sensor_name(f"{k.name}_touch", used_names)
            out += f"    <touch name={_q(nt)} site={_q(k.name)}/>\n"
        elif k.site_kind == "force":
            nf = _unique_sensor_name(f"{k.name}_force", used_names)
            nq = _unique_sensor_name(f"{k.name}_torque", used_names)
            out += (f"    <force name={_q(nf)} site={_q(k.name)}/>\n"
                    f"    <torque name={_q(nq)} site={_q(k.name)}/>\n")
    return out + "  </sensor>\n"


def _dfs_joints(model: RobotModel) -> list[JointModel]:
    """MuJoCo <worldbody> 深度优先遍历顺序下的全部非 fixed 关节（与 qpos 向量顺序完全一致）。"""
    kids = _kids(model)
    out: list[JointModel] = []

    def walk(link_name: str) -> None:
        for j in kids.get(link_name, ()):
            if j.type != "fixed":
                out.append(j)
            walk(j.child)

    walk(model.root)
    return out


def _prim_lowest_z_m(prim: PrimitiveFit, fr_mm: Frame) -> float:
    fr_m = Frame((fr_mm.origin[0] * MM, fr_mm.origin[1] * MM, fr_mm.origin[2] * MM), fr_mm.x, fr_mm.y, fr_mm.z)
    c_root = fr_m.point(prim.center)
    if prim.kind == "sphere":
        return c_root[2] - prim.size[0]
    if prim.kind == "box":
        dx, dy, dz = prim.size
        return c_root[2] - 0.5 * (dx * abs(fr_m.x[2]) + dy * abs(fr_m.y[2]) + dz * abs(fr_m.z[2]))
    u_root = norm(fr_m.direction(prim.axis))
    if prim.kind == "cylinder":
        r, h = prim.size[0], prim.size[1] * 0.5
        return c_root[2] - h * abs(u_root[2]) - r * math.sqrt(max(0.0, 1.0 - u_root[2] ** 2))
    r, h = prim.size[0], prim.size[1]
    p_pos = fr_m.point(add(prim.center, mul(prim.axis, h)))
    p_neg = fr_m.point(sub(prim.center, mul(prim.axis, h)))
    return min(p_pos[2], p_neg[2]) - r


def _lowest_z_at_pose_m(model: RobotModel, q_internal: Mapping[str, float], output_dir: Path | None,
                        dae_cache: dict[str, list[Vec]], prim_cache: dict[str, PrimitiveFit | None]) -> float | None:
    pose_frames = fk([replace(x, mimic=None) for x in model.joints], model.root, dict(q_internal))
    wheels_map = _wheels_by_link(model)
    by_child = {j.child: j for j in model.joints}
    colliding = [k for k in model.links if model.plan.collision and k.collision
                 and (model.plan.meshes.get(k.name) or k.prim_points or (k.name in wheels_map and k.name in by_child))]
    targets = colliding if colliding else [k for k in model.links if model.plan.meshes.get(k.name) or k.prim_points]
    lowest: float | None = None
    for k in targets:
        fr = pose_frames.get(k.name)
        if fr is None:
            continue
        z_k: float | None = None
        if model.plan.collision and k.collision and k.name in wheels_map and k.name in by_child:
            wkey = f"wheel:{k.name}"
            if wkey not in prim_cache:
                ring = wheel_roller_ring(model, k, by_child[k.name], wheels_map[k.name], output_dir)
                prim_cache[wkey] = PrimitiveFit("cylinder", ring["center_m"], ring["axis_u"],
                                                (ring["radius_m"], ring["width_m"]))
            prim = prim_cache[wkey]
            if prim is not None:
                z_k = _prim_lowest_z_m(prim, fr)
        elif model.plan.collision and k.collision and k.collision_shape != "mesh" and model.plan.meshes.get(k.name):
            if k.name not in prim_cache:
                prim_cache[k.name] = fit_primitive(model, k, output_dir)
            prim = prim_cache[k.name]
            if prim is not None:
                z_k = _prim_lowest_z_m(prim, fr)
        if z_k is None:
            if k.name not in dae_cache:
                verts_mm: list[Vec] = []
                if output_dir is not None and model.plan.meshes.get(k.name):
                    dae = Path(output_dir) / "meshes" / f"{k.name}.dae"
                    if dae.is_file():
                        verts, _ = dae_triangles(dae)
                        inv = k.cad_frame.inverse()
                        verts_mm = [inv.point((v[0] * 1000.0, v[1] * 1000.0, v[2] * 1000.0)) for v in verts]
                if not verts_mm and k.prim_points:
                    verts_mm = list(k.prim_points)
                dae_cache[k.name] = verts_mm
            pts_mm = dae_cache[k.name]
            if pts_mm:
                z_k = min(fr.point(p)[2] for p in pts_mm) * MM
        if z_k is not None:
            lowest = z_k if lowest is None else min(lowest, z_k)
    return lowest


def _keyframe_xml(model: RobotModel, rows: list[dict], free: bool, output_dir: Path | None = None,
                  planar: bool = False) -> str:
    poses = ordered_poses(model)
    if not poses:
        return ""
    dfs = _dfs_joints(model)
    wheels_map = _wheels_by_link(model)
    links_map = {k.name: k for k in model.links}
    kids = _kids(model)
    has_rollers = bool(model.plan.collision and any(links_map[n].collision and any(j.child == n for j in model.joints)
                                                    for n in wheels_map))
    if not free and not planar and not dfs and not has_rollers:
        return ""
    dae_cache: dict[str, list[Vec]] = {}
    prim_cache: dict[str, PrimitiveFit | None] = {}
    floor_z = 0.0
    if free:
        if model.plan.footprint:
            floor_z = 0.0
        elif model.ground_height_mm is not None:
            root_lk = next(k for k in model.links if k.name == model.root)
            floor_z = (model.ground_height_mm - dot(root_lk.cad_frame.origin, model.plan.up)) * MM
        else:
            cad_q = {x.name: x.zero_offset for x in model.joints}
            cad_low = _lowest_z_at_pose_m(model, cad_q, output_dir, dae_cache, prim_cache)
            floor_z = 0.0 if cad_low is None else cad_low
    by_jn = {j.name: j for j in model.joints}
    out = "  <keyframe>\n"
    for p in poses:
        q_int = pose_joint_values(model, p)
        qpos_parts: list[str] = []
        if free:
            low = _lowest_z_at_pose_m(model, q_int, output_dir, dae_cache, prim_cache)
            z_base = 0.0 if low is None else (floor_z - low)
            qpos_parts.append(f"0 0 {_fmt('%.6f', z_base)} 1 0 0 0")
        elif planar:
            qpos_parts.append("0 0 0")
        q_str: dict[str, str] = {}

        def fmt_joint(j: JointModel, seen: tuple[str, ...] = ()) -> str:
            if j.name in q_str:
                return q_str[j.name]
            f = _ang if _is_rot(j) else _len
            m = j.mimic
            master = by_jn.get(m.joint) if m is not None else None
            if m is None or master is None or j.name in seen:
                s = f(q_int.get(j.name, 0.0))
            else:
                q_m = float(fmt_joint(master, seen + (j.name,)))
                c0 = float(f(m.offset))
                c1 = float(_fmt("%.8g", _mimic_coef(j, master)))
                s = _fmt("%.8f" if _is_rot(j) else "%.6f", c0 + c1 * q_m)
            q_str[j.name] = s
            return s

        def walk_qpos(link_name: str) -> None:
            for j in kids.get(link_name, ()):
                if j.type != "fixed":
                    qpos_parts.append(fmt_joint(j))
                ck = links_map[j.child]
                if model.plan.collision and ck.collision and ck.name in wheels_map:
                    qpos_parts.extend(["0"] * int(wheels_map[ck.name].get("rollers", 12)))
                walk_qpos(j.child)

        walk_qpos(model.root)
        ctrl_attr = ""
        if rows:
            ctrl_parts: list[str] = []
            for r in rows:
                if r["kind"] == "velocity":
                    ctrl_parts.append("0")
                else:
                    j = by_jn[r["joint"]]
                    ctrl_parts.append(fmt_joint(j))
            ctrl_attr = f' ctrl="{" ".join(ctrl_parts)}"'
        out += f'    <key name={_q(p.name)} qpos="{" ".join(qpos_parts)}"{ctrl_attr}/>\n'
    return out + "  </keyframe>\n"


def mjcf_text(model: RobotModel, diags: Diagnostics, obj_links: Collection[str] = (), pieces: Mapping[str, int] | None = None,
              output_dir: Path | None = None) -> str:
    """obj_links：网格写成 .obj 的 link（面数超过 STL_MAX_FACES 的）；其余写 .stl。
    pieces：link → 碰撞块数。只在 pieces 不是 None 且 collision 为真时才用：显示 geom 改成 group 2 不碰撞，再每块写一个 group 3 的碰撞 geom。"""
    by_name = {j.name: j for j in model.joints}
    links = {k.name: k for k in model.links}
    kids = _kids(model)
    bkind = base_kind(model)[0]
    free = bkind == "free"
    planar = bkind == "planar"
    wheels_map = _wheels_by_link(model)
    out = (f'<!-- 由 Furdf {furdf.__version__} 生成。不要手改：改配置后重跑 -->\n'
           f'<mujoco model={_q(model.plan.robot)}>\n'
           f'  {COMPILER}\n  {OPTION}\n')
    meshed = [k.name for k in model.links if model.plan.meshes.get(k.name, [])]
    if meshed:
        out += "  <asset>\n" + "".join(f'    <mesh name={_q(n)} file={_q(n + (".obj" if n in obj_links else ".stl"))}/>\n' for n in meshed)
        if pieces is not None and model.plan.collision:
            out += "".join(f'    <mesh name={_q(piece_name(n, i))} file={_q(piece_file(n, i))}/>\n'
                           for n in meshed if links[n].collision and links[n].collision_shape == "mesh" and n not in wheels_map
                           for i in range(pieces.get(n, 0)))
        out += "  </asset>\n"
    mins = set(min_mass_links(model))
    arms = joint_armature(model)
    for name, v in motor_armature(model).items():
        arms[name] = arms.get(name, 0.0) + v
    aux_sites = _plan_aux_site_names(model)
    taken_sites = {k.name for k in model.links if k.site_kind is not None} | set(aux_sites.values())
    loop_sites, loop_eqs = plan_loop_mjcf(model, taken_sites)
    out += ("  <worldbody>\n"
            + _body(model, links[model.root], None, kids, links, mins, free, diags, 2, pieces, arms, output_dir,
                    aux_sites, planar, wheels_map, loop_sites)
            + "  </worldbody>\n")
    ex = contact_excludes(model)
    if ex:
        out += "  <contact>\n" + "".join(f"    <exclude body1={_q(a)} body2={_q(b)}/>\n" for a, b in ex) + "  </contact>\n"
    eq = ""
    for j in model.joints:
        m = j.mimic
        master = by_name.get(m.joint) if m is not None else None
        if m is None or master is None:
            continue
        mult = _mimic_coef(j, master)
        off = (_ang if _is_rot(j) else _len)(m.offset)
        eq += f'    <joint joint1={_q(j.name)} joint2={_q(m.joint)} polycoef="{off} {_fmt("%.8g", mult)} 0 0 0"/>\n'
    for conn in model.plan.mujoco.get("connects", ()):
        if isinstance(conn, dict) and "body1" in conn and "body2" in conn and "anchor_mm" in conn:
            anc = _xyz(tuple(conn["anchor_mm"]), _len)
            eq += f'    <connect body1={_q(conn["body1"])} body2={_q(conn["body2"])} anchor="{anc}"/>\n'
    for row in loop_eqs:
        sr_attr = f' solref="{_g(row["solref"][0])} {_g(row["solref"][1])}"' if row["solref"] is not None else ""
        eq += f'    <{row["tag"]} name={_q(row["name"])} site1={_q(row["site1"])} site2={_q(row["site2"])}{sr_attr}/>\n'
    if eq:
        out += f"  <equality>\n{eq}  </equality>\n"
    rows = actuator_table(model, diags)
    if rows:
        out += _actuator_xml(rows)
    imu_links = [k for k in model.links if k.is_imu]
    sensor_sites = [k for k in model.links if k.site_kind in ("touch", "force")]
    if imu_links or sensor_sites:
        out += _sensor_xml(imu_links, sensor_sites, aux_sites)
    out += _keyframe_xml(model, rows, free, output_dir, planar)
    return out + "</mujoco>\n"


def scene_text(model: RobotModel, floor_z_m: float, boxes: dict[str, list[float]]) -> str:
    out = (f"<!-- {SCENE_NOTE.format(model.plan.robot + '.xml')} -->\n<mujoco model={_q(model.plan.robot + '_scene')}>\n"
           f'  <include file={_q(model.plan.robot + ".xml")}/>\n')
    if boxes:
        lo = [min(b[i] for b in boxes.values()) for i in range(3)]
        hi = [max(b[i + 3] for b in boxes.values()) for i in range(3)]
        center = " ".join(_fmt("%.6g", (lo[i] + hi[i]) / 2) for i in range(3))
        extent = math.sqrt(sum((hi[i] - lo[i]) ** 2 for i in range(3))) / 2
        if extent > 0:
            out += f'  <statistic center="{center}" extent="{_fmt("%.6g", extent)}"/>\n'
    return (out + '  <worldbody>\n'
            '    <light name="sun" pos="0 0 3" dir="0 0 -1" directional="true"/>\n'
            f'    <geom name="floor" type="plane" size="0 0 0.05" pos="0 0 {_fmt("%.6f", floor_z_m)}" rgba="0.6 0.65 0.7 1"/>\n'
            '  </worldbody>\n</mujoco>\n')

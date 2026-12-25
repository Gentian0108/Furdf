"""写 MuJoCo 的 MJCF 和场景文件：模型 → 文本。数值和 URDF 用同一套换算、同一套格式（读回来逐位相同）。也读回 MJCF 成 UrdfDoc，好和 URDF 比。"""
from __future__ import annotations

import math
import re
import xml.etree.ElementTree as ET
from collections.abc import Collection, Mapping
from dataclasses import replace
from pathlib import Path
from xml.sax.saxutils import quoteattr

import furdf

from .config import FOOTPRINT_LINK, sensor_prefix
from .diag import Diagnostics
from .kinds.joint_types import PLACEHOLDER_EFFORT
from .meshfmt import dae_triangles
from .model import JointModel, LinkModel, PoseModel, RobotModel
from .tree import fk, mimic_gain
from .urdf import (MM, PrimitiveFit, UrdfDoc, UrdfInertial, UrdfJoint, UrdfVisual, _ang, _fmt, _is_rot, _len, _root_link, _xyz,
                   axis_rpy, compare_axes, compare_frames, compare_inertia, fit_primitive)
from .vec import Frame, Vec, add, dot, length, mul, norm, sub

STL_MAX_FACES = 200000     # MuJoCo 的 STL 读取器对每个文件的硬限制（1–200000 个面）；超过的 link 改写 OBJ，OBJ 没有这个上限
GRAY = (0.7, 0.7, 0.7, 1.0)  # 和 blender/link_meshes._GRAY 相同
MIN_MASS = 0.001  # kg
MIN_INERTIA = 1e-6  # kg·m²
G = 9.81                        # m/s²；默认执行器的刚度要在任何姿态、任何安装朝向下撑住自重
SAG_ANGLE = math.radians(1.0)   # 自重允许把转动关节压偏这么多（rad）
SAG_SLIDE = 0.001               # 滑动关节（m）
MIN_DIAG = "1e-9 1e-9 1e-9"
FRAME_TOL_MM = 0.001
FRAME_TOL_DEG = 0.001
REL_TOL = 1e-6
# 别的场景 include 这份文件时，下面两行会一起贴过去。所以 compiler 里不写 inertiafromgeom="false"：写了，用户自己加的、没写惯量的物体就没有质量，编译报错
COMPILER = '<compiler angle="radian" eulerseq="XYZ" meshdir="meshes" autolimits="true"/>'
# implicitfast（MuJoCo 2.3.3 起有）：默认的 Euler 把位置执行器的 kv 项显式积分，加载状态（关节全 0、ctrl = 0）下会振荡
# cone、impratio：默认的棱锥摩擦锥会让夹住的东西慢慢滑出去（SO-101 夹 10 g 的方块，10 秒内就掉了）；这样写，夹 200 g 过 10 秒只滑几毫米
OPTION = '<option integrator="implicitfast" cone="elliptic" impratio="10"/>'
PIECE_DIR = "collision"    # meshes/collision/：CoACD 分出的凸块 STL
SCENE_NOTE = "这个文件每次构建都会重写；要加东西，另建一个文件 include 它（只要机器人、不要地面和光源，就 include `{}`）"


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


def base_kind(model: RobotModel) -> tuple[str, str]:
    want = model.plan.mujoco.get("base", "auto")
    if want == "free":
        return "free", "配置写了 base = \"free\""
    if want == "fixed":
        return "fixed", "配置写了 base = \"fixed\""
    if model.plan.footprint:
        return "free", "配置里 footprint = true，按带轮底盘当自由底座"
    return "fixed", "没有 footprint，按机械臂当固定底座"


def _kids(model: RobotModel) -> dict[str, list[JointModel]]:
    out: dict[str, list[JointModel]] = {}
    for j in model.joints:
        out.setdefault(j.parent, []).append(j)
    return out


def min_mass_links(model: RobotModel) -> list[str]:
    """带关节（或自由底座根）的 link，和用 fixed 焊在它下面的所有 link 合起来质量为 0 的，按 link 顺序。"""
    kids, parent = _kids(model), {j.child: j for j in model.joints}
    free_root = base_kind(model)[0] == "free"
    out = []
    for k in model.links:
        pj = parent.get(k.name)
        if not ((pj is not None and pj.type != "fixed") or (pj is None and free_root)):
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
    """每个有网格的 link 一项 [xmin, ymin, zmin, xmax, ymax, zmax]（米，根 link 坐标系，CAD 姿态）。读输出文件夹 meshes/<link>.dae；缺文件的 link 不出现。progress(link 名) 在读每个网格前调一次。
    顶点先经 URDF 的 visual origin（设计坐标 → link 坐标系），再经 CAD 姿态下的 fk 变到根 link 坐标系。"""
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
    # (link, 它在所在刚性组里的坐标系, 组原点离轴距离的上界)；None = 还在本关节的刚性组里，距离是精确的。长度 mm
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
                v = (dot(fr.x, u), dot(fr.y, u), dot(fr.z, u))      # 轴换到 link 坐标系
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
    """关节在所有姿态、所有安装朝向下最不利的负载（上界）：(惯量, 重力负载)。
    转动：绕关节轴的转动惯量 kg·m²、重力矩 N·m；滑动：质量 kg、重力 N。没有质量数据的 link 按 0。
    焊在关节子 link 上的刚性组按精确的离轴距离、惯量和合质心算；过了下一个活动关节姿态未知：离轴距离 ≤ 那个关节原点的上界 + 原点到质心的直线距离
    （滑动关节再加最大行程），绕质心的惯量 ≤ 张量迹的一半。mimic 从动关节一起算进来：互相是上下级的关节之间有交叉项，惯量取 (Σ|倍数|·√I)²。"""
    kids_of = {j.name: j.child for j in model.joints}
    groups: list[tuple[set[str], set[str], list[tuple[float, float]]]] = []      # (子 link, 子树, [(|倍数|, I)])：上下级相连的归一组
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
    """要补 armature（关节处的附加转子惯量，kg·m² 或 kg）的关节 → 补多少。只在配了执行器、且有 mimic 从动时才会有。
    从动经（软的）等式约束挂在主动执行器上，增益按合起来的惯量配；MuJoCo 解约束时不计执行器阻尼，主动自己的惯量太小就会发散。
    所以从动部分有多少惯量，主动关节就补多少。连着跟的 mimic，中间的关节自己也是主动，一样补。"""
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
    """关节 → 电机型号给的转子惯量（kg·m²）。没写 motor 或条目里没有的不在里面。和配不配执行器无关。"""
    return {j.name: j.motor.armature for j in model.joints if j.motor is not None and j.motor.armature is not None}


def actuator_table(model: RobotModel, diags: Diagnostics) -> list[dict]:
    cfg = model.plan.mujoco
    if cfg.get("actuators", "auto") == "none":
        return []
    omega = 2.0 * math.pi * float(cfg.get("response_hz", 5.0))
    arms, rotors = joint_armature(model), motor_armature(model)
    rows = []
    for j in model.joints:
        if j.type == "fixed" or j.mimic is not None:
            continue
        ov = cfg.get("overrides", {}).get(j.name, {})
        rot, lim = _is_rot(j), j.limit
        floor = MIN_INERTIA if rot else MIN_MASS
        (inertia, gravity), source = joint_load(model, j.name), "inertia"
        coupled = _coupled(model, j.name)
        inertia += sum(k * k * arms.get(n, 0.0) for n, k in coupled)      # 补的 armature 也要靠执行器带，增益按补完的惯量算
        inertia += rotors.get(j.name, 0.0)      # 转子惯量同理；只有主动关节能写 motor
        floored = inertia < floor
        if floored:
            inertia, source = floor, "floor"
        kind = "velocity" if j.type == "continuous" else "position"
        if kind == "velocity":
            kp, kv = None, ov["kv"] if "kv" in ov else inertia * omega
        elif "kp" in ov:
            kp, kv = ov["kp"], 2.0 * math.sqrt(ov["kp"] * inertia)
        else:     # 两个里大的：跟得上（response_hz）和撑得住自重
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
        if kind == "velocity" and j.motor is not None:      # continuous 的 limit 是 None，数只在 motor 上
            top = float(_ang(j.motor.velocity))
            ctrlrange, forcerange = [-top, top], [-float(j.motor.effort), float(j.motor.effort)]
        rows.append({"joint": j.name, "kind": kind, "kp": kp, "kv": kv, "source": source, "ctrlrange": ctrlrange, "forcerange": forcerange})
        if j.name in arms:
            rows[-1]["armature"] = {n: arms[n] for n, _ in coupled if n in arms}
        if j.name in rotors:
            rows[-1]["motor_armature"] = rotors[j.name]
    return rows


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


_MOUNT_TOKENS = frozenset({"mount", "bracket", "holder", "plate", "stand", "support"})


def _is_camera(k: LinkModel, joint: JointModel | None = None) -> bool:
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
    """写 site 的 link：有 sensor_type 的传感器、标记了 is_imu 的传感器、纯坐标系 link（frame_only，footprint 除外；传感器的附加坐标系也是这种）、通过 _is_camera 的相机 link。
    留下的缺口：有零件、没写 type、名字里也没有 camera 的自写传感器（且未标记 imu），模型里和普通 link 分不开，得不到 site。"""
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
          output_dir: Path | None = None) -> str:
    ind = "  " * depth
    pos, eul = ("0 0 0", None) if joint is None else (_pos(joint.origin), _euler(joint.origin))
    out = f'{ind}<body name={_q(k.name)} pos="{pos}"' + (f' euler="{eul}"' if eul is not None else "") + ">\n"
    if joint is None and free:
        out += f"{ind}  <freejoint/>\n"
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
    if model.plan.meshes.get(k.name, []):
        design = Frame.identity().express_in(k.cad_frame)
        rgba = " ".join("%g" % c for c in (k.color or GRAY))
        has_col = model.plan.collision and k.collision
        is_prim = k.collision_shape != "mesh"
        prim = fit_primitive(model, k, output_dir) if (has_col and is_prim) else None
        if is_prim:
            flags = ' contype="0" conaffinity="0" group="2"' if prim is not None else ' contype="0" conaffinity="0"'
        else:
            split = pieces is not None and has_col      # 0.5 写法：显示 geom 不碰撞（group 2），碰撞交给凸块（group 3）
            flags = ' contype="0" conaffinity="0" group="2"' if split else ("" if has_col else ' contype="0" conaffinity="0"')
        pose = f'pos="{_pos(design)}" euler="{_euler(design)}"'
        massless = ' mass="0"' if inertial is None and k.name not in mins else ""      # 上面没写 <inertial>：不写明质量 0，MuJoCo 会按网格体积给它补一份
        out += f'{ind}  <geom type="mesh" mesh={_q(k.name)} rgba="{rgba}" {pose}{flags}{massless}/>\n'
        if prim is not None:
            out += f'{ind}  {_prim_geom_xml(prim, rgba, massless)}\n'
        elif not is_prim and pieces is not None and has_col:
            for i in range(pieces.get(k.name, 0)):
                out += f'{ind}  <geom type="mesh" mesh={_q(piece_name(k.name, i))} rgba="{rgba}" {pose} group="3"{massless}/>\n'
    if _is_site(k, joint):
        out += f'{ind}  <site name={_q(k.name + "_site")} pos="0 0 0"/>\n'
        if _is_camera(k, joint):   # 光学系（Z 朝前、Y 朝下）→ MuJoCo 相机（看 −Z、上 +Y）：绕 X 转 π
            fovy = "" if k.fovy_deg is None else f' fovy="{_g(k.fovy_deg)}"'
            out += f'{ind}  <camera name={_q(k.name + "_cam")} pos="0 0 0" euler="{_ang(math.pi)} 0 0"{fovy}/>\n'
    for j in kids.get(k.name, ()):
        out += _body(model, links[j.child], j, kids, links, mins, free, diags, depth + 1, pieces, arms, output_dir)
    return out + f"{ind}</body>\n"


def contact_excludes(model: RobotModel) -> list[tuple[str, str]]:
    """要写的 <exclude> 对（无序对去重）：
    1) 固定底座且开启碰撞时，世界焊接组 G0 里有碰撞网格的 link 和每个挂在 G0 上能动关节子焊接组里有碰撞网格的 link 两两排除；
    2) 配置里 [mujoco].exclude_contacts 手写的对；
    3) 配置里 [[mujoco.connect]] 闭环连接的两端（免得铰接处在销轴位置自碰撞）。"""
    out: list[tuple[str, str]] = []
    seen: set[frozenset[str]] = set()

    def add(a: str, b: str) -> None:
        if a == b:
            return
        key = frozenset((a, b))
        if key not in seen:
            seen.add(key)
            out.append((a, b))

    if base_kind(model)[0] == "fixed" and model.plan.collision:
        kids = _kids(model)

        def weld(start: str) -> list[str]:
            visited, stack = {start}, [start]
            while stack:
                for j in kids.get(stack.pop(), ()):
                    if j.type == "fixed" and j.child not in visited:
                        visited.add(j.child)
                        stack.append(j.child)
            return [k.name for k in model.links if k.name in visited]

        meshed = {k.name for k in model.links if k.collision and model.plan.meshes.get(k.name, [])}
        g0 = weld(model.root)
        in_g0 = set(g0)
        for j in model.joints:
            if j.parent in in_g0 and j.type != "fixed":
                for a in g0:
                    if a in meshed:
                        for b in weld(j.child):
                            if b in meshed:
                                add(a, b)

    cfg = model.plan.mujoco
    for pair in cfg.get("exclude_contacts", ()):
        if isinstance(pair, (list, tuple)) and len(pair) == 2 and isinstance(pair[0], str) and isinstance(pair[1], str):
            add(pair[0], pair[1])
    for conn in cfg.get("connects", ()):
        if isinstance(conn, dict) and isinstance(conn.get("body1"), str) and isinstance(conn.get("body2"), str):
            add(conn["body1"], conn["body2"])
    return out


def _sensor_xml(imu_links: list[LinkModel]) -> str:
    out = "  <sensor>\n"
    used: set[str] = set()
    for k in imu_links:
        pfx = sensor_prefix(k.name)
        if pfx in used:
            pfx = k.name
        used.add(pfx)
        site = f"{k.name}_site"
        out += (f"    <accelerometer name={_q(pfx + '_accel')} site={_q(site)}/>\n"
                f"    <gyro name={_q(pfx + '_gyro')} site={_q(site)}/>\n"
                f"    <framequat name={_q(pfx + '_quat')} objtype=\"site\" objname={_q(site)}/>\n")
    return out + "  </sensor>\n"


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
    colliding = [k for k in model.links if model.plan.collision and k.collision and (model.plan.meshes.get(k.name) or k.prim_points)]
    targets = colliding if colliding else [k for k in model.links if model.plan.meshes.get(k.name) or k.prim_points]
    lowest: float | None = None
    for k in targets:
        fr = pose_frames.get(k.name)
        if fr is None:
            continue
        z_k: float | None = None
        if model.plan.collision and k.collision and k.collision_shape != "mesh" and model.plan.meshes.get(k.name):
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


def _keyframe_xml(model: RobotModel, rows: list[dict], free: bool, output_dir: Path | None = None) -> str:
    poses = ordered_poses(model)
    if not poses:
        return ""
    dfs = _dfs_joints(model)
    if not free and not dfs:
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
                # c0 + c1 * q_m 已经是 MuJoCo 单位（rad 或 m），直接用 %.8f / %.6f 格式化使等式残差 < 0.5e-8
                s = _fmt("%.8f" if _is_rot(j) else "%.6f", c0 + c1 * q_m)
            q_str[j.name] = s
            return s

        for j in dfs:
            qpos_parts.append(fmt_joint(j))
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
    pieces：link → 碰撞块数。只在 pieces 不是 None 且 collision 为真时才用：显示 geom 改成 group 2 不碰撞，再每块写一个 group 3 的碰撞 geom。
    pieces 是 None 或 collision 为假时，输出和 0.4 逐字节相同。"""
    by_name = {j.name: j for j in model.joints}
    links = {k.name: k for k in model.links}
    kids = _kids(model)
    free = base_kind(model)[0] == "free"
    out = (f'<!-- 由 Furdf {furdf.__version__} 生成。不要手改：改配置后重跑 -->\n'
           f'<mujoco model={_q(model.plan.robot)}>\n'
           f'  {COMPILER}\n  {OPTION}\n')
    meshed = [k.name for k in model.links if model.plan.meshes.get(k.name, [])]
    if meshed:
        out += "  <asset>\n" + "".join(f'    <mesh name={_q(n)} file={_q(n + (".obj" if n in obj_links else ".stl"))}/>\n' for n in meshed)
        if pieces is not None and model.plan.collision:
            out += "".join(f'    <mesh name={_q(piece_name(n, i))} file={_q(piece_file(n, i))}/>\n'
                           for n in meshed if links[n].collision and links[n].collision_shape == "mesh"
                           for i in range(pieces.get(n, 0)))
        out += "  </asset>\n"
    mins = set(min_mass_links(model))
    arms = joint_armature(model)
    for name, v in motor_armature(model).items():      # 关节上写的 armature = mimic 补偿 + 转子惯量
        arms[name] = arms.get(name, 0.0) + v
    out += "  <worldbody>\n" + _body(model, links[model.root], None, kids, links, mins, free, diags, 2, pieces, arms, output_dir) + "  </worldbody>\n"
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
    if eq:
        out += f"  <equality>\n{eq}  </equality>\n"
    rows = actuator_table(model, diags)
    if rows:
        out += _actuator_xml(rows)
    imu_links = [k for k in model.links if k.is_imu]
    if imu_links:
        out += _sensor_xml(imu_links)
    out += _keyframe_xml(model, rows, free, output_dir)
    return out + "</mujoco>\n"


def floor_height_m(model: RobotModel, boxes: dict[str, list[float]]) -> tuple[float, str]:
    if model.plan.footprint:
        return 0.0, "footprint 底盘着地，地面就是根坐标系的 z = 0"
    if model.ground_height_mm is not None:
        root = next(k for k in model.links if k.name == model.root)
        return (model.ground_height_mm - dot(root.cad_frame.origin, model.plan.up)) * MM, "构建时算出的地面高度"
    if boxes:
        return min(b[2] for b in boxes.values()), "网格最低点（ground = \"none\"，没有地面高度）"
    return 0.0, "没有网格可量，取根坐标系的 z = 0"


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


_TENSOR = ("xx", "yy", "zz", "xy", "yz", "xz")


def structure_diffs(mj: UrdfDoc, ur: UrdfDoc, skip_mass: Collection[str] = ()) -> list[str]:
    """空表 = 一致。每条一句中文。MuJoCo 没有 fixed 关节元素，固定关节在 MJCF 里没有名字（读回时叫 <子 link>_fixed）：所以关节按子 link 对应，固定关节不比名字（活动关节比名字）；mimic、质量、质心、惯量逐项比。"""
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
        floor = 1e-9 * (y.inertia[0] + y.inertia[1] + y.inertia[2])      # 积项接近 0 时的绝对容差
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

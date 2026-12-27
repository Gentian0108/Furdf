"""总解析：第一段把配置、结构清单、传感器库、标定拼成 BuildPlan（不需要网格）；第二段 finish_model 定地面、加 footprint。"""
from __future__ import annotations

import copy
import dataclasses
import math
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

from . import frames, loops, mass, vec
from .calib import apply_calib, entry_from_json, entry_to_json
from .claim import Finder, claim, claimed_bbox
from .config import (FOOTPRINT_JOINT, FOOTPRINT_LINK, PLANAR_JOINTS, PRIMITIVE_SHAPES, CalibEntry, Config, JointCfg, SensorCfg, SiteCfg,
                     sensor_joint_name, site_joint_name)
from .diag import Diagnostics
from .kinds.anchors import resolve_anchor
from .kinds.directions import has_explicit_sign, resolve_axis_line, resolve_direction
from .kinds.grounds import ground_height
from .kinds.joint_types import ZERO_LIMIT_EPS
from .kinds.origins import resolve_origin
from .model import BuildPlan, JointModel, LinkModel, MotorUse, PoseModel, RobotModel
from .motor_lib import MotorEntry
from .names import PartPattern, similar
from .schema import get_kind
from .sensor_lib import SensorEntry, check_entry_use, check_orientation, expand_extra_frames, shell_size
from .structure import AXIS_PARALLEL_COS, Cylinder, Structure, Target, merge_cylinders
from .tree import check_mimic, check_tree, fk, mimic_gain, path_between
from .vec import Frame, Line, Vec

AXIS_EPS = 1e-6
ON_AXIS_TOL_MM = 1e-6
CONNECT_TOL_MM = 0.01


@dataclass
class Resolved:
    plan: BuildPlan
    owner: dict[tuple[int, int], str]
    ground_targets: set[tuple[int, int]] | None


class _Ctx:
    """实现 ResolveContext；shortcut 让传感器自己的 part 写法直接得到已找到的目标（子树内查找时也不落空）。"""

    def __init__(self, structure: Structure, diags: Diagnostics, front: Vec, up: Vec, finder: Finder,
                 shortcut: tuple[PartPattern, Target] | None = None) -> None:
        self.structure, self.diags, self.front, self.up = structure, diags, front, up
        self.finder = finder
        self.shortcut = shortcut
        self.last: Target | None = None

    def find_one(self, pattern: PartPattern, where: str) -> Target | None:
        if self.shortcut is not None and pattern is self.shortcut[0]:
            self.last = self.shortcut[1]
        else:
            self.last = self.finder.find_one(pattern, where)
        return self.last

    def find_all(self, patterns: Sequence[PartPattern], where: str) -> list[Target]:
        return self.finder.find_all(patterns, where)


@dataclass
class _Edge:
    kind: str  # "joint" | "sensor" | "extra"
    name: str  # 关节名
    parent: str
    child: str
    joint: JointCfg | None = None
    sensor: SensorCfg | None = None
    entry: SensorEntry | None = None
    target: Target | None = None
    extra: Frame | None = None
    extra_fovy: float | None = None
    extra_imu: bool = False
    bad: bool = False


@dataclass
class _Sensors:
    targets: dict[str, Target] = field(default_factory=dict)
    entries: dict[str, SensorEntry] = field(default_factory=dict)
    bad: set[str] = field(default_factory=set)
    checks: list[dict] = field(default_factory=list)


def _path_text(structure: Structure, t: Target) -> str:
    return "+".join(structure.instances[t.instance].path)


def _axis_anchor_text(spec: str | dict, ctx: _Ctx, a: Vec, p: Vec | None) -> str:
    if isinstance(spec, str):
        return f"direction {spec}"
    if "vector" in spec:
        return "vector (" + ",".join(f"{v:.4g}" for v in a) + ")"
    feature, t = spec.get("feature", "?"), ctx.last
    if t is None:
        return str(feature)
    if feature in ("cylinder", "largest_cylinder") and p is not None:
        for c in ctx.structure.cylinders(t):
            on_line = vec.length(vec.sub(p, Line(c.origin, c.axis).closest_point(p))) < 1e-6
            if on_line and abs(vec.dot(vec.norm(c.axis), vec.norm(a))) > 1 - 1e-9:
                return f"cylinder r={c.radius:.1f} mm @ {_path_text(ctx.structure, t)}"
    return f"{feature} @ {_path_text(ctx.structure, t)}"


def _origin_anchor_text(spec: dict, ctx: _Ctx) -> str:
    if "feature" in spec:
        t = ctx.last
        return f"{spec['feature']} @ {_path_text(ctx.structure, t)}" if t is not None and spec["feature"] != "point" else str(spec["feature"])
    return "on_axis_at" if "on_axis_at" in spec else "centroid"


def _sensor_parts(config: Config, library: dict[str, SensorEntry], finder: Finder, structure: Structure, diags: Diagnostics) -> _Sensors:
    out = _Sensors()
    for s in config.sensors:
        if s.part is not None:
            t = finder.find_one(s.part, f"{s.where}.part")
            if t is not None:
                out.targets[s.name] = t
        if s.type is None:
            continue
        entry = library.get(s.type)
        if entry is None:
            diags.error("E601", f"{s.where}.type", f"未知的传感器类型 {s.type!r}：传感器库里没有这个条目", "写库里已有的条目名，或不写 type、手写 origin 和 axes", candidates=list(library))
            out.bad.add(s.name)
            continue
        out.entries[s.name] = entry
        t = out.targets.get(s.name)
        if t is not None:
            size = shell_size(entry, structure, t)[0]
            ok = check_entry_use(entry, structure, t, f"{s.where}.part", diags)
            out.checks.append({"sensor": s.name, "entry": entry.name, "status": entry.status,
                               "expected_mm": None if entry.shell_size_mm is None else list(entry.shell_size_mm),
                               "actual_mm": None if size is None else list(size), "tol_mm": entry.shell_tol_mm, "ok": ok})
    return out


def _list_edges(config: Config, sens: _Sensors, diags: Diagnostics) -> tuple[list[str], list[_Edge]]:
    names = [lk.name for lk in config.links] + [s.name for s in config.sensors]
    edges = [_Edge("joint", j.name, j.parent, j.child, joint=j) for j in config.joints]
    link_owner = {n.lower(): n for n in names}
    joint_owner = {e.name.lower(): e.name for e in edges}
    for s in config.sensors:  # 后声明的传感器的关节名也要先登记，免得漏报
        joint_owner.setdefault(sensor_joint_name(s.name).lower(), sensor_joint_name(s.name))
    for st in config.sites:
        if isinstance(st.name, str) and st.name:
            link_owner.setdefault(st.name.lower(), st.name)
            joint_owner.setdefault(site_joint_name(st.name).lower(), site_joint_name(st.name))
    if config.base.footprint:
        link_owner.setdefault(FOOTPRINT_LINK.lower(), FOOTPRINT_LINK)
        joint_owner.setdefault(FOOTPRINT_JOINT.lower(), FOOTPRINT_JOINT)
    if config.mujoco.enabled and config.mujoco.base == "planar":
        for jn in PLANAR_JOINTS:
            joint_owner.setdefault(jn.lower(), jn)
    for s in config.sensors:
        jname = sensor_joint_name(s.name)
        joint_owner.setdefault(jname.lower(), jname)
        entry = sens.entries.get(s.name)
        edges.append(_Edge("sensor", jname, s.parent, s.name, sensor=s, entry=entry, target=sens.targets.get(s.name), bad=s.name in sens.bad))
        if entry is None or not s.extra_frames:
            continue
        for (lname, jn, frame), ef in zip(expand_extra_frames(s.name, entry), entry.extra_frames):
            for kind, space, name in (("link", link_owner, lname), ("joint", joint_owner, jn)):
                other = space.get(name.lower())
                if other is not None:
                    diags.error("E104", f"{s.where}.type", f"传感器条目 {entry.name} 自动生成的{kind}名 {name} 和 {other} 重名（不区分大小写）",
                                "改传感器名、改那个 link / 关节的名字，或写 extra_frames = false")
                else:
                    space[name.lower()] = name
            names.append(lname)
            edges.append(_Edge("extra", jn, s.name, lname, sensor=s, entry=entry, extra=frame,
                               extra_fovy=getattr(ef, "fovy_deg", None), extra_imu=bool(getattr(ef, "imu", False))))
    return names, edges


def _placeholder(e: _Edge) -> JointModel:
    j = e.joint  # 只为查树和 mimic：类型和 mimic 取配置的，位姿不用
    return JointModel(e.name, j.type if j else "fixed", e.parent, e.child, Frame.identity(), None, None, j.mimic if j else None, 0.0, False, {})


def _color(c: tuple[float, float, float] | None) -> tuple[float, float, float, float] | None:
    return None if c is None else (c[0], c[1], c[2], 1.0)


def _perp_basis(a: Vec) -> tuple[Vec, Vec]:
    ref = (1.0, 0.0, 0.0) if abs(a[0]) < 0.9 else (0.0, 1.0, 0.0)
    u2 = vec.norm(vec.cross(a, ref))
    u1 = vec.cross(u2, a)
    return u1, u2


def _body_sample_local(body) -> list[Vec]:
    """实体局部采样点（mm）：若是单轴包络圆柱则采样两端圆周 32 点（避免 AABB 角点把半径放大 √2），否则取局部包围盒 8 角点。"""
    if body.cylinders:
        local_cyls = merge_cylinders(list(body.cylinders))
        if len(local_cyls) == 1:
            c = local_cyls[0]
            a = vec.norm(c.axis)
            p0 = vec.add(c.origin, vec.mul(a, c.t_min))
            p1 = vec.add(c.origin, vec.mul(a, c.t_max))
            tol = max(0.1, 1e-3 * c.radius)
            ok = True
            for i in range(3):
                rp = c.radius * math.sqrt(max(0.0, 1.0 - a[i] * a[i]))
                lo_i, hi_i = min(p0[i], p1[i]) - rp, max(p0[i], p1[i]) + rp
                if abs(lo_i - body.bbox_min[i]) > tol or abs(hi_i - body.bbox_max[i]) > tol:
                    ok = False
                    break
            if ok:
                u1, u2 = _perp_basis(a)
                pts: list[Vec] = []
                for k in range(16):
                    ang = 2.0 * math.pi * k / 16.0
                    rim = vec.add(vec.mul(u1, c.radius * math.cos(ang)), vec.mul(u2, c.radius * math.sin(ang)))
                    pts.append(vec.add(p0, rim))
                    pts.append(vec.add(p1, rim))
                return pts
    lo, hi = body.bbox_min, body.bbox_max
    return [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _link_prim_fallback(structure: Structure, owner: Mapping[tuple[int, int], str], link_name: str,
                        cad_frame: Frame, shape: str) -> tuple[Vec | None, tuple[Vec, ...]]:
    """无 DAE 时的几何兜底与主圆柱轴（都在 link 的 cad_frame 下，长度 mm）。"""
    leaves = [(inst_id, body_idx) for (inst_id, body_idx), who in sorted(owner.items()) if who == link_name]
    if not leaves:
        return None, ()
    inv = cad_frame.inverse()
    raw_cyls: list[Cylinder] = []
    pts: list[Vec] = []
    for inst_id, body_idx in leaves:
        m = structure.instances[inst_id].transform
        body = structure.component_of(inst_id).bodies[body_idx]
        for c in body.cylinders:
            ax = vec.mat4_rotate(m, c.axis)
            if vec.length(ax) > 0:
                raw_cyls.append(Cylinder(c.radius, vec.mat4_apply(m, c.origin), vec.norm(ax), c.t_min, c.t_max, c.area))
        for lp in _body_sample_local(body):
            pts.append(inv.point(vec.mat4_apply(m, lp)))
    prim_axis: Vec | None = None
    merged = merge_cylinders(raw_cyls)
    if merged:
        ranked = sorted(merged, key=lambda c: (-c.area, -c.radius))
        top = ranked[0]
        tied = any(abs(vec.dot(c.axis, top.axis)) < AXIS_PARALLEL_COS and c.area >= top.area * 0.95 for c in ranked[1:])
        if not tied:
            local_ax = inv.direction(top.axis)
            if vec.length(local_ax) > 0:
                prim_axis = vec.norm(local_ax)
    if shape not in PRIMITIVE_SHAPES and len(leaves) > 16 and pts:
        lo = tuple(min(p[i] for p in pts) for i in range(3))
        hi = tuple(max(p[i] for p in pts) for i in range(3))
        pts = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    return prim_axis, tuple(pts)


def _resolve_poses(config: Config, joint_models: Mapping[str, JointModel], all_known_joints: Mapping[str, str],
                   diags: Diagnostics) -> list[PoseModel]:
    """[[pose]] 语义校验与单位换算（度/mm → rad/mm，补齐默认 0 与 mimic 从动关节值）。"""
    if not config.poses:
        return []
    active_masters = [j.name for j in joint_models.values() if j.type != "fixed" and j.mimic is None]

    def ultimate_master(j: JointModel) -> str:
        cur, seen = j, {j.name}
        while cur.mimic is not None:
            nxt = joint_models.get(cur.mimic.joint)
            if nxt is None or nxt.name in seen:
                return cur.mimic.joint
            seen.add(nxt.name)
            cur = nxt
        return cur.name

    out: list[PoseModel] = []
    for p in config.poses:
        q_master: dict[str, float] = {}
        ok = True
        for jname, val_cfg in p.joints.items():
            loc = f"{p.where}.joints.{jname}"
            jm = joint_models.get(jname)
            if jm is None:
                kind = all_known_joints.get(jname)
                if kind == "fixed":
                    diags.error("E111", loc, f"关节 {jname} 是 fixed 固定关节，没有自由度，不能在 [[pose]] 里设值",
                                "只给 revolute、continuous 或 prismatic 的主动关节设值", candidates=active_masters[:10])
                else:
                    diags.error("E111", loc, f"[[pose]] 引用了不存在的关节 {jname}", "检查关节名拼写；只能写活动的主动关节",
                                candidates=similar(jname, active_masters) or active_masters[:10])
                ok = False
                continue
            if jm.type == "fixed":
                diags.error("E111", loc, f"关节 {jname} 是 fixed 固定关节，没有自由度，不能在 [[pose]] 里设值",
                            "只给 revolute、continuous 或 prismatic 的主动关节设值", candidates=active_masters[:10])
                ok = False
                continue
            if jm.mimic is not None:
                mname = ultimate_master(jm)
                diags.error("E111", loc, f"关节 {jname} 是 mimic 从动关节，它的值由主动关节自动算出，不能在 [[pose]] 里直接设",
                            f"改给它的主动关节 {mname} 设值")
                ok = False
                continue
            rot = jm.type in ("revolute", "continuous")
            q_int = math.radians(val_cfg) if rot else float(val_cfg)
            if jm.limit is not None:
                if not (jm.limit.lower - ZERO_LIMIT_EPS <= q_int <= jm.limit.upper + ZERO_LIMIT_EPS):
                    k_u, u_str = (math.degrees(1.0), "°") if rot else (1.0, " mm")
                    diags.error("E111", loc,
                                f"关节 {jname} 的目标值 {val_cfg:g}{u_str} 超出限位 [{jm.limit.lower * k_u:.6g}, {jm.limit.upper * k_u:.6g}]{u_str}",
                                "把目标值调回限位范围内，或修改该关节的 limit")
                    ok = False
                    continue
                q_int = min(max(q_int, jm.limit.lower), jm.limit.upper)
            q_master[jname] = q_int
        if not ok:
            continue

        def eval_joint(j: JointModel, seen: tuple[str, ...] = ()) -> float:
            m = joint_models.get(j.mimic.joint) if j.mimic is not None else None
            if m is None or j.name in seen:
                return q_master.get(j.name, 0.0)
            return mimic_gain(j, m) * eval_joint(m, seen + (j.name,)) + j.mimic.offset

        full_q = {j.name: eval_joint(j) for j in joint_models.values() if j.type != "fixed"}
        out.append(PoseModel(p.name, p.default, full_q))
    return out


def _check_mujoco_overrides(overrides: dict[str, dict], joints: dict[str, JointModel], diags: Diagnostics,
                            mujoco_base: str = "auto") -> None:
    """[[mujoco.actuator]] 的语义检查（语法部分在 config）：关节要存在、能配执行器、kp/kv 和关节类型相配。"""
    planar_ok = mujoco_base == "planar"
    for name, ov in overrides.items():
        where, j = f"mujoco.actuator[{name}]", joints.get(name)
        if planar_ok and name in PLANAR_JOINTS and j is None:
            if "kp" in ov:
                diags.error("E903", where, f"平面底盘虚拟关节 {name} 没有位置范围，不能写 kp",
                            "平面底盘虚拟关节（planar_x / planar_y / planar_yaw）请配 kv（速度执行器）")
            continue
        if j is None:
            cands = list(PLANAR_JOINTS) + list(joints) if planar_ok else list(joints)
            diags.error("E903", where, f"[[mujoco.actuator]] 引用了不存在的关节 {name}", "joint 要写 [[joint]] 里的名字", candidates=cands[:10])
        elif j.type == "fixed":
            diags.error("E903", where, f"关节 {name} 是 fixed，不能配执行器")
        elif j.mimic is not None:
            diags.error("E903", where, f"关节 {name} 是 mimic 从动，不能配执行器", f"给它的主动关节 {j.mimic.joint} 配")
        elif j.type == "continuous" and "kp" in ov:
            diags.error("E903", where, f"关节 {name} 是 continuous，没有位置范围，不能写 kp", "连续转动的关节配 kv（速度执行器）")
        elif j.type in ("revolute", "prismatic") and "kv" in ov:
            diags.error("E903", where, f"关节 {name} 是 {j.type}，要写 kp（位置执行器），不能写 kv")


def _check_body_ref(body: str, where: str, known: set[str], all_names: list[str], diags: Diagnostics) -> bool:
    if body == FOOTPRINT_LINK:
        diags.error("E111", where, f"不能写 {FOOTPRINT_LINK}：它是自动生成的地面投影坐标系，没有实体也不能参与碰撞或闭环连接",
                    "改写实际的刚体 link（如 [base].link）")
        return False
    if body not in known:
        cands = [n for n in all_names if n != FOOTPRINT_LINK]
        diags.error("E404", where, f"引用了不存在的 link：{body}", "检查拼写", candidates=similar(body, cands) or cands[:10])
        return False
    return True


def _resolve_mujoco_contacts_and_connects(config: Config, names: list[str], link_models: Mapping[str, LinkModel],
                                          ctx: _Ctx, diags: Diagnostics) -> tuple[list[dict], dict[int, str]]:
    known = set(names)
    for i, pair in enumerate(config.mujoco.exclude_contacts):
        pw = f"mujoco.exclude_contacts[{i}]"
        if not (isinstance(pair, (list, tuple)) and len(pair) == 2 and all(isinstance(x, str) and x for x in pair)):
            diags.error("E111", pw, "每一项都要写成两个非空 link 名的列表 [\"link_a\", \"link_b\"]")
            continue
        if pair[0] == pair[1]:
            diags.error("E111", pw, f"不能把同一个 link {pair[0]!r} 和自己排除碰撞")
            continue
        _check_body_ref(pair[0], pw, known, names, diags)
        _check_body_ref(pair[1], pw, known, names, diags)
    resolved: list[dict] = []
    where_map: dict[int, str] = {}
    for i, raw in enumerate(config.mujoco.connects):
        w = raw.get("where") or f"mujoco.connect[{i}]"
        b1, b2, spec = raw.get("body1"), raw.get("body2"), raw.get("anchor")
        ok1 = isinstance(b1, str) and bool(b1) and _check_body_ref(b1, f"{w}.body1", known, names, diags)
        ok2 = isinstance(b2, str) and bool(b2) and _check_body_ref(b2, f"{w}.body2", known, names, diags)
        if isinstance(b1, str) and b1 and b1 == b2:
            diags.error("E111", w, f"body1 和 body2 不能是同一个 link {b1!r}")
            ok1 = ok2 = False
        ar = resolve_anchor(spec, ctx, f"{w}.anchor")
        if not (ok1 and ok2) or ar is None:
            continue
        lm1, lm2 = link_models.get(b1), link_models.get(b2)
        if lm1 is None or lm2 is None:
            continue
        a1_mm = lm1.cad_frame.inverse().point(ar.point)
        where_map[len(resolved)] = w
        resolved.append({"body1": b1, "body2": b2, "anchor_mm": list(a1_mm)})
    return resolved, where_map


def _resolve_mujoco_wheels(config: Config, all_link_names: Sequence[str], edges: Sequence[_Edge],
                           link_models: Mapping[str, LinkModel], joint_models: Mapping[str, JointModel],
                           diags: Diagnostics) -> list[dict]:
    if not config.mujoco.wheels:
        return []
    known = set(all_link_names)
    cands_pool = [n for n in all_link_names if n != FOOTPRINT_LINK]
    edge_by_child: dict[str, tuple[str, str]] = {}
    for e in edges:
        jtype = e.joint.type if e.joint is not None else "fixed"
        edge_by_child[e.child] = (e.name, jtype)
    for st in config.sites:
        if isinstance(st.name, str) and st.name:
            edge_by_child.setdefault(st.name, (site_joint_name(st.name), "fixed"))

    valid: list[tuple[dict, str, LinkModel]] = []
    for i, w in enumerate(config.mujoco.wheels):
        where = w.get("where") or f"mujoco.wheel[{i}]"
        lk = w.get("link", "")
        if lk == FOOTPRINT_LINK:
            diags.error("E111", where, f"[[mujoco.wheel]] 不能写 {FOOTPRINT_LINK}：它是自动生成的地面投影坐标系，不是旋转轮子刚体",
                        "请改写由 continuous 或 revolute 转动关节驱动的轮子 link")
            continue
        if lk not in known:
            diags.error("E404", where, f"[[mujoco.wheel]] 引用了不存在的 link：{lk}", "检查拼写",
                        candidates=similar(lk, cands_pool) or cands_pool[:10])
            continue
        parent_info = edge_by_child.get(lk)
        if parent_info is None:
            diags.error("E111", where, f"[[mujoco.wheel]] 指定的 {lk} 是根 link，没有父转动关节；[[mujoco.wheel]] 必须指向转动的轮子 link",
                        "请把 link 改成由 continuous 或 revolute 关节驱动的轮子子 link")
            continue
        jname, jtype = parent_info
        if jtype not in ("continuous", "revolute"):
            diags.error("E111", where, f"[[mujoco.wheel]] 指定的 {lk} 由 {jtype} 关节 {jname} 连接，不是转动的轮子 link",
                        "[[mujoco.wheel]] 只能配在 continuous 或 revolute 转动关节的 child link 上")
            continue
        lm = link_models.get(lk)
        jm = joint_models.get(jname)
        if lm is None or jm is None:
            continue
        valid.append((w, jm.name, lm))

    if not valid:
        return []

    front = vec.norm(config.robot.front)
    up = vec.norm(config.robot.up)
    left = vec.norm(vec.cross(up, front))
    coords = [(vec.dot(lm.cad_frame.origin, front), vec.dot(lm.cad_frame.origin, left)) for _, _, lm in valid]
    if len(valid) >= 2:
        f_c = sum(f for f, _ in coords) / len(valid)
        l_c = sum(l for _, l in coords) / len(valid)
    else:
        base_lm = link_models.get(config.base.link)
        base_origin = base_lm.cad_frame.origin if base_lm is not None else (0.0, 0.0, 0.0)
        f_c = vec.dot(base_origin, front)
        l_c = vec.dot(base_origin, left)

    resolved: list[dict] = []
    for (w, jname, _lm), (f_i, l_i) in zip(valid, coords):
        if w.get("roller_angle_deg") is not None:
            angle_deg = float(w["roller_angle_deg"])
        elif w["kind"] == "omni":
            angle_deg = 0.0
        else:
            df = f_i - f_c
            dl = l_i - l_c
            angle_deg = -45.0 if (df * dl) < 0.0 else 45.0
        resolved.append({
            "link": w["link"],
            "joint": jname,
            "kind": w["kind"],
            "rollers": int(w["rollers"]),
            "radius_mm": None if w.get("radius_mm") is None else float(w["radius_mm"]),
            "roller_radius_mm": None if w.get("roller_radius_mm") is None else float(w["roller_radius_mm"]),
            "roller_angle_deg": angle_deg,
        })
    return resolved


def _check_connect_qpos0(connects: Sequence[dict], links_by_name: Mapping[str, LinkModel],
                         joints: Sequence[JointModel], root: str, diags: Diagnostics,
                         where_map: Mapping[int, str] | None = None) -> None:
    if not connects:
        return
    zero_frames = fk([dataclasses.replace(x, mimic=None) for x in joints], root, {})
    for idx, c in enumerate(connects):
        b1, b2 = c["body1"], c["body2"]
        lm1, lm2 = links_by_name.get(b1), links_by_name.get(b2)
        if lm1 is None or lm2 is None or b1 not in zero_frames or b2 not in zero_frames:
            continue
        a1 = tuple(c["anchor_mm"])
        point_mm = lm1.cad_frame.point(a1)
        a2 = lm2.cad_frame.inverse().point(point_mm)
        p1 = zero_frames[b1].point(a1)
        p2 = zero_frames[b2].point(a2)
        diff = vec.length(vec.sub(p1, p2))
        if diff > CONNECT_TOL_MM:
            where = (where_map or {}).get(idx, f"mujoco.connect[{idx}]")
            shifted = [j.name for j in path_between(joints, b1, b2) if abs(j.zero_offset) > 0 or j.calibrated]
            who = f"（涉及闭环路径上的关节：{'、'.join(shifted)}）" if shifted else ""
            diags.error(
                "E111",
                where,
                f"[[mujoco.connect]] 连接的 {b1} 和 {b2} 在零位（qpos0，所有关节为 0）下锚点错开 {diff:.3f} mm{who}："
                "MuJoCo 在 qpos0 下锁定闭环约束，闭环回路里的关节不能用 zero_offset 或 calib 偏离 CAD 装配姿态",
                "把闭环回路上关节的 zero_offset 设为 0，并去掉改变闭环相对位姿的标定记录",
            )


def _apply_motors(config: Config, motors: Mapping[str, MotorEntry], joints: dict[str, JointModel], diags: Diagnostics) -> None:
    """写了 motor 的关节：型号和手写的 limit 合成一份 MotorUse（手写的优先）。joints 里没有的关节（几何没解出来）也照样查。"""
    unverified: dict[str, list[JointCfg]] = {}
    for j in config.joints:
        if j.motor is None:
            continue
        where = f"{j.where}.motor"
        if not get_kind("joint_type", j.type).motor_ok:
            diags.error("E111", where, f"{j.type} 关节不能写 motor", "motor 只用在 revolute 和 continuous 关节上；滑动关节的最大力写在 limit 的 effort 里")
            continue
        if j.mimic is not None:
            diags.error("E111", where, "mimic 从动关节不能写 motor", f"写在主动关节 {j.mimic.joint} 上")
            continue
        entry = motors.get(j.motor)
        if entry is None:
            if any(x.code == "E605" and x.where == f"{j.motor}.toml" for x in diags.items):      # 条目文件在、但写坏了：E605 已经报过
                continue
            diags.error("E606", where, f"没有这个电机型号 {j.motor!r}",
                        f"在工作文件夹的 motors/ 里新建 {j.motor}.toml，格式见格式说明第 6 节", candidates=similar(j.motor, motors))
            continue
        if entry.status != "verified":
            unverified.setdefault(entry.name, []).append(j)
        jm = joints.get(j.name)
        if jm is None:
            continue
        hand = j.limit_written
        effort = jm.limit.effort if "effort" in hand else entry.effort
        velocity = jm.limit.velocity if "velocity" in hand else entry.velocity
        jm.motor = MotorUse(entry.name, entry.status, effort, velocity, "limit" if "effort" in hand else "motor",
                            "limit" if "velocity" in hand else "motor", entry.armature, entry.source, entry.armature_source)
        if jm.limit is not None:      # continuous 的 limit 保持 None（别处用它表示不限）
            jm.limit = dataclasses.replace(jm.limit, effort=effort, velocity=velocity, placeholder=False)
    for name, used in unverified.items():
        diags.warn("W602", used[0].where, f"电机条目 {name} 还没核实过（status = unverified），用它的关节：{'、'.join(j.name for j in used)}",
                   "对照规格书核实后改成 verified")


def _resolve_joint(e: _Edge, P: Frame, ctx: _Ctx, owner: dict, diags: Diagnostics) -> tuple[JointModel, Frame] | None:
    j, st = e.joint, ctx.structure
    where = j.where
    jt = get_kind("joint_type", j.type)()
    notes: dict = {}
    a: Vec | None = None
    p: Vec | None = None
    if jt.needs != "none":
        if j.axis is None:
            diags.error("E110", f"{where}.axis", f"{j.type} 关节必须写 axis")
            return None
        line = resolve_axis_line(j.axis, ctx, f"{where}.axis")
        if line is None:
            return None
        a, p = line
        a = vec.norm(a)
        notes["axis_anchor"] = _axis_anchor_text(j.axis, ctx, a, p)
        if has_explicit_sign(j.axis):
            notes["direction"] = "explicit"
        else:
            for k, (name, ref) in enumerate((("+z", P.z), ("+x", P.x), ("+y", P.y))):
                d = vec.dot(a, ref)
                if abs(d) >= AXIS_EPS:
                    if d < 0:
                        a = vec.mul(a, -1.0)
                    notes["direction"] = f"default:{name}"
                    diags.info("I303", f"{where}.axis", f"轴的正方向没有明说，按默认规则让它和父 link 的 {name[1]} 轴同向")
                    break
    # J 的原点
    if j.origin is not None:
        o = resolve_origin(j.origin, ctx, f"{where}.origin", axis_line=None if a is None or p is None else Line(p, a))
        if o is None:
            return None
        notes["origin"] = "config"
        notes["origin_anchor"] = _origin_anchor_text(j.origin, ctx)
        if jt.dof == "rot" and p is not None:
            on = Line(p, a).closest_point(o)
            off = vec.length(vec.sub(o, on))
            if off > ON_AXIS_TOL_MM:
                diags.warn("W302", f"{where}.origin", f"原点离关节轴线 {off:.1f} mm，已投影到轴线上", "确认 origin 和 axis 指的是同一个转轴")
                o, notes["origin"], notes["off_axis_mm"] = on, "projected", off
    else:
        notes["origin"], notes["origin_anchor"] = "default", "default"
        if jt.needs == "none":
            o = P.origin
        else:
            if jt.dof == "rot" and p is None:
                diags.error("E305", f"{where}.origin", "转动关节的轴只有方向、没有轴线上的点，又没写 origin", "给 axis 写圆柱等带位置的锚点，或写 origin")
                return None
            bb = claimed_bbox(st, owner, j.child)
            if bb is None:
                diags.error("E305", f"{where}.origin", f"子 link {j.child} 没有认领到零件，关节原点的默认值定不出来", "写 origin，或给子 link 配零件")
                return None
            center = tuple((bb[0][k] + bb[1][k]) / 2 for k in range(3))
            o = Line(p, a).closest_point(center) if jt.dof == "rot" else center
    # J 的朝向
    if j.axes is not None:
        axes = {k: v for k, v in j.axes.items() if k != "keep"}
        got: dict[str, Vec] = {}
        for k, spec in axes.items():
            v = resolve_direction(spec, ctx, f"{where}.axes.{k}", None, o)
            if v is None:
                return None
            got[k] = v
        built = frames.build_frame(o, got, j.axes.get("keep"), f"{where}.axes", diags)
        if built is None:
            return None
        J = built[0]
    elif j.child_axes == "z_along_axis" and a is not None:
        J = frames.frame_from_z(o, a, P.x, P.y)
    else:
        J = Frame(o, P.x, P.y, P.z)
    J = frames.apply_offset(J, j.offset)
    axis = None if a is None else (vec.dot(a, J.x), vec.dot(a, J.y), vec.dot(a, J.z))
    child = jt.motion(J, axis or (0.0, 0.0, 1.0), j.zero_offset)
    joint = JointModel(j.name, j.type, j.parent, j.child, J.express_in(P), axis, j.limit, j.mimic, j.zero_offset, False, notes,
                       damping=j.damping, friction=j.friction)
    return joint, child


def _resolve_sensor(e: _Edge, P: Frame, finder: Finder, front: Vec, up: Vec, structure: Structure,
                    owner: Mapping[tuple[int, int], str], diags: Diagnostics) -> tuple[JointModel, LinkModel, Frame] | None:
    s, entry, target = e.sensor, e.entry, e.target
    part = s.part

    def ctx_for(from_entry: bool) -> _Ctx:
        f = finder.scoped(target.instance) if from_entry and target is not None else finder
        return _Ctx(structure, diags, front, up, f, None if target is None else (part, target))

    o_entry = s.origin is None and entry is not None
    spec_o = entry.origin if o_entry else s.origin
    ctx = ctx_for(o_entry)
    where_o = f"{s.where}.type" if o_entry else f"{s.where}.origin"
    normal: Vec | None = None
    if o_entry and "feature" in spec_o:
        r = resolve_anchor(spec_o, ctx, where_o, part)
        origin, normal = (None, None) if r is None else (r.point, r.axis)
    else:
        origin = resolve_origin(spec_o, ctx, where_o, default_part=part)
    if origin is None:
        return None
    a_entry = s.axes is None and entry is not None
    spec_a = entry.axes if a_entry else s.axes
    ctx = ctx_for(a_entry)
    where_a = f"{s.where}.type" if a_entry else f"{s.where}.axes"
    got: dict[str, Vec] = {}
    for k, spec in spec_a.items():
        if k == "keep":
            continue
        v = resolve_direction(spec, ctx, f"{where_a}.{k}", part, origin)
        if v is None:
            return None
        got[k] = v
    built = frames.build_frame(origin, got, spec_a.get("keep"), where_a, diags)
    if built is None:
        return None
    F = built[0]
    if o_entry and normal is not None and spec_o.get("feature") == "bbox_center":
        check_orientation(entry, F.z, normal, f"{s.where}.type", diags)
    if entry is not None:
        F = frames.apply_offset(F, entry.offset)
    F = frames.apply_offset(F, s.offset)
    entry_fovy = getattr(entry, "fovy_deg", None) if entry is not None else None
    fovy_deg = s.fovy_deg if s.fovy_deg is not None else entry_fovy
    entry_imu = bool(getattr(entry, "imu", False)) if entry is not None else False
    is_imu = s.imu if s.imu is not None else entry_imu
    prim_axis, prim_points = _link_prim_fallback(structure, owner, s.name, F, s.collision_shape) if part is not None else (None, ())
    link = LinkModel(s.name, F, None, part is None, s.type, collision=s.collision, fovy_deg=fovy_deg, is_imu=is_imu,
                     collision_shape=s.collision_shape, prim_axis=prim_axis, prim_points=prim_points,
                     is_sensor=True, sensor_part=part.raw if part is not None else None)
    return JointModel(e.name, "fixed", s.parent, s.name, F.express_in(P), None, None, None, 0.0, False, {}), link, F


def _resolve_site(st: SiteCfg, P: Frame, ctx: _Ctx, diags: Diagnostics) -> tuple[JointModel, LinkModel, Frame] | None:
    if st.origin is None:
        diags.error("E110", f"{st.where}.origin", "缺少必填的键 origin")
        return None
    origin = resolve_origin(st.origin, ctx, f"{st.where}.origin")
    if origin is None:
        return None
    notes = {"origin": "config", "origin_anchor": _origin_anchor_text(st.origin, ctx)}
    if st.axes is not None:
        got: dict[str, Vec] = {}
        for k, spec in st.axes.items():
            if k == "keep":
                continue
            v = resolve_direction(spec, ctx, f"{st.where}.axes.{k}", None, origin)
            if v is None:
                return None
            got[k] = v
        built = frames.build_frame(origin, got, st.axes.get("keep"), f"{st.where}.axes", diags)
        if built is None:
            return None
        F = built[0]
    else:
        F = Frame(origin, P.x, P.y, P.z)
    F = frames.apply_offset(F, st.offset)
    link = LinkModel(st.name, F, None, True, None, collision=False, collision_shape="none",
                     site_kind=st.kind, site_radius_mm=st.radius_mm)
    joint = JointModel(site_joint_name(st.name), "fixed", st.parent, st.name, F.express_in(P),
                       None, None, None, 0.0, False, notes)
    return joint, link, F


def _forward(src: Diagnostics, diags: Diagnostics, codes: tuple[str, ...]) -> None:
    for i in src.items:
        if i.code in codes:
            diags.error(i.code, i.where, i.message, i.hint, i.candidates)


def _calibrate(joints: list[JointModel], base_link: str, link_names: list[str], footprint: bool, calib: Sequence[CalibEntry],
               diags: Diagnostics, plan: BuildPlan) -> None:
    aliases = {al: e.frame for e in calib for al in e.aliases}
    deferred = footprint and any((aliases.get(e.relative_to, e.relative_to) == FOOTPRINT_LINK) for e in calib if e.relative_to is not None)
    if not deferred:
        plan.calib_diffs = apply_calib(joints, base_link, link_names, calib, aliases, diags)
        return
    entries = [dataclasses.replace(e, frame=aliases.get(e.frame, e.frame),
                                   relative_to=None if e.relative_to is None else aliases.get(e.relative_to, e.relative_to)) for e in calib]
    holder = JointModel(FOOTPRINT_JOINT, "fixed", FOOTPRINT_LINK, base_link, Frame.identity(), None, None, None, 0.0, False, {})
    tmp = Diagnostics()
    apply_calib(copy.deepcopy(joints) + [holder], FOOTPRINT_LINK, link_names + [FOOTPRINT_LINK], entries, {}, tmp)
    _forward(tmp, diags, ("E501", "E502"))
    plan.deferred_calib = [entry_to_json(e) for e in entries]


def resolve_plan(config: Config, structure: Structure, library: dict[str, SensorEntry], calib: Sequence[CalibEntry],
                 diags: Diagnostics, motors: Mapping[str, MotorEntry] | None = None) -> Resolved | None:
    front, up = config.robot.front, config.robot.up
    finder = Finder(structure, diags)
    ctx = _Ctx(structure, diags, front, up, finder)
    sens = _sensor_parts(config, library, finder, structure, diags)
    cres = claim(structure, config, sens.targets, diags)
    names, edges = _list_edges(config, sens, diags)
    base = config.base
    if base.link not in names:
        diags.error("E404", "base.link", f"[base].link 指的 link {base.link} 不存在", "检查拼写", candidates=names[:10])
    placeholders = [_placeholder(e) for e in edges]
    root = check_tree(names, placeholders, diags)
    if root is not None and base.link in names and root != base.link:
        diags.error("E408", "base.link", f"[base].link 是 {base.link}，但关节树的根是 {root}", "base.link 要写成关节树的根（没有父关节的那个 link）")
        root = None
    if not check_mimic(placeholders, diags) or root is None:
        return None

    # base
    if base.origin is None:
        o = (0.0, 0.0, 0.0)
        diags.info("I304", "base.origin", "[base].origin 没写，base 的原点取设计坐标原点")
    else:
        o = resolve_origin(base.origin, ctx, "base.origin")
        if o is None:
            return None
    frame0 = Frame(o, front, vec.cross(up, front), up)
    link_cfg = {lk.name: lk for lk in config.links}

    def link_model(name: str, f: Frame) -> LinkModel:
        lk = link_cfg.get(name)
        shape = lk.collision_shape if lk else "mesh"
        prim_axis, prim_points = _link_prim_fallback(structure, cres.owner, name, f, shape)
        return LinkModel(name, f, _color(lk.color) if lk else None, not (lk and lk.parts), None,
                         lk.collision if lk else True, lk.coacd_threshold if lk else None,
                         user_color=bool(lk and lk.color is not None), collision_shape=shape,
                         prim_axis=prim_axis, prim_points=prim_points)

    cad: dict[str, Frame] = {base.link: frame0}
    link_models: dict[str, LinkModel] = {base.link: link_model(base.link, frame0)}
    joint_models: dict[str, JointModel] = {}
    children: dict[str, list[_Edge]] = {}
    for e in edges:
        children.setdefault(e.parent, []).append(e)
    queue = [base.link]
    while queue:
        parent = queue.pop(0)
        P = cad[parent]
        for e in children.get(parent, ()):
            if e.bad:
                continue
            if e.kind == "joint":
                r = _resolve_joint(e, P, ctx, cres.owner, diags)
                if r is None:
                    continue
                jm, f = r
                lm = link_model(e.child, f)
            elif e.kind == "sensor":
                r = _resolve_sensor(e, P, finder, front, up, structure, cres.owner, diags)
                if r is None:
                    continue
                jm, lm, f = r
            else:
                f = P.compose(e.extra)
                jm = JointModel(e.name, "fixed", e.parent, e.child, e.extra, None, None, None, 0.0, False, {})
                lm = LinkModel(e.child, f, None, True, None, fovy_deg=e.extra_fovy, is_imu=e.extra_imu)
            cad[e.child] = f
            link_models[e.child] = lm
            joint_models[e.name] = jm
            queue.append(e.child)

    links = [link_models[n] for n in names if n in link_models]
    joints = [joint_models[e.name] for e in edges if e.name in joint_models]

    real_set = set(names)
    site_name_set = {st.name for st in config.sites if isinstance(st.name, str) and st.name}
    for st in config.sites:
        if st.parent == FOOTPRINT_LINK and FOOTPRINT_LINK not in real_set:
            diags.error("E109", f"{st.where}.parent",
                        f"感应点 {st.name} 的 parent 不能是 {FOOTPRINT_LINK}：它是自动生成的地面投影坐标系，没有实体",
                        f"改写实际的刚体 link（如 {base.link}）", candidates=names[:10])
            continue
        if st.parent in site_name_set:
            diags.error("E109", f"{st.where}.parent",
                        f"感应点 {st.name} 的 parent 不能是另一个 [[site]]（{st.parent}）",
                        "请直接挂在实际的刚体 link 上", candidates=names[:10])
            continue
        if not isinstance(st.parent, str) or st.parent not in real_set:
            diags.error("E404", f"{st.where}.parent",
                        f"感应点 {st.name} 的 parent 引用了不存在的 link：{st.parent}",
                        "检查拼写", candidates=similar(st.parent or "", names) or names[:10])
            continue
        if st.parent in cad:
            rs = _resolve_site(st, cad[st.parent], ctx, diags)
            if rs is not None:
                jm, lm, f = rs
                cad[st.name] = f
                link_models[st.name] = lm
                joint_models[jm.name] = jm
                links.append(lm)
                joints.append(jm)
        else:
            _resolve_site(st, Frame.identity(), ctx, diags)

    spec = base.ground
    gt: set[tuple[int, int]] | None = set()
    if spec.kind in ("lowest_point", "lowest_of"):
        diags.info("I701", "base.ground", "地面高度要到构建时量网格才知道")
        if spec.kind == "lowest_point":
            gt = None
        else:
            found = finder.find_all(spec.patterns, "base.ground.lowest_of")
            leaves = {(t.instance, t.body) for t0 in found for t in (structure.leaves(t0.instance) if t0.body is None else [t0])}
            gt = leaves & set(cres.owner)

    _apply_motors(config, motors or {}, joint_models, diags)
    _check_mujoco_overrides(config.mujoco.overrides, joint_models, diags, config.mujoco.base)
    known_joints = {e.name: (e.joint.type if e.joint is not None else "fixed") for e in edges}
    for st in config.sites:
        if isinstance(st.name, str) and st.name:
            known_joints.setdefault(site_joint_name(st.name), "fixed")
    if config.base.footprint:
        known_joints.setdefault(FOOTPRINT_JOINT, "fixed")
    resolved_poses = _resolve_poses(config, joint_models, known_joints, diags)
    resolved_connects, connect_wheres = _resolve_mujoco_contacts_and_connects(config, names, link_models, ctx, diags)
    resolved_loops = loops.resolve_loops(config, names, site_name_set, link_models, ctx, diags)
    all_wheel_link_names = list(names) + [st.name for st in config.sites if isinstance(st.name, str) and st.name and st.name not in real_set]
    resolved_wheels = _resolve_mujoco_wheels(config, all_wheel_link_names, edges, link_models, joint_models, diags)
    inertials, mass_report = {}, {}
    if not diags.has_errors:
        inertials, mass_report = mass.compute(config, structure, cres.owner, links, library, finder, diags)
    if diags.has_errors:
        return None
    mj_dict = dataclasses.asdict(config.mujoco)
    mj_dict["connects"] = resolved_connects
    mj_dict["wheels"] = resolved_wheels
    plan = BuildPlan(config.robot.name, front, up, config.robot.mesh_max_dev_mm, config.robot.mesh_uri, base.link, base.footprint, spec,
                     links, joints, {n.name: [] for n in links}, cres.report, [], diags, [], sens.checks,
                     inertials=inertials, mass_report=mass_report, collision=config.robot.collision, gazebo=dict(config.gazebo), mujoco=mj_dict,
                     visual_colors=config.robot.visual_colors, poses=resolved_poses, urdf_collision=config.robot.urdf_collision,
                     isaac=dataclasses.asdict(config.isaac), loops=resolved_loops)
    _calibrate(joints, base.link, [n.name for n in links], base.footprint, calib, diags, plan)
    _check_connect_qpos0(resolved_connects, link_models, joints, base.link, diags, connect_wheres)
    if diags.has_errors:
        return None
    return Resolved(plan, cres.owner, gt)


def finish_model(plan: BuildPlan, ground_lowest_mm: float | None, diags: Diagnostics) -> RobotModel | None:
    """总解析第二段：定地面、加 footprint，再一次做完推迟的标定（相对 footprint 的记录要等地面高度）。"""
    spec = plan.ground
    if spec.kind == "none" and plan.footprint:
        diags.error("E112", "base.ground", "footprint = true 需要地面高度，但 ground 是 none", "把 ground 改成 \"lowest_point\"、{ lowest_of = [...] } 或 { height_mm = … }，或者关掉 footprint")
        return None
    height = ground_height(spec, ground_lowest_mm, plan.up)
    if spec.kind in ("lowest_point", "lowest_of") and height is None:
        diags.error("E707", "base.ground", "地面高度要量网格的最低点，但没有量到", "在 Blender 里构建（会量网格），或把地面写成 { height_mm = … }")
        return None
    links = list(plan.links)
    joints = copy.deepcopy(plan.joints)
    root = plan.base_link
    if plan.footprint:
        base = next(k for k in links if k.name == plan.base_link)
        h = vec.dot(base.cad_frame.origin, plan.up) - height
        fp = base.cad_frame.translated(vec.mul(plan.up, -h))
        links.insert(0, LinkModel(FOOTPRINT_LINK, fp, None, True, None))
        joints.insert(0, JointModel(FOOTPRINT_JOINT, "fixed", FOOTPRINT_LINK, plan.base_link, Frame.identity().translated((0.0, 0.0, h)),
                                    None, None, None, 0.0, False, {}))
        root = FOOTPRINT_LINK
    if plan.deferred_calib:
        plan.calib_diffs = apply_calib(joints, FOOTPRINT_LINK, [k.name for k in links], [entry_from_json(x) for x in plan.deferred_calib], {}, diags)
        _check_connect_qpos0(plan.mujoco.get("connects", ()), {k.name: k for k in links}, joints, root, diags)
        if diags.has_errors:
            return None
    return RobotModel(plan, height, links, joints, root)

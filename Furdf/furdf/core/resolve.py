"""总解析：第一段把配置、结构清单、传感器库、标定拼成 BuildPlan（不需要网格）；第二段 finish_model 定地面、加 footprint。"""
from __future__ import annotations

import copy
import dataclasses
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field

from . import frames, mass, vec
from .calib import apply_calib, entry_from_json, entry_to_json
from .claim import Finder, claim, claimed_bbox
from .config import FOOTPRINT_JOINT, FOOTPRINT_LINK, CalibEntry, Config, JointCfg, SensorCfg, sensor_joint_name
from .diag import Diagnostics
from .kinds.anchors import resolve_anchor
from .kinds.directions import has_explicit_sign, resolve_axis_line, resolve_direction
from .kinds.grounds import ground_height
from .kinds.origins import resolve_origin
from .model import BuildPlan, JointModel, LinkModel, MotorUse, RobotModel
from .motor_lib import MotorEntry
from .names import PartPattern, similar
from .schema import get_kind
from .sensor_lib import SensorEntry, check_entry_use, check_orientation, expand_extra_frames, shell_size
from .structure import Structure, Target
from .tree import check_mimic, check_tree
from .vec import Frame, Line, Vec

AXIS_EPS = 1e-6
ON_AXIS_TOL_MM = 1e-6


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
    if config.base.footprint:
        link_owner.setdefault(FOOTPRINT_LINK.lower(), FOOTPRINT_LINK)
        joint_owner.setdefault(FOOTPRINT_JOINT.lower(), FOOTPRINT_JOINT)
    for s in config.sensors:
        jname = sensor_joint_name(s.name)
        joint_owner.setdefault(jname.lower(), jname)
        entry = sens.entries.get(s.name)
        edges.append(_Edge("sensor", jname, s.parent, s.name, sensor=s, entry=entry, target=sens.targets.get(s.name), bad=s.name in sens.bad))
        if entry is None or not s.extra_frames:
            continue
        for lname, jn, frame in expand_extra_frames(s.name, entry):
            for kind, space, name in (("link", link_owner, lname), ("joint", joint_owner, jn)):
                other = space.get(name.lower())
                if other is not None:
                    diags.error("E104", f"{s.where}.type", f"传感器条目 {entry.name} 自动生成的{kind}名 {name} 和 {other} 重名（不区分大小写）",
                                "改传感器名、改那个 link / 关节的名字，或写 extra_frames = false")
                else:
                    space[name.lower()] = name
            names.append(lname)
            edges.append(_Edge("extra", jn, s.name, lname, sensor=s, entry=entry, extra=frame))
    return names, edges


def _placeholder(e: _Edge) -> JointModel:
    j = e.joint  # 只为查树和 mimic：类型和 mimic 取配置的，位姿不用
    return JointModel(e.name, j.type if j else "fixed", e.parent, e.child, Frame.identity(), None, None, j.mimic if j else None, 0.0, False, {})


def _color(c: tuple[float, float, float] | None) -> tuple[float, float, float, float] | None:
    return None if c is None else (c[0], c[1], c[2], 1.0)


def _check_mujoco_overrides(overrides: dict[str, dict], joints: dict[str, JointModel], diags: Diagnostics) -> None:
    """[[mujoco.actuator]] 的语义检查（语法部分在 config）：关节要存在、能配执行器、kp/kv 和关节类型相配。"""
    for name, ov in overrides.items():
        where, j = f"mujoco.actuator[{name}]", joints.get(name)
        if j is None:
            diags.error("E903", where, f"[[mujoco.actuator]] 引用了不存在的关节 {name}", "joint 要写 [[joint]] 里的名字", candidates=list(joints)[:10])
        elif j.type == "fixed":
            diags.error("E903", where, f"关节 {name} 是 fixed，不能配执行器")
        elif j.mimic is not None:
            diags.error("E903", where, f"关节 {name} 是 mimic 从动，不能配执行器", f"给它的主动关节 {j.mimic.joint} 配")
        elif j.type == "continuous" and "kp" in ov:
            diags.error("E903", where, f"关节 {name} 是 continuous，没有位置范围，不能写 kp", "连续转动的关节配 kv（速度执行器）")
        elif j.type in ("revolute", "prismatic") and "kv" in ov:
            diags.error("E903", where, f"关节 {name} 是 {j.type}，要写 kp（位置执行器），不能写 kv")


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
    joint = JointModel(j.name, j.type, j.parent, j.child, J.express_in(P), axis, j.limit, j.mimic, j.zero_offset, False, notes)
    return joint, child


def _resolve_sensor(e: _Edge, P: Frame, finder: Finder, front: Vec, up: Vec, structure: Structure,
                    diags: Diagnostics) -> tuple[JointModel, LinkModel, Frame] | None:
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
    link = LinkModel(s.name, F, None, part is None, s.type)
    return JointModel(e.name, "fixed", s.parent, s.name, F.express_in(P), None, None, None, 0.0, False, {}), link, F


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
        return LinkModel(name, f, _color(lk.color) if lk else None, not (lk and lk.parts), None)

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
                r = _resolve_sensor(e, P, finder, front, up, structure, diags)
                if r is None:
                    continue
                jm, lm, f = r
            else:
                f = P.compose(e.extra)
                jm = JointModel(e.name, "fixed", e.parent, e.child, e.extra, None, None, None, 0.0, False, {})
                lm = LinkModel(e.child, f, None, True, None)
            cad[e.child] = f
            link_models[e.child] = lm
            joint_models[e.name] = jm
            queue.append(e.child)

    links = [link_models[n] for n in names if n in link_models]
    joints = [joint_models[e.name] for e in edges if e.name in joint_models]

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
    _check_mujoco_overrides(config.mujoco.overrides, joint_models, diags)
    inertials, mass_report = {}, {}
    if not diags.has_errors:
        inertials, mass_report = mass.compute(config, structure, cres.owner, links, library, finder, diags)
    if diags.has_errors:
        return None
    plan = BuildPlan(config.robot.name, front, up, config.robot.mesh_max_dev_mm, config.robot.mesh_uri, base.link, base.footprint, spec,
                     links, joints, {n.name: [] for n in links}, cres.report, [], diags, [], sens.checks,
                     inertials=inertials, mass_report=mass_report, collision=config.robot.collision, gazebo=dict(config.gazebo), mujoco=dataclasses.asdict(config.mujoco))
    _calibrate(joints, base.link, [n.name for n in links], base.footprint, calib, diags, plan)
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
        if diags.has_errors:
            return None
    return RobotModel(plan, height, links, joints, root)

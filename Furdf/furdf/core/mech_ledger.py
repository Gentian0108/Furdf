"""零关节装配的疑似传动机构台账（含几何优先同轴大圆柱链检测）。纯标准库。"""
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
import math

from . import vec
from .motor_lib import MotorEntry
from .motor_match import (
    _NON_MOTOR_BRACKET_WORDS, MotorHint, detect_actuator_code, format_motor_hint_line,
    has_joint_dof_token, has_linkage_word, has_semantic_role, is_actuator_code,
    is_always_aux_roller, is_drive_wheel, is_gear_or_pulley, is_interface_shaft_name,
    is_motor_housing_or_bracket, is_unnamed_part, joint_index_tokens,
    match_motor_hints, match_motors, match_motors_detailed, match_part_motor, side_polarity,
)
from .structure import Cylinder, Structure, Target, merge_cylinders
from .vec import Vec

__all__ = [
    "CATEGORY_TAGS", "COAX_GAP_MM", "COAX_MIN_SIZE", "COAX_OFFSET_MM", "GEO_MAX_RADIUS_MM",
    "GEO_MIN_RADIUS_MM", "GEO_STEPPED_MIN_RADIUS_MM", "LINE_ANGLE_DEG", "LINE_MIN_COS",
    "LINE_OFFSET_MM", "MAX_SHAFT_GAP_MM", "MechanismEntry", "MotorHint", "_NON_MOTOR_BRACKET_WORDS",
    "analyze_mechanisms", "build_mechanism_ledger", "detect_actuator_code", "is_actuator_code",
    "is_motor_housing_or_bracket", "match_motor_hints", "match_motors", "match_motors_detailed",
    "match_part_motor", "render_mechanism_section",
]

LINE_ANGLE_DEG, LINE_OFFSET_MM, MAX_SHAFT_GAP_MM, CROSS_SUB_GAP_MM = 2.0, 1.0, 150.0, 35.0
LINE_MIN_COS = math.cos(math.radians(LINE_ANGLE_DEG))
COAX_OFFSET_MM, COAX_GAP_MM, COAX_MIN_SIZE = 1.0, 20.0, 0.5
GEO_MIN_RADIUS_MM, GEO_MAX_RADIUS_MM = 6.0, 120.0
GEO_STEPPED_MIN_RADIUS_MM, GEO_STEPPED_DIFF_MM = 8.0, 1.5
GEO_MIN_HEIGHT_MM, GEO_MIN_WRAP_RAD = 1.5, 2.5

CATEGORY_TAGS: dict[str, str] = {
    "serial_active": "[建议建活动关节]",
    "closed_loop": "[疑似闭环/四连杆，建议单轴串联代理或待确认]",
    "optional_unmotorized": "[可选/待确认自由度]",
}
_CATEGORY_RANK = {"serial_active": 0, "closed_loop": 1, "optional_unmotorized": 2}
_match_motors_detailed = match_motors_detailed


@dataclass(frozen=True)
class MechanismEntry:
    category: str                       # "serial_active" | "closed_loop" | "optional_unmotorized"
    tag: str
    label: str
    suggest: str                        # "revolute" | "continuous" | "prismatic"
    axis: Vec | None
    on_axis_at: Vec | None
    parts: tuple[tuple[str, ...], ...]
    coaxial_parts: tuple[str, ...]
    motor_part: str | None
    matched_motor: str | None
    motor_warning: str | None

    @property
    def point(self) -> Vec | None:
        return self.on_axis_at

    @property
    def paths(self) -> tuple[tuple[str, ...], ...]:
        return self.parts


@dataclass
class _Seed:
    inst: int
    path: tuple[str, ...]
    comp_name: str
    clue_kind: str | None
    motor_hint: MotorHint | None
    is_qdd: bool
    is_wheel: bool
    is_always_aux: bool
    is_gear_pulley: bool
    is_linkage: bool
    axis: Vec | None
    point: Vec | None
    half_len: float
    is_geo_chain: bool = False
    is_interface_shaft: bool = False
    max_radius: float = 0.0
    min_radius: float = 0.0

    @property
    def is_linear(self) -> bool:
        return self.clue_kind in ("rail", "screw")

    @property
    def has_motor(self) -> bool:
        return self.motor_hint is not None or self.is_qdd or self.clue_kind in ("motor", "reducer")

    @property
    def has_bearing(self) -> bool:
        return self.clue_kind == "bearing"


def _n(v: float) -> str:
    return f"{round(v, 1) + 0.0:.1f}"


def _xyz_text(p: Vec) -> str:
    return "(" + ", ".join(_n(v) for v in p) + ")"


def _path_text(path: tuple[str, ...]) -> str:
    return " > ".join(path)


def _clean_vec(v: Vec) -> Vec:
    return (v[0] + 0.0, v[1] + 0.0, v[2] + 0.0)


def _canonical_axis(a: Vec) -> Vec:
    u = vec.norm(a)
    for k in (2, 0, 1):
        if abs(u[k]) > 1e-6:
            return _clean_vec(u if u[k] > 0 else vec.mul(u, -1.0))
    return _clean_vec(u)


def _biggest_cylinder(structure: Structure, inst: int) -> Cylinder | None:
    return max(structure.cylinders(Target(inst, None)), key=lambda c: c.radius, default=None)


def _cyl_midpoint(c: Cylinder) -> Vec:
    return vec.add(c.origin, vec.mul(c.axis, (c.t_min + c.t_max) / 2.0))


def _linear_geom(structure: Structure, inst: int, cand: dict | None) -> tuple[Vec | None, Vec | None, float]:
    big = _biggest_cylinder(structure, inst)
    if big is not None:
        return vec.norm(big.axis), _cyl_midpoint(big), abs(big.t_max - big.t_min) / 2.0
    if cand is not None and cand.get("axis") is not None and cand.get("point") is not None:
        return vec.norm(cand["axis"]), cand["point"], 0.0
    bb = structure.local_bbox(Target(inst, None))
    if bb is None:
        return None, None, 0.0
    dims = [bb[1][k] - bb[0][k] for k in range(3)]
    k_max = max(range(3), key=lambda k: dims[k])
    local_axis = (1.0 if k_max == 0 else 0.0, 1.0 if k_max == 1 else 0.0, 1.0 if k_max == 2 else 0.0)
    world_axis = vec.norm(vec.mat4_rotate(structure.instances[inst].transform, local_axis))
    return world_axis, structure.bbox_center(Target(inst, None)), dims[k_max] / 2.0


def _rotational_geom(structure: Structure, inst: int, cand: dict | None) -> tuple[Vec | None, Vec | None, float, float]:
    big = _biggest_cylinder(structure, inst)
    if big is not None:
        return vec.norm(big.axis), _cyl_midpoint(big), abs(big.t_max - big.t_min) / 2.0, big.radius
    if cand is not None and cand.get("axis") is not None and cand.get("point") is not None:
        return vec.norm(cand["axis"]), cand["point"], 0.0, float(cand.get("radius_mm") or 0.0)
    return None, structure.bbox_center(Target(inst, None)), 0.0, 0.0


def _collect_seeds(
    structure: Structure, joint_candidates: Sequence[dict], inst_motor_hints: Mapping[int, MotorHint],
) -> tuple[list[_Seed], set[int]]:
    cand_by_inst: dict[int, dict] = {}
    for c in joint_candidates:
        cid = c["instance"]
        if 0 < cid < len(structure.instances) and structure.instances[cid].effective_visible:
            if not (c.get("kind") == "motor" and is_motor_housing_or_bracket(structure.comp_name(cid))):
                cand_by_inst[cid] = c

    raw_flags: dict[int, tuple[str | None, MotorHint | None, bool, bool, bool, bool, bool]] = {}
    for i in range(1, len(structure.instances)):
        if not structure.instances[i].effective_visible:
            continue
        name = structure.comp_name(i)
        housing_excl = is_motor_housing_or_bracket(name)
        c = cand_by_inst.get(i)
        clue_kind = None if (c is None or (housing_excl and c.get("kind") == "motor")) else c.get("kind")
        m_hint = None if housing_excl else inst_motor_hints.get(i)
        act_code = None if (housing_excl or m_hint is not None) else detect_actuator_code(name)
        if clue_kind is None and act_code is not None:
            clue_kind = "motor"
        is_qdd = (m_hint is not None) or (act_code is not None)
        is_link = has_linkage_word(name)
        is_aux = clue_kind != "bearing" and is_always_aux_roller(name)
        is_gp = not is_aux and clue_kind != "bearing" and is_gear_or_pulley(name)
        is_whl = clue_kind not in ("bearing", "rail", "screw") and not is_qdd and is_drive_wheel(name)
        if clue_kind is not None or m_hint is not None or is_link or is_aux or is_gp or is_whl:
            raw_flags[i] = (clue_kind, m_hint, is_qdd, is_whl, is_aux, is_gp, is_link)

    cots_units: set[int] = set()
    for i, (clue_kind, m_hint, is_qdd, *_rest) in raw_flags.items():
        if clue_kind in ("bearing", "rail", "screw"):
            cots_units.add(i)
        elif m_hint is not None or is_qdd or clue_kind in ("motor", "reducer"):
            desc = [d for d in structure.descendants(i, include_self=False) if d in raw_flags]
            if not any(raw_flags[d][1] is not None or raw_flags[d][2] or raw_flags[d][0] in ("bearing", "rail", "screw") or raw_flags[d][3] for d in desc):
                cots_units.add(i)

    suppressed = {d for u in cots_units for d in structure.descendants(u, include_self=False)}
    active_ids = [i for i in sorted(raw_flags) if i not in suppressed]
    active_set = set(active_ids)
    seeds: list[_Seed] = []
    for i in active_ids:
        clue_kind, m_hint, is_qdd, is_whl, is_aux, is_gp, is_link = raw_flags[i]
        if i not in cots_units and not structure.component_of(i).bodies and any(d in active_set for d in structure.descendants(i, include_self=False)):
            continue
        c = cand_by_inst.get(i)
        if clue_kind in ("rail", "screw"):
            axis, pt, hlen, rmax = *_linear_geom(structure, i, c), 0.0
        else:
            axis, pt, hlen, rmax = _rotational_geom(structure, i, c)
        seeds.append(_Seed(
            i, structure.instances[i].path, structure.comp_name(i), clue_kind, m_hint, is_qdd,
            is_whl, is_aux, is_gp, is_link, axis, pt, hlen, max_radius=rmax, min_radius=rmax,
        ))
    return seeds, suppressed


def _line_coaxial_metrics(
    ax_a: Vec | None, pt_a: Vec | None, half_a: float, ax_b: Vec | None, pt_b: Vec | None, half_b: float,
) -> tuple[bool, float, float]:
    """返回 (是否同直线, 垂直偏离 mm, 沿轴表面间隙 mm)。"""
    if ax_a is None or ax_b is None or pt_a is None or pt_b is None or abs(vec.dot(ax_a, ax_b)) < LINE_MIN_COS:
        return False, math.inf, math.inf
    d = vec.sub(pt_b, pt_a)
    along_a, along_b = vec.dot(d, ax_a), vec.dot(d, ax_b)
    perp = min(vec.length(vec.sub(d, vec.mul(ax_a, along_a))), vec.length(vec.sub(d, vec.mul(ax_b, along_b))))
    if perp > LINE_OFFSET_MM:
        return False, perp, math.inf
    return True, perp, abs(along_a) - half_a - half_b


def _collect_geo_seeds(structure: Structure, suppressed: set[int]) -> list[_Seed]:
    """扫描所有可见实例自身的解析圆柱面（6 <= r <= 120 mm，排除紧固件与 90° 外圆角），按同轴线聚合为几何种子。"""
    out: list[_Seed] = []
    for i in range(1, len(structure.instances)):
        if not structure.instances[i].effective_visible or i in suppressed:
            continue
        vis_bodies = [b for b in structure.component_of(i).bodies if b.visible]
        if not vis_bodies:
            continue
        m = structure.instances[i].transform
        raw_world = [
            Cylinder(c.radius, vec.mat4_apply(m, c.origin), vec.norm(vec.mat4_rotate(m, c.axis)), c.t_min, c.t_max, c.area)
            for b in vis_bodies for c in b.cylinders
        ]
        valid = [
            c for c in merge_cylinders(raw_world)
            if GEO_MIN_RADIUS_MM <= c.radius <= GEO_MAX_RADIUS_MM
            and abs(c.t_max - c.t_min) >= GEO_MIN_HEIGHT_MM
            and c.area >= GEO_MIN_WRAP_RAD * c.radius * abs(c.t_max - c.t_min)
        ] if raw_world else []
        if not valid:
            continue
        line_groups: list[list[Cylinder]] = []
        for c in valid:
            c_mid, c_half = _cyl_midpoint(c), abs(c.t_max - c.t_min) / 2.0
            for grp in line_groups:
                r0 = grp[0]
                if _line_coaxial_metrics(r0.axis, _cyl_midpoint(r0), abs(r0.t_max - r0.t_min) / 2.0, c.axis, c_mid, c_half)[0]:
                    grp.append(c)
                    break
            else:
                line_groups.append([c])

        comp_name, path = structure.comp_name(i), structure.instances[i].path
        is_link, is_shaft = has_linkage_word(comp_name), is_interface_shaft_name(comp_name)
        for grp in line_groups:
            axis, anchor = _canonical_axis(grp[0].axis), _cyl_midpoint(grp[0])
            t_lo, t_hi = math.inf, -math.inf
            for c in grp:
                off, ch = vec.dot(vec.sub(_cyl_midpoint(c), anchor), axis), abs(c.t_max - c.t_min) / 2.0
                t_lo, t_hi = min(t_lo, off - ch), max(t_hi, off + ch)
            mid_pt = _clean_vec(vec.add(anchor, vec.mul(axis, (t_lo + t_hi) / 2.0)))
            out.append(_Seed(
                i, path, comp_name, None, None, False, False, False, False, is_link,
                axis, mid_pt, max(0.0, (t_hi - t_lo) / 2.0), is_geo_chain=True, is_interface_shaft=is_shaft,
                max_radius=max(c.radius for c in grp), min_radius=min(c.radius for c in grp),
            ))
    return out


def _lift_external_unit(structure: Structure, ref_insts: Sequence[int], target_inst: int) -> int:
    above = set(ref_insts) | {a for r in ref_insts for a in structure.ancestors(r)}
    u = target_inst
    while structure.instances[u].parent not in above:
        p = structure.instances[u].parent
        if p is None:
            break
        u = p
    return u


def _supplement_coaxial(
    structure: Structure, seeds: Sequence[_Seed], coaxial: Mapping[int, Sequence[str]],
) -> dict[int, list[str]]:
    out: dict[int, list[str]] = {k: list(v) for k, v in coaxial.items()}
    missing = [s.inst for s in seeds if not s.is_linear and s.inst not in out and s.axis is not None]
    if not missing:
        return out
    faces = [
        (i, vec.mat4_apply(structure.instances[i].transform, _cyl_midpoint(k)),
         vec.norm(vec.mat4_rotate(structure.instances[i].transform, k.axis)), abs(k.t_max - k.t_min) / 2.0, k.area)
        for i in range(1, len(structure.instances)) if structure.instances[i].effective_visible
        for b in structure.component_of(i).bodies if b.visible for k in b.cylinders
    ]
    sizes: dict[int, float] = {}
    for inst in missing:
        big = _biggest_cylinder(structure, inst)
        sz_self = None if big is None else structure.size(Target(inst, None))
        if big is None or sz_self is None:
            continue
        axis, mid, half = vec.norm(big.axis), _cyl_midpoint(big), abs(big.t_max - big.t_min) / 2.0
        skip = {inst, *structure.ancestors(inst), *structure.descendants(inst)}
        areas: dict[int, float] = {}
        for j, other_mid, other_axis, other_half, area in faces:
            if j in skip or abs(vec.dot(axis, other_axis)) < LINE_MIN_COS:
                continue
            d = vec.sub(other_mid, mid)
            along = vec.dot(d, axis)
            if vec.length(vec.sub(d, vec.mul(axis, along))) <= COAX_OFFSET_MM and abs(along) - half - other_half <= COAX_GAP_MM:
                u = _lift_external_unit(structure, (inst,), j)
                areas[u] = areas.get(u, 0.0) + area
        smallest = COAX_MIN_SIZE * min(sz_self)
        merged: dict[object, list] = {}
        for u in sorted(areas):
            if u not in sizes:
                usz = structure.size(Target(u, None))
                sizes[u] = 0.0 if usz is None else max(usz)
            if sizes[u] >= smallest:
                uname = structure.comp_name(u)
                merged.setdefault(u if is_unnamed_part(uname) else uname, [0.0, u, uname])[0] += areas[u]
        if merged:
            out[inst] = [nm for _, _, nm in sorted(merged.values(), key=lambda e: (-e[0], e[1]))]
    return out


def _top_subassembly(structure: Structure, inst: int) -> int:
    cur = inst
    while structure.instances[cur].parent not in (0, None):
        cur = structure.instances[cur].parent  # type: ignore[assignment]
    return cur


def _deepest_common_ancestor(structure: Structure, inst_ids: Sequence[int]) -> int:
    if not inst_ids:
        return 0
    chains = [[0, *reversed([a for a in structure.ancestors(i) if a != 0]), i] for i in inst_ids]
    common = 0
    for step in zip(*chains):
        if len(set(step)) == 1:
            common = step[0]
        else:
            break
    if common in inst_ids and len(inst_ids) == 1:
        p = structure.instances[common].parent
        return 0 if p is None else p
    return common


def _same_sub_context(structure: Structure, ids_a: Sequence[int], ids_b: Sequence[int]) -> bool:
    a_anc = set(ids_a) | {x for i in ids_a for x in structure.ancestors(i) if x != 0}
    b_anc = set(ids_b) | {x for i in ids_b for x in structure.ancestors(i) if x != 0}
    a_parents = {structure.instances[i].parent or 0 for i in ids_a}
    b_parents = {structure.instances[i].parent or 0 for i in ids_b}
    return bool(a_anc & b_anc) or (0 in a_parents and 0 in b_parents)


def _has_dup_top_subassembly(structure: Structure, tops_a: set[int], tops_b: set[int]) -> bool:
    return tops_a.isdisjoint(tops_b) and any(
        ta != tb and structure.instances[ta].component == structure.instances[tb].component
        and structure.instances[ta].parent == 0 and len(structure.children(ta)) > 0
        for ta in tops_a for tb in tops_b
    )


def _coaxial_cluster_link(
    structure: Structure, ca: Sequence[_Seed], cb: Sequence[_Seed],
) -> tuple[bool, bool, int, float]:
    """公共同轴与拓扑兼容检查；返回 (是否同轴且无序号/对侧冲突, same_sub, cross_sub, best_gap)。"""
    best_gap, any_coaxial = math.inf, False
    for a in ca:
        if a.axis is None or a.point is None:
            continue
        for b in cb:
            if b.axis is None or b.point is None:
                continue
            ok, _perp, gap = _line_coaxial_metrics(a.axis, a.point, a.half_len, b.axis, b.point, b.half_len)
            if not ok:
                return False, False, 1, math.inf
            any_coaxial, best_gap = True, min(best_gap, gap)
    if not any_coaxial or best_gap > MAX_SHAFT_GAP_MM:
        return False, False, 1, math.inf
    ja = {idx for s in ca for idx in joint_index_tokens(_path_text(s.path))}
    jb = {idx for s in cb for idx in joint_index_tokens(_path_text(s.path))}
    if ja and jb and ja.isdisjoint(jb):
        return False, False, 1, math.inf
    same_sub = _same_sub_context(structure, [s.inst for s in ca], [s.inst for s in cb])
    if not same_sub and best_gap > CROSS_SUB_GAP_MM:
        return False, False, 1, math.inf
    tops_a = {_top_subassembly(structure, s.inst) for s in ca}
    tops_b = {_top_subassembly(structure, s.inst) for s in cb}
    if best_gap > 5.0 and _has_dup_top_subassembly(structure, tops_a, tops_b):
        return False, False, 1, math.inf
    sides_a = {side_polarity(_path_text(s.path)) for s in ca} - {0}
    sides_b = {side_polarity(_path_text(s.path)) for s in cb} - {0}
    if len(sides_a) == 1 and len(sides_b) == 1 and next(iter(sides_a)) == -next(iter(sides_b)) and best_gap > 5.0:
        return False, False, 1, math.inf
    return True, same_sub, (0 if (tops_a & tops_b) else 1), best_gap


def _can_merge_rotational_clusters(
    structure: Structure, ca: list[_Seed], cb: list[_Seed],
) -> tuple[bool, int, float]:
    ok, same_sub, cross_sub, best_gap = _coaxial_cluster_link(structure, ca, cb)
    if not ok:
        return False, 1, math.inf
    a_wheels = any(s.is_wheel or s.is_always_aux for s in ca)
    b_wheels = any(s.is_wheel or s.is_always_aux for s in cb)
    if a_wheels and b_wheels and best_gap > 10.0:
        return False, 1, math.inf
    a_aux, b_aux = any(s.is_always_aux for s in ca), any(s.is_always_aux for s in cb)
    a_motors, b_motors = any(s.has_motor for s in ca), any(s.has_motor for s in cb)
    a_bearings, b_bearings = any(s.has_bearing for s in ca), any(s.has_bearing for s in cb)
    a_parents = {structure.instances[s.inst].parent or 0 for s in ca}
    b_parents = {structure.instances[s.inst].parent or 0 for s in cb}
    if a_aux != b_aux:
        other_complete = (b_motors and b_bearings) if a_aux else (a_motors and a_bearings)
        if not same_sub or other_complete or best_gap > 20.0:
            return False, 1, math.inf
    if a_motors and b_motors and (not (a_parents & b_parents) or best_gap > 10.0):
        return False, 1, math.inf
    if not same_sub and ((a_motors and a_bearings) or (b_motors and b_bearings) or a_wheels or b_wheels):
        return False, 1, math.inf
    return True, cross_sub, best_gap


def _cluster_rotational(structure: Structure, rot_seeds: list[_Seed]) -> list[list[_Seed]]:
    clusters: list[list[_Seed]] = [[s] for s in rot_seeds]
    while len(clusters) > 1:
        best_pair: tuple[int, float, int, int] | None = None
        for i in range(len(clusters)):
            for j in range(i + 1, len(clusters)):
                ok, cross_sub, gap = _can_merge_rotational_clusters(structure, clusters[i], clusters[j])
                if ok and (best_pair is None or (cross_sub, gap, i, j) < best_pair):
                    best_pair = (cross_sub, gap, i, j)
        if best_pair is None:
            break
        _, _, i, j = best_pair
        clusters[i] = clusters[i] + clusters[j]
        del clusters[j]
    return clusters


def _attach_and_discover_geo_chains(
    structure: Structure, rot_clusters: list[list[_Seed]], lin_clusters: list[list[_Seed]], geo_seeds: Sequence[_Seed],
) -> dict[int, list[str]]:
    """将大圆柱几何关联到已有旋转簇，并在无电机/轴承关键字的同轴大圆柱链上自动生成候选轴簇。"""
    extra_coax: dict[int, list[str]] = {}
    if not geo_seeds:
        return extra_coax
    lin_insts = {m.inst for lc in lin_clusters for m in lc}
    uncovered: list[_Seed] = []

    for g in geo_seeds:
        if g.inst in lin_insts:
            continue
        best_rc: tuple[int, float, int] | None = None
        for rc_idx, rc in enumerate(rot_clusters):
            if g.inst in {m.inst for m in rc}:
                best_rc = (-1, -math.inf, rc_idx)
                break
            ok, _same, cross_sub, gap = _coaxial_cluster_link(structure, rc, (g,))
            if ok and (best_rc is None or (cross_sub, gap, rc_idx) < best_rc):
                best_rc = (cross_sub, gap, rc_idx)
        if best_rc is not None:
            rc_idx = best_rc[2]
            rc = rot_clusters[rc_idx]
            rc_tree = {m.inst for m in rc} | {x for m in rc for x in (*structure.ancestors(m.inst), *structure.descendants(m.inst))}
            if g.inst not in rc_tree:
                if g.is_interface_shaft and not any(m.has_bearing or m.is_wheel or m.is_always_aux for m in rc):
                    rc.append(g)
                else:
                    uname = structure.comp_name(_lift_external_unit(structure, [m.inst for m in rc], g.inst))
                    lst = extra_coax.setdefault(rc_idx, [])
                    if uname not in lst:
                        lst.append(uname)
        else:
            uncovered.append(g)

    for gc in (_cluster_rotational(structure, uncovered) if len(uncovered) >= 2 else ()):
        by_inst: dict[int, _Seed] = {}
        for s in gc:
            if s.inst not in by_inst or s.max_radius > by_inst[s.inst].max_radius:
                by_inst[s.inst] = s
        dedup = list(by_inst.values())
        if len(dedup) < 2 or all(is_motor_housing_or_bracket(s.comp_name) for s in dedup):
            continue
        distinct = len({structure.instances[s.inst].component for s in dedup}) >= 2 or len({structure.instances[s.inst].parent for s in dedup}) >= 2
        has_token = any(has_joint_dof_token(_path_text(s.path)) or has_semantic_role(_path_text(s.path)) for s in dedup)
        if (distinct or has_token) and (any(s.max_radius >= GEO_STEPPED_MIN_RADIUS_MM for s in dedup) or has_token):
            rot_clusters.append(dedup)
    return extra_coax


def _same_linear_stage(structure: Structure, a: _Seed, b: _Seed) -> bool:
    if a.axis is not None and b.axis is not None and abs(vec.dot(a.axis, b.axis)) < LINE_MIN_COS:
        return False
    pa, pb = structure.instances[a.inst].parent or 0, structure.instances[b.inst].parent or 0
    if pa != 0 and pb != 0:
        if pa == pb or pa in (set(structure.ancestors(b.inst)) - {0}) or pb in (set(structure.ancestors(a.inst)) - {0}):
            return True
        gpa, gpb = structure.instances[pa].parent or 0, structure.instances[pb].parent or 0
        return gpa != 0 and gpa == gpb
    if pa == 0 and pb == 0 and a.point is not None and b.point is not None and a.axis is not None:
        d = vec.sub(b.point, a.point)
        lateral = vec.length(vec.sub(d, vec.mul(a.axis, vec.dot(d, a.axis))))
        return lateral <= 600.0 and abs(vec.dot(d, a.axis)) <= (a.half_len + b.half_len + 50.0)
    return False


def _cluster_linear(structure: Structure, lin_seeds: list[_Seed]) -> list[list[_Seed]]:
    clusters: list[list[_Seed]] = []
    for s in lin_seeds:
        for g in clusters:
            if any(_same_linear_stage(structure, m, s) for m in g):
                g.append(s)
                break
        else:
            clusters.append([s])
    return clusters


def _cluster_axis_and_point(members: Sequence[_Seed], is_linear: bool) -> tuple[Vec | None, Vec | None]:
    with_axis = [m for m in members if m.axis is not None and m.point is not None]
    if not with_axis:
        pts = [m.point for m in members if m.point is not None]
        return (None, None) if not pts else (None, _clean_vec(tuple(sum(p[k] for p in pts) / len(pts) for k in range(3))))

    ref = with_axis[0].axis  # type: ignore[assignment]
    acc = (0.0, 0.0, 0.0)
    for m in with_axis:
        ma = m.axis  # type: ignore[assignment]
        acc = vec.add(acc, ma if vec.dot(ma, ref) >= 0 else vec.mul(ma, -1.0))
    axis = _canonical_axis(acc if vec.length(acc) > 1e-9 else ref)

    if is_linear:
        chosen_pts = [m.point for m in with_axis if m.clue_kind == "screw" and m.point is not None] or [m.point for m in with_axis if m.point is not None]
    else:
        bearings = [m.point for m in with_axis if m.has_bearing and m.point is not None]
        wheels = [m.point for m in with_axis if (m.is_wheel or m.is_always_aux) and m.point is not None]
        shafts = [m.point for m in with_axis if m.is_interface_shaft and m.point is not None]
        chosen_pts = bearings or wheels or shafts or [m.point for m in with_axis if m.point is not None]

    mean_p = tuple(sum(p[k] for p in chosen_pts) / len(chosen_pts) for k in range(3))  # type: ignore[index]
    if not is_linear:
        line_anchor = tuple(sum(m.point[k] for m in with_axis) / len(with_axis) for k in range(3))  # type: ignore[index]
        mean_p = vec.add(line_anchor, vec.mul(axis, vec.dot(vec.sub(mean_p, line_anchor), axis)))
    return axis, _clean_vec(mean_p)


def _cluster_label(structure: Structure, sorted_m: Sequence[_Seed]) -> str:
    if len(sorted_m) == 1:
        return _path_text(sorted_m[0].path)
    anc = _deepest_common_ancestor(structure, [m.inst for m in sorted_m])
    return _path_text(structure.instances[anc].path) if anc != 0 else _path_text(sorted_m[0].path)


def _is_stepped_bore_pair(members: Sequence[_Seed]) -> bool:
    r8 = [m for m in members if m.max_radius >= GEO_STEPPED_MIN_RADIUS_MM]
    return len(r8) >= 2 and (max(m.max_radius for m in r8) - min(m.min_radius for m in r8 if m.min_radius > 0)) >= GEO_STEPPED_DIFF_MM


def _extract_motor_fields(sorted_m: Sequence[_Seed]) -> tuple[str | None, str | None, str | None]:
    m_seed = next((m for m in sorted_m if m.motor_hint is not None), None) or next((m for m in sorted_m if m.has_motor), None)
    if m_seed is None:
        return None, None, None
    m_match = None if m_seed.motor_hint is None else m_seed.motor_hint.matched_motor
    m_warn = None if (m_seed.motor_hint is None or m_seed.motor_hint.kind != "variant_warning") else m_seed.motor_hint.reason
    return m_seed.comp_name, m_match, m_warn


def _detect_parallel_loops(
    rot_clusters: Sequence[Sequence[_Seed]],
    rot_meta: Sequence[tuple[Vec | None, Vec | None, tuple[str, ...], frozenset[str]]],
) -> set[int]:
    loops: set[int] = set()
    for i, rc_i in enumerate(rot_clusters):
        ai, pi, _, ui = rot_meta[i]
        if ai is None or pi is None or len(ui) < 2 or any(m.is_wheel or m.is_always_aux for m in rc_i):
            continue
        for j in range(i + 1, len(rot_clusters)):
            aj, pj, _, uj = rot_meta[j]
            if aj is None or pj is None or len(uj) < 2 or any(m.is_wheel or m.is_always_aux for m in rot_clusters[j]):
                continue
            if abs(vec.dot(ai, aj)) >= LINE_MIN_COS:
                d = vec.sub(pj, pi)
                if vec.length(vec.sub(d, vec.mul(ai, vec.dot(d, ai)))) > LINE_OFFSET_MM and len(ui & uj) >= 2:
                    loops.update((i, j))
    return loops


def _classify_rot_cluster(
    sorted_m: Sequence[_Seed], label: str, axis: Vec | None, coax_parts: tuple[str, ...],
    extra_links: Sequence[str], in_loop: bool, vis_count: int,
) -> tuple[str, str]:
    anc_texts = (label, *(m.comp_name for m in sorted_m), *coax_parts, *extra_links)
    if in_loop or any(m.is_linkage for m in sorted_m) or any(has_linkage_word(t) for t in anc_texts):
        return "closed_loop", "revolute"
    has_motor, has_bearing = any(m.has_motor for m in sorted_m), any(m.has_bearing for m in sorted_m)
    if any(m.is_always_aux for m in sorted_m) or (any(m.is_gear_pulley for m in sorted_m) and not (has_motor and has_bearing and has_semantic_role(label))):
        return "optional_unmotorized", "continuous"
    if any(m.is_wheel for m in sorted_m):
        return "serial_active", "continuous"
    has_qdd = axis is not None and vis_count >= 2 and any(m.is_qdd for m in sorted_m)
    if has_motor and (has_bearing or bool(coax_parts) or len(sorted_m) >= 2 or has_semantic_role(label) or has_qdd):
        return "serial_active", "revolute"
    if len(sorted_m) >= 2 and all(m.is_geo_chain for m in sorted_m):
        if any(has_joint_dof_token(_path_text(m.path)) for m in sorted_m) or has_joint_dof_token(label) or _is_stepped_bore_pair(sorted_m):
            return "serial_active", "revolute"
    return "optional_unmotorized", "revolute"


def _build_ledger_with_hints(
    structure: Structure, joint_candidates: Sequence[dict], coaxial: Mapping[int, Sequence[str]], inst_motor_hints: Mapping[int, MotorHint],
) -> list[MechanismEntry]:
    seeds, suppressed = _collect_seeds(structure, joint_candidates, inst_motor_hints)
    geo_seeds = _collect_geo_seeds(structure, suppressed)
    if not seeds and not geo_seeds:
        return []
    full_coax = _supplement_coaxial(structure, seeds, coaxial) if seeds else {}
    lin_seeds = [s for s in seeds if s.is_linear]
    rot_core = [s for s in seeds if not s.is_linear and not (s.is_linkage and s.axis is None and not s.has_bearing and not s.has_motor)]
    rot_clusters = _cluster_rotational(structure, rot_core)
    lin_clusters = _cluster_linear(structure, lin_seeds)
    extra_geo_coax = _attach_and_discover_geo_chains(structure, rot_clusters, lin_clusters, geo_seeds)

    extra_links: dict[int, list[str]] = {}
    unattached: dict[int, list[_Seed]] = {}
    for bar in (s for s in seeds if not s.is_linear and s not in rot_core):
        b_anc = set(structure.ancestors(bar.inst)) - {0}
        hits = [idx for idx, rc in enumerate(rot_clusters) if b_anc & {a for m in rc for a in structure.ancestors(m.inst) if a != 0}]
        if hits:
            for idx in hits:
                extra_links.setdefault(idx, []).append(bar.comp_name)
        else:
            unattached.setdefault(structure.instances[bar.inst].parent or 0, []).append(bar)
    rot_clusters.extend(unattached.values())
    if not rot_clusters and not lin_clusters:
        return []

    vis_count = sum(1 for i in range(1, len(structure.instances)) if structure.instances[i].effective_visible)
    rot_meta: list[tuple[Vec | None, Vec | None, tuple[str, ...], frozenset[str]]] = []
    for idx, rc in enumerate(rot_clusters):
        axis, pt = _cluster_axis_and_point(rc, is_linear=False)
        own = {m.comp_name for m in rc}
        direct = [n for m in rc for n in full_coax.get(m.inst, ()) if n not in own]
        coax_list = list(dict.fromkeys(n for n in (*direct, *extra_geo_coax.get(idx, ()), *extra_links.get(idx, ())) if n not in own))
        rot_meta.append((axis, pt, tuple(coax_list), frozenset(n for n in direct if not is_unnamed_part(n))))

    loop_idxs = _detect_parallel_loops(rot_clusters, rot_meta)
    entries: list[tuple[tuple[int, int, tuple[str, ...]], MechanismEntry]] = []

    for lc in lin_clusters:
        sorted_m = sorted(lc, key=lambda m: (len(m.path), m.path))
        axis, pt = _cluster_axis_and_point(sorted_m, is_linear=True)
        parts = tuple(m.path for m in sorted_m)
        entry = MechanismEntry("serial_active", CATEGORY_TAGS["serial_active"], _cluster_label(structure, sorted_m), "prismatic", axis, pt, parts, (), *_extract_motor_fields(sorted_m))
        entries.append(((_CATEGORY_RANK[entry.category], min(len(p) for p in parts), parts[0]), entry))

    for idx, rc in enumerate(rot_clusters):
        sorted_m = sorted(rc, key=lambda m: (len(m.path), m.path))
        axis, pt, coax_parts, _ = rot_meta[idx]
        label, parts = _cluster_label(structure, sorted_m), tuple(m.path for m in sorted_m)
        cat, suggest = _classify_rot_cluster(sorted_m, label, axis, coax_parts, extra_links.get(idx, ()), idx in loop_idxs, vis_count)
        entry = MechanismEntry(cat, CATEGORY_TAGS[cat], label, suggest, axis, pt, parts, coax_parts, *_extract_motor_fields(sorted_m))
        entries.append(((_CATEGORY_RANK[cat], min(len(p) for p in parts), parts[0]), entry))

    entries.sort(key=lambda item: item[0])
    return [e for _, e in entries]


def build_mechanism_ledger(
    structure: Structure, joint_candidates: Sequence[dict], coaxial: Mapping[int, Sequence[str]], motors: Mapping[str, MotorEntry],
) -> list[MechanismEntry]:
    """将同轴轴承、电机、关节模组、驱动轮、直线导轨丝杠、四连杆及几何同轴大圆柱链归并为疑似传动机构台账。"""
    _, inst_motor_hints = match_motors_detailed(structure, motors)
    return _build_ledger_with_hints(structure, joint_candidates, coaxial, inst_motor_hints)


analyze_mechanisms = build_mechanism_ledger


def _format_ledger_line(entry: MechanismEntry) -> str:
    head = f"- {entry.tag} {entry.label}  建议 {entry.suggest}"
    if entry.axis is not None and entry.on_axis_at is not None:
        geom = f"轴向 {_xyz_text(entry.axis)}，on_axis_at {_xyz_text(entry.on_axis_at)} mm"
    elif entry.on_axis_at is not None:
        geom = f"无圆柱轴线，参考点 {_xyz_text(entry.on_axis_at)} mm"
    else:
        geom = "无圆柱轴线"
    leaf_names = [p[-1] for p in entry.parts]
    shown_leaves = leaf_names[:4]
    leaf_txt = "、".join(shown_leaves) + (f" 等 {len(leaf_names)} 件" if len(leaf_names) > len(shown_leaves) else "")
    segs = [f"{head}；{geom}", f"归并零件：{leaf_txt}"]
    if entry.coaxial_parts:
        shown_c = entry.coaxial_parts[:3]
        segs.append("同轴：" + "、".join(shown_c) + (f" 等 {len(entry.coaxial_parts)} 个" if len(entry.coaxial_parts) > len(shown_c) else ""))
    if entry.matched_motor is not None:
        segs.append(f"电机：{entry.motor_part} -> `{entry.matched_motor}`")
    elif entry.motor_warning is not None:
        segs.append(f"电机：⚠️ {entry.motor_part}（{entry.motor_warning}）")
    elif entry.motor_part is not None:
        segs.append(f"电机：{entry.motor_part}（未命中电机库）")
    else:
        segs.append("电机：未见同轴电机")
    return "；".join(segs)


def render_mechanism_section(
    structure: Structure,
    joint_candidates: Sequence[dict],
    coaxial: Mapping[int, Sequence[str]],
    motors: Mapping[str, MotorEntry],
) -> list[str]:
    """渲染附加到 structure.txt 的疑似传动机构台账与电机匹配提示段落（无候选且无电机匹配时返回 []）。"""
    motor_hints, inst_motor_hints = match_motors_detailed(structure, motors)
    ledger = _build_ledger_with_hints(structure, joint_candidates, coaxial, inst_motor_hints)
    if not ledger and not motor_hints:
        return []
    lines: list[str] = []
    if ledger:
        lines.append("## 识别到的疑似传动机构台账")
        lines.extend(_format_ledger_line(e) for e in ledger)
    if motor_hints:
        if lines:
            lines.append("")
        lines.append("## 电机型号匹配与近似变体提示")
        lines.extend(format_motor_hint_line(h) for h in motor_hints)
    return lines

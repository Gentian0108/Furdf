"""配置草稿生成器：候选关节/传感器识别、零件写法消歧、Fusion 关节草稿（fusion_draft.toml）与零关节 STEP 骨架草稿（step_draft.toml）。纯标准库。"""
from __future__ import annotations
import json, math, re, tempfile, tomllib
from collections.abc import Sequence
from pathlib import Path
from . import config, mech_ledger, motor_lib, motor_match, resolve, schema, sensor_lib, step_materials, vec
from .claim import Finder
from .diag import Diagnostics
from .kinds.anchors import DESIGN_AXES
from .names import PartPattern, normalize, parse_pattern, split_instance, wildcard_match
from .sensor_lib import SensorEntry, check_entry_use, check_orientation, check_shell, shell_size
from .structure import Structure, Target
from .vec import Vec

__all__ = ["CLUE_FORMAT", "COAXIAL_ANGLE_DEG", "COAXIAL_GAP_MM", "COAXIAL_MIN_SIZE", "COAXIAL_NAMES", "COAXIAL_OFFSET_MM",
           "DRAFT_TOML", "STEP_DRAFT_TOML", "coaxial_units", "draft_toml", "joint_candidates", "load_clues", "sensor_candidates", "step_draft_toml"]

DRAFT_TOML, STEP_DRAFT_TOML, CLUE_FORMAT = "fusion_draft.toml", "step_draft.toml", "furdf.joint_clues"
COAXIAL_ANGLE_DEG, COAXIAL_OFFSET_MM, COAXIAL_GAP_MM, COAXIAL_MIN_SIZE, COAXIAL_NAMES = 2.0, 0.5, 20.0, 0.5, 3
_UNNAMED = re.compile(r"(零部件|Component|组件|实体)\s*\d+(:\d+)?( .*)?")
_TAIL_INST, _DOC_EXT = re.compile(r":(\d+|\*|\?)$"), re.compile(r"\.(f3d|f3z|step|stp)$", re.IGNORECASE)
_FACE_AXIS = {"+x": (0, 1.0), "-x": (0, -1.0), "+y": (1, 1.0), "-y": (1, -1.0), "+z": (2, 1.0), "-z": (2, -1.0)}
_NON_SENSOR_MOUNT_WORDS = ("支架", "固定座", "安装座", "安装板", "底座", "底板", "转接板", "连接板", "压板", "护罩", "保护罩", "保护壳",
                           "上盖", "下盖", "端盖", "线缆", "螺丝", "mount", "holder", "bracket", "adapter", "plate", "cover", "guard", "cable", "screw")
_CAMERA_EN_RE, _LIDAR_EN_RE, _IMU_EN_RE = re.compile(r"(?<![a-z])(camera|webcam|rgbd|cam)s?(?![a-z])"), re.compile(r"(?<![a-z])(lidar|laser[-_ ]?scanner)s?(?![a-z])"), re.compile(r"(?<![a-z])imus?(?![a-z])")
_BASE_STRUCT_WORDS, _BASE_STRUCT_EN_RE = ("底盘", "底座", "底板", "基座", "机座", "车架", "机架"), re.compile(r"(?<![a-z])(base|chassis|pedestal|frame)(?![a-z])")
_ACTIVE_ELEMENT_WORDS, _ACTIVE_ELEMENT_EN_RE = ("电机", "马达", "舵机", "轴承", "减速", "导轨", "滑块", "丝杠", "丝杆", "轮"), re.compile(r"(?<![a-z])(motor|servo|bearing|gearbox|harmonic|rail|screw|wheel)s?(?![a-z])")
_BEARING_EN_RE = re.compile(r"(?<![a-z])bearings?(?![a-z])")

def _num(v: float, ndigits: int = 4) -> str:
    s = f"{round(float(v), ndigits) + 0.0:.{ndigits}f}".rstrip("0").rstrip(".")
    return "0" if s in ("", "-0") else s

def _position(structure: Structure, inst: int) -> Vec:
    c, m = structure.bbox_center(Target(inst, None)), structure.instances[inst].transform
    return c if c is not None else (m[3], m[7], m[11])

def _occ_label(path: tuple[str, ...]) -> str:
    return " > ".join(path) if path else "（根组件）"

def load_clues(tool_dir: Path) -> dict:
    """读 spec/joint_clues.toml；格式名、版本不对或正则编译不过抛 ValueError（带出错的正则）。"""
    path = Path(tool_dir) / "spec" / "joint_clues.toml"
    data = tomllib.loads(path.read_text(encoding="utf-8"))
    if data.get("format") != CLUE_FORMAT or data.get("version") != 1:
        raise ValueError(f"{path.name} 的 format / version 不对：要 {CLUE_FORMAT!r} 版本 1，收到 {data.get('format')!r} 版本 {data.get('version')!r}")
    for pat in (p for clue in data.get("clue", []) for p in (*clue.get("patterns", []), *clue.get("bore_patterns", []))):
        try:
            re.compile(pat)
        except re.error as e:
            raise ValueError(f"{path.name} 里的正则 {pat!r} 编译不过：{e}") from None
    return data

def _bore_mm(code: str) -> float | None:
    m = re.search(r"[0-9]*([0-9]{2})", code)
    return None if m is None else ((10.0, 12.0, 15.0, 17.0)[int(m.group(1))] if int(m.group(1)) < 4 else 5.0 * int(m.group(1)))

def _biggest_cylinder(structure: Structure, inst: int):
    return max(structure.cylinders(Target(inst, None)), key=lambda c: c.radius, default=None)

def _has_bore(structure: Structure, inst: int, code: str) -> bool:
    bore, big = _bore_mm(code), _biggest_cylinder(structure, inst)
    return bore is not None and big is not None and 2 * big.radius >= bore - 0.1

def _midpoint(c) -> Vec:
    return vec.add(c.origin, vec.mul(c.axis, (c.t_min + c.t_max) / 2))

def joint_candidates(structure: Structure, clues: dict) -> list[dict]:
    compiled = [(clue, [(re.compile(r"(?<![0-9])(?:" + p + r")(?![0-9])", re.IGNORECASE), key == "bore_patterns")
                        for key in ("patterns", "bore_patterns") for p in clue.get(key, [])]) for clue in clues.get("clue", [])]
    out = []
    for i in range(1, len(structure.instances)):
        name, low = structure.comp_name(i), structure.comp_name(i).lower()
        hit = next(((clue, word) for clue, pats in compiled
                    if (word := next((w for w in clue.get("words", []) if w.lower() in low), None)
                        or next((m.group(0) for p, hb in pats for m in p.finditer(name) if not hb or _has_bore(structure, i, m.group(0))), None)) is not None), None)
        if hit is not None:
            big = _biggest_cylinder(structure, i)
            out.append({"instance": i, "path": structure.instances[i].path, "kind": hit[0]["kind"], "word": hit[1], "suggest": hit[0]["suggest"],
                        "radius_mm": None if big is None else big.radius, "axis": None if big is None else big.axis, "point": None if big is None else big.origin})
    return sorted(out, key=lambda c: (structure.depth(c["instance"]), c["path"]))

def coaxial_units(structure: Structure, candidates: Sequence[dict]) -> dict[int, list[str]]:
    """候选的 instance → 和它同轴的零件名。没有同轴零件（或候选没有圆柱面）的不在结果里。"""
    round_ones = [c["instance"] for c in candidates if c["radius_mm"] is not None]
    if not round_ones:
        return {}
    faces = [(i, vec.mat4_apply(structure.instances[i].transform, _midpoint(k)),
              vec.norm(vec.mat4_rotate(structure.instances[i].transform, k.axis)), abs(k.t_max - k.t_min) / 2, k.area)
             for i in range(1, len(structure.instances)) for b in structure.component_of(i).bodies for k in b.cylinders]
    min_cos, sizes, out = math.cos(math.radians(COAXIAL_ANGLE_DEG)), {}, {}
    for inst in round_ones:
        big = _biggest_cylinder(structure, inst)
        axis, mid, half = vec.norm(big.axis), _midpoint(big), abs(big.t_max - big.t_min) / 2
        above = {inst, *structure.ancestors(inst)}
        skip, areas = above | set(structure.descendants(inst)), {}
        for j, other_mid, other_axis, other_half, area in faces:
            if j in skip or abs(vec.dot(axis, other_axis)) < min_cos:
                continue
            along = vec.dot(d := vec.sub(other_mid, mid), axis)
            if vec.length(vec.sub(d, vec.mul(axis, along))) > COAXIAL_OFFSET_MM or abs(along) - half - other_half > COAXIAL_GAP_MM:
                continue
            while structure.instances[j].parent not in above:
                j = structure.instances[j].parent
            areas[j] = areas.get(j, 0.0) + area
        smallest, merged = COAXIAL_MIN_SIZE * min(structure.size(Target(inst, None))), {}
        for u in sorted(areas):
            if sizes.setdefault(u, max(structure.size(Target(u, None)))) >= smallest:
                merged.setdefault(u if _UNNAMED.fullmatch(nm := structure.comp_name(u)) else nm, [0.0, u, nm])[0] += areas[u]
        if merged:
            out[inst] = [name for _, _, name in sorted(merged.values(), key=lambda e: (-e[0], e[1]))]
    return out

def sensor_candidates(structure: Structure, library: dict[str, SensorEntry]) -> list[dict]:
    out = []
    for i in range(1, len(structure.instances)):
        name, target = structure.comp_name(i), Target(i, None)
        for key, entry in ((k, e) for k, e in sorted(library.items()) if any(wildcard_match(h, name) for h in e.part_hints)):
            size, problem = shell_size(entry, structure, target)
            size, ok = (structure.size(target), False) if problem is not None else (
                size, entry.shell_size_mm is None if size is None else check_shell(entry, size, "", Diagnostics()))
            out.append({"instance": i, "path": structure.instances[i].path, "type": key, "status": entry.status, "size_mm": size, "size_ok": ok, "problem": problem})
    return sorted(out, key=lambda c: (not c["size_ok"], structure.depth(c["instance"]), c["path"]))

def _slug(raw: str, prefix: str, fallback: str) -> str:
    s = re.sub(r"[^A-Za-z0-9]+", "_", normalize(raw)).strip("_").lower()
    return fallback if not s else (f"{prefix}_{s}" if s.isdigit() else s)

def _unique_name(cand: str, used: set[str]) -> str:
    out, k = cand, 2
    while out.lower() in used:
        out, k = f"{cand}_{k}", k + 1
    used.add(out.lower())
    return out

def _toml_str(s: str) -> str:
    return json.dumps(s, ensure_ascii=False)

def _pattern_val_to_toml(val: str | dict) -> str:
    if isinstance(val, str):
        return _toml_str(val)
    return "{ " + ", ".join(f"{k} = [" + ", ".join(_toml_str(s) for s in val[k]) + "]" if isinstance(val[k], list)
                            else f"{k} = {_toml_str(val[k])}" for k in ("name", "instance", "path", "body") if k in val) + " }"

def _as_pattern_dict(val: str | dict) -> dict:
    if isinstance(val, dict):
        return dict(val)
    p = parse_pattern(val, "", Diagnostics())
    return {"instance": val} if p is None else ({"path": list(p.segments)} if p.kind == "path" else {p.kind: p.segments[0]})

def _choose_inst_pattern(structure: Structure, finder: Finder, inst_id: int, scope_ids: set[int]) -> tuple[str | dict, PartPattern, list[int]]:
    """为 inst_id 挑选在 scope_ids 上命中数最少、写法最清晰的零件模式；重名短实例名自动消歧为 { path = [...] }。"""
    norm_name, comp_name = normalize(structure.instances[inst_id].name), structure.comp_name(inst_id)
    chain = [*(anc for anc in reversed(structure.ancestors(inst_id)) if anc != 0), inst_id]
    path_segs = [normalize(structure.instances[aid].name) if _TAIL_INST.search(normalize(structure.instances[aid].name)) else structure.comp_name(aid) for aid in chain]
    cands: list[str | dict] = [
        *([norm_name] if norm_name and "+" not in norm_name and "/" not in norm_name and (_TAIL_INST.search(norm_name) or (len(chain) == 1 and norm_name == comp_name)) else []),
        *([{"path": path_segs}] if len(chain) >= 2 and all(path_segs) else []),
        *([{"instance": norm_name}] if norm_name else []), *([{"path": path_segs}] if all(path_segs) else []), *([{"name": comp_name}] if comp_name else [])]
    if scored := [(len(hits), rank, val, pat, hits) for rank, val in enumerate(cands)
                  if (pat := parse_pattern(val, "", Diagnostics())) is not None
                  and inst_id in (hits := [t.instance for t in finder.matches(pat) if t.instance in scope_ids])]:
        return min(scored, key=lambda x: (x[0], x[1]))[2:]
    fval: dict = {"instance": norm_name} if norm_name else {"name": comp_name or "*"}
    return fval, parse_pattern(fval, "", Diagnostics()) or PartPattern("name", ("*",), None, "*"), [inst_id]

def _disambiguate_link_patterns(
    structure: Structure, finder: Finder, alive_ids: set[int], group_members: dict[int, list[int]],
    ordered_gids: Sequence[int], visited: Sequence[int], base_gid: int,
) -> tuple[dict[int, list[int]], dict[int, tuple[str | dict, PartPattern, list[int]]], set[int], list[int]]:
    """为各 link 组的显式实例选模式并消除跨 link 通配符平局（E203）。"""
    explicit_insts = {gid: [i for i in group_members[gid] if i in alive_ids
                            and not (structure.instances[i].parent in set(group_members[gid]) and structure.instances[i].parent != 0)]
                      for gid in ordered_gids}
    chosen = {i: _choose_inst_pattern(structure, finder, i, alive_ids) for gid in ordered_gids for i in explicit_insts[gid]}
    inst_to_tree_gid = {d: gid for gid in visited for i in explicit_insts[gid] for d in structure.descendants(i, include_self=True) if d in alive_ids}
    dropped_from_base = [i for i in explicit_insts[base_gid] if any(inst_to_tree_gid.get(h, base_gid) != base_gid for h in chosen[i][2])]
    explicit_insts[base_gid] = [i for i in explicit_insts[base_gid] if i not in set(dropped_from_base)]
    spilled_onto = {h for gid in visited for i in explicit_insts[gid] for h in chosen[i][2] if inst_to_tree_gid.get(h) not in (None, gid)}
    upgraded_body_insts: set[int] = set()
    if not spilled_onto:
        return explicit_insts, chosen, upgraded_body_insts, dropped_from_base

    def _target_leaves(t: Target) -> list[tuple[int, int]]:
        if t.body is not None:
            return [(t.instance, t.body)] if structure.component_of(t.instance).bodies[t.body].visible else []
        return [(lf.instance, lf.body) for lf in structure.leaves(t.instance)
                if structure.instances[lf.instance].effective_visible and structure.component_of(lf.instance).bodies[lf.body].visible]

    claimed_half_leaves, extra_by_gid = {}, {}
    for _nhits, _neg_idx, gid, i in sorted([(len(chosen[i][2]), -idx_g, gid, i) for idx_g, gid in enumerate(visited)
                                            for i in explicit_insts[gid] if i in spilled_onto], key=lambda x: (x[0], x[1], x[3])):
        if not (vis_bodies := [b for b in structure.component_of(i).bodies if b.visible]):
            continue
        dval, bnames = _as_pattern_dict(chosen[i][0]), [normalize(b.name) for b in vis_bodies]
        dval["body"] = bnames[0] if len(bnames) == 1 and "*" not in bnames[0] and "?" not in bnames[0] else "*"
        if (upat := parse_pattern(dval, "", Diagnostics())) is None:
            continue
        uleaves = [lf for t in finder.matches(upat) if t.instance in alive_ids for lf in _target_leaves(t)]
        if any(claimed_half_leaves.get(lf, gid) != gid for lf in uleaves):
            continue
        claimed_half_leaves.update({lf: gid for lf in uleaves})
        chosen[i] = (dval, upat, [i])
        upgraded_body_insts.add(i)
        for d in (x for x in structure.descendants(i, include_self=False) if x in group_members[gid] and x in alive_ids
                  and x not in explicit_insts[gid] and x not in extra_by_gid.get(gid, ())):
            extra_by_gid.setdefault(gid, []).append(d)
            chosen[d] = _choose_inst_pattern(structure, finder, d, alive_ids)
    for gid, extras in extra_by_gid.items():
        explicit_insts[gid].extend(extras)

    while True:
        leaf_best: dict[tuple[int, int], tuple[float, set[int], list[tuple[int, int]]]] = {}
        for gid in visited:
            for i in explicit_insts[gid]:
                for t in (x for x in finder.matches(chosen[i][1]) if x.instance in alive_ids):
                    score = structure.depth(t.instance) + (0.5 if t.body is not None else 0.0)
                    for lf in _target_leaves(t):
                        cur = leaf_best.get(lf)
                        if cur is None or score > cur[0]:
                            leaf_best[lf] = (score, {gid}, [(gid, i)])
                        elif score == cur[0]:
                            cur[1].add(gid)
                            cur[2].append((gid, i))
        ties = [sources for _score, gids, sources in leaf_best.values() if len(gids) > 1]
        if not ties:
            break
        drop_gid, drop_i = max(ties[0], key=lambda gi: (len(chosen[gi[1]][2]), gi[0] != base_gid, gi[1]))
        explicit_insts[drop_gid] = [x for x in explicit_insts[drop_gid] if x != drop_i]
        dropped_from_base.append(drop_i)
    return explicit_insts, chosen, upgraded_body_insts, dropped_from_base

def _robot_name_from_doc(doc_name: str) -> str:
    robot_name = _slug(_DOC_EXT.sub("", doc_name).strip(), "robot", "robot")
    return "robot" if robot_name.lower() == "scene" else robot_name

def _joint_block_lines(comment: str, jname: str, jtype: str, parent: str, child: str, pt: Vec, origin_todo: str,
                       ax: Vec, axis_todo: str, limit_line: str | None, feature_pair: tuple[str, str] | None = None) -> list[str]:
    origin_ln, axis_ln = feature_pair if feature_pair is not None else (
        f'origin = {{ feature = "point", xyz_mm = [{_num(pt[0])}, {_num(pt[1])}, {_num(pt[2])}] }}{origin_todo}',
        f"axis = {{ vector = [{_num(ax[0])}, {_num(ax[1])}, {_num(ax[2])}] }}{axis_todo}")
    out = ["", comment, "[[joint]]", f"name = {_toml_str(jname)}", f"type = {_toml_str(jtype)}",
           f"parent = {_toml_str(parent)}", f"child = {_toml_str(child)}", origin_ln, axis_ln]
    return [*out, limit_line] if limit_line is not None else out

# ---------------------------------------------------------------- Fusion 关节与刚性组 → fusion_draft.toml

def draft_toml(structure: Structure) -> str | None:
    """由设计里已有的 Fusion 关节与刚性组生成配置草稿；没有任何可用的关节或刚性组时返回 None。"""
    if not structure.fusion_joints and not structure.rigid_groups:
        return None
    path_to_id = {inst.path: inst.id for inst in structure.instances}
    usable_joints = [j for j in structure.fusion_joints if j.occurrence_one in path_to_id and j.occurrence_two in path_to_id
                     and path_to_id[j.occurrence_one] != path_to_id[j.occurrence_two]]
    usable_groups = [expanded for g in structure.rigid_groups
                     if len(expanded := list(dict.fromkeys(
                         d for p in g.occurrences if p in path_to_id
                         for d in (structure.descendants(path_to_id[p], include_self=True) if g.include_children else [path_to_id[p]])))) >= 2]
    if not usable_joints and not usable_groups:
        return None

    uf, touched, group_members = list(range(len(structure.instances))), set(), {}
    def find(x: int) -> int:
        while uf[x] != x:
            uf[x] = uf[uf[x]]
            x = uf[x]
        return x

    for j in usable_joints:
        a, b = path_to_id[j.occurrence_one], path_to_id[j.occurrence_two]
        touched.update((a, b))
        if j.kind == "rigid" and find(a) != find(b):
            uf[max(find(a), find(b))] = min(find(a), find(b))
    for members in usable_groups:
        touched.update(members)
        for m in (x for x in members[1:] if find(members[0]) != find(x)):
            uf[max(find(members[0]), find(m))] = min(find(members[0]), find(m))
    for i in sorted(touched):
        group_members.setdefault(find(i), []).append(i)
    if not group_members:
        return None

    active_candidates, todo_joints, adj = [], [], {gid: [] for gid in group_members}
    for idx, j in enumerate(x for x in usable_joints if x.kind != "rigid"):
        u, v = find(path_to_id[j.occurrence_one]), find(path_to_id[j.occurrence_two])
        if u == v:
            todo_joints.append((j, u, v, "两端已在同一刚性组或刚性连接内"))
        elif j.kind in ("revolute", "slider"):
            active_candidates.append((idx, j, u, v))
            adj[u], adj[v] = [*adj[u], v], [*adj[v], u]
        else:
            todo_joints.append((j, u, v, f"URDF 不直接支持 {j.kind} 多自由度关节，请按需拆成多个单轴关节或改写"))

    comps, seen_g = [], set()
    for gid in (g for g in sorted(group_members) if g not in seen_g):
        comp, q = [], [gid]
        seen_g.add(gid)
        while q:
            comp.append(cur := q.pop(0))
            q.extend(nxt for nxt in adj[cur] if nxt not in seen_g and not seen_g.add(nxt))
        comps.append(sorted(comp))

    base_gid = min(comps, key=lambda c: (0 if len(c) > 1 else 1, 0 if (0 in c and (len(c) > 1 or len(group_members.get(0, ())) > 1)) else 1,
                                         -len(c), 0 if any(any(i != 0 for i in group_members[g]) for g in c) else 1, c[0]))[0]
    visited, visited_set, queue, tree_edges, used_idxs = [base_gid], {base_gid}, [base_gid], [], set()
    while queue:
        pg = queue.pop(0)
        for idx, j, u, v in active_candidates:
            if idx not in used_idxs and (nxt := (v if (u == pg and v not in visited_set) else (u if (v == pg and u not in visited_set) else None))) is not None:
                visited_set, used_idxs = visited_set | {nxt}, used_idxs | {idx}
                visited, tree_edges, queue = [*visited, nxt], [*tree_edges, (pg, nxt, j)], [*queue, nxt]
    for idx, j, u, v in active_candidates:
        if idx not in used_idxs:
            todo_joints.append((j, u, v, "闭环或并联重复关节（URDF 只能表达树，已在此处断开；MuJoCo 闭环可改填 [[mujoco.connect]]）"
                                if (u in visited_set and v in visited_set) else "与根刚体不连通的独立活动关节（请补充连接关节或合并刚体）"))

    used_links, link_names, seq = {"world", "base_footprint"}, {}, 0
    ordered_gids = visited + [gid for gid in sorted(group_members) if gid not in visited_set]
    for gid in ordered_gids:
        if not (non_root := [i for i in group_members[gid] if i != 0]):
            cand = "base_link" if gid == base_gid else "root_link"
        elif gid == base_gid:
            slug = _slug(split_instance(structure.instances[non_root[0]].name)[0], "base_link", "base_link")
            cand = "base_link" if slug in ("base", "base_link") else slug
        else:
            seq += 1
            cname, inst_no = split_instance(structure.instances[non_root[0]].name)
            slug = _slug(cname, "link", f"link_{seq}")
            cand = f"{slug}_{inst_no}" if (inst_no is not None and inst_no > 1 and not slug.endswith(f"_{inst_no}")) else slug
        link_names[gid] = _unique_name(cand, used_links)

    finder, alive_ids = Finder(structure, Diagnostics()), {inst.id for inst in structure.instances[1:] if inst.effective_visible}
    explicit_insts, chosen, upgraded_body_insts, dropped_from_base = _disambiguate_link_patterns(
        structure, finder, alive_ids, group_members, ordered_gids, visited, base_gid)
    claimed_by_tree = {d for gid in visited for i in explicit_insts[gid]
                       for d in ([i] if i in upgraded_body_insts else structure.descendants(i, include_self=True))}
    unclaimed_leaves = [(inst.id, b.index) for inst in structure.instances if inst.effective_visible
                        for b in structure.component_of(inst.id).bodies if b.visible and inst.id not in claimed_by_tree]
    lines = ["# 由 Fusion 设计里已有的关节与刚性组自动生成的配置草稿。",
             "# 请逐项核对所有 # TODO，确认无误后可重命名为正式配置文件（如 my_robot.toml）。",
             "", "[robot]", f"name = {_toml_str(_robot_name_from_doc(structure.document.name))}", 'output = "."',
             'front = "+X"  # TODO: 确认朝向（前方）', 'up = "+Z"     # TODO: 确认朝向（上方）',
             "", "[base]", f"link = {_toml_str(link_names[base_gid])}", "footprint = false", 'ground = "none"']
    for gid in visited:
        pats = [_pattern_val_to_toml(chosen[i][0]) for i in explicit_insts[gid]]
        lines.extend(["", f"# 刚体零件：{'、'.join(_occ_label(structure.instances[i].path) for i in group_members[gid])}"])
        if gid == base_gid and (unclaimed_leaves or dropped_from_base):
            loose, seen_loose = [], set()
            for inst_id, _ in unclaimed_leaves:
                top = inst_id
                while top != 0 and structure.instances[top].parent not in (0, None) and structure.instances[top].parent not in claimed_by_tree:
                    top = structure.instances[top].parent
                if top not in seen_loose:
                    seen_loose.add(top)
                    loose.append(_occ_label(structure.instances[top].path))
            if loose:
                lines.append(f'# TODO: 以下零件未连入活动关节树，暂由 "*" 兜底归入 {link_names[base_gid]}：'
                             f'{"、".join(loose[:8])}{f" 等 {len(loose)} 处" if len(loose) > 8 else ""}')
            pats.append('"*"')
        lines.extend(["[[link]]", f"name = {_toml_str(link_names[gid])}",
                      "parts = [" + ", ".join(pats) + "]" if pats else "# TODO: 该刚体暂无可见实体零件"])

    used_joints: set[str] = {"base_footprint_joint"}
    for j_seq, (pg, cg, j) in enumerate(tree_edges, start=1):
        jname = _unique_name(_slug(j.name, "joint", f"joint_{j_seq}"), used_joints)
        if j.kind == "revolute":
            jtype, limit_line = ("revolute", f"limit = {{ lower_deg = {_num(j.limits[0])}, upper_deg = {_num(j.limits[1])} }}") if j.limits is not None else ("continuous", None)
        else:
            jtype = "prismatic"
            limit_line = (f"limit = {{ lower_mm = {_num(j.limits[0])}, upper_mm = {_num(j.limits[1])} }}"
                          if j.limits is not None else "limit = { lower_mm = -50, upper_mm = 50 }  # TODO: Fusion 滑动关节未设限位，请填写实际行程")
        pt, origin_todo = (j.origin_mm, "") if j.origin_mm is not None else (
            _position(structure, next((i for i in group_members[cg] if i != 0), 0)), "  # TODO: Fusion 关节原点未读出，暂取子刚体位置，请核对")
        ax, axis_todo = (vec.norm(j.axis), "") if (j.axis is not None and vec.length(j.axis) >= 1e-6) else (
            (0.0, 0.0, 1.0), "  # TODO: Fusion 关节轴向未读出，暂填 +Z，请核对")
        lines.extend(_joint_block_lines(f"# Fusion 关节：{j.name or jname}（{j.kind}：{_occ_label(j.occurrence_one)} <-> {_occ_label(j.occurrence_two)}）",
                                        jname, jtype, link_names[pg], link_names[cg], pt, origin_todo, ax, axis_todo, limit_line))

    unreachable_gids = [gid for gid in ordered_gids if gid not in visited_set
                        and (any(i != 0 for i in group_members[gid]) or bool(structure.component_of(0).bodies))]
    if todo_joints or unreachable_gids:
        lines.extend(["", "# ── 以下关节或刚体未能直接展开为 URDF 单轴树，请手动处理 ──"])
        for gid in unreachable_gids:
            pats = [_pattern_val_to_toml(chosen[i][0]) for i in explicit_insts[gid]]
            lines.extend([f"# TODO: 未连入主运动树的刚体 {link_names[gid]}（{'、'.join(_occ_label(structure.instances[i].path) for i in group_members[gid])}）",
                          "# [[link]]", f"# name = {_toml_str(link_names[gid])}", *(["# parts = [" + ", ".join(pats) + "]"] if pats else [])])
        for j, u, v, reason in todo_joints:
            detail = f"# TODO: 关节 {j.name or '（未命名）'}（{j.kind}，{link_names[u]} <-> {link_names[v]}）：{reason}"
            detail += f"；原点 [{_num(j.origin_mm[0])}, {_num(j.origin_mm[1])}, {_num(j.origin_mm[2])}] mm" if j.origin_mm is not None else ""
            detail += f"；轴向 [{_num(j.axis[0])}, {_num(j.axis[1])}, {_num(j.axis[2])}]" if j.axis is not None else ""
            detail += f"；限位 [{_num(j.limits[0])}, {_num(j.limits[1])}] {'mm' if j.kind == 'slider' else 'deg'}" if j.limits is not None else ""
            lines.append(detail)
    return "\n".join(lines) + "\n"

# ---------------------------------------------------------------- 零关节 STEP → step_draft.toml

def _sensor_supports_collision() -> bool:
    return any(getattr(k, "name", None) == "collision" for k in (*getattr(schema, "SENSOR_KEYS", ()), *getattr(config, "SENSOR_KEYS", ())))

def _robot_supports_key(key_name: str) -> bool:
    return any(getattr(k, "name", None) == key_name for k in (*getattr(schema, "ROBOT_KEYS", ()), *getattr(config, "ROBOT_KEYS", ())))

def _spec_dicts(obj: object) -> list[dict]:
    return [obj, *(d for v in obj.values() for d in _spec_dicts(v))] if isinstance(obj, dict) else []

def _builtin_sensor_usable(entry: SensorEntry, structure: Structure, target: Target, finder: Finder) -> bool:
    d = Diagnostics()
    if not check_entry_use(entry, structure, target, "", d) or d.has_errors:
        return False
    bb, scoped = structure.local_bbox(target), finder.scoped(target.instance)
    if entry.origin.get("feature") == "bbox_center" and (bb is None or (entry.origin.get("bbox_about") == "largest_cylinder" and structure.bbox_about_cylinder(target)[0] is None)):
        return False
    for sub in (*_spec_dicts(entry.origin), *_spec_dicts(entry.axes)):
        feat = sub.get("feature")
        if ((feat == "bbox_center" and bb is None) or (feat == "largest_cylinder" and len(structure.largest_cylinders(target)) != 1)
                or (feat == "cylinder" and not structure.cylinders(target)) or (feat in ("plane", "largest_plane") and not structure.planes(target))):
            return False
        if "part" in sub and isinstance(sub["part"], (str, dict)):
            if (p := parse_pattern(sub["part"], "", Diagnostics())) is None or len(scoped.prune(scoped.matches(p))) != 1:
                return False
    face = entry.origin.get("bbox_face") if (entry.z_along_origin_face and entry.origin.get("feature") == "bbox_center") else None
    if isinstance(face, str) and face in _FACE_AXIS and isinstance(entry.axes.get("z"), dict):
        k, sign = _FACE_AXIS[face]
        face_n = vec.norm(vec.mat4_rotate(structure.instances[target.instance].transform, (sign if k == 0 else 0.0, sign if k == 1 else 0.0, sign if k == 2 else 0.0)))
        inner = entry.axes["z"].get("nearest_own_axis", entry.axes["z"])
        if isinstance(inner, dict) and inner.get("feature") == "largest_cylinder":
            cyl, m = structure.largest_cylinders(target)[0], structure.instances[target.instance].transform
            best_own = max((vec.norm(vec.mat4_rotate(m, ax)) for ax in ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))), key=lambda oa: abs(vec.dot(oa, cyl.axis)))
            if not check_orientation(entry, best_own, face_n, "", d) or d.has_errors:
                return False
    return True

def _generic_sensor_stem(comp_name: str) -> str | None:
    low = normalize(comp_name).lower()
    if any(w in low for w in _NON_SENSOR_MOUNT_WORDS):
        return None
    for words, rx, kind in ((("相机", "摄像头"), _CAMERA_EN_RE, "camera"), (("激光雷达", "雷达"), _LIDAR_EN_RE, "lidar"), (("陀螺仪", "惯导"), _IMU_EN_RE, "imu")):
        if any(w in low for w in words) or rx.search(low) is not None:
            stem = _slug(comp_name, kind, kind)
            return stem[:-5] if stem.endswith("_link") and len(stem) > 5 else stem
    return None

def _is_base_anchor_part(comp_name: str) -> bool:
    low = normalize(comp_name).lower()
    return not (any(w in low for w in _ACTIVE_ELEMENT_WORDS) or _ACTIVE_ELEMENT_EN_RE.search(low)) and (
        any(w in low for w in _BASE_STRUCT_WORDS) or _BASE_STRUCT_EN_RE.search(low) is not None)

def _unique_frame_pair(stem: str, extra_frame_names: Sequence[str], used_links: set[str], used_joints: set[str], numbered: bool = False) -> tuple[str, str]:
    clean, k = (stem[:-5] if stem.endswith("_link") and len(stem) > 5 else stem), 1
    while True:
        prefix = f"{clean}_{k}" if (k > 1 or numbered) else clean
        lname = f"link_{k}" if (numbered and clean == "link") else f"{prefix}_link"
        jname = f"joint_{k}" if (numbered and clean == "link") else config.sensor_joint_name(lname)
        all_l = [lname.lower(), *(f"{prefix}_{ef}_link".lower() for ef in extra_frame_names)]
        all_j = [jname.lower(), *(f"{prefix}_{ef}_joint".lower() for ef in extra_frame_names)]
        if not any(x in used_links for x in all_l) and not any(x in used_joints for x in all_j):
            used_links.update(all_l)
            used_joints.update(all_j)
            return lname, jname
        k += 1

def _format_mech_todo(prefix: str, entry: mech_ledger.MechanismEntry, suffix: str) -> str:
    segs = [f"# TODO: {prefix}：{entry.label}（建议 {entry.suggest}）"]
    if entry.axis is not None and entry.on_axis_at is not None:
        segs.append(f"轴向 [{_num(entry.axis[0])}, {_num(entry.axis[1])}, {_num(entry.axis[2])}]，参考点 [{_num(entry.on_axis_at[0])}, {_num(entry.on_axis_at[1])}, {_num(entry.on_axis_at[2])}] mm")
    elif entry.on_axis_at is not None:
        segs.append(f"参考点 [{_num(entry.on_axis_at[0])}, {_num(entry.on_axis_at[1])}, {_num(entry.on_axis_at[2])}] mm")
    if entry.parts:
        leaf_names = [p[-1] for p in entry.parts]
        segs.append("关联零件：" + "、".join(leaf_names[:4]) + (f" 等 {len(leaf_names)} 件" if len(leaf_names) > 4 else ""))
    return "；".join([*segs, suffix] if suffix else segs)

def _mean_pos(structure: Structure, inst_ids: Sequence[int], weighted: bool = False) -> Vec:
    if not inst_ids:
        return (0.0, 0.0, 0.0)
    acc, w_tot = [0.0, 0.0, 0.0], 0.0
    for i in inst_ids:
        p, sz = _position(structure, i), (structure.size(Target(i, None)) if weighted else None)
        w = max(1.0, sz[0] * sz[1] * sz[2]) if sz is not None else 1.0
        acc[0], acc[1], acc[2], w_tot = acc[0] + p[0] * w, acc[1] + p[1] * w, acc[2] + p[2] * w, w_tot + w
    return (acc[0] / w_tot, acc[1] / w_tot, acc[2] / w_tot)

def _common_nonroot_sub(structure: Structure, inst_ids: Sequence[int]) -> int:
    anc = mech_ledger._deepest_common_ancestor(structure, inst_ids)
    return 0 if (anc in inst_ids and not structure.children(anc)) else anc

def _feature_joint_anchor(structure: Structure, finder: Finder, all_nonroot_ids: set[int], bearing_insts: set[int],
                          seed_cands: Sequence[int], entry: mech_ledger.MechanismEntry) -> tuple[str, str] | None:
    if entry.axis is None or vec.length(entry.axis) < 1e-6:
        return None
    cand_ax = vec.norm(entry.axis)
    card_name, card_vec = max(DESIGN_AXES.items(), key=lambda kv: vec.dot(cand_ax, kv[1]))
    def _rank(i: int) -> tuple[int, float, int]:
        cname, low = structure.comp_name(i), structure.comp_name(i).lower()
        role = 0 if (i in bearing_insts or "轴承" in low or _BEARING_EN_RE.search(low)) else (
            1 if (motor_match.is_drive_wheel(cname) or motor_match.is_interface_shaft_name(cname)) else 2)
        return (role, 0.0 if entry.on_axis_at is None else vec.length(vec.sub(_position(structure, i), entry.on_axis_at)), i)

    for seed_inst in sorted(dict.fromkeys(seed_cands), key=_rank):
        target = Target(seed_inst, None)
        if len(cands := (() if structure.local_bbox(target) is None else structure.largest_cylinders(target))) != 1:
            continue
        cyl, cyl_ax = cands[0], vec.norm(cands[0].axis)
        if abs(vec.dot(cyl_ax, cand_ax)) < 0.995 or vec.dot(cyl_ax, card_vec) * vec.dot(cyl_ax, cand_ax) <= 1e-3:
            continue
        seed_sel, seed_pat, _ = _choose_inst_pattern(structure, finder, seed_inst, all_nonroot_ids)
        if finder.prune(finder.matches(seed_pat)) != [target]:
            continue
        bc = structure.bbox_center(target)
        t_bc = 0.0 if bc is None else vec.dot(vec.sub(bc, cyl.origin), cyl.axis)
        o_feat = "bbox_center" if (bc is not None and min(cyl.t_min, cyl.t_max) - 5.0 <= t_bc <= max(cyl.t_min, cyl.t_max) + 5.0) else "largest_cylinder"
        sel_toml, ax_txt = _pattern_val_to_toml(seed_sel), f"[{_num(cand_ax[0])}, {_num(cand_ax[1])}, {_num(cand_ax[2])}]"
        return (f'origin = {{ on_axis_at = {{ feature = "{o_feat}", part = {sel_toml} }} }}  # TODO: 核对关节原点',
                f'axis = {{ feature = "largest_cylinder", part = {sel_toml}, direction = {_toml_str(card_name)} }}  # TODO: 核对转向与零点（CAD 轴线 {ax_txt}）')
    return None

def _mass_hint_lines(structure: Structure, finder: Finder, all_nonroot_ids: set[int], alive_ids: set[int], skip_insts: set[int]) -> tuple[list[str], list[str]]:
    hints = [h for h in step_materials.infer_part_materials(structure) if h.instance in alive_ids and h.instance not in skip_insts]
    if not hints:
        return [], []
    by_fam_targets: dict[str, set[Target]] = {}
    for h in hints:
        by_fam_targets.setdefault(h.family, set()).add(Target(h.instance, h.body))
    claimed: set[Target] = set()
    entries: list[tuple[step_materials.MaterialHint, str]] = []
    notes: list[str] = []
    for h in hints:
        want = Target(h.instance, h.body)
        if want in claimed:
            continue
        val, pat, _ = _choose_inst_pattern(structure, finder, h.instance, all_nonroot_ids)
        if h.body is not None:
            if not h.body_name or "*" in h.body_name or "?" in h.body_name:
                notes.append(f"# TODO: 零件 {_occ_label(h.path)} 推断为 {h.label}（{h.density_g_cm3:g} g/cm³），多实体名含通配符，请手动补充 [[mass]]")
                continue
            dval = _as_pattern_dict(val)
            dval["body"] = h.body_name
            if (bpat := parse_pattern(dval, "", Diagnostics())) is None:
                continue
            val, pat = dval, bpat
        hits = [t for t in finder.prune(finder.matches(pat)) if t.instance in alive_ids]
        if hits == [want] or (want in hits and not (set(hits) & claimed) and set(hits) <= by_fam_targets.get(h.family, set())):
            claimed.update(hits)
            entries.append((h, _pattern_val_to_toml(val)))
        else:
            notes.append(f"# TODO: 零件 {_occ_label(h.path)} 推断为 {h.label}（{h.density_g_cm3:g} g/cm³），请手动补充 [[mass]]")
    return step_materials.render_mass_toml_lines(entries), notes

def _draft_valid(draft_txt: str, structure: Structure, library: dict[str, SensorEntry],
                 motors: dict[str, motor_lib.MotorEntry], need_nonempty_base: bool) -> bool:
    with tempfile.TemporaryDirectory() as td:
        (p := Path(td) / STEP_DRAFT_TOML).write_text(draft_txt, encoding="utf-8")
        if (cfg := config.load_config(p, d := Diagnostics())) is None or d.has_errors:
            return False
        res = resolve.resolve_plan(cfg, structure, library, (), d, motors=motors)
        return res is not None and not d.has_errors and not (need_nonempty_base and res.plan.claims.per_link.get("base_link", 0) < 1)

def _infer_stage_parents(
    structure: Structure, stage_gids: Sequence[int], stage_entries: dict[int, mech_ledger.MechanismEntry],
    stage_seed_ids: dict[int, list[int]], stage_pt: dict[int, Vec], stage_explicit_pg: dict[int, int | None],
    owner_gid_by_inst: dict[int, int], base_center: Vec, base_gid: int, smart: bool,
) -> list[tuple[int, int, mech_ledger.MechanismEntry]]:
    stage_r = {cg: vec.length(vec.sub(stage_pt[cg], base_center)) for cg in stage_gids}
    stage_sub = {cg: _common_nonroot_sub(structure, stage_seed_ids[cg]) for cg in stage_gids}
    stage_wheel = {cg: stage_entries[cg].suggest == "continuous" and any(motor_match.is_drive_wheel(structure.comp_name(i)) for i in stage_seed_ids[cg]) for cg in stage_gids}
    sym_peers: dict[int, set[int]] = {cg: set() for cg in stage_gids}
    for idx_a, ca in enumerate(stage_gids):
        va, ra, sa = vec.sub(stage_pt[ca], base_center), stage_r[ca], stage_sub[ca]
        for cb in stage_gids[idx_a + 1:]:
            vb, rb, sb = vec.sub(stage_pt[cb], base_center), stage_r[cb], stage_sub[cb]
            same_nonbase = sa != 0 and sa == sb and not _is_base_anchor_part(structure.comp_name(sa))
            if (not same_nonbase and min(ra, rb) > 10.0 and abs(ra - rb) <= max(15.0, 0.20 * max(ra, rb))
                    and abs(va[2] - vb[2]) <= max(20.0, 0.30 * max(ra, rb)) and vec.dot(va, vb) < 0.88 * ra * rb):
                sym_peers[ca], sym_peers[cb] = sym_peers[ca] | {cb}, sym_peers[cb] | {ca}
    out: list[tuple[int, int, mech_ledger.MechanismEntry]] = []
    for k_idx, cg in enumerate(stage_gids):
        if not smart or stage_explicit_pg[cg] is not None:
            anc_all = [owner_gid_by_inst[a] for a in structure.ancestors(stage_seed_ids[cg][0]) if a in owner_gid_by_inst]
            pg = stage_explicit_pg[cg] if stage_explicit_pg[cg] is not None else (anc_all[0] if anc_all else base_gid)
        else:
            pk, rk, sk = stage_pt[cg], stage_r[cg], stage_sub[cg]
            vk, sk_base, cands_pg = vec.sub(pk, base_center), (sk == 0 or _is_base_anchor_part(structure.comp_name(sk))), []
            for mg in stage_gids[:k_idx]:
                pm, rm, sm = stage_pt[mg], stage_r[mg], stage_sub[mg]
                vm, d_km = vec.sub(pm, base_center), vec.length(vec.sub(pk, pm))
                same_sub = (not sk_base) and sm == sk
                nest_sub = (not sk_base) and sm != 0 and not _is_base_anchor_part(structure.comp_name(sm)) and sm in structure.ancestors(sk)
                if stage_wheel[cg] and not (same_sub or nest_sub):
                    continue
                if sym_peers[cg] and not (same_sub or nest_sub):
                    if not (rm > 30.0 and rk > rm + max(12.0, 0.15 * rm) and d_km < rk * 0.85 and vec.dot(vk, vm) >= 0.85 * rk * rm):
                        continue
                else:
                    outward_ok = (rk > rm + max(8.0, 0.10 * rm) and d_km < rk * 0.95
                                  and (rm < 30.0 or (d_km > 1e-6 and vec.dot(vec.sub(pk, pm), vm) > -0.15 * d_km * rm and vec.dot(vk, vm) > 0.20 * rk * rm)))
                    if not (outward_ok or ((same_sub or nest_sub) and (rk <= 1e-6 or d_km < rk * 0.90))):
                        continue
                cands_pg.append((0 if same_sub else (1 if nest_sub else 2), d_km, mg))
            pg = min(cands_pg)[2] if cands_pg else base_gid
        out.append((pg, cg, stage_entries[cg]))
    return out

def _render_step_draft(
    structure: Structure, finder: Finder, all_nonroot_ids: set[int], alive_ids: set[int], has_geom: set[int],
    path_to_id: dict[tuple[str, ...], int], non_sensor_leaves: set[tuple[int, int]],
    library: dict[str, SensorEntry], motors: dict[str, motor_lib.MotorEntry],
    joint_found: Sequence[dict], ledger: Sequence[mech_ledger.MechanismEntry],
    sensor_items: Sequence[tuple[int, str | None, str, str | dict, str | None]],
    sensor_covered: set[int], sensor_todo_notes: Sequence[str], *, smart: bool,
) -> str:
    vis_body_ids = [i for i in sorted(alive_ids) if i not in sensor_covered and any(b.visible for b in structure.component_of(i).bodies)]
    bearing_insts = {c["instance"] for c in joint_found if c.get("kind") == "bearing"}
    serial_entries = [e for e in ledger if e.category == "serial_active"]
    rids_by_idx = {idx: [path_to_id[p] for p in e.parts if p in path_to_id and path_to_id[p] in has_geom and path_to_id[p] not in sensor_covered]
                   for idx, e in enumerate(serial_entries)}
    active_cand_tree, detached_base_ids = set(), []
    for rids in rids_by_idx.values():
        blike = [i for i in rids if _is_base_anchor_part(structure.comp_name(i))] if len(rids) >= 2 else []
        keep_base = set(blike) if (blike and len(blike) < len(rids)) else set()
        detached_base_ids.extend(i for i in keep_base if i not in detached_base_ids)
        for i in (x for x in rids if x not in keep_base):
            active_cand_tree.update(structure.descendants(i, include_self=True))

    unclaimed_struct = [i for i in vis_body_ids if i not in active_cand_tree]
    pinned_base_ids = list(dict.fromkeys([
        *detached_base_ids,
        *(i for i in unclaimed_struct if structure.instances[i].parent in (0, None)
          or _is_base_anchor_part(structure.comp_name(i)) or _is_base_anchor_part(structure.comp_name(structure.instances[i].parent or 0)))]))
    if not pinned_base_ids and unclaimed_struct:
        i_min = min(unclaimed_struct, key=lambda i: (_position(structure, i)[2], vec.length(_position(structure, i)), structure.depth(i), i))
        p_min = structure.instances[i_min].parent
        pinned_base_ids = [j for j in unclaimed_struct if structure.instances[j].parent == p_min] if p_min not in (0, None) else [i_min]
    core_base = [i for i in pinned_base_ids if _is_base_anchor_part(structure.comp_name(i))
                 or (structure.instances[i].parent not in (0, None) and _is_base_anchor_part(structure.comp_name(structure.instances[i].parent)))] or pinned_base_ids
    base_center = _mean_pos(structure, core_base or vis_body_ids[:1], weighted=True)

    ordered_serial = list(enumerate(serial_entries))
    if smart and len(ordered_serial) > 1:
        def _entry_key(item: tuple[int, mech_ledger.MechanismEntry]) -> tuple[float, float, int, int]:
            idx, e = item
            mov = [i for i in rids_by_idx[idx] if not _is_base_anchor_part(structure.comp_name(i))] or rids_by_idx[idx]
            pt = e.on_axis_at if e.on_axis_at is not None else (_mean_pos(structure, mov) if mov else base_center)
            r_anc = vec.length(vec.sub(pt, base_center))
            return (round(min([r_anc, *(vec.length(vec.sub(_position(structure, i), base_center)) for i in mov)]), 3),
                    round(r_anc, 3), min((len(p) for p in e.parts), default=1), idx)
        ordered_serial.sort(key=_entry_key)

    base_gid, visited, group_members, owner_gid_by_inst, remaining_base_leaves = 0, [0], {0: []}, {}, set(non_sensor_leaves)
    stage_entries, stage_seed_ids, stage_raw_ids, stage_pt, stage_explicit_pg, deferred_serial = {}, {}, {}, {}, {}, []
    for orig_idx, entry in ordered_serial:
        raw_ids = rids_by_idx[orig_idx]
        if not raw_ids:
            deferred_serial.append((entry, "未找到可用的可见实体零件，请手动指定子 [[link]] 零件"))
            continue
        if len(raw_ids) >= 2:
            base_like = [i for i in raw_ids if i not in owner_gid_by_inst and _is_base_anchor_part(structure.comp_name(i))]
            if base_like and len(base_like) < len(raw_ids):
                for d in (x for bi in base_like for x in structure.descendants(bi, include_self=True)):
                    owner_gid_by_inst.setdefault(d, base_gid)
        owned_touch = [owner_gid_by_inst[i] for i in raw_ids if i in owner_gid_by_inst]
        free_cands = [i for i in raw_ids if i not in owner_gid_by_inst and not any(a in owner_gid_by_inst for a in structure.ancestors(i))
                      and not (set(structure.descendants(i, include_self=True)) & set(owner_gid_by_inst))]
        free_ids = [i for i in free_cands if not any(a in set(free_cands) for a in structure.ancestors(i))]
        cand_leaves = {(lf.instance, lf.body) for i in free_ids for lf in structure.leaves(i) if (lf.instance, lf.body) in non_sensor_leaves}
        if free_ids and non_sensor_leaves and not (remaining_base_leaves - cand_leaves):
            for d in structure.descendants(free_ids[0], include_self=True):
                owner_gid_by_inst.setdefault(d, base_gid)
            owned_touch.append(base_gid)
            free_ids = free_ids[1:] if len(free_ids) >= 2 else []
            cand_leaves = {(lf.instance, lf.body) for i in free_ids for lf in structure.leaves(i) if (lf.instance, lf.body) in non_sensor_leaves}
        if not free_ids:
            deferred_serial.append((entry, "关联零件已归属其他连杆（可能构成闭环或复合轴），请手动拆分"))
            continue
        non_base_parents = [g for g in owned_touch if g != base_gid]
        anc_gids = [owner_gid_by_inst[a] for a in structure.ancestors(free_ids[0]) if a in owner_gid_by_inst and owner_gid_by_inst[a] != base_gid]
        cg = len(visited)
        visited.append(cg)
        group_members[cg] = list(free_ids)
        owner_gid_by_inst.update({d: cg for i in free_ids for d in structure.descendants(i, include_self=True)})
        remaining_base_leaves -= cand_leaves
        stage_entries[cg], stage_seed_ids[cg], stage_raw_ids[cg] = entry, list(free_ids), raw_ids
        stage_pt[cg] = entry.on_axis_at if entry.on_axis_at is not None else _mean_pos(structure, free_ids)
        stage_explicit_pg[cg] = max(non_base_parents) if non_base_parents else (anc_gids[0] if anc_gids else None)

    stage_gids = visited[1:]
    child_entries = _infer_stage_parents(
        structure, stage_gids, stage_entries, stage_seed_ids, stage_pt, stage_explicit_pg, owner_gid_by_inst, base_center, base_gid, smart)
    if smart and stage_gids:
        stages_under_sub: dict[int, list[int]] = {}
        for cg, anc in ((c, a) for c in stage_gids for sid in stage_seed_ids[c] for a in structure.ancestors(sid)):
            if anc != 0 and not _is_base_anchor_part(structure.comp_name(anc)) and cg not in stages_under_sub.get(anc, ()):
                stages_under_sub.setdefault(anc, []).append(cg)
        pinned_set = set(pinned_base_ids)
        for i in vis_body_ids:
            if i in owner_gid_by_inst or i in pinned_set or _is_base_anchor_part(structure.comp_name(i)) or any(a in owner_gid_by_inst for a in structure.ancestors(i)):
                continue
            if (desc := set(structure.descendants(i, include_self=True))) & (set(owner_gid_by_inst) | sensor_covered | pinned_set):
                continue
            anc_chain = list(structure.ancestors(i))
            stop = next((idx for idx, a in enumerate(anc_chain) if a == 0 or _is_base_anchor_part(structure.comp_name(a))), len(anc_chain))
            cands_cg = next((stages_under_sub[a] for a in anc_chain[:stop] if a in stages_under_sub), None)
            i_leaves = {(lf.instance, lf.body) for lf in structure.leaves(i) if (lf.instance, lf.body) in non_sensor_leaves}
            if cands_cg and len(remaining_base_leaves - i_leaves) >= 1:
                best_cg = min(cands_cg, key=lambda cg: (vec.length(vec.sub(_position(structure, i), stage_pt[cg])), cg))
                group_members[best_cg].append(i)
                owner_gid_by_inst.update({d: best_cg for d in desc})
                remaining_base_leaves -= i_leaves

    used_links, used_joints, link_names, joint_names = {"world", "base_footprint", "base_link"}, {"base_footprint_joint", *config.PLANAR_JOINTS}, {base_gid: "base_link"}, {}
    for _pg, cg, _entry in child_entries:
        cname, inst_no = split_instance(structure.instances[group_members[cg][0]].name)
        slug = _slug(cname, "link", "")
        slug = slug[:-5] if (slug.endswith("_link") and len(slug) > 5) else slug
        slug = f"{slug}_{inst_no}" if (slug and inst_no is not None and inst_no > 1 and not slug.endswith(f"_{inst_no}")) else slug
        link_names[cg], joint_names[cg] = _unique_frame_pair(slug or "link", (), used_links, used_joints, numbered=not slug)

    explicit_insts, chosen, upgraded_body_insts, _ = _disambiguate_link_patterns(structure, finder, alive_ids, group_members, visited, visited, base_gid)
    claimed_by_children = set(sensor_covered) | {d for cg in visited[1:] for i in explicit_insts[cg]
                                                 for d in ([i] if i in upgraded_body_insts else structure.descendants(i, include_self=True))}
    any_visible_body = any(b.visible for inst in structure.instances if inst.effective_visible for b in structure.component_of(inst.id).bodies)
    lines = ["# 由 STEP 装配体自动生成的初始配置骨架（含 # TODO，不会自动作为正式配置生效）。",
             "# 请核对朝向、link 分组、关节轴/限位与电机后，复制或改名为 <机器人名>.toml 再运行 check / build。",
             "", "[robot]", f"name = {_toml_str(_robot_name_from_doc(structure.document.name))}", 'output = "."',
             'front = "+X"  # TODO: 核对前方', 'up = "+Z"     # TODO: 核对上方']
    if child_entries and _robot_supports_key("allow_placeholder_effort"):
        lines.append("allow_placeholder_effort = true")
    lines.extend(["", "[base]", 'link = "base_link"', 'footprint = false  # TODO: 轮式移动底盘改 true 并设 ground = "lowest_point"', 'ground = "none"', ""])
    top_items = [_occ_label(structure.instances[c].path) for c in structure.children(0) if c in has_geom and (structure.children(c) or c not in claimed_by_children)]
    if top_items:
        lines.append(f'# TODO: 顶层子装配/未拆分零件暂由 "*" 兜底归入 base_link，请按刚体运动关系拆分 [[link]]：'
                     f'{"、".join(top_items[:8])}{f" 等 {len(top_items)} 处" if len(top_items) > 8 else ""}')
    lines.extend(["[[link]]", 'name = "base_link"', 'parts = ["*"]' if any_visible_body else "# TODO: 该装配体暂无可见实体零件"])

    for _pg, cg, entry in child_entries:
        members_desc = "、".join(_occ_label(structure.instances[i].path) for i in group_members[cg])
        pats = [_pattern_val_to_toml(chosen[i][0]) for i in explicit_insts[cg]]
        coax_note = (f"（同轴零件提示：{'、'.join(entry.coaxial_parts[:4])}{f' 等 {len(entry.coaxial_parts)} 个' if len(entry.coaxial_parts) > 4 else ''}"
                     " — TODO: 核对随动零件并补入 parts）") if entry.coaxial_parts else ""
        lines.extend(["", f"# 机构候选：{members_desc}{coax_note}", "[[link]]", f"name = {_toml_str(link_names[cg])}",
                      "parts = [" + ", ".join(pats) + "]" if pats else "# TODO: 请填写该子连杆包含的零件"])

    for pg, cg, entry in child_entries:
        jtype = entry.suggest if entry.suggest in ("revolute", "continuous", "prismatic") else "revolute"
        pt, origin_todo = (entry.on_axis_at, "  # TODO: 核对关节原点") if entry.on_axis_at is not None else (
            _position(structure, group_members[cg][0]), "  # TODO: 暂取子零件中心，请核对真实关节原点")
        ax, axis_todo = (vec.norm(entry.axis), "  # TODO: 核对关节轴线与正方向") if (entry.axis is not None and vec.length(entry.axis) >= 1e-6) else (
            (0.0, 0.0, 1.0), "  # TODO: 未读出圆柱轴线，暂填 +Z，请核对")
        feat_pair = _feature_joint_anchor(structure, finder, all_nonroot_ids, bearing_insts, [*stage_seed_ids[cg], *stage_raw_ids[cg]], entry) if smart else None
        limit_line = ("limit = { lower_deg = -180, upper_deg = 180 }  # TODO: 暂定限位（由 CAD 推断）" if jtype == "revolute"
                      else ("limit = { lower_mm = -50, upper_mm = 50 }  # TODO: 暂定滑动行程（由 CAD 推断）" if jtype == "prismatic" else None))
        lines.extend(_joint_block_lines(f"# 机构台账：{entry.label}（建议 {jtype}）", joint_names[cg], jtype,
                                        link_names[pg], link_names[cg], pt, origin_todo, ax, axis_todo, limit_line, feat_pair))
        if jtype in ("revolute", "continuous") and entry.matched_motor and entry.matched_motor in motors:
            lines.append(f"motor = {_toml_str(entry.matched_motor)}")
        elif entry.motor_warning:
            lines.append(f"# TODO: 电机{f'（{entry.motor_part}）' if entry.motor_part else ''} — {entry.motor_warning}")
        elif entry.motor_part:
            lines.append(f"# TODO: 电机 {entry.motor_part} 未命中内置电机库，请对照规格书填写 limit 或本地 motors/ 条目")

    has_sensor_col = _sensor_supports_collision()
    for s_inst, builtin_type, stem, pat_val, todo_note in sensor_items:
        sname, _ = _unique_frame_pair(stem, [ef.name for ef in library[builtin_type].extra_frames] if builtin_type else [], used_links, used_joints)
        anc_gids = [owner_gid_by_inst[a] for a in structure.ancestors(s_inst) if a in owner_gid_by_inst]
        lines.extend(["", f"# 传感器零件：{_occ_label(structure.instances[s_inst].path)}", *([f"# TODO: {todo_note}"] if todo_note else []),
                      "[[sensor]]", f"name = {_toml_str(sname)}", f"parent = {_toml_str(link_names[anc_gids[0]] if anc_gids else 'base_link')}"])
        lines.extend([f"type = {_toml_str(builtin_type)}", f"part = {_pattern_val_to_toml(pat_val)}"] if builtin_type is not None else
                     [f"part = {_pattern_val_to_toml(pat_val)}", 'origin = { feature = "bbox_center" }  # TODO: 核对传感器测量原点',
                      'axes = { z = "front", x = "right" }   # TODO: 核对传感器坐标轴朝向'])
        lines.append("collision = false  # 如需传感器参与碰撞可改 true" if has_sensor_col
                     else "# collision = false  # 如无需传感器碰撞，可在正式配置写 collision = false")

    verified_sensor_insts = {d for s_inst, btype, *_ in sensor_items if btype is not None and library[btype].mass_g is not None
                             for d in structure.descendants(s_inst, include_self=True)}
    mass_lines, mass_todo_notes = _mass_hint_lines(structure, finder, all_nonroot_ids, alive_ids, verified_sensor_insts)
    lines.extend(mass_lines)

    closed_entries, optional_entries = [e for e in ledger if e.category == "closed_loop"], [e for e in ledger if e.category == "optional_unmotorized"]
    all_todo_notes = [*sensor_todo_notes, *mass_todo_notes]
    if deferred_serial or closed_entries or optional_entries or all_todo_notes:
        lines.extend(["", "# ── 以下疑似闭环、从动/待确认自由度或未展开项供人工核对 ──",
                      *(_format_mech_todo("未自动展开的活动机构", e, r) for e, r in deferred_serial),
                      *(_format_mech_todo("疑似闭环/四连杆机构", e, "URDF 需拆为单轴树或 mimic，MuJoCo 闭环可补 [[mujoco.connect]]") for e in closed_entries),
                      *(_format_mech_todo("可选/待确认自由度", e, "如需独立转动，请新建 [[link]] 与 [[joint]]") for e in optional_entries),
                      *all_todo_notes])
    return "\n".join(lines) + "\n"

def step_draft_toml(structure: Structure, tool_dir: Path, work_dir: Path | None = None) -> str:
    """为导入的 STEP 装配体生成带 # TODO 占位的初始配置骨架（step_draft.toml）。"""
    tool_path, work_path = Path(tool_dir), (Path(work_dir) if work_dir is not None else None)
    local_sensors = (work_path / "sensors") if (work_path is not None and (work_path / "sensors").is_dir()) else None
    library = sensor_lib.load_library(tool_path / "sensors", local_sensors, Diagnostics())
    motors = motor_lib.load_motors(tool_path / "motors", (work_path / "motors") if work_path is not None else None, Diagnostics())
    joint_found = joint_candidates(structure, load_clues(tool_path))
    ledger = mech_ledger.build_mechanism_ledger(structure, joint_found, coaxial_units(structure, joint_found), motors)
    sensor_found, finder = sensor_candidates(structure, library), Finder(structure, Diagnostics())
    all_nonroot_ids = {inst.id for inst in structure.instances[1:]}
    alive_ids = {inst.id for inst in structure.instances[1:] if inst.effective_visible}
    has_geom = {i for i in alive_ids if structure.local_bbox(Target(i, None)) is not None}
    path_to_id = {inst.path: inst.id for inst in structure.instances if inst.id != 0 and inst.effective_visible}
    mech_seed_ids = {path_to_id[p] for e in ledger for p in e.parts if p in path_to_id}
    sensor_items, sensor_covered, sensor_todo_notes = [], set(), []

    def _try_add_sensor(inst_id: int, builtin_key: str | None, stem: str) -> None:
        if inst_id not in has_geom or inst_id in sensor_covered or any(a in sensor_covered for a in structure.ancestors(inst_id)):
            return
        if set(structure.descendants(inst_id, include_self=True)) & sensor_covered:
            return
        val, pat, _ = _choose_inst_pattern(structure, finder, inst_id, all_nonroot_ids)
        if len(finder.prune(finder.matches(pat))) != 1:
            sensor_todo_notes.append(f"# TODO: 传感器零件 {_occ_label(structure.instances[inst_id].path)} 无法唯一消歧，请手动配置 [[sensor]]")
            return
        usable = builtin_key is not None and _builtin_sensor_usable(library[builtin_key], structure, Target(inst_id, None), finder)
        note = None if (builtin_key is None or usable) else f"名字命中内置传感器 {builtin_key}，但外壳尺寸/朝向/子特征未通过库核对，暂按自定义 origin / axes 生成"
        sensor_items.append((inst_id, builtin_key if usable else None, stem, val, note))
        sensor_covered.update(structure.descendants(inst_id, include_self=True))

    for c in sensor_found:
        _try_add_sensor(c["instance"], c["type"], c["type"])
    for inst_id in sorted((i for i in has_geom if i not in mech_seed_ids), key=lambda i: (structure.depth(i), structure.instances[i].path)):
        if (stem := _generic_sensor_stem(structure.comp_name(inst_id))) is not None:
            _try_add_sensor(inst_id, None, stem)

    non_sensor_leaves = {(inst.id, b.index) for inst in structure.instances if inst.effective_visible and inst.id not in sensor_covered
                         for b in structure.component_of(inst.id).bodies if b.visible}
    common_args = (structure, finder, all_nonroot_ids, alive_ids, has_geom, path_to_id, non_sensor_leaves,
                   library, motors, joint_found, ledger, sensor_items, sensor_covered, sensor_todo_notes)
    smart_txt = _render_step_draft(*common_args, smart=True)
    return smart_txt if _draft_valid(smart_txt, structure, library, motors, bool(non_sensor_leaves)) else _render_step_draft(*common_args, smart=False)

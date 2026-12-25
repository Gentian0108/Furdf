"""给 AI 填配置用的材料：结构清单文本、候选关节轴、候选传感器、提示词包、格式说明。纯标准库。"""
from __future__ import annotations

import json
import math
import re
import tomllib
from pathlib import Path
from typing import Sequence

from . import config, motor_lib, schema, sensor_lib, vec
from .claim import Finder
from .diag import Diagnostics
from .motor_lib import MotorEntry
from .names import PartPattern, normalize, parse_pattern, split_instance, wildcard_match
from .sensor_lib import SensorEntry, check_shell, shell_size
from .structure import FusionJoint, Structure, Target
from .vec import Vec

SIDE_EPS_MM = 1.0
DRAFT_TOML = "fusion_draft.toml"
_EXCLUDED_TOML = ("calib.toml", "config_template.toml")
PROMPT_MAX_CHARS = 60000  # 默认值；永远 >= 固定部分（空零件清单时提示词包的长度）× 2
MAX_LISTED_SIDES = 8
CLUE_FORMAT = "furdf.joint_clues"
_EXPLICIT_CHARS = (":", "+", "/")
# 同轴提示的门槛：轴线夹角、偏离、沿轴间隙、零件最大边长占候选最小边长的比例、最多写几个名字
COAXIAL_ANGLE_DEG, COAXIAL_OFFSET_MM, COAXIAL_GAP_MM, COAXIAL_MIN_SIZE, COAXIAL_NAMES = 2.0, 0.5, 20.0, 0.5, 3
_UNNAMED = re.compile(r"(零部件|Component|组件|实体)\s*\d+(:\d+)?( .*)?")     # Fusion 默认给的名字


def _n(v: float) -> str:
    return f"{round(v, 1) + 0.0:.1f}"


def _size_text(size: Vec | None) -> str:
    return "[无实体]" if size is None else "[" + " × ".join(_n(v) for v in size) + "]"


def _xyz_text(p: Vec) -> str:
    return "(" + ", ".join(_n(v) for v in p) + ")"


def side_labels(offset: Vec, front: Vec | None, up: Vec | None) -> str:
    """方位文字：前后、左右、上下依次看，绝对值 < SIDE_EPS_MM 的不写；没有 front/up 时写设计轴 +X -Y。"""
    if front is None or up is None:
        return " ".join(f"{'+' if offset[k] > 0 else '-'}{'XYZ'[k]}" for k in range(3) if abs(offset[k]) >= SIDE_EPS_MM)
    f = vec.norm(front)
    u = vec.norm(up)
    left = vec.cross(u, f)
    out = []
    for axis, pos, neg in ((f, "前", "后"), (left, "左", "右"), (u, "上", "下")):
        d = vec.dot(offset, axis)
        if abs(d) >= SIDE_EPS_MM:
            out.append(pos if d > 0 else neg)
    return "".join(out)


def _position(structure: Structure, inst: int) -> Vec:
    c = structure.bbox_center(Target(inst, None))
    if c is not None:
        return c
    m = structure.instances[inst].transform
    return (m[3], m[7], m[11])


def _dfs(structure: Structure, inst: int = 0) -> list[int]:
    out = [inst]
    for c in structure.children(inst):
        out.extend(_dfs(structure, c))
    return out


def _where_labels(structure: Structure, front: Vec | None, up: Vec | None) -> dict[int, str]:
    """每个实例的「@(x, y, z) 方位」。只被引用一次的零件没有同伴可比，只写位置，不写方位。"""
    groups: dict[str, list[int]] = {}
    for i in range(1, len(structure.instances)):
        groups.setdefault(structure.instances[i].component, []).append(i)
    where: dict[int, str] = {}
    for members in groups.values():
        if len(members) < 2:
            where[members[0]] = f"@{_xyz_text(_position(structure, members[0]))}"
            continue
        pos = {i: _position(structure, i) for i in members}
        mean = tuple(sum(p[k] for p in pos.values()) / len(pos) for k in range(3))
        for i, p in pos.items():
            label = side_labels(vec.sub(p, mean), front, up)
            where[i] = f"@{_xyz_text(p)} {label}".rstrip()
    return where


def _flags(structure: Structure, i: int) -> str:
    inst = structure.instances[i]
    flags = ""
    if not inst.effective_visible:
        flags += "〔隐藏〕"
    if inst.mirrored:
        flags += "〔镜像〕"
    if any(ch in structure.comp_name(i) for ch in _EXPLICIT_CHARS):
        flags += "〔显式写法〕"
    return flags


def _body_lines(structure: Structure, i: int, pad: str) -> list[str]:
    bodies = structure.component_of(i).bodies
    if len(bodies) <= 1:
        return []
    return [f"{pad}  · {b.name}  {_size_text(structure.size(Target(i, b.index)))}" for b in bodies]


def tree_lines(structure: Structure, front: Vec | None, up: Vec | None, level: int = 0, keep: frozenset[int] = frozenset()) -> list[str]:
    """零件树的行。level：0 全部；1 同父同零件并成一行；2 再去掉实体行；3 再把深度 ≥ 2 的子树折进父行；4 深度 ≥ 1 的也折。

    深度从顶层实例算 0。3、4 两级里 keep（候选实例 id）所在的分支一直保留到候选零件那一层。
    """
    if level not in (0, 1, 2, 3, 4):
        raise ValueError(f"折叠级别要在 0 到 4 之间，收到 {level}")
    where = _where_labels(structure, front, up)
    lines = [structure.comp_name(0)]
    if level == 0:
        for i in _dfs(structure)[1:]:
            inst = structure.instances[i]
            parts = [f"{inst.name}  {_size_text(structure.size(Target(i, None)))}"]
            if i in where:
                parts.append(where[i])
            flags = _flags(structure, i)
            if flags:
                parts.append(flags)
            pad = "  " * structure.depth(i)
            lines.append(pad + "  ".join(parts))
            lines += _body_lines(structure, i, pad)
        return lines
    branch: set[int] = set()
    for k in keep:
        branch.add(k)
        branch.update(structure.ancestors(k))
    fold_from = {1: None, 2: None, 3: 2, 4: 1}[level]  # 深度（顶层 = 0）≥ 这个值的实例折进父行；None 不折

    def _group(ids: list[int]) -> list[list[int]]:
        """同一父级下，同一零件（且显隐、镜像相同）的多次引用并成一组，保持首次出现的顺序。"""
        out: dict[tuple, list[int]] = {}
        for c in ids:
            inst = structure.instances[c]
            out.setdefault((inst.component, inst.effective_visible, inst.mirrored), []).append(c)
        return list(out.values())

    def side_word(i: int) -> str:
        w = where.get(i, "")
        return w.split(")", 1)[1].strip() if ")" in w else ""

    def emit(members: list[int]) -> None:
        first = members[0]
        pad = "  " * structure.depth(first)
        if len(members) == 1:
            inst = structure.instances[first]
            parts = [f"{inst.name}  {_size_text(structure.size(Target(first, None)))}"]
            if first in where:
                parts.append(where[first])
        else:
            parts = [f"{structure.comp_name(first)} ×{len(members)}  {_size_text(structure.size(Target(first, None)))}"]
            labels = [side_word(m) for m in members]
            labels = [x for x in labels if x]
            if labels:
                sep = " " if front is not None and up is not None else "，"
                parts.append("方位：" + sep.join(labels[:MAX_LISTED_SIDES]) + ("等" if len(labels) > MAX_LISTED_SIDES else ""))
        flags = _flags(structure, first)
        if flags:
            parts.append(flags)
        kids = [c for m in members for c in structure.children(m)]
        shown: list[list[int]] = []
        folded: list[int] = []
        for g in _group(kids):
            depth0 = structure.depth(g[0]) - 1
            if fold_from is None or depth0 < fold_from:
                shown.append(g)
                continue
            on_branch = [c for c in g if c in branch]
            if on_branch:
                shown.extend([[c] for c in on_branch])
            for c in g:
                if c not in branch:
                    folded.extend(structure.descendants(c))
        if folded:
            kinds = {structure.instances[c].component for c in folded}
            parts.append(f"（内含 {len(folded)} 个零件、{len(kinds)} 种）")
        lines.append(pad + "  ".join(parts))
        if level < 2:
            lines.extend(_body_lines(structure, first, pad))
        for g in shown:
            emit(g)

    for g in _group(structure.children(0)):
        emit(g)
    return lines


def _bore_mm(code: str) -> float | None:
    """轴承型号里第一串数字的最后两位是内径代号：00、01、02、03 是 10、12、15、17 mm，04 起乘 5。没有这样一串数字时 None。"""
    m = re.search(r"[0-9]*([0-9]{2})", code)
    if m is None:
        return None
    n = int(m.group(1))
    return (10.0, 12.0, 15.0, 17.0)[n] if n < 4 else 5.0 * n


def _biggest_cylinder(structure: Structure, inst: int):
    return max(structure.cylinders(Target(inst, None)), key=lambda c: c.radius, default=None)


def _has_bore(structure: Structure, inst: int, code: str) -> bool:
    bore, big = _bore_mm(code), _biggest_cylinder(structure, inst)
    return bore is not None and big is not None and 2 * big.radius >= bore - 0.1


def joint_candidates(structure: Structure, clues: dict) -> list[dict]:
    compiled = []
    for clue in clues.get("clue", []):
        pats = [(re.compile(r"(?<![0-9])(?:" + p + r")(?![0-9])", re.IGNORECASE), key == "bore_patterns")
                for key in ("patterns", "bore_patterns") for p in clue.get(key, [])]
        compiled.append((clue, pats))
    out = []
    for i in range(1, len(structure.instances)):
        name = structure.comp_name(i)
        low = name.lower()
        hit = None
        for clue, pats in compiled:
            word = next((w for w in clue.get("words", []) if w.lower() in low), None)
            if word is None:
                for p, has_bore in pats:
                    # 只有数字的型号容易撞上标准号、铝牌号、电容型号（ISO 7045 螺丝、6061 铝板）：真轴承上一定有不小于内径的圆柱面
                    word = next((m.group(0) for m in p.finditer(name) if not has_bore or _has_bore(structure, i, m.group(0))), None)
                    if word is not None:
                        break
            if word is not None:
                hit = (clue, word)
                break
        if hit is None:
            continue
        big = _biggest_cylinder(structure, i)
        out.append({"instance": i, "path": structure.instances[i].path, "kind": hit[0]["kind"], "word": hit[1], "suggest": hit[0]["suggest"],
                    "radius_mm": None if big is None else big.radius, "axis": None if big is None else big.axis,
                    "point": None if big is None else big.origin})
    out.sort(key=lambda c: (structure.depth(c["instance"]), c["path"]))
    return out


def _midpoint(c) -> Vec:
    return vec.add(c.origin, vec.mul(c.axis, (c.t_min + c.t_max) / 2))


def coaxial_units(structure: Structure, candidates: Sequence[dict]) -> dict[int, list[str]]:
    """候选的 instance → 和它同轴的零件名。只说明可能一起转；没有同轴零件（或候选没有圆柱面）的不在结果里。

    同轴件归到「不含候选的最大一级装配」；同名的只写一次，没起名的逐个保留。按圆柱面积之和从大到小，不截断。
    """
    round_ones = [c["instance"] for c in candidates if c["radius_mm"] is not None]
    if not round_ones:
        return {}
    # 每个实例的圆柱面只换算一次世界坐标：（实例, 轴上中点, 方向, 半长, 面积）
    faces = []
    for i in range(1, len(structure.instances)):
        bodies = structure.component_of(i).bodies
        m = structure.instances[i].transform
        for k in (k for b in bodies for k in b.cylinders):
            faces.append((i, vec.mat4_apply(m, _midpoint(k)), vec.norm(vec.mat4_rotate(m, k.axis)), abs(k.t_max - k.t_min) / 2, k.area))
    min_cos = math.cos(math.radians(COAXIAL_ANGLE_DEG))
    sizes: dict[int, float] = {}
    out = {}
    for inst in round_ones:
        big = _biggest_cylinder(structure, inst)
        axis, mid, half = vec.norm(big.axis), _midpoint(big), abs(big.t_max - big.t_min) / 2
        above = {inst, *structure.ancestors(inst)}
        skip = above | set(structure.descendants(inst))
        areas: dict[int, float] = {}
        for j, other_mid, other_axis, other_half, area in faces:
            if j in skip or abs(vec.dot(axis, other_axis)) < min_cos:
                continue
            d = vec.sub(other_mid, mid)
            along = vec.dot(d, axis)
            if vec.length(vec.sub(d, vec.mul(axis, along))) > COAXIAL_OFFSET_MM or abs(along) - half - other_half > COAXIAL_GAP_MM:
                continue
            while structure.instances[j].parent not in above:
                j = structure.instances[j].parent
            areas[j] = areas.get(j, 0.0) + area
        smallest = COAXIAL_MIN_SIZE * min(structure.size(Target(inst, None)))
        merged: dict[object, list] = {}             # 名字（没起名的用实例编号）→ [面积和, 最小实例编号, 名字]
        for u in sorted(areas):
            if u not in sizes:
                sizes[u] = max(structure.size(Target(u, None)))
            if sizes[u] < smallest:
                continue
            name = structure.comp_name(u)
            entry = merged.setdefault(u if _UNNAMED.fullmatch(name) else name, [0.0, u, name])
            entry[0] += areas[u]
        if merged:
            out[inst] = [name for _, _, name in sorted(merged.values(), key=lambda e: (-e[0], e[1]))]
    return out


def sensor_candidates(structure: Structure, library: dict[str, SensorEntry]) -> list[dict]:
    out = []
    for i in range(1, len(structure.instances)):
        name = structure.comp_name(i)
        target = Target(i, None)
        for key in sorted(library):
            entry = library[key]
            if not any(wildcard_match(h, name) for h in entry.part_hints):
                continue
            size, problem = shell_size(entry, structure, target)   # 和 resolve 同一条 R14 外壳规则
            if problem is not None:
                size, ok = structure.size(target), False
            else:
                ok = entry.shell_size_mm is None if size is None else check_shell(entry, size, "", Diagnostics())
            out.append({"instance": i, "path": structure.instances[i].path, "type": key, "status": entry.status, "size_mm": size, "size_ok": ok,
                        "problem": problem})
    out.sort(key=lambda c: (not c["size_ok"], structure.depth(c["instance"]), c["path"]))
    return out


def _path_text(path: tuple[str, ...]) -> str:
    return " > ".join(path)


def _coaxial_text(names: list[str]) -> str:
    named = [n for n in names if not _UNNAMED.fullmatch(n)]
    if not named:
        return f"；同轴：{len(names)} 个没起名的零件"
    shown = named[:COAXIAL_NAMES]
    return "；同轴：" + "、".join(shown) + (f" 等 {len(names)} 个" if len(names) > len(shown) else "")


def _joint_lines(joints: list[dict], coaxial: dict[int, list[str]] | None = None) -> list[str]:
    lines = []
    for c in joints:
        t = f"- {_path_text(c['path'])}  线索 {c['kind']}「{c['word']}」，建议 {c['suggest']}"
        if c["radius_mm"] is None:
            t += "；没有圆柱面"
        else:
            t += f"；最大圆柱半径 {_n(c['radius_mm'])} mm，轴向 {_xyz_text(c['axis'])}，过点 {_xyz_text(c['point'])}"
        if coaxial and c["instance"] in coaxial:
            t += _coaxial_text(coaxial[c["instance"]])
        lines.append(t)
    return lines


def _sensor_lines(sensors: list[dict]) -> list[str]:
    lines = []
    for c in sensors:
        size = "无实体" if c["size_mm"] is None else " × ".join(_n(v) for v in c["size_mm"]) + " mm"
        lines.append(f"- {_path_text(c['path'])}  类型 {c['type']}（{c['status']}），{size}，{'尺寸相符' if c['size_ok'] else '尺寸对不上'}" + (f"（{c['problem']}）" if c.get("problem") else ""))
    return lines


def _num(v: float, ndigits: int = 4) -> str:
    r = round(float(v), ndigits) + 0.0
    s = f"{r:.{ndigits}f}".rstrip("0").rstrip(".")
    return "0" if s in ("", "-0") else s


def _occ_label(path: tuple[str, ...]) -> str:
    return _path_text(path) if path else "（根组件）"


def _vec_compact(v: Vec) -> str:
    return "(" + ", ".join(_num(c, 4) for c in v) + ")"


def _fusion_relation_lines(structure: Structure) -> list[str]:
    """设计里已有的 Fusion 关节与刚性组；两者都空时返回空列表（不往 structure.txt / prompt.md 加任何字符）。"""
    if not structure.fusion_joints and not structure.rigid_groups:
        return []
    lines: list[str] = []
    for j in structure.fusion_joints:
        t = f"- 关节 {j.name or '（未命名）'}（{j.kind}）：{_occ_label(j.occurrence_one)} <-> {_occ_label(j.occurrence_two)}"
        if j.origin_mm is not None:
            t += f"；原点 {_xyz_text(j.origin_mm)} mm"
        if j.axis is not None:
            t += f"；轴向 {_vec_compact(j.axis)}"
        if j.limits is not None:
            unit = "mm" if j.kind == "slider" else "°"
            t += f"；限位 [{_n(j.limits[0])}, {_n(j.limits[1])}] {unit}"
        lines.append(t)
    for g in structure.rigid_groups:
        tag = "（含子零件）" if g.include_children else "（不含子零件）"
        members = "、".join(_occ_label(p) for p in g.occurrences)
        lines.append(f"- 刚性组 {g.name or '（未命名）'}{tag}：{members}")
    return lines


def _render_structure(structure: Structure, front: Vec | None, up: Vec | None, joint_lines: list[str], sensor_lines: list[str]) -> str:
    insts = structure.instances[1:]
    comps = {i.component for i in insts}
    bodies = sum(len(structure.components[c].bodies) for c in comps)
    lines = [f"# 结构清单：{structure.document.name}",
             f"# 实例 {len(insts)} 个，不同零件 {len(comps)} 种，实体 {bodies} 个。",
             "# 尺寸是零件自身坐标里的包围盒 x × y × z，单位 mm；名字已规范化。",
             "# 同一零件被引用多次时，每个实例后面的 @(x, y, z) 是它在设计坐标里的位置（mm），后面的文字是相对同名零件平均位置的方位"
             + ("（前后、左右、上下）。" if front is not None and up is not None else "（没有指定车头和上方，写的是设计轴 +X -Y 这种）。"),
             "", "## 零件树"]
    lines += tree_lines(structure, front, up)
    fusion_lines = _fusion_relation_lines(structure)
    if fusion_lines:
        lines += ["", "## 设计里已有的关节与刚性组", *fusion_lines]
    lines += ["", "## 候选关节轴"]
    lines += joint_lines or ["（没有）"]
    lines += ["", "## 候选传感器"]
    lines += sensor_lines or ["（没有）"]
    return "\n".join(lines) + "\n"


def structure_text(structure: Structure, front: Vec | None, up: Vec | None, clues: dict, library: dict[str, SensorEntry]) -> str:
    joints = joint_candidates(structure, clues)
    joint_lines = _joint_lines(joints, coaxial_units(structure, joints))
    sensor_lines = _sensor_lines(sensor_candidates(structure, library))
    return _render_structure(structure, front, up, joint_lines, sensor_lines)


# ---------------------------------------------------------------- 线索词、格式说明、提示词包

def load_clues(tool_dir: Path) -> dict:
    """读 spec/joint_clues.toml；格式名、版本不对或正则编译不过抛 ValueError（带出错的正则）。"""
    path = Path(tool_dir) / "spec" / "joint_clues.toml"
    data = tomllib.loads(path.read_text(encoding="utf-8"))
    if data.get("format") != CLUE_FORMAT or data.get("version") != 1:
        raise ValueError(f"{path.name} 的 format / version 不对：要 {CLUE_FORMAT!r} 版本 1，收到 {data.get('format')!r} 版本 {data.get('version')!r}")
    for clue in data.get("clue", []):
        for pat in [*clue.get("patterns", []), *clue.get("bore_patterns", [])]:
            try:
                re.compile(pat)
            except re.error as e:
                raise ValueError(f"{path.name} 里的正则 {pat!r} 编译不过：{e}") from None
    return data


def _library_text(library: dict[str, SensorEntry]) -> str:
    """只列型号名（没核实的标出来）；零件匹配和外壳核对已经在「候选传感器」里做好了，这里不重复列。"""
    names = "、".join(f"`{k}`" + ("" if library[k].status == "verified" else "（没核实）") for k in sorted(library))
    return "## 传感器库\n\n" + (f"`[[sensor]]` 的 `type` 可以写（本地 `sensors/` 里的条目也算；写了 `type` 必填 `part`）：{names}" if names else "（没有条目）")


def _motor_text(motors: dict[str, MotorEntry]) -> str:
    """只列型号名（没核实的标出来）；具体数字填配置用不到，不列。"""
    names = "、".join(f"`{k}`" + ("" if motors[k].status == "verified" else "（没核实）") for k in sorted(motors))
    return "## 电机库\n\n" + (f"`[[joint]]` 的 `motor` 可以写：{names}" if names else "（没有条目）")


def format_text(tool_dir: Path, library: dict[str, SensorEntry], motors: dict[str, MotorEntry] | None = None) -> str:
    """格式说明全文的唯一生成函数：spec/guide.md + schema.render_reference() + 「## 传感器库」 + 「## 电机库」。"""
    guide = (Path(tool_dir) / "spec" / "guide.md").read_text(encoding="utf-8").strip()
    return "\n\n".join((guide, schema.render_reference().strip(), _library_text(library), _motor_text(motors or {}))) + "\n"


FOLD_NOTE = "（结构清单已折叠：级别 {level}；完整的见 structure.txt）"
TOO_BIG_NOTE = "（结构清单放不下，请把 structure.txt 分段贴给模型）"
CANDIDATE_CAP = 30


def _candidate_block(title: str, lines: list[str], cap: int | None) -> str:
    body = lines or ["（没有）"]
    if cap is not None and len(lines) > cap:
        body = lines[:cap] + [f"（还有 {len(lines) - cap} 条，见 structure.txt）"]
    return "\n".join([f"## {title}", *body])


def _render_prompt(structure: Structure, tool_dir: Path, fmt_text: str, joint_found: list[dict], sensor_found: list[dict],
                   joint_lines: list[str], sensor_lines: list[str], max_chars: int) -> str:
    rules = (Path(tool_dir) / "spec" / "prompt_rules.md").read_text(encoding="utf-8").strip()
    fixed = [rules, fmt_text.strip()]
    fusion_lines = _fusion_relation_lines(structure)
    keep_ids = {c["instance"] for c in joint_found + sensor_found}
    if fusion_lines:
        by_path = {inst.path: inst.id for inst in structure.instances if inst.id != 0}
        for j in structure.fusion_joints:
            for p in (j.occurrence_one, j.occurrence_two):
                if p in by_path:
                    keep_ids.add(by_path[p])
    keep = frozenset(keep_ids)

    def pack(cap: int | None, tree: list[str]) -> str:
        extra = [_candidate_block("设计里已有的关节与刚性组", fusion_lines, cap)] if fusion_lines else []
        blocks = fixed + extra + [_candidate_block("候选关节轴", joint_lines, cap), _candidate_block("候选传感器", sensor_lines, cap), "\n".join(["## 零件树", *tree])]
        return "\n\n".join(blocks) + "\n"

    for level in range(5):
        tree = tree_lines(structure, None, None, level, keep)
        if level:
            tree = [FOLD_NOTE.format(level=level), *tree]
        text = pack(None, tree)
        if len(text) <= max_chars:
            return text
    return pack(CANDIDATE_CAP, [TOO_BIG_NOTE])


def prompt_pack(structure: Structure, tool_dir: Path, library: dict[str, SensorEntry], max_chars: int,
                motors: dict[str, MotorEntry] | None = None) -> str:
    """提示词包：规则 + 格式说明 + 候选 + 零件树。前两块固定；零件树从级别 0 试到 4，取第一个放得下的。"""
    fmt_text = format_text(tool_dir, library, motors)
    joint_found = joint_candidates(structure, load_clues(tool_dir))
    sensor_found = sensor_candidates(structure, library)
    joint_lines = _joint_lines(joint_found, coaxial_units(structure, joint_found))
    sensor_lines = _sensor_lines(sensor_found)
    return _render_prompt(structure, tool_dir, fmt_text, joint_found, sensor_found, joint_lines, sensor_lines, max_chars)


# ---------------------------------------------------------------- Fusion 关节与刚性组 → 配置草稿

_TAIL_INST = re.compile(r":(\d+|\*|\?)$")
_DOC_EXT = re.compile(r"\.(f3d|f3z|step|stp)$", re.IGNORECASE)


def _slug(raw: str, prefix: str, fallback: str) -> str:
    s = re.sub(r"[^A-Za-z0-9]+", "_", normalize(raw)).strip("_").lower()
    if not s:
        return fallback
    if s.isdigit():
        return f"{prefix}_{s}"
    return s


def _unique_name(cand: str, used: set[str]) -> str:
    if cand.lower() not in used:
        used.add(cand.lower())
        return cand
    k = 2
    while f"{cand}_{k}".lower() in used:
        k += 1
    out = f"{cand}_{k}"
    used.add(out.lower())
    return out


def _toml_str(s: str) -> str:
    return json.dumps(s, ensure_ascii=False)


def _pattern_val_to_toml(val: str | dict) -> str:
    if isinstance(val, str):
        return _toml_str(val)
    items = []
    for k in ("name", "instance", "path", "body"):
        if k not in val:
            continue
        v = val[k]
        if isinstance(v, list):
            items.append(f"{k} = [" + ", ".join(_toml_str(s) for s in v) + "]")
        else:
            items.append(f"{k} = {_toml_str(v)}")
    return "{ " + ", ".join(items) + " }"


def _as_pattern_dict(val: str | dict) -> dict:
    if isinstance(val, dict):
        return dict(val)
    p = parse_pattern(val, "", Diagnostics())
    if p is None:
        return {"instance": val}
    if p.kind == "path":
        return {"path": list(p.segments)}
    return {p.kind: p.segments[0]}


def _chain_from_root(structure: Structure, inst_id: int) -> list[int]:
    chain = [inst_id]
    for anc in structure.ancestors(inst_id):
        if anc == 0:
            break
        chain.append(anc)
    chain.reverse()
    return chain


def _choose_inst_pattern(structure: Structure, finder: Finder, inst_id: int, alive_ids: set[int]) -> tuple[str | dict, PartPattern, list[int]]:
    """为 inst_id 挑选在 alive_ids 上命中数最少（优先恰好只中自己）、写法最简洁的零件模式。"""
    norm_name = normalize(structure.instances[inst_id].name)
    comp_name = structure.comp_name(inst_id)
    chain = _chain_from_root(structure, inst_id)
    path_segs = [
        normalize(structure.instances[aid].name)
        if _TAIL_INST.search(normalize(structure.instances[aid].name))
        else structure.comp_name(aid)
        for aid in chain
    ]
    cands: list[str | dict] = []
    if len(chain) == 1 and norm_name and "+" not in norm_name and "/" not in norm_name:
        if _TAIL_INST.search(norm_name) or norm_name == comp_name:
            cands.append(norm_name)
    elif len(chain) >= 2 and all(s and "+" not in s and "/" not in s for s in path_segs):
        cands.append("/".join(path_segs))
    if norm_name:
        cands.append({"instance": norm_name})
    if all(path_segs):
        cands.append({"path": path_segs})
    if comp_name:
        cands.append({"name": comp_name})

    scored: list[tuple[int, int, str | dict, PartPattern, list[int]]] = []
    for rank, val in enumerate(cands):
        pat = parse_pattern(val, "", Diagnostics())
        if pat is None:
            continue
        hits = [t.instance for t in finder.matches(pat) if t.instance in alive_ids]
        if inst_id in hits:
            scored.append((len(hits), rank, val, pat, hits))
    if scored:
        _, _, best_val, best_pat, best_hits = min(scored, key=lambda x: (x[0], x[1]))
        return best_val, best_pat, best_hits
    fallback_val: dict = {"instance": norm_name} if norm_name else {"name": comp_name or "*"}
    fallback_pat = parse_pattern(fallback_val, "", Diagnostics()) or PartPattern("name", ("*",), None, "*")
    return fallback_val, fallback_pat, [inst_id]


def draft_toml(structure: Structure) -> str | None:
    """由设计里已有的 Fusion 关节与刚性组生成配置草稿；没有任何可用的关节或刚性组时返回 None。"""
    if not structure.fusion_joints and not structure.rigid_groups:
        return None
    path_to_id = {inst.path: inst.id for inst in structure.instances}
    usable_joints = [j for j in structure.fusion_joints
                     if j.occurrence_one in path_to_id and j.occurrence_two in path_to_id
                     and path_to_id[j.occurrence_one] != path_to_id[j.occurrence_two]]
    usable_groups: list[list[int]] = []
    for g in structure.rigid_groups:
        raw_ids = [path_to_id[p] for p in g.occurrences if p in path_to_id]
        expanded: list[int] = []
        seen: set[int] = set()
        for m in raw_ids:
            for d in (structure.descendants(m, include_self=True) if g.include_children else [m]):
                if d not in seen:
                    seen.add(d)
                    expanded.append(d)
        if len(expanded) >= 2:
            usable_groups.append(expanded)
    if not usable_joints and not usable_groups:
        return None

    n_inst = len(structure.instances)
    uf = list(range(n_inst))

    def find(x: int) -> int:
        while uf[x] != x:
            uf[x] = uf[uf[x]]
            x = uf[x]
        return x

    def union(a: int, b: int) -> None:
        ra, rb = find(a), find(b)
        if ra != rb:
            lo, hi = (ra, rb) if ra < rb else (rb, ra)
            uf[hi] = lo

    touched: set[int] = set()
    for j in usable_joints:
        a, b = path_to_id[j.occurrence_one], path_to_id[j.occurrence_two]
        touched.add(a)
        touched.add(b)
        if j.kind == "rigid":
            union(a, b)
    for members in usable_groups:
        touched.update(members)
        for m in members[1:]:
            union(members[0], m)

    group_members: dict[int, list[int]] = {}
    for i in sorted(touched):
        group_members.setdefault(find(i), []).append(i)
    if not group_members:
        return None

    active_candidates: list[tuple[int, FusionJoint, int, int]] = []
    todo_joints: list[tuple[FusionJoint, int, int, str]] = []
    for idx, j in enumerate(usable_joints):
        if j.kind == "rigid":
            continue
        u, v = find(path_to_id[j.occurrence_one]), find(path_to_id[j.occurrence_two])
        if u == v:
            todo_joints.append((j, u, v, "两端已在同一刚性组或刚性连接内"))
        elif j.kind in ("revolute", "slider"):
            active_candidates.append((idx, j, u, v))
        else:
            todo_joints.append((j, u, v, f"URDF 不直接支持 {j.kind} 多自由度关节，请按需拆成多个单轴关节或改写"))

    adj: dict[int, list[int]] = {gid: [] for gid in group_members}
    for _, _, u, v in active_candidates:
        adj[u].append(v)
        adj[v].append(u)

    comps: list[list[int]] = []
    seen_g: set[int] = set()
    for gid in sorted(group_members):
        if gid in seen_g:
            continue
        comp = []
        q = [gid]
        seen_g.add(gid)
        while q:
            cur = q.pop(0)
            comp.append(cur)
            for nxt in adj[cur]:
                if nxt not in seen_g:
                    seen_g.add(nxt)
                    q.append(nxt)
        comps.append(sorted(comp))

    def _comp_key(c: list[int]) -> tuple[int, int, int, int, int]:
        has_active = len(c) > 1
        grounded = 0 in c and (has_active or len(group_members.get(0, ())) > 1)
        has_occ = any(any(i != 0 for i in group_members[g]) for g in c)
        return (
            0 if has_active else 1,
            0 if grounded else 1,
            -len(c),
            0 if has_occ else 1,
            c[0],
        )

    win_comp = min(comps, key=_comp_key)
    base_gid = win_comp[0]

    visited: list[int] = [base_gid]
    visited_set: set[int] = {base_gid}
    tree_edges: list[tuple[int, int, FusionJoint]] = []
    used_idxs: set[int] = set()
    queue = [base_gid]
    while queue:
        pg = queue.pop(0)
        for idx, j, u, v in active_candidates:
            if idx in used_idxs:
                continue
            if u == pg and v not in visited_set:
                visited_set.add(v)
                visited.append(v)
                used_idxs.add(idx)
                tree_edges.append((pg, v, j))
                queue.append(v)
            elif v == pg and u not in visited_set:
                visited_set.add(u)
                visited.append(u)
                used_idxs.add(idx)
                tree_edges.append((pg, u, j))
                queue.append(u)

    for idx, j, u, v in active_candidates:
        if idx in used_idxs:
            continue
        if u in visited_set and v in visited_set:
            todo_joints.append((j, u, v, "闭环或并联重复关节（URDF 只能表达树，已在此处断开；MuJoCo 闭环可改填 [[mujoco.connect]]）"))
        else:
            todo_joints.append((j, u, v, "与根刚体不连通的独立活动关节（请补充连接关节或合并刚体）"))

    used_links: set[str] = {"world", "base_footprint"}
    link_names: dict[int, str] = {}
    ordered_gids = visited + [gid for gid in sorted(group_members) if gid not in visited_set]
    seq = 0
    for gid in ordered_gids:
        non_root = [i for i in group_members[gid] if i != 0]
        if gid == base_gid:
            if not non_root:
                cand = "base_link"
            else:
                cname, _ = split_instance(structure.instances[non_root[0]].name)
                slug = _slug(cname, "base_link", "base_link")
                cand = "base_link" if slug in ("base", "base_link") else slug
        elif not non_root:
            cand = "root_link"
        else:
            seq += 1
            cname, inst_no = split_instance(structure.instances[non_root[0]].name)
            slug = _slug(cname, "link", f"link_{seq}")
            if inst_no is not None and inst_no > 1 and not slug.endswith(f"_{inst_no}"):
                slug = f"{slug}_{inst_no}"
            cand = slug
        link_names[gid] = _unique_name(cand, used_links)

    finder = Finder(structure, Diagnostics())
    alive_ids = {inst.id for inst in structure.instances[1:] if inst.effective_visible}

    explicit_insts: dict[int, list[int]] = {}
    for gid in ordered_gids:
        gset = set(group_members[gid])
        explicit_insts[gid] = [
            i for i in group_members[gid]
            if i in alive_ids
            and not (structure.instances[i].parent in gset and structure.instances[i].parent != 0)
        ]

    # 先为每个显式实例挑选最佳模式；若某零件名自带 * 或 ? 误伤到别的刚体同层零件，做消歧避免 E203
    chosen: dict[int, tuple[str | dict, PartPattern, list[int]]] = {
        i: _choose_inst_pattern(structure, finder, i, alive_ids)
        for gid in ordered_gids
        for i in explicit_insts[gid]
    }
    inst_to_tree_gid: dict[int, int] = {
        d: gid
        for gid in visited
        for i in explicit_insts[gid]
        for d in structure.descendants(i, include_self=True)
        if d in alive_ids
    }
    # 若 base_link 里的带通配符模式误伤其他树内刚体，直接从 base_link 显式规则里撤掉，交给 base_link 的 "*"（深度 -1.0）兜底
    dropped_from_base: list[int] = []
    kept_base: list[int] = []
    for i in explicit_insts[base_gid]:
        _val, _pat, hits = chosen[i]
        if any(inst_to_tree_gid.get(h, base_gid) != base_gid for h in hits):
            dropped_from_base.append(i)
        else:
            kept_base.append(i)
    explicit_insts[base_gid] = kept_base

    # 检查非 base 刚体之间是否仍有跨 link 同深度的通配符误伤；被误伤的一方升级成带 body 的规则（深度 +0.5）打破平局
    spilled_onto: dict[int, set[int]] = {}  # 被误伤的实例 h -> 误伤它的来源 gid 集合
    for gid in visited:
        for i in explicit_insts[gid]:
            _val, _pat, hits = chosen[i]
            for h in hits:
                hg = inst_to_tree_gid.get(h)
                if hg is not None and hg != gid:
                    spilled_onto.setdefault(h, set()).add(gid)

    upgraded_body_insts: set[int] = set()
    if spilled_onto:
        claimed_half_leaves: dict[tuple[int, int], int] = {}  # 已在 d+0.5 占住的 (inst, body_idx) -> gid

        def _pattern_leaves(p: PartPattern) -> list[tuple[int, int]]:
            out_l: list[tuple[int, int]] = []
            for t in finder.matches(p):
                if t.instance not in alive_ids:
                    continue
                if t.body is not None:
                    if structure.component_of(t.instance).bodies[t.body].visible:
                        out_l.append((t.instance, t.body))
                else:
                    for lf in structure.leaves(t.instance):
                        if structure.instances[lf.instance].effective_visible and structure.component_of(lf.instance).bodies[lf.body].visible:
                            out_l.append((lf.instance, lf.body))
            return out_l

        # 按命中范围从窄到宽处理（非通配符/更具体的先升到 d+0.5），保证 d+0.5 层也绝不撞车
        cands_to_upgrade = [
            (len(chosen[i][2]), idx_g, gid, i)
            for idx_g, gid in enumerate(visited)
            for i in explicit_insts[gid]
            if i in spilled_onto
        ]
        cands_to_upgrade.sort(key=lambda x: (x[0], -x[1], x[3]))
        extra_by_gid: dict[int, list[int]] = {}
        for _nhits, _idx_g, gid, i in cands_to_upgrade:
            val, _pat, _my_hits = chosen[i]
            vis_bodies = [b for b in structure.component_of(i).bodies if b.visible]
            if not vis_bodies:
                continue
            dval = _as_pattern_dict(val)
            bnames = [normalize(b.name) for b in vis_bodies]
            dval["body"] = bnames[0] if len(bnames) == 1 and "*" not in bnames[0] and "?" not in bnames[0] else "*"
            upat = parse_pattern(dval, "", Diagnostics())
            if upat is None:
                continue
            uleaves = _pattern_leaves(upat)
            if any(claimed_half_leaves.get(lf, gid) != gid for lf in uleaves):
                continue
            for lf in uleaves:
                claimed_half_leaves[lf] = gid
            chosen[i] = (dval, upat, [i])
            upgraded_body_insts.add(i)
            for d in structure.descendants(i, include_self=False):
                if d in group_members[gid] and d in alive_ids and d not in explicit_insts[gid] and d not in extra_by_gid.get(gid, ()):
                    extra_by_gid.setdefault(gid, []).append(d)
                    chosen[d] = _choose_inst_pattern(structure, finder, d, alive_ids)
        for gid, extras in extra_by_gid.items():
            explicit_insts[gid].extend(extras)

        # 兜底守护：若仍有罕见的多重通配符在 d+0.0 同深度跨 link 打平，撤掉命中更宽的那条交给 "*" 兜底，彻底杜绝 E203
        while True:
            leaf_best: dict[tuple[int, int], tuple[float, set[int], list[tuple[int, int]]]] = {}
            for gid in visited:
                for i in explicit_insts[gid]:
                    _val, pat, _hits = chosen[i]
                    for t in finder.matches(pat):
                        if t.instance not in alive_ids:
                            continue
                        score = structure.depth(t.instance) + (0.5 if t.body is not None else 0.0)
                        t_leaves = (
                            [(t.instance, t.body)]
                            if t.body is not None
                            else [
                                (lf.instance, lf.body)
                                for lf in structure.leaves(t.instance)
                                if structure.instances[lf.instance].effective_visible
                                and structure.component_of(lf.instance).bodies[lf.body].visible
                            ]
                        )
                        for lf in t_leaves:
                            if not structure.component_of(lf[0]).bodies[lf[1]].visible:
                                continue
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

    claimed_by_tree: set[int] = set()
    for gid in visited:
        for i in explicit_insts[gid]:
            if i in upgraded_body_insts:
                claimed_by_tree.add(i)
            else:
                claimed_by_tree.update(structure.descendants(i, include_self=True))

    unclaimed_leaves = [
        (inst.id, b.index)
        for inst in structure.instances
        if inst.effective_visible
        for b in structure.component_of(inst.id).bodies
        if b.visible and inst.id not in claimed_by_tree
    ]
    need_catchall = bool(unclaimed_leaves or dropped_from_base)

    doc_stem = _DOC_EXT.sub("", structure.document.name).strip()
    robot_name = _slug(doc_stem, "robot", "robot")
    if robot_name.lower() == "scene":
        robot_name = "robot"

    lines = [
        "# 由 Fusion 设计里已有的关节与刚性组自动生成的配置草稿。",
        "# 请逐项核对所有 # TODO，确认无误后可重命名为正式配置文件（如 my_robot.toml）。",
        "",
        "[robot]",
        f"name = {_toml_str(robot_name)}",
        'output = "."',
        'front = "+X"  # TODO: 确认朝向（前方）',
        'up = "+Z"     # TODO: 确认朝向（上方）',
        "",
        "[base]",
        f"link = {_toml_str(link_names[base_gid])}",
        "footprint = false",
        'ground = "none"',
    ]

    for gid in visited:
        members_desc = "、".join(_occ_label(structure.instances[i].path) for i in group_members[gid])
        pats = [_pattern_val_to_toml(chosen[i][0]) for i in explicit_insts[gid]]
        lines.append("")
        lines.append(f"# 刚体零件：{members_desc}")
        if gid == base_gid and need_catchall:
            loose = []
            seen_loose: set[int] = set()
            for inst_id, _ in unclaimed_leaves:
                top = inst_id
                while top != 0 and structure.instances[top].parent not in (0, None) and structure.instances[top].parent not in claimed_by_tree:
                    top = structure.instances[top].parent
                if top not in seen_loose:
                    seen_loose.add(top)
                    loose.append(_occ_label(structure.instances[top].path))
            if loose:
                shown = "、".join(loose[:8]) + (f" 等 {len(loose)} 处" if len(loose) > 8 else "")
                lines.append(f'# TODO: 以下零件未连入活动关节树，暂由 "*" 兜底归入 {link_names[base_gid]}：{shown}')
            pats.append('\"*\"')
        lines.append("[[link]]")
        lines.append(f"name = {_toml_str(link_names[gid])}")
        if pats:
            lines.append("parts = [" + ", ".join(pats) + "]")
        else:
            lines.append("# TODO: 该刚体暂无可见实体零件")

    used_joints: set[str] = {"base_footprint_joint"}
    for j_seq, (pg, cg, j) in enumerate(tree_edges, start=1):
        jname = _unique_name(_slug(j.name, "joint", f"joint_{j_seq}"), used_joints)
        if j.kind == "revolute":
            if j.limits is not None:
                jtype = "revolute"
                limit_line = f"limit = {{ lower_deg = {_num(j.limits[0])}, upper_deg = {_num(j.limits[1])} }}"
            else:
                jtype = "continuous"
                limit_line = None
        else:
            jtype = "prismatic"
            if j.limits is not None:
                limit_line = f"limit = {{ lower_mm = {_num(j.limits[0])}, upper_mm = {_num(j.limits[1])} }}"
            else:
                limit_line = "limit = { lower_mm = -50, upper_mm = 50 }  # TODO: Fusion 滑动关节未设限位，请填写实际行程"

        if j.origin_mm is not None:
            pt, origin_todo = j.origin_mm, ""
        else:
            rep = next((i for i in group_members[cg] if i != 0), 0)
            pt = _position(structure, rep)
            origin_todo = "  # TODO: Fusion 关节原点未读出，暂取子刚体位置，请核对"

        if j.axis is not None and vec.length(j.axis) >= 1e-6:
            ax, axis_todo = vec.norm(j.axis), ""
        else:
            ax, axis_todo = (0.0, 0.0, 1.0), "  # TODO: Fusion 关节轴向未读出，暂填 +Z，请核对"

        lines.extend([
            "",
            f"# Fusion 关节：{j.name or jname}（{j.kind}：{_occ_label(j.occurrence_one)} <-> {_occ_label(j.occurrence_two)}）",
            "[[joint]]",
            f"name = {_toml_str(jname)}",
            f"type = {_toml_str(jtype)}",
            f"parent = {_toml_str(link_names[pg])}",
            f"child = {_toml_str(link_names[cg])}",
            f'origin = {{ feature = "point", xyz_mm = [{_num(pt[0])}, {_num(pt[1])}, {_num(pt[2])}] }}{origin_todo}',
            f"axis = {{ vector = [{_num(ax[0])}, {_num(ax[1])}, {_num(ax[2])}] }}{axis_todo}",
        ])
        if limit_line is not None:
            lines.append(limit_line)

    unreachable_gids = [
        gid for gid in ordered_gids
        if gid not in visited_set
        and (any(i != 0 for i in group_members[gid]) or bool(structure.component_of(0).bodies))
    ]
    if todo_joints or unreachable_gids:
        lines.append("")
        lines.append("# ── 以下关节或刚体未能直接展开为 URDF 单轴树，请手动处理 ──")
        for gid in unreachable_gids:
            pats = [_pattern_val_to_toml(chosen[i][0]) for i in explicit_insts[gid]]
            members_desc = "、".join(_occ_label(structure.instances[i].path) for i in group_members[gid])
            lines.append(f"# TODO: 未连入主运动树的刚体 {link_names[gid]}（{members_desc}）")
            lines.append("# [[link]]")
            lines.append(f"# name = {_toml_str(link_names[gid])}")
            if pats:
                lines.append("# parts = [" + ", ".join(pats) + "]")
        for j, u, v, reason in todo_joints:
            detail = f"# TODO: 关节 {j.name or '（未命名）'}（{j.kind}，{link_names[u]} <-> {link_names[v]}）：{reason}"
            if j.origin_mm is not None:
                detail += f"；原点 [{_num(j.origin_mm[0])}, {_num(j.origin_mm[1])}, {_num(j.origin_mm[2])}] mm"
            if j.axis is not None:
                detail += f"；轴向 [{_num(j.axis[0])}, {_num(j.axis[1])}, {_num(j.axis[2])}]"
            if j.limits is not None:
                unit = "mm" if j.kind == "slider" else "deg"
                detail += f"；限位 [{_num(j.limits[0])}, {_num(j.limits[1])}] {unit}"
            lines.append(detail)

    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------- 写进工作文件夹

def _has_robot_table(path: Path) -> bool:
    try:
        data = tomllib.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return False
    return isinstance(data.get("robot"), dict)


def _only_config_axes(work_dir: Path) -> tuple[Vec | None, Vec | None]:
    """工作文件夹里恰好有一份正式配置就取它的 front / up（忽略 fusion_draft.toml）；没有正式配置时才退回唯一的 fusion_draft.toml。"""
    real_candidates = 0
    real_found = []
    draft_found = []
    try:
        paths = sorted(Path(work_dir).glob("*.toml"))
    except OSError:
        return None, None
    for p in paths:
        if p.name in _EXCLUDED_TOML or not p.is_file():
            continue
        is_draft = p.name == DRAFT_TOML
        if not is_draft and _has_robot_table(p):
            real_candidates += 1
        d = Diagnostics()
        try:
            cfg = config.load_config(p, d)
        except (OSError, ValueError):
            continue
        if cfg is not None and not d.has_errors and cfg.robot is not None and cfg.robot.front is not None and cfg.robot.up is not None:
            if is_draft:
                draft_found.append(cfg)
            else:
                real_found.append(cfg)
    if real_candidates == 1 and len(real_found) == 1:
        return real_found[0].robot.front, real_found[0].robot.up
    if real_candidates == 0 and len(draft_found) == 1:
        return draft_found[0].robot.front, draft_found[0].robot.up
    return None, None


def _write(path: Path, text: str) -> None:
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)


def write_materials(work_dir: Path, structure: Structure, tool_dir: Path) -> list[Path]:
    """写 structure.txt、prompt.md、furdf_format.md（每次重写）、config_template.toml（只在不存在或没被改过时写）和可选的 fusion_draft.toml。返回这次真的写了的文件。"""
    work_dir = Path(work_dir)
    tool_dir = Path(tool_dir)
    local = work_dir / "sensors"
    library = sensor_lib.load_library(tool_dir / "sensors", local if local.is_dir() else None, Diagnostics())
    motors = motor_lib.load_motors(tool_dir / "motors", work_dir / "motors", Diagnostics())
    front, up = _only_config_axes(work_dir)
    clues = load_clues(tool_dir)
    joint_found = joint_candidates(structure, clues)
    joint_lines = _joint_lines(joint_found, coaxial_units(structure, joint_found))
    sensor_found = sensor_candidates(structure, library)
    sensor_lines = _sensor_lines(sensor_found)
    fmt_text = format_text(tool_dir, library, motors)
    written = []
    template = (tool_dir / "spec" / "template.toml").read_bytes()
    target = work_dir / "config_template.toml"
    if not target.exists() or target.read_bytes() == template:
        target.write_bytes(template)
        written.append(target)
    for name, text in (("structure.txt", _render_structure(structure, front, up, joint_lines, sensor_lines)),
                       ("prompt.md", _render_prompt(structure, tool_dir, fmt_text, joint_found, sensor_found, joint_lines, sensor_lines, PROMPT_MAX_CHARS)),
                       ("furdf_format.md", fmt_text)):
        _write(work_dir / name, text)
        written.append(work_dir / name)
    draft = draft_toml(structure)
    if draft is not None:
        _write(work_dir / DRAFT_TOML, draft)
        written.append(work_dir / DRAFT_TOML)
    return written

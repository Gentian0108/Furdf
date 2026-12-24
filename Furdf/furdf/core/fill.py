"""给 AI 填配置用的材料：结构清单文本、候选关节轴、候选传感器、提示词包、格式说明。纯标准库。"""
from __future__ import annotations

import math
import re
import tomllib
from pathlib import Path
from typing import Sequence

from . import config, motor_lib, schema, sensor_lib, vec
from .diag import Diagnostics
from .motor_lib import MotorEntry
from .names import wildcard_match
from .sensor_lib import SensorEntry, check_shell, shell_size
from .structure import Structure, Target
from .vec import Vec

SIDE_EPS_MM = 1.0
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
    keep = frozenset(c["instance"] for c in joint_found + sensor_found)

    def pack(cap: int | None, tree: list[str]) -> str:
        blocks = fixed + [_candidate_block("候选关节轴", joint_lines, cap), _candidate_block("候选传感器", sensor_lines, cap), "\n".join(["## 零件树", *tree])]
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


# ---------------------------------------------------------------- 写进工作文件夹

def _only_config_axes(work_dir: Path) -> tuple[Vec | None, Vec | None]:
    """工作文件夹里恰好有一份能读成功的配置（不算 calib.toml、config_template.toml）就取它的 front / up。"""
    found = []
    for p in sorted(Path(work_dir).glob("*.toml")):
        if p.name in ("calib.toml", "config_template.toml") or not p.is_file():
            continue
        d = Diagnostics()
        try:
            cfg = config.load_config(p, d)
        except (OSError, ValueError):
            continue
        if cfg is not None and not d.has_errors and cfg.robot is not None and cfg.robot.front is not None and cfg.robot.up is not None:
            found.append(cfg)
    if len(found) != 1:
        return None, None
    return found[0].robot.front, found[0].robot.up


def _write(path: Path, text: str) -> None:
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)


def write_materials(work_dir: Path, structure: Structure, tool_dir: Path) -> list[Path]:
    """写 structure.txt、prompt.md、furdf_format.md（每次重写）和 config_template.toml（只在不存在或没被改过时写）。返回这次真的写了的文件。"""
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
    return written

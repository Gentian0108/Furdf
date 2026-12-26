"""给 AI 填配置用的材料：结构清单文本、候选关节轴、候选传感器、提示词包、格式说明与配置草稿落盘。纯标准库。"""
from __future__ import annotations

import re
import tomllib
from collections.abc import Mapping, Sequence
from pathlib import Path

from . import config, mech_ledger, motor_lib, schema, sensor_lib, vec
from .diag import Diagnostics
from .draft_gen import (
    CLUE_FORMAT,
    COAXIAL_ANGLE_DEG,
    COAXIAL_GAP_MM,
    COAXIAL_MIN_SIZE,
    COAXIAL_NAMES,
    COAXIAL_OFFSET_MM,
    DRAFT_TOML,
    STEP_DRAFT_TOML,
    coaxial_units,
    draft_toml,
    joint_candidates,
    load_clues,
    sensor_candidates,
    step_draft_toml,
)
from .motor_lib import MotorEntry
from .sensor_lib import SensorEntry
from .structure import Structure, Target
from .vec import Vec

__all__ = [
    "CANDIDATE_CAP",
    "CLUE_FORMAT",
    "COAXIAL_ANGLE_DEG",
    "COAXIAL_GAP_MM",
    "COAXIAL_MIN_SIZE",
    "COAXIAL_NAMES",
    "COAXIAL_OFFSET_MM",
    "DRAFT_TOML",
    "FOLD_NOTE",
    "MAX_LISTED_SIDES",
    "PROMPT_MAX_CHARS",
    "SIDE_EPS_MM",
    "STEP_DRAFT_TOML",
    "TOO_BIG_NOTE",
    "coaxial_units",
    "draft_toml",
    "format_text",
    "joint_candidates",
    "load_clues",
    "motor_lib",
    "prompt_pack",
    "sensor_candidates",
    "sensor_lib",
    "side_labels",
    "step_draft_toml",
    "structure_text",
    "tree_lines",
    "write_materials",
    "write_step_draft",
]

SIDE_EPS_MM = 1.0
_EXCLUDED_TOML = ("calib.toml", "config_template.toml", STEP_DRAFT_TOML)
PROMPT_MAX_CHARS = 60000  # 默认值；永远 >= 固定部分（空零件清单时提示词包的长度）× 2
MAX_LISTED_SIDES = 8
_EXPLICIT_CHARS = (":", "+", "/")
_UNNAMED = re.compile(r"(零部件|Component|组件|实体)\s*\d+(:\d+)?( .*)?")  # Fusion 默认给的名字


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


def tree_lines(
    structure: Structure,
    front: Vec | None,
    up: Vec | None,
    level: int = 0,
    keep: frozenset[int] = frozenset(),
) -> list[str]:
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
    fold_from = {1: None, 2: None, 3: 2, 4: 1}[level]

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
        problem = f"（{c['problem']}）" if c.get("problem") else ""
        lines.append(
            f"- {_path_text(c['path'])}  类型 {c['type']}（{c['status']}），{size}，"
            f"{'尺寸相符' if c['size_ok'] else '尺寸对不上'}{problem}"
        )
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


def _render_structure(
    structure: Structure,
    front: Vec | None,
    up: Vec | None,
    joint_lines: list[str],
    sensor_lines: list[str],
    motors: Mapping[str, MotorEntry] | None = None,
    *,
    joint_found: Sequence[dict] = (),
    coaxial: Mapping[int, Sequence[str]] | None = None,
    mech_lines: Sequence[str] | None = None,
) -> str:
    if mech_lines is None:
        mech_lines = mech_ledger.render_mechanism_section(structure, joint_found, coaxial or {}, motors or {})
    insts = structure.instances[1:]
    comps = {i.component for i in insts}
    bodies = sum(len(structure.components[c].bodies) for c in comps)
    orient_note = "（前后、左右、上下）。" if front is not None and up is not None else "（没有指定车头和上方，写的是设计轴 +X -Y 这种）。"
    lines = [
        f"# 结构清单：{structure.document.name}",
        f"# 实例 {len(insts)} 个，不同零件 {len(comps)} 种，实体 {bodies} 个。",
        "# 尺寸是零件自身坐标里的包围盒 x × y × z，单位 mm；名字已规范化。",
        "# 同一零件被引用多次时，每个实例后面的 @(x, y, z) 是它在设计坐标里的位置（mm），后面的文字是相对同名零件平均位置的方位" + orient_note,
        "",
        "## 零件树",
    ]
    lines += tree_lines(structure, front, up)
    fusion_lines = _fusion_relation_lines(structure)
    if fusion_lines:
        lines += ["", "## 设计里已有的关节与刚性组", *fusion_lines]
    lines += ["", "## 候选关节轴"]
    lines += joint_lines or ["（没有）"]
    if mech_lines:
        lines += ["", *mech_lines]
    lines += ["", "## 候选传感器"]
    lines += sensor_lines or ["（没有）"]
    return "\n".join(lines) + "\n"


def structure_text(
    structure: Structure,
    front: Vec | None,
    up: Vec | None,
    clues: dict,
    library: dict[str, SensorEntry],
    motors: Mapping[str, MotorEntry] | None = None,
) -> str:
    joints = joint_candidates(structure, clues)
    coaxial = coaxial_units(structure, joints)
    joint_lines = _joint_lines(joints, coaxial)
    mech_lines = mech_ledger.render_mechanism_section(structure, joints, coaxial, motors or {})
    sensor_lines = _sensor_lines(sensor_candidates(structure, library))
    return _render_structure(structure, front, up, joint_lines, sensor_lines, motors=motors, mech_lines=mech_lines)


# ---------------------------------------------------------------- 格式说明与提示词包

def _library_text(library: dict[str, SensorEntry]) -> str:
    """只列型号名（没核实的标出来）；零件匹配和外壳核对已经在「候选传感器」里做好了，这里不重复列。"""
    names = "、".join(f"`{k}`" + ("" if library[k].status == "verified" else "（没核实）") for k in sorted(library))
    body = f"`[[sensor]]` 的 `type` 可以写（本地 `sensors/` 里的条目也算；写了 `type` 必填 `part`）：{names}" if names else "（没有条目）"
    return "## 传感器库\n\n" + body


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


def _render_prompt(
    structure: Structure,
    tool_dir: Path,
    fmt_text: str,
    joint_found: list[dict],
    sensor_found: list[dict],
    joint_lines: list[str],
    sensor_lines: list[str],
    max_chars: int,
    *,
    mech_lines: Sequence[str] = (),
) -> str:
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

    def pack(cap: int | None, tree: list[str], include_mech: bool = True) -> str:
        extra = [_candidate_block("设计里已有的关节与刚性组", fusion_lines, cap)] if fusion_lines else []
        mech_block = ["\n".join(mech_lines)] if (include_mech and mech_lines) else []
        blocks = (
            fixed
            + extra
            + [
                _candidate_block("候选关节轴", joint_lines, cap),
                *mech_block,
                _candidate_block("候选传感器", sensor_lines, cap),
                "\n".join(["## 零件树", *tree]),
            ]
        )
        return "\n\n".join(blocks) + "\n"

    for level in range(5):
        tree = tree_lines(structure, None, None, level, keep)
        if level:
            tree = [FOLD_NOTE.format(level=level), *tree]
        text = pack(None, tree, include_mech=True)
        if len(text) <= max_chars:
            return text
    if mech_lines:
        tree4 = [FOLD_NOTE.format(level=4), *tree_lines(structure, None, None, 4, keep)]
        text_no_mech = pack(None, tree4, include_mech=False)
        if len(text_no_mech) <= max_chars:
            return text_no_mech
    return pack(CANDIDATE_CAP, [TOO_BIG_NOTE], include_mech=False)


def prompt_pack(
    structure: Structure,
    tool_dir: Path,
    library: dict[str, SensorEntry],
    max_chars: int,
    motors: Mapping[str, MotorEntry] | None = None,
) -> str:
    """提示词包：规则 + 格式说明 + 候选 + 零件树。前两块固定；零件树从级别 0 试到 4，取第一个放得下的。"""
    fmt_text = format_text(tool_dir, library, dict(motors) if motors else None)
    joint_found = joint_candidates(structure, load_clues(tool_dir))
    coaxial = coaxial_units(structure, joint_found)
    sensor_found = sensor_candidates(structure, library)
    joint_lines = _joint_lines(joint_found, coaxial)
    mech_lines = mech_ledger.render_mechanism_section(structure, joint_found, coaxial, motors or {})
    sensor_lines = _sensor_lines(sensor_found)
    return _render_prompt(structure, tool_dir, fmt_text, joint_found, sensor_found, joint_lines, sensor_lines, max_chars, mech_lines=mech_lines)


# ---------------------------------------------------------------- 写进工作文件夹

def _has_robot_table(path: Path) -> bool:
    try:
        data = tomllib.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return False
    return isinstance(data.get("robot"), dict)


def _only_config_axes(work_dir: Path) -> tuple[Vec | None, Vec | None]:
    """工作文件夹里恰好有一份正式配置就取它的 front / up（忽略 step_draft.toml 与 fusion_draft.toml）；没有正式配置时才退回唯一的 fusion_draft.toml。"""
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
    """写 structure.txt、prompt.md、furdf_format.md（每次重写）、config_template.toml（只在不存在或没被改过时写）和可选的 fusion_draft.toml。"""
    work_dir = Path(work_dir)
    tool_dir = Path(tool_dir)
    local = work_dir / "sensors"
    library = sensor_lib.load_library(tool_dir / "sensors", local if local.is_dir() else None, Diagnostics())
    motors = motor_lib.load_motors(tool_dir / "motors", work_dir / "motors", Diagnostics())
    front, up = _only_config_axes(work_dir)
    clues = load_clues(tool_dir)
    joint_found = joint_candidates(structure, clues)
    coaxial = coaxial_units(structure, joint_found)
    joint_lines = _joint_lines(joint_found, coaxial)
    mech_lines = mech_ledger.render_mechanism_section(structure, joint_found, coaxial, motors)
    sensor_found = sensor_candidates(structure, library)
    sensor_lines = _sensor_lines(sensor_found)
    fmt_text = format_text(tool_dir, library, motors)
    written = []
    template = (tool_dir / "spec" / "template.toml").read_bytes()
    target = work_dir / "config_template.toml"
    if not target.exists() or target.read_bytes() == template:
        target.write_bytes(template)
        written.append(target)
    rendered_struct = _render_structure(structure, front, up, joint_lines, sensor_lines, motors=motors, mech_lines=mech_lines)
    rendered_prompt = _render_prompt(
        structure, tool_dir, fmt_text, joint_found, sensor_found, joint_lines, sensor_lines, PROMPT_MAX_CHARS, mech_lines=mech_lines,
    )
    for name, text in (("structure.txt", rendered_struct), ("prompt.md", rendered_prompt), ("furdf_format.md", fmt_text)):
        _write(work_dir / name, text)
        written.append(work_dir / name)
    draft = draft_toml(structure)
    if draft is not None:
        _write(work_dir / DRAFT_TOML, draft)
        written.append(work_dir / DRAFT_TOML)
    return written


def write_step_draft(work_dir: Path, structure: Structure, tool_dir: Path) -> Path:
    """为 STEP 导入写出初始配置骨架 step_draft.toml（列在排除清单中，不会自动作为正式配置生效）。"""
    work = Path(work_dir)
    target = work / STEP_DRAFT_TOML
    _write(target, step_draft_toml(structure, Path(tool_dir), work))
    return target

"""标定：把「某个坐标系实测在哪」换算成它的父关节 origin；标定记录的 JSON 存取和追加到文件。"""
import copy
import math
import re
from collections.abc import Sequence
from dataclasses import dataclass, field
from pathlib import Path

from . import vec
from .config import FOOTPRINT_JOINT, CalibEntry
from .diag import Diagnostics
from .model import JointModel
from .schema import get_kind
from .tree import fk, path_between
from .vec import Frame, Vec

W501_POS_MM = 20.0
W501_ANG_DEG = 5.0
E504_POS_MM = 1e-6
E504_ANG_DEG = 1e-6


def _turn_deg(a: Frame, b: Frame) -> float:
    """两个朝向之间的转角（度）。用 atan2，0° 附近没有 acos 的舍入噪声。"""
    d = [[vec.dot(p, q) for q in (b.x, b.y, b.z)] for p in (a.x, a.y, a.z)]
    s = math.sqrt((d[2][1] - d[1][2]) ** 2 + (d[0][2] - d[2][0]) ** 2 + (d[1][0] - d[0][1]) ** 2)
    return math.degrees(math.atan2(s / 2.0, (d[0][0] + d[1][1] + d[2][2] - 1.0) / 2.0))


@dataclass
class _Rec:
    idx: int
    entry: CalibEntry
    frame: str
    rel: str
    superseded: int
    joint: JointModel
    path: list[JointModel]
    cal: Frame
    q: dict[str, float]
    deps: set[int] = field(default_factory=set)
    depth: int = 0


def _master(j: JointModel, by_name: dict[str, JointModel]) -> JointModel:
    seen = {j.name}
    while j.mimic is not None:
        m = by_name.get(j.mimic.joint)
        if m is None or m.name in seen:
            break
        seen.add(m.name)
        j = m
    return j


def _effective(j: JointModel, q: dict[str, float], by_name: dict[str, JointModel], seen: tuple[str, ...] = ()) -> float:
    """关节 j 此刻的读数（内部单位），mimic 从动的按主动关节算，和 tree.fk 一致。"""
    m = by_name.get(j.mimic.joint) if j.mimic else None
    if m is None or j.name in seen:
        return q.get(j.name, 0.0)
    gain = get_kind("joint_type", j.type)().to_internal_multiplier(j.mimic.multiplier, get_kind("joint_type", m.type)())
    return gain * _effective(m, q, by_name, seen + (j.name,)) + j.mimic.offset


def apply_calib(joints: list[JointModel], root: str, link_names: Sequence[str], entries: Sequence[CalibEntry], aliases: dict[str, str],
                diags: Diagnostics) -> list[dict]:
    by_name = {j.name: j for j in joints}
    parent_joint = {j.child: j for j in joints}
    links = list(link_names)
    known = set(links)
    resolved = [(e, aliases.get(e.frame, e.frame), aliases.get(e.relative_to, e.relative_to) if e.relative_to is not None else None) for e in entries]
    last: dict[str, int] = {}
    count: dict[str, int] = {}
    for n, (_, frame, _) in enumerate(resolved):
        last[frame] = n
        count[frame] = count.get(frame, 0) + 1

    recs: list[_Rec] = []
    for n, (e, frame, rel) in enumerate(resolved):
        if last[frame] != n:
            continue
        w = e.where
        if frame not in known:
            diags.error("E502", w, f"标定的坐标系 {frame} 不存在", "检查 frame 或 aliases 的拼写", candidates=links[:10])
            continue
        j = parent_joint.get(frame)
        if frame == root or j is None:
            diags.error("E502", w, f"坐标系 {frame} 是根 link，没有父关节，不能被标定", "标定别的坐标系，或用 base.origin 调整根")
            continue
        if j.name == FOOTPRINT_JOINT:
            diags.error("E502", w, f"坐标系 {frame} 的父关节是 {FOOTPRINT_JOINT}：它离地多高由 base.ground 定，不能标定", "改用 base.ground 或 base.origin")
            continue
        if rel is None:
            rel = j.parent
        if rel not in known:
            diags.error("E502", w, f"标定的参照 relative_to = {rel} 不存在", "检查拼写", candidates=links[:10])
            continue
        try:
            path = path_between(joints, rel, frame)
        except ValueError:
            diags.error("E502", w, f"坐标系 {frame} 和参照 {rel} 不在同一棵关节树里")
            continue
        if j.name not in {p.name for p in path}:
            diags.error("E502", w, f"参照 {rel} 是 {frame} 自己或在它下游：改 {j.name} 不会改变两者的相对位姿", "relative_to 换成不在 frame 下游的坐标系")
            continue
        q: dict[str, float] = {}
        missing: list[str] = []
        for p in path:
            m = _master(p, by_name)
            if get_kind("joint_type", m.type)().dof == "" or m.name in q or m.name in missing:
                continue
            if m.name not in e.joint_positions:
                missing.append(m.name)
                continue
            v = e.joint_positions[m.name]
            q[m.name] = math.radians(v) if get_kind("joint_type", m.type)().unit == "angle" else float(v)
        if missing:
            diags.error("E501", w, f"标定跨过活动关节 {'、'.join(missing)}，但没给它们的读数",
                        "在 joint_positions 里补上（转动关节填度，滑动关节填 mm）", candidates=missing)
            continue
        cal = Frame.from_xyz_rpy(e.xyz, e.rpy)
        recs.append(_Rec(n, e, frame, rel, count[frame] - 1, j, path, cal, q, depth=len(path_between(joints, root, frame))))

    for r in recs:
        names = {p.name for p in r.path}
        r.deps = {o.idx for o in recs if o is not r and o.joint.name in names}

    base = copy.deepcopy(joints)
    base_diffs: dict[int, dict] = {}
    for r in recs:
        f0 = fk(base, root, r.q)
        cad = f0[r.frame].express_in(f0[r.rel])
        d_pos = vec.length(vec.sub(r.cal.origin, cad.origin))
        d_ang = _turn_deg(r.cal, cad)
        base_diffs[r.idx] = {"frame": r.frame, "relative_to": r.rel, "d_pos_mm": d_pos, "d_ang_deg": d_ang, "source": r.entry.source, "superseded": r.superseded}
        diags.info("I501", r.entry.where, f"标定 {r.frame} 相对 {r.rel}：和 CAD 推算差 {d_pos:.4f} mm、{d_ang:.4f}°", "")
        if d_pos > W501_POS_MM or d_ang > W501_ANG_DEG:
            diags.warn("W501", r.entry.where, f"标定 {r.frame} 和 CAD 推算差得很大：{d_pos:.3f} mm、{d_ang:.3f}°（超过 {W501_POS_MM:g} mm 或 {W501_ANG_DEG:g}°）",
                       "确认测量值、关节读数和参照坐标系没有写错")

    remaining = list(recs)
    while remaining:
        left = {r.idx for r in remaining}
        ready = [r for r in remaining if not (r.deps & left)]
        pool = ready or _cycle_candidates(remaining) or remaining
        r = min(pool, key=lambda x: (x.depth, x.idx))
        remaining.remove(r)
        _apply_one(joints, root, by_name, r)

    for r in recs:
        f = fk(joints, root, r.q)
        now = f[r.frame].express_in(f[r.rel])
        d_pos = vec.length(vec.sub(now.origin, r.cal.origin))
        d_ang = _turn_deg(now, r.cal)
        if d_pos > E504_POS_MM or d_ang > E504_ANG_DEG:
            diags.error("E504", r.entry.where, f"标定 {r.frame} 相对 {r.rel}：做完所有标定后复核对不上，位置残差 {d_pos:.6g} mm、角度残差 {d_ang:.6g}°",
                        "几条标定互相牵连（成环）：改其中一条的 relative_to（例如都改成相对同一个坐标系），把环拆开")
    return [base_diffs[k] for k in sorted(base_diffs)]


def _cycle_candidates(remaining: list[_Rec]) -> list[_Rec]:
    left = {r.idx: r for r in remaining}
    reach: dict[int, set[int]] = {}
    for r in remaining:
        seen: set[int] = set()
        stack = [d for d in r.deps if d in left]
        while stack:
            d = stack.pop()
            if d not in seen:
                seen.add(d)
                stack.extend(x for x in left[d].deps if x in left)
        reach[r.idx] = seen
    return [r for r in remaining if r.idx in reach[r.idx] and all(r.idx in reach[g] for g in reach[r.idx])]


def _apply_one(joints: list[JointModel], root: str, by_name: dict[str, JointModel], r: _Rec) -> None:
    f = fk(joints, root, r.q)
    j = r.joint
    m = get_kind("joint_type", j.type)().motion(Frame.identity(), j.axis or (0.0, 0.0, 1.0), _effective(j, r.q, by_name))
    j.origin = f[r.rel].express_in(f[j.parent]).compose(r.cal).compose(m.inverse())
    j.calibrated = True


def entry_to_json(e: CalibEntry) -> dict:
    return {"frame": e.frame, "aliases": list(e.aliases), "relative_to": e.relative_to, "xyz": list(e.xyz), "rpy": list(e.rpy),
            "joint_positions": dict(e.joint_positions), "source": e.source, "where": e.where}


def entry_from_json(d: dict) -> CalibEntry:
    return CalibEntry(frame=d["frame"], aliases=tuple(d["aliases"]), relative_to=d["relative_to"], xyz=tuple(float(v) for v in d["xyz"]),  # type: ignore[arg-type]
                      rpy=tuple(float(v) for v in d["rpy"]), joint_positions={k: float(v) for k, v in d["joint_positions"].items()},  # type: ignore[arg-type]
                      source=d["source"], where=d["where"])


_BARE = re.compile(r"[A-Za-z0-9_-]+\Z")
_ESC = {"\\": "\\\\", '"': '\\"', "\b": "\\b", "\t": "\\t", "\n": "\\n", "\f": "\\f", "\r": "\\r"}


def _toml_str(s: str) -> str:
    out = []
    for ch in s:
        if ch in _ESC:
            out.append(_ESC[ch])
        elif ord(ch) < 0x20 or ord(ch) == 0x7F:
            out.append(f"\\u{ord(ch):04X}")
        else:
            out.append(ch)
    return '"' + "".join(out) + '"'


def _vec_text(v: Vec) -> str:
    return "[" + ", ".join(repr(x) for x in v) + "]"


def append_entry(path: Path, frame: str, relative_to: str | None, xyz: Vec, xyz_unit: str, rpy: Vec, rpy_unit: str,
                 joint_positions: dict[str, float], source: str) -> None:
    if xyz_unit not in ("mm", "m"):
        raise ValueError(f"xyz 的单位只认 mm / m，收到 {xyz_unit!r}")
    if rpy_unit not in ("deg", "rad"):
        raise ValueError(f"rpy 的单位只认 deg / rad，收到 {rpy_unit!r}")
    lines = ["", "[[frame]]", f"frame = {_toml_str(frame)}"]
    if relative_to is not None:
        lines.append(f"relative_to = {_toml_str(relative_to)}")
    lines.append(f"xyz_{xyz_unit} = {_vec_text(xyz)}")
    lines.append(f"rpy_{rpy_unit} = {_vec_text(rpy)}")
    if joint_positions:
        items = ", ".join(f"{k if _BARE.match(k) else _toml_str(k)} = {float(v)!r}" for k, v in joint_positions.items())
        lines.append(f"joint_positions = {{ {items} }}")
    lines.append(f"source = {_toml_str(source)}")
    text = "\n".join(lines) + "\n"
    path = Path(path)
    prefix = b""
    if path.exists() and path.stat().st_size > 0:
        with open(path, "rb") as f:
            f.seek(-1, 2)
            if f.read(1) != b"\n":
                prefix = b"\n"
    with open(path, "ab") as f:
        f.write(prefix + text.encode("utf-8"))

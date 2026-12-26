"""零件认领：按配置的规则把（实例，实体）分给各个 link，并提供单值 / 多值零件查找。纯标准库。"""
from __future__ import annotations

import json
import math
import re
import unicodedata
from dataclasses import dataclass
from typing import Sequence

from . import vec
from .config import Config
from .diag import Diagnostics
from .model import ClaimReport
from .names import PartPattern, normalize, similar, wildcard_match
from .structure import Structure, Target
from .vec import Vec

NEAREST_LIMIT_MM = 50.0
_TAIL = re.compile(r":(\d+|\*|\?)$")
Leaf = tuple[int, int]


def _clean_toml_str(s: str) -> str:
    cleaned = "".join(ch for ch in s if unicodedata.category(ch) not in ("Cc", "Cf"))
    return json.dumps(cleaned, ensure_ascii=False)


def _toml_path_example(path_segs: Sequence[str], body_name: str | None = None) -> str:
    segs = ", ".join(_clean_toml_str(seg) for seg in path_segs)
    if body_name is not None:
        return f"{{ path = [{segs}], body = {_clean_toml_str(body_name)} }}"
    return f"{{ path = [{segs}] }}"


@dataclass
class ClaimResult:
    owner: dict[Leaf, str]  # （实例 id，实体序号）→ link 名
    report: ClaimReport


class Finder:
    """按零件写法在结构清单里找目标；实现 ResolveContext 的 find_one / find_all。"""

    def __init__(self, structure: Structure, diags: Diagnostics, root: int = 0) -> None:
        self.structure = structure
        self.diags = diags
        self.root = root

    def scoped(self, root: int) -> "Finder":
        return Finder(self.structure, self.diags, root)

    def _chain(self, inst: int) -> list[int]:
        """从 root 的子实例（第一段）到 inst 的实例 id。"""
        out = [inst]
        for a in self.structure.ancestors(inst):
            if a == self.root:
                break
            out.append(a)
        return out[::-1]

    def _seg_ok(self, seg: str, inst: int) -> bool:
        s = self.structure
        text = normalize(s.instances[inst].name) if _TAIL.search(seg) else s.comp_name(inst)
        return wildcard_match(seg, text)

    def _inst_ok(self, pattern: PartPattern, inst: int) -> bool:
        if pattern.kind == "name":
            return wildcard_match(pattern.segments[0], self.structure.comp_name(inst))
        if pattern.kind == "instance":
            return wildcard_match(pattern.segments[0], normalize(self.structure.instances[inst].name))
        chain = self._chain(inst)
        return len(chain) == len(pattern.segments) and all(self._seg_ok(g, i) for g, i in zip(pattern.segments, chain))

    def matches(self, pattern: PartPattern) -> list[Target]:
        s = self.structure
        out = []
        for inst in s.descendants(self.root, include_self=False):
            if not self._inst_ok(pattern, inst):
                continue
            if pattern.body is None:
                out.append(Target(inst, None))
            else:
                out.extend(Target(inst, b.index) for b in s.component_of(inst).bodies if wildcard_match(pattern.body, normalize(b.name)))
        return out

    def prune(self, hits: Sequence[Target]) -> list[Target]:
        """去掉祖先已经整个命中的后代。"""
        whole = {t.instance for t in hits if t.body is None}
        return [t for t in hits if not any(a in whole for a in self.structure.ancestors(t.instance))]

    @staticmethod
    def _name_part(p: PartPattern) -> str:
        return _TAIL.sub("", p.segments[-1]) if p.kind != "name" else p.segments[0]

    def _suggest(self, patterns: Sequence[PartPattern]) -> list[str]:
        s = self.structure
        comps = list(dict.fromkeys(s.comp_name(i.id) for i in s.instances[1:]))
        out: list[str] = []
        for p in patterns:
            out.extend(c for c in similar(self._name_part(p), comps) if c not in out)
        return out

    def _describe(self, t: Target) -> str:
        s = self.structure
        text = "+".join(s.instances[t.instance].path)
        size = s.size(t)
        return text if size is None else f"{text}  [{size[0]:.1f} × {size[1]:.1f} × {size[2]:.1f} mm]"

    def find_one(self, pattern: PartPattern, where: str) -> Target | None:
        hits = self.prune(self.matches(pattern))
        if len(hits) == 1:
            return hits[0]
        if not hits:
            self.diags.error("E201", where, f"没有零件匹配「{pattern.raw}」", "检查名字拼写，路径写法要从顶层实例起逐段写全",
                             self._suggest([pattern]))
        else:
            h0 = hits[0]
            p0 = list(self.structure.instances[h0.instance].path)
            b0 = None if h0.body is None else self.structure.component_of(h0.instance).bodies[h0.body].name
            ex = _toml_path_example(p0, b0) if p0 else _toml_path_example(("父实例", "子实例"))
            self.diags.error("E202", where, f"「{pattern.raw}」命中了 {len(hits)} 个零件，这里需要恰好 1 个",
                             f"写得更具体些，例如加上 :序号 或完整路径 {ex}",
                             [self._describe(t) for t in hits])
        return None

    def find_all(self, patterns: Sequence[PartPattern], where: str) -> list[Target]:
        seen: dict[Target, None] = {}
        for p in patterns:
            seen.update(dict.fromkeys(self.matches(p)))
        out = sorted(self.prune(list(seen)), key=lambda t: (t.instance, -1 if t.body is None else t.body))
        if not out:
            self.diags.error("E201", where, "写的零件一个都没命中：" + "、".join(p.raw for p in patterns), "检查名字拼写", self._suggest(patterns))
        return out


def _leaf_bbox(s: Structure, leaf: Leaf) -> tuple[Vec, Vec]:
    body = s.component_of(leaf[0]).bodies[leaf[1]]
    m = s.instances[leaf[0]].transform
    pts = [vec.mat4_apply(m, (x, y, z)) for x in (body.bbox_min[0], body.bbox_max[0]) for y in (body.bbox_min[1], body.bbox_max[1])
           for z in (body.bbox_min[2], body.bbox_max[2])]
    return tuple(min(p[k] for p in pts) for k in range(3)), tuple(max(p[k] for p in pts) for k in range(3))


def claimed_bbox(structure: Structure, owner: dict[Leaf, str], link: str) -> tuple[Vec, Vec] | None:
    boxes = [_leaf_bbox(structure, k) for k, v in owner.items() if v == link]
    if not boxes:
        return None
    return tuple(min(b[0][k] for b in boxes) for k in range(3)), tuple(max(b[1][k] for b in boxes) for k in range(3))


def _gap(a: tuple[Vec, Vec], b: tuple[Vec, Vec]) -> float:
    return math.sqrt(sum(max(0.0, a[0][k] - b[1][k], b[0][k] - a[1][k]) ** 2 for k in range(3)))


@dataclass
class _Hit:
    link: str
    where: str
    order: int
    key: tuple[int, float]  # （传感器 1 / 规则 0，深度）
    target: Target
    fallback: bool
    sensor: bool


def claim(structure: Structure, config: Config, sensor_targets: dict[str, Target], diags: Diagnostics) -> ClaimResult:
    s = structure
    f = Finder(s, diags)
    report = ClaimReport(per_link={}, overridden=[], spatial=[], excluded=[], unclaimed=[], zero_hit=[])
    path_of = lambda t: list(s.instances[t.instance].path)  # noqa: E731
    text_of = lambda t: "+".join(s.instances[t.instance].path)  # noqa: E731

    # 1. 排除、隐藏
    dead_inst: set[int] = set()
    dead_leaf: set[Leaf] = set()
    for n, p in enumerate(config.robot.exclude):
        for t in f.prune(f.matches(p)):
            report.excluded.append({"path": path_of(t), "pattern": p.raw})
            diags.info("I203", f"robot.exclude[{n}]", f"排除了 {text_of(t)}（匹配「{p.raw}」）")
            if t.body is None:
                dead_inst.update(s.descendants(t.instance))
            else:
                dead_leaf.add((t.instance, t.body))
    hidden_ok = config.robot.include_hidden

    def alive(t: Target) -> bool:
        i = s.instances[t.instance]
        if t.instance in dead_inst or (not hidden_ok and not i.effective_visible):
            return False
        if t.body is None:
            return True
        return (t.instance, t.body) not in dead_leaf and (hidden_ok or s.component_of(t.instance).bodies[t.body].visible)

    universe: list[Leaf] = [(i.id, b.index) for i in s.instances for b in s.component_of(i.id).bodies if alive(Target(i.id, b.index))]
    in_universe = set(universe)

    def covered(t: Target) -> list[Leaf]:
        if t.body is not None:
            return [(t.instance, t.body)] if (t.instance, t.body) in in_universe else []
        return [(x.instance, x.body) for x in s.leaves(t.instance) if (x.instance, x.body) in in_universe]

    # 2. 收集所有命中
    hits: list[_Hit] = []
    order = 0
    for link in config.links:
        for n, p in enumerate(link.parts):
            where = f"{link.where}.parts[{n}]"
            found = [t for t in f.matches(p) if alive(t)]
            if p.is_fallback:
                found = f.prune(found)
            if not found:
                diags.warn("W201", where, f"规则「{p.raw}」一个零件都没命中", "检查名字拼写；被排除或隐藏的零件不算", f._suggest([p]))
                report.zero_hit.append(where)
            if p.is_fallback:       # 兜底规则也认领根组件自己的实体（名字规则匹配不到没名字的根）
                found = found + [Target(f.root, b.index) for b in s.component_of(f.root).bodies if alive(Target(f.root, b.index))]
            for t in found:
                key = (0, -1.0 if p.is_fallback else s.depth(t.instance) + (0.5 if t.body is not None else 0.0))
                hits.append(_Hit(link.name, where, order, key, t, p.is_fallback, False))
            order += 1
    sensor_where = {sc.name: sc.where for sc in config.sensors}
    for name, t in sensor_targets.items():
        hits.append(_Hit(name, sensor_where.get(name, f"sensor[{name}].part"), order, (1, s.depth(t.instance) + (0.5 if t.body is not None else 0.0)), t, False, True))
        order += 1

    # 3. 每个（实例，实体）归给最深的一条
    cands: dict[Leaf, list[_Hit]] = {}
    for h in hits:
        for leaf in covered(h.target):
            cands.setdefault(leaf, []).append(h)
    owner: dict[Leaf, str] = {}
    conflicts: dict[tuple, tuple[_Hit, set[str]]] = {}
    for leaf in universe:
        c = cands.get(leaf)
        if not c:
            continue
        top = max(h.key for h in c)
        best = sorted((h for h in c if h.key == top), key=lambda h: h.order)
        owner[leaf] = best[0].link
        links = {h.link for h in best}
        if len(links) > 1:
            last = best[-1]
            ck = (last.target.instance, last.target.body, last.where)
            conflicts.setdefault(ck, (last, set()))[1].update(links)
    for last, links in conflicts.values():
        t = last.target
        p = path_of(t)
        comp = s.component_of(t.instance)
        bname = comp.bodies[t.body].name if t.body is not None else None
        if len(p) >= 2:
            ex = _toml_path_example(p, bname)
        elif len(p) == 1:
            kids = [c for c in s.children(t.instance) if alive(Target(c, None))] or s.children(t.instance)
            if t.body is None and kids:
                ex = _toml_path_example(list(s.instances[kids[0]].path))
            elif bname is not None or len(comp.bodies) > 1:
                bodies = [b for b in comp.bodies if alive(Target(t.instance, b.index))] or list(comp.bodies)
                chosen_body = bname if bname is not None else bodies[0].name
                ex = f"{{ instance = {_clean_toml_str(p[0])}, body = {_clean_toml_str(chosen_body)} }}"
            else:
                ex = _toml_path_example(p)
        else:
            ex = _toml_path_example(("父实例", "子实例"))
        diags.error("E203", last.where, f"{text_of(t)} 同时被 link {'、'.join(sorted(links))} 的规则认领，深度一样，分不出谁赢",
                    f"把其中一条写得更具体（深一层，例如写成 {ex}），或删掉一条",
                    [f"{text_of(t)}（{'、'.join(sorted(links))}）"])

    # 4. 覆盖记录（兜底规则不算）
    real = [h for h in hits if not h.fallback]
    wholes = [h for h in real if h.target.body is None and not h.sensor]
    for h in real:
        if h.sensor:
            continue
        inside = [w for w in wholes if w.link != h.link and w.key < h.key and h.target.instance in s.descendants(w.target.instance)]
        if inside:
            w = max(inside, key=lambda x: x.key)
            _record_override(report, diags, h, w.link, "rule", path_of(h.target), text_of(h.target))
    for sh in (h for h in hits if h.sensor):
        t = sh.target
        for h in real:
            if h.sensor or h.link == sh.link:
                continue
            if (t.body is None and h.target.instance in s.descendants(t.instance)) or (t.body is not None and h.target.instance == t.instance and h.target.body == t.body):
                _record_override(report, diags, sh, h.link, "sensor", path_of(h.target), text_of(h.target), h.target.body)
        outer = [w for w in wholes if w.link != sh.link and w.target.instance in s.ancestors(t.instance)]
        if outer:
            w = max(outer, key=lambda x: x.key)
            _record_override(report, diags, sh, w.link, "sensor", path_of(t), text_of(t), t.body)

    # 5. 没人认领的
    rest = [leaf for leaf in universe if leaf not in owner]
    def desc(leaf: Leaf) -> str:
        comp = s.component_of(leaf[0])
        name = "+".join(s.instances[leaf[0]].path) or comp.name
        return name + (f"[{comp.bodies[leaf[1]].name}]" if len(comp.bodies) > 1 or not s.instances[leaf[0]].path else "")

    if rest and config.robot.unclaimed == "nearest":
        base = {leaf: _leaf_bbox(s, leaf) for leaf in owner}
        for leaf in rest:
            box = _leaf_bbox(s, leaf)
            near = min(((_gap(box, bb), k) for k, bb in base.items()), key=lambda x: x[0], default=None)
            if near is not None and near[0] <= NEAREST_LIMIT_MM + 1e-9:
                link = owner[near[1]]
                owner[leaf] = link
                report.spatial.append({"path": list(s.instances[leaf[0]].path), "body": leaf[1], "link": link, "distance_mm": round(near[0], 3)})
                diags.info("I202", "robot.unclaimed", f"{desc(leaf)} 没有规则认领，按位置归到 link {link}（间隙 {near[0]:.1f} mm）")
            else:
                report.unclaimed.append({"path": list(s.instances[leaf[0]].path), "body": leaf[1]})
                msg = "没有任何已认领的零件可以比较" if near is None else f"离最近的已认领零件 {near[0]:.1f} mm，超过 {NEAREST_LIMIT_MM:g} mm"
                diags.error("E205", "robot.unclaimed", f"{desc(leaf)} {msg}", "给它写一条规则，或加进 exclude")
    elif rest:
        report.unclaimed.extend({"path": list(s.instances[leaf[0]].path), "body": leaf[1]} for leaf in rest)
        diags.error("E204", "robot.unclaimed", f"有 {len(rest)} 个实体没有被任何规则认领", "给它们写规则，加进 exclude，或设 unclaimed = \"nearest\"",
                    [desc(leaf) for leaf in rest])

    for link in owner.values():
        report.per_link[link] = report.per_link.get(link, 0) + 1
    return ClaimResult(owner, report)


def _record_override(report: ClaimReport, diags: Diagnostics, winner: _Hit, loser: str, by: str, path: list[str], text: str, body: int | None = None) -> None:
    entry = {"path": path, "body": body if by == "sensor" else winner.target.body, "winner": winner.link, "loser": loser, "by": by}
    if entry in report.overridden:
        return
    report.overridden.append(entry)
    diags.info("I201", winner.where, f"{text} 归 link {winner.link}，覆盖了 link {loser} 的规则")

from __future__ import annotations

from typing import TYPE_CHECKING

from .. import schema
from ..names import PartPattern, parse_pattern
from ..schema import Key, Kind
from ..vec import Line, Vec
from . import anchors

if TYPE_CHECKING:
    from . import ResolveContext


class Origin(Kind):
    category = "origin"


@schema.register
class DirectAnchor(Origin):
    name = "anchor"
    doc = "直接用一个锚点的点。"
    example = 'origin = { feature = "bbox_center", part = "底板" }'


@schema.register
class OnAxisAt(Origin):
    name = "on_axis_at"
    keys = (Key("on_axis_at", "table", required=True, doc="一个锚点"),)
    doc = "关节轴线上离这个锚点最近的点。"
    example = 'origin = { on_axis_at = { feature = "part_origin", part = "轴承*" } }'


@schema.register
class Centroid(Origin):
    name = "centroid"
    keys = (Key("from", "str", required=True), Key("of", "table", required=True, doc="一个锚点；用 parts 列多个零件"))
    doc = "多个零件上同一种锚点的平均。"
    example = 'origin = { from = "centroid", of = { feature = "bbox_center", parts = ["轮*"] } }'


def resolve_origin(spec: dict, ctx: ResolveContext, where: str, default_part: PartPattern | None = None, axis_line: Line | None = None) -> Vec | None:
    d = ctx.diags
    if not isinstance(spec, dict):
        d.error("E111", where, "原点要写成内联表")
        return None
    forms = [k for k in ("feature", "on_axis_at", "from") if k in spec]
    if len(forms) > 1:
        d.error("E111", where, f"{' / '.join(forms)} 只能写一个")
        return None
    if not forms:
        d.error("E108", where, "看不出是哪种原点写法", candidates=[k.example for k in schema.kinds("origin").values()])
        return None
    if forms[0] == "feature":
        r = anchors.resolve_anchor(spec, ctx, where, default_part)
        return None if r is None else r.point
    if forms[0] == "on_axis_at":
        if not schema.check_keys(spec, OnAxisAt.keys, where, d):
            return None
        if axis_line is None:
            d.error("E305", where, "on_axis_at 需要一条关节轴线，这里没有", "先给关节写 axis（要能定出轴线上的点）")
            return None
        r = anchors.resolve_anchor(spec["on_axis_at"], ctx, f"{where}.on_axis_at", default_part)
        return None if r is None else axis_line.closest_point(r.point)
    if not schema.check_keys(spec, Centroid.keys, where, d):
        return None
    if spec["from"] != "centroid":
        d.error("E108", f"{where}.from", f"未知的取法 {spec['from']!r}", candidates=["centroid"])
        return None
    of, w = spec["of"], f"{where}.of"
    if "parts" not in of:
        r = anchors.resolve_anchor(of, ctx, w, default_part)
        return None if r is None else r.point
    if "part" in of:
        d.error("E111", w, "part 和 parts 只能写一个")
        return None
    kind = anchors.anchor_kind({k: v for k, v in of.items() if k != "parts"}, ctx, w)   # parts 只在这里合法
    if kind is None:
        return None
    parts = of["parts"]
    if not isinstance(parts, list) or not parts:
        d.error("E111", f"{w}.parts", "parts 要写成非空的零件名列表", "例如 parts = [\"轮*\"]")
        return None
    pats = [parse_pattern(v, f"{w}.parts[{n}]", d) for n, v in enumerate(parts)]
    if None in pats:
        return None
    targets = ctx.find_all(pats, f"{w}.parts")
    if not targets:
        return None                                   # E201 已由上下文报
    pts = [anchors.resolve_on_target(kind, of, ctx, w, t) for t in targets]
    if None in pts:
        return None
    return tuple(sum(p.point[k] for p in pts) / len(pts) for k in range(3))

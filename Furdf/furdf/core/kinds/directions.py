from __future__ import annotations

from typing import TYPE_CHECKING

from .. import schema, vec
from ..names import PartPattern, parse_pattern
from ..schema import Key, Kind
from ..vec import Vec
from . import anchors

if TYPE_CHECKING:
    from . import ResolveContext

EPS = 1e-6


class Direction(Kind):
    category = "direction"


@schema.register
class DesignAxis(Direction):
    name = "design_axis"
    doc = "一个词：up / down / front / back / left / right 按 [robot] 的 front、up 解释；+X -X +Y -Y +Z -Z 是设计坐标轴。"
    example = 'z = "up"'


@schema.register
class VectorDir(Direction):
    name = "vector"
    keys = (Key("vector", "vec3", required=True, doc="设计坐标里的方向，自动归一化"),)
    doc = "直接给设计坐标里的方向。"
    example = 'axis = { vector = [0, 0.5, 0.866] }'


@schema.register
class AnchorAxis(Direction):
    name = "anchor_axis"
    keys = (Key("sense", "str", doc="outward：从零件包围盒中心指向锚点那一侧；inward 相反"), Key("direction", "any", doc="和这个方向同侧为正"))
    doc = "锚点的轴：圆柱轴线、平面法向、包围盒某个面的法向。圆柱轴线不分正负，当坐标轴用时必须写 sense 或 direction。"
    example = 'x = { feature = "largest_cylinder", sense = "outward" }'


@schema.register
class Toward(Direction):
    name = "toward"
    keys = (Key("toward", "table", required=True, doc="一个锚点；不写 feature 就是 bbox_center"),)
    doc = "从正在定的坐标系原点指向另一个零件。"
    example = 'x = { toward = { part = "镜头" } }'


@schema.register
class AwayFrom(Direction):
    name = "away_from"
    keys = (Key("away_from", "table", required=True, doc="一个锚点；不写 feature 就是 bbox_center"),)
    doc = "从正在定的坐标系原点背离另一个零件。"
    example = 'x = { away_from = { part = "接插件" } }'


@schema.register
class NearestOwnAxis(Direction):
    name = "nearest_own_axis"
    keys = (Key("nearest_own_axis", "any", required=True, doc="一个方向写法"), Key("part", "pattern"))
    doc = "零件自身的 ±x ±y ±z 里最接近给定方向的那根。"
    example = 'z = { nearest_own_axis = "up" }'
    valid_on_mirrored = False


def has_explicit_sign(spec: str | dict) -> bool:
    return isinstance(spec, str) or any(k in spec for k in ("vector", "direction", "sense"))


def _simple(spec: str | dict, ctx: ResolveContext, where: str) -> Vec | None:
    """字符串或 { vector }。"""
    d = ctx.diags
    if isinstance(spec, str):
        v, words = anchors.word_direction(spec, ctx)
        if v is None:
            d.error("E108", where, f"未知的方向 {spec!r}", candidates=words)
        return v
    if not schema.check_keys(spec, VectorDir.keys, where, d):
        return None
    if vec.length(spec["vector"]) < EPS:
        d.error("E304", f"{where}.vector", "方向是零向量")
        return None
    return vec.norm(tuple(float(x) for x in spec["vector"]))


def _anchor_axis(spec: dict, ctx: ResolveContext, where: str, default_part: PartPattern | None, need_sign: bool) -> tuple[Vec, Vec] | None:
    d = ctx.diags
    rest = {k: v for k, v in spec.items() if k not in ("sense", "direction")}
    sense, hint = spec.get("sense"), spec.get("direction")
    if sense is not None and hint is not None:
        d.error("E111", where, "sense 和 direction 只能写一个")
        return None
    if sense not in (None, "outward", "inward"):
        d.error("E108", f"{where}.sense", f"未知的 sense {sense!r}", candidates=["outward", "inward"])
        return None
    r = anchors.resolve_anchor(rest, ctx, where, default_part)
    if r is None:
        return None
    if r.axis is None:
        d.error("E108", f"{where}.feature", f"锚点 {spec['feature']} 没有方向", candidates=["cylinder", "largest_cylinder", "plane", "largest_plane", "bbox_center + bbox_face"])
        return None
    axis = r.axis
    if sense is not None:
        s = vec.dot(axis, vec.sub(r.point, r.center))
        if abs(s) < EPS:
            d.error("E304", f"{where}.sense", "锚点就在零件包围盒中心的正侧面，outward / inward 定不出来", "圆柱可以加 at = \"front\"，或改用 direction")
            return None
        if (s < 0) != (sense == "inward"):
            axis = vec.mul(axis, -1.0)
    elif hint is not None:
        h = _simple(hint, ctx, f"{where}.direction") if isinstance(hint, (str, dict)) else None
        if h is None:
            if not isinstance(hint, (str, dict)):
                d.error("E111", f"{where}.direction", "direction 要写方向词或 { vector = [...] }")
            return None
        s = vec.dot(axis, h)
        if abs(s) < EPS:
            d.error("E304", f"{where}.direction", "轴和 direction 垂直，定不出正负")
            return None
        if s < 0:
            axis = vec.mul(axis, -1.0)
    elif need_sign and spec["feature"] in ("cylinder", "largest_cylinder"):
        d.error("E304", where, "圆柱轴线不分正负，当坐标轴用时定不出朝哪边", "加 sense = \"outward\" / \"inward\"，或 direction = \"up\" 这样的方向")
        return None
    return axis, r.point


def resolve_direction(spec: str | dict, ctx: ResolveContext, where: str, default_part: PartPattern | None = None, at: Vec | None = None) -> Vec | None:
    d = ctx.diags
    if isinstance(spec, str) or (isinstance(spec, dict) and "vector" in spec):
        return _simple(spec, ctx, where)
    if not isinstance(spec, dict):
        d.error("E111", where, "方向要写成一个词或内联表")
        return None
    if "feature" in spec:
        r = _anchor_axis(spec, ctx, where, default_part, need_sign=True)
        return None if r is None else r[0]
    for key, sign, cls in (("toward", 1.0, Toward), ("away_from", -1.0, AwayFrom)):
        if key in spec:
            if not schema.check_keys(spec, cls.keys, where, d):
                return None
            if at is None:
                d.error("E304", where, f"这里没有出发点，不能用 {key}")
                return None
            a = spec[key] if "feature" in spec[key] else dict(spec[key], feature="bbox_center")
            r = anchors.resolve_anchor(a, ctx, f"{where}.{key}", None)
            if r is None:
                return None
            v = vec.sub(r.point, at)
            if vec.length(v) < EPS:
                d.error("E304", where, "目标就在出发点上，定不出方向")
                return None
            return vec.mul(vec.norm(v), sign)
    if "nearest_own_axis" in spec:
        if not schema.check_keys(spec, NearestOwnAxis.keys, where, d):
            return None
        pattern = parse_pattern(spec["part"], f"{where}.part", d) if "part" in spec else default_part
        if pattern is None:
            if "part" not in spec:
                d.error("E110", f"{where}.part", "缺少必填的键 part")
            return None
        target = ctx.find_one(pattern, f"{where}.part")
        if target is None:
            return None
        if ctx.structure.instances[target.instance].mirrored:
            d.error("E303", where, "nearest_own_axis 不能用在镜像零件上（它自身的三根轴是左手系）", "改用圆柱轴线、平面法向或 toward / away_from")
            return None
        want = resolve_direction(spec["nearest_own_axis"], ctx, f"{where}.nearest_own_axis", default_part, at)
        if want is None:
            return None
        f = ctx.structure.frame(target.instance)
        cands = sorted(((vec.dot(vec.mul(a, s), want), n, vec.mul(a, s)) for a, name in ((f.x, "x"), (f.y, "y"), (f.z, "z")) for s, n in ((1.0, "+" + name), (-1.0, "-" + name))), reverse=True)
        if cands[0][0] - cands[1][0] < EPS:
            d.error("E302", where, "给的方向正好在两根自身轴中间，挑不出最近的", candidates=[cands[0][1], cands[1][1]])
            return None
        return cands[0][2]
    d.error("E108", where, "看不出是哪种轴向写法", candidates=[k.example for k in schema.kinds("direction").values()])
    return None


def resolve_axis_line(spec: str | dict, ctx: ResolveContext, where: str) -> tuple[Vec, Vec | None] | None:
    d = ctx.diags
    if isinstance(spec, str) or (isinstance(spec, dict) and "vector" in spec):
        v = _simple(spec, ctx, where)
        return None if v is None else (v, None)
    if isinstance(spec, dict) and "feature" in spec:
        return _anchor_axis(spec, ctx, where, None, need_sign=False)
    d.error("E108", where, "关节轴只能写方向词、{ vector = [...] } 或带 feature 的锚点表")
    return None

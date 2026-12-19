from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

from .. import schema, vec
from ..names import PartPattern, parse_pattern
from ..schema import Key, Kind
from ..structure import TIE_TOL, Cylinder, Plane, Target
from ..vec import Frame, Vec

if TYPE_CHECKING:
    from . import ResolveContext

RADIUS_TOL_MM = 0.05
FACING_TOL_DEG = 5.0
DESIGN_AXES: dict[str, Vec] = {"+X": (1.0, 0.0, 0.0), "-X": (-1.0, 0.0, 0.0), "+Y": (0.0, 1.0, 0.0), "-Y": (0.0, -1.0, 0.0), "+Z": (0.0, 0.0, 1.0), "-Z": (0.0, 0.0, -1.0)}


def word_direction(word: str, ctx: ResolveContext) -> tuple[Vec | None, list[str]]:
    left = vec.cross(ctx.up, ctx.front)
    words = {"up": ctx.up, "down": vec.mul(ctx.up, -1.0), "front": ctx.front, "back": vec.mul(ctx.front, -1.0), "left": left, "right": vec.mul(left, -1.0)}
    words.update(DESIGN_AXES)
    return words.get(word), list(words)


@dataclass(frozen=True)
class AnchorResult:
    point: Vec
    axis: Vec | None
    frame: Frame | None
    target: Target | None
    mirrored: bool
    center: Vec | None


_PART = Key("part", "pattern", doc="哪个零件；传感器里可以不写，默认是传感器的 part")


class Anchor(Kind):
    category = "anchor"
    needs_part = True

    def resolve_target(self, spec: dict, ctx: ResolveContext, where: str, target: Target | None) -> AnchorResult | None:
        raise NotImplementedError


def _fmt(p: Vec) -> str:
    return "(" + ", ".join(f"{v:.2f}" for v in p) + ")"


@schema.register
class PartOrigin(Anchor):
    name = "part_origin"
    keys = (_PART,)
    doc = "零件的 CAD 原点和它自身的三根轴。"
    example = 'origin = { feature = "part_origin", part = "法兰*" }'
    valid_on_mirrored = False

    def resolve_target(self, spec: dict, ctx: ResolveContext, where: str, target: Target | None) -> AnchorResult | None:
        s = ctx.structure
        f = s.frame(target.instance)
        return AnchorResult(f.origin, None, f, target, False, s.bbox_center(target))


_FACES = {"+x": (0, 1.0), "-x": (0, -1.0), "+y": (1, 1.0), "-y": (1, -1.0), "+z": (2, 1.0), "-z": (2, -1.0)}


@schema.register
class BBoxCenter(Anchor):
    name = "bbox_center"
    keys = (_PART, Key("bbox_face", "str", doc="+x -x +y -y +z -z：取包围盒这个面的中心，面按零件自身的轴"),
            Key("bbox_about", "str", doc="largest_cylinder：包围盒按最大圆柱的轴线对称量（沿轴方向不变，另两根轴取轴线到两侧较近的一边），用来排除只伸向一侧的接插件"))
    doc = "零件（含子树）全部实体在零件自身坐标里的包围盒中心。"
    example = 'origin = { feature = "bbox_center", part = "底板" }'

    def resolve_target(self, spec: dict, ctx: ResolveContext, where: str, target: Target | None) -> AnchorResult | None:
        s = ctx.structure
        bb = s.local_bbox(target)
        if bb is None:
            ctx.diags.error("E301", where, "这个零件没有实体，取不了包围盒")
            return None
        m = s.instances[target.instance].transform
        center = s.bbox_center(target)
        about = spec.get("bbox_about")
        if about is not None:
            if about != "largest_cylinder":
                ctx.diags.error("E108", f"{where}.bbox_about", f"未知的对称依据 {about!r}", candidates=["largest_cylinder"])
                return None
            bb, problem = s.bbox_about_cylinder(target)
            if bb is None:
                kind, text = problem
                code = {"none": "E301", "tie": "E302"}.get(kind, "E304")
                ctx.diags.error(code, f"{where}.bbox_about", f"bbox_about 取不了：{text}", "去掉 bbox_about，或用 part = { name = ..., body = ... } 指到外壳那个实体")
                return None
            center = vec.mat4_apply(m, tuple((bb[0][i] + bb[1][i]) / 2 for i in range(3)))
        face = spec.get("bbox_face")
        if face is None:
            return AnchorResult(center, None, None, target, False, center)
        if face not in _FACES:
            ctx.diags.error("E108", f"{where}.bbox_face", f"未知的面 {face!r}", candidates=list(_FACES))
            return None
        k, sign = _FACES[face]
        local = [(bb[0][i] + bb[1][i]) / 2 for i in range(3)]
        local[k] = bb[1][k] if sign > 0 else bb[0][k]
        n = [0.0, 0.0, 0.0]
        n[k] = sign
        return AnchorResult(vec.mat4_apply(m, tuple(local)), vec.norm(vec.mat4_rotate(m, tuple(n))), None, target, False, center)


def _cyl_text(c: Cylinder) -> str:
    mid = vec.add(c.origin, vec.mul(c.axis, (c.t_min + c.t_max) / 2))
    return f"半径 {c.radius:.2f} mm，长 {c.t_max - c.t_min:.2f} mm，中心 {_fmt(mid)}"


_AT = ("center", "end_a", "end_b", "front")


class _CylBase(Anchor):
    keys = (_PART, Key("radius", "float", unit="length", doc="只留半径在 ±0.05 mm 内的"), Key("pick", "str", doc="largest：取半径最大的"),
            Key("at", "str", default="center", doc="center / end_a / end_b / front"))
    largest = False

    def resolve_target(self, spec: dict, ctx: ResolveContext, where: str, target: Target | None) -> AnchorResult | None:
        d, s = ctx.diags, ctx.structure
        at = spec.get("at", "center")
        if at not in _AT:
            d.error("E108", f"{where}.at", f"未知的取点位置 {at!r}", candidates=list(_AT))
            return None
        pick = spec.get("pick")
        if pick not in (None, "largest"):
            d.error("E108", f"{where}.pick", f"未知的挑法 {pick!r}", candidates=["largest"])
            return None
        n0 = len(d.items)
        radius = schema.read_length(spec, "radius", where, d)
        if len(d.items) != n0:
            return None
        every = sorted(s.cylinders(target), key=lambda c: -c.radius)
        cands = [c for c in every if radius is None or abs(c.radius - radius) <= RADIUS_TOL_MM]
        if not cands:
            d.error("E301", where, "这个零件上没有符合条件的圆柱面", "核对 radius_mm；零件上有的圆柱面见候选", [_cyl_text(c) for c in every])
            return None
        if self.largest or pick == "largest":
            cands = [c for c in cands if cands[0].radius - c.radius < TIE_TOL]
        if len(cands) > 1:
            d.error("E302", where, f"有 {len(cands)} 个圆柱面符合条件，定不出用哪个", "加 radius_mm，或用 part = { name = ..., body = ... } 指到实体", [_cyl_text(c) for c in cands])
            return None
        c = cands[0]
        center = s.bbox_center(target)
        ends = {"end_a": vec.add(c.origin, vec.mul(c.axis, c.t_min)), "end_b": vec.add(c.origin, vec.mul(c.axis, c.t_max))}
        if at == "center":
            point = vec.add(c.origin, vec.mul(c.axis, (c.t_min + c.t_max) / 2))
        elif at == "front":
            da, db = (vec.length(vec.sub(ends[k], center)) for k in ("end_a", "end_b"))
            if abs(da - db) < 1e-6:
                d.error("E302", f"{where}.at", "圆柱两端离零件包围盒中心一样远，front 定不出来", "改写 end_a 或 end_b")
                return None
            point = ends["end_a"] if da > db else ends["end_b"]
        else:
            point = ends[at]
        return AnchorResult(point, c.axis, None, target, False, center)


@schema.register
class CylinderAnchor(_CylBase):
    name = "cylinder"
    doc = "零件上的一个圆柱面（同轴同半径的先合并）：给出轴线方向和轴线上的一点。条件筛完必须只剩一个。"
    example = 'axis = { feature = "cylinder", part = "轴承*", radius_mm = 12.5, direction = "up" }'


@schema.register
class LargestCylinder(_CylBase):
    name = "largest_cylinder"
    largest = True
    doc = "符合条件的圆柱面里半径最大的那个；并列最大（半径差不到 0.01 mm）算歧义。"
    example = 'axis = { feature = "largest_cylinder", part = "轴承*" }'


def _plane_text(p: Plane) -> str:
    return f"面积 {p.area:.1f} mm²，法向 {_fmt(p.normal)}，中心 {_fmt(p.origin)}"


class _PlaneBase(Anchor):
    keys = (_PART, Key("facing", "str", doc="只留法向和这个方向夹角在 5° 内的面：up / front / +X 等"))
    largest = False

    def resolve_target(self, spec: dict, ctx: ResolveContext, where: str, target: Target | None) -> AnchorResult | None:
        d, s = ctx.diags, ctx.structure
        every = sorted(s.planes(target), key=lambda p: -p.area)
        cands = every
        if "facing" in spec:
            want, words = word_direction(spec["facing"], ctx)
            if want is None:
                d.error("E108", f"{where}.facing", f"未知的方向 {spec['facing']!r}", candidates=words)
                return None
            cands = [p for p in every if vec.angle_deg(p.normal, want) <= FACING_TOL_DEG]
        if not cands:
            d.error("E301", where, "这个零件上没有符合条件的平面", candidates=[_plane_text(p) for p in every])
            return None
        if self.largest:
            cands = [p for p in cands if cands[0].area - p.area < TIE_TOL]
        if len(cands) > 1:
            d.error("E302", where, f"有 {len(cands)} 个平面符合条件，定不出用哪个", "加 facing，或用 part = { name = ..., body = ... } 指到实体", [_plane_text(p) for p in cands])
            return None
        p = cands[0]
        return AnchorResult(p.origin, p.normal, None, target, False, s.bbox_center(target))


@schema.register
class PlaneAnchor(_PlaneBase):
    name = "plane"
    doc = "零件上的一个平面：给出面心和朝外的法向。条件筛完必须只剩一个。"
    example = 'origin = { feature = "plane", part = "安装板", facing = "up" }'


@schema.register
class LargestPlane(_PlaneBase):
    name = "largest_plane"
    largest = True
    doc = "符合条件的平面里面积最大的那个；并列最大算歧义。"
    example = 'z = { feature = "largest_plane", part = "安装板", facing = "up" }'


@schema.register
class PointAnchor(Anchor):
    name = "point"
    needs_part = False
    keys = (Key("xyz", "vec3", unit="length", required=True, doc="设计坐标里的一个点"),)
    doc = "直接给设计坐标里的一个点。"
    example = 'origin = { feature = "point", xyz_mm = [0, 120.5, 300] }'

    def resolve_target(self, spec: dict, ctx: ResolveContext, where: str, target: Target | None) -> AnchorResult | None:
        p = schema.read_vec_length(spec, "xyz", where, ctx.diags, required=True)
        return None if p is None else AnchorResult(p, None, None, None, False, None)


def anchor_kind(spec: object, ctx: ResolveContext, where: str) -> Anchor | None:
    """查 feature、查键。返回登记的类的实例或 None。"""
    if not isinstance(spec, dict):
        ctx.diags.error("E111", where, "锚点要写成内联表")
        return None
    if "feature" not in spec:
        ctx.diags.error("E110", f"{where}.feature", "缺少必填的键 feature", candidates=list(schema.kinds("anchor")))
        return None
    cls = schema.get_kind("anchor", spec["feature"]) if isinstance(spec["feature"], str) else None
    if cls is None:
        ctx.diags.error("E108", f"{where}.feature", f"未知的锚点 {spec['feature']!r}", candidates=list(schema.kinds("anchor")))
        return None
    if not schema.check_keys(spec, cls.keys, where, ctx.diags, extra=("feature",)):
        return None
    return cls()


def resolve_on_target(kind: Anchor, spec: dict, ctx: ResolveContext, where: str, target: Target | None) -> AnchorResult | None:
    mirrored = target is not None and ctx.structure.instances[target.instance].mirrored
    if mirrored and not kind.valid_on_mirrored:
        ctx.diags.error("E303", where, f"{kind.name} 不能用在镜像零件上（它自身的三根轴是左手系）", "改用 bbox_center、圆柱或平面这类点线锚点")
        return None
    r = kind.resolve_target(spec, ctx, where, target)
    if r is None or not mirrored:
        return r
    ctx.diags.info("I302", where, f"镜像零件上用了点线类锚点 {kind.name}")
    return AnchorResult(r.point, r.axis, r.frame, r.target, True, r.center)


def resolve_anchor(spec: object, ctx: ResolveContext, where: str, default_part: PartPattern | None = None) -> AnchorResult | None:
    kind = anchor_kind(spec, ctx, where)
    if kind is None:
        return None
    if not kind.needs_part:
        return kind.resolve_target(spec, ctx, where, None)
    pattern = default_part
    if "part" in spec:
        pattern = parse_pattern(spec["part"], f"{where}.part", ctx.diags)
        if pattern is None:
            return None
    if pattern is None:
        ctx.diags.error("E110", f"{where}.part", "缺少必填的键 part")
        return None
    target = ctx.find_one(pattern, f"{where}.part")
    if target is None:
        return None
    return resolve_on_target(kind, spec, ctx, where, target)

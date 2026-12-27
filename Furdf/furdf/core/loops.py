"""闭环运动学约束（[[loop]]）语义校验与局部锚点/轴向换算。纯标准库。"""
from __future__ import annotations

from collections.abc import Collection, Mapping, Sequence
from typing import TYPE_CHECKING

from . import schema, vec
from .config import FOOTPRINT_LINK, Config
from .diag import Diagnostics
from .kinds.directions import resolve_axis_line, resolve_direction
from .kinds.origins import resolve_origin
from .model import LinkModel, LoopModel
from .names import similar
from .schema import LOOP_KINDS, Key
from .vec import Line, Vec

if TYPE_CHECKING:
    from .kinds import ResolveContext

MM_TO_M = 0.001
_POINT_KEYS = (Key("point", "vec3", unit="length", required=True),)


def _clean_vec(v: Vec) -> Vec:
    return (
        0.0 if v[0] == 0.0 else float(v[0]),
        0.0 if v[1] == 0.0 else float(v[1]),
        0.0 if v[2] == 0.0 else float(v[2]),
    )


def _resolve_loop_anchor(spec: object, ctx: ResolveContext, where: str, axis_line: Line | None) -> Vec | None:
    if not isinstance(spec, dict):
        ctx.diags.error("E111", where, "闭合锚点要写成内联表")
        return None
    if not any(k in spec for k in ("feature", "on_axis_at", "from")) and any(k == "point" or k.startswith("point_") for k in spec):
        n0 = len(ctx.diags.items)
        schema.check_keys(spec, _POINT_KEYS, where, ctx.diags)
        pt = schema.read_vec_length(spec, "point", where, ctx.diags, required=True)
        return None if (pt is None or len(ctx.diags.items) != n0) else _clean_vec(pt)
    pt = resolve_origin(spec, ctx, where, axis_line=axis_line)
    return None if pt is None else _clean_vec(pt)


def _resolve_loop_axis(spec: object, ctx: ResolveContext, where: str) -> tuple[Vec | None, Line | None, bool]:
    if isinstance(spec, str) or (isinstance(spec, dict) and ("vector" in spec or "feature" in spec)):
        res = resolve_axis_line(spec, ctx, where)
        if res is None:
            return None, None, False
        a = _clean_vec(vec.norm(res[0]))
        line = Line(res[1], a) if res[1] is not None else None
        return a, line, False
    return None, None, True


def _check_loop_link(link: str, where: str, known: set[str], site_names: Collection[str],
                     cands: list[str], diags: Diagnostics) -> bool:
    if link == FOOTPRINT_LINK:
        diags.error("E108", where, f"闭合约束不能连接 {FOOTPRINT_LINK}：它是自动生成的地面投影坐标系，没有实体",
                    "改写实际的刚体 link（如 [base].link）", candidates=cands[:10])
        return False
    if link in site_names:
        diags.error("E108", where, f"闭合约束不能连接感应点 [[site]]（{link}）",
                    "请改写它挂载的实际刚体 link", candidates=cands[:10])
        return False
    if link not in known:
        diags.error("E301", where, f"闭合约束引用了不存在的 link：{link}",
                    "检查 link 名拼写", candidates=similar(link, cands) or cands[:10])
        return False
    return True


def resolve_loops(config: Config, link_names: Sequence[str], site_names: Collection[str],
                  link_models: Mapping[str, LinkModel], ctx: ResolveContext, diags: Diagnostics) -> list[LoopModel]:
    if not config.loops:
        return []
    cands = [n for n in link_names if n != FOOTPRINT_LINK and n not in site_names]
    known = set(cands)
    out: list[LoopModel] = []
    seen_names: dict[str, str] = {}
    for idx, lp in enumerate(config.loops):
        name = lp.name or f"loop_{idx + 1}"
        w = lp.where or f"loop[{name}]"
        if name.lower() in seen_names:
            diags.error("E109", f"{w}.name", f"闭合约束名字 {name} 和 {seen_names[name.lower()]} 重复（不区分大小写）",
                        "给每条 [[loop]] 起不同的名字")
            continue
        seen_names[name.lower()] = w
        if lp.kind not in LOOP_KINDS:
            diags.error("E108", f"{w}.kind", f"未知的闭合约束类型 {lp.kind!r}", candidates=list(LOOP_KINDS))
            continue

        ok1 = isinstance(lp.link1, str) and bool(lp.link1) and _check_loop_link(lp.link1, f"{w}.link1", known, site_names, cands, diags)
        ok2 = isinstance(lp.link2, str) and bool(lp.link2) and _check_loop_link(lp.link2, f"{w}.link2", known, site_names, cands, diags)
        if isinstance(lp.link1, str) and lp.link1 and lp.link1 == lp.link2:
            diags.error("E108", w, f"闭合约束的两端不能是同一个 link：{lp.link1!r}")
            ok1 = ok2 = False

        axis_cad: Vec | None = None
        axis_line: Line | None = None
        needs_at = False
        if lp.kind == "hinge":
            if lp.axis is None:
                diags.error("E110", f"{w}.axis", 'kind = "hinge" 的闭合约束必须写 axis（铰链轴向）')
            else:
                axis_cad, axis_line, needs_at = _resolve_loop_axis(lp.axis, ctx, f"{w}.axis")
        elif lp.axis is not None:
            diags.error("E108", f"{w}.axis", f"kind = {lp.kind!r} 的闭合约束不能写 axis", '只有 kind = "hinge" 才能写 axis')
            ok1 = False

        anchor1_mm = _resolve_loop_anchor(lp.anchor, ctx, f"{w}.anchor", axis_line)
        anchor2_mm = anchor1_mm if lp.anchor2 is None else _resolve_loop_anchor(lp.anchor2, ctx, f"{w}.anchor2", axis_line)
        if needs_at and anchor1_mm is not None and lp.axis is not None:
            d_vec = resolve_direction(lp.axis, ctx, f"{w}.axis", at=anchor1_mm)
            axis_cad = None if d_vec is None else _clean_vec(vec.norm(d_vec))

        if not (ok1 and ok2) or anchor1_mm is None or anchor2_mm is None or (lp.kind == "hinge" and axis_cad is None):
            continue
        lm1, lm2 = link_models.get(lp.link1), link_models.get(lp.link2)
        if lm1 is None or lm2 is None:
            continue

        a1_local_mm = lm1.cad_frame.inverse().point(anchor1_mm)
        a2_local_mm = lm2.cad_frame.inverse().point(anchor2_mm)
        local_anchor1_m = _clean_vec((a1_local_mm[0] * MM_TO_M, a1_local_mm[1] * MM_TO_M, a1_local_mm[2] * MM_TO_M))
        local_anchor2_m = _clean_vec((a2_local_mm[0] * MM_TO_M, a2_local_mm[1] * MM_TO_M, a2_local_mm[2] * MM_TO_M))
        local_axis1: Vec | None = None
        local_axis2: Vec | None = None
        if axis_cad is not None:
            local_axis1 = _clean_vec(vec.norm(lm1.cad_frame.inverse().direction(axis_cad)))
            local_axis2 = _clean_vec(vec.norm(lm2.cad_frame.inverse().direction(axis_cad)))
        out.append(LoopModel(
            name=name,
            kind=lp.kind,
            link1=lp.link1,
            link2=lp.link2,
            anchor1_mm=anchor1_mm,
            anchor2_mm=anchor2_mm,
            local_anchor1_m=local_anchor1_m,
            local_anchor2_m=local_anchor2_m,
            axis_cad=axis_cad,
            local_axis1=local_axis1,
            local_axis2=local_axis2,
            solref=lp.solref,
        ))
    return out

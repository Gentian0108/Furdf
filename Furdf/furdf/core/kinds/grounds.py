from __future__ import annotations

from dataclasses import dataclass

from .. import schema
from ..diag import Diagnostics
from ..names import PartPattern, parse_pattern
from ..schema import Key, Kind
from ..vec import Vec


@dataclass(frozen=True)
class GroundSpec:
    kind: str  # "lowest_point" | "lowest_of" | "height" | "none"
    patterns: tuple[PartPattern, ...]
    height_mm: float | None


class Ground(Kind):
    category = "ground"


@schema.register
class LowestPoint(Ground):
    name = "lowest_point"
    doc = "全机最低点（构建时从网格量）。"
    example = 'ground = "lowest_point"'


@schema.register
class LowestOf(Ground):
    name = "lowest_of"
    keys = (Key("lowest_of", "patterns", required=True, doc="只看这些零件的最低点"),)
    doc = "指定零件的最低点。"
    example = 'ground = { lowest_of = ["轮*"] }'


@schema.register
class Height(Ground):
    name = "height"
    keys = (Key("height", "float", unit="length", required=True, doc="地面在 up 方向上的高度（设计坐标原点为 0）"),)
    doc = "直接给地面高度。"
    example = 'ground = { height_mm = -16.9 }'


@schema.register
class NoGround(Ground):
    name = "none"
    doc = "不着地：没有地面，也不能开 footprint。"
    example = 'ground = "none"'


_KEYS = LowestOf.keys + Height.keys


def parse_ground(value: str | dict, where: str, diags: Diagnostics) -> GroundSpec | None:
    if isinstance(value, str):
        if value in ("lowest_point", "none"):
            return GroundSpec(value, (), None)
        diags.error("E108", where, f"未知的地面取法 {value!r}", candidates=["lowest_point", "none", "{ lowest_of = [...] }", "{ height_mm = ... }"])
        return None
    if not isinstance(value, dict):
        diags.error("E111", where, "ground 要写成一个词或内联表")
        return None
    loose = tuple(Key(k.name, k.type, k.unit) for k in _KEYS)
    if not schema.check_keys(value, loose, where, diags):
        return None
    has_h = any(k.startswith("height") for k in value)
    if "lowest_of" in value and has_h:
        diags.error("E111", where, "lowest_of 和 height 只能写一个")
        return None
    if "lowest_of" in value:
        if not value["lowest_of"]:
            diags.error("E111", f"{where}.lowest_of", "lowest_of 不能是空列表")
            return None
        pats = [parse_pattern(v, f"{where}.lowest_of[{n}]", diags) for n, v in enumerate(value["lowest_of"])]
        return None if None in pats else GroundSpec("lowest_of", tuple(pats), None)
    if has_h:
        h = schema.read_length(value, "height", where, diags, required=True)
        return None if h is None else GroundSpec("height", (), h)
    diags.error("E108", where, "看不出是哪种地面取法", candidates=["lowest_point", "none", "{ lowest_of = [...] }", "{ height_mm = ... }"])
    return None


def ground_height(spec: GroundSpec, ground_lowest_mm: float | None, up: Vec) -> float | None:
    if spec.kind == "none":
        return None
    if spec.kind == "height":
        return spec.height_mm
    return ground_lowest_mm

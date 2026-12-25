from __future__ import annotations

import math
from dataclasses import dataclass

from .. import schema, vec
from ..diag import Diagnostics
from ..schema import Key, Kind
from ..vec import Frame, Vec

PLACEHOLDER_EFFORT = 100.0
PLACEHOLDER_VELOCITY_ANGLE = math.pi
PLACEHOLDER_VELOCITY_LENGTH = 1000.0
ZERO_LIMIT_EPS = 1e-9  # 读数和限位在内部都是弧度或 mm；比这还小的差是换算的浮点误差


@dataclass(frozen=True)
class Limit:
    lower: float
    upper: float
    effort: float
    velocity: float
    placeholder: bool


@dataclass(frozen=True)
class Mimic:
    joint: str
    multiplier: float
    offset: float


class JointType(Kind):
    category = "joint_type"
    urdf_type = ""
    needs = "none"
    limit_required = False
    motor_ok: bool = False          # 能不能写 motor（电机型号）
    unit = ""
    dof = ""

    def _limit_keys(self) -> tuple[Key, ...]:
        return (Key("lower", "float", unit=self.unit, required=True), Key("upper", "float", unit=self.unit, required=True),
                Key("effort", "float"), Key("velocity", "float", unit="speed_" + self.unit))

    def read_limit(self, table: dict | None, where: str, diags: Diagnostics, motor: bool = False) -> Limit | None:
        if not self.limit_required:
            if table is not None:
                diags.error("E111", where, f"{self.name} 关节没有限位，不能写 limit", "要限位请把 type 改成 revolute" + ("；要写最大力矩和转速，用 motor" if self.motor_ok else ""))
            return None
        if table is None:
            diags.error("E107", where, f"{self.name} 关节必须写限位", "URDF 规定转动和滑动关节要有上下限；轮子这类不限圈数的用 continuous")
            return None
        n0 = len(diags.items)
        schema.check_keys(table, self._limit_keys(), where, diags)
        lower = schema.read_unit(table, "lower", self.unit, where, diags, required=True)
        upper = schema.read_unit(table, "upper", self.unit, where, diags, required=True)
        default_v = PLACEHOLDER_VELOCITY_ANGLE if self.unit == "angle" else PLACEHOLDER_VELOCITY_LENGTH
        velocity = schema.read_unit(table, "velocity", "speed_" + self.unit, where, diags)
        effort = table.get("effort")
        if len(diags.items) != n0:
            return None
        if lower > upper:
            diags.error("E111", where, "下限比上限大")
            return None
        if (effort is not None and effort <= 0) or (velocity is not None and velocity <= 0):
            diags.error("E111", where, "最大力和最大速度必须大于 0")
            return None
        placeholder = effort is None or velocity is None
        if placeholder and not motor:     # 写了 motor 的关节缺的值由型号补
            diags.warn("W702", where, "最大力或最大速度没写，URDF 里用了占位值", "需要真实值时写 effort 和 velocity")
        return Limit(lower, upper, PLACEHOLDER_EFFORT if effort is None else float(effort), default_v if velocity is None else velocity, placeholder)

    def read_zero_offset(self, table: dict, where: str, diags: Diagnostics) -> float:
        if not self.unit:
            for k in table:
                if k.startswith("zero_offset"):
                    diags.error("E111", f"{where}.{k}", "fixed 关节没有读数，不能写零位")
            return 0.0
        v = schema.read_unit(table, "zero_offset", self.unit, where, diags, default=0.0)
        return 0.0 if v is None else v

    def read_dynamics(self, table: dict, where: str, diags: Diagnostics) -> tuple[float | None, float | None]:
        out: list[float | None] = [None, None]
        for i, k in enumerate(("damping", "friction")):
            if k not in table:
                continue
            v = table[k]
            loc = f"{where}.{k}"
            if not self.unit:
                if schema.is_number(v):
                    diags.error("E111", loc, f"fixed 关节没有自由度，不能写 {k}")
                elif not any(x.code == "E111" and x.where == loc for x in diags.items):
                    diags.error("E111", loc, f"{k} 要写数字，现在是 {v!r}")
                continue
            if not schema.is_number(v):
                if not any(x.code == "E111" and x.where == loc for x in diags.items):
                    diags.error("E111", loc, f"{k} 要写数字，现在是 {v!r}")
                continue
            if v < 0:
                diags.error("E111", loc, f"{k} 不能小于 0")
                continue
            out[i] = float(v)
        return out[0], out[1]

    def check_zero_in_limit(self, table: dict, zero: float, limit: Limit | None, where: str, diags: Diagnostics) -> None:
        """写了零位读数、读数却落在限位之外：只警告（读数有测量误差时略超是常事）。没写零位或没有限位不查。"""
        key = next((k for k in table if k.startswith("zero_offset")), None)
        if key is None or limit is None or not self.unit or limit.lower - ZERO_LIMIT_EPS <= zero <= limit.upper + ZERO_LIMIT_EPS:
            return
        k, u = (math.degrees(1.0), "°") if self.unit == "angle" else (1.0, " mm")
        diags.warn("W101", f"{where}.{key}", f"零位读数 {zero * k:.6g}{u} 在这个关节的限位 [{limit.lower * k:.6g}, {limit.upper * k:.6g}]{u} 之外",
                   "核对读数和限位哪个写错了；读数本来就有测量误差、略超一点的可以不管这条")

    def read_mimic(self, table: dict | None, where: str, diags: Diagnostics) -> Mimic | None:
        if table is None:
            return None
        if not self.unit:
            diags.error("E407", where, "fixed 关节不能做 mimic 的从动关节")
            return None
        n0 = len(diags.items)
        schema.check_keys(table, (Key("joint", "str", required=True), Key("multiplier", "float", default=1.0), Key("offset", "float", unit=self.unit)), where, diags)
        offset = schema.read_unit(table, "offset", self.unit, where, diags, default=0.0)
        if len(diags.items) != n0:
            return None
        return Mimic(table["joint"], float(table.get("multiplier", 1.0)), offset)

    def to_internal_multiplier(self, multiplier: float, master: JointType) -> float:
        def f(jt: JointType) -> float:
            return math.pi / 180.0 if jt.unit == "angle" else 1.0

        return multiplier * f(self) / f(master)

    def motion(self, frame: Frame, axis: Vec, q: float) -> Frame:
        if self.dof == "rot":
            return frame.rotated(frame.direction(axis), q)
        if self.dof == "trans":
            return frame.translated(vec.mul(frame.direction(axis), q))
        return frame


@schema.register
class Fixed(JointType):
    name = urdf_type = "fixed"
    doc = "固定连接。"
    example = 'type = "fixed"'


@schema.register
class Revolute(JointType):
    name = urdf_type = "revolute"
    needs, limit_required, unit, dof = "line", True, "angle", "rot"
    motor_ok = True
    doc = "有限位的转动关节：需要一条轴线，限位必填（度）。"
    example = 'limit = { lower_deg = -90, upper_deg = 90, effort = 20, velocity_deg_s = 180 }'


@schema.register
class Continuous(JointType):
    name = urdf_type = "continuous"
    needs, unit, dof = "line", "angle", "rot"
    motor_ok = True
    doc = "不限圈数的转动关节（轮子、云台）：需要一条轴线，没有限位。"
    example = 'type = "continuous"'


@schema.register
class Prismatic(JointType):
    name = urdf_type = "prismatic"
    needs, limit_required, unit, dof = "direction", True, "length", "trans"
    doc = "滑动关节：只需要方向，限位必填（mm）。"
    example = 'limit = { lower_mm = 0, upper_mm = 40, effort = 50, velocity_mm_s = 200 }'

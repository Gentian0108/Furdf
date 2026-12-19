"""由轴和偏移拼装坐标系。"""
from dataclasses import dataclass

from . import vec
from .diag import Diagnostics
from .vec import Frame, Vec

PARALLEL_DEG = 0.1
ADJUST_EPS_DEG = 1e-6
ADJUST_WARN_DEG = 1.0
_ORDER = "xyz"


@dataclass(frozen=True)
class FrameNote:
    kept: str
    adjusted: str | None
    adjust_deg: float
    completed: str | None


def _third(a: str, va: Vec, b: str, vb: Vec) -> tuple[str, Vec]:
    """已知两根正交单位轴，按右手定则补第三根。返回（名字，向量）。"""
    c = next(n for n in _ORDER if n not in (a, b))
    cyc = (_ORDER.index(b) - _ORDER.index(a)) % 3 == 1  # a→b 是 x→y、y→z、z→x 之一
    return c, vec.cross(va, vb) if cyc else vec.cross(vb, va)


def build_frame(origin: Vec, axes: dict[str, Vec], keep: str | None, where: str,
                diags: Diagnostics) -> tuple[Frame, FrameNote] | None:
    names = list(axes)
    if len(names) < 2:
        diags.error("E306", where, f"只给了 {len(names)} 根轴，定不出坐标系", "至少写两根，例如 x 和 z")
        return None
    if keep is not None and keep not in names:
        diags.error("E111", f"{where}.keep", f"keep = {keep!r} 指的轴没有给")
        return None
    unit: dict[str, Vec] = {}
    for n in names:
        if vec.length(axes[n]) < 1e-9:
            diags.error("E304", f"{where}.{n}", f"{n} 轴是零向量")
            return None
        unit[n] = vec.norm(axes[n])
    k = keep or names[0]
    a = next(n for n in names if n != k)
    ang = vec.angle_deg(unit[k], unit[a])
    if min(ang, 180.0 - ang) < PARALLEL_DEG:
        diags.error("E304", where, f"{k} 轴和 {a} 轴平行（夹角 {ang:.3f}°），定不出坐标系")
        return None
    va = vec.norm(vec.sub(unit[a], vec.mul(unit[k], vec.dot(unit[a], unit[k]))))
    adjust = vec.angle_deg(unit[a], va)
    c, vc = _third(k, unit[k], a, va)
    completed: str | None = c
    if len(names) == 3:
        completed = None
        if vec.dot(unit[c], vc) <= 0:
            diags.error("E304", where, "给的三根轴不是右手系")
            return None
        adjust = max(adjust, vec.angle_deg(unit[c], vc))
    got = {k: unit[k], a: va, c: vc}
    if adjust < ADJUST_EPS_DEG:
        note = FrameNote(k, None, 0.0, completed)
    else:
        note = FrameNote(k, a, adjust, completed)
        text = f"保 {k}，调 {a} {adjust:.2f}°" + (f"，补 {completed}" if completed else "")
        if adjust > ADJUST_WARN_DEG:
            diags.warn("W301", where, f"两根轴不正交，调整了 {adjust:.2f}°（超过 1°）", "核对两根轴的来源；想保另一根就写 keep")
        diags.info("I301", where, text)
    return Frame(tuple(float(v) for v in origin), got["x"], got["y"], got["z"]), note


def frame_from_z(origin: Vec, z: Vec, hint_x: Vec, hint_y: Vec) -> Frame:
    z = vec.norm(z)
    for h in (hint_x, hint_y):
        x = vec.sub(h, vec.mul(z, vec.dot(h, z)))
        if vec.length(x) > 1e-6:
            x = vec.norm(x)
            return Frame(origin, x, vec.cross(z, x), z)
    raise ValueError("hint_x 和 hint_y 都和 z 平行")


def apply_offset(frame: Frame, offset: tuple[Vec, Vec] | None) -> Frame:
    if offset is None:
        return frame
    return frame.compose(Frame.from_xyz_rpy(*offset))

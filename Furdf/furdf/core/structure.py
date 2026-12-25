from __future__ import annotations

import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import furdf

from . import vec
from .diag import fail
from .names import normalize
from .vec import Frame, Mat4, Vec


@dataclass(frozen=True)
class Cylinder:
    radius: float
    origin: Vec
    axis: Vec
    t_min: float
    t_max: float
    area: float


@dataclass(frozen=True)
class Plane:
    origin: Vec
    normal: Vec
    area: float


@dataclass(frozen=True)
class MassProps:
    mass_kg: float
    com: Vec
    inertia: tuple[float, float, float, float, float, float]   # 绕本坐标系原点，kg·mm²


@dataclass(frozen=True)
class BodyPhys:
    solid: bool
    material: str | None
    density_g_cm3: float
    volume_mm3: float
    props: MassProps   # 组件局部坐标


@dataclass(frozen=True)
class Body:
    index: int
    name: str
    visible: bool
    bbox_min: Vec
    bbox_max: Vec
    cylinders: tuple[Cylinder, ...]
    planes: tuple[Plane, ...]
    truncated: bool
    phys: BodyPhys | None = None   # None = 扫描时读不到
    color: tuple[float, float, float, float] | None = None


@dataclass(frozen=True)
class Component:
    id: str
    key: str
    revision: str
    name: str
    bodies: tuple[Body, ...]


@dataclass(frozen=True)
class Instance:
    id: int
    parent: int | None
    component: str
    name: str
    path: tuple[str, ...]
    transform: Mat4
    mirrored: bool
    visible: bool
    effective_visible: bool
    color: tuple[float, float, float, float] | None = None


@dataclass(frozen=True)
class Document:
    name: str
    saved: bool
    dirty: bool
    data_id: str | None
    version_number: int | None
    fingerprint: str
    default_material: str | None = None
    physics: MassProps | None = None   # 设计坐标、绕设计原点


@dataclass(frozen=True)
class Target:
    instance: int
    body: int | None  # None 表示整个零件


FUSION_JOINT_KINDS = ("rigid", "revolute", "slider", "cylindrical", "pin_slot", "planar", "ball")


@dataclass(frozen=True)
class FusionJoint:
    name: str
    kind: str
    occurrence_one: tuple[str, ...]
    occurrence_two: tuple[str, ...]
    origin_mm: Vec | None = None
    axis: Vec | None = None
    limits: tuple[float, float] | None = None


@dataclass(frozen=True)
class RigidGroup:
    name: str
    include_children: bool
    occurrences: tuple[tuple[str, ...], ...]



VERSION = 2
TIE_TOL = 0.01
AXIS_PARALLEL_DEG = 1.0
AXIS_PARALLEL_COS = math.cos(math.radians(AXIS_PARALLEL_DEG))


def _corners(lo: Vec, hi: Vec) -> list[Vec]:
    return [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]


def _inv_rigid(m: Mat4) -> Mat4:
    # 3x3 部分是正交阵（可含镜像）：逆 = 转置
    r = [[m[c * 4 + r_] for c in range(3)] for r_ in range(3)]
    t = (m[3], m[7], m[11])
    it = [-(r[i][0] * t[0] + r[i][1] * t[1] + r[i][2] * t[2]) for i in range(3)]
    return (r[0][0], r[0][1], r[0][2], it[0], r[1][0], r[1][1], r[1][2], it[1], r[2][0], r[2][1], r[2][2], it[2], 0.0, 0.0, 0.0, 1.0)


class Structure:
    def __init__(self, document: Document, components: dict[str, Component], instances: list[Instance],
                 fusion_joints: tuple[FusionJoint, ...] = (), rigid_groups: tuple[RigidGroup, ...] = ()) -> None:
        self.document = document
        self.components = components
        self.instances = instances
        self.fusion_joints = tuple(fusion_joints)
        self.rigid_groups = tuple(rigid_groups)
        self._children = {i.id: [] for i in instances}
        for i in instances:
            if i.parent is not None:
                self._children[i.parent].append(i.id)

    def to_dict(self) -> dict:
        return dumps(self)

    def component_of(self, inst: int) -> Component:
        return self.components[self.instances[inst].component]

    def part_color(self, inst_id: int, body_index: int) -> tuple[float, float, float, float] | None:
        inst = self.instances[inst_id]
        if inst.color is not None:
            return inst.color
        return self.component_of(inst_id).bodies[body_index].color

    def comp_name(self, inst: int) -> str:
        return normalize(self.component_of(inst).name)

    def children(self, inst: int) -> list[int]:
        return list(self._children[inst])

    def descendants(self, inst: int, include_self: bool = True) -> list[int]:
        out = [inst] if include_self else []
        for c in self._children[inst]:
            out.extend(self.descendants(c))
        return out

    def ancestors(self, inst: int) -> list[int]:
        out = []
        p = self.instances[inst].parent
        while p is not None:
            out.append(p)
            p = self.instances[p].parent
        return out

    def depth(self, inst: int) -> int:
        return len(self.instances[inst].path)

    def frame(self, inst: int) -> Frame:
        return Frame.from_mat4(self.instances[inst].transform)

    def leaves(self, inst: int) -> list[Target]:
        return [Target(i, b.index) for i in self.descendants(inst) for b in self.component_of(i).bodies]

    def _targets(self, target: Target) -> list[Target]:
        if target.body is not None:
            return [target]
        return self.leaves(target.instance)

    def local_bbox(self, target: Target, visible_only: bool = False) -> tuple[Vec, Vec] | None:
        # visible_only：实体自己和它到目标（不含目标）之间的实例都可见才算；目标自己和祖先的可见性不看
        inv = _inv_rigid(self.instances[target.instance].transform)
        pts = []
        for t in self._targets(target):
            body = self.component_of(t.instance).bodies[t.body]
            if visible_only and not (body.visible and self._visible_within(t.instance, target.instance)):
                continue
            m = vec.mat4_mul(inv, self.instances[t.instance].transform)
            pts.extend(vec.mat4_apply(m, c) for c in _corners(body.bbox_min, body.bbox_max))
        if not pts:
            return None
        return (tuple(min(p[k] for p in pts) for k in range(3)), tuple(max(p[k] for p in pts) for k in range(3)))

    def _visible_within(self, inst: int, top: int) -> bool:
        while inst != top:
            if not self.instances[inst].visible:
                return False
            inst = self.instances[inst].parent
        return True

    def bbox_center(self, target: Target) -> Vec | None:
        bb = self.local_bbox(target)
        if bb is None:
            return None
        c = tuple((bb[0][k] + bb[1][k]) / 2 for k in range(3))
        return vec.mat4_apply(self.instances[target.instance].transform, c)

    def size(self, target: Target) -> Vec | None:
        bb = self.local_bbox(target)
        return None if bb is None else tuple(bb[1][k] - bb[0][k] for k in range(3))

    def cylinders(self, target: Target, merged: bool = True) -> list[Cylinder]:
        out = []
        for t in self._targets(target):
            m = self.instances[t.instance].transform
            for c in self.component_of(t.instance).bodies[t.body].cylinders:
                out.append(Cylinder(c.radius, vec.mat4_apply(m, c.origin), vec.norm(vec.mat4_rotate(m, c.axis)), c.t_min, c.t_max, c.area))
        return merge_cylinders(out) if merged else out

    def largest_cylinders(self, target: Target) -> list[Cylinder]:
        # 半径最大的圆柱面；并列最大（半径差不到 TIE_TOL）的一并返回，调用方按数量判断有没有歧义
        raw = self.cylinders(target, merged=False)
        if not raw:
            return []
        # 按半径从大到小跨过第一个 >= MERGE_RADIUS_MM 的缺口才截断，保证截断两侧永不跨界合并，与全量 merge_cylinders 逐位等价
        radii = sorted((c.radius for c in raw), reverse=True)
        floor = radii[0] - TIE_TOL - 2 * MERGE_RADIUS_MM
        for a, b in zip(radii, radii[1:]):
            if b < floor:
                if a - b >= MERGE_RADIUS_MM:
                    break
                floor = b
        near = merge_cylinders([c for c in raw if c.radius >= floor])
        every = sorted(near, key=lambda c: -c.radius)
        return [c for c in every if every[0].radius - c.radius < TIE_TOL]

    def bbox_about_cylinder(self, target: Target) -> tuple[tuple[Vec, Vec] | None, tuple[str, str] | None]:
        """包围盒按最大圆柱的轴线对称：沿轴方向不变，另外两根轴取轴线到两侧较近的一边的距离。
        返回 (盒, None) 或 (None, (原因, 说明))；原因：none 没有圆柱 / tie 并列最大 / skew 轴不平行零件自身的轴 / thin 轴线在盒外或贴边。"""
        bb = self.local_bbox(target)
        if bb is None:
            return None, ("none", "这个零件没有实体")
        cands = self.largest_cylinders(target)
        if not cands:
            return None, ("none", "这个零件上没有圆柱面")
        if len(cands) > 1:
            return None, ("tie", f"有 {len(cands)} 个并列最大的圆柱面，定不出用哪个")
        c = cands[0]
        inv = _inv_rigid(self.instances[target.instance].transform)
        p = vec.mat4_apply(inv, c.origin)
        a = vec.norm(vec.mat4_rotate(inv, c.axis))
        k = max(range(3), key=lambda i: abs(a[i]))
        if abs(a[k]) < AXIS_PARALLEL_COS:
            return None, ("skew", f"最大圆柱的轴线和零件自身的轴夹角超过 {AXIS_PARALLEL_DEG:g}°")
        lo, hi = list(bb[0]), list(bb[1])
        for j in range(3):
            if j == k:
                continue
            half = min(p[j] - bb[0][j], bb[1][j] - p[j])
            if half <= 0:
                return None, ("thin", "最大圆柱的轴线不在包围盒里面，没法对称")
            lo[j], hi[j] = p[j] - half, p[j] + half
        return (tuple(lo), tuple(hi)), None

    def planes(self, target: Target) -> list[Plane]:
        out = []
        for t in self._targets(target):
            m = self.instances[t.instance].transform
            for p in self.component_of(t.instance).bodies[t.body].planes:
                out.append(Plane(vec.mat4_apply(m, p.origin), vec.norm(vec.mat4_rotate(m, p.normal)), p.area))
        return out


MERGE_ANGLE_DEG = 0.01
MERGE_DIST_MM = 0.01
MERGE_RADIUS_MM = 0.01


def merge_cylinders(cyls: list[Cylinder]) -> list[Cylinder]:
    groups = []
    for c in cyls:
        for g in groups:
            r = g[0]
            ang = vec.angle_deg(r.axis, c.axis)
            if min(ang, 180.0 - ang) >= MERGE_ANGLE_DEG or abs(r.radius - c.radius) >= MERGE_RADIUS_MM:
                continue
            d = vec.sub(c.origin, r.origin)
            along = vec.dot(d, r.axis)
            if vec.length(vec.sub(d, vec.mul(r.axis, along))) >= MERGE_DIST_MM:
                continue
            g.append(c)
            break
        else:
            groups.append([c])
    out = []
    for g in groups:
        r = g[0]
        lo, hi = r.t_min, r.t_max
        for c in g[1:]:
            off = vec.dot(vec.sub(c.origin, r.origin), r.axis)
            s = 1.0 if vec.dot(c.axis, r.axis) > 0 else -1.0
            a, b = off + s * c.t_min, off + s * c.t_max
            lo, hi = min(lo, a, b), max(hi, a, b)
        out.append(Cylinder(r.radius, r.origin, r.axis, lo, hi, sum(c.area for c in g)))
    return out


def fingerprint(data: dict) -> str:
    payload = [[[c["name"], len(c["bodies"])] for _, c in sorted(data["components"].items())],
               [[list(i["path"]), [round(float(v), 4) + 0.0 for v in i["transform"]]] for i in data["instances"]]]
    return hashlib.sha1(json.dumps(payload, ensure_ascii=False, separators=(",", ":")).encode("utf-8")).hexdigest()


def _v(x: Any) -> Vec:
    return tuple(float(v) for v in x)


def _props(x: Any) -> MassProps:
    inertia = tuple(float(v) for v in x["inertia"])
    if len(inertia) != 6:
        raise ValueError("inertia")
    com = _v(x["com"])
    if len(com) != 3:
        raise ValueError("com")
    return MassProps(float(x["mass_kg"]), com, inertia)


def _phys(x: Any) -> BodyPhys | None:
    if x is None:
        return None
    return BodyPhys(bool(x["solid"]), x["material"], float(x["density_g_cm3"]), float(x["volume_mm3"]), _props(x))


def _props_dict(p: MassProps) -> dict:
    return {"mass_kg": p.mass_kg, "com": list(p.com), "inertia": list(p.inertia)}


def _v3_opt(x: Any) -> Vec | None:
    if x is None:
        return None
    v = _v(x)
    if len(v) != 3 or not all(math.isfinite(c) for c in v):
        raise ValueError("vec3")
    return v


def _color_opt(x: Any) -> tuple[float, float, float, float] | None:
    if x is None:
        return None
    if not isinstance(x, (list, tuple)) or len(x) != 4 or any(isinstance(c, bool) for c in x):
        raise ValueError("color")
    out = tuple(float(c) for c in x)
    if not all(math.isfinite(c) and 0.0 <= c <= 1.0 for c in out):
        raise ValueError("color")
    return out  # type: ignore[return-value]


def _path_tuple(x: Any) -> tuple[str, ...]:
    if not isinstance(x, (list, tuple)) or not all(isinstance(s, str) for s in x):
        raise TypeError("path")
    return tuple(x)


def _limits_opt(x: Any) -> tuple[float, float] | None:
    if x is None:
        return None
    if isinstance(x, dict):
        lo, hi = float(x["lower"]), float(x["upper"])
    elif isinstance(x, (list, tuple)) and len(x) == 2:
        lo, hi = float(x[0]), float(x[1])
    else:
        raise TypeError("limits")
    if not (math.isfinite(lo) and math.isfinite(hi)):
        raise ValueError("limits")
    return (lo, hi)


def _fusion_joint(x: Any) -> FusionJoint:
    name, kind = x["name"], x["kind"]
    if not isinstance(name, str) or kind not in FUSION_JOINT_KINDS:
        raise ValueError("fusion_joints")
    return FusionJoint(name, kind, _path_tuple(x["occurrence_one"]), _path_tuple(x["occurrence_two"]),
                       _v3_opt(x.get("origin_mm")), _v3_opt(x.get("axis")), _limits_opt(x.get("limits")))


def _rigid_group(x: Any) -> RigidGroup:
    name, inc, occs = x["name"], x["include_children"], x["occurrences"]
    if not isinstance(name, str) or not isinstance(inc, bool) or not isinstance(occs, (list, tuple)):
        raise TypeError("rigid_groups")
    return RigidGroup(name, inc, tuple(_path_tuple(p) for p in occs))


def loads(data: dict) -> Structure:
    try:
        if data["format"] != "furdf.structure" or data["version"] != VERSION:
            raise fail("E701", "", f"结构清单的格式或版本不符：要 furdf.structure 版本 {VERSION}，实际是 {data['format']} 版本 {data['version']}",
                       "在 Fusion 里重新运行 Furdf，选「否（只生成填写材料）」（结构清单升级到版本 2，多了质量和惯量）")
        doc = data["document"]
        physics = doc["physics"]
        document = Document(doc["name"], doc["saved"], doc["dirty"], doc["data_id"], doc["version_number"], doc["fingerprint"],
                            doc["default_material"], None if physics is None else _props(physics))
        comps = {}
        for cid, c in data["components"].items():
            bodies = tuple(Body(b["index"], b["name"], b["visible"], _v(b["bbox"][0]), _v(b["bbox"][1]),
                                tuple(Cylinder(float(k["radius"]), _v(k["origin"]), _v(k["axis"]), float(k["t_min"]), float(k["t_max"]), float(k["area"])) for k in b["cylinders"]),
                                tuple(Plane(_v(p["origin"]), _v(p["normal"]), float(p["area"])) for p in b["planes"]), b["truncated"], _phys(b["phys"]),
                                _color_opt(b.get("color"))) for b in c["bodies"])
            if [b.index for b in bodies] != list(range(len(bodies))):
                raise KeyError("bodies.index")
            comps[cid] = Component(cid, c["key"], c["revision"], c["name"], bodies)
        insts = []
        for n, i in enumerate(data["instances"]):
            ok = i["id"] == n and i["component"] in comps and len(i["transform"]) == 16 and \
                ((n == 0 and i["parent"] is None and i["path"] == []) or (n > 0 and isinstance(i["parent"], int) and 0 <= i["parent"] < n))
            if not ok:
                raise KeyError(f"instances[{n}]")
            insts.append(Instance(i["id"], i["parent"], i["component"], i["name"], tuple(i["path"]), _v(i["transform"]),
                                  i["mirrored"], i["visible"], i["effective_visible"], _color_opt(i.get("color"))))
        if not insts:
            raise KeyError("instances")
        raw_joints = data.get("fusion_joints", ())
        raw_groups = data.get("rigid_groups", ())
        if not isinstance(raw_joints, (list, tuple)) or not isinstance(raw_groups, (list, tuple)):
            raise TypeError("fusion_joints / rigid_groups")
        fjoints = tuple(_fusion_joint(j) for j in raw_joints)
        rgroups = tuple(_rigid_group(g) for g in raw_groups)
        return Structure(document, comps, insts, fjoints, rgroups)
    except (KeyError, TypeError, IndexError, ValueError, AttributeError) as e:
        raise fail("E701", "", f"结构清单的内容不完整或格式不对：{e!r}", "在 Fusion 里重新运行 Furdf，选「否（只生成填写材料）」") from None


def dumps(s: Structure) -> dict:
    L = list
    d = s.document
    return {
        "format": "furdf.structure", "version": VERSION, "tool_version": furdf.__version__,
        "document": {"name": d.name, "saved": d.saved, "dirty": d.dirty, "data_id": d.data_id, "version_number": d.version_number, "fingerprint": d.fingerprint,
                     "default_material": d.default_material, "physics": None if d.physics is None else _props_dict(d.physics)},
        "components": {cid: {"key": c.key, "revision": c.revision, "name": c.name, "bodies": [
            {"index": b.index, "name": b.name, "visible": b.visible, "bbox": [L(b.bbox_min), L(b.bbox_max)],
             "cylinders": [{"radius": k.radius, "origin": L(k.origin), "axis": L(k.axis), "t_min": k.t_min, "t_max": k.t_max, "area": k.area} for k in b.cylinders],
             "planes": [{"origin": L(p.origin), "normal": L(p.normal), "area": p.area} for p in b.planes], "truncated": b.truncated,
             "phys": None if b.phys is None else {"solid": b.phys.solid, "material": b.phys.material, "density_g_cm3": b.phys.density_g_cm3,
                                                  "volume_mm3": b.phys.volume_mm3, **_props_dict(b.phys.props)},
             **({} if b.color is None else {"color": L(b.color)})} for b in c.bodies]}
            for cid, c in s.components.items()},
        "instances": [{"id": i.id, "parent": i.parent, "component": i.component, "name": i.name, "path": L(i.path), "transform": L(i.transform),
                       "mirrored": i.mirrored, "visible": i.visible, "effective_visible": i.effective_visible,
                       **({} if i.color is None else {"color": L(i.color)})} for i in s.instances],
        "fusion_joints": [
            {"name": j.name, "kind": j.kind, "occurrence_one": L(j.occurrence_one), "occurrence_two": L(j.occurrence_two),
             "origin_mm": None if j.origin_mm is None else L(j.origin_mm),
             "axis": None if j.axis is None else L(j.axis),
             "limits": None if j.limits is None else {"lower": j.limits[0], "upper": j.limits[1]}}
            for j in s.fusion_joints
        ],
        "rigid_groups": [
            {"name": g.name, "include_children": g.include_children, "occurrences": [L(p) for p in g.occurrences]}
            for g in s.rigid_groups
        ],
    }


def load(path: Path) -> Structure:
    try:
        text = Path(path).read_text(encoding="utf-8")
    except FileNotFoundError:
        raise fail("E702", "", f"找不到结构清单：{path}", "先在 Fusion 里运行 Furdf，选「否（只生成填写材料）」") from None
    except UnicodeDecodeError:
        raise fail("E701", "", f"结构清单不是 UTF-8：{path}") from None
    except OSError as e:
        raise fail("E702", "", f"读不了结构清单：{path}（{e.strerror}）") from None
    try:
        data = json.loads(text)
    except ValueError as e:
        raise fail("E701", "", f"结构清单不是合法的 JSON：{path}（{e}）") from None
    return loads(data)


def write_json(data: dict, path: Path) -> None:
    # 结构清单的唯一写法：不缩进（15.9 MB → 9.3 MB）；核心的 save 和 Fusion 层的扫描落盘都走这里，不会各写各的
    Path(path).write_text(json.dumps(data, ensure_ascii=False, separators=(",", ":")), encoding="utf-8")


def save(s: Structure, path: Path) -> None:
    write_json(dumps(s), path)

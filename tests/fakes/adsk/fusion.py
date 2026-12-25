"""假 adsk.fusion：设计、组件、实例、实体（圆柱面 / 平面）、临时 B-Rep、STL 导出。内部一律 cm（和真 Fusion 一致）。
用户的设计只读；Documents.add 新建的临时文档的设计可写。"""
import math
from pathlib import Path

from furdf.core import meshfmt

from . import core
from ._base import FakeCrash, FakeReadOnlyError, _init, _Obj  # noqa: F401  (FakeCrash 供 build 重新导出)

_COARSE_SEGMENTS = 105     # 「忽略精度设置」时参考圆柱的段数（弦高 0.02238 mm）
_HIGH_DEVIATION_MM = 0.0071


# ---------- 枚举 ----------
class DesignTypes:
    DirectDesignType = 0
    ParametricDesignType = 1


class DistanceUnits:
    MillimeterDistanceUnits = 0
    CentimeterDistanceUnits = 1


class MeshRefinementSettings:
    MeshRefinementHigh = 0
    MeshRefinementMedium = 1
    MeshRefinementLow = 2
    MeshRefinementCustom = 3


class CalculationAccuracy:
    LowCalculationAccuracy = 0
    MediumCalculationAccuracy = 1
    HighCalculationAccuracy = 2
    VeryHighCalculationAccuracy = 3


class JointTypes:
    RigidJointType = 0
    RevoluteJointType = 1
    SliderJointType = 2
    CylindricalJointType = 3
    PinSlotJointType = 4
    PlanarJointType = 5
    BallJointType = 6


class PhysicalProperties(_Obj):
    """真接口的单位（cm 制）：mass kg、volume cm³、density kg/cm³、centerOfMass cm、惯量 kg·cm²。内部字典是 mm 制，这里换算。"""

    def __init__(self, d):
        _init(self, _d=d)

    @property
    def mass(self):
        return float(self._d["mass_kg"])

    @property
    def volume(self):
        return float(self._d["volume_mm3"]) / 1000.0

    @property
    def density(self):
        return float(self._d["density_g_cm3"]) / 1000.0

    @property
    def centerOfMass(self):
        return core.Point3D(*[float(v) / 10.0 for v in self._d["com"]])

    def getXYZMomentsOfInertia(self):
        return (True, *[float(v) / 100.0 for v in self._d["inertia"]])


# ---------- 集合 ----------
class _Coll(_Obj):
    def __init__(self, design, items):
        _init(self, _design=design, _items=items)

    @property
    def count(self):
        return len(self._items)

    def item(self, index):
        return self._items[index] if 0 <= index < len(self._items) else None

    def __len__(self):
        return len(self._items)

    def __getitem__(self, i):
        return self._items[i]

    def __iter__(self):
        return iter(list(self._items))


class Occurrences(_Coll):
    pass


class OccurrenceList(_Coll):
    pass


class JointList(_Coll):
    pass


class AsBuiltJointList(_Coll):
    pass


class RigidGroupList(_Coll):
    pass


class JointLimits(_Obj):
    """真接口的单位：角度是弧度，位移是 cm。"""

    def __init__(self, design, min_enabled=False, max_enabled=False, min_val=0.0, max_val=0.0):
        _init(self, _design=design, _min_on=bool(min_enabled), _max_on=bool(max_enabled),
              _min=float(min_val), _max=float(max_val))

    @property
    def isMinimumValueEnabled(self):
        return self._min_on

    @property
    def isMaximumValueEnabled(self):
        return self._max_on

    @property
    def minimumValue(self):
        return self._min

    @property
    def maximumValue(self):
        return self._max


class JointGeometry(_Obj):
    def __init__(self, design, origin=None, primary_axis=None):
        _init(self, _design=design, _origin=origin, _axis=primary_axis)

    @property
    def origin(self):
        if callable(self._origin):
            return self._origin()
        return self._origin

    @property
    def primaryAxisVector(self):
        return self._axis


class JointOrigin(_Obj):
    def __init__(self, design, geometry=None, transform=None, primary_axis=None):
        _init(self, _design=design, _geo=geometry, _tr=transform, _axis=primary_axis)

    @property
    def geometry(self):
        return self._geo

    @property
    def transform(self):
        return self._tr

    @property
    def primaryAxisVector(self):
        return self._axis


class JointMotion(_Obj):
    def __init__(self, design, joint_type):
        _init(self, _design=design, _jt=joint_type)

    @property
    def jointType(self):
        return self._jt


class RigidJointMotion(JointMotion):
    def __init__(self, design):
        super().__init__(design, JointTypes.RigidJointType)


class RevoluteJointMotion(JointMotion):
    def __init__(self, design, axis_vec=None, limits=None):
        super().__init__(design, JointTypes.RevoluteJointType)
        _init(self, _axis=axis_vec, _limits=limits or JointLimits(design))

    @property
    def rotationAxisVector(self):
        return self._axis

    @property
    def rotationLimits(self):
        return self._limits


class SliderJointMotion(JointMotion):
    def __init__(self, design, dir_vec=None, limits=None):
        super().__init__(design, JointTypes.SliderJointType)
        _init(self, _dir=dir_vec, _limits=limits or JointLimits(design))

    @property
    def slideDirectionVector(self):
        return self._dir

    @property
    def slideLimits(self):
        return self._limits


class CylindricalJointMotion(JointMotion):
    def __init__(self, design, axis_vec=None, rot_limits=None, slide_limits=None):
        super().__init__(design, JointTypes.CylindricalJointType)
        _init(self, _axis=axis_vec, _rot_lim=rot_limits or JointLimits(design), _slide_lim=slide_limits or JointLimits(design))

    @property
    def rotationAxisVector(self):
        return self._axis

    @property
    def rotationLimits(self):
        return self._rot_lim

    @property
    def slideLimits(self):
        return self._slide_lim


class PinSlotJointMotion(JointMotion):
    def __init__(self, design, rot_vec=None, slide_vec=None, rot_limits=None, slide_limits=None):
        super().__init__(design, JointTypes.PinSlotJointType)
        _init(self, _rot=rot_vec, _slide=slide_vec,
              _rot_lim=rot_limits or JointLimits(design), _slide_lim=slide_limits or JointLimits(design))

    @property
    def rotationAxisVector(self):
        return self._rot

    @property
    def slideDirectionVector(self):
        return self._slide

    @property
    def rotationLimits(self):
        return self._rot_lim

    @property
    def slideLimits(self):
        return self._slide_lim


class PlanarJointMotion(JointMotion):
    def __init__(self, design, normal_vec=None, rot_limits=None, p_limits=None, s_limits=None):
        super().__init__(design, JointTypes.PlanarJointType)
        _init(self, _normal=normal_vec, _rot_lim=rot_limits or JointLimits(design),
              _p_lim=p_limits or JointLimits(design), _s_lim=s_limits or JointLimits(design))

    @property
    def normalDirectionVector(self):
        return self._normal

    @property
    def rotationLimits(self):
        return self._rot_lim

    @property
    def primarySlideLimits(self):
        return self._p_lim

    @property
    def secondarySlideLimits(self):
        return self._s_lim


class BallJointMotion(JointMotion):
    def __init__(self, design, pitch_limits=None, yaw_limits=None, roll_limits=None):
        super().__init__(design, JointTypes.BallJointType)
        _init(self, _pitch=pitch_limits or JointLimits(design),
              _yaw=yaw_limits or JointLimits(design), _roll=roll_limits or JointLimits(design))

    @property
    def pitchLimits(self):
        return self._pitch

    @property
    def yawLimits(self):
        return self._yaw

    @property
    def rollLimits(self):
        return self._roll


class Joint(_Obj):
    def __init__(self, design, name, occ_one, occ_two, motion, geo_one=None, geo_two=None,
                 tr_one=None, tr_two=None, suppressed=False, valid=True, ctx=None):
        _init(self, _design=design, _name=name, _o1=occ_one, _o2=occ_two, _motion=motion,
              _g1=geo_one, _g2=geo_two, _t1=tr_one, _t2=tr_two,
              _sup=bool(suppressed), _valid=bool(valid), _ctx=ctx)

    @property
    def name(self):
        return self._name

    @property
    def isSuppressed(self):
        return self._sup

    @property
    def isValid(self):
        return self._valid

    @property
    def occurrenceOne(self):
        if callable(self._o1):
            return self._o1()
        return self._o1

    @property
    def occurrenceTwo(self):
        if callable(self._o2):
            return self._o2()
        return self._o2

    @property
    def geometryOrOriginOne(self):
        if callable(self._g1):
            return self._g1()
        return self._g1

    @property
    def geometryOrOriginTwo(self):
        if callable(self._g2):
            return self._g2()
        return self._g2

    @property
    def geometryOneTransform(self):
        if callable(self._t1):
            return self._t1()
        return self._t1

    @property
    def geometryTwoTransform(self):
        if callable(self._t2):
            return self._t2()
        return self._t2

    @property
    def jointMotion(self):
        if callable(self._motion):
            return self._motion()
        return self._motion

    @property
    def assemblyContext(self):
        return self._ctx


class AsBuiltJoint(_Obj):
    def __init__(self, design, name, occ_one, occ_two, motion, geometry=None, transform=None,
                 suppressed=False, valid=True, ctx=None):
        _init(self, _design=design, _name=name, _o1=occ_one, _o2=occ_two, _motion=motion,
              _geo=geometry, _tr=transform, _sup=bool(suppressed), _valid=bool(valid), _ctx=ctx)

    @property
    def name(self):
        return self._name

    @property
    def isSuppressed(self):
        return self._sup

    @property
    def isValid(self):
        return self._valid

    @property
    def occurrenceOne(self):
        return self._o1

    @property
    def occurrenceTwo(self):
        return self._o2

    @property
    def geometry(self):
        if callable(self._geo):
            return self._geo()
        return self._geo

    @property
    def transform(self):
        if callable(self._tr):
            return self._tr()
        return self._tr

    @property
    def jointMotion(self):
        return self._motion

    @property
    def assemblyContext(self):
        return self._ctx


class RigidGroup(_Obj):
    def __init__(self, design, name, occurrences, suppressed=False, valid=True, ctx=None):
        _init(self, _design=design, _name=name, _occs=OccurrenceList(design, list(occurrences)),
              _sup=bool(suppressed), _valid=bool(valid), _ctx=ctx)

    @property
    def name(self):
        return self._name

    @property
    def isSuppressed(self):
        return self._sup

    @property
    def isValid(self):
        return self._valid

    @property
    def occurrences(self):
        return self._occs

    @property
    def assemblyContext(self):
        return self._ctx


class BRepFaces(_Coll):
    pass


class BRepEdges(_Coll):
    pass


class BRepBodies(_Coll):
    def add(self, body, /, *rest):
        d = self._design
        if not d.is_temp:
            raise FakeReadOnlyError("不许往用户的设计里加实体：bRepBodies.add")
        if d.designType != DesignTypes.DirectDesignType:
            raise RuntimeError("参数化设计不能直接 bRepBodies.add，先把 designType 设成 DirectDesignType")
        if not isinstance(body, BRepBody) or body._kind != "transient":
            raise RuntimeError("只能加 TemporaryBRepManager 造出来的临时体")
        new = BRepBody(d, "added", body._key, body._idx, body._data, body._ref)
        self._items.append(new)
        st = d.fake
        st._alive += 1
        st.max_bodies_alive = max(st.max_bodies_alive, st._alive)
        d._record["bodies_alive"] = st._alive
        return new


# ---------- 实体和它的面 ----------
def _p3(v):
    return core.Point3D(v[0] / 10.0, v[1] / 10.0, v[2] / 10.0)


def _perp(axis):
    a = min(range(3), key=lambda i: abs(axis[i]))
    e = [0.0, 0.0, 0.0]
    e[a] = 1.0
    c = (axis[1] * e[2] - axis[2] * e[1], axis[2] * e[0] - axis[0] * e[2], axis[0] * e[1] - axis[1] * e[0])
    n = math.sqrt(sum(v * v for v in c))
    return tuple(v / n for v in c)


class BRepVertex(_Obj):
    def __init__(self, design, point):
        _init(self, _design=design, _p=point)

    @property
    def geometry(self):
        return self._p


class BRepEdge(_Obj):
    def __init__(self, design, a, b):
        _init(self, _design=design, _a=BRepVertex(design, a), _b=BRepVertex(design, b))

    @property
    def startVertex(self):
        return self._a

    @property
    def endVertex(self):
        return self._b


class BRepFace(_Obj):
    def __init__(self, design, geometry, area, centroid, edges, evaluator, reversed_):
        _init(self, _design=design, _g=geometry, _area=area, _c=centroid, _edges=BRepEdges(design, edges), _ev=evaluator, _rev=reversed_)

    @property
    def geometry(self):
        return self._g

    @property
    def area(self):
        return self._area

    @property
    def centroid(self):
        return self._c

    @property
    def edges(self):
        return self._edges

    @property
    def evaluator(self):
        return self._ev

    @property
    def isParamReversed(self):
        return self._rev


def _build_faces(design, data):
    faces = []
    for c in data["cylinders"]:
        o, ax = c["origin"], c["axis"]
        u = _perp(ax)
        pts = []
        for t in (c["t_min"], c["t_max"]):
            pts.append(_p3([o[k] + ax[k] * t + c["radius"] * u[k] for k in range(3)]))
        mid = (c["t_min"] + c["t_max"]) / 2
        geo = core.Cylinder(_p3(o), core.Vector3D(*ax), c["radius"] / 10.0)
        ev = core.SurfaceEvaluator(core.Point2D(0.0, c["t_min"] / 10.0), core.Point2D(2 * math.pi, c["t_max"] / 10.0))
        faces.append(BRepFace(design, geo, c["area"] / 100.0, _p3([o[k] + ax[k] * mid for k in range(3)]),
                              [BRepEdge(design, pts[0], pts[0]), BRepEdge(design, pts[1], pts[1])], ev, False))
    for i, p in enumerate(data["planes"]):
        flip = i % 2 == 1  # 真 Fusion 里几何法向不一定朝外：奇数序号的取反并标 isParamReversed
        n = [-v for v in p["normal"]] if flip else list(p["normal"])
        faces.append(BRepFace(design, core.Plane(_p3(p["origin"]), core.Vector3D(*n)), p["area"] / 100.0, _p3(p["origin"]), [],
                              core.SurfaceEvaluator(core.Point2D(0.0, 0.0), core.Point2D(1.0, 1.0)), flip))
    return faces


class BRepBody(_Obj):
    """_kind：native（组件自己的实体）、proxy（实例上的代理）、transient（TemporaryBRepManager 造的，还没加进设计）、
    added（临时文档里 bRepBodies.add 得到的）。_key / _idx 是来源（组件 key、实体序号），参考圆柱没有来源。"""

    def __init__(self, design, kind, key, idx, data, ref=None):
        _init(self, _design=design, _kind=kind, _key=key, _idx=idx, _data=data, _ref=ref, _lamp=None, _faces=None,
              _alive=kind == "added", _appearance=None, _mat_appearance=None)

    @property
    def name(self):
        return self._data["name"] if self._data else "Cylinder"

    @property
    def isLightBulbOn(self):
        if self._lamp is not None:
            return self._lamp
        return bool(self._data["visible"]) if self._kind in ("native", "proxy") else True

    @isLightBulbOn.setter
    def isLightBulbOn(self, value):
        object.__setattr__(self, "_lamp", bool(value))

    @property
    def isTransient(self):
        return self._kind == "transient"

    @property
    def isSolid(self):
        phys = (self._data or {}).get("phys")
        if phys is None:
            raise RuntimeError("读不到物理属性")
        return bool(phys["solid"])

    @property
    def material(self):
        phys = (self._data or {}).get("phys")
        if phys is None or phys["material"] is None:
            raise RuntimeError("读不到材料")
        mat_app = self._mat_appearance() if callable(self._mat_appearance) else self._mat_appearance
        return core.Material(phys["material"], mat_app)

    @property
    def appearance(self):
        if self._kind == "transient":
            raise RuntimeError("临时实体没有外观")
        if self._appearance is not None:
            return self._appearance() if callable(self._appearance) else self._appearance
        rgba = (self._data or {}).get("color")
        return None if rgba is None else core._appearance_from_rgba(rgba)

    def getPhysicalProperties(self, accuracy=CalculationAccuracy.LowCalculationAccuracy, /):
        phys = (self._data or {}).get("phys")
        if phys is None:
            raise RuntimeError("读不到物理属性")
        return PhysicalProperties(phys)

    @property
    def boundingBox(self):
        if self._data is not None:
            lo, hi = self._data["bbox"]
            return core.BoundingBox3D(_p3(lo), _p3(hi))
        p1, p2, r = self._ref["p1"], self._ref["p2"], self._ref["radius"]
        return core.BoundingBox3D(core.Point3D(*[min(p1[k], p2[k]) - r for k in range(3)]), core.Point3D(*[max(p1[k], p2[k]) + r for k in range(3)]))

    @property
    def faces(self):
        st = self._design.fake if self._design is not None else None
        if st is not None and self._key is not None:
            st.face_reads[(self._key, self._idx)] = st.face_reads.get((self._key, self._idx), 0) + 1
        if self._faces is None:
            object.__setattr__(self, "_faces", BRepFaces(self._design, _build_faces(self._design, self._data) if self._data else []))
        return self._faces

    def deleteMe(self):
        if self._design is not None and not self._design.is_temp:
            raise FakeReadOnlyError("不许删用户设计里的实体：deleteMe")
        if self._kind == "added" and self._alive:
            object.__setattr__(self, "_alive", False)
            st = self._design.fake
            st._alive -= 1
            self._design._record["bodies_alive"] = st._alive
        return True


class TemporaryBRepManager:
    @staticmethod
    def get():
        return TemporaryBRepManager()

    def copy(self, body, /):
        if not isinstance(body, BRepBody) or body._kind not in ("native", "proxy"):
            raise RuntimeError("只能复制设计里的实体")
        return BRepBody(None, "transient", body._key, body._idx, body._data)

    def createCylinderOrCone(self, pointOne, pointOneRadius, pointTwo, pointTwoRadius):
        ref = {"p1": pointOne.asArray(), "p2": pointTwo.asArray(), "radius": pointOneRadius}
        return BRepBody(None, "transient", None, None, None, ref)


# ---------- 组件、实例 ----------
class Component(_Obj):
    def __init__(self, design, key, revision, name, bodies):
        _init(self, _design=design, _key=key, _rev=revision, _name=name)
        object.__setattr__(self, "_bodies", BRepBodies(design, [BRepBody(design, "native", key, b["index"], b) for b in bodies]))
        object.__setattr__(self, "_occs", Occurrences(design, []))
        object.__setattr__(self, "_all", OccurrenceList(design, []))
        object.__setattr__(self, "_all_joints", JointList(design, []))
        object.__setattr__(self, "_all_as_built_joints", AsBuiltJointList(design, []))
        object.__setattr__(self, "_all_rigid_groups", RigidGroupList(design, []))

    @property
    def id(self):
        return self._key

    @property
    def revisionId(self):
        return self._rev

    @property
    def name(self):
        return self._name

    @property
    def bRepBodies(self):
        return self._bodies

    @property
    def occurrences(self):
        return self._occs

    @property
    def allOccurrences(self):
        return self._all

    @property
    def allJoints(self):
        return self._all_joints

    @property
    def allAsBuiltJoints(self):
        return self._all_as_built_joints

    @property
    def allRigidGroups(self):
        return self._all_rigid_groups

    @property
    def isBodiesFolderLightBulbOn(self):
        return self._key not in self._design.fake.bodies_folder_off

    def getPhysicalProperties(self, accuracy=CalculationAccuracy.LowCalculationAccuracy, /):
        """只对根组件有意义：取文档的 physics；null 或没有时抛异常。"""
        physics = (getattr(self._design, "_doc_info", None) or {}).get("physics")
        if physics is None:
            raise RuntimeError("读不到整机物理属性")
        return PhysicalProperties(physics)


class Occurrence(_Obj):
    def __init__(self, design, rec):
        _init(self, _design=design, _rec=rec, _children=Occurrences(design, []), _proxies=None, _lamp=None, _parent=None, _appearance=None)

    @property
    def appearance(self):
        if self._appearance is not None:
            return self._appearance() if callable(self._appearance) else self._appearance
        rgba = self._rec.get("color")
        return None if rgba is None else core._appearance_from_rgba(rgba)

    @property
    def name(self):
        return self._rec["name"]

    @property
    def fullPathName(self):
        return "+".join(self._rec["path"])

    @property
    def component(self):
        return self._design._comps[self._rec["component"]]

    @property
    def transform2(self):
        cells = list(self._rec["transform"])
        for r in range(3):
            cells[r * 4 + 3] /= 10.0  # mm → cm；旋转部分没有单位。经哪条路拿到的实例都是设计坐标里的完整位姿（计划 0 §4 第 11 行）
        return core.Matrix3D(cells)

    @property
    def isLightBulbOn(self):
        return self._lamp if self._lamp is not None else bool(self._rec["visible"])

    @isLightBulbOn.setter
    def isLightBulbOn(self, value):
        object.__setattr__(self, "_lamp", bool(value))

    @property
    def isVisible(self):
        return bool(self._rec["effective_visible"])

    @property
    def childOccurrences(self):
        return self._children

    @property
    def assemblyContext(self):
        return self._parent

    @property
    def bRepBodies(self):
        if self._proxies is None:
            comp = self.component
            object.__setattr__(self, "_proxies", BRepBodies(self._design, [BRepBody(self._design, "proxy", b._key, b._idx, b._data) for b in comp._bodies]))
        return self._proxies


# ---------- 导出 ----------
class STLExportOptions:
    """只许设真接口里有的属性（比如 isIncludingInvisibleBodies 不在这里：对隐藏实体无效，export 不用它）。"""

    def __init__(self, geometry, filename):
        object.__setattr__(self, "_geometry", geometry)
        object.__setattr__(self, "_filename", filename)
        object.__setattr__(self, "_refinement", MeshRefinementSettings.MeshRefinementMedium)
        object.__setattr__(self, "_deviation", None)
        object.__setattr__(self, "_unit", DistanceUnits.CentimeterDistanceUnits)
        object.__setattr__(self, "_binary", True)
        object.__setattr__(self, "_send", False)

    def __setattr__(self, name, value):
        if not hasattr(type(self), name):
            raise AttributeError(f"STLExportOptions 没有属性 {name}（假 Fusion 只有 API_SURFACE 里的名字）")
        object.__setattr__(self, name, value)

    @property
    def geometry(self):
        return self._geometry

    @property
    def filename(self):
        return self._filename

    @filename.setter
    def filename(self, v):
        object.__setattr__(self, "_filename", v)

    @property
    def meshRefinement(self):
        return self._refinement

    @meshRefinement.setter
    def meshRefinement(self, v):
        object.__setattr__(self, "_refinement", v)

    @property
    def surfaceDeviation(self):
        return self._deviation

    @surfaceDeviation.setter
    def surfaceDeviation(self, v):
        object.__setattr__(self, "_deviation", float(v))
        object.__setattr__(self, "_refinement", MeshRefinementSettings.MeshRefinementCustom)  # 赋值会把 meshRefinement 变成自定义

    @property
    def unitType(self):
        return self._unit

    @unitType.setter
    def unitType(self, v):
        object.__setattr__(self, "_unit", v)

    @property
    def isBinaryFormat(self):
        return self._binary

    @isBinaryFormat.setter
    def isBinaryFormat(self, v):
        object.__setattr__(self, "_binary", v)

    @property
    def sendToPrintUtility(self):
        return self._send

    @sendToPrintUtility.setter
    def sendToPrintUtility(self, v):
        object.__setattr__(self, "_send", v)


def _box_tris(lo, hi):
    c = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    quads = [(0, 4, 5, 1), (2, 3, 7, 6), (0, 1, 3, 2), (4, 6, 7, 5), (0, 2, 6, 4), (1, 5, 7, 3)]
    out = []
    for a, b, d, e in quads:
        out += [(c[a], c[b], c[d]), (c[a], c[d], c[e])]
    return out


def _cylinder_tris(p1, p2, radius, n):
    """两端面扇形 + 侧面，共 4n 个三角形（单位随传入的坐标）。"""
    ax = [p2[k] - p1[k] for k in range(3)]
    ln = math.sqrt(sum(v * v for v in ax))
    ax = [v / ln for v in ax]
    u = _perp(ax)
    v = (ax[1] * u[2] - ax[2] * u[1], ax[2] * u[0] - ax[0] * u[2], ax[0] * u[1] - ax[1] * u[0])
    ring = []
    for i in range(n):
        t = 2 * math.pi * i / n
        d = [radius * (math.cos(t) * u[k] + math.sin(t) * v[k]) for k in range(3)]
        ring.append((tuple(p1[k] + d[k] for k in range(3)), tuple(p2[k] + d[k] for k in range(3))))
    out = []
    for i in range(n):
        j = (i + 1) % n
        out += [(ring[i][0], ring[j][0], ring[j][1]), (ring[i][0], ring[j][1], ring[i][1])]
        out.append((tuple(p1), ring[j][0], ring[i][0]))
        out.append((tuple(p2), ring[i][1], ring[j][1]))
    return out


class ExportManager(_Obj):
    """每个设计各一个：体不在这个设计里就抛异常（防产品代码用错 exportManager）。"""

    def __init__(self, design):
        _init(self, _design=design)

    def createSTLExportOptions(self, geometry, filename="", /):
        return STLExportOptions(geometry, filename)

    def _owned(self, geometry):
        g = geometry
        if isinstance(g, BRepBody):
            if g._kind == "transient":
                raise RuntimeError("临时体还没加进设计，不能导出")
            ok = g._design is self._design
        elif isinstance(g, Occurrence):
            ok = g._design is self._design
        else:
            raise RuntimeError(f"假 Fusion 不会导出 {type(g).__name__}")
        if not ok:
            raise RuntimeError("要导出的体不在这个设计里（用错 exportManager 了）")

    def execute(self, options):
        d = self._design
        st = d.fake
        g = options.geometry
        self._owned(g)
        st._execs += 1
        ref = isinstance(g, BRepBody) and g._ref is not None
        if isinstance(g, Occurrence):
            geometry, key, idx = "occurrence", g.component._key, None
        elif ref:
            geometry, key, idx = "temp_cylinder", None, None
        else:
            geometry = {"native": "native_body", "proxy": "proxy_body", "added": "temp_copy"}[g._kind]
            key, idx = g._key, g._idx
        rec = {"key": key, "body": idx, "geometry": geometry, "filename": options.filename, "unitType": options.unitType,
               "surfaceDeviation": options.surfaceDeviation, "docUnit": d.fusionUnitsManager.distanceDisplayUnits,
               "meshRefinement": options.meshRefinement, "isBinaryFormat": options.isBinaryFormat,
               "sendToPrintUtility": options.sendToPrintUtility}
        if ref:
            st.warmup_calls.append(rec)
        else:
            st._real_execs += 1
            st.calls.append(rec)
            if st.crash_on is not None and st._real_execs == st.crash_on:
                raise FakeCrash(f"假 Fusion 崩溃：第 {st._real_execs} 次 execute")
            if (key, idx) in st.fail_bodies:
                return False
        if not options.isBinaryFormat:
            raise NotImplementedError("假 Fusion 只写二进制 STL")
        path = Path(options.filename)
        to_mm = st.stl_unit != "cm" and options.unitType == DistanceUnits.MillimeterDistanceUnits
        scale = 10.0 if to_mm else 1.0  # 内部 cm → 文件单位
        if ref:
            tris = self._cylinder(st, d, options, g._ref, scale, rec["docUnit"])
        elif isinstance(g, Occurrence):
            boxes = [b._data["bbox"] for b in g.component._bodies]
            if not boxes:
                path.write_bytes(b"")
                return True
            lo = [min(b[0][k] for b in boxes) / 10.0 for k in range(3)]
            hi = [max(b[1][k] for b in boxes) / 10.0 for k in range(3)]
            tris = _box_tris([v * scale for v in lo], [v * scale for v in hi])
        else:
            if g._kind in ("native", "proxy") and not g.isLightBulbOn:
                path.write_bytes(b"")  # p03：用户设计里灯泡关着的实体直接导出，返回 True 但文件 0 字节
                return True
            lo, hi = g._data["bbox"]
            tris = _box_tris([v / 10.0 * scale for v in lo], [v / 10.0 * scale for v in hi])
        meshfmt.write_stl(path, tris)
        return True

    def _cylinder(self, st, d, options, ref, scale, doc_unit):
        r_mm = st.reference_radius_mm if st.reference_radius_mm is not None else 50.0
        ignore = st.stl_ignore_deviation
        ignoring = ignore is True or (not isinstance(ignore, bool) and isinstance(ignore, int) and st._execs <= ignore)
        n = _COARSE_SEGMENTS
        if not ignoring:
            dev = None
            if options.meshRefinement == MeshRefinementSettings.MeshRefinementCustom and options.surfaceDeviation is not None:
                dev = options.surfaceDeviation * (10.0 if doc_unit == DistanceUnits.CentimeterDistanceUnits else 1.0)
            elif options.meshRefinement == MeshRefinementSettings.MeshRefinementHigh:
                dev = _HIGH_DEVIATION_MM
            if dev is not None:
                n = min(507, max(8, math.ceil(math.pi / math.acos(1 - dev / r_mm))))
        p1 = [v * scale for v in ref["p1"]]
        p2 = [v * scale for v in ref["p2"]]
        r_file = r_mm / 10.0 * scale   # 半径 r_mm（mm）→ 文件单位
        return _cylinder_tris(p1, p2, r_file, n)


class FusionUnitsManager(_Obj):
    def __init__(self, design):
        _init(self, _design=design, _units=DistanceUnits.MillimeterDistanceUnits)

    @property
    def distanceDisplayUnits(self):
        return self._units

    @distanceDisplayUnits.setter
    def distanceDisplayUnits(self, v):
        object.__setattr__(self, "_units", v)


# ---------- 设计 ----------
class Design(_Obj):
    is_temp = False
    fake = None

    def __init__(self, fake, temp=False, record=None):
        _init(self, _design=self, is_temp=temp, fake=fake, _record=record, _document=None, _type=DesignTypes.ParametricDesignType,
              _comps={}, _units=FusionUnitsManager(self), _export=ExportManager(self))
        if temp:
            root = Component(self, "temp-root", "", "Untitled", [])
            object.__setattr__(self, "_comps", {"root": root})
            object.__setattr__(self, "_root", root)

    @staticmethod
    def cast(obj):
        return obj if isinstance(obj, Design) else None

    @property
    def rootComponent(self):
        return self._root

    @property
    def allComponents(self):
        return _Coll(self, list(self._comps.values()))

    @property
    def parentDocument(self):
        return self._document

    @property
    def designType(self):
        return self._type

    @designType.setter
    def designType(self, v):
        object.__setattr__(self, "_type", v)

    @property
    def fusionUnitsManager(self):
        return self._units

    @property
    def exportManager(self):
        return self._export

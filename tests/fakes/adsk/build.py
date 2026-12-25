"""假 Fusion 的出入口：从结构清单字典造设计、异常、API_SURFACE、核对真接口的工具。"""
import copy
import math
import os
import re
import sys
from pathlib import Path

from . import core, fusion
from ._base import FakeCrash, FakeReadOnlyError, FakeState

__all__ = ["design_from_dict", "FakeCrash", "FakeReadOnlyError", "API_SURFACE", "real_api_dir", "missing_in_real_api"]

# 假 Fusion 的全部名字：类名 → 属性 / 方法 / 枚举值。真接口里查不到的名字不许进来（test_every_fake_name_exists_in_the_real_api）。
# 不列 fusion.STLExportOptions.isIncludingInvisibleBodies（p03：对隐藏实体无效，export 不用它，留着会让产品代码误用）。
API_SURFACE: dict[str, tuple[str, ...]] = {
    "adsk": ("doEvents",),
    "core.Application": ("get", "activeProduct", "activeDocument", "documents", "userInterface", "preferences"),
    "core.Preferences": ("materialPreferences",),
    "core.MaterialPreferences": ("defaultMaterial",),
    "core.Material": ("name", "appearance"),
    "core.Color": ("create", "cast", "red", "green", "blue", "opacity", "getColor"),
    "core.Property": ("cast", "id", "name", "isReadOnly", "parent"),
    "core.ColorProperty": ("cast", "id", "name", "isReadOnly", "parent", "value", "values", "hasMultipleValues"),
    "core.Properties": ("cast", "count", "item", "itemById", "itemByName"),
    "core.Appearance": ("cast", "id", "name", "hasTexture", "appearanceProperties", "color"),
    "core.Documents": ("add", "count"),
    "core.DocumentTypes": ("FusionDesignDocumentType",),
    "core.Document": ("name", "isSaved", "isModified", "dataFile", "products", "close"),
    "core.DataFile": ("id", "versionNumber"),
    "core.Products": ("itemByProductType", "count", "item"),
    "core.Product": ("parentDocument",),
    "core.Point3D": ("create", "x", "y", "z", "asArray"),
    "core.Vector3D": ("create", "x", "y", "z", "asArray"),
    "core.Point2D": ("create", "x", "y"),
    "core.Matrix3D": ("getCell", "asArray"),
    "core.BoundingBox3D": ("minPoint", "maxPoint"),
    "core.BoundingBox2D": ("minPoint", "maxPoint"),
    "core.Cylinder": ("cast", "origin", "axis", "radius"),
    "core.Plane": ("cast", "origin", "normal"),
    "core.SurfaceEvaluator": ("parametricRange",),
    "core.DialogResults": ("DialogError", "DialogOK", "DialogCancel", "DialogYes", "DialogNo"),
    "core.MessageBoxButtonTypes": ("OKButtonType", "OKCancelButtonType", "RetryCancelButtonType", "YesNoButtonType", "YesNoCancelButtonType"),
    "core.MessageBoxIconTypes": ("NoIconIconType", "QuestionIconType", "InformationIconType", "WarningIconType"),
    "core.UserInterface": ("messageBox", "createFileDialog", "createFolderDialog", "createProgressDialog"),
    "core.FileDialog": ("showOpen", "showSave", "title", "filter", "initialDirectory", "isMultiSelectEnabled", "filename", "filenames"),
    "core.FolderDialog": ("showDialog", "title", "initialDirectory", "folder"),
    "core.ProgressDialog": ("show", "hide", "progressValue", "message", "title", "wasCancelled", "isCancelButtonShown"),
    "fusion.Design": ("cast", "rootComponent", "allComponents", "designType", "fusionUnitsManager", "exportManager"),
    "fusion.DesignTypes": ("DirectDesignType", "ParametricDesignType"),
    "fusion.FusionUnitsManager": ("distanceDisplayUnits",),
    "fusion.DistanceUnits": ("MillimeterDistanceUnits", "CentimeterDistanceUnits"),
    "fusion.MeshRefinementSettings": ("MeshRefinementHigh", "MeshRefinementMedium", "MeshRefinementLow", "MeshRefinementCustom"),
    "fusion.Component": ("id", "revisionId", "name", "bRepBodies", "occurrences", "allOccurrences", "allJoints", "allAsBuiltJoints", "allRigidGroups", "isBodiesFolderLightBulbOn", "getPhysicalProperties"),
    "fusion.Occurrences": ("count", "item"),
    "fusion.OccurrenceList": ("count", "item"),
    "fusion.JointTypes": ("RigidJointType", "RevoluteJointType", "SliderJointType", "CylindricalJointType", "PinSlotJointType", "PlanarJointType", "BallJointType"),
    "fusion.JointList": ("count", "item"),
    "fusion.AsBuiltJointList": ("count", "item"),
    "fusion.RigidGroupList": ("count", "item"),
    "fusion.Joint": ("name", "isSuppressed", "isValid", "occurrenceOne", "occurrenceTwo", "geometryOrOriginOne", "geometryOrOriginTwo", "geometryOneTransform", "geometryTwoTransform", "jointMotion", "assemblyContext"),
    "fusion.AsBuiltJoint": ("name", "isSuppressed", "isValid", "occurrenceOne", "occurrenceTwo", "geometry", "transform", "jointMotion", "assemblyContext"),
    "fusion.JointGeometry": ("origin", "primaryAxisVector"),
    "fusion.JointOrigin": ("geometry", "transform", "primaryAxisVector"),
    "fusion.JointMotion": ("jointType",),
    "fusion.RigidJointMotion": ("jointType",),
    "fusion.RevoluteJointMotion": ("jointType", "rotationAxisVector", "rotationLimits"),
    "fusion.SliderJointMotion": ("jointType", "slideDirectionVector", "slideLimits"),
    "fusion.CylindricalJointMotion": ("jointType", "rotationAxisVector", "rotationLimits", "slideLimits"),
    "fusion.PinSlotJointMotion": ("jointType", "rotationAxisVector", "slideDirectionVector", "rotationLimits", "slideLimits"),
    "fusion.PlanarJointMotion": ("jointType", "normalDirectionVector", "rotationLimits", "primarySlideLimits", "secondarySlideLimits"),
    "fusion.BallJointMotion": ("jointType", "pitchLimits", "yawLimits", "rollLimits"),
    "fusion.JointLimits": ("isMinimumValueEnabled", "isMaximumValueEnabled", "minimumValue", "maximumValue"),
    "fusion.RigidGroup": ("name", "isSuppressed", "isValid", "occurrences", "assemblyContext"),
    "fusion.Occurrence": ("name", "fullPathName", "component", "transform2", "isLightBulbOn", "isVisible", "childOccurrences", "assemblyContext", "bRepBodies", "appearance"),
    "fusion.BRepBodies": ("count", "item", "add"),
    "fusion.BRepBody": ("name", "isLightBulbOn", "isTransient", "boundingBox", "faces", "deleteMe", "isSolid", "material", "appearance", "getPhysicalProperties"),
    "fusion.PhysicalProperties": ("mass", "volume", "density", "centerOfMass", "getXYZMomentsOfInertia"),
    "fusion.CalculationAccuracy": ("LowCalculationAccuracy",),
    "fusion.BRepFaces": ("count", "item"),
    "fusion.BRepFace": ("geometry", "area", "centroid", "edges", "evaluator", "isParamReversed"),
    "fusion.BRepEdges": ("count", "item"),
    "fusion.BRepEdge": ("startVertex", "endVertex"),
    "fusion.BRepVertex": ("geometry",),
    "fusion.TemporaryBRepManager": ("get", "copy", "createCylinderOrCone"),
    "fusion.ExportManager": ("createSTLExportOptions", "execute"),
    "fusion.STLExportOptions": ("geometry", "filename", "meshRefinement", "surfaceDeviation", "unitType", "isBinaryFormat", "sendToPrintUtility"),
}


def _fake_limits(design, raw_lim, *, is_angle: bool) -> fusion.JointLimits:
    if raw_lim is None:
        return fusion.JointLimits(design)
    lo, hi = (raw_lim["lower"], raw_lim["upper"]) if isinstance(raw_lim, dict) else raw_lim
    conv = math.radians if is_angle else (lambda v: float(v) / 10.0)
    return fusion.JointLimits(design, True, True, conv(float(lo)), conv(float(hi)))


def _fake_motion(design, kind: str, axis, raw_lim) -> fusion.JointMotion:
    vec3 = None if axis is None else core.Vector3D(*[float(c) for c in axis])
    if kind == "rigid":
        return fusion.RigidJointMotion(design)
    if kind == "revolute":
        return fusion.RevoluteJointMotion(design, vec3, _fake_limits(design, raw_lim, is_angle=True))
    if kind == "slider":
        return fusion.SliderJointMotion(design, vec3, _fake_limits(design, raw_lim, is_angle=False))
    if kind == "cylindrical":
        return fusion.CylindricalJointMotion(design, vec3, _fake_limits(design, raw_lim, is_angle=True))
    if kind == "pin_slot":
        return fusion.PinSlotJointMotion(design, vec3, None)
    if kind == "planar":
        return fusion.PlanarJointMotion(design, vec3)
    if kind == "ball":
        return fusion.BallJointMotion(design)
    raise ValueError(f"未知的假 Fusion 关节类型：{kind!r}")


def _expand_descendants(occs_by_path: dict[tuple[str, ...], fusion.Occurrence], p: tuple[str, ...]) -> list[fusion.Occurrence]:
    out = [occs_by_path[p]] if p in occs_by_path else []
    for k, occ in occs_by_path.items():
        if len(k) > len(p) and k[:len(p)] == p:
            out.append(occ)
    return out


def design_from_dict(d: dict, *, saved: bool = True, dirty: bool = False) -> fusion.Design:
    """§8.1 的结构清单字典（mm）→ 假设计（内部 cm、cm²、弧度；圆柱、平面条数不受 64 / 32 限制）。
    组件 id / revisionId 取 key / revision；文档取 d["document"]。
    saved / dirty 和字典里的文档状态取「更不利」的一边：任一说没保存就是没保存，任一说改过就是改过。"""
    doc = d["document"]
    design = fusion.Design(FakeState())
    comps = {cid: fusion.Component(design, c["key"], c["revision"], c["name"], copy.deepcopy(c["bodies"]))
             for cid, c in d["components"].items()}
    root = comps["c0"]
    occs = {rec["id"]: fusion.Occurrence(design, copy.deepcopy(rec)) for rec in d["instances"] if rec["id"] != 0}
    occs_by_path: dict[tuple[str, ...], fusion.Occurrence] = {}
    for rec in d["instances"]:
        if rec["id"] == 0:
            continue
        o = occs[rec["id"]]
        occs_by_path[tuple(rec["path"])] = o
        if rec["parent"] == 0:
            root._occs._items.append(o)
        else:
            occs[rec["parent"]]._children._items.append(o)
            object.__setattr__(o, "_parent", occs[rec["parent"]])
        root._all._items.append(o)
    for j in d.get("fusion_joints", ()):
        p1, p2 = tuple(j["occurrence_one"]), tuple(j["occurrence_two"])
        o1 = None if not p1 else occs_by_path[p1]
        o2 = None if not p2 else occs_by_path[p2]
        orig = j.get("origin_mm")
        pt_cm = None if orig is None else core.Point3D(orig[0] / 10.0, orig[1] / 10.0, orig[2] / 10.0)
        ax = j.get("axis")
        ax_v = None if ax is None else core.Vector3D(*[float(c) for c in ax])
        geo = None if pt_cm is None and ax_v is None else fusion.JointGeometry(design, pt_cm, ax_v)
        tr = None if orig is None else core.Matrix3D([1, 0, 0, orig[0] / 10.0, 0, 1, 0, orig[1] / 10.0, 0, 0, 1, orig[2] / 10.0, 0, 0, 0, 1])
        motion = _fake_motion(design, j["kind"], ax, j.get("limits"))
        root._all_joints._items.append(fusion.Joint(design, j["name"], o1, o2, motion, geo_one=geo, tr_one=tr))
    for g in d.get("rigid_groups", ()):
        inc = bool(g["include_children"])
        member_occs: list[fusion.Occurrence] = []
        seen_paths: set[tuple[str, ...]] = set()
        for raw_p in g["occurrences"]:
            p = tuple(raw_p)
            items = _expand_descendants(occs_by_path, p) if inc else ([occs_by_path[p]] if p in occs_by_path else [])
            for mo in items:
                mp = tuple(mo._rec["path"])
                if mp not in seen_paths:
                    seen_paths.add(mp)
                    member_occs.append(mo)
        root._all_rigid_groups._items.append(fusion.RigidGroup(design, g["name"], member_occs))
    object.__setattr__(design, "_comps", comps)
    object.__setattr__(design, "_root", root)
    object.__setattr__(design, "_doc_info", doc)
    core.Application._last_design = design
    core.Document(design, doc["name"], saved and bool(doc.get("saved", True)), dirty or bool(doc.get("dirty", False)),
                  doc.get("data_id"), doc.get("version_number"))
    return design


# ---------- 核对真接口 ----------
def real_api_dir() -> Path | None:
    """本机 Fusion 的 Api/Python/packages/adsk；找不到返回 None。有多个取 fusion.py 修改时间最新的。"""
    if sys.platform == "win32":
        base = os.environ.get("LOCALAPPDATA")
        root = Path(base) if base else None
        pattern = "Autodesk/webdeploy/production/*/Api/Python/packages/adsk"
    else:
        root = Path.home() / "Library" / "Application Support"
        pattern = "Autodesk/webdeploy/production/*/Autodesk Fusion.app/Contents/Api/Python/packages/adsk"
    if root is None or not root.is_dir():
        return None
    found = [p for p in root.glob(pattern) if (p / "fusion.py").is_file()]
    return max(found, key=lambda p: (p / "fusion.py").stat().st_mtime) if found else None


class _RealFile:
    """一个真接口定义文件：按类拆开，记下每个类的基类和类体。"""

    def __init__(self, path: Path):
        self.text = path.read_text(encoding="utf-8", errors="replace")
        lines = self.text.split("\n")
        self.bases: dict[str, list[str]] = {}
        self.body: dict[str, str] = {}
        start = None
        for i, line in enumerate(lines + ["end"]):
            m = re.match(r"class (\w+)\(([^)]*)\):", line)
            if start is not None and (m or (line and not line[0].isspace() and not line.startswith("#"))):
                self.body[start[0]] = "\n".join(lines[start[1]:i])
                start = None
            if m:
                self.bases[m.group(1)] = [b.strip() for b in m.group(2).split(",") if b.strip()]
                start = (m.group(1), i)


def missing_in_real_api(api_dir: Path) -> list[str]:
    """API_SURFACE 里在真接口里查不到的名字（"类名.名字" 的形式）。
    一个名字算存在：类体里有 def 名字( / def _get_名字( / 名字 = ；或顶格有 类名.名字 = （cast 和属性都是这样挂上去的）；基类里有也算。
    "adsk" 一行：core.py 里有 sys.modules['adsk'].名字 = ，或 defs/adsk/__init__.py 里有 def 名字(。"""
    files = {"core": _RealFile(api_dir / "core.py"), "fusion": _RealFile(api_dir / "fusion.py")}

    def has(mod, cls, name, seen=()):
        f = files[mod]
        if cls not in f.body or cls in seen:
            return False
        if re.search(rf"^\s+(def (_get_)?{re.escape(name)}\(|{re.escape(name)} = )", f.body[cls], re.M):
            return True
        if re.search(rf"^{re.escape(cls)}\.{re.escape(name)} = ", f.text, re.M):
            return True
        for base in f.bases.get(cls, []):
            bmod, _, bname = base.rpartition(".")
            bmod = bmod.split(".")[-1] if bmod else mod
            if bmod in files and has(bmod, bname, name, seen + (cls,)):
                return True
        return False

    out = []
    for row, names in API_SURFACE.items():
        if row == "adsk":
            init = api_dir / "defs" / "adsk" / "__init__.py"
            init_text = init.read_text(encoding="utf-8", errors="replace") if init.is_file() else ""
            for n in names:
                if f"sys.modules['adsk'].{n} = " not in files["core"].text and not re.search(rf"^def {re.escape(n)}\(", init_text, re.M):
                    out.append(f"adsk.{n}")
            continue
        mod, cls = row.split(".", 1)
        out += [f"{row}.{n}" for n in names if not has(mod, cls, n)]
    return out

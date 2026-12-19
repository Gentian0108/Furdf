"""假 Fusion 的出入口：从结构清单字典造设计、异常、API_SURFACE、核对真接口的工具。"""
import copy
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
    "core.Material": ("name",),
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
    "fusion.Component": ("id", "revisionId", "name", "bRepBodies", "occurrences", "allOccurrences", "isBodiesFolderLightBulbOn", "getPhysicalProperties"),
    "fusion.Occurrences": ("count", "item"),
    "fusion.OccurrenceList": ("count", "item"),
    "fusion.Occurrence": ("name", "fullPathName", "component", "transform2", "isLightBulbOn", "isVisible", "childOccurrences", "assemblyContext", "bRepBodies"),
    "fusion.BRepBodies": ("count", "item", "add"),
    "fusion.BRepBody": ("name", "isLightBulbOn", "isTransient", "boundingBox", "faces", "deleteMe", "isSolid", "material", "getPhysicalProperties"),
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


def design_from_dict(d: dict, *, saved: bool = True, dirty: bool = False) -> fusion.Design:
    """§8.1 的结构清单字典（mm）→ 假设计（内部 cm、cm²；圆柱、平面条数不受 64 / 32 限制）。
    组件 id / revisionId 取 key / revision；文档取 d["document"]。
    saved / dirty 和字典里的文档状态取「更不利」的一边：任一说没保存就是没保存，任一说改过就是改过。"""
    doc = d["document"]
    design = fusion.Design(FakeState())
    comps = {cid: fusion.Component(design, c["key"], c["revision"], c["name"], copy.deepcopy(c["bodies"]))
             for cid, c in d["components"].items()}
    root = comps["c0"]
    occs = {rec["id"]: fusion.Occurrence(design, copy.deepcopy(rec)) for rec in d["instances"] if rec["id"] != 0}
    for rec in d["instances"]:
        if rec["id"] == 0:
            continue
        o = occs[rec["id"]]
        if rec["parent"] == 0:
            root._occs._items.append(o)
        else:
            occs[rec["parent"]]._children._items.append(o)
            object.__setattr__(o, "_parent", occs[rec["parent"]])
        root._all._items.append(o)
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

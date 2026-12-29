"""OpenCASCADE (OCP) STEP 导入子进程探针脚本源码常量。纯标准库字符串定义。"""

__all__ = ["PROBE_SRC"]

PROBE_SRC = '''"""由 Furdf 写出，用 OpenCASCADE (OCP) 读取 STEP 装配体并导出结构清单与二进制 STL。
用法：python step_probe.py <参数 json> <结果 json>
"""
import json
import math
import os
import re
import shutil
import struct
import sys
import tempfile
from pathlib import Path

from OCP.Bnd import Bnd_Box
from OCP.BRep import BRep_Tool
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.BRepBndLib import BRepBndLib
from OCP.BRepGProp import BRepGProp
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane
from OCP.gp import gp_Trsf
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_AsciiString, TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_Tool
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_COMPOUND, TopAbs_FACE, TopAbs_REVERSED, TopAbs_SHELL, TopAbs_SOLID, TopAbs_VERTEX
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS, TopoDS_Iterator
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_ColorCurv, XCAFDoc_ColorGen, XCAFDoc_ColorSurf, XCAFDoc_ColorTool, XCAFDoc_DocumentTool

try:
    from OCP.TDF import TDF_LabelSequence as LabelSeq
except ImportError:
    from OCP.OCP.collections import Sequence_TDF_Label as LabelSeq

try:
    from OCP.TDataStd import TDataStd_TreeNode
    from OCP.XCAFDoc import XCAFDoc, XCAFDoc_Material, XCAFDoc_MaterialTool
except Exception:
    TDataStd_TreeNode = XCAFDoc = XCAFDoc_Material = XCAFDoc_MaterialTool = None

STL_REC = struct.Struct("<12fH")
STL_HEADER = b"Furdf mesh".ljust(80, b" ")
SYNTH_MAT_RE = re.compile(r"^(?:NONE|NULL|N/A|NA|UNDEFINED|UNKNOWN|\\?|-)+$", re.IGNORECASE)
SYNTH_PRODUCT_RE = re.compile(
    r"^(?:=>\\[[^\\]]+\\]|Open CASCADE STEP translator\\b.*|NONE|COMPOUND|SOLID|SHELL)$",
    re.IGNORECASE,
)
SYNTH_OCC_RE = re.compile(
    r"^(?:=>\\[[^\\]]+\\]|NAUO\\d+|Open CASCADE STEP translator\\b.*|NONE)$",
    re.IGNORECASE,
)
TAIL_INST_RE = re.compile(r"^(.*):(\\d+)$", re.DOTALL)


def fnum(v: float) -> float:
    x = float(v)
    return (0.0 if x == 0.0 else x) if math.isfinite(x) else 0.0


def mat4_identity() -> list[float]:
    return [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0]


def mat4_from_trsf(tr: gp_Trsf) -> list[float]:
    out = [fnum(tr.Value(r, c)) for r in (1, 2, 3) for c in (1, 2, 3, 4)]
    out.extend((0.0, 0.0, 0.0, 1.0))
    return out


def mat4_mul(a: list[float], b: list[float]) -> list[float]:
    return [fnum(sum(a[r * 4 + k] * b[k * 4 + c] for k in range(4))) for r in range(4) for c in range(4)]


def trsf_mirrored(tr: gp_Trsf) -> bool:
    return bool(tr.VectorialPart().Determinant() < 0.0)


def mat4_det3(m: list[float]) -> float:
    return (
        m[0] * (m[5] * m[10] - m[6] * m[9])
        - m[1] * (m[4] * m[10] - m[6] * m[8])
        + m[2] * (m[4] * m[9] - m[5] * m[8])
    )


def label_entry(lbl: TDF_Label) -> str:
    asc = TCollection_AsciiString()
    TDF_Tool.Entry_s(lbl, asc)
    return asc.ToCString()


def raw_label_name(lbl: TDF_Label) -> str:
    attr = TDataStd_Name()
    if lbl.FindAttribute(TDataStd_Name.GetID_s(), attr):
        return TCollection_AsciiString(attr.Get()).ToCString().strip()
    return ""


def clean_product_name(raw: str) -> str:
    s = "".join(ch for ch in raw if ch >= " ").strip()
    if not s or SYNTH_PRODUCT_RE.fullmatch(s):
        return ""
    return s


def clean_occ_name(raw: str, raw_ref_was_synth: bool) -> str:
    s = "".join(ch for ch in raw if ch >= " ").strip()
    if not s or SYNTH_OCC_RE.fullmatch(s):
        return ""
    if raw_ref_was_synth and s.isdigit():
        return ""
    return s


def clean_material_name(raw: str) -> str:
    s = "".join(ch for ch in raw if ch >= " ").strip()
    return "" if (not s or SYNTH_MAT_RE.fullmatch(s)) else s


def normalize_xcaf_density(raw_val: object, dens_name: str = "", dens_type: str = "", kilo_gram_step: bool = False) -> float | None:
    try:
        v = float(raw_val)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(v) or v <= 0.0:
        return None
    u = f"{dens_name} {dens_type}".lower()
    has_cm = "centim" in u or "cm^3" in u or "cm3" in u or "cm-3" in u
    if 100.0 <= v <= 30000.0:
        v = v / 1000.0
    elif 5e-5 <= v < 0.05 and not has_cm and (
        kilo_gram_step or any(tok in u for tok in ("millim", "mm^3", "mm3", "mm-3", "kilogram", "kg/", "kg "))
    ):
        v = v * 1000.0
    elif 5e-8 <= v < 5e-5 and ("kilogram" in u or "kg" in u) and ("millim" in u or "mm" in u):
        v = v * 1e6
    return fnum(round(v, 6)) if (math.isfinite(v) and 0.05 <= v <= 30.0) else None


def qc_to_rgba(qc: Quantity_Color) -> list[float]:
    r, g, b = qc.Values(Quantity_TOC_sRGB)
    return [round(min(1.0, max(0.0, float(v))), 4) + 0.0 for v in (r, g, b)] + [1.0]


def color_on_label(lbl: TDF_Label) -> list[float] | None:
    if lbl.IsNull():
        return None
    qc = Quantity_Color()
    for kind in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv):
        if XCAFDoc_ColorTool.GetColor_s(lbl, kind, qc):
            return qc_to_rgba(qc)
    return None


def color_on_shape(ct: XCAFDoc_ColorTool, shape) -> list[float] | None:
    if shape is None or shape.IsNull():
        return None
    qc = Quantity_Color()
    for kind in (XCAFDoc_ColorSurf, XCAFDoc_ColorGen, XCAFDoc_ColorCurv):
        if ct.GetColor(shape, kind, qc):
            return qc_to_rgba(qc)
    return None


def write_binary_stl(path: Path, tris: list[tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]]) -> int:
    recs = []
    for a, b, c in tris:
        ux, uy, uz = b[0] - a[0], b[1] - a[1], b[2] - a[2]
        vx, vy, vz = c[0] - a[0], c[1] - a[1], c[2] - a[2]
        nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
        ln = math.sqrt(nx * nx + ny * ny + nz * nz)
        if ln > 1e-20:
            nx, ny, nz = nx / ln, ny / ln, nz / ln
        else:
            nx = ny = nz = 0.0
        recs.append(STL_REC.pack(nx, ny, nz, a[0], a[1], a[2], b[0], b[1], b[2], c[0], c[1], c[2], 0))
    with open(path, "wb") as fh:
        fh.write(STL_HEADER)
        fh.write(struct.pack("<I", len(recs)))
        fh.writelines(recs)
    return len(recs)


def tessellate_and_extract_tris(body_shape, surface_dev_mm: float):
    BRepMesh_IncrementalMesh(body_shape, surface_dev_mm, False, 0.2, True)
    tris = _collect_tris(body_shape)
    if not tris and surface_dev_mm > 1e-4:
        BRepMesh_IncrementalMesh(body_shape, max(1e-4, surface_dev_mm * 0.1), False, 0.15, True)
        tris = _collect_tris(body_shape)
    return tris


def _collect_tris(body_shape):
    tris = []
    exp = TopExp_Explorer(body_shape, TopAbs_FACE)
    while exp.More():
        face = TopoDS.Face(exp.Current())
        exp.Next()
        rev = face.Orientation() == TopAbs_REVERSED
        loc = TopLoc_Location()
        tri = BRep_Tool.Triangulation_s(face, loc)
        if tri is None:
            continue
        has_tr = not loc.IsIdentity()
        trsf = loc.Transformation()
        nodes = []
        for idx in range(1, tri.NbNodes() + 1):
            pt = tri.Node(idx)
            if has_tr:
                pt = pt.Transformed(trsf)
            nodes.append((fnum(pt.X()), fnum(pt.Y()), fnum(pt.Z())))
        for idx in range(1, tri.NbTriangles() + 1):
            i1, i2, i3 = tri.Triangle(idx).Get()
            if rev:
                i2, i3 = i3, i2
            tris.append((nodes[i1 - 1], nodes[i2 - 1], nodes[i3 - 1]))
    return tris


def scan_body_shape(
    body_shape,
    is_solid: bool,
    body_idx: int,
    body_name: str,
    fallback_color: list[float] | None,
    ct: XCAFDoc_ColorTool,
    surface_dev_mm: float,
    density_g_cm3: float,
    default_material: str,
    max_cyl: int,
    max_plane: int,
):
    tris = tessellate_and_extract_tris(body_shape, surface_dev_mm)

    bb = Bnd_Box()
    BRepBndLib.AddOptimal_s(body_shape, bb, True, False)
    if bb.IsVoid():
        bbox_min = [0.0, 0.0, 0.0]
        bbox_max = [0.0, 0.0, 0.0]
    else:
        lo, hi = bb.CornerMin(), bb.CornerMax()
        bbox_min = [fnum(lo.X()), fnum(lo.Y()), fnum(lo.Z())]
        bbox_max = [fnum(hi.X()), fnum(hi.Y()), fnum(hi.Z())]

    cyls = []
    planes = []
    face_color_areas: dict[tuple[float, ...], float] = {}

    fexp = TopExp_Explorer(body_shape, TopAbs_FACE)
    while fexp.More():
        face = TopoDS.Face(fexp.Current())
        fexp.Next()
        sprops = GProp_GProps()
        BRepGProp.SurfaceProperties_s(face, sprops)
        area = fnum(max(0.0, float(sprops.Mass())))
        fc = color_on_shape(ct, face)
        if fc is not None and area > 0.0:
            tfc = tuple(fc)
            face_color_areas[tfc] = face_color_areas.get(tfc, 0.0) + area

        surf = BRepAdaptor_Surface(face, True)
        stype = surf.GetType()
        rev = face.Orientation() == TopAbs_REVERSED
        if stype == GeomAbs_Cylinder:
            cyl = surf.Cylinder()
            radius = fnum(cyl.Radius())
            loc_p = cyl.Axis().Location()
            dir_v = cyl.Axis().Direction()
            origin = [fnum(loc_p.X()), fnum(loc_p.Y()), fnum(loc_p.Z())]
            ax_raw = (float(dir_v.X()), float(dir_v.Y()), float(dir_v.Z()))
            aln = math.sqrt(sum(c * c for c in ax_raw))
            if aln <= 1e-12:
                continue
            axis = [fnum(c / aln) for c in ax_raw]
            ts = []
            vexp = TopExp_Explorer(face, TopAbs_VERTEX)
            while vexp.More():
                vp = BRep_Tool.Pnt_s(TopoDS.Vertex(vexp.Current()))
                vexp.Next()
                ts.append(
                    (float(vp.X()) - origin[0]) * axis[0]
                    + (float(vp.Y()) - origin[1]) * axis[1]
                    + (float(vp.Z()) - origin[2]) * axis[2]
                )
            tloc = TopLoc_Location()
            ftri = BRep_Tool.Triangulation_s(face, tloc)
            if ftri is not None:
                has_tr = not tloc.IsIdentity()
                ftr = tloc.Transformation()
                for n_idx in range(1, ftri.NbNodes() + 1):
                    np_pt = ftri.Node(n_idx)
                    if has_tr:
                        np_pt = np_pt.Transformed(ftr)
                    ts.append(
                        (float(np_pt.X()) - origin[0]) * axis[0]
                        + (float(np_pt.Y()) - origin[1]) * axis[1]
                        + (float(np_pt.Z()) - origin[2]) * axis[2]
                    )
            if ts:
                t_min, t_max = fnum(min(ts)), fnum(max(ts))
            else:
                v0, v1 = float(surf.FirstVParameter()), float(surf.LastVParameter())
                t_min, t_max = fnum(min(v0, v1)), fnum(max(v0, v1))
            cyls.append({
                "radius": radius,
                "origin": origin,
                "axis": axis,
                "t_min": t_min,
                "t_max": t_max,
                "area": area,
            })
        elif stype == GeomAbs_Plane:
            pln = surf.Plane()
            nd = pln.Axis().Direction()
            nx, ny, nz = float(nd.X()), float(nd.Y()), float(nd.Z())
            nln = math.sqrt(nx * nx + ny * ny + nz * nz)
            if nln <= 1e-12:
                continue
            nx, ny, nz = nx / nln, ny / nln, nz / nln
            if rev:
                nx, ny, nz = -nx, -ny, -nz
            if area > 0.0:
                c_pt = sprops.CentreOfMass()
            else:
                c_pt = pln.Location()
            planes.append({
                "origin": [fnum(c_pt.X()), fnum(c_pt.Y()), fnum(c_pt.Z())],
                "normal": [fnum(nx), fnum(ny), fnum(nz)],
                "area": area,
            })

    cyls.sort(key=lambda c: (-c["area"], -c["radius"]))
    planes.sort(key=lambda p: -p["area"])
    truncated = len(cyls) > max_cyl or len(planes) > max_plane

    if is_solid:
        vprops = GProp_GProps()
        BRepGProp.VolumeProperties_s(body_shape, vprops)
        vol_mm3 = fnum(abs(float(vprops.Mass())))
        density_kg_mm3 = density_g_cm3 * 1e-6
        mass_kg = fnum(vol_mm3 * density_kg_mm3)
        if mass_kg > 0.0:
            com_p = vprops.CentreOfMass()
            cx, cy, cz = fnum(com_p.X()), fnum(com_p.Y()), fnum(com_p.Z())
            imat = vprops.MatrixOfInertia()
            # GProp_GProps.MatrixOfInertia() 给出的是绕质心 com 的体积惯量张量（积项已带负号 -∫(x-cx)(y-cy)dV）
            ic_xx = float(imat.Value(1, 1)) * density_kg_mm3
            ic_yy = float(imat.Value(2, 2)) * density_kg_mm3
            ic_zz = float(imat.Value(3, 3)) * density_kg_mm3
            ic_xy = float(imat.Value(1, 2)) * density_kg_mm3
            ic_yz = float(imat.Value(2, 3)) * density_kg_mm3
            ic_xz = float(imat.Value(1, 3)) * density_kg_mm3
            # 平行轴定理移到组件局部坐标系原点 (0, 0, 0)，与 structure.MassProps 约定（kg·mm²）严格一致
            inertia = [
                fnum(ic_xx + mass_kg * (cy * cy + cz * cz)),
                fnum(ic_yy + mass_kg * (cx * cx + cz * cz)),
                fnum(ic_zz + mass_kg * (cx * cx + cy * cy)),
                fnum(ic_xy - mass_kg * cx * cy),
                fnum(ic_yz - mass_kg * cy * cz),
                fnum(ic_xz - mass_kg * cx * cz),
            ]
            com = [cx, cy, cz]
        else:
            com = [0.0, 0.0, 0.0]
            inertia = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        phys = {"solid": True, "material": default_material, "density_g_cm3": float(density_g_cm3),
                "volume_mm3": vol_mm3, "mass_kg": mass_kg, "com": com, "inertia": inertia}
    else:
        phys = {"solid": False, "material": default_material, "density_g_cm3": float(density_g_cm3),
                "volume_mm3": 0.0, "mass_kg": 0.0, "com": [0.0, 0.0, 0.0], "inertia": [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]}

    body_color = color_on_shape(ct, body_shape)
    if body_color is None:
        body_color = fallback_color
    if body_color is None and face_color_areas:
        best_rgba = max(face_color_areas.items(), key=lambda kv: kv[1])[0]
        body_color = list(best_rgba)

    body_dict = {"index": body_idx, "name": body_name, "visible": True, "bbox": [bbox_min, bbox_max],
                 "cylinders": cyls[:max_cyl], "planes": planes[:max_plane], "truncated": truncated, "phys": phys}
    if body_color is not None:
        body_dict["color"] = body_color
    return body_dict, tris


def extract_bodies_of_shape(shape) -> list[tuple[object, bool]]:
    out = []
    if shape is None or shape.IsNull():
        return out
    sexp = TopExp_Explorer(shape, TopAbs_SOLID)
    while sexp.More():
        out.append((TopoDS.Solid(sexp.Current()), True))
        sexp.Next()
    # 只收不属于任何 SOLID 的开放壳体（避免把实体外表面重复当成面实体扫第二遍）
    sh_exp = TopExp_Explorer(shape, TopAbs_SHELL, TopAbs_SOLID)
    while sh_exp.More():
        out.append((TopoDS.Shell(sh_exp.Current()), False))
        sh_exp.Next()
    return out


def resolve_referred(st, lbl: TDF_Label) -> TDF_Label:
    cur, seen = lbl, set()
    while st.IsReference_s(cur):
        if (ent := label_entry(cur)) in seen:
            break
        seen.add(ent)
        nxt = TDF_Label()
        if not st.GetReferredShape_s(cur, nxt) or nxt.IsNull():
            break
        cur = nxt
    return cur


def resolve_referred_with_mat(st, lbl: TDF_Label, mat_fn) -> tuple[TDF_Label, tuple[str, float] | None]:
    cur, seen, occ_mat = lbl, set(), None
    while st.IsReference_s(cur):
        if occ_mat is None:
            occ_mat = mat_fn(cur)
        if (ent := label_entry(cur)) in seen:
            break
        seen.add(ent)
        nxt = TDF_Label()
        if not st.GetReferredShape_s(cur, nxt) or nxt.IsNull():
            break
        cur = nxt
    return cur, occ_mat


def main(args_path: str, out_path: str) -> None:
    with open(args_path, encoding="utf-8") as fh:
        args = json.load(fh)

    def write_out(payload: dict) -> None:
        with open(out_path, "w", encoding="utf-8") as out_fh:
            json.dump(payload, out_fh, ensure_ascii=False)

    step_path = str(args["step_path"])
    meshes_dir = Path(args["meshes_dir"])
    meshes_dir.mkdir(parents=True, exist_ok=True)
    doc_name = str(args["doc_name"])
    revision = str(args["revision"])
    surface_dev_mm = float(args["surface_deviation_mm"])
    density_g_cm3 = float(args["density_g_cm3"])
    default_material = str(args["default_material"])
    max_cyl = int(args["max_cyl"])
    max_plane = int(args["max_plane"])

    tmp_copy_dir = None
    read_target = step_path
    kilo_gram_step = False
    try:
        if sys.platform == "win32" and not step_path.isascii():
            tmp_copy_dir = tempfile.mkdtemp(prefix="furdf_ocp_")
            read_target = os.path.join(tmp_copy_dir, "input.step")
            shutil.copyfile(step_path, read_target)
        try:
            with open(read_target, "rb") as sfh:
                kilo_gram_step = b".KILO.,.GRAM." in sfh.read()
        except Exception:
            kilo_gram_step = False

        app = XCAFApp_Application.GetApplication_s()
        doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
        app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)

        Interface_Static.SetCVal_s("xstep.cascade.unit", "MM")
        reader = STEPCAFControl_Reader()
        Interface_Static.SetCVal_s("xstep.cascade.unit", "MM")
        Interface_Static.SetCVal_s("read.stepcaf.codepage", "UTF8")
        if hasattr(reader, "ChangeReader") and hasattr(reader.ChangeReader(), "SetSystemLengthUnit"):
            reader.ChangeReader().SetSystemLengthUnit(1.0)
        reader.SetNameMode(True)
        reader.SetColorMode(True)
        try:
            if hasattr(reader, "SetMatMode"):
                reader.SetMatMode(True)
            elif hasattr(reader, "SetMaterialMode"):
                reader.SetMaterialMode(True)
        except Exception:
            pass
        status = reader.ReadFile(read_target)
        if status != IFSelect_RetDone:
            write_out({"status": "error", "code": "E701", "message": f"OpenCASCADE 读取 STEP 文件失败（状态码 {int(status)}）"})
            return
        if not reader.Transfer(doc):
            write_out({"status": "error", "code": "E701", "message": "OpenCASCADE 解析 STEP 几何结构失败"})
            return
    finally:
        if tmp_copy_dir is not None:
            shutil.rmtree(tmp_copy_dir, ignore_errors=True)

    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    mat_by_entry: dict[str, tuple[str, float]] = {}

    def _read_mat_attr(ml: TDF_Label) -> tuple[str, float] | None:
        if XCAFDoc_Material is None or ml.IsNull() or not ml.IsAttribute(XCAFDoc_Material.GetID_s()):
            return None
        attr = XCAFDoc_Material()
        if not ml.FindAttribute(XCAFDoc_Material.GetID_s(), attr):
            return None
        nm_h, dn_h, dt_h = attr.GetName(), attr.GetDensName(), attr.GetDensValType()
        raw_nm = (nm_h.ToCString() if nm_h is not None else "") or raw_label_name(ml)
        dens = normalize_xcaf_density(
            attr.GetDensity(),
            dn_h.ToCString() if dn_h is not None else "",
            dt_h.ToCString() if dt_h is not None else "",
            kilo_gram_step,
        )
        return None if dens is None else (clean_material_name(raw_nm) or f"STEP ({dens:g} g/cm³)", dens)

    try:
        if XCAFDoc_MaterialTool is not None and hasattr(XCAFDoc_DocumentTool, "MaterialTool_s"):
            mt = XCAFDoc_DocumentTool.MaterialTool_s(doc.Main())
            mat_seq = LabelSeq()
            mt.GetMaterialLabels(mat_seq)
            guid = XCAFDoc.MaterialRefGUID_s() if XCAFDoc is not None else None
            for m_idx in range(1, mat_seq.Length() + 1):
                ml = mat_seq.Value(m_idx)
                if (info := _read_mat_attr(ml)) is not None and guid is not None and TDataStd_TreeNode is not None and ml.IsAttribute(guid):
                    tn = TDataStd_TreeNode()
                    if ml.FindAttribute(guid, tn):
                        cur_tn = tn.First() if tn.HasFirst() else None
                        while cur_tn is not None:
                            if not (sh_lbl := cur_tn.Label()).IsNull():
                                mat_by_entry[label_entry(sh_lbl)] = info
                            cur_tn = cur_tn.Next() if cur_tn.HasNext() else None
    except Exception:
        mat_by_entry.clear()

    def material_on_label(lbl: TDF_Label | None) -> tuple[str, float] | None:
        if lbl is None or lbl.IsNull():
            return None
        if (ent := label_entry(lbl)) in mat_by_entry:
            return mat_by_entry[ent]
        try:
            if (direct := _read_mat_attr(lbl)) is not None:
                mat_by_entry[ent] = direct
                return direct
            if XCAFDoc_MaterialTool is not None:
                dfs = float(XCAFDoc_MaterialTool.GetDensityForShape_s(lbl))
                if dfs > 0.0 and (dens := normalize_xcaf_density(dfs * 1000.0, "", "", kilo_gram_step)) is not None:
                    mat_by_entry[ent] = (f"STEP ({dens:g} g/cm³)", dens)
                    return mat_by_entry[ent]
        except Exception:
            return None
        return None

    free_seq = LabelSeq()
    st.GetFreeShapes(free_seq)
    free_labels = [free_seq.Value(i) for i in range(1, free_seq.Length() + 1)]
    if not free_labels:
        write_out({"status": "error", "code": "E701", "message": "STEP 文件里没有任何几何体"})
        return

    components: dict[str, dict] = {}
    comp_by_token: dict[str, str] = {}
    instances: list[dict] = []
    manifest_rows: list[dict] = []
    unnamed_counter = [0]
    stl_seq = [0]

    def next_part_name() -> str:
        unnamed_counter[0] += 1
        return f"Part_{unnamed_counter[0]}"

    def register_shape_component(
        token: str,
        comp_name: str,
        shape,
        lbl: TDF_Label | None,
        is_assembly: bool,
        occ_mat: tuple[str, float] | None = None,
        inh_mat: tuple[str, float] | None = None,
    ) -> str:
        if token in comp_by_token:
            return comp_by_token[token]
        cid = f"c{len(components)}"
        comp_by_token[token] = cid
        comp_key = f"step-{cid}"
        bodies_out = []
        if not is_assembly and shape is not None and not shape.IsNull():
            lbl_col = (color_on_label(lbl) if lbl is not None else None) or color_on_shape(ct, shape)
            ref_mat = material_on_label(lbl)
            raw_bodies = extract_bodies_of_shape(shape)
            for b_idx, (b_shape, is_solid) in enumerate(raw_bodies):
                b_name = ""
                sub_lbl = TDF_Label()
                if st.FindShape(b_shape, sub_lbl) and not sub_lbl.IsNull():
                    if lbl is None or label_entry(sub_lbl) != label_entry(lbl):
                        b_name = clean_product_name(raw_label_name(sub_lbl))
                if not b_name:
                    b_name = f"实体{b_idx + 1}"
                sub_col = (color_on_label(sub_lbl) if not sub_lbl.IsNull() else None) or lbl_col
                sub_mat = material_on_label(sub_lbl) if not sub_lbl.IsNull() else None
                b_mat_name, b_dens = occ_mat or sub_mat or ref_mat or inh_mat or (default_material, density_g_cm3)
                b_dict, tris = scan_body_shape(
                    b_shape, is_solid, b_idx, b_name, sub_col, ct, surface_dev_mm, b_dens, b_mat_name, max_cyl, max_plane,
                )
                bodies_out.append(b_dict)
                stl_seq[0] += 1
                stl_name = f"{stl_seq[0]:05d}.stl"
                tri_cnt = write_binary_stl(meshes_dir / stl_name, tris)
                manifest_rows.append({
                    "key": comp_key, "revision": revision, "body": b_idx, "file": stl_name, "tri": tri_cnt,
                    "unit_mm": 1.0, "mode": "custom", "surface_deviation_mm": surface_dev_mm, "preset": None, "visible": True,
                })
        components[cid] = {"key": comp_key, "revision": revision, "name": comp_name, "bodies": bodies_out}
        return cid

    def assign_sibling_instance_names(items: list[tuple[str, str]]) -> list[str]:
        """items: [(comp_name, explicit_occ_name_or_empty), ...] -> 同父级下同组件名按 Comp:1, Comp:2 编号。"""
        used: set[str] = set()
        raw_counts: dict[str, int] = {}
        for _cname, occ_n in items:
            if occ_n:
                raw_counts[occ_n] = raw_counts.get(occ_n, 0) + 1
        out: list[str] = []
        seq_by_base: dict[str, int] = {}
        for cname, occ_n in items:
            if occ_n and occ_n != cname and raw_counts.get(occ_n, 0) == 1:
                used.add(occ_n)
                out.append(occ_n)
                continue
            if occ_n and TAIL_INST_RE.match(occ_n) and raw_counts.get(occ_n, 0) == 1 and occ_n not in used:
                used.add(occ_n)
                out.append(occ_n)
                continue
            base = occ_n if (occ_n and occ_n != cname) else cname
            k = seq_by_base.get(base, 0) + 1
            while f"{base}:{k}" in used:
                k += 1
            seq_by_base[base] = k
            inst_name = f"{base}:{k}"
            used.add(inst_name)
            out.append(inst_name)
        return out

    def _comp_token(base_tok: str, ref_lbl: TDF_Label | None, occ_mat: tuple[str, float] | None, inh_mat: tuple[str, float] | None) -> str:
        eff_ovr = occ_mat or (inh_mat if material_on_label(ref_lbl) is None else None)
        return base_tok if eff_ovr is None else f"{base_tok}@mat:{eff_ovr[0]}:{eff_ovr[1]:.6g}"

    def walk_assembly_children(
        asm_lbl: TDF_Label,
        parent_rec: dict,
        anc_entries: frozenset[str],
        base_mat: list[float] | None = None,
        inh_mat: tuple[str, float] | None = None,
    ) -> None:
        comp_seq = LabelSeq()
        st.GetComponents_s(asm_lbl, comp_seq)
        n_kids = comp_seq.Length()
        if n_kids == 0:
            return
        parent_mat = parent_rec["transform"] if base_mat is None else base_mat
        staged_kids = []
        name_pairs: list[tuple[str, str]] = []
        for idx in range(1, n_kids + 1):
            occ_lbl = comp_seq.Value(idx)
            ref_lbl, occ_mat = resolve_referred_with_mat(st, occ_lbl, material_on_label)
            ref_ent = label_entry(ref_lbl)
            if ref_ent in anc_entries:
                continue
            is_asm = bool(st.IsAssembly_s(ref_lbl))
            ref_raw = raw_label_name(ref_lbl)
            ref_clean = clean_product_name(ref_raw)
            ref_was_synth = not bool(ref_clean)
            ctok = ref_ent if is_asm else _comp_token(ref_ent, ref_lbl, occ_mat, inh_mat)
            if ctok in comp_by_token:
                cid = comp_by_token[ctok]
                comp_name = components[cid]["name"]
            else:
                comp_name = ref_clean or next_part_name()
                ref_shape = None if is_asm else st.GetShape_s(ref_lbl)
                cid = register_shape_component(ctok, comp_name, ref_shape, ref_lbl, is_asm, occ_mat=occ_mat, inh_mat=inh_mat)
            occ_clean = clean_occ_name(raw_label_name(occ_lbl), ref_was_synth)
            loc = st.GetLocation_s(occ_lbl)
            local_tr = loc.Transformation()
            local_mat = mat4_from_trsf(local_tr)
            world_mat = mat4_mul(parent_mat, local_mat)
            mirrored = bool(mat4_det3(world_mat) < 0.0)
            occ_col = color_on_label(occ_lbl)
            kid_inh = occ_mat or material_on_label(ref_lbl) or inh_mat
            staged_kids.append((cid, ref_lbl, ref_ent, is_asm, world_mat, mirrored, occ_col, kid_inh))
            name_pairs.append((comp_name, occ_clean))

        inst_names = assign_sibling_instance_names(name_pairs)
        for (cid, ref_lbl, ref_ent, is_asm, world_mat, mirrored, occ_col, kid_inh), inst_name in zip(staged_kids, inst_names):
            path = [*parent_rec["path"], inst_name]
            rec = {"id": len(instances), "parent": parent_rec["id"], "component": cid, "name": inst_name, "path": path,
                   "transform": world_mat, "mirrored": mirrored, "visible": True, "effective_visible": True}
            if occ_col is not None:
                rec["color"] = occ_col
            instances.append(rec)
            if is_asm:
                walk_assembly_children(ref_lbl, rec, anc_entries | {ref_ent}, inh_mat=kid_inh)

    ident = mat4_identity()
    single_root_asm = len(free_labels) == 1 and st.IsAssembly_s(resolve_referred(st, free_labels[0]))

    if single_root_asm:
        fl0 = free_labels[0]
        root_lbl, fl0_mat = resolve_referred_with_mat(st, fl0, material_on_label)
        root_ent = label_entry(root_lbl)
        root_name = clean_product_name(raw_label_name(fl0)) or clean_product_name(raw_label_name(root_lbl)) or doc_name
        c0 = register_shape_component(f"root:{root_ent}", root_name, None, root_lbl, True)
        instances.append({"id": 0, "parent": None, "component": c0, "name": "", "path": [],
                          "transform": ident, "mirrored": False, "visible": True, "effective_visible": True})
        root_base = mat4_from_trsf(st.GetLocation_s(fl0).Transformation()) if st.IsReference_s(fl0) else ident
        walk_assembly_children(root_lbl, instances[0], frozenset({root_ent}), base_mat=root_base,
                               inh_mat=fl0_mat or material_on_label(root_lbl))
    else:
        c0 = register_shape_component("root:0", doc_name, None, None, True)
        instances.append({"id": 0, "parent": None, "component": c0, "name": "", "path": [],
                          "transform": ident, "mirrored": False, "visible": True, "effective_visible": True})
        top_staged = []
        top_names: list[tuple[str, str]] = []
        for idx, fl in enumerate(free_labels, 1):
            is_ref = bool(st.IsReference_s(fl))
            ref_lbl, fl_occ_mat = resolve_referred_with_mat(st, fl, material_on_label)
            ref_ent = label_entry(ref_lbl)
            is_asm = bool(st.IsAssembly_s(ref_lbl))
            ref_clean = clean_product_name(raw_label_name(ref_lbl))
            occ_clean = clean_occ_name(raw_label_name(fl), not bool(ref_clean)) if is_ref else ""
            fl_clean = ref_clean or clean_product_name(raw_label_name(fl))
            if is_asm:
                cname = fl_clean or next_part_name()
                cid = register_shape_component(ref_ent, cname, None, ref_lbl, True)
                fl_loc = st.GetLocation_s(fl)
                tr = fl_loc.Transformation()
                kid_inh = fl_occ_mat or material_on_label(ref_lbl)
                top_staged.append((cid, ref_lbl, ref_ent, True, mat4_from_trsf(tr), trsf_mirrored(tr), color_on_label(fl), kid_inh))
                top_names.append((cname, occ_clean))
                continue

            sh = st.GetShape_s(ref_lbl)
            if sh is None or sh.IsNull():
                continue
            if is_ref:
                ctok = _comp_token(ref_ent, ref_lbl, fl_occ_mat, None)
                if ctok in comp_by_token:
                    cid = comp_by_token[ctok]
                    cname = components[cid]["name"]
                else:
                    cname = fl_clean or next_part_name()
                    cid = register_shape_component(ctok, cname, sh, ref_lbl, False, occ_mat=fl_occ_mat)
                tr = st.GetLocation_s(fl).Transformation()
                top_staged.append((cid, ref_lbl, ref_ent, False, mat4_from_trsf(tr), trsf_mirrored(tr), color_on_label(fl), None))
                top_names.append((cname, occ_clean))
                continue

            # 无子组件的单复合体/单实体：顶层复合体若有多个独立子几何体，拆成根下的独立组件实例
            sub_items = []
            if sh.ShapeType() == TopAbs_COMPOUND:
                it = TopoDS_Iterator(sh)
                while it.More():
                    sub_items.append(it.Value())
                    it.Next()
            if len(sub_items) > 1:
                top_inh = material_on_label(ref_lbl)
                for sub_idx, sub_sh in enumerate(sub_items, 1):
                    sub_lbl = TDF_Label()
                    sub_clean = ""
                    if st.FindShape(sub_sh, sub_lbl) and not sub_lbl.IsNull():
                        sub_clean = clean_product_name(raw_label_name(sub_lbl))
                    cname = sub_clean or (f"{fl_clean}_{sub_idx}" if fl_clean else next_part_name())
                    cid = register_shape_component(
                        f"free:{idx}:sub:{sub_idx}",
                        cname,
                        sub_sh,
                        sub_lbl if not sub_lbl.IsNull() else ref_lbl,
                        False,
                        inh_mat=top_inh,
                    )
                    top_staged.append((cid, ref_lbl, ref_ent, False, list(ident), False, None, None))
                    top_names.append((cname, ""))
            else:
                cname = fl_clean or next_part_name()
                cid = register_shape_component(f"free:{idx}:{ref_ent}", cname, sh, ref_lbl, False, occ_mat=fl_occ_mat)
                top_staged.append((cid, ref_lbl, ref_ent, False, list(ident), False, color_on_label(fl), None))
                top_names.append((cname, ""))

        inst_names = assign_sibling_instance_names(top_names)
        for (cid, ref_lbl, ref_ent, is_asm, world_mat, mirrored, occ_col, kid_inh), inst_name in zip(top_staged, inst_names):
            rec = {"id": len(instances), "parent": 0, "component": cid, "name": inst_name, "path": [inst_name],
                   "transform": world_mat, "mirrored": mirrored, "visible": True, "effective_visible": True}
            if occ_col is not None:
                rec["color"] = occ_col
            instances.append(rec)
            if is_asm:
                walk_assembly_children(ref_lbl, rec, frozenset({ref_ent}), inh_mat=kid_inh)

    total_bodies = sum(len(c["bodies"]) for c in components.values())
    if total_bodies == 0:
        write_out({"status": "error", "code": "E701", "message": "STEP 文件里没有可导出的三维实体或曲面壳体"})
        return

    raw_structure = {
        "format": "furdf.structure", "version": int(args["structure_version"]), "tool_version": str(args["tool_version"]),
        "document": {"name": doc_name, "saved": True, "dirty": False, "data_id": str(args["data_id"]), "version_number": 1,
                     "fingerprint": "", "default_material": default_material, "physics": None},
        "components": components, "instances": instances, "fusion_joints": [], "rigid_groups": [],
    }
    write_out({"status": "ok", "structure": raw_structure, "manifest": manifest_rows})


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
'''

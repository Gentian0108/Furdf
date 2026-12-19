"""Fusion 小工具：只在 Fusion 里能跑（要 import adsk）。长度单位：接口里的 _mm 参数进 API 前除以 10（Fusion 内部是 cm）。"""
import time
from pathlib import Path

import adsk.core
import adsk.fusion


def _app():
    return adsk.core.Application.get()


def new_temp_doc(p):
    """新建临时设计文档（直接建模模式），并登记清理：不存盘关闭。"""
    app = _app()
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    p.cleanup(lambda: doc.close(False))
    design = adsk.fusion.Design.cast(app.activeProduct)
    design.designType = adsk.fusion.DesignTypes.DirectDesignType
    return doc, design


def add_cylinder(comp, radius_mm, height_mm):
    """轴沿组件 +z，底心在组件原点。"""
    mgr = adsk.fusion.TemporaryBRepManager.get()
    r = radius_mm / 10.0
    base = adsk.core.Point3D.create(0, 0, 0)
    top = adsk.core.Point3D.create(0, 0, height_mm / 10.0)
    tmp = mgr.createCylinderOrCone(base, r, top, r)
    return comp.bRepBodies.add(tmp)


def add_box(comp, size_mm):
    """一个角在组件原点，沿 +x +y +z 伸出。"""
    mgr = adsk.fusion.TemporaryBRepManager.get()
    sx, sy, sz = (v / 10.0 for v in size_mm)
    box = adsk.core.OrientedBoundingBox3D.create(
        adsk.core.Point3D.create(sx / 2, sy / 2, sz / 2),
        adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
        sx, sy, sz)
    tmp = mgr.createBox(box)
    return comp.bRepBodies.add(tmp)


def new_component(parent_comp, name, xyz_mm=(0, 0, 0), rz_deg=0.0):
    """新建组件和它的实例；实例相对 parent_comp 的变换：先绕 z 转 rz_deg，再平移 xyz_mm。"""
    import math
    m = adsk.core.Matrix3D.create()
    if rz_deg:
        m.setToRotation(math.radians(rz_deg), adsk.core.Vector3D.create(0, 0, 1),
                        adsk.core.Point3D.create(0, 0, 0))
    m.translation = adsk.core.Vector3D.create(xyz_mm[0] / 10.0, xyz_mm[1] / 10.0, xyz_mm[2] / 10.0)
    occ = parent_comp.occurrences.addNewComponent(m)
    occ.component.name = name
    return occ


class _Unsupported(Exception):
    pass


def _need(opts, name):
    """STLExportOptions 上没有这个属性就抛 _Unsupported（adsk 对实例上的未知属性赋值不报错，会悄悄建 Python 属性）。"""
    if not isinstance(getattr(type(opts), name, None), property):
        raise _Unsupported(name)


def _enum_text(value):
    return str(value)


def export_stl(design, geometry, path, *, deviation_cm=None, preset=None, unit=None, include_invisible=False,
               readback=False):
    """导出一个 STL（二进制）。返回 {ok, error, seconds, bytes, refinement_after, unit_type}。
    include_invisible 为额外的可选参数（p03 用），True 时设 opts.isIncludingInvisibleBodies。
    readback=True 时结果多一个 "readback"：execute 前读回的 surfaceDeviation 等选项值（p01c 用）。
    注意：参数名叫 deviation_cm，但 surfaceDeviation 实际按「设计的显示长度单位」读（p01c，results.md 第 1 行），
    不一定是 cm。调用方必须始终传 unit="mm"（unitType 设置是粘性的，会留给下一次导出）。
    计划 4 两条都照做。不要改参数名：raw 数据和计划文字都用这个名字。"""
    path = Path(path)
    out = {"ok": False, "error": None, "seconds": 0.0, "bytes": 0, "refinement_after": None, "unit_type": None}
    t0 = time.time()
    try:
        if path.exists():
            path.unlink()
        opts = design.exportManager.createSTLExportOptions(geometry, str(path))
        opts.isBinaryFormat = True
        opts.sendToPrintUtility = False
        if preset is not None:
            _need(opts, "meshRefinement")
            names = {"low": "MeshRefinementLow", "medium": "MeshRefinementMedium", "high": "MeshRefinementHigh"}
            opts.meshRefinement = getattr(adsk.fusion.MeshRefinementSettings, names[preset])
        if deviation_cm is not None:
            _need(opts, "surfaceDeviation")
            opts.surfaceDeviation = deviation_cm
        if unit is not None:
            _need(opts, "unitType")
            units = {"mm": "MillimeterDistanceUnits", "cm": "CentimeterDistanceUnits"}
            enum = getattr(adsk.fusion, "DistanceUnits", None) or getattr(adsk.core, "DistanceUnits")
            opts.unitType = getattr(enum, units[unit])
        if include_invisible:
            _need(opts, "isIncludingInvisibleBodies")
            opts.isIncludingInvisibleBodies = True
        for attr, key in (("meshRefinement", "refinement_after"), ("unitType", "unit_type")):
            try:
                out[key] = _enum_text(getattr(opts, attr))
            except BaseException as e:
                out[key] = "unavailable: " + repr(e)
        if readback:
            rb = {}
            for attr in ("surfaceDeviation", "normalDeviation", "maximumEdgeLength", "aspectRatio",
                         "meshRefinement", "unitType"):
                try:
                    v = getattr(opts, attr)
                    rb[attr] = v if isinstance(v, (int, float)) else _enum_text(v)
                except BaseException as e:
                    rb[attr] = "unavailable: " + repr(e)
            out["readback"] = rb
        done = design.exportManager.execute(opts)
        out["bytes"] = path.stat().st_size if path.exists() else 0
        out["ok"] = bool(done) and out["bytes"] > 0
        if not out["ok"]:
            out["error"] = f"execute returned {done}, file bytes {out['bytes']}"
    except _Unsupported as e:
        out["error"] = f"unsupported: {e.args[0]} not on STLExportOptions"
    except BaseException as e:
        out["error"] = repr(e)
    out["seconds"] = round(time.time() - t0, 3)
    return out


def real_design():
    """实测开始时的活动文档；不是设计就返回 None。要在新建临时文档之前调用。"""
    try:
        app = _app()
        doc = app.activeDocument
        design = adsk.fusion.Design.cast(app.activeProduct)
        if doc is None or design is None:
            return None
        return doc, design
    except BaseException:
        return None


def modified_guard(p, doc):
    """记下 doc.isModified；返回的函数再读一次，没变返回 True。"""
    before = doc.isModified

    def check():
        return doc.isModified == before

    return check

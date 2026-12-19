"""把 Fusion 设计扫成结构清单（计划 0 §8.1，长度 mm、面积 mm²）。只读：从不写用户设计里的任何属性。
Fusion 内部是 cm：这里是 cm → mm 唯一的换算处（长度 ×10，面积 ×100）。"""
import time

import adsk
import adsk.core
import adsk.fusion  # noqa: F401  (真 Fusion 里让 adsk.fusion 的类型可用)

import furdf
from furdf.core import structure

MAX_CYL_PER_BODY = 64
MAX_PLANE_PER_BODY = 32
CYL_RANGE_METHOD = "edges"        # "edges" | "param_u" | "param_v"：圆柱 t 范围的求法（计划 0 §4 第 12 行）
_MM = 10.0
_MM2 = 100.0
_CM3_TO_MM3 = 1000.0
_KGCM2_TO_KGMM2 = 100.0
_DENSITY = 1000.0                 # kg/cm³ → g/cm³
PHYS_ACCURACY = "LowCalculationAccuracy"
_DO_EVENTS_EVERY = 50


def _pt(p):
    return [p.x * _MM, p.y * _MM, p.z * _MM]


def _vec(v):
    return [v.x, v.y, v.z]


def _matrix_mm(m):
    cells = [m.getCell(r, c) for r in range(4) for c in range(4)]
    for k in (3, 7, 11):
        cells[k] *= _MM
    return cells


def _det3(t):
    return (t[0] * (t[5] * t[10] - t[6] * t[9]) - t[1] * (t[4] * t[10] - t[6] * t[8]) + t[2] * (t[4] * t[9] - t[5] * t[8]))


def _t_range(face, origin_mm, axis):
    """圆柱沿轴的 [t_min, t_max]（mm）。"""
    if CYL_RANGE_METHOD in ("param_u", "param_v"):
        r = face.evaluator.parametricRange()
        lo, hi = (r.minPoint.x, r.maxPoint.x) if CYL_RANGE_METHOD == "param_u" else (r.minPoint.y, r.maxPoint.y)
        return lo * _MM, hi * _MM
    ts = []
    for e in face.edges:
        for v in (e.startVertex, e.endVertex):
            p = _pt(v.geometry)
            ts.append(sum((p[k] - origin_mm[k]) * axis[k] for k in range(3)))
    if not ts:                       # 没有边（极少见）：退到参数范围的第二个方向
        r = face.evaluator.parametricRange()
        return r.minPoint.y * _MM, r.maxPoint.y * _MM
    return min(ts), max(ts)


def _props(pp) -> dict | None:
    """PhysicalProperties → {"mass_kg","com","inertia"}（mm、kg·mm²）；惯量读不出来返回 None。积项已是张量元素，不再取负。"""
    ok, xx, yy, zz, xy, yz, xz = pp.getXYZMomentsOfInertia()
    if not ok:
        return None
    return {"mass_kg": pp.mass, "com": _pt(pp.centerOfMass),
            "inertia": [v * _KGCM2_TO_KGMM2 for v in (xx, yy, zz, xy, yz, xz)]}


def _accuracy():
    return getattr(adsk.fusion.CalculationAccuracy, PHYS_ACCURACY)


def _phys(body, timings) -> dict | None:
    t0 = time.perf_counter()
    try:
        pp = body.getPhysicalProperties(_accuracy())
        props = _props(pp)
        if props is None:
            return None
        try:
            material = body.material.name
        except Exception:
            material = None          # 材料读不到不该丢掉质量、质心、惯量
        return {"solid": bool(body.isSolid), "material": material, "density_g_cm3": pp.density * _DENSITY,
                "volume_mm3": pp.volume * _CM3_TO_MM3, **props}
    except Exception:
        return None
    finally:
        if timings is not None:
            timings["phys_s"] = timings.get("phys_s", 0.0) + time.perf_counter() - t0


def _document_physics(design, timings) -> tuple[str | None, dict | None]:
    t0 = time.perf_counter()
    try:
        try:
            material = adsk.core.Application.get().preferences.materialPreferences.defaultMaterial.name
        except Exception:
            material = None
        try:
            physics = _props(design.rootComponent.getPhysicalProperties(_accuracy()))
        except Exception:
            physics = None
        return material, physics
    finally:
        if timings is not None:
            timings["phys_s"] = timings.get("phys_s", 0.0) + time.perf_counter() - t0


def _scan_body(body, component, timings=None):
    cyls, planes = [], []
    for face in body.faces:
        g = face.geometry
        cyl = adsk.core.Cylinder.cast(g)
        if cyl is not None:
            origin = _pt(cyl.origin)
            axis = _vec(cyl.axis)
            lo, hi = _t_range(face, origin, axis)
            cyls.append({"radius": cyl.radius * _MM, "origin": origin, "axis": axis, "t_min": lo, "t_max": hi, "area": face.area * _MM2})
            continue
        pl = adsk.core.Plane.cast(g)
        if pl is not None:
            n = _vec(pl.normal)
            if face.isParamReversed:
                n = [-v for v in n]
            planes.append({"origin": _pt(face.centroid), "normal": n, "area": face.area * _MM2})
    cyls.sort(key=lambda c: (-c["radius"], -c["area"]))
    planes.sort(key=lambda p: -p["area"])
    truncated = len(cyls) > MAX_CYL_PER_BODY or len(planes) > MAX_PLANE_PER_BODY
    bb = body.boundingBox
    return {"name": body.name, "visible": bool(body.isLightBulbOn and component.isBodiesFolderLightBulbOn),
            "bbox": [_pt(bb.minPoint), _pt(bb.maxPoint)],
            "cylinders": cyls[:MAX_CYL_PER_BODY], "planes": planes[:MAX_PLANE_PER_BODY], "truncated": truncated,
            "phys": _phys(body, timings)}


def _document_info(document):
    """(saved, dirty, data_id, version_number)。未保存的文档读 dataFile 得到 None（旧版可能抛异常）：都按没保存处理。"""
    saved, dirty = bool(document.isSaved), bool(document.isModified)
    data_id = version = None
    try:
        df = document.dataFile
    except Exception:
        df = None
    if df is None:
        saved = False
    else:
        data_id, version = df.id, df.versionNumber
    return saved, dirty, data_id, version


def scan_design(design, document, timings: dict | None = None) -> dict:
    if timings is not None:
        timings["phys_s"] = 0.0
    root = design.rootComponent
    comp_ids: dict[str, str] = {}
    components: dict[str, dict] = {}
    instances: list[dict] = []

    def register(component):
        cid = component.id
        if cid not in comp_ids:
            if len(comp_ids) and len(comp_ids) % _DO_EVENTS_EVERY == 0:
                adsk.doEvents()
            name = f"c{len(comp_ids)}"
            comp_ids[cid] = name
            bodies = []
            for i, body in enumerate(component.bRepBodies):
                b = _scan_body(body, component, timings)
                b["index"] = i
                bodies.append(b)
            components[name] = {"key": cid, "revision": component.revisionId, "name": component.name, "bodies": bodies}
        return comp_ids[cid]

    ident = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
    instances.append({"id": 0, "parent": None, "component": register(root), "name": "", "path": [], "transform": ident,
                      "mirrored": False, "visible": True, "effective_visible": True})

    def walk(occs, parent_rec):
        for occ in occs:
            t = _matrix_mm(occ.transform2)
            visible = bool(occ.isLightBulbOn)
            rec = {"id": len(instances), "parent": parent_rec["id"], "component": register(occ.component), "name": occ.name,
                   "path": parent_rec["path"] + [occ.name], "transform": t, "mirrored": _det3(t) < 0,
                   "visible": visible, "effective_visible": visible and parent_rec["effective_visible"]}
            instances.append(rec)
            walk(occ.childOccurrences, rec)

    walk(root.occurrences, instances[0])

    saved, dirty, data_id, version = _document_info(document)
    default_material, physics = _document_physics(design, timings)
    data = {"format": "furdf.structure", "version": structure.VERSION, "tool_version": furdf.__version__,
            "document": {"name": document.name, "saved": saved, "dirty": dirty, "data_id": data_id, "version_number": version, "fingerprint": "",
                         "default_material": default_material, "physics": physics},
            "components": components, "instances": instances}
    data["document"]["fingerprint"] = structure.fingerprint(data)
    return data


def same_saved_version(old_document, document) -> bool:
    """旧清单的 document 段和当前文档是同一个已保存版本：两边都已保存、都没有未保存改动、data_id 和 version_number 都相同。"""
    if not old_document:
        return False
    saved, dirty, data_id, version = _document_info(document)
    if not (saved and not dirty and old_document.get("saved") and not old_document.get("dirty")):
        return False
    return data_id is not None and old_document.get("data_id") == data_id and old_document.get("version_number") == version

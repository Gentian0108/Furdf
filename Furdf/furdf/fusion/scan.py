"""把 Fusion 设计扫成结构清单（计划 0 §8.1，长度 mm、面积 mm²）。只读：从不写用户设计里的任何属性。
Fusion 内部是 cm：这里是 cm → mm 唯一的换算处（长度 ×10，面积 ×100）。"""
import math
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
_JOINT_TYPE_ATTRS = (
    ("RigidJointType", "rigid"),
    ("RevoluteJointType", "revolute"),
    ("SliderJointType", "slider"),
    ("CylindricalJointType", "cylindrical"),
    ("PinSlotJointType", "pin_slot"),
    ("PlanarJointType", "planar"),
    ("BallJointType", "ball"),
)
_JOINT_KINDS = frozenset(kind for _, kind in _JOINT_TYPE_ATTRS)
_COLOR_PROP_IDS = (
    "surface_albedo",
    "opaque_albedo",
    "color",
    "metal_f0",
    "plastic_albedo",
    "transparent_color",
    "generic_diffuse",
)


def _color_to_rgba(col) -> list[float] | None:
    if col is None:
        return None
    try:
        raw = (col.red, col.green, col.blue, getattr(col, "opacity", 255))
    except Exception:
        return None
    out: list[float] = []
    for v in raw:
        if isinstance(v, bool) or not isinstance(v, (int, float)):
            return None
        fv = float(v)
        if not math.isfinite(fv) or fv < 0.0 or fv > 255.0:
            return None
        out.append(round(fv / 255.0, 4) + 0.0)
    return out


def _prop_rgba(cp) -> list[float] | None:
    try:
        col = cp.value
    except Exception:
        col = None
    if col is None:
        try:
            vals = getattr(cp, "values", None)
            col = vals[0] if vals else None
        except Exception:
            col = None
    return _color_to_rgba(col)


def _appearance_color(app) -> list[float] | None:
    if app is None:
        return None
    try:
        props = getattr(app, "appearanceProperties", None)
    except Exception:
        props = None
    if props is not None:
        for pid in _COLOR_PROP_IDS:
            try:
                p = props.itemById(pid)
                cp = adsk.core.ColorProperty.cast(p) if p is not None else None
            except Exception:
                cp = None
            if cp is not None:
                rgba = _prop_rgba(cp)
                if rgba is not None:
                    return rgba
        try:
            items = list(props)
        except Exception:
            try:
                items = [props.item(i) for i in range(int(props.count))]
            except Exception:
                items = []
        by_id: dict[str, list[float]] = {}
        first_any: list[float] | None = None
        for p in items:
            try:
                cp = adsk.core.ColorProperty.cast(p)
                if cp is None:
                    continue
                rgba = _prop_rgba(cp)
                if rgba is None:
                    continue
                if first_any is None:
                    first_any = rgba
                pid = str(cp.id or "").strip().lower()
                if pid:
                    by_id.setdefault(pid, rgba)
            except Exception:
                continue
        for pid in _COLOR_PROP_IDS:
            if pid in by_id:
                return by_id[pid]
        if first_any is not None:
            return first_any
    try:
        return _color_to_rgba(getattr(app, "color", None))
    except Exception:
        return None


def _body_color(body) -> list[float] | None:
    try:
        c = _appearance_color(getattr(body, "appearance", None))
    except Exception:
        c = None
    if c is not None:
        return c
    try:
        mat = body.material
        return _appearance_color(getattr(mat, "appearance", None)) if mat is not None else None
    except Exception:
        return None


def _occ_color(occ) -> list[float] | None:
    try:
        app = getattr(occ, "appearance", None)
        return _appearance_color(app) if app is not None else None
    except Exception:
        return None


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
    out = {"name": body.name, "visible": bool(body.isLightBulbOn and component.isBodiesFolderLightBulbOn),
           "bbox": [_pt(bb.minPoint), _pt(bb.maxPoint)],
           "cylinders": cyls[:MAX_CYL_PER_BODY], "planes": planes[:MAX_PLANE_PER_BODY], "truncated": truncated,
           "phys": _phys(body, timings)}
    color = _body_color(body)
    if color is not None:
        out["color"] = color
    return out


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


def _joint_kind_map() -> dict:
    jt = getattr(adsk.fusion, "JointTypes", None)
    if jt is None:
        return {}
    return {getattr(jt, attr): kind for attr, kind in _JOINT_TYPE_ATTRS if hasattr(jt, attr)}


def _occ_path(occ, ctx_occ, occ_paths: dict[str, list[str]]) -> list[str] | None:
    if occ is None:
        if ctx_occ is None:
            return []
        occ = ctx_occ
    try:
        fp = occ.fullPathName
        if isinstance(fp, str) and fp in occ_paths:
            return list(occ_paths[fp])
    except Exception:
        pass
    chain = []
    cur = occ
    while cur is not None:
        try:
            name = cur.name
        except Exception:
            break
        if not isinstance(name, str) or not name:
            break
        chain.append(name)
        try:
            cur = cur.assemblyContext
        except Exception:
            break
    if chain:
        chain.reverse()
        key = "+".join(chain)
        if key in occ_paths:
            return list(occ_paths[key])
    return None


def _finite3(vals) -> list[float] | None:
    if vals is None or len(vals) != 3:
        return None
    out = [float(v) for v in vals]
    return out if all(math.isfinite(v) for v in out) else None


def _unit_vec(v) -> list[float] | None:
    if v is None:
        return None
    raw = _finite3([v.x, v.y, v.z])
    if raw is None:
        return None
    ln = math.sqrt(sum(c * c for c in raw))
    if ln <= 1e-9 or not math.isfinite(ln):
        return None
    return [c / ln for c in raw]


def _matrix_origin_mm(m) -> list[float] | None:
    if m is None:
        return None
    return _finite3([m.getCell(0, 3) * _MM, m.getCell(1, 3) * _MM, m.getCell(2, 3) * _MM])


def _entity_origin_mm(ent) -> list[float] | None:
    if ent is None:
        return None
    try:
        pt = ent.origin
        if pt is not None:
            got = _finite3(_pt(pt))
            if got is not None:
                return got
    except Exception:
        pass
    try:
        got = _matrix_origin_mm(ent.transform)
        if got is not None:
            return got
    except Exception:
        pass
    try:
        geo = ent.geometry
        if geo is not None and geo.origin is not None:
            got = _finite3(_pt(geo.origin))
            if got is not None:
                return got
    except Exception:
        pass
    return None


def _joint_origin_mm(j, jm) -> list[float] | None:
    for attr, fn in (("geometryOrOriginOne", _entity_origin_mm),
                     ("geometry", _entity_origin_mm),
                     ("geometryOneTransform", _matrix_origin_mm),
                     ("transform", _matrix_origin_mm),
                     ("geometryOrOriginTwo", _entity_origin_mm),
                     ("geometryTwoTransform", _matrix_origin_mm)):
        try:
            val = getattr(j, attr)
        except Exception:
            continue
        try:
            got = fn(val)
            if got is not None:
                return got
        except Exception:
            continue
    try:
        return _entity_origin_mm(jm)
    except Exception:
        return None


def _joint_axis(j, jm, kind: str) -> list[float] | None:
    if kind in ("rigid", "ball"):
        return None
    attrs = {
        "revolute": ("rotationAxisVector",),
        "slider": ("slideDirectionVector",),
        "cylindrical": ("rotationAxisVector",),
        "pin_slot": ("rotationAxisVector", "slideDirectionVector"),
        "planar": ("normalDirectionVector",),
    }.get(kind, ())
    for attr in attrs:
        try:
            got = _unit_vec(getattr(jm, attr))
            if got is not None:
                return got
        except Exception:
            continue
    for gattr in ("geometryOrOriginOne", "geometry"):
        try:
            ent = getattr(j, gattr)
            if ent is not None:
                got = _unit_vec(ent.primaryAxisVector)
                if got is not None:
                    return got
        except Exception:
            continue
    return None


def _joint_limits(jm, kind: str) -> dict | None:
    if kind in ("revolute", "cylindrical"):
        attr, conv = "rotationLimits", math.degrees
    elif kind == "slider":
        attr, conv = "slideLimits", lambda v: v * _MM
    else:
        return None
    try:
        lim = getattr(jm, attr)
        if lim is None or not (bool(lim.isMinimumValueEnabled) and bool(lim.isMaximumValueEnabled)):
            return None
        lo = float(conv(float(lim.minimumValue)))
        hi = float(conv(float(lim.maximumValue)))
    except Exception:
        return None
    if not (math.isfinite(lo) and math.isfinite(hi)) or lo > hi:
        return None
    return {"lower": lo, "upper": hi}


def _scan_fusion_joints(root, occ_paths: dict[str, list[str]]) -> list[dict]:
    kind_map = _joint_kind_map()
    raw_joints = []
    for attr in ("allJoints", "allAsBuiltJoints"):
        try:
            coll = getattr(root, attr, None)
            if coll is not None:
                raw_joints.extend(list(coll))
        except Exception:
            continue
    out = []
    for j in raw_joints:
        try:
            if getattr(j, "isSuppressed", False) or not getattr(j, "isValid", True):
                continue
            jm = j.jointMotion
            if jm is None:
                continue
            raw_type = jm.jointType
            kind = raw_type if isinstance(raw_type, str) and raw_type in _JOINT_KINDS else kind_map.get(raw_type)
            if kind is None:
                continue
            try:
                ctx_occ = j.assemblyContext
            except Exception:
                ctx_occ = None
            p1 = _occ_path(j.occurrenceOne, ctx_occ, occ_paths)
            p2 = _occ_path(j.occurrenceTwo, ctx_occ, occ_paths)
            if p1 is None or p2 is None or p1 == p2:
                continue
            try:
                name = str(j.name or "")
            except Exception:
                name = ""
            origin_mm = _joint_origin_mm(j, jm)
            axis = _joint_axis(j, jm, kind)
            limits = _joint_limits(jm, kind)
            out.append({
                "name": name,
                "kind": kind,
                "occurrence_one": p1,
                "occurrence_two": p2,
                "origin_mm": origin_mm,
                "axis": axis,
                "limits": limits,
            })
        except Exception:
            continue
    return out


def _descendant_paths(instances: list[dict]) -> dict[tuple[str, ...], list[tuple[str, ...]]]:
    children: dict[int, list[int]] = {rec["id"]: [] for rec in instances}
    for rec in instances:
        if rec["parent"] is not None:
            children[rec["parent"]].append(rec["id"])

    def collect(iid: int) -> list[tuple[str, ...]]:
        res: list[tuple[str, ...]] = []
        for cid in children[iid]:
            res.append(tuple(instances[cid]["path"]))
            res.extend(collect(cid))
        return res

    return {tuple(rec["path"]): collect(rec["id"]) for rec in instances if rec["id"] != 0}


def _scan_rigid_groups(root, occ_paths: dict[str, list[str]], instances: list[dict]) -> list[dict]:
    try:
        coll = getattr(root, "allRigidGroups", None)
        raw_groups = list(coll) if coll is not None else []
    except Exception:
        return []
    desc_of = _descendant_paths(instances)
    out = []
    for rg in raw_groups:
        try:
            if getattr(rg, "isSuppressed", False) or not getattr(rg, "isValid", True):
                continue
            try:
                ctx_occ = rg.assemblyContext
            except Exception:
                ctx_occ = None
            seen: set[tuple[str, ...]] = set()
            members: list[list[str]] = []
            for occ in rg.occurrences:
                p = _occ_path(occ, ctx_occ, occ_paths)
                if p is not None and tuple(p) not in seen:
                    seen.add(tuple(p))
                    members.append(p)
            if not members:
                continue
            try:
                name = str(rg.name or "")
            except Exception:
                name = ""
            inc = getattr(rg, "includeChildren", getattr(rg, "areChildrenIncluded", None))
            if inc is None:
                with_kids = [tuple(p) for p in members if desc_of.get(tuple(p))]
                inc = bool(with_kids and all(d in seen for p in with_kids for d in desc_of[p]))
            else:
                inc = bool(inc)
            out.append({"name": name, "include_children": inc, "occurrences": members})
        except Exception:
            continue
    return out


def scan_design(design, document, timings: dict | None = None) -> dict:
    if timings is not None:
        timings["phys_s"] = 0.0
    root = design.rootComponent
    comp_ids: dict[str, str] = {}
    components: dict[str, dict] = {}
    instances: list[dict] = []
    occ_paths: dict[str, list[str]] = {"": []}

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
            path = parent_rec["path"] + [occ.name]
            rec = {"id": len(instances), "parent": parent_rec["id"], "component": register(occ.component), "name": occ.name,
                   "path": path, "transform": t, "mirrored": _det3(t) < 0,
                   "visible": visible, "effective_visible": visible and parent_rec["effective_visible"]}
            occ_color = _occ_color(occ)
            if occ_color is not None:
                rec["color"] = occ_color
            occ_paths["+".join(path)] = path
            try:
                fp = occ.fullPathName
                if isinstance(fp, str):
                    occ_paths[fp] = path
            except Exception:
                pass
            instances.append(rec)
            walk(occ.childOccurrences, rec)

    walk(root.occurrences, instances[0])
    fusion_joints = _scan_fusion_joints(root, occ_paths)
    rigid_groups = _scan_rigid_groups(root, occ_paths, instances)

    saved, dirty, data_id, version = _document_info(document)
    default_material, physics = _document_physics(design, timings)
    data = {"format": "furdf.structure", "version": structure.VERSION, "tool_version": furdf.__version__,
            "document": {"name": document.name, "saved": saved, "dirty": dirty, "data_id": data_id, "version_number": version, "fingerprint": "",
                         "default_material": default_material, "physics": physics},
            "components": components, "instances": instances,
            "fusion_joints": fusion_joints, "rigid_groups": rigid_groups}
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

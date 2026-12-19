"""实测 1–4：STL 精度、局部坐标与单位、嵌套实例变换、隐藏实体、包围盒。只在 Fusion 里能跑。"""
import hashlib
import time

from . import fx
from .stlmath import bbox, cylinder_sag, read_stl

EXPECTED_BBOX_MM = (96.6025, 67.3205, 10.0)


def _tri_count(path):
    try:
        return len(read_stl(path))
    except BaseException:
        return 0


def _mat(m):
    return [[m.getCell(r, c) for c in range(4)] for r in range(4)]


def _matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def _apply(m, pt):
    return tuple(sum(m[i][k] * pt[k] for k in range(3)) + m[i][3] for i in range(3))


def _pt(p3):
    return (p3.x, p3.y, p3.z)


def _size_mm(bb):
    lo, hi = bb.minPoint, bb.maxPoint
    return [round((hi.x - lo.x) * 10, 4), round((hi.y - lo.y) * 10, 4), round((hi.z - lo.z) * 10, 4)]


def _tight(sizes):
    if sizes is None:
        return None
    return all(abs(a - b) < 0.05 for a, b in zip(sizes, EXPECTED_BBOX_MM))


def _part_a(p):
    """临时文档里的 PartA：100×20×10 mm 方块，实例平移 (300,0,0) mm、绕 z 转 30°。"""
    doc, design = fx.new_temp_doc(p)
    root = design.rootComponent
    occ = fx.new_component(root, "PartA", (300, 0, 0), 30)
    fx.add_box(occ.component, (100, 20, 10))
    return doc, design, root, occ


def _bbox_info(path):
    tris = read_stl(path)
    lo, hi = bbox(tris)
    return [round(v, 5) for v in lo], [round(v, 5) for v in hi], len(tris)


# ---------- p01 ----------
def p01(p):
    doc, design = fx.new_temp_doc(p)
    root = design.rootComponent
    fx.add_cylinder(root, 50.0, 20.0)
    body = root.bRepBodies.item(0)
    specs = [("low", {"preset": "low"}), ("high", {"preset": "high"}),
             ("dev_0.002", {"deviation_cm": 0.002}), ("dev_0.0005", {"deviation_cm": 0.0005})]
    runs = []
    for label, kw in specs:
        path = p.tmp_dir / f"p01_{label}.stl"
        r = fx.export_stl(design, body, path, **kw)
        run = {"label": label, "ok": r["ok"], "error": r["error"], "tri": None, "sag_mm": None,
               "segments": 0, "refinement_after": r["refinement_after"], "seconds": r["seconds"]}
        if r["ok"]:
            try:
                tris = read_stl(path)
                run["tri"] = len(tris)
                lo, hi = bbox(tris)
                size = max(hi[i] - lo[i] for i in range(3))
                scale = 1.0 if 90 < size < 110 else (0.1 if 9 < size < 11 else None)
                if scale is None:
                    run["error"] = f"cannot tell unit from bbox max edge {size}"
                else:
                    s = cylinder_sag(tris, (0, 0, 1), (0, 0, 0), 50.0 * scale)
                    run["segments"] = s["segments"]
                    if s["segments"] == 0:
                        run["error"] = "no side triangles matched radius"
                    run["sag_mm"] = (s["sag"] / scale) if s["segments"] > 0 else None
            except BaseException as e:
                run["error"] = repr(e)
        runs.append(run)
    by = {r["label"]: r for r in runs}
    a, b = by["dev_0.002"], by["dev_0.0005"]
    valid = a["segments"] > 0 and b["segments"] > 0 and a["sag_mm"] is not None and b["sag_mm"] is not None
    custom_works = bool(valid and a["ok"] and a["sag_mm"] <= 0.0205 and b["sag_mm"] < 0.6 * a["sag_mm"])
    return {"runs": runs, "custom_works": custom_works}


# ---------- p02 ----------
def p02(p):
    doc, design, root, occ = _part_a(p)
    native = occ.component.bRepBodies.item(0)
    proxy = occ.bRepBodies.item(0)
    geoms = [("native_body", native), ("proxy_body", proxy), ("occurrence", occ)]
    cases = []
    for gname, geom in geoms:
        for unit in (None, "mm", "cm"):
            path = p.tmp_dir / f"p02_{gname}_{unit}.stl"
            r = fx.export_stl(design, geom, path, unit=unit)
            case = {"geometry": gname, "unit": unit, "ok": r["ok"], "error": r["error"],
                    "bbox_min": None, "bbox_max": None, "unit_type": r["unit_type"]}
            if r["ok"]:
                try:
                    case["bbox_min"], case["bbox_max"], _ = _bbox_info(path)
                except BaseException as e:
                    case["ok"] = False
                    case["error"] = repr(e)
            cases.append(case)

    default_case = cases[0]
    native_is_local, native_unit_mm = False, None
    if default_case["ok"]:
        hi, lo = default_case["bbox_max"], default_case["bbox_min"]
        f = hi[0] / 100.0
        if f > 0:
            exp_hi = (100 * f, 20 * f, 10 * f)
            tol = 0.05 * f
            native_is_local = all(abs(lo[i]) <= tol and abs(hi[i] - exp_hi[i]) <= tol for i in range(3))
            if native_is_local:
                native_unit_mm = round(1.0 / f, 6)

    nested_proxy = nested_chain = nested_world = None
    try:
        parent = fx.new_component(root, "NestParent", (100, 0, 0), 90)
        fx.new_component(parent.component, "NestChild", (0, 50, 0))
        child = None
        for o in root.allOccurrences:
            if o.component.name == "NestChild":
                child = o
                break
        if child is None:
            raise RuntimeError("NestChild proxy not found in root.allOccurrences")
        mc = _mat(child.transform2)
        nested_proxy = [mc[0][3], mc[1][3], mc[2][3]]
        ctx = child.assemblyContext
        if ctx is None:
            p.note("p02(b): child proxy has no assemblyContext")
            nested_chain = list(nested_proxy)
        else:
            prod = _matmul(_mat(ctx.transform2), mc)
            nested_chain = [prod[0][3], prod[1][3], prod[2][3]]
        nested_world = all(abs(a - b) < 1e-6 for a, b in zip(nested_proxy, (5, 0, 0)))
    except BaseException as e:
        p.note("p02(b) failed: " + repr(e))
        nested_proxy = nested_chain = nested_world = None

    return {"cases": cases, "native_is_local": native_is_local, "native_unit_mm": native_unit_mm,
            "default_unit_type": default_case["unit_type"],
            "nested_proxy_translation_cm": nested_proxy, "nested_chain_translation_cm": nested_chain,
            "nested_transform_is_world": nested_world}


# ---------- p03 ----------
def _export_tri(design, geom, path, **kw):
    r = fx.export_stl(design, geom, path, **kw)
    return r, (_tri_count(path) if r["ok"] else 0)


def p03(p):
    real = fx.real_design()          # 必须在新建临时文档前取；真实设计的导出也要在临时文档创建之前做（活动文档才可靠）
    guard = fx.modified_guard(p, real[0]) if real else None

    real_list = []
    if real is None:
        p.note("p03(b): no active design document, skipped real-design part")
    else:
        rdoc, rdesign = real
        targets = []
        try:
            for c in rdesign.allComponents:
                for b in c.bRepBodies:
                    if not b.isLightBulbOn and sum(1 for t in targets if t[0] == "body_off") < 5:
                        targets.append(("body_off", c.name, b))
            for o in rdesign.rootComponent.allOccurrences:
                if sum(1 for t in targets if t[0] == "occurrence_off") >= 5:
                    break
                if not o.isLightBulbOn:
                    for b in o.bRepBodies:
                        if b.nativeObject is not None and b.nativeObject.isLightBulbOn:
                            targets.append(("occurrence_off", o.component.name, b))
                            break
        except BaseException as e:
            p.note("p03(b) scan failed: " + repr(e))
        if not targets:
            p.note("p03(b): no hidden bodies / hidden occurrences found in real design")
        for i, (kind, cname, b) in enumerate(targets):
            try:
                bname = b.name
            except BaseException:
                bname = "?"
            r, n = _export_tri(rdesign, b, p.tmp_dir / f"p03_real_{i}.stl")
            real_list.append({"component": cname, "body": bname, "kind": kind, "ok": r["ok"], "tri": n,
                              "error": r["error"]})

    doc, design = fx.new_temp_doc(p)
    root = design.rootComponent
    occ = fx.new_component(root, "HidComp", (0, 0, 0), 0)
    comp = occ.component
    fx.add_box(comp, (10, 10, 10))
    fx.add_box(comp, (20, 20, 20))
    hidden = comp.bRepBodies.item(1)
    hidden.isLightBulbOn = False

    r1, n1 = _export_tri(design, hidden, p.tmp_dir / "p03_hidden.stl")
    r2, n2 = _export_tri(design, hidden, p.tmp_dir / "p03_hidden_flag.stl", include_invisible=True)
    try:
        occ.isLightBulbOn = False
        proxy = occ.bRepBodies.item(0)
        r3, n3 = _export_tri(design, proxy, p.tmp_dir / "p03_occ_off.stl")
    except BaseException as e:
        r3, n3 = {"ok": False, "error": repr(e)}, 0
    temp = {"hidden_body": {"ok": r1["ok"], "tri": n1, "error": r1["error"]},
            "with_flag": {"ok": r2["ok"], "tri": n2, "error": r2["error"]},
            "hidden_occurrence_body": {"ok": r3["ok"], "tri": n3, "error": r3["error"]}}

    untouched = guard() if guard else True
    flag_supported = not str(r2["error"] or "").startswith("unsupported")
    return {"temp": temp, "real": real_list, "real_untouched": untouched, "touched_real_design": not untouched,
            "can_export_hidden_without_toggle": bool(r1["ok"] and n1 > 0),
            "flag_supported": flag_supported,
            "flag_helps": bool(flag_supported and r2["ok"] and n2 > 0)}



# ---------- p04 ----------
def _read_bbox_sizes(proxy, p):
    out = {"proxy_bbox_mm": None, "proxy_precise_mm": None}
    try:
        out["proxy_bbox_mm"] = _size_mm(proxy.boundingBox)
    except BaseException as e:
        p.note("boundingBox failed: " + repr(e))
    try:
        out["proxy_precise_mm"] = _size_mm(proxy.preciseBoundingBox)
    except BaseException as e:
        p.note("preciseBoundingBox failed: " + repr(e))
    return out


def p04(p):
    real = fx.real_design()          # 必须在新建临时文档前取
    guard = fx.modified_guard(p, real[0]) if real else None

    doc, design, root, occ = _part_a(p)
    proxy = occ.bRepBodies.item(0)
    sizes = _read_bbox_sizes(proxy, p)
    occ_bbox = None
    try:
        occ_bbox = _size_mm(occ.boundingBox)
    except BaseException as e:
        p.note("occurrence boundingBox failed: " + repr(e))
    temp = {"expected_mm": list(EXPECTED_BBOX_MM), "proxy_bbox_mm": sizes["proxy_bbox_mm"],
            "proxy_precise_mm": sizes["proxy_precise_mm"], "occurrence_bbox_mm": occ_bbox}

    real_list = []
    if real is None:
        p.note("p04(b): no active design document, skipped real-design part")
    else:
        rdesign = real[1]
        try:
            for o in rdesign.rootComponent.allOccurrences:
                if len(real_list) >= 30:
                    break
                try:
                    m = _mat(o.transform2)
                    m_chain, depth = m, 0
                    ctx = o.assemblyContext
                    while ctx is not None:
                        m_chain = _matmul(_mat(ctx.transform2), m_chain)
                        depth += 1
                        ctx = ctx.assemblyContext
                    rot = [abs(m_chain[i][j]) for i in range(3) for j in range(3)]
                    if not any(0.05 <= v <= 0.95 for v in rot):
                        continue
                    if o.bRepBodies.count == 0:
                        continue
                    px = o.bRepBodies.item(0)
                    t0 = time.perf_counter()
                    bb = px.boundingBox
                    t1 = time.perf_counter()
                    proxy_mm = _size_mm(bb)
                    precise_mm, t_precise = None, None
                    try:
                        t2 = time.perf_counter()
                        pb = px.preciseBoundingBox
                        t3 = time.perf_counter()
                        precise_mm, t_precise = _size_mm(pb), round((t3 - t2) * 1000, 3)
                    except BaseException as e:
                        p.note("preciseBoundingBox failed on real body: " + repr(e))
                    corners_mm = corners_chain_mm = None
                    try:
                        nb = px.nativeObject.boundingBox
                        lo, hi = _pt(nb.minPoint), _pt(nb.maxPoint)
                        corners = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])
                                   for z in (lo[2], hi[2])]

                        def _extent(mat):
                            pts = [_apply(mat, c) for c in corners]
                            return [round((max(q[i] for q in pts) - min(q[i] for q in pts)) * 10, 4)
                                    for i in range(3)]

                        corners_mm = _extent(m)
                        corners_chain_mm = _extent(m_chain)
                    except BaseException as e:
                        p.note("corner bbox failed on real body: " + repr(e))
                    real_list.append({"path": o.fullPathName, "proxy_mm": proxy_mm, "precise_mm": precise_mm,
                                      "corners_mm": corners_mm, "corners_chain_mm": corners_chain_mm,
                                      "depth": depth, "t_bbox_ms": round((t1 - t0) * 1000, 3),
                                      "t_precise_ms": t_precise})
                except BaseException as e:
                    p.note("p04(b) occurrence skipped: " + repr(e))
        except BaseException as e:
            p.note("p04(b) scan failed: " + repr(e))
        if not real_list:
            p.note("p04(b): no rotated (non axis-aligned) occurrences with bodies found")
    touched = bool(guard is not None and not guard())
    if touched:
        p.note("WARNING: real design isModified changed during p04")

    return {"temp": temp, "real": real_list, "proxy_bbox_tight": _tight(temp["proxy_bbox_mm"]),
            "precise_tight": _tight(temp["proxy_precise_mm"]),
            "touched_real_design": touched}


# ---------- p01b ----------
_SETTINGS = {"low": {"preset": "low"}, "high": {"preset": "high"},
             "dev_0.002": {"deviation_cm": 0.002}, "dev_0.0005": {"deviation_cm": 0.0005}}


def _measure(design, geom, path, case, label, kw, axis, origin_mm, radius_mm, keep=False):
    """导出一次（单位固定 mm），返回一行。不留文件，除非 keep。"""
    r = fx.export_stl(design, geom, path, unit="mm", **kw)
    row = {"case": case, "setting": label, "ok": r["ok"], "error": r["error"], "tri": None, "md5": None,
           "bytes": r["bytes"], "sag_mm": None, "segments": 0, "seconds": r["seconds"]}
    if r["ok"]:
        try:
            row["md5"] = hashlib.md5(path.read_bytes()).hexdigest()
            tris = read_stl(path)
            row["tri"] = len(tris)
            s = cylinder_sag(tris, axis, origin_mm, radius_mm)
            row["segments"] = s["segments"]
            if s["segments"] > 0:
                row["sag_mm"] = s["sag"]
            else:
                row["error"] = "no side triangles matched radius"
        except BaseException as e:
            row["error"] = repr(e)
    if not keep:
        try:
            path.unlink()
        except BaseException:
            pass
    return row


def _find_real_cylinder(rdesign):
    """真实设计里第一个带半径 >= 1.0 cm 圆柱面的原生实体。返回 (component, body, cyl) 或 None。"""
    import adsk.core
    comps, seen = [], set()
    root = rdesign.rootComponent
    cands = [root] + [o.component for o in root.allOccurrences]
    for c in cands:
        if c.id in seen:
            continue
        seen.add(c.id)
        comps.append(c)
    for c in comps:
        for b in c.bRepBodies:
            for f in b.faces:
                cyl = adsk.core.Cylinder.cast(f.geometry)
                if cyl is not None and cyl.radius >= 1.0:
                    return c, b, cyl
    return None


def p01b(p):
    import adsk.core
    import adsk.fusion

    real = fx.real_design()          # 必须在新建临时文档前取
    guard = fx.modified_guard(p, real[0]) if real else None
    rows, case_errors = [], []
    real_pick = None
    Z, O = (0, 0, 1), (0, 0, 0)
    order = ["low", "high", "dev_0.002", "dev_0.0005"]

    def run(name, fn):
        try:
            fn()
        except BaseException as e:
            case_errors.append({"case": name, "error": repr(e)})

    # 5. 真实实体：先做，这时活动文档是真实设计
    def real_body():
        nonlocal real_pick
        if real is None:
            p.note("p01b real_body: no active design document, skipped")
            return
        found = _find_real_cylinder(real[1])
        if found is None:
            p.note("p01b real_body: no body with a cylindrical face of radius >= 1 cm")
            return
        comp, body, cyl = found
        axis = (cyl.axis.x, cyl.axis.y, cyl.axis.z)
        origin_mm = (cyl.origin.x * 10, cyl.origin.y * 10, cyl.origin.z * 10)
        radius_mm = cyl.radius * 10
        real_pick = {"component": comp.name, "body": body.name, "radius_mm": radius_mm,
                     "axis": list(axis), "origin_mm": list(origin_mm)}
        for label, base in (("low", "low"), ("high", "high"), ("dev_0.002", "dev_0.002"), ("low_again", "low")):
            path = p.tmp_dir / f"p01b_real_{label}.stl"
            rows.append(_measure(real[1], body, path, "real_body", label, _SETTINGS[base], axis, origin_mm,
                                 radius_mm, keep=True))

    run("real_body", real_body)

    # 1. 同一文档、反序
    def same_doc_reversed():
        doc, design = fx.new_temp_doc(p)
        root = design.rootComponent
        fx.add_cylinder(root, 50.0, 20.0)
        body = root.bRepBodies.item(0)
        for label in ("high", "dev_0.0005", "dev_0.002", "low"):
            rows.append(_measure(design, body, p.tmp_dir / f"p01b_rev_{label}.stl", "same_doc_reversed", label,
                                 _SETTINGS[label], Z, O, 50.0))

    run("same_doc_reversed", same_doc_reversed)

    # 2. 每次一个新文档
    def fresh_doc_each():
        for label in order:
            doc, design = fx.new_temp_doc(p)
            root = design.rootComponent
            fx.add_cylinder(root, 50.0, 20.0)
            rows.append(_measure(design, root.bRepBodies.item(0), p.tmp_dir / f"p01b_fresh_{label}.stl",
                                 "fresh_doc_each", label, _SETTINGS[label], Z, O, 50.0))

    run("fresh_doc_each", fresh_doc_each)

    # 3. 实例和组件
    def occurrence_and_component():
        doc, design = fx.new_temp_doc(p)
        root = design.rootComponent
        occ = fx.new_component(root, "CylComp")
        fx.add_cylinder(occ.component, 50.0, 20.0)
        for prefix, geom in (("occ", occ), ("comp", occ.component)):
            for label in ("low", "high"):
                rows.append(_measure(design, geom, p.tmp_dir / f"p01b_{prefix}_{label}.stl",
                                     "occurrence_and_component", f"{prefix}:{label}", _SETTINGS[label], Z, O, 50.0))

    run("occurrence_and_component", occurrence_and_component)

    # 4. 参数化拉伸
    def parametric_extrude():
        app = adsk.core.Application.get()
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        p.cleanup(lambda: doc.close(False))
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        p.note("p01b parametric doc designType: " + str(design.designType))
        root = design.rootComponent
        sketch = root.sketches.add(root.xYConstructionPlane)
        sketch.sketchCurves.sketchCircles.addByCenterRadius(adsk.core.Point3D.create(0, 0, 0), 5.0)
        feat = root.features.extrudeFeatures.addSimple(
            sketch.profiles.item(0), adsk.core.ValueInput.createByReal(2.0),
            adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
        body = feat.bodies.item(0)
        for label in order:
            rows.append(_measure(design, body, p.tmp_dir / f"p01b_param_{label}.stl", "parametric_extrude", label,
                                 _SETTINGS[label], Z, O, 50.0))

    run("parametric_extrude", parametric_extrude)

    distinct, affect = {}, {}
    for case in dict.fromkeys(r["case"] for r in rows):
        ok_rows = [r for r in rows if r["case"] == case and r["ok"] and r["md5"]]
        distinct[case] = len({r["md5"] for r in ok_rows})
        affect[case] = (distinct[case] > 1) if len(ok_rows) >= 2 else None
    untouched = guard() if guard else True
    return {"rows": rows, "case_errors": case_errors, "real_pick": real_pick, "distinct_md5": distinct,
            "settings_affect": affect, "real_untouched": untouched, "touched_real_design": not untouched}


_P01C_CASES = [
    ("A", None, "mm", 0.02), ("B", None, "mm", 0.002), ("C", None, "cm", 0.002), ("D", None, "cm", 0.0002),
    ("E", None, "mm", 0.05), ("F", "cm", "mm", 0.002), ("G", "cm", "cm", 0.002),
]
_P01C_TOL = 1.6


def _p01c_predictions(row):
    dev, unit = row["dev"], row["unit"]
    doc_cm = row.get("doc_units_read") == "cm"      # 读不到/其他 -> 按 mm
    return {"cm_as_documented": dev * 10, "export_unit": dev * (1 if unit == "mm" else 10),
            "doc_unit": dev * (10 if doc_cm else 1), "always_mm": dev}


def _p01c_fits(sag, pred):
    """实测弦高下限约 0.00096 mm（r=50 圆柱），所以预测值先取 max(pred, 0.001)，再双向 1.6 倍容差。"""
    eff = max(pred, 0.001)
    return eff / _P01C_TOL <= sag <= eff * _P01C_TOL


def _p01c_verdict(rows):
    consistent = {h: [] for h in ("cm_as_documented", "export_unit", "doc_unit", "always_mm")}
    used = [r for r in rows if r.get("sag_mm") is not None]
    for r in used:
        for h, pred in _p01c_predictions(r).items():
            if _p01c_fits(r["sag_mm"], pred):
                consistent[h].append(r["case"])
    full = [h for h, cs in consistent.items() if used and len(cs) == len(used)]
    return (full[0] if len(full) == 1 else "unclear"), consistent


def p01c(p):
    import adsk.fusion
    rows = []
    for case, doc_units, unit, dev in _P01C_CASES:
        row = {"case": case, "doc_units_set": None, "doc_units_read": None,
               "doc_units_read_raw": None, "unit": unit, "dev": dev,
               "ok": False, "error": None, "tri": None, "file_unit": None, "sag_mm": None, "segments": 0,
               "readback": None}
        rows.append(row)
        path = p.tmp_dir / f"p01c_{case}.stl"
        try:
            doc, design = fx.new_temp_doc(p)
            root = design.rootComponent
            if doc_units is not None:
                try:
                    names = {"mm": "MillimeterDistanceUnits", "cm": "CentimeterDistanceUnits"}
                    design.fusionUnitsManager.distanceDisplayUnits = getattr(adsk.fusion.DistanceUnits, names[doc_units])
                    row["doc_units_set"] = doc_units
                except BaseException as e:
                    row["doc_units_set"] = "failed: " + repr(e)
            try:
                raw = design.fusionUnitsManager.distanceDisplayUnits
                row["doc_units_read_raw"] = fx._enum_text(raw)
                if raw == adsk.fusion.DistanceUnits.CentimeterDistanceUnits:
                    row["doc_units_read"] = "cm"
                elif raw == adsk.fusion.DistanceUnits.MillimeterDistanceUnits:
                    row["doc_units_read"] = "mm"
                else:
                    row["doc_units_read"] = "other:" + str(raw)
            except BaseException as e:
                row["doc_units_read"] = None
                p.note(f"p01c {case}: cannot read distanceDisplayUnits: {e!r}")
            fx.add_cylinder(root, 50.0, 20.0)
            body = root.bRepBodies.item(0)
            r = fx.export_stl(design, body, path, deviation_cm=dev, unit=unit, readback=True)
            row["ok"], row["error"], row["readback"] = r["ok"], r["error"], r.get("readback")
            if r["ok"]:
                tris = read_stl(path)
                row["tri"] = len(tris)
                lo, hi = bbox(tris)
                ext = max(hi[i] - lo[i] for i in range(3))
                scale = 1.0 if ext > 30 else 10.0     # mm 文件约 100，cm 文件约 10
                row["file_unit"] = "mm" if scale == 1.0 else "cm"
                s = cylinder_sag(tris, (0, 0, 1), (0, 0, 0), 50.0 / scale)
                row["segments"] = s["segments"]
                if s["segments"] > 0:
                    row["sag_mm"] = s["sag"] * scale
                else:
                    row["error"] = "no side triangles matched radius"
        except BaseException as e:
            row["error"] = repr(e)
        try:
            path.unlink()
        except BaseException:
            pass
    verdict, consistent = _p01c_verdict(rows)
    return {"rows": rows, "verdict": verdict, "consistent": consistent}

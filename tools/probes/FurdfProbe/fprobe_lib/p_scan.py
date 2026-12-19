"""实测 5–6、12：整体结构扫描耗时和体积、圆柱沿轴范围的两种求法、STL 导出预算。只在 Fusion 里能跑，对真实设计只读。"""
import json
import statistics
import time

import adsk.core
import adsk.fusion

from . import fx
from .stlmath import bbox as stl_bbox, read_stl

MAX_CYL = 64
MAX_PLANE = 32
RANGE_SAMPLES = 20
CM2MM = 10.0
PLACEHOLDER_T = 12.3457     # 没做范围实测的圆柱，t_min/t_max 占位（只为让 JSON 体积真实）


def _round(v, n=4):
    return round(float(v), n)


def _p3(pt, scale=CM2MM):
    return [_round(pt.x * scale), _round(pt.y * scale), _round(pt.z * scale)]


def _v3(v):
    return [_round(v.x, 6), _round(v.y, 6), _round(v.z, 6)]


def _matrix_mm(m):
    """16 个数，按行，平移换成 mm。"""
    rows = [[m.getCell(r, c) for c in range(4)] for r in range(4)]
    for r in range(3):
        rows[r][3] *= CM2MM
    return [_round(v, 6) for row in rows for v in row]


def _det3(flat):
    a, b, c, _, d, e, f, _, g, h, i, _ = flat[:12]
    return a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g)


def _tri_count(path):
    try:
        return len(read_stl(path))
    except BaseException:
        return 0


def _distinct_components(design, occs, errors):
    """根组件 + 所有实例引用的组件，按 component.id 去重，保持先后顺序。"""
    comps, seen = [], set()

    def add(c):
        try:
            key = c.id
        except BaseException:
            errors["component"] += 1
            return
        if key not in seen:
            seen.add(key)
            comps.append(c)

    add(design.rootComponent)
    for o in occs:
        try:
            add(o.component)
        except BaseException:
            errors["component"] += 1
    return comps


# ---------- p05 ----------
def p05(p):
    real = fx.real_design()
    if real is None:
        p.note("p05: no active design document, nothing scanned")
        return {"instances": 0, "unique_components": 0, "bodies": 0, "faces": 0, "cylinders": 0, "planes": 0,
                "max_depth": 0, "t_walk_s": 0.0, "t_faces_s": 0.0, "t_range_s": 0.0,
                "json_bytes_capped": 0, "json_bytes_uncapped": 0, "bodies_over_64_cyl": 0,
                "bodies_over_32_plane": 0, "range_samples": [], "param_axis": None,
                "real_untouched": True, "touched_real_design": False}
    doc, design = real
    guard = fx.modified_guard(p, doc)
    errors = {"occurrence": 0, "component": 0, "body": 0, "face": 0, "edge": 0, "range": 0, "geometry": 0}

    # ---- 段 1：遍历实例、找出不同组件 ----
    t0 = time.time()
    root = design.rootComponent
    occs = []
    try:
        occs = [o for o in root.allOccurrences]
    except BaseException as e:
        p.note("allOccurrences failed: " + repr(e))
    inst_rows = []          # (occ, fullPathName, transform16, visible, effective_visible, name)
    max_depth = 0
    for o in occs:
        try:
            path = o.fullPathName
        except BaseException:
            errors["occurrence"] += 1
            continue
        max_depth = max(max_depth, len(path.split("+")))
        try:
            tf = _matrix_mm(o.transform2)
        except BaseException:
            tf = None
            errors["occurrence"] += 1
        try:
            vis = bool(o.isLightBulbOn)
        except BaseException:
            vis = None
            errors["occurrence"] += 1
        try:
            eff = bool(o.isVisible)
        except BaseException:
            eff = None
        try:
            name = o.name
        except BaseException:
            name = ""
        inst_rows.append((o, path, tf, vis, eff, name))
    comps = _distinct_components(design, occs, errors)
    t_walk = time.time() - t0

    # ---- 段 2：每个不同组件的每个原生实体，读 bbox 和面 ----
    t0 = time.time()
    comp_infos = []          # [{"comp", "key", "revision", "name", "bodies": [ {...full lists...} ]}]
    cyl_refs = []            # 前 RANGE_SAMPLES 个圆柱面：(face, geom 数据, 对应 body 里 cyl 条目)
    n_bodies = n_faces = n_cyl = n_plane = 0
    over_cyl = over_plane = 0
    for comp in comps:
        try:
            ckey, crev, cname = comp.id, comp.revisionId, comp.name
        except BaseException:
            errors["component"] += 1
            continue
        info = {"key": ckey, "revision": crev, "name": cname, "bodies": []}
        try:
            bodies = [b for b in comp.bRepBodies]
        except BaseException:
            errors["body"] += 1
            bodies = []
        for bi, body in enumerate(bodies):
            n_bodies += 1
            try:
                bname = body.name
                bvis = bool(body.isLightBulbOn)
            except BaseException:
                bname, bvis = "?", None
                errors["body"] += 1
            try:
                bb = body.boundingBox
                bbox = [_p3(bb.minPoint), _p3(bb.maxPoint)]
            except BaseException:
                bbox = None
                errors["body"] += 1
            cyls, planes = [], []
            try:
                faces = [f for f in body.faces]
            except BaseException:
                faces = []
                errors["body"] += 1
            n_faces += len(faces)
            for f in faces:
                try:
                    g = f.geometry
                    cg = adsk.core.Cylinder.cast(g)
                    if cg is not None:
                        ax = cg.axis
                        entry = {"radius": _round(cg.radius * CM2MM), "origin": _p3(cg.origin),
                                 "axis": _v3(ax), "t_min": PLACEHOLDER_T, "t_max": PLACEHOLDER_T,
                                 "area": _round(f.area * CM2MM * CM2MM)}
                        cyls.append(entry)
                        n_cyl += 1
                        if len(cyl_refs) < RANGE_SAMPLES:
                            cyl_refs.append((f, cg, entry))
                        continue
                    pg = adsk.core.Plane.cast(g)
                    if pg is not None:
                        planes.append({"origin": _p3(pg.origin), "normal": _v3(pg.normal),
                                       "area": _round(f.area * CM2MM * CM2MM)})
                        n_plane += 1
                except BaseException:
                    errors["face"] += 1
            if len(cyls) > MAX_CYL:
                over_cyl += 1
            if len(planes) > MAX_PLANE:
                over_plane += 1
            info["bodies"].append({"index": bi, "name": bname, "visible": bvis, "bbox": bbox,
                                   "cylinders": cyls, "planes": planes})
        comp_infos.append(info)
    t_faces = time.time() - t0

    # ---- 段 3：前 20 个圆柱面的沿轴范围，两种办法 ----
    t0 = time.time()
    samples = []
    for f, cg, entry in cyl_refs:
        s = {"u": None, "v": None, "edge_range_mm": None, "radius_mm": entry["radius"],
             "axis_len_bbox_mm": None}
        try:
            rng = f.evaluator.parametricRange()
            s["u"] = [rng.minPoint.x, rng.maxPoint.x]
            s["v"] = [rng.minPoint.y, rng.maxPoint.y]
        except BaseException:
            errors["range"] += 1
        try:
            fb = f.boundingBox
            ax = cg.axis
            s["axis_len_bbox_mm"] = _round(CM2MM * (abs(ax.x) * (fb.maxPoint.x - fb.minPoint.x)
                                                    + abs(ax.y) * (fb.maxPoint.y - fb.minPoint.y)
                                                    + abs(ax.z) * (fb.maxPoint.z - fb.minPoint.z)))
        except BaseException:
            errors["range"] += 1
        try:
            o, ax = cg.origin, cg.axis
            vals = []
            for e in f.edges:
                for v in (e.startVertex, e.endVertex):
                    pt = v.geometry
                    vals.append((pt.x - o.x) * ax.x + (pt.y - o.y) * ax.y + (pt.z - o.z) * ax.z)
            if vals:
                s["edge_range_mm"] = [_round(min(vals) * CM2MM), _round(max(vals) * CM2MM)]
                entry["t_min"], entry["t_max"] = s["edge_range_mm"]
        except BaseException:
            errors["edge"] += 1
        samples.append(s)
    t_range = time.time() - t0

    def axis_matches(idx):
        usable = [s for s in samples if s["edge_range_mm"] is not None and s[idx] is not None]
        if not usable:
            return False
        for s in usable:
            r = s[idx]
            e = s["edge_range_mm"]
            if abs(r[0] * CM2MM - e[0]) >= 0.01 or abs(r[1] * CM2MM - e[1]) >= 0.01:
                return False
        return True

    param_axis = "v" if axis_matches("v") else ("u" if axis_matches("u") else None)

    # ---- 拼 §8.1 结构清单，量体积（不计入上面三段计时） ----
    def build(capped):
        components, instances = {}, []
        cid = {}
        for i, info in enumerate(comp_infos):
            cid[info["key"]] = "c%d" % i
            bodies = []
            for b in info["bodies"]:
                cy = sorted(b["cylinders"], key=lambda c: (-c["radius"], -c["area"]))
                pl = sorted(b["planes"], key=lambda q: -q["area"])
                trunc = False
                if capped:
                    trunc = len(cy) > MAX_CYL or len(pl) > MAX_PLANE
                    cy, pl = cy[:MAX_CYL], pl[:MAX_PLANE]
                bodies.append({"index": b["index"], "name": b["name"], "visible": b["visible"],
                               "bbox": b["bbox"], "cylinders": cy, "planes": pl, "truncated": trunc})
            components["c%d" % i] = {"key": info["key"], "revision": info["revision"],
                                     "name": info["name"], "bodies": bodies}
        try:
            root_key = root.id
        except BaseException:
            root_key = None
        ident = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
        instances.append({"id": 0, "parent": None, "component": cid.get(root_key), "name": "", "path": [],
                          "transform": ident, "mirrored": False, "visible": True, "effective_visible": True})
        path_to_id = {}
        for n, (o, path, tf, vis, eff, name) in enumerate(inst_rows, start=1):
            path_to_id[path] = n
        for n, (o, path, tf, vis, eff, name) in enumerate(inst_rows, start=1):
            parent = None
            try:
                ctx = o.assemblyContext
                if ctx is not None:
                    parent = path_to_id.get(ctx.fullPathName)
            except BaseException:
                pass
            try:
                ckey = o.component.id
            except BaseException:
                ckey = None
            instances.append({"id": n, "parent": parent, "component": cid.get(ckey), "name": name,
                              "path": path.split("+"), "transform": tf,
                              "mirrored": (_det3(tf) < 0) if tf else None,
                              "visible": vis, "effective_visible": eff})
        try:
            doc_name = doc.name
        except BaseException:
            doc_name = ""
        return {"format": "furdf.structure", "version": 1, "tool_version": "probe",
                "document": {"name": doc_name, "saved": None, "dirty": None, "data_id": None,
                             "version_number": None, "fingerprint": None},
                "components": components, "instances": instances}

    capped_bytes = len(json.dumps(build(True), ensure_ascii=False).encode("utf-8"))
    uncapped_bytes = len(json.dumps(build(False), ensure_ascii=False).encode("utf-8"))

    untouched = guard()
    if any(errors.values()):
        p.note("p05 per-item read errors: " + json.dumps(errors))
    return {"instances": len(inst_rows), "unique_components": len(comp_infos), "bodies": n_bodies,
            "faces": n_faces, "cylinders": n_cyl, "planes": n_plane, "max_depth": max_depth,
            "t_walk_s": round(t_walk, 3), "t_faces_s": round(t_faces, 3), "t_range_s": round(t_range, 3),
            "json_bytes_capped": capped_bytes, "json_bytes_uncapped": uncapped_bytes,
            "bodies_over_64_cyl": over_cyl, "bodies_over_32_plane": over_plane,
            "range_samples": samples, "param_axis": param_axis, "read_errors": errors,
            "real_untouched": untouched, "touched_real_design": not untouched}


# ---------- p06 ----------
def _pick_samples(pairs):
    """pairs 已按面数升序。等间隔取 40 个，再加面数最多的 5 个；去重。"""
    n = len(pairs)
    idx = []
    if n:
        k = min(40, n)
        idx = [round(i * (n - 1) / (k - 1)) if k > 1 else 0 for i in range(k)]
        idx += list(range(max(0, n - 5), n))
    seen, out = set(), []
    for i in idx:
        if i not in seen:
            seen.add(i)
            out.append(pairs[i])
    return out


def _fit_through_origin(xs, ys):
    sxx = sum(x * x for x in xs)
    return (sum(x * y for x, y in zip(xs, ys)) / sxx) if sxx > 0 else None


def p06(p):
    real = fx.real_design()
    if real is None:
        p.note("p06: no active design document, nothing exported")
        return {"total_pairs": 0, "total_faces": 0, "sampled": [], "est_total_minutes": None,
                "est_total_gb": None, "worst": None, "within_budget": False,
                "real_untouched": True, "touched_real_design": False}
    doc, design = real
    guard = fx.modified_guard(p, doc)
    mode = p.params.get("mode") or "custom"
    unit = p.params.get("unit")
    if mode not in ("custom", "preset"):
        p.note("p06: unknown mode %r, using custom" % (mode,))
        mode = "custom"
    kw = {"preset": "high"} if mode == "preset" else {"deviation_cm": 0.002}
    if unit is not None:
        kw["unit"] = unit

    errors = {"component": 0, "body": 0}
    root = design.rootComponent
    occs = []
    try:
        occs = [o for o in root.allOccurrences]
    except BaseException as e:
        p.note("allOccurrences failed: " + repr(e))
    pairs = []      # (faces, body)
    for comp in _distinct_components(design, occs, errors):
        try:
            for b in comp.bRepBodies:
                try:
                    pairs.append((b.faces.count, b))
                except BaseException:
                    errors["body"] += 1
        except BaseException:
            errors["body"] += 1
    pairs.sort(key=lambda t: t[0])
    total_faces = sum(f for f, _ in pairs)

    sampled, bodies_sampled = [], []
    for n, (faces, body) in enumerate(_pick_samples(pairs)):
        path = p.tmp_dir / ("p06_%d.stl" % n)
        r = fx.export_stl(design, body, path, **kw)
        tri = _tri_count(path) if r["ok"] else 0
        try:
            if path.exists():
                path.unlink()
        except BaseException:
            pass
        sampled.append({"faces": faces, "seconds": r["seconds"], "bytes": r["bytes"], "tri": tri,
                        "ok": r["ok"], "error": r["error"]})

    good = [s for s in sampled if s["ok"]]
    a = _fit_through_origin([s["faces"] for s in good], [s["seconds"] for s in good])
    b = _fit_through_origin([s["faces"] for s in good], [s["bytes"] for s in good])
    # 注意：est_total_minutes 和 within_budget 来自「过原点的每面拟合」，忽略了每次调用固定的开销，
    # 所以这两个值不可信（见 results.md 第 6 行）。真实耗时看 p06b（直接导出）和 p06c（复制法）。输出保持不变。
    est_min = a * total_faces / 60.0 if a is not None else None
    est_gb = b * total_faces / 1e9 if b is not None else None
    worst = None
    if good:
        w = max(good, key=lambda s: s["faces"])
        worst = {"faces": w["faces"], "seconds": w["seconds"], "bytes": w["bytes"]}
    within = bool(est_min is not None and est_gb is not None and est_min <= 20 and est_gb <= 3)

    untouched = guard()
    if len(good) < len(sampled):
        p.note("p06: %d of %d sample exports failed" % (len(sampled) - len(good), len(sampled)))
    return {"total_pairs": len(pairs), "total_faces": total_faces, "sampled": sampled,
            "est_total_minutes": est_min, "est_total_gb": est_gb, "worst": worst,
            "within_budget": within, "mode": mode, "unit": unit,
            "fit_seconds_per_face": a, "fit_bytes_per_face": b,
            "real_untouched": untouched, "touched_real_design": not untouched}


# ---------- p06b ----------
P06B_DEV_CM = 0.002
P06B_SAMPLE_EQ = 12
P06B_SAMPLE_TOP = 3
P06B_MAX_COMPONENTS = 8
P06B_MAX_BATCH_BODIES = 60


def _p06b_samples(pairs):
    """pairs 已按面数升序。等间隔取 12 个，再加面数最多的 3 个；去重。"""
    n = len(pairs)
    idx = []
    if n:
        k = min(P06B_SAMPLE_EQ, n)
        idx = [round(i * (n - 1) / (k - 1)) if k > 1 else 0 for i in range(k)]
        idx += list(range(max(0, n - P06B_SAMPLE_TOP), n))
    seen, out = set(), []
    for i in idx:
        if i not in seen:
            seen.add(i)
            out.append(pairs[i])
    return out


def _unlink(path):
    try:
        if path.exists():
            path.unlink()
    except BaseException:
        pass


def _stl_stats(path):
    """(三角形数, bbox_mm [[min],[max]])；读不了就 (0, None)。"""
    try:
        tris = read_stl(path)
        lo, hi = stl_bbox(tris)
        return len(tris), [[_round(v) for v in lo], [_round(v) for v in hi]]
    except BaseException:
        return 0, None


def _export_row(design, body, path):
    """导出一个实体（deviation 0.002 cm、mm、二进制），量完删文件。返回 (export 结果, tri, bbox_mm)。"""
    r = fx.export_stl(design, body, path, deviation_cm=P06B_DEV_CM, unit="mm")
    t0 = time.time()
    tri, bb = _stl_stats(path) if r["ok"] else (0, None)
    r["parse_s"] = round(time.time() - t0, 4)    # 解析 STL 的时间，不计入导出耗时
    _unlink(path)
    return r, tri, bb


def _bbox_diff(a, b):
    if a is None or b is None:
        return None
    return max(abs(x - y) for pa, pb in zip(a, b) for x, y in zip(pa, pb))


def _median_or_none(vals):
    return statistics.median(vals) if vals else None


def _export_component_per_body(design, geometry, folder):
    """把一个 Occurrence（或 Component）导出到 folder，每个实体一个文件。isOneFilePerBody 只对实例或根组件有效。
    fx.export_stl 没有这个开关，直接调 API，守卫同 fx。"""
    folder.mkdir(parents=True, exist_ok=True)
    opts = design.exportManager.createSTLExportOptions(geometry, str(folder / "c.stl"))
    opts.isBinaryFormat = True
    opts.sendToPrintUtility = False
    fx._need(opts, "surfaceDeviation")
    opts.surfaceDeviation = P06B_DEV_CM
    fx._need(opts, "unitType")
    opts.unitType = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
    fx._need(opts, "isOneFilePerBody")
    opts.isOneFilePerBody = True
    return bool(design.exportManager.execute(opts))


def p06b(p):
    real = fx.real_design()
    if real is None:
        p.note("p06b: no active design document, nothing exported")
        return {"n_bodies": 0, "n_hidden_skipped": 0, "n_components": 0, "baseline": [], "per_component": [],
                "copy": [], "copy_batch": None,
                "est_minutes": {"direct": None, "copy": None, "copy_batch": None, "per_component": None},
                "copy_matches_direct": None, "real_untouched": True, "touched_real_design": False}
    doc, rdesign = real
    guard = fx.modified_guard(p, doc)
    errors = {"component": 0, "body": 0}

    # ---- 步骤 2：枚举（component × 原生实体），跳过隐藏实体 ----
    root = rdesign.rootComponent
    occs = []
    try:
        occs = [o for o in root.allOccurrences]
    except BaseException as e:
        p.note("allOccurrences failed: " + repr(e))
    pairs = []          # (faces, body, comp, comp_name, body_name)
    vis_by_comp = {}    # comp.id -> (comp, [可见实体数据])
    n_hidden = 0
    for comp in _distinct_components(rdesign, occs, errors):
        try:
            cid, cname = comp.id, comp.name
            bodies = [b for b in comp.bRepBodies]
        except BaseException:
            errors["body"] += 1
            continue
        for b in bodies:
            try:
                if not b.isLightBulbOn:
                    n_hidden += 1
                    continue
                item = (b.faces.count, b, comp, cname, b.name)
            except BaseException:
                errors["body"] += 1
                continue
            pairs.append(item)
            vis_by_comp.setdefault(cid, (comp, []))[1].append(item)
    pairs.sort(key=lambda t: t[0])
    samples = _p06b_samples(pairs)
    if any(errors.values()):
        p.note("p06b enumeration errors: " + json.dumps(errors))

    # ---- 步骤 4：基线，直接从真实设计导出原生实体 ----
    baseline = []
    for n, (faces, body, comp, cname, bname) in enumerate(samples):
        row = {"component": cname, "body": bname, "faces": faces, "seconds": None, "tri": 0, "bbox_mm": None}
        try:
            r, tri, bb = _export_row(rdesign, body, p.tmp_dir / ("p06b_base_%d.stl" % n))
            row.update(seconds=r["seconds"], tri=tri, bbox_mm=bb)
            if r["error"]:
                row["error"] = r["error"]
        except BaseException as e:
            row["error"] = repr(e)
        baseline.append(row)

    # ---- 步骤 5：整组件导出（isOneFilePerBody），每个组件一个空子文件夹 ----
    per_component = []
    try:
        cands = sorted((v for v in vis_by_comp.values() if len(v[1]) >= 3), key=lambda v: len(v[1]))
        flat = []
        for comp, items in cands:
            try:
                if comp.occurrences.count == 0:
                    flat.append((comp, items))
            except BaseException:
                pass
        k = min(P06B_MAX_COMPONENTS, len(flat))
        picks = []
        for i in range(k):
            j = round(i * (len(flat) - 1) / (k - 1)) if k > 1 else 0
            if flat[j] not in picks:
                picks.append(flat[j])
        for i, (comp, items) in enumerate(picks):
            row = {"component": items[0][3], "bodies": len(items), "seconds": None, "files_written": 0,
                   "tri_total": 0, "geometry": "component"}
            folder = p.tmp_dir / ("pc_%d" % i)
            geom = comp
            try:
                match = None
                for o in occs:
                    if o.component.id == comp.id:
                        if match is None:
                            match = o
                        if o.isVisible:
                            match = o
                            break
                if match is not None:
                    geom = match
                    row["geometry"] = "occurrence"
                    row["occurrence_path"] = match.fullPathName
                    row["occurrence_visible"] = bool(match.isVisible)
            except BaseException as e:
                p.note("p06b: occurrence lookup failed, using component: " + repr(e))
                geom = comp
                row["geometry"] = "component"
                row.pop("occurrence_path", None)
                row.pop("occurrence_visible", None)
            t0 = time.time()
            try:
                ok = _export_component_per_body(rdesign, geom, folder)
                row["seconds"] = round(time.time() - t0, 3)
                if not ok:
                    row["error"] = "execute returned False"
            except BaseException as e:
                row["seconds"] = round(time.time() - t0, 3)
                row["error"] = repr(e)
            try:
                for f in sorted(folder.glob("*.stl")):
                    row["files_written"] += 1
                    row["tri_total"] += _stl_stats(f)[0]
                    _unlink(f)
            except BaseException as e:
                row["error"] = (row.get("error", "") + " | count: " + repr(e)).strip(" |")
            row["files_match_bodies"] = row["files_written"] == row["bodies"]
            per_component.append(row)
    except BaseException as e:
        p.note("p06b per_component step failed: " + repr(e))

    untouched = guard()     # 真实设计的读/导出都做完了，之后只动临时文档

    # ---- 步骤 6：临时文档里 copy → add → 导出 ----
    copy_rows, copy_batch = [], None
    tdoc = tdesign = None
    try:
        tdoc, tdesign = fx.new_temp_doc(p)
    except BaseException as e:
        p.note("p06b: temp doc creation failed, copy steps skipped: " + repr(e))
    if tdesign is not None:
        troot = tdesign.rootComponent

        def copy_export(body, path):
            """copy + add + 导出 + deleteMe。返回 (copy_s, export_s, 导出结果, tri, bbox, delete 错误)。"""
            t0 = time.time()
            tmp = adsk.fusion.TemporaryBRepManager.get().copy(body)
            nb = troot.bRepBodies.add(tmp)
            t1 = time.time()
            del_err = None
            try:
                r, tri, bb = _export_row(tdesign, nb, path)
            finally:
                try:
                    if nb.deleteMe() is False:
                        del_err = "deleteMe returned False"
                except BaseException as e:
                    del_err = repr(e)
            return t1 - t0, r["seconds"], r, tri, bb, del_err      # 导出秒数只取 API 调用的计时

        for n, (faces, body, comp, cname, bname) in enumerate(samples):
            row = {"component": cname, "body": bname, "copy_s": None, "export_s": None, "total_s": None,
                   "tri": 0, "bbox_mm": None, "tri_ratio": None, "bbox_diff_mm": None}
            try:
                cs, es, r, tri, bb, del_err = copy_export(body, p.tmp_dir / ("p06b_copy_%d.stl" % n))
                row.update(copy_s=round(cs, 4), export_s=round(es, 4), total_s=round(cs + es, 4),
                           parse_s=r.get("parse_s"), tri=tri, bbox_mm=bb)
                if r["error"]:
                    row["error"] = r["error"]
                if del_err:
                    row["delete_error"] = del_err
                base = baseline[n]
                if not r["error"] and not base.get("error") and base["tri"] > 0:
                    row["tri_ratio"] = round(tri / base["tri"], 5)
                    row["bbox_diff_mm"] = _bbox_diff(bb, base["bbox_mm"])
            except BaseException as e:
                row["error"] = repr(e)
            copy_rows.append(row)

        # ---- 步骤 6b：可见实体最多（且 ≤ 60 个）的组件，全部 copy 导出 ----
        try:
            fit = [v for v in vis_by_comp.values() if 0 < len(v[1]) <= P06B_MAX_BATCH_BODIES]
            if fit:
                comp, items = max(fit, key=lambda v: len(v[1]))
                done, secs, errs = 0, 0.0, 0
                for n, (faces, body, _c, cname, bname) in enumerate(items):
                    try:
                        cs, es, r, tri, bb, del_err = copy_export(body, p.tmp_dir / ("p06b_batch_%d.stl" % n))
                        if r["error"]:
                            errs += 1
                        else:
                            done += 1
                            secs += cs + es
                    except BaseException:
                        errs += 1
                copy_batch = {"component": items[0][3], "bodies": len(items), "exported": done, "errors": errs,
                              "seconds_total": round(secs, 3),
                              "seconds_per_body": round(secs / done, 4) if done else None}
        except BaseException as e:
            p.note("p06b copy_batch step failed: " + repr(e))

    # ---- 步骤 7、8：估算和一致性 ----
    n_bodies = len(pairs)
    n_components = len(vis_by_comp)

    def est(per, count):
        return round(per * count / 60.0, 2) if per is not None else None

    est_min = {
        "direct": est(_median_or_none([r["seconds"] for r in baseline if r["seconds"] is not None
                                       and not r.get("error")]), n_bodies),
        "copy": est(_median_or_none([r["total_s"] for r in copy_rows if r["total_s"] is not None
                                     and not r.get("error")]), n_bodies),
        "copy_batch": est(copy_batch["seconds_per_body"] if copy_batch else None, n_bodies),
        "per_component": est(_median_or_none([r["seconds"] for r in per_component if r["seconds"] is not None
                                              and not r.get("error") and r["files_written"] > 0]), n_components),
    }
    comparable = [(c, b) for c, b in zip(copy_rows, baseline) if not b.get("error") and b["tri"] > 0]
    matches = None
    if comparable:
        matches = all(c["tri_ratio"] is not None and 0.99 <= c["tri_ratio"] <= 1.01
                      and c["bbox_diff_mm"] is not None and c["bbox_diff_mm"] <= 0.01 for c, _ in comparable)
    failed = [r for r in baseline + copy_rows + per_component if r.get("error")]
    if failed:
        p.note("p06b: %d rows had errors (see error fields)" % len(failed))
    return {"n_bodies": n_bodies, "n_hidden_skipped": n_hidden, "n_components": n_components,
            "baseline": baseline, "per_component": per_component, "copy": copy_rows, "copy_batch": copy_batch,
            "est_minutes": est_min, "copy_matches_direct": matches,
            "real_untouched": untouched, "touched_real_design": not untouched}


# ---------- p06c ----------
P06C_SAG_LIMIT_MM = 0.0205


def _stl_header_tri(path):
    """只读二进制 STL 头：偏移 80 处小端 uint32 = 三角形数。读不了返回 None。"""
    import struct
    try:
        with open(path, "rb") as f:
            f.seek(80)
            raw = f.read(4)
        if len(raw) != 4:
            return None
        return struct.unpack("<I", raw)[0]
    except BaseException:
        return None


def _p06c_warmup(p, tdesign, root):
    """导出一个 r=50 mm、高 20 mm 的圆柱，量弦高。第一次不合格再导一次。返回 {attempts, ok}。"""
    from .stlmath import cylinder_sag
    attempts = []
    cyl = None
    path = p.tmp_dir / "p06c_warm.stl"
    try:
        cyl = fx.add_cylinder(root, 50, 20)
        for _ in range(2):
            row = {"sag_mm": None, "segments": None, "tri": None, "seconds": None, "error": None}
            try:
                r = fx.export_stl(tdesign, cyl, path, deviation_cm=P06B_DEV_CM, unit="mm")
                row["seconds"] = r["seconds"]
                row["error"] = r["error"]
                if r["ok"]:
                    tris = read_stl(path)
                    m = cylinder_sag(tris, (0, 0, 1), (0, 0, 0), 50.0)
                    row.update(sag_mm=_round(m["sag"], 6), segments=m["segments"], tri=len(tris))
            except BaseException as e:
                row["error"] = repr(e)
            attempts.append(row)
            _unlink(path)
            last = attempts[-1]
            if last["segments"] and last["segments"] > 0 and last["sag_mm"] is not None \
                    and last["sag_mm"] <= P06C_SAG_LIMIT_MM:
                break
    finally:
        _unlink(path)
        if cyl is not None:
            try:
                cyl.deleteMe()
            except BaseException as e:
                p.note("p06c warmup: cylinder deleteMe failed: " + repr(e))
    last = attempts[-1] if attempts else None
    ok = bool(last and last["segments"] and last["segments"] > 0 and last["sag_mm"] is not None
              and last["sag_mm"] <= P06C_SAG_LIMIT_MM)
    return {"attempts": attempts, "ok": ok}


def _p06c_hidden_copy(p, tdesign, root):
    """临时文档里：灯泡关掉的盒子，复制后的实体是否可见、能否导出。"""
    out = {"copy_visible": None, "ok": False, "tri": None, "bytes": None, "error": None}
    box = nb = None
    path = p.tmp_dir / "p06c_hidden.stl"
    try:
        box = fx.add_box(root, (10, 20, 30))
        box.isLightBulbOn = False
        tmp = adsk.fusion.TemporaryBRepManager.get().copy(box)
        nb = root.bRepBodies.add(tmp)
        out["copy_visible"] = bool(nb.isLightBulbOn)
        r = fx.export_stl(tdesign, nb, path, deviation_cm=P06B_DEV_CM, unit="mm")
        out["bytes"] = r["bytes"]
        out["error"] = r["error"]
        out["ok"] = bool(r["ok"])
        if r["ok"]:
            out["tri"] = _stl_header_tri(path)
    except BaseException as e:
        out["error"] = repr(e)
    finally:
        _unlink(path)
        for b in (nb, box):
            if b is not None:
                try:
                    b.deleteMe()
                except BaseException:
                    pass
    return out


def _quantile(sorted_vals, q):
    if not sorted_vals:
        return None
    i = min(len(sorted_vals) - 1, max(0, int(round(q * (len(sorted_vals) - 1)))))
    return sorted_vals[i]


def p06c(p):
    empty = {"n_pairs": 0, "n_hidden_skipped": 0, "t_enum_s": None, "t_tempdoc_s": None,
             "warmup": None, "hidden_copy": None, "warmup_end": None,
             "n_done": 0, "n_ok": 0, "n_failures": 0, "failures": [], "stopped_early": False,
             "t_loop_s": None, "sum_copy_s": None, "sum_export_s": None, "total_bytes": None, "total_tri": None,
             "quantiles_s": {"p50": None, "p90": None, "p99": None, "max": None}, "slowest": [], "rows": [],
             "est_full_minutes": None, "real_untouched": True, "touched_real_design": False}
    real = fx.real_design()
    if real is None:
        p.note("p06c: no active design document, nothing exported")
        return empty
    data = dict(empty)
    doc, rdesign = real
    guard = fx.modified_guard(p, doc)
    max_minutes = float(p.params.get("max_minutes", 25))
    de_every = max(1, int(p.params.get("doevents_every", 100)))

    # ---- 1. 枚举 ----
    pairs = []      # (component 名, body 名, body)
    t0 = time.time()
    try:
        errors = {"component": 0, "body": 0}
        occs = []
        try:
            occs = [o for o in rdesign.rootComponent.allOccurrences]
        except BaseException as e:
            p.note("p06c: allOccurrences failed: " + repr(e))
        n_hidden = 0
        for comp in _distinct_components(rdesign, occs, errors):
            try:
                cname = comp.name
                bodies = [b for b in comp.bRepBodies]
            except BaseException:
                errors["body"] += 1
                continue
            for b in bodies:
                try:
                    if not b.isLightBulbOn:
                        n_hidden += 1
                        continue
                    pairs.append((cname, b.name, b))
                except BaseException:
                    errors["body"] += 1
        data["n_hidden_skipped"] = n_hidden
        if any(errors.values()):
            p.note("p06c enumeration errors: " + json.dumps(errors))
    except BaseException as e:
        p.note("p06c enumeration step failed: " + repr(e))
    data["n_pairs"] = len(pairs)
    data["t_enum_s"] = round(time.time() - t0, 3)

    # ---- 2. 临时文档 ----
    tdesign = root = None
    t0 = time.time()
    try:
        _tdoc, tdesign = fx.new_temp_doc(p)
        root = tdesign.rootComponent
    except BaseException as e:
        p.note("p06c: temp doc creation failed, nothing exported: " + repr(e))
        tdesign = None
    data["t_tempdoc_s"] = round(time.time() - t0, 3)

    if tdesign is not None:
        # ---- 3、4. 预热自检、隐藏实体复制 ----
        try:
            data["warmup"] = _p06c_warmup(p, tdesign, root)
        except BaseException as e:
            p.note("p06c warmup step failed: " + repr(e))
        try:
            data["hidden_copy"] = _p06c_hidden_copy(p, tdesign, root)
        except BaseException as e:
            p.note("p06c hidden_copy step failed: " + repr(e))

        # ---- 5. 主循环 ----
        rows, failures, n_fail = [], [], 0
        slow = []
        copy_sum = export_sum = 0.0
        tot_bytes = tot_tri = n_ok = n_done = 0
        totals = []
        stopped = False
        path = p.tmp_dir / "b.stl"
        loop_t0 = time.time()
        try:
            mgr = adsk.fusion.TemporaryBRepManager.get()
            for i, (cname, bname, body) in enumerate(pairs):
                if time.time() - loop_t0 > max_minutes * 60.0:
                    stopped = True
                    break
                n_done += 1
                row = [None, None, None, None]
                stage = "copy"
                nb = None
                err = None
                try:
                    c0 = time.time()
                    tmp = mgr.copy(body)
                    stage = "add"
                    nb = root.bRepBodies.add(tmp)
                    row[0] = copy_s = time.time() - c0
                    copy_sum += copy_s
                    stage = "export"
                    r = fx.export_stl(tdesign, nb, path, deviation_cm=P06B_DEV_CM, unit="mm")
                    row[1] = r["seconds"]
                    export_sum += r["seconds"]
                    row[3] = r["bytes"]
                    if r["error"]:
                        raise RuntimeError(r["error"])
                    row[2] = _stl_header_tri(path)
                    tot_bytes += r["bytes"]
                    tot_tri += row[2] or 0
                except BaseException as e:
                    err = (stage, repr(e))
                finally:
                    stage = "delete"
                    _unlink(path)
                    if nb is not None:
                        try:
                            if nb.deleteMe() is False and err is None:
                                err = (stage, "deleteMe returned False")
                        except BaseException as e:
                            if err is None:
                                err = (stage, repr(e))
                if err is None:
                    n_ok += 1
                    tt = row[0] + row[1]
                    totals.append(tt)
                    slow.append((tt, {"i": i, "component": cname, "body": bname, "copy_s": _round(row[0]),
                                      "export_s": _round(row[1]), "tri": row[2]}))
                else:
                    n_fail += 1
                    if len(failures) < 50:
                        failures.append({"i": i, "component": cname, "body": bname, "stage": err[0],
                                         "error": err[1]})
                rows.append([None if v is None else _round(v) for v in row])
                if n_done % de_every == 0:
                    try:
                        adsk.doEvents()
                    except BaseException:
                        pass
        except BaseException as e:
            p.note("p06c main loop failed: " + repr(e))
        t_loop = time.time() - loop_t0
        totals.sort()
        slow.sort(key=lambda t: -t[0])
        data.update(n_done=n_done, n_ok=n_ok, n_failures=n_fail, failures=failures, stopped_early=stopped,
                    t_loop_s=round(t_loop, 3), sum_copy_s=round(copy_sum, 3), sum_export_s=round(export_sum, 3),
                    total_bytes=tot_bytes, total_tri=tot_tri,
                    quantiles_s={"p50": _quantile(totals, 0.5), "p90": _quantile(totals, 0.9),
                                 "p99": _quantile(totals, 0.99), "max": totals[-1] if totals else None},
                    slowest=[s for _, s in slow[:20]], rows=rows)
        try:
            est = (data["t_enum_s"] + data["t_tempdoc_s"] + t_loop) / 60.0
            if stopped and n_done:
                est *= len(pairs) / n_done
            data["est_full_minutes"] = round(est, 2)
        except BaseException:
            pass

        # ---- 6. 结束时再自检一次 ----
        try:
            data["warmup_end"] = _p06c_warmup(p, tdesign, root)
        except BaseException as e:
            p.note("p06c warmup_end step failed: " + repr(e))

    # ---- 7. 真实设计没被改 ----
    try:
        untouched = guard()
    except BaseException as e:
        p.note("p06c: guard failed: " + repr(e))
        untouched = None
    data["real_untouched"] = untouched
    data["touched_real_design"] = (not untouched) if untouched is not None else None
    return data

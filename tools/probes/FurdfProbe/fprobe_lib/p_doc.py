"""实测 7–8：文档与组件标识（dataFile、id、revisionId）、名字里的特殊字符（改名、STEP 往返）。只在 Fusion 里能跑。"""
import adsk.core
import adsk.fusion

from . import fx


def _try(p, label, fn, default=None):
    """读一个值；失败就把异常文本记进 notes，返回 default。"""
    try:
        return fn()
    except BaseException as e:
        p.note(f"{label} failed: {e!r}")
        return default


def _read_data_file(doc):
    """返回 (状态, 字段 dict, 异常文本)；状态是 "raises" | "none" | "object"。"""
    try:
        df = doc.dataFile
    except BaseException as e:
        return "raises", {}, repr(e)
    if df is None:
        return "none", {}, None
    fields = {}
    for key, attr in (("data_id", "id"), ("version_number", "versionNumber"), ("version_id", "versionId"),
                      ("latest_version_number", "latestVersionNumber")):
        try:
            fields[key] = getattr(df, attr)
        except BaseException as e:
            fields[key] = None
            fields[key + "_error"] = repr(e)
    return "object", fields, None


def _first_components(design, n=5):
    """rootComponent.allOccurrences 里前 n 个不同的组件（按 component.id 去重）。"""
    comps, seen = [], set()
    for o in design.rootComponent.allOccurrences:
        c = o.component
        if c.id in seen:
            continue
        seen.add(c.id)
        comps.append(c)
        if len(comps) >= n:
            break
    return comps


# ---------- p07 ----------
def p07(p):
    real = fx.real_design()          # 必须在新建临时文档前取；只读，绝不改真实设计
    guard = fx.modified_guard(p, real[0]) if real else None

    real_out = {"name": None, "is_saved": None, "is_modified": None, "has_data_file": None, "data_id": None,
                "version_number": None, "version_id": None, "latest_version_number": None,
                "ids_stable": None, "revisions_stable": None, "components_checked": 0}
    if real is None:
        p.note("p07(a): no active design document, real part filled with nulls")
    else:
        rdoc, rdesign = real
        real_out["name"] = _try(p, "p07(a) doc.name", lambda: rdoc.name)
        real_out["is_saved"] = _try(p, "p07(a) isSaved", lambda: rdoc.isSaved)
        real_out["is_modified"] = _try(p, "p07(a) isModified", lambda: rdoc.isModified)
        status, fields, err = _read_data_file(rdoc)
        real_out["has_data_file"] = (status == "object")
        if err:
            p.note("p07(a) dataFile raised: " + err)
        for k, v in fields.items():
            if k in real_out or k.endswith("_error"):
                real_out[k] = v
        comps = _try(p, "p07(a) component scan", lambda: _first_components(rdesign), [])
        ids_ok, revs_ok = [], []
        for c in comps:
            try:
                ids_ok.append(c.id == c.id)
                a, b = c.revisionId, c.revisionId
                revs_ok.append(a == b)
            except BaseException as e:
                p.note("p07(a) component read failed: " + repr(e))
        real_out["components_checked"] = len(comps)
        if ids_ok:
            real_out["ids_stable"] = all(ids_ok)
        if revs_ok:
            real_out["revisions_stable"] = all(revs_ok)

    temp = {"is_saved": None, "is_modified_initial": None, "is_modified_after_edit": None,
            "data_file_error": None, "data_file_initial": None,
            "revision_before": None, "revision_after": None, "revision_changes_on_edit": None}
    data_file_unsaved = None
    doc, design = fx.new_temp_doc(p)
    temp["is_saved"] = _try(p, "p07(b) isSaved", lambda: doc.isSaved)
    temp["is_modified_initial"] = _try(p, "p07(b) isModified initial", lambda: doc.isModified)
    status, fields, err = _read_data_file(doc)
    data_file_unsaved = status
    temp["data_file_error"] = err
    temp["data_file_initial"] = fields or None
    if status == "object":
        p.note("p07(b): unsaved doc.dataFile returned an object: " + repr(fields))

    root = design.rootComponent
    comp = None
    try:
        occ = fx.new_component(root, "P07")
        comp = occ.component
        fx.add_box(comp, (10, 10, 10))
    except BaseException as e:
        p.note("p07(b) setup failed: " + repr(e))
    temp["is_modified_after_edit"] = _try(p, "p07(b) isModified after edit", lambda: doc.isModified)
    if comp is not None:
        temp["revision_before"] = _try(p, "p07(b) revisionId before", lambda: comp.revisionId)
        second_ok = False
        try:
            fx.add_box(comp, (5, 5, 5))
            second_ok = True
        except BaseException as e:
            p.note("p07(b) second box failed: " + repr(e))
        temp["revision_after"] = _try(p, "p07(b) revisionId after", lambda: comp.revisionId)
        if second_ok and temp["revision_before"] is not None and temp["revision_after"] is not None:
            temp["revision_changes_on_edit"] = temp["revision_before"] != temp["revision_after"]
        else:
            p.note("p07(b): revision_changes_on_edit left null (second edit failed or a revisionId read failed)")

    real_untouched = guard() if guard else True
    return {"real": real_out, "temp": temp, "data_file_unsaved": data_file_unsaved,
            "real_untouched": real_untouched, "touched_real_design": not real_untouched}


# ---------- p08 ----------
_ASKED = ["a/b", "a+b", "a:b", "支架 (1)", "x\x7fy", "轮组:1"]


def _imported_candidates(design):
    """导入后设计里带实体的实例，按 allOccurrences 顺序：[(component_name, occurrence_name)]。"""
    out = []
    for o in design.rootComponent.allOccurrences:
        if o.component.bRepBodies.count > 0:
            out.append((o.component.name, o.name))
    return out


def p08(p):
    doc, design = fx.new_temp_doc(p)
    root = design.rootComponent
    rows, occs = [], []
    for i, asked in enumerate(_ASKED):
        row = {"asked": asked, "component_name_set": None, "occurrence_name_set": None,
               "component_name_after_step": None, "occurrence_name_after_step": None,
               "set_error": None, "step_match": None}
        rows.append(row)
        occ = None
        try:
            occ = fx.new_component(root, f"P08_{i}")
            fx.add_box(occ.component, (10 + i, 10, 10))
        except BaseException as e:
            row["set_error"] = "setup: " + repr(e)
        occs.append(occ)
        if occ is None:
            continue
        try:
            occ.component.name = asked
        except BaseException as e:
            row["component_name_set"] = "raises: " + repr(e)
            p.note(f"p08 setting component name {asked!r} raised: {e!r}")
        if not str(row["component_name_set"] or "").startswith("raises"):
            row["component_name_set"] = _try(p, f"p08 read component name {asked!r}", lambda: occ.component.name)
        row["occurrence_name_set"] = _try(p, f"p08 read occurrence name {asked!r}", lambda: occ.name)

    step = {"export_ok": None, "import_ok": None, "export_error": None, "import_error": None,
            "imported_candidates": None}
    path = p.tmp_dir / "p08.step"
    exported = False
    try:
        if path.exists():
            path.unlink()
        opts = design.exportManager.createSTEPExportOptions(str(path), root)
        exported = bool(design.exportManager.execute(opts)) and path.exists() and path.stat().st_size > 0
        step["export_ok"] = exported
        if not exported:
            step["export_error"] = "execute returned falsy or file missing"
    except BaseException as e:
        step["export_ok"] = False
        step["export_error"] = repr(e)
    if step["export_error"]:
        p.note("p08 STEP export failed: " + step["export_error"])

    imported_ok = False
    if exported:
        app = adsk.core.Application.get()
        try:
            imp = app.importManager
            result = imp.importToNewDocument(imp.createSTEPImportOptions(str(path)))
            if result is None:
                raise RuntimeError("importToNewDocument returned None")
            p.cleanup(lambda: result.close(False))   # 导入的文档，立刻登记清理，只登记一次
            idesign = adsk.fusion.Design.cast(result.products.itemByProductType("DesignProductType"))
            if idesign is None and app.activeDocument == result:
                idesign = adsk.fusion.Design.cast(app.activeProduct)
            if idesign is None:
                raise RuntimeError("imported document has no design product")
            cands = _imported_candidates(idesign)
            step["imported_candidates"] = [list(c) for c in cands]
            imported_ok = True
            step["import_ok"] = True
            used = set()
            for row in rows:                      # 第一遍：全部精确匹配
                for j, (cn, on) in enumerate(cands):
                    if j not in used and cn == row["asked"]:
                        used.add(j)
                        row["component_name_after_step"], row["occurrence_name_after_step"] = cn, on
                        row["step_match"] = "exact"
                        break
            for i, row in enumerate(rows):        # 第二遍：剩下的按位置，只用没被占的候选
                if row["step_match"] is None and i < len(cands) and i not in used:
                    used.add(i)
                    row["component_name_after_step"], row["occurrence_name_after_step"] = cands[i]
                    row["step_match"] = "position"
        except BaseException as e:
            step["import_ok"] = False
            step["import_error"] = repr(e)
            p.note("p08 STEP import failed: " + repr(e))
    else:
        p.note("p08: STEP export did not succeed, import skipped")

    if imported_ok:
        p.note("p08: *_kept = name survived rename (component_name_set == asked) AND STEP "
               "(component_name_after_step == asked); a row with no match counts as not kept")
    else:
        p.note("p08: STEP export/import was attempted and failed; *_kept are null (unknown), not rename-only")

    def kept(asked):
        for row in rows:
            if row["asked"] != asked:
                continue
            if row["component_name_set"] != asked:
                return False           # 改名这一步已经没留住，STEP 结果不影响结论
            if not imported_ok:
                return None            # STEP 步骤跑了但失败：未知
            return row["component_name_after_step"] == asked
        return False

    return {"rows": rows, "step": step, "slash_kept": kept("a/b"), "plus_kept": kept("a+b"),
            "colon_kept": kept("a:b"), "control_char_kept": kept("x\x7fy")}

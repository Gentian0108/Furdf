"""按「组件 × 实体」把原始网格导进网格缓存（计划 0 §8.2）。
做法：把每个原生实体用 TemporaryBRepManager.copy 复制进 Furdf 自建的临时文档，在那里导 STL，导完 deleteMe；
临时文档结束或出错一律 close(False)。不写用户设计里的任何东西，不保存任何文档。
单位只在这里换算一处：surfaceDeviation 按临时文档的显示长度单位（毫米）读，0.02 mm 就写 0.02。"""
import json
import math
import os
import shutil
from collections.abc import Callable
from pathlib import Path

import adsk
import adsk.core
import adsk.fusion

from furdf.core import meshfmt

DEFAULT_SURFACE_DEVIATION_MM = 0.02
WARMUP_RADIUS_MM, WARMUP_HEIGHT_MM = 50.0, 20.0
WARMUP_SAG_FLOOR_MM = 0.001
WARMUP_UNIT_TOLERANCE = 0.02
WARMUP_TOLERANCE = 1.05
_UNIT_CANDIDATES = [1.0, 10.0, 25.4, 1000.0]
_EMPTY_STL = 84


class PrecisionCheckFailed(Exception):
    def __init__(self, message: str):
        super().__init__(message)
        self.message = message


def export_settings(mesh_max_dev_mm: float) -> dict:
    return {"mode": "custom", "surface_deviation_mm": min(DEFAULT_SURFACE_DEVIATION_MM, 0.2 * mesh_max_dev_mm), "preset": None}


# ---------- 预热自检 ----------
def _cylinder_sag_mm(stl_path: Path) -> tuple[float, int, float]:
    """读参考圆柱的 STL，返回 (sag_mm, 侧面分段数, 文件单位 mm)。文件单位从量到的半径推：约 50 → 1.0，约 5 → 10.0，其余 0.0。"""
    recs = meshfmt.read_stl(stl_path)
    verts = set()
    for t in meshfmt.REC.iter_unpack(recs):
        for k in (3, 6, 9):
            verts.add((t[k], t[k + 1], t[k + 2]))
    if not verts:
        return 0.0, 0, 0.0
    radius = max(math.hypot(x, y) for x, y, _ in verts)
    if abs(radius - WARMUP_RADIUS_MM) <= WARMUP_UNIT_TOLERANCE * WARMUP_RADIUS_MM:
        unit = 1.0
    elif abs(radius - WARMUP_RADIUS_MM / 10) <= WARMUP_UNIT_TOLERANCE * WARMUP_RADIUS_MM / 10:
        unit = 10.0
    else:
        unit = 0.0
    zs = [v[2] for v in verts]
    zmin, zmax = min(zs), max(zs)
    eps = max(zmax - zmin, 1e-9) * 1e-6
    ring = {(round(x / (radius * 1e-6)), round(y / (radius * 1e-6))) for x, y, z in verts
            if z - zmin <= eps and math.hypot(x, y) >= 0.999 * radius}
    segs = len(ring) if len(ring) >= 3 else 0
    sag = radius * unit * (1 - math.cos(math.pi / segs)) if segs else 0.0
    return sag, segs, unit


# ---------- 清单 ----------
def _row(item, seq, tri, unit_mm, settings, visible):
    return {"key": item["key"], "revision": item["revision"], "body": item["body"], "file": f"{seq:05d}.stl", "tri": tri,
            "unit_mm": unit_mm, "mode": settings["mode"], "surface_deviation_mm": settings["surface_deviation_mm"],
            "preset": settings["preset"], "visible": visible}


def _read_old_manifest(path: Path) -> list[dict]:
    out = []
    if path.exists():
        for line in path.read_text(encoding="utf-8").splitlines():
            try:
                e = json.loads(line)
            except ValueError:
                continue                       # 崩溃时可能只写了半行
            if isinstance(e, dict) and "key" in e and "body" in e and isinstance(e.get("file"), str):
                out.append(e)
    return out


def _seq_of(name: str) -> int:
    try:
        return int(name[:5])
    except ValueError:
        return 0


def _write_json(path: Path, data: dict) -> None:
    tmp = path.with_name(path.name + ".tmp")
    with open(tmp, "w", encoding="utf-8") as fh:
        fh.write(json.dumps(data, ensure_ascii=False))
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp, path)


def _size_ok(path: Path, tri: int) -> bool:
    return path.is_file() and path.stat().st_size == _EMPTY_STL + 50 * tri


def _reusable(old: dict, item: dict, meshes_dir: Path, settings: dict) -> str | None:
    """能复用旧行返回 "skipped" / "hidden"，否则 None。"""
    path = meshes_dir / old["file"]
    tri = old.get("tri")
    if not isinstance(tri, int) or old.get("revision") != item["revision"]:
        return None
    if not item["visible"]:
        return "hidden" if tri == 0 and old.get("visible") is False and _size_ok(path, 0) else None
    if tri <= 0 or old.get("visible") is False or not _size_ok(path, tri) or old.get("mode") != settings["mode"]:
        return None
    if settings["mode"] == "custom":
        dev = old.get("surface_deviation_mm")
        if dev is None or dev > settings["surface_deviation_mm"] + 1e-12:
            return None
    elif old.get("preset") != settings["preset"]:
        return None
    return "skipped"


# ---------- 导出选项与临时文档 ----------
def _make_options(tdesign, geometry, path: Path, settings: dict):
    opts = tdesign.exportManager.createSTLExportOptions(geometry, str(path))
    opts.isBinaryFormat = True
    opts.sendToPrintUtility = False
    opts.unitType = adsk.fusion.DistanceUnits.MillimeterDistanceUnits    # 每次都设，否则 Fusion 会无视所有网格设置
    if settings["mode"] == "custom":
        opts.surfaceDeviation = settings["surface_deviation_mm"]          # 临时文档显示单位是 mm，不换算
    else:
        opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
    return opts


def _warmup(tdesign, tmp_dir: Path, settings: dict) -> None:
    required = settings["surface_deviation_mm"] if settings["mode"] == "custom" else DEFAULT_SURFACE_DEVIATION_MM
    limit = max(required, WARMUP_SAG_FLOOR_MM) * WARMUP_TOLERANCE
    r_cm, h_cm = WARMUP_RADIUS_MM / 10, WARMUP_HEIGHT_MM / 10
    last = float("inf")
    for _ in range(2):
        path = tmp_dir / "warmup.stl"
        body = None
        sag, segs, unit = float("inf"), 0, 0.0
        try:
            tb = adsk.fusion.TemporaryBRepManager.get().createCylinderOrCone(
                adsk.core.Point3D.create(0, 0, 0), r_cm, adsk.core.Point3D.create(0, 0, h_cm), r_cm)
            body = tdesign.rootComponent.bRepBodies.add(tb)
            if tdesign.exportManager.execute(_make_options(tdesign, body, path, settings)) and path.is_file():
                sag, segs, unit = _cylinder_sag_mm(path)
        except Exception:
            pass
        finally:
            if body is not None:
                body.deleteMe()
            if path.exists():
                path.unlink()
        last = sag
        if segs and unit and sag <= limit:
            return
    shown = f"{last:.5f}" if math.isfinite(last) else "未知"
    raise PrecisionCheckFailed(f"Fusion 没按要求的精度出网格（参考圆柱弦高 {shown} mm，要求 ≤ {required} mm），已停止导出，请重启 Fusion 后重试")


def _export_one(tdesign, native, path: Path, settings: dict) -> str | None:
    """导一个实体到 path，成功返回 None，否则返回错误文本。"""
    body = None
    try:
        tb = adsk.fusion.TemporaryBRepManager.get().copy(native)
        body = tdesign.rootComponent.bRepBodies.add(tb)
        ok = tdesign.exportManager.execute(_make_options(tdesign, body, path, settings))
    except Exception as e:
        return str(e) or type(e).__name__
    finally:
        if body is not None:
            body.deleteMe()
    fn = path
    if not fn.exists() and Path(str(path) + ".stl").exists():
        fn = Path(str(path) + ".stl")
        os.replace(fn, path)
    if not ok or not path.is_file() or path.stat().st_size == 0:
        return "没有生成文件"
    return None


def _guess_unit(item_bbox, recs: bytes, current):
    smin, smax = meshfmt.stl_bbox(recs)
    ext_s = max(smax[k] - smin[k] for k in range(3))
    lo, hi = item_bbox
    ext_f = max(hi[k] - lo[k] for k in range(3))
    if ext_f < 10.0 or ext_s <= 0:
        return current
    r = ext_f / ext_s
    return min(_UNIT_CANDIDATES, key=lambda u: abs(math.log(r / u)))


# ---------- 主入口 ----------
def export_meshes(design, structure: dict, meshes_dir: Path, progress: Callable[[int, int], bool], settings: dict) -> dict:
    meshes_dir = Path(meshes_dir)
    meshes_dir.mkdir(parents=True, exist_ok=True)
    manifest_path = meshes_dir / "manifest.jsonl"
    info_path = meshes_dir / "export.json"
    tmp_dir = meshes_dir / "_tmp"
    fingerprint = structure["document"]["fingerprint"]
    natives = {c.id: c for c in design.allComponents}

    work = []
    for comp in structure["components"].values():
        for b in comp["bodies"]:
            work.append({"key": comp["key"], "revision": comp["revision"], "body": b["index"], "name": b["name"],
                         "visible": bool(b["visible"]), "bbox": b["bbox"]})
    index = {(w["key"], w["body"]): w for w in work}

    old_rows = _read_old_manifest(manifest_path)
    next_seq = max([_seq_of(r["file"]) for r in old_rows] + [_seq_of(p.name) for p in meshes_dir.glob("*.stl")] + [0]) + 1
    kept: dict[tuple, tuple[dict, str]] = {}
    for r in old_rows:
        item = index.get((r["key"], r["body"]))
        kind = _reusable(r, item, meshes_dir, settings) if item else None
        if kind:
            kept[(r["key"], r["body"])] = (r, kind)
    kept_rows = [r for r, _ in kept.values()]
    keep_files = {r["file"] for r in kept_rows}
    for p in meshes_dir.glob("*.stl"):
        if p.name not in keep_files:
            p.unlink()
    tmp_rows = manifest_path.with_name("manifest.jsonl.tmp")
    with open(tmp_rows, "w", encoding="utf-8") as fh:
        fh.writelines(json.dumps(r, ensure_ascii=False) + "\n" for r in kept_rows)
        fh.flush()
        os.fsync(fh.fileno())
    os.replace(tmp_rows, manifest_path)
    shutil.rmtree(tmp_dir, ignore_errors=True)
    tmp_dir.mkdir()
    count = len(kept_rows)
    _write_json(info_path, {"format": "furdf.meshes", "version": 1, "complete": False, "fingerprint": fingerprint, "count": count})

    result = {"exported": 0, "skipped": 0, "failed": [], "hidden": [], "complete": True}
    doc = tdesign = None
    unit_mm = None
    total = len(work)
    manifest = open(manifest_path, "a", encoding="utf-8")
    try:
        for done, item in enumerate(work, 1):
            slot = kept.get((item["key"], item["body"]))
            if slot is not None:
                if slot[1] == "skipped":
                    result["skipped"] += 1
                else:
                    result["hidden"].append({"key": item["key"], "body": item["body"], "name": item["name"]})
            else:
                seq = next_seq
                next_seq += 1
                final = meshes_dir / f"{seq:05d}.stl"
                tri, error, visible = 0, None, True
                if not item["visible"]:
                    visible = False
                    meshfmt.write_stl(final, [])
                    result["hidden"].append({"key": item["key"], "body": item["body"], "name": item["name"]})
                else:
                    if doc is None:
                        app = adsk.core.Application.get()
                        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
                        tdesign = adsk.fusion.Design.cast(doc.products.itemByProductType("DesignProductType"))
                        tdesign.designType = adsk.fusion.DesignTypes.DirectDesignType
                        tdesign.fusionUnitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
                        _warmup(tdesign, tmp_dir, settings)
                    native = None
                    comp = natives.get(item["key"])
                    if comp is not None:
                        native = comp.bRepBodies.item(item["body"])
                    tmp_file = tmp_dir / final.name
                    if native is None:
                        error = "找不到这个实体"
                    else:
                        error = _export_one(tdesign, native, tmp_file, settings)
                    if error is None:
                        try:
                            recs = meshfmt.read_stl(tmp_file)
                            tri = meshfmt.stl_tri_count(recs)
                        except ValueError:
                            error = "STL 大小不对"
                        else:
                            if tri == 0:
                                error = "没有生成文件"
                    if error is None:
                        unit_mm = unit_mm if unit_mm is not None else _guess_unit(item["bbox"], recs, None)
                        os.replace(tmp_file, final)
                        result["exported"] += 1
                    else:
                        tri = 0
                        if tmp_file.exists():
                            tmp_file.unlink()
                        meshfmt.write_stl(final, [])
                        result["failed"].append({"key": item["key"], "body": item["body"], "name": item["name"], "error": error})
                row = _row(item, seq, tri, unit_mm if (unit_mm is not None and tri) else 1.0, settings, visible)
                manifest.write(json.dumps(row, ensure_ascii=False) + "\n")
                manifest.flush()
                os.fsync(manifest.fileno())
                count += 1
            if not progress(done, total):
                result["complete"] = False
                break
    finally:
        manifest.close()
        try:
            if doc is not None:
                doc.close(False)
        finally:
            shutil.rmtree(tmp_dir, ignore_errors=True)
    _write_json(info_path, {"format": "furdf.meshes", "version": 1, "complete": result["complete"], "fingerprint": fingerprint, "count": count})
    return result

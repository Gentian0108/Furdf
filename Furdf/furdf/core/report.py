"""检查报告：把 plan / model / 网格 / FK 自查留下的中间文件汇成 report.json 和 report.md。纯标准库。

规则见计划 0 §9.18。出错补跑时，出错步骤及其后各步写的中间文件是上一次留下的，一律当作不存在。
"""
import json
import math
import os
from datetime import datetime
from pathlib import Path

import furdf
from . import model
from .diag import Diagnostics, FurdfError, Level

STEP_ORDER = ("plan", "mesh", "model", "urdf", "preview", "fk_check", "render", "overlap", "report")  # 和 pipeline.STEP_ORDER 一致（报告在它前面，不能 import）
BLENDER_FILES = ("mesh_stats.json", "fk_check.json")
FILE_STEP = {"plan.json": "plan", "mesh_stats.json": "mesh", "model.json": "model", "fk_check.json": "fk_check", "overlap.json": "overlap"}
HINTS = ["URDF 只能表达树，闭环机构要自己断开一个关节"]
POSITIVE_ROT = "从轴正方向看，逆时针为正"
POSITIVE_TRANS = "沿轴正方向为正"
NOT_BLENDER = "这次没有在 Blender 里运行"
NOT_REACHED = "这次没有跑到这一步"
RELATIVE_NOTE = "偏差只相对原始网格，不保证相对 CAD 真实曲面"
MASS_LIST_MAX = 15   # 报告里每张实体清单最多列几条，多的写「还有 N 个」（mass_report 里的清单是完整的）
ZERO_REASONS = {"surface": "面实体", "zero_density": "材料密度为 0", "no_phys": "扫描时没读到"}
LEVELS = {"error": "错误", "warning": "警告", "info": "提示"}


# ---------------------------------------------------------------- 读中间文件

def _usable(name: str, failed_step: str | None) -> bool:
    """出错补跑时，出错步骤及其后各步的中间文件不算数。"""
    if failed_step is None or failed_step not in STEP_ORDER:
        return True
    return STEP_ORDER.index(FILE_STEP[name]) < STEP_ORDER.index(failed_step)


def _read_json(path: Path, new: Diagnostics) -> dict | None:
    if not path.is_file():
        return None
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        new.error("E701", "", f"{path.name} 读不了或不是 JSON：{e}", "删掉 cache/build 后重新构建")
        return None
    if not isinstance(data, dict):
        new.error("E701", "", f"{path.name} 不是 JSON 对象", "删掉 cache/build 后重新构建")
        return None
    return data


def _load(loader, path: Path, new: Diagnostics):
    if not path.is_file():
        return None
    try:
        return loader(path)
    except FurdfError as e:
        new.extend(e.diagnostics)
    except OSError as e:
        new.error("E702", "", f"读不了文件：{path}（{e.strerror}）")
    return None


def _num(v) -> float | None:
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) else None


def _name_table(plan) -> dict:
    out: dict = {}
    if plan is None:
        return out
    bodies: dict = {}
    for refs in plan.meshes.values():
        for r in refs:
            bodies.setdefault(r.key, set()).add(r.body)
    for refs in plan.meshes.values():
        for r in refs:
            label = "/".join(r.instance_path)
            out.setdefault((r.key, r.body), f"{label}（实体 {r.body}）" if len(bodies[r.key]) > 1 else label)
    return out


# ---------------------------------------------------------------- 各节内容

def _joints(m) -> list[dict]:
    out = []
    for j in m.joints:
        rot = j.type in ("revolute", "continuous")
        prism = j.type == "prismatic"
        k = math.degrees(1.0) if rot else 1.0
        lim = None
        if j.limit is not None:
            lim = {"lower": j.limit.lower * k, "upper": j.limit.upper * k, "effort": j.limit.effort, "velocity": j.limit.velocity * k}
        out.append({"name": j.name, "type": j.type, "parent": j.parent, "child": j.child, "axis": None if j.axis is None else list(j.axis),
                    "positive": POSITIVE_ROT if rot else (POSITIVE_TRANS if prism else None),
                    "zero_offset": j.zero_offset * k, "zero_unit": "deg" if rot else ("mm" if prism else None),
                    "limit": lim, "placeholder": bool(j.limit.placeholder) if j.limit is not None else False,
                    "mimic": None if j.mimic is None else {"joint": j.mimic.joint, "multiplier": j.mimic.multiplier, "offset": j.mimic.offset},
                    "calibrated": j.calibrated, "notes": j.notes,
                    "anchor": {"axis": j.notes.get("axis_anchor"), "origin": j.notes.get("origin_anchor")}})
    return out


def _claims(plan, stats: dict | None) -> dict:
    c = plan.claims
    tri = {}
    if stats is not None:
        tri = {x.get("name"): _int(x["tri"]) for x in _dicts(stats.get("links")) if isinstance(x.get("name"), str) and _num(x.get("tri")) is not None}
    return {"per_link": [{"link": k, "parts": n, "tri": tri.get(k)} for k, n in c.per_link.items()],
            "overridden": c.overridden, "spatial": c.spatial, "excluded": c.excluded, "zero_hit": c.zero_hit}


def _dicts(v) -> list[dict]:
    """JSON 里该是「对象列表」的地方：不是列表就当空，列表里不是对象的项跳过。"""
    return [x for x in v if isinstance(x, dict)] if isinstance(v, list) else []


def _int(v) -> int:
    n = _num(v)
    return int(n) if n is not None else 0


def _hashable(v):
    return v if isinstance(v, (str, int, float, bool)) or v is None else str(v)


def _dev_pair(dev: float, tol: float) -> tuple[str, str]:
    """偏差和它的上限并排写时的两个数。按 4 位小数四舍五入后写成一样、实际却不等（0.07999 和 0.08），
    读的人会以为刚好顶格；这时多写几位，直到两个数分得开。真的相等才写成一样。"""
    for digits in range(4, 9):
        a, b = f"{dev:.{digits}f}", f"{tol:.{digits}f}"
        if a != b:
            return a, b
    return f"{dev:.4f}", f"{tol:.4f}"


def _mesh(stats: dict | None, names: dict) -> dict | None:
    parts = _dicts(stats.get("parts")) if stats is not None else []
    if not parts:
        return None
    rows = []
    tri_in = tri_out = 0
    relative = False
    for p in parts:
        tri_in += _int(p.get("tri_in"))
        tri_out += _int(p.get("tri_out"))
        relative = relative or p.get("relative_only") is True
        key, body = _hashable(p.get("key")), _hashable(p.get("body"))
        rows.append({"name": names.get((key, body), str(key)), "key": key, "body": body,
                     "dev_max_mm": _num(p.get("dev_max_mm")) or 0.0, "dev_p99_mm": _num(p.get("dev_p99_mm")) or 0.0,
                     "tol_mm": _num(p.get("tol_mm")) or 0.0})
    ranked = sorted(rows, key=lambda r: -r["dev_max_mm"])
    return {"max_dev_mm": ranked[0]["dev_max_mm"], "relative_only": relative, "tri_in": tri_in, "tri_out": tri_out,
            "worst": ranked[:10], "over": [r for r in ranked if r["dev_max_mm"] > r["tol_mm"]]}


def _ground(m, stats: dict | None) -> dict | None:
    if m is None or m.ground_height_mm is None:
        return None
    h = float(m.ground_height_mm)
    near = []
    for p in _dicts(stats.get("lowest_parts")) if stats is not None else []:
        v = _num(p.get("height_mm"))
        path = p.get("instance_path")
        if v is not None:
            near.append({"name": "/".join(map(str, path)) if isinstance(path, list) else "", "body": _hashable(p.get("body")),
                         "clearance_mm": v - h})
    near.sort(key=lambda x: x["clearance_mm"])
    return {"height_mm": h, "nearest": near}


def _mirror(plan) -> dict:
    out = {}
    for link, refs in plan.meshes.items():
        n = sum(1 for r in refs if r.mirrored)
        if n:
            out[link] = n
    return out


def _fk(data: dict | None, stamps: dict) -> dict | None:
    if data is None:
        return None
    stale = False
    try:
        fk, ur = stamps["fk_check"]["at"], stamps["urdf"]["at"]
        stale = datetime.fromisoformat(fk) < datetime.fromisoformat(ur)
    except (KeyError, TypeError, ValueError):
        pass
    return dict(data, stale=stale)


def _new_diags(m, mesh, fk) -> Diagnostics:
    d = Diagnostics()
    if mesh is not None and mesh["over"]:
        over = mesh["over"]
        d.warn("W701", "", f"{len(over)} 个零件的网格偏差超过自己的容差（最大 {over[0]['dev_max_mm']:.4f} mm）",
               "把 [robot] 的 mesh_max_dev_mm 调大，或检查这些零件的曲面",
               ["{}（{} / {} mm）".format(o["name"], *_dev_pair(o["dev_max_mm"], o["tol_mm"])) for o in over])
    if m is not None:
        active = [j for j in m.joints if j.type != "fixed"]
        if active:
            d.info("I702", "", f"有 {len(active)} 个活动关节，需要有人发布关节状态", "运行时需要有程序给这些关节发送关节值",
                   [j.name for j in active if j.mimic is None])
    if fk is not None and fk.get("ok") is False:
        d.error("E710", "", f"URDF 和预览的自查没通过（网格最大差 {_num(fk.get('mesh_max_mm')) or 0.0:.4f} mm，阈值 {_num(fk.get('threshold')) or 0.0:g}）",
                "看 cache/build/fk_check.json 里哪个姿态、哪个 link 差得多",
                [str(x) for x in fk.get("problems", [])[:10]] if isinstance(fk.get("problems"), list) else ())
    return d


def overlap_diagnostics(data: dict) -> Diagnostics:
    """overlap.json 的穿插对 -> I803（相邻）/ W806（不相邻）。overlap 步骤和报告共用这一处措辞。"""
    d = Diagnostics()
    for p in _dicts(data.get("pairs") if isinstance(data, dict) else None):
        a, b, n = p.get("a"), p.get("b"), _int(p.get("tri_pairs"))
        if not isinstance(a, str) or not isinstance(b, str):
            continue
        msg = f"CAD 姿态下 {a} 和 {b} 的网格互相穿插（{n} 对三角形）"
        if p.get("adjacent") is True:
            d.info("I803", "", msg, "它们由关节直接相连，多半是装配本来就贴着；运动规划软件里可以把这一对设成不查碰撞")
        else:
            d.warn("W806", "", msg, "多半是零件认领错了，或模型本身有干涉；三角形对数很少时多是擦边，可以不管")
    return d


def _collision(plan, ov_raw: dict | None) -> dict | None:
    if plan is None:
        return None
    if not plan.collision:
        return {"enabled": False}
    out = {"enabled": True, "links": sum(1 for refs in plan.meshes.values() if refs), "pairs": None}
    if ov_raw is not None:
        out["pairs"] = [p for p in _dicts(ov_raw.get("pairs")) if isinstance(p.get("a"), str) and isinstance(p.get("b"), str)]      # 和 overlap_diagnostics 一样跳过残缺的对
        out["seconds"] = _num(ov_raw.get("seconds"))
    return out


def _merge(*groups: list[dict]) -> list[dict]:
    seen, out = set(), []
    for g in groups:
        for x in g:
            key = (x["code"], x["where"], x["message"])
            if key not in seen:
                seen.add(key)
                out.append(x)
    return out


def build_report(build_dir: Path, output_dir: Path, run_diags: Diagnostics | None = None, failed_step: str | None = None) -> dict:
    build_dir, output_dir = Path(build_dir), Path(output_dir)
    new = Diagnostics()
    ok_file = {n: _usable(n, failed_step) for n in FILE_STEP}
    stamps = _read_json(build_dir / "stamps.json", Diagnostics()) or {}
    plan_file = _load(model.load_plan, build_dir / "plan.json", new) if ok_file["plan.json"] else None
    m = _load(model.load_model, build_dir / "model.json", new) if ok_file["model.json"] else None
    plan = m.plan if m is not None else plan_file
    stats = _read_json(build_dir / "mesh_stats.json", new) if ok_file["mesh_stats.json"] else None
    fk_raw = _read_json(build_dir / "fk_check.json", new) if ok_file["fk_check.json"] else None

    fk = _fk(fk_raw, stamps)
    mesh = _mesh(stats, _name_table(plan))
    base = plan.diagnostics.to_json() if plan is not None else []
    new.extend(_new_diags(m, mesh, fk))
    want_ov = ok_file["overlap.json"] and not (plan is not None and not plan.collision)      # collision = false：不读，旧文件里的穿插不进诊断
    ov_raw = _read_json(build_dir / "overlap.json", new) if want_ov else None      # 读不了也像别的中间文件一样记 E701
    ov = overlap_diagnostics(ov_raw).to_json() if ov_raw is not None else []      # 只进合并列表：步骤已经把同样的条目记进了本次的 ctx.diags
    diags = _merge(base, new.to_json(), run_diags.to_json() if run_diags is not None else [], ov)
    counts = {lv: sum(1 for x in diags if x["level"] == lv) for lv in ("error", "warning", "info")}
    sensors = None
    if m is not None:
        checks = plan.sensor_checks
        sensors = [{"name": k.name, "sensor_type": k.sensor_type,
                    "shell": next((c for c in checks if isinstance(c, dict) and c.get("sensor") == k.name), None)}
                   for k in m.links if k.sensor_type]
    renders_dir = output_dir / "renders"
    renders = sorted(p.name for p in renders_dir.glob("*.png")) if renders_dir.is_dir() else []
    return {
        "format": "furdf.report", "version": 1,
        "robot": plan.robot if plan is not None else None,
        "generated": datetime.now().isoformat(timespec="seconds"), "tool_version": furdf.__version__,
        "ok": failed_step is None and counts["error"] == 0 and (fk is None or fk.get("ok") is not False),
        "failed_step": failed_step, "counts": counts, "diagnostics": diags,
        "steps": {n: (stamps.get(n) or {}).get("at") if isinstance(stamps.get(n), dict) else None for n in STEP_ORDER},
        "fk_check": fk,
        "claims": _claims(plan, stats) if plan is not None else None,
        "joints": _joints(m) if m is not None else None,
        "sensors": sensors,
        "calib": plan.calib_diffs if plan is not None else None,
        "mesh": mesh, "ground": _ground(m, stats),
        "collision": _collision(plan, ov_raw),
        "mirror": _mirror(plan) if plan is not None else None, "mass": (plan.mass_report or None) if plan is not None else None, "hints": list(HINTS),
        "renders": renders,
        "output_dir": str(output_dir),
        "_new": new.to_json(),
    }


# ---------------------------------------------------------------- report.md

def _missing(rep: dict, blender: bool = False) -> str:
    return NOT_BLENDER if blender and rep["failed_step"] is None else NOT_REACHED


def _diag_lines(rep: dict) -> list[str]:
    c = rep["counts"]
    out = [f"共 {c['error']} 个错误、{c['warning']} 个警告、{c['info']} 个提示。"]
    if rep["failed_step"]:
        out.append(f"构建停在 {rep['failed_step']} 这一步。")
    if not rep["diagnostics"]:
        out.append("没有问题。")
    for lv in ("error", "warning", "info"):
        for x in rep["diagnostics"]:
            if x["level"] != lv:
                continue
            out.append(f"- [{LEVELS[lv]} {x['code']}] " + (f"{x['where']}：{x['message']}" if x["where"] else x["message"]))
            if x.get("hint"):
                out.append(f"  - 改法：{x['hint']}")
            for cand in x.get("candidates", [])[:10]:
                out.append(f"  - 候选：{cand}")
    return out


def _fk_lines(rep: dict) -> list[str]:
    fk = rep["fk_check"]
    if fk is None:
        return [_missing(rep, True)]
    out = [f"结论：{'通过' if fk.get('ok') else '没通过'}（阈值 {fk.get('threshold')}，mm 和度共用）。",
           f"网格位置最大差 {_f(fk.get('mesh_max_mm'))} mm；CAD 姿态下 {_f(fk.get('cad_pose_mesh_max_mm'))} mm。"]
    for p in _dicts(fk.get("poses")):
        out.append(f"- 姿态 {p.get('name')}：位置最大差 {_f(p.get('max_pos_mm'))} mm，角度最大差 {_f(p.get('max_ang_deg'))}°")
    if fk.get("stale"):
        out.append("注意：这份自查比 URDF 旧，URDF 之后又重新生成过，结论可能已不适用。")
    return out


def _f(v, nd: int = 4) -> str:
    """报告里的数字：定点小数；不是有限数字就写「无」。"""
    n = _num(v)
    return "无" if n is None else f"{n:.{nd}f}"


def _g(v, nd: int = 4) -> str:
    """质量这类数字：最多 nd 位小数，去掉多余的 0（1.2500 写 1.25）。"""
    n = _num(v)
    return "无" if n is None else (f"{n:.{nd}f}".rstrip("0").rstrip(".") or "0")


def _vec(v) -> str:
    return "[" + ", ".join(_f(x, 2) for x in v) + "]" if isinstance(v, (list, tuple)) else "无"


def _shell_text(c) -> str:
    if not isinstance(c, dict):
        return "没有结果"
    verdict = "通过" if c.get("ok") else "不通过"
    tol = _num(c.get("tol_mm"))
    return (f"状态 {c.get('status')}，期望 {_vec(c.get('expected_mm'))} mm，实际 {_vec(c.get('actual_mm'))} mm，"
            f"容差 {'无' if tol is None else f'{tol:g}'} mm，{verdict}")


def _path(p) -> str:
    return "/".join(map(str, p))


def _claim_lines(rep: dict) -> list[str]:
    c = rep["claims"]
    if c is None:
        return [_missing(rep)]
    out = ["每个 link 的零件数和三角形数："]
    for p in c["per_link"]:
        out.append(f"- {p['link']}：{p['parts']} 个零件" + (f"，{p['tri']} 个三角形" if p["tri"] is not None else ""))
    if c["overridden"]:
        out += ["", "被覆盖的认领："]
        out += [f"- {_path(o['path'])}：{o['loser']} → {o['winner']}（{o.get('by')}）" for o in c["overridden"]]
    if c["spatial"]:
        out += ["", "就近归并的零件："]
        out += [f"- {_path(s['path'])} → {s['link']}（距离 {s['distance_mm']:.1f} mm）" for s in c["spatial"]]
    if c["excluded"]:
        out += ["", "被排除的零件："]
        out += [f"- {_path(e['path'])}" for e in c["excluded"]]
    if c["zero_hit"]:
        out += ["", "没命中任何零件的规则："]
        out += [f"- {z}" for z in c["zero_hit"]]
    return out


def _joint_lines(rep: dict) -> list[str]:
    if rep["joints"] is None:
        return [_missing(rep)]
    out = []
    for j in rep["joints"]:
        out.append(f"- {j['name']}（{j['type']}）：{j['parent']} → {j['child']}")
        if j["axis"] is not None:
            out.append(f"  - 轴 {[round(v, 6) for v in j['axis']]}；正方向：{j['positive']}")
        if j["zero_unit"]:
            out.append(f"  - 零位偏移 {j['zero_offset']:.4g} {j['zero_unit']}")
        if j["limit"] is not None:
            lim = j["limit"]
            out.append(f"  - 限位 {lim['lower']:.4g} … {lim['upper']:.4g}，最大力 {lim['effort']:g}，最大速度 {lim['velocity']:.4g}"
                       + ("（最大力或最大速度是占位值）" if j["placeholder"] else ""))
        if j["mimic"] is not None:
            out.append(f"  - 跟随 {j['mimic']['joint']}（倍数 {j['mimic']['multiplier']:g}，偏移 {j['mimic']['offset']:g}）")
        out.append(f"  - 轴的依据：{j['anchor']['axis'] or '无'}；原点的依据：{j['anchor']['origin'] or '无'}")
        if j["calibrated"]:
            out.append("  - 用了标定值")
    return out


def _sensor_lines(rep: dict) -> list[str]:
    out = []
    if rep["sensors"] is None:
        out.append(_missing(rep))
    elif not rep["sensors"]:
        out.append("没有传感器。")
    for s in rep["sensors"] or []:
        out.append(f"- {s['name']}（{s['sensor_type']}）：外壳核对，{_shell_text(s['shell'])}")
    out += ["", "用了标定值的坐标系及差值："]
    if rep["calib"] is None:
        out.append(_missing(rep))
    elif not rep["calib"]:
        out.append("没有用标定值。")
    for c in rep["calib"] or []:
        out.append(f"- {c['frame']} 相对 {c['relative_to']}：位置差 {c['d_pos_mm']:.3f} mm，角度差 {c['d_ang_deg']:.3f}°")
    return out


def _mesh_lines(rep: dict) -> list[str]:
    mesh = rep["mesh"]
    if mesh is None:
        return [_missing(rep, True)]
    out = [f"三角形：减面前 {mesh['tri_in']}，减面后 {mesh['tri_out']}；最大偏差 {mesh['max_dev_mm']:.4f} mm。"]
    if mesh["relative_only"]:
        out.append(RELATIVE_NOTE + "。")
    out.append("偏差最大的零件：")
    for r in mesh["worst"]:
        dev, tol = _dev_pair(r["dev_max_mm"], r["tol_mm"])
        out.append(f"- {r['name']}：最大 {dev} mm，99% 分位 {r['dev_p99_mm']:.4f} mm，容差 {tol} mm")
    if mesh["over"]:
        out += ["", "超过自己容差的零件："]
        out += ["- {}：{} / {} mm".format(r["name"], *_dev_pair(r["dev_max_mm"], r["tol_mm"])) for r in mesh["over"]]
    return out


def _ground_lines(rep: dict) -> list[str]:
    g = rep["ground"]
    if g is None:
        return ["不着地，或这次没有地面高度。"]
    out = [f"地面高度 {g['height_mm']:.3f} mm（设计坐标）。"]
    out += [f"- {n['name']}（实体 {n['body']}）：离地 {n['clearance_mm']:.4f} mm" for n in g["nearest"]]
    return out


def _mirror_lines(rep: dict) -> list[str]:
    out = []
    if rep["mirror"] is None:
        out.append(_missing(rep))
    elif not rep["mirror"]:
        out.append("没有镜像零件。")
    out += [f"- {k}：{n} 个镜像零件" for k, n in (rep["mirror"] or {}).items()]
    out += ["", *[f"- {h}" for h in rep["hints"]]]
    return out


def _part_line(x: dict, tail: str = "") -> str:
    return f"- {_path(x.get('path'))}/{x.get('body')}（{x.get('link')}）{tail}"


def _listed(title: str, items: list[dict], tail) -> list[str]:
    if not items:
        return []
    out = ["", title, *[_part_line(x, tail(x)) for x in items[:MASS_LIST_MAX]]]
    if len(items) > MASS_LIST_MAX:
        out.append(f"- 还有 {len(items) - MASS_LIST_MAX} 个")
    return out


def _mass_lines(rep: dict) -> list[str]:
    ms = rep["mass"]
    if ms is None:
        return [_missing(rep)]
    head = f"整机 {_g(ms.get('total_kg'))} kg"
    if _num(ms.get("fusion_total_kg")) is not None:
        head += f"（Fusion 算的整机 {_g(ms['fusion_total_kg'])} kg）"
    if _num(ms.get("balance")) is not None:
        head += f"；按 total_mass_kg = {_g(ms.get('target_kg'))} kg 配平，材料兜底部分乘了 {_g(ms['balance'])}"
    out = [head, "", "| link | 质量 kg | 质心 mm（link 坐标系） | 规则 kg | 传感器库 kg | 材料 kg | 按包围盒估算 |", "|---|---|---|---|---|---|---|"]
    for r in _dicts(ms.get("links")):
        out.append(f"| {r.get('link')} | {_g(r.get('mass_kg'))} | {_vec(r['com_mm']) if r.get('com_mm') else '—'} | {_g(r.get('rule_kg'))} | "
                   f"{_g(r.get('sensor_kg'))} | {_g(r.get('material_kg'))} | {_int(r.get('estimated'))} |")
    out += ["", "规则："]
    rules = _dicts(ms.get("rules"))
    out += [f"- {r.get('where')}（{r.get('source') or '没写出处'}）：命中 {_int(r.get('hits'))} 个，共 {_g(r.get('mass_kg'))} kg" for r in rules] \
        or ["没有写质量规则，全部按 Fusion 的材料算。"]
    dm = ms.get("default_material") if isinstance(ms.get("default_material"), dict) else {}
    out += _listed(f"用默认材料「{dm.get('name')}」的实体（按体积从大到小）：", _dicts(dm.get("parts")),
                   lambda x: f"：{(_num(x.get('volume_mm3')) or 0.0) / 1000:.1f} cm³")
    out += _listed("质量为 0、没算进去的实体：", _dicts(ms.get("zero")), lambda x: f"：{ZERO_REASONS.get(x.get('reason'), x.get('reason'))}")
    out += _listed("形状按包围盒估算的实体：", _dicts(ms.get("estimated")), lambda x: "")
    sc = ms.get("self_check")
    if not isinstance(sc, dict):
        out += ["", "自查：没有 Fusion 的整机数据，没查。"]
    elif sc.get("ok"):
        out += ["", "自查：通过。"]
    else:
        out += ["", f"自查：没通过（质量相对差 {_f(sc.get('d_mass_rel'), 6)}，质心差 {_f(sc.get('d_com_mm'))} mm，惯量相对差 {_f(sc.get('d_inertia_rel'), 6)}）。"]
    return out


def _collision_lines(rep: dict) -> list[str]:
    c = rep.get("collision")
    if c is None:
        return [_missing(rep)]
    if not c.get("enabled"):
        return ["没有输出碰撞体（[robot] collision = false），也没有做穿插检查。"]
    if c.get("pairs") is None:
        return [_missing(rep, blender=True)]
    out = [f"{_int(c.get('links'))} 个 link 带碰撞体，和显示用同一个网格。CAD 姿态下的穿插检查用了 {_g(c.get('seconds'), 2)} 秒。"]
    for adjacent, title in ((True, "相邻 link 的穿插（运动规划软件里可以把这些对设成不查碰撞）："), (False, "不相邻 link 的穿插（请核对）：")):
        rows = [f"- {p.get('a')} — {p.get('b')}：{_int(p.get('tri_pairs'))} 对三角形" for p in c["pairs"] if (p.get("adjacent") is True) == adjacent]
        out += ["", title, *(rows or ["没有。"])]
    out += ["", "MuJoCo 会把每个网格包成凸包，夹缝会被填平，见使用说明的「碰撞体」一节。"]
    return out


def _remind_lines(rep: dict) -> list[str]:
    out = []
    if rep["mesh"] is not None and rep["mesh"]["relative_only"]:
        out.append(f"- {RELATIVE_NOTE}。")
    out += [f"- {x['message']}（{x['code']}）" for x in rep["diagnostics"] if x["code"] in ("W702", "W701", "I702")]
    return out or ["没有。"]


def _markdown(rep: dict) -> str:
    head = [f"# 检查报告：{rep['robot'] or '（未知）'}", "",
            f"生成于 {rep['generated']}，furdf {rep['tool_version']}。结论：{'通过' if rep['ok'] else '没通过'}。", ""]
    secs = [("1. 问题汇总", _diag_lines), ("2. FK 自查", _fk_lines), ("3. 零件分配", _claim_lines), ("4. 关节", _joint_lines),
            ("5. 传感器", _sensor_lines), ("6. 网格", _mesh_lines), ("7. 地面", _ground_lines), ("8. 镜像与闭环", _mirror_lines),
            ("9. 质量", _mass_lines), ("10. 碰撞", _collision_lines), ("11. 提醒", _remind_lines)]
    lines = head
    for title, fn in secs:
        lines += [f"## {title}", "", *fn(rep), ""]
    return "\n".join(lines)


def new_diagnostics(report: dict) -> Diagnostics:
    """本次报告新记的问题（W701、I702、E710，以及读不了中间文件的 E701 / E702），给 report 步骤并进 ctx.diags。"""
    return Diagnostics.from_json(report.get("_new", []))


def _atomic(path: Path, text: str) -> None:
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(text, encoding="utf-8")
    os.replace(tmp, path)


def write_report(report: dict, output_dir: Path) -> None:
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    body = {k: v for k, v in report.items() if not k.startswith("_")}
    _atomic(output_dir / "report.json", json.dumps(body, ensure_ascii=False, indent=1) + "\n")
    _atomic(output_dir / "report.md", _markdown(report))


def summary_text(report: dict) -> str:
    name = report["robot"] or "（未知）"
    c = report["counts"]
    lines = [f"{name}：通过" if report["ok"] else f"{name}：有 {c['error']} 个错误"]
    if report["failed_step"]:
        lines.append(f"停在 {report['failed_step']} 这一步")
    fk = report["fk_check"]
    if fk is not None and fk.get("ok") is False:
        lines.append("FK 自查没通过")
    if report["joints"] is not None:
        active = sum(1 for j in report["joints"] if j["type"] != "fixed")
        tri = report["mesh"]["tri_out"] if report["mesh"] else None
        lines.append(f"{len(report['joints']) + 1} 个 link，{len(report['joints'])} 个关节（{active} 个活动）" + (f"，{tri} 个三角形" if tri else ""))
    if report.get("mass") is not None:
        lines.append(f"质量 {_g(report['mass'].get('total_kg'), 3)} kg，{sum(1 for r in _dicts(report['mass'].get('links')) if r.get('com_mm'))} 个 link 带惯量")
    far = sum(1 for p in _dicts((report.get("collision") or {}).get("pairs")) if p.get("adjacent") is not True)
    if far:
        lines.append(f"不相邻 link 穿插 {far} 对，请看报告")
    if report["mesh"] is not None:
        top = max((o["tol_mm"] for o in report["mesh"]["worst"]), default=0.0)
        lines.append("网格最大偏差 {} / 上限 {} mm".format(*_dev_pair(report["mesh"]["max_dev_mm"], top)))
    if report["ground"] is not None:
        lines.append(f"地面高度 {report['ground']['height_mm']:.1f} mm")
    for lv, label in (("error", "错误"), ("warning", "警告")):
        codes = list(dict.fromkeys(x["code"] for x in report["diagnostics"] if x["level"] == lv))
        if codes:
            lines.append(f"{label}：{'、'.join(codes[:5])}")
    lines.append(f"报告：{Path(report['output_dir']) / 'report.md'}")
    return "\n".join(lines[:12])[:600]

"""检查报告的 Markdown 渲染（report.md）与简短摘要文本（summary_text）。纯标准库。"""
from __future__ import annotations

import math
import re
from pathlib import Path

from . import mjcf, mjcheck

__all__ = [
    "ACT_SOURCE", "BASE_LABELS", "LEVELS", "LOOP_KIND_CN", "MASS_LIST_MAX", "MOTOR_FROM", "NOT_BLENDER", "NOT_REACHED",
    "RELATIVE_NOTE", "SITE_KIND_CN", "WHEEL_KIND_CN", "ZERO_REASONS", "_claim_lines", "_collision_lines", "_dev_pair",
    "_diag_lines", "_dicts", "_fk_lines", "_ground_lines", "_int", "_isaac_lines", "_joint_lines", "_markdown",
    "_mass_lines", "_mesh_lines", "_mirror_lines", "_mujoco_lines", "_num", "_remind_lines", "_sensor_lines",
    "_shell_text", "_tilde", "render_report_md", "summary_text",
]

NOT_BLENDER = "这次没有在 Blender 里运行"
NOT_REACHED = "这次没有跑到这一步"
RELATIVE_NOTE = "偏差只相对原始网格，不保证相对 CAD 真实曲面"
MASS_LIST_MAX = 15   # 报告里每张实体清单最多列几条，多的写「还有 N 个」（mass_report 里的清单是完整的）
ZERO_REASONS = {"surface": "面实体", "zero_density": "材料密度为 0", "no_phys": "扫描时没读到"}
LEVELS = {"error": "错误", "warning": "警告", "info": "提示"}
MOTOR_FROM = {"motor": "型号", "limit": "手写"}   # 力矩、转速是从哪来的
SITE_KIND_CN = {"point": "点位", "touch": "触觉", "force": "六维力/力矩"}
LOOP_KIND_CN = {"connect": "球铰", "hinge": "单轴铰链", "weld": "刚性固连"}
WHEEL_KIND_CN = {"omni": "正交滚子轮", "mecanum": "麦克纳姆轮"}
BASE_LABELS = {
    "free": "自由底座（带 freejoint）",
    "planar": "虚拟平面底座（planar_x / planar_y / planar_yaw 三自由度）",
    "fixed": "固定底座",
}
ACT_SOURCE = {"inertia": "按惯量算", "gravity": "按重力算", "floor": "惯量太小，用了下限", "config": "配置里指定"}
_RE_JOINT_WHERE = re.compile(r"^joint\[([^\]]+)\]")


def _num(v) -> float | None:
    return float(v) if isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) else None


def _dicts(v) -> list[dict]:
    """JSON 里该是「对象列表」的地方：不是列表就当空，列表里不是对象的项跳过。"""
    return [x for x in v if isinstance(x, dict)] if isinstance(v, list) else []


def _int(v) -> int:
    n = _num(v)
    return int(n) if n is not None else 0


def _dev_pair(dev: float, tol: float) -> tuple[str, str]:
    """偏差和它的上限并排写时的两个数。按 4 位小数四舍五入后写成一样、实际却不等时多写几位，直到分得开。"""
    for digits in range(4, 9):
        a, b = f"{dev:.{digits}f}", f"{tol:.{digits}f}"
        if a != b:
            return a, b
    return f"{dev:.4f}", f"{tol:.4f}"


def _tilde(text: str, platform: str | None = None, home: str | None = None) -> str:
    """显示用：开头是家目录的换成 ~（不让用户名进报告）。"""
    return mjcheck.tilde(text, platform=platform, home=home)


def _missing(rep: dict, blender: bool = False) -> str:
    return NOT_BLENDER if blender and rep["failed_step"] is None else NOT_REACHED


def _w702_joint_name(where: str) -> str:
    m = _RE_JOINT_WHERE.match(where)
    return m.group(1) if m else (where or "未知关节")


def _w702_names_desc(items: list[dict]) -> str:
    names = list(dict.fromkeys(_w702_joint_name(str(x.get("where") or "")) for x in items))
    if len(names) <= 4:
        return "、".join(names)
    return f"{'、'.join(names[:4])} 等 {len(names)} 个关节"


def _diag_lines(rep: dict) -> list[str]:
    c = rep["counts"]
    out = [f"共 {c['error']} 个错误、{c['warning']} 个警告、{c['info']} 个提示。"]
    if rep["failed_step"]:
        out.append(f"构建停在 {rep['failed_step']} 这一步。")
    if not rep["diagnostics"]:
        out.append("没有问题。")
    w702 = [x for x in rep["diagnostics"] if x["code"] == "W702"]
    collapse_w702 = len(w702) >= 2
    w702_emitted = False
    for lv in ("error", "warning", "info"):
        for x in rep["diagnostics"]:
            if x["level"] != lv:
                continue
            if collapse_w702 and x["code"] == "W702":
                if not w702_emitted:
                    w702_emitted = True
                    desc = _w702_names_desc(w702)
                    out.append(f"- [{LEVELS[lv]} W702] {desc}的 limit：最大力或最大速度没写，URDF 里用了占位值（共 {len(w702)} 条）")
                    hint = next((d.get("hint") for d in w702 if d.get("hint")), "需要真实值时写 effort 和 velocity")
                    out.append(f"  - 改法：{hint}")
                continue
            out.append(f"- [{LEVELS[lv]} {x['code']}] " + (f"{x['where']}：{x['message']}" if x["where"] else x["message"]))
            if x.get("hint"):
                out.append(f"  - 改法：{x['hint']}")
            for cand in x.get("candidates", [])[:10]:
                out.append(f"  - 候选：{cand}")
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


def _k(v) -> str:
    n = _num(v)
    return "—" if n is None else f"{n:.4g}"


def _faces(n: int) -> str:
    return f"{n // 10000} 万" if n % 10000 == 0 else str(n)


def _path(p) -> str:
    return "/".join(map(str, p))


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


def _shell_text(c) -> str:
    if not isinstance(c, dict):
        return "没有结果"
    verdict = "通过" if c.get("ok") else "不通过"
    tol = _num(c.get("tol_mm"))
    return (f"状态 {c.get('status')}，期望 {_vec(c.get('expected_mm'))} mm，实际 {_vec(c.get('actual_mm'))} mm，"
            f"容差 {'无' if tol is None else f'{tol:g}'} mm，{verdict}")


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
        if "motor" in j:
            u = j["motor"]
            out.append(f"  - 电机 {u['model']}：最大力矩 {u['effort']:g} N·m（{MOTOR_FROM[u['effort_from']]}），"
                       f"最高转速 {_g(u['velocity_deg_s'], 2)} °/s（{MOTOR_FROM[u['velocity_from']]}）")
        if "damping" in j or "friction" in j:
            dyn_parts = []
            if "damping" in j:
                dyn_parts.append(f"阻尼 {_g(j['damping'])}")
            if "friction" in j:
                dyn_parts.append(f"静摩擦 {_g(j['friction'])}")
            out.append("  - 动力学：" + "，".join(dyn_parts))
        if j["mimic"] is not None:
            out.append(f"  - 跟随 {j['mimic']['joint']}（倍数 {j['mimic']['multiplier']:g}，偏移 {j['mimic']['offset']:g}）")
        out.append(f"  - 轴的依据：{j['anchor']['axis'] or '无'}；原点的依据：{j['anchor']['origin'] or '无'}")
        if j["calibrated"]:
            out.append("  - 用了标定值")
    if rep.get("motors"):
        out += ["", "用到的电机型号："]
        for u in rep["motors"]:
            arm = u["armature_kg_m2"]
            out.append(f"- {u['model']}（{'已核实' if u['status'] == 'verified' else '没核实'}）："
                       + ("没有转子惯量" if arm is None else f"转子惯量 {arm:g} kg·m²")
                       + f"；力矩和转速的出处：{u['source']}" + ("" if arm is None else f"；转子惯量的出处：{u['armature_source']}"))
    return out


def _sensor_lines(rep: dict) -> list[str]:
    out = []
    if rep["sensors"] is None:
        out.append(_missing(rep))
    elif not rep["sensors"]:
        out.append("没有传感器。")
    for s in rep["sensors"] or []:
        if s.get("sensor_type"):
            out.append(f"- {s['name']}（{s['sensor_type']}）：外壳核对，{_shell_text(s['shell'])}")
        else:
            part_txt = f"，零件 {s['part']}" if s.get("part") else ""
            out.append(
                f"- {s['name']}（自定义传感器，挂在 {s.get('parent') or '无'} 上{part_txt}）："
                "按配置 origin / axes 定位（无内置库外壳尺寸核对）"
            )
    sites = _dicts(rep.get("sites"))
    if sites:
        out += ["", "感应点与功能点位（[[site]]）："]
        for st in sites:
            kind = st.get("kind") or "point"
            klabel = f"{kind}（{SITE_KIND_CN[kind]}）" if kind in SITE_KIND_CN else str(kind)
            out.append(
                f"- {st.get('name')}（{klabel}，挂在 {st.get('parent') or '无'} 上，半径 {_g(st.get('radius_mm'), 2)} mm）："
                f"相对父 link {_vec(st.get('xyz_mm'))} mm（姿态 {_vec(st.get('rpy_deg'))}°），设计坐标 {_vec(st.get('cad_xyz_mm'))} mm"
            )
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
    loops = _dicts(rep.get("loops"))
    if loops:
        out += ["", "闭环机构（[[loop]]）："]
        for lp in loops:
            kind = str(lp.get("kind") or "connect")
            klabel = f"{kind}（{LOOP_KIND_CN[kind]}）" if kind in LOOP_KIND_CN else kind
            out.append(f"- {lp.get('name') or '未命名'}（{klabel}）：{lp.get('link1') or '未知'} ↔ {lp.get('link2') or '未知'}")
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
    dm = ms.get("default_material") if isinstance(ms.get("default_material"), dict) else {}
    dm_name = str(dm.get("name") or "")
    is_step = dm_name.startswith("STEP")
    out += ["", "规则："]
    rules = _dicts(ms.get("rules"))
    no_rules_txt = "没有写质量规则，全部按 STEP 默认材料（1.0 g/cm³）算。" if is_step else "没有写质量规则，全部按 Fusion 的材料算。"
    out += [f"- {r.get('where')}（{r.get('source') or '没写出处'}）：命中 {_int(r.get('hits'))} 个，共 {_g(r.get('mass_kg'))} kg" for r in rules] \
        or [no_rules_txt]
    out += _listed(f"用默认材料「{dm.get('name')}」的实体（按体积从大到小）：", _dicts(dm.get("parts")),
                   lambda x: f"：{(_num(x.get('volume_mm3')) or 0.0) / 1000:.1f} cm³")
    out += _listed("质量为 0、没算进去的实体：", _dicts(ms.get("zero")), lambda x: f"：{ZERO_REASONS.get(x.get('reason'), x.get('reason'))}")
    out += _listed("形状按包围盒估算的实体：", _dicts(ms.get("estimated")), lambda x: "")
    sc = ms.get("self_check")
    if not isinstance(sc, dict):
        no_sc_txt = "自查：STEP 导入无 CAD 整机质量基准，按体积 × 默认材料密度汇总。" if is_step else "自查：没有 Fusion 的整机数据，没查。"
        out += ["", no_sc_txt]
    elif sc.get("ok"):
        out += ["", "自查：通过。"]
    else:
        out += ["", f"自查：没通过（质量相对差 {_f(sc.get('d_mass_rel'), 6)}，质心差 {_f(sc.get('d_com_mm'))} mm，惯量相对差 {_f(sc.get('d_inertia_rel'), 6)}）。"]
    return out


def _prim_line(p: dict) -> str:
    shape = p.get("shape")
    note = f"（由短粗 {p['fallback_from']} 自动退化）" if p.get("fallback_from") else ""
    if shape == "box":
        detail = f"尺寸 {_vec(p.get('size_mm'))} mm"
    elif shape == "sphere":
        detail = f"半径 {_g(p.get('radius_mm'), 2)} mm"
    elif shape == "cylinder":
        detail = f"半径 {_g(p.get('radius_mm'), 2)} mm，长 {_g(p.get('length_mm'), 2)} mm"
    elif shape == "capsule":
        detail = f"半径 {_g(p.get('radius_mm'), 2)} mm，圆柱段长 {_g(p.get('cylinder_length_mm'), 2)} mm（总长 {_g(p.get('total_length_mm'), 2)} mm）"
    else:
        detail = str(shape)
    return f"- {p.get('link')}（{shape}{note}）：{detail}"


def _urdf_convex_note(rep: dict, c: dict) -> str:
    urdf_name = f"{rep['robot']}.urdf" if rep.get("robot") else "<robot>.urdf"
    dec = c.get("decompose") if isinstance(c.get("decompose"), dict) else None
    extra = f"（合计 {_int(dec.get('pieces_total'))} 块）" if dec is not None else ""
    return f"URDF 碰撞模式：`{urdf_name}` 使用 CoACD 凸分解碰撞块（`meshes/collision/<link>.c<i>.stl`）{extra}。"


def _collision_lines(rep: dict) -> list[str]:
    c = rep.get("collision")
    if c is None:
        return [_missing(rep)]
    if not c.get("enabled"):
        return ["没有输出碰撞体（[robot] collision = false），也没有做穿插检查。"]
    prims = _dicts(c.get("primitives"))
    is_convex = c.get("urdf_collision") == "convex"
    if c.get("pairs") is None:
        out = [_missing(rep, blender=True)]
        if is_convex:
            out += ["", _urdf_convex_note(rep, c)]
        if prims:
            out += ["", "几何体碰撞形状：", *(_prim_line(p) for p in prims)]
        return out
    if is_convex:
        mesh_note = "其中部分使用几何体碰撞形状（见下），其余网格碰撞使用 CoACD 凸分解碰撞块" if prims else "使用 CoACD 凸分解碰撞块"
    else:
        mesh_note = "其中部分使用几何体碰撞形状（见下），其余和显示用同一个网格" if prims else "和显示用同一个网格"
    out = [f"{_int(c.get('links'))} 个 link 带碰撞体，{mesh_note}。CAD 姿态下的穿插检查用了 {_g(c.get('seconds'), 2)} 秒。"]
    if is_convex:
        out += ["", _urdf_convex_note(rep, c)]
    if prims:
        out += ["", "几何体碰撞形状：", *(_prim_line(p) for p in prims)]
    for adjacent, title in ((True, "相邻 link 的穿插（运动规划软件里可以把这些对设成不查碰撞）："), (False, "不相邻 link 的穿插（请核对）：")):
        rows = [f"- {p.get('a')} — {p.get('b')}：{_int(p.get('tri_pairs'))} 对三角形" for p in c["pairs"] if (p.get("adjacent") is True) == adjacent]
        out += ["", title, *(rows or ["没有。"])]
    out += ["", "MuJoCo 里的情况见第 11 节。"]
    return out


def _isaac_lines(rep: dict) -> list[str]:
    isc = rep.get("isaac")
    if not isinstance(isc, dict):
        return []
    usd_file = str(isc.get("usd_file") or "")
    usd_line: list[str] = []
    if usd_file:
        usd_line = [f"- `{usd_file}`（Blender OpenUSD 二进制场景，Z-up / 米制）"]
    elif isc.get("export_usd"):
        usd_name = f"{rep['robot']}.usdc" if rep.get("robot") else "<robot>.usdc"
        usd_line = [f"- `{usd_name}`（OpenUSD 二进制场景：需在 Blender 中构建生成）"]
    if not isc.get("enabled"):
        return ["### OpenUSD 导出", "", *usd_line] if usd_line else []
    py_name = str(isc.get("isaac_lab_py") or "")
    urdf_name = str(isc.get("urdf_filename") or "")
    s2s_name = str(isc.get("sim2sim_json") or "")
    vis = str(isc.get("visual_mesh") or "obj")
    col = str(isc.get("collider_type") or "convex_decomposition")
    diff = bool(isc.get("bfs_differs_from_dfs"))
    order_txt = (
        f"PhysX BFS 与 MuJoCo DFS 顺序不同（BFS != DFS），跨仿真器迁移须用 `{s2s_name}` / `ISAAC_TO_MUJOCO` 重排"
        if diff
        else "PhysX BFS 与 MuJoCo DFS 顺序一致（BFS == DFS）"
    )
    out = [
        "### Isaac Lab 与 Sim2Sim",
        "",
        "输出文件：",
        *([f"- `{py_name}`（Isaac Lab `ArticulationCfg` 与双向关节重排函数）"] if py_name else []),
        *([f"- `{urdf_name}`（视觉网格格式：`{vis}`）"] if urdf_name else []),
        *([f"- `{s2s_name}`（Sim2Sim 关节序映射、mimic 与保留坐标系偏移）"] if s2s_name else []),
        *usd_line,
        f"- 碰撞导入策略（`collider_type`）：`{col}`；`merge_fixed_joints = {'true' if isc.get('merge_fixed_joints', True) else 'false'}`。",
        f"- 关节序对比：{order_txt}。",
    ]
    return out


def _mujoco_lines(rep: dict) -> list[str]:
    isaac_tail = _isaac_lines(rep)
    tail = ["", *isaac_tail] if isaac_tail else []
    mj = rep.get("mujoco")
    if mj is None:
        return [*([_missing(rep)]), *tail]
    if not mj.get("enabled"):
        return ["已关闭（[mujoco] enabled = false）", *tail]
    if rep.get("failed_step") == "decompose":
        errs = [x for x in rep["diagnostics"] if x["code"] in ("E904", "E905")] or [x for x in rep["diagnostics"] if x["level"] == "error"]
        return ["凸分解失败，这次没有输出 MuJoCo 文件（上一次的也删掉了）：",
                *(f"- {x['message']}{'' if x['message'].endswith('。') else '。'}{x['hint']}" if x.get("hint") else f"- {x['message']}" for x in errs),
                *(["- 没有记下具体原因，请看构建时屏幕上的输出。"] if not errs else [])]
    f = mj.get("mjcf")
    if f is None:
        out = [_missing(rep)]
    else:
        pdir = f"meshes/{mjcf.PIECE_DIR}/"
        pieces = [x for x in f["files"] if x.startswith(pdir)]
        out = ["输出的文件（在输出目录里）：", *(f"- {x}" for x in f["files"] if not x.startswith(pdir)),
               *([f"- {pdir}（{len(pieces)} 个碰撞块，每个 link 几块见下面的表）"] if pieces else []), ""]
        if f.get("obj_links"):
            out += [f"这些 link 的网格超过 MuJoCo 读 STL 的上限（{_faces(mjcf.STL_MAX_FACES)}个三角形），写成了 OBJ：" + "、".join(f["obj_links"]), ""]
        fz = _num(f.get("floor_z_m"))
        base_label = BASE_LABELS.get(f.get("base") or "fixed", "固定底座")
        out += [f"底座：{base_label}。原因：{f.get('base_reason') or '没写'}。",
                "地面高度：" + (f"{_g(fz * 1000, 2)} mm" if fz is not None else "无") + f"（来源：{f.get('floor_source') or '没写'}）。", ""]
        acts = f["actuators"]
        if mj.get("actuators_cfg") == "none":
            out += ["执行器：配置里关掉了（[mujoco] actuators = \"none\"），关节只能被外力推动。"]
        elif not acts:
            out += ["执行器：没有执行器（没有能动的关节）。"]
        else:
            out += ["执行器：", "", "| 关节 | 类型 | kp | kv | 来源 |", "|---|---|---|---|---|"]
            out += [f"| {a.get('joint')} | {'速度' if a.get('kind') == 'velocity' else '位置'} | {_k(a.get('kp'))} | {_k(a.get('kv'))} | "
                    f"{ACT_SOURCE.get(a.get('source'), a.get('source') or '无')} |" for a in acts]
            arms = []
            for a in acts:
                for n, v in (a["armature"].items() if isinstance(a.get("armature"), dict) else ()):
                    rotor = _num(a.get("motor_armature")) if n == a.get("joint") else None
                    arms.append(f"{n} {_k(v)}" + ("" if rotor is None or _num(v) is None else
                                                  f"（再加转子惯量 {_k(rotor)}，MJCF 里写 {_num(v) + rotor:.6g}）"))
            if arms:
                out += ["", "这些关节带着 mimic 从动关节。为了仿真不发散，补了和从动部分一样大的附加转子惯量（MJCF 的 armature）：" + "、".join(arms)]
        mins = f["min_mass_links"]
        out += ["", "补了最小质量的 link（质量为 0 的关节 body，补 0.001 kg）：" + ("、".join(mins) if mins else "没有需要补最小质量的 link。")]
    conns = _dicts(mj.get("connects"))
    if conns:
        out += ["", "闭环连接（[[mujoco.connect]]，锚点在 body1 坐标系下，单位 mm）：",
                *(f"- {c.get('body1')} — {c.get('body2')}：锚点 {_vec(c.get('anchor_mm'))} mm" for c in conns)]
    prims = _dicts(mj.get("primitives"))
    if prims:
        out += ["", "几何体碰撞形状（group 3）：", *(_prim_line(p) for p in prims)]
    wheels = _dicts(mj.get("wheels"))
    if wheels:
        out += ["", "被动滚子轮碰撞体（[[mujoco.wheel]]，group 3）："]
        for w in wheels:
            kind = w.get("kind") or "omni"
            klabel = f"{kind}（{WHEEL_KIND_CN[kind]}）" if kind in WHEEL_KIND_CN else str(kind)
            rad_txt = f"{_g(w.get('radius_mm'), 2)} mm" if _num(w.get("radius_mm")) is not None else "自动拟合"
            rrad_txt = f"，滚子半径 {_g(w.get('roller_radius_mm'), 2)} mm" if _num(w.get("roller_radius_mm")) is not None else ""
            out.append(
                f"- {w.get('link')}（{klabel}）：{_int(w.get('rollers'))} 个胶囊滚子，轮外径半径 {rad_txt}{rrad_txt}，"
                f"滚子偏角 {_g(_num(w.get('roller_angle_deg')) or 0.0, 2)}°"
            )
    poses = _dicts(mj.get("poses"))
    if poses:
        out += ["", "预设姿态（<keyframe>）："]
        for p in poses:
            tag = "（默认姿态，keyframe 0）" if p.get("default") else f"（keyframe {_int(p.get('keyframe'))}）"
            jtxt = "、".join(f"{jn}={_g(jv, 2)}" for jn, jv in (p.get("joints") or {}).items()) if isinstance(p.get("joints"), dict) else ""
            out.append(f"- {p.get('name')}{tag}" + (f"：{jtxt}" if jtxt else ""))
        if any(p.get("default") for p in poses):
            out.append("说明：qpos0 保持 URDF 零位；启动载入默认姿态可在代码中调用 `mujoco.mj_resetDataKeyframe(model, data, 0)`，或在 `mujoco.viewer` 右侧 Keyframe 面板加载 Key 0。")
    h = mj.get("decompose")
    if not mj.get("collision"):
        out += ["", "碰撞关掉了，没有做凸分解。"]
    elif (prims or wheels) and not mj.get("mesh_collision", True) and h is None:
        out += ["", "全部碰撞 link 使用几何体或被动滚子轮碰撞形状，无需 CoACD 凸分解。" if wheels else "全部碰撞 link 使用几何体碰撞形状，无需 CoACD 凸分解。"]
    elif h is None:
        out += ["", "凸分解：", _missing(rep, blender=True)]
    else:
        out += [""]
        thr, fat = h.get("threshold"), h.get("fat_threshold")
        ver = f"CoACD {h['coacd_version']}" if h.get("coacd_version") else "CoACD"
        py = f"（Python：{h['python']}）" if h.get("python") else ""
        out += [f"凸分解：{ver}{py}，coacd_threshold = {_g(thr)}。", "",
                f"胖度 = 碰撞块体积 / 网格体积，超过 {_g(fat)} 的标「⚠」。", "",
                "| link | 块数 | 胖度 | | 丢掉的薄片 | 来源 |", "|---|---|---|---|---|---|"]
        out += [f"| {r['link']} | {r['pieces']} | {_f(r['ratio'], 2) if r['ratio'] is not None else '量不出'} | "
                f"{'⚠' if r['ratio'] is not None and fat is not None and r['ratio'] > fat else ''} | {r['dropped']} | {'缓存' if r['cached'] else '重新算'} |"
                for r in h["links"]] or ["| （没有 link） | | | | | |"]
        out += ["", f"合计 {h['pieces_total']} 块，凸分解用了 {_g(h.get('seconds'), 1)} 秒。"]
        tot_hulls = _int(h["total_hulls"]) if h.get("total_hulls") is not None else _int(h.get("pieces_total"))
        if h.get("mjx"):
            out.append(f"MJX 模式：已开启（单 link 凸块上限 {_int(h.get('max_hulls_per_link')) or 8}，整机共 {tot_hulls} 块）。")
        elif h.get("max_hulls_per_link") is not None:
            out.append(f"碰撞凸块上限：单 link 最多 {_int(h['max_hulls_per_link'])} 块（整机共 {tot_hulls} 块）。")
        dec_links = _dicts(h.get("links"))
        if any(r.get("ratio") is None for r in dec_links):
            out.append("注：胖度显示「量不出」表示该 link 网格含开口薄面或非封闭壳体，算不出闭合网格体积，不影响碰撞块生成。")
        max_pieces = max((_int(r.get("pieces")) for r in dec_links), default=0)
        if _int(h.get("pieces_total")) >= 250 or max_pieces >= 64:
            out.append(
                f"提示：碰撞块较多（单 link 最多 {max_pieces} 块）；若仿真偏慢，可在该 [[link]] 或 [mujoco] "
                "调大 coacd_threshold（如 0.08～0.15），或给无需碰撞的 [[sensor]] 写 collision = false。"
            )
    out += ["", "加载检查："]
    c = mj.get("check")
    if c is None:
        return [*out, _missing(rep), *tail]
    where = (f"MuJoCo {c['mujoco_version']}，" if c.get("mujoco_version") else "") + (f"用的 Python：{_tilde(' '.join(c['python']))}" if c.get("python") else "")
    where = f"（{where}）" if where else ""
    st, msgs = c.get("status"), c.get("messages") or []
    if st == "ok":
        diff = c.get("box_diff_max_mm")
        diff = f"（最大差 {_g(diff, 4)} mm）" if diff is not None else ""
        secs = _g(c.get("sim_seconds"), 2) if c.get("sim_seconds") is not None else "2"
        if c.get("has_default_pose") and c.get("has_load"):
            both = "（从 CAD 姿态、加载状态及默认姿态 keyframe 0 各跑一次）"
        elif c.get("has_load"):
            both = "（从 CAD 姿态和从加载状态各跑一次）"
        else:
            both = ""
        out += [f"通过{where}。网格位置和 URDF 一致{diff}，{secs} 秒仿真稳定{both}。"]
    elif st == "skipped":
        out += [f"跳过：{mjcheck.I901_MESSAGE}。", mjcheck.install_hint(c.get("tried"), prefer=c.get("prefer")) + "。"]
    elif st == "unstable":
        out += [f"仿真不稳定{where}：", *(f"- {x}" for x in msgs)]
    elif st == "compile_error":
        out += [f"MuJoCo 编译失败{where}：", *(f"- {x}" for x in msgs[:3])]
    elif st == "crashed":
        out += [f"检查没有跑完{where}：", *(f"- {x}" for x in msgs[:5])]
    else:
        out += [f"状态未知（{st}）。"]
    return [*out, *tail]


def _remind_lines(rep: dict) -> list[str]:
    out = []
    if rep["mesh"] is not None and rep["mesh"]["relative_only"]:
        out.append(f"- {RELATIVE_NOTE}。")
    w702 = [x for x in rep["diagnostics"] if x["code"] == "W702"]
    collapse_w702 = len(w702) >= 2
    w702_emitted = False
    for x in rep["diagnostics"]:
        if x["code"] not in ("W702", "W701", "I702"):
            continue
        if collapse_w702 and x["code"] == "W702":
            if not w702_emitted:
                w702_emitted = True
                desc = _w702_names_desc(w702)
                out.append(f"- {desc}的限位最大力或最大速度没写，URDF 里用了占位值（共 {len(w702)} 条，W702）")
            continue
        out.append(f"- {x['message']}（{x['code']}）")
    return out or ["没有。"]


def _markdown(rep: dict) -> str:
    head = [f"# 检查报告：{rep['robot'] or '（未知）'}", "",
            f"生成于 {rep['generated']}，furdf {rep['tool_version']}。结论：{'通过' if rep['ok'] else '没通过'}。", ""]
    if rep.get("web_preview"):
        head += [f"网页 3D 预览：`{rep['web_preview']}`（浏览器直接打开，离线可用）。", ""]
    secs = [("1. 问题汇总", _diag_lines), ("2. FK 自查", _fk_lines), ("3. 零件分配", _claim_lines), ("4. 关节", _joint_lines),
            ("5. 传感器", _sensor_lines), ("6. 网格", _mesh_lines), ("7. 地面", _ground_lines), ("8. 镜像与闭环", _mirror_lines),
            ("9. 质量", _mass_lines), ("10. 碰撞", _collision_lines), ("11. MuJoCo", _mujoco_lines), ("12. 提醒", _remind_lines)]
    lines = head
    for title, fn in secs:
        lines += [f"## {title}", "", *fn(rep), ""]
    return "\n".join(lines)


render_report_md = _markdown


def summary_text(report: dict, output_dir: Path | None = None) -> str:
    """弹窗和状态文件里的摘要。report.json 里的路径家目录写成了 ~，给了 output_dir 就用它拼报告路径，弹窗里是完整的。"""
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
    out_dir = Path(output_dir or report["output_dir"])
    tail = ([f"网页预览：{out_dir / report['web_preview']}"] if report.get("web_preview") else []) + [f"报告：{out_dir / 'report.md'}"]
    return "\n".join([*lines[: 12 - len(tail)], *tail])[:600]

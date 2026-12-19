"""URDF 必填项检查：纯 Python，只用 xml.etree，不引用 furdf。返回违反的规则（中文），空列表 = 合格。"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

TYPES = ("revolute", "continuous", "prismatic", "fixed")
LIMIT_KEYS = ("lower", "upper", "effort", "velocity")


def _num(s):
    try:
        v = float(s)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def lint_urdf_text(text: str) -> list[str]:
    try:
        root = ET.fromstring(text.encode("utf-8") if text.lstrip().startswith("<?xml") else text)
    except ET.ParseError as e:
        return [f"不是合法的 XML：{e}"]
    errs: list[str] = []
    if root.tag != "robot":
        return [f"根标签应是 robot，实际是 {root.tag}"]
    if not root.get("name"):
        errs.append("robot 缺 name")
    links = [l.get("name") or "" for l in root.findall("link")]
    for n in sorted({n for n in links if links.count(n) > 1}):
        errs.append(f"link 名重复：{n}")
    if "" in links:
        errs.append("有 link 缺 name")
    joints = root.findall("joint")
    jnames = [j.get("name") or "" for j in joints]
    for n in sorted({n for n in jnames if jnames.count(n) > 1}):
        errs.append(f"关节名重复：{n}")
    parent_of: dict[str, int] = {}
    for j in joints:
        jn = j.get("name") or "?"
        typ = j.get("type")
        if typ not in TYPES:
            errs.append(f"关节 {jn} 的类型 {typ!r} 不是 {'、'.join(TYPES)} 之一")
        ends = {}
        for tag in ("parent", "child"):
            e = j.find(tag)
            ends[tag] = e.get("link") if e is not None else None
            if not ends[tag] or ends[tag] not in links:
                errs.append(f"关节 {jn} 的 {tag} 指向不存在的 link：{ends[tag]!r}")
        if ends["child"]:
            parent_of[ends["child"]] = parent_of.get(ends["child"], 0) + 1
        if typ in ("revolute", "prismatic"):
            lim = j.find("limit")
            if lim is None:
                errs.append(f"关节 {jn}（{typ}）缺 limit")
            else:
                for k in LIMIT_KEYS:
                    if lim.get(k) is None:
                        errs.append(f"关节 {jn} 的 limit 缺 {k}")
                    elif _num(lim.get(k)) is None:
                        errs.append(f"关节 {jn} 的 limit {k} 不是数字：{lim.get(k)!r}")
        ax = j.find("axis")
        if ax is not None:
            parts = (ax.get("xyz") or "").split()
            vals = [_num(p) for p in parts]
            if len(vals) != 3 or any(v is None for v in vals):
                errs.append(f"关节 {jn} 的 axis 不是三个数")
            elif all(v == 0 for v in vals):
                errs.append(f"关节 {jn} 的 axis 全为零")
        m = j.find("mimic")
        if m is not None and m.get("joint") not in jnames:
            errs.append(f"关节 {jn} 的 mimic 指向不存在的关节：{m.get('joint')!r}")
    for n, c in sorted(parent_of.items()):
        if c > 1:
            errs.append(f"link {n} 有 {c} 个父关节")
    roots = [n for n in links if n not in parent_of]
    if len(roots) != 1:
        errs.append(f"根 link 应恰好一个，实际 {len(roots)} 个：{'、'.join(roots)}")
    for l in root.findall("link"):
        ln = l.get("name") or "?"
        ins = l.findall("inertial")
        if len(ins) > 1:
            errs.append(f"link {ln} 有 {len(ins)} 个 inertial，最多一个")
        for node in ins:
            mass = node.find("mass")
            mv = _num(mass.get("value")) if mass is not None else None
            if mass is None:
                errs.append(f"link {ln} 的 inertial 缺 mass")
            elif mv is None or mv <= 0:
                errs.append(f"link {ln} 的 mass 必须是有限的正数：{mass.get('value')!r}")
            tensor = node.find("inertia")
            if tensor is None:
                errs.append(f"link {ln} 的 inertial 缺 inertia")
                continue
            vals = {k: _num(tensor.get(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
            for k, v in vals.items():
                if v is None:
                    errs.append(f"link {ln} 的 inertia 缺 {k} 或它不是有限数：{tensor.get(k)!r}")
            for k in ("ixx", "iyy", "izz"):
                if vals[k] is not None and vals[k] <= 0:
                    errs.append(f"link {ln} 的 inertia {k} 必须大于 0：{tensor.get(k)!r}")
    for l in root.findall("link"):
        for node in l.findall("collision"):
            if node.find("geometry") is None:
                errs.append(f"link {l.get('name') or '?'} 的 collision 缺 geometry")
    for mesh in root.iter("mesh"):
        if not (mesh.get("filename") or "").strip():
            errs.append("mesh 的 filename 为空")
    return errs


def lint_urdf_file(path: Path) -> list[str]:
    return lint_urdf_text(Path(path).read_text(encoding="utf-8"))

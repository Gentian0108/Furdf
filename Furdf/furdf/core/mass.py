"""惯量数学（平行轴、旋转、主惯量、合理性检查）和质量规则（按「配置规则 → 传感器库 → Fusion 材料」给每个实体定质量）。

质量 kg，长度 mm，惯量 kg·mm²；6 个数按 xx yy zz xy yz xz，积项是张量元素 −∫xy dm（已带负号）。
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

from .claim import Finder
from .config import Config
from .diag import Diagnostics
from .model import Inertial, LinkModel, Sym6
from .names import PartPattern
from .sensor_lib import SensorEntry
from .structure import Body, Structure, Target
from .vec import Mat4, Vec, mat4_apply


def _matrix(i: Sym6) -> list[list[float]]:
    xx, yy, zz, xy, yz, xz = i
    return [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]


def _sym6(m: list[list[float]]) -> Sym6:
    return (m[0][0], m[1][1], m[2][2], m[0][1], m[1][2], m[0][2])


def _point_term(m: float, d: Vec) -> Sym6:
    x, y, z = d
    return (m * (y * y + z * z), m * (x * x + z * z), m * (x * x + y * y), -m * x * y, -m * y * z, -m * x * z)


def parallel(i_com: Sym6, m: float, d: Vec) -> Sym6:
    """绕质心的惯量 → 绕相对质心偏移 d 的点的惯量。"""
    return add(i_com, _point_term(m, d))


def shift_to_com(i_origin: Sym6, m: float, c: Vec) -> Sym6:
    """绕原点的惯量 → 绕质心 c 的惯量。"""
    return add(i_origin, scale(_point_term(m, c), -1.0))


def rotate(i: Sym6, m: Mat4) -> Sym6:
    """R I Rᵀ，只用 m 的 3×3 部分（镜像也适用）。"""
    r = [[m[0], m[1], m[2]], [m[4], m[5], m[6]], [m[8], m[9], m[10]]]
    a = _matrix(i)
    ra = [[sum(r[p][k] * a[k][q] for k in range(3)) for q in range(3)] for p in range(3)]
    out = [[sum(ra[p][k] * r[q][k] for k in range(3)) for q in range(3)] for p in range(3)]
    return _sym6(out)


def box_inertia(m: float, size: Vec) -> Sym6:
    x, y, z = size
    return (m * (y * y + z * z) / 12.0, m * (x * x + z * z) / 12.0, m * (x * x + y * y) / 12.0, 0.0, 0.0, 0.0)


def principal_moments(i: Sym6) -> tuple[float, float, float]:
    """对称 3×3 的雅可比旋转法，升序。"""
    a = _matrix(i)
    trace = a[0][0] + a[1][1] + a[2][2]
    for _ in range(50):
        off = a[0][1] ** 2 + a[0][2] ** 2 + a[1][2] ** 2
        if off < 1e-30 * trace * trace:
            break
        for p, q in ((0, 1), (0, 2), (1, 2)):
            if a[p][q] == 0.0:
                continue
            theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q])
            t = math.copysign(1.0, theta) / (abs(theta) + math.sqrt(theta * theta + 1.0))
            c = 1.0 / math.sqrt(t * t + 1.0)
            s = t * c
            for k in range(3):
                akp, akq = a[k][p], a[k][q]
                a[k][p], a[k][q] = c * akp - s * akq, s * akp + c * akq
            for k in range(3):
                apk, aqk = a[p][k], a[q][k]
                a[p][k], a[q][k] = c * apk - s * aqk, s * apk + c * aqk
    e = sorted((a[0][0], a[1][1], a[2][2]))
    return (e[0], e[1], e[2])


def is_physical(i: Sym6) -> bool:
    lo, mid, hi = principal_moments(i)
    trace = lo + mid + hi
    return lo > 0.0 and lo + mid >= hi - 1e-9 * trace


def scale(i: Sym6, s: float) -> Sym6:
    return (i[0] * s, i[1] * s, i[2] * s, i[3] * s, i[4] * s, i[5] * s)


def add(a: Sym6, b: Sym6) -> Sym6:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2], a[3] + b[3], a[4] + b[4], a[5] + b[5])


# ---------------------------------------------------------------- 质量规则

ZERO_EPS_KG = 1e-9
Leaf = tuple[int, int]


@dataclass(frozen=True)
class MassRule:
    where: str
    patterns: tuple[PartPattern, ...]
    mass_kg: float | None
    density_g_cm3: float | None
    source: str | None
    sensor: bool = False  # 传感器库来的；where 写 "sensor[名].mass"


@dataclass
class BodyMass:
    inst: int
    body: int
    link: str
    mass_kg: float
    com: Vec  # 设计坐标
    inertia: Sym6  # 设计坐标，绕这个实体自己的质心
    layer: str  # "rule" | "sensor" | "material"
    rule: str | None  # 规则的 where；material 层为 None
    estimated: bool  # 形状按包围盒估的
    target: tuple[int, int | None] | None = None  # 规则命中的那个零件（实例，实体或 None）；material 层为 None
    zero_reason: str | None = None  # "surface" | "zero_density" | "no_phys"；有质量时 None


def rules_from_config(config: Config, library: dict[str, SensorEntry]) -> list[MassRule]:
    rules = [MassRule(m.where, m.patterns, m.mass_kg, m.density_g_cm3, m.source) for m in config.masses]
    for sc in config.sensors:
        entry = library.get(sc.type) if sc.type else None
        if sc.type and sc.part is not None and entry is not None and entry.mass_g is not None:
            rules.append(MassRule(f"sensor[{sc.name}].mass", (sc.part,), entry.mass_g / 1000.0, None, entry.mass_source, sensor=True))
    return rules


def _local_box(body: Body) -> tuple[Vec, Vec]:
    size = tuple(body.bbox_max[k] - body.bbox_min[k] for k in range(3))
    return tuple((body.bbox_min[k] + body.bbox_max[k]) / 2 for k in range(3)), size


def _fusion_mass(body: Body) -> float:
    return body.phys.props.mass_kg if body.phys is not None else 0.0


def _shape(body: Body, m: float, transform: Mat4) -> tuple[Vec, Sym6, bool]:
    """分到质量 m 的实体：设计坐标的质心、绕质心的惯量、是否按包围盒估的。"""
    mf = _fusion_mass(body)
    if mf > 0:
        com = body.phys.props.com
        inertia = scale(shift_to_com(body.phys.props.inertia, mf, com), m / mf)
        estimated = False
    else:
        com, size = _local_box(body)
        inertia = box_inertia(m, size)
        estimated = True
    return mat4_apply(transform, com), rotate(inertia, transform), estimated


def _zero(inst: int, body: int, link: str, reason: str, layer: str, rule: str | None, target: tuple[int, int | None] | None) -> BodyMass:
    return BodyMass(inst, body, link, 0.0, (0.0, 0.0, 0.0), (0.0,) * 6, layer, rule, False, target, reason)


def body_masses(structure: Structure, owner: dict[tuple[int, int], str], rules: Sequence[MassRule], finder: Finder, diags: Diagnostics) -> list[BodyMass]:
    s = structure
    counted = set(owner)

    def body_of(leaf: Leaf) -> Body:
        return s.component_of(leaf[0]).bodies[leaf[1]]

    def covered(t: Target) -> list[Leaf]:
        leaves = [(t.instance, t.body)] if t.body is not None else [(x.instance, x.body) for x in s.leaves(t.instance)]
        return [x for x in leaves if x in counted]

    def text(t: Target) -> str:
        base = "+".join(s.instances[t.instance].path)
        return base if t.body is None else f"{base}:{s.component_of(t.instance).bodies[t.body].name}"

    # 1. 每条规则的命中
    found: list[tuple[MassRule, Target]] = []
    for r in rules:
        targets: dict[Target, None] = {}
        for n, p in enumerate(r.patterns):      # 逐个写法查：一条规则里写对几个、写错一个，也要说出写错的是哪个
            got = finder.matches(p)
            if not any(covered(t) for t in got):
                diags.warn("W201", r.where if r.sensor else f"{r.where}.parts[{n}]", f"规则「{p.raw}」一个参与计算的零件都没命中",
                           "检查名字拼写；被排除或隐藏的零件不算", finder._suggest([p]))
            targets.update(dict.fromkeys(got))
        found.extend((r, t) for t in finder.prune(list(targets)) if covered(t))

    # 2. 同一个零件被两条规则命中
    kept: dict[Target, tuple[MassRule, Target]] = {}
    for r, t in found:
        old = kept.get(t)
        if old is None:
            kept[t] = (r, t)
        elif old[0].sensor and not r.sensor:
            kept[t] = (r, t)
        elif r.sensor and not old[0].sensor:
            continue
        else:
            diags.error("E206", r.where, f"{text(t)} 同时被 {old[0].where} 和 {r.where} 命中，分不出该听谁的", "删掉一条，或把其中一条写得更具体")
    hits_all = list(kept.values())

    # 3. 从深到浅分配
    def key(h: tuple[MassRule, Target]) -> float:
        return s.depth(h[1].instance) + (0.5 if h[1].body is not None else 0.0)

    hits_all.sort(key=lambda h: -key(h))
    assigned: dict[Leaf, BodyMass] = {}
    done: set[Leaf] = set()
    i801: set[str] = set()

    def put(leaf: Leaf, r: MassRule, t: Target, m: float, link_zero: str | None = None) -> None:
        done.add(leaf)
        tgt = (t.instance, t.body)
        layer = "sensor" if r.sensor else "rule"
        link = owner[leaf]
        if link_zero is not None:
            assigned[leaf] = _zero(leaf[0], leaf[1], link, link_zero, layer, r.where, tgt)
            return
        com, inertia, est = _shape(body_of(leaf), m, s.instances[leaf[0]].transform)
        assigned[leaf] = BodyMass(leaf[0], leaf[1], link, m, com, inertia, layer, r.where, est, tgt)

    for r, t in hits_all:
        leaves = covered(t)
        free = [x for x in leaves if x not in done]
        if r.density_g_cm3 is None:
            inner = sum(assigned[x].mass_kg for x in leaves if x in assigned)
            rem = r.mass_kg - inner
            if rem < -ZERO_EPS_KG:
                diags.error("E803", r.where, f"{text(t)} 写的总重 {r.mass_kg * 1000:.1f} g，里面已经算出 {inner * 1000:.1f} g", "调大外层的质量，或去掉里面的规则")
                continue
            if not free:
                if rem > ZERO_EPS_KG:
                    diags.error("E803", r.where, f"{text(t)} 还剩 {rem * 1000:.1f} g，但里面没有别的实体可分", "把外层的质量改成里面各规则之和，或让里面多留一个实体")
                continue
            rem = rem if rem > ZERO_EPS_KG else 0.0   # 浮点残渣按 0 算
            weights = [_fusion_mass(body_of(x)) for x in free]
            if sum(weights) <= 0:
                i801.add(r.where)
                weights = []
                for x in free:
                    _c, size = _local_box(body_of(x))
                    weights.append(size[0] * size[1] * size[2])
                if sum(weights) <= 0:
                    weights = [1.0] * len(free)
            total = sum(weights)
            for x, w in zip(free, weights):
                if w <= 0 or rem <= 0.0:
                    done.add(x)  # 分到 0：不进结果，也不再留给外层或材料层
                    continue
                put(x, r, t, rem * w / total)
        else:
            for x in free:
                b = body_of(x)
                if b.phys is None:
                    put(x, r, t, 0.0, "no_phys")
                elif b.phys.volume_mm3 <= 0:
                    put(x, r, t, 0.0, "surface")
                else:
                    if b.phys.props.mass_kg <= 0:
                        i801.add(r.where)
                    put(x, r, t, b.phys.volume_mm3 * r.density_g_cm3 * 1e-6)
    for where in sorted(i801):
        diags.info("I801", where, "规则落在没有 Fusion 质量的实体上，形状按包围盒估算", "给这些实体设上材料，或接受包围盒的估算")

    # 4. 材料兜底
    out = list(assigned.values())
    for leaf in sorted(counted - done):
        b = body_of(leaf)
        link = owner[leaf]
        mf = _fusion_mass(b)
        if b.phys is None:
            out.append(_zero(leaf[0], leaf[1], link, "no_phys", "material", None, None))
        elif mf <= 0:
            out.append(_zero(leaf[0], leaf[1], link, "surface" if not b.phys.solid else "zero_density", "material", None, None))
        else:
            com, inertia, est = _shape(b, mf, s.instances[leaf[0]].transform)
            out.append(BodyMass(leaf[0], leaf[1], link, mf, com, inertia, "material", None, est))

    # 5. 质量为 0 的汇总
    zeros = [x for x in out if x.zero_reason is not None]
    if zeros:
        names = ["+".join(s.instances[x.inst].path) + ":" + body_of((x.inst, x.body)).name for x in zeros[:5]]
        diags.warn("W802", "", f"{len(zeros)} 个实体质量为 0，没算进质量", "给它们写 [[mass]]（mass_g）", names)
    out.sort(key=lambda x: (x.inst, x.body))
    return out


def balance(bodies: list[BodyMass], total_mass_kg: float | None, where: str, diags: Diagnostics) -> float | None:
    if total_mass_kg is None:
        return None
    fixed = sum(b.mass_kg for b in bodies if b.layer in ("rule", "sensor"))
    mat = sum(b.mass_kg for b in bodies if b.layer == "material")
    if mat <= 0:
        diags.error("E801", where, "没有能按比例缩放的零件", "去掉整机总重，或把部分零件的质量交给材料")
        return None
    k = (total_mass_kg - fixed) / mat
    if k <= 0:
        diags.error("E801", where, f"规则给的质量 {fixed:g} kg 已经不小于总重 {total_mass_kg:g} kg", "调大总重，或调小规则里的质量")
        return None
    for b in bodies:
        if b.layer == "material":
            b.mass_kg *= k
            b.inertia = scale(b.inertia, k)
    diags.info("I802", where, f"材料兜底部分乘了 {k:.4g}")
    return k


# ---------------------------------------------------------------- 合成到 link、自查

SELF_CHECK_TOL = {"mass_rel": 1e-4, "com_mm": 0.05, "inertia_rel": 1e-3}   # 见实测第 13 项
FUSION_TOTAL_COUNTS_HIDDEN = True                                           # 见实测第 13 项：Fusion 整机总量把隐藏的也算进去


def link_inertials(bodies: Sequence[BodyMass], links: Sequence[LinkModel], diags: Diagnostics,
                   owner: dict[tuple[int, int], str] | None = None) -> dict[str, Inertial]:
    """按 link 合成，结果表达在 link 的 CAD 坐标系里（质心 mm，惯量绕质心）。
    owner 给出时，有零件但一个实体都没分到质量的 link（比如外层总重被里面的规则用完）也记 W801。"""
    groups: dict[str, list[BodyMass]] = {}
    for b in bodies:
        groups.setdefault(b.link, []).append(b)
    has_parts = set(owner.values()) if owner else set()
    out: dict[str, Inertial] = {}
    for lk in links:
        group = groups.get(lk.name)
        if not group:
            if lk.name in has_parts:
                diags.warn("W801", f"link[{lk.name}]", "这个 link 有零件，但可用的质量合计为 0，没写 inertial", "给里面的零件写 [[mass]]，或换成有密度的材料")
            continue
        use = [b for b in group if b.zero_reason is None]
        total = sum(b.mass_kg for b in use)
        if total <= 0:
            diags.warn("W801", f"link[{lk.name}]", "这个 link 有零件，但可用的质量合计为 0，没写 inertial", "给里面的零件写 [[mass]]，或换成有密度的材料")
            continue
        com = tuple(sum(b.mass_kg * b.com[k] for b in use) / total for k in range(3))
        inertia: Sym6 = (0.0,) * 6
        for b in use:
            inertia = add(inertia, parallel(b.inertia, b.mass_kg, tuple(b.com[k] - com[k] for k in range(3))))
        inv = lk.cad_frame.inverse()
        com_l = inv.point(com)
        inertia_l = rotate(inertia, inv.to_mat4())
        if not is_physical(inertia_l):
            lo, mid, hi = principal_moments(inertia_l)
            diags.warn("W805", f"link[{lk.name}]", f"惯量不合理：三个主惯量是 {lo:.6g}、{mid:.6g}、{hi:.6g} kg·mm²（要求都为正，且任意两个之和不小于第三个）",
                       "检查这个 link 里的零件质量和形状")
        out[lk.name] = Inertial(total, com_l, inertia_l)
    return out


def self_check(structure: Structure, diags: Diagnostics) -> dict | None:
    """逐个实体用 Fusion 原值合成，和 Fusion 整机总量比；不通过记 W804。"""
    s = structure
    phys = s.document.physics
    if phys is None:
        return None
    total = 0.0
    wsum = [0.0, 0.0, 0.0]
    inertia: Sym6 = (0.0,) * 6
    for inst in s.instances:
        if not FUSION_TOTAL_COUNTS_HIDDEN and not inst.effective_visible:
            continue
        for body in s.component_of(inst.id).bodies:
            if body.phys is None or body.phys.props.mass_kg <= 0:
                continue
            if not FUSION_TOTAL_COUNTS_HIDDEN and not body.visible:
                continue
            p = body.phys.props
            c_d = mat4_apply(inst.transform, p.com)
            i_com = rotate(shift_to_com(p.inertia, p.mass_kg, p.com), inst.transform)
            total += p.mass_kg
            for k in range(3):
                wsum[k] += p.mass_kg * c_d[k]
            inertia = add(inertia, parallel(i_com, p.mass_kg, c_d))
    com = tuple(w / total for w in wsum) if total > 0 else (0.0, 0.0, 0.0)
    # inertia 是绕设计原点合成的，和 Fusion 整机的惯量（也绕设计原点）直接比
    ref = phys.mass_kg
    if ref > 0:
        d_mass = abs(total - ref) / ref
        d_com = math.dist(com, phys.com)
        scale_ref = max(phys.inertia[0], phys.inertia[1], phys.inertia[2])
        d_inertia = max(abs(inertia[k] - phys.inertia[k]) for k in range(6)) / scale_ref if scale_ref > 0 else 0.0
    elif total > 0:
        d_mass, d_com, d_inertia = 1.0, 0.0, 0.0     # Fusion 整机总量是 0，我们却有质量：质量差记 100%，不通过
    else:
        d_mass = d_com = d_inertia = 0.0
    ok = d_mass <= SELF_CHECK_TOL["mass_rel"] and d_com <= SELF_CHECK_TOL["com_mm"] and d_inertia <= SELF_CHECK_TOL["inertia_rel"]
    if not ok and ref <= 0:
        diags.warn("W804", "", f"质量自查没通过：Fusion 整机总质量读到的是 0（或读不到），逐个实体合成的却有 {total:.6g} kg",
                   "检查整机的物理属性有没有读对，或设计里的材料是否都设了密度")
    elif not ok:
        diags.warn("W804", "", f"质量自查没通过：质量相对差 {d_mass:.3g}，质心差 {d_com:.3g} mm，惯量相对差 {d_inertia:.3g}",
                   "逐个实体合成的结果和 Fusion 整机总量对不上；检查有没有隐藏、被压缩或读不到物理属性的零件")
    return {"mass_kg": total, "fusion_mass_kg": ref, "d_mass_rel": d_mass, "d_com_mm": d_com, "d_inertia_rel": d_inertia, "ok": ok}


def compute(config: Config, structure: Structure, owner: dict[tuple[int, int], str], links: Sequence[LinkModel],
            library: dict[str, SensorEntry], finder: Finder, diags: Diagnostics) -> tuple[dict[str, Inertial], dict]:
    s = structure
    rules = rules_from_config(config, library)
    bodies = body_masses(s, owner, rules, finder, diags)
    target = config.robot.total_mass_kg
    k = balance(bodies, target, "robot.total_mass_kg", diags)
    inertials = link_inertials(bodies, links, diags, owner)
    check = self_check(s, diags)

    def body_name(b: BodyMass) -> str:
        return s.component_of(b.inst).bodies[b.body].name

    default = s.document.default_material
    defaults = []
    if default is not None:
        for b in bodies:
            if b.layer != "material" or b.mass_kg <= 0:      # 质量为 0 的（面实体等）归 W802，不在这里数
                continue
            ph = s.component_of(b.inst).bodies[b.body].phys
            if ph is not None and ph.material == default:
                defaults.append({"path": list(s.instances[b.inst].path), "body": body_name(b), "link": b.link, "volume_mm3": ph.volume_mm3})
    defaults.sort(key=lambda x: -x["volume_mm3"])
    if target is None and defaults:
        diags.warn("W803", "robot", f"{len(defaults)} 个有质量的实体（按实例计，同一个组件放几处就数几次）用的是文档默认材料「{default}」，质量可能不对",
                   "称一下整机写 total_mass_kg，或给这些零件写 [[mass]]；报告「质量」一节按体积列出")

    link_rows = []
    for lk in links:
        mine = [b for b in bodies if b.link == lk.name]
        if not mine:
            continue
        inr = inertials.get(lk.name)
        link_rows.append({
            "link": lk.name, "mass_kg": inr.mass_kg if inr else 0.0, "com_mm": list(inr.com) if inr else None,
            "rule_kg": sum(b.mass_kg for b in mine if b.layer == "rule"), "sensor_kg": sum(b.mass_kg for b in mine if b.layer == "sensor"),
            "material_kg": sum(b.mass_kg for b in mine if b.layer == "material"), "estimated": sum(1 for b in mine if b.estimated)})
    rule_rows = []
    for r in rules:
        mine = [b for b in bodies if b.rule == r.where]
        rule_rows.append({"where": r.where, "source": r.source, "hits": len({b.target for b in mine}), "mass_kg": sum(b.mass_kg for b in mine)})
    report = {
        "total_kg": sum(i.mass_kg for i in inertials.values()), "target_kg": target, "balance": k,
        "fusion_total_kg": s.document.physics.mass_kg if s.document.physics is not None else None,
        "links": link_rows, "rules": rule_rows, "default_material": {"name": default, "parts": defaults},
        "zero": [{"path": list(s.instances[b.inst].path), "body": body_name(b), "link": b.link, "reason": b.zero_reason}
                 for b in bodies if b.zero_reason is not None],
        "estimated": [{"path": list(s.instances[b.inst].path), "body": body_name(b), "link": b.link, "rule": b.rule} for b in bodies if b.estimated],
        "self_check": check}
    return inertials, report

"""实测 13：实体物理属性（坐标系、单位、Low 精度够不够、耗时、整机总量自查、隐藏实例）。
对真实设计只读；combine 是纯数学，不依赖 adsk（本文件不 import furdf，数学自己写）。"""
import time

CM2MM = 10.0
KGCM2_TO_KGMM2 = 100.0
ZERO_I6 = (0.0,) * 6


def _tensor(i6):
    xx, yy, zz, xy, yz, xz = i6
    return [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]


def _shift(m, c):
    """m (|c|^2 E - c c^T)：质量 m 的点相对原点偏 c 时的平行轴项（张量形式，积项已带负号）。"""
    d = c[0] * c[0] + c[1] * c[1] + c[2] * c[2]
    return [[m * ((d if i == j else 0.0) - c[i] * c[j]) for j in range(3)] for i in range(3)]


def combine(items):
    """items 每项 =（质量 kg，质心 mm（组件局部），绕局部原点惯量 kg·mm² xx yy zz xy yz xz，实例变换 16 个数按行 mm）。
    返回（总质量，设计坐标里的总质心，绕设计原点的总惯量 6 个数）。"""
    total = 0.0
    msum = [0.0, 0.0, 0.0]
    parts = []                                   # (m, 设计坐标质心, 绕质心的惯量张量)
    for m, c, i_o, t in items:
        sh = _shift(m, c)
        ic = [[_tensor(i_o)[a][b] - sh[a][b] for b in range(3)] for a in range(3)]
        r = [[t[0], t[1], t[2]], [t[4], t[5], t[6]], [t[8], t[9], t[10]]]
        # R I_c R^T
        ri = [[sum(r[a][k] * ic[k][b] for k in range(3)) for b in range(3)] for a in range(3)]
        rot = [[sum(ri[a][k] * r[b][k] for k in range(3)) for b in range(3)] for a in range(3)]
        cd = tuple(sum(r[a][k] * c[k] for k in range(3)) + t[4 * a + 3] for a in range(3))
        parts.append((m, cd, rot))
        total += m
        for a in range(3):
            msum[a] += m * cd[a]
    com = tuple(v / total for v in msum) if total else (0.0, 0.0, 0.0)
    big = [[0.0] * 3 for _ in range(3)]
    for m, cd, rot in parts:
        sh = _shift(m, cd)
        for a in range(3):
            for b in range(3):
                big[a][b] += rot[a][b] + sh[a][b]
    return total, com, (big[0][0], big[1][1], big[2][2], big[0][1], big[1][2], big[0][2])


# ---------- 只在 Fusion 里用的部分 ----------
def _matrix_mm(m):
    rows = [[m.getCell(r, c) for c in range(4)] for r in range(4)]
    for r in range(3):
        rows[r][3] *= CM2MM
    return tuple(v for row in rows for v in row)


def _read(body, accuracy):
    """（质量 kg，体积 mm³，质心 mm，惯量 kg·mm² 6 个数）；惯量 API 返回 kg·cm²。"""
    pp = body.getPhysicalProperties(accuracy)
    com = pp.centerOfMass
    ok, xx, yy, zz, xy, yz, xz = pp.getXYZMomentsOfInertia()
    if not ok:
        raise RuntimeError("getXYZMomentsOfInertia failed")
    return (pp.mass, pp.volume * 1000.0, (com.x * CM2MM, com.y * CM2MM, com.z * CM2MM),
            tuple(v * KGCM2_TO_KGMM2 for v in (xx, yy, zz, xy, yz, xz)))


def _root_total(root, accuracy):
    pp = root.getPhysicalProperties(accuracy)
    com = pp.centerOfMass
    ok, xx, yy, zz, xy, yz, xz = pp.getXYZMomentsOfInertia()
    return (pp.mass, (com.x * CM2MM, com.y * CM2MM, com.z * CM2MM),
            tuple(v * KGCM2_TO_KGMM2 for v in (xx, yy, zz, xy, yz, xz)))


def _rel(a, b):
    return abs(a - b) / abs(b) if b else (0.0 if a == 0 else float("inf"))


def _empty():
    return {"bodies": 0, "seconds_low": 0.0, "high_n": 0, "seconds_high": 0.0, "max_d_mass_rel": 0.0,
            "max_d_com_mm": 0.0, "max_d_inertia_rel": 0.0, "sum_mass_kg": 0.0, "root_mass_kg": 0.0,
            "sum_vs_root_rel": 0.0, "d_com_mm": 0.0, "d_inertia_rel": 0.0, "d_inertia_rel_flipped_products": 0.0,
            "zero_mass_solids": 0, "surface_bodies": 0, "default_material": None, "hidden_counted": False,
            "errors": 0, "real_untouched": True, "touched_real_design": False}


def _hidden_counted(p):
    """临时文档：一个组件两个实例各带一个方块，关掉一个实例的灯泡，根组件质量变不变；不变 = 隐藏实例也算。"""
    import adsk.fusion
    from . import fx
    doc, design = fx.new_temp_doc(p)
    root = design.rootComponent
    occ1 = fx.new_component(root, "H1", (0, 0, 0))
    fx.add_box(occ1.component, (10, 10, 10))
    root.occurrences.addExistingComponent(occ1.component, adsk.core.Matrix3D.create())
    acc = adsk.fusion.CalculationAccuracy.LowCalculationAccuracy
    before = root.getPhysicalProperties(acc).mass
    occ1.isLightBulbOn = False
    after = root.getPhysicalProperties(acc).mass
    return abs(after - before) <= 1e-12 * max(abs(before), 1.0) and before > 0


def p13(p):
    import adsk.core
    import adsk.fusion
    from . import fx
    real = fx.real_design()
    if real is None:
        p.note("p13: no active design document, nothing measured")
        return _empty()
    doc, design = real
    guard = fx.modified_guard(p, doc)
    out = _empty()
    root = design.rootComponent
    low = adsk.fusion.CalculationAccuracy.LowCalculationAccuracy
    very_high = adsk.fusion.CalculationAccuracy.VeryHighCalculationAccuracy
    try:
        out["default_material"] = adsk.core.Application.get().preferences.materialPreferences.defaultMaterial.name
    except BaseException as e:
        p.note("p13: default material unreadable: " + repr(e))

    occs = [o for o in root.allOccurrences]
    comps = {}                                    # comp.id -> comp
    for c in [root] + [o.component for o in occs]:
        comps.setdefault(c.id, c)

    cache = {}                                    # (comp.id, idx) -> Low 读数
    low_list = []                                 # (comp.id, idx, body, reading)
    t0 = time.time()
    for cid, comp in comps.items():
        for idx, body in enumerate(comp.bRepBodies):
            try:
                if not body.isSolid:
                    out["surface_bodies"] += 1
                r = _read(body, low)
            except BaseException as e:
                out["errors"] += 1
                p.note(f"p13: low read failed {comp.name}[{idx}]: {e!r}")
                continue
            cache[(cid, idx)] = r
            low_list.append((cid, idx, body, r))
            if r[1] > 0 and r[0] == 0:
                out["zero_mass_solids"] += 1
    out["bodies"] = len(low_list)
    out["seconds_low"] = round(time.time() - t0, 3)

    high_n = int(p.params.get("high_n", 500))
    cand = [x for x in low_list if x[3][0] > 0][:high_n]
    out["high_n"] = len(cand)
    t0 = time.time()
    for cid, idx, body, lo in cand:
        try:
            hi = _read(body, very_high)
        except BaseException as e:
            out["errors"] += 1
            p.note(f"p13: high read failed {cid}[{idx}]: {e!r}")
            continue
        out["max_d_mass_rel"] = max(out["max_d_mass_rel"], _rel(hi[0], lo[0]))
        out["max_d_com_mm"] = max(out["max_d_com_mm"], max(abs(a - b) for a, b in zip(hi[2], lo[2])))
        scale = max(abs(lo[3][0]), abs(lo[3][1]), abs(lo[3][2]))
        if scale:
            out["max_d_inertia_rel"] = max(out["max_d_inertia_rel"],
                                           max(abs(a - b) for a, b in zip(hi[3], lo[3])) / scale)
    out["seconds_high"] = round(time.time() - t0, 3)

    ident = (1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)
    items, flipped = [], []
    try:
        placements = [(root.id, ident)] + [(o.component.id, _matrix_mm(o.transform2)) for o in occs]
        for cid, tf in placements:
            for idx in range(comps[cid].bRepBodies.count):
                r = cache.get((cid, idx))
                if r is None or r[0] <= 0:
                    continue
                items.append((r[0], r[2], r[3], tf))
                i = r[3]
                flipped.append((r[0], r[2], (i[0], i[1], i[2], -i[3], -i[4], -i[5]), tf))
    except BaseException as e:
        out["errors"] += 1
        p.note("p13: placement failed: " + repr(e))
    try:
        rm, rcom, ri = _root_total(root, low)
        out["root_mass_kg"] = rm
        if items:
            sm, scom, si = combine(items)
            out["sum_mass_kg"] = sm
            out["sum_vs_root_rel"] = _rel(sm, rm)
            out["d_com_mm"] = max(abs(a - b) for a, b in zip(scom, rcom))
            scale = max(abs(ri[0]), abs(ri[1]), abs(ri[2]))
            if scale:
                out["d_inertia_rel"] = max(abs(a - b) for a, b in zip(si, ri)) / scale
                fi = combine(flipped)[2]
                out["d_inertia_rel_flipped_products"] = max(abs(a - b) for a, b in zip(fi, ri)) / scale
    except BaseException as e:
        out["errors"] += 1
        p.note("p13: root compare failed: " + repr(e))

    try:
        out["hidden_counted"] = bool(_hidden_counted(p))
    except BaseException as e:
        out["errors"] += 1
        p.note("p13: hidden_counted failed: " + repr(e))

    untouched = guard()
    out["real_untouched"] = untouched
    out["touched_real_design"] = not untouched
    return out

"""写 URDF：模型 → 文本和文件。长度换成米、角度弧度；单位换算在这里（和读配置）发生。也读回 URDF 并做比较。"""
from __future__ import annotations

import math
import random
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET
from collections.abc import Mapping, Sequence
from dataclasses import dataclass, field
from pathlib import Path, PurePath
from xml.sax.saxutils import quoteattr

import furdf

from .meshfmt import REC, dae_triangles, read_dae_positions, read_obj_materials, read_stl
from .mass import principal_moments
from .model import BuildPlan, Inertial, JointModel, LinkModel, RobotModel, Sym6
from .tree import mimic_gain
from .vec import Frame, Line, Vec, add, cross, dot, length, mul, norm, rpy_from_axes, sub

MM = 0.001


def _fmt(spec: str, v: float) -> str:
    s = spec % v
    return s[1:] if s.startswith("-") and not s.strip("-0.") else s  # 不写负零


def _len(v: float) -> str:
    return _fmt("%.6f", v * MM)


def _ang(v: float) -> str:
    return _fmt("%.8f", v)


def _xyz(v: Vec, f) -> str:
    return " ".join(f(c) for c in v)


def _origin(fr: Frame) -> str:
    xyz, rpy = fr.xyz_rpy()
    return f'<origin xyz="{_xyz(xyz, _len)}" rpy="{_xyz(rpy, _ang)}"/>'


def _is_rot(j: JointModel) -> bool:
    return j.type in ("revolute", "continuous")


def file_uri(p: PurePath) -> str:
    s = p.as_posix()
    return "file://" + s if s.startswith("/") else "file:///" + s


def _asset_uri(model: RobotModel, rel_in_meshes: str, output_dir: Path) -> str:
    mode = model.plan.mesh_uri
    if mode == "relative":
        return f"meshes/{rel_in_meshes}"
    if mode == "file":
        return file_uri(Path(output_dir).resolve() / "meshes" / rel_in_meshes)
    return f"{mode.rstrip('/')}/{rel_in_meshes}"


def mesh_uri(model: RobotModel, link: str, output_dir: Path, *, ext: str = "dae") -> str:
    suffix = ext.lstrip(".") or "dae"
    return _asset_uri(model, f"{link}.{suffix}", output_dir)


def piece_mesh_uri(model: RobotModel, link: str, index: int, output_dir: Path) -> str:
    return _asset_uri(model, f"collision/{link}.c{index}.stl", output_dir)


def _mesh_geometry(model: RobotModel, k: LinkModel, output_dir: Path, *, ext: str = "dae") -> str:
    """<visual> 和 <collision> 共用：origin 加 geometry，两处逐字相同。"""
    design = Frame.identity().express_in(k.cad_frame)
    return (f'{_origin(design)}<geometry><mesh filename={quoteattr(mesh_uri(model, k.name, output_dir, ext=ext))} '
            'scale="1 1 1"/></geometry>')


def _visual(model: RobotModel, k: LinkModel, output_dir: Path, *, ext: str = "dae") -> str:
    mat = ""
    if k.color is not None and not (ext == "obj" and getattr(model.plan, "visual_colors", "cad") == "cad"):
        mat = f'<material name={quoteattr("furdf_" + k.name)}><color rgba="{" ".join("%g" % c for c in k.color)}"/></material>'
    return f'    <visual>{_mesh_geometry(model, k, output_dir, ext=ext)}{mat}</visual>\n'


PRIM_MIN_M = 1e-4
CAPSULE_MIN_HALF_M = 1e-5


@dataclass(frozen=True)
class PrimitiveFit:
    kind: str  # "box" | "cylinder" | "capsule" | "sphere"
    center: Vec  # link 的 cad_frame 下，单位米
    axis: Vec  # link 的 cad_frame 下单位向量（box / sphere 为 (0, 0, 1)）
    size: tuple[float, ...]  # box: (dx, dy, dz) 全长；sphere: (r,)；cylinder: (r, length) 全长；capsule: (r, half_len) 圆柱段半长
    fallback_from: str | None = None


def canonical_axis(u: Vec) -> Vec:
    u = norm(u)
    best = max((2, 0, 1), key=lambda i: abs(u[i]))
    return mul(u, -1.0) if u[best] < 0 else u


def axis_basis_vecs(u: Vec) -> tuple[Vec, Vec, Vec]:
    u = canonical_axis(u)
    ref = (1.0, 0.0, 0.0) if abs(u[0]) < 0.9 else (0.0, 1.0, 0.0)
    e2 = norm(cross(u, ref))
    e1 = cross(e2, u)
    return e1, e2, u


def axis_rpy(u: Vec) -> Vec:
    e1, e2, e3 = axis_basis_vecs(u)
    return rpy_from_axes(e1, e2, e3)


def _origin_m(xyz_m: Vec, rpy: Vec) -> str:
    xyz_s = " ".join(_fmt("%.6f", c) for c in xyz_m)
    return f'<origin xyz="{xyz_s}" rpy="{_xyz(rpy, _ang)}"/>'


def _sym3_eigvecs(xx: float, yy: float, zz: float, xy: float, yz: float, xz: float) -> list[Vec]:
    a = [[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]]
    v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]
    trace = abs(xx) + abs(yy) + abs(zz)
    if trace <= 0.0:
        return []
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
            for r in range(3):
                arp, arq = a[r][p], a[r][q]
                a[r][p], a[r][q] = c * arp - s * arq, s * arp + c * arq
                vrp, vrq = v[r][p], v[r][q]
                v[r][p], v[r][q] = c * vrp - s * vrq, s * vrp + c * vrq
            for r in range(3):
                apr, aqr = a[p][r], a[q][r]
                a[p][r], a[q][r] = c * apr - s * aqr, s * apr + c * aqr
    cols = [(a[c][c], (v[0][c], v[1][c], v[2][c])) for c in range(3)]
    cols.sort(key=lambda item: -item[0])
    return [canonical_axis(vec_col) for _, vec_col in cols if length(vec_col) > 0]


def _circle_2pt(a: tuple[float, float], b: tuple[float, float]) -> tuple[float, float, float]:
    cx, cy = (a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5
    dx, dy = a[0] - cx, a[1] - cy
    return cx, cy, dx * dx + dy * dy


def _circle_3pt(a: tuple[float, float], b: tuple[float, float], c: tuple[float, float]) -> tuple[float, float, float]:
    ax, ay = a
    bx, by = b[0] - ax, b[1] - ay
    cx, cy = c[0] - ax, c[1] - ay
    d = 2.0 * (bx * cy - by * cx)
    if abs(d) < 1e-24:
        return max((_circle_2pt(a, b), _circle_2pt(a, c), _circle_2pt(b, c)), key=lambda item: item[2])
    b2, c2 = bx * bx + by * by, cx * cx + cy * cy
    ux = (cy * b2 - by * c2) / d
    uy = (bx * c2 - cx * b2) / d
    return ax + ux, ay + uy, ux * ux + uy * uy


def _min_enclosing_circle_2d(pts: list[tuple[float, float]]) -> tuple[float, float, float]:
    if not pts:
        return 0.0, 0.0, 0.0
    shuffled = list(pts)
    random.Random(0).shuffle(shuffled)
    cx, cy, r2 = shuffled[0][0], shuffled[0][1], 0.0
    eps = 1e-13
    for i, p in enumerate(shuffled):
        if (p[0] - cx) ** 2 + (p[1] - cy) ** 2 <= r2 * (1.0 + eps) + 1e-24:
            continue
        cx, cy, r2 = p[0], p[1], 0.0
        for j in range(i):
            q = shuffled[j]
            if (q[0] - cx) ** 2 + (q[1] - cy) ** 2 <= r2 * (1.0 + eps) + 1e-24:
                continue
            cx, cy, r2 = _circle_2pt(p, q)
            for k in range(j):
                s = shuffled[k]
                if (s[0] - cx) ** 2 + (s[1] - cy) ** 2 <= r2 * (1.0 + eps) + 1e-24:
                    continue
                cx, cy, r2 = _circle_3pt(p, q, s)
    return cx, cy, max(math.hypot(x - cx, y - cy) for x, y in pts)


def _fit_along_axis(pts: Sequence[Vec], u: Vec) -> tuple[Vec, Vec, float, float]:
    """沿单位轴 u 拟合紧致包络圆柱截面，返回 (center_m, canonical_u, span_m, radius_m)。"""
    e1, e2, e3 = axis_basis_vecs(u)
    t_min = float("inf")
    t_max = float("-inf")
    pts_2d: list[tuple[float, float]] = []
    for p in pts:
        t = dot(p, e3)
        if t < t_min:
            t_min = t
        if t > t_max:
            t_max = t
        pts_2d.append((dot(p, e1), dot(p, e2)))
    c1, c2, r = _min_enclosing_circle_2d(pts_2d)
    t_mid = (t_min + t_max) * 0.5
    center = add(add(mul(e1, c1), mul(e2, c2)), mul(e3, t_mid))
    return center, e3, max(0.0, t_max - t_min), r


def _candidate_axes(pts: Sequence[Vec], k: LinkModel, inertial: Inertial | None) -> list[Vec]:
    cands: list[Vec] = []

    def push(v: Vec | None) -> None:
        if v is None or length(v) <= 0:
            return
        u = canonical_axis(v)
        if not any(abs(dot(u, prev)) > 1.0 - 1e-7 for prev in cands):
            cands.append(u)

    push(k.prim_axis)
    push((1.0, 0.0, 0.0))
    push((0.0, 1.0, 0.0))
    push((0.0, 0.0, 1.0))
    if inertial is not None:
        ixx, iyy, izz, ixy, iyz, ixz = inertial.inertia
        for ev in _sym3_eigvecs(ixx, iyy, izz, ixy, iyz, ixz):
            push(ev)
    n = len(pts)
    if n >= 2:
        mx = sum(p[0] for p in pts) / n
        my = sum(p[1] for p in pts) / n
        mz = sum(p[2] for p in pts) / n
        cxx = cyy = czz = cxy = cyz = cxz = 0.0
        for px, py, pz in pts:
            dx, dy, dz = px - mx, py - my, pz - mz
            cxx += dx * dx
            cyy += dy * dy
            czz += dz * dz
            cxy += dx * dy
            cyz += dy * dz
            cxz += dx * dz
        for ev in _sym3_eigvecs(cxx, cyy, czz, cxy, cyz, cxz):
            push(ev)
    return cands


def _source_points_m(plan: BuildPlan, k: LinkModel, output_dir: Path | None) -> list[Vec]:
    if not plan.meshes.get(k.name, []):
        return []
    if output_dir is not None:
        dae = Path(output_dir) / "meshes" / f"{k.name}.dae"
        obj = Path(output_dir) / "meshes" / f"{k.name}.obj"
        verts: list[Vec] = []
        if dae.is_file():
            verts, _ = dae_triangles(dae)
        elif obj.is_file():
            verts, _, _ = read_obj_materials(obj)
        if dae.is_file() or obj.is_file():
            if not verts:
                return []
            ox, oy, oz = k.cad_frame.origin[0] * MM, k.cad_frame.origin[1] * MM, k.cad_frame.origin[2] * MM
            return [k.cad_frame._local((v[0] - ox, v[1] - oy, v[2] - oz)) for v in verts]
    if k.prim_points:
        return [(p[0] * MM, p[1] * MM, p[2] * MM) for p in k.prim_points]
    return []


def fit_primitive_for_plan(plan: BuildPlan, joints: Sequence[JointModel], k: LinkModel,
                           output_dir: Path | None = None) -> PrimitiveFit | None:
    shape = k.collision_shape
    if not k.collision or shape in ("mesh", "none"):
        return None
    pts = _source_points_m(plan, k, output_dir)
    if not pts:
        return None
    lo = (min(p[0] for p in pts), min(p[1] for p in pts), min(p[2] for p in pts))
    hi = (max(p[0] for p in pts), max(p[1] for p in pts), max(p[2] for p in pts))
    box_center = ((lo[0] + hi[0]) * 0.5, (lo[1] + hi[1]) * 0.5, (lo[2] + hi[2]) * 0.5)
    if shape == "box":
        sizes = (max(hi[0] - lo[0], PRIM_MIN_M), max(hi[1] - lo[1], PRIM_MIN_M), max(hi[2] - lo[2], PRIM_MIN_M))
        return PrimitiveFit("box", box_center, (0.0, 0.0, 1.0), sizes)
    if shape == "sphere":
        r = max(max(length(sub(p, box_center)) for p in pts), PRIM_MIN_M)
        return PrimitiveFit("sphere", box_center, (0.0, 0.0, 1.0), (r,))
    if shape == "cylinder":
        in_joint = next((j for j in joints if j.child == k.name), None)
        if in_joint is not None and _is_rot(in_joint) and in_joint.axis is not None and length(in_joint.axis) > 0:
            center, u, span, raw_r = _fit_along_axis(pts, in_joint.axis)
        elif k.prim_axis is not None and length(k.prim_axis) > 0:
            center, u, span, raw_r = _fit_along_axis(pts, k.prim_axis)
        else:
            cands = _candidate_axes(pts, k, plan.inertials.get(k.name))
            fits = [_fit_along_axis(pts, ax) for ax in cands]
            center, u, span, raw_r = min(fits, key=lambda f: max(f[3], PRIM_MIN_M) ** 2 * max(f[2], PRIM_MIN_M))
        return PrimitiveFit("cylinder", center, u, (max(raw_r, PRIM_MIN_M), max(span, PRIM_MIN_M)))
    if shape == "capsule":
        cands = _candidate_axes(pts, k, plan.inertials.get(k.name))
        fits = [_fit_along_axis(pts, ax) for ax in cands]

        def cap_score(f: tuple[Vec, Vec, float, float]) -> tuple[bool, float, float]:
            _ctr, _ax, sp, rr = f
            r_eff = max(rr, PRIM_MIN_M)
            hl = (sp - 2.0 * r_eff) * 0.5
            if hl > CAPSULE_MIN_HALF_M:
                vol = math.pi * r_eff * r_eff * (2.0 * hl + (4.0 / 3.0) * r_eff)
                return (False, vol, -sp)
            rs = max(r_eff, sp * 0.5, PRIM_MIN_M)
            return (True, (4.0 / 3.0) * math.pi * rs ** 3, -sp)

        center, u, span, raw_r = min(fits, key=cap_score)
        r = max(raw_r, PRIM_MIN_M)
        half_len = (span - 2.0 * r) * 0.5
        if half_len <= CAPSULE_MIN_HALF_M:
            max_dist = max(length(sub(p, center)) for p in pts)
            rs = max(r, span * 0.5, max_dist, PRIM_MIN_M)
            return PrimitiveFit("sphere", center, (0.0, 0.0, 1.0), (rs,), fallback_from="capsule")
        return PrimitiveFit("capsule", center, u, (r, half_len))
    return None


def fit_primitive(model: RobotModel, k: LinkModel, output_dir: Path | None = None) -> PrimitiveFit | None:
    return fit_primitive_for_plan(model.plan, model.joints, k, output_dir)


def primitive_triangles_mm(prim: PrimitiveFit, n_seg: int = 24, n_hemi: int = 6) -> tuple[list[Vec], list[tuple[int, int, int]]]:
    """将拟合好的几何体（米）离散成闭合三角网格（link 的 cad_frame 下，单位 mm），供 overlap 穿插检查使用。"""
    cx, cy, cz = prim.center[0] * 1000.0, prim.center[1] * 1000.0, prim.center[2] * 1000.0
    if prim.kind == "box":
        hx, hy, hz = prim.size[0] * 500.0, prim.size[1] * 500.0, prim.size[2] * 500.0
        verts = [(cx + sx, cy + sy, cz + sz) for sx in (-hx, hx) for sy in (-hy, hy) for sz in (-hz, hz)]
        tris = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
                (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
        return verts, tris
    e1, e2, e3 = axis_basis_vecs(prim.axis)
    c_mm = (cx, cy, cz)

    def to_link(lx: float, ly: float, lz: float) -> Vec:
        return add(c_mm, add(add(mul(e1, lx), mul(e2, ly)), mul(e3, lz)))

    if prim.kind == "cylinder":
        r_mm, h_mm = prim.size[0] * 1000.0, prim.size[1] * 500.0
        verts = [to_link(0.0, 0.0, -h_mm), to_link(0.0, 0.0, h_mm)]
        for i in range(n_seg):
            ang = 2.0 * math.pi * i / n_seg
            rx, ry = r_mm * math.cos(ang), r_mm * math.sin(ang)
            verts.append(to_link(rx, ry, -h_mm))
            verts.append(to_link(rx, ry, h_mm))
        tris = []
        for i in range(n_seg):
            j = (i + 1) % n_seg
            b0, t0 = 2 + 2 * i, 3 + 2 * i
            b1, t1 = 2 + 2 * j, 3 + 2 * j
            tris.extend(((b0, b1, t1), (b0, t1, t0), (0, b1, b0), (1, t0, t1)))
        return verts, tris

    r_mm = prim.size[0] * 1000.0
    h_mm = 0.0 if prim.kind == "sphere" else prim.size[1] * 1000.0
    rings: list[tuple[float, float]] = []
    for k_ring in range(1, n_hemi + 1):
        phi = -0.5 * math.pi + (0.5 * math.pi * k_ring / n_hemi)
        rings.append((r_mm * math.cos(phi), -h_mm + r_mm * math.sin(phi)))
    if h_mm > 0.0:
        rings.append((r_mm, h_mm))
    for k_ring in range(1, n_hemi):
        phi = 0.5 * math.pi * k_ring / n_hemi
        rings.append((r_mm * math.cos(phi), h_mm + r_mm * math.sin(phi)))
    verts = [to_link(0.0, 0.0, -h_mm - r_mm)]
    for rr, zz in rings:
        for i in range(n_seg):
            ang = 2.0 * math.pi * i / n_seg
            verts.append(to_link(rr * math.cos(ang), rr * math.sin(ang), zz))
    top_idx = len(verts)
    verts.append(to_link(0.0, 0.0, h_mm + r_mm))
    tris = []
    for i in range(n_seg):
        j = (i + 1) % n_seg
        tris.append((0, 1 + j, 1 + i))
    for r_idx in range(len(rings) - 1):
        base0 = 1 + r_idx * n_seg
        base1 = 1 + (r_idx + 1) * n_seg
        for i in range(n_seg):
            j = (i + 1) % n_seg
            tris.append((base0 + i, base0 + j, base1 + j))
            tris.append((base0 + i, base1 + j, base1 + i))
    last_base = 1 + (len(rings) - 1) * n_seg
    for i in range(n_seg):
        j = (i + 1) % n_seg
        tris.append((top_idx, last_base + i, last_base + j))
    return verts, tris


def _collision(model: RobotModel, k: LinkModel, output_dir: Path, pieces: Mapping[str, int] | None = None,
               *, ext: str = "dae") -> str:
    if k.collision_shape == "mesh":
        n_pieces = pieces.get(k.name, 0) if pieces else 0
        if getattr(model.plan, "urdf_collision", "visual") == "convex" and n_pieces > 0:
            orig = _origin(Frame.identity().express_in(k.cad_frame))
            return "".join(
                f'    <collision name={quoteattr(f"{k.name}_collision_{i}")}>{orig}<geometry>'
                f'<mesh filename={quoteattr(piece_mesh_uri(model, k.name, i, output_dir))} scale="1 1 1"/></geometry></collision>\n'
                for i in range(n_pieces)
            )
        return f'    <collision>{_mesh_geometry(model, k, output_dir, ext=ext)}</collision>\n'
    prim = fit_primitive(model, k, output_dir)
    if prim is None:
        return ""
    zero_rpy = (0.0, 0.0, 0.0)
    if prim.kind == "box":
        dx, dy, dz = (_fmt("%.6f", s) for s in prim.size)
        return f'    <collision>{_origin_m(prim.center, zero_rpy)}<geometry><box size="{dx} {dy} {dz}"/></geometry></collision>\n'
    if prim.kind == "sphere":
        r = _fmt("%.6f", prim.size[0])
        return f'    <collision>{_origin_m(prim.center, zero_rpy)}<geometry><sphere radius="{r}"/></geometry></collision>\n'
    if prim.kind == "cylinder":
        r, ln = _fmt("%.6f", prim.size[0]), _fmt("%.6f", prim.size[1])
        return f'    <collision>{_origin_m(prim.center, axis_rpy(prim.axis))}<geometry><cylinder radius="{r}" length="{ln}"/></geometry></collision>\n'
    if prim.kind == "capsule":
        rv, hv = prim.size[0], prim.size[1]
        r, ln = _fmt("%.6f", rv), _fmt("%.6f", 2.0 * hv)
        u = prim.axis
        c_pos = add(prim.center, mul(u, hv))
        c_neg = sub(prim.center, mul(u, hv))
        return (f'    <collision>{_origin_m(prim.center, axis_rpy(u))}<geometry><cylinder radius="{r}" length="{ln}"/></geometry></collision>\n'
                f'    <collision>{_origin_m(c_pos, zero_rpy)}<geometry><sphere radius="{r}"/></geometry></collision>\n'
                f'    <collision>{_origin_m(c_neg, zero_rpy)}<geometry><sphere radius="{r}"/></geometry></collision>\n')
    return ""


def _gazebo(name: str, gz: dict) -> str:
    rows = []
    for key, tag in (("mu1", "mu1"), ("mu2", "mu2"), ("self_collide", "selfCollide")):
        if key in gz:
            v = gz[key]
            rows.append(f'    <{tag}>{"true" if v else "false"}</{tag}>\n' if isinstance(v, bool) else f'    <{tag}>{"%g" % v}</{tag}>\n')
    return f'  <gazebo reference={quoteattr(name)}>\n{"".join(rows)}  </gazebo>\n' if rows else ""


def _inertial(i: Inertial) -> str:
    """kg·mm² ×1e-6 成 kg·m²；质心 mm ×0.001 成米。写在 link 的 CAD 坐标系里，所以 rpy 全零。"""
    ixx, iyy, izz, ixy, iyz, ixz = (_fmt("%.6g", c * 1e-6) for c in i.inertia)
    return ('    <inertial>\n'
            f'      <origin xyz="{_xyz(i.com, _len)}" rpy="0 0 0"/>\n'
            f'      <mass value="{_fmt("%.6g", i.mass_kg)}"/>\n'
            f'      <inertia ixx="{ixx}" ixy="{ixy}" ixz="{ixz}" iyy="{iyy}" iyz="{iyz}" izz="{izz}"/>\n'
            '    </inertial>\n')


def _joint(j: JointModel, by_name: dict[str, JointModel]) -> str:
    out = f'  <joint name={quoteattr(j.name)} type={quoteattr(j.type)}>\n'
    out += f'    <parent link={quoteattr(j.parent)}/><child link={quoteattr(j.child)}/>\n    {_origin(j.origin)}\n'
    rot = _is_rot(j)
    f = _ang if rot else _len
    if j.type != "fixed" and j.axis is not None:
        out += f'    <axis xyz="{_xyz(j.axis, _ang)}"/>\n'
    if j.type in ("revolute", "prismatic") and j.limit is not None:
        lim = j.limit
        out += (f'    <limit lower="{f(lim.lower)}" upper="{f(lim.upper)}" effort="{"%g" % lim.effort}" '
                f'velocity="{f(lim.velocity)}"/>\n')
    elif j.type == "continuous" and j.motor is not None:     # 没有上下限，只写型号给的最大力矩和转速
        out += f'    <limit effort="{"%g" % j.motor.effort}" velocity="{f(j.motor.velocity)}"/>\n'
    if j.damping is not None or j.friction is not None:
        dyn = []
        if j.damping is not None:
            dyn.append(f'damping="{_fmt("%.6g", j.damping)}"')
        if j.friction is not None:
            dyn.append(f'friction="{_fmt("%.6g", j.friction)}"')
        out += f'    <dynamics {" ".join(dyn)}/>\n'
    m = j.mimic
    if m is not None:
        master = by_name.get(m.joint)
        if master is not None:
            mult = mimic_gain(j, master) * (1.0 if rot else MM) / (1.0 if _is_rot(master) else MM)
            out += f'    <mimic joint={quoteattr(m.joint)} multiplier="{_fmt("%.8g", mult)}" offset="{f(m.offset)}"/>\n'
    return out + "  </joint>\n"


def urdf_text(model: RobotModel, output_dir: Path | None = None, *, pieces: Mapping[str, int] | None = None,
              visual_ext: str = "dae") -> str:
    ext = visual_ext.lstrip(".") or "dae"
    if ext not in ("dae", "obj"):
        raise ValueError(f"不支持的 visual_ext：{visual_ext!r}")
    out_dir = Path(".") if output_dir is None else Path(output_dir)
    by_name = {j.name: j for j in model.joints}
    out = ('<?xml version="1.0" encoding="utf-8"?>\n'
           f'<!-- 由 Furdf {furdf.__version__} 生成。不要手改：改配置后重跑 -->\n'
           f'<robot name={quoteattr(model.plan.robot)}>\n')
    for k in model.links:
        inertial = model.plan.inertials.get(k.name)
        has_mesh = bool(model.plan.meshes.get(k.name, []))
        if inertial is not None or has_mesh:
            body = (_inertial(inertial) if inertial is not None else "") + (_visual(model, k, out_dir, ext=ext) if has_mesh else "")
            if has_mesh and model.plan.collision and k.collision:
                body += _collision(model, k, out_dir, pieces, ext=ext)
            out += f'  <link name={quoteattr(k.name)}>\n{body}  </link>\n'
        else:
            out += f'  <link name={quoteattr(k.name)}/>\n'
    for j in model.joints:
        out += _joint(j, by_name)
    if model.plan.collision:
        for k in model.links:
            if k.collision and model.plan.meshes.get(k.name, []):
                if k.collision_shape == "mesh" or fit_primitive(model, k, out_dir) is not None:
                    out += _gazebo(k.name, model.plan.gazebo)
    if model.plan.extra_xml:
        lines = model.plan.extra_xml.splitlines()
        while lines and not lines[0].strip():       # 头尾的空行不贴，</robot> 前面不留空行
            lines.pop(0)
        while lines and not lines[-1].strip():
            lines.pop()
        out += "\n" + "\n".join(lines) + "\n"
    return out + "</robot>\n"


def urdf_xml(model: RobotModel, output_dir: Path | None = None, *, pieces: Mapping[str, int] | None = None,
             visual_ext: str = "dae") -> str:
    return urdf_text(model, output_dir, pieces=pieces, visual_ext=visual_ext)


def write_urdf(model: RobotModel, output_dir: Path, *, pieces: Mapping[str, int] | None = None,
               visual_ext: str = "dae", filename: str | None = None) -> Path:
    output_dir = Path(output_dir)
    (output_dir / "meshes").mkdir(parents=True, exist_ok=True)
    path = output_dir / (f"{model.plan.robot}.urdf" if filename is None else filename)
    path.write_text(urdf_text(model, output_dir, pieces=pieces, visual_ext=visual_ext), encoding="utf-8", newline="\n")
    return path


# ---------------------------------------------------------------- 读回和比较

ACTIVE = ("revolute", "continuous", "prismatic")


@dataclass
class UrdfJoint:
    name: str
    type: str
    parent: str
    child: str
    xyz: Vec  # 米
    rpy: Vec
    axis: Vec | None
    limit: dict | None
    mimic: dict | None
    damping: float | None = None
    friction: float | None = None


@dataclass
class UrdfVisual:
    link: str
    filename: str
    xyz: Vec
    rpy: Vec
    scale: Vec


@dataclass
class UrdfInertial:
    link: str
    mass: float  # kg
    xyz: Vec  # 米
    rpy: Vec
    inertia: Sym6  # kg·m²，顺序 xx yy zz xy yz xz


@dataclass
class UrdfCollision:
    link: str
    kind: str  # "mesh" | "box" | "cylinder" | "sphere"
    name: str | None = None
    filename: str = ""
    xyz: Vec = (0.0, 0.0, 0.0)
    rpy: Vec = (0.0, 0.0, 0.0)
    scale: Vec = (1.0, 1.0, 1.0)


@dataclass
class UrdfDoc:
    name: str
    links: list[str]
    joints: list[UrdfJoint]
    visuals: list[UrdfVisual]
    inertials: dict[str, UrdfInertial] = field(default_factory=dict)
    collisions: list[UrdfCollision] = field(default_factory=list)

    def link_collisions(self, link: str) -> list[UrdfCollision]:
        return [c for c in self.collisions if c.link == link]

    def has_collision(self, link: str | None = None) -> bool:
        return bool(self.collisions) if link is None else any(c.link == link for c in self.collisions)


def _vec3(text: str | None, default: Vec) -> Vec:
    if text is None:
        return default
    v = tuple(float(c) for c in text.split())
    if len(v) != 3:
        raise ValueError(f"需要三个数：{text!r}")
    return v


def _xyz_rpy(o) -> tuple[Vec, Vec]:
    if o is None:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    return _vec3(o.get("xyz"), (0.0, 0.0, 0.0)), _vec3(o.get("rpy"), (0.0, 0.0, 0.0))


def read_urdf(path: Path) -> UrdfDoc:
    return _doc(ET.parse(Path(path)).getroot())


def read_urdf_text(text: str) -> UrdfDoc:
    """和 read_urdf 一样，但读的是内存里的文本（比如不带附加 XML 的那份 URDF）。"""
    return _doc(ET.fromstring(text.encode("utf-8")))


def _doc(root: ET.Element) -> UrdfDoc:
    links = [l.get("name") or "" for l in root.findall("link")]
    joints: list[UrdfJoint] = []
    for j in root.findall("joint"):
        typ = j.get("type") or ""
        xyz, rpy = _xyz_rpy(j.find("origin"))
        axis = None
        if typ in ACTIVE:
            ax = j.find("axis")
            axis = _vec3(ax.get("xyz") if ax is not None else None, (1.0, 0.0, 0.0))
        lim = j.find("limit")
        limit = {k: float(v) for k, v in lim.attrib.items()} if lim is not None else None
        mi = j.find("mimic")
        mimic = None
        if mi is not None:
            mimic = {"joint": mi.get("joint") or "", "multiplier": float(mi.get("multiplier", "1")),
                     "offset": float(mi.get("offset", "0"))}
        dyn = j.find("dynamics")
        damping = float(dyn.get("damping")) if dyn is not None and dyn.get("damping") is not None else None
        friction = float(dyn.get("friction")) if dyn is not None and dyn.get("friction") is not None else None
        joints.append(UrdfJoint(j.get("name") or "", typ, j.find("parent").get("link"), j.find("child").get("link"),
                                xyz, rpy, axis, limit, mimic, damping, friction))
    visuals: list[UrdfVisual] = []
    for l in root.findall("link"):
        for v in l.findall("visual"):
            m = v.find("geometry/mesh")
            if m is None:
                continue
            xyz, rpy = _xyz_rpy(v.find("origin"))
            visuals.append(UrdfVisual(l.get("name") or "", m.get("filename") or "", xyz, rpy,
                                      _vec3(m.get("scale"), (1.0, 1.0, 1.0))))
    inertials: dict[str, UrdfInertial] = {}
    for l in root.findall("link"):
        node = l.find("inertial")
        if node is None:
            continue
        mass, tensor = node.find("mass"), node.find("inertia")
        if mass is None or tensor is None:
            continue
        xyz, rpy = _xyz_rpy(node.find("origin"))
        name = l.get("name") or ""
        g = lambda k: float(tensor.get(k, "0"))  # noqa: E731
        inertials[name] = UrdfInertial(name, float(mass.get("value", "0")), xyz, rpy,
                                       (g("ixx"), g("iyy"), g("izz"), g("ixy"), g("iyz"), g("ixz")))
    collisions: list[UrdfCollision] = []
    for l in root.findall("link"):
        lname = l.get("name") or ""
        for c in l.findall("collision"):
            geom = c.find("geometry")
            if geom is None or len(geom) == 0:
                continue
            xyz, rpy = _xyz_rpy(c.find("origin"))
            m = geom.find("mesh")
            if m is not None:
                collisions.append(UrdfCollision(lname, "mesh", c.get("name"), m.get("filename") or "",
                                                xyz, rpy, _vec3(m.get("scale"), (1.0, 1.0, 1.0))))
            else:
                collisions.append(UrdfCollision(lname, geom[0].tag, c.get("name"), "", xyz, rpy))
    return UrdfDoc(root.get("name") or "", links, joints, visuals, inertials, collisions)


def _root_link(doc: UrdfDoc) -> str | None:
    children = {j.child for j in doc.joints}
    return next((n for n in doc.links if n not in children), None)


def _urdf_fk(doc: UrdfDoc, q: dict[str, float]) -> dict[str, Frame]:
    """每个 link 在本方根 link 里的位姿（长度单位米）。mimic 关节的值按 URDF 的公式由主动关节算出；没给的关节取 0。"""
    by_name = {j.name: j for j in doc.joints}
    by_child = {j.child: j for j in doc.joints}

    def value(name: str, seen: tuple[str, ...] = ()) -> float:
        j = by_name.get(name)
        if j is not None and j.mimic is not None and j.mimic["joint"] in by_name and name not in seen:
            m = j.mimic
            return m["multiplier"] * value(m["joint"], seen + (name,)) + m["offset"]
        return q.get(name, 0.0)

    memo: dict[str, Frame] = {}

    def pose(link: str, seen: tuple[str, ...] = ()) -> Frame:
        if link in memo:
            return memo[link]
        j = by_child.get(link)
        if j is None or link in seen:
            fr = Frame.identity()
        else:
            fr = pose(j.parent, seen + (link,)).compose(Frame.from_xyz_rpy(j.xyz, j.rpy))
            if j.type in ACTIVE and j.axis is not None and length(j.axis) > 0:
                v = value(j.name)
                if j.type == "prismatic":
                    fr = fr.compose(Frame.identity().translated(tuple(c * v for c in norm(j.axis))))
                else:
                    fr = fr.compose(Frame.identity().rotated(j.axis, v))
        memo[link] = fr
        return fr

    return {n: pose(n) for n in doc.links}


def urdf_fk(doc: UrdfDoc, q: dict[str, float] | None = None) -> dict[str, Frame]:
    """每个 link（含 [[site]] 点位与传感器坐标系）在根 link 下的正运动学位姿（米）。"""
    return _urdf_fk(doc, q or {})


def _angle_between(a: Frame, b: Frame) -> float:
    """两个坐标系朝向之间的转角（度，0–180）；用 atan2，小角度也准。"""
    ax, ay, az, bx, by, bz = a.x, a.y, a.z, b.x, b.y, b.z
    tr = dot(ax, bx) + dot(ay, by) + dot(az, bz)
    v = (dot(az, by) - dot(ay, bz), dot(ax, bz) - dot(az, bx), dot(ay, bx) - dot(ax, by))
    return math.degrees(math.atan2(length(v) / 2.0, (tr - 1.0) / 2.0))


def _angle_vec(a: Vec, b: Vec) -> float:
    return math.degrees(math.atan2(length(cross(a, b)), dot(a, b)))


def compare_frames(a: UrdfDoc, b: UrdfDoc, q: dict[str, float] | None = None, anchor: str | None = None) -> list[dict]:
    q = q or {}
    if anchor is None:
        anchor = _root_link(b)
    if anchor is None or anchor not in a.links or anchor not in b.links:
        raise ValueError(f"锚点 link {anchor!r} 在两边的 URDF 里不都存在")
    fa, fb = _urdf_fk(a, q), _urdf_fk(b, q)
    ia, ib = fa[anchor].inverse(), fb[anchor].inverse()
    rows = []
    for name in a.links:
        if name not in fb:
            continue
        pa = ia.compose(fa[name])
        pb = ib.compose(fb[name])
        rows.append({"link": name, "d_pos_mm": length(sub(pa.origin, pb.origin)) * 1000.0, "d_ang_deg": _angle_between(pa, pb)})
    return rows


def _rel(x: float, ref: float) -> float | None:
    return abs(x - ref) / abs(ref) if ref != 0 else None


def compare_inertia(a: UrdfDoc, b: UrdfDoc, anchor: str | None = None) -> list[dict]:
    """两边同名、且都有 <inertial> 的 link，按名字排序。质心换到锚点 link 里取（没给锚点：各自的根 link，姿态全零）；
    主惯量（升序三个）和坐标系无关。b 侧为 0 的量，相对差记 None。"""
    if anchor is not None and (anchor not in a.links or anchor not in b.links):
        raise ValueError(f"锚点 link {anchor!r} 在两边的 URDF 里不都存在")
    fa, fb = _urdf_fk(a, {}), _urdf_fk(b, {})
    ia = fa[anchor].inverse() if anchor is not None else Frame.identity()
    ib = fb[anchor].inverse() if anchor is not None else Frame.identity()
    rows = []
    for name in sorted(set(a.inertials) & set(b.inertials)):
        x, y = a.inertials[name], b.inertials[name]
        ca = ia.compose(fa[name]).compose(Frame.from_xyz_rpy(x.xyz, x.rpy)).origin
        cb = ib.compose(fb[name]).compose(Frame.from_xyz_rpy(y.xyz, y.rpy)).origin
        pa, pb = principal_moments(x.inertia), principal_moments(y.inertia)
        rels = [_rel(u, v) for u, v in zip(pa, pb)]
        rows.append({"link": name, "mass_a": x.mass, "mass_b": y.mass, "d_mass_rel": _rel(x.mass, y.mass),
                     "d_com_mm": length(sub(ca, cb)) * 1000.0,
                     "d_principal_rel": None if any(r is None for r in rels) else max(rels)})
    return rows


def compare_axes(a: UrdfDoc, b: UrdfDoc) -> list[dict]:
    fa, fb = _urdf_fk(a, {}), _urdf_fk(b, {})
    jb = {j.name: j for j in b.joints}
    rows = []
    for j in a.joints:
        k = jb.get(j.name)
        if j.type not in ACTIVE or k is None or k.type not in ACTIVE or j.axis is None or k.axis is None:
            continue
        pa, pb = fa[j.child], fb[k.child]
        da, db = norm(pa.direction(j.axis)), norm(pb.direction(k.axis))
        dist = 0.0
        if j.type != "prismatic":
            line = Line(pb.origin, db)
            dist = length(sub(pa.origin, line.closest_point(pa.origin))) * 1000.0
        rows.append({"joint": j.name, "d_dist_mm": dist, "d_ang_deg": _angle_vec(da, db)})
    return rows


def _mesh_path(filename: str, urdf_path: Path) -> Path:
    base = Path(urdf_path).resolve().parent
    if filename.startswith("package://"):
        pkg, _, rel = filename[len("package://"):].partition("/")
        for d in (base, *base.parents):
            if d.name == pkg:
                return d / rel
            if (d / pkg).is_dir():
                return d / pkg / rel
        raise FileNotFoundError(filename)
    if filename.startswith("file://"):
        return Path(urllib.request.url2pathname(urllib.parse.urlparse(filename).path))
    return base / filename


def _mesh_points_mm(v: UrdfVisual, urdf_path: Path) -> list[Vec]:
    f = _mesh_path(v.filename, urdf_path)
    suffix = f.suffix.lower()
    if suffix == ".stl":
        recs = read_stl(f)
        pts = []
        for k in range(0, len(recs), REC.size):
            u = REC.unpack_from(recs, k)
            pts += [tuple(c * 1000.0 for c in u[i:i + 3]) for i in (3, 6, 9)]
    elif suffix == ".dae":
        pts = read_dae_positions(f)
    elif suffix == ".obj":
        verts, _, _ = read_obj_materials(f)
        pts = [(c[0] * 1000.0, c[1] * 1000.0, c[2] * 1000.0) for c in verts]
    else:
        raise ValueError(f"不支持的网格格式：{f.suffix}")
    origin = Frame.from_xyz_rpy(tuple(c * 1000.0 for c in v.xyz), v.rpy)
    return [origin.point((p[0] * v.scale[0], p[1] * v.scale[1], p[2] * v.scale[2])) for p in pts]


def _link_bbox(doc: UrdfDoc, path: Path, link: str, pose: Frame) -> tuple[Vec, Vec] | None:
    pose_mm = Frame(tuple(c * 1000.0 for c in pose.origin), pose.x, pose.y, pose.z)
    pts = [pose_mm.point(p) for v in doc.visuals if v.link == link for p in _mesh_points_mm(v, path)]
    if not pts:
        return None
    return (tuple(min(p[i] for p in pts) for i in range(3)), tuple(max(p[i] for p in pts) for i in range(3)))


def compare_meshes(a: UrdfDoc, b: UrdfDoc, a_path: Path, b_path: Path) -> tuple[list[dict], list[str]]:
    fa, fb = _urdf_fk(a, {}), _urdf_fk(b, {})
    both = sorted({v.link for v in a.visuals} & {v.link for v in b.visuals})
    rows, skipped = [], []
    for link in both:
        if link not in fa or link not in fb:
            skipped.append(link)
            continue
        try:
            ba = _link_bbox(a, a_path, link, fa[link])
            bb = _link_bbox(b, b_path, link, fb[link])
        except (OSError, ValueError):
            ba = bb = None
        if ba is None or bb is None:
            skipped.append(link)
            continue
        ca = tuple((ba[0][i] + ba[1][i]) / 2 for i in range(3))
        cb = tuple((bb[0][i] + bb[1][i]) / 2 for i in range(3))
        sa = tuple(ba[1][i] - ba[0][i] for i in range(3))
        sb = tuple(bb[1][i] - bb[0][i] for i in range(3))
        rows.append({"link": link, "d_center_mm": length(sub(ca, cb)), "d_size_mm": max(abs(sa[i] - sb[i]) for i in range(3))})
    return rows, sorted(skipped)

"""从写出的 URDF 和 DAE 读回来建预览 .blend：关节只放开自己的自由度，mimic 用简单表达式驱动器。在 Blender 里跑（要 bpy、numpy）。"""
import math
from dataclasses import dataclass, field
from pathlib import Path

import bpy
import numpy as np
from mathutils import Euler, Matrix, Vector

from furdf.blender import compat, usd_export
from furdf.core import kinds, meshfmt, model, schema, urdf  # noqa: F401  （kinds 只为登记关节类型）
from furdf.core.diag import FurdfError
from furdf.core.pipeline import BuildContext
from furdf.core.vec import Vec

_LOCK3 = (True, True, True)
GUIDE_ROT_RGBA = (0.98, 0.55, 0.08, 1.0)
GUIDE_TRANS_RGBA = (0.10, 0.72, 0.95, 1.0)
SITE_GUIDE_RGBA = {
    "touch": (0.15, 0.85, 0.45, 1.0),
    "force": (0.95, 0.55, 0.15, 1.0),
    "point": (0.95, 0.35, 0.65, 1.0),
}
DEFAULT_GUIDE_RADIUS = 0.045
MIN_GUIDE_RADIUS = 0.035
MAX_GUIDE_RADIUS = 0.12
_ARC_SWEEP = math.radians(210.0)
_ARC_PLUS_ANGLE = math.radians(246.0)
_ARC_SEGS = 28
_TUBE_SIDES = 8


@dataclass
class SceneInfo:
    links: dict[str, object] = field(default_factory=dict)
    joints: dict[str, object] = field(default_factory=dict)
    meshes: list[tuple[object, str]] = field(default_factory=list)       # （物体，link 名）


def dof_of(urdf_type: str) -> str:
    """"rot" | "trans" | ""；查 joint_type 注册表。"""
    for k in schema.kinds("joint_type").values():
        if k.urdf_type == urdf_type:
            return k.dof
    return ""


def axis_basis(axis: Vec):
    """把 +Z 转到 axis 的最小旋转（4×4）；axis 和 −Z 重合时绕 X 转 180°。"""
    a = Vector(axis).normalized()
    if a.z < -1.0 + 1e-9:
        return Matrix.Rotation(math.pi, 4, "X")
    return Vector((0.0, 0.0, 1.0)).rotation_difference(a).to_matrix().to_4x4()


def load_dae(path: Path):
    """读 Furdf 写的 DAE → (P, N, T, color, unit)：P、N 是 (n, 3) float64，T 是 (三角形数, 3, 2) int32（每角：顶点号、法向号），
    color 是首个漫反射 RGBA 元组，unit 是一个 DAE 单位等于多少米。预览和 fk_check 共用这一个。读不了抛 ValueError。"""
    pos, nrm, idx, color, unit = meshfmt.dae_text_arrays(Path(path))
    try:
        P = np.array(pos.split(), dtype=np.float64).reshape(-1, 3)
        N = np.array(nrm.split(), dtype=np.float64).reshape(-1, 3)
        T = np.array(idx.split(), dtype=np.int32).reshape(-1, 3, 2)
    except ValueError as e:
        raise ValueError(f"{Path(path).name}：DAE 里的数据读不了（{e}）") from e
    if len(T) and (T[:, :, 0].max() >= len(P) or T[:, :, 1].max() >= len(N) or T.min() < 0):
        raise ValueError(f"{Path(path).name}：DAE 的索引超出顶点或法向范围")
    return P, N, T, tuple(color), float(unit)


def load_dae_materials(path: Path):
    """读 Furdf 写的 DAE → (P, N, T, groups, unit)，其中 groups 是 [(rgba, slice), ...]。"""
    P, N, T, color, unit = load_dae(path)
    groups = meshfmt.dae_material_groups(Path(path))
    if not groups:
        groups = [(color, slice(0, len(T)))]
    return P, N, T, groups, unit


def make_mesh(name: str, P, N, T, mat_indices=None):
    """numpy 数组 → 网格数据。先去掉退化和重复的三角形（否则 validate 会删面，法向就对不上了）；法向用 DAE 自带的。"""
    T = np.asarray(T, dtype=np.int32)
    mi = None if mat_indices is None else np.asarray(mat_indices, dtype=np.int32)
    if len(T):
        v = T[:, :, 0]
        keep_nondeg = (v[:, 0] != v[:, 1]) & (v[:, 1] != v[:, 2]) & (v[:, 0] != v[:, 2])
        T = T[keep_nondeg]
        if mi is not None:
            mi = mi[keep_nondeg]
    if len(T):
        _, keep = np.unique(np.sort(T[:, :, 0], axis=1), axis=0, return_index=True)
        order = np.sort(keep)
        T = T[order]
        if mi is not None:
            mi = mi[order]
    nt = len(T)
    me = bpy.data.meshes.new(name)
    me.vertices.add(len(P))
    me.vertices.foreach_set("co", np.asarray(P, dtype=np.float32).ravel())
    me.loops.add(3 * nt)
    me.loops.foreach_set("vertex_index", T[:, :, 0].ravel())
    me.polygons.add(nt)
    me.polygons.foreach_set("loop_start", np.arange(0, 3 * nt, 3, dtype=np.int32))
    me.update(calc_edges=True)
    me.shade_smooth()
    if nt:
        compat.set_custom_normals(me, np.asarray(N, dtype=np.float64)[T[:, :, 1]].reshape(-1, 3))
    me.validate(clean_customdata=False)
    if nt and mi is not None and len(me.polygons) == len(mi):
        me.polygons.foreach_set("material_index", mi)
    return me


def _local(xyz, rpy):
    # URDF 的 rpy = 绕固定轴 X、Y、Z 依次转，和 Blender 的 "XYZ" 欧拉角同一个约定
    return Matrix.Translation(xyz) @ Euler(rpy, "XYZ").to_matrix().to_4x4()


def _lock(ob, loc=True, rot=True, scale=True) -> None:
    ob.lock_location, ob.lock_rotation, ob.lock_scale = (loc,) * 3, (rot,) * 3, (scale,) * 3


def _tag(ob, kind: str, name: str, dof: str | None = None) -> None:
    ob["furdf_kind"] = kind
    ob["furdf_name"] = name
    if dof is not None:
        ob["furdf_dof"] = dof


def _find_dae(meshes_dir: Path, filename: str) -> Path:
    """按 URDF filename 的最后一段在 meshes_dir 里找；相对路径、file:// 和任何自定义前缀都一样处理。"""
    base = filename.replace("\\", "/").rsplit("/", 1)[-1]
    p = Path(meshes_dir) / base
    if not p.is_file():
        raise FileNotFoundError(f"找不到网格文件 {base}（在 {meshes_dir} 里）")
    return p


def build_scene(doc: urdf.UrdfDoc, meshes_dir: Path, progress=None, *,
                sites: dict[str, tuple[str, float]] | None = None) -> SceneInfo:
    """重置场景，按 URDF 建 link / 关节 / 网格物体。progress(done, total, message) 可省。网格读不了抛 ValueError / OSError。"""
    compat.reset_scene()
    sc = bpy.context.scene
    sc.unit_settings.system = "METRIC"
    sc.unit_settings.length_unit = "MILLIMETERS"
    coll = bpy.data.collections.new(doc.name or "robot")
    sc.collection.children.link(coll)
    info = SceneInfo()
    meshed_links = {v.link for v in doc.visuals}
    n = len(doc.links)

    def new_empty(name, display, size):
        o = bpy.data.objects.new(name, None)
        o.empty_display_type, o.empty_display_size = display, size
        o.rotation_mode = "XYZ"
        coll.objects.link(o)
        return o

    for name in doc.links:
        size = 0.06 if name in meshed_links else 0.04
        if sites and name in sites:
            size = min(0.04, max(sites[name][1] * 1.5, 0.015))
        o = new_empty(name, "ARROWS", size)
        o.show_name, o.show_in_front = True, True
        _tag(o, "link", name)
        info.links[name] = o
    for j in doc.joints:
        parent, child = info.links.get(j.parent), info.links.get(j.child)
        if parent is None or child is None:
            raise ValueError(f"关节 {j.name} 的 parent 或 child 不在 link 列表里")
        origin = _local(j.xyz, j.rpy)
        dof = dof_of(j.type)
        if not dof or j.axis is None:                       # fixed
            child.parent, child.matrix_parent_inverse = parent, origin
            continue
        basis = axis_basis(j.axis)
        o = new_empty(j.name, "SINGLE_ARROW", 0.1)
        _tag(o, "joint", j.name, dof)
        o.parent, o.matrix_parent_inverse = parent, origin @ basis
        free = j.mimic is None                               # 从动关节由驱动器管，全锁
        o.lock_location = (True, True, not (free and dof == "trans"))
        o.lock_rotation = (True, True, not (free and dof == "rot"))
        o.lock_scale = _LOCK3
        child.parent, child.matrix_parent_inverse = o, basis.inverted()
        info.joints[j.name] = o
    for name, o in info.links.items():
        _lock(o)
    for j in doc.joints:                                     # mimic：从动关节的值 = multiplier × 主动关节的值 + offset
        if j.mimic is None or j.name not in info.joints or j.mimic["joint"] not in info.joints:
            continue
        o, master = info.joints[j.name], info.joints[j.mimic["joint"]]
        prop = "rotation_euler" if o["furdf_dof"] == "rot" else "location"
        mprop = "rotation_euler[2]" if master["furdf_dof"] == "rot" else "location[2]"
        drv = o.driver_add(prop, 2).driver
        drv.type = "SCRIPTED"
        var = drv.variables.new()
        var.name, var.type = "v", "SINGLE_PROP"
        var.targets[0].id, var.targets[0].data_path = master, mprop
        drv.expression = "%.9g*v+%.9g" % (j.mimic["multiplier"], j.mimic["offset"])

    materials: dict[tuple, object] = {}
    cache: dict[str, tuple] = {}
    for i, name in enumerate(doc.links, 1):
        if progress is not None:
            progress(i, n, f"预览：{name}")
        for v in (v for v in doc.visuals if v.link == name):
            path = _find_dae(meshes_dir, v.filename)
            if path.name not in cache:
                cache[path.name] = load_dae_materials(path)
            P, N, T, groups, unit = cache[path.name]
            slot_colors: list[tuple[float, float, float, float]] = []
            slot_of: dict[tuple[float, float, float, float], int] = {}
            mat_idx = np.zeros(len(T), dtype=np.int32)
            for rgba, sl in groups:
                key = tuple(float(c) for c in rgba)
                if key not in slot_of:
                    slot_of[key] = len(slot_colors)
                    slot_colors.append(key)  # type: ignore[arg-type]
                mat_idx[sl] = slot_of[key]
            me = make_mesh(path.stem, P, N, T, mat_idx if len(slot_colors) > 1 else None)
            for rgba in slot_colors:
                if rgba not in materials:
                    materials[rgba] = compat.new_material(f"mat_{len(materials)}", rgba)
                me.materials.append(materials[rgba])
            ob = bpy.data.objects.new(path.stem + ".dae", me)
            coll.objects.link(ob)
            _tag(ob, "mesh", name)
            _lock(ob)
            s = [unit * c for c in v.scale]
            ob.parent = info.links[name]
            ob.matrix_parent_inverse = _local(v.xyz, v.rpy) @ Matrix.Diagonal((*s, 1.0))
            info.meshes.append((ob, name))
    sc["furdf_name"] = doc.name
    bpy.context.view_layer.update()
    _attach_joint_guides(coll, info)
    _attach_site_guides(coll, info, sites)
    bpy.context.view_layer.update()
    return info


def scan_scene() -> SceneInfo:
    """按自定义属性从当前场景里找回；顺序按物体在场景里的顺序。"""
    info = SceneInfo()
    for o in bpy.context.scene.objects:
        kind, name = o.get("furdf_kind"), o.get("furdf_name")
        if kind == "link":
            info.links[name] = o
        elif kind == "joint":
            info.joints[name] = o
        elif kind == "mesh":
            info.meshes.append((o, name))
    return info


def set_joints(info: SceneInfo, q: dict[str, float]) -> None:
    """URDF 单位（弧度 / 米）；没给的独立关节置 0；从动关节交给驱动器。最后刷新场景。"""
    for name, o in info.joints.items():
        if o.animation_data is not None and len(o.animation_data.drivers):
            continue
        v = float(q.get(name, 0.0))
        if o["furdf_dof"] == "rot":
            o.rotation_euler[2] = v
        else:
            o.location[2] = v
    bpy.context.view_layer.update()


def world_matrix(ob):
    return ob.evaluated_get(bpy.context.evaluated_depsgraph_get()).matrix_world.copy()


def _frame_points(info: SceneInfo) -> np.ndarray:
    pts = []
    for ob, _ in info.meshes:
        M = np.array(world_matrix(ob))
        corners = np.array([list(c) + [1.0] for c in ob.bound_box])
        pts.append((corners @ M.T)[:, :3])
    if not pts:                                              # 没有网格：用 link 原点
        pts = [np.array([list(world_matrix(o).translation) for o in info.links.values()]).reshape(-1, 3)]
    return np.concatenate(pts) if pts and pts[0].size else np.zeros((0, 3))


def _guide_radius(info: SceneInfo) -> float:
    pts = _frame_points(info)
    if len(pts) < 2:
        return DEFAULT_GUIDE_RADIUS
    span = float(np.linalg.norm(pts.max(axis=0) - pts.min(axis=0)))
    if span < 0.02:
        return DEFAULT_GUIDE_RADIUS
    return min(max(span * 0.10, MIN_GUIDE_RADIUS), MAX_GUIDE_RADIUS)


def _raw_mesh(name: str, verts: list[tuple[float, float, float]], tris: list[tuple[int, int, int]]):
    P = np.asarray(verts, dtype=np.float32)
    T = np.asarray(tris, dtype=np.int32)
    nt = len(T)
    me = bpy.data.meshes.new(name)
    me.vertices.add(len(P))
    me.vertices.foreach_set("co", P.ravel())
    me.loops.add(3 * nt)
    me.loops.foreach_set("vertex_index", T.ravel())
    me.polygons.add(nt)
    me.polygons.foreach_set("loop_start", np.arange(0, 3 * nt, 3, dtype=np.int32))
    me.update(calc_edges=True)
    me.validate(clean_customdata=False)
    return me


def _add_ring(verts: list[tuple[float, float, float]], center: np.ndarray,
              u: np.ndarray, v: np.ndarray, radius: float, sides: int = _TUBE_SIDES) -> int:
    base = len(verts)
    for m in range(sides):
        ang = 2.0 * math.pi * m / sides
        p = center + radius * (math.cos(ang) * u + math.sin(ang) * v)
        verts.append((float(p[0]), float(p[1]), float(p[2])))
    return base


def _bridge_rings(tris: list[tuple[int, int, int]], r0: int, r1: int, sides: int = _TUBE_SIDES) -> None:
    for m in range(sides):
        n = (m + 1) % sides
        tris.append((r0 + m, r0 + n, r1 + n))
        tris.append((r0 + m, r1 + n, r1 + m))


def _cap_ring(verts: list[tuple[float, float, float]], tris: list[tuple[int, int, int]],
              center: np.ndarray, ring_start: int, *, forward: bool, sides: int = _TUBE_SIDES) -> None:
    c_idx = len(verts)
    verts.append((float(center[0]), float(center[1]), float(center[2])))
    for m in range(sides):
        n = (m + 1) % sides
        tris.append((c_idx, ring_start + m, ring_start + n) if forward else (c_idx, ring_start + n, ring_start + m))


def _add_cone(verts: list[tuple[float, float, float]], tris: list[tuple[int, int, int]],
              base_center: np.ndarray, u: np.ndarray, v: np.ndarray, forward_dir: np.ndarray,
              base_radius: float, length: float, sides: int = _TUBE_SIDES) -> None:
    ring = _add_ring(verts, base_center, u, v, base_radius, sides)
    tip = base_center + length * forward_dir
    tip_idx = len(verts)
    verts.append((float(tip[0]), float(tip[1]), float(tip[2])))
    for m in range(sides):
        n = (m + 1) % sides
        tris.append((ring + m, ring + n, tip_idx))
    _cap_ring(verts, tris, base_center, ring, forward=False, sides=sides)


def _add_box(verts: list[tuple[float, float, float]], tris: list[tuple[int, int, int]],
             center: np.ndarray, ax: np.ndarray, ay: np.ndarray, az: np.ndarray) -> None:
    base = len(verts)
    for sx in (-1.0, 1.0):
        for sy in (-1.0, 1.0):
            for sz in (-1.0, 1.0):
                p = center + sx * ax + sy * ay + sz * az
                verts.append((float(p[0]), float(p[1]), float(p[2])))
    for a, b, c in ((0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
                    (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)):
        tris.append((base + a, base + b, base + c))


def _add_plus(verts: list[tuple[float, float, float]], tris: list[tuple[int, int, int]],
              center: np.ndarray, e1: np.ndarray, e2: np.ndarray, normal: np.ndarray,
              arm: float, half_w: float, half_t: float) -> None:
    _add_box(verts, tris, center, arm * e1, half_w * e2, half_t * normal)
    _add_box(verts, tris, center, half_w * e1, arm * e2, half_t * normal)


def _make_rot_guide_mesh(radius: float):
    """局部 +Z 为转轴的正向（右手定则：+X 转向 +Y）3D 圆弧管 + 圆锥箭头 + '+' 号。"""
    verts: list[tuple[float, float, float]] = []
    tris: list[tuple[int, int, int]] = []
    ez = np.array([0.0, 0.0, 1.0])
    r_tube = 0.055 * radius
    rings: list[int] = []
    for k in range(_ARC_SEGS + 1):
        th = _ARC_SWEEP * k / _ARC_SEGS
        er = np.array([math.cos(th), math.sin(th), 0.0])
        rings.append(_add_ring(verts, radius * er, ez, er, r_tube))
    for k in range(_ARC_SEGS):
        _bridge_rings(tris, rings[k], rings[k + 1])
    _cap_ring(verts, tris, np.array([radius, 0.0, 0.0]), rings[0], forward=False)
    er_end = np.array([math.cos(_ARC_SWEEP), math.sin(_ARC_SWEEP), 0.0])
    et_end = np.array([-math.sin(_ARC_SWEEP), math.cos(_ARC_SWEEP), 0.0])
    _add_cone(verts, tris, radius * er_end, ez, er_end, et_end, 0.15 * radius, 0.35 * radius)
    er_p = np.array([math.cos(_ARC_PLUS_ANGLE), math.sin(_ARC_PLUS_ANGLE), 0.0])
    et_p = np.array([-math.sin(_ARC_PLUS_ANGLE), math.cos(_ARC_PLUS_ANGLE), 0.0])
    _add_plus(verts, tris, radius * er_p, er_p, et_p, ez, 0.13 * radius, 0.035 * radius, 0.04 * radius)
    return _raw_mesh("furdf_guide_rot", verts, tris)


def _make_trans_guide_mesh(radius: float):
    """局部 +Z 为正向平移方向的 3D 直杆 + 圆锥箭头 + '+' 号。"""
    verts: list[tuple[float, float, float]] = []
    tris: list[tuple[int, int, int]] = []
    ex, ey, ez = np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    r_shaft = 0.055 * radius
    c0, c1 = np.zeros(3), np.array([0.0, 0.0, 1.15 * radius])
    r0 = _add_ring(verts, c0, ex, ey, r_shaft)
    r1 = _add_ring(verts, c1, ex, ey, r_shaft)
    _bridge_rings(tris, r0, r1)
    _cap_ring(verts, tris, c0, r0, forward=False)
    _add_cone(verts, tris, c1, ex, ey, ez, 0.15 * radius, 0.35 * radius)
    alpha = math.radians(25.0)
    u1 = np.array([math.cos(alpha), math.sin(alpha), 0.0])
    n_plus = np.array([math.sin(alpha), -math.cos(alpha), 0.0])
    _add_plus(verts, tris, np.array([0.0, 0.0, 1.75 * radius]), u1, ez, n_plus, 0.13 * radius, 0.035 * radius, 0.04 * radius)
    return _raw_mesh("furdf_guide_trans", verts, tris)


def _attach_joint_guides(coll, info: SceneInfo) -> None:
    if not info.joints:
        return
    radius = _guide_radius(info)
    guide_meshes: dict[str, object] = {}
    for name, joint_ob in info.joints.items():
        dof = joint_ob["furdf_dof"]
        if dof not in ("rot", "trans"):
            continue
        if dof not in guide_meshes:
            if dof == "rot":
                me = _make_rot_guide_mesh(radius)
                me.materials.append(compat.new_material("furdf_guide_rot", GUIDE_ROT_RGBA))
            else:
                me = _make_trans_guide_mesh(radius)
                me.materials.append(compat.new_material("furdf_guide_trans", GUIDE_TRANS_RGBA))
            guide_meshes[dof] = me
        guide = bpy.data.objects.new(f"{name}_guide", guide_meshes[dof])
        coll.objects.link(guide)
        _tag(guide, "joint_guide", name, dof)
        guide.rotation_mode = "XYZ"
        guide.hide_render = True
        guide.hide_select = True
        guide.show_in_front = True
        _lock(guide)
        guide.parent, guide.matrix_parent_inverse = joint_ob, Matrix.Identity(4)


def _make_site_sphere_mesh(name: str, radius: float, segs: int = 16, rings: int = 8):
    verts: list[tuple[float, float, float]] = [(0.0, 0.0, -radius)]
    for k in range(1, rings):
        phi = -0.5 * math.pi + math.pi * k / rings
        rc, zs = radius * math.cos(phi), radius * math.sin(phi)
        for i in range(segs):
            th = 2.0 * math.pi * i / segs
            verts.append((rc * math.cos(th), rc * math.sin(th), zs))
    top_idx = len(verts)
    verts.append((0.0, 0.0, radius))
    tris: list[tuple[int, int, int]] = []
    for i in range(segs):
        j = (i + 1) % segs
        tris.append((0, 1 + j, 1 + i))
    for r_idx in range(rings - 2):
        b0 = 1 + r_idx * segs
        b1 = 1 + (r_idx + 1) * segs
        for i in range(segs):
            j = (i + 1) % segs
            tris.append((b0 + i, b0 + j, b1 + j))
            tris.append((b0 + i, b1 + j, b1 + i))
    last_b = 1 + (rings - 2) * segs
    for i in range(segs):
        j = (i + 1) % segs
        tris.append((top_idx, last_b + i, last_b + j))
    return _raw_mesh(name, verts, tris)


def _attach_site_guides(coll, info: SceneInfo, sites: dict[str, tuple[str, float]] | None) -> None:
    if not sites:
        return
    mats: dict[str, object] = {}
    meshes_by_key: dict[tuple[str, float], object] = {}
    for name, (kind, radius_m) in sites.items():
        link_ob = info.links.get(name)
        if link_ob is None or radius_m <= 0.0:
            continue
        r_clean = round(float(radius_m), 6)
        mkey = (kind, r_clean)
        if mkey not in meshes_by_key:
            if kind not in mats:
                rgba = SITE_GUIDE_RGBA.get(kind, SITE_GUIDE_RGBA["point"])
                mats[kind] = compat.new_material(f"furdf_site_{kind}", rgba)
            me = _make_site_sphere_mesh(f"furdf_site_{kind}_{r_clean:g}", r_clean)
            me.materials.append(mats[kind])
            meshes_by_key[mkey] = me
        guide = bpy.data.objects.new(f"{name}_site_guide", meshes_by_key[mkey])
        coll.objects.link(guide)
        _tag(guide, "site_guide", name, kind)
        guide.rotation_mode = "XYZ"
        guide.hide_render = True
        guide.hide_select = True
        guide.show_in_front = True
        _lock(guide)
        guide.parent, guide.matrix_parent_inverse = link_ob, Matrix.Identity(4)


def _load_sites_from_model(ctx: BuildContext) -> dict[str, tuple[str, float]]:
    model_path = ctx.build_dir / "model.json"
    if not model_path.is_file():
        return {}
    try:
        robot = model.load_model(model_path)
    except (OSError, ValueError, FurdfError):
        return {}
    out: dict[str, tuple[str, float]] = {}
    for k in robot.links:
        if k.site_kind is None:
            continue
        r_mm = k.site_radius_mm if k.site_radius_mm is not None else (15.0 if k.site_kind == "touch" else 5.0)
        out[k.name] = (k.site_kind, float(r_mm) * 0.001)
    return out


def _setup_view(info: SceneInfo) -> None:
    pts = _frame_points(info)
    if len(pts):
        lo, hi = pts.min(axis=0), pts.max(axis=0)
        centre, dist = (lo + hi) / 2.0, max(2.0 * float(np.linalg.norm(hi - lo)), 0.5)
    else:
        centre, dist = np.zeros(3), 1.6
    for scr in bpy.data.screens:
        for area in scr.areas:
            if area.type != "VIEW_3D":
                continue
            sp = area.spaces[0]
            sp.clip_start, sp.clip_end = 0.001, 100
            sp.shading.type, sp.shading.color_type = "SOLID", "MATERIAL"
            r3 = sp.region_3d
            r3.view_location = tuple(float(c) for c in centre)
            r3.view_distance = dist
            r3.view_rotation = Euler((math.radians(62), 0, math.radians(135)), "XYZ").to_quaternion()


def ensure_scene(ctx: BuildContext) -> SceneInfo:
    """给后面的步骤用：场景是本次机器人的就直接找回；否则重置后打开存好的 .blend 或现建。"""
    from furdf.blender import steps
    paths = steps.robot_paths(ctx)
    robot = paths["urdf"].stem
    if bpy.context.scene.get("furdf_name") == robot:
        info = scan_scene()
        if info.links:
            return info
    compat.reset_scene()
    if paths["blend"].is_file():
        try:
            compat.open_blend(paths["blend"])
        except RuntimeError:
            compat.reset_scene()
        if bpy.context.scene.get("furdf_name") == robot:
            info = scan_scene()
            if info.links:
                return info
    build_scene(urdf.read_urdf(paths["urdf"]), paths["meshes"], sites=_load_sites_from_model(ctx))
    return scan_scene()


def run(ctx: BuildContext) -> None:
    from furdf.blender import steps
    paths = steps.robot_paths(ctx)
    prog = lambda done, total, msg: ctx.progress("preview", done, total, msg)  # noqa: E731
    prog(0, 1, "预览：读 URDF")
    try:
        doc = urdf.read_urdf(paths["urdf"])
    except (OSError, ValueError, AttributeError) as e:
        ctx.diags.error("E702", "", f"读不了 URDF {paths['urdf'].name}（{e}）", "先重跑前面的步骤")
        return
    n = len(doc.links)
    try:
        info = build_scene(doc, paths["meshes"], prog, sites=_load_sites_from_model(ctx))
    except (OSError, ValueError) as e:
        ctx.diags.error("E702", "", f"预览读不了网格：{e}", "先重跑 mesh 步骤")
        return
    _setup_view(info)
    prog(n, n, "预览：保存 .blend")
    paths["blend"].parent.mkdir(parents=True, exist_ok=True)
    compat.save_blend(paths["blend"])
    usd_export.sync_from_preview(ctx, paths["usd"], doc.name, prog, n)
    prog(n, n, "预览：已保存")
    prog(n, n, "预览：完成")

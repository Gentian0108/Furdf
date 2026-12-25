"""从写出的 URDF 和 DAE 读回来建预览 .blend：关节只放开自己的自由度，mimic 用简单表达式驱动器。在 Blender 里跑（要 bpy、numpy）。"""
import math
from dataclasses import dataclass, field
from pathlib import Path

import bpy
import numpy as np
from mathutils import Euler, Matrix, Vector

from furdf.blender import compat
from furdf.core import kinds, meshfmt, schema, urdf  # noqa: F401  （kinds 只为登记关节类型）
from furdf.core.pipeline import BuildContext
from furdf.core.vec import Vec

_LOCK3 = (True, True, True)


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


def build_scene(doc: urdf.UrdfDoc, meshes_dir: Path, progress=None) -> SceneInfo:
    """重置场景，按 URDF 建 link / 关节 / 网格物体。progress(done, total, message) 可省。网格读不了抛 ValueError / OSError。"""
    compat.reset_scene()
    sc = bpy.context.scene
    sc.unit_settings.system = "METRIC"
    sc.unit_settings.length_unit = "MILLIMETERS"
    coll = bpy.data.collections.new(doc.name or "robot")
    sc.collection.children.link(coll)
    info = SceneInfo()
    by_child = {j.child: j for j in doc.joints}
    n = len(doc.links)

    def new_empty(name, display, size):
        o = bpy.data.objects.new(name, None)
        o.empty_display_type, o.empty_display_size = display, size
        o.rotation_mode = "XYZ"
        coll.objects.link(o)
        return o

    for name in doc.links:
        o = new_empty(name, "ARROWS", 0.06)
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
    build_scene(urdf.read_urdf(paths["urdf"]), paths["meshes"])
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
        info = build_scene(doc, paths["meshes"], prog)
    except (OSError, ValueError) as e:
        ctx.diags.error("E702", "", f"预览读不了网格：{e}", "先重跑 mesh 步骤")
        return
    _setup_view(info)
    prog(n, n, "预览：保存 .blend")
    paths["blend"].parent.mkdir(parents=True, exist_ok=True)
    compat.save_blend(paths["blend"])
    prog(n, n, "预览：已保存")
    prog(n, n, "预览：完成")

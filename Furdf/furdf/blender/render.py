"""检查图：把预览场景从几个固定方向拍下来（正交相机、白底、按 link 上色）。在 Blender 里跑（要 bpy、numpy）。"""
from pathlib import Path

import bpy
import numpy as np
from mathutils import Matrix

from furdf.blender import compat, fk_check, preview
from furdf.core import model
from furdf.core.pipeline import BuildContext
from furdf.core.vec import Vec

RESOLUTION = (1600, 1200)
MARGIN = 1.1
VIEWS = (("overview", (-1.0, -1.0, -0.8), (0.0, 0.0, 1.0)),      # （名字，视线方向，图的上方）；世界坐标 = 根 link 的坐标系：x 前、z 上
         ("front", (-1.0, 0.0, 0.0), (0.0, 0.0, 1.0)),           # 从正前方看
         ("left", (0.0, -1.0, 0.0), (0.0, 0.0, 1.0)),            # 从左侧看
         ("top", (0.0, 0.0, -1.0), (1.0, 0.0, 0.0)))             # 从上往下看，图的上方是前
MOVED = "moved"


def image_names(has_movable: bool) -> list[str]:
    names = [f"{n}.png" for n, _d, _u in VIEWS]
    return names + [f"{MOVED}.png"] if has_movable else names


def scene_bounds(info: preview.SceneInfo) -> tuple[Vec, Vec] | None:
    """全部网格物体的世界包围盒（米）；没有网格返回 None。"""
    pts = []
    for ob, _ in info.meshes:
        M = np.array(preview.world_matrix(ob))
        corners = np.array([list(c) + [1.0] for c in ob.bound_box])
        pts.append((corners @ M.T)[:, :3])
    if not pts:
        return None
    allp = np.concatenate(pts)
    return tuple(float(c) for c in allp.min(axis=0)), tuple(float(c) for c in allp.max(axis=0))


def frame_camera(cam, lo: Vec, hi: Vec, view_dir: Vec, up: Vec) -> None:
    """正交相机对准包围盒中心，画面刚好装下包围盒再留 MARGIN 的余量。"""
    lo_a, hi_a = np.array(lo), np.array(hi)
    centre, diag = (lo_a + hi_a) / 2.0, float(np.linalg.norm(hi_a - lo_a))
    zc = -np.array(view_dir, dtype=np.float64)                    # 相机朝 -Z 看
    zc /= np.linalg.norm(zc)
    xc = np.cross(np.array(up, dtype=np.float64), zc)
    xc /= np.linalg.norm(xc)
    yc = np.cross(zc, xc)
    corners = np.array([[x, y, z] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])])
    rel = corners - centre
    w = float(np.ptp(rel @ xc))
    h = float(np.ptp(rel @ yc))
    k = RESOLUTION[0] / RESOLUTION[1]
    cam.data.type = "ORTHO"
    cam.data.ortho_scale = MARGIN * max(w, h * k, 1e-6)
    cam.data.clip_start, cam.data.clip_end = 0.01, diag * 4.0 + 10.0
    loc = centre + zc * (diag * 2.0 + 1.0)
    rot = np.column_stack([xc, yc, zc])
    cam.matrix_world = _matrix(rot, loc)


def _matrix(rot, loc):
    m = Matrix.Identity(4)
    for i in range(3):
        for j in range(3):
            m[i][j] = float(rot[i][j])
        m[i][3] = float(loc[i])
    return m


def _setup(scene):
    """白底世界、标准色彩、不要高光；返回要在拍完后删掉的 (相机物体, 世界)。"""
    compat.set_png_output(scene, *RESOLUTION)
    scene.render.engine = "BLENDER_WORKBENCH"
    sh = scene.display.shading
    sh.light, sh.color_type, sh.show_specular_highlight = "STUDIO", "MATERIAL", False
    sh.show_object_outline = False
    scene.view_settings.view_transform = "Standard"
    scene.render.film_transparent = False
    world = bpy.data.worlds.new("furdf_white")
    world.color = (1.0, 1.0, 1.0)
    scene.world = world
    camdata = bpy.data.cameras.new("furdf_cam")
    cam = bpy.data.objects.new("furdf_cam", camdata)
    scene.collection.objects.link(cam)
    scene.camera = cam
    return cam, world


def _teardown(scene, cam, world) -> None:
    scene.camera = None
    scene.world = None
    data = cam.data
    bpy.data.objects.remove(cam)
    bpy.data.cameras.remove(data)
    bpy.data.worlds.remove(world)


def render_all(info: preview.SceneInfo, renders_dir: Path, moved_q: dict[str, float] | None, progress=None) -> list[Path]:
    """拍全部图，返回写出的路径；没有网格就一张也不拍，并清掉旧图。moved_q 是 URDF 单位的关节值，None 表示不拍 moved.png。"""
    renders_dir = Path(renders_dir)
    names = image_names(moved_q is not None)
    wanted = {n for n in names}
    bounds = scene_bounds(info)
    if bounds is None:
        names, wanted = [], set()
    if names:
        renders_dir.mkdir(parents=True, exist_ok=True)
    if renders_dir.is_dir():
        for p in renders_dir.glob("*.png"):
            if p.name not in wanted:
                p.unlink()
    if not names:
        return []
    tick = progress or (lambda done, total, msg: None)
    scene = bpy.context.scene
    cam, world = _setup(scene)
    views = {n: (d, u) for n, d, u in VIEWS}
    out: list[Path] = []
    try:
        for i, fname in enumerate(names):
            stem = fname[:-4]
            tick(i, len(names), f"检查图：{fname}")
            if stem == MOVED:
                preview.set_joints(info, moved_q or {})
                lo, hi = scene_bounds(info)
                d, u = views["overview"]
            else:
                lo, hi = bounds
                d, u = views[stem]
            frame_camera(cam, lo, hi, d, u)
            bpy.context.view_layer.update()
            path = renders_dir / fname
            scene.render.filepath = str(path)
            bpy.ops.render.render(write_still=True)
            if stem == MOVED:
                preview.set_joints(info, {})
            out.append(path)
    finally:
        preview.set_joints(info, {})
        _teardown(scene, cam, world)
    tick(len(names), len(names), "检查图：完成")
    return out


def run(ctx: BuildContext) -> None:
    from furdf.blender import steps
    paths = steps.robot_paths(ctx)
    prog = lambda done, total, msg: ctx.progress("render", done, total, msg)  # noqa: E731
    prog(0, 1, "检查图：准备场景")
    try:
        robot = model.load_model(ctx.build_dir / "model.json")
        info = preview.ensure_scene(ctx)
        moved = None
        poses = dict(fk_check.sample_poses(robot.joints))
        if "a" in poses:
            moved = fk_check._to_urdf_units(robot, poses["a"])
        render_all(info, paths["renders"], moved, prog)
    except (OSError, ValueError, KeyError, AttributeError) as e:
        ctx.diags.error("E702", "", f"检查图读不了输入：{e}", "先重跑前面的步骤")
        return
    prog(1, 1, "检查图：完成")

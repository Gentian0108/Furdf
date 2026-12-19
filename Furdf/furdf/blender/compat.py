"""Blender 版本差异都收在这里；别处不许写版本判断。特性一律在实例上检测，不对 bpy.types.X 本身用 hasattr。
reset_scene() 和 open_blend() 之后，之前拿到的所有 bpy 对象（物体、材质等）都作废，要重新取。"""
import math
from pathlib import Path

import bpy

from furdf.core.diag import Diagnostics

MIN_VERSION = (4, 2, 0)


def version() -> tuple[int, int, int]:
    v = bpy.app.version
    return (int(v[0]), int(v[1]), int(v[2]))


def version_string() -> str:
    return str(bpy.app.version_string)


def _dotted(v: tuple[int, int, int]) -> str:
    return ".".join(str(n) for n in v)


def check_version(diags: Diagnostics, version: tuple[int, int, int] | None = None) -> bool:
    """版本够用返回 True；太旧记一条 E708。"""
    if version is None:
        version = globals()["version"]()
    need = tuple(MIN_VERSION)
    if tuple(version) >= need:
        return True
    diags.error("E708", "", f"需要 Blender {need[0]}.{need[1]} 或更新，当前是 {_dotted(tuple(version))}", "安装较新的 Blender，或用 FURDF_BLENDER 指向新版")
    return False


def reset_scene() -> None:
    bpy.ops.wm.read_factory_settings(use_empty=True)


def new_material(name: str, rgba: tuple[float, float, float, float]):
    mat = bpy.data.materials.new(name)
    mat.diffuse_color = tuple(rgba)
    if mat.node_tree is None:          # 5.x 的新材质一直有节点树，再设 use_nodes 会报弃用警告
        mat.use_nodes = True
    node = mat.node_tree.nodes.get("Principled BSDF") if mat.node_tree is not None else None
    if node is not None:
        node.inputs["Base Color"].default_value = tuple(rgba)
    return mat


def set_png_output(scene, width: int, height: int) -> None:
    r = scene.render
    r.resolution_x, r.resolution_y, r.resolution_percentage = int(width), int(height), 100
    if hasattr(r.image_settings, "media_type"):     # 5.x 才有；先设成图片，防止场景被设成视频输出
        r.image_settings.media_type = "IMAGE"
    r.image_settings.file_format = "PNG"
    for p in r.bl_rna.properties:                   # 关掉全部 stamp：默认会把 .blend 绝对路径、日期、相机名等写进 PNG 文字块
        if p.identifier.startswith("use_stamp") and p.type == "BOOLEAN" and not p.is_readonly:
            setattr(r, p.identifier, False)


def set_custom_normals(mesh, corner_normals) -> bool:
    """给网格设每个角点的法线；失败时退回按 30° 分硬边，返回 False。"""
    try:
        mesh.normals_split_custom_set([tuple(float(c) for c in n) for n in corner_normals])
        return True
    except Exception:
        mesh.set_sharp_from_angle(angle=math.radians(30))
        return False


def open_blend(path: Path) -> None:
    bpy.ops.wm.open_mainfile(filepath=str(path), use_scripts=False)


def save_blend(path: Path) -> None:
    bpy.context.preferences.filepaths.save_version = 0      # 不留 .blend1 备份
    bpy.ops.wm.save_as_mainfile(filepath=str(path), compress=True)
    stale = Path(str(path) + "1")
    if stale.is_file():
        stale.unlink()

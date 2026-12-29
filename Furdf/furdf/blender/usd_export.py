"""在 Blender 5 预览步骤中将干净的机器人 link 层级与外观网格原生导出为 OpenUSD 二进制（.usdc）。"""
from __future__ import annotations

from collections.abc import Callable, Collection
import re
from pathlib import Path

import bpy

from furdf.core import model
from furdf.core.diag import Diagnostics, FurdfError
from furdf.core.pipeline import BuildContext

USDC_MAGIC = b"PXR-USDC"
EXPORT_KINDS = ("link", "joint", "mesh")
_HINT = "检查输出路径写入权限，并确认当前 Blender（>= 4.2 / 5.x）内置了 OpenUSD 导出模块"


def sanitize_prim_name(name: str) -> str:
    """把机器人名规范化为合法的 OpenUSD Prim 标识符（[A-Za-z_][A-Za-z0-9_]*）。"""
    cleaned = re.sub(r"[^A-Za-z0-9_]", "_", (name or "").strip())
    if not cleaned or not re.search(r"[A-Za-z0-9]", cleaned):
        return "robot"
    return f"_{cleaned}" if cleaned[0].isdigit() else cleaned


def export_usd_enabled(ctx: BuildContext) -> bool:
    """从 build_dir/plan.json 读取 [isaac] export_usd；plan.json 缺失或损坏时安全返回 False。"""
    try:
        plan = model.load_plan(ctx.build_dir / "plan.json")
        return bool(plan.isaac.get("export_usd", False)) if isinstance(plan.isaac, dict) else False
    except (OSError, ValueError, KeyError, TypeError, AttributeError, FurdfError):
        return False


def build_export_kwargs(usd_path: Path, robot_name: str, supported: Collection[str]) -> dict[str, object]:
    """按当前 Blender 的 wm.usd_export RNA 属性表动态筛选导出参数，兼容 4.x / 5.x 小版本差异。"""
    sup = set(supported)
    desired: dict[str, object] = {
        "check_existing": False,
        "selected_objects_only": True,
        "export_materials": True,
        "export_meshes": True,
        "export_normals": True,
        "export_uvmaps": True,
        "export_mesh_colors": True,
        "generate_preview_surface": True,
        "evaluation_mode": "RENDER",
        "convert_orientation": False,
        "convert_scene_units": "METERS",
        "root_prim_path": f"/{sanitize_prim_name(robot_name)}",
        "export_animation": False,
        "export_hair": False,
        "export_armatures": False,
        "export_lights": False,
        "export_cameras": False,
    }
    kw: dict[str, object] = {"filepath": str(usd_path)}
    for k, v in desired.items():
        if k in sup:
            kw[k] = v
    if "convert_scene_units" not in sup and "meters_per_unit" in sup:
        kw["meters_per_unit"] = 1.0
    return kw


def _verify_usdc_file(usd_path: Path) -> str | None:
    try:
        if not usd_path.is_file():
            return "导出后未生成 .usdc 文件"
        size = usd_path.stat().st_size
        if size <= len(USDC_MAGIC):
            return f"导出的 .usdc 文件为空或过短（{size} 字节）"
        with usd_path.open("rb") as fh:
            head = fh.read(len(USDC_MAGIC))
    except OSError as e:
        return f"读取导出的 .usdc 文件失败（{e.strerror or e}）"
    if head != USDC_MAGIC:
        return f"文件头不是 OpenUSD 二进制 PXR-USDC（实际为 {head!r}）"
    return None


def export_scene_usd(usd_path: Path, robot_name: str, diags: Diagnostics) -> bool:
    """只选中干净的 link / joint / 视觉 mesh 层级导出 .usdc（排除辅助箭头与感应球体），并在 finally 中完整恢复场景状态。"""
    usd_path = Path(usd_path)
    op = getattr(bpy.ops.wm, "usd_export", None)
    if op is None:
        diags.error("E702", "isaac.export_usd", "当前 Blender 不支持 OpenUSD 导出（缺少 wm.usd_export）", _HINT)
        return False

    vl = bpy.context.view_layer
    vl_objs = list(vl.objects)
    all_objs = list(bpy.data.objects)
    targets = [ob for ob in vl_objs if ob.get("furdf_kind") in EXPORT_KINDS]
    if not targets:
        diags.error("E702", "isaac.export_usd", f"场景中没有可导出的机器人节点：{usd_path.name}", "先确认 URDF 与预览场景构建成功")
        return False

    target_set = set(targets)
    prev_active = vl.objects.active
    prev_sel = [(ob, ob.select_get()) for ob in vl_objs]
    prev_vis = [(ob, ob.hide_get(), ob.hide_viewport, ob.hide_render, ob.hide_select) for ob in all_objs]
    try:
        supported = tuple(op.get_rna_type().properties.keys())
        kw = build_export_kwargs(usd_path, robot_name, supported)
        for ob in targets:
            if ob.hide_get():
                ob.hide_set(False)
            if ob.hide_viewport:
                ob.hide_viewport = False
            if ob.hide_select:
                ob.hide_select = False
        for ob in vl_objs:
            ob.select_set(ob in target_set)
        vl.objects.active = targets[0]
        vl.update()
        usd_path.parent.mkdir(parents=True, exist_ok=True)
        usd_path.unlink(missing_ok=True)
        res = op(**kw)
    except (OSError, RuntimeError, TypeError, ValueError, AttributeError) as e:
        usd_path.unlink(missing_ok=True)
        diags.error("E702", "isaac.export_usd", f"导出 OpenUSD 失败（{usd_path.name}）：{e}", _HINT)
        return False
    finally:
        for ob, h_get, h_vp, h_rnd, h_sel in prev_vis:
            ob.hide_set(h_get)
            ob.hide_viewport = h_vp
            ob.hide_render = h_rnd
            ob.hide_select = h_sel
        for ob, sel in prev_sel:
            ob.select_set(sel)
        vl.objects.active = prev_active
        vl.update()

    if res != {"FINISHED"}:
        usd_path.unlink(missing_ok=True)
        diags.error("E702", "isaac.export_usd", f"导出 OpenUSD 未完成（返回状态 {res!r}）：{usd_path.name}", _HINT)
        return False
    err = _verify_usdc_file(usd_path)
    if err is not None:
        usd_path.unlink(missing_ok=True)
        diags.error("E702", "isaac.export_usd", f"导出的 OpenUSD 文件校验未通过（{usd_path.name}）：{err}", _HINT)
        return False
    return True


def sync_from_preview(ctx: BuildContext, usd_path: Path, robot_name: str,
                      progress: Callable[[int, int, str], None] | None = None, step_total: int = 1) -> None:
    """在 preview 步骤保存 .blend 后按需导出或清理 <robot>.usdc。"""
    usd_path = Path(usd_path)
    if not export_usd_enabled(ctx):
        usd_path.unlink(missing_ok=True)
        return
    if progress is not None:
        progress(step_total, step_total, "预览：导出 OpenUSD (.usdc)")
    export_scene_usd(usd_path, robot_name, ctx.diags)

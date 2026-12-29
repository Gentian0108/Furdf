"""1.0.0 Blender 5 原生 OpenUSD (.usdc) 导出真实集成测试：
- 验证 [isaac] export_usd = true（无论 enabled 为 true 或 false）均在 preview 步骤导出合法二进制 PXR-USDC；
- 重新导入 .usdc（及 pxr.Usd 舞台元数据）核对 Z-up、metersPerUnit = 1.0、/robot_name 根 Prim、全部 link 与外观网格位姿/顶点数/材质，且 100% 剔除关节旋转弧箭头（joint_guide）与感应点球体（site_guide）；
- 验证 <robot>_preview.blend 与无 export_usd 时完全一致，且切换开关、删除 .usdc 文件时 preview 指纹与输出追踪精确触发重跑与清理。
"""
from __future__ import annotations

import json
from pathlib import Path

import pytest

from fakes.scenes import library
from furdf.core import urdf
from helpers.blender_run import run_furdf, run_in_blender

INSPECT_BLEND_AND_USD = r"""
import bpy
from pathlib import Path

blend_path, usd_path, urdf_path = Path(ARGS[0]), Path(ARGS[1]), Path(ARGS[2])

# 1) 打开保存好的 preview.blend，记录全部物体（含辅助箭头和感应球体）及世界位姿
bpy.ops.wm.open_mainfile(filepath=str(blend_path), use_scripts=False)
blend_info = {"links": {}, "joints": {}, "guides": [], "site_guides": [], "meshes": {}}
for o in bpy.data.objects:
    kind = o.get("furdf_kind")
    name = o.get("furdf_name")
    wt = [round(float(c), 6) for c in o.evaluated_get(bpy.context.evaluated_depsgraph_get()).matrix_world.translation]
    if kind == "link":
        blend_info["links"][name] = {"parent": o.parent["furdf_name"] if o.parent else None, "wt": wt,
                                     "locks": [list(o.lock_location), list(o.lock_rotation), list(o.lock_scale)]}
    elif kind == "joint":
        blend_info["joints"][name] = {"dof": o["furdf_dof"], "wt": wt}
    elif kind == "joint_guide":
        blend_info["guides"].append({"name": o.name, "flags": [o.hide_render, o.hide_select, o.show_in_front]})
    elif kind == "site_guide":
        blend_info["site_guides"].append({"name": o.name, "flags": [o.hide_render, o.hide_select, o.show_in_front]})
    elif kind == "mesh":
        blend_info["meshes"][name] = {
            "verts": len(o.data.vertices),
            "polys": len(o.data.polygons),
            "mats": len(o.data.materials),
            "wt": wt,
        }

# 2) 若 Blender 内置 pxr，直接读取 USD 二进制舞台元数据与 Prim 树
pxr_info = None
try:
    from pxr import Usd, UsdGeom
    stage = Usd.Stage.Open(str(usd_path))
    default_prim = stage.GetDefaultPrim()
    pxr_info = {
        "up_axis": str(UsdGeom.GetStageUpAxis(stage)),
        "meters_per_unit": float(UsdGeom.GetStageMetersPerUnit(stage)),
        "default_prim": str(default_prim.GetPath()) if default_prim and default_prim.IsValid() else "",
        "prims": [(str(p.GetPath()), str(p.GetTypeName())) for p in stage.Traverse()],
    }
except ImportError:
    pass

# 3) 在全新空场景里用 Blender 原生 wm.usd_import 导回 .usdc，验证网格、层级与世界坐标，且无任何 *_guide 辅助体
bpy.ops.wm.read_factory_settings(use_empty=True)
imp_props = set(bpy.ops.wm.usd_import.get_rna_type().properties.keys())
imp_kw = {"filepath": str(usd_path)}
if "merge_parent_xform" in imp_props:
    imp_kw["merge_parent_xform"] = False
bpy.ops.wm.usd_import(**imp_kw)
bpy.context.view_layer.update()

imported_names = sorted(o.name for o in bpy.data.objects)
imported_meshes = []
imported_empties = {}
for o in bpy.data.objects:
    wt = [round(float(c), 6) for c in o.evaluated_get(bpy.context.evaluated_depsgraph_get()).matrix_world.translation]
    if o.type == "MESH":
        imported_meshes.append({
            "name": o.name,
            "parent": o.parent.name if o.parent else None,
            "verts": len(o.data.vertices),
            "polys": len(o.data.polygons),
            "mats": len(o.data.materials),
            "wt": wt,
        })
    else:
        imported_empties[o.name] = {"parent": o.parent.name if o.parent else None, "wt": wt}

emit({
    "blend": blend_info,
    "pxr": pxr_info,
    "imported_names": imported_names,
    "imported_meshes": imported_meshes,
    "imported_empties": imported_empties,
})
"""


@pytest.mark.blender
def test_blender_usd_export_hierarchy_gizmo_exclusion_and_intact_blend(tmp_path: Path):
    # 对照组 A：不开启 export_usd（含 [[site]] 感应点球体 + 关节弧形箭头辅助体）
    work_a = tmp_path / "plain"
    work_a.mkdir()
    cfg_a = library.write_work("gripper", work_a)
    site_block = '\n[[site]]\nname = "tip_touch"\nparent = "finger_left"\nkind = "touch"\nradius_mm = 12\norigin = { feature = "point", xyz_mm = [0, 0, 10] }\n'
    cfg_a.write_text(cfg_a.read_text(encoding="utf-8") + site_block, encoding="utf-8")
    r_a = run_furdf("build", "--config", str(cfg_a), "--until", "preview")
    assert r_a.returncode == 0, r_a.stdout[-3000:]
    assert not (work_a / "gripper.usdc").exists()

    # 实验组 B：仅写 [isaac] export_usd = true（enabled 保持默认 false），并跑完整构建（含 fk_check、render、report）
    work_b = tmp_path / "with_usd"
    work_b.mkdir()
    cfg_b = library.write_work("gripper", work_b)
    cfg_b.write_text(cfg_b.read_text(encoding="utf-8") + site_block + "\n[isaac]\nexport_usd = true\n", encoding="utf-8")
    r_b = run_furdf("build", "--config", str(cfg_b))
    assert r_b.returncode == 0, r_b.stdout[-3000:]

    usdc = work_b / "gripper.usdc"
    blend_b = work_b / "gripper_preview.blend"
    urdf_b = work_b / "gripper.urdf"
    assert usdc.is_file() and usdc.stat().st_size > 128
    assert usdc.read_bytes()[:8] == b"PXR-USDC"
    assert not (work_b / "gripper_isaac_lab.py").exists()  # enabled = false 时不生成 Isaac Lab 脚本
    rep_b = json.loads((work_b / "report.json").read_text(encoding="utf-8"))
    assert rep_b["ok"] is True and (work_b / "renders" / "overview.png").is_file()

    doc = urdf.read_urdf(urdf_b)
    insp_b = run_in_blender(INSPECT_BLEND_AND_USD, str(blend_b), str(usdc), str(urdf_b))
    # 同时核对对照组 A 的 preview.blend 内部结构与实验组 B 完全一致（辅助体、驱动器锁、网格与坐标毫发无损）
    insp_a = run_in_blender(INSPECT_BLEND_AND_USD, str(work_a / "gripper_preview.blend"), str(usdc), str(work_a / "gripper.urdf"))
    assert insp_b["blend"] == insp_a["blend"]
    assert len(insp_b["blend"]["guides"]) >= 2
    assert len(insp_b["blend"]["site_guides"]) == 1

    # 核对 USD 舞台元数据（Z-up、1.0 米制、/gripper 根 Prim）与零辅助体污染
    if insp_b["pxr"] is not None:
        assert insp_b["pxr"]["up_axis"] == "Z"
        assert insp_b["pxr"]["meters_per_unit"] == pytest.approx(1.0)
        assert insp_b["pxr"]["default_prim"] == "/gripper"
        prim_paths = [p for p, _ in insp_b["pxr"]["prims"]]
        assert not any("_guide" in p for p in prim_paths), prim_paths

    assert not any("guide" in n for n in insp_b["imported_names"]), insp_b["imported_names"]
    assert len(insp_b["imported_meshes"]) == len(doc.visuals) == len(insp_b["blend"]["meshes"])
    want_mesh_sigs = sorted((v["verts"], v["polys"], tuple(v["wt"])) for v in insp_b["blend"]["meshes"].values())
    got_mesh_sigs = sorted((m["verts"], m["polys"], tuple(m["wt"])) for m in insp_b["imported_meshes"])
    assert got_mesh_sigs == want_mesh_sigs
    assert all(m["mats"] >= 1 for m in insp_b["imported_meshes"])
    for lk_name, lk_data in insp_b["blend"]["links"].items():
        assert lk_name in insp_b["imported_empties"], lk_name
        assert insp_b["imported_empties"][lk_name]["wt"] == pytest.approx(lk_data["wt"], abs=1e-4)


@pytest.mark.blender
def test_blender_usd_export_fingerprint_toggle_delete_rebuild_and_digit_robot_name(tmp_path: Path):
    work = tmp_path / "inc"
    work.mkdir()
    cfg = library.write_work("arm3", work)
    # 机器人名以数字开头（"100_arm"）也能规范化为合法 USD 根 Prim "/_100_arm"
    base_text = cfg.read_text(encoding="utf-8").replace('name = "arm3"', 'name = "100_arm"', 1)
    cfg.write_text(base_text, encoding="utf-8")

    # 1) 初始 export_usd 未开：无 .usdc
    assert run_furdf("build", "--config", str(cfg), "--until", "preview").returncode == 0
    usdc = work / "100_arm.usdc"
    dae0 = work / "meshes" / "base_link.dae"
    dae_mtime = dae0.stat().st_mtime_ns
    assert not usdc.exists()

    # 2) 开启 [isaac] enabled = true, export_usd = true：mesh 步骤跳过，preview 步骤因指纹变化重跑并写出 100_arm.usdc
    cfg.write_text(base_text + "\n[isaac]\nenabled = true\nexport_usd = true\n", encoding="utf-8")
    r_on = run_furdf("build", "--config", str(cfg), "--until", "preview")
    assert r_on.returncode == 0, r_on.stdout[-3000:]
    assert dae0.stat().st_mtime_ns == dae_mtime  # mesh 未重跑
    assert usdc.is_file() and usdc.read_bytes()[:8] == b"PXR-USDC"
    usd_mtime1 = usdc.stat().st_mtime_ns

    # 核对数字开头机器人名的根 Prim 被规范化为 /_100_arm
    insp = run_in_blender(INSPECT_BLEND_AND_USD, str(work / "100_arm_preview.blend"), str(usdc), str(work / "100_arm.urdf"))
    if insp["pxr"] is not None:
        assert insp["pxr"]["default_prim"] == "/_100_arm"

    # 3) 输入与文件皆未变：preview 跳过，usdc 不重写
    assert run_furdf("build", "--config", str(cfg), "--until", "preview").returncode == 0
    assert usdc.stat().st_mtime_ns == usd_mtime1

    # 4) 手动删掉 100_arm.usdc：_preview_outputs 检测到缺失，自动重跑 preview 补回 100_arm.usdc
    usdc.unlink()
    assert run_furdf("build", "--config", str(cfg), "--until", "preview").returncode == 0
    assert usdc.is_file() and usdc.read_bytes()[:8] == b"PXR-USDC"

    # 5) 关回 export_usd = false：preview 重跑并清理旧的 100_arm.usdc
    cfg.write_text(base_text + "\n[isaac]\nenabled = true\nexport_usd = false\n", encoding="utf-8")
    assert run_furdf("build", "--config", str(cfg), "--until", "preview").returncode == 0
    assert not usdc.exists()

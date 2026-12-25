from __future__ import annotations

from pathlib import Path

import pytest

from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import meshfmt, meshplan, model, urdf
from helpers.blender_run import run_furdf, run_in_blender


def _write_two_link_cad_work(work_dir: Path) -> Path:
    """两连杆测试台：
    - base_link 含 3 个零件：黑色底板、鲜红装饰块、鲜蓝护盖（测同一 link 内多材质 COLLADA + .blend 逐面材质）
    - arm_link 含 1 个零件：与底板相同的黑色（测两个相邻 link 都是黑铝时，appearance.png 保留真黑色，检查图用 PALETTE 区分）
    """
    work_dir = Path(work_dir)
    work_dir.mkdir(parents=True, exist_ok=True)
    b = SceneBuilder("cad_rig")
    c_plate = b.component("plate", [box((160, 120, 20))])
    c_red = b.component("accent_red", [box((60, 50, 30))])
    c_blue = b.component("cover_blue", [box((60, 50, 30))])
    c_pin = b.component("pin", [cyl(8, 30, axis="z")])
    c_arm = b.component("arm_bar", [box((140, 60, 24))])

    b.place(c_plate, xyz=(0, 0, 10), index=1)
    b.place(c_red, xyz=(-35, -30, 35), index=1)
    b.place(c_blue, xyz=(-35, 30, 35), index=1)
    b.place(c_pin, xyz=(55, 0, 25), index=1)
    b.place(c_arm, xyz=(110, 0, 45), index=1)
    b.write_cache(work_dir / "cache")

    cfg = work_dir / "cad_rig.toml"
    cfg.write_text(
        """[robot]
name = "cad_rig"
front = "+X"
up = "+Z"
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["plate", "accent_red", "cover_blue", "pin"]
[[link]]
name = "arm_link"
parts = ["arm_bar"]
[[joint]]
name = "arm_joint"
type = "revolute"
parent = "base_link"
child = "arm_link"
axis = { feature = "largest_cylinder", part = "pin", direction = "up" }
limit = { lower_deg = -90, upper_deg = 90 }
""",
        encoding="utf-8",
    )
    return cfg


BLENDER_CAD_COLOR_FLOW = r"""
import bpy
import numpy as np
from pathlib import Path
from furdf.blender import compat, fk_check, link_meshes, overlap, preview, render
from furdf.core import meshfmt, meshplan, model, urdf
from furdf.core.diag import Diagnostics

work = Path(ARGS[0])
mode = ARGS[1]  # "cad" | "links" | "user_color"

plan = model.load_plan(work / "cache" / "build" / "plan.json")
robot = model.load_model(work / "cache" / "build" / "model.json")
diags = Diagnostics()
manifest = meshplan.load_manifest(work / "cache" / "meshes", diags)
assert manifest is not None and not diags.has_errors

BLACK = (0.10, 0.10, 0.12, 1.0)
RED = (0.92, 0.10, 0.10, 1.0)
BLUE = (0.10, 0.22, 0.92, 1.0)
GREEN_USER = (0.15, 0.82, 0.20, 1.0)

part_colors = {
    "plate:1": BLACK,
    "pin:1": BLACK,
    "accent_red:1": RED,
    "cover_blue:1": BLUE,
    "arm_bar:1": BLACK,
}

for refs in plan.meshes.values():
    for r in refs:
        r.color = part_colors[r.instance_path[0]]
for refs in robot.plan.meshes.values():
    for r in refs:
        r.color = part_colors[r.instance_path[0]]

plan.visual_colors = "links" if mode == "links" else "cad"
robot.plan.visual_colors = plan.visual_colors

if mode == "user_color":
    for k in (*plan.links, *robot.plan.links, *robot.links):
        if k.name == "base_link":
            k.color = GREEN_USER
            k.user_color = True

out_dir = work / f"out_{mode}"
out_dir.mkdir(parents=True, exist_ok=True)
urdf_path = out_dir / "cad_rig.urdf"
urdf_path.write_text((work / "cad_rig.urdf").read_text(encoding="utf-8"), encoding="utf-8")

d_mesh = Diagnostics()
stats = link_meshes.build_link_meshes(
    plan, manifest, work / "cache" / "meshes", work / "cache" / "decimated", out_dir,
    lambda *_: None, d_mesh, out_dir / "mesh_stats.json"
)
assert not d_mesh.has_errors and stats["links"]

doc = urdf.read_urdf(urdf_path)
info = preview.build_scene(doc, out_dir / "meshes")
blend_path = out_dir / "cad_rig_preview.blend"
compat.save_blend(blend_path)

# 重新打开 .blend，验证存盘后的材质槽与逐面 material_index
compat.reset_scene()
compat.open_blend(blend_path)
info = preview.scan_scene()

fk_res = fk_check.check(robot, doc, info, out_dir / "meshes")
tris = overlap.link_triangles(robot, out_dir / "meshes")
ov = overlap.find_overlaps(tris, {frozenset(("base_link", "arm_link"))})

poses = dict(fk_check.sample_poses(robot.joints))
moved = fk_check._to_urdf_units(robot, poses["a"])
has_cad, lcolors = render._plan_cad_and_link_colors(robot, info)
written = render.render_all(info, out_dir / "renders", moved, has_cad_colors=has_cad, link_colors=lcolors)

# 检查 render_all 结束后（finally 恢复之后）场景里的材质与多边形 material_index 完好无损，且无残留临时材质
after_meshes = {}
for ob, lname in info.meshes:
    mats = [tuple(round(float(c), 4) for c in m.diffuse_color) for m in ob.data.materials]
    counts = {}
    for poly in ob.data.polygons:
        counts[int(poly.material_index)] = counts.get(int(poly.material_index), 0) + 1
    after_meshes[lname] = {"materials": mats, "poly_counts": counts}

leaked = [m.name for m in bpy.data.materials if m.name.startswith("furdf_check_")]

# 读取渲染图色彩统计
img_stats = {}
for p in sorted((out_dir / "renders").glob("*.png")):
    img = bpy.data.images.load(str(p))
    w, h = img.size
    px = np.empty(w * h * img.channels, dtype=np.float32)
    img.pixels.foreach_get(px)
    px = px.reshape(h, w, img.channels)[:, :, :3]
    bg = px[0, 0]
    fg = np.abs(px - bg).max(axis=2) > 0.03
    r, g, b = px[:, :, 0], px[:, :, 1], px[:, :, 2]
    is_red = fg & (r > 1.8 * g) & (r > 1.8 * b)
    is_blue = fg & (b > 1.8 * r) & (b > 1.5 * g)
    is_purple = fg & (b > 1.25 * g) & (r > 1.05 * g) & (b > 1.15 * r)
    is_green = fg & (g > 1.6 * r) & (g > 1.6 * b)
    neutral = fg & ~(is_red | is_blue | is_purple | is_green)
    img_stats[p.name] = {
        "fg_pixels": int(fg.sum()),
        "vivid_red": int(is_red.sum()),
        "vivid_blue": int(is_blue.sum()),
        "vivid_purple": int(is_purple.sum()),
        "vivid_green": int(is_green.sum()),
        "neutral_pixels": int(neutral.sum()),
        "neutral_luma": float(px[neutral].mean()) if int(neutral.sum()) else 0.0,
    }

emit({
    "has_cad": has_cad,
    "written": sorted(p.name for p in written),
    "fk_ok": fk_res["ok"],
    "tri_counts": {k: len(v[1]) for k, v in tris.items()},
    "overlaps": ov,
    "after_meshes": after_meshes,
    "leaked": leaked,
    "img_stats": img_stats,
})
"""


def _text_chunks(path: Path) -> list[str]:
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    keys, i = [], 8
    while i < len(data):
        n, kind = int.from_bytes(data[i:i + 4], "big"), data[i + 4:i + 8]
        if kind in (b"tEXt", b"zTXt", b"iTXt"):
            keys.append(data[i + 8:i + 8 + n].split(b"\0", 1)[0].decode("latin-1"))
        i += 12 + n
    return keys


def test_multi_material_cad_colors_in_dae_blend_and_renders(tmp_path):
    cfg = _write_two_link_cad_work(tmp_path)
    r = run_furdf("build", "--config", str(cfg), "--until", "urdf")
    assert r.returncode == 0, r.stdout[-3000:]

    # 1. 默认 visual_colors = "cad"：多材质 DAE + 真彩色 .blend + appearance.png + PALETTE 检查图 + 材质完整恢复
    res_cad = run_in_blender(BLENDER_CAD_COLOR_FLOW, str(tmp_path), "cad")
    assert res_cad["has_cad"] is True
    assert res_cad["fk_ok"] is True
    assert res_cad["leaked"] == []
    assert res_cad["written"] == ["appearance.png", "front.png", "left.png", "moved.png", "overview.png", "top.png"]

    base_groups = meshfmt.dae_material_groups(tmp_path / "out_cad" / "meshes" / "base_link.dae")
    arm_groups = meshfmt.dae_material_groups(tmp_path / "out_cad" / "meshes" / "arm_link.dae")
    assert [g[0] for g in base_groups] == [(0.1, 0.1, 0.12, 1.0), (0.92, 0.1, 0.1, 1.0), (0.1, 0.22, 0.92, 1.0)]
    assert [g[0] for g in arm_groups] == [(0.1, 0.1, 0.12, 1.0)]
    assert res_cad["tri_counts"]["base_link"] == base_groups[-1][1].stop
    assert res_cad["tri_counts"]["arm_link"] == arm_groups[-1][1].stop

    # render_all 结束后，base_link 的 3 个材质槽和每个槽的多边形计数都完整恢复
    base_after = res_cad["after_meshes"]["base_link"]
    assert base_after["materials"] == [[0.1, 0.1, 0.12, 1.0], [0.92, 0.1, 0.1, 1.0], [0.1, 0.22, 0.92, 1.0]]
    assert set(base_after["poly_counts"].keys()) == {"0", "1", "2"}
    assert all(cnt > 0 for cnt in base_after["poly_counts"].values())
    assert res_cad["after_meshes"]["arm_link"]["materials"] == [[0.1, 0.1, 0.12, 1.0]]

    # appearance.png 显示真实红/蓝/黑 CAD 零件色（且没有 PALETTE 紫色）；overview.png 与 moved.png 切换为 PALETTE[0] 灰 + PALETTE[1] 紫以清晰区分相邻黑铝连杆
    app_im = res_cad["img_stats"]["appearance.png"]
    ov_im = res_cad["img_stats"]["overview.png"]
    mv_im = res_cad["img_stats"]["moved.png"]
    assert app_im["vivid_red"] > 10000 and app_im["vivid_blue"] > 10000 and app_im["neutral_pixels"] > 10000
    assert app_im["vivid_purple"] < 1000
    assert ov_im["vivid_red"] == 0 and ov_im["vivid_blue"] == 0
    assert ov_im["vivid_purple"] > 20000 and mv_im["vivid_purple"] > 20000
    assert ov_im["neutral_luma"] > 1.3 * app_im["neutral_luma"]

    for name in res_cad["written"]:
        assert _text_chunks(tmp_path / "out_cad" / "renders" / name) == []

    # 2. visual_colors = "links"：全部输出单材质 PALETTE 颜色，不拍 appearance.png
    res_links = run_in_blender(BLENDER_CAD_COLOR_FLOW, str(tmp_path), "links")
    assert res_links["has_cad"] is False
    assert res_links["written"] == ["front.png", "left.png", "moved.png", "overview.png", "top.png"]
    assert len(meshfmt.dae_material_groups(tmp_path / "out_links" / "meshes" / "base_link.dae")) == 1
    assert meshfmt.dae_material_groups(tmp_path / "out_links" / "meshes" / "base_link.dae")[0][0] == pytest.approx(meshplan.PALETTE[0] + (1.0,))
    assert meshfmt.dae_material_groups(tmp_path / "out_links" / "meshes" / "arm_link.dae")[0][0] == pytest.approx(meshplan.PALETTE[1] + (1.0,))

    # 3. user_color = True 覆盖单个 link：base_link 用用户指定的绿色单材质，arm_link 仍保持黑铝 CAD 色（检查图里切到更亮的 PALETTE[0] 灰）
    res_user = run_in_blender(BLENDER_CAD_COLOR_FLOW, str(tmp_path), "user_color")
    assert res_user["has_cad"] is True
    assert res_user["written"] == ["appearance.png", "front.png", "left.png", "moved.png", "overview.png", "top.png"]
    assert [g[0] for g in meshfmt.dae_material_groups(tmp_path / "out_user_color" / "meshes" / "base_link.dae")] == [(0.15, 0.82, 0.2, 1.0)]
    assert [g[0] for g in meshfmt.dae_material_groups(tmp_path / "out_user_color" / "meshes" / "arm_link.dae")] == [(0.1, 0.1, 0.12, 1.0)]
    assert res_user["img_stats"]["appearance.png"]["vivid_green"] > 10000
    assert res_user["img_stats"]["overview.png"]["vivid_green"] > 10000
    assert res_user["img_stats"]["overview.png"]["neutral_luma"] > 1.3 * res_user["img_stats"]["appearance.png"]["neutral_luma"]


def test_direct_render_all_auto_detects_cad_colors_and_cleans_stale_appearance(tmp_path):
    cfg = _write_two_link_cad_work(tmp_path)
    assert run_furdf("build", "--config", str(cfg), "--until", "urdf").returncode == 0
    run_in_blender(BLENDER_CAD_COLOR_FLOW, str(tmp_path), "cad")

    direct_out = run_in_blender(
        r"""
import bpy
from pathlib import Path
from furdf.blender import preview, render
from furdf.core import urdf

work = Path(ARGS[0])
doc = urdf.read_urdf(work / "out_cad" / "cad_rig.urdf")
info = preview.build_scene(doc, work / "out_cad" / "meshes")
rdir = work / "direct_renders"
# 不传 has_cad_colors / link_colors：自动识别多材质并拍 appearance.png + 四张检查图
first = sorted(p.name for p in render.render_all(info, rdir, None))
# 切到无 CAD 色模式重拍：旧的 appearance.png 自动被清理
second = sorted(p.name for p in render.render_all(info, rdir, None, has_cad_colors=False))
left_on_disk = sorted(p.name for p in rdir.glob("*.png"))
emit({"first": first, "second": second, "left_on_disk": left_on_disk})
""",
        str(tmp_path),
    )
    assert direct_out["first"] == ["appearance.png", "front.png", "left.png", "overview.png", "top.png"]
    assert direct_out["second"] == ["front.png", "left.png", "overview.png", "top.png"]
    assert direct_out["left_on_disk"] == ["front.png", "left.png", "overview.png", "top.png"]


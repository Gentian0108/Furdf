"""关节正向（+）3D 指示箭头的几何方向、可视属性与渲染/自查兼容性测试。"""
from __future__ import annotations

import json

import pytest

from fakes.scenes.extra import write_extra
from helpers.blender_run import run_furdf, run_in_blender
from helpers.build import REPO

VERIFY_SKEWED_GUIDES = r"""
import math
from pathlib import Path
import bpy
import numpy as np
from mathutils import Euler, Matrix, Vector
from furdf.blender import compat, preview
from furdf.core import meshfmt, urdf

work = Path(ARGS[0])
meshes_dir = work / "meshes"
meshes_dir.mkdir(parents=True, exist_ok=True)

# 写一个小立方体 DAE 供部分连杆挂视觉网格（200 mm 量级臂展）
verts = [
    (-0.04, -0.03, -0.02), (0.04, -0.03, -0.02), (0.04, 0.03, -0.02), (-0.04, 0.03, -0.02),
    (-0.04, -0.03,  0.02), (0.04, -0.03,  0.02), (0.04, 0.03,  0.02), (-0.04, 0.03,  0.02),
]
tris = [
    (0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7),
    (0, 1, 5), (0, 5, 4), (2, 3, 7), (2, 7, 6),
    (1, 2, 6), (1, 6, 5), (3, 0, 4), (3, 4, 7),
]
norms = [(0.0, 0.0, 1.0)] * 8
t_pairs = [((a, a), (b, b), (c, c)) for a, b, c in tris]
with meshfmt.DaeWriter(meshes_dir / "block.dae", (0.35, 0.36, 0.38, 1.0), 1.0) as w:
    w.add(verts, norms, t_pairs)
    w.close()

# 构造包含 revolute / continuous / prismatic / fixed 及任意三维斜轴（含 +Z、-Z、[0,-1,0]、[1,1,1]、[1,-2,0.5]）与非零父级 rpy 的 URDF
urdf_xml = '''<?xml version="1.0" encoding="utf-8"?>
<robot name="arrow_rig">
  <link name="base_link">
    <visual><origin xyz="0 0 0" rpy="0 0 0"/><geometry><mesh filename="meshes/block.dae"/></geometry></visual>
  </link>
  <link name="mount_fixed_link"/>
  <link name="rev_plus_z_link"/>
  <link name="rev_neg_z_link"/>
  <link name="rev_neg_y_link"/>
  <link name="cont_diag_link"/>
  <link name="rev_skew_link">
    <visual><origin xyz="0.05 0 0" rpy="0 0 0"/><geometry><mesh filename="meshes/block.dae"/></geometry></visual>
  </link>
  <link name="tip_fixed_link"/>
  <link name="pris_neg_z_link"/>
  <link name="pris_neg_y_link"/>
  <link name="pris_diag_link"/>
  <link name="pris_skew_link">
    <visual><origin xyz="0 0.08 0.06" rpy="0 0 0"/><geometry><mesh filename="meshes/block.dae"/></geometry></visual>
  </link>

  <joint name="mount_fixed" type="fixed">
    <parent link="base_link"/><child link="mount_fixed_link"/>
    <origin xyz="0.10 -0.05 0.08" rpy="0.35 -0.42 0.71"/>
  </joint>
  <joint name="rev_plus_z" type="revolute">
    <parent link="mount_fixed_link"/><child link="rev_plus_z_link"/>
    <origin xyz="0.05 0.02 0.03" rpy="0.20 -0.15 0.40"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.5" upper="1.5" effort="10" velocity="2"/>
  </joint>
  <joint name="rev_neg_z" type="revolute">
    <parent link="rev_plus_z_link"/><child link="rev_neg_z_link"/>
    <origin xyz="0.06 -0.03 0.04" rpy="-0.30 0.50 -0.25"/>
    <axis xyz="0 0 -1"/>
    <limit lower="-1.5" upper="1.5" effort="10" velocity="2"/>
  </joint>
  <joint name="rev_neg_y" type="revolute">
    <parent link="rev_neg_z_link"/><child link="rev_neg_y_link"/>
    <origin xyz="-0.04 0.07 0.02" rpy="0.45 0.10 -0.60"/>
    <axis xyz="0 -1 0"/>
    <limit lower="-1.5" upper="1.5" effort="10" velocity="2"/>
  </joint>
  <joint name="cont_diag" type="continuous">
    <parent link="rev_neg_y_link"/><child link="cont_diag_link"/>
    <origin xyz="0.03 0.05 0.06" rpy="-0.25 -0.35 0.80"/>
    <axis xyz="0.577350269 0.577350269 0.577350269"/>
  </joint>
  <joint name="rev_skew" type="revolute">
    <parent link="cont_diag_link"/><child link="rev_skew_link"/>
    <origin xyz="0.02 -0.06 0.05" rpy="0.60 -0.20 0.15"/>
    <axis xyz="0.436435780 -0.872871561 0.218217890"/>
    <limit lower="-2.0" upper="2.0" effort="10" velocity="2"/>
  </joint>
  <joint name="tip_fixed" type="fixed">
    <parent link="rev_skew_link"/><child link="tip_fixed_link"/>
    <origin xyz="0.04 0 0.02" rpy="0 0 0"/>
  </joint>

  <joint name="pris_neg_z" type="prismatic">
    <parent link="mount_fixed_link"/><child link="pris_neg_z_link"/>
    <origin xyz="-0.08 0.04 0.05" rpy="0.25 -0.55 0.30"/>
    <axis xyz="0 0 -1"/>
    <limit lower="-0.05" upper="0.05" effort="20" velocity="0.5"/>
  </joint>
  <joint name="pris_neg_y" type="prismatic">
    <parent link="base_link"/><child link="pris_neg_y_link"/>
    <origin xyz="0.0 -0.10 0.04" rpy="-0.40 0.20 0.50"/>
    <axis xyz="0 -1 0"/>
    <limit lower="0.0" upper="0.08" effort="20" velocity="0.5"/>
  </joint>
  <joint name="pris_diag" type="prismatic">
    <parent link="pris_neg_y_link"/><child link="pris_diag_link"/>
    <origin xyz="0.03 0.02 0.05" rpy="0.15 0.35 -0.45"/>
    <axis xyz="0.577350269 0.577350269 0.577350269"/>
    <limit lower="-0.04" upper="0.04" effort="20" velocity="0.5"/>
  </joint>
  <joint name="pris_skew" type="prismatic">
    <parent link="pris_diag_link"/><child link="pris_skew_link"/>
    <origin xyz="-0.03 0.05 0.04" rpy="-0.50 0.25 0.65"/>
    <axis xyz="0.436435780 -0.872871561 0.218217890"/>
    <limit lower="-0.04" upper="0.06" effort="20" velocity="0.5"/>
  </joint>
</robot>
'''
urdf_path = work / "arrow_rig.urdf"
urdf_path.write_text(urdf_xml, encoding="utf-8")
doc = urdf.read_urdf(urdf_path)

built = preview.build_scene(doc, meshes_dir)
blend_path = work / "arrow_rig_preview.blend"
compat.save_blend(blend_path)

# 重置后从 .blend 重新打开并 scan_scene，验证持久化与 scan_scene 过滤
compat.reset_scene()
compat.open_blend(blend_path)
info = preview.scan_scene()

guides = [o for o in bpy.context.scene.objects if o.get("furdf_kind") == "joint_guide"]
guide_by_name = {o["furdf_name"]: o for o in guides}

deps = bpy.context.evaluated_depsgraph_get()


def eval_world_verts(ob) -> np.ndarray:
    eob = ob.evaluated_get(deps)
    M = np.array(eob.matrix_world, dtype=np.float64)
    n = len(eob.data.vertices)
    co = np.empty(n * 3, dtype=np.float32)
    eob.data.vertices.foreach_get("co", co)
    P = co.reshape(-1, 3).astype(np.float64)
    return P @ M[:3, :3].T + M[:3, 3]


rot_checks = {}
trans_checks = {}

for j in doc.joints:
    if j.type == "fixed":
        assert j.name not in guide_by_name
        continue
    g = guide_by_name[j.name]
    # 独立从父 link 世界矩阵 + URDF origin + URDF axis 推算关节世界原点和世界正轴（不依赖 joint empty 自身矩阵）
    Mp = preview.world_matrix(info.links[j.parent])
    J_world = Mp @ Matrix.Translation(j.xyz) @ Euler(j.rpy, "XYZ").to_matrix().to_4x4()
    origin_w = np.array(J_world.translation, dtype=np.float64)
    axis_local = Vector(j.axis).normalized()
    axis_w = np.array((J_world.to_3x3() @ axis_local).normalized(), dtype=np.float64)

    Vw = eval_world_verts(g)
    rel = Vw - origin_w
    mat_rgba = [round(float(c), 3) for c in g.data.materials[0].diffuse_color]
    flags = [bool(g.hide_render), bool(g.hide_select), bool(g.show_in_front)]
    locks = [list(g.lock_location), list(g.lock_rotation), list(g.lock_scale)]

    if g["furdf_dof"] == "rot":
        sides = preview._TUBE_SIDES
        segs = preview._ARC_SEGS
        n_ring_verts = (segs + 1) * sides
        rings = rel[:n_ring_verts].reshape(segs + 1, sides, 3).mean(axis=1)
        radii = np.linalg.norm(rings, axis=1)
        r_mean = float(radii.mean())
        # 所有圆弧环中心严格落在垂直于世界转轴的平面上
        plane_err = float(np.abs(rings @ axis_w).max())
        # 逐段检验右手定则：(r × tangent) · world_axis > 0
        seg_rhs = []
        for k in range(segs):
            r_mid = 0.5 * (rings[k] + rings[k + 1])
            tang = rings[k + 1] - rings[k]
            seg_rhs.append(float(np.dot(np.cross(r_mid, tang), axis_w)))
        # 圆锥箭头底面中心 -> 锥尖：严格指向 +θ 切向
        cone_base = rel[n_ring_verts + 1 : n_ring_verts + 1 + sides].mean(axis=0)
        cone_tip = rel[n_ring_verts + 1 + sides]
        cone_vec = cone_tip - cone_base
        cone_rhs = float(np.dot(np.cross(cone_base, cone_vec), axis_w))
        cone_radial_dot = float(abs(np.dot(cone_base / np.linalg.norm(cone_base), cone_vec / np.linalg.norm(cone_vec))))
        cone_axial_dot = float(abs(np.dot(axis_w, cone_vec / np.linalg.norm(cone_vec))))
        # '+' 号顶点存在且位于锥尖前方的圆弧平面内
        plus_verts = rel[n_ring_verts + 1 + sides + 2 :]
        plus_center = plus_verts.mean(axis=0)
        plus_rhs = float(np.dot(np.cross(cone_base, plus_center - cone_base), axis_w))

        # 实测关节给正值 +dq 时，子连杆上的参考点世界位移与圆弧起始切向完全同向
        dq = 0.05
        p_test_local = rings[0]
        child_ob = info.links[j.child]
        M_child0 = np.array(preview.world_matrix(child_ob), dtype=np.float64)
        # 把测试点换到子连杆局部坐标，转动关节 +dq 后看世界位移
        inv_c0 = np.linalg.inv(M_child0)
        p_world0 = origin_w + p_test_local
        p_in_child = (inv_c0[:3, :3] @ p_world0) + inv_c0[:3, 3]
        preview.set_joints(info, {j.name: dq})
        deps = bpy.context.evaluated_depsgraph_get()
        M_child1 = np.array(preview.world_matrix(child_ob), dtype=np.float64)
        p_world1 = (M_child1[:3, :3] @ p_in_child) + M_child1[:3, 3]
        preview.set_joints(info, {})
        deps = bpy.context.evaluated_depsgraph_get()
        actual_disp = p_world1 - p_world0
        start_tang = rings[1] - rings[0]
        motion_cos = float(np.dot(actual_disp, start_tang) / (np.linalg.norm(actual_disp) * np.linalg.norm(start_tang)))

        # 无索引纯点云几何校验：在右手正交基 (b1, b2, axis_w) 下按最大空隙展开角度，宽圆锥箭头与 '+' 号必在 +θ 端
        ref_v = np.array([1.0, 0.0, 0.0]) if abs(axis_w[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
        b1 = np.cross(axis_w, ref_v)
        b1 /= np.linalg.norm(b1)
        b2 = np.cross(axis_w, b1)                             # b1 × b2 == +axis_w（右手系）
        angs = np.mod(np.arctan2(rel @ b2, rel @ b1), 2.0 * math.pi)
        order = np.argsort(angs)
        sorted_angs = angs[order]
        gaps = np.diff(np.append(sorted_angs, sorted_angs[0] + 2.0 * math.pi))
        gap_idx = int(np.argmax(gaps))
        max_gap_deg = float(math.degrees(gaps[gap_idx]))
        start_ang = sorted_angs[(gap_idx + 1) % len(sorted_angs)]
        unwrapped = np.mod(angs - start_ang, 2.0 * math.pi)
        axial_abs = np.abs(rel @ axis_w)
        tail_thick = float(axial_abs[unwrapped < math.radians(30.0)].max())
        head_thick = float(axial_abs[unwrapped > math.radians(195.0)].max())

        rot_checks[j.name] = {
            "flags": flags,
            "locks": locks,
            "parent": g.parent.name if g.parent else None,
            "rgba": mat_rgba,
            "radius": r_mean,
            "radius_spread": float(radii.max() - radii.min()),
            "plane_err": plane_err,
            "min_seg_rhs": min(seg_rhs),
            "cone_rhs": cone_rhs,
            "cone_radial_dot": cone_radial_dot,
            "cone_axial_dot": cone_axial_dot,
            "plus_vert_count": int(len(plus_verts)),
            "plus_rhs": plus_rhs,
            "motion_cos": motion_cos,
            "max_gap_deg": max_gap_deg,
            "head_vs_tail_thick": head_thick / tail_thick,
        }
    else:
        sides = preview._TUBE_SIDES
        proj = rel @ axis_w
        perp = rel - np.outer(proj, axis_w)
        shaft0 = rel[:sides].mean(axis=0)
        shaft1 = rel[sides : 2 * sides].mean(axis=0)
        cone_tip = rel[2 * sides + 1 + sides]
        plus_verts = rel[2 * sides + 1 + sides + 2 :]
        plus_center = plus_verts.mean(axis=0)
        centroid = rel.mean(axis=0)

        # 实测关节给正位移 +dq 时，子连杆原点沿 +axis_w 移动
        dq = 0.02
        child_ob = info.links[j.child]
        p0 = np.array(preview.world_matrix(child_ob).translation, dtype=np.float64)
        preview.set_joints(info, {j.name: dq})
        deps = bpy.context.evaluated_depsgraph_get()
        p1 = np.array(preview.world_matrix(child_ob).translation, dtype=np.float64)
        preview.set_joints(info, {})
        deps = bpy.context.evaluated_depsgraph_get()
        disp = p1 - p0
        arrow_dir = cone_tip - shaft0
        motion_cos = float(np.dot(disp, arrow_dir) / (np.linalg.norm(disp) * np.linalg.norm(arrow_dir)))

        trans_checks[j.name] = {
            "flags": flags,
            "locks": locks,
            "parent": g.parent.name if g.parent else None,
            "rgba": mat_rgba,
            "min_proj": float(proj.min()),
            "max_proj": float(proj.max()),
            "centroid_proj": float(np.dot(centroid, axis_w)),
            "centroid_perp": float(np.linalg.norm(centroid - np.dot(centroid, axis_w) * axis_w)),
            "ordered_z": [
                float(np.dot(shaft0, axis_w)),
                float(np.dot(shaft1, axis_w)),
                float(np.dot(cone_tip, axis_w)),
                float(np.dot(plus_center, axis_w)),
            ],
            "cone_tip_perp": float(np.linalg.norm(cone_tip - np.dot(cone_tip, axis_w) * axis_w)),
            "plus_vert_count": int(len(plus_verts)),
            "max_perp_ratio": float(np.linalg.norm(perp, axis=1).max() / proj.max()),
            "motion_cos": motion_cos,
        }

emit({
    "built_counts": [len(built.links), len(built.joints), len(built.meshes)],
    "scan_counts": [len(info.links), len(info.joints), len(info.meshes)],
    "guide_names": sorted(guide_by_name),
    "rot": rot_checks,
    "trans": trans_checks,
})
"""

VERIFY_PIPELINE_AND_CLEAN_RENDERS = r"""
import bpy
import numpy as np
from pathlib import Path
from furdf.blender import compat, preview, render, steps
from furdf.core import model, pipeline
from furdf.core.diag import Diagnostics

work = Path(ARGS[0])
compat.open_blend(work / "hinge_preview.blend")
info = preview.scan_scene()
guides = [o for o in bpy.context.scene.objects if o.get("furdf_kind") == "joint_guide"]

# 把连杆材质改成中性灰，验证 render_all 不会把橙金色 / 青蓝色 guide 拍进任何 PNG，也不会误触发 appearance.png
gray = compat.new_material("neutral_test_gray", (0.45, 0.45, 0.47, 1.0))
for ob, _ in info.meshes:
    ob.data.materials.clear()
    ob.data.materials.append(gray)

rdir = work / "clean_renders"
written = render.render_all(info, rdir, {"arm_joint": 0.4, "slide_joint": 0.015}, has_cad_colors=False)

color_leaks = {}
for p in written:
    img = bpy.data.images.load(str(p))
    w, h = img.size
    px = np.empty(w * h * img.channels, dtype=np.float32)
    img.pixels.foreach_get(px)
    rgb = px.reshape(h, w, img.channels)[:, :, :3]
    r, g, b = rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2]
    # 橙金 (0.98, 0.55, 0.08) 或青蓝 (0.10, 0.72, 0.95) 都是高饱和彩色，而中性灰与白底的 max-min 极小
    vivid = ((np.maximum(np.maximum(r, g), b) - np.minimum(np.minimum(r, g), b)) > 0.12)
    color_leaks[p.name] = int(vivid.sum())

# 再验证 ensure_scene 从磁盘重载 .blend 时依然精确返回 links / joints / meshes（不含 joint_guide）
compat.reset_scene()
ctx = pipeline.BuildContext(
    config_path=work / "hinge.toml",
    work_dir=work,
    cache_dir=work / "cache",
    build_dir=work / "cache" / "build",
    output_dir=work,
    tool_dir=Path(ARGS[1]),
    diags=Diagnostics(),
    in_blender=True,
)
ensured = preview.ensure_scene(ctx)
reloaded_guides = [o for o in bpy.context.scene.objects if o.get("furdf_kind") == "joint_guide"]

emit({
    "scan_meshes": sorted(name for _, name in info.meshes),
    "guide_count": len(guides),
    "reloaded_guide_count": len(reloaded_guides),
    "ensured_counts": [len(ensured.links), len(ensured.joints), len(ensured.meshes)],
    "written": sorted(p.name for p in written),
    "color_leaks": color_leaks,
})
"""

VERIFY_ADAPTIVE_SCALE = r"""
from pathlib import Path
import bpy
import numpy as np
from furdf.blender import preview
from furdf.core import meshfmt, urdf

work = Path(ARGS[0])
mdir = work / "meshes"
mdir.mkdir(parents=True, exist_ok=True)


def write_box_dae(name: str, half_ext: float) -> None:
    s = half_ext
    v = [(-s, -s, -s), (s, -s, -s), (s, s, -s), (-s, s, -s), (-s, -s, s), (s, -s, s), (s, s, s), (-s, s, s)]
    t = [(0, 2, 1), (0, 3, 2), (4, 5, 6), (4, 6, 7), (0, 1, 5), (0, 5, 4),
         (2, 3, 7), (2, 7, 6), (1, 2, 6), (1, 6, 5), (3, 0, 4), (3, 4, 7)]
    n = [(0.0, 0.0, 1.0)] * 8
    tp = [((a, a), (b, b), (c, c)) for a, b, c in t]
    with meshfmt.DaeWriter(mdir / f"{name}.dae", (0.5, 0.5, 0.5, 1.0), 1.0) as w:
        w.add(v, n, tp)
        w.close()


def measure_rot_radius(urdf_text: str) -> float:
    p = work / "tmp.urdf"
    p.write_text(urdf_text, encoding="utf-8")
    preview.build_scene(urdf.read_urdf(p), mdir)
    g = next(o for o in bpy.context.scene.objects if o.get("furdf_kind") == "joint_guide")
    co = np.empty(len(g.data.vertices) * 3, dtype=np.float32)
    g.data.vertices.foreach_get("co", co)
    P = co.reshape(-1, 3).astype(np.float64)
    rings = P[: (preview._ARC_SEGS + 1) * preview._TUBE_SIDES].reshape(preview._ARC_SEGS + 1, preview._TUBE_SIDES, 3).mean(axis=1)
    return float(np.linalg.norm(rings, axis=1).mean())


write_box_dae("small", 0.05)   # 单块宽 0.10 m，对角线 ~0.173 m -> 下限 0.035 m
write_box_dae("mid", 0.20)     # 单块宽 0.40 m，对角线 ~0.693 m -> ~0.069 m
write_box_dae("huge", 1.00)    # 单块宽 2.00 m，对角线 ~3.46 m  -> 上限 0.120 m

tpl = '''<?xml version="1.0" encoding="utf-8"?>
<robot name="s">
  <link name="a">{vis}</link>
  <link name="b"/>
  <joint name="j" type="revolute">
    <parent link="a"/><child link="b"/><origin xyz="0 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="1" effort="1" velocity="1"/>
  </joint>
</robot>'''

r_empty = measure_rot_radius(tpl.format(vis=""))
r_small = measure_rot_radius(tpl.format(vis='<visual><geometry><mesh filename="meshes/small.dae"/></geometry></visual>'))
r_mid = measure_rot_radius(tpl.format(vis='<visual><geometry><mesh filename="meshes/mid.dae"/></geometry></visual>'))
r_huge = measure_rot_radius(tpl.format(vis='<visual><geometry><mesh filename="meshes/huge.dae"/></geometry></visual>'))

emit({"empty": r_empty, "small": r_small, "mid": r_mid, "huge": r_huge})
"""

LOCKED = [True, True, True]


def test_skewed_3d_axes_right_hand_rule_and_joint_guide_flags(tmp_path):
    out = run_in_blender(VERIFY_SKEWED_GUIDES, str(tmp_path))
    assert out["built_counts"] == [12, 9, 3]
    assert out["scan_counts"] == [12, 9, 3]                     # scan_scene 严格排除全部 joint_guide
    assert out["guide_names"] == sorted([
        "rev_plus_z", "rev_neg_z", "rev_neg_y", "cont_diag", "rev_skew",
        "pris_neg_z", "pris_neg_y", "pris_diag", "pris_skew",
    ])                                                          # 两个 fixed 关节均无 joint_guide

    for name, c in out["rot"].items():
        assert c["flags"] == [True, True, True], name           # hide_render, hide_select, show_in_front
        assert c["locks"] == [LOCKED, LOCKED, LOCKED], name
        assert c["parent"] == name
        assert c["rgba"] == [0.98, 0.55, 0.08, 1.0]
        assert 0.035 <= c["radius"] <= 0.12
        assert c["radius_spread"] < 1e-6
        assert c["plane_err"] < 1e-6
        assert c["min_seg_rhs"] > 0.0, f"{name} 圆弧未沿右手定则正向弯曲"
        assert c["cone_rhs"] > 0.0, f"{name} 圆锥箭头未指向右手定则 +θ 切向"
        assert c["cone_radial_dot"] < 1e-6 and c["cone_axial_dot"] < 1e-6
        assert c["plus_vert_count"] == 16 and c["plus_rhs"] > 0.0
        assert c["motion_cos"] > 0.995, f"{name} 箭头切向与实际 +q 旋转位移不一致"
        assert 95.0 < c["max_gap_deg"] < 130.0
        assert c["head_vs_tail_thick"] > 2.5, f"{name} 点云宽箭头端未落在右手定则 +θ 方向"

    for name, c in out["trans"].items():
        assert c["flags"] == [True, True, True], name
        assert c["locks"] == [LOCKED, LOCKED, LOCKED], name
        assert c["parent"] == name
        assert c["rgba"] == [0.1, 0.72, 0.95, 1.0]
        assert c["min_proj"] == pytest.approx(0.0, abs=1e-6)
        assert c["max_proj"] > 0.05
        assert c["centroid_proj"] > 0.02 and c["centroid_perp"] < 1e-6
        z0, z1, z_tip, z_plus = c["ordered_z"]
        assert 0.0 == pytest.approx(z0, abs=1e-6)
        assert z0 < z1 < z_tip < z_plus, f"{name} 直杆 -> 锥尖 -> '+' 号未严格沿 +axis 递增"
        assert c["cone_tip_perp"] < 1e-6
        assert c["plus_vert_count"] == 16
        assert c["max_perp_ratio"] < 0.20
        assert c["motion_cos"] > 0.9999, f"{name} 箭头方向与实际 +q 平移位移不一致"


def test_full_build_fk_overlap_ensure_scene_and_zero_render_clutter(tmp_path):
    cfg = write_extra("hinge", tmp_path)                        # 含转动 + 滑动 + 固定关节
    r = run_furdf("build", "--config", str(cfg))
    assert r.returncode == 0, r.stdout[-3000:]

    fk_data = json.loads((tmp_path / "cache" / "build" / "fk_check.json").read_text(encoding="utf-8"))
    ov_data = json.loads((tmp_path / "cache" / "build" / "overlap.json").read_text(encoding="utf-8"))
    assert fk_data["ok"] is True and fk_data["problems"] == []
    assert ov_data["format"] == "furdf.overlap" and ov_data["links"] == 3
    assert sorted(p.name for p in (tmp_path / "renders").glob("*.png")) == [
        "front.png", "left.png", "moved.png", "overview.png", "top.png",
    ]

    out = run_in_blender(VERIFY_PIPELINE_AND_CLEAN_RENDERS, str(tmp_path), str(REPO / "Furdf"))
    assert out["scan_meshes"] == ["arm_link", "base_link", "slide_link"]
    assert out["guide_count"] == 2                              # arm_joint (rot) + slide_joint (trans)
    assert out["reloaded_guide_count"] == 2
    assert out["ensured_counts"] == [3, 2, 3]                   # 3 个 link、2 个活动关节、3 个网格
    assert out["written"] == ["front.png", "left.png", "moved.png", "overview.png", "top.png"]
    assert all(v == 0 for v in out["color_leaks"].values()), out["color_leaks"]


def test_guide_radius_adapts_to_robot_span_within_bounds(tmp_path):
    out = run_in_blender(VERIFY_ADAPTIVE_SCALE, str(tmp_path))
    assert out["empty"] == pytest.approx(0.045, abs=1e-6)
    assert out["small"] == pytest.approx(0.035, abs=1e-6)
    assert 0.035 < out["mid"] < 0.12
    assert out["huge"] == pytest.approx(0.12, abs=1e-6)

"""0.8.0 仿真几何体碰撞（[[link]].collision 形状）、预设与启动姿态（[[pose]] / <keyframe>）及 CAD 颜色数据桥测试。"""
from __future__ import annotations

import dataclasses
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

import furdf
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import cli, config, decomp, meshplan, mjcf, mjcheck, model, pipeline, report, resolve, urdf
from furdf.core.diag import Diagnostics
from furdf.core.meshfmt import DaeWriter, dae_triangles, write_stl
from furdf.core.model import FOOTPRINT_JOINT, FOOTPRINT_LINK, Inertial, MeshRef, PoseModel
from furdf.core.vec import Frame, dot, length, mat4_identity, sub
from helpers.build import MINI, model_of, near, plan_of
from helpers.urdf_rules import lint_urdf_text

TOOL = Path(furdf.__file__).resolve().parents[1]
REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("Part:1",), True)

BOX_FACES = ((4, 6, 7, 5), (0, 1, 3, 2), (2, 3, 7, 6), (0, 4, 5, 1), (1, 5, 7, 3), (0, 2, 6, 4))


def _load_cfg(tmp_path: Path, text: str) -> tuple[config.Config | None, Diagnostics]:
    p = tmp_path / "robot.toml"
    p.write_text(text, encoding="utf-8")
    d = Diagnostics()
    return config.load_config(p, d), d


def _write_box_dae(path: Path, size_mm: tuple[float, float, float], center_mm: tuple[float, float, float] = (0.0, 0.0, 0.0),
                   rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    hx, hy, hz = size_mm[0] * 0.5, size_mm[1] * 0.5, size_mm[2] * 0.5
    fr = Frame.from_xyz_rpy(center_mm, tuple(math.radians(a) for a in rpy_deg))
    verts = [fr.point((sx, sy, sz)) for sx in (-hx, hx) for sy in (-hy, hy) for sz in (-hz, hz)]
    tris = []
    for a, b, c, d in BOX_FACES:
        tris += [((a, 0), (b, 0), (c, 0)), ((a, 0), (c, 0), (d, 0))]
    w = DaeWriter(path, (0.7, 0.7, 0.7, 1.0), 0.001)
    w.add(verts, [(0.0, 0.0, 1.0)], tris)
    w.close()


def _write_cyl_dae(path: Path, radius_mm: float, length_mm: float, center_mm: tuple[float, float, float] = (0.0, 0.0, 0.0),
                   rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0), n_seg: int = 48) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fr = Frame.from_xyz_rpy(center_mm, tuple(math.radians(a) for a in rpy_deg))
    hl = length_mm * 0.5
    verts = [fr.point((0.0, 0.0, -hl)), fr.point((0.0, 0.0, hl))]
    for i in range(n_seg):
        ang = 2.0 * math.pi * i / n_seg
        rx, ry = radius_mm * math.cos(ang), radius_mm * math.sin(ang)
        verts.append(fr.point((rx, ry, -hl)))
        verts.append(fr.point((rx, ry, hl)))
    tris = []
    for i in range(n_seg):
        j = (i + 1) % n_seg
        b0, t0 = 2 + 2 * i, 3 + 2 * i
        b1, t1 = 2 + 2 * j, 3 + 2 * j
        tris.extend((((b0, 0), (b1, 0), (t1, 0)), ((b0, 0), (t1, 0), (t0, 0)),
                     ((0, 0), (b1, 0), (b0, 0)), ((1, 0), (t0, 0), (t1, 0))))
    w = DaeWriter(path, (0.7, 0.7, 0.7, 1.0), 0.001)
    w.add(verts, [(0.0, 0.0, 1.0)], tris)
    w.close()


# ---------------------------------------------------------------- 1. @cad-color 数据桥

def test_visual_colors_mesh_ref_color_and_user_color_bridge(tmp_path):
    # [robot].visual_colors 配置解析与校验
    c, d = _load_cfg(tmp_path, MINI + '[base]\nlink = "b"\n[[link]]\nname = "b"\n')
    assert c is not None and c.robot.visual_colors == "cad"

    c2, d2 = _load_cfg(tmp_path, MINI + 'visual_colors = "links"\n[base]\nlink = "b"\n[[link]]\nname = "b"\n')
    assert c2 is not None and c2.robot.visual_colors == "links"

    c_bad, d_bad = _load_cfg(tmp_path, MINI + 'visual_colors = "auto"\n[base]\nlink = "b"\n[[link]]\nname = "b"\n')
    assert c_bad is None and [(i.code, i.where, i.candidates) for i in d_bad.items] == [
        ("E108", "robot.visual_colors", ("cad", "links"))
    ]

    c_typ, d_typ = _load_cfg(tmp_path, MINI + 'visual_colors = true\n[base]\nlink = "b"\n[[link]]\nname = "b"\n')
    assert c_typ is None and [(i.code, i.where) for i in d_typ.items] == [("E111", "robot.visual_colors")]

    # resolve -> LinkModel.user_color & BuildPlan.visual_colors + model.VERSION=2 序列化往返与旧缓存兼容
    sb = SceneBuilder("color_bridge")
    sb.place(sb.component("Chassis", [box((100, 80, 20))]), index=1)
    sb.place(sb.component("Arm", [box((20, 20, 80))]), xyz=(0, 0, 50), index=1)
    sb.place(sb.component("Tool", [box((16, 16, 16))]), xyz=(0, 0, 100), index=1)
    toml = (MINI + '[base]\nlink = "base_link"\n'
            '[[link]]\nname = "base_link"\nparts = ["Chassis"]\n'
            '[[link]]\nname = "arm_link"\nparts = ["Arm"]\ncolor = [0.1, 0.2, 0.3]\n'
            '[[link]]\nname = "tool_link"\nparts = ["Tool"]\n'
            '[[joint]]\nname = "j1"\ntype = "fixed"\nparent = "base_link"\nchild = "arm_link"\n'
            '[[joint]]\nname = "j2"\ntype = "fixed"\nparent = "arm_link"\nchild = "tool_link"\n')
    res, dm = plan_of(tmp_path, sb.build(), toml)
    assert res is not None and not dm.has_errors
    plan_obj = res.plan
    assert plan_obj.visual_colors == "cad"
    by_lk = {k.name: k for k in plan_obj.links}
    assert by_lk["base_link"].user_color is False and by_lk["base_link"].color is None
    assert by_lk["arm_link"].user_color is True and by_lk["arm_link"].color == (0.1, 0.2, 0.3, 1.0)
    assert by_lk["tool_link"].user_color is False and by_lk["tool_link"].color is None

    # MeshRef.color 往返 + pipeline 提升主 CAD 色（众数优先、并列取先出现；user_color 不覆盖；无 CAD 色走调色板）
    red = (0.85, 0.15, 0.15, 1.0)
    silver = (0.75, 0.78, 0.80, 1.0)
    plan_obj.meshes["base_link"] = [
        dataclasses.replace(REF, key="k1", color=red),
        dataclasses.replace(REF, key="k2", color=silver),
        dataclasses.replace(REF, key="k3", color=silver),
    ]
    plan_obj.meshes["arm_link"] = [dataclasses.replace(REF, key="k4", color=red)]
    plan_obj.meshes["tool_link"] = [dataclasses.replace(REF, key="k5", color=None)]

    pfile = tmp_path / "plan.json"
    model.save_plan(plan_obj, pfile)
    loaded_plan = model.load_plan(pfile)
    assert loaded_plan == plan_obj
    assert loaded_plan.meshes["base_link"][1].color == silver and loaded_plan.meshes["tool_link"][0].color is None

    # 模拟旧版 v2 plan.json：删掉新增键后依然能无损加载默认值
    raw = json.loads(pfile.read_text(encoding="utf-8"))
    assert raw["version"] == 2
    raw.pop("visual_colors", None)
    raw.pop("poses", None)
    for lk_dict in raw["links"]:
        for k_del in ("user_color", "collision_shape", "prim_axis", "prim_points"):
            lk_dict.pop(k_del, None)
    for refs in raw["meshes"].values():
        for ref_dict in refs:
            ref_dict.pop("color", None)
    legacy = tmp_path / "legacy_plan.json"
    legacy.write_text(json.dumps(raw), encoding="utf-8")
    old = model.load_plan(legacy)
    assert old.visual_colors == "cad" and old.poses == []
    assert all(k.user_color is False and k.collision_shape == "mesh" for k in old.links)
    assert all(r.color is None for refs in old.meshes.values() for r in refs)


def test_pipeline_promotes_cad_colors_unless_visual_colors_is_links(tmp_path):
    sb = SceneBuilder("cad_pipe")
    sb.place(sb.component("Chassis", [box((100, 80, 20))]), index=1)
    sb.place(sb.component("UserColored", [box((20, 20, 40))]), xyz=(0, 0, 30), index=1)
    sb.place(sb.component("Uncolored", [box((20, 20, 20))]), xyz=(0, 0, 60), index=1)
    sb.write_cache(tmp_path / "cache")

    base_toml = (
        '[robot]\nname = "cad_pipe"\nfront = "+X"\nup = "+Z"\n{vc}'
        '[base]\nlink = "base_link"\n'
        '[[link]]\nname = "base_link"\nparts = ["Chassis"]\n'
        '[[link]]\nname = "user_link"\nparts = ["UserColored"]\ncolor = [0.2, 0.8, 0.4]\n'
        '[[link]]\nname = "step_link"\nparts = ["Uncolored"]\n'
        '[[joint]]\nname = "j1"\ntype = "fixed"\nparent = "base_link"\nchild = "user_link"\n'
        '[[joint]]\nname = "j2"\ntype = "fixed"\nparent = "user_link"\nchild = "step_link"\n'
    )
    cad_blue = (0.12, 0.34, 0.78, 1.0)
    orig_plan_meshes = meshplan.plan_meshes

    def patched_plan_meshes(st, owner, manifest, gt, d):
        res = orig_plan_meshes(st, owner, manifest, gt, d)
        res["base_link"] = [dataclasses.replace(r, color=cad_blue) for r in res["base_link"]]
        res["user_link"] = [dataclasses.replace(r, color=(0.9, 0.1, 0.1, 1.0)) for r in res["user_link"]]
        # step_link 保持 r.color = None，模拟无外观的 STEP 实体
        return res

    # 1) visual_colors = "cad"（默认）：base_link 取 CAD 蓝，user_link 保留手写绿，step_link 走 PALETTE[0]
    cfg_path = tmp_path / "robot.toml"
    cfg_path.write_text(base_toml.format(vc=""), encoding="utf-8")
    orig = pipeline.meshplan.plan_meshes
    pipeline.meshplan.plan_meshes = patched_plan_meshes
    try:
        assert cli.main(["build", "--config", str(cfg_path), "--until", "mjcf", "--force"]) == 0
        m_cad = model.load_model(tmp_path / "cache" / "build" / "model.json")
        cols_cad = {k.name: k.color for k in m_cad.links}
        assert cols_cad["base_link"] == cad_blue
        assert cols_cad["user_link"] == (0.2, 0.8, 0.4, 1.0)
        assert cols_cad["step_link"] == meshplan.PALETTE[0] + (1.0,)
        urdf_xml = (tmp_path / "cad_pipe.urdf").read_text(encoding="utf-8")
        mjcf_xml = (tmp_path / "cad_pipe.xml").read_text(encoding="utf-8")
        assert 'rgba="0.12 0.34 0.78 1"' in urdf_xml and 'rgba="0.12 0.34 0.78 1"' in mjcf_xml

        # 2) visual_colors = "links"：忽略 CAD 色，base_link 和 step_link 都走调色板，user_link 仍保留手写色
        cfg_path.write_text(base_toml.format(vc='visual_colors = "links"\n'), encoding="utf-8")
        (tmp_path / "cache" / "build" / "lock").unlink(missing_ok=True)
        assert cli.main(["build", "--config", str(cfg_path), "--until", "mjcf", "--force"]) == 0
        m_links = model.load_model(tmp_path / "cache" / "build" / "model.json")
        cols_links = {k.name: k.color for k in m_links.links}
        assert cols_links["base_link"] == meshplan.PALETTE[0] + (1.0,)
        assert cols_links["user_link"] == (0.2, 0.8, 0.4, 1.0)
        assert cols_links["step_link"] == meshplan.PALETTE[1] + (1.0,)
    finally:
        pipeline.meshplan.plan_meshes = orig


# ---------------------------------------------------------------- 2. Feature 1：几何体碰撞形状

def test_primitive_collision_config_validation(tmp_path):
    toml = (MINI + '[base]\nlink = "a"\n'
            '[[link]]\nname = "a"\ncollision = true\ncoacd_threshold = 0.05\n'
            '[[link]]\nname = "b"\ncollision = false\n'
            '[[link]]\nname = "c"\ncollision = "mesh"\ncoacd_threshold = 0.1\n'
            '[[link]]\nname = "d"\ncollision = "cylinder"\n'
            '[[link]]\nname = "e"\ncollision = "box"\n'
            '[[link]]\nname = "f"\ncollision = "capsule"\n'
            '[[link]]\nname = "g"\ncollision = "sphere"\n')
    c, d = _load_cfg(tmp_path, toml)
    assert c is not None and not d.has_errors, d.format_text()
    assert [(k.name, k.collision, k.collision_shape) for k in c.links] == [
        ("a", True, "mesh"),
        ("b", False, "none"),
        ("c", True, "mesh"),
        ("d", True, "cylinder"),
        ("e", True, "box"),
        ("f", True, "capsule"),
        ("g", True, "sphere"),
    ]

    # 未知形状字符串 -> E108（带候选）
    for bad_s in ('"cone"', '"ellipsoid"', '"none"'):
        c, d = _load_cfg(tmp_path, MINI + f'[base]\nlink = "a"\n[[link]]\nname = "a"\ncollision = {bad_s}\n')
        assert c is None
        assert [(i.code, i.where, i.candidates) for i in d.items] == [
            ("E108", "link[a].collision", ("mesh", "cylinder", "box", "capsule", "sphere"))
        ]

    # 非 bool / str 类型 -> E111
    for bad_t in ("42", "[1, 2]", "{ shape = 'box' }"):
        c, d = _load_cfg(tmp_path, MINI + f'[base]\nlink = "a"\n[[link]]\nname = "a"\ncollision = {bad_t}\n')
        assert c is None and [(i.code, i.where) for i in d.items] == [("E111", "link[a].collision")]

    # 四种几何体碰撞形状不用凸分解，禁止写 coacd_threshold -> E111（collision = false 保留 0.7.0 兼容可暂留阈值）
    for prim_shape in ('"cylinder"', '"box"', '"capsule"', '"sphere"'):
        c, d = _load_cfg(tmp_path, MINI + f'[base]\nlink = "a"\n[[link]]\nname = "a"\ncollision = {prim_shape}\ncoacd_threshold = 0.05\n')
        assert c is None and [(i.code, i.where) for i in d.items] == [("E111", "link[a].coacd_threshold")], prim_shape


def test_primitive_fitting_wheel_axis_off_origin_rotated_and_capsule_guards(tmp_path):
    """验证：
    1) 车轮 cylinder 严格对齐父连续转动关节旋转轴（即便轮宽 > 直径的宽滚筒也不会误选长轴！）；
    2) 偏离 link 原点且三维旋转的零件紧致包络，绝不围绕 (0, 0, 0) 膨胀；
    3) 细长 capsule 的 half_len = (total_len - 2*r)/2，两端绝不超出 +2r，URDF 输出 1 cylinder + 2 spheres；
    4) 短粗 capsule（total_len <= 2*r）自动退化为 sphere，绝不产生 size[1] <= 0；
    5) 无 DAE 文件（Structure 兜底）与有 DAE 文件两种路径给出一致的几何参数。
    """
    sb = SceneBuilder("prim_rover")
    sb.place(sb.component("Chassis", [box((300, 200, 60), center=(40, -20, 30))]), index=1)
    # 宽滚筒轮：半径 40 mm、沿轴宽 120 mm（宽 > 直径 80 mm！若不优先取关节轴就会选错方向），且相对关节原点有轴向偏置
    sb.place(sb.component("WideRoller", [cyl(40, 120, axis="y")]), xyz=(120, 160, 0), index=1)
    # 倾斜安装的细长胶囊臂：半径 20 mm、总长 240 mm，偏心且绕 Y 轴倾转 35°
    sb.place(sb.component("TiltedArm", [cyl(20, 240, axis="z")]), xyz=(180, -70, 150), rpy_deg=(0, 35, 0), index=1)
    # 短粗盘状零件配 collision = "capsule"：半径 50 mm、厚 30 mm（total_len <= 2*radius）-> 必须退化成 sphere！
    sb.place(sb.component("StubbyPuck", [cyl(50, 30, axis="z")]), xyz=(-90, 40, 95), index=1)
    # 偏心球形传感器罩
    sb.place(sb.component("Dome", [box((60, 60, 60))]), xyz=(220, 0, 110), index=1)

    toml = """[robot]
name = "prim_rover"
front = "+X"
up = "+Z"
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["Chassis"]
collision = "box"
[[link]]
name = "roller_link"
parts = ["WideRoller"]
collision = "cylinder"
[[link]]
name = "limb_link"
parts = ["TiltedArm"]
collision = "capsule"
[[link]]
name = "puck_link"
parts = ["StubbyPuck"]
collision = "capsule"
[[link]]
name = "dome_link"
parts = ["Dome"]
collision = "sphere"
[[joint]]
name = "roller_joint"
type = "continuous"
parent = "base_link"
child = "roller_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [120, 100, 0] }
[[joint]]
name = "limb_joint"
type = "revolute"
parent = "base_link"
child = "limb_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [80, 0, 60] }
limit = { lower_deg = -90, upper_deg = 90, effort = 15, velocity_deg_s = 180 }
[[joint]]
name = "puck_joint"
type = "fixed"
parent = "base_link"
child = "puck_link"
origin = { feature = "point", xyz_mm = [0, 0, 60] }
[[joint]]
name = "dome_joint"
type = "fixed"
parent = "base_link"
child = "dome_link"
origin = { feature = "point", xyz_mm = [100, 0, 60] }
"""
    m, d = model_of(tmp_path, sb.build(), toml)
    assert m is not None and not d.has_errors, d.format_text()
    for k in m.links:
        m.plan.meshes[k.name] = [REF]
    by_lk = {k.name: k for k in m.links}

    # --- A. 无 DAE 文件时的 Structure 兜底拟合 ---
    out_empty = tmp_path / "no_dae_out"
    fit_box_fb = urdf.fit_primitive(m, by_lk["base_link"], out_empty)
    assert fit_box_fb is not None and fit_box_fb.kind == "box"
    assert near(fit_box_fb.center, (0.04, -0.02, 0.03), 1e-6)
    assert near(fit_box_fb.size, (0.30, 0.20, 0.06), 1e-6)

    fit_cyl_fb = urdf.fit_primitive(m, by_lk["roller_link"], out_empty)
    assert fit_cyl_fb is not None and fit_cyl_fb.kind == "cylinder"
    # roller_link 原点在 (120, 100, 0)，轮心在 (120, 160, 0) -> 局部中心 (0, +0.06, 0)，轴严格沿 +Y！
    assert near(fit_cyl_fb.center, (0.0, 0.06, 0.0), 1e-5)
    assert abs(dot(fit_cyl_fb.axis, (0.0, 1.0, 0.0))) > 1.0 - 1e-6
    assert fit_cyl_fb.size == pytest.approx((0.04, 0.12), abs=1e-4)

    fit_cap_fb = urdf.fit_primitive(m, by_lk["limb_link"], out_empty)
    assert fit_cap_fb is not None and fit_cap_fb.kind == "capsule"
    # limb_link 原点在 (80, 0, 60)，TiltedArm 中心在 (180, -70, 150) -> 局部偏心 (0.10, -0.07, 0.09)
    assert near(fit_cap_fb.center, (0.10, -0.07, 0.09), 1e-5)
    want_u = (math.sin(math.radians(35.0)), 0.0, math.cos(math.radians(35.0)))
    assert abs(dot(fit_cap_fb.axis, want_u)) > 1.0 - 1e-5
    # 关键守卫：total_len = 0.24 m, r = 0.02 m -> half_len = (0.24 - 0.04)/2 = 0.10 m（总跨度 2*0.10 + 2*0.02 = 0.24 m）
    assert fit_cap_fb.size[0] == pytest.approx(0.02, abs=1e-4)
    assert fit_cap_fb.size[1] == pytest.approx(0.10, abs=1e-4)
    assert 2.0 * fit_cap_fb.size[1] + 2.0 * fit_cap_fb.size[0] == pytest.approx(0.24, abs=1e-4)

    fit_puck_fb = urdf.fit_primitive(m, by_lk["puck_link"], out_empty)
    assert fit_puck_fb is not None and fit_puck_fb.kind == "sphere" and fit_puck_fb.fallback_from == "capsule"
    assert near(fit_puck_fb.center, (-0.09, 0.04, 0.035), 1e-5)
    assert fit_puck_fb.size[0] >= 0.05

    # --- B. 写出真实 DAE 网格后拟合结果一致，且 URDF / MJCF XML 完全合法 ---
    out_dae = tmp_path / "dae_out"
    _write_box_dae(out_dae / "meshes" / "base_link.dae", (300, 200, 60), center_mm=(40, -20, 30))
    _write_cyl_dae(out_dae / "meshes" / "roller_link.dae", 40, 120, center_mm=(120, 160, 0), rpy_deg=(-90, 0, 0))
    _write_cyl_dae(out_dae / "meshes" / "limb_link.dae", 20, 240, center_mm=(180, -70, 150), rpy_deg=(0, 35, 0))
    _write_cyl_dae(out_dae / "meshes" / "puck_link.dae", 50, 30, center_mm=(-90, 40, 95))
    _write_box_dae(out_dae / "meshes" / "dome_link.dae", (60, 60, 60), center_mm=(220, 0, 110))

    fit_cap_dae = urdf.fit_primitive(m, by_lk["limb_link"], out_dae)
    assert fit_cap_dae is not None and fit_cap_dae.kind == "capsule"
    assert near(fit_cap_dae.center, fit_cap_fb.center, 1e-4)
    assert fit_cap_dae.size == pytest.approx(fit_cap_fb.size, abs=1e-4)

    u_txt = urdf.urdf_text(m, out_dae)
    assert lint_urdf_text(u_txt) == []
    uroot = ET.fromstring(u_txt.encode("utf-8"))
    ulinks = {el.get("name"): el for el in uroot.findall("link")}
    assert ulinks["base_link"].find("collision/geometry/box").get("size") == "0.300000 0.200000 0.060000"
    rcyl = ulinks["roller_link"].find("collision/geometry/cylinder")
    assert float(rcyl.get("radius")) == pytest.approx(0.04, abs=1e-4)
    assert float(rcyl.get("length")) == pytest.approx(0.12, abs=1e-4)
    # capsule 在 URDF 里是 1 个 cylinder + 2 个端盖 sphere
    lcols = ulinks["limb_link"].findall("collision")
    assert len(lcols) == 3
    assert lcols[0].find("geometry/cylinder") is not None
    assert float(lcols[0].find("geometry/cylinder").get("length")) == pytest.approx(0.20, abs=1e-4)
    assert [c.find("geometry/sphere") is not None for c in lcols[1:]] == [True, True]
    # 短粗 capsule 在 URDF 里也退化为单个 sphere
    pcols = ulinks["puck_link"].findall("collision")
    assert len(pcols) == 1 and pcols[0].find("geometry/sphere") is not None

    mj_txt = mjcf.mjcf_text(m, Diagnostics(), output_dir=out_dae)
    mroot = ET.fromstring(mj_txt.encode("utf-8"))
    bodies = {b.get("name"): b for b in mroot.iter("body")}
    # 每个几何体碰撞 link：1 个 group="2" 无碰撞显示 mesh + 1 个 group="3" 原生几何体
    for lname, expected_type in (("base_link", "box"), ("roller_link", "cylinder"),
                                 ("limb_link", "capsule"), ("puck_link", "sphere"), ("dome_link", "sphere")):
        geoms = bodies[lname].findall("geom")
        assert len(geoms) == 2, lname
        vis_g, col_g = geoms
        assert (vis_g.get("type"), vis_g.get("group"), vis_g.get("contype"), vis_g.get("conaffinity")) == ("mesh", "2", "0", "0")
        assert (col_g.get("type"), col_g.get("group")) == (expected_type, "3")
    # box 在 MJCF 里写半长 (0.15, 0.10, 0.03)
    assert [float(x) for x in bodies["base_link"].findall("geom")[1].get("size").split()] == pytest.approx([0.15, 0.10, 0.03])


def test_all_primitive_robot_pipeline_succeeds_without_coacd(tmp_path, monkeypatch):
    """全部碰撞 link 都使用几何体碰撞形状（或 collision = false）时，无需安装 coacd 即可跑通完整构建与 MuJoCo 检查！"""
    sb = SceneBuilder("no_coacd_bot")
    sb.place(sb.component("BaseBox", [box((240, 160, 50), center=(0, 0, 55))]), index=1)
    sb.place(sb.component("WheelL", [cyl(45, 24, axis="y")]), xyz=(0, 95, 45), index=1)
    sb.place(sb.component("WheelR", [cyl(45, 24, axis="y")]), xyz=(0, -95, 45), index=1)
    sb.place(sb.component("Mast", [cyl(18, 160, axis="z")]), xyz=(40, 0, 160), index=1)
    sb.place(sb.component("Cover", [box((60, 60, 10))]), xyz=(-50, 0, 85), index=1)
    sb.write_cache(tmp_path / "cache")

    toml = """[robot]
name = "no_coacd_bot"
front = "+X"
up = "+Z"
[base]
link = "base_link"
footprint = true
ground = { height_mm = 0 }
[[link]]
name = "base_link"
parts = ["BaseBox"]
collision = "box"
[[link]]
name = "wheel_l"
parts = ["WheelL"]
collision = "cylinder"
[[link]]
name = "wheel_r"
parts = ["WheelR"]
collision = "cylinder"
[[link]]
name = "mast_link"
parts = ["Mast"]
collision = "capsule"
[[link]]
name = "cover_link"
parts = ["Cover"]
collision = false
[[joint]]
name = "wheel_l_joint"
type = "continuous"
parent = "base_link"
child = "wheel_l"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 95, 45] }
[[joint]]
name = "wheel_r_joint"
type = "continuous"
parent = "base_link"
child = "wheel_r"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, -95, 45] }
[[joint]]
name = "mast_joint"
type = "revolute"
parent = "base_link"
child = "mast_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [40, 0, 80] }
limit = { lower_deg = -45, upper_deg = 45, effort = 10, velocity_deg_s = 120 }
[[joint]]
name = "cover_joint"
type = "fixed"
parent = "base_link"
child = "cover_link"
"""
    cfg_path = tmp_path / "robot.toml"
    cfg_path.write_text(toml, encoding="utf-8")

    # 预先写出各 link 的 DAE（模拟 Blender mesh 步骤产出），同时彻底禁用 coacd 查找：若调用 find_coacd 立即抛错！
    _write_box_dae(tmp_path / "meshes" / "base_link.dae", (240, 160, 50), center_mm=(0, 0, 55))
    _write_cyl_dae(tmp_path / "meshes" / "wheel_l.dae", 45, 24, center_mm=(0, 95, 45), rpy_deg=(-90, 0, 0))
    _write_cyl_dae(tmp_path / "meshes" / "wheel_r.dae", 45, 24, center_mm=(0, -95, 45), rpy_deg=(-90, 0, 0))
    _write_cyl_dae(tmp_path / "meshes" / "mast_link.dae", 18, 160, center_mm=(40, 0, 160))
    _write_box_dae(tmp_path / "meshes" / "cover_link.dae", (60, 60, 10), center_mm=(-50, 0, 85))

    def forbidden_coacd(*_a, **_kw):
        raise AssertionError("纯几何体碰撞机器人不应查找或调用 coacd")

    monkeypatch.setattr(decomp, "find_coacd", forbidden_coacd)
    assert cli.main(["build", "--config", str(cfg_path)]) == 0
    assert not (tmp_path / "cache" / "build" / "decompose.json").exists()
    assert not (tmp_path / "meshes" / "collision").exists()
    assert (tmp_path / "no_coacd_bot.xml").is_file() and (tmp_path / "scene.xml").is_file()

    # MJCF <-> URDF 结构比对 0 差异
    mj_doc = mjcf.read_mjcf(tmp_path / "no_coacd_bot.xml")
    ur_doc = urdf.read_urdf(tmp_path / "no_coacd_bot.urdf")
    assert mjcf.structure_diffs(mj_doc, ur_doc) == []

    # 报告第 10、11 节均记录了几何体碰撞形状及尺寸，且说明无需 CoACD 凸分解
    rep = json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))
    assert rep["ok"] is True
    assert [p["shape"] for p in rep["collision"]["primitives"]] == ["box", "cylinder", "cylinder", "capsule"]
    md = (tmp_path / "report.md").read_text(encoding="utf-8")
    assert "几何体碰撞形状" in md and "无需 CoACD 凸分解" in md and "wheel_l（cylinder）" in md


# ---------------------------------------------------------------- 3. Feature 3：预设与启动姿态 [[pose]]

def test_pose_config_and_resolve_validation(tmp_path):
    sb = SceneBuilder("pose_val")
    sb.place(sb.component("Base", [box((100, 100, 20))]), index=1)
    sb.place(sb.component("Arm", [box((20, 20, 80))]), xyz=(0, 0, 50), index=1)
    sb.place(sb.component("Slide", [box((20, 20, 20))]), xyz=(0, 0, 100), index=1)
    sb.place(sb.component("Jaw", [box((10, 10, 30))]), xyz=(20, 0, 100), index=1)
    sb.place(sb.component("Weld", [box((10, 10, 10))]), xyz=(-20, 0, 20), index=1)
    st = sb.build()

    head = """[robot]
name = "pose_val"
front = "+X"
up = "+Z"
[base]
link = "base_link"
footprint = true
ground = { height_mm = 0 }
[[link]]
name = "base_link"
parts = ["Base"]
[[link]]
name = "arm_link"
parts = ["Arm"]
[[link]]
name = "slide_link"
parts = ["Slide"]
[[link]]
name = "jaw_link"
parts = ["Jaw"]
[[link]]
name = "weld_link"
parts = ["Weld"]
[[joint]]
name = "arm_joint"
type = "revolute"
parent = "base_link"
child = "arm_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 0, 20] }
limit = { lower_deg = -90, upper_deg = 90, effort = 15, velocity_deg_s = 180 }
[[joint]]
name = "slide_joint"
type = "prismatic"
parent = "arm_link"
child = "slide_link"
axis = "+Z"
limit = { lower_mm = -10, upper_mm = 40, effort = 20, velocity_mm_s = 100 }
[[joint]]
name = "jaw_mimic"
type = "revolute"
parent = "slide_link"
child = "jaw_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [20, 0, 100] }
limit = { lower_deg = -180, upper_deg = 180, effort = 5, velocity_deg_s = 180 }
mimic = { joint = "arm_joint", multiplier = -0.5, offset_deg = 10 }
[[joint]]
name = "weld_joint"
type = "fixed"
parent = "base_link"
child = "weld_link"
[[sensor]]
name = "cam_link"
parent = "slide_link"
origin = { feature = "point", xyz_mm = [0, 0, 110] }
axes = { z = "front", x = "right" }
"""
    # 1) 合法的多姿态（含精确上下限边界值 -90 / 90 与 40，以及未指定关节默认 0 + mimic 自动求值）
    valid_poses = (
        '[[pose]]\nname = "stow"\njoints = { arm_joint = -90 }\n'
        '[[pose]]\nname = "ready"\ndefault = true\njoints = { arm_joint = 90, slide_joint = 40 }\n'
    )
    r, d = plan_of(tmp_path / "ok", st, head + valid_poses) if (tmp_path / "ok").mkdir() or True else (None, Diagnostics())
    assert r is not None and not d.has_errors, d.format_text()
    assert [p.name for p in r.plan.poses] == ["stow", "ready"]
    p_stow, p_ready = r.plan.poses
    assert p_stow.joints["arm_joint"] == pytest.approx(math.radians(-90.0))
    assert p_stow.joints["slide_joint"] == 0.0
    # jaw_mimic = -0.5 * (-90°) + 10° = +55°
    assert p_stow.joints["jaw_mimic"] == pytest.approx(math.radians(55.0))
    # jaw_mimic at ready = -0.5 * 90° + 10° = -35°
    assert p_ready.joints["jaw_mimic"] == pytest.approx(math.radians(-35.0))
    assert p_ready.joints["slide_joint"] == pytest.approx(40.0)

    # 2) 配置语法层错误：重名 E104、非法字符 E105、两个 default=true E111、空 joints E111、非数值 E111
    bad_cfg_cases = [
        ('[[pose]]\nname = "Home"\njoints = { arm_joint = 0 }\n[[pose]]\nname = "home"\njoints = { arm_joint = 10 }\n',
         "E104", "pose[home].name"),
        ('[[pose]]\nname = "bad-name"\njoints = { arm_joint = 0 }\n',
         "E105", "pose[bad-name].name"),
        ('[[pose]]\nname = "a"\ndefault = true\njoints = { arm_joint = 0 }\n[[pose]]\nname = "b"\ndefault = true\njoints = { arm_joint = 10 }\n',
         "E111", "pose[b].default"),
        ('[[pose]]\nname = "empty"\njoints = {}\n',
         "E111", "pose[empty].joints"),
        ('[[pose]]\nname = "bool_val"\njoints = { arm_joint = true }\n',
         "E111", "pose[bool_val].joints.arm_joint"),
        ('[[pose]]\nname = "nan_val"\njoints = { arm_joint = nan }\n',
         "E111", "pose[nan_val].joints.arm_joint"),
    ]
    for idx, (snippet, code, where) in enumerate(bad_cfg_cases):
        sub_dir = tmp_path / f"bcfg_{idx}"
        sub_dir.mkdir()
        c_bad, d_bad = _load_cfg(sub_dir, head + snippet)
        assert c_bad is None and (code, where) in [(i.code, i.where) for i in d_bad.items], (snippet, d_bad.format_text())

    # 3) 语义层错误：未知关节、fixed 关节、传感器生成关节、base_footprint_joint、mimic 从动关节（提示主动关节名）、超限位
    bad_sem_cases = [
        ('[[pose]]\nname = "p"\njoints = { arm_jnt = 10 }\n', "pose[p].joints.arm_jnt", "arm_joint"),
        ('[[pose]]\nname = "p"\njoints = { weld_joint = 0 }\n', "pose[p].joints.weld_joint", "fixed"),
        ('[[pose]]\nname = "p"\njoints = { cam_joint = 0 }\n', "pose[p].joints.cam_joint", "fixed"),
        (f'[[pose]]\nname = "p"\njoints = {{ {FOOTPRINT_JOINT} = 0 }}\n', f"pose[p].joints.{FOOTPRINT_JOINT}", "fixed"),
        ('[[pose]]\nname = "p"\njoints = { jaw_mimic = 15 }\n', "pose[p].joints.jaw_mimic", "arm_joint"),
        ('[[pose]]\nname = "p"\njoints = { arm_joint = 95 }\n', "pose[p].joints.arm_joint", "[-90, 90]"),
        ('[[pose]]\nname = "p"\njoints = { slide_joint = -12 }\n', "pose[p].joints.slide_joint", "[-10, 40]"),
    ]
    for idx, (snippet, where, needle) in enumerate(bad_sem_cases):
        sub_dir = tmp_path / f"bsem_{idx}"
        sub_dir.mkdir()
        r_bad, d_bad = plan_of(sub_dir, st, head + snippet)
        assert r_bad is None, snippet
        err = next(i for i in d_bad.items if i.where == where)
        assert err.code == "E111"
        haystack = err.message + " " + err.hint + " " + " ".join(err.candidates)
        assert needle in haystack, (snippet, haystack)


def _quadruped_scene_and_toml(*, footprint: bool) -> tuple[SceneBuilder, str]:
    """四足机器人测试模型：
    - 躯干高度 z = 260 mm；大腿长 120 mm（竖直向下到 z = 140），小腿长 120 mm + 球形足端半径 20 mm（CAD 伸直时足底恰好在 z = 0 mm）！
    - 故意在 [[joint]] 里先把 4 个髋关节全列完，再列 4 个膝关节（与 <worldbody> DFS 顺序不同），专项检验 qpos 的 DFS 顺序！
    - 外加一个连续转动轮子 / 雷达电机 spin_joint（检验 velocity 执行器 ctrl = 0）和一个跨关节 mimic 夹爪（检验 equality 零残差）！
    """
    sb = SceneBuilder("quad_bot")
    sb.place(sb.component("Torso", [box((240, 140, 40))]), xyz=(0, 0, 260), index=1)
    sb.place(sb.component("Spinner", [cyl(20, 16, axis="z")]), xyz=(60, 0, 288), index=1)
    sb.place(sb.component("GripMaster", [box((16, 16, 30))]), xyz=(120, 20, 260), index=1)
    sb.place(sb.component("GripSlave", [box((16, 16, 30))]), xyz=(120, -20, 260), index=1)
    legs = (("fl", 90, 65), ("fr", 90, -65), ("rl", -90, 65), ("rr", -90, -65))
    for tag, lx, ly in legs:
        sb.place(sb.component(f"Thigh_{tag}", [cyl(14, 120, axis="z")]), xyz=(lx, ly, 200), index=1)
        sb.place(sb.component(f"Calf_{tag}", [cyl(12, 120, axis="z")]), xyz=(lx, ly, 80), index=1)
        sb.place(sb.component(f"Foot_{tag}", [box((40, 40, 40))]), xyz=(lx, ly, 20), index=1)

    fp_line = "footprint = true\n" if footprint else ""
    mj_base = "" if footprint else '[mujoco]\nbase = "free"\n'
    links_toml = (
        '[[link]]\nname = "base_link"\nparts = ["Torso"]\ncollision = "box"\n'
        '[[link]]\nname = "spinner_link"\nparts = ["Spinner"]\ncollision = "cylinder"\n'
        '[[link]]\nname = "grip_m_link"\nparts = ["GripMaster"]\ncollision = false\n'
        '[[link]]\nname = "grip_s_link"\nparts = ["GripSlave"]\ncollision = false\n'
    )
    hip_joints = ""
    knee_joints = ""
    for tag, lx, ly in legs:
        links_toml += (
            f'[[link]]\nname = "{tag}_thigh"\nparts = ["Thigh_{tag}"]\ncollision = "capsule"\n'
            f'[[link]]\nname = "{tag}_calf"\nparts = ["Calf_{tag}", "Foot_{tag}"]\ncollision = "capsule"\n'
        )
        hip_joints += (
            f'[[joint]]\nname = "{tag}_hip"\ntype = "revolute"\nparent = "base_link"\nchild = "{tag}_thigh"\n'
            f'axis = "+Y"\norigin = {{ feature = "point", xyz_mm = [{lx}, {ly}, 260] }}\n'
            f'limit = {{ lower_deg = -90, upper_deg = 90, effort = 35, velocity_deg_s = 360 }}\ndamping = 0.8\n'
        )
        knee_joints += (
            f'[[joint]]\nname = "{tag}_knee"\ntype = "revolute"\nparent = "{tag}_thigh"\nchild = "{tag}_calf"\n'
            f'axis = "+Y"\norigin = {{ feature = "point", xyz_mm = [{lx}, {ly}, 140] }}\n'
            f'limit = {{ lower_deg = -120, upper_deg = 120, effort = 35, velocity_deg_s = 360 }}\ndamping = 0.8\n'
        )
    extra_joints = (
        '[[joint]]\nname = "spin_joint"\ntype = "continuous"\nparent = "base_link"\nchild = "spinner_link"\n'
        'axis = "+Z"\norigin = { feature = "point", xyz_mm = [60, 0, 280] }\ndamping = 0.05\n'
        '[[joint]]\nname = "grip_master"\ntype = "revolute"\nparent = "base_link"\nchild = "grip_m_link"\n'
        'axis = "+Z"\norigin = { feature = "point", xyz_mm = [120, 20, 260] }\n'
        'limit = { lower_deg = -45, upper_deg = 45, effort = 5, velocity_deg_s = 180 }\n'
        '[[joint]]\nname = "grip_slave"\ntype = "revolute"\nparent = "base_link"\nchild = "grip_s_link"\n'
        'axis = "+Z"\norigin = { feature = "point", xyz_mm = [120, -20, 260] }\n'
        'limit = { lower_deg = -90, upper_deg = 90, effort = 5, velocity_deg_s = 180 }\n'
        'mimic = { joint = "grip_master", multiplier = -1.5, offset_deg = 6 }\n'
    )
    poses_toml = (
        # 第一个写的不是 default；第二个 crouch 才是 default = true -> crouch 必须排在 keyframe 0！
        '[[pose]]\nname = "stand"\njoints = { fl_hip = 0, fr_hip = 0, rl_hip = 0, rr_hip = 0, spin_joint = 45, grip_master = 20 }\n'
        '[[pose]]\nname = "crouch"\ndefault = true\n'
        'joints = { fl_hip = 35, fl_knee = -70, fr_hip = 35, fr_knee = -70, rl_hip = 35, rl_knee = -70, rr_hip = 35, rr_knee = -70, '
        'spin_joint = 90, grip_master = -10 }\n'
    )
    toml = (
        '[robot]\nname = "quad_bot"\nfront = "+X"\nup = "+Z"\n'
        f'[base]\nlink = "base_link"\n{fp_line}ground = {{ height_mm = 0 }}\n'
        + links_toml + hip_joints + knee_joints + extra_joints + mj_base + poses_toml
    )
    return sb, toml


def _write_quadruped_daes(out_dir: Path) -> None:
    _write_box_dae(out_dir / "meshes" / "base_link.dae", (240, 140, 40), center_mm=(0, 0, 260))
    _write_cyl_dae(out_dir / "meshes" / "spinner_link.dae", 20, 16, center_mm=(60, 0, 288))
    _write_box_dae(out_dir / "meshes" / "grip_m_link.dae", (16, 16, 30), center_mm=(120, 20, 260))
    _write_box_dae(out_dir / "meshes" / "grip_s_link.dae", (16, 16, 30), center_mm=(120, -20, 260))
    for tag, lx, ly in (("fl", 90, 65), ("fr", 90, -65), ("rl", -90, 65), ("rr", -90, -65)):
        _write_cyl_dae(out_dir / "meshes" / f"{tag}_thigh.dae", 14, 120, center_mm=(lx, ly, 200))
        # 小腿 + 足端合并成一个细长 DAE（从 z=0 到 z=140，半径 20）
        _write_cyl_dae(out_dir / "meshes" / f"{tag}_calf.dae", 20, 140, center_mm=(lx, ly, 70))


@pytest.mark.real_mujoco
@pytest.mark.parametrize("footprint", [True, False])
def test_quadruped_poses_dfs_qpos_mimic_floor_height_and_real_mujoco(tmp_path, footprint):
    mujoco = pytest.importorskip("mujoco")
    import numpy as np

    sb, toml = _quadruped_scene_and_toml(footprint=footprint)
    sb.write_cache(tmp_path / "cache")
    cfg_path = tmp_path / "robot.toml"
    cfg_path.write_text(toml, encoding="utf-8")
    _write_quadruped_daes(tmp_path)

    assert cli.main(["build", "--config", str(cfg_path)]) == 0
    xml_path = tmp_path / "quad_bot.xml"
    scene_path = tmp_path / "scene.xml"
    root = ET.parse(xml_path).getroot()
    keys = root.findall("keyframe/key")
    assert [k.get("name") for k in keys] == ["crouch", "stand"]

    # 用真实 MuJoCo 编译 scene.xml，逐项核对：
    # 1) keyframe 0 是 crouch、keyframe 1 是 stand；
    # 2) 每个关节在 keyframe 中的 qpos 与配置角度完全吻合（证明 DFS 顺序与 MuJoCo jnt_qposadr 100% 对齐！）；
    # 3) mimic 从动关节 grip_slave 在 keyframe 0/1 下的等式约束初始残差为 0；
    # 4) velocity 执行器 spin_joint 的 ctrl 为 0，position 执行器的 ctrl 与目标弧度一致；
    # 5) 屈膝 crouch 姿态下 z_base 自动下移，使四足最低碰撞点恰好贴在 floor_z 上（既不悬空跌落也不穿地）！
    m = mujoco.MjModel.from_xml_path(str(scene_path))
    d = mujoco.MjData(m)
    assert m.nkey == 2
    floor_id = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, "floor")
    floor_z = float(m.geom_pos[floor_id][2])

    # Key 0: crouch (hip = 35°, knee = -70°, spin_joint = 90°, grip_master = -10°, grip_slave = -1.5*(-10)+6 = +21°)
    mujoco.mj_resetDataKeyframe(m, d, 0)
    mujoco.mj_forward(m, d)

    def j_qpos(jname: str) -> float:
        jid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jname)
        return float(d.qpos[m.jnt_qposadr[jid]])

    for tag in ("fl", "fr", "rl", "rr"):
        assert j_qpos(f"{tag}_hip") == pytest.approx(math.radians(35.0), abs=1e-7)
        assert j_qpos(f"{tag}_knee") == pytest.approx(math.radians(-70.0), abs=1e-7)
    assert j_qpos("spin_joint") == pytest.approx(math.radians(90.0), abs=1e-7)
    assert j_qpos("grip_master") == pytest.approx(math.radians(-10.0), abs=1e-7)
    assert j_qpos("grip_slave") == pytest.approx(math.radians(21.0), abs=1e-7)

    # mimic 等式约束残差 == 0（0 snap）
    for eq_id in range(m.neq):
        if m.eq_type[eq_id] == mujoco.mjtEq.mjEQ_JOINT:
            j1, j2 = int(m.eq_obj1id[eq_id]), int(m.eq_obj2id[eq_id])
            q1, q2 = float(d.qpos[m.jnt_qposadr[j1]]), float(d.qpos[m.jnt_qposadr[j2]])
            c0, c1 = float(m.eq_data[eq_id][0]), float(m.eq_data[eq_id][1])
            assert abs(q1 - (c0 + c1 * q2)) < 1e-8

    # ctrl 向量：spin_joint (velocity) 为 0，position 执行器等于各自目标角
    for a in range(m.nu):
        aname = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, a)
        if aname == "spin_joint":
            assert float(d.ctrl[a]) == 0.0
        elif aname.endswith("_hip"):
            assert float(d.ctrl[a]) == pytest.approx(math.radians(35.0), abs=1e-7)
        elif aname.endswith("_knee"):
            assert float(d.ctrl[a]) == pytest.approx(math.radians(-70.0), abs=1e-7)
        elif aname == "grip_master":
            assert float(d.ctrl[a]) == pytest.approx(math.radians(-10.0), abs=1e-7)

    # 检查 crouch 姿态下屈膝导致足端相对躯干上抬：z_base < -0.03 m，且最低碰撞胶囊紧贴 floor_z（误差 < 0.2 mm）！
    z_base_crouch = float(d.qpos[2])
    assert z_base_crouch < -0.03
    col_bottoms = []
    for g in range(m.ngeom):
        if m.geom_group[g] != 3:
            continue
        pos = d.geom_xpos[g]
        mat = d.geom_xmat[g].reshape(3, 3)
        gtype = m.geom_type[g]
        sz = m.geom_size[g]
        if gtype == mujoco.mjtGeom.mjGEOM_CAPSULE:
            u_z = float(mat[2, 2])
            col_bottoms.append(float(pos[2]) - abs(u_z) * float(sz[1]) - float(sz[0]))
        elif gtype == mujoco.mjtGeom.mjGEOM_SPHERE:
            col_bottoms.append(float(pos[2]) - float(sz[0]))
        elif gtype == mujoco.mjtGeom.mjGEOM_BOX:
            col_bottoms.append(float(pos[2]) - float(np.abs(mat[2, :]) @ sz[:3]))
    assert min(col_bottoms) == pytest.approx(floor_z, abs=2e-4)

    # mujoco_check.json 已经真的跑了 sim_default_pose 2.0 秒仿真并通过！
    chk = json.loads((tmp_path / "cache" / "build" / "mujoco_check.json").read_text(encoding="utf-8"))
    assert chk["status"] == "ok", chk["messages"]
    assert "sim_default_pose" in chk and chk["sim_default_pose"]["seconds"] == 2.0
    # 2 秒仿真后躯干高度稳定保持在起始高度附近（没有跌落也没有弹飞）
    assert abs(chk["sim_default_pose"]["root_z_m"] - chk["sim_default_pose"]["root_start_z_m"]) < 0.02

    rep_md = (tmp_path / "report.md").read_text(encoding="utf-8")
    assert "crouch（默认姿态，keyframe 0）" in rep_md
    assert "mj_resetDataKeyframe" in rep_md


def test_keyframe_without_actuators_and_unstable_default_pose_w903(tmp_path):
    mujoco = pytest.importorskip("mujoco")

    sb, toml = _quadruped_scene_and_toml(footprint=True)
    no_act = toml + '[mujoco]\nactuators = "none"\n'
    m_obj, d_obj = model_of(tmp_path, sb.build(), no_act)
    assert m_obj is not None and not d_obj.has_errors
    xml_no_act = mjcf.mjcf_text(m_obj, Diagnostics())
    # actuators = "none" 时 <key> 不写空 ctrl=""，且无 DAE 时靠 Structure 兜底照样算出屈膝下沉的 z_base < -0.03！
    k0 = ET.fromstring(xml_no_act.encode("utf-8")).find("keyframe/key")
    assert k0 is not None and k0.get("ctrl") is None
    z_base_fallback = float(k0.get("qpos").split()[2])
    assert z_base_fallback < -0.03
    compiled = mujoco.MjModel.from_xml_string(xml_no_act)
    assert compiled.nkey == 2 and compiled.nu == 0

    # 故意篡改输出 XML 里 keyframe 0 的 z_base 为地下深处，检验 mjcheck 对不稳定默认姿态报 W903
    out_bad = tmp_path / "bad_pose"
    _write_quadruped_daes(out_bad)
    for k in m_obj.plan.links:
        m_obj.plan.meshes[k.name] = [REF]
        dae = out_bad / "meshes" / f"{k.name}.dae"
        v, t = dae_triangles(dae)
        write_stl(dae.with_suffix(".stl"), ((v[a], v[b], v[c]) for a, b, c in t))
    bad_xml = mjcf.mjcf_text(m_obj, Diagnostics(), output_dir=out_bad)
    # 把默认姿态 keyframe 0 的 z_base 改成穿到地面以下 -2.0 m，使 CAD 姿态和加载姿态都稳定，唯独默认姿态 keyframe 0 穿地失败！
    bad_xml = bad_xml.replace('<key name="crouch" qpos="0 0 ', '<key name="crouch" qpos="0 0 -2.000000 ', 1)
    # 去掉原 z_base 数字
    parts = bad_xml.split('<key name="crouch" qpos="0 0 -2.000000 ', 1)
    rest_tokens = parts[1].split(" ", 1)
    bad_xml = parts[0] + '<key name="crouch" qpos="0 0 -2.000000 ' + rest_tokens[1]
    (out_bad / "quad_bot.xml").write_text(bad_xml, encoding="utf-8")
    boxes = mjcf.link_boxes(m_obj, out_bad)
    (out_bad / "scene.xml").write_text(mjcf.scene_text(m_obj, mjcf.floor_height_m(m_obj, boxes)[0], boxes), encoding="utf-8")

    d_chk = Diagnostics()
    chk_res = mjcheck.run_check(m_obj, out_bad, tmp_path / "bad_build", d_chk, find=lambda tried=None, tick=None: [sys.executable])
    assert chk_res["status"] == "unstable"
    assert "W903" in d_chk.codes()
    assert any("从默认姿态 crouch（keyframe 0）起跑" in msg for msg in chk_res["messages"])


def test_cross_domain_and_chained_mimic_pose_and_fixed_base_branch_dfs(tmp_path):
    """覆盖：固定底座分叉机械臂（[[joint]] 顺序 ≠ DFS 顺序）+ 转动→滑动跨量纲 mimic + 三级链式 mimic 的 <keyframe> 与真实 MuJoCo 零残差。"""
    mujoco = pytest.importorskip("mujoco")

    sb = SceneBuilder("branch_arm")
    sb.place(sb.component("Base", [box((120, 120, 20))]), index=1)
    sb.place(sb.component("Turret", [cyl(30, 40, axis="z")]), xyz=(0, 0, 30), index=1)
    sb.place(sb.component("LeftFinger", [box((12, 12, 40))]), xyz=(0, 30, 70), index=1)
    sb.place(sb.component("LeftTip", [box((10, 10, 20))]), xyz=(0, 30, 100), index=1)
    sb.place(sb.component("RightSlide", [box((12, 12, 40))]), xyz=(0, -30, 70), index=1)
    sb.place(sb.component("ChainTail", [box((10, 10, 20))]), xyz=(0, -30, 100), index=1)

    # 故意先声明两个根部子分支（left_j, right_slide），再补 left_j 的子关节 left_tip（迫使扁平顺序 != DFS 顺序）
    toml = """[robot]
name = "branch_arm"
front = "+X"
up = "+Z"
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["Base"]
collision = "box"
[[link]]
name = "turret_link"
parts = ["Turret"]
collision = "cylinder"
[[link]]
name = "left_link"
parts = ["LeftFinger"]
collision = "capsule"
[[link]]
name = "left_tip_link"
parts = ["LeftTip"]
collision = "sphere"
[[link]]
name = "right_slide_link"
parts = ["RightSlide"]
collision = "box"
[[link]]
name = "chain_tail_link"
parts = ["ChainTail"]
collision = "sphere"
[[joint]]
name = "turret_j"
type = "revolute"
parent = "base_link"
child = "turret_link"
axis = "+Z"
origin = { feature = "point", xyz_mm = [0, 0, 20] }
limit = { lower_deg = -180, upper_deg = 180, effort = 20, velocity_deg_s = 180 }
[[joint]]
name = "left_j"
type = "revolute"
parent = "turret_link"
child = "left_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 30, 50] }
limit = { lower_deg = -90, upper_deg = 90, effort = 10, velocity_deg_s = 180 }
[[joint]]
name = "right_slide"
type = "prismatic"
parent = "turret_link"
child = "right_slide_link"
axis = "+Z"
origin = { feature = "point", xyz_mm = [0, -30, 50] }
limit = { lower_mm = -30, upper_mm = 60, effort = 25, velocity_mm_s = 150 }
mimic = { joint = "left_j", multiplier = 0.5, offset_mm = 5 }
[[joint]]
name = "left_tip"
type = "revolute"
parent = "left_link"
child = "left_tip_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 30, 90] }
limit = { lower_deg = -90, upper_deg = 90, effort = 5, velocity_deg_s = 180 }
[[joint]]
name = "chain_tail"
type = "revolute"
parent = "right_slide_link"
child = "chain_tail_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, -30, 90] }
limit = { lower_deg = -180, upper_deg = 180, effort = 5, velocity_deg_s = 180 }
mimic = { joint = "right_slide", multiplier = 2.0, offset_deg = -4 }
[[pose]]
name = "work"
default = true
joints = { turret_j = 30, left_j = 40, left_tip = -25 }
"""
    m_obj, d_obj = model_of(tmp_path, sb.build(), toml)
    assert m_obj is not None and not d_obj.has_errors, d_obj.format_text()
    mj_xml = mjcf.mjcf_text(m_obj, Diagnostics())
    mj_m = mujoco.MjModel.from_xml_string(mj_xml)
    mj_d = mujoco.MjData(mj_m)
    mujoco.mj_resetDataKeyframe(mj_m, mj_d, 0)
    mujoco.mj_forward(mj_m, mj_d)

    def qv(jn: str) -> float:
        jid = mujoco.mj_name2id(mj_m, mujoco.mjtObj.mjOBJ_JOINT, jn)
        return float(mj_d.qpos[mj_m.jnt_qposadr[jid]])

    assert qv("turret_j") == pytest.approx(math.radians(30.0), abs=1e-7)
    assert qv("left_j") == pytest.approx(math.radians(40.0), abs=1e-7)
    assert qv("left_tip") == pytest.approx(math.radians(-25.0), abs=1e-7)
    # right_slide = 0.5 * 40 + 5 = 25 mm = 0.025 m
    assert qv("right_slide") == pytest.approx(0.025, abs=1e-6)
    # chain_tail = 2.0 * 25 - 4 = 46 deg
    assert qv("chain_tail") == pytest.approx(math.radians(46.0), abs=1e-6)
    for eq_id in range(mj_m.neq):
        j1, j2 = int(mj_m.eq_obj1id[eq_id]), int(mj_m.eq_obj2id[eq_id])
        q1, q2 = float(mj_d.qpos[mj_m.jnt_qposadr[j1]]), float(mj_d.qpos[mj_m.jnt_qposadr[j2]])
        c0, c1 = float(mj_m.eq_data[eq_id][0]), float(mj_m.eq_data[eq_id][1])
        assert abs(q1 - (c0 + c1 * q2)) < 1e-6


def test_meshless_and_degenerate_point_primitives_stay_safe(tmp_path):
    mujoco = pytest.importorskip("mujoco")

    sb = SceneBuilder("degen")
    sb.place(sb.component("Base", [box((100, 100, 20))]), index=1)
    toml = (MINI + '[base]\nlink = "base_link"\n'
            '[[link]]\nname = "base_link"\nparts = ["Base"]\ncollision = "box"\n'
            '[[link]]\nname = "empty_cyl"\ncollision = "cylinder"\n'
            '[[joint]]\nname = "j"\ntype = "fixed"\nparent = "base_link"\nchild = "empty_cyl"\n')
    m_obj, d_obj = model_of(tmp_path, sb.build(), toml)
    assert m_obj is not None and not d_obj.has_errors
    # empty_cyl 没有网格：URDF 与 MJCF 都像无网格 link 一样省略碰撞体
    m_obj.plan.meshes["base_link"] = [REF]
    assert "<collision>" in urdf.urdf_text(m_obj, tmp_path)
    uroot = ET.fromstring(urdf.urdf_text(m_obj, tmp_path).encode("utf-8"))
    empty_el = next(el for el in uroot.findall("link") if el.get("name") == "empty_cyl")
    assert empty_el.find("collision") is None

    # 单点退化几何（尺寸为 0）在四种形状下都应用 1e-4 m 下限，真 MuJoCo 都能编译通过
    _write_box_dae(tmp_path / "tiny" / "meshes" / "vis.dae", (10.0, 10.0, 10.0))
    verts, tris = dae_triangles(tmp_path / "tiny" / "meshes" / "vis.dae")
    write_stl(tmp_path / "tiny" / "meshes" / "base_link.stl", ((verts[a], verts[b], verts[c]) for a, b, c in tris))
    base_lk = next(k for k in m_obj.links if k.name == "base_link")
    for shape in ("box", "sphere", "cylinder", "capsule"):
        base_lk.collision_shape = shape
        base_lk.prim_points = ((10.0, -20.0, 30.0),)
        fit = urdf.fit_primitive(m_obj, base_lk, tmp_path / "no_meshes")
        assert fit is not None and all(s >= 1e-4 for s in fit.size)
        assert lint_urdf_text(urdf.urdf_text(m_obj, tmp_path / "no_meshes")) == []
        xml_txt = mjcf.mjcf_text(m_obj, Diagnostics(), output_dir=tmp_path / "no_meshes")
        (tmp_path / "tiny" / "r.xml").write_text(xml_txt, encoding="utf-8")
        mujoco.MjModel.from_xml_path(str(tmp_path / "tiny" / "r.xml"))


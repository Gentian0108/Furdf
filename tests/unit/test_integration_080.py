"""0.8.0 跨四特性端到端集成测试：
1) CAD 零件/实例外观色扫描 → 多材质 DAE 与 visual_colors ("cad" / "links" / user_color) 数据桥；
2) 基础几何体碰撞（底座 "box"、大小腿 "capsule"、四轮 "cylinder"、装饰护板 false）与无 CoACD 构建；
3) 内置核实电机库（髋关节 dm_j4340_24v、轮毂电机 robstride_02）与内置双目/RGB-D 相机库（zed_2i、orbbec_gemini_335 含 IMU）；
4) [[pose]] 预设与默认下蹲姿态（default = true → keyframe 0、mimic 自动推算、自由底座贴地高度修正与真实 MuJoCo 2s 稳定性校验）。
"""
from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

import furdf
from fakes.adsk import build as fake_build
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import cli, config, decomp, fill, meshplan, mjcf, model, pipeline, structure, urdf, vec
from furdf.core.diag import Diagnostics
from furdf.core.meshfmt import REC, DaeWriter, dae_material_groups, read_stl
from helpers.private import private_words
from helpers.tools import TOOL
from helpers.urdf_rules import lint_urdf_text

BLACK_ANODIZED = (0.12, 0.12, 0.15, 1.0)
CRIMSON_ACCENT = (0.88, 0.14, 0.16, 1.0)
SILVER_RAIL = (0.76, 0.78, 0.80, 1.0)
BLUE_OVERRIDE = (0.18, 0.42, 0.90, 1.0)
YELLOW_CAD = (0.92, 0.80, 0.12, 1.0)
GREEN_USER = (0.20, 0.78, 0.35)
LIMB_GRAY = (0.22, 0.24, 0.28, 1.0)
TIRE_CHARCOAL = (0.15, 0.15, 0.16, 1.0)


def _zed_2i_bodies() -> list[dict]:
    """Stereolabs ZED 2i 官方 STEP B-Rep 包围盒与螺孔圆柱。"""
    housing = box((175.2482, 37.2980, 30.2505), center=(-36.6542, -14.1446, 6.38955), name="ZED 2i Housing", density_g_cm3=1.2)
    usb_boss = box((28.1981, 5.7040, 9.5000), center=(-36.65385, 7.3564, 1.7895), name="ZED 2i Connector Boss", density_g_cm3=1.2)
    tripod = cyl(2.5578, 6.5, axis="z", center=(-36.6538, -17.2993, -4.9857), name="1/4-20螺孔")
    housing["cylinders"] = list(tripod["cylinders"])
    housing["color"] = list(BLACK_ANODIZED)
    usb_boss["color"] = list(SILVER_RAIL)
    return [housing, usb_boss]


def _gemini_335_bodies() -> list[dict]:
    """Orbbec Gemini 335 官方 STEP B-Rep 机壳与前盖玻璃。"""
    housing = box((89.4596, 25.0247, 30.0000), center=(0.0, -0.00005, -3.6500), name="前壳与后壳", density_g_cm3=1.2)
    glass = box((83.4270, 18.7062, 0.7000), center=(0.0, 0.0, 10.6500), name="前盖玻璃", density_g_cm3=1.2)
    tripod = cyl(4.0, 7.399, axis="y", center=(0.0, -8.6004, -8.7500), name="1/4-20螺孔")
    housing["cylinders"] = list(tripod["cylinders"])
    housing["color"] = list(SILVER_RAIL)
    glass["color"] = list(BLACK_ANODIZED)
    return [housing, glass]


def _crouch_rover_builder(include_cameras: bool = True) -> SceneBuilder:
    """四轮双腿对称下蹲底盘总装：带多材质 CAD 外观色与实例级颜色覆盖。"""
    sb = SceneBuilder("crouch_rover.f3d")

    deck = dict(box((140, 100, 24), center=(0, 0, 232), name="主底板", density_g_cm3=1.6, material="铝合金"), color=list(BLACK_ANODIZED))
    bay = dict(box((100, 80, 16), center=(0, 0, 252), name="电池仓", density_g_cm3=1.4, material="铝合金"), color=list(BLACK_ANODIZED))
    accent = dict(box((56, 46, 8), center=(0, 0, 264), name="顶盖装饰块", density_g_cm3=1.2, material="ABS"), color=list(CRIMSON_ACCENT))
    c_chassis = sb.component("ChassisAssy", [deck, bay, accent])

    rail_body = dict(box((100, 10, 14), name="侧护条", density_g_cm3=1.5, material="铝合金"), color=list(SILVER_RAIL))
    c_rail = sb.component("SideRail", [rail_body])

    bumper_body = dict(box((14, 80, 16), name="后护板", density_g_cm3=1.1, material="ABS"), color=list(YELLOW_CAD))
    c_bumper = sb.component("RearBumper", [bumper_body])

    strut_body = dict(cyl(14, 150, axis="z", name="腿杆", density_g_cm3=1.6, material="碳纤管"), color=list(LIMB_GRAY))
    c_front_strut = sb.component("FrontStrut", [strut_body])
    c_rear_strut = sb.component("RearStrut", [dict(strut_body)])

    wheel_body = dict(cyl(60, 26, axis="y", name="轮胎", density_g_cm3=1.1, material="橡胶"), color=list(TIRE_CHARCOAL))
    c_wheel = sb.component("DriveWheel", [wheel_body])

    sb.place(c_chassis, index=1)
    sb.place(c_rail, xyz=(0, 55, 235), index=1)
    rail_2 = sb.place(c_rail, xyz=(0, -55, 235), index=2)
    # 实例级 CAD 外观覆盖：第二根护条在总装里改为蓝色阳极氧化
    sb._instances[rail_2]["color"] = list(BLUE_OVERRIDE)
    sb.place(c_bumper, xyz=(-80, 0, 235), index=1)

    sb.place(c_front_strut, xyz=(95, 0, 135), index=1)
    sb.place(c_rear_strut, xyz=(-105, 0, 135), index=1)
    sb.place(c_wheel, xyz=(95, 85, 60), index=1)
    sb.place(c_wheel, xyz=(95, -85, 60), index=2)
    sb.place(c_wheel, xyz=(-105, 85, 60), index=3)
    sb.place(c_wheel, xyz=(-105, -85, 60), index=4)

    if include_cameras:
        # ZED 2i 朝前（+X）：CAD -Y 为镜头前向、-Z 为光学下向 -> rpy=(0, 0, 90)
        sb.place(sb.component("ZED_2i_Front", _zed_2i_bodies()), xyz=(30, 0, 290), rpy_deg=(0, 0, 90), index=1)
        # Orbbec Gemini 335 朝前（+X）：CAD +Z 为镜头前向、-Y 为光学下向 -> rpy=(90, 0, 90)
        sb.place(sb.component("Orbbec_Gemini_335_Front", _gemini_335_bodies()), xyz=(-35, 0, 290), rpy_deg=(90, 0, 90), index=1)

    return sb


def _rover_toml(visual_colors: str = "cad", include_cameras: bool = True) -> str:
    cam_block = ""
    if include_cameras:
        cam_block = """
[[sensor]]
name = "front_zed_link"
parent = "base_link"
type = "zed_2i"
part = "ZED_2i_Front*"

[[sensor]]
name = "front_g335_link"
parent = "base_link"
type = "orbbec_gemini_335"
part = "Orbbec_Gemini_335_Front*"
"""
    return f"""[robot]
name = "crouch_rover"
output = "."
front = "+X"
up = "+Z"
visual_colors = "{visual_colors}"

[base]
link = "base_link"
footprint = true
ground = {{ height_mm = 0.0 }}

[[link]]
name = "base_link"
parts = ["ChassisAssy", "SideRail:*"]
collision = "box"

[[link]]
name = "bumper_link"
parts = ["RearBumper"]
color = [{GREEN_USER[0]}, {GREEN_USER[1]}, {GREEN_USER[2]}]
collision = false

[[link]]
name = "front_leg"
parts = ["FrontStrut"]
collision = "capsule"

[[link]]
name = "rear_leg"
parts = ["RearStrut"]
collision = "capsule"

[[link]]
name = "wheel_fl"
parts = ["DriveWheel:1"]
collision = "cylinder"

[[link]]
name = "wheel_fr"
parts = ["DriveWheel:2"]
collision = "cylinder"

[[link]]
name = "wheel_rl"
parts = ["DriveWheel:3"]
collision = "cylinder"

[[link]]
name = "wheel_rr"
parts = ["DriveWheel:4"]
collision = "cylinder"

[[joint]]
name = "bumper_joint"
type = "fixed"
parent = "base_link"
child = "bumper_link"

[[joint]]
name = "hip_front_joint"
type = "revolute"
parent = "base_link"
child = "front_leg"
origin = {{ feature = "point", xyz_mm = [95, 0, 210] }}
axis = "+Y"
motor = "dm_j4340_24v"
limit = {{ lower_deg = -55, upper_deg = 55 }}
damping = 0.5

[[joint]]
name = "hip_rear_joint"
type = "revolute"
parent = "base_link"
child = "rear_leg"
origin = {{ feature = "point", xyz_mm = [-105, 0, 210] }}
axis = "+Y"
limit = {{ lower_deg = -55, upper_deg = 55, effort = 27, velocity_deg_s = 315 }}
mimic = {{ joint = "hip_front_joint", multiplier = -1, offset_deg = 0 }}
damping = 0.5

[[joint]]
name = "wheel_fl_joint"
type = "continuous"
parent = "front_leg"
child = "wheel_fl"
axis = {{ feature = "largest_cylinder", part = "DriveWheel:1", direction = "left" }}
motor = "robstride_02"
damping = 0.05

[[joint]]
name = "wheel_fr_joint"
type = "continuous"
parent = "front_leg"
child = "wheel_fr"
axis = {{ feature = "largest_cylinder", part = "DriveWheel:2", direction = "left" }}
motor = "robstride_02"
damping = 0.05

[[joint]]
name = "wheel_rl_joint"
type = "continuous"
parent = "rear_leg"
child = "wheel_rl"
axis = {{ feature = "largest_cylinder", part = "DriveWheel:3", direction = "left" }}
motor = "robstride_02"
damping = 0.05

[[joint]]
name = "wheel_rr_joint"
type = "continuous"
parent = "rear_leg"
child = "wheel_rr"
axis = {{ feature = "largest_cylinder", part = "DriveWheel:4", direction = "left" }}
motor = "robstride_02"
damping = 0.05
{cam_block}
[[mujoco.actuator]]
joint = "hip_front_joint"
kp = 120.0

[[pose]]
name = "stand"
joints = {{ hip_front_joint = 0 }}

[[pose]]
name = "crouch"
default = true
joints = {{ hip_front_joint = -30 }}
"""


def _seed_multimaterial_link_meshes(work: Path, plan_obj: model.BuildPlan) -> None:
    """按 link_meshes.py 同一变换规则，把缓存里的零件 STL 写成多材质 DAE（mjcf 步骤自动由此生成 STL）。"""
    by_link = {k.name: k for k in plan_obj.links}
    use_cad = plan_obj.visual_colors == "cad"
    meshes_out = work / "meshes"
    meshes_out.mkdir(parents=True, exist_ok=True)
    for link_name, refs in plan_obj.meshes.items():
        if not refs:
            continue
        lk = by_link[link_name]
        base_rgba = lk.color or (0.7, 0.7, 0.7, 1.0)
        use_part_colors = use_cad and not lk.user_color
        writer = DaeWriter(meshes_out / f"{link_name}.dae", base_rgba, 0.001)
        for ref in refs:
            recs = read_stl(work / "cache" / "meshes" / ref.file)
            verts: list[vec.Vec] = []
            norms: list[vec.Vec] = []
            idx_tris: list[tuple[tuple[int, int], tuple[int, int], tuple[int, int]]] = []
            for t in REC.iter_unpack(recs):
                a0, b0, c0 = (t[3], t[4], t[5]), (t[6], t[7], t[8]), (t[9], t[10], t[11])
                a = vec.mat4_apply(ref.transform, vec.mul(a0, ref.unit_mm))
                b = vec.mat4_apply(ref.transform, vec.mul(b0, ref.unit_mm))
                c = vec.mat4_apply(ref.transform, vec.mul(c0, ref.unit_mm))
                if ref.mirrored:
                    b, c = c, b
                n_raw = vec.cross(vec.sub(b, a), vec.sub(c, a))
                n = vec.norm(n_raw) if vec.length(n_raw) > 1e-12 else (0.0, 0.0, 1.0)
                ni = len(norms)
                norms.append(n)
                vi = len(verts)
                verts.extend((a, b, c))
                idx_tris.append(((vi, ni), (vi + 1, ni), (vi + 2, ni)))
            part_rgba = ref.color if (use_part_colors and ref.color is not None) else None
            writer.add(verts, norms, idx_tris, rgba=part_rgba)
        writer.close()


def _prepare_work(work: Path, sb: SceneBuilder, toml_text: str) -> tuple[Path, structure.Structure]:
    from furdf.fusion import scan

    sb.write_cache(work / "cache")
    design = fake_build.design_from_dict(sb.to_dict())
    raw = scan.scan_design(design, design.parentDocument)
    st = structure.loads(raw)
    structure.save(st, work / "cache" / "structure.json")
    cfg_path = work / "crouch_rover.toml"
    cfg_path.write_text(toml_text, encoding="utf-8")
    return cfg_path, st


def test_cross_feature_080_end_to_end_pipeline(fake_adsk, fake_coacd, tmp_path):
    fake_adsk()
    sb = _crouch_rover_builder(include_cameras=True)
    work = tmp_path / "work_080"
    cfg_path, st = _prepare_work(work, sb, _rover_toml(visual_colors="cad", include_cameras=True))

    # 1) 填写材料与提示词预算：ZED 2i / Orbbec Gemini 335 候选外壳尺寸核对通过，且提示词不超上限
    fill.write_materials(work, st, TOOL)
    st_txt = (work / "structure.txt").read_text(encoding="utf-8")
    prompt_txt = (work / "prompt.md").read_text(encoding="utf-8")
    fmt_txt = (work / "furdf_format.md").read_text(encoding="utf-8")
    assert "zed_2i（verified）" in st_txt and "orbbec_gemini_335（verified）" in st_txt
    assert st_txt.count("尺寸相符") == 2
    assert "`dm_j4340_24v`" in fmt_txt and "`robstride_02`" in fmt_txt
    assert len(prompt_txt) <= fill.PROMPT_MAX_CHARS
    assert private_words(fmt_txt) == []

    assert cli.main(["check", "--config", str(cfg_path)]) == 0

    # 先跑 plan 步骤以填充 plan.meshes（含 CAD 外观色）与主色提升，再据此生成多材质 DAE + STL 并写入地面最低点 0.0 mm
    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx0 = pipeline.make_context(cfg_path, TOOL, in_blender=False)
        assert pipeline.run_pipeline(ctx0, until="plan", force=True)
    finally:
        pipeline.reset()

    plan_obj = model.load_plan(work / "cache" / "build" / "plan.json")
    _seed_multimaterial_link_meshes(work, plan_obj)

    # 跑完整核心流水线（含 urdf -> decompose -> mjcf -> report）
    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx = pipeline.make_context(cfg_path, TOOL, in_blender=False)
        ok = pipeline.run_pipeline(ctx, force=True)
    finally:
        pipeline.reset()
    assert ok and not ctx.diags.has_errors, ctx.diags.format_text()

    # 2) CAD 零件外观色验证：
    #    - base_link.dae 保留 4 种材质（黑铝底板+电池仓、鲜红装饰块、银色左护条、实例级覆盖蓝色右护条），且主色提升为众数黑铝
    #    - bumper_link 手写 color 优先（user_color = True），单材质绿色
    base_groups = dae_material_groups(work / "meshes" / "base_link.dae")
    assert len(base_groups) == 4
    seen_rgbas = {tuple(round(c, 2) for c in rgba) for rgba, _ in base_groups}
    assert seen_rgbas == {
        tuple(round(c, 2) for c in BLACK_ANODIZED),
        tuple(round(c, 2) for c in CRIMSON_ACCENT),
        tuple(round(c, 2) for c in SILVER_RAIL),
        tuple(round(c, 2) for c in BLUE_OVERRIDE),
    }
    bumper_groups = dae_material_groups(work / "meshes" / "bumper_link.dae")
    assert len(bumper_groups) == 1
    assert bumper_groups[0][0][:3] == pytest.approx(GREEN_USER, abs=1e-3)

    final_model = model.load_model(work / "cache" / "build" / "model.json")
    links_by_name = {k.name: k for k in final_model.links}
    assert links_by_name["base_link"].color == pytest.approx(BLACK_ANODIZED, abs=3e-3)
    assert links_by_name["bumper_link"].user_color is True
    assert links_by_name["bumper_link"].color[:3] == pytest.approx(GREEN_USER, abs=1e-3)

    # 3) 凸分解跳过验证：底座(box)、双腿(capsule)、四轮(cylinder)、护板(false) 全部跳过 CoACD，仅两台相机外壳走网格分解
    decomp_info = json.loads((work / "cache" / "build" / "decompose.json").read_text(encoding="utf-8"))
    decomp_links = {r["link"] for r in decomp_info["links"]}
    assert decomp_links == {"front_zed_link", "front_g335_link"}

    # 4) URDF 几何体碰撞、电机限位与相机坐标系/库质量验证
    urdf_path = work / "crouch_rover.urdf"
    urdf_xml = urdf_path.read_text(encoding="utf-8")
    assert lint_urdf_text(urdf_xml) == []
    uroot = ET.fromstring(urdf_xml)
    ulinks = {el.get("name"): el for el in uroot.findall("link")}
    assert {"front_zed_link", "front_zed_right_link", "front_g335_link", "front_g335_color_link", "front_g335_imu_link"} <= set(ulinks)
    assert float(ulinks["front_zed_link"].find("./inertial/mass").get("value")) == pytest.approx(0.229)
    assert float(ulinks["front_g335_link"].find("./inertial/mass").get("value")) == pytest.approx(0.097)

    assert ulinks["bumper_link"].find("collision") is None
    assert ulinks["base_link"].find("./collision/geometry/box") is not None
    # URDF capsule 拆为 1 个圆柱 + 2 个球帽（共 3 个 <collision>）
    leg_cols = ulinks["front_leg"].findall("collision")
    assert len(leg_cols) == 3
    assert sum(c.find("./geometry/cylinder") is not None for c in leg_cols) == 1
    assert sum(c.find("./geometry/sphere") is not None for c in leg_cols) == 2
    wheel_cyl = ulinks["wheel_fl"].find("./collision/geometry/cylinder")
    assert wheel_cyl is not None
    assert float(wheel_cyl.get("radius")) == pytest.approx(0.060, abs=5e-4)
    assert float(wheel_cyl.get("length")) == pytest.approx(0.026, abs=5e-4)

    ujoints = {el.get("name"): el for el in uroot.findall("joint")}
    hip_lim = ujoints["hip_front_joint"].find("limit")
    assert float(hip_lim.get("effort")) == pytest.approx(27.0)
    assert float(hip_lim.get("velocity")) == pytest.approx(math.radians(315.0), rel=1e-5)
    wheel_lim = ujoints["wheel_fl_joint"].find("limit")
    assert float(wheel_lim.get("effort")) == pytest.approx(17.0)
    assert float(wheel_lim.get("velocity")) == pytest.approx(math.radians(2460.0), rel=1e-5)

    # 5) MJCF 对账、原生几何体碰撞、电机转子惯量、相机 fovy / IMU <sensor> 与 [[pose]] <keyframe> 验证
    mjcf_path = work / "crouch_rover.xml"
    assert mjcf.structure_diffs(mjcf.read_mjcf(mjcf_path), urdf.read_urdf(urdf_path)) == []
    mroot = ET.fromstring(mjcf_path.read_text(encoding="utf-8"))

    prim_types = {
        b.get("name"): [g.get("type") for g in b.findall("geom") if g.get("group") == "3"]
        for b in mroot.findall(".//body")
    }
    assert prim_types["base_link"] == ["box"]
    assert prim_types["front_leg"] == ["capsule"]
    assert prim_types["rear_leg"] == ["capsule"]
    for wn in ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"):
        assert prim_types[wn] == ["cylinder"]

    # 电机 armature：wheel_fl_joint = robstride_02 的 0.0042；hip_front_joint = dm_j4340_24v 的 0.032 + mimic 从动惯量补偿
    mjoints = {j.get("name"): j for j in mroot.findall(".//joint") if j.get("name")}
    assert float(mjoints["wheel_fl_joint"].get("armature")) == pytest.approx(0.0042, rel=1e-5)
    assert float(mjoints["hip_front_joint"].get("armature")) > 0.032

    # 4 台相机（ZED 2i 左右目 70°、Gemini 335 深度 65° + 彩色 55°）与 Gemini 335 的 3 项 IMU 传感器（ZED 2i 无静态 IMU）
    cams = {el.get("name"): float(el.get("fovy")) for el in mroot.findall(".//camera")}
    assert cams == pytest.approx({
        "front_zed_link_cam": 70.0,
        "front_zed_right_link_cam": 70.0,
        "front_g335_link_cam": 65.0,
        "front_g335_color_link_cam": 55.0,
    })
    sensors_el = mroot.find("sensor")
    assert sensors_el is not None
    assert [(c.tag, c.get("name")) for c in sensors_el] == [
        ("accelerometer", "front_g335_imu_accel"),
        ("gyro", "front_g335_imu_gyro"),
        ("framequat", "front_g335_imu_quat"),
    ]

    # <keyframe>：crouch (default = true) 排在 key 0，mimic 后腿自动推算为 +30°，自由底座根 Z 自动下调约 20.1 mm 贴地
    keys = mroot.findall("./keyframe/key")
    assert [k.get("name") for k in keys] == ["crouch", "stand"]
    q_crouch = [float(x) for x in keys[0].get("qpos").split()]
    q_stand = [float(x) for x in keys[1].get("qpos").split()]
    want_drop_m = 0.150 * (1.0 - math.cos(math.radians(30.0)))
    assert q_stand[2] == pytest.approx(0.0, abs=5e-4)
    assert q_crouch[2] == pytest.approx(-want_drop_m, abs=1e-3)
    # 关节含 -30° (-0.523599 rad) 与 mimic +30° (+0.523599 rad)；ctrl 含位置执行器 -30° 及 4 个轮速执行器 0
    assert any(abs(v - math.radians(-30.0)) < 1e-5 for v in q_crouch[7:])
    assert any(abs(v - math.radians(30.0)) < 1e-5 for v in q_crouch[7:])
    ctrl_crouch = [float(x) for x in keys[0].get("ctrl").split()]
    assert ctrl_crouch == pytest.approx([math.radians(-30.0), 0.0, 0.0, 0.0, 0.0], abs=1e-5)

    report_txt = (work / "report.md").read_text(encoding="utf-8")
    assert f"furdf {furdf.__version__}" in report_txt


def test_pure_primitive_collision_builds_mjcf_without_coacd_and_respects_links_palette(fake_adsk, tmp_path):
    """未安装 CoACD（conftest 默认 find_coacd -> None）且 visual_colors = "links" 时，纯几何体+关闭碰撞整机直接产出 MJCF，且 DAE 为单材质调色板色。"""
    fake_adsk()
    assert decomp.find_coacd() is None  # 确认当前处于无 CoACD 环境
    sb = _crouch_rover_builder(include_cameras=False)
    work = tmp_path / "work_no_coacd"
    cfg_path, _ = _prepare_work(work, sb, _rover_toml(visual_colors="links", include_cameras=False))

    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx0 = pipeline.make_context(cfg_path, TOOL, in_blender=False)
        assert pipeline.run_pipeline(ctx0, until="plan", force=True)
    finally:
        pipeline.reset()

    plan_obj = model.load_plan(work / "cache" / "build" / "plan.json")
    _seed_multimaterial_link_meshes(work, plan_obj)

    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx = pipeline.make_context(cfg_path, TOOL, in_blender=False)
        ok = pipeline.run_pipeline(ctx, force=True)
    finally:
        pipeline.reset()
    assert ok and not ctx.diags.has_errors, ctx.diags.format_text()
    assert "E904" not in ctx.diags.codes()
    assert (work / "crouch_rover.xml").is_file() and (work / "scene.xml").is_file()

    # visual_colors = "links" 时 base_link 不再按零件拆成 4 种 CAD 材质，而是单材质调色板色
    base_groups = dae_material_groups(work / "meshes" / "base_link.dae")
    assert len(base_groups) == 1
    assert base_groups[0][0][:3] == pytest.approx(meshplan.PALETTE[0], abs=1e-3)


@pytest.mark.real_mujoco
@pytest.mark.real_coacd
def test_cross_feature_080_real_coacd_and_mujoco_crouch_sim(fake_adsk, tmp_path):
    """真实 CoACD + 真实 MuJoCo 4.2.0：完整跑通 mujoco_check（含 keyframe 0 默认下蹲姿态 2.0s 自由底座仿真零警告）。"""
    mujoco = pytest.importorskip("mujoco")
    pytest.importorskip("coacd")
    fake_adsk()

    sb = _crouch_rover_builder(include_cameras=True)
    work = tmp_path / "work_real_080"
    cfg_path, _ = _prepare_work(work, sb, _rover_toml(visual_colors="cad", include_cameras=True))

    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx0 = pipeline.make_context(cfg_path, TOOL, in_blender=False)
        assert pipeline.run_pipeline(ctx0, until="plan", force=True)
    finally:
        pipeline.reset()

    plan_obj = model.load_plan(work / "cache" / "build" / "plan.json")
    _seed_multimaterial_link_meshes(work, plan_obj)

    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx = pipeline.make_context(cfg_path, TOOL, in_blender=False)
        ok = pipeline.run_pipeline(ctx, force=True)
    finally:
        pipeline.reset()

    assert ok and not ctx.diags.has_errors, ctx.diags.format_text()
    assert "W903" not in ctx.diags.codes(), ctx.diags.format_text()

    mj_res = json.loads((work / "cache" / "build" / "mujoco_check.json").read_text(encoding="utf-8"))
    assert mj_res["status"] == "ok", mj_res
    assert all(v is not None and v < 0.01 for v in mj_res["box_diffs_mm"].values()), mj_res["box_diffs_mm"]
    assert "sim_default_pose" in mj_res and mj_res["sim_default_pose"]["seconds"] == pytest.approx(2.0)

    # 直接在当前进程加载真实 MuJoCo 模型，核对 keyframe 0 复位后 mimic 等式残差、四轮贴地与相机/传感器数量
    mdl = mujoco.MjModel.from_xml_path(str(work / "scene.xml"))
    dat = mujoco.MjData(mdl)
    assert mdl.ncam == 4 and mdl.nsensor == 3 and mdl.nkey == 2 and mdl.nu == 5
    mujoco.mj_resetDataKeyframe(mdl, dat, 0)
    mujoco.mj_forward(mdl, dat)
    assert abs(float(dat.efc_pos[0])) < 1e-7 if dat.nefc > 0 else True
    for wn in ("wheel_fl", "wheel_fr", "wheel_rl", "wheel_rr"):
        bid = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, wn)
        assert float(dat.xpos[bid][2]) == pytest.approx(0.060, abs=1.5e-3), wn

"""0.9.0 跨三特性端到端集成测试：
1) [[mirror]] 单腿 -> 四足串联镜像（left_right + front_back pairs），同步展开 link / joint / site / pose / mujoco.actuator；
2) [[site]] 四足脚底触觉（kind = "touch"）、腕部六维力/力矩（kind = "force"）与夹爪中心点位（kind = "point"）；
3) 基础几何体碰撞（collision = "capsule" / "box"）+ [[pose]] default = true 默认蹲姿（keyframe 0）；
4) 完整核心流水线（plan -> model -> urdf -> decompose -> mjcf -> web_preview -> mujoco_check -> report）；
5) <robot>_preview.html 单文件离线 3D 网页预览载荷与二进制网格解压校验，以及真实 MuJoCo 4.2.0 mj_step 四足触觉力之和 = m * 9.81 物理闭环校验。
"""
from __future__ import annotations

import json
import math
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

import furdf
from fakes.adsk import build as fake_build
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import cli, mjcf, model, pipeline, report, structure, urdf, vec, web_preview
from furdf.core.meshfmt import REC, DaeWriter, read_stl
from helpers.private import private_words, sensor_words
from helpers.tools import TOOL
from helpers.urdf_rules import lint_urdf_text

TORSO_DARK = (0.14, 0.16, 0.20, 1.0)
ACCENT_ORANGE = (0.92, 0.46, 0.12, 1.0)
THIGH_SLATE = (0.28, 0.32, 0.38, 1.0)
CALF_SILVER = (0.72, 0.75, 0.79, 1.0)
ARM_BLUE = (0.20, 0.48, 0.86, 1.0)


def _quad_090_builder() -> SceneBuilder:
    """四足带背载机械腕总装：CAD 放齐四条腿零件，TOML 只写左前腿（fl_）由 [[mirror]] 展开为四足。"""
    sb = SceneBuilder("quad_090.f3d")

    hull = dict(box((220, 120, 48), center=(0, 0, 240), name="主壳体", density_g_cm3=1.4, material="铝合金"), color=list(TORSO_DARK))
    trim = dict(box((90, 70, 10), center=(20, 0, 269), name="顶饰板", density_g_cm3=1.2, material="ABS"), color=list(ACCENT_ORANGE))
    c_torso = sb.component("Torso", [hull, trim])
    sb.place(c_torso, index=1)

    for tag, lx, ly in (("FL", 110.0, 80.0), ("FR", 110.0, -80.0), ("RL", -110.0, 80.0), ("RR", -110.0, -80.0)):
        # 大腿：z ∈ [120, 240] mm（长 120 mm，半径 14 mm）
        thigh_body = dict(cyl(14.0, 120.0, axis="z", name="大腿管", density_g_cm3=1.5, material="碳纤管"), color=list(THIGH_SLATE))
        c_thigh = sb.component(f"{tag}_Thigh", [thigh_body])
        sb.place(c_thigh, xyz=(lx, ly, 180.0), index=1)

        # 小腿：z ∈ [0, 120] mm（长 120 mm，半径 12 mm），胶囊体下端球帽底点恰好贴在 z = 0 地面
        calf_body = dict(cyl(12.0, 120.0, axis="z", name="小腿管", density_g_cm3=1.5, material="碳纤管"), color=list(CALF_SILVER))
        c_calf = sb.component(f"{tag}_Calf", [calf_body])
        sb.place(c_calf, xyz=(lx, ly, 60.0), index=1)

    # 背部俯仰腕部 + 双指 + 前伸负载（产生可验证的悬臂重力与俯仰力矩）
    c_wrist = sb.component("WristAssy", [dict(box((40, 36, 28), name="腕座", density_g_cm3=1.4, material="铝合金"), color=list(ARM_BLUE))])
    c_fl = sb.component("FingerL", [dict(box((24, 8, 18), name="左指", density_g_cm3=1.2, material="铝合金"), color=list(CALF_SILVER))])
    c_fr = sb.component("FingerR", [dict(box((24, 8, 18), name="右指", density_g_cm3=1.2, material="铝合金"), color=list(CALF_SILVER))])
    c_payload = sb.component("PayloadBox", [dict(box((44, 44, 36), name="负载块", density_g_cm3=2.0, material="钢"), color=list(ACCENT_ORANGE))])

    sb.place(c_wrist, xyz=(100.0, 0.0, 280.0), index=1)
    sb.place(c_fl, xyz=(135.0, 20.0, 280.0), index=1)
    sb.place(c_fr, xyz=(135.0, -20.0, 280.0), index=1)
    sb.place(c_payload, xyz=(180.0, 0.0, 280.0), index=1)
    return sb


QUAD_090_TOML = """[robot]
name = "quad_090"
output = "."
front = "+X"
up = "+Z"
visual_colors = "cad"

[base]
link = "base_link"
footprint = true
ground = { height_mm = 0.0 }

[mujoco]
base = "free"
response_hz = 10.0

[[link]]
name = "base_link"
parts = ["Torso"]
collision = "box"

# ── 只写单侧左前腿（fl_），其余三腿由两段 [[mirror]] 自动镜像生成 ──
[[link]]
name = "fl_thigh"
parts = ["FL_Thigh"]
collision = "capsule"

[[link]]
name = "fl_calf"
parts = ["FL_Calf"]
collision = "capsule"

[[joint]]
name = "fl_hip_joint"
type = "revolute"
parent = "base_link"
child = "fl_thigh"
origin = { feature = "point", xyz_mm = [110, 80, 240] }
axis = "+Y"
limit = { lower_deg = -60, upper_deg = 60, effort = 60, velocity_deg_s = 240 }
damping = 0.6

[[joint]]
name = "fl_knee_joint"
type = "revolute"
parent = "fl_thigh"
child = "fl_calf"
origin = { feature = "point", xyz_mm = [110, 80, 120] }
axis = "+Y"
limit = { lower_deg = -90, upper_deg = 90, effort = 60, velocity_deg_s = 240 }
damping = 0.6

[[site]]
name = "fl_foot"
parent = "fl_calf"
kind = "touch"
radius_mm = 18
origin = { feature = "bbox_center", part = "FL_Calf", bbox_face = "-z" }

[[mujoco.actuator]]
joint = "fl_hip_joint"
kp = 220.0

[[mujoco.actuator]]
joint = "fl_knee_joint"
kp = 220.0

# ── 背部机械腕（带六维力/力矩传感器与夹爪中心点位） ──
[[link]]
name = "arm_wrist"
parts = ["WristAssy", "FingerL", "FingerR"]
collision = false

[[joint]]
name = "wrist_pitch_joint"
type = "revolute"
parent = "base_link"
child = "arm_wrist"
origin = { feature = "point", xyz_mm = [100, 0, 280] }
axis = "+Y"
limit = { lower_deg = -60, upper_deg = 60, effort = 50, velocity_deg_s = 180 }
damping = 0.5

[[mujoco.actuator]]
joint = "wrist_pitch_joint"
kp = 180.0

[[link]]
name = "payload_link"
parts = ["PayloadBox"]
collision = false

[[joint]]
name = "payload_weld"
type = "fixed"
parent = "arm_wrist"
child = "payload_link"

[[site]]
name = "wrist_ft"
parent = "arm_wrist"
kind = "force"
radius_mm = 8
origin = { feature = "point", xyz_mm = [100, 0, 280] }
axes = { x = "front", z = "down" }

[[site]]
name = "grasp_tcp"
parent = "arm_wrist"
kind = "point"
radius_mm = 6
origin = { from = "centroid", of = { feature = "bbox_center", parts = ["FingerL", "FingerR"] } }

# ── 精确质量规则：总质量 = 4.00 + 4*(0.35 + 0.25) + (0.24 + 0.03 + 0.03) + 1.20 = 7.90 kg ──
[[mass]]
parts = ["Torso"]
mass_kg = 4.0
source = "整机称重"

[[mass]]
parts = ["*_Thigh"]
mass_g = 350
source = "大腿称重"

[[mass]]
parts = ["*_Calf"]
mass_g = 250
source = "小腿称重"

[[mass]]
parts = ["WristAssy"]
mass_g = 240
source = "腕座称重"

[[mass]]
parts = ["FingerL", "FingerR"]
mass_g = 30
source = "手指称重"

[[mass]]
parts = ["PayloadBox"]
mass_kg = 1.2
source = "负载标定块"

# ── 预设与默认蹲姿：只写 fl_，[[mirror]] 自动补齐其余三腿对称关节角 ──
[[pose]]
name = "crouch"
default = true
joints = { fl_hip_joint = 18, fl_knee_joint = -36, wrist_pitch_joint = 0 }

[[pose]]
name = "stand"
joints = { fl_hip_joint = 0, fl_knee_joint = 0, wrist_pitch_joint = 0 }

# ── 1 条腿 -> 2 条前腿 -> 4 条腿串联镜像 ──
[[mirror]]
across = "left_right"
from = "fl_"
to = "fr_"
part_replace = [["FL_", "FR_"]]

[[mirror]]
across = "front_back"
pairs = [["fl_", "rl_"], ["fr_", "rr_"]]
part_replace = [["FL_", "RL_"], ["FR_", "RR_"]]
"""


def _seed_multimaterial_daes(work: Path, plan_obj: model.BuildPlan) -> None:
    """按 link_meshes.py 同一规则由缓存零件 STL 生成多材质 DAE（供胶囊体拟合、MJCF STL 生成与网页 3D 预览打包）。"""
    by_link = {k.name: k for k in plan_obj.links}
    meshes_out = work / "meshes"
    meshes_out.mkdir(parents=True, exist_ok=True)
    for link_name, refs in plan_obj.meshes.items():
        if not refs:
            continue
        lk = by_link[link_name]
        writer = DaeWriter(meshes_out / f"{link_name}.dae", lk.color or (0.7, 0.7, 0.7, 1.0), 0.001)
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
            writer.add(verts, norms, idx_tris, rgba=ref.color)
        writer.close()


def _prepare_quad_work(work: Path) -> Path:
    from furdf.fusion import scan

    sb = _quad_090_builder()
    sb.write_cache(work / "cache")
    design = fake_build.design_from_dict(sb.to_dict())
    raw = scan.scan_design(design, design.parentDocument)
    st = structure.loads(raw)
    structure.save(st, work / "cache" / "structure.json")
    cfg_path = work / "quad_090.toml"
    cfg_path.write_text(QUAD_090_TOML, encoding="utf-8")

    # 先跑 plan 步拿到零件网格归属与 CAD 外观色，再生成各 link 的多材质 DAE
    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx0 = pipeline.make_context(cfg_path, TOOL, in_blender=False)
        assert pipeline.run_pipeline(ctx0, until="plan", force=True), ctx0.diags.format_text()
    finally:
        pipeline.reset()

    plan_obj = model.load_plan(work / "cache" / "build" / "plan.json")
    _seed_multimaterial_daes(work, plan_obj)
    return cfg_path


def test_integration_090_pipeline_mirror_sites_capsule_and_web_preview(fake_adsk, tmp_path):
    """无需 CoACD 或外部网络：跑通完整核心流水线，核对四足镜像、胶囊体碰撞、[[site]]、网页 3D 预览与报告。"""
    assert private_words(Path(__file__).read_text(encoding="utf-8")) == []
    assert sensor_words(Path(__file__).read_text(encoding="utf-8")) == []
    fake_adsk()

    work = tmp_path / "quad_work"
    cfg_path = _prepare_quad_work(work)

    assert cli.main(["check", "--config", str(cfg_path)]) == 0
    assert cli.main(["build", "--config", str(cfg_path), "--force"]) == 0

    # 1) 核对核心产物齐全且无需 CoACD 凸分解块
    urdf_path = work / "quad_090.urdf"
    mjcf_path = work / "quad_090.xml"
    scene_path = work / "scene.xml"
    html_path = work / "quad_090_preview.html"
    rep_json_path = work / "report.json"
    rep_md_path = work / "report.md"
    for p in (urdf_path, mjcf_path, scene_path, html_path, rep_json_path, rep_md_path):
        assert p.is_file() and p.stat().st_size > 0, p
    assert not (work / "meshes" / "collision").exists()

    urdf_txt = urdf_path.read_text(encoding="utf-8")
    assert lint_urdf_text(urdf_txt) == []
    assert mjcf.structure_diffs(mjcf.read_mjcf(mjcf_path), urdf.read_urdf(urdf_path)) == []

    # 2) 核对 1 -> 4 串联镜像展开的 8 个胶囊体腿部 link、8 个腿部关节、4 个脚底触觉点位及预设姿态符号
    uroot = ET.fromstring(urdf_txt)
    mroot = ET.fromstring(mjcf_path.read_text(encoding="utf-8"))
    for leg in ("fl", "fr", "rl", "rr"):
        for seg in ("thigh", "calf"):
            lname = f"{leg}_{seg}"
            u_lk = uroot.find(f"link[@name='{lname}']")
            assert u_lk is not None
            # URDF 胶囊体拆成 1 圆柱 + 2 球帽共 3 个 collision
            assert len(u_lk.findall("collision")) == 3
            m_body = mroot.find(f".//body[@name='{lname}']")
            assert m_body is not None
            cap_geoms = [g for g in m_body.findall("geom") if g.get("group") == "3"]
            assert len(cap_geoms) == 1 and cap_geoms[0].get("type") == "capsule"
        assert mroot.find(f".//site[@name='{leg}_foot']") is not None
        assert mroot.find(f"sensor/touch[@name='{leg}_foot_touch'][@site='{leg}_foot']") is not None

    assert mroot.find("sensor/force[@name='wrist_ft_force'][@site='wrist_ft']") is not None
    assert mroot.find("sensor/torque[@name='wrist_ft_torque'][@site='wrist_ft']") is not None
    assert mroot.find(".//site[@name='grasp_tcp']") is not None

    # 9 个位置执行器（4 腿 × 2 + 1 腕部），且 [[mujoco.actuator]] 的 kp=220 已自动镜像到全部 8 个腿关节
    pos_acts = mroot.findall("actuator/position")
    assert len(pos_acts) == 9
    leg_kps = {a.get("joint"): float(a.get("kp")) for a in pos_acts if a.get("joint") != "wrist_pitch_joint"}
    assert len(leg_kps) == 8 and all(kp == pytest.approx(220.0) for kp in leg_kps.values())

    # keyframe 0 为 crouch（default = true）：前腿 (+18°, -36°)，后腿因 front_back 对称自动翻号为 (-18°, +36°)，四足高度一致
    keys = mroot.findall("keyframe/key")
    assert [k.get("name") for k in keys] == ["crouch", "stand"]
    rep = json.loads(rep_json_path.read_text(encoding="utf-8"))
    assert rep["ok"] is True and rep["tool_version"] == furdf.__version__
    assert rep["web_preview"] == "quad_090_preview.html"
    crouch_pose = rep["mujoco"]["poses"][0]
    assert crouch_pose["name"] == "crouch" and crouch_pose["default"] is True
    assert crouch_pose["joints"] == {
        "fl_hip_joint": pytest.approx(18.0),
        "fl_knee_joint": pytest.approx(-36.0),
        "fr_hip_joint": pytest.approx(18.0),
        "fr_knee_joint": pytest.approx(-36.0),
        "rl_hip_joint": pytest.approx(-18.0),
        "rl_knee_joint": pytest.approx(36.0),
        "rr_hip_joint": pytest.approx(-18.0),
        "rr_knee_joint": pytest.approx(36.0),
        "wrist_pitch_joint": pytest.approx(0.0),
    }

    # 3) 核对 report.md 与 summary_text 包含 <robot>_preview.html 与全部 6 个 [[site]]
    rep_md = rep_md_path.read_text(encoding="utf-8")
    assert f"furdf {furdf.__version__}" in rep_md
    assert "quad_090_preview.html" in rep_md
    assert "quad_090_preview.html" in report.summary_text(rep, output_dir=work)
    assert report.summary_text(rep, output_dir=work).endswith(f"报告：{rep_md_path}")
    assert {s["name"] for s in rep["sites"]} == {"fl_foot", "fr_foot", "rl_foot", "rr_foot", "wrist_ft", "grasp_tcp"}

    # 4) 核对 <robot>_preview.html 100% 离线自包含、载荷完整且内联 JS 语法合法
    html_txt = html_path.read_text(encoding="utf-8")
    assert "http://" not in html_txt and "https://" not in html_txt
    assert "fetch(" not in html_txt and "XMLHttpRequest" not in html_txt
    m_json = re.search(r'<script\s+type="application/json"\s+id="furdf-payload">(.*?)</script>', html_txt, re.S)
    assert m_json is not None
    payload = json.loads(m_json.group(1))
    raw_blob = web_preview.decode_blob(payload)
    assert len(raw_blob) == payload["blob"]["raw_bytes"] > 0
    assert payload["robot"]["name"] == "quad_090" and payload["robot"]["version"] == furdf.__version__
    assert payload["robot"]["total_mass_kg"] == pytest.approx(7.90, abs=1e-4)

    links_by_name = {lk["name"]: lk for lk in payload["links"]}
    # base_link 含 2 种 CAD 外观色材质分组与 box 碰撞体；8 个腿部 link 均带 capsule 碰撞体；6 个 [[site]] 均带 site_kind
    assert len(links_by_name["base_link"]["visual_groups"]) == 2
    assert links_by_name["base_link"]["collisions"][0]["kind"] == "box"
    for leg in ("fl", "fr", "rl", "rr"):
        assert links_by_name[f"{leg}_thigh"]["collisions"][0]["kind"] == "capsule"
        assert links_by_name[f"{leg}_calf"]["collisions"][0]["kind"] == "capsule"
        assert links_by_name[f"{leg}_foot"]["site_kind"] == "touch"
        assert links_by_name[f"{leg}_foot"]["site_radius_m"] == pytest.approx(0.018)
    assert links_by_name["wrist_ft"]["site_kind"] == "force"
    assert links_by_name["grasp_tcp"]["site_kind"] == "point"
    assert [p["name"] for p in payload["poses"]] == ["crouch", "stand"] and payload["poses"][0]["default"] is True

    # 校验 [robot] 轴写错时带 [[mirror]] 的配置只报真实 [robot] 错误，不误报未知表 E103/E102
    from furdf.core import config
    from furdf.core.diag import Diagnostics
    bad_cfg = tmp_path / "bad_robot_mirror.toml"
    bad_cfg.write_text(QUAD_090_TOML.replace('front = "+X"', 'front = "+W"', 1), encoding="utf-8")
    d_bad = Diagnostics()
    assert config.load_config(bad_cfg, d_bad) is None
    assert "E109" in d_bad.codes() and "E103" not in d_bad.codes() and "E102" not in d_bad.codes()

    node_exe = shutil.which("node")
    if node_exe is not None:
        m_js = re.search(r"<script>\n(.*?)</script>\s*</body>", html_txt, re.S)
        assert m_js is not None
        js_file = tmp_path / "viewer_check.js"
        js_file.write_text(m_js.group(1), encoding="utf-8")
        proc = subprocess.run([node_exe, "--check", str(js_file)], capture_output=True, text=True, check=False)
        assert proc.returncode == 0, proc.stderr

    # 再跑一次构建：确认 web_preview 和 report 指纹生效、全部跳过不重做
    pipeline.reset()
    pipeline.register_core_steps()
    log: list[tuple[str, str]] = []
    try:
        ctx = pipeline.make_context(cfg_path, TOOL, in_blender=False)
        ctx.progress = lambda name, _i, _n, msg: log.append((name, msg))
        assert pipeline.run_pipeline(ctx, force=False)
    finally:
        pipeline.reset()
    assert ("web_preview", "跳过：输入没变") in log
    assert ("report", "跳过：输入没变") in log


@pytest.mark.real_mujoco
def test_integration_090_real_mujoco_check_and_four_mirrored_feet_touch_forces(fake_adsk, tmp_path):
    """真实 MuJoCo 4.2.0：完整流水线通过 mujoco_check，且在立姿与默认蹲姿下四足触觉力均 > 0 且总和等于 m * 9.81。"""
    mujoco = pytest.importorskip("mujoco")
    fake_adsk()

    work = tmp_path / "quad_real_mj"
    cfg_path = _prepare_quad_work(work)

    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx = pipeline.make_context(cfg_path, TOOL, in_blender=False)
        ok = pipeline.run_pipeline(ctx, force=True)
    finally:
        pipeline.reset()
    assert ok and not ctx.diags.has_errors, ctx.diags.format_text()
    assert "W903" not in ctx.diags.codes(), ctx.diags.format_text()
    assert (work / "quad_090_preview.html").is_file()

    # 1) mujoco_check 完整跑通 CAD 姿态、零位加载态与 keyframe 0 默认蹲姿三轮 2.0s 仿真
    chk = json.loads((work / "cache" / "build" / "mujoco_check.json").read_text(encoding="utf-8"))
    assert chk["status"] == "ok", chk
    assert "sim_load" in chk and "sim_default_pose" in chk
    assert chk["sim_default_pose"]["seconds"] == pytest.approx(2.0)

    # 2) 加载真实 scene.xml，分别从 qpos0（直立）和 keyframe 0（默认蹲姿 crouch）步进 3.0s 物理仿真，核对传感器读数
    mdl = mujoco.MjModel.from_xml_path(str(work / "scene.xml"))
    total_mass_kg = 7.90
    g = 9.81
    expected_total_weight_n = total_mass_kg * g
    expected_wrist_force_n = 1.50 * g

    for mode in ("stand_qpos0", "crouch_keyframe0"):
        dat = mujoco.MjData(mdl)
        if mode == "crouch_keyframe0":
            mujoco.mj_resetDataKeyframe(mdl, dat, 0)
        n_steps = int(round(3.0 / mdl.opt.timestep))
        for _ in range(n_steps):
            mujoco.mj_step(mdl, dat)

        foot_forces = {leg: float(dat.sensor(f"{leg}_foot_touch").data[0]) for leg in ("fl", "fr", "rl", "rr")}
        for leg, fn in foot_forces.items():
            assert fn > 8.0, f"{mode}: {leg}_foot_touch 读数异常: {foot_forces}"
        # 左右镜像严格对称；前侧悬臂负载使前两足受力大于后两足；四足触觉力总和精确等于整机重力 m * 9.81
        assert foot_forces["fl"] == pytest.approx(foot_forces["fr"], rel=1e-3), (mode, foot_forces)
        assert foot_forces["rl"] == pytest.approx(foot_forces["rr"], rel=1e-3), (mode, foot_forces)
        assert foot_forces["fl"] + foot_forces["fr"] > foot_forces["rl"] + foot_forces["rr"], (mode, foot_forces)
        assert sum(foot_forces.values()) == pytest.approx(expected_total_weight_n, rel=0.01), (mode, foot_forces)

        # 腕部六维力/力矩传感器同时读出 1.50 kg 子树重力与 1.20 kg * 0.08 m 悬臂力矩
        f_vec = tuple(float(c) for c in dat.sensor("wrist_ft_force").data)
        t_vec = tuple(float(c) for c in dat.sensor("wrist_ft_torque").data)
        assert vec.length(f_vec) == pytest.approx(expected_wrist_force_n, rel=0.015), (mode, f_vec)
        assert f_vec[2] < -0.95 * expected_wrist_force_n, (mode, f_vec)
        assert vec.length(t_vec) == pytest.approx(1.20 * g * 0.08, rel=0.05), (mode, t_vec)

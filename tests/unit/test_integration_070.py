"""0.7.0 跨特性端到端集成测试：
Fusion 关节/刚性组扫描 → fusion_draft.toml → RealSense D435i（fovy_deg + imu）
+ 逐 link collision/coacd_threshold + 关节 damping/friction + exclude_contacts + [[mujoco.connect]] 闭环。
"""
from __future__ import annotations

import json
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

import furdf
from fakes.adsk import build as fake_build
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import cli, config, decomp, fill, mjcf, mjcheck, pipeline, structure, urdf
from furdf.core.diag import Diagnostics
from furdf.core.meshfmt import DaeWriter
from helpers.tools import TOOL
from helpers.urdf_rules import lint_urdf_text
from helpers.voxel import U_CELLS, write_mesh_dae


def _closed_loop_d435i_builder() -> SceneBuilder:
    """带已有 Fusion 刚性组与四杆闭环关节、且挂载 RealSense D435i 的总装。"""
    sb = SceneBuilder("four_bar_rig.f3d")
    base_plate = sb.place(sb.component("BasePlate", [box((160, 80, 20), center=(40, 0, 10))]), index=1)
    cam_mount = sb.place(sb.component("CamMount", [box((30, 30, 15))]), xyz=(20, 0, 25), index=1)
    hood = sb.place(sb.component("DecorHood", [box((50, 40, 12))]), xyz=(-20, 0, 26), index=1)
    crank_a = sb.place(sb.component("CrankA", [box((12, 12, 100), center=(0, 0, 50))]), xyz=(0, 0, 20), index=1)
    coupler = sb.place(sb.component("Coupler", [box((80, 12, 12), center=(40, 0, 0))]), xyz=(0, 0, 120), index=1)
    crank_b = sb.place(sb.component("CrankB", [box((12, 12, 100), center=(0, 0, 50))]), xyz=(80, 0, 20), index=1)
    _pin = sb.place(sb.component("LoopPin", [cyl(4, 16, axis="y")]), xyz=(80, 0, 120), index=1)
    # 厂商 CAD 尺寸的 RealSense D435i（89.9 × 25.0 × 25.05 mm）
    _d435i = sb.place(sb.component("RealSense_D435i", [box((89.9, 25.0, 25.05), center=(0, 0, -12.525))]),
                      xyz=(40, 0, 138), index=1)

    # Fusion 刚性组：底座板 + 支架
    sb.add_rigid_group("底座刚性组", [base_plate, cam_mount], include_children=True)
    # 四杆机构 4 个旋转关节（其中第 4 个构成闭环，草稿会自动断开并提示 [[mujoco.connect]]）
    sb.add_joint("crank_a_joint", "revolute", base_plate, crank_a, origin_mm=(0, 0, 20), axis=(0, 1, 0), limits=(-60, 60))
    sb.add_joint("coupler_joint", "revolute", crank_a, coupler, origin_mm=(0, 0, 120), axis=(0, 1, 0), limits=(-90, 90))
    sb.add_joint("crank_b_joint", "revolute", base_plate, crank_b, origin_mm=(80, 0, 20), axis=(0, 1, 0), limits=(-60, 60))
    sb.add_joint("loop_close_joint", "revolute", coupler, crank_b, origin_mm=(80, 0, 120), axis=(0, 1, 0), limits=(-90, 90))
    # 装饰罩刚性固定或独立（此处用固定关节接到支架，之后在正式配置拆出成 collision = false 的 link）
    _ = hood
    return sb


def _seed_build_meshes(work: Path, cfg_path: Path) -> None:
    """无 Blender 环境下先跑一次核心 build --until urdf 生成 plan.json，再给每个有网格的 link 写入凹 U 形 DAE 网格供凸分解与 MJCF 使用。"""
    assert cli.main(["build", "--until", "urdf", "--config", str(cfg_path)]) == 0
    from furdf.core import model

    plan = model.load_plan(work / "cache" / "build" / "plan.json")
    for idx, (n, refs) in enumerate(plan.meshes.items()):
        if refs:
            write_mesh_dae(work / "meshes" / f"{n}.dae", U_CELLS, size=8.0 + idx * 0.5)


def test_cross_feature_070_end_to_end_pipeline(fake_adsk, fake_coacd, tmp_path):
    fake_adsk()
    from furdf.fusion import scan

    sb = _closed_loop_d435i_builder()
    design = fake_build.design_from_dict(sb.to_dict())
    raw = scan.scan_design(design, design.parentDocument)
    st = structure.loads(raw)

    work = tmp_path / "work"
    sb.write_cache(work / "cache")
    structure.save(st, work / "cache" / "structure.json")

    # 1) 生成填写材料：同时包含 Fusion 关节/刚性组、RealSense D435i 候选与预填草稿 fusion_draft.toml
    written = fill.write_materials(work, st, TOOL)
    draft_path = work / "fusion_draft.toml"
    assert draft_path in written and draft_path.is_file()

    st_txt = (work / "structure.txt").read_text(encoding="utf-8")
    prompt_txt = (work / "prompt.md").read_text(encoding="utf-8")
    assert "## 设计里已有的关节与刚性组" in st_txt
    assert "realsense_d435i（verified）" in st_txt and "尺寸相符" in st_txt
    assert len(prompt_txt) <= fill.PROMPT_MAX_CHARS

    draft_text = draft_path.read_text(encoding="utf-8")
    assert "[[mujoco.connect]]" in draft_text  # 闭环第 4 个关节自动断开并在注释提示 [[mujoco.connect]]
    assert cli.main(["check", "--config", str(draft_path)]) == 0

    # 2) 将草稿重命名并补全全部 0.7.0 特性：
    #    - realsense_d435i（深度 fovy=58°、color fovy=42°、imu=true + 75g 库质量）
    #    - 逐 link collision=false（hood_link）与逐 link coacd_threshold=0.22（crank_a）
    #    - 关节 damping / friction
    #    - [mujoco] exclude_contacts + [[mujoco.connect]] 四杆闭环
    draft_path.unlink()
    final_toml = """[robot]
name = "four_bar_rig"
output = "."
front = "+X"
up = "+Z"

[base]
link = "base_link"

[[link]]
name = "base_link"
parts = ["BasePlate", "CamMount"]

[[link]]
name = "hood_link"
parts = ["DecorHood"]
collision = false

[[link]]
name = "crank_a"
parts = ["CrankA"]
coacd_threshold = 0.22

[[link]]
name = "coupler"
parts = ["Coupler", "LoopPin"]

[[link]]
name = "crank_b"
parts = ["CrankB"]

[[joint]]
name = "hood_joint"
type = "fixed"
parent = "base_link"
child = "hood_link"

[[joint]]
name = "crank_a_joint"
type = "revolute"
parent = "base_link"
child = "crank_a"
origin = { feature = "point", xyz_mm = [0, 0, 20] }
axis = "+Y"
limit = { lower_deg = -60, upper_deg = 60, effort = 18, velocity_deg_s = 180 }
damping = 0.35
friction = 0.04

[[joint]]
name = "coupler_joint"
type = "revolute"
parent = "crank_a"
child = "coupler"
origin = { feature = "point", xyz_mm = [0, 0, 120] }
axis = "+Y"
limit = { lower_deg = -90, upper_deg = 90, effort = 15, velocity_deg_s = 180 }
damping = 0.15

[[joint]]
name = "crank_b_joint"
type = "revolute"
parent = "base_link"
child = "crank_b"
origin = { feature = "point", xyz_mm = [80, 0, 20] }
axis = "+Y"
limit = { lower_deg = -60, upper_deg = 60, effort = 18, velocity_deg_s = 180 }
friction = 0.03

[[sensor]]
name = "front_d435i_link"
parent = "coupler"
type = "realsense_d435i"
part = "RealSense_D435i*"

[mujoco]
coacd_threshold = 0.06
exclude_contacts = [["crank_a", "crank_b"]]

[[mujoco.connect]]
body1 = "coupler"
body2 = "crank_b"
anchor = { feature = "cylinder", part = "LoopPin*" }
"""
    cfg_path = work / "four_bar_rig.toml"
    cfg_path.write_text(final_toml, encoding="utf-8")
    d_cfg = Diagnostics()
    cfg = config.load_config(cfg_path, d_cfg)
    assert cfg is not None and not d_cfg.has_errors, d_cfg.format_text()
    assert cli.main(["check", "--work", str(work)]) == 0

    _seed_build_meshes(work, cfg_path)

    # 通过 fake_coacd 走真实的 decomp.decompose 与完整核心流水线
    seen_thresholds: list[float] = []
    orig_run = fake_coacd.fake_run

    def _recording_run(cmd, **kwargs):
        args = json.loads(Path(cmd[-2]).read_text(encoding="utf-8"))
        seen_thresholds.append(float(args["threshold"]))
        return orig_run(cmd, **kwargs)

    monkeypatch = pytest.MonkeyPatch()
    monkeypatch.setattr(decomp, "run_probe", _recording_run)
    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx = pipeline.make_context(cfg_path, TOOL, in_blender=False)
        ok = pipeline.run_pipeline(ctx, force=True)
    finally:
        pipeline.reset()
        monkeypatch.undo()

    assert ok and not ctx.diags.has_errors, ctx.diags.format_text()

    # 3) 校验 URDF：hood_link 无 <collision>，其余有零件 link 有 <collision>；damping/friction 写进 <dynamics>；D435i 三坐标系与 75g 库质量到位
    urdf_path = work / "four_bar_rig.urdf"
    urdf_xml = urdf_path.read_text(encoding="utf-8")
    assert lint_urdf_text(urdf_xml) == []
    uroot = ET.fromstring(urdf_xml)
    ulinks = {el.get("name"): el for el in uroot.findall("link")}
    assert {"front_d435i_link", "front_d435i_color_link", "front_d435i_imu_link"} <= set(ulinks)
    assert ulinks["hood_link"].find("collision") is None
    assert ulinks["crank_a"].find("collision") is not None
    d435i_mass = float(ulinks["front_d435i_link"].find("./inertial/mass").get("value"))
    assert d435i_mass == pytest.approx(0.075)

    ujoints = {el.get("name"): el for el in uroot.findall("joint")}
    dyn_a = ujoints["crank_a_joint"].find("dynamics")
    assert dyn_a is not None and float(dyn_a.get("damping")) == pytest.approx(0.35) and float(dyn_a.get("friction")) == pytest.approx(0.04)

    # 4) 校验逐 link 凸分解阈值与跳过：总共 5 个碰撞 link（hood_link 被跳过），其中 1 个用 0.22（crank_a），4 个用 0.06
    decomp_info = json.loads((work / "cache" / "build" / "decompose.json").read_text(encoding="utf-8"))
    decomp_links = {r["link"] for r in decomp_info["links"]}
    assert decomp_links == {"base_link", "crank_a", "coupler", "crank_b", "front_d435i_link"}
    assert "hood_link" not in decomp_links
    assert sorted(seen_thresholds) == pytest.approx([0.06, 0.06, 0.06, 0.06, 0.22])

    # 5) 校验 MJCF 与 URDF 结构对账零差异
    mjcf_path = work / "four_bar_rig.xml"
    assert mjcf.structure_diffs(mjcf.read_mjcf(mjcf_path), urdf.read_urdf(urdf_path)) == []

    mroot = ET.fromstring(mjcf_path.read_text(encoding="utf-8"))
    cams = {el.get("name"): el for el in mroot.findall(".//camera")}
    assert float(cams["front_d435i_link_cam"].get("fovy")) == pytest.approx(58.0)
    assert float(cams["front_d435i_color_link_cam"].get("fovy")) == pytest.approx(42.0)
    assert "front_d435i_imu_link_cam" not in cams  # IMU 绝不误判为相机

    sensors_el = mroot.find("sensor")
    assert sensors_el is not None
    assert [(c.tag, c.get("name")) for c in sensors_el] == [
        ("accelerometer", "front_d435i_imu_accel"),
        ("gyro", "front_d435i_imu_gyro"),
        ("framequat", "front_d435i_imu_quat"),
    ]

    connects = mroot.findall("./equality/connect")
    assert len(connects) == 1
    assert connects[0].get("body1") == "coupler" and connects[0].get("body2") == "crank_b"

    excludes = {frozenset((e.get("body1"), e.get("body2"))) for e in mroot.findall("./contact/exclude")}
    assert frozenset(("crank_a", "crank_b")) in excludes
    assert frozenset(("coupler", "crank_b")) in excludes

    report_txt = (work / "report.md").read_text(encoding="utf-8")
    assert f"furdf {furdf.__version__}" in report_txt


@pytest.mark.real_mujoco
@pytest.mark.real_coacd
def test_cross_feature_070_real_coacd_and_mujoco(fake_adsk, tmp_path):
    mujoco = pytest.importorskip("mujoco")
    pytest.importorskip("coacd")
    fake_adsk()
    from furdf.fusion import scan

    sb = _closed_loop_d435i_builder()
    design = fake_build.design_from_dict(sb.to_dict())
    st = structure.loads(scan.scan_design(design, design.parentDocument))
    work = tmp_path / "work_real"
    sb.write_cache(work / "cache")
    structure.save(st, work / "cache" / "structure.json")
    fill.write_materials(work, st, TOOL)
    (work / "fusion_draft.toml").unlink()

    cfg_path = work / "four_bar_rig.toml"
    cfg_path.write_text(
        """[robot]
name = "four_bar_rig"
front = "+X"
up = "+Z"
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["BasePlate", "CamMount"]
coacd_threshold = 0.8
[[link]]
name = "hood_link"
parts = ["DecorHood"]
collision = false
[[link]]
name = "crank_a"
parts = ["CrankA"]
coacd_threshold = 0.03
[[link]]
name = "coupler"
parts = ["Coupler", "LoopPin"]
coacd_threshold = 0.8
[[link]]
name = "crank_b"
parts = ["CrankB"]
coacd_threshold = 0.8
[[joint]]
name = "hood_joint"
type = "fixed"
parent = "base_link"
child = "hood_link"
[[joint]]
name = "crank_a_joint"
type = "revolute"
parent = "base_link"
child = "crank_a"
origin = { feature = "point", xyz_mm = [0, 0, 20] }
axis = "+Y"
limit = { lower_deg = -60, upper_deg = 60, effort = 18, velocity_deg_s = 180 }
damping = 0.35
friction = 0.04
[[joint]]
name = "coupler_joint"
type = "revolute"
parent = "crank_a"
child = "coupler"
origin = { feature = "point", xyz_mm = [0, 0, 120] }
axis = "+Y"
limit = { lower_deg = -90, upper_deg = 90, effort = 15, velocity_deg_s = 180 }
[[joint]]
name = "crank_b_joint"
type = "revolute"
parent = "base_link"
child = "crank_b"
origin = { feature = "point", xyz_mm = [80, 0, 20] }
axis = "+Y"
limit = { lower_deg = -60, upper_deg = 60, effort = 18, velocity_deg_s = 180 }
[[sensor]]
name = "front_d435i_link"
parent = "coupler"
type = "realsense_d435i"
part = "RealSense_D435i*"
[mujoco]
exclude_contacts = [["crank_a", "crank_b"]]
[[mujoco.connect]]
body1 = "coupler"
body2 = "crank_b"
anchor = { feature = "cylinder", part = "LoopPin*" }
""",
        encoding="utf-8",
    )
    cfg = config.load_config(cfg_path, Diagnostics())
    assert cfg is not None
    _seed_build_meshes(work, cfg_path)

    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx = pipeline.make_context(cfg_path, TOOL, in_blender=False)
        ok = pipeline.run_pipeline(ctx, force=True)
    finally:
        pipeline.reset()
    assert ok and not ctx.diags.has_errors, ctx.diags.format_text()

    # 真实 CoACD：crank_a (0.03) 拆出的凸块数严格多于 base_link (0.8)，hood_link 未生成碰撞块
    decomp_data = json.loads((ctx.build_dir / "decompose.json").read_text(encoding="utf-8"))
    by_link = {r["link"]: r["pieces"] for r in decomp_data["links"]}
    assert "hood_link" not in by_link
    assert by_link["crank_a"] > by_link["base_link"] >= 1

    # 真实 MuJoCo 编译 scene.xml：2 台相机（58° / 42°）、3 个 IMU 传感器、1 条闭环 connect 约束
    mdl = mujoco.MjModel.from_xml_path(str(work / "scene.xml"))
    assert mdl.ncam == 2 and mdl.nsensor == 3 and mdl.neq == 1
    d_cam = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_CAMERA, "front_d435i_link_cam")
    c_cam = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_CAMERA, "front_d435i_color_link_cam")
    assert float(mdl.cam_fovy[d_cam]) == pytest.approx(58.0)
    assert float(mdl.cam_fovy[c_cam]) == pytest.approx(42.0)

import json
import math
from pathlib import Path

import pytest

from fakes.adsk import build, core, fusion
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import cli, config, fill, pipeline, structure
from furdf.core.diag import Diagnostics, FurdfError
from furdf.core.structure import FusionJoint, RigidGroup
from helpers.tools import REPO, TOOL


@pytest.fixture
def scan_mod(fake_adsk):
    fake_adsk()
    from furdf.fusion import scan
    return scan


def _check_draft_passes_pipeline(tmp_path: Path, st: structure.Structure) -> tuple[config.Config, Path]:
    work = tmp_path / "work"
    (work / "cache").mkdir(parents=True)
    structure.save(st, work / "cache" / "structure.json")
    written = fill.write_materials(work, st, TOOL)
    draft_path = work / "fusion_draft.toml"
    assert draft_path in written and draft_path.is_file()

    diags = Diagnostics()
    cfg = config.load_config(draft_path, diags)
    assert cfg is not None and not diags.has_errors, diags.format_text()

    assert cli.main(["check", "--config", str(draft_path)]) == 0

    pipeline.register_core_steps()
    ctx = pipeline.make_context(draft_path, TOOL, in_blender=False)
    ok = pipeline.run_pipeline(ctx, until="mjcf", force=True)
    assert ok and not ctx.diags.has_errors, ctx.diags.format_text()
    assert (work / f"{cfg.robot.name}.urdf").is_file()
    assert (work / f"{cfg.robot.name}.xml").is_file()
    return cfg, work


def test_empty_relations_add_zero_chars_and_keep_prompt_budget():
    lib = fill.sensor_lib.load_library(TOOL / "sensors", None, Diagnostics())
    motors = fill.motor_lib.load_motors(TOOL / "motors", TOOL / "no_such_motors", Diagnostics())
    empty = SceneBuilder("空").build()
    assert empty.fusion_joints == () and empty.rigid_groups == ()
    assert fill.draft_toml(empty) is None

    pack = fill.prompt_pack(empty, TOOL, lib, fill.PROMPT_MAX_CHARS, motors)
    st_txt = fill.structure_text(empty, None, None, fill.load_clues(TOOL), lib)
    assert "设计里已有的关节与刚性组" not in pack
    assert "设计里已有的关节与刚性组" not in st_txt
    assert len(pack) <= fill.PROMPT_MAX_CHARS // 2


def test_backward_compatibility_with_v2_without_fusion_keys(tmp_path):
    arm_path = REPO / "examples" / "arm" / "structure.json"
    raw = json.loads(arm_path.read_text(encoding="utf-8"))
    assert "fusion_joints" not in raw and "rigid_groups" not in raw
    st = structure.load(arm_path)
    assert st.fusion_joints == () and st.rigid_groups == ()
    assert fill.draft_toml(st) is None

    written = fill.write_materials(tmp_path, st, TOOL)
    assert (tmp_path / "fusion_draft.toml") not in written
    assert not (tmp_path / "fusion_draft.toml").exists()
    assert "设计里已有的关节与刚性组" not in (tmp_path / "structure.txt").read_text(encoding="utf-8")
    assert "设计里已有的关节与刚性组" not in (tmp_path / "prompt.md").read_text(encoding="utf-8")

    # Round-trip via Structure.to_dict() and structure.save / load
    d = st.to_dict()
    assert d["version"] == 2 and d["fusion_joints"] == [] and d["rigid_groups"] == []
    out_p = tmp_path / "roundtrip.json"
    structure.save(st, out_p)
    st2 = structure.load(out_p)
    assert st2.to_dict() == d


def test_structure_validates_and_roundtrips_fusion_joints_and_rigid_groups(tmp_path):
    sb = SceneBuilder("测试台")
    a = sb.place(sb.component("底座", [box((100, 100, 20))]))
    b = sb.place(sb.component("转臂", [box((80, 20, 20))]), xyz=(0, 0, 30))
    sb.add_joint("肩关节", "revolute", a, b, origin_mm=(0, 0, 20), axis=(0, 0, 1), limits=(-90, 90))
    sb.add_rigid_group("底座组", [a], include_children=True)
    d = sb.to_dict()
    st = structure.loads(d)
    assert st.fusion_joints == (
        FusionJoint("肩关节", "revolute", ("底座:1",), ("转臂:1",), (0.0, 0.0, 20.0), (0.0, 0.0, 1.0), (-90.0, 90.0)),
    )
    assert st.rigid_groups == (RigidGroup("底座组", True, (("底座:1",),)),)
    p = tmp_path / "s.json"
    structure.save(st, p)
    assert structure.load(p).to_dict() == d

    # List-form limits also load cleanly
    d_list_lim = json.loads(json.dumps(d))
    d_list_lim["fusion_joints"][0]["limits"] = [-45.0, 45.0]
    assert structure.loads(d_list_lim).fusion_joints[0].limits == (-45.0, 45.0)

    # Malformed entries raise E701
    for bad in (
        dict(d, fusion_joints="bad"),
        dict(d, rigid_groups="bad"),
        dict(d, fusion_joints=[dict(d["fusion_joints"][0], kind="unknown_kind")]),
        dict(d, rigid_groups=[dict(d["rigid_groups"][0], include_children="yes")]),
        dict(d, fusion_joints=[dict(d["fusion_joints"][0], origin_mm=[1.0, 2.0])]),
    ):
        with pytest.raises(FurdfError) as exc:
            structure.loads(bad)
        assert exc.value.diagnostics.codes() == ["E701"]


def test_scan_and_draft_multilink_assembly_passes_load_config_and_check(scan_mod, tmp_path):
    sb = SceneBuilder("scene.f3d")  # 验证 "scene" 文件名会被安全规避，不撞 MuJoCo 的 scene.xml
    base_plate = sb.place(sb.component("Base_Plate", [box((200, 200, 20))]))
    motor_mount = sb.place(sb.component("Motor_Mount", [box((40, 40, 40))]), xyz=(0, 0, 30))
    turntable = sb.place(sb.component("Turntable", [cyl(50, 20, axis="z")]), xyz=(0, 0, 60))
    wheel = sb.place(sb.component("Wheel", [cyl(35, 15, axis="y")]), xyz=(0, 80, 60))
    carriage = sb.place(sb.component("Slider_Carriage", [box((30, 30, 60))]), xyz=(50, 0, 100))
    wrist_adapter = sb.place(sb.component("Wrist_Adapter", [box((20, 20, 10))]), xyz=(50, 0, 135))
    free_slider = sb.place(sb.component(" Probe_Slide ", [box((15, 15, 40))]), xyz=(50, 0, 160))
    ball_tip = sb.place(sb.component("Ball_Head", [box((25, 25, 25))]), xyz=(50, 0, 200))
    planar_pad = sb.place(sb.component("Planar_Pad", [box((30, 30, 5))]), xyz=(90, 0, 60))
    _loose_badge = sb.place(sb.component("Decorative_Logo", [box((10, 2, 10))]), xyz=(400, -350, 10))  # 远离主体 >50mm 的装饰件

    # 刚性组：Base_Plate + Motor_Mount 合为根刚体
    sb.add_rigid_group("底座刚性组", [base_plate, motor_mount], include_children=True)
    # 刚性关节：Slider_Carriage + Wrist_Adapter 合为同一刚体
    sb.add_joint("腕座固连", "rigid", carriage, wrist_adapter, origin_mm=(50, 0, 130))
    # 有限位旋转 -> revolute（假 Fusion 内部存弧度，scan 转回度）
    sb.add_joint("腰部旋转", "revolute", motor_mount, turntable, origin_mm=(0, 0, 60), axis=(0, 0, 1), limits=(-135, 135))
    # 无限位旋转 -> continuous
    sb.add_joint("驱动轮", "revolute", turntable, wheel, origin_mm=(0, 80, 60), axis=(0, 1, 0), limits=None)
    # 有限位滑块 -> prismatic（假 Fusion 内部存 cm，scan ×10 转回 mm）
    sb.add_joint("升降滑台", "slider", turntable, carriage, origin_mm=(50, 0, 100), axis=(0, 0, 1), limits=(-10, 85))
    # 无限位滑块 -> prismatic + 占位 # TODO 限位
    sb.add_joint("探针滑移", "slider", wrist_adapter, free_slider, origin_mm=(50, 0, 160), axis=(1, 0, 0), limits=None)
    # 不支持的多自由度关节 -> # TODO 注释
    sb.add_joint("球头关节", "ball", free_slider, ball_tip, origin_mm=(50, 0, 200))
    sb.add_joint("平面浮动", "planar", base_plate, planar_pad, origin_mm=(90, 0, 20), axis=(0, 0, 1))
    # 闭环关节（与驱动轮和升降滑台构成同层闭环）-> # TODO 注释（不断开会报 E405/E402）
    sb.add_joint("并联连杆闭环", "revolute", wheel, carriage, origin_mm=(25, 40, 80), axis=(0, 1, 0), limits=(-30, 30))

    design = build.design_from_dict(sb.to_dict())
    # 验证假 Fusion 内部确实是 cm 与弧度
    rev_j = next(j for j in design.rootComponent.allJoints if j.name == "腰部旋转")
    assert rev_j.geometryOrOriginOne.origin.z == pytest.approx(6.0)
    assert rev_j.jointMotion.rotationLimits.minimumValue == pytest.approx(math.radians(-135.0))
    sld_j = next(j for j in design.rootComponent.allJoints if j.name == "升降滑台")
    assert sld_j.jointMotion.slideLimits.maximumValue == pytest.approx(8.5)

    scanned = scan_mod.scan_design(design, design.parentDocument)
    st = structure.loads(scanned)
    assert len(st.fusion_joints) == 8
    assert len(st.rigid_groups) == 1

    cfg, work = _check_draft_passes_pipeline(tmp_path, st)
    assert cfg.robot.name == "robot"  # "scene" 被自动避开
    by_jtype = {j.child: j for j in cfg.joints}
    assert len(cfg.joints) == 4
    types = [j.type for j in cfg.joints]
    assert types == ["revolute", "continuous", "prismatic", "prismatic"]

    rev_cfg = cfg.joints[0]
    assert math.degrees(rev_cfg.limit.lower) == pytest.approx(-135.0)
    assert math.degrees(rev_cfg.limit.upper) == pytest.approx(135.0)
    assert rev_cfg.origin["xyz_mm"] == [0, 0, 60]

    sld_cfg = cfg.joints[2]
    assert sld_cfg.limit.lower == pytest.approx(-10.0)
    assert sld_cfg.limit.upper == pytest.approx(85.0)
    assert len(by_jtype) == 4

    draft_text = (work / "fusion_draft.toml").read_text(encoding="utf-8")
    assert "# TODO: 确认朝向" in draft_text
    assert "球头关节" in draft_text and "ball" in draft_text
    assert "平面浮动" in draft_text and "planar" in draft_text
    assert "并联连杆闭环" in draft_text

    # structure.txt 和 prompt.md 都渲染了「## 设计里已有的关节与刚性组」
    for fname in ("structure.txt", "prompt.md"):
        content = (work / fname).read_text(encoding="utf-8")
        assert "## 设计里已有的关节与刚性组" in content
        assert "腰部旋转（revolute）" in content
        assert "升降滑台（slider）" in content
        assert "底座刚性组" in content


def test_scan_handles_as_built_joints_suppressed_and_broken_geometry(scan_mod, tmp_path):
    sb = SceneBuilder("容错装配")
    base = sb.place(sb.component("底座", [box((100, 100, 20))]))
    arm = sb.place(sb.component("机械臂", [box((60, 20, 20))]), xyz=(0, 0, 40))
    tip = sb.place(sb.component("夹爪", [box((20, 20, 20))]), xyz=(60, 0, 40))
    design = build.design_from_dict(sb.to_dict())
    root = design.rootComponent
    occ_base, occ_arm, occ_tip = root.allOccurrences[0], root.allOccurrences[1], root.allOccurrences[2]

    def boom():
        raise RuntimeError("CAD 几何引用已失效")

    # 1) 被抑制的关节：必须跳过
    root._all_joints._items.append(fusion.Joint(
        design, "被抑制关节", occ_base, occ_arm,
        fusion.RevoluteJointMotion(design, core.Vector3D(0, 0, 1)),
        geo_one=fusion.JointGeometry(design, core.Point3D(0, 0, 4)),
        suppressed=True,
    ))
    # 2) 完全损坏的关节（jointMotion 抛异常）：必须跳过且不崩溃
    root._all_joints._items.append(fusion.Joint(design, "坏关节", occ_base, occ_arm, boom))
    # 3) geometryOrOriginOne 抛异常但 geometryOneTransform 完好（真 Fusion 常见）：正常降级读出原点（cm -> mm）
    tr_cm = core.Matrix3D([1, 0, 0, 1.5, 0, 1, 0, -2.5, 0, 0, 1, 4.0, 0, 0, 0, 1])
    # 只开了下限没开上限：limits 应为 None（转成 continuous）
    half_lim = fusion.JointLimits(design, min_enabled=True, max_enabled=False, min_val=-1.0, max_val=1.0)
    root._all_joints._items.append(fusion.Joint(
        design, "旋转 1", occ_base, occ_arm,
        fusion.RevoluteJointMotion(design, core.Vector3D(0, 0, 2), half_lim),  # 非单位向量，应归一化
        geo_one=boom, tr_one=tr_cm,
    ))
    # 4) AsBuiltJoint（位置关节）：用 geometry（cm）和滑块限位（cm）
    ab_lim = fusion.JointLimits(design, min_enabled=True, max_enabled=True, min_val=-1.2, max_val=3.4)
    root._all_as_built_joints._items.append(fusion.AsBuiltJoint(
        design, "滑块 2", occ_arm, occ_tip,
        fusion.SliderJointMotion(design, core.Vector3D(3, 4, 0), ab_lim),
        geometry=fusion.JointGeometry(design, core.Point3D(6.0, 0.0, 4.0)),
    ))
    # 5) 被抑制的刚性组：必须跳过
    root._all_rigid_groups._items.append(fusion.RigidGroup(design, "被抑制组", [occ_base, occ_arm], suppressed=True))

    scanned = scan_mod.scan_design(design, design.parentDocument)
    st = structure.loads(scanned)
    assert [j.name for j in st.fusion_joints] == ["旋转 1", "滑块 2"]
    assert st.rigid_groups == ()
    j1, j2 = st.fusion_joints
    assert j1.origin_mm == pytest.approx((15.0, -25.0, 40.0))
    assert j1.axis == pytest.approx((0.0, 0.0, 1.0))
    assert j1.limits is None
    assert j2.origin_mm == pytest.approx((60.0, 0.0, 40.0))
    assert j2.axis == pytest.approx((0.6, 0.8, 0.0))
    assert j2.limits == pytest.approx((-12.0, 34.0))

    cfg, _ = _check_draft_passes_pipeline(tmp_path, st)
    assert [j.name for j in cfg.joints] == ["joint_1", "joint_2"]
    assert [j.type for j in cfg.joints] == ["continuous", "prismatic"]


def test_nested_duplicates_special_chars_and_root_grounded_base(scan_mod, tmp_path):
    sb = SceneBuilder("四轮底盘")
    unit = sb.component("驱动+单元")
    wheel = sb.component("Wheel", [cyl(40, 20, axis="y")])
    # 先放轮子单元，再放叫 World 的底盘并将其用刚性关节固定到根组件 ()，验证：
    # 1) 固定到根组件的刚体优先选为 [base]（即使实例 id 靠后）
    # 2) 组件名 "World" 不会生成非法的 link 名 "world"
    # 3) 跨子装配同名的 "Wheel:1" 及含 "+" 的路径不会产生 E203 认领冲突
    wheels = []
    for i, (x, y) in enumerate(((120, 80), (120, -80)), start=1):
        u = sb.place(unit, xyz=(x, y, 0), index=i)
        wheels.append(sb.place(wheel, parent=u, index=1))
    top_wheel = sb.place(wheel, xyz=(0, 0, 50), index=1)  # 顶层也有一个同名 Wheel:1！
    chassis = sb.place(sb.component("World", [box((240, 160, 30))]), xyz=(0, 0, 20))

    sb.add_joint("底盘固定到根", "rigid", chassis, 0)  # 0 是根组件 ()
    sb.add_joint("左前轮", "revolute", chassis, wheels[0], origin_mm=(120, 80, 0), axis=(0, 1, 0))
    sb.add_joint("右前轮", "revolute", chassis, wheels[1], origin_mm=(120, -80, 0), axis=(0, 1, 0))
    sb.add_joint("飞轮", "revolute", chassis, top_wheel, origin_mm=(0, 0, 50), axis=(0, 0, 1), limits=(-180, 180))

    design = build.design_from_dict(sb.to_dict())
    st = structure.loads(scan_mod.scan_design(design, design.parentDocument))
    cfg, _ = _check_draft_passes_pipeline(tmp_path, st)
    assert cfg.base.link != "world"
    assert "world" not in {lk.name for lk in cfg.links}
    assert len(cfg.links) == 4 and len(cfg.joints) == 3
    assert all(j.parent == cfg.base.link for j in cfg.joints)


def test_rigid_group_include_children_true_vs_false(tmp_path):
    # 子装配 Sub:1 含自身外壳与子零件 Sub:1/Arm:1；Hand:1 通过旋转关节连在 Sub:1/Arm:1 上
    def make_scene(include_children: bool) -> structure.Structure:
        sb = SceneBuilder("子装配测试")
        base = sb.place(sb.component("Base", [box((100, 100, 10))]))
        sub = sb.place(sb.component("Sub", [box((30, 30, 30))]), xyz=(0, 0, 20))
        arm = sb.place(sb.component("Arm", [box((60, 15, 15))]), parent=sub, xyz=(30, 0, 0))
        hand = sb.place(sb.component("Hand", [box((20, 20, 20))]), xyz=(90, 0, 20))
        sb.add_rigid_group("基座组", [base, sub], include_children=include_children)
        if not include_children:
            sb.add_joint("子装配转轴", "revolute", sub, arm, origin_mm=(0, 0, 20), axis=(0, 0, 1), limits=(-90, 90))
        sb.add_joint("腕转轴", "revolute", arm, hand, origin_mm=(60, 0, 20), axis=(0, 1, 0), limits=(-60, 60))
        return sb.build()

    cfg_inc, _ = _check_draft_passes_pipeline(tmp_path / "inc", make_scene(True))
    assert len(cfg_inc.links) == 2 and len(cfg_inc.joints) == 1

    cfg_no_inc, _ = _check_draft_passes_pipeline(tmp_path / "no_inc", make_scene(False))
    assert len(cfg_no_inc.links) == 3 and len(cfg_no_inc.joints) == 2


def test_draft_handles_missing_origin_axis_hidden_parts_and_ignores_draft_in_axes_lookup(scan_mod, tmp_path):
    sb = SceneBuilder("缺省兜底")
    a = sb.place(sb.component("底座A", [box((80, 80, 20))]))
    b = sb.place(sb.component("摆杆B", [box((50, 15, 15))]), xyz=(20, 0, 30))
    c_hid = sb.place(sb.component("隐藏末端", [box((10, 10, 10))]), xyz=(70, 0, 30), visible=False)
    # 关节缺 origin_mm 与 axis，仍能生成带 # TODO 占位且过 check 的配置草稿
    sb.add_joint("缺几何转轴", "revolute", a, b, origin_mm=None, axis=None, limits=(-45, 45))
    sb.add_joint("连到隐藏件", "slider", b, c_hid, origin_mm=None, axis=None, limits=None)
    # 顺便验证 JointOrigin（通过 transform 取原点）和 cylindrical / pin_slot 扫描
    d = sb.to_dict()
    d["components"]["c0"]["bodies"] = [box((120, 120, 5), name="根底板") | {"index": 0}]
    design = build.design_from_dict(d)
    root = design.rootComponent
    occ_a, occ_b = root.allOccurrences[0], root.allOccurrences[1]
    j_origin = fusion.JointOrigin(design, transform=core.Matrix3D([1, 0, 0, 1.0, 0, 1, 0, 2.0, 0, 0, 1, 3.0, 0, 0, 0, 1]))
    root._all_joints._items.append(fusion.Joint(
        design, "圆柱副", occ_a, occ_b,
        fusion.CylindricalJointMotion(design, core.Vector3D(0, 0, 1)),
        geo_one=j_origin,
    ))
    root._all_joints._items.append(fusion.Joint(
        design, "销槽副", occ_a, occ_b,
        fusion.PinSlotJointMotion(design, core.Vector3D(0, 0, 1), core.Vector3D(1, 0, 0)),
        geo_one=j_origin,
    ))

    st = structure.loads(scan_mod.scan_design(design, design.parentDocument))
    kinds = {j.name: j.kind for j in st.fusion_joints}
    assert kinds["圆柱副"] == "cylindrical" and kinds["销槽副"] == "pin_slot"
    cyl_j = next(j for j in st.fusion_joints if j.name == "圆柱副")
    assert cyl_j.origin_mm == pytest.approx((10.0, 20.0, 30.0))

    cfg, work = _check_draft_passes_pipeline(tmp_path, st)
    assert len(cfg.joints) == 2

    # 当工作文件夹里同时有一份用户的 robot.toml 和自动生成的 fusion_draft.toml 时，
    # write_materials 依然正确采用用户 robot.toml 的 front / up（不会被 fusion_draft.toml 干扰）
    sb_rep = SceneBuilder("双轮")
    p = sb_rep.component("轮", [cyl(30, 10, axis="y")])
    w1 = sb_rep.place(p, xyz=(0, 50, 0), index=1)
    w2 = sb_rep.place(p, xyz=(0, -50, 0), index=2)
    sb_rep.add_joint("轴", "rigid", w1, w2)
    st_rep = sb_rep.build()
    work2 = tmp_path / "axes_check"
    work2.mkdir()
    user_toml = (TOOL / "spec" / "template.toml").read_text(encoding="utf-8").replace('front = "+X"', 'front = "-Y"')
    (work2 / "my_robot.toml").write_text(user_toml, encoding="utf-8")
    fill.write_materials(work2, st_rep, TOOL)
    fill.write_materials(work2, st_rep, TOOL)  # 第二次跑，此时 fusion_draft.toml 已在目录里
    assert (work2 / "fusion_draft.toml").is_file()
    st_lines = (work2 / "structure.txt").read_text(encoding="utf-8").splitlines()
    wheel_lines = [ln for ln in st_lines if ln.startswith("  轮:")]
    assert [ln.split(")")[1].strip() for ln in wheel_lines] == ["后", "前"]


def test_root_visible_body_with_all_hidden_joint_occurrences(tmp_path):
    """回归 1：根组件有可见实体，而关节连接的子实例全部隐藏时，仍用 '*' 兜底认领根实体，不报 E204。"""
    sb = SceneBuilder("根实体与隐藏关节")
    a = sb.place(sb.component("隐藏座", [box((40, 40, 20))]), visible=False)
    b = sb.place(sb.component("隐藏臂", [box((40, 10, 10))]), xyz=(20, 0, 20), visible=False)
    sb.add_joint("暗转轴", "revolute", a, b, origin_mm=(0, 0, 20), axis=(0, 0, 1), limits=(-45, 45))
    d = sb.to_dict()
    d["components"]["c0"]["bodies"] = [box((100, 100, 10), name="根底板") | {"index": 0}]
    st = structure.loads(d)
    cfg, _ = _check_draft_passes_pipeline(tmp_path, st)
    assert any(p.is_fallback for p in cfg.links[0].parts)


def test_unsupported_joint_to_root_does_not_discard_active_tree(tmp_path):
    """回归 2：根组件 () 只通过不支持的多自由度关节（planar/ball）碰到零件时，不抢走真实活动关节树。"""
    sb = SceneBuilder("浮动底盘带云台")
    chassis = sb.place(sb.component("Chassis", [box((200, 150, 40))]))
    turret = sb.place(sb.component("Turret", [cyl(40, 30, axis="z")]), xyz=(0, 0, 50))
    barrel = sb.place(sb.component("Barrel", [box((80, 15, 15))]), xyz=(40, 0, 60))
    sb.add_joint("地面平面副", "planar", 0, chassis, origin_mm=(0, 0, 0), axis=(0, 0, 1))
    sb.add_joint("云台航向", "revolute", chassis, turret, origin_mm=(0, 0, 40), axis=(0, 0, 1), limits=(-180, 180))
    sb.add_joint("俯仰轴", "revolute", turret, barrel, origin_mm=(0, 0, 60), axis=(0, 1, 0), limits=(-30, 45))
    st = sb.build()
    cfg, work = _check_draft_passes_pipeline(tmp_path, st)
    assert cfg.base.link == "chassis"
    assert [lk.name for lk in cfg.links] == ["chassis", "turret", "barrel"]
    assert len(cfg.joints) == 2
    assert "地面平面副" in (work / "fusion_draft.toml").read_text(encoding="utf-8")


def test_instances_without_colon_suffix_and_diverging_comp_names(tmp_path):
    """回归 3：实例名不带 :N 后缀且 inst.name != comp_name（含单层与多层嵌套）时，精确匹配不报 W201/E204。"""
    sb = SceneBuilder("自定义实例名")
    c_leg = sb.component("Leg_Comp", [box((20, 20, 80))])
    c_sub = sb.component("Hip_Asm", [box((30, 30, 30))])
    c_foot = sb.component("Foot_Comp", [box((40, 25, 10))])
    i_base = sb.place(sb.component("Pelvis_Comp", [box((100, 60, 30))]))
    i_left = sb.place(c_leg, xyz=(0, 40, -40))
    i_sub = sb.place(c_sub, xyz=(0, -40, -20))
    i_foot = sb.place(c_foot, parent=i_sub, xyz=(0, 0, -60))
    d = sb.to_dict()
    # 手动改成无 :N 后缀且与组件名不同的实例名
    d["instances"][i_base]["name"] = "Pelvis_Main"
    d["instances"][i_base]["path"] = ["Pelvis_Main"]
    d["instances"][i_left]["name"] = "Left_Leg"
    d["instances"][i_left]["path"] = ["Left_Leg"]
    d["instances"][i_sub]["name"] = "Right_Hip"
    d["instances"][i_sub]["path"] = ["Right_Hip"]
    d["instances"][i_foot]["name"] = "Right_Foot"
    d["instances"][i_foot]["path"] = ["Right_Hip", "Right_Foot"]
    d["fusion_joints"] = [
        {"name": "left_hip_j", "kind": "revolute", "occurrence_one": ["Pelvis_Main"], "occurrence_two": ["Left_Leg"],
         "origin_mm": [0.0, 40.0, 0.0], "axis": [0.0, 1.0, 0.0], "limits": {"lower": -60.0, "upper": 60.0}},
        {"name": "right_hip_j", "kind": "revolute", "occurrence_one": ["Pelvis_Main"], "occurrence_two": ["Right_Hip"],
         "origin_mm": [0.0, -40.0, 0.0], "axis": [0.0, 1.0, 0.0], "limits": {"lower": -60.0, "upper": 60.0}},
        {"name": "right_ankle_j", "kind": "revolute", "occurrence_one": ["Right_Hip"], "occurrence_two": ["Right_Hip", "Right_Foot"],
         "origin_mm": [0.0, -40.0, -60.0], "axis": [0.0, 1.0, 0.0], "limits": {"lower": -30.0, "upper": 30.0}},
    ]
    st = structure.loads(d)
    cfg, _ = _check_draft_passes_pipeline(tmp_path, st)
    assert len(cfg.links) == 4 and len(cfg.joints) == 3


def test_wildcard_characters_in_part_names_do_not_cause_e203(tmp_path):
    """回归 4：零件名自带 * 或 ?（含双 link 碰撞、互配与三级级联）时，自动消歧不报 E203。"""
    # 场景 A：非 base 两个 link 之间 "M3*10:1" vs "M3_X_10:1"
    sb1 = SceneBuilder("通配零件名A")
    base = sb1.place(sb1.component("Base", [box((80, 80, 20))]))
    p_wild = sb1.place(sb1.component("M3*10", [box((20, 20, 20))]), xyz=(30, 0, 20))
    p_plain = sb1.place(sb1.component("M3_X_10", [box((20, 20, 20))]), xyz=(-30, 0, 20))
    sb1.add_joint("j1", "revolute", base, p_wild, origin_mm=(30, 0, 20), axis=(0, 0, 1), limits=(-90, 90))
    sb1.add_joint("j2", "revolute", base, p_plain, origin_mm=(-30, 0, 20), axis=(0, 0, 1), limits=(-90, 90))
    cfg1, work1 = _check_draft_passes_pipeline(tmp_path / "case_a", sb1.build())
    plan1 = pipeline.model.load_plan(work1 / "cache" / "build" / "plan.json")
    assert all(plan1.claims.per_link[lk.name] == 1 for lk in cfg1.links)

    # 场景 B：base 自身带 "M3*10:1"，子 link 带 "M3_X_10:1"
    sb2 = SceneBuilder("通配零件名B")
    b_wild = sb2.place(sb2.component("M3*10", [box((60, 60, 20))]))
    c_plain = sb2.place(sb2.component("M3_X_10", [box((20, 20, 20))]), xyz=(0, 0, 30))
    sb2.add_joint("j1", "revolute", b_wild, c_plain, origin_mm=(0, 0, 20), axis=(0, 0, 1), limits=(-90, 90))
    cfg2, work2 = _check_draft_passes_pipeline(tmp_path / "case_b", sb2.build())
    plan2 = pipeline.model.load_plan(work2 / "cache" / "build" / "plan.json")
    assert all(plan2.claims.per_link[lk.name] == 1 for lk in cfg2.links)

    # 场景 C：三级通配级联 "M*10:1" / "M3*10:1" / "M3_X_10:1" + 互配 "A*B:1" / "A?B:1"
    sb3 = SceneBuilder("通配零件名C")
    root_p = sb3.place(sb3.component("Chassis", [box((100, 100, 20))]))
    k1 = sb3.place(sb3.component("M*10", [box((20, 20, 20))]), xyz=(20, 0, 20))
    k2 = sb3.place(sb3.component("M3*10", [box((20, 20, 20))]), xyz=(50, 0, 20))
    k3 = sb3.place(sb3.component("M3_X_10", [box((20, 20, 20))]), xyz=(80, 0, 20))
    m1 = sb3.place(sb3.component("A*B", [box((15, 15, 15))]), xyz=(0, 40, 20))
    m2 = sb3.place(sb3.component("A?B", [box((15, 15, 15))]), xyz=(0, -40, 20))
    for n, (u, v) in enumerate(((root_p, k1), (k1, k2), (k2, k3), (root_p, m1), (root_p, m2)), start=1):
        sb3.add_joint(f"jc_{n}", "revolute", u, v, origin_mm=(0, 0, 20 * n), axis=(0, 0, 1), limits=(-45, 45))
    _check_draft_passes_pipeline(tmp_path / "case_c", sb3.build())



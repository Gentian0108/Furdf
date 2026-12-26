"""0.9.6 全向移动底盘 MJCF 生成、CoACD 轮跳过、报告、3D 预览与真 MuJoCo 全向物理闭环测试。"""
from __future__ import annotations

import json
import math
import subprocess
import sys
import xml.etree.ElementTree as ET
from dataclasses import replace
from pathlib import Path

import pytest

import furdf
from furdf.core import decomp, meshplan, mjcf, mjcheck, model, pipeline, report, urdf, web_preview
from furdf.core.diag import Diagnostics
from furdf.core.kinds.grounds import GroundSpec
from furdf.core.kinds.joint_types import Limit
from furdf.core.meshfmt import DaeWriter, dae_triangles, write_stl
from furdf.core.model import (
    FOOTPRINT_JOINT,
    FOOTPRINT_LINK,
    BuildPlan,
    ClaimReport,
    Inertial,
    JointModel,
    LinkModel,
    MeshRef,
    MotorUse,
    PoseModel,
    RobotModel,
)
from furdf.core.vec import Frame, Vec, cross, dot, length, mat4_identity, mul, norm, sub

REPO = Path(__file__).resolve().parents[2]
TOOL = Path(furdf.__file__).resolve().parents[1]
REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("Part:1",), True)
BOX_FACES = ((4, 6, 7, 5), (0, 1, 3, 2), (2, 3, 7, 6), (0, 4, 5, 1), (1, 5, 7, 3), (0, 2, 6, 4))
BOX_NORMS = ((1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (0.0, 0.0, -1.0))

WHEEL_MOTOR = MotorUse(
    model="drive_motor",
    status="verified",
    effort=12.0,
    velocity=40.0,
    effort_from="motor",
    velocity_from="motor",
    armature=0.002,
    source="unit_test",
    armature_source="unit_test",
)


def _write_box_dae(path: Path, size_mm: tuple[float, float, float], center_mm: Vec,
                   rgba: tuple[float, float, float, float] = (0.25, 0.30, 0.36, 1.0)) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    hx, hy, hz = size_mm[0] * 0.5, size_mm[1] * 0.5, size_mm[2] * 0.5
    verts = [(center_mm[0] + sx, center_mm[1] + sy, center_mm[2] + sz)
             for sx in (-hx, hx) for sy in (-hy, hy) for sz in (-hz, hz)]
    tris = []
    for ni, (a, b, c, d) in enumerate(BOX_FACES):
        tris.extend((((a, ni), (b, ni), (c, ni)), ((a, ni), (c, ni), (d, ni))))
    with DaeWriter(path, rgba, 0.001) as w:
        w.add(verts, list(BOX_NORMS), tris, rgba=rgba)
        w.close()


def _write_cyl_dae(path: Path, radius_mm: float, width_mm: float, center_mm: Vec, axis_world: Vec,
                   rgba: tuple[float, float, float, float] = (0.18, 0.18, 0.20, 1.0), n_seg: int = 32) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    u = norm(axis_world)
    ref = (1.0, 0.0, 0.0) if abs(u[0]) < 0.9 else (0.0, 1.0, 0.0)
    e2 = norm(cross(u, ref))
    e1 = cross(e2, u)
    hl = width_mm * 0.5

    def pt(rx: float, ry: float, hz: float) -> Vec:
        return (
            center_mm[0] + e1[0] * rx + e2[0] * ry + u[0] * hz,
            center_mm[1] + e1[1] * rx + e2[1] * ry + u[1] * hz,
            center_mm[2] + e1[2] * rx + e2[2] * ry + u[2] * hz,
        )

    def nm(nx: float, ny: float, nz: float) -> Vec:
        return (
            e1[0] * nx + e2[0] * ny + u[0] * nz,
            e1[1] * nx + e2[1] * ny + u[1] * nz,
            e1[2] * nx + e2[2] * ny + u[2] * nz,
        )

    verts = [pt(0.0, 0.0, -hl), pt(0.0, 0.0, hl)]
    norms = [nm(0.0, 0.0, -1.0), nm(0.0, 0.0, 1.0)]
    for i in range(n_seg):
        ang = 2.0 * math.pi * i / n_seg
        cx, cy = math.cos(ang), math.sin(ang)
        verts.append(pt(radius_mm * cx, radius_mm * cy, -hl))
        verts.append(pt(radius_mm * cx, radius_mm * cy, hl))
        norms.append(nm(cx, cy, 0.0))
    tris = []
    for i in range(n_seg):
        j = (i + 1) % n_seg
        b0, t0 = 2 + 2 * i, 3 + 2 * i
        b1, t1 = 2 + 2 * j, 3 + 2 * j
        ni, nj = 2 + i, 2 + j
        tris.extend((((b0, ni), (b1, nj), (t1, nj)), ((b0, ni), (t1, nj), (t0, ni)),
                     ((0, 0), (b1, 0), (b0, 0)), ((1, 1), (t0, 1), (t1, 1))))
    with DaeWriter(path, rgba, 0.001) as w:
        w.add(verts, norms, tris, rgba=rgba)
        w.close()


def _emit_urdf_mjcf_scene(m: RobotModel, out_dir: Path) -> None:
    robot = m.plan.robot
    (out_dir / "meshes").mkdir(parents=True, exist_ok=True)
    (out_dir / f"{robot}.urdf").write_text(urdf.urdf_text(m, out_dir), encoding="utf-8")
    for dae in sorted((out_dir / "meshes").glob("*.dae")):
        verts, tris = dae_triangles(dae)
        write_stl(dae.with_suffix(".stl"), ((verts[a], verts[b], verts[c]) for a, b, c in tris))
    d = Diagnostics()
    (out_dir / f"{robot}.xml").write_text(mjcf.mjcf_text(m, d, output_dir=out_dir), encoding="utf-8")
    assert not d.has_errors, d.format_text()
    boxes = mjcf.link_boxes(m, out_dir)
    fz = mjcf.floor_height_m(m, boxes)[0]
    (out_dir / "scene.xml").write_text(mjcf.scene_text(m, fz, boxes), encoding="utf-8")


def _build_holonomic_robot(
    out_dir: Path,
    *,
    name: str,
    base_mode: str = "auto",
    wheel_kind: str | None = None,
    layout: str = "parallel",
    outward_axles: bool = False,
    rollers: int = 16,
    radius_mm: float = 50.0,
    roller_radius_mm: float = 9.0,
    chassis_shape: str = "box",
    add_turret_pose: bool = True,
) -> RobotModel:
    """构造带 4 轮（平行轴或 45° X 布局）+ 可选云台与预设姿态的完整 RobotModel 并写出 DAE 网格。"""
    meshes_dir = out_dir / "meshes"
    meshes_dir.mkdir(parents=True, exist_ok=True)

    f_fp = Frame.identity()
    f_base = Frame.from_xyz_rpy((0.0, 0.0, 75.0), (0.0, 0.0, 0.0))
    f_fender = Frame.from_xyz_rpy((0.0, 0.0, 95.0), (0.0, 0.0, 0.0))
    f_turret = Frame.from_xyz_rpy((20.0, 0.0, 125.0), (0.0, 0.0, 0.0))

    _write_box_dae(meshes_dir / "base_link.dae", (220.0, 180.0, 40.0), f_base.origin)
    _write_box_dae(meshes_dir / "fender_link.dae", (240.0, 200.0, 12.0), f_fender.origin, rgba=(0.35, 0.4, 0.45, 1.0))
    _write_box_dae(meshes_dir / "turret_link.dae", (80.0, 60.0, 40.0), f_turret.origin, rgba=(0.2, 0.55, 0.85, 1.0))

    plan_links: list[LinkModel] = [
        LinkModel("base_link", f_base, None, False, None, collision=True, collision_shape=chassis_shape),
        LinkModel("fender_link", f_fender, None, False, None, collision=True, collision_shape="box"),
        LinkModel("turret_link", f_turret, None, False, None, collision=True, collision_shape="box"),
    ]
    plan_joints: list[JointModel] = [
        JointModel("fender_joint", "fixed", "base_link", "fender_link", f_fender.express_in(f_base),
                   None, None, None, 0.0, False, {}),
        JointModel("turret_joint", "revolute", "base_link", "turret_link", f_turret.express_in(f_base),
                   (0.0, 0.0, 1.0), Limit(-2.0, 2.0, 15.0, 4.0, False), None, 0.0, False, {}),
    ]

    inertials: dict[str, Inertial] = {
        "base_link": Inertial(6.0, (0.0, 0.0, 0.0), (24000.0, 32000.0, 48000.0, 0.0, 0.0, 0.0)),
        "fender_link": Inertial(0.4, (0.0, 0.0, 0.0), (1200.0, 1500.0, 2500.0, 0.0, 0.0, 0.0)),
        "turret_link": Inertial(0.8, (10.0, 0.0, 5.0), (800.0, 900.0, 1100.0, 0.0, 0.0, 0.0)),
    }
    meshes: dict[str, list[MeshRef]] = {
        "base_link": [REF],
        "fender_link": [REF],
        "turret_link": [REF],
    }
    wheels_cfg: list[dict] = []

    if layout == "x45":
        arm_r = 180.0
        specs = [
            ("w_fl", 45.0, 0.0),
            ("w_fr", -45.0, 0.0),
            ("w_rl", 135.0, 0.0),
            ("w_rr", -135.0, 0.0),
        ]
        for wname, az_deg, ang_deg in specs:
            az = math.radians(az_deg)
            pos = (arm_r * math.cos(az), arm_r * math.sin(az), radius_mm)
            ax_world = (math.cos(az), math.sin(az), 0.0)
            fw = Frame(pos, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
            _write_cyl_dae(meshes_dir / f"{wname}.dae", radius_mm, 26.0, pos, ax_world)
            plan_links.append(LinkModel(wname, fw, None, False, None, collision=True, collision_shape="mesh"))
            jname = f"{wname}_joint"
            plan_joints.append(JointModel(
                jname, "continuous", "base_link", wname, fw.express_in(f_base), ax_world,
                None, None, 0.0, False, {}, motor=WHEEL_MOTOR, damping=0.01,
            ))
            inertials[wname] = Inertial(0.35, (0.0, 0.0, 0.0), (260.0, 260.0, 260.0, 0.0, 0.0, 0.0))
            meshes[wname] = [REF]
            if wheel_kind is not None:
                wheels_cfg.append({
                    "link": wname,
                    "joint": jname,
                    "kind": wheel_kind,
                    "rollers": rollers,
                    "radius_mm": radius_mm,
                    "roller_radius_mm": roller_radius_mm,
                    "roller_angle_deg": ang_deg,
                })
    else:
        lx, ly = 140.0, 130.0
        specs_m = [
            ("fl_wheel", lx, ly, 45.0 if wheel_kind == "mecanum" else 0.0),
            ("fr_wheel", lx, -ly, -45.0 if wheel_kind == "mecanum" else 0.0),
            ("rl_wheel", -lx, ly, -45.0 if wheel_kind == "mecanum" else 0.0),
            ("rr_wheel", -lx, -ly, 45.0 if wheel_kind == "mecanum" else 0.0),
        ]
        for wname, wx, wy, ang_deg in specs_m:
            pos = (wx, wy, radius_mm)
            if outward_axles:
                # 左轮 +Z 朝 +Y（向外），右轮 +Z 朝 -Y（向外），关节局部转轴均为 (0, 0, 1)
                if wy > 0:
                    fw = Frame(pos, (1.0, 0.0, 0.0), (0.0, 0.0, -1.0), (0.0, 1.0, 0.0))
                else:
                    fw = Frame(pos, (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0))
                j_axis = (0.0, 0.0, 1.0)
            else:
                fw = Frame(pos, (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
                j_axis = (0.0, 1.0, 0.0)
            _write_cyl_dae(meshes_dir / f"{wname}.dae", radius_mm, 36.0, pos, (0.0, 1.0, 0.0))
            plan_links.append(LinkModel(wname, fw, None, False, None, collision=True, collision_shape="mesh"))
            jname = f"{wname}_joint"
            plan_joints.append(JointModel(
                jname, "continuous", "base_link", wname, fw.express_in(f_base), j_axis,
                None, None, 0.0, False, {}, motor=WHEEL_MOTOR, damping=0.01,
            ))
            inertials[wname] = Inertial(0.4, (0.0, 0.0, 0.0), (320.0, 480.0, 320.0, 0.0, 0.0, 0.0))
            meshes[wname] = [REF]
            if wheel_kind is not None:
                wheels_cfg.append({
                    "link": wname,
                    "joint": jname,
                    "kind": wheel_kind,
                    "rollers": rollers,
                    "radius_mm": None,           # 测试从 DAE 自动拟合 R = 50 mm
                    "roller_radius_mm": roller_radius_mm,
                    "roller_angle_deg": ang_deg,
                })

    meshplan.assign_colors(plan_links)
    poses = [PoseModel("ready", default=True, joints={"turret_joint": 0.35})] if add_turret_pose else []
    claims = ClaimReport({n: 1 for n in meshes}, [], [], [], [], [])
    mj_cfg = {
        "enabled": True,
        "base": base_mode,
        "actuators": "auto",
        "response_hz": 5.0,
        "coacd_threshold": 0.05,
        "exclude_contacts": [],
        "overrides": {},
        "connects": [],
        "wheels": wheels_cfg,
    }
    plan = BuildPlan(
        robot=name,
        front=(1.0, 0.0, 0.0),
        up=(0.0, 0.0, 1.0),
        mesh_max_dev_mm=0.1,
        mesh_uri="relative",
        base_link="base_link",
        footprint=True,
        ground=GroundSpec("lowest_point", (), None),
        links=plan_links,
        joints=plan_joints,
        meshes=meshes,
        claims=claims,
        calib_diffs=[],
        diagnostics=Diagnostics(),
        inertials=inertials,
        collision=True,
        mujoco=mj_cfg,
        poses=poses,
    )
    fp_link = LinkModel(FOOTPRINT_LINK, f_fp, None, True, None, collision=False, collision_shape="none")
    fp_joint = JointModel(FOOTPRINT_JOINT, "fixed", FOOTPRINT_LINK, "base_link", f_base.express_in(f_fp),
                          None, None, None, 0.0, False, {})
    return RobotModel(plan, 0.0, [fp_link, *plan_links], [fp_joint, *plan_joints], FOOTPRINT_LINK)


# ================================================================ 1. 纯标准库单元测试

def test_planar_base_xml_actuators_excludes_keyframes_and_urdf_untouched(tmp_path):
    m = _build_holonomic_robot(tmp_path, name="planar_bot", base_mode="planar")
    assert mjcf.PLANAR_JOINTS == ("planar_x", "planar_y", "planar_yaw")
    assert mjcf.base_kind(m) == ("planar", '配置写了 base = "planar"（虚拟平面三自由度底盘）')
    assert mjcf.min_mass_links(m) == []

    # 对比 base = "auto" 与 base = "planar" 的 URDF：逐字节 100% 相同，无任何虚拟关节污染
    m_auto = replace(m, plan=replace(m.plan, mujoco={**m.plan.mujoco, "base": "auto"}))
    urdf_planar = urdf.urdf_text(m, tmp_path)
    assert urdf_planar == urdf.urdf_text(m_auto, tmp_path)
    assert "planar_x" not in urdf_planar and "planar_yaw" not in urdf_planar

    d = Diagnostics()
    xml_text = mjcf.mjcf_text(m, d, output_dir=tmp_path)
    assert not d.codes(), d.format_text()
    root = ET.fromstring(xml_text.encode("utf-8"))

    fp_body = root.find("worldbody/body[@name='base_footprint']")
    assert fp_body is not None and fp_body.get("pos") == "0 0 0"
    assert fp_body.find("freejoint") is None
    r_joints = [(j.get("name"), j.get("type"), j.get("axis")) for j in fp_body.findall("joint")]
    assert r_joints == [
        ("planar_x", "slide", "1 0 0"),
        ("planar_y", "slide", "0 1 0"),
        ("planar_yaw", "hinge", "0 0 1"),
    ]

    # read_mjcf 只读 parent is not None 的关节：structure_diffs 零差异（零 E901）
    (tmp_path / "planar_bot.xml").write_text(xml_text, encoding="utf-8")
    plain = urdf.read_urdf_text(urdf_planar)
    assert mjcf.structure_diffs(mjcf.read_mjcf(tmp_path / "planar_bot.xml"), plain) == []

    # 执行器表：前 3 项为 planar_x / planar_y / planar_yaw 速度执行器，精确匹配总质量与整机绕根 Z 转动惯量
    omega = 2.0 * math.pi * 5.0
    m_tot = sum(i.mass_kg for i in m.plan.inertials.values())
    # 手算整机绕根 Z 惯量：base(0.048) + fender(0.0025) + turret(0.0011 + 0.8*(0.02+0.01)^2 = 0.00182)
    # + 4 个轮子：4 * (0.00032 + 0.4 * (0.14^2 + 0.13^2)) = 4 * (0.00032 + 0.0146) = 0.05968
    want_iyaw = 0.048 + 0.0025 + (0.0011 + 0.8 * (0.03 ** 2)) + 4.0 * (0.00032 + 0.4 * (0.14 ** 2 + 0.13 ** 2))
    rows = mjcf.actuator_table(m, Diagnostics())
    assert [r["joint"] for r in rows[:3]] == ["planar_x", "planar_y", "planar_yaw"]
    for r in rows[:3]:
        assert r["kind"] == "velocity" and r["kp"] is None and r["ctrlrange"] is None and r["forcerange"] is None
        assert r["source"] == "inertia"
    assert rows[0]["kv"] == pytest.approx(m_tot * omega, rel=1e-9)
    assert rows[1]["kv"] == pytest.approx(m_tot * omega, rel=1e-9)
    assert rows[2]["kv"] == pytest.approx(want_iyaw * omega, rel=1e-9)

    # 覆盖 kv 时 source = "config"
    m.plan.mujoco["overrides"] = {"planar_x": {"kv": 250.0}, "planar_yaw": {"kv": 18.0}}
    rows_ov = {r["joint"]: r for r in mjcf.actuator_table(m, Diagnostics())}
    assert rows_ov["planar_x"]["kv"] == 250.0 and rows_ov["planar_x"]["source"] == "config"
    assert rows_ov["planar_yaw"]["kv"] == 18.0 and rows_ov["planar_yaw"]["source"] == "config"
    assert rows_ov["planar_y"]["source"] == "inertia"

    # 接触排除：包含 G0 与地面 world 的排除，以及 G0 下 continuous 轮子与地面 world 的排除
    ex = {frozenset(p) for p in mjcf.contact_excludes(m)}
    for body_nm in ("base_link", "fender_link", "fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel"):
        assert frozenset(("world", body_nm)) in ex, body_nm
    assert frozenset(("world", "turret_link")) not in ex  # revolute 云台不误加 world 排除
    assert frozenset(("base_link", "turret_link")) in ex

    # keyframe：前 3 个 qpos 为 "0 0 0"，速度执行器 ctrl 为 "0"
    key = root.find("keyframe/key[@name='ready']")
    assert key is not None
    qpos_nums = [float(x) for x in (key.get("qpos") or "").split()]
    ctrl_nums = [float(x) for x in (key.get("ctrl") or "").split()]
    assert len(qpos_nums) == 3 + 5  # 3 planar + 1 turret + 4 wheels
    assert qpos_nums[:3] == [0.0, 0.0, 0.0]
    assert qpos_nums[3] == pytest.approx(0.35)
    assert len(ctrl_nums) == len(rows)
    assert ctrl_nums[:3] == [0.0, 0.0, 0.0]
    assert ctrl_nums[3] == pytest.approx(0.35)

    # 根焊接组全零质量时补 MIN_MASS 并报 W902
    m_zero = _build_holonomic_robot(tmp_path / "zero", name="zero_planar", base_mode="planar")
    m_zero.plan.inertials.clear()
    assert FOOTPRINT_LINK in mjcf.min_mass_links(m_zero)
    dz = Diagnostics()
    mjcf.mjcf_text(m_zero, dz, output_dir=tmp_path / "zero")
    assert any(i.code == "W902" and FOOTPRINT_LINK in i.where for i in dz.items)


def test_wheel_roller_ring_canonicalizes_mecanum_handedness_and_fallbacks(tmp_path):
    # 对比平行轴 (+Y) 与向外轴 (左 +Y、右 -Y)：四个麦轮在世界系下的滚子位置与转轴完全一致
    m_par = _build_holonomic_robot(tmp_path / "par", name="mec_par", wheel_kind="mecanum", outward_axles=False, rollers=12)
    m_out = _build_holonomic_robot(tmp_path / "out", name="mec_out", wheel_kind="mecanum", outward_axles=True, rollers=12)

    for wname in ("fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel"):
        kp = next(k for k in m_par.links if k.name == wname)
        jp = next(j for j in m_par.joints if j.child == wname)
        wp = next(w for w in m_par.plan.mujoco["wheels"] if w["link"] == wname)
        rp = mjcf.wheel_roller_ring(m_par, kp, jp, wp, tmp_path / "par")

        ko = next(k for k in m_out.links if k.name == wname)
        jo = next(j for j in m_out.joints if j.child == wname)
        wo = next(w for w in m_out.plan.mujoco["wheels"] if w["link"] == wname)
        ro = mjcf.wheel_roller_ring(m_out, ko, jo, wo, tmp_path / "out")

        # 变换回世界设计坐标（米）比较
        assert rp["radius_m"] == pytest.approx(0.05, rel=1e-4)
        assert ro["radius_m"] == pytest.approx(0.05, rel=1e-4)
        u_world_p = kp.cad_frame.direction(rp["axis_u"])
        u_world_o = ko.cad_frame.direction(ro["axis_u"])
        assert u_world_p == pytest.approx((0.0, 1.0, 0.0), abs=1e-9)
        assert u_world_o == pytest.approx((0.0, 1.0, 0.0), abs=1e-9)

        pts_p = [kp.cad_frame.direction(r["pos_m"]) for r in rp["rollers"]]
        pts_o = [ko.cad_frame.direction(r["pos_m"]) for r in ro["rollers"]]
        axs_p = [kp.cad_frame.direction(r["axis"]) for r in rp["rollers"]]
        axs_o = [ko.cad_frame.direction(r["axis"]) for r in ro["rollers"]]

        # 右轮局部系绕 X 轴翻转，起始相位可相差整数个滚子步距，集合应逐点重合且滚子轴方向平行一致
        for po, ao in zip(pts_o, axs_o):
            best_i = min(range(12), key=lambda idx: length(sub(po, pts_p[idx])))
            assert length(sub(po, pts_p[best_i])) < 1e-7, wname
            assert abs(dot(ao, axs_p[best_i])) == pytest.approx(1.0, abs=1e-7), wname

    # 无 DAE 时走 prim_points，既无 DAE 也无 prim_points 时退回默认 ((0,0,0), 0.02, 0.04)，且 r_rol <= 0.48 * R
    kp = next(k for k in m_par.links if k.name == "fl_wheel")
    jp = next(j for j in m_par.joints if j.child == "fl_wheel")
    k_pts = replace(kp, prim_points=((-30.0, -10.0, 0.0), (30.0, 10.0, 0.0), (0.0, 0.0, -30.0), (0.0, 0.0, 30.0)))
    r_from_pts = mjcf.wheel_roller_ring(m_par, k_pts, jp, {"rollers": 8, "radius_mm": None, "roller_radius_mm": 99.0}, None)
    assert r_from_pts["radius_m"] == pytest.approx(0.03, rel=1e-6)
    assert r_from_pts["width_m"] == pytest.approx(0.02, rel=1e-6)
    assert r_from_pts["roller_radius_m"] == pytest.approx(0.48 * 0.03, rel=1e-6)

    k_empty = replace(kp, prim_points=())
    r_fb = mjcf.wheel_roller_ring(m_par, k_empty, jp, {"rollers": 10}, None)
    assert (r_fb["center_m"], r_fb["width_m"], r_fb["radius_m"]) == ((0.0, 0.0, 0.0), 0.02, 0.04)


def test_passive_roller_mjcf_pipeline_coacd_skip_report_and_web_preview(tmp_path, fake_coacd):
    # chassis_shape="mesh" -> 底盘走 CoACD，4 个麦轮走 [[mujoco.wheel]] 被动胶囊滚子，验证 CoACD 精准跳过 4 轮
    work = tmp_path / "mec_work"
    m = _build_holonomic_robot(work, name="mec_bot", wheel_kind="mecanum", rollers=12, chassis_shape="mesh")
    build_dir = work / "cache" / "build"
    build_dir.mkdir(parents=True, exist_ok=True)
    model.save_plan(m.plan, build_dir / "plan.json")
    model.save_model(m, build_dir / "model.json")

    # 对比去掉 wheels 前后的 URDF：100% 逐字节相同
    m_plain = replace(m, plan=replace(m.plan, mujoco={**m.plan.mujoco, "wheels": []}))
    urdf_with_wheels = urdf.urdf_text(m, work)
    assert urdf_with_wheels == urdf.urdf_text(m_plain, work)
    assert ".r0" not in urdf_with_wheels and "capsule" not in urdf_with_wheels

    # 跑 decompose -> mjcf -> web_preview -> report 离线流水线
    (work / "robot.toml").write_text(f'[robot]\nname = "{m.plan.robot}"\nfront = "+X"\nup = "+Z"\n', encoding="utf-8")
    pipeline.reset()
    pipeline.register_core_steps()
    ctx = pipeline.make_context(work / "robot.toml", TOOL, in_blender=False)
    assert pipeline._piece_links(ctx, m) == ["base_link"]
    for step_name in ("urdf", "decompose", "mjcf", "web_preview", "report"):
        pipeline.registered()[step_name].run(ctx)
    pipeline.reset()
    assert not ctx.diags.has_errors, ctx.diags.format_text()

    # 1) 验证 CoACD 只分解了 base_link（1 次调用），4 个多滚子轮完全跳过 CoACD
    dec_json = json.loads((build_dir / decomp.FILE_NAME).read_text(encoding="utf-8"))
    assert [r["link"] for r in dec_json["links"]] == ["base_link"]
    assert len(fake_coacd.calls) == 1

    # 2) 验证 MJCF XML 结构、滚子属性、挡泥板排除与 structure_diffs == []
    xml_path = work / "mec_bot.xml"
    root = ET.parse(xml_path).getroot()
    for wname in ("fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel"):
        wb = root.find(f".//body[@name='{wname}']")
        assert wb is not None
        geoms = wb.findall("geom")
        assert len(geoms) == 1 and geoms[0].get("group") == "2" and geoms[0].get("contype") == "0"
        r_bodies = wb.findall("body")
        assert [rb.get("name") for rb in r_bodies] == [f"{wname}.r{i}" for i in range(12)]
        rg0 = r_bodies[0].find("geom")
        rj0 = r_bodies[0].find("joint")
        assert rg0 is not None and rg0.get("type") == "capsule" and rg0.get("group") == "3"
        assert rg0.get("contype") == "0" and rg0.get("conaffinity") == "1"
        assert rj0 is not None and rj0.get("type") == "hinge" and rj0.get("damping") == "0.0001"

    ex = {frozenset((e.get("body1"), e.get("body2"))) for e in root.iterfind("contact/exclude")}
    for p_body in ("base_link", "fender_link"):
        assert frozenset((p_body, "fl_wheel.r0")) in ex
        assert frozenset((p_body, "rr_wheel.r11")) in ex

    plain_doc = urdf.read_urdf(work / "mec_bot.urdf")
    assert mjcf.structure_diffs(mjcf.read_mjcf(xml_path), plain_doc) == []

    # keyframe qpos 长度 = 7 (freejoint) + 1 (turret) + 4 * (1 + 12) (wheels + rollers) = 60
    key_el = root.find("keyframe/key[@name='ready']")
    assert key_el is not None
    assert len((key_el.get("qpos") or "").split()) == 7 + 1 + 4 * (1 + 12)

    # 3) 验证 mjcf.json、report.json 与 report.md
    mj_json = json.loads((build_dir / "mjcf.json").read_text(encoding="utf-8"))
    assert len(mj_json["wheels"]) == 4
    assert mj_json["wheels"][0] == {
        "link": "fl_wheel",
        "joint": "fl_wheel_joint",
        "kind": "mecanum",
        "rollers": 12,
        "radius_mm": pytest.approx(50.0, abs=0.05),
        "roller_radius_mm": 9.0,
        "roller_angle_deg": 45.0,
    }
    rep = json.loads((work / "report.json").read_text(encoding="utf-8"))
    md = (work / "report.md").read_text(encoding="utf-8")
    assert len(rep["mujoco"]["wheels"]) == 4
    assert [w["roller_angle_deg"] for w in rep["mujoco"]["wheels"]] == [45.0, -45.0, -45.0, 45.0]
    assert "[[mujoco.wheel]]" in md and "mecanum（麦克纳姆轮）" in md and "fl_wheel" in md and "None" not in md

    # 也验证 base = "planar" 在 report.md 中的底座说明
    m_pl = replace(m, plan=replace(m.plan, mujoco={**m.plan.mujoco, "base": "planar"}))
    model.save_model(m_pl, build_dir / "model.json")
    (build_dir / "mjcf.json").write_text(
        json.dumps({**mj_json, "base": "planar", "base_reason": mjcf.base_kind(m_pl)[1]}, ensure_ascii=False),
        encoding="utf-8",
    )
    rep_pl = report.build_report(build_dir, work)
    md_pl = report._markdown(rep_pl)
    assert "虚拟平面底座" in md_pl and 'base = "planar"' in md_pl

    # 4) 验证 <robot>_preview.html 碰撞层包含 4 × 12 个低模胶囊滚子并通过 node 语法检查
    html_path = work / "mec_bot_preview.html"
    assert html_path.is_file()
    payload = web_preview.build_payload(m, work)
    by_lk = {lk["name"]: lk for lk in payload["links"]}
    for wname in ("fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel"):
        cols = by_lk[wname]["collisions"]
        assert len(cols) == 12
        assert all(c["kind"] == "capsule" and c["seg"] == 16 and c["hseg"] == 4 for c in cols)
        assert cols[0]["size"][0] == pytest.approx(0.009)
    html_txt = html_path.read_text(encoding="utf-8")
    js_start = html_txt.index("<script>\n") + len("<script>\n")
    js_end = html_txt.rindex("</script>")
    js_file = tmp_path / "preview_omni_check.js"
    js_file.write_text(html_txt[js_start:js_end], encoding="utf-8")
    proc = subprocess.run(["node", "--check", str(js_file)], capture_output=True, text=True, encoding="utf-8")
    assert proc.returncode == 0, proc.stderr


def test_all_wheels_and_primitives_build_without_coacd_installed(tmp_path):
    """底盘用几何体碰撞、4 轮用 [[mujoco.wheel]] 时，即使环境完全没装 coacd，流水线也无需调用 CoACD 并顺利出齐产物与报告。"""
    work = tmp_path / "no_coacd_work"
    m = _build_holonomic_robot(work, name="omni_fast", wheel_kind="omni", layout="x45", rollers=12, chassis_shape="box")
    build_dir = work / "cache" / "build"
    build_dir.mkdir(parents=True, exist_ok=True)
    model.save_plan(m.plan, build_dir / "plan.json")
    model.save_model(m, build_dir / "model.json")
    (work / "robot.toml").write_text(f'[robot]\nname = "{m.plan.robot}"\nfront = "+X"\nup = "+Z"\n', encoding="utf-8")

    pipeline.reset()
    pipeline.register_core_steps()
    ctx = pipeline.make_context(work / "robot.toml", TOOL, in_blender=False)
    assert pipeline._piece_links(ctx, m) == []
    assert pipeline._decompose_links(ctx) is None
    for step_name in ("urdf", "decompose", "mjcf", "web_preview", "report"):
        pipeline.registered()[step_name].run(ctx)
    pipeline.reset()

    assert not ctx.diags.has_errors, ctx.diags.format_text()
    assert not (build_dir / decomp.FILE_NAME).exists()
    md = (work / "report.md").read_text(encoding="utf-8")
    assert "全部碰撞 link 使用几何体或被动滚子轮碰撞形状，无需 CoACD 凸分解。" in md


def test_keyframe_lowest_z_uses_wheel_outer_envelope_on_suspension_pose(tmp_path):
    """非 footprint 自由底盘带升降悬架 [[pose]]：_lowest_z_at_pose_m 按轮子外包络 (center_m, u, R, width_m) 抬高 keyframe z_base。"""
    work = tmp_path / "susp_work"
    m = _build_holonomic_robot(work, name="susp_omni", base_mode="free", wheel_kind="omni", layout="parallel",
                               rollers=12, radius_mm=30.0)
    # 改成无 footprint（根 link = base_link，无 ground_height_mm），DAE 轮径仅 30 mm，但显式设 radius_mm = 120 mm
    # 这样底盘下底面（base_link z = -20 mm）比 DAE 轮底（-25 - 30 = -55 mm，伸出 25 mm 后 -80 mm）高，
    # 再给底盘设一个更低的护板（z = -90 mm）：若误用 DAE 顶点，伸出后最低点仍是护板 -90 mm（z_base = 0）；
    # 用轮子外包络 R = 120 mm 时，轮底从 -145 mm 降到 -170 mm，z_base 必须精确抬高 +0.025 m！
    _write_box_dae(work / "meshes" / "fender_link.dae", (100.0, 100.0, 20.0), (0.0, 0.0, -5.0))
    m.plan.footprint = False
    m.ground_height_mm = None
    m.root = "base_link"
    m.links = [k for k in m.links if k.name != FOOTPRINT_LINK]
    m.joints = [j for j in m.joints if j.name != FOOTPRINT_JOINT]
    f_base = next(k for k in m.links if k.name == "base_link").cad_frame
    f_susp = Frame.from_xyz_rpy((0.0, 0.0, 75.0), (0.0, 0.0, 0.0))
    m.links.insert(1, LinkModel("susp_link", f_susp, None, True, None, collision=False, collision_shape="none"))
    m.joints.insert(0, JointModel(
        "susp_joint", "prismatic", "base_link", "susp_link", f_susp.express_in(f_base),
        (0.0, 0.0, -1.0), Limit(0.0, 40.0, 200.0, 100.0, False), None, 0.0, False, {},
    ))
    m.plan.inertials["susp_link"] = Inertial(0.5, (0.0, 0.0, 0.0), (100.0, 100.0, 100.0, 0.0, 0.0, 0.0))
    for idx, j in enumerate(m.joints):
        if j.child.endswith("_wheel"):
            wk = next(k for k in m.links if k.name == j.child)
            m.joints[idx] = replace(j, parent="susp_link", origin=wk.cad_frame.express_in(f_susp))
    for w in m.plan.mujoco["wheels"]:
        w["radius_mm"] = 120.0
    m.plan.poses = [PoseModel("raised_chassis", default=True, joints={"susp_joint": 25.0, "turret_joint": 0.2})]

    xml_text = mjcf.mjcf_text(m, Diagnostics(), output_dir=work)
    root = ET.fromstring(xml_text.encode("utf-8"))
    key = root.find("keyframe/key[@name='raised_chassis']")
    assert key is not None
    qpos_vals = [float(v) for v in (key.get("qpos") or "").split()]
    assert qpos_vals[2] == pytest.approx(0.025, abs=1e-5)


# ================================================================ 2. 真 MuJoCo 4.2.0 37° 航向全向闭环物理测试

def _quat_z(yaw_rad: float) -> tuple[float, float, float, float]:
    return (math.cos(0.5 * yaw_rad), 0.0, 0.0, math.sin(0.5 * yaw_rad))


def _body_yaw(xmat_9) -> float:
    return math.atan2(float(xmat_9[3]), float(xmat_9[0]))


def _angle_diff(a: float, b: float) -> float:
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def _assert_no_mj_warnings(mujoco, d) -> None:
    warned = [(mujoco.mjtWarning(i).name, int(d.warning[i].number))
              for i in range(len(d.warning)) if d.warning[i].number > 0]
    assert warned == [], f"MuJoCo 仿真出现警告：{warned}"


@pytest.mark.real_mujoco
def test_real_mujoco_planar_base_holonomic_at_37_deg_and_mjcheck(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    out_dir = tmp_path / "out"
    m = _build_holonomic_robot(out_dir, name="planar_real", base_mode="planar")
    _emit_urdf_mjcf_scene(m, out_dir)

    # 1) mjcheck.run_check 通过且 0 警告
    diags = Diagnostics()
    chk = mjcheck.run_check(m, out_dir, tmp_path / "build", diags, find=lambda tried=None, tick=None: [sys.executable])
    assert chk["status"] == "ok", (chk["messages"], diags.format_text())
    assert diags.items == [], diags.format_text()

    mdl = mujoco.MjModel.from_xml_path(str(out_dir / "scene.xml"))
    data = mujoco.MjData(mdl)
    assert mdl.nkey == 1 and len(mdl.key_qpos[0]) == mdl.nq
    mujoco.mj_resetDataKeyframe(mdl, data, 0)
    mujoco.mj_forward(mdl, data)
    j_tur = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "turret_joint")
    assert float(data.qpos[mdl.jnt_qposadr[j_tur]]) == pytest.approx(0.35, abs=1e-6)
    assert data.ncon == 0  # floor (world) 与平面底盘及轮子完全排除接触

    # 2) 37° 世界航向角 + 非零初始坐标 (0.3, -0.2) 下的闭环前进 (+X local)、横移 (+Y local)、原地自转 (+Yaw)
    yaw0 = math.radians(37.0)
    x0, y0 = 0.30, -0.20
    jx = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "planar_x")
    jy = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "planar_y")
    jw = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "planar_yaw")
    ax_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "planar_x")
    ay_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "planar_y")
    aw_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "planar_yaw")
    at_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "turret_joint")
    b_base = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "base_link")

    def run_planar_cmd(vx_local: float, vy_local: float, wz_cmd: float, duration: float = 1.0):
        mujoco.mj_resetData(mdl, data)
        data.qpos[mdl.jnt_qposadr[jx]] = x0
        data.qpos[mdl.jnt_qposadr[jy]] = y0
        data.qpos[mdl.jnt_qposadr[jw]] = yaw0
        mujoco.mj_forward(mdl, data)
        p_start = (float(data.xpos[b_base][0]), float(data.xpos[b_base][1]))
        steps = int(round(duration / mdl.opt.timestep))
        for _ in range(steps):
            cur_yaw = float(data.qpos[mdl.jnt_qposadr[jw]])
            cy, sy = math.cos(cur_yaw), math.sin(cur_yaw)
            data.ctrl[:] = 0.0
            data.ctrl[ax_id] = vx_local * cy - vy_local * sy
            data.ctrl[ay_id] = vx_local * sy + vy_local * cy
            data.ctrl[aw_id] = wz_cmd if wz_cmd != 0.0 else 4.0 * _angle_diff(yaw0, cur_yaw)
            data.ctrl[at_id] = 0.0
            mujoco.mj_step(mdl, data)
        _assert_no_mj_warnings(mujoco, data)
        dx_w = float(data.xpos[b_base][0]) - p_start[0]
        dy_w = float(data.xpos[b_base][1]) - p_start[1]
        c0, s0 = math.cos(yaw0), math.sin(yaw0)
        dx_loc = dx_w * c0 + dy_w * s0
        dy_loc = -dx_w * s0 + dy_w * c0
        dyaw = _angle_diff(float(data.qpos[mdl.jnt_qposadr[jw]]), yaw0)
        return dx_loc, dy_loc, dyaw

    fwd_x, fwd_y, fwd_yaw = run_planar_cmd(0.5, 0.0, 0.0)
    assert fwd_x > 0.42 and abs(fwd_y) < 0.002 and abs(fwd_yaw) < 0.005

    lat_x, lat_y, lat_yaw = run_planar_cmd(0.0, 0.5, 0.0)
    assert lat_y > 0.42 and abs(lat_x) < 0.002 and abs(lat_yaw) < 0.005

    sp_x, sp_y, sp_yaw = run_planar_cmd(0.0, 0.0, 1.2)
    assert sp_yaw > 1.0 and abs(sp_x) < 0.002 and abs(sp_y) < 0.002

    # 3) 验证平面底盘对外部动态障碍物保持真实碰撞，而对 worldbody 地面零干涉
    obs_scene = (
        '<mujoco model="planar_obs_test">\n'
        '  <include file="scene.xml"/>\n'
        '  <worldbody>\n'
        '    <body name="crate" pos="0.30 0.0 0.075">\n'
        '      <freejoint/>\n'
        '      <geom name="crate_g" type="box" size="0.04 0.04 0.04" mass="0.2"/>\n'
        '    </body>\n'
        '  </worldbody>\n'
        '</mujoco>\n'
    )
    (out_dir / "obs_scene.xml").write_text(obs_scene, encoding="utf-8")
    m_obs = mujoco.MjModel.from_xml_path(str(out_dir / "obs_scene.xml"))
    d_obs = mujoco.MjData(m_obs)
    b_crate = mujoco.mj_name2id(m_obs, mujoco.mjtObj.mjOBJ_BODY, "crate")
    ax_obs = mujoco.mj_name2id(m_obs, mujoco.mjtObj.mjOBJ_ACTUATOR, "planar_x")
    for _ in range(int(round(0.8 / m_obs.opt.timestep))):
        d_obs.ctrl[:] = 0.0
        d_obs.ctrl[ax_obs] = 0.5
        mujoco.mj_step(m_obs, d_obs)
    _assert_no_mj_warnings(mujoco, d_obs)
    assert float(d_obs.xpos[b_crate][0]) > 0.42  # 底盘成功推动动态箱子前进


@pytest.mark.real_mujoco
def test_real_mujoco_x45_omniwheel_holonomic_at_37_deg(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    out_dir = tmp_path / "out"
    m = _build_holonomic_robot(
        out_dir, name="omni_x45", base_mode="auto", wheel_kind="omni", layout="x45",
        rollers=16, radius_mm=50.0, roller_radius_mm=9.0,
    )
    _emit_urdf_mjcf_scene(m, out_dir)

    plain = urdf.read_urdf(out_dir / "omni_x45.urdf")
    assert mjcf.structure_diffs(mjcf.read_mjcf(out_dir / "omni_x45.xml"), plain) == []

    diags = Diagnostics()
    chk = mjcheck.run_check(m, out_dir, tmp_path / "build", diags, find=lambda tried=None, tick=None: [sys.executable])
    assert chk["status"] == "ok", (chk["messages"], diags.format_text())
    assert not [i for i in diags.items if i.code in ("W903", "E901", "E902")], diags.format_text()

    mdl = mujoco.MjModel.from_xml_path(str(out_dir / "scene.xml"))
    data = mujoco.MjData(mdl)
    assert mdl.nkey == 1 and len(mdl.key_qpos[0]) == mdl.nq
    mujoco.mj_resetDataKeyframe(mdl, data, 0)
    mujoco.mj_forward(mdl, data)
    j_tur = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "turret_joint")
    assert float(data.qpos[mdl.jnt_qposadr[j_tur]]) == pytest.approx(0.35, abs=1e-6)

    yaw0 = math.radians(37.0)
    b_base = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    at_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "turret_joint")
    wheel_specs = [
        ("w_fl_joint", math.radians(45.0)),
        ("w_fr_joint", math.radians(-45.0)),
        ("w_rl_joint", math.radians(135.0)),
        ("w_rr_joint", math.radians(-135.0)),
    ]
    act_ids = [(mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, jn), az) for jn, az in wheel_specs]
    R_m, L_m = 0.05, 0.18

    def run_omni_trial(vx_cmd: float, vy_cmd: float, wz_cmd: float, duration: float = 1.4, closed_loop: bool = True):
        mujoco.mj_resetData(mdl, data)
        qw, qx, qy, qz = _quat_z(yaw0)
        data.qpos[0:7] = [0.0, 0.0, 0.0, qw, qx, qy, qz]
        mujoco.mj_forward(mdl, data)
        # 先静置 0.15s 让胶囊滚子与地面接触平稳贴合
        for _ in range(int(round(0.15 / mdl.opt.timestep))):
            data.ctrl[:] = 0.0
            mujoco.mj_step(mdl, data)
        p0 = (float(data.xpos[b_base][0]), float(data.xpos[b_base][1]))
        psi_ref = _body_yaw(data.xmat[b_base])
        steps = int(round(duration / mdl.opt.timestep))
        for step in range(steps):
            ramp = min(1.0, (step + 1) / max(1, int(0.2 / mdl.opt.timestep)))
            cur_yaw = _body_yaw(data.xmat[b_base])
            if not closed_loop:
                vx, vy, wz = vx_cmd * ramp, vy_cmd * ramp, wz_cmd * ramp
            elif wz_cmd == 0.0:
                vx = vx_cmd * ramp
                vy = vy_cmd * ramp
                wz = 3.5 * _angle_diff(psi_ref, cur_yaw)
            else:
                dx_w = float(data.xpos[b_base][0]) - p0[0]
                dy_w = float(data.xpos[b_base][1]) - p0[1]
                cy, sy = math.cos(cur_yaw), math.sin(cur_yaw)
                err_x = -(dx_w * cy + dy_w * sy)
                err_y = -(-dx_w * sy + dy_w * cy)
                vx = 2.0 * err_x
                vy = 2.0 * err_y
                wz = wz_cmd * ramp
            data.ctrl[:] = 0.0
            data.ctrl[at_id] = 0.0
            for aid, az in act_ids:
                data.ctrl[aid] = (vx * math.sin(az) - vy * math.cos(az) - wz * L_m) / R_m
            mujoco.mj_step(mdl, data)
        _assert_no_mj_warnings(mujoco, data)
        dx_w = float(data.xpos[b_base][0]) - p0[0]
        dy_w = float(data.xpos[b_base][1]) - p0[1]
        c0, s0 = math.cos(psi_ref), math.sin(psi_ref)
        dx_loc = dx_w * c0 + dy_w * s0
        dy_loc = -dx_w * s0 + dy_w * c0
        dyaw = _angle_diff(_body_yaw(data.xmat[b_base]), psi_ref)
        return dx_loc, dy_loc, dyaw

    for cl in (True, False):
        fx, fy, fyaw = run_omni_trial(0.32, 0.0, 0.0, closed_loop=cl)
        assert fx > 0.25 and abs(fy) < 0.02 and abs(fyaw) < math.radians(4.0), (cl, fx, fy, fyaw)

        lx, ly, lyaw = run_omni_trial(0.0, 0.32, 0.0, closed_loop=cl)
        assert ly > 0.25 and abs(lx) < 0.02 and abs(lyaw) < math.radians(4.0), (cl, lx, ly, lyaw)

        sx, sy, syaw = run_omni_trial(0.0, 0.0, 1.1, closed_loop=cl)
        assert syaw > 0.9 and math.hypot(sx, sy) < 0.02, (cl, sx, sy, syaw)


@pytest.mark.real_mujoco
@pytest.mark.parametrize("outward_axles", [False, True])
def test_real_mujoco_mecanum_holonomic_at_37_deg(tmp_path, outward_axles):
    mujoco = pytest.importorskip("mujoco")
    out_dir = tmp_path / ("out_outward" if outward_axles else "out_parallel")
    m = _build_holonomic_robot(
        out_dir, name="mecanum_4w", base_mode="auto", wheel_kind="mecanum", layout="parallel",
        outward_axles=outward_axles, rollers=16, radius_mm=50.0, roller_radius_mm=9.0,
    )
    _emit_urdf_mjcf_scene(m, out_dir)

    plain = urdf.read_urdf(out_dir / "mecanum_4w.urdf")
    assert mjcf.structure_diffs(mjcf.read_mjcf(out_dir / "mecanum_4w.xml"), plain) == []

    diags = Diagnostics()
    chk = mjcheck.run_check(m, out_dir, tmp_path / "build", diags, find=lambda tried=None, tick=None: [sys.executable])
    assert chk["status"] == "ok", (chk["messages"], diags.format_text())
    assert not [i for i in diags.items if i.code in ("W903", "E901", "E902")], diags.format_text()

    mdl = mujoco.MjModel.from_xml_path(str(out_dir / "scene.xml"))
    data = mujoco.MjData(mdl)
    yaw0 = math.radians(37.0)
    b_base = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    at_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "turret_joint")

    # outward_axles=True 时，右轮关节局部轴指向 -Y（向外），正转速方向与 +left 相反（sgn = -1）
    sgn_r = -1.0 if outward_axles else 1.0
    a_fl = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "fl_wheel_joint")
    a_fr = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "fr_wheel_joint")
    a_rl = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "rl_wheel_joint")
    a_rr = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "rr_wheel_joint")
    R_m = 0.05
    L_sum = 0.14 + 0.13  # lx + ly

    def run_mec_trial(vx_cmd: float, vy_cmd: float, wz_cmd: float, duration: float = 1.4, closed_loop: bool = True):
        mujoco.mj_resetData(mdl, data)
        qw, qx, qy, qz = _quat_z(yaw0)
        data.qpos[0:7] = [0.0, 0.0, 0.0, qw, qx, qy, qz]
        mujoco.mj_forward(mdl, data)
        for _ in range(int(round(0.15 / mdl.opt.timestep))):
            data.ctrl[:] = 0.0
            mujoco.mj_step(mdl, data)
        p0 = (float(data.xpos[b_base][0]), float(data.xpos[b_base][1]))
        psi_ref = _body_yaw(data.xmat[b_base])
        steps = int(round(duration / mdl.opt.timestep))
        for step in range(steps):
            ramp = min(1.0, (step + 1) / max(1, int(0.2 / mdl.opt.timestep)))
            cur_yaw = _body_yaw(data.xmat[b_base])
            if not closed_loop:
                vx, vy, wz = vx_cmd * ramp, vy_cmd * ramp, wz_cmd * ramp
            elif wz_cmd == 0.0:
                vx = vx_cmd * ramp
                vy = vy_cmd * ramp
                wz = 3.5 * _angle_diff(psi_ref, cur_yaw)
            else:
                dx_w = float(data.xpos[b_base][0]) - p0[0]
                dy_w = float(data.xpos[b_base][1]) - p0[1]
                cy, sy = math.cos(cur_yaw), math.sin(cur_yaw)
                vx = -2.0 * (dx_w * cy + dy_w * sy)
                vy = -2.0 * (-dx_w * sy + dy_w * cy)
                wz = wz_cmd * ramp
            data.ctrl[:] = 0.0
            data.ctrl[at_id] = 0.0
            data.ctrl[a_fl] = (vx - vy - L_sum * wz) / R_m
            data.ctrl[a_fr] = sgn_r * (vx + vy + L_sum * wz) / R_m
            data.ctrl[a_rl] = (vx + vy - L_sum * wz) / R_m
            data.ctrl[a_rr] = sgn_r * (vx - vy + L_sum * wz) / R_m
            mujoco.mj_step(mdl, data)
        _assert_no_mj_warnings(mujoco, data)
        dx_w = float(data.xpos[b_base][0]) - p0[0]
        dy_w = float(data.xpos[b_base][1]) - p0[1]
        c0, s0 = math.cos(psi_ref), math.sin(psi_ref)
        dx_loc = dx_w * c0 + dy_w * s0
        dy_loc = -dx_w * s0 + dy_w * c0
        dyaw = _angle_diff(_body_yaw(data.xmat[b_base]), psi_ref)
        return dx_loc, dy_loc, dyaw

    for cl in (True, False):
        # 前进 (+X local)
        fx, fy, fyaw = run_mec_trial(0.32, 0.0, 0.0, closed_loop=cl)
        assert fx > 0.25 and abs(fy) < 0.02 and abs(fyaw) < math.radians(4.0), (cl, fx, fy, fyaw)

        # 左横移 (+Y local) 与 右横移 (-Y local)
        lx, ly, lyaw = run_mec_trial(0.0, 0.30, 0.0, closed_loop=cl)
        assert ly > 0.20 and abs(lx) < 0.02 and abs(lyaw) < math.radians(4.0), (cl, lx, ly, lyaw)

        rx, ry, ryaw = run_mec_trial(0.0, -0.30, 0.0, closed_loop=cl)
        assert ry < -0.20 and abs(rx) < 0.02 and abs(ryaw) < math.radians(4.0), (cl, rx, ry, ryaw)

        # 原地自转 (+Yaw)
        sx, sy, syaw = run_mec_trial(0.0, 0.0, 1.1, closed_loop=cl)
        assert syaw > 0.85 and math.hypot(sx, sy) < 0.02, (cl, sx, sy, syaw)

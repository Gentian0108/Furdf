from __future__ import annotations

import ast
from dataclasses import dataclass, replace
import importlib.util
import json
import math
from pathlib import Path
import re
import sys
import types
import xml.etree.ElementTree as ET

import pytest

from furdf.core import isaac, mjcf, urdf
from furdf.core.diag import Diagnostics
from furdf.core.kinds.grounds import GroundSpec
from furdf.core.kinds.joint_types import Limit, Mimic
from furdf.core.model import BuildPlan, ClaimReport, Inertial, JointModel, LinkModel, MeshRef, MotorUse, PoseModel, RobotModel
from furdf.core.vec import Frame, Vec, dot, length, mat4_identity, sub
from helpers.build import cube_dae
from helpers.imports import CORE_ORDER
from helpers.private import private_words, sensor_words
from unit.test_code_health import _check_formatting
from unit.test_guards import STDLIB, all_imports, calls_without_encoding, mac_paths, top
from unit.test_selfcontained import strings_pointing_outside

REPO = Path(__file__).resolve().parents[2]
ISAAC_PY = REPO / "Furdf" / "furdf" / "core" / "isaac.py"
ALLOWED_CORE_IMPORTS = {"vec", "diag", "model", "tree", "urdf", "mjcf"}
MESH_REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("part:1",), False)


def _quat_rotate(q_wxyz: list[float] | tuple[float, ...], v: Vec) -> Vec:
    w, qx, qy, qz = q_wxyz
    # v' = v + 2 w (q x v) + 2 q x (q x v)
    tx = 2.0 * (qy * v[2] - qz * v[1])
    ty = 2.0 * (qz * v[0] - qx * v[2])
    tz = 2.0 * (qx * v[1] - qy * v[0])
    return (
        v[0] + w * tx + (qy * tz - qz * ty),
        v[1] + w * ty + (qz * tx - qx * tz),
        v[2] + w * tz + (qx * ty - qy * tx),
    )


def _frame_from_pos_quat(pos_m: list[float], quat_wxyz: list[float]) -> Frame:
    return Frame(
        (pos_m[0], pos_m[1], pos_m[2]),
        _quat_rotate(quat_wxyz, (1.0, 0.0, 0.0)),
        _quat_rotate(quat_wxyz, (0.0, 1.0, 0.0)),
        _quat_rotate(quat_wxyz, (0.0, 0.0, 1.0)),
    )


def _rot_err_rad(a: Frame, b: Frame) -> float:
    tr = dot(a.x, b.x) + dot(a.y, b.y) + dot(a.z, b.z)
    v = (dot(a.z, b.y) - dot(a.y, b.z), dot(a.x, b.z) - dot(a.z, b.x), dot(a.y, b.x) - dot(a.x, b.y))
    return math.atan2(length(v) * 0.5, (tr - 1.0) * 0.5)


def _link(
    name: str,
    *,
    origin_mm: Vec = (0.0, 0.0, 0.0),
    rpy_deg: Vec = (0.0, 0.0, 0.0),
    frame_only: bool = False,
    sensor_type: str | None = None,
    is_sensor: bool = False,
    is_imu: bool = False,
    fovy_deg: float | None = None,
    site_kind: str | None = None,
    site_radius_mm: float | None = None,
) -> LinkModel:
    fr = Frame.from_xyz_rpy(origin_mm, tuple(math.radians(a) for a in rpy_deg))
    col = not frame_only and site_kind is None and not is_sensor and sensor_type is None
    return LinkModel(
        name=name,
        cad_frame=fr,
        color=(0.7, 0.7, 0.7, 1.0) if col else None,
        frame_only=frame_only,
        sensor_type=sensor_type,
        collision=col,
        fovy_deg=fovy_deg,
        is_imu=is_imu,
        collision_shape="mesh" if col else "none",
        site_kind=site_kind,
        site_radius_mm=site_radius_mm,
        is_sensor=is_sensor,
    )


def _joint(
    name: str,
    jtype: str,
    parent: str,
    child: str,
    *,
    xyz_mm: Vec = (0.0, 0.0, 0.0),
    rpy_deg: Vec = (0.0, 0.0, 0.0),
    axis: Vec | None = (0.0, 0.0, 1.0),
    limit: Limit | None = None,
    mimic: Mimic | None = None,
    motor: MotorUse | None = None,
    zero_offset: float = 0.0,
) -> JointModel:
    fr = Frame.from_xyz_rpy(xyz_mm, tuple(math.radians(a) for a in rpy_deg))
    return JointModel(
        name=name,
        type=jtype,
        parent=parent,
        child=child,
        origin=fr,
        axis=None if jtype == "fixed" else axis,
        limit=limit,
        mimic=mimic,
        zero_offset=zero_offset,
        calibrated=False,
        notes={},
        motor=motor,
    )


def _motor(model_name: str, effort: float, velocity_rad_s: float, armature: float = 0.012) -> MotorUse:
    return MotorUse(
        model=model_name,
        status="verified",
        effort=effort,
        velocity=velocity_rad_s,
        effort_from="motor",
        velocity_from="motor",
        armature=armature,
        source="datasheet",
        armature_source="datasheet",
    )


def _build_multibranch_robot() -> RobotModel:
    """Multi-branch mobile dual-arm + leg + mimic gripper + prismatic slide + chained sensors & sites."""
    rs02 = _motor("robstride_rs02_48v", effort=17.0, velocity_rad_s=20.0, armature=0.018)
    rs00 = _motor("robstride_rs00_48v", effort=14.0, velocity_rad_s=33.0, armature=0.008)
    hub_drv = _motor("hub_drive_24v", effort=6.5, velocity_rad_s=40.0, armature=0.004)

    links = [
        _link("base_link"),
        # Left arm branch (depth 1 -> 2 -> 3 -> 4 + chained camera + site + mimic jaw)
        _link("l_upper"),
        _link("l_forearm"),
        _link("l_carriage"),
        _link("l_jaw_a"),
        _link("l_jaw_b"),
        _link("l_cam_bracket", frame_only=True),
        _link("l_wrist_cam", frame_only=True, is_sensor=True, sensor_type="depth_camera", fovy_deg=58.0),
        _link("l_tcp", frame_only=True, site_kind="point", site_radius_mm=5.0),
        _link("l_pad_touch", frame_only=True, site_kind="touch", site_radius_mm=12.0),
        # Right arm branch (depth 1 -> 2, symmetric to left elbow only if same downstream load; here lighter -> distinct load)
        _link("r_upper"),
        _link("r_forearm"),
        # Two identical legs for actuator grouping proof (identical subtree mass & motor!)
        _link("fl_thigh"),
        _link("fl_calf"),
        _link("fr_thigh"),
        _link("fr_calf"),
        # Continuous wheels (depth 1)
        _link("wheel_l_link"),
        _link("wheel_r_link"),
        # Chained base IMU sensor (2 fixed joints onto base_link)
        _link("imu_riser", frame_only=True),
        _link("chassis_imu", frame_only=True, is_sensor=True, is_imu=True),
    ]

    rev_lim_rs02 = Limit(-2.5, 2.5, 17.0, 20.0, False)
    rev_lim_rs00 = Limit(-2.0, 2.0, 14.0, 33.0, False)
    jaw_lim = Limit(-0.1, 0.8, 8.0, 6.0, False)
    # Prismatic internal Furdf units: lower/upper in mm, effort in N, velocity in mm/s!
    slide_lim = Limit(0.0, 60.0, 45.0, 250.0, False)

    joints = [
        # Branch 1: Left arm
        _joint("l_shoulder", "revolute", "base_link", "l_upper", xyz_mm=(120.0, 150.0, 200.0), axis=(0.0, 0.0, 1.0),
               limit=rev_lim_rs02, motor=rs02),
        _joint("l_elbow", "revolute", "l_upper", "l_forearm", xyz_mm=(220.0, 0.0, 0.0), axis=(0.0, 1.0, 0.0),
               limit=rev_lim_rs00, motor=rs00),
        _joint("l_slide", "prismatic", "l_forearm", "l_carriage", xyz_mm=(180.0, 0.0, -30.0), axis=(0.0, 0.0, 1.0),
               limit=slide_lim),
        _joint("l_jaw_master", "revolute", "l_carriage", "l_jaw_a", xyz_mm=(40.0, 20.0, 0.0), axis=(0.0, 0.0, 1.0),
               limit=jaw_lim),
        _joint("l_jaw_follower", "revolute", "l_carriage", "l_jaw_b", xyz_mm=(40.0, -20.0, 0.0), axis=(0.0, 0.0, 1.0),
               limit=jaw_lim, mimic=Mimic("l_jaw_master", multiplier=-1.0, offset=0.05)),
        # Chained fixed camera on l_carriage: l_carriage --fixed--> l_cam_bracket --fixed--> l_wrist_cam
        _joint("l_cam_bracket_j", "fixed", "l_carriage", "l_cam_bracket", xyz_mm=(30.0, -15.0, 45.0), rpy_deg=(15.0, -25.0, 40.0)),
        _joint("l_wrist_cam_j", "fixed", "l_cam_bracket", "l_wrist_cam", xyz_mm=(22.0, 8.0, 12.0), rpy_deg=(-90.0, 0.0, -90.0)),
        # Direct site on l_carriage & site on mimic link l_jaw_b
        _joint("l_tcp_j", "fixed", "l_carriage", "l_tcp", xyz_mm=(85.0, 0.0, -10.0), rpy_deg=(0.0, 30.0, 0.0)),
        _joint("l_pad_touch_j", "fixed", "l_jaw_b", "l_pad_touch", xyz_mm=(25.0, 4.0, 0.0), rpy_deg=(0.0, 0.0, 90.0)),
        # Branch 2: Right arm
        _joint("r_shoulder", "revolute", "base_link", "r_upper", xyz_mm=(120.0, -150.0, 200.0), axis=(0.0, 0.0, 1.0),
               limit=rev_lim_rs02, motor=rs02),
        _joint("r_elbow", "revolute", "r_upper", "r_forearm", xyz_mm=(220.0, 0.0, 0.0), axis=(0.0, 1.0, 0.0),
               limit=rev_lim_rs00, motor=rs00),
        # Branch 3 & 4: Symmetric front legs (fl & fr have identical downstream inertia/gravity & motor -> must group!)
        _joint("fl_hip", "revolute", "base_link", "fl_thigh", xyz_mm=(180.0, 110.0, -40.0), axis=(0.0, 1.0, 0.0),
               limit=rev_lim_rs02, motor=rs02),
        _joint("fl_knee", "revolute", "fl_thigh", "fl_calf", xyz_mm=(0.0, 0.0, -160.0), axis=(0.0, 1.0, 0.0),
               limit=rev_lim_rs00, motor=rs00),
        _joint("fr_hip", "revolute", "base_link", "fr_thigh", xyz_mm=(180.0, -110.0, -40.0), axis=(0.0, 1.0, 0.0),
               limit=rev_lim_rs02, motor=rs02),
        _joint("fr_knee", "revolute", "fr_thigh", "fr_calf", xyz_mm=(0.0, 0.0, -160.0), axis=(0.0, 1.0, 0.0),
               limit=rev_lim_rs00, motor=rs00),
        # Branch 5 & 6: Continuous velocity wheels (identical motor & wheel inertia -> must group with stiffness=0!)
        _joint("wheel_l", "continuous", "base_link", "wheel_l_link", xyz_mm=(-150.0, 140.0, -80.0), axis=(0.0, 1.0, 0.0),
               motor=hub_drv),
        _joint("wheel_r", "continuous", "base_link", "wheel_r_link", xyz_mm=(-150.0, -140.0, -80.0), axis=(0.0, 1.0, 0.0),
               motor=hub_drv),
        # Chained fixed IMU on base_link
        _joint("imu_riser_j", "fixed", "base_link", "imu_riser", xyz_mm=(-20.0, 10.0, 50.0), rpy_deg=(0.0, 0.0, 45.0)),
        _joint("chassis_imu_j", "fixed", "imu_riser", "chassis_imu", xyz_mm=(5.0, -5.0, 15.0), rpy_deg=(0.0, 180.0, 0.0)),
    ]

    inertials = {
        "base_link": Inertial(8.0, (0.0, 0.0, 0.0), (80000.0, 90000.0, 120000.0, 0.0, 0.0, 0.0)),
        "l_upper": Inertial(1.2, (110.0, 0.0, 0.0), (2000.0, 9000.0, 9000.0, 0.0, 0.0, 0.0)),
        "l_forearm": Inertial(0.9, (90.0, 0.0, 0.0), (1200.0, 5500.0, 5500.0, 0.0, 0.0, 0.0)),
        "l_carriage": Inertial(0.45, (20.0, 0.0, 0.0), (400.0, 600.0, 600.0, 0.0, 0.0, 0.0)),
        "l_jaw_a": Inertial(0.08, (15.0, 0.0, 0.0), (30.0, 45.0, 45.0, 0.0, 0.0, 0.0)),
        "l_jaw_b": Inertial(0.08, (15.0, 0.0, 0.0), (30.0, 45.0, 45.0, 0.0, 0.0, 0.0)),
        "r_upper": Inertial(1.2, (110.0, 0.0, 0.0), (2000.0, 9000.0, 9000.0, 0.0, 0.0, 0.0)),
        "r_forearm": Inertial(0.7, (80.0, 0.0, 0.0), (900.0, 4200.0, 4200.0, 0.0, 0.0, 0.0)),
        "fl_thigh": Inertial(1.1, (0.0, 0.0, -80.0), (6000.0, 6000.0, 1500.0, 0.0, 0.0, 0.0)),
        "fl_calf": Inertial(0.6, (0.0, 0.0, -90.0), (3500.0, 3500.0, 700.0, 0.0, 0.0, 0.0)),
        "fr_thigh": Inertial(1.1, (0.0, 0.0, -80.0), (6000.0, 6000.0, 1500.0, 0.0, 0.0, 0.0)),
        "fr_calf": Inertial(0.6, (0.0, 0.0, -90.0), (3500.0, 3500.0, 700.0, 0.0, 0.0, 0.0)),
        "wheel_l_link": Inertial(0.5, (0.0, 0.0, 0.0), (900.0, 1600.0, 900.0, 0.0, 0.0, 0.0)),
        "wheel_r_link": Inertial(0.5, (0.0, 0.0, 0.0), (900.0, 1600.0, 900.0, 0.0, 0.0, 0.0)),
    }
    meshes = {name: [MESH_REF] for name in inertials}
    poses = [
        PoseModel("transport", default=False, joints={"l_shoulder": 1.2}),
        PoseModel(
            "ready",
            default=True,
            joints={
                "l_shoulder": 0.25,
                "l_elbow": -0.5,
                "l_slide": 24.0,  # 24.0 mm -> 0.024 m in SI!
                "l_jaw_master": 0.3,  # mimic follower -> -1.0 * 0.3 + 0.05 = -0.25 rad!
                "fl_hip": 0.4,
                "fr_hip": 0.4,
            },
        ),
    ]
    claims = ClaimReport(per_link={k.name: 1 for k in links}, overridden=[], spatial=[], excluded=[], unclaimed=[], zero_hit=[])
    plan = BuildPlan(
        robot="quad_manip",
        front=(1.0, 0.0, 0.0),
        up=(0.0, 0.0, 1.0),
        mesh_max_dev_mm=0.5,
        mesh_uri="relative",
        base_link="base_link",
        footprint=False,
        ground=GroundSpec("none", (), None),
        links=list(links),
        joints=list(joints),
        meshes=meshes,
        claims=claims,
        calib_diffs=[],
        diagnostics=Diagnostics(),
        inertials=inertials,
        mujoco={"enabled": True, "base": "free", "actuators": "auto", "response_hz": 5.0, "overrides": {}, "exclude_contacts": [], "connects": [], "wheels": []},
        poses=poses,
    )
    return RobotModel(plan=plan, ground_height_mm=None, links=list(links), joints=list(joints), root="base_link")


def _load_generated_module(py_path: Path, mod_name: str):
    spec = importlib.util.spec_from_file_location(mod_name, py_path)
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_bfs_vs_dfs_sim2sim_bijection_and_mjcf_qpos_parity():
    model = _build_multibranch_robot()
    s2s = isaac.sim2sim_map(model)

    # Verify MuJoCo DFS matches real generated MJCF <worldbody> <joint> order 100%
    mj_xml = mjcf.mjcf_text(model, Diagnostics())
    mj_root = ET.fromstring(mj_xml.encode("utf-8"))
    mj_xml_joints = [j.get("name") for j in mj_root.findall(".//worldbody//joint") if j.get("name")]
    assert s2s["mujoco_joints"] == mj_xml_joints

    # Verify exact expected DFS vs BFS traversal on multi-branch tree
    assert s2s["mujoco_joints"] == [
        "l_shoulder", "l_elbow", "l_slide", "l_jaw_master", "l_jaw_follower",
        "r_shoulder", "r_elbow",
        "fl_hip", "fl_knee",
        "fr_hip", "fr_knee",
        "wheel_l", "wheel_r",
    ]
    assert s2s["isaac_joints"] == [
        # Depth 1 (all 6 branches on base_link in sibling declaration order)
        "l_shoulder", "r_shoulder", "fl_hip", "fr_hip", "wheel_l", "wheel_r",
        # Depth 2
        "l_elbow", "r_elbow", "fl_knee", "fr_knee",
        # Depth 3
        "l_slide",
        # Depth 4
        "l_jaw_master", "l_jaw_follower",
    ]
    assert s2s["isaac_joints"] != s2s["mujoco_joints"]

    for scope in ("all_dof", "actuated_dof"):
        sub_map = s2s[scope]
        ij = sub_map["isaac_joints"]
        mj = sub_map["mujoco_joints"]
        i2m = sub_map["isaac_to_mujoco"]
        m2i = sub_map["mujoco_to_isaac"]
        assert ij != mj
        assert i2m != m2i  # Non-trivial asymmetric permutation (not a self-inverse involution!)
        assert [ij[i] for i in i2m] == mj
        assert [mj[i] for i in m2i] == ij
        assert [i2m[i] for i in m2i] == list(range(len(ij)))
        assert [m2i[i] for i in i2m] == list(range(len(mj)))

    assert "l_jaw_follower" in s2s["all_dof"]["isaac_joints"]
    assert "l_jaw_follower" not in s2s["actuated_dof"]["isaac_joints"]
    assert "l_jaw_follower" not in s2s["actuated_dof"]["mujoco_joints"]


def test_actuator_grouping_mimic_zero_gains_and_prismatic_si_units():
    model = _build_multibranch_robot()
    groups = isaac.isaac_actuator_groups(model)
    s2s = isaac.sim2sim_map(model)

    # 1. Mimic protection: isolated into "mimic_passive" with stiffness == 0.0 and damping == 0.0
    assert "mimic_passive" in groups
    mp = groups["mimic_passive"]
    assert mp["joint_names_expr"] == ["l_jaw_follower"]
    assert mp["stiffness"] == 0.0 and mp["damping"] == 0.0
    assert mp["control_mode"] == "passive_mimic"
    assert s2s["mimic_joints"] == {
        "l_jaw_follower": {"parent": "l_jaw_master", "multiplier": -1.0, "offset": 0.05},
    }

    # Mimic joint never appears in any active actuator group
    active_joints_grouped = [jn for gname, g in groups.items() if gname != "mimic_passive" for jn in g["joint_names_expr"]]
    assert "l_jaw_follower" not in active_joints_grouped
    assert sorted(active_joints_grouped) == sorted(s2s["actuated_dof"]["isaac_joints"])

    # 2. Continuous velocity wheels grouped together under motor name with stiffness == 0.0 and damping == kv > 0
    assert "hub_drive_24v" in groups
    wg = groups["hub_drive_24v"]
    assert wg["joint_names_expr"] == ["wheel_l", "wheel_r"]
    assert wg["control_mode"] == "velocity"
    assert wg["stiffness"] == 0.0 and wg["damping"] > 0.0
    assert wg["effort_limit_sim"] == 6.5 and wg["velocity_limit_sim"] == 40.0
    assert wg["armature"] == 0.004

    # 3. Symmetric legs (fl_hip + fr_hip, fl_knee + fr_knee) share identical physics & motor -> grouped cleanly!
    hip_group = next(g for g in groups.values() if "fl_hip" in g["joint_names_expr"])
    assert hip_group["joint_names_expr"] == ["fl_hip", "fr_hip"]
    assert hip_group["motor_model"] == "robstride_rs02_48v"
    assert hip_group["stiffness"] > 0.0 and hip_group["damping"] > 0.0

    knee_group = next(g for g in groups.values() if "fl_knee" in g["joint_names_expr"])
    assert knee_group["joint_names_expr"] == ["fl_knee", "fr_knee"]
    assert knee_group["motor_model"] == "robstride_rs00_48v"

    # 4. Prismatic SI conversion (mm -> m, mm/s -> m/s, N, N/m, N*s/m, kg)
    by_jname = {row["name"]: row for row in s2s["joints"]}
    slide_meta = by_jname["l_slide"]
    assert slide_meta["type"] == "prismatic"
    assert slide_meta["lower_rad_or_m"] == pytest.approx(0.0, abs=1e-12)
    assert slide_meta["upper_rad_or_m"] == pytest.approx(0.06, abs=1e-12)
    assert slide_meta["default_pos_rad_or_m"] == pytest.approx(0.024, abs=1e-12)
    assert slide_meta["effort_limit"] == pytest.approx(45.0, abs=1e-12)
    assert slide_meta["velocity_limit"] == pytest.approx(0.25, abs=1e-12)
    assert slide_meta["kp"] > 0.0 and slide_meta["kv"] > 0.0

    mimic_meta = by_jname["l_jaw_follower"]
    assert mimic_meta["is_mimic"] is True
    assert mimic_meta["kp"] == 0.0 and mimic_meta["kv"] == 0.0
    assert mimic_meta["default_pos_rad_or_m"] == pytest.approx(-0.25, abs=1e-12)


def test_cross_unit_revolute_to_prismatic_mimic_and_disabled_mjcf_actuators():
    """Verify revolute master -> prismatic follower mimic converts multiplier (m/rad) and offset (m) cleanly,
    and [mujoco] actuators='none' still sizes Isaac Lab actuators properly."""
    links = [_link("base"), _link("crank"), _link("slider")]
    # Furdf config multiplier for length/angle is mm/deg in user config -> internal mimic_gain is mm/rad;
    # here Mimic stores raw multiplier before to_internal_multiplier: 1.0 mm/deg -> (180/pi) mm/rad -> (0.18/pi) m/rad!
    joints = [
        _joint("crank_j", "revolute", "base", "crank", limit=Limit(-1.5, 1.5, 10.0, 5.0, False)),
        _joint(
            "slider_j",
            "prismatic",
            "base",
            "slider",
            limit=Limit(-50.0, 50.0, 30.0, 200.0, False),
            mimic=Mimic("crank_j", multiplier=0.5, offset=12.0),  # offset 12 mm -> 0.012 m
        ),
    ]
    inertials = {
        "base": Inertial(2.0, (0.0, 0.0, 0.0), (1000.0, 1000.0, 1000.0, 0.0, 0.0, 0.0)),
        "crank": Inertial(0.3, (20.0, 0.0, 0.0), (100.0, 200.0, 200.0, 0.0, 0.0, 0.0)),
        "slider": Inertial(0.4, (0.0, 0.0, 10.0), (150.0, 150.0, 150.0, 0.0, 0.0, 0.0)),
    }
    claims = ClaimReport(per_link={k.name: 1 for k in links}, overridden=[], spatial=[], excluded=[], unclaimed=[], zero_hit=[])
    plan = BuildPlan(
        robot="rack_pinion",
        front=(1.0, 0.0, 0.0),
        up=(0.0, 0.0, 1.0),
        mesh_max_dev_mm=0.5,
        mesh_uri="relative",
        base_link="base",
        footprint=False,
        ground=GroundSpec("none", (), None),
        links=links,
        joints=joints,
        meshes={},
        claims=claims,
        calib_diffs=[],
        diagnostics=Diagnostics(),
        inertials=inertials,
        mujoco={"enabled": True, "base": "fixed", "actuators": "none", "response_hz": 5.0, "overrides": {}, "exclude_contacts": [], "connects": [], "wheels": []},
    )
    m = RobotModel(plan=plan, ground_height_mm=None, links=links, joints=joints, root="base")

    doc = urdf.read_urdf_text(urdf.urdf_text(m))
    urdf_slider = next(j for j in doc.joints if j.name == "slider_j")
    assert urdf_slider.mimic is not None

    mimics = isaac.mimic_joints(m)
    assert mimics["slider_j"]["parent"] == "crank_j"
    assert mimics["slider_j"]["multiplier"] == pytest.approx(urdf_slider.mimic["multiplier"], rel=1e-7)
    assert mimics["slider_j"]["offset"] == pytest.approx(0.012, abs=1e-12)

    groups = isaac.isaac_actuator_groups(m)
    assert groups["crank_j_act"]["stiffness"] > 0.0
    assert groups["mimic_passive"]["stiffness"] == 0.0 and groups["mimic_passive"]["damping"] == 0.0


def test_preserved_frame_offsets_chained_transforms_and_footprint_accuracy():
    model = _build_multibranch_robot()
    offsets = isaac.preserved_frame_offsets(model)
    assert set(offsets) == {"l_wrist_cam", "l_tcp", "l_pad_touch", "chassis_imu"}

    assert offsets["l_wrist_cam"]["parent_body"] == "l_carriage"
    assert offsets["l_wrist_cam"]["kind"] == "sensor"
    assert offsets["l_tcp"]["parent_body"] == "l_carriage"
    assert offsets["l_tcp"]["kind"] == "site:point"
    assert offsets["l_pad_touch"]["parent_body"] == "l_jaw_b"
    assert offsets["l_pad_touch"]["kind"] == "site:touch"
    assert offsets["chassis_imu"]["parent_body"] == "base_link"
    assert offsets["chassis_imu"]["kind"] == "sensor"

    # Cross-check against full URDF forward kinematics at an arbitrary non-zero configuration!
    doc = urdf.read_urdf_text(urdf.urdf_text(model))
    fk_poses = urdf.urdf_fk(doc, {
        "l_shoulder": 0.63,
        "l_elbow": -0.91,
        "l_slide": 0.041,
        "l_jaw_master": 0.42,
    })
    by_child = {j.child: j for j in model.joints}
    for frame_name, entry in offsets.items():
        assert set(entry) == {"parent_body", "kind", "pos_m", "quat_wxyz", "rpy_rad"}
        parent = entry["parent_body"]
        assert parent == model.root or by_child[parent].type != "fixed"

        # Unit quaternion check
        q = entry["quat_wxyz"]
        assert abs(math.sqrt(sum(c * c for c in q)) - 1.0) < 1e-11

        # Reconstruct world frame from preserved parent body + (pos_m, quat_wxyz)
        rel_from_quat = _frame_from_pos_quat(entry["pos_m"], q)
        rel_from_rpy = Frame.from_xyz_rpy(tuple(entry["pos_m"]), tuple(entry["rpy_rad"]))
        assert length(sub(rel_from_quat.origin, rel_from_rpy.origin)) < 1e-9
        assert _rot_err_rad(rel_from_quat, rel_from_rpy) < 1e-9

        world_reconstructed = fk_poses[parent].compose(rel_from_quat)
        world_exact = fk_poses[frame_name]
        assert length(sub(world_reconstructed.origin, world_exact.origin)) < 1e-8  # << 1e-6 m!
        assert _rot_err_rad(world_reconstructed, world_exact) < 1e-7  # << 1e-6 rad!

    # Test 180-degree rotation branches of frame_quat_wxyz (around X, Y, Z, diagonal axes)
    for axis, angle in (
        ((1.0, 0.0, 0.0), math.pi),
        ((0.0, 1.0, 0.0), math.pi),
        ((0.0, 0.0, 1.0), math.pi),
        ((1.0, 1.0, 0.0), math.pi),
        ((0.0, 1.0, 1.0), math.pi),
        ((1.0, -2.0, 3.0), 2.45),
    ):
        fr_test = Frame.identity().rotated(axis, angle)
        qt = isaac.frame_quat_wxyz(fr_test)
        assert abs(math.sqrt(sum(c * c for c in qt)) - 1.0) < 1e-11
        assert _rot_err_rad(_frame_from_pos_quat([0.0, 0.0, 0.0], list(qt)), fr_test) < 1e-11

    # Also verify footprint=True merges base_link fixed sensors up to "footprint"
    fp_link = _link("footprint", frame_only=True)
    fp_joint = _joint("footprint_joint", "fixed", "footprint", "base_link", xyz_mm=(0.0, 0.0, 125.0))
    fp_model = RobotModel(
        plan=replace(model.plan, footprint=True),
        ground_height_mm=-125.0,
        links=[fp_link, *model.links],
        joints=[fp_joint, *model.joints],
        root="footprint",
    )
    fp_offsets = isaac.preserved_frame_offsets(fp_model)
    assert fp_offsets["chassis_imu"]["parent_body"] == "footprint"
    assert fp_offsets["chassis_imu"]["pos_m"][2] == pytest.approx(offsets["chassis_imu"]["pos_m"][2] + 0.125, abs=1e-9)


def test_generated_isaac_lab_py_plain_import_and_fake_isaaclab_articulation_cfg(tmp_path, monkeypatch):
    model = _build_multibranch_robot()
    # Write a real base_link DAE with lowest Z at -95 mm -> floor_z_m = -0.095 -> spawn_z_m = 0.095 m!
    out_dir = tmp_path / "out"
    cube_dae(out_dir / "meshes" / "base_link.dae", center=(0.0, 0.0, -45.0), size=100.0, solid=True)

    # Inject [isaac] and [[loop]] attributes dynamically just like loop-cfg-099 adds on BuildPlan
    @dataclass
    class FakeLoopModel:
        name: str
        kind: str
        link1: str
        link2: str
        local_anchor1_m: tuple[float, float, float]
        local_anchor2_m: tuple[float, float, float]
        local_axis1: tuple[float, float, float] | None = None
        local_axis2: tuple[float, float, float] | None = None
        solref: tuple[float, float] | None = None

    model.plan.isaac = {  # type: ignore[attr-defined]
        "enabled": True,
        "visual_mesh": "obj",
        "fix_base": None,  # auto -> False because mujoco.base == "free"
        "merge_fixed_joints": True,
        "self_collisions": True,
    }
    model.plan.loops = [  # type: ignore[attr-defined]
        FakeLoopModel(
            name="four_bar_pin",
            kind="hinge",
            link1="fl_thigh",
            link2="fl_calf",
            local_anchor1_m=(0.02, 0.0, -0.15),
            local_anchor2_m=(0.02, 0.0, 0.01),
            local_axis1=(0.0, 1.0, 0.0),
            local_axis2=(0.0, 1.0, 0.0),
        ),
        {
            "name": "tie_rod",
            "kind": "connect",
            "link1": "fr_thigh",
            "link2": "fr_calf",
            "anchor1_mm": [180.0, -110.0, -180.0],
            "anchor2_mm": [180.0, -110.0, -180.0],
        },
    ]

    py_path, json_path = isaac.write_isaac(model, out_dir)
    assert py_path == out_dir / "quad_manip_isaac_lab.py"
    assert json_path == out_dir / "quad_manip_sim2sim.json"
    assert py_path.is_file() and json_path.is_file()

    # 1. Plain standard-library Python import (no isaaclab installed)
    plain_mod = _load_generated_module(py_path, "gen_plain_quad_manip")
    assert plain_mod.QUAD_MANIP_CFG is None
    assert plain_mod.ROBOT_CFG is None
    assert plain_mod.URDF_FILENAME == "quad_manip.urdf"
    assert plain_mod.ARTICULATION_SPEC["fix_base"] is False
    assert plain_mod.ARTICULATION_SPEC["merge_fixed_joints"] is True
    assert plain_mod.ARTICULATION_SPEC["self_collisions"] is True
    assert plain_mod.ARTICULATION_SPEC["collider_type"] == "convex_decomposition"
    assert plain_mod.ARTICULATION_SPEC["spawn_z_m"] == pytest.approx(0.095, abs=1e-6)
    assert plain_mod.ARTICULATION_SPEC["init_joint_pos"]["l_slide"] == pytest.approx(0.024, abs=1e-9)
    assert plain_mod.ARTICULATION_SPEC["init_joint_pos"]["l_jaw_follower"] == pytest.approx(-0.25, abs=1e-9)
    assert len(plain_mod.CLOSED_LOOPS) == 2
    assert plain_mod.CLOSED_LOOPS[0]["name"] == "four_bar_pin"
    assert plain_mod.CLOSED_LOOPS[0]["axis"] == [0.0, 1.0, 0.0]

    # Sim2Sim helper functions work on Python lists AND batch 2D tensor-like objects!
    isaac_q = [float(i * 10 + 1) for i in range(len(plain_mod.ISAAC_JOINTS))]
    mj_q = plain_mod.isaac_to_mujoco(isaac_q)
    assert mj_q != isaac_q
    assert plain_mod.mujoco_to_isaac(mj_q) == isaac_q

    isaac_tau = [float(i + 0.5) for i in range(len(plain_mod.ACTUATED_ISAAC_JOINTS))]
    mj_tau = plain_mod.isaac_to_mujoco(isaac_tau, actuated_only=True)
    assert plain_mod.mujoco_to_isaac(mj_tau, actuated_only=True) == isaac_tau

    class FakeBatchTensor:
        def __init__(self, rows: list[list[float]]):
            self.rows = rows
            self.shape = (len(rows), len(rows[0]))

        def __getitem__(self, item):
            assert isinstance(item, tuple) and item[0] is Ellipsis and isinstance(item[1], list)
            idx = item[1]
            return FakeBatchTensor([[r[i] for i in idx] for r in self.rows])

    batch = FakeBatchTensor([isaac_q, [v * 2.0 for v in isaac_q]])
    batch_mj = plain_mod.isaac_to_mujoco(batch)
    batch_back = plain_mod.mujoco_to_isaac(batch_mj)
    assert batch_back.rows == batch.rows

    with pytest.raises(RuntimeError):
        plain_mod.make_articulation_cfg()

    # 2. Inject fake Isaac Lab 2.x stub modules (isaaclab.sim / isaaclab.assets / isaaclab.actuators)
    fake_sim = types.ModuleType("isaaclab.sim")
    fake_assets = types.ModuleType("isaaclab.assets")
    fake_actuators = types.ModuleType("isaaclab.actuators")

    class FakeUrdfFileCfg:
        class JointDriveCfg:
            class PDGainsCfg:
                def __init__(self, **kw):
                    self.kw = kw

            def __init__(self, **kw):
                self.kw = kw

        def __init__(self, **kw):
            self.__dict__.update(kw)

    class FakeRigidBodyPropertiesCfg:
        def __init__(self, **kw):
            self.__dict__.update(kw)

    class FakeArticulationRootPropertiesCfg:
        def __init__(self, **kw):
            self.__dict__.update(kw)

    class FakeImplicitActuatorCfg:
        def __init__(self, *, joint_names_expr, stiffness, damping, armature=0.0, effort_limit_sim=None, velocity_limit_sim=None):
            self.joint_names_expr = joint_names_expr
            self.stiffness = stiffness
            self.damping = damping
            self.armature = armature
            self.effort_limit_sim = effort_limit_sim
            self.velocity_limit_sim = velocity_limit_sim

    class FakeArticulationCfg:
        class InitialStateCfg:
            def __init__(self, *, pos, joint_pos):
                self.pos = pos
                self.joint_pos = joint_pos

        def __init__(self, *, prim_path, spawn, init_state, actuators):
            self.prim_path = prim_path
            self.spawn = spawn
            self.init_state = init_state
            self.actuators = actuators

    fake_sim.UrdfFileCfg = FakeUrdfFileCfg  # type: ignore[attr-defined]
    fake_sim.RigidBodyPropertiesCfg = FakeRigidBodyPropertiesCfg  # type: ignore[attr-defined]
    fake_sim.ArticulationRootPropertiesCfg = FakeArticulationRootPropertiesCfg  # type: ignore[attr-defined]
    fake_assets.ArticulationCfg = FakeArticulationCfg  # type: ignore[attr-defined]
    fake_actuators.ImplicitActuatorCfg = FakeImplicitActuatorCfg  # type: ignore[attr-defined]

    monkeypatch.setitem(sys.modules, "isaaclab.sim", fake_sim)
    monkeypatch.setitem(sys.modules, "isaaclab.assets", fake_assets)
    monkeypatch.setitem(sys.modules, "isaaclab.actuators", fake_actuators)

    lab_mod = _load_generated_module(py_path, "gen_isaaclab2_quad_manip")
    cfg_obj = lab_mod.QUAD_MANIP_CFG
    assert isinstance(cfg_obj, FakeArticulationCfg)
    assert lab_mod.ROBOT_CFG is cfg_obj
    assert cfg_obj.prim_path == "{ENV_REGEX_NS}/Robot"
    assert isinstance(cfg_obj.spawn, FakeUrdfFileCfg)
    assert cfg_obj.spawn.asset_path == str((out_dir / "quad_manip.urdf").resolve())
    assert cfg_obj.spawn.fix_base is False
    assert cfg_obj.spawn.merge_fixed_joints is True
    assert cfg_obj.spawn.self_collision is True
    assert cfg_obj.spawn.collider_type == "convex_decomposition"
    assert cfg_obj.spawn.articulation_props.enabled_self_collisions is True
    assert cfg_obj.init_state.pos == pytest.approx((0.0, 0.0, 0.095), abs=1e-6)
    assert cfg_obj.init_state.joint_pos["l_slide"] == pytest.approx(0.024, abs=1e-9)
    assert cfg_obj.actuators["mimic_passive"].stiffness == 0.0
    assert cfg_obj.actuators["mimic_passive"].damping == 0.0
    assert cfg_obj.actuators["hub_drive_24v"].stiffness == 0.0
    assert cfg_obj.actuators["hub_drive_24v"].damping > 0.0


def test_convex_collider_type_isaac_urdf_selection_and_isaaclab_1x_fallback(tmp_path, monkeypatch):
    model = _build_multibranch_robot()
    out_dir = tmp_path / "out_cvx"
    out_dir.mkdir(parents=True)

    # Create <robot>_isaac.urdf and switch urdf_collision = "convex"
    isaac_urdf_file = out_dir / "quad_manip_isaac.urdf"
    isaac_urdf_file.write_text("<robot name='quad_manip'/>\n", encoding="utf-8")
    model.plan.urdf_collision = "convex"
    model.plan.isaac = {"enabled": True, "visual_mesh": "obj", "fix_base": True}  # type: ignore[attr-defined]

    py_path, json_path = isaac.write_isaac(model, out_dir)
    s2s_loaded = json.loads(json_path.read_text(encoding="utf-8"))
    assert s2s_loaded["format"] == "furdf.sim2sim" and s2s_loaded["version"] == 1

    # Test omni.isaac.lab 1.x fallback with minimal legacy ImplicitActuatorCfg (effort_limit/velocity_limit)
    fake_sim1 = types.ModuleType("omni.isaac.lab.sim")
    fake_assets1 = types.ModuleType("omni.isaac.lab.assets")
    fake_act1 = types.ModuleType("omni.isaac.lab.actuators")

    class LegacyUrdfFileCfg:
        def __init__(self, **kw):
            self.__dict__.update(kw)

    class LegacyActuatorCfg:
        def __init__(self, *, joint_names_expr, stiffness, damping, armature=0.0, effort_limit=None, velocity_limit=None):
            self.joint_names_expr = joint_names_expr
            self.stiffness = stiffness
            self.damping = damping
            self.effort_limit = effort_limit
            self.velocity_limit = velocity_limit

    class LegacyArticulationCfg:
        def __init__(self, **kw):
            self.__dict__.update(kw)

    fake_sim1.UrdfFileCfg = LegacyUrdfFileCfg  # type: ignore[attr-defined]
    fake_assets1.ArticulationCfg = LegacyArticulationCfg  # type: ignore[attr-defined]
    fake_act1.ImplicitActuatorCfg = LegacyActuatorCfg  # type: ignore[attr-defined]

    monkeypatch.setitem(sys.modules, "omni.isaac.lab.sim", fake_sim1)
    monkeypatch.setitem(sys.modules, "omni.isaac.lab.assets", fake_assets1)
    monkeypatch.setitem(sys.modules, "omni.isaac.lab.actuators", fake_act1)

    mod_cvx = _load_generated_module(py_path, "gen_omni_cvx")
    assert mod_cvx.URDF_FILENAME == "quad_manip_isaac.urdf"
    assert mod_cvx.ARTICULATION_SPEC["collider_type"] == "convex_hull"
    assert mod_cvx.ARTICULATION_SPEC["fix_base"] is True
    assert isinstance(mod_cvx.QUAD_MANIP_CFG, LegacyArticulationCfg)
    assert mod_cvx.QUAD_MANIP_CFG.spawn.collider_type == "convex_hull"
    assert mod_cvx.QUAD_MANIP_CFG.spawn.asset_path == str(isaac_urdf_file.resolve())

    # Switching visual_mesh = "dae" falls back to <robot>.urdf even when <robot>_isaac.urdf exists
    model.plan.isaac = {"enabled": True, "visual_mesh": "dae"}  # type: ignore[attr-defined]
    spec_dae = isaac.articulation_spec(model, out_dir)
    assert spec_dae["urdf_filename"] == "quad_manip.urdf"


def test_merged_fixed_mount_bfs_vs_unmerged_planar_base_and_zero_dof_static(tmp_path, monkeypatch):
    """Test intermediate fixed mount BFS under merge_fixed_joints=True vs False, planar base handling, and 0-DOF robot."""
    links = [
        _link("base_link"),
        _link("turret_mount", frame_only=True),
        _link("turret_yaw"),
        _link("wheel_hub"),
        _link("caster_fork"),
    ]
    lim = Limit(-1.5, 1.5, 12.0, 10.0, False)
    joints = [
        _joint("mount_fixed", "fixed", "base_link", "turret_mount", xyz_mm=(0.0, 0.0, 100.0)),
        _joint("yaw_j", "revolute", "turret_mount", "turret_yaw", limit=lim),
        _joint("wheel_j", "continuous", "base_link", "wheel_hub"),
        _joint("caster_j", "revolute", "wheel_hub", "caster_fork", limit=lim),
    ]
    claims = ClaimReport(per_link={k.name: 1 for k in links}, overridden=[], spatial=[], excluded=[], unclaimed=[], zero_hit=[])
    plan = BuildPlan(
        robot="planar_turret",
        front=(1.0, 0.0, 0.0),
        up=(0.0, 0.0, 1.0),
        mesh_max_dev_mm=0.5,
        mesh_uri="relative",
        base_link="base_link",
        footprint=False,
        ground=GroundSpec("none", (), None),
        links=links,
        joints=joints,
        meshes={},
        claims=claims,
        calib_diffs=[],
        diagnostics=Diagnostics(),
        inertials={k.name: Inertial(0.5, (0.0, 0.0, 0.0), (100.0, 100.0, 100.0, 0.0, 0.0, 0.0)) for k in links if not k.frame_only},
        mujoco={"enabled": True, "base": "planar", "actuators": "auto", "response_hz": 5.0, "overrides": {}, "exclude_contacts": [], "connects": [], "wheels": []},
    )
    m = RobotModel(plan=plan, ground_height_mm=None, links=links, joints=joints, root="base_link")

    # Under merge_fixed_joints=True (default), turret_mount merges into base_link so yaw_j is depth-1 alongside wheel_j!
    assert [j.name for j in isaac.isaac_joints(m, merge_fixed_joints=True)] == ["yaw_j", "wheel_j", "caster_j"]
    # Under merge_fixed_joints=False, turret_mount stays a separate link at link-depth 1 so wheel_j precedes yaw_j!
    assert [j.name for j in isaac.isaac_joints(m, merge_fixed_joints=False)] == ["wheel_j", "yaw_j", "caster_j"]

    # Virtual MuJoCo planar_x/planar_y/planar_yaw actuators never leak into Isaac actuator groups, and fix_base is False
    groups = isaac.isaac_actuator_groups(m)
    grouped_joints = [jn for g in groups.values() for jn in g["joint_names_expr"]]
    assert sorted(grouped_joints) == ["caster_j", "wheel_j", "yaw_j"]
    assert isaac.articulation_spec(m)["fix_base"] is False

    # 0-DOF static fixture (only fixed joints) builds cleanly with empty joint_pos and actuators
    static_links = [_link("pedestal"), _link("top_cam", frame_only=True, is_sensor=True, sensor_type="rgb_cam")]
    static_joints = [_joint("cam_fix", "fixed", "pedestal", "top_cam", xyz_mm=(0.0, 0.0, 300.0))]
    static_plan = replace(
        plan,
        robot="2d_fixture",  # also tests leading-digit identifier sanitization -> ROBOT_2D_FIXTURE_CFG!
        base_link="pedestal",
        links=static_links,
        joints=static_joints,
        inertials={"pedestal": Inertial(3.0, (0.0, 0.0, 0.0), (500.0, 500.0, 500.0, 0.0, 0.0, 0.0))},
        mujoco={"enabled": True, "base": "fixed", "actuators": "auto", "response_hz": 5.0, "overrides": {}, "exclude_contacts": [], "connects": [], "wheels": []},
    )
    static_m = RobotModel(plan=static_plan, ground_height_mm=None, links=static_links, joints=static_joints, root="pedestal")
    py_static, _ = isaac.write_isaac(static_m, tmp_path / "static_out")

    fake_sim = types.ModuleType("isaaclab.sim")
    fake_assets = types.ModuleType("isaaclab.assets")
    fake_act = types.ModuleType("isaaclab.actuators")
    fake_sim.UrdfFileCfg = lambda **kw: types.SimpleNamespace(**kw)  # type: ignore[attr-defined]
    fake_assets.ArticulationCfg = lambda **kw: types.SimpleNamespace(**kw)  # type: ignore[attr-defined]
    fake_act.ImplicitActuatorCfg = lambda **kw: types.SimpleNamespace(**kw)  # type: ignore[attr-defined]
    monkeypatch.setitem(sys.modules, "isaaclab.sim", fake_sim)
    monkeypatch.setitem(sys.modules, "isaaclab.assets", fake_assets)
    monkeypatch.setitem(sys.modules, "isaaclab.actuators", fake_act)

    st_mod = _load_generated_module(py_static, "gen_static_2d_fixture")
    assert st_mod.ROBOT_2D_FIXTURE_CFG.actuators == {}
    assert st_mod.ROBOT_2D_FIXTURE_CFG.init_state["joint_pos"] == {}
    assert st_mod.ROBOT_2D_FIXTURE_CFG.spawn.fix_base is True
    assert st_mod.SENSOR_AND_SITE_FRAMES["top_cam"]["parent_body"] == "pedestal"
    assert st_mod.SENSOR_AND_SITE_FRAMES["top_cam"]["pos_m"] == [0.0, 0.0, 0.3]


def test_isaac_module_and_generated_output_hygiene_and_import_guards(tmp_path):
    # 1. Line budget <= 750 lines
    src = ISAAC_PY.read_text(encoding="utf-8")
    n_lines = len(src.splitlines())
    assert n_lines <= 750, f"isaac.py has {n_lines} lines (> 750)"

    # 2. Only stdlib + furdf + allowed forward core modules {vec, diag, model, tree, urdf, mjcf}
    rank = {name: i for i, name in enumerate(CORE_ORDER)}
    mjcf_rank = rank["mjcf"]
    for mod in sorted(all_imports(ISAAC_PY)):
        if top(mod) in STDLIB or mod == "furdf" or mod == "furdf.core":
            continue
        assert mod.startswith("furdf.core."), f"disallowed external import: {mod}"
        target = mod.split(".")[2]
        assert target in ALLOWED_CORE_IMPORTS, f"disallowed furdf.core import: {target}"
        assert rank[target] <= mjcf_rank

    # 3. Encoding, mac paths, self-contained strings, forbidden words, formatting
    assert calls_without_encoding(ISAAC_PY) == []
    assert mac_paths(ISAAC_PY) == []
    assert strings_pointing_outside(ISAAC_PY) == []
    assert private_words(src) == [] and sensor_words(src) == []
    assert not re.search(r"(?<![a-z0-9_])ros2?(?![a-z0-9_])", src.lower())
    assert _check_formatting(ISAAC_PY) == []

    # 4. Generated <robot>_isaac_lab.py hygiene & AST checks
    model = _build_multibranch_robot()
    py_path, json_path = isaac.write_isaac(model, tmp_path / "gen")
    gen_src = py_path.read_text(encoding="utf-8")
    ast.parse(gen_src, filename=str(py_path))
    assert _check_formatting(py_path) == []
    assert _check_formatting(json_path) == []
    assert strings_pointing_outside(py_path) == []
    assert private_words(gen_src) == [] and sensor_words(gen_src) == []
    assert not re.search(r"(?<![a-z0-9_])ros2?(?![a-z0-9_])", gen_src.lower())

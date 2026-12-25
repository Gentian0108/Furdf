"""0.7.0 核心仿真特性测试：逐 link 碰撞与阈值、exclude_contacts、关节阻尼/摩擦、[[mujoco.connect]] 闭环、相机 fovy 与 IMU <sensor>。"""
from __future__ import annotations

import dataclasses
import json
import math
import re
from types import SimpleNamespace
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

import furdf
from fakes.scenes import extra, library as L
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import cli, config, decomp, mjcf, mjcheck, model, pipeline, report, resolve, schema, urdf
from furdf.core.diag import Diagnostics
from furdf.core.meshfmt import DaeWriter, dae_triangles, write_stl
from furdf.core.model import FOOTPRINT_LINK, Inertial, LinkModel, MeshRef
from furdf.core.vec import Frame, mat4_identity
from helpers.build import MINI, cube_dae, model_of, near, plan_of
from helpers.urdf_rules import lint_urdf_text
from helpers.voxel import CUBE_CELLS, U_CELLS, scene as voxel_scene, write_mesh_dae

TOOL = Path(furdf.__file__).resolve().parents[1]
REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("底板:1",), True)


def _mk(p: Path) -> Path:
    p.mkdir(parents=True, exist_ok=True)
    return p


def _load_cfg(tmp_path: Path, text: str) -> tuple[config.Config | None, Diagnostics]:
    p = tmp_path / "robot.toml"
    p.write_text(text, encoding="utf-8")
    d = Diagnostics()
    return config.load_config(p, d), d


def _four_bar_scene() -> SceneBuilder:
    """平面四杆机构（平行四边形）：
    base_link: (0,0,0)；左摇杆 crank_a 原点 (0,0,20)，长 100 竖直向上到 (0,0,120)；
    连杆 coupler 原点 (0,0,120)，水平向右 80 到销轴 pin (80,0,120)；
    右摇杆 crank_b 原点 (80,0,20)，长 100 竖直向上，顶端也在 (80,0,120)。
    [[mujoco.connect]] 在 (80,0,120) 把 coupler 和 crank_b 铰接成闭环。
    外加一个上游转台 stage_link 测「闭环外的 zero_offset 不影响闭环 qpos0」。
    """
    b = SceneBuilder("four_bar")
    b.place(b.component("BasePlate", [box((160, 80, 20), center=(40, 0, 10))]), index=1)
    b.place(b.component("Stage", [cyl(25, 10, axis="z")]), xyz=(0, 0, 15), index=1)
    b.place(b.component("CrankA", [box((12, 12, 100), center=(0, 0, 50))]), xyz=(0, 0, 20), index=1)
    b.place(b.component("Coupler", [box((80, 12, 12), center=(40, 0, 0))]), xyz=(0, 0, 120), index=1)
    b.place(b.component("CrankB", [box((12, 12, 100), center=(0, 0, 50))]), xyz=(80, 0, 20), index=1)
    b.place(b.component("Pin", [cyl(4, 16, axis="y")]), xyz=(80, 0, 120), index=1)
    b.place(b.component("ImuBox", [box((20, 20, 8))]), xyz=(40, 0, 25), index=1)
    return b


FOUR_BAR_TOML = """[robot]
name = "four_bar"
front = "+X"
up = "+Z"
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["BasePlate"]
[[link]]
name = "stage_link"
parts = ["Stage"]
collision = false
[[link]]
name = "crank_a"
parts = ["CrankA"]
coacd_threshold = 0.2
[[link]]
name = "coupler"
parts = ["Coupler", "Pin"]
[[link]]
name = "crank_b"
parts = ["CrankB"]
[[joint]]
name = "stage_joint"
type = "revolute"
parent = "base_link"
child = "stage_link"
axis = "+Z"
origin = { feature = "point", xyz_mm = [0, 0, 15] }
limit = { lower_deg = -90, upper_deg = 90, effort = 20, velocity_deg_s = 180 }
damping = 0.4
friction = 0.05
[[joint]]
name = "crank_a_joint"
type = "revolute"
parent = "stage_link"
child = "crank_a"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 0, 20] }
limit = { lower_deg = -60, upper_deg = 60, effort = 15, velocity_deg_s = 180 }
damping = 0.2
[[joint]]
name = "coupler_joint"
type = "revolute"
parent = "crank_a"
child = "coupler"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 0, 120] }
limit = { lower_deg = -90, upper_deg = 90, effort = 15, velocity_deg_s = 180 }
friction = 0.02
[[joint]]
name = "crank_b_joint"
type = "revolute"
parent = "stage_link"
child = "crank_b"
axis = "+Y"
origin = { feature = "point", xyz_mm = [80, 0, 20] }
limit = { lower_deg = -60, upper_deg = 60, effort = 15, velocity_deg_s = 180 }
[[sensor]]
name = "depth_opt_link"
parent = "coupler"
origin = { feature = "point", xyz_mm = [40, 0, 130] }
axes = { z = "front", x = "right" }
fovy_deg = 58.5
[[sensor]]
name = "body_imu_link"
parent = "stage_link"
part = "ImuBox"
origin = { feature = "bbox_center" }
axes = { x = "front", z = "up" }
imu = true
[mujoco]
exclude_contacts = [["crank_a", "crank_b"]]
[[mujoco.connect]]
body1 = "coupler"
body2 = "crank_b"
anchor = { feature = "cylinder", part = "Pin" }
"""


# ---------------------------------------------------------------- 1. config & joint_types

def test_link_collision_and_coacd_threshold_config(tmp_path):
    text = (MINI + '[base]\nlink = "b"\n'
            '[[link]]\nname = "b"\nparts = ["*"]\ncollision = false\ncoacd_threshold = 0.01\n'
            '[[link]]\nname = "c"\ncoacd_threshold = 1.0\n'
            '[[link]]\nname = "d"\n')
    c, d = _load_cfg(tmp_path, text)
    assert c is not None and not d.has_errors, d.format_text()
    assert [(k.name, k.collision, k.coacd_threshold) for k in c.links] == [
        ("b", False, 0.01), ("c", True, 1.0), ("d", True, None)]

    c, d = _load_cfg(tmp_path, MINI + '[base]\nlink = "b"\n[[link]]\nname = "b"\ncollision = "no"\n')
    assert c is None and [(i.code, i.where) for i in d.items] == [("E108", "link[b].collision")]
    for bad_col in ("0", "1"):
        c, d = _load_cfg(tmp_path, MINI + f'[base]\nlink = "b"\n[[link]]\nname = "b"\ncollision = {bad_col}\n')
        assert c is None and [(i.code, i.where) for i in d.items] == [("E111", "link[b].collision")]

    for bad_ct in ("0.009", "0", "-0.1", "1.01", '"fine"', "true", "nan", "inf"):
        c, d = _load_cfg(tmp_path, MINI + f'[base]\nlink = "b"\n[[link]]\nname = "b"\ncoacd_threshold = {bad_ct}\n')
        assert c is None and [(i.code, i.where) for i in d.items] == [("E111", "link[b].coacd_threshold")], bad_ct


def test_mujoco_exclude_contacts_and_connect_config_validation(tmp_path):
    base = MINI + '[base]\nlink = "a"\n[[link]]\nname = "a"\n[[link]]\nname = "b"\n'
    c, d = _load_cfg(tmp_path, base + '[mujoco]\nexclude_contacts = [["a", "b"]]\n'
                     '[[mujoco.connect]]\nbody1 = "a"\nbody2 = "b"\nanchor = { feature = "point", xyz_mm = [0, 0, 0] }\n')
    assert c is not None and not d.has_errors
    assert c.mujoco.exclude_contacts == [["a", "b"]]
    assert len(c.mujoco.connects) == 1 and c.mujoco.connects[0]["body1"] == "a" and c.mujoco.connects[0]["body2"] == "b"

    bad_exc = [
        ('exclude_contacts = "a"', "mujoco.exclude_contacts"),
        ('exclude_contacts = ["a", "b"]', "mujoco.exclude_contacts[0]"),
        ('exclude_contacts = [["a"]]', "mujoco.exclude_contacts[0]"),
        ('exclude_contacts = [["a", "b", "c"]]', "mujoco.exclude_contacts[0]"),
        ('exclude_contacts = [[1, "b"]]', "mujoco.exclude_contacts[0]"),
        ('exclude_contacts = [["", "b"]]', "mujoco.exclude_contacts[0]"),
        ('exclude_contacts = [["a", "a"]]', "mujoco.exclude_contacts[0]"),
    ]
    for snippet, where in bad_exc:
        c, d = _load_cfg(tmp_path, base + f"[mujoco]\n{snippet}\n")
        assert c is None and ("E111", where) in [(i.code, i.where) for i in d.items], (snippet, d.format_text())

    bad_conn = [
        ('[mujoco]\nconnect = "bad"\n', "E111", "mujoco.connect"),
        ('[[mujoco.connect]]\nbody1 = "a"\nbody2 = "a"\nanchor = { feature = "point", xyz_mm = [0,0,0] }\n', "E111", "mujoco.connect[0]"),
        ('[[mujoco.connect]]\nbody1 = ""\nbody2 = "b"\nanchor = { feature = "point", xyz_mm = [0,0,0] }\n', "E111", "mujoco.connect[0].body1"),
        ('[[mujoco.connect]]\nbody1 = "a"\nanchor = { feature = "point", xyz_mm = [0,0,0] }\n', "E110", "mujoco.connect[0].body2"),
        ('[[mujoco.connect]]\nbody1 = "a"\nbody2 = "b"\n', "E110", "mujoco.connect[0].anchor"),
        ('[[mujoco.connect]]\nbody1 = "a"\nbody2 = "b"\nanchor = "up"\n', "E111", "mujoco.connect[0].anchor"),
        ('[[mujoco.connect]]\nbody1 = "a"\nbody2 = "b"\nanchor = {}\nextra_key = 1\n', "E103", "mujoco.connect[0].extra_key"),
    ]
    for snippet, code, where in bad_conn:
        c, d = _load_cfg(tmp_path, base + snippet)
        assert c is None and (code, where) in [(i.code, i.where) for i in d.items], (snippet, d.format_text())

    # actuator 格式错时，同一次解析仍会继续检查 connect
    c, d = _load_cfg(tmp_path, base + '[mujoco]\nactuator = "bad"\n[[mujoco.connect]]\nbody1 = "a"\nbody2 = "a"\nanchor = {}\n')
    wheres = [(i.code, i.where) for i in d.items]
    assert ("E111", "mujoco.actuator") in wheres and ("E111", "mujoco.connect[0]") in wheres


def test_joint_damping_and_friction_config_and_joint_types(tmp_path):
    for jtype, extra_line in (
        ("revolute", "limit = { lower_deg = -45, upper_deg = 45, effort = 10, velocity_deg_s = 90 }"),
        ("continuous", ""),
        ("prismatic", "limit = { lower_mm = 0, upper_mm = 50, effort = 10, velocity_mm_s = 100 }"),
    ):
        text = (MINI + '[base]\nlink = "a"\n[[link]]\nname = "a"\n[[link]]\nname = "b"\n'
                f'[[joint]]\nname = "j"\ntype = "{jtype}"\nparent = "a"\nchild = "b"\naxis = "+Z"\n'
                f'{extra_line}\ndamping = 0.0\nfriction = 1.25\n')
        c, d = _load_cfg(tmp_path, text)
        assert c is not None and not d.has_errors, d.format_text()
        assert (c.joints[0].damping, c.joints[0].friction) == (0.0, 1.25)

    # fixed 关节写 damping 或 friction（哪怕 0）都报 E111
    for field_line, attr in (("damping = 0", "damping"), ("friction = 0.2", "friction")):
        text = (MINI + '[base]\nlink = "a"\n[[link]]\nname = "a"\n[[link]]\nname = "b"\n'
                f'[[joint]]\nname = "j"\ntype = "fixed"\nparent = "a"\nchild = "b"\n{field_line}\n')
        c, d = _load_cfg(tmp_path, text)
        assert c is None and [(i.code, i.where) for i in d.items] == [("E111", f"joint[j].{attr}")]

    # 负数、非数、NaN/Inf 只报一次 E111
    for attr in ("damping", "friction"):
        for val in ("-0.001", '"0.1"', "true", "nan", "inf", "-inf"):
            text = (MINI + '[base]\nlink = "a"\n[[link]]\nname = "a"\n[[link]]\nname = "b"\n'
                    f'[[joint]]\nname = "j"\ntype = "continuous"\nparent = "a"\nchild = "b"\naxis = "+Z"\n{attr} = {val}\n')
            c, d = _load_cfg(tmp_path, text)
            assert c is None and [(i.code, i.where) for i in d.items] == [("E111", f"joint[j].{attr}")], (attr, val)

    # 单独调用 JointType.read_dynamics（不经 check_keys）同样拦住类型错误
    d = Diagnostics()
    assert schema.get_kind("joint_type", "revolute")().read_dynamics({"damping": "bad", "friction": True}, "joint[j]", d) == (None, None)
    assert [(i.code, i.where) for i in d.items] == [("E111", "joint[j].damping"), ("E111", "joint[j].friction")]


def test_sensor_fovy_and_imu_config_validation(tmp_path):
    base = (MINI + '[base]\nlink = "a"\n[[link]]\nname = "a"\n'
            '[[sensor]]\nname = "s_link"\nparent = "a"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\naxes = { x = "front", z = "up" }\n')
    c, d = _load_cfg(tmp_path, base + "fovy_deg = 62.5\nimu = false\n")
    assert c is not None and not d.has_errors
    assert c.sensors[0].fovy_deg == 62.5 and c.sensors[0].imu is False

    c, d = _load_cfg(tmp_path, base)
    assert c is not None and c.sensors[0].fovy_deg is None and c.sensors[0].imu is None

    for bad_fov in ("0", "180", "-10", "181", "nan", "inf", '"60"', "true"):
        c, d = _load_cfg(tmp_path, base + f"fovy_deg = {bad_fov}\n")
        assert c is None and [(i.code, i.where) for i in d.items] == [("E111", "sensor[s_link].fovy_deg")], bad_fov

    for bad_imu in ('"yes"', "1", "0"):
        c, d = _load_cfg(tmp_path, base + f"imu = {bad_imu}\n")
        assert c is None and [(i.code, i.where) for i in d.items] == [("E111", "sensor[s_link].imu")], bad_imu


# ---------------------------------------------------------------- 2. model.VERSION = 2 兼容与往返

def test_model_version_2_roundtrip_and_legacy_cache_compatibility(tmp_path):
    assert model.VERSION == 2
    b = _four_bar_scene()
    m, d = model_of(tmp_path, b.build(), FOUR_BAR_TOML)
    assert m is not None and not [x for x in d.items if x.level.value == "error"], d.format_text()

    plan_path = tmp_path / "plan.json"
    model_path = tmp_path / "model.json"
    model.save_plan(m.plan, plan_path)
    model.save_model(m, model_path)
    assert model.load_plan(plan_path) == m.plan
    assert model.load_model(model_path) == m

    # 模拟旧版 v2 缓存：删掉全部新增字段后仍可无损按默认值加载
    raw_model = json.loads(model_path.read_text(encoding="utf-8"))
    assert raw_model["version"] == 2 and "version" not in raw_model["plan"]
    for lk in [*raw_model["links"], *raw_model["plan"]["links"]]:
        for key in ("collision", "coacd_threshold", "fovy_deg", "is_imu"):
            lk.pop(key, None)
    for jt in [*raw_model["joints"], *raw_model["plan"]["joints"]]:
        for key in ("damping", "friction"):
            jt.pop(key, None)
    for key in ("exclude_contacts", "connects"):
        raw_model["plan"]["mujoco"].pop(key, None)
    legacy_path = tmp_path / "legacy_model.json"
    legacy_path.write_text(json.dumps(raw_model), encoding="utf-8")
    loaded = model.load_model(legacy_path)
    assert all(k.collision is True and k.coacd_threshold is None and k.fovy_deg is None and k.is_imu is False for k in loaded.links)
    assert all(j.damping is None and j.friction is None for j in loaded.joints)
    assert loaded.plan.mujoco["exclude_contacts"] == [] and loaded.plan.mujoco["connects"] == []


# ---------------------------------------------------------------- 3. resolve：exclude_contacts、[[mujoco.connect]] 与传感器元数据

def test_exclude_contacts_and_connect_link_validation_in_resolve(tmp_path):
    s, text, _ = L.arm3()
    # 未知 link -> E404（带候选）
    r, d = plan_of(_mk(tmp_path / "e1"), s, text + '\n[mujoco]\nexclude_contacts = [["base_link", "link_typo"]]\n')
    assert r is None
    err = next(i for i in d.items if i.code == "E404")
    assert err.where == "mujoco.exclude_contacts[0]" and "link1" in err.candidates

    # base_footprint -> E111（无论 footprint 开不开）
    r, d = plan_of(_mk(tmp_path / "e2"), s, text + f'\n[mujoco]\nexclude_contacts = [["base_link", "{FOOTPRINT_LINK}"]]\n')
    assert r is None and ("E111", "mujoco.exclude_contacts[0]") in [(i.code, i.where) for i in d.items]

    sw, wtext, _ = L.wheeled()
    r, d = plan_of(_mk(tmp_path / "e3"), sw, wtext + f'\n[mujoco]\nexclude_contacts = [["{FOOTPRINT_LINK}", "wheel_1"]]\n')
    assert r is None and ("E111", "mujoco.exclude_contacts[0]") in [(i.code, i.where) for i in d.items]

    # [[mujoco.connect]] 引用未知 link 或 base_footprint
    r, d = plan_of(_mk(tmp_path / "c1"), s, text + '\n[[mujoco.connect]]\nbody1 = "missing_a"\nbody2 = "link2"\n'
                   'anchor = { feature = "point", xyz_mm = [0, 0, 0] }\n')
    assert r is None and ("E404", "mujoco.connect[0].body1") in [(i.code, i.where) for i in d.items]

    r, d = plan_of(_mk(tmp_path / "c2"), sw, wtext + f'\n[[mujoco.connect]]\nbody1 = "{FOOTPRINT_LINK}"\nbody2 = "wheel_1"\n'
                   'anchor = { feature = "point", xyz_mm = [0, 0, 0] }\n')
    assert r is None and ("E111", "mujoco.connect[0].body1") in [(i.code, i.where) for i in d.items]


def test_connect_local_anchor_and_qpos0_check(tmp_path):
    b = _four_bar_scene().build()
    # 1) 正常平行四杆：coupler 原点在 (0,0,120)，销轴在 (80,0,120) -> body1(coupler) 局部锚点为 (80, 0, 0) mm
    r, d = plan_of(_mk(tmp_path / "ok"), b, FOUR_BAR_TOML)
    assert r is not None and not d.has_errors, d.format_text()
    conn, = r.plan.mujoco["connects"]
    assert (conn["body1"], conn["body2"]) == ("coupler", "crank_b")
    assert near(tuple(conn["anchor_mm"]), (80.0, 0.0, 0.0), 1e-6)

    # 2) 闭环「外部」（公共祖先 stage_link 之上）的关节有 zero_offset_deg = 45：
    #    coupler 的 CAD 坐标系绕 +Z 转了 45°，局部锚点跟着变成 (80/√2, -80/√2, 0)，且整个闭环在 qpos0 一起刚体回转，两端锚点仍完全重合！
    outside = FOUR_BAR_TOML.replace('name = "stage_joint"\n', 'name = "stage_joint"\nzero_offset_deg = 45\n', 1)
    r_out, d_out = plan_of(_mk(tmp_path / "outside_zero"), b, outside)
    assert r_out is not None and not d_out.has_errors, d_out.format_text()
    s45 = 80.0 / math.sqrt(2.0)
    assert near(tuple(r_out.plan.mujoco["connects"][0]["anchor_mm"]), (s45, -s45, 0.0), 1e-6)

    # 3) 闭环「内部」（path_between(coupler, crank_b) 上的 crank_a_joint）有 zero_offset_deg = 10：qpos0 下两端锚点发散 > 0.01 mm -> 报错并点名关节！
    inside = FOUR_BAR_TOML.replace('name = "crank_a_joint"\n', 'name = "crank_a_joint"\nzero_offset_deg = 10\n', 1)
    r_in, d_in = plan_of(_mk(tmp_path / "inside_zero"), b, inside)
    assert r_in is None
    err = next(i for i in d_in.items if i.where == "mujoco.connect[0]")
    assert err.code == "E111" and "crank_a_joint" in err.message and "qpos0" in err.message and "zero_offset" in err.message

    # 4) calib.toml 改动了闭环内部 link 的位姿 -> 同样被 qpos0 校验拦截！
    calib_inside = ('[[frame]]\nframe = "crank_b"\nrelative_to = "stage_link"\n'
                    'xyz_mm = [81.5, 0, 5]\nrpy_deg = [0, 0, 0]\njoint_positions = { crank_b_joint = 0 }\n')
    r_cal, d_cal = plan_of(_mk(tmp_path / "inside_calib"), b, FOUR_BAR_TOML, calib_text=calib_inside)
    assert r_cal is None
    err_cal = next(i for i in d_cal.items if i.where == "mujoco.connect[0]")
    assert err_cal.code == "E111" and "crank_b_joint" in err_cal.message and "calib" in err_cal.message

    # 5) 推迟到 finish_model 的标定（含 relative_to = "base_footprint"）改动闭环内部位姿 -> finish_model 照样拦截！
    fp_toml = FOUR_BAR_TOML.replace('link = "base_link"\n', 'link = "base_link"\nfootprint = true\nground = "lowest_point"\n', 1)
    deferred_cal = (calib_inside + f'[[frame]]\nframe = "depth_opt_link"\nrelative_to = "{FOOTPRINT_LINK}"\n'
                    'xyz_mm = [40, 0, 130]\nrpy_deg = [0, 0, 0]\n'
                    'joint_positions = { stage_joint = 0, crank_a_joint = 0, coupler_joint = 0 }\n')
    m_def, d_def = model_of(_mk(tmp_path / "deferred_calib"), b, fp_toml, ground_lowest_mm=0.0, calib_text=deferred_cal)
    assert m_def is None and any(i.code == "E111" and i.where == "mujoco.connect[0]" for i in d_def.items)


def test_sensor_fovy_and_imu_propagation_and_override(tmp_path):
    """同时验证：当前 sensor_lib（无 fovy_deg/imu 属性时 getattr 兜底）与带 fovy_deg/imu 属性的库条目 + [[sensor]] 覆盖。"""
    b = SceneBuilder("sens")
    b.place(b.component("Base", [box((100, 100, 10))]), index=1)
    b.place(b.component("CamBar", [box((90, 25, 25))]), xyz=(20, 0, 30), index=1)
    st = b.build()

    # 构造带 fovy_deg / imu 的替身 SensorEntry 与 ExtraFrame（与 @sensors 接口一致，不依赖 sensor_lib.py 是否已合并）
    ef_rgb = SimpleNamespace(name="color", xyz=(15.0, 0.0, 0.0), rpy=(0.0, 0.0, 0.0), fovy_deg=42.5, imu=False)
    ef_imu = SimpleNamespace(name="imu", xyz=(-5.0, 2.0, -3.0), rpy=(0.0, 0.0, 0.0), fovy_deg=None, imu=True)
    entry = SimpleNamespace(
        name="depth_unit", status="verified", part_hints=(), shell_size_mm=(90.0, 25.0, 25.0), shell_tol_mm=3.0,
        origin={"feature": "bbox_center"}, axes={"z": "front", "x": "right"}, offset=None,
        extra_frames=(ef_rgb, ef_imu), manual="test", path=tmp_path / "depth_unit.toml",
        z_along_origin_face=False, shell_about=None, mass_g=72.0, mass_source="spec p.1",
        fovy_deg=58.0, imu=False,
    )
    imu_entry = SimpleNamespace(
        name="standalone_imu", status="verified", part_hints=(), shell_size_mm=(90.0, 25.0, 25.0), shell_tol_mm=3.0,
        origin={"feature": "bbox_center"}, axes={"x": "front", "z": "up"}, offset=None,
        extra_frames=(), manual="test", path=tmp_path / "standalone_imu.toml",
        z_along_origin_face=False, shell_about=None, mass_g=None, mass_source=None,
        fovy_deg=None, imu=True,
    )
    lib = {"depth_unit": entry, "standalone_imu": imu_entry}

    toml = (MINI + '[base]\nlink = "base_link"\n[[link]]\nname = "base_link"\nparts = ["Base"]\n'
            '[[sensor]]\nname = "head_link"\nparent = "base_link"\npart = "CamBar"\ntype = "depth_unit"\n'
            '[[sensor]]\nname = "custom_cam_link"\nparent = "base_link"\n'
            'origin = { feature = "point", xyz_mm = [0, 0, 50] }\naxes = { z = "front", x = "right" }\nfovy_deg = 70.0\n')
    cfg_obj, d = _load_cfg(tmp_path, toml)
    assert cfg_obj is not None and not d.has_errors
    res = resolve.resolve_plan(cfg_obj, st, lib, [], d)
    assert res is not None and not d.has_errors, d.format_text()
    by_name = {k.name: k for k in res.plan.links}
    assert by_name["head_link"].fovy_deg == 58.0 and by_name["head_link"].is_imu is False
    assert by_name["head_color_link"].fovy_deg == 42.5 and by_name["head_color_link"].is_imu is False
    assert by_name["head_imu_link"].fovy_deg is None and by_name["head_imu_link"].is_imu is True
    assert by_name["custom_cam_link"].fovy_deg == 70.0 and by_name["custom_cam_link"].is_imu is False

    # [[sensor]] 手写 fovy_deg 覆盖库条目；手写 imu = false 也能关掉库条目的 imu = true
    toml_ov = (MINI + '[base]\nlink = "base_link"\n[[link]]\nname = "base_link"\nparts = ["Base"]\n'
               '[[sensor]]\nname = "unit_a_link"\nparent = "base_link"\npart = "CamBar"\ntype = "standalone_imu"\n'
               'fovy_deg = 64.0\nimu = false\n')
    cfg_ov, d_ov = _load_cfg(tmp_path / "ov", toml_ov) if (tmp_path / "ov").mkdir() or True else (None, Diagnostics())
    res_ov = resolve.resolve_plan(cfg_ov, st, lib, [], d_ov)
    assert res_ov is not None
    la = {k.name: k for k in res_ov.plan.links}["unit_a_link"]
    assert la.fovy_deg == 64.0 and la.is_imu is False


# ---------------------------------------------------------------- 4. URDF、decomp、MJCF 与 report 输出

def test_urdf_per_link_collision_and_joint_dynamics(tmp_path):
    m, d = model_of(tmp_path, _four_bar_scene().build(), FOUR_BAR_TOML)
    assert m is not None
    for name in ("base_link", "stage_link", "crank_a", "coupler", "crank_b"):
        m.plan.meshes[name] = [REF]
    m.plan.gazebo = {"mu1": 0.9, "self_collide": True}
    text = urdf.urdf_text(m, tmp_path / "out")
    assert lint_urdf_text(text) == []
    root = ET.fromstring(text.encode("utf-8"))

    # stage_link 写了 collision = false：有 <visual>，没有 <collision>，也没有 <gazebo reference="stage_link">
    links = {e.get("name"): e for e in root.findall("link")}
    assert links["stage_link"].find("visual") is not None and links["stage_link"].find("collision") is None
    assert links["crank_a"].find("visual") is not None and links["crank_a"].find("collision") is not None
    gz_refs = {e.get("reference") for e in root.findall("gazebo")}
    assert "stage_link" not in gz_refs and {"base_link", "crank_a", "coupler", "crank_b"} <= gz_refs

    # <joint> 里的 <dynamics>
    joints = {e.get("name"): e for e in root.findall("joint")}
    assert joints["stage_joint"].find("dynamics").attrib == {"damping": "0.4", "friction": "0.05"}
    assert joints["crank_a_joint"].find("dynamics").attrib == {"damping": "0.2"}
    assert joints["coupler_joint"].find("dynamics").attrib == {"friction": "0.02"}
    assert joints["crank_b_joint"].find("dynamics") is None

    # read_urdf 读回阻尼与静摩擦
    doc = urdf.read_urdf_text(text)
    jdoc = {j.name: j for j in doc.joints}
    assert (jdoc["stage_joint"].damping, jdoc["stage_joint"].friction) == (0.4, 0.05)
    assert (jdoc["crank_a_joint"].damping, jdoc["crank_a_joint"].friction) == (0.2, None)
    assert (jdoc["coupler_joint"].damping, jdoc["coupler_joint"].friction) == (None, 0.02)
    assert (jdoc["crank_b_joint"].damping, jdoc["crank_b_joint"].friction) == (None, None)


def test_decomp_skips_collision_false_and_keys_dedup_by_effective_threshold(tmp_path):
    # 四个 link 用一模一样的方块网格：
    # - base_link: collision = false（必须跳过，即使它的 DAE 损坏也不碰）
    # - wheel_link: 默认阈值 0.05
    # - shoulder_link: coacd_threshold = 0.25（与 wheel_link 网格相同但阈值不同：绝不能共用块！）
    # - slide_link: coacd_threshold = 0.25（与 shoulder_link 网格相同且阈值相同：冷启动去重只跑一次探针！）
    m = voxel_scene(tmp_path, {
        "base_link": CUBE_CELLS, "wheel_link": CUBE_CELLS,
        "shoulder_link": CUBE_CELLS, "slide_link": CUBE_CELLS,
    })
    for n in ("wheel_link", "shoulder_link", "slide_link"):
        write_mesh_dae(tmp_path / "out" / "meshes" / f"{n}.dae", CUBE_CELLS, size=10.0)
    (tmp_path / "out" / "meshes" / "base_link.dae").write_text("broken-dae-should-be-skipped", encoding="utf-8")

    by_name = {k.name: k for k in m.links}
    by_name["base_link"].collision = False
    by_name["shoulder_link"].coacd_threshold = 0.25
    by_name["slide_link"].coacd_threshold = 0.25

    seen_thresholds: list[tuple[str, float]] = []

    def probe_run(cmd, **kw):
        args = json.loads(Path(cmd[-2]).read_text(encoding="utf-8"))
        thr = args["threshold"]
        seen_thresholds.append((Path(args["obj"]).name, thr))
        # 阈值 0.05 分 2 块，阈值 0.25 分 1 块，直接证明不同阈值没有串缓存！
        n_pieces = 2 if thr < 0.1 else 1
        pieces = [{"verts": [[0.0, 0.0, 0.0], [0.01, 0.0, 0.0], [0.0, 0.01, float(i + 1) * 0.01]],
                   "faces": [[0, 1, 2]], "m3": 1e-6} for i in range(n_pieces)]
        Path(cmd[-1]).write_text(json.dumps({"coacd_version": "9.9", "mesh_m3": 1e-6, "seconds": 0.1, "pieces": pieces}), encoding="utf-8")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    d = Diagnostics()
    data = decomp.decompose(m, tmp_path / "out", tmp_path / "cache", tmp_path / "build", d,
                            find=lambda tried=None, tick=None: (["fake-py"], "9.9"), run=probe_run)
    assert data is not None and not d.has_errors, d.format_text()
    assert len(seen_thresholds) == 2 and sorted(t for _, t in seen_thresholds) == [0.05, 0.25]
    rows = {r["link"]: r for r in data["links"]}
    assert set(rows) == {"shoulder_link", "slide_link", "wheel_link"}
    assert rows["wheel_link"]["pieces"] == 2 and rows["wheel_link"]["threshold"] == 0.05
    assert rows["shoulder_link"]["pieces"] == 1 and rows["shoulder_link"]["threshold"] == 0.25
    assert rows["slide_link"]["pieces"] == 1 and rows["slide_link"]["cached"] is True
    assert rows["shoulder_link"]["key"] == rows["slide_link"]["key"]
    assert rows["shoulder_link"]["key"] != rows["wheel_link"]["key"]

    # 全部有网格 link 都设成 collision = false 时，根本不调用 find_coacd
    for k in m.links:
        k.collision = False
    d2 = Diagnostics()
    data2 = decomp.decompose(m, tmp_path / "out", tmp_path / "cache2", tmp_path / "build2", d2,
                             find=lambda *a, **k: (_ for _ in ()).throw(AssertionError("不该找 coacd")))
    assert data2 is not None and data2["links"] == [] and not d2.has_errors


def test_mjcf_features_and_urdf_roundtrip_comparison(tmp_path):
    m, d = model_of(tmp_path, _four_bar_scene().build(), FOUR_BAR_TOML)
    assert m is not None
    for name in ("base_link", "stage_link", "crank_a", "coupler", "crank_b", "body_imu_link"):
        m.plan.meshes[name] = [REF]
    # 额外测：无序去重（["crank_b", "coupler"] 和 connect 自动加的 ("coupler", "crank_b")，以及和自动世界焊接组排除重名的反向对）
    m.plan.mujoco["exclude_contacts"].extend([["crank_b", "coupler"], ["crank_b", "crank_a"], ["stage_link", "base_link"]])
    # 再加一个带 camera 词但标记了 is_imu = True 的附加传感器坐标系，验证不会被误判成相机
    m.links.append(LinkModel("front_camera_imu_link", Frame.identity(), None, True, "camera_with_imu", fovy_deg=None, is_imu=True))
    m.joints.append(dataclasses.replace(m.joints[0], name="front_camera_imu_joint", type="fixed", parent="coupler",
                                        child="front_camera_imu_link", axis=None, limit=None, damping=None, friction=None))

    pieces = {"base_link": 1, "stage_link": 3, "crank_a": 2, "coupler": 1, "crank_b": 1, "body_imu_link": 1}
    xml = mjcf.mjcf_text(m, Diagnostics(), pieces=pieces)
    root = ET.fromstring(xml.encode("utf-8"))

    # 1) stage_link (collision=false)：无碰撞块 asset，显示 geom 写 contype="0" conaffinity="0"，无 group="3"
    asset_meshes = {e.get("name") for e in root.findall("asset/mesh")}
    assert "stage_link" in asset_meshes and not any(n.startswith("stage_link.c") for n in asset_meshes)
    assert {"crank_a.c0", "crank_a.c1"} <= asset_meshes
    bodies = {e.get("name"): e for e in root.iter("body")}
    stage_geoms = bodies["stage_link"].findall("geom")
    assert len(stage_geoms) == 1 and stage_geoms[0].get("contype") == "0" and stage_geoms[0].get("conaffinity") == "0"
    assert len([g for g in bodies["crank_a"].findall("geom") if g.get("group") == "3"]) == 2

    # 2) <contact><exclude> 无序去重
    ex_pairs = [(e.get("body1"), e.get("body2")) for e in root.findall("contact/exclude")]
    ex_sets = [frozenset(p) for p in ex_pairs]
    assert len(ex_sets) == len(set(ex_sets))
    assert frozenset(("coupler", "crank_b")) in ex_sets
    assert frozenset(("crank_a", "crank_b")) in ex_sets

    # 3) 关节 damping / frictionloss 与 URDF 结构比对 100% 一致
    j_stage = bodies["stage_link"].find("joint")
    assert j_stage.get("damping") == "0.4" and j_stage.get("frictionloss") == "0.05"
    assert bodies["crank_a"].find("joint").get("damping") == "0.2" and bodies["crank_a"].find("joint").get("frictionloss") is None
    assert bodies["coupler"].find("joint").get("frictionloss") == "0.02" and bodies["coupler"].find("joint").get("damping") is None

    (tmp_path / "r.xml").write_text(xml, encoding="utf-8")
    (tmp_path / "r.urdf").write_text(urdf.urdf_text(m, tmp_path), encoding="utf-8")
    mj_doc, ur_doc = mjcf.read_mjcf(tmp_path / "r.xml"), urdf.read_urdf(tmp_path / "r.urdf")
    assert mjcf.structure_diffs(mj_doc, ur_doc, mjcf.min_mass_links(m)) == []
    # 篡改 MJCF 阻尼后 structure_diffs 能抓到不一致
    next(j for j in mj_doc.joints if j.name == "stage_joint").damping = 0.9
    assert any("阻尼" in s and "stage_joint" in s for s in mjcf.structure_diffs(mj_doc, ur_doc, mjcf.min_mass_links(m)))

    # 4) <equality><connect> 锚点（毫米 -> 米：80 mm -> 0.080000 0.000000 0.000000）
    conn_el, = root.findall("equality/connect")
    assert (conn_el.get("body1"), conn_el.get("body2"), conn_el.get("anchor")) == ("coupler", "crank_b", "0.080000 0.000000 0.000000")

    # 5) 相机 fovy 与 IMU <site> + <sensor>
    cam_el = bodies["depth_opt_link"].find("camera")
    assert cam_el is not None and cam_el.get("fovy") == "58.5"
    assert bodies["body_imu_link"].find("site").get("name") == "body_imu_link_site"
    assert bodies["body_imu_link"].find("camera") is None
    assert bodies["front_camera_imu_link"].find("site").get("name") == "front_camera_imu_link_site"
    assert bodies["front_camera_imu_link"].find("camera") is None

    sens_el = root.find("sensor")
    assert sens_el is not None
    accels = {(e.get("name"), e.get("site")) for e in sens_el.findall("accelerometer")}
    gyros = {(e.get("name"), e.get("site")) for e in sens_el.findall("gyro")}
    quats = {(e.get("name"), e.get("objtype"), e.get("objname")) for e in sens_el.findall("framequat")}
    assert accels == {("body_imu_accel", "body_imu_link_site"), ("front_camera_imu_accel", "front_camera_imu_link_site")}
    assert gyros == {("body_imu_gyro", "body_imu_link_site"), ("front_camera_imu_gyro", "front_camera_imu_link_site")}
    assert quats == {
        ("body_imu_quat", "site", "body_imu_link_site"),
        ("front_camera_imu_quat", "site", "front_camera_imu_link_site"),
    }


def test_end_to_end_pipeline_with_mixed_per_link_collision_and_thresholds(tmp_path, fake_coacd):
    """完整跑通 pipeline（plan -> model -> urdf -> decompose -> mjcf -> mujoco_check -> report）：
    混合了逐 link collision = false、逐 link coacd_threshold、damping/friction、connect、fovy 与 imu。"""
    b = _four_bar_scene()
    b.write_cache(tmp_path / "cache")
    cfg_path = tmp_path / "four_bar.toml"
    cfg_path.write_text(FOUR_BAR_TOML, encoding="utf-8")

    # 第一遍建出 plan，再替 Blender 给每个有网格的 link 写封闭方块 DAE，随后完整跑全流程
    assert cli.main(["build", "--config", str(cfg_path), "--until", "plan"]) == 0
    plan = model.load_plan(tmp_path / "cache" / "build" / "plan.json")
    meshed_links = [n for n, refs in plan.meshes.items() if refs]
    assert "stage_link" in meshed_links and "crank_a" in meshed_links
    for n in meshed_links:
        cube_dae(tmp_path / "meshes" / f"{n}.dae", center=(0.0, 0.0, 0.0), size=10.0, solid=True)

    fake_coacd.calls.clear()
    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx = pipeline.make_context(cfg_path, TOOL, False)
        ok = pipeline.run_pipeline(ctx, force=True)
    finally:
        pipeline.reset()
    assert ok and not ctx.diags.has_errors, ctx.diags.format_text()

    # stage_link (collision = false) 没有生成碰撞块 STL，其余开启碰撞的 link 都生成了 .c0.stl
    assert not list((tmp_path / "meshes" / "collision").glob("stage_link.c*.stl"))
    for n in meshed_links:
        if n != "stage_link":
            assert (tmp_path / "meshes" / "collision" / f"{n}.c0.stl").is_file(), n

    # crank_a (threshold=0.2) 与其余 link (threshold=0.05) 即使方块几何逐字节相同也分别调了 CoACD（共 2 次，不串缓存）
    assert len(fake_coacd.calls) == 2
    dec = json.loads((tmp_path / "cache" / "build" / "decompose.json").read_text(encoding="utf-8"))
    by_link = {r["link"]: r for r in dec["links"]}
    assert "stage_link" not in by_link
    assert by_link["crank_a"]["threshold"] == 0.2 and by_link["coupler"]["threshold"] == 0.05
    assert by_link["crank_a"]["key"] != by_link["coupler"]["key"]

    rep = json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))
    md = (tmp_path / "report.md").read_text(encoding="utf-8")
    assert rep["ok"] is True
    assert rep["collision"]["links"] == len(meshed_links) - 1
    assert rep["mujoco"]["connects"] == [{"body1": "coupler", "body2": "crank_b", "anchor_mm": [80.0, 0.0, 0.0]}]
    assert "coupler — crank_b：锚点 [80.00, 0.00, 0.00] mm" in md
    assert "动力学：阻尼 0.4，静摩擦 0.05" in md
    assert "None" not in md and not re.search(r"\d\.\d{6,}", md)

    # 再把 crank_a 也改成 collision = false 重建：旧的 crank_a.c0.stl 被清理，随后无改动再跑全部步骤跳过
    assert (tmp_path / "meshes" / "collision" / "crank_a.c0.stl").is_file()
    cfg_path.write_text(FOUR_BAR_TOML.replace('name = "crank_a"\n', 'name = "crank_a"\ncollision = false\n', 1), encoding="utf-8")
    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx2 = pipeline.make_context(cfg_path, TOOL, False)
        assert pipeline.run_pipeline(ctx2) and not ctx2.diags.has_errors
        assert not list((tmp_path / "meshes" / "collision").glob("crank_a.c*.stl"))
        log3: list[tuple[str, str]] = []
        ctx3 = pipeline.make_context(cfg_path, TOOL, False)
        ctx3.progress = lambda name, _i, _n, msg: log3.append((name, msg))
        assert pipeline.run_pipeline(ctx3)
        assert not [x for x in log3 if x[1] == "完成"]
    finally:
        pipeline.reset()


def test_pipeline_when_all_meshed_links_disable_collision_needs_no_coacd(tmp_path, monkeypatch):
    cfg_path = L.write_work("arm3", tmp_path)
    text = cfg_path.read_text(encoding="utf-8").replace("[[link]]\n", "[[link]]\ncollision = false\n")
    cfg_path.write_text(text, encoding="utf-8")
    assert cli.main(["build", "--config", str(cfg_path), "--until", "plan"]) == 0
    plan = model.load_plan(tmp_path / "cache" / "build" / "plan.json")
    for n, refs in plan.meshes.items():
        if refs:
            cube_dae(tmp_path / "meshes" / f"{n}.dae", center=(0.0, 0.0, 0.0), size=10.0, solid=True)

    monkeypatch.setattr(decomp, "find_coacd", lambda *a, **k: None)
    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx = pipeline.make_context(cfg_path, TOOL, False)
        ok = pipeline.run_pipeline(ctx, force=True)
    finally:
        pipeline.reset()
    assert ok and not ctx.diags.has_errors, ctx.diags.format_text()
    assert not (tmp_path / "cache" / "build" / "decompose.json").exists()
    xml = (tmp_path / f"{plan.robot}.xml").read_text(encoding="utf-8")
    assert 'group="3"' not in xml and 'contype="0" conaffinity="0"' in xml


# ---------------------------------------------------------------- 5. 真实 MuJoCo / CoACD 编译与闭环物理验证

_SOLID_FACES = ((4, 6, 7, 5), (0, 1, 3, 2), (2, 3, 7, 6), (0, 4, 5, 1), (1, 5, 7, 3), (0, 2, 6, 4))


def _solid_box_dae(path: Path, center=(0.0, 0.0, 0.0), size=12.0) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    h, w = size / 2.0, DaeWriter(path, (0.7, 0.7, 0.7, 1.0), 0.001)
    tris = []
    for a, b, c, d in _SOLID_FACES:
        tris += [((a, 0), (b, 0), (c, 0)), ((a, 0), (c, 0), (d, 0))]
    w.add([(center[0] + x, center[1] + y, center[2] + z) for x in (-h, h) for y in (-h, h) for z in (-h, h)], [(0, 0, 1)], tris)
    w.close()


def test_real_mujoco_compiles_and_simulates_all_070_features(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    import numpy as np
    import sys

    m, d = model_of(tmp_path, _four_bar_scene().build(), FOUR_BAR_TOML)
    assert m is not None and not d.has_errors
    out = tmp_path / "out"
    for idx, k in enumerate(m.links):
        if not k.frame_only:
            m.plan.meshes[k.name] = [REF]
            c = k.cad_frame.origin
            _solid_box_dae(out / "meshes" / f"{k.name}.dae", center=(c[0], c[1], c[2] + 5.0), size=10.0)
            verts, tris = dae_triangles(out / "meshes" / f"{k.name}.dae")
            write_stl(out / "meshes" / f"{k.name}.stl", ((verts[a], verts[b], verts[c_i]) for a, b, c_i in tris))

    (out / "four_bar.urdf").write_text(urdf.urdf_text(m, out), encoding="utf-8")
    (out / "four_bar.xml").write_text(mjcf.mjcf_text(m, Diagnostics()), encoding="utf-8")
    boxes = mjcf.link_boxes(m, out)
    (out / "scene.xml").write_text(mjcf.scene_text(m, mjcf.floor_height_m(m, boxes)[0], boxes), encoding="utf-8")

    # 1) 真实 MuJoCo 编译与字段核对
    mdl = mujoco.MjModel.from_xml_path(str(out / "scene.xml"))
    assert mdl.neq == 1 and int(mdl.eq_type[0]) == int(mujoco.mjtEq.mjEQ_CONNECT)
    assert np.allclose(mdl.eq_data[0, :3], [0.08, 0.0, 0.0], atol=1e-6)
    assert np.allclose(mdl.eq_data[0, 3:6], [0.0, 0.0, 0.10], atol=1e-6)   # crank_b 原点 (80,0,20) 到销轴 (80,0,120) = +0.10 m

    cam_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_CAMERA, "depth_opt_link_cam")
    assert cam_id >= 0 and float(mdl.cam_fovy[cam_id]) == pytest.approx(58.5)

    j_stage = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "stage_joint")
    dof_stage = int(mdl.jnt_dofadr[j_stage])
    assert float(mdl.dof_damping[dof_stage]) == pytest.approx(0.4)
    assert float(mdl.dof_frictionloss[dof_stage]) == pytest.approx(0.05)

    # stage_link (collision = false) 的 geom contype/conaffinity 为 0
    b_stage = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "stage_link")
    stage_g = [g for g in range(mdl.ngeom) if int(mdl.geom_bodyid[g]) == b_stage]
    assert len(stage_g) == 1 and int(mdl.geom_contype[stage_g[0]]) == 0 and int(mdl.geom_conaffinity[stage_g[0]]) == 0

    # IMU 三个传感器读数有效（静止时四元数模长 = 1，加速度计模长 ≈ 9.81 m/s²）
    assert mdl.nsensor == 3
    dat = mujoco.MjData(mdl)
    mujoco.mj_forward(mdl, dat)
    s_acc = dat.sensor("body_imu_accel").data
    s_gyr = dat.sensor("body_imu_gyro").data
    s_quat = dat.sensor("body_imu_quat").data
    assert float(np.linalg.norm(s_acc)) == pytest.approx(9.81, rel=1e-3)
    assert float(np.linalg.norm(s_gyr)) == pytest.approx(0.0, abs=1e-9)
    assert float(np.linalg.norm(s_quat)) == pytest.approx(1.0, abs=1e-6)

    # 驱动 crank_a 摆动 0.4 rad，验证四杆闭环销轴在 coupler 和 crank_b 两端始终锁紧在一起
    b_coupler = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "coupler")
    b_crank_b = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "crank_b")
    for a_idx in range(mdl.nu):
        if mujoco.mj_id2name(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, a_idx) == "crank_a_joint":
            dat.ctrl[a_idx] = 0.35
    for _ in range(400):
        mujoco.mj_step(mdl, dat)
    pin_on_coupler = dat.xpos[b_coupler] + dat.xmat[b_coupler].reshape(3, 3) @ np.array([0.08, 0.0, 0.0])
    pin_on_crank_b = dat.xpos[b_crank_b] + dat.xmat[b_crank_b].reshape(3, 3) @ np.array([0.0, 0.0, 0.10])
    assert float(np.linalg.norm(pin_on_coupler - pin_on_crank_b)) < 2e-3

    # 2) mjcheck 真实加载与 2 秒双起点稳定性自检通过
    chk_diags = Diagnostics()
    chk = mjcheck.run_check(m, out, tmp_path / "build", chk_diags, find=lambda tried=None, tick=None: [sys.executable])
    assert chk["status"] == "ok" and not chk_diags.has_errors, (chk, chk_diags.format_text())


@pytest.mark.real_coacd
def test_real_coacd_per_link_threshold_and_collision_skip(tmp_path):
    pytest.importorskip("coacd")
    # U 形凹网格：细阈值 0.02 分出多块，最大阈值 1.0 允许整包成 1 块凸包；base_link 关碰撞跳过
    m = voxel_scene(tmp_path, {"base_link": U_CELLS, "wheel_link": U_CELLS, "shoulder_link": U_CELLS})
    for n in ("base_link", "wheel_link", "shoulder_link"):
        write_mesh_dae(tmp_path / "out" / "meshes" / f"{n}.dae", U_CELLS, size=10.0)
    by_name = {k.name: k for k in m.links}
    by_name["base_link"].collision = False
    by_name["wheel_link"].coacd_threshold = 0.02
    by_name["shoulder_link"].coacd_threshold = 1.0

    found = decomp.find_coacd()
    assert found is not None
    d = Diagnostics()
    data = decomp.decompose(m, tmp_path / "out", tmp_path / "cache", tmp_path / "build", d,
                            find=lambda tried=None, tick=None: found)
    assert data is not None and not d.has_errors, d.format_text()
    rows = {r["link"]: r for r in data["links"]}
    assert set(rows) == {"wheel_link", "shoulder_link"}
    assert rows["wheel_link"]["pieces"] > rows["shoulder_link"]["pieces"] == 1

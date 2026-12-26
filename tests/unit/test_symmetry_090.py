from __future__ import annotations

import ast
import copy
import json
import math
import sys
import tomllib
from pathlib import Path

import pytest

from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import mjcf, urdf
from furdf.core.diag import Diagnostics
from furdf.core.symmetry import expand_mirrors
from furdf.core.tree import fk
from helpers.build import REPO, model_of, near, plan_of
from helpers.imports import CORE_ORDER, imported_modules
from helpers.private import private_words, sensor_words

STDLIB = set(sys.stdlib_module_names)


def _toml_val(v: object) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, (int, float)):
        return repr(v)
    if isinstance(v, str):
        return json.dumps(v, ensure_ascii=False)
    if isinstance(v, list):
        return "[" + ", ".join(_toml_val(x) for x in v) + "]"
    if isinstance(v, dict):
        return "{ " + ", ".join(f"{k} = {_toml_val(val)}" for k, val in v.items()) + " }"
    raise TypeError(f"Unsupported TOML value: {v!r}")


def _dump_toml(data: dict) -> str:
    lines: list[str] = []
    for k, v in data.items():
        if isinstance(v, dict) and k != "mujoco":
            lines.append(f"[{k}]")
            for sk, sv in v.items():
                lines.append(f"{sk} = {_toml_val(sv)}")
            lines.append("")
    if "mujoco" in data and isinstance(data["mujoco"], dict):
        mj = data["mujoco"]
        lines.append("[mujoco]")
        for sk, sv in mj.items():
            if sk not in ("actuator", "connect"):
                lines.append(f"{sk} = {_toml_val(sv)}")
        lines.append("")
        for sub in ("actuator", "connect"):
            for item in mj.get(sub, []):
                lines.append(f"[[mujoco.{sub}]]")
                for sk, sv in item.items():
                    lines.append(f"{sk} = {_toml_val(sv)}")
                lines.append("")
    for arr_key in ("link", "joint", "sensor", "site", "mass", "pose"):
        for item in data.get(arr_key, []):
            lines.append(f"[[{arr_key}]]")
            for sk, sv in item.items():
                lines.append(f"{sk} = {_toml_val(sv)}")
            lines.append("")
    return "\n".join(lines)


def _expand(toml_text: str) -> tuple[dict, Diagnostics]:
    raw = tomllib.loads(toml_text)
    d = Diagnostics()
    out = expand_mirrors(raw, d)
    return out, d


# ── 1. 架构守卫自检（不依赖未合并分支里的 CORE_ORDER 更新） ──

def test_symmetry_module_guardrails():
    sym_path = REPO / "Furdf" / "furdf" / "core" / "symmetry.py"
    assert sym_path.is_file()
    allowed_core = set(CORE_ORDER[: CORE_ORDER.index("kinds") + 1])
    assert allowed_core == {"vec", "diag", "names", "structure", "schema", "kinds"}

    text = sym_path.read_text(encoding="utf-8")
    tree = ast.parse(text)
    dyn = {
        n.args[0].value
        for n in ast.walk(tree)
        if isinstance(n, ast.Call) and n.args and isinstance(n.args[0], ast.Constant) and isinstance(n.args[0].value, str)
        and ((isinstance(n.func, ast.Name) and n.func.id in ("import_module", "__import__"))
             or (isinstance(n.func, ast.Attribute) and n.func.attr in ("import_module", "__import__")))
        and not n.args[0].value.startswith(".")
    }
    mods = imported_modules(sym_path) | dyn
    for m in mods:
        if m.split(".")[0] in STDLIB:
            continue
        assert m == "furdf.core" or m.startswith("furdf.core."), f"禁止依赖 core 之外的模块: {m}"
        if m != "furdf.core":
            sub = m.split(".")[2]
            assert sub in allowed_core, f"symmetry.py 只能依赖 kinds 及之前的模块，实际导入了 {m}"

    str_consts = [n.value for n in ast.walk(tree) if isinstance(n, ast.Constant) and isinstance(n.value, str)]
    assert not [s for s in str_consts if any(p in s for p in ("/Applications", "~/Library", "/Users/", "/opt/homebrew"))]
    assert private_words(text) == [] and sensor_words(text) == []
    assert private_words(sym_path.name) == [] and sensor_words(sym_path.name) == []


# ── 2. O(1) 直通、输入不可变性与 [robot] 异常礼让 ──

def test_no_mirror_returns_same_dict_and_preserves_input():
    raw = tomllib.loads('[robot]\nname = "bot"\nfront = "+X"\nup = "+Z"\n[base]\nlink = "base_link"\n[[link]]\nname = "base_link"\n')
    d = Diagnostics()
    got = expand_mirrors(raw, d)
    assert got is raw and d.items == []

    with_mirror = tomllib.loads('''
[robot]
name = "bot"
front = "+X"
up = "+Z"
[base]
link = "base_link"
[[link]]
name = "base_link"
[[link]]
name = "left_arm"
parts = ["L_Arm*"]
[[mirror]]
across = "left_right"
from = "left_"
to = "right_"
part_replace = [["L_", "R_"]]
''')
    snap = copy.deepcopy(with_mirror)
    out = expand_mirrors(with_mirror, d)
    assert d.items == []
    assert with_mirror == snap and "mirror" in with_mirror
    assert "mirror" not in out
    assert [lk["name"] for lk in out["link"]] == ["base_link", "left_arm", "right_arm"]


@pytest.mark.parametrize("robot_header", [
    "",
    '[robot]\nname = "bot"\n',
    '[robot]\nname = "bot"\nfront = "+X"\nup = "-X"\n',
    '[robot]\nname = "bot"\nfront = "forward"\nup = "+Z"\n',
])
def test_invalid_robot_axes_defer_cleanly_without_crashing(robot_header):
    text = robot_header + '''
[base]
link = "base_link"
[[link]]
name = "left_link"
[[mirror]]
across = "left_right"
from = "left_"
to = "right_"
'''
    out, d = _expand(text)
    assert d.items == []
    assert "mirror" not in out
    assert [lk["name"] for lk in out["link"]] == ["left_link"]


# ── 3. 单腿 → 四足（left_right + front_back 串联，含 4 连杆闭环、site、sensor、pose、actuator、exclude_contacts） ──

def _build_quadruped_scene():
    b = SceneBuilder()
    b.place(b.component("Trunk", [box((400, 200, 80))]), xyz=(0, 0, 300))
    for pfx, sx, sy in (("FL", 1.0, 1.0), ("FR", 1.0, -1.0), ("RL", -1.0, 1.0), ("RR", -1.0, -1.0)):
        hx, hy = 150.0 * sx, 80.0 * sy
        b.place(b.component(f"{pfx}_Hip", [cyl(20, 40, axis="x"), box((40, 30, 30), center=(0, 15 * sy, 0))]),
                xyz=(hx, hy, 300))
        b.place(b.component(f"{pfx}_Thigh", [cyl(16, 30, axis="y"), box((24, 20, 120), center=(0, 20 * sy, -60))]),
                xyz=(hx, hy + 20 * sy, 300))
        b.place(b.component(f"{pfx}_Calf", [cyl(14, 26, axis="y"), box((20, 18, 120), center=(0, 20 * sy, -60))]),
                xyz=(hx, hy + 20 * sy, 180))
        # 平行四连杆副连杆：上端挂在 Hip，下端在 (hx + 25*sx, hy + 20*sy, 180) 与 Calf 闭环铰接
        b.place(b.component(f"{pfx}_Rod", [cyl(10, 20, axis="y"), box((10, 10, 120), center=(0, 0, -60))]),
                xyz=(hx + 25 * sx, hy + 20 * sy, 300))
        b.place(b.component(f"{pfx}_Cam", [box((20, 20, 20))]),
                xyz=(hx + 30 * sx, hy + 20 * sy, 310))
    return b.build()


QUADRUPED_1LEG_TOML = '''
[robot]
name = "quad_bot"
front = "+X"
up = "+Z"

[base]
link = "base_link"
ground = { height_mm = 0.0 }

[[link]]
name = "base_link"
parts = ["Trunk"]

[[link]]
name = "fl_hip"
parts = ["FL_Hip*"]

[[link]]
name = "fl_thigh"
parts = [{ name = "FL_Thigh*" }]

[[link]]
name = "fl_calf"
parts = [{ path = ["FL_Calf*"] }]

[[link]]
name = "fl_rod"
parts = ["FL_Rod*"]

[[joint]]
name = "fl_hip_roll"
type = "revolute"
parent = "base_link"
child = "fl_hip"
axis = "front"
origin = { feature = "cylinder", part = "FL_Hip*", pick = "largest" }
limit = { lower_deg = -20, upper_deg = 45, effort = 30, velocity_deg_s = 360 }

[[joint]]
name = "fl_thigh_pitch"
type = "revolute"
parent = "fl_hip"
child = "fl_thigh"
axis = "left"
origin = { feature = "cylinder", part = "FL_Thigh*", pick = "largest" }
limit = { lower_deg = -90, upper_deg = 60, effort = 30, velocity_deg_s = 360 }

[[joint]]
name = "fl_calf_pitch"
type = "revolute"
parent = "fl_thigh"
child = "fl_calf"
axis = "+Y"
origin = { feature = "cylinder", part = "FL_Calf*", pick = "largest" }
limit = { lower_deg = -150, upper_deg = -25, effort = 40, velocity_deg_s = 360 }

[[joint]]
name = "fl_rod_pitch"
type = "revolute"
parent = "fl_hip"
child = "fl_rod"
axis = "left"
origin = { feature = "cylinder", part = "FL_Rod*", pick = "largest" }
limit = { lower_deg = -90, upper_deg = 60, effort = 30, velocity_deg_s = 360 }

[[sensor]]
name = "fl_cam_link"
parent = "fl_hip"
part = "FL_Cam*"
origin = { feature = "bbox_center" }
axes = { x = "front", z = "up" }
offset = { xyz_mm = [5, 4, 0], rpy_deg = [0, 10, 15] }

[[site]]
name = "fl_foot"
parent = "fl_calf"
kind = "touch"
radius_mm = 18.0
origin = { feature = "bbox_center", part = "FL_Calf*", bbox_face = "-z" }
offset = { xyz_mm = [8, 6, -2] }

[[pose]]
name = "crouch"
default = true
joints = { fl_hip_roll = 10, fl_thigh_pitch = 30, fl_calf_pitch = -65, fl_rod_pitch = 30 }

[mujoco]
exclude_contacts = [["base_link", "fl_thigh"], ["fl_hip", "fl_calf"], ["fl_calf", "fl_rod"]]

[[mujoco.actuator]]
joint = "fl_hip_roll"
kp = 55.0

[[mujoco.connect]]
body1 = "fl_calf"
body2 = "fl_rod"
anchor = { feature = "point", xyz_mm = [175.0, 100.0, 180.0] }

[[mirror]]
across = "left_right"
from = "fl_"
to = "fr_"
part_replace = [["FL_", "FR_"]]

[[mirror]]
across = "front_back"
pairs = [["fl_", "rl_"], ["fr_", "rr_"]]
part_replace = [["FL_", "RL_"], ["FR_", "RR_"]]
'''


def test_quadruped_1leg_to_4legs_expansion_and_3d_fk(tmp_path):
    out, d = _expand(QUADRUPED_1LEG_TOML)
    assert d.items == [], d.format_text()

    # 1 base + 4 * 4 leg links = 17 links
    link_names = [lk["name"] for lk in out["link"]]
    assert link_names == [
        "base_link",
        "fl_hip", "fl_thigh", "fl_calf", "fl_rod",
        "fr_hip", "fr_thigh", "fr_calf", "fr_rod",
        "rl_hip", "rl_thigh", "rl_calf", "rl_rod",
        "rr_hip", "rr_thigh", "rr_calf", "rr_rod",
    ]
    links_by_name = {lk["name"]: lk for lk in out["link"]}
    assert links_by_name["fr_thigh"]["parts"] == [{"name": "FR_Thigh*"}]
    assert links_by_name["rl_calf"]["parts"] == [{"path": ["RL_Calf*"]}]
    assert links_by_name["rr_calf"]["parts"] == [{"path": ["RR_Calf*"]}]

    # [[site]] 四足脚掌触觉点展开
    sites = {st["name"]: st for st in out["site"]}
    assert list(sites) == ["fl_foot", "fr_foot", "rl_foot", "rr_foot"]
    assert sites["fr_foot"]["parent"] == "fr_calf"
    assert sites["fr_foot"]["origin"] == {"feature": "bbox_center", "part": "FR_Calf*", "bbox_face": "-z"}
    assert sites["fr_foot"]["offset"] == {"xyz_mm": [8, -6, -2]}
    assert sites["rl_foot"]["offset"] == {"xyz_mm": [-8, 6, -2]}
    assert sites["rr_foot"]["offset"] == {"xyz_mm": [-8, -6, -2]}
    assert all(st["kind"] == "touch" and st["radius_mm"] == 18.0 for st in sites.values())

    # [[sensor]] 四角相机展开（front_back 时 x 从 front 翻为 back）
    sensors = {sn["name"]: sn for sn in out["sensor"]}
    assert list(sensors) == ["fl_cam_link", "fr_cam_link", "rl_cam_link", "rr_cam_link"]
    assert sensors["fr_cam_link"]["axes"] == {"x": "front", "z": "up"}
    assert sensors["rl_cam_link"]["axes"] == {"x": "back", "z": "up"}
    assert sensors["rr_cam_link"]["axes"] == {"x": "back", "z": "up"}

    # [[mujoco.actuator]]、exclude_contacts、[[mujoco.connect]]
    mj = out["mujoco"]
    assert {a["joint"]: a["kp"] for a in mj["actuator"]} == {
        "fl_hip_roll": 55.0, "fr_hip_roll": 55.0, "rl_hip_roll": 55.0, "rr_hip_roll": 55.0,
    }
    assert len(mj["exclude_contacts"]) == 12
    assert ["base_link", "rr_thigh"] in mj["exclude_contacts"]
    assert ["rl_calf", "rl_rod"] in mj["exclude_contacts"]

    conns = {(c["body1"], c["body2"]): c["anchor"]["xyz_mm"] for c in mj["connect"]}
    assert conns == {
        ("fl_calf", "fl_rod"): [175.0, 100.0, 180.0],
        ("fr_calf", "fr_rod"): [175.0, -100.0, 180.0],
        ("rl_calf", "rl_rod"): [-175.0, 100.0, 180.0],
        ("rr_calf", "rr_rod"): [-175.0, -100.0, 180.0],
    }

    # [[pose]] crouch 全部 16 个关节对称自动填充
    crouch = out["pose"][0]["joints"]
    assert crouch == {
        "fl_hip_roll": 10, "fl_thigh_pitch": 30, "fl_calf_pitch": -65, "fl_rod_pitch": 30,
        "fr_hip_roll": -10, "fr_thigh_pitch": 30, "fr_calf_pitch": -65, "fr_rod_pitch": 30,
        "rl_hip_roll": 10, "rl_thigh_pitch": -30, "rl_calf_pitch": 65, "rl_rod_pitch": -30,
        "rr_hip_roll": -10, "rr_thigh_pitch": -30, "rr_calf_pitch": 65, "rr_rod_pitch": -30,
    }

    # 真实 3D 几何解析 + 正运动学 + URDF/MJCF 验证（去掉未合并分支尚未接入的 [[site]] 表）
    out_for_resolve = copy.deepcopy(out)
    out_for_resolve.pop("site", None)
    scene = _build_quadruped_scene()
    model, d_res = model_of(tmp_path, scene, _dump_toml(out_for_resolve))
    assert model is not None and not d_res.has_errors, d_res.format_text()

    pose_q = model.plan.poses[0].joints
    frames = fk(model.joints, model.root, pose_q)
    fl_p = frames["fl_calf"].origin
    fr_p = frames["fr_calf"].origin
    rl_p = frames["rl_calf"].origin
    rr_p = frames["rr_calf"].origin
    assert near(fr_p, (fl_p[0], -fl_p[1], fl_p[2]), 1e-6)
    assert near(rl_p, (-fl_p[0], fl_p[1], fl_p[2]), 1e-6)
    assert near(rr_p, (-fl_p[0], -fl_p[1], fl_p[2]), 1e-6)

    # 四个相机的朝向在 3D 世界系里同样严格对称
    fl_cam, fr_cam, rl_cam, rr_cam = (frames[f"{p}_cam_link"] for p in ("fl", "fr", "rl", "rr"))
    assert near(fr_cam.origin, (fl_cam.origin[0], -fl_cam.origin[1], fl_cam.origin[2]), 1e-6)
    assert near(rl_cam.origin, (-fl_cam.origin[0], fl_cam.origin[1], fl_cam.origin[2]), 1e-6)
    assert near(rr_cam.origin, (-fl_cam.origin[0], -fl_cam.origin[1], fl_cam.origin[2]), 1e-6)
    assert near(fr_cam.x, (fl_cam.x[0], -fl_cam.x[1], fl_cam.x[2]), 1e-9)
    assert near(rl_cam.x, (-fl_cam.x[0], fl_cam.x[1], fl_cam.x[2]), 1e-9)
    assert near(rr_cam.x, (-fl_cam.x[0], -fl_cam.x[1], fl_cam.x[2]), 1e-9)

    urdf_xml = urdf.urdf_text(model, tmp_path)
    mjcf_xml = mjcf.mjcf_text(model, d_res, output_dir=tmp_path)
    assert "rr_calf_pitch" in urdf_xml and '<connect body1="rr_calf" body2="rr_rod"' in mjcf_xml
    u_file, m_file = tmp_path / "quad.urdf", tmp_path / "quad.xml"
    u_file.write_text(urdf_xml, encoding="utf-8")
    m_file.write_text(mjcf_xml, encoding="utf-8")
    assert mjcf.structure_diffs(mjcf.read_mjcf(m_file), urdf.read_urdf(u_file)) == []

    try:
        import mujoco as _mj
    except ImportError:
        _mj = None
    if _mj is not None:
        m_obj = _mj.MjModel.from_xml_string(mjcf_xml)
        d_obj = _mj.MjData(m_obj)
        _mj.mj_resetDataKeyframe(m_obj, d_obj, 0)
        for _ in range(20):
            _mj.mj_step(m_obj, d_obj)
        assert all(math.isfinite(x) for x in d_obj.qpos)


# ── 4. 双臂 Roll/Pitch/Yaw + zero_offset + mimic + prismatic：joint_sign = "auto" vs "mirror" 物理等价性 ──

def _build_dual_arm_scene():
    b = SceneBuilder()
    b.place(b.component("Torso", [box((120, 200, 300))]), xyz=(0, 0, 250))
    for pfx, sy in (("L", 1.0), ("R", -1.0)):
        b.place(b.component(f"{pfx}_ShoulderYaw", [cyl(18, 30, axis="z")]), xyz=(0, 130 * sy, 360))
        b.place(b.component(f"{pfx}_ShoulderRoll", [cyl(16, 30, axis="x")]), xyz=(0, 130 * sy, 310))
        b.place(b.component(f"{pfx}_ElbowPitch", [cyl(15, 30, axis="y")]), xyz=(0, 180 * sy, 210))
        b.place(b.component(f"{pfx}_WristOut", [cyl(12, 24, axis="y"), box((20, 30, 20), center=(0, 10 * sy, 0))]),
                xyz=(60, 180 * sy, 210))
        b.place(b.component(f"{pfx}_FingerA", [box((30, 10, 14))]), xyz=(100, 195 * sy, 210))
        b.place(b.component(f"{pfx}_FingerB", [box((30, 10, 14))]), xyz=(100, 165 * sy, 210))
    return b.build()


def _dual_arm_toml(joint_sign: str, explicit_right_pose: bool = False) -> str:
    extra_pose = ", right_yaw = 5" if explicit_right_pose else ""
    return f'''
[robot]
name = "dual_arm"
front = "+X"
up = "+Z"

[base]
link = "torso"

[[link]]
name = "torso"
parts = ["Torso"]

[[link]]
name = "left_yaw_link"
parts = ["L_ShoulderYaw*"]

[[link]]
name = "left_roll_link"
parts = ["L_ShoulderRoll*"]

[[link]]
name = "arm_left_elbow"
parts = ["L_ElbowPitch*"]

[[link]]
name = "left_wrist"
parts = ["L_WristOut*"]

[[link]]
name = "left_finger_a"
parts = ["L_FingerA*"]

[[link]]
name = "left_finger_b"
parts = ["L_FingerB*"]

[[joint]]
name = "left_yaw"
type = "revolute"
parent = "torso"
child = "left_yaw_link"
axis = "up"
origin = {{ feature = "cylinder", part = "L_ShoulderYaw*" }}
zero_offset_deg = 10
limit = {{ lower_deg = -30, upper_deg = 80, effort = 25, velocity_deg_s = 180 }}

[[joint]]
name = "left_roll"
type = "revolute"
parent = "left_yaw_link"
child = "left_roll_link"
axis = "+X"
origin = {{ feature = "cylinder", part = "L_ShoulderRoll*" }}
zero_offset_deg = 5
limit = {{ lower_deg = -15, upper_deg = 95, effort = 25, velocity_deg_s = 180 }}

[[joint]]
name = "arm_left_pitch"
type = "revolute"
parent = "left_roll_link"
child = "arm_left_elbow"
axis = "left"
origin = {{ feature = "cylinder", part = "L_ElbowPitch*" }}
zero_offset_deg = -12
limit = {{ lower_deg = -110, upper_deg = 40, effort = 20, velocity_deg_s = 180 }}

[[joint]]
name = "left_wrist_sense"
type = "revolute"
parent = "arm_left_elbow"
child = "left_wrist"
axis = {{ feature = "largest_cylinder", part = "L_WristOut*", sense = "inward" }}
limit = {{ lower_deg = -45, upper_deg = 60, effort = 10, velocity_deg_s = 180 }}
axes = {{ y = "left", z = "up" }}

[[joint]]
name = "left_grip_slide"
type = "prismatic"
parent = "left_wrist"
child = "left_finger_a"
axis = "left"
origin = {{ feature = "bbox_center", part = "L_FingerA*" }}
limit = {{ lower_mm = 0, upper_mm = 25, effort = 15, velocity_mm_s = 100 }}

[[joint]]
name = "left_follower_roll"
type = "revolute"
parent = "left_wrist"
child = "left_finger_b"
axis = "front"
origin = {{ feature = "bbox_center", part = "L_FingerB*" }}
limit = {{ lower_deg = -90, upper_deg = 90, effort = 10, velocity_deg_s = 180 }}
mimic = {{ joint = "arm_left_pitch", multiplier = 0.5, offset_deg = 4.0 }}

[[pose]]
name = "reach"
default = true
joints = {{ left_yaw = 25, left_roll = 30, arm_left_pitch = -40, left_wrist_sense = 15, left_grip_slide = 12{extra_pose} }}

[[mirror]]
across = "left_right"
from = "left"
to = "right"
part_replace = [["L_", "R_"]]
joint_sign = "{joint_sign}"
'''


def test_dual_arm_auto_vs_mirror_joint_sign_and_fk(tmp_path):
    scene = _build_dual_arm_scene()

    # ── joint_sign = "auto" ──
    out_auto, d_auto = _expand(_dual_arm_toml("auto"))
    assert d_auto.items == []
    j_auto = {j["name"]: j for j in out_auto["joint"]}

    # Roll (+X) 和 Yaw (up) 保正轴不变，限位 [-upper, -lower]，zero_offset 取反
    assert j_auto["right_yaw"]["axis"] == "up"
    assert j_auto["right_yaw"]["zero_offset_deg"] == -10
    assert j_auto["right_yaw"]["limit"] == {"lower_deg": -80, "upper_deg": 30, "effort": 25, "velocity_deg_s": 180}

    assert j_auto["right_roll"]["axis"] == "+X"
    assert j_auto["right_roll"]["zero_offset_deg"] == -5
    assert j_auto["right_roll"]["limit"] == {"lower_deg": -95, "upper_deg": 15, "effort": 25, "velocity_deg_s": 180}

    # 中间词段 arm_left_pitch -> arm_right_pitch；Pitch (left) 平行于法向 n，符号不变！
    assert j_auto["arm_right_pitch"]["child"] == "arm_right_elbow"
    assert j_auto["arm_right_pitch"]["axis"] == "left"
    assert j_auto["arm_right_pitch"]["zero_offset_deg"] == -12
    assert j_auto["arm_right_pitch"]["limit"] == {"lower_deg": -110, "upper_deg": 40, "effort": 20, "velocity_deg_s": 180}

    # Anchor sense = "inward" 在对面零件上指向 u_refl = -w_sym，auto 下符号翻为 -1，axes = { y = "left", z = "up" } 保持右手系
    assert j_auto["right_wrist_sense"]["axis"]["sense"] == "inward"
    assert j_auto["right_wrist_sense"]["limit"] == {"lower_deg": -60, "upper_deg": 45, "effort": 10, "velocity_deg_s": 180}
    assert j_auto["right_wrist_sense"]["axes"] == {"y": "left", "z": "up"}

    # Prismatic 滑动关节轴做极向量镜像 left -> right，限位不变
    assert j_auto["right_grip_slide"]["axis"] == "right"
    assert j_auto["right_grip_slide"]["limit"]["lower_mm"] == 0 and j_auto["right_grip_slide"]["limit"]["upper_mm"] == 25

    # Mimic：主关节 arm_right_pitch (sign=+1)，从动关节 right_follower_roll (sign=-1) -> multiplier 与 offset 均取反！
    assert j_auto["right_follower_roll"]["mimic"] == {"joint": "arm_right_pitch", "multiplier": -0.5, "offset_deg": -4.0}

    # Pose：roll / yaw / sense 取反，pitch / prismatic 保持
    pose_auto = out_auto["pose"][0]["joints"]
    assert pose_auto["right_yaw"] == -25
    assert pose_auto["right_roll"] == -30
    assert pose_auto["arm_right_pitch"] == -40
    assert pose_auto["right_wrist_sense"] == -15
    assert pose_auto["right_grip_slide"] == 12

    # 用户显式写了 right_yaw = 5 时，保留用户手写值不覆盖
    out_explicit, _ = _expand(_dual_arm_toml("auto", explicit_right_pose=True))
    assert out_explicit["pose"][0]["joints"]["right_yaw"] == 5

    # ── joint_sign = "mirror" ──
    out_mir, d_mir = _expand(_dual_arm_toml("mirror"))
    assert d_mir.items == []
    j_mir = {j["name"]: j for j in out_mir["joint"]}

    assert j_mir["right_yaw"]["axis"] == "down"
    assert j_mir["right_yaw"]["zero_offset_deg"] == 10
    assert j_mir["right_yaw"]["limit"] == {"lower_deg": -30, "upper_deg": 80, "effort": 25, "velocity_deg_s": 180}

    assert j_mir["right_roll"]["axis"] == "-X"
    assert j_mir["right_roll"]["zero_offset_deg"] == 5
    assert j_mir["right_roll"]["limit"] == {"lower_deg": -15, "upper_deg": 95, "effort": 25, "velocity_deg_s": 180}

    assert j_mir["arm_right_pitch"]["axis"] == "left"
    assert j_mir["right_wrist_sense"]["axis"]["sense"] == "outward"
    assert j_mir["right_wrist_sense"]["limit"] == {"lower_deg": -45, "upper_deg": 60, "effort": 10, "velocity_deg_s": 180}
    assert j_mir["right_follower_roll"]["mimic"] == {"joint": "arm_right_pitch", "multiplier": 0.5, "offset_deg": 4.0}
    assert out_mir["pose"][0]["joints"]["right_yaw"] == 25
    assert out_mir["pose"][0]["joints"]["right_roll"] == 30

    # ── 真实 3D FK 检验：auto 与 mirror 两种模式在 reach 姿态下双臂末端严格左右镜像且彼此完全一致！ ──
    (tmp_path / "auto").mkdir(exist_ok=True)
    (tmp_path / "mir").mkdir(exist_ok=True)
    r_auto, dr_a = plan_of(tmp_path / "auto", scene, _dump_toml(out_auto))
    r_mir, dr_m = plan_of(tmp_path / "mir", scene, _dump_toml(out_mir))
    assert r_auto is not None and not dr_a.has_errors, dr_a.format_text()
    assert r_mir is not None and not dr_m.has_errors, dr_m.format_text()

    fk_auto = fk(r_auto.plan.joints, r_auto.plan.base_link, r_auto.plan.poses[0].joints)
    fk_mir = fk(r_mir.plan.joints, r_mir.plan.base_link, r_mir.plan.poses[0].joints)

    for lname, rname in (("left_wrist", "right_wrist"), ("left_finger_a", "right_finger_a"), ("left_finger_b", "right_finger_b")):
        lp_a, rp_a = fk_auto[lname].origin, fk_auto[rname].origin
        lp_m, rp_m = fk_mir[lname].origin, fk_mir[rname].origin
        assert near(rp_a, (lp_a[0], -lp_a[1], lp_a[2]), 1e-6), f"auto FK not symmetric on {rname}"
        assert near(rp_m, (lp_m[0], -lp_m[1], lp_m[2]), 1e-6), f"mirror FK not symmetric on {rname}"
        assert near(rp_a, rp_m, 1e-6), f"auto vs mirror FK mismatch on {rname}"


def test_mimic_omitted_multiplier_and_tilted_vector_and_yup_axes():
    # Y-up CAD (front = "+Z", up = "+Y" -> left = "+X") + 省略 multiplier 的 mimic + 斜向 vector 轴
    text = '''
[robot]
name = "yup_bot"
front = "+Z"
up = "+Y"

[base]
link = "base_link"

[[link]]
name = "base_link"
[[link]]
name = "l_a"
[[link]]
name = "l_b"

[[joint]]
name = "l_master_pitch"
type = "revolute"
parent = "base_link"
child = "l_a"
axis = "+X"
origin = { feature = "point", xyz_mm = [50, 100, 20] }
limit = { lower_rad = -1.0, upper_rad = 0.5 }

[[joint]]
name = "l_follower_tilted"
type = "revolute"
parent = "l_a"
child = "l_b"
axis = { vector = [0.2, 0.98, 0.0] }
origin = { from = "centroid", of = { feature = "point", xyz_m = [0.05, 0.1, 0.02] } }
limit = { lower_deg = -40, upper_deg = 20 }
mimic = { joint = "l_master_pitch" }

[[mirror]]
across = "left_right"
from = "l_"
to = "r_"
'''
    out, d = _expand(text)
    assert d.items == []
    js = {j["name"]: j for j in out["joint"]}
    # +X 在 Y-up/+Z-front 下就是 left 法向 n！所以 l_master_pitch 是 pitch (sign = +1)
    assert js["r_master_pitch"]["axis"] == "+X"
    assert js["r_master_pitch"]["origin"]["xyz_mm"] == [-50.0, 100.0, 20.0]
    assert js["r_master_pitch"]["limit"] == {"lower_rad": -1.0, "upper_rad": 0.5}

    # 斜向轴 [0.2, 0.98, 0.0] 主分量沿 +Y (yaw, 垂直于 +X)，auto 下取 u_refl = [-0.2, 0.98, 0.0]，sign = -1
    assert js["r_follower_tilted"]["axis"]["vector"] == pytest.approx([-0.2, 0.98, 0.0])
    assert js["r_follower_tilted"]["origin"]["of"]["xyz_m"] == pytest.approx([-0.05, 0.1, 0.02])
    assert js["r_follower_tilted"]["limit"] == {"lower_deg": -20, "upper_deg": 40}
    # 省略的默认 multiplier = 1.0 在主从异号时必须自动写成 -1.0！
    assert js["r_follower_tilted"]["mimic"] == {"joint": "r_master_pitch", "multiplier": -1.0}


# ── 5. 偏离原点的对称平面 plane_origin_mm / plane_origin_m 与词边界防误伤 ──

def test_off_origin_mirror_plane_and_token_boundary_safety():
    text = '''
[robot]
name = "offset_plane_bot"
front = "+X"
up = "+Z"

[base]
link = "floor"

[[link]]
name = "floor"
[[link]]
name = "teflon_guard"
[[link]]
name = "fl_mount"

[[joint]]
name = "fl_slider"
type = "prismatic"
parent = "floor"
child = "fl_mount"
axis = { vector = [0.0, 1.0, 0.0] }
origin = { feature = "point", xyz_mm = [80.0, 210.0, 40.0] }
limit = { lower_mm = -10, upper_mm = 30 }

[[site]]
name = "fl_tip"
parent = "fl_mount"
kind = "point"
origin = { feature = "point", xyz_m = [0.08, 0.21, 0.04] }

[[mirror]]
across = "left_right"
from = "fl_"
to = "fr_"
plane_origin_mm = [0.0, 150.0, 0.0]

[[mirror]]
across = "front_back"
pairs = [["fl_", "rl_"], ["fr_", "rr_"]]
plane_origin_m = [0.05, 0.15, 0.0]
'''
    out, d = _expand(text)
    assert d.items == []

    # "floor" 和 "teflon_guard" 绝不能被 "fl_" 误匹配
    assert [lk["name"] for lk in out["link"]] == ["floor", "teflon_guard", "fl_mount", "fr_mount", "rl_mount", "rr_mount"]

    js = {j["name"]: j for j in out["joint"]}
    # y = 210 关于 y0 = 150 镜像 -> y' = 90；x = 80 关于 x0 = 50 镜像 -> x' = 20
    assert js["fr_slider"]["origin"]["xyz_mm"] == pytest.approx([80.0, 90.0, 40.0])
    assert js["rl_slider"]["origin"]["xyz_mm"] == pytest.approx([20.0, 210.0, 40.0])
    assert js["rr_slider"]["origin"]["xyz_mm"] == pytest.approx([20.0, 90.0, 40.0])
    # 自由方向向量不受 plane_origin 平移影响
    assert js["fr_slider"]["axis"]["vector"] == pytest.approx([0.0, -1.0, 0.0])
    assert js["fr_slider"]["parent"] == "floor"

    sites = {s["name"]: s for s in out["site"]}
    assert sites["fr_tip"]["origin"]["xyz_m"] == pytest.approx([0.08, 0.09, 0.04])
    assert sites["rr_tip"]["origin"]["xyz_m"] == pytest.approx([0.02, 0.09, 0.04])


def test_suffix_token_does_not_falsely_match_base_link():
    text = '''
[robot]
name = "suffix_bot"
front = "+X"
up = "+Z"
[base]
link = "base_link"
[[link]]
name = "base_link"
[[link]]
name = "arm_l"
[[link]]
name = "arm_l_wrist"
[[mirror]]
across = "left_right"
from = "_l"
to = "_r"
'''
    out, d = _expand(text)
    assert d.items == []
    assert [lk["name"] for lk in out["link"]] == ["base_link", "arm_l", "arm_l_wrist", "arm_r", "arm_r_wrist"]


def test_all_four_mimic_sign_combinations_and_continuous_and_nested_anchors():
    text = '''
[robot]
name = "mimic_matrix_bot"
front = "+X"
up = "+Z"

[base]
link = "base_link"

[[link]]
name = "base_link"
[[link]]
name = "central_hub"
[[link]]
name = "left_wheel"
parts = [{ instance = "L_Wheel:1", body = "L_Rim" }]
[[link]]
name = "left_pitch_master"
[[link]]
name = "left_yaw_master"
[[link]]
name = "left_f_pp"
[[link]]
name = "left_f_yp"
[[link]]
name = "left_f_py"
[[link]]
name = "left_f_yy"
[[link]]
name = "left_f_central"

[[joint]]
name = "central_drive"
type = "revolute"
parent = "base_link"
child = "central_hub"
axis = "+Z"
origin = { feature = "point", xyz_mm = [0, 0, 50] }
limit = { lower_deg = -90, upper_deg = 90 }

[[joint]]
name = "left_wheel_spin"
type = "continuous"
parent = "base_link"
child = "left_wheel"
axis = "front"
origin = { on_axis_at = { feature = "plane", part = "L_Wheel*", facing = "left" } }
zero_offset_deg = 15
axes = { x = { toward = { part = "L_Front*" } }, y = { away_from = { feature = "point", xyz_mm = [0, 100, 0] } }, z = { nearest_own_axis = "up", part = "L_Wheel*" } }

[[joint]]
name = "left_pitch_m"
type = "revolute"
parent = "base_link"
child = "left_pitch_master"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 50, 0] }
limit = { lower_deg = -45, upper_deg = 45 }

[[joint]]
name = "left_yaw_m"
type = "revolute"
parent = "base_link"
child = "left_yaw_master"
axis = "+Z"
origin = { feature = "point", xyz_mm = [0, 60, 0] }
limit = { lower_deg = -45, upper_deg = 45 }

# (+1, +1): pitch follower mimics pitch master
[[joint]]
name = "left_j_pp"
type = "revolute"
parent = "left_pitch_master"
child = "left_f_pp"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 50, 10] }
limit = { lower_deg = -90, upper_deg = 90 }
mimic = { joint = "left_pitch_m", multiplier = 2.0, offset_deg = 5.0 }

# (-1, +1): yaw follower mimics pitch master
[[joint]]
name = "left_j_yp"
type = "revolute"
parent = "left_pitch_master"
child = "left_f_yp"
axis = "+Z"
origin = { feature = "point", xyz_mm = [0, 50, 20] }
limit = { lower_deg = -90, upper_deg = 90 }
mimic = { joint = "left_pitch_m", multiplier = 2.0, offset_deg = 5.0 }

# (+1, -1): pitch follower mimics yaw master
[[joint]]
name = "left_j_py"
type = "revolute"
parent = "left_yaw_master"
child = "left_f_py"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0, 60, 10] }
limit = { lower_deg = -90, upper_deg = 90 }
mimic = { joint = "left_yaw_m", multiplier = 2.0, offset_deg = 5.0 }

# (-1, -1): yaw follower mimics yaw master
[[joint]]
name = "left_j_yy"
type = "revolute"
parent = "left_yaw_master"
child = "left_f_yy"
axis = "+Z"
origin = { feature = "point", xyz_mm = [0, 60, 20] }
limit = { lower_deg = -90, upper_deg = 90 }
mimic = { joint = "left_yaw_m", multiplier = 2.0, offset_deg = 5.0 }

# (-1, central +1): yaw follower mimics unmirrored central master
[[joint]]
name = "left_j_central"
type = "revolute"
parent = "central_hub"
child = "left_f_central"
axis = "+Z"
origin = { feature = "point", xyz_mm = [0, 40, 50] }
limit = { lower_deg = -90, upper_deg = 90 }
mimic = { joint = "central_drive", multiplier = 1.5, offset_deg = 3.0 }

[[mirror]]
across = "left_right"
from = "left_"
to = "right_"
part_replace = [["L_", "R_"]]
'''
    out, d = _expand(text)
    assert d.items == []
    links = {lk["name"]: lk for lk in out["link"]}
    assert links["right_wheel"]["parts"] == [{"instance": "R_Wheel:1", "body": "R_Rim"}]

    js = {j["name"]: j for j in out["joint"]}
    w = js["right_wheel_spin"]
    assert w["zero_offset_deg"] == -15
    assert w["origin"] == {"on_axis_at": {"feature": "plane", "part": "R_Wheel*", "facing": "right"}}
    assert w["axes"]["x"] == {"toward": {"part": "R_Front*"}}
    assert w["axes"]["y"] == {"toward": {"feature": "point", "xyz_mm": [0.0, -100.0, 0.0]}}
    assert w["axes"]["z"] == {"nearest_own_axis": "up", "part": "R_Wheel*"}

    assert js["right_j_pp"]["mimic"] == {"joint": "right_pitch_m", "multiplier": 2.0, "offset_deg": 5.0}
    assert js["right_j_yp"]["mimic"] == {"joint": "right_pitch_m", "multiplier": -2.0, "offset_deg": -5.0}
    assert js["right_j_py"]["mimic"] == {"joint": "right_yaw_m", "multiplier": -2.0, "offset_deg": 5.0}
    assert js["right_j_yy"]["mimic"] == {"joint": "right_yaw_m", "multiplier": 2.0, "offset_deg": -5.0}
    assert js["right_j_central"]["mimic"] == {"joint": "central_drive", "multiplier": -1.5, "offset_deg": -3.0}


def test_plane_rotational_axes_without_direction_or_sense_3d_fk(tmp_path):
    """plane / largest_plane 只写 facing（无 direction / sense）时，resolve.py 按 (up, front, left) 对齐正方向：
    验证 pitch (facing=left 及负向 facing=right)、roll (facing=back)、yaw (facing=down) 在 left_right 与 front_back、
    auto 与 mirror 下的限位符号及真实 3D FK 严格镜像对称，同时验证 [[mujoco.connect]] 支持 centroid / on_axis_at。"""
    b = SceneBuilder()
    b.place(b.component("Base", [box((200, 200, 40))]), xyz=(0, 0, 200))
    for pfx, sx, sy in (("FL", 1.0, 1.0), ("FR", 1.0, -1.0), ("RL", -1.0, 1.0), ("RR", -1.0, -1.0)):
        b.place(b.component(f"{pfx}_RollBlk", [box((30, 40, 40))]), xyz=(100 * sx, 80 * sy, 200))
        b.place(b.component(f"{pfx}_PitchBlk", [box((40, 30, 40))]), xyz=(100 * sx, 110 * sy, 200))
        b.place(b.component(f"{pfx}_TipBlk", [box((20, 20, 80))]), xyz=(140 * sx, 110 * sy, 150))
    scene = b.build()

    def make_toml(js_mode: str) -> str:
        return f'''
[robot]
name = "plane_axis_bot"
front = "+X"
up = "+Z"

[base]
link = "base_link"

[[link]]
name = "base_link"
parts = ["Base"]

[[link]]
name = "fl_roll_link"
parts = ["FL_RollBlk*"]

[[link]]
name = "fl_pitch_link"
parts = ["FL_PitchBlk*"]

[[link]]
name = "fl_tip_link"
parts = ["FL_TipBlk*"]

# 负向 facing = "back" (Roll, u_src = +X)
[[joint]]
name = "fl_roll"
type = "revolute"
parent = "base_link"
child = "fl_roll_link"
axis = {{ feature = "plane", part = "FL_RollBlk*", facing = "back" }}
limit = {{ lower_deg = -20, upper_deg = 50, effort = 20, velocity_deg_s = 180 }}

# 正向 facing = "left" (Pitch, u_src = +Y)
[[joint]]
name = "fl_pitch"
type = "revolute"
parent = "fl_roll_link"
child = "fl_pitch_link"
axis = {{ feature = "plane", part = "FL_PitchBlk*", facing = "left" }}
limit = {{ lower_deg = -70, upper_deg = 35, effort = 20, velocity_deg_s = 180 }}

# 负向 facing = "right" (同样是 Pitch, u_src = +Y！)
[[joint]]
name = "fl_tip_pitch"
type = "revolute"
parent = "fl_pitch_link"
child = "fl_tip_link"
axis = {{ feature = "largest_plane", part = "FL_TipBlk*", facing = "right" }}
limit = {{ lower_deg = -60, upper_deg = 25, effort = 15, velocity_deg_s = 180 }}

[[pose]]
name = "flex"
default = true
joints = {{ fl_roll = 18, fl_pitch = -30, fl_tip_pitch = 20 }}

[mujoco]
[[mujoco.connect]]
body1 = "fl_roll_link"
body2 = "fl_tip_link"
anchor = {{ from = "centroid", of = {{ feature = "point", xyz_mm = [120.0, 95.0, 180.0] }} }}

[[mirror]]
across = "left_right"
from = "fl_"
to = "fr_"
part_replace = [["FL_", "FR_"]]
joint_sign = "{js_mode}"

[[mirror]]
across = "front_back"
pairs = [["fl_", "rl_"], ["fr_", "rr_"]]
part_replace = [["FL_", "RL_"], ["FR_", "RR_"]]
joint_sign = "{js_mode}"
'''

    out_auto, d_a = _expand(make_toml("auto"))
    out_mir, d_m = _expand(make_toml("mirror"))
    assert d_a.items == [] and d_m.items == []

    # [[mujoco.connect]] centroid anchor 镜像验证
    conns = {(c["body1"], c["body2"]): c["anchor"]["of"]["xyz_mm"] for c in out_auto["mujoco"]["connect"]}
    assert conns == {
        ("fl_roll_link", "fl_tip_link"): [120.0, 95.0, 180.0],
        ("fr_roll_link", "fr_tip_link"): [120.0, -95.0, 180.0],
        ("rl_roll_link", "rl_tip_link"): [-120.0, 95.0, 180.0],
        ("rr_roll_link", "rr_tip_link"): [-120.0, -95.0, 180.0],
    }

    ja = {j["name"]: j for j in out_auto["joint"]}
    # auto + left_right: Pitch (facing="left" 和 facing="right") 均保持限位不变，Roll (facing="back") 翻转限位！
    assert ja["fr_pitch"]["limit"] == {"lower_deg": -70, "upper_deg": 35, "effort": 20, "velocity_deg_s": 180}
    assert ja["fr_tip_pitch"]["limit"] == {"lower_deg": -60, "upper_deg": 25, "effort": 15, "velocity_deg_s": 180}
    assert ja["fr_roll"]["limit"] == {"lower_deg": -50, "upper_deg": 20, "effort": 20, "velocity_deg_s": 180}
    # auto + front_back: Roll (u_src = +X || n) 保持限位不变，Pitch 翻转限位！
    assert ja["rl_roll"]["limit"] == {"lower_deg": -20, "upper_deg": 50, "effort": 20, "velocity_deg_s": 180}
    assert ja["rr_roll"]["limit"] == {"lower_deg": -50, "upper_deg": 20, "effort": 20, "velocity_deg_s": 180}
    assert ja["rl_pitch"]["limit"] == {"lower_deg": -35, "upper_deg": 70, "effort": 20, "velocity_deg_s": 180}
    assert ja["rl_tip_pitch"]["limit"] == {"lower_deg": -25, "upper_deg": 60, "effort": 15, "velocity_deg_s": 180}

    # 真实 3D FK 验证（去掉测试用非零位 connect 后做 4 腿 3D FK 比对）
    for tag, cand in (("auto", out_auto), ("mir", out_mir)):
        clean = copy.deepcopy(cand)
        clean.pop("mujoco", None)
        sub = tmp_path / tag
        sub.mkdir(exist_ok=True)
        r, dr = plan_of(sub, scene, _dump_toml(clean))
        assert r is not None and not dr.has_errors, dr.format_text()
        f = fk(r.plan.joints, r.plan.base_link, r.plan.poses[0].joints)
        fl = f["fl_tip_link"].origin
        assert near(f["fr_tip_link"].origin, (fl[0], -fl[1], fl[2]), 1e-6), tag
        assert near(f["rl_tip_link"].origin, (-fl[0], fl[1], fl[2]), 1e-6), tag
        assert near(f["rr_tip_link"].origin, (-fl[0], -fl[1], fl[2]), 1e-6), tag
    # auto 与 mirror 四个末端在 3D 空间完全重合
    r_a, _ = plan_of(tmp_path / "auto", scene, _dump_toml({k: v for k, v in out_auto.items() if k != "mujoco"}))
    r_m, _ = plan_of(tmp_path / "mir", scene, _dump_toml({k: v for k, v in out_mir.items() if k != "mujoco"}))
    fk_a = fk(r_a.plan.joints, r_a.plan.base_link, r_a.plan.poses[0].joints)
    fk_m = fk(r_m.plan.joints, r_m.plan.base_link, r_m.plan.poses[0].joints)
    for leg in ("fl", "fr", "rl", "rr"):
        assert near(fk_a[f"{leg}_tip_link"].origin, fk_m[f"{leg}_tip_link"].origin, 1e-6)


# ── 6. 错误诊断（0 命中、重名冲突、非法键与参数校验） ──

def test_zero_match_emits_E111():
    text = '''
[robot]
name = "bot"
front = "+X"
up = "+Z"
[base]
link = "base_link"
[[link]]
name = "base_link"
[[link]]
name = "fl_leg"
[[mirror]]
across = "front_back"
pairs = [["fl_", "rl_"], ["fr_", "rr_"]]
'''
    _, d = _expand(text)
    assert d.codes() == ["E111"]
    assert d.items[0].where == "mirror[#1].pairs[1]"


def test_duplicate_generated_names_emit_E104():
    # link 重名（含大小写不敏感）+ site 自动生成的 _joint 与已有 joint 重名
    text = '''
[robot]
name = "bot"
front = "+X"
up = "+Z"
[base]
link = "base_link"
[[link]]
name = "base_link"
[[link]]
name = "left_arm"
[[link]]
name = "Right_Arm"
[[site]]
name = "left_pad"
parent = "left_arm"
origin = { feature = "point", xyz_mm = [0, 10, 0] }
[[joint]]
name = "right_pad_joint"
type = "fixed"
parent = "base_link"
child = "Right_Arm"
[[mirror]]
across = "left_right"
from = "left_"
to = "right_"
'''
    out, d = _expand(text)
    assert d.codes() == ["E104", "E104"]
    # 冲突条目不会重复塞进数组导致后续二次报重名
    assert [lk["name"] for lk in out["link"]] == ["base_link", "left_arm", "Right_Arm"]
    assert [st["name"] for st in out["site"]] == ["left_pad"]


@pytest.mark.parametrize("mirror_toml, expected_code, expected_candidates", [
    ('[mirror]\nacross = "left_right"\nfrom = "l_"\nto = "r_"\n', "E111", ()),
    ('[[mirror]]\nacross = "diagonal"\nfrom = "l_"\nto = "r_"\n', "E108", ("left_right", "front_back")),
    ('[[mirror]]\nacross = "left_right"\nfrom = "l_"\nto = "r_"\njoint_sign = "flip"\n', "E108", ("auto", "mirror")),
    ('[[mirror]]\nfrom = "l_"\nto = "r_"\n', "E110", ()),
    ('[[mirror]]\nacross = "left_right"\n', "E110", ()),
    ('[[mirror]]\nacross = "left_right"\nfrom = "l_"\n', "E110", ()),
    ('[[mirror]]\nacross = "left_right"\nfrom = "l_"\nto = "r_"\npairs = [["l_", "r_"]]\n', "E111", ()),
    ('[[mirror]]\nacross = "left_right"\nfrom = "l_"\nto = "l_"\n', "E111", ()),
    ('[[mirror]]\nacross = "left_right"\nfrom = ""\nto = "r_"\n', "E111", ()),
    ('[[mirror]]\nacross = "left_right"\npairs = []\n', "E111", ()),
    ('[[mirror]]\nacross = "left_right"\npairs = [["l_", "l_"]]\n', "E111", ()),
    ('[[mirror]]\nacross = "left_right"\nfrom = "l_"\nto = "r_"\npart_replace = [["", "R_"]]\n', "E111", ()),
    ('[[mirror]]\nacross = "left_right"\nfrom = "l_"\nto = "r_"\nplane_origin = [0, 0, 0]\n', "E106", ()),
    ('[[mirror]]\nacross = "left_right"\nfrom = "l_"\nto = "r_"\nacros = "left_right"\n', "E103", ("across",)),
])
def test_mirror_schema_validation_errors(mirror_toml, expected_code, expected_candidates):
    base = '[robot]\nname = "bot"\nfront = "+X"\nup = "+Z"\n[base]\nlink = "base_link"\n[[link]]\nname = "l_arm"\n'
    _, d = _expand(base + mirror_toml)
    assert expected_code in d.codes(), d.format_text()
    if expected_candidates:
        hit = next(i for i in d.items if i.code == expected_code)
        if len(expected_candidates) == 1:
            assert expected_candidates[0] in hit.candidates
        else:
            assert hit.candidates == expected_candidates

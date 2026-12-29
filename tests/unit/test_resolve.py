import math
import re
import pytest
from fakes.scenes import library as L
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core.model import FOOTPRINT_JOINT, FOOTPRINT_LINK
from furdf.core.tree import fk
from furdf.core.vec import axes_from_rpy
from helpers.build import MINI, model_of, near, plan_of, write_motor

SCENE_FUNCS = [L.arm3, L.gripper, L.wheeled, L.drone_yup, L.gantry, L.messy]

@pytest.mark.parametrize("scene", SCENE_FUNCS, ids=lambda f: f.__name__)
def test_joints_match_truth_and_cad_pose_is_reproduced(scene, tmp_path):
    s, text, truth = scene(); r, d = plan_of(tmp_path, s, text)
    assert r is not None and not d.has_errors, d.format_text()
    js = {j.name: j for j in r.plan.joints}
    assert set(js) == set(truth["joints"]) - {FOOTPRINT_JOINT}
    for name, j in js.items():
        t = truth["joints"][name]; x, _, z = axes_from_rpy(tuple(math.radians(v) for v in t["rpy_deg"]))
        assert near(j.origin.origin, t["xyz_mm"], 1e-6) and near(j.origin.x, x, 1e-9) and near(j.origin.z, z, 1e-9), name
        assert (j.axis is None) == (t["axis"] is None) and (j.axis is None or near(j.axis, t["axis"], 1e-9)), name
    links = {l.name: l for l in r.plan.links}; base = links[r.plan.base_link].cad_frame
    f = fk(r.plan.joints, r.plan.base_link, {j.name: j.zero_offset for j in r.plan.joints if j.mimic is None})
    for name, l in links.items():  # 读数等于零位偏置时，每个 link 都回到 CAD 里的位置
        want = l.cad_frame.express_in(base)
        assert near(f[name].origin, want.origin, 1e-6) and near(f[name].x, want.x, 1e-9) and near(f[name].z, want.z, 1e-9), name

def test_arm3_details(tmp_path):
    s, text, _ = L.arm3(); r, d = plan_of(tmp_path, s, text)
    assert sorted(i.where for i in d.items if i.code == "I303") == ["joint[joint1].axis", "joint[joint2].axis"]  # joint3 直接给了方向
    assert {j.name: j.notes["direction"] for j in r.plan.joints if j.axis} == {"joint1": "default:+z", "joint2": "default:+y", "joint3": "explicit"}
    links = {l.name: l for l in r.plan.links}
    assert near(links["link2"].cad_frame.x, (L.C30, 0, -L.S30), 1e-12)  # 零位偏置 30°
    assert links["tool0"].frame_only and not links["link3"].frame_only
    assert r.ground_targets == set() and "I701" not in d.codes() and "W702" not in d.codes()
    assert r.plan.meshes == {n: [] for n in links} and r.plan.claims.per_link == {"base_link": 1, "link1": 2, "link2": 2, "link3": 1}
    n = {j.name: j.notes for j in r.plan.joints}
    assert n["joint1"]["axis_anchor"].startswith("cylinder r=30.0 mm @ ShoulderMotor") and n["joint1"]["origin_anchor"] == "default"
    assert n["joint3"]["axis_anchor"].startswith("vector") and ("I304", "base.origin") in [(i.code, i.where) for i in d.items]  # 没写 [base].origin

def test_origin_off_the_axis_is_projected_with_warning(tmp_path):  # Review Focus 3
    s, text, _ = L.arm3(); axis = 'axis = { feature = "cylinder", part = "ShoulderMotor" }'
    r, d = plan_of(tmp_path, s, text.replace(axis, axis + '\norigin = { feature = "bbox_center", part = "UpperArm" }'))
    j1 = next(j for j in r.plan.joints if j.name == "joint1"); w = [i for i in d.items if i.code == "W302"]
    assert near(j1.origin.origin, (0, 0, 200), 1e-9) and j1.notes["origin"] == "projected" and j1.notes["off_axis_mm"] == pytest.approx(25.0)
    assert len(w) == 1 and w[0].where == "joint[joint1].origin" and "25.0" in w[0].message

@pytest.mark.parametrize("old, new, code", [
    ('axis = { feature = "cylinder", part = "ShoulderMotor" }', 'axis = "+Z"', "E305"),  # 转动关节只有方向，又没写 origin
    ('link = "base_link"', 'link = "link1"', "E408"),
    ('parts = ["Wrist"]', 'parts = ["Wrist", "UpperArm"]', "E203")])
def test_errors(old, new, code, tmp_path):
    s, text, _ = L.arm3(); assert old in text
    r, d = plan_of(tmp_path, s, text.replace(old, new, 1))
    assert r is None and code in d.codes()

LIDAR = MINI + ('[base]\nlink = "base_link"\n[[link]]\nname = "base_link"\nparts = ["Deck"]\n'
                '[[sensor]]\nname = "lidar_link"\nparent = "base_link"\npart = "MID-360_4_ASM*"\ntype = "livox_mid360"\n')

def lidar_scene(**kw):
    b = SceneBuilder(); b.place(b.component("Deck", [box((300, 300, 10))]))
    L.add_lidar(b, xyz=(100, 0, 200), rpy_deg=(90, 0, 0), **kw); return b.build()  # 绕 x 转 90°：外壳自身的 +y 朝设计 +z

def test_library_sensor_with_extra_frame(tmp_path):
    r, d = plan_of(tmp_path, lidar_scene(), LIDAR)
    js = {j.name: j for j in r.plan.joints}; links = {l.name: l for l in r.plan.links}; o = js["lidar_joint"].origin
    assert near(o.origin, (100, 0, 247), 1e-9) and near(o.x, (-1, 0, 0), 1e-12) and near(o.z, (0, 0, 1), 1e-12)  # 底面上方 47.0；x 背离接插件
    assert js["lidar_imu_joint"].parent == "lidar_link" and near(js["lidar_imu_joint"].origin.origin, (11.0, 23.29, -44.12), 1e-12)
    assert near(links["lidar_imu_link"].cad_frame.origin, (89.0, -23.29, 202.88), 1e-9) and links["lidar_link"].sensor_type == "livox_mid360"
    assert r.plan.claims.per_link == {"base_link": 1, "lidar_link": 3} and not [c for c in d.codes() if c[0] in "EW" and c != "W803"]
    c = r.plan.sensor_checks; li = links["lidar_imu_link"]
    assert len(c) == 1 and (c[0]["sensor"], c[0]["entry"], c[0]["status"], c[0]["tol_mm"], c[0]["ok"]) == ("lidar_link", "livox_mid360", "verified", 3.0, True)
    assert not links["lidar_link"].frame_only and li.frame_only and li.sensor_type is None and li.color is None

def test_library_sensor_errors(tmp_path):
    assert "E601" in plan_of(tmp_path, lidar_scene(), LIDAR.replace("livox_mid360", "nope"))[1].codes()
    assert "E603" in plan_of(tmp_path, lidar_scene(mirror="x"), LIDAR)[1].codes()
    r, _ = plan_of(tmp_path, lidar_scene(), LIDAR + "extra_frames = false\n")
    assert [l.name for l in r.plan.links] == ["base_link", "lidar_link"]
    r, d = plan_of(tmp_path, lidar_scene(cad_up="z"), LIDAR); e = [i for i in d.items if (i.code, i.where) == ("E602", "sensor[lidar_link].type")]
    assert r is None and len(e) == 1 and "朝向" in e[0].message  # Z 朝上的 CAD：外壳尺寸照样过，朝向不对

def test_extra_frame_name_clash_is_E104(tmp_path):
    r, d = plan_of(tmp_path, lidar_scene(), LIDAR + '[[link]]\nname = "Lidar_Imu_Link"\n')
    assert r is None and ("E104", "sensor[lidar_link].type") in [(i.code, i.where) for i in d.items]
    # R7：条目里两个同名附加坐标系生成的名字互相撞，同样报 E104
    from helpers.build import BUILTIN
    (tmp_path / "sensors").mkdir(); src = (BUILTIN / "livox_mid360.toml").read_text(encoding="utf-8")
    (tmp_path / "sensors" / "livox_mid360.toml").write_text(src + '\n[[extra_frame]]\nname = "IMU"\nxyz_mm = [0, 0, 0]\nrpy_deg = [0, 0, 0]\n', encoding="utf-8")
    r, d = plan_of(tmp_path, lidar_scene(), LIDAR)
    assert r is None and ("E104", "sensor[lidar_link].type") in [(i.code, i.where) for i in d.items]
    # 后声明的传感器：它的 link 名和关节名都和前一个传感器生成的附加坐标系撞
    (tmp_path / "sensors" / "livox_mid360.toml").write_text(src, encoding="utf-8")
    late = LIDAR + '[[sensor]]\nname = "lidar_imu_link"\nparent = "base_link"\norigin = { feature = "point", xyz_mm = [0, 0, 0] }\naxes = { x = "+X", z = "+Z" }\n'
    r, d = plan_of(tmp_path, lidar_scene(), late)
    e = [i.message for i in d.items if (i.code, i.where) == ("E104", "sensor[lidar_link].type")]
    assert r is None and any("link名" in m for m in e) and any("joint名" in m for m in e)

def test_calibration_changes_origin_not_cad_frame(tmp_path):
    s, text, _ = L.wheeled(); r0, _ = plan_of(tmp_path, s, text)
    cal = '[[frame]]\nframe = "wheel_1"\nxyz_mm = [150, 171, 0]\nrpy_deg = [0, 0, 0]\njoint_positions = { wheel_1_joint = 0 }\n'
    r, d = plan_of(tmp_path, s, text, cal); j = next(j for j in r.plan.joints if j.name == "wheel_1_joint")
    assert near(j.origin.origin, (150, 171, 0), 1e-9) and j.calibrated and r.plan.calib_diffs[0]["d_pos_mm"] == pytest.approx(1.0)
    assert [l.cad_frame for l in r.plan.links] == [l.cad_frame for l in r0.plan.links] and r.plan.deferred_calib == []
    assert r.ground_targets is None and "I701" in d.codes() and d.codes().count("I303") == 4 and "I304" not in d.codes()  # 写了 [base].origin

def test_calib_alias_as_relative_to(tmp_path):  # 第二条拿第一条的别名当参照：换算和差值表都落到真名上
    s, text, _ = L.wheeled()
    cal = ('[[frame]]\nframe = "wheel_1"\naliases = ["wheel_fl"]\nxyz_mm = [150, 171, 0]\nrpy_deg = [0, 0, 0]\njoint_positions = { wheel_1_joint = 0 }\n'
           '[[frame]]\nframe = "wheel_3"\nrelative_to = "wheel_fl"\nxyz_mm = [0, -342, 0]\nrpy_deg = [0, 0, 0]\njoint_positions = { wheel_1_joint = 0, wheel_3_joint = 0 }\n')
    r, d = plan_of(tmp_path, s, text, cal); js = {j.name: j for j in r.plan.joints}
    assert near(js["wheel_1_joint"].origin.origin, (150, 171, 0), 1e-9) and near(js["wheel_3_joint"].origin.origin, (150, -171, 0), 1e-9)  # 依赖 wheel_1，后做
    rows = {x["frame"]: x for x in r.plan.calib_diffs}
    assert sorted(rows) == ["wheel_1", "wheel_3"] and rows["wheel_3"]["relative_to"] == "wheel_1" and "wheel_fl" not in str(r.plan.calib_diffs)
    assert {k: x["d_pos_mm"] for k, x in rows.items()} == pytest.approx({"wheel_1": 1.0, "wheel_3": 2.0}, abs=1e-9) and "E504" not in d.codes()
    # CAD 里 wheel_3 相对 wheel_1 是 (0, −340, 0)；wheel_1 先挪到 (150, 171, 0)，wheel_3 = (150, 171 − 342, 0)

def test_config_offset_on_joint_and_library_sensor(tmp_path):  # 计划 0 §6：offset 沿自己的轴叠在最后；库传感器先条目、再配置
    s, text, _ = L.arm3(); axes = 'axes = { z = { vector = [1, 0, 1] }, x = { vector = [0, 1, 0] } }'; assert axes in text
    r, d = plan_of(tmp_path, s, text.replace(axes, axes + '\noffset = { xyz_mm = [0, 0, 10], rpy_deg = [0, 0, 90] }'))
    o = next(j for j in r.plan.joints if j.name == "tool0_joint").origin
    assert near(o.origin, (0, 0, 40 * math.sqrt(2) + 10), 1e-9) and near(o.x, (-1, 0, 0), 1e-9) and near(o.z, (0, 0, 1), 1e-9)  # 沿 z 再走 10，Rz(90°) 叠成 Rz(180°)
    r, d = plan_of(tmp_path, lidar_scene(), LIDAR + 'offset = { xyz_mm = [5, 0, 0], rpy_deg = [90, 0, 0] }\n')
    o = next(j for j in r.plan.joints if j.name == "lidar_joint").origin
    assert near(o.origin, (95, 0, 247), 1e-9) and near(o.x, (-1, 0, 0), 1e-12) and near(o.z, (0, 1, 0), 1e-12) and not d.has_errors
    # 条目 (0, 0, 47) 之后再沿传感器 x (−1, 0, 0) 走 5、绕 x 转 90°。先配置再条目会落在 (95, 47, 200)；配置盖掉条目会落在 (95, 0, 200)

def test_errors_in_two_branches_are_all_reported(tmp_path):  # 解算顺序第 6 步：一条边解不出来只跳过它的下游，一次把错报全
    s, text, _ = L.wheeled()
    for k in (1, 3):
        old = f'part = "轮组:{k}+轮毂"'; assert old in text; text = text.replace(old, f'part = "轮组:{k}+轮壳"')
    r, d = plan_of(tmp_path, s, text)
    assert r is None and sorted(i.where for i in d.items if i.code == "E201") == ["joint[wheel_1_joint].axis.part", "joint[wheel_3_joint].axis.part"]


def test_footprint_from_measured_ground(tmp_path):
    s, text, _ = L.wheeled(); m, d = model_of(tmp_path, s, text, ground_lowest_mm=2.0); j = m.joints[0]
    assert m.root == FOOTPRINT_LINK and m.ground_height_mm == 2.0 and m.links[0].name == FOOTPRINT_LINK and m.links[0].frame_only
    assert (j.name, j.type, j.parent, j.child) == (FOOTPRINT_JOINT, "fixed", FOOTPRINT_LINK, "base_link") and near(j.origin.origin, (0, 0, 58), 1e-9)
    assert near(m.links[0].cad_frame.origin, (0, 0, 2), 1e-9) and m.links[0].cad_frame.x == m.links[1].cad_frame.x
    m2, d2 = model_of(tmp_path, s, text)  # 要量最低点，却没有量到
    assert m2 is None and "E707" in d2.codes()

@pytest.mark.parametrize("ground, lowest, z, n", [("{ height_mm = -16.9 }", None, 76.9, 0), ('{ lowest_of = ["轮组:1"] }', 2.0, 58.0, 3)])
def test_other_ground_kinds(tmp_path, ground, lowest, z, n):
    s, text, _ = L.wheeled(); text = text.replace('ground = "lowest_point"', "ground = " + ground)
    m, _ = model_of(tmp_path, s, text, ground_lowest_mm=lowest)
    assert near(m.joints[0].origin.origin, (0, 0, z), 1e-9) and len(plan_of(tmp_path, s, text)[0].ground_targets) == n

def test_footprint_follows_up_axis_and_needs_ground(tmp_path):
    s, text, _ = L.drone_yup(); base = 'link = "base_link"'  # Y 朝上：footprint 在 base 的 −Y 方向
    m, _ = model_of(tmp_path, s, text.replace(base, base + "\nfootprint = true\nground = { height_mm = 10 }", 1))
    assert near(m.links[0].cad_frame.origin, (0, 10, 0), 1e-9) and near(m.joints[0].origin.origin, (0, 0, 40), 1e-9)
    m, d = model_of(tmp_path, s, text.replace(base, base + "\nfootprint = true", 1))
    assert m is None and "E112" in d.codes()

TOWER = MINI + '''[base]
link = "base_link"
footprint = true
ground = %s
[[link]]
name = "base_link"
parts = ["Deck"]
[[link]]
name = "yaw_link"
parts = ["Bearing"]
[[joint]]
name = "yaw_joint"
type = "continuous"
parent = "base_link"
child = "yaw_link"
axis = { feature = "cylinder", part = "Bearing" }
[[sensor]]
name = "lidar_link"
parent = "yaw_link"
part = "Head"
origin = { feature = "part_origin" }
axes = { x = "front", z = "up" }
'''
FP_CAL = '[[frame]]\nframe = "lidar_link"\nrelative_to = "base_footprint"\nxyz_mm = [2, 103, 365.9]\nrpy_deg = [0, 0, 91]\njoint_positions = { yaw_joint = 90 }\n'

def tower():
    b = SceneBuilder()
    for name, body, xyz in [("Deck", box((300, 300, 10)), (0, 0, 0)), ("Bearing", cyl(40, 20), (0, 0, 300)), ("Head", box((60, 60, 60)), (100, 0, 350))]:
        b.place(b.component(name, [body]), xyz=xyz)
    return b.build()

def test_calibration_relative_to_footprint_waits_for_ground(tmp_path):  # Review Focus 1
    measured = TOWER % '"lowest_point"'
    r, d = plan_of(tmp_path, tower(), measured, FP_CAL)
    assert r is not None and len(r.plan.deferred_calib) == 1 and r.plan.calib_diffs == [] and "I501" not in d.codes()
    bad, d2 = plan_of(tmp_path, tower(), measured, FP_CAL.replace("joint_positions = { yaw_joint = 90 }\n", ""))
    assert bad is None and "E501" in d2.codes()  # 第一段就校验，不等到构建
    assert "E502" in plan_of(tmp_path, tower(), measured.replace("footprint = true", "footprint = false"), FP_CAL)[1].codes()
    a, da = model_of(tmp_path, tower(), measured, ground_lowest_mm=-16.9, calib_text=FP_CAL)
    b, _ = model_of(tmp_path, tower(), TOWER % "{ height_mm = -16.9 }", calib_text=FP_CAL)
    ja = {j.name: j for j in a.joints}; jb = {j.name: j for j in b.joints}; o = ja["lidar_joint"].origin
    assert near(o.origin, (103, -2, 49), 1e-9) and near(o.x, (math.cos(math.radians(1)), math.sin(math.radians(1)), 0), 1e-12)
    assert ja["lidar_joint"].calibrated and all(near(ja[n].origin.origin, jb[n].origin.origin, 1e-9) for n in ja)
    assert a.plan.calib_diffs[0]["d_pos_mm"] == pytest.approx(math.sqrt(14), abs=1e-9) and "I501" in da.codes()

CAM = '[[sensor]]\nname = "camera_link"\nparent = "base_link"\norigin = { feature = "point", xyz_mm = [-50, 0, 100] }\naxes = { x = "front", z = "up" }\n'
CAM_CAL = '[[frame]]\nframe = "camera_link"\nrelative_to = "lidar_link"\nxyz_mm = [-100, 52, -250]\nrpy_deg = [0, 0, -90]\njoint_positions = { yaw_joint = 90 }\n'

def test_footprint_entry_defers_every_entry(tmp_path):  # 计划 0 §9.13：有一条相对 footprint，全部推迟；相机的参照链经过 lidar_joint，先做雷达
    text, cal = TOWER % "{ height_mm = -16.9 }" + CAM, CAM_CAL + FP_CAL  # 相机写在前面、离根也更近：按文件顺序或离根关节数都会先做相机
    r, d = plan_of(tmp_path, tower(), text, cal)
    assert [e["frame"] for e in r.plan.deferred_calib] == ["camera_link", "lidar_link"] and r.plan.calib_diffs == [] and "I501" not in d.codes()
    assert not any(j.calibrated for j in r.plan.joints)  # 第一段只在副本上空跑
    m, dm = model_of(tmp_path, tower(), text, calib_text=cal); f = fk(m.joints, m.root, {"yaw_joint": math.pi / 2})
    lid, cam = f["lidar_link"].express_in(f[FOOTPRINT_LINK]), f["camera_link"].express_in(f["lidar_link"])
    assert near(lid.origin, (2, 103, 365.9), 1e-9) and near(lid.x, (math.cos(math.radians(91)), math.sin(math.radians(91)), 0), 1e-12)
    assert near(cam.origin, (-100, 52, -250), 1e-9) and near(cam.x, (0, -1, 0), 1e-12) and near(cam.z, (0, 0, 1), 1e-12)  # 两条都满足
    assert dm.codes().count("I501") == 2 and "E504" not in dm.codes()
    assert {x["frame"]: x["d_pos_mm"] for x in m.plan.calib_diffs} == pytest.approx({"camera_link": 2.0, "lidar_link": math.sqrt(14)}, abs=1e-9)
    assert "E502" in plan_of(tmp_path, tower(), text, FP_CAL.replace('frame = "lidar_link"', 'frame = "base_link"'))[1].codes()  # base_link 离地多高由地面定


# ---- 质量和惯量（任务 6） ----
CALIB_MOVING_ONE_JOINT = '[[frame]]\nframe = "link2"\nxyz_mm = [5, 0, 0]\nrpy_deg = [0, 0, 0]\njoint_positions = { joint2 = 0 }\nsource = "t"\n'

def test_inertials_and_mass_report(tmp_path):
    s, text, _truth = L.arm3()
    r, d = plan_of(tmp_path, s, text); plan = r.plan
    with_parts = set(plan.claims.per_link)
    assert set(plan.inertials) == with_parts and all(i.mass_kg > 0 for i in plan.inertials.values())
    assert [x["link"] for x in plan.mass_report["links"]] == [k.name for k in plan.links if k.name in with_parts]
    assert plan.mass_report["total_kg"] == pytest.approx(sum(i.mass_kg for i in plan.inertials.values()))
    assert "W803" in d.codes()                 # 场景全是默认材料「钢」，又没写总重

def test_calibration_does_not_change_inertials(tmp_path):     # Review Focus 3
    s, text, _truth = L.arm3()
    (tmp_path / "a").mkdir(); (tmp_path / "b").mkdir()
    plain, _ = plan_of(tmp_path / "a", s, text)
    calib, dc = plan_of(tmp_path / "b", s, text, calib_text=CALIB_MOVING_ONE_JOINT)
    assert calib is not None and calib.plan.calib_diffs and calib.plan.calib_diffs != plain.plan.calib_diffs   # 标定确实生效了
    assert any(j.calibrated for j in calib.plan.joints)
    assert calib.plan.inertials == plain.plan.inertials

def test_total_mass_scales_the_material_layer(tmp_path):
    s, text, _truth = L.arm3()
    r, d = plan_of(tmp_path, s, text.replace('[robot]\n', '[robot]\ntotal_mass_kg = 2.0\n', 1))
    assert r.plan.mass_report["total_kg"] == pytest.approx(2.0) and r.plan.mass_report["balance"] > 0 and "W803" not in d.codes()


def test_plan_carries_collision_and_gazebo(tmp_path):
    s, text, _truth = L.arm3()
    r, d = plan_of(tmp_path, s, text.replace("[robot]\n", "[robot]\ncollision = false\n", 1) + "\n[gazebo]\nmu2 = 0.5\n")
    assert r.plan.collision is False and r.plan.gazebo == {"mu2": 0.5}


def _act(*entries):
    return "\n[mujoco]\n" + "".join(f'[[mujoco.actuator]]\njoint = "{j}"\n{kv}\n' for j, kv in entries)


@pytest.mark.parametrize("joint, what", [("nope", "不存在"), ("tool0_joint", "fixed")])
def test_mujoco_actuator_unknown_or_fixed_is_e903(tmp_path, joint, what):
    s, text, _ = L.arm3()
    r, d = plan_of(tmp_path, s, text + _act((joint, "kp = 10")))
    assert r is None
    assert [(i.code, i.where) for i in d.items if i.code == "E903"] == [("E903", f"mujoco.actuator[{joint}]")], d.format_text()


def test_mujoco_actuator_on_mimic_follower_is_e903(tmp_path):
    s, text, _ = L.gripper()
    r, d = plan_of(tmp_path, s, text + _act(("finger_right_joint", "kp = 10")))
    assert r is None and [(i.code, i.where) for i in d.items if i.code == "E903"] == [("E903", "mujoco.actuator[finger_right_joint]")], d.format_text()
    r, d = plan_of(tmp_path, s, text + _act(("finger_left_joint", "kp = 10")))   # 主动关节可以
    assert r is not None and r.plan.mujoco["overrides"] == {"finger_left_joint": {"kp": 10.0}}


def test_mujoco_actuator_kind_mismatch_is_e903(tmp_path):
    s, text, _ = L.arm3()
    r, d = plan_of(tmp_path, s, text + _act(("joint1", "kv = 1")))              # 转动关节配 kv
    assert r is None and ("E903", "mujoco.actuator[joint1]") in [(i.code, i.where) for i in d.items]
    s, text, _ = L.gantry()
    r, d = plan_of(tmp_path, s, text + _act(("x_joint", "kv = 1")))             # 滑动关节配 kv
    assert r is None and ("E903", "mujoco.actuator[x_joint]") in [(i.code, i.where) for i in d.items]
    r, d = plan_of(tmp_path, s, text + _act(("x_joint", "kp = 1")))
    assert r is not None, d.format_text()
    s, text, _ = L.arm3()
    cont = text.replace('type = "revolute"\nparent = "link2"', 'type = "continuous"\nparent = "link2"').replace(
        'limit = { lower_deg = -180, upper_deg = 180, effort = 20, velocity_deg_s = 360 }', '')
    assert cont != text
    r, d = plan_of(tmp_path, s, cont + _act(("joint3", "kp = 1")))              # continuous 配 kp
    assert r is None and ("E903", "mujoco.actuator[joint3]") in [(i.code, i.where) for i in d.items], d.format_text()
    r, d = plan_of(tmp_path, s, cont + _act(("joint3", "kv = 1")))
    assert r is not None, d.format_text()


def test_plan_carries_mujoco(tmp_path):
    s, text, _ = L.arm3()
    r, d = plan_of(tmp_path, s, text)
    assert r.plan.mujoco == {"enabled": True, "base": "auto", "actuators": "auto", "response_hz": 5.0, "coacd_threshold": 0.05,
                             "mjx": False, "max_hulls_per_link": None,
                             "overrides": {}, "exclude_contacts": [], "connects": [], "wheels": []}
    r, d = plan_of(tmp_path, s, text + '\n[mujoco]\nbase = "free"\nresponse_hz = 3\n' + _act(("joint1", "kp = 7"))[len("\n[mujoco]\n"):])
    assert r.plan.mujoco["base"] == "free" and r.plan.mujoco["response_hz"] == 3.0 and r.plan.mujoco["overrides"] == {"joint1": {"kp": 7.0}}


def arm3_motor(joints=("joint1",), name="test_servo"):  # 把指定关节 limit 里手写的力矩、转速删掉，换成 motor
    s, text, _ = L.arm3()
    for jn in joints:
        head, tail = text.split(f'name = "{jn}"\n', 1)
        tail = re.sub(r", effort = \d+, velocity_deg_s = \d+ }", " }", tail, count=1)
        text = f'{head}name = "{jn}"\nmotor = "{name}"\n{tail}'
    return s, text


def joints_of(r):
    return {j.name: j for j in r.plan.joints}


def test_motor_fills_effort_and_velocity(tmp_path):
    write_motor(tmp_path); s, text = arm3_motor()
    r, d = plan_of(tmp_path, s, text)
    assert r is not None, d.format_text()
    j = joints_of(r)["joint1"]
    assert j.limit.effort == 2.94 and j.limit.velocity == pytest.approx(math.radians(270)) and j.limit.placeholder is False
    assert (j.limit.lower, j.limit.upper) == pytest.approx((math.radians(-170), math.radians(170))) and "W702" not in d.codes()
    m = j.motor
    assert (m.model, m.status, m.effort, m.effort_from, m.velocity_from) == ("test_servo", "verified", 2.94, "motor", "motor")
    assert (m.armature, m.source, m.armature_source) == (0.028, "测试", "测试") and m.velocity == pytest.approx(math.radians(270))
    assert joints_of(r)["joint2"].motor is None


@pytest.mark.parametrize("written, effort, deg_s, effort_from, velocity_from", [
    ("effort = 1.5", 1.5, 270, "limit", "motor"), ("velocity_deg_s = 90", 2.94, 90, "motor", "limit")])
def test_hand_written_values_win_separately(tmp_path, written, effort, deg_s, effort_from, velocity_from):
    write_motor(tmp_path); s, text = arm3_motor()
    text = text.replace("upper_deg = 170 }", f"upper_deg = 170, {written} }}")
    r, d = plan_of(tmp_path, s, text)
    assert r is not None, d.format_text()
    j = joints_of(r)["joint1"]
    assert j.limit.effort == j.motor.effort == effort and j.limit.velocity == j.motor.velocity == pytest.approx(math.radians(deg_s))
    assert (j.motor.effort_from, j.motor.velocity_from, j.limit.placeholder) == (effort_from, velocity_from, False) and "W702" not in d.codes()


def test_continuous_keeps_limit_none(tmp_path):
    write_motor(tmp_path); s, text, _ = L.wheeled()
    r, d = plan_of(tmp_path, s, text.replace('name = "wheel_1_joint"\n', 'name = "wheel_1_joint"\nmotor = "test_servo"\n'))
    assert r is not None, d.format_text()
    j = joints_of(r)["wheel_1_joint"]
    assert j.limit is None and j.motor.effort == 2.94 and j.motor.velocity == pytest.approx(math.radians(270))
    assert (j.motor.effort_from, j.motor.velocity_from) == ("motor", "motor")


@pytest.mark.parametrize("case", ["fixed", "prismatic", "mimic"])
def test_motor_on_wrong_joint_is_e111(tmp_path, case):
    write_motor(tmp_path)
    if case == "fixed":
        s, text, _ = L.arm3(); name = "tool0_joint"
    elif case == "prismatic":
        s, text, _ = L.gripper(); name = "finger_left_joint"
    else:
        s, text, _ = L.arm3(); name = "joint2"
        text = text.replace('name = "joint2"\n', 'name = "joint2"\nmimic = { joint = "joint1" }\n')
    r, d = plan_of(tmp_path, s, text.replace(f'name = "{name}"\n', f'name = "{name}"\nmotor = "test_servo"\n'))
    e = [i for i in d.items if i.code == "E111"]
    assert r is None and [i.where for i in e] == [f"joint[{name}].motor"]
    want = "写在主动关节 joint1 上" if case == "mimic" else "motor 只用在 revolute 和 continuous 关节上；滑动关节的最大力写在 limit 的 effort 里"
    assert e[0].hint == want


def test_unknown_motor_suggests_close_names(tmp_path):  # Review Focus 4
    write_motor(tmp_path); s, text = arm3_motor(name="TEST-SERVO")
    r, d = plan_of(tmp_path, s, text)
    e = [i for i in d.items if i.code == "E606"]
    assert r is None and len(e) == 1 and e[0].where == "joint[joint1].motor"
    assert "test_servo" in e[0].candidates and "motors/" in e[0].hint and "TEST-SERVO.toml" in e[0].hint


def test_unverified_motor_warns_once_per_model(tmp_path):
    write_motor(tmp_path, status="unverified"); s, text = arm3_motor(("joint1", "joint2"))
    r, d = plan_of(tmp_path, s, text)
    w = [i for i in d.items if i.code == "W602"]
    assert r is not None and len(w) == 1 and w[0].where == "joint[joint1]" and "joint1" in w[0].message and "joint2" in w[0].message
    assert joints_of(r)["joint2"].motor.status == "unverified"


def test_motor_must_be_text(tmp_path):
    s, text, _ = L.arm3()
    r, d = plan_of(tmp_path, s, text.replace('name = "joint1"\n', 'name = "joint1"\nmotor = 3\n'))
    assert r is None and "E111" in d.codes()


def test_no_motor_keeps_w702(tmp_path):
    s, text = arm3_motor(); text = text.replace('motor = "test_servo"\n', "")
    r, d = plan_of(tmp_path, s, text)
    j = joints_of(r)["joint1"]
    assert j.limit.placeholder and j.motor is None and [i.where for i in d.items if i.code == "W702"] == ["joint[joint1].limit"]

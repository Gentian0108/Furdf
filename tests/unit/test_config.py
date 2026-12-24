import math
from pathlib import Path

import pytest

from furdf.core import config
from furdf.core.diag import Diagnostics
from helpers.build import MINI, cfg

AXIS = 'axis = { feature = "cylinder", part = "轴承*", pick = "largest", direction = "up" }'


GOOD = f'''
[robot]
name = "bench_arm"
front = "+X"
up = "+Z"
exclude = ["辅助*"]
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["*"]
[[link]]
name = "arm_link"
parts = ["臂*", {{ name = "电机+减速器", body = "实体2" }}]
color = [0.2, 0.4, 0.6]
[[link]]
name = "tool_link"
[[joint]]
name = "shoulder_joint"
type = "revolute"
parent = "base_link"
child = "arm_link"
{AXIS}
zero_offset_deg = 30
limit = {{ lower_deg = -90, upper_deg = 90, effort = 20, velocity_deg_s = 180 }}
[[joint]]
name = "tool_joint"
type = "fixed"
parent = "arm_link"
child = "tool_link"
offset = {{ xyz_mm = [0, 0, 47.0], rpy_deg = [0, 90, 0] }}
[[sensor]]
name = "cam_link"
parent = "arm_link"
part = "相机"
origin = {{ feature = "part_origin" }}
axes = {{ x = {{ feature = "largest_cylinder", sense = "outward" }}, z = "up" }}
'''


def load(folder, text, name="robot.toml", raw=None):
    folder.mkdir(parents=True, exist_ok=True)
    (folder / name).write_bytes(text.encode("utf-8") if raw is None else raw)
    d = Diagnostics()
    return config.load_config(folder / name, d), d


def found(d):
    return [(i.code, i.where) for i in d.items]


def test_good_config_values_and_defaults(tmp_path):
    cfg, d = load(tmp_path, GOOD); assert d.items == []; r = cfg.robot
    assert (r.name, r.output, r.front, r.up, r.mesh_max_dev_mm, r.mesh_uri) == ("bench_arm", ".", (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.1, "relative")
    assert (r.include_hidden, r.unclaimed, r.blender, r.calib) == (False, "error", "", None) and r.exclude[0].segments == ("辅助*",)
    assert (cfg.base.link, cfg.base.origin, cfg.base.footprint, cfg.base.ground.kind) == ("base_link", None, False, "none")
    assert [(k.name, len(k.parts), k.color, k.where) for k in cfg.links] == [
        ("base_link", 1, None, "link[base_link]"), ("arm_link", 2, (0.2, 0.4, 0.6), "link[arm_link]"), ("tool_link", 0, None, "link[tool_link]")]
    assert cfg.links[0].parts[0].is_fallback and cfg.links[1].parts[1].body == "实体2"
    j, t = cfg.joints
    assert (j.type, j.parent, j.child, j.child_axes, j.where) == ("revolute", "base_link", "arm_link", "parent", "joint[shoulder_joint]")
    assert j.zero_offset == pytest.approx(math.pi / 6) and j.limit.upper == pytest.approx(math.pi / 2) and not j.limit.placeholder and j.mimic is None
    assert j.axis == {"feature": "cylinder", "part": "轴承*", "pick": "largest", "direction": "up"}
    assert t.offset == ((0.0, 0.0, 47.0), pytest.approx((0.0, math.pi / 2, 0.0))) and (t.axis, t.limit, t.zero_offset) == (None, None, 0.0)
    s = cfg.sensors[0]
    assert (s.name, s.parent, s.type, s.extra_frames, s.where) == ("cam_link", "arm_link", None, True, "sensor[cam_link]") and s.part.segments == ("相机",)
    assert list(s.axes) == ["x", "z"] and s.origin == {"feature": "part_origin"}
    assert (config.sensor_joint_name("cam_link"), config.sensor_joint_name("lidar")) == ("cam_joint", "lidar_joint")
    assert (config.sensor_prefix("cam_link"), config.sensor_prefix("lidar")) == ("cam", "lidar")
    cfg, d = load(tmp_path, GOOD.replace(", effort = 20, velocity_deg_s = 180", ""))
    assert cfg.joints[0].limit.placeholder and found(d) == [("W702", "joint[shoulder_joint].limit")]
    cfg, d = load(tmp_path, GOOD.replace(", rpy_deg = [0, 90, 0]", ""))   # offset 缺的键按 0（计划 0 §13）
    assert d.items == [] and cfg.joints[1].offset == ((0.0, 0.0, 47.0), (0.0, 0.0, 0.0))


def test_zero_offset_outside_the_limit_warns_but_still_loads(tmp_path):  # 验收 2：elbow_flex 写了 180.2°，上限 180°
    cfg, d = load(tmp_path, GOOD.replace("zero_offset_deg = 30", "zero_offset_deg = 91"))
    assert cfg is not None and found(d) == [("W101", "joint[shoulder_joint].zero_offset_deg")]
    assert all(x in d.items[0].message for x in ("91", "-90", "90")) and cfg.joints[0].zero_offset == pytest.approx(math.radians(91))
    _, d = load(tmp_path, GOOD.replace("zero_offset_deg = 30", "zero_offset_deg = -90.5"))
    assert found(d) == [("W101", "joint[shoulder_joint].zero_offset_deg")]               # 低于下限也报
    for ok in ("zero_offset_deg = 90", "zero_offset_deg = -90", "zero_offset_rad = 1.5707963267948966"):  # 恰好在限位上不报（含换算的浮点误差）
        assert load(tmp_path, GOOD.replace("zero_offset_deg = 30", ok))[1].items == [], ok
    _, d = load(tmp_path, GOOD.replace("zero_offset_deg = 30\n", ""))    # 没写零位（默认 0）不查
    assert d.items == []
    _, d = load(tmp_path, GOOD.replace("zero_offset_deg = 30", "zero_offset_deg = 0").replace("lower_deg = -90, upper_deg = 90", "lower_deg = 10, upper_deg = 90"))
    assert found(d) == [("W101", "joint[shoulder_joint].zero_offset_deg")]               # 写了 0 但限位不含 0：报


def test_zero_offset_check_covers_sliding_joints_and_skips_joints_without_a_limit(tmp_path):
    slide = GOOD.replace('type = "revolute"', 'type = "prismatic"').replace("zero_offset_deg = 30", "zero_offset_mm = 45").replace(
        "lower_deg = -90, upper_deg = 90, effort = 20, velocity_deg_s = 180", "lower_mm = 0, upper_mm = 40, effort = 20, velocity_mm_s = 200")
    cfg, d = load(tmp_path, slide)
    assert cfg is not None and found(d) == [("W101", "joint[shoulder_joint].zero_offset_mm")] and "45" in d.items[0].message and "mm" in d.items[0].message
    spin = GOOD.replace('type = "revolute"', 'type = "continuous"').replace("zero_offset_deg = 30", "zero_offset_deg = 500").replace(
        "limit = { lower_deg = -90, upper_deg = 90, effort = 20, velocity_deg_s = 180 }\n", "")
    cfg, d = load(tmp_path, spin)
    assert cfg is not None and d.items == []                                 # 不限圈数的关节没有限位，不查


def test_paths_follow_the_work_folder_not_cwd(tmp_path, monkeypatch):  # Review Focus 5
    work = tmp_path / "机器人 工作区"
    out = lambda value: GOOD.replace('name = "bench_arm"', f'name = "bench_arm"\noutput = "{value}"')
    monkeypatch.chdir(tmp_path)  # 当前目录不是工作文件夹（Fusion、Blender 里就是这样）
    cfg, d = load(work, out("out/成品"), name="臂.toml")
    assert d.items == [] and (cfg.path, cfg.work_dir, cfg.output_dir) == (work / "臂.toml", work, work / "out" / "成品")
    assert load(work, GOOD)[0].output_dir == work  # 默认 output = "."
    assert load(work, out("~/furdf_out"))[0].output_dir == Path.home() / "furdf_out"
    assert load(work, out((tmp_path / "别处").as_posix()))[0].output_dir == tmp_path / "别处"
    monkeypatch.chdir(work)
    rel = config.load_config(Path("臂.toml"), Diagnostics())
    assert (rel.path, rel.output_dir) == (work / "臂.toml", work / "out" / "成品")
    monkeypatch.chdir(tmp_path)
    cal = lambda value: GOOD.replace('name = "bench_arm"', f'name = "bench_arm"\ncalib = "{value}"')
    assert load(work, cal("标定/calib.toml"))[0].robot.calib == str(work / "标定" / "calib.toml")  # 相对路径跟配置所在文件夹走
    assert load(work, cal("~/calib.toml"))[0].robot.calib == str(Path.home() / "calib.toml")
    assert load(work, cal((tmp_path / "别处.toml").as_posix()))[0].robot.calib == str(tmp_path / "别处.toml")


def test_bom_gbk_utf16_syntax_missing(tmp_path):
    assert load(tmp_path, "", raw=b"\xef\xbb\xbf" + GOOD.encode("utf-8"))[0].robot.name == "bench_arm"
    for raw in (GOOD.encode("gbk"), GOOD.encode("utf-16")):
        cfg, d = load(tmp_path, "", raw=raw)
        assert cfg is None and d.codes() == ["E101"] and "另存为 UTF-8" in d.items[0].hint
    cfg, d = load(tmp_path, '[robot\nname = "x"'); assert cfg is None and d.codes() == ["E102"]; d = Diagnostics()
    assert config.load_config(tmp_path / "没有.toml", d) is None and d.codes() == ["E702"]
    (tmp_path / "dir.toml").mkdir(); d = Diagnostics()  # 读一个文件夹：IsADirectoryError
    assert config.load_config(tmp_path / "dir.toml", d) is None and d.codes() == ["E702"] and "读不了配置文件" in d.items[0].message


CASES = [
    ('front = "+X"', 'front = "forward"', "E109", "robot.front"),
    ('up = "+Z"', 'up = "-X"', "E109", "robot.up"),
    ('name = "bench_arm"', 'name = "bench-arm"', "E105", "robot.name"),
    ('name = "bench_arm"\n', '', "E110", "robot.name"),
    ('up = "+Z"', 'up = "+Z"\nmesh_dev_mm = 0.2', "E103", "robot.mesh_dev_mm"),
    ('up = "+Z"', 'up = "+Z"\nmesh_max_dev = 0.2', "E106", "robot.mesh_max_dev"),
    ('up = "+Z"', 'up = "+Z"\nmesh_max_dev_mm = 0', "E111", "robot.mesh_max_dev_mm"),
    ('up = "+Z"', 'up = "+Z"\nunclaimed = "ignore"', "E108", "robot.unclaimed"),
    ('up = "+Z"', 'up = "+Z"\ninclude_hidden = "yes"', "E111", "robot.include_hidden"),
    ('exclude = ["辅助*"]', 'exclude = [""]', "E111", "robot.exclude[0]"),
    ('link = "base_link"', 'link = "base_link"\nfootprint = true', "E112", "base.footprint"),
    ('link = "base_link"', 'link = "base_link"\nground = "floor"', "E108", "base.ground"),
    ('name = "tool_link"', 'name = "Arm_Link"', "E104", "link[Arm_Link].name"),
    ('name = "tool_link"', 'name = "工具"', "E105", "link[工具].name"),
    ('name = "tool_link"\n', '', "E110", "link[#3].name"),
    ('color = [0.2, 0.4, 0.6]', 'color = [0.2, 0.4, 1.6]', "E111", "link[arm_link].color"),
    ('type = "revolute"', 'type = "hinge"', "E108", "joint[shoulder_joint].type"),
    ('limit = { lower_deg = -90, upper_deg = 90, effort = 20, velocity_deg_s = 180 }\n', '', "E107", "joint[shoulder_joint].limit"),
    ('lower_deg = -90', 'lower = -90', "E106", "joint[shoulder_joint].limit.lower"),
    ('zero_offset_deg = 30', 'zero_offset_mm = 30', "E106", "joint[shoulder_joint].zero_offset_mm"),
    (AXIS, 'axis = 5', "E111", "joint[shoulder_joint].axis"),
    ('child = "arm_link"', 'child = "arm_link"\nchild_axes = "z"', "E108", "joint[shoulder_joint].child_axes"),
    ('xyz_mm = [0, 0, 47.0]', 'xyz_mm = [0, 0, 47.0], xyz_m = [0, 0, 0.047]', "E106", "joint[tool_joint].offset.xyz"),
    ('child = "tool_link"\n', '', "E110", "joint[tool_joint].child"),
    ('name = "tool_joint"', 'name = "tool-joint"', "E105", "joint[tool-joint].name"),
    ('origin = { feature = "part_origin" }\n', '', "E110", "sensor[cam_link].type"),
    ('part = "相机"\n', 'type = "lidar_x"\n', "E110", "sensor[cam_link].part"),
    ('part = "相机"', 'part = ""', "E111", "sensor[cam_link].part"),
    ('z = "up" }', 'z = "up", keep = "w" }', "E111", "sensor[cam_link].axes.keep"),
    ('name = "cam_link"', 'name = "cam link"', "E105", "sensor[cam link].name"),
    ('[base]', '[extra]\nx = 1\n\n[base]', "E103", "extra"),


]


@pytest.mark.parametrize("old,new,code,where", CASES)
def test_each_static_error_is_located(tmp_path, old, new, code, where):
    assert old in GOOD; cfg, d = load(tmp_path, GOOD.replace(old, new)); assert cfg is None and found(d) == [(code, where)]


def test_generated_names_collide_with_user_names(tmp_path):  # Review Focus 4
    joint = '\n[[joint]]\nname = "Cam_Joint"\ntype = "fixed"\nparent = "arm_link"\nchild = "tool_link"\n'
    cfg, d = load(tmp_path, GOOD.replace("\n[[sensor]]", joint + "\n[[sensor]]"))
    assert cfg is None and found(d) == [("E104", "sensor[cam_link].name")] and "cam_joint" in d.items[0].message and "Cam_Joint" in d.items[0].message
    fp = GOOD.replace('link = "base_link"', 'link = "base_link"\nfootprint = true\nground = "lowest_point"')
    assert load(tmp_path, fp)[1].items == []; cfg, d = load(tmp_path, fp.replace("tool_link", "Base_Footprint"))
    assert cfg is None and found(d) == [("E104", "link[Base_Footprint].name")]
    assert found(load(tmp_path, fp.replace("tool_joint", "BASE_FOOTPRINT_JOINT"))[1]) == [("E104", "joint[BASE_FOOTPRINT_JOINT].name")]
    assert load(tmp_path, GOOD.replace("tool_link", "base_footprint"))[1].items == []
    assert found(load(tmp_path, GOOD.replace('name = "cam_link"', 'name = "ARM_LINK"'))[1]) == [("E104", "sensor[ARM_LINK].name")]


def test_all_errors_reported_in_one_pass(tmp_path):
    text = GOOD
    for old, new in [('front = "+X"', 'front = "forward"'), ('name = "tool_link"', 'name = "Arm_Link"'), ('lower_deg = -90', 'lower = -90'),
                     ('type = "fixed"', 'type = "weld"'), ('[base]', '[extra]\nx = 1\n\n[base]')]:
        text = text.replace(old, new)
    cfg, d = load(tmp_path, text)
    assert cfg is None and sorted(d.codes()) == ["E103", "E104", "E106", "E108", "E109"]
    cfg, d = load(tmp_path, "[robot]\n[base]\n")  # 空表也要报必填键，不能悄悄返回 None
    assert cfg is None and found(d) == [("E110", "robot.name"), ("E110", "robot.front"), ("E110", "robot.up"), ("E110", "base.link")]


CALIB = '''
[[frame]]
frame = "cam_link"
aliases = ["camera_frame"]
relative_to = "base_link"
xyz_m = [0.123, -0.004, 0.456]
rpy_rad = [0.01, -0.78, 0.0]
joint_positions = { shoulder_joint = 30 }
source = "手眼标定 2026-12-01"
[[frame]]
frame = "tool_link"
xyz_mm = [1, 2, 3]
rpy_deg = [0, 0, 90]
'''


ONE = '[[frame]]\nframe = "a"\nxyz_mm = [0, 0, 0]\nrpy_deg = [0, 0, 0]\n'


def calib(tmp_path, text, raw=None):
    (tmp_path / "calib.toml").write_bytes(text.encode("utf-8") if raw is None else raw)
    d = Diagnostics()
    return config.load_calib(tmp_path / "calib.toml", d), d


def test_load_calib(tmp_path):
    (a, b), d = calib(tmp_path, CALIB); assert d.items == []
    assert (a.frame, a.aliases, a.relative_to, a.source, a.where) == ("cam_link", ("camera_frame",), "base_link", "手眼标定 2026-12-01", "calib.frame[cam_link]")
    assert a.xyz == pytest.approx((123.0, -4.0, 456.0)) and a.rpy == (0.01, -0.78, 0.0) and a.joint_positions == {"shoulder_joint": 30.0}
    assert (b.relative_to, b.aliases, b.joint_positions, b.source) == (None, (), {}, "") and b.rpy == pytest.approx((0.0, 0.0, math.pi / 2))
    assert calib(tmp_path, "", raw=b"\xef\xbb\xbf" + CALIB.encode("utf-8"))[1].items == []


def test_same_frame_twice_is_kept_for_calib_to_pick(tmp_path):  # Review Focus 1
    es, d = calib(tmp_path, ONE + ONE.replace("xyz_mm = [0, 0, 0]", "xyz_mm = [1, 0, 0]"))  # calib-add 只追加：重标一次就有两条同名
    assert d.items == [] and [e.xyz for e in es] == [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0)]  # 都留下、按文件顺序；取最后一条是 calib 的事


def test_calib_errors(tmp_path):
    for text, raw in [("frame = 3", None), ("[[frame]]\nxyz_mm = [0, 0, 0]\nrpy_deg = [0, 0, 0]", None), ("", CALIB.encode("gbk")), ("[[frame", None),
                      (ONE + 'joint_positions = { j = "x" }', None), (ONE + "[other]\nx = 1", None)]:
        entries, d = calib(tmp_path, text, raw); assert entries == [] and d.codes() == ["E503"], text
    assert calib(tmp_path, ONE.replace("xyz_mm", "xyz"))[1].codes() == ["E106"]
    assert calib(tmp_path, ONE.replace("xyz_mm = [0, 0, 0]\n", ""))[1].codes() == ["E110"]
    assert calib(tmp_path, ONE + 'sorce = "x"')[1].codes() == ["E103"]; d = Diagnostics()
    assert config.load_calib(tmp_path / "没有.toml", d) == [] and d.codes() == ["E702"]
    es, d = calib(tmp_path, ONE + "aliases = 5\n"); assert es == [] and d.codes() == ["E111"] and d.items[0].where == "calib.frame[a].aliases"  # 不能再抛 TypeError
    for text in ("", "# 刚建好，还没有标定\n"):
        es, d = calib(tmp_path, text); assert es == [] and d.items == [], text  # 空标定文件是合法的（calib-add 往里追加）
    es, d = calib(tmp_path, "x = 1"); assert es == [] and d.codes() == ["E503"]


def test_fenced_model_reply_saved_as_config_gets_actionable_hint(tmp_path):
    for text, expect in [('好的，下面是配置：\n```toml\n[robot]\nname = "r"\n```\n', True), ("[robot]\nname = \n", False)]:
        p = tmp_path / "robot.toml"
        p.write_text(text, encoding="utf-8")
        diags = Diagnostics()
        assert config.load_config(p, diags) is None
        assert ["代码围栏" in d.hint for d in diags.items if d.code == "E102"] == [expect]


LINK = '[base]\nlink = "b"\n[[link]]\nname = "b"\nparts = ["*"]\n'


def test_mass_rules_and_total_mass(tmp_path):
    c, d = cfg(tmp_path, MINI + "total_mass_g = 1050\n" + LINK + '[[mass]]\nparts = ["STS3215*"]\nmass_g = 55\nsource = "规格书"\n'
               '[[mass]]\nparts = ["壳*"]\ndensity_kg_m3 = 1240\n')
    assert not d.has_errors and c.robot.total_mass_kg == pytest.approx(1.05)
    assert [(m.where, m.source) for m in c.masses] == [("mass[#1]", "规格书"), ("mass[#2]", None)]
    assert c.masses[0].mass_kg == pytest.approx(0.055) and c.masses[0].density_g_cm3 is None
    assert c.masses[1].mass_kg is None and c.masses[1].density_g_cm3 == pytest.approx(1.24)
    assert [p.raw for p in c.masses[0].patterns] == ["STS3215*"]


def test_no_mass_section_means_no_rules(tmp_path):
    c, d = cfg(tmp_path, MINI + LINK)
    assert not d.has_errors and c.masses == [] and c.robot.total_mass_kg is None


@pytest.mark.parametrize("body, code, where", [
    ('parts = ["a"]\nmass_g = 5\ndensity_g_cm3 = 1\n', "E111", "mass[#1]"),
    ('parts = ["a"]\n', "E110", "mass[#1].mass"),
    ('parts = ["a"]\nmass_g = 0\n', "E111", "mass[#1].mass_g"),
    ('parts = ["a"]\ndensity_g_cm3 = -1\n', "E111", "mass[#1].density_g_cm3"),
    ('parts = []\nmass_g = 5\n', "E110", "mass[#1].parts"),
    ('mass_g = 5\n', "E110", "mass[#1].parts"),
    ('parts = ["*"]\nmass_g = 5\n', "E111", "mass[#1].parts[0]"),
])
def test_bad_mass_rule(tmp_path, body, code, where):
    c, d = cfg(tmp_path, MINI + LINK + "[[mass]]\n" + body)
    assert c is None and (code, where) in [(i.code, i.where) for i in d.items], d.format_text()


def test_bad_total_and_single_table(tmp_path):
    _, d = cfg(tmp_path, MINI + "total_mass_kg = 0\n" + LINK)
    assert ("E111", "robot.total_mass_kg") in [(i.code, i.where) for i in d.items]
    _, d = cfg(tmp_path, MINI + LINK + '[mass]\nparts = ["a"]\nmass_g = 1\n')
    assert ("E111", "mass") in [(i.code, i.where) for i in d.items]


def test_collision_gazebo_extra_xml(tmp_path):
    c, d = cfg(tmp_path, MINI + 'collision = false\nextra_xml = "extra.xml"\n' + LINK + '[gazebo]\nmu1 = 0.8\nself_collide = true\n')
    assert not d.has_errors and c.robot.collision is False and c.gazebo == {"mu1": 0.8, "self_collide": True}
    assert c.robot.extra_xml == str(tmp_path / "extra.xml")
    c, d = cfg(tmp_path, MINI + LINK)
    assert c.robot.collision is True and c.robot.extra_xml is None and c.gazebo == {}


@pytest.mark.parametrize("text, code, where", [
    ('[gazebo]\nmu1 = -0.1\n', "E111", "gazebo.mu1"),
    ('[[gazebo]]\nmu1 = 0.5\n', "E111", "gazebo"),
    ('[gazebo]\nfriction = 0.5\n', "E103", "gazebo.friction"),
    ('[gazebo]\nmu2 = -1\n', "E111", "gazebo.mu2"),
    ('[gazebo]\nself_collide = "yes"\n', "E111", "gazebo.self_collide"),
])
def test_bad_gazebo(tmp_path, text, code, where):
    _c, d = cfg(tmp_path, MINI + LINK + text)
    assert (code, where) in [(i.code, i.where) for i in d.items], d.format_text()


def test_mujoco_defaults_when_table_absent(tmp_path):
    c, d = cfg(tmp_path, MINI + LINK)
    assert not d.has_errors
    m = c.mujoco
    assert (m.enabled, m.base, m.actuators, m.response_hz, m.overrides) == (True, "auto", "auto", 5.0, {})


def test_coacd_threshold_default_when_absent(tmp_path):
    c, d = cfg(tmp_path, MINI + LINK)
    assert not d.has_errors and c.mujoco.coacd_threshold == 0.05
    c, d = cfg(tmp_path, MINI + LINK + '[mujoco]\ncoacd_threshold = 0.2\n')
    assert not d.has_errors and c.mujoco.coacd_threshold == 0.2


@pytest.mark.parametrize("value", ["0.005", "1.5", '"fine"', "true"])
def test_coacd_threshold_bad_is_e111(tmp_path, value):
    c, d = cfg(tmp_path, MINI + LINK + f'[mujoco]\ncoacd_threshold = {value}\n')
    got = [(i.code, i.where) for i in d.items]
    assert ("E111", "mujoco.coacd_threshold") in got, d.format_text()


def test_mujoco_table_is_read(tmp_path):
    text = (MINI + LINK + '[mujoco]\nenabled = false\nbase = "free"\nactuators = "none"\nresponse_hz = 8\n'
            '[[mujoco.actuator]]\njoint = "a"\nkp = 40\n[[mujoco.actuator]]\njoint = "b"\nkv = 2.5\n')
    c, d = cfg(tmp_path, text)
    assert not d.has_errors, d.format_text()
    m = c.mujoco
    assert (m.enabled, m.base, m.actuators, m.response_hz) == (False, "free", "none", 8.0)
    assert m.overrides == {"a": {"kp": 40.0}, "b": {"kv": 2.5}}


@pytest.mark.parametrize("text, where", [
    ('[mujoco]\nbase = "floating"\n', "mujoco.base"),
    ('[mujoco]\nactuators = "all"\n', "mujoco.actuators"),
    ('[mujoco]\nresponse_hz = 0\n', "mujoco.response_hz"),
    ('[mujoco]\nresponse_hz = -2\n', "mujoco.response_hz"),
    ('[mujoco]\nenabled = "yes"\n', "mujoco.enabled"),
    ('[[mujoco]]\nenabled = true\n', "mujoco"),
    ('[mujoco]\nactuator = { joint = "a", kp = 1 }\n', "mujoco.actuator"),
    ('[[mujoco.actuator]]\njoint = "a"\nkp = 1\n[[mujoco.actuator]]\njoint = "a"\nkv = 1\n', "mujoco.actuator[a]"),
])
def test_mujoco_bad_values_are_e111(tmp_path, text, where):
    _c, d = cfg(tmp_path, MINI + LINK + text)
    assert ("E111", where) in [(i.code, i.where) for i in d.items], d.format_text()


@pytest.mark.parametrize("body", ['kp = 1\nkv = 1\n', ''])
def test_mujoco_actuator_kp_and_kv_both_is_e111(tmp_path, body):
    _c, d = cfg(tmp_path, MINI + LINK + '[[mujoco.actuator]]\njoint = "a"\n' + body)
    assert ("E111", "mujoco.actuator[a]") in [(i.code, i.where) for i in d.items], d.format_text()


def test_mujoco_unknown_keys_are_e103(tmp_path):
    _c, d = cfg(tmp_path, MINI + LINK + '[mujoco]\ngain = 1\n[[mujoco.actuator]]\njoint = "a"\nkp = 1\nkq = 2\n')
    got = [(i.code, i.where) for i in d.items]
    assert ("E103", "mujoco.gain") in got and ("E103", "mujoco.actuator[a].kq") in got, d.format_text()


@pytest.mark.parametrize("text, where", [
    ('[mujoco]\nresponse_hz = nan\n', "mujoco.response_hz"),
    ('[mujoco]\nresponse_hz = inf\n', "mujoco.response_hz"),
    ('[mujoco]\nresponse_hz = -inf\n', "mujoco.response_hz"),
    ('[[mujoco.actuator]]\njoint = "a"\nkp = nan\n', "mujoco.actuator[a].kp"),
    ('[[mujoco.actuator]]\njoint = "a"\nkp = inf\n', "mujoco.actuator[a].kp"),
    ('[[mujoco.actuator]]\njoint = "a"\nkv = nan\n', "mujoco.actuator[a].kv"),
    ('[[mujoco.actuator]]\njoint = "a"\nkv = -inf\n', "mujoco.actuator[a].kv"),
    ('[[mujoco.actuator]]\njoint = "a"\nkp = 0\n', "mujoco.actuator[a].kp"),
    ('[[mujoco.actuator]]\njoint = "a"\nkp = -3\n', "mujoco.actuator[a].kp"),
    ('[[mujoco.actuator]]\njoint = "a"\nkv = -0.5\n', "mujoco.actuator[a].kv"),
])
def test_mujoco_actuator_numbers_must_be_finite_and_positive(tmp_path, text, where):
    c, d = cfg(tmp_path, MINI + LINK + text)
    assert c is None and ("E111", where) in [(i.code, i.where) for i in d.items], d.format_text()


def test_mujoco_kv_zero_is_allowed(tmp_path):
    c, d = cfg(tmp_path, MINI + LINK + '[[mujoco.actuator]]\njoint = "a"\nkv = 0\n')
    assert not d.has_errors and c.mujoco.overrides == {"a": {"kv": 0.0}}


def test_check_reports_bad_actuator_numbers_without_build(tmp_path, capsys):
    from furdf.core import cli
    p = tmp_path / "robot.toml"
    p.write_text(MINI + LINK + '[[mujoco.actuator]]\njoint = "a"\nkp = -1\n', encoding="utf-8")
    assert cli.main(["check", "--config", str(p)]) != 0
    assert "E111" in capsys.readouterr().out


@pytest.mark.parametrize("text, where", [
    (MINI.replace('"t"', '"scene"') + '[base]\nlink = "b"\n[[link]]\nname = "b"\nparts = ["*"]\n', "robot.name"),
    (MINI + '[base]\nlink = "world"\n[[link]]\nname = "world"\nparts = ["*"]\n', "link[world].name"),
    (MINI + LINK + '[[link]]\nname = "world"\n', "link[world].name"),
])
def test_mujoco_reserved_names_are_e105_only_when_output_enabled(tmp_path, text, where):
    c, d = cfg(tmp_path, text)
    assert ("E105", where) in [(i.code, i.where) for i in d.items], d.format_text()
    msg = next(i for i in d.items if i.code == "E105" and i.where == where)
    assert "enabled = false" in msg.hint + msg.message and "MuJoCo" in msg.message
    c, d = cfg(tmp_path, text + "[mujoco]\nenabled = false\n")
    assert not d.has_errors, d.format_text()


def test_mujoco_reserved_sensor_name_world_is_e105(tmp_path):
    c, d = cfg(tmp_path, MINI + LINK + '[[sensor]]\nname = "world"\ntype = "imu"\npart = "x"\n')
    assert ("E105", "sensor[world].name") in [(i.code, i.where) for i in d.items], d.format_text()



def test_motor_key_and_which_limit_values_were_written(tmp_path):
    text = MINI + '''[base]
link = "base_link"
[[link]]
name = "base_link"
[[link]]
name = "a"
[[link]]
name = "b"
[[link]]
name = "c"
[[joint]]
name = "j1"
type = "revolute"
parent = "base_link"
child = "a"
axis = "+Z"
motor = "test_servo"
limit = { lower_deg = -10, upper_deg = 10, velocity_rad_s = 1 }
[[joint]]
name = "j2"
type = "continuous"
parent = "base_link"
child = "b"
axis = "+Z"
motor = "test_servo"
[[joint]]
name = "j3"
type = "revolute"
parent = "base_link"
child = "c"
axis = "+Z"
limit = { lower_deg = -10, upper_deg = 10, effort = 3 }
'''
    c, d = cfg(tmp_path, text)
    assert c is not None, d.format_text()
    assert [(j.motor, j.limit_written) for j in c.joints] == [("test_servo", ("velocity",)), ("test_servo", ()), (None, ("effort",))]
    assert [i.where for i in d.items if i.code == "W702"] == ["joint[j3].limit"]


@pytest.mark.parametrize("value", ['"fine"', "true", "1.5"])
def test_coacd_threshold_wrong_type_reports_once(tmp_path, value):
    c, d = cfg(tmp_path, MINI + LINK + f'[mujoco]\ncoacd_threshold = {value}\n')
    assert [(i.code, i.where) for i in d.items] == [("E111", "mujoco.coacd_threshold")], d.format_text()

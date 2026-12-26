import re
from dataclasses import replace
from pathlib import Path
import pytest
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import fill, motor_lib, structure as structmod
from furdf.core.diag import Diagnostics
from furdf.core.motor_lib import MotorEntry
from furdf.core.sensor_lib import SensorEntry, load_library
from furdf.core.structure import Structure
from helpers.tools import TOOL, load_tool

CLUES = {"clue": [{"kind": "bearing", "words": ["轴承", "bearing"], "patterns": [], "bore_patterns": ["6[0-9]{3}"], "suggest": "revolute"},
                  {"kind": "rail", "words": ["导轨"], "patterns": [], "suggest": "prismatic"}]}
LIDAR = SensorEntry(name="demo_lidar", status="verified", part_hints=("LIDAR-X*",), shell_size_mm=(65.0, 65.0, 60.0), shell_tol_mm=1.0,
                    origin={}, axes={}, offset=None, extra_frames=(), manual="", path=Path("demo_lidar.toml"))


def scene():
    b = SceneBuilder("小车")
    unit = b.component("驱动单元"); wheel = b.component("轮子", [cyl(50, 30, axis="y")])
    for i, (x, y) in enumerate([(200, 150), (200, -150), (-200, 150), (-200, -150)], start=1):
        b.place(wheel, parent=b.place(unit, xyz=(x, y, 0), index=i), index=1)
    b.place(b.component("深沟球轴承", [cyl(23.5, 14, axis="z")]), xyz=(0, 0, 100), index=1)
    b.place(b.component("SKF 6204", [cyl(23.5, 14, axis="z")]), xyz=(10, 0, 0), index=1)
    b.place(b.component("电机+减速器", [box((40, 40, 60), name="壳"), box((10, 10, 20), center=(0, 0, 40), name="轴")]), xyz=(0, 0, 50), index=1, visible=False)
    return b.build()


@pytest.mark.parametrize("offset, front, up, want", [
    ((200, 150, 0), (1, 0, 0), (0, 0, 1), "前左"), ((200, -150, 0), (1, 0, 0), (0, 0, 1), "前右"),
    ((-200, 150, 0), (1, 0, 0), (0, 0, 1), "后左"), ((-200, -150, 0), (1, 0, 0), (0, 0, 1), "后右"),
    ((200, 150, 0), (0, -1, 0), (0, 0, 1), "后左"), ((200, -150, 0), (0, -1, 0), (0, 0, 1), "前左"),
    ((0, 0.5, 30), (1, 0, 0), (0, 0, 1), "上"), ((0.2, 0, 0), (1, 0, 0), (0, 0, 1), ""),
    ((0, 0, -40), (0, 0, -1), (0, 1, 0), "前"),                      # Y 朝上、车头朝 −Z
    ((200, -150, 0), None, None, "+X -Y"), ((-200, 150, 30), None, None, "-X +Y +Z")])
def test_side_labels(offset, front, up, want):
    assert fill.side_labels(offset, front, up) == want


def test_every_part_lists_its_position_and_repeated_ones_also_their_side():
    lines = fill.structure_text(scene(), (1, 0, 0), (0, 0, 1), CLUES, {}).splitlines()
    assert lines[0].startswith("# 结构清单：") and "## 零件树" in lines and "## 候选关节轴" in lines and "## 候选传感器" in lines
    units = [l for l in lines if l.startswith("  驱动单元:")]
    assert units[0].startswith("  驱动单元:1  [100.0 × 30.0 × 100.0]  @")
    assert [l.split("@")[1].strip() for l in units] == ["(200.0, 150.0, 0.0) 前左", "(200.0, -150.0, 0.0) 前右", "(-200.0, 150.0, 0.0) 后左", "(-200.0, -150.0, 0.0) 后右"]
    wheels = [l for l in lines if l.startswith("    轮子:1")]
    assert len(wheels) == 4 and wheels[3] == "    轮子:1  [100.0 × 30.0 × 100.0]  @(-200.0, -150.0, 0.0) 后右"
    assert [l for l in lines if l.startswith("  深沟球轴承:1")] == ["  深沟球轴承:1  [47.0 × 47.0 × 14.0]  @(0.0, 0.0, 100.0)"]     # 只出现一次的也标位置（没有同伴，不写方位词）
    assert [l for l in lines if l.startswith("  SKF 6204:1")] == ["  SKF 6204:1  [47.0 × 47.0 × 14.0]  @(10.0, 0.0, 0.0)"]
    assert "  @(" in next(l for l in lines if l.startswith("  电机+减速器:1"))                                        # 隐藏的单个零件也有位置


def test_folded_tree_levels_also_list_single_part_positions():
    for level in (1, 2, 3, 4):
        lines = fill.tree_lines(scene(), (1, 0, 0), (0, 0, 1), level)
        assert "  深沟球轴承:1  [47.0 × 47.0 × 14.0]  @(0.0, 0.0, 100.0)" in lines, level
        assert any(l.startswith("  驱动单元 ×4") and "@" not in l for l in lines)       # 重复的零件并成一行：只列方位词，不重复坐标


def test_flags_bodies_and_design_axis_labels():
    lines = fill.structure_text(scene(), None, None, CLUES, {}).splitlines()
    i = next(k for k, l in enumerate(lines) if l.startswith("  电机+减速器:1"))
    assert "〔隐藏〕" in lines[i] and "〔显式写法〕" in lines[i]
    assert lines[i + 1:i + 3] == ["    · 壳  [40.0 × 40.0 × 60.0]", "    · 轴  [10.0 × 10.0 × 20.0]"]
    assert [l.split(")")[1].strip() for l in lines if l.startswith("  驱动单元:")] == ["+X +Y", "+X -Y", "-X +Y", "-X -Y"]


@pytest.mark.parametrize("name, bodies, want", [
    ("6804ZZ", [cyl(16, 7)], "6804"), ("7005C", [cyl(23.5, 12)], "7005"), ("6000-2RS", [cyl(13, 8)], "6000"), ("6203 内圈", [cyl(8.5, 12)], "6203"),
    ("RB4010", [cyl(26, 10)], "RB4010"), ("RB7013", [cyl(50, 13)], "RB7013"), ("RB4010 简化", [box((52, 52, 10))], "RB4010"),
    ("DIN EN ISO 7045 - M3 x 6", [cyl(2.8, 2), cyl(1.5, 6)], None), ("DIN 6912 M6", [cyl(5, 4)], None), ("ISO 7380-1 M5", [cyl(4.75, 3)], None),
    ("GB_T 6170 M8", [cyl(4, 6)], None), ("C_0603-7177", [cyl(0.14, 1)], None), ("6061 铝板", [box((200, 100, 5)), cyl(3, 5)], None),
    ("6804 只有方盒", [box((32, 32, 7))], None)])
def test_number_only_bearing_codes_need_a_cylinder_as_big_as_their_bore(name, bodies, want):
    b = SceneBuilder("x"); b.place(b.component(name, bodies), index=1)
    assert [c["word"] for c in fill.joint_candidates(b.build(), fill.load_clues(TOOL))] == ([] if want is None else [want])


def test_user_written_bore_patterns_may_include_a_suffix_or_no_code():
    b = SceneBuilder("x"); b.place(b.component("6000-2RS", [cyl(13, 8)]), index=1); b.place(b.component("螺丝 6045-2RS", [cyl(3, 8)]), index=1)
    words = lambda pat: [c["word"] for c in fill.joint_candidates(b.build(), {"clue": [{"kind": "bearing", "suggest": "revolute", "bore_patterns": [pat]}]})]
    assert words("6[0-9]{3}(-2RS)?") == words("6[0-9]{3}-2RS") == ["6000-2RS"]
    assert words("RS") == []                                              # 里面没有内径代号：没法核对，不列


def test_joint_candidates():
    got = fill.joint_candidates(scene(), CLUES)
    assert [(c["path"], c["kind"], c["word"], c["suggest"]) for c in got] == [
        (("SKF 6204:1",), "bearing", "6204", "revolute"), (("深沟球轴承:1",), "bearing", "轴承", "revolute")]
    assert got[1]["radius_mm"] == pytest.approx(23.5) and [abs(v) for v in got[1]["axis"]] == pytest.approx([0, 0, 1])
    assert tuple(got[1]["point"][:2]) == pytest.approx((0, 0))
    b = SceneBuilder("x")
    b.place(b.component("支架16204", [cyl(23.5, 14)]), index=1); b.place(b.component("Bearing座", [box((1, 1, 1))]), index=1)
    assert [(c["path"], c["word"], c["radius_mm"]) for c in fill.joint_candidates(b.build(), CLUES)] == [(("Bearing座:1",), "bearing", None)]


def test_sensor_candidates_check_the_shell_size():
    b = SceneBuilder("s")
    top = b.place(b.component("LIDAR-X-fov", [box((400, 400, 200))]), index=1)       # 带视场锥的外层装配：名字像，尺寸不对
    b.place(b.component("LIDAR-X_ASM", [box((65, 65, 60))]), parent=top, index=1)
    got = fill.sensor_candidates(b.build(), {"demo_lidar": LIDAR})
    assert [(c["path"], c["type"], c["size_ok"]) for c in got] == [
        (("LIDAR-X-fov:1", "LIDAR-X_ASM:1"), "demo_lidar", True), (("LIDAR-X-fov:1",), "demo_lidar", False)]
    assert tuple(got[0]["size_mm"]) == pytest.approx((65, 65, 60)) and got[0]["status"] == "verified"
    text = fill.structure_text(b.build(), None, None, CLUES, {"demo_lidar": LIDAR})
    assert "尺寸相符" in text and "尺寸对不上" in text
    # R14：条目写了 [shell].about 就按圆柱轴线对称量；单侧凸起（+X 多出 25）不该让尺寸对不上
    b = SceneBuilder("s2")
    b.place(b.component("LIDAR-X_ASM", [cyl(30, 60, axis="z"), box((30, 10, 10), center=(40, 0, 0), name="插头")]), index=1)
    cube = replace(LIDAR, shell_size_mm=(60.0, 60.0, 60.0))
    got = fill.sensor_candidates(b.build(), {"demo_lidar": replace(cube, shell_about="largest_cylinder")})
    assert got[0]["size_ok"] is True and tuple(got[0]["size_mm"]) == pytest.approx((60, 60, 60))
    got = fill.sensor_candidates(b.build(), {"demo_lidar": cube})
    assert got[0]["size_ok"] is False and tuple(got[0]["size_mm"]) == pytest.approx((85, 60, 60))
    b = SceneBuilder("s3")                                       # 量不了（没有圆柱）：尺寸对不上，显示原始尺寸
    b.place(b.component("LIDAR-X_ASM", [box((60, 60, 60))]), index=1)
    got = fill.sensor_candidates(b.build(), {"demo_lidar": replace(cube, shell_about="largest_cylinder")})
    assert got[0]["size_ok"] is False and tuple(got[0]["size_mm"]) == pytest.approx((60, 60, 60))


def _flat_scene(n) -> Structure:
    b = SceneBuilder("big")
    for i in range(n):
        b.place(b.component(f"part_{i:04d}", [box((10, 20, 30))]), xyz=(40 * i, 0, 0), index=1)
    return b.build()


# 假的电机库：12 个条目，名字和内置条目一样长，给以后添条目留出余量
MOTOR_NAMES = ("sts3215_7v4", "sts3215_12v", "xl330_w88", "dm_j4310_24v", "go_m8010_6", "xl330_m288_5v", "xl330_m077_5v", "xl430_w250_11v1", "xl430_w250_12v",
               "sts3215_19v5", "xl430_w350_9v", "dm_j6006_x_24v")


def _motors(status="verified"):
    return {n: MotorEntry(n, status, 987.25, 654.5, "出处甲", 0.028, "出处乙", Path(f"{n}.toml")) for n in MOTOR_NAMES}


def _fixed_len(lib, motors=None):
    return len(fill.prompt_pack(_flat_scene(0), TOOL, lib, fill.PROMPT_MAX_CHARS, motors))


def test_fixed_part_leaves_half_the_budget_for_the_part_list():
    assert _fixed_len(load_library(TOOL / "sensors", None, Diagnostics()), _motors()) <= fill.PROMPT_MAX_CHARS // 2


def test_three_thousand_distinct_parts_fit_and_rules_survive():
    lib, big = load_library(TOOL / "sensors", None, Diagnostics()), _flat_scene(3000)
    rules = (TOOL / "spec" / "prompt_rules.md").read_text(encoding="utf-8")
    kept = [ln for ln in rules.splitlines() if ln.strip() and "{" not in ln and "$" not in ln]     # 带占位符的行不查
    assert kept
    for limit in sorted({fill.PROMPT_MAX_CHARS, *load_tool("prompt_trial").candidate_limits(_fixed_len(lib))}):
        pack = fill.prompt_pack(big, TOOL, lib, limit)
        assert len(pack) <= limit, limit
        assert [ln for ln in kept if ln not in pack] == [] and "TODO" in pack, limit


def test_motor_library_is_one_line_of_names():
    motors = _motors()
    motors["sts3215_12v"] = replace(motors["sts3215_12v"], status="unverified")
    text = fill.format_text(TOOL, {}, motors)
    line = text.split("\n## 电机库\n\n")[1].strip()
    assert "\n" not in line and "`sts3215_12v`（没核实）、" in line and "`sts3215_7v4`、" in line
    assert [n for n in MOTOR_NAMES if f"`{n}`" not in line] == [] and line.count("没核实") == 1
    assert not re.search(r"\d", re.sub(r"`[^`]*`", "", line)) and "987.25" not in text and "出处甲" not in text      # 只列名字，不列数字
    assert line in fill.prompt_pack(_flat_scene(0), TOOL, {}, fill.PROMPT_MAX_CHARS, motors)


def test_empty_motor_library_says_so():
    for text in (fill.format_text(TOOL, {}), fill.format_text(TOOL, {}, {})):
        assert text.endswith("\n## 电机库\n\n（没有条目）\n")
        assert text.index("\n## 传感器库\n") < text.index("\n## 电机库\n")


def test_sensor_library_is_one_line_of_names():
    empty = fill.format_text(TOOL, {}).split("\n## 传感器库\n\n")[1].split("\n\n## 电机库")[0].strip()
    assert empty == "（没有条目）"
    sensors = {
        "a": replace(LIDAR, name="a", status="verified", manual="某手册第 3 页"),
        "b": replace(LIDAR, name="b", status="unverified", manual="实测估算"),
    }
    text = fill.format_text(TOOL, sensors)
    line = text.split("\n## 传感器库\n\n")[1].split("\n\n## 电机库")[0].strip()
    assert "\n" not in line and "`a`、`b`（没核实）" in line
    assert "某手册第 3 页" not in text and "实测估算" not in text and "65.0" not in text
    assert line in fill.prompt_pack(_flat_scene(0), TOOL, sensors, fill.PROMPT_MAX_CHARS)


# ---------------------------------------------------------------- 同轴提示

SERVO_LINE = "- Servo:1  线索 motor「servo」，建议 revolute；最大圆柱半径 10.0 mm，轴向 (0.0, 0.0, 1.0)，过点 (0.0, 0.0, 0.0)"


def _servo(bodies=None):
    """一个在原点的候选：圆柱 z 从 -10 到 10，最小边长 20。"""
    b = SceneBuilder("x")
    b.place(b.component("Servo", [cyl(10, 20)] if bodies is None else bodies), index=1)
    return b


def _put(b, name, radius=10, height=10, xyz=(0, 0, 20), **kw):
    return b.place(b.component(name, [cyl(radius, height)]), xyz=xyz, **kw)


def _servo_line(b):
    lines = fill.structure_text(b.build(), None, None, fill.load_clues(TOOL), {}).splitlines()
    return next(l for l in lines if l.startswith("- Servo:1"))


def test_coaxial_part_is_named():
    b = _servo(); _put(b, "Arm")                                       # Arm 占 15～25，和候选隔 5 mm
    assert _servo_line(b) == SERVO_LINE + "；同轴：Arm"
    assert SERVO_LINE + "；同轴：Arm\n" in fill.prompt_pack(b.build(), TOOL, {}, fill.PROMPT_MAX_CHARS)


@pytest.mark.parametrize("kw, listed", [
    ({"rpy_deg": (1.5, 0, 0)}, True), ({"rpy_deg": (3, 0, 0)}, False), ({"rpy_deg": (180, 0, 0)}, True),
    ({"xyz": (0.4, 0, 20)}, True), ({"xyz": (0.8, 0, 20)}, False),
    ({"xyz": (0, 0, 30)}, True), ({"xyz": (0, 0, 40)}, False), ({"xyz": (0, 0, -30)}, True), ({"xyz": (0, 0, -40)}, False)])
def test_coaxial_limits(kw, listed):
    b = _servo(); _put(b, "Arm", **kw)
    assert _servo_line(b) == SERVO_LINE + ("；同轴：Arm" if listed else "")


def test_own_children_and_parents_are_not_listed():
    b = SceneBuilder("x")
    module = b.place(b.component("Module", [cyl(10, 10, center=(0, 0, 20))]), index=1)
    servo = b.place(b.component("Servo"), parent=module, index=1)
    _put(b, "Inner", 10, 20, (0, 0, 0), parent=servo)                  # 候选的最大圆柱就在内部零件上
    _put(b, "Horn", parent=module)                                     # 同一装配里的兄弟零件照算
    s = b.build()
    got = fill.coaxial_units(s, fill.joint_candidates(s, fill.load_clues(TOOL)))
    assert got == {servo: ["Horn"]}


def test_parts_of_one_subassembly_merge_into_its_name():
    b = _servo()
    arm = b.place(b.component("Arm"), index=1)
    _put(b, "Plate", parent=arm); _put(b, "Cover", parent=arm, xyz=(0, 0, -20))
    assert _servo_line(b) == SERVO_LINE + "；同轴：Arm"


def test_coaxial_parts_are_merged_before_the_size_filter():
    b = _servo()
    arm = b.place(b.component("Arm"), index=1)
    _put(b, "Pin", 3, 4, (0, 0, 16), parent=arm); _put(b, "Cap", 3, 4, (0, 0, 24), parent=arm)    # 各自最大 6 < 10，合起来高 12
    assert _servo_line(b) == SERVO_LINE + "；同轴：Arm"


@pytest.mark.parametrize("ratio, listed", [(0.4, False), (0.6, True)])
def test_small_parts_are_dropped(ratio, listed):
    b = _servo(); _put(b, "Washer", radius=20 * ratio / 2, height=2)    # 最大边长 = ratio × 候选最小边长
    assert _servo_line(b) == SERVO_LINE + ("；同轴：Washer" if listed else "")


def test_order_and_cap():
    b = _servo()
    for name, radius in (("B", 7), ("E", 10), ("A", 6), ("D", 9), ("C", 8)):
        _put(b, name, radius)
    assert _servo_line(b) == SERVO_LINE + "；同轴：E、D、C 等 5 个"
    b = _servo()
    washer = b.component("Washer", [cyl(6, 10)])
    b.place(washer, xyz=(0, 0, 20), index=1); _put(b, "Arm", 10); b.place(washer, xyz=(0, 0, -20), index=2); _put(b, "Horn", 8)
    assert _servo_line(b) == SERVO_LINE + "；同轴：Washer、Arm、Horn"        # 两个 Washer 面积合起来最大，只写一次、只算 1 个
    b = _servo(); _put(b, "Second", 8); _put(b, "First", 8)
    assert _servo_line(b) == SERVO_LINE + "；同轴：Second、First"            # 面积相等按实例编号


def test_unnamed_parts_are_counted():
    b = _servo(); _put(b, "Component3"); _put(b, "零部件12 (1)")
    assert _servo_line(b) == SERVO_LINE + "；同轴：2 个没起名的零件"
    b = _servo(); _put(b, "组件 4", 10); _put(b, "Arm", 8); _put(b, "实体2", 6); _put(b, "Component holder", 7)
    assert _servo_line(b) == SERVO_LINE + "；同轴：Arm、Component holder 等 4 个"


def test_no_coaxial_no_suffix():
    b = _servo(); _put(b, "Arm", xyz=(30, 0, 20))
    assert _servo_line(b) == SERVO_LINE


def test_candidate_without_cylinder_has_no_suffix():
    b = _servo([box((20, 20, 20))]); _put(b, "Arm")
    assert _servo_line(b) == "- Servo:1  线索 motor「servo」，建议 revolute；没有圆柱面"


def test_so101_hints():
    s = structmod.load(TOOL.parent / "examples" / "arm" / "structure.json")
    joints = fill.joint_candidates(s, fill.load_clues(TOOL))
    units = fill.coaxial_units(s, joints)
    plain, hinted = fill._joint_lines(joints), fill._joint_lines(joints, units)
    assert [l.split("；同轴：")[0] for l in hinted] == plain
    line = {c["path"][-1]: l for c, l in zip(joints, hinted)}
    for n, part in enumerate(["Rotation_Pitch_SO101 v8", "Upper_arm_SO101 v9", "Under_arm_SO101 v12", "Wrist_Roll_Pitch_SO100 v15",
                              "Wrist_Roll_Follower_SO101 v10", "Moving_Jaw_SO101 v3"]):
        servo = "ST3215 Servo v2" + (f" ({n})" if n else "") + ":1"
        assert part in line[servo].split("；同轴：")[1], servo
    for c in joints:
        inside = {s.comp_name(i) for i in s.descendants(c["instance"], include_self=False)}
        assert inside.isdisjoint(units.get(c["instance"], [])), c["path"]


def test_reducer_word_in_chinese():
    b = SceneBuilder("x"); b.place(b.component("减速箱总成"), index=1)
    assert [(c["kind"], c["word"]) for c in fill.joint_candidates(b.build(), fill.load_clues(TOOL))] == [("reducer", "减速箱")]


def test_write_materials_computes_candidates_and_format_once(tmp_path, monkeypatch):
    s = scene()
    lib = load_library(TOOL / "sensors", None, Diagnostics())
    motors = motor_lib.load_motors(TOOL / "motors", tmp_path / "motors", Diagnostics())
    clues = fill.load_clues(TOOL)
    want_structure = fill.structure_text(s, None, None, clues, lib)
    want_prompt = fill.prompt_pack(s, TOOL, lib, fill.PROMPT_MAX_CHARS, motors)
    want_format = fill.format_text(TOOL, lib, motors)

    names = ("load_clues", "joint_candidates", "coaxial_units", "sensor_candidates", "format_text")
    counts = {n: 0 for n in names}
    for name in names:
        real = getattr(fill, name)

        def wrap(*a, _real=real, _name=name, **kw):
            counts[_name] += 1
            return _real(*a, **kw)

        monkeypatch.setattr(fill, name, wrap)

    fill.write_materials(tmp_path, s, TOOL)
    assert counts == {n: 1 for n in names}
    assert (tmp_path / "structure.txt").read_text(encoding="utf-8") == want_structure
    assert (tmp_path / "prompt.md").read_text(encoding="utf-8") == want_prompt
    assert (tmp_path / "furdf_format.md").read_text(encoding="utf-8") == want_format


def test_structure_text_and_prompt_pack_include_mechanism_ledger_and_motor_hints(tmp_path):
    b = SceneBuilder("mech_fill_check")
    b.place(b.component("DM-J4310P-2EC 24V", [cyl(28, 38, axis="z")]), xyz=(0, 0, 20), index=1)
    b.place(b.component("深沟球轴承 6804", [cyl(16, 7, axis="z")]), xyz=(0, 0, 50), index=1)
    b.place(b.component("DM-J4310-48V", [cyl(26, 36, axis="y")]), xyz=(0, 80, 90), index=1)
    b.place(b.component("供弹拨盘轮", [cyl(35, 14, axis="z")]), xyz=(-70, 0, 30), index=1)
    s = b.build()

    lib = load_library(TOOL / "sensors", None, Diagnostics())
    motors = motor_lib.load_motors(TOOL / "motors", None, Diagnostics())
    clues = fill.load_clues(TOOL)

    # 5 参数旧签名兼容保留；传入 motors 后同时渲染传动机构台账与电机精确匹配/变体提示
    plain_txt = fill.structure_text(s, None, None, clues, lib)
    assert "## 识别到的疑似传动机构台账" in plain_txt
    rich_txt = fill.structure_text(s, None, None, clues, lib, motors)
    assert "## 识别到的疑似传动机构台账" in rich_txt
    assert "## 电机型号匹配与近似变体提示" in rich_txt
    assert '`motor = "dm_j4310p_24v"`' in rich_txt
    assert "DM-J4310-48V" in rich_txt and "⚠️" in rich_txt

    fill.write_materials(tmp_path, s, TOOL)
    assert (tmp_path / "structure.txt").read_text(encoding="utf-8") == rich_txt
    pack = (tmp_path / "prompt.md").read_text(encoding="utf-8")
    assert "## 识别到的疑似传动机构台账" in pack and "## 电机型号匹配与近似变体提示" in pack
    assert len(pack) <= fill.PROMPT_MAX_CHARS

    # 极小预算回退时（TOO_BIG_NOTE）不夹带超长台账
    tiny_pack = fill.prompt_pack(s, TOOL, lib, max_chars=1000, motors=motors)
    assert fill.TOO_BIG_NOTE in tiny_pack and "## 识别到的疑似传动机构台账" not in tiny_pack

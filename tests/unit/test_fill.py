from dataclasses import replace
from pathlib import Path
import pytest
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import fill
from furdf.core.diag import Diagnostics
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


def _fixed_len(lib):
    return len(fill.prompt_pack(_flat_scene(0), TOOL, lib, fill.PROMPT_MAX_CHARS))


def test_fixed_part_leaves_half_the_budget_for_the_part_list():
    assert _fixed_len(load_library(TOOL / "sensors", None, Diagnostics())) <= fill.PROMPT_MAX_CHARS // 2


def test_three_thousand_distinct_parts_fit_and_rules_survive():
    lib, big = load_library(TOOL / "sensors", None, Diagnostics()), _flat_scene(3000)
    rules = (TOOL / "spec" / "prompt_rules.md").read_text(encoding="utf-8")
    kept = [ln for ln in rules.splitlines() if ln.strip() and "{" not in ln and "$" not in ln]     # 带占位符的行不查
    assert kept
    for limit in sorted({fill.PROMPT_MAX_CHARS, *load_tool("prompt_trial").candidate_limits(_fixed_len(lib))}):
        pack = fill.prompt_pack(big, TOOL, lib, limit)
        assert len(pack) <= limit, limit
        assert [ln for ln in kept if ln not in pack] == [] and "TODO" in pack, limit

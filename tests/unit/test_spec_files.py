import re, tomllib
from pathlib import Path
import pytest
from furdf.core import config, fill, schema
from furdf.core.diag import Diagnostics
from helpers.private import ROBOT_WORDS, private_words    # 计划 0 §2 的禁用词规则；spec 里允许举 livox_mid360

TOOL = Path(__file__).resolve().parents[2] / "Furdf"; SPEC = TOOL / "spec"
HEADINGS = ("## 1 这是什么", "## 2 工作文件夹", "## 3 [robot]", "## 4 [base]", "## 5 [[link]] 和零件匹配", "## 6 [[joint]]",
            "## 7 [[sensor]]", "## 8 锚点、原点、方向", "## 9 镜像零件", "## 10 标定文件", "## 11 常见报错怎么改", "## 12 这个工具不做什么", "## 13 质量和惯量", "## 14 碰撞体和附加内容")
KEYS = ("name output front up mesh_max_dev_mm mesh_uri include_hidden unclaimed blender calib exclude link origin footprint ground parts color "
        "type parent child axis zero_offset_deg zero_offset_mm limit lower_deg upper_deg effort velocity_deg_s lower_mm upper_mm velocity_mm_s "
        "mimic joint multiplier offset_deg offset_mm child_axes axes offset xyz_mm rpy_deg part extra_frames keep motor "
        "frame aliases relative_to xyz_m rpy_rad joint_positions source "
        "feature radius_mm pick at bbox_face bbox_about facing direction sense vector toward away_from nearest_own_axis on_axis_at from of height_mm lowest_of total_mass_kg total_mass_g mass_g mass_kg density_g_cm3 density_kg_m3 mass_source collision extra_xml mu1 mu2 self_collide "
        "coacd_threshold damping friction fovy_deg imu visual_colors default joints "
        "kind across to pairs part_replace plane_origin_mm joint_sign").split()


def read(name):
    return (SPEC / name).read_text(encoding="utf-8")


def test_no_forbidden_words():
    if not ROBOT_WORDS:
        pytest.skip("词表 ROBOT_WORDS 是空的：公开版不带具体机器人的词")
    for name in ("guide.md", "template.toml", "prompt_rules.md", "joint_clues.toml"):
        assert private_words(read(name)) == [], name


def test_template_passes_static_checks(tmp_path):
    (tmp_path / "robot.toml").write_bytes((SPEC / "template.toml").read_bytes())
    diags = Diagnostics(); cfg = config.load_config(tmp_path / "robot.toml", diags)
    assert cfg is not None and not diags.has_errors, diags.format_text()
    assert (cfg.robot.name, cfg.robot.output, cfg.base.link, cfg.base.footprint) == ("my_robot", ".", "base_link", False)
    for piece in ('name = "my_robot"', 'output = "."', 'front = "+X"', 'up = "+Z"', "[[joint]]", "[[sensor]]", "limit", "mimic", "prismatic"):
        assert piece in read("template.toml"), piece


def test_every_toml_block_in_guide_parses_and_full_configs_load(tmp_path):
    blocks = re.findall(r"```toml\n(.*?)```", read("guide.md"), flags=re.S)
    assert len(blocks) >= 12
    full = 0
    for i, block in enumerate(blocks):
        if "robot" in tomllib.loads(block):
            p = tmp_path / f"b{i}.toml"; p.write_text(block, encoding="utf-8"); d = Diagnostics()
            assert config.load_config(p, d) is not None and not d.has_errors, (i, d.format_text())
            full += 1
    assert full >= 2


def test_guide_has_every_section_key_and_code():
    g = read("guide.md")
    assert [h for h in HEADINGS if h not in g] == [] and [g.index(h) for h in HEADINGS] == sorted(g.index(h) for h in HEADINGS)
    assert [k for k in KEYS if f"`{k}`" not in g] == []
    assert [c for c in ("E107", "E201", "E202", "E203", "E204", "E303", "E305", "E603", "E706", "E707", "E206", "E801", "E803", "E802") if c not in g] == []
    assert "fusion2urdf" in g and "FURDF_BLENDER" in g
    assert [w for w in ("motors/", "armature_kg_m2", "armature_source", "E605", "E606", "W602") if w not in g] == []


def test_prompt_rules_and_clues():
    rules = read("prompt_rules.md")
    assert [m for m in ("# 任务", "# 输出要求", "# 规则", "TODO", "编造", "```toml", "limit") if m not in rules] == []
    clues = fill.load_clues(TOOL)
    assert [c["kind"] for c in clues["clue"]] == ["bearing", "motor", "reducer", "rail", "screw"]
    assert [c["suggest"] for c in clues["clue"]] == ["revolute", "revolute", "revolute", "prismatic", "prismatic"]
    assert all(c["words"] for c in clues["clue"]) and "6[0-9]{3}" in clues["clue"][0]["bore_patterns"]


def test_guide_documents_every_mujoco_key():
    g = read("guide.md")
    all_keys = (config.MUJOCO_KEYS + config.MUJOCO_ACTUATOR_KEYS + config.MUJOCO_CONNECT_KEYS
                + schema.MUJOCO_WHEEL_KEYS + config.POSE_KEYS + config.SITE_KEYS + config.MIRROR_KEYS
                + schema.ISAAC_KEYS + schema.LOOP_KEYS)
    assert [k.name for k in all_keys if not any(f"`{s}`" in g for s in schema.spellings(k))] == []

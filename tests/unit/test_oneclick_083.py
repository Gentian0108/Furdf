import json
from pathlib import Path

import pytest

from fakes.adsk import build, core
from fakes.adsk.samples import five
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import cli, fill, pipeline, structure
from furdf.core.diag import Diagnostics
from helpers.tools import TOOL

YES = core.DialogResults.DialogYes


@pytest.fixture(autouse=True)
def _fresh_pipeline():
    pipeline.reset()
    yield
    pipeline.reset()


def _mated_scene(doc_name: str = "slide_arm.f3d") -> SceneBuilder:
    sb = SceneBuilder(doc_name)
    base = sb.place(sb.component("Base_Block", [box((120, 120, 20))]))
    turret = sb.place(sb.component("Turret_Col", [cyl(25, 60, axis="z")]), xyz=(0, 0, 20))
    slider = sb.place(sb.component("Slide_Head", [box((30, 30, 25))]), xyz=(25, 0, 60))
    sb.add_joint("waist_yaw", "revolute", base, turret, origin_mm=(0, 0, 20), axis=(0, 0, 1), limits=(-120, 120))
    sb.add_joint("reach_slide", "slider", turret, slider, origin_mm=(25, 0, 60), axis=(1, 0, 0), limits=(0, 45))
    return sb


def test_constants_defined_in_fill_and_cli():
    assert fill.DRAFT_TOML == "fusion_draft.toml"
    assert cli.DRAFT_TOML == "fusion_draft.toml"


def test_cli_find_config_draft_vs_real_priority(tmp_path, capsys):
    work = tmp_path / "work"
    sb = _mated_scene("bench_bot.f3d")
    st = sb.build()
    sb.write_cache(work / "cache")
    structure.save(st, work / "cache" / "structure.json")

    # 0) 只有排除文件时：找不到配置，报 E702
    (work / "calib.toml").write_text("", encoding="utf-8")
    (work / "config_template.toml").write_text('[robot]\nname = "tmpl"\n', encoding="utf-8")
    d0 = Diagnostics()
    assert cli.find_config(None, str(work), d0) is None
    assert d0.codes() == ["E702"]

    # 1) 只有 fusion_draft.toml（外加 calib.toml / config_template.toml）时：干净命中 fusion_draft.toml，可直接 check / build
    fill.write_materials(work, st, TOOL)
    draft_path = work / "fusion_draft.toml"
    assert draft_path.is_file()

    d1 = Diagnostics()
    found_draft = cli.find_config(None, str(work), d1)
    assert found_draft == draft_path and not d1.has_errors
    assert cli.main(["check", "--work", str(work)]) == 0
    capsys.readouterr()

    # 2) 同时存在 my_robot.toml 和 fusion_draft.toml 时：优先选 my_robot.toml，绝不报 E702
    real_cfg = work / "my_robot.toml"
    real_cfg.write_text(draft_path.read_text(encoding="utf-8").replace('name = "bench_bot"', 'name = "my_robot"', 1), encoding="utf-8")
    d2 = Diagnostics()
    found_real = cli.find_config(None, str(work), d2)
    assert found_real == real_cfg and not d2.has_errors
    assert cli.main(["check", "--work", str(work)]) == 0
    assert cli.main(["build", "--work", str(work), "--until", "mjcf"]) == 0
    assert (work / "my_robot.urdf").is_file() and (work / "my_robot.xml").is_file()
    capsys.readouterr()

    # 3) 就算旧的 cache/rerun.json 里曾记过 fusion_draft.toml，只要正式配置出现，也优先用正式配置
    (work / "cache" / "rerun.json").write_text(
        json.dumps({"tool_dir": str(TOOL), "config": "fusion_draft.toml", "blender": None}),
        encoding="utf-8",
    )
    d3 = Diagnostics()
    assert cli.find_config(None, str(work), d3) == real_cfg and not d3.has_errors
    (work / "cache" / "rerun.json").unlink()

    # 4) 两份正式配置 + fusion_draft.toml 时：报 E702，且候选列表只列正式配置，不列 fusion_draft.toml
    second_cfg = work / "other_robot.toml"
    second_cfg.write_text(real_cfg.read_text(encoding="utf-8"), encoding="utf-8")
    d4 = Diagnostics()
    assert cli.find_config(None, str(work), d4) is None
    assert d4.codes() == ["E702"]
    assert d4.items[0].candidates == ("my_robot.toml", "other_robot.toml")


def test_fill_only_config_axes_draft_fallback_and_real_priority(tmp_path):
    sb = SceneBuilder("twin_pods.f3d")
    pod = sb.component("Pod", [cyl(20, 15, axis="y")])
    p1 = sb.place(pod, xyz=(0, 50, 0), index=1)
    p2 = sb.place(pod, xyz=(0, -50, 0), index=2)
    sb.add_joint("tie", "rigid", p1, p2)
    st = sb.build()

    work = tmp_path / "axes"
    work.mkdir()
    fill.write_materials(work, st, TOOL)
    draft_path = work / "fusion_draft.toml"
    assert draft_path.is_file()

    # 1) 只有 fusion_draft.toml 时：回退读取 fusion_draft.toml 的 front / up
    draft_neg_y = draft_path.read_text(encoding="utf-8").replace('front = "+X"', 'front = "-Y"', 1)
    draft_path.write_text(draft_neg_y, encoding="utf-8")
    assert fill._only_config_axes(work) == ((0.0, -1.0, 0.0), (0.0, 0.0, 1.0))

    # 2) 加入正式配置 my_robot.toml（front = "+Y"）后：忽略 fusion_draft.toml（哪怕它写了 -Y 或重生成为 +X），读正式配置
    real_path = work / "my_robot.toml"
    real_path.write_text(draft_neg_y.replace('front = "-Y"', 'front = "+Y"', 1), encoding="utf-8")
    assert fill._only_config_axes(work) == ((0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
    fill.write_materials(work, st, TOOL)
    pod_lines = [ln for ln in (work / "structure.txt").read_text(encoding="utf-8").splitlines() if ln.startswith("  Pod:")]
    assert [ln.split(")")[1].strip() for ln in pod_lines] == ["前", "后"]

    # 3) 正式配置有错时：不退回读 fusion_draft.toml，而是返回 (None, None)
    real_path.write_text('[robot]\nname = "bad"\nfront = "NOPE"\nup = "+Z"\n', encoding="utf-8")
    assert fill._only_config_axes(work) == (None, None)

    # 4) 两份有效正式配置并存时：返回 (None, None)
    real_path.write_text(draft_neg_y.replace('front = "-Y"', 'front = "+Y"', 1), encoding="utf-8")
    (work / "second.toml").write_text(real_path.read_text(encoding="utf-8"), encoding="utf-8")
    assert fill._only_config_axes(work) == (None, None)


@pytest.mark.parametrize(
    ("doc_name", "expected_toml"),
    [
        ("calib.f3d", "calib_robot.toml"),
        ("config_template.f3d", "config_template_robot.toml"),
        ("fusion_draft.f3d", "fusion_draft_robot.toml"),
    ],
)
def test_oneclick_reserved_robot_names_use_robot_suffix(fusion_env, doc_name, expected_toml):
    env = fusion_env
    design = build.design_from_dict(_mated_scene(doc_name).to_dict())
    env.statuses = [{"state": "ok", "summary": f"构建成功：{expected_toml}"}]
    shown = env.run(design, core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)]))

    promoted = env.work / expected_toml
    assert promoted.is_file()
    assert f"构建成功：{expected_toml}" in shown
    rerun = json.loads((env.work / "cache" / "rerun.json").read_text(encoding="utf-8"))
    assert rerun["config"] == expected_toml
    assert env.launched == [(Path("/fake/blender"), TOOL, env.work, ["build", "--config", str(promoted)])]

    d = Diagnostics()
    assert cli.find_config(None, str(env.work), d) == promoted and not d.has_errors


def test_oneclick_reused_structure_cache_without_draft_generates_and_promotes(fusion_env):
    env = fusion_env
    d = _mated_scene("cached_bot.f3d").to_dict()
    (env.work / "cache").mkdir(parents=True, exist_ok=True)
    structure.write_json(d, env.work / "cache" / "structure.json")
    assert not (env.work / "fusion_draft.toml").exists()

    design = build.design_from_dict(d)
    env.statuses = [{"state": "ok", "summary": "复用缓存一键完成"}]
    shown = env.run(design, core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)]))

    promoted = env.work / "cached_bot.toml"
    run_rec = json.loads((env.work / "cache" / "fusion_run.json").read_text(encoding="utf-8"))
    assert run_rec["scanned"] is False and run_rec["outcome"] == "ok"
    assert (env.work / "fusion_draft.toml").is_file() and promoted.is_file()
    assert "复用缓存一键完成" in shown
    assert env.launched == [(Path("/fake/blender"), TOOL, env.work, ["build", "--config", str(promoted)])]


def test_oneclick_never_clobbers_renamed_or_broken_user_config(fusion_env):
    env = fusion_env
    design = build.design_from_dict(_mated_scene("arm_rig.f3d").to_dict())
    env.statuses = [{"state": "ok", "summary": "首次完成"}]
    env.run(design, core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)]))

    orig = env.work / "arm_rig.toml"
    assert orig.is_file()

    # A) 用户把 arm_rig.toml 重命名成 custom_rig.toml 并做了修改：再次一键导出直接沿用 custom_rig.toml，绝不重生 arm_rig.toml
    renamed = env.work / "custom_rig.toml"
    custom_text = "# 自定义重命名配置\n" + orig.read_text(encoding="utf-8")
    orig.rename(renamed)
    renamed.write_text(custom_text, encoding="utf-8")

    env.launched.clear()
    env.statuses = [{"state": "ok", "summary": "沿用重命名配置"}]
    shown = env.run(design, core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)]))
    assert "沿用重命名配置" in shown
    assert not orig.exists()
    assert renamed.read_text(encoding="utf-8") == custom_text
    assert env.launched == [(Path("/fake/blender"), TOOL, env.work, ["build", "--config", str(renamed)])]

    # B) 用户改坏了 TOML 语法（哪怕同时删了 rerun.json）：报 config_error（E102），绝不覆盖用户文件
    broken_syntax = "# 用户正在改的半截文件\n[robot\n"
    renamed.write_text(broken_syntax, encoding="utf-8")
    (env.work / "cache" / "rerun.json").unlink()
    env.launched.clear()
    shown_err = env.run(design, core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)]))
    assert "E102" in shown_err
    assert renamed.read_text(encoding="utf-8") == broken_syntax
    assert not orig.exists() and env.launched == []
    assert json.loads((env.work / "cache" / "fusion_run.json").read_text(encoding="utf-8"))["outcome"] == "config_error"

    # C) 用户文件语法合法但漏写 [robot] 表且名同默认 arm_rig.toml（无 rerun.json）：报 E110，绝不覆盖也绝不另建 arm_rig_robot.toml
    renamed.unlink()
    missing_robot_tbl = '# 用户漏了 [robot] 表\n[base]\nlink = "base_block"\n'
    orig.write_text(missing_robot_tbl, encoding="utf-8")
    shown_e110 = env.run(design, core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)]))
    assert "E110" in shown_e110
    assert orig.read_text(encoding="utf-8") == missing_robot_tbl
    assert not (env.work / "arm_rig_robot.toml").exists() and env.launched == []
    assert json.loads((env.work / "cache" / "fusion_run.json").read_text(encoding="utf-8"))["outcome"] == "config_error"


def test_oneclick_assembly_without_joints_finishes_exported_as_before(fusion_env):
    env = fusion_env
    design = build.design_from_dict(five())
    shown = env.run(design, core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)]))

    assert "网格已导好" in shown and "双击 rerun" in shown
    assert not (env.work / "fusion_draft.toml").exists()
    assert sorted(p.name for p in env.work.glob("*.toml")) == ["config_template.toml"]
    assert json.loads((env.work / "cache" / "rerun.json").read_text(encoding="utf-8"))["config"] is None
    assert env.launched == []
    assert json.loads((env.work / "cache" / "fusion_run.json").read_text(encoding="utf-8"))["outcome"] == "exported"


def test_oneclick_assembly_with_only_rigid_group_promotes_and_builds(fusion_env):
    env = fusion_env
    sb = SceneBuilder("welded_pod.f3d")
    a = sb.place(sb.component("Plate", [box((100, 100, 10))]))
    b = sb.place(sb.component("Cover", [box((80, 80, 30))]), xyz=(0, 0, 10))
    sb.add_rigid_group("hull_group", [a, b], include_children=True)

    design = build.design_from_dict(sb.to_dict())
    env.statuses = [{"state": "ok", "summary": "单刚体构建完成"}]
    shown = env.run(design, core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)]))

    promoted = env.work / "welded_pod.toml"
    assert promoted.is_file() and "单刚体构建完成" in shown
    assert env.launched == [(Path("/fake/blender"), TOOL, env.work, ["build", "--config", str(promoted)])]
    assert json.loads((env.work / "cache" / "fusion_run.json").read_text(encoding="utf-8"))["outcome"] == "ok"

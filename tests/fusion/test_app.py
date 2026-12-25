import json
import os
from pathlib import Path

import pytest
from fakes.adsk import build, core
from fakes.adsk.samples import five
from fakes.scenes import library
from fakes.scenes.builder import SceneBuilder, box
from furdf.core import structure

YES, NO = core.DialogResults.DialogYes, core.DialogResults.DialogNo
TOOL = Path(__file__).resolve().parents[2] / "Furdf"


def load(env, rel):
    return json.loads((env.work / rel).read_text(encoding="utf-8"))


def arm(env):
    s, cfg, truth = library.arm3()
    (env.work / "arm.toml").write_text(cfg, encoding="utf-8")
    return build.design_from_dict(structure.dumps(s)), env.work / "arm.toml", truth


def export_ui(cfg, **kw):
    return core.UserInterface(answers=[YES], files=[str(cfg)], **kw)


def test_precheck_does_not_block_resuming_a_crashed_export(fusion_env):       # Review Focus 1
    design, cfg, _ = arm(fusion_env); design.fake.crash_on = 2
    with pytest.raises(build.FakeCrash):
        fusion_env.run(design, export_ui(cfg))
    assert fusion_env.app.documents.count == 1                                 # 崩了，临时文档也已关
    assert load(fusion_env, "cache/meshes/export.json")["complete"] is False
    design.fake.crash_on = None; design.fake.calls.clear()
    fusion_env.statuses = [{"state": "ok", "summary": "好了"}]
    shown = fusion_env.run(design, export_ui(cfg))
    assert "好了" in shown and "E707" not in shown and len(fusion_env.launched) == 1
    total = sum(len(c["bodies"]) for c in load(fusion_env, "cache/structure.json")["components"].values())
    assert len(design.fake.calls) == total - 1 and load(fusion_env, "cache/meshes/export.json")["complete"] is True
    assert fusion_env.app.documents.count == 1                                 # 续传完，临时文档同样已关


def test_no_design(fusion_env):
    ui = core.UserInterface()
    shown = fusion_env.run(None, ui)
    assert len(ui.boxes) == 1 and "当前没有打开的设计" in shown


def test_materials_mode(fusion_env, monkeypatch):
    env = fusion_env
    design = build.design_from_dict(five())
    ui = core.UserInterface(answers=[NO], folders=[str(env.work)])
    shown = env.run(design, ui)
    for rel in ("cache/structure.json", "structure.txt", "prompt.md", "furdf_format.md", "config_template.toml", "rerun.command",
                "rerun.bat", "cache/rerun.json", "cache/rerun_boot.py"):
        assert (env.work / rel).exists(), rel
    assert not (env.work / "cache" / "meshes").exists() and design.fake.calls == [] and env.launched == []
    assert "structure.txt" in shown and shown == (env.work / "cache" / "fusion_last.txt").read_text(encoding="utf-8")
    run = load(env, "cache/fusion_run.json")
    assert (run["format"], run["mode"], run["outcome"], run["scanned"]) == ("furdf.fusion_run", "materials", "materials", True)
    assert (run["doc_modified_before"], run["doc_modified_after"], run["instances"], run["components"], run["bodies"]) == (False, False, 7, 4, 5)
    assert isinstance(run["phys_s"], float) and run["phys_s"] >= 0.0
    raw = (env.work / "cache" / "structure.json").read_text(encoding="utf-8")                  # R15：不缩进写，和 structure.save 一样
    assert "\n" not in raw and raw == json.dumps(json.loads(raw), ensure_ascii=False, separators=(",", ":"))
    from furdf.fusion import app                                                                # 之后某一步出了 Python 错误：弹窗有调用栈，运行记录写 crash
    def boom(*a, **k): raise RuntimeError("磁盘炸了")
    monkeypatch.setattr(app.fill, "write_materials", boom)
    shown = env.run(design, core.UserInterface(answers=[NO], folders=[str(env.work)]))
    assert "Traceback" in shown and "磁盘炸了" in shown
    assert load(env, "cache/fusion_run.json")["outcome"] == "crash"


def test_the_chosen_folder_is_where_the_next_picker_opens(fusion_env):
    env = fusion_env
    env.run(build.design_from_dict(five()), core.UserInterface(answers=[NO], folders=[str(env.work)]))
    ui = core.UserInterface(answers=[YES], files=[None], folders=[None])                       # 下一次：不选配置，也不选工作文件夹，只看两个对话框从哪打开
    env.run(build.design_from_dict(five()), ui)
    assert [d.initialDirectory for d in ui.dialogs] == [str(env.work)] * 2


def test_export_without_config_exports_meshes_and_materials(fusion_env):
    env = fusion_env
    d = five()
    design = build.design_from_dict(d)
    k3 = next(c for c in d["components"].values() if c["key"] == "k3")["bodies"][0]["name"]
    ui = core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)])
    shown = env.run(design, ui)
    assert load(env, "cache/meshes/export.json")["complete"] and len(design.fake.calls) == 4
    assert (env.work / "structure.txt").exists() and env.launched == []
    assert "隐藏实体 1 个未导出" in shown and k3 in shown and "失败" not in shown
    assert env.app.documents.count == 1
    run = load(env, "cache/fusion_run.json")
    assert run["export"] == {"exported": 4, "skipped": 0, "failed": [], "hidden": [{"key": "k3", "body": 0, "name": k3}], "complete": True}
    assert run["outcome"] == "exported"


def test_export_with_config_launches_blender_and_shows_summary(fusion_env, monkeypatch):
    env = fusion_env
    design, cfg, _ = arm(env)
    env.statuses = [{"state": "running", "step": "mesh", "done": 1, "total": 8, "message": "减面"},
                    {"state": "ok", "step": "report", "done": 8, "total": 8, "summary": "全部完成：arm.urdf"}]
    shown = env.run(design, export_ui(cfg))
    assert "全部完成：arm.urdf" in shown
    assert env.launched == [(Path("/fake/blender"), TOOL, env.work, ["build", "--config", str(cfg)])]
    assert load(env, "cache/meshes/export.json")["complete"]
    assert load(env, "cache/rerun.json")["config"] == "arm.toml"
    assert load(env, "cache/fusion_run.json")["outcome"] == "ok"
    # R20：读不到一次状态（比如和写入方的替换撞上）不算失联，按上一次读到的心跳判断
    from furdf.core import launcher
    env.statuses = [{"state": "running", "done": 1, "total": 8, "message": "减面"}, {"state": "running", "done": 2, "total": 8},
                    {"state": "ok", "summary": "再来一遍：全部完成"}]
    real, reads = launcher.read_status, []

    def flaky(build_dir):
        reads.append(1)
        return None if len(reads) == 3 else real(build_dir)

    monkeypatch.setattr(launcher, "read_status", flaky)
    shown = env.run(design, export_ui(cfg))
    assert "再来一遍：全部完成" in shown and len(reads) >= 4
    assert load(env, "cache/fusion_run.json")["outcome"] == "ok"


def test_error_shows_summary_then_error(fusion_env):
    env = fusion_env
    design, cfg, _ = arm(env)
    env.statuses = [{"state": "error", "summary": "arm3：没通过", "error": "E710 …"}]
    ui = export_ui(cfg)
    env.run(design, ui)
    assert "arm3：没通过" in ui.boxes[-2]["text"] and "E710" in ui.boxes[-1]["text"]
    assert load(env, "cache/fusion_run.json")["outcome"] == "error"


def test_config_errors_stop_before_scanning(fusion_env):
    env = fusion_env
    design, cfg, _ = arm(env)
    cfg.write_text("[robot\n", encoding="utf-8")
    shown = env.run(design, export_ui(cfg))
    assert "E102" in shown
    assert design.fake.face_reads == {} and design.fake.calls == [] and env.launched == []
    assert load(env, "cache/fusion_run.json")["outcome"] == "config_error"


def test_resolve_errors_stop_before_the_long_export(fusion_env):
    env = fusion_env
    design, cfg, _ = arm(env)
    import tomllib
    base = tomllib.loads(cfg.read_text(encoding="utf-8"))["base"]["link"]
    with open(cfg, "a", encoding="utf-8") as f:
        f.write(f'\n[[sensor]]\nname = "ghost_link"\nparent = "{base}"\npart = "不存在的零件"\n'
                'origin = { feature = "part_origin" }\naxes = { x = "front", z = "up" }\n')
    shown = env.run(design, export_ui(cfg))
    assert "E201" in shown and "ghost_link" in shown
    assert design.fake.calls == [] and env.launched == []
    assert load(env, "cache/fusion_run.json")["outcome"] == "config_error"


def test_cancel_while_waiting_leaves_blender_running(fusion_env, monkeypatch):
    env = fusion_env
    design, cfg, _ = arm(env)
    env.statuses = [{"state": "running", "message": "减面"}] * 50
    monkeypatch.setattr(os, "kill", lambda *a: pytest.fail("不许杀 Blender"))
    shown = env.run(design, export_ui(cfg, cancel_when=lambda pd: "Blender" in pd.title and pd.sets >= 2))
    assert "后台" in shown and "report.md" in shown
    assert len(env.statuses) > 40
    assert load(env, "cache/fusion_run.json")["outcome"] == "wait_cancelled"


def test_lost_heartbeat(fusion_env):
    env = fusion_env
    design, cfg, _ = arm(env)
    shown = env.run(design, export_ui(cfg))
    assert "30 秒" in shown and "blender.log" in shown
    assert env.clock[0] == 1030.5
    assert load(env, "cache/fusion_run.json")["outcome"] == "lost"


def test_blender_not_found(fusion_env):
    env = fusion_env
    design, cfg, _ = arm(env)
    env.blender = (None, ["/a/blender", "PATH: blender"])
    shown = env.run(design, export_ui(cfg))
    assert "E706" in shown and "/a/blender" in shown and "rerun" in shown
    assert env.launched == [] and load(env, "cache/meshes/export.json")["complete"]
    assert load(env, "cache/fusion_run.json")["outcome"] == "no_blender"


def test_warmup_failure_shows_chinese_error(fusion_env):
    env = fusion_env
    design, cfg, _ = arm(env)
    design.fake.stl_ignore_deviation = True
    shown = env.run(design, export_ui(cfg))
    assert "没按要求的精度出网格" in shown and "重启 Fusion" in shown and "Traceback" not in shown
    assert design.fake.calls == [] and len(design.fake.warmup_calls) == 2
    assert env.launched == [] and env.app.documents.count == 1
    run = load(env, "cache/fusion_run.json")
    assert run["outcome"] == "export_error" and run["export"] is None


def test_second_run_skips_scan_and_export_unless_dirty(fusion_env):
    env = fusion_env
    design, cfg, _ = arm(env)
    env.statuses = [{"state": "ok", "summary": "一"}]
    env.run(design, export_ui(cfg))
    reads, n = dict(design.fake.face_reads), len(design.fake.calls)
    env.statuses = [{"state": "ok", "summary": "二"}]
    shown = env.run(design, export_ui(cfg))
    assert "二" in shown and design.fake.face_reads == reads and len(design.fake.calls) == n
    d3 = build.design_from_dict(load(env, "cache/structure.json"), dirty=True)
    env.statuses = [{"state": "ok", "summary": "三"}]
    env.run(d3, export_ui(cfg))
    assert d3.fake.face_reads != {} and d3.fake.calls == [] and len(env.launched) == 3


def test_materials_mode_writes_materials_only_once(fusion_env, monkeypatch):
    from furdf.core import fill

    env = fusion_env
    mat_dir = env.work / "mat"
    exp_dir = env.work / "exp"
    mat_dir.mkdir()
    exp_dir.mkdir()
    real = fill.write_materials
    calls = []

    def spy(*a, **kw):
        calls.append(1)
        return real(*a, **kw)

    monkeypatch.setattr(fill, "write_materials", spy)
    env.run(build.design_from_dict(five()), core.UserInterface(answers=[NO], folders=[str(mat_dir)]))
    assert len(calls) == 1

    calls.clear()
    env.run(build.design_from_dict(five()), core.UserInterface(answers=[YES], files=[None], folders=[str(exp_dir)]))
    assert len(calls) == 1


def _mated_arm_dict(doc_name: str = "desk_arm.f3d") -> dict:
    sb = SceneBuilder(doc_name)
    base = sb.place(sb.component("Base", [box((120, 120, 20))]))
    link1 = sb.place(sb.component("Upper_Arm", [box((25, 25, 80))]), xyz=(0, 0, 20))
    link2 = sb.place(sb.component("Fore_Arm", [box((20, 20, 70))]), xyz=(0, 0, 100))
    sb.add_joint("shoulder", "revolute", base, link1, origin_mm=(0, 0, 20), axis=(0, 0, 1), limits=(-150, 150))
    sb.add_joint("elbow", "revolute", link1, link2, origin_mm=(0, 0, 100), axis=(0, 1, 0), limits=(-90, 90))
    return sb.to_dict()


def test_oneclick_export_with_fusion_joints_promotes_config_and_launches_blender(fusion_env):
    env = fusion_env
    design = build.design_from_dict(_mated_arm_dict())
    env.statuses = [{"state": "ok", "summary": "一键完成：desk_arm.urdf"}]
    ui = core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)])
    shown = env.run(design, ui)

    promoted = env.work / "desk_arm.toml"
    assert promoted.is_file() and (env.work / "fusion_draft.toml").is_file()
    assert "一键完成：desk_arm.urdf" in shown
    assert load(env, "cache/meshes/export.json")["complete"] is True
    assert len(design.fake.calls) == 3
    assert load(env, "cache/rerun.json")["config"] == "desk_arm.toml"
    assert env.launched == [(Path("/fake/blender"), TOOL, env.work, ["build", "--config", str(promoted)])]
    assert load(env, "cache/fusion_run.json")["outcome"] == "ok"


def test_oneclick_second_export_reuses_customized_config_never_clobbers(fusion_env):
    env = fusion_env
    d = _mated_arm_dict()
    design = build.design_from_dict(d)
    env.statuses = [{"state": "ok", "summary": "第一次完成"}]
    env.run(design, core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)]))

    promoted = env.work / "desk_arm.toml"
    custom = (
        "# 用户手工调优后的正式配置\n"
        + promoted.read_text(encoding="utf-8")
        .replace('front = "+X"', 'front = "-Y"', 1)
        .replace('name = "shoulder"\n', 'name = "shoulder"\ndamping = 0.25\n', 1)
    )
    assert "# 用户手工调优后的正式配置" in custom and 'front = "-Y"' in custom and "damping = 0.25" in custom
    promoted.write_text(custom, encoding="utf-8")

    # 第二次（缓存未脏）与第三次（设计 dirty 强制重扫并重写 fusion_draft.toml）：都不许覆盖用户的 desk_arm.toml
    env.statuses = [{"state": "ok", "summary": "第二次完成"}]
    shown2 = env.run(design, core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)]))
    assert "第二次完成" in shown2
    assert promoted.read_text(encoding="utf-8") == custom

    dirty_design = build.design_from_dict(d, dirty=True)
    env.statuses = [{"state": "ok", "summary": "第三次完成"}]
    shown3 = env.run(dirty_design, core.UserInterface(answers=[YES], files=[None], folders=[str(env.work)]))
    assert "第三次完成" in shown3
    assert promoted.read_text(encoding="utf-8") == custom
    assert 'front = "+X"' in (env.work / "fusion_draft.toml").read_text(encoding="utf-8")
    assert len(env.launched) == 3
    assert all(call[3] == ["build", "--config", str(promoted)] for call in env.launched)

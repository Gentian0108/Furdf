import json
import os
from pathlib import Path
import time
import pytest
import xml.etree.ElementTree as ET
import furdf
from fakes.scenes import library
from furdf.core import model, pipeline
from furdf.core.diag import Diagnostics
from furdf.core.pipeline import Step
from helpers.build import write_motor

TOOL = Path(furdf.__file__).resolve().parents[1]

@pytest.fixture
def ctx(tmp_path):
    pipeline.reset()
    (tmp_path / "robot.toml").write_text('[robot]\nname = "t"\nfront = "+X"\nup = "+Z"\noutput = "out"\n', encoding="utf-8")
    yield pipeline.make_context(tmp_path / "robot.toml", tmp_path / "tool", in_blender=False)
    pipeline.reset()

def fake(name, log, ctx, needs_blender=False, fail=False):
    src = ctx.work_dir / f"{name}.in"; src.write_text("1", encoding="utf-8"); out = ctx.output_dir / f"{name}.out"
    def run(c):
        log.append(name)
        if fail: c.diags.error("E702", "", "故意失败"); return
        out.parent.mkdir(parents=True, exist_ok=True); out.write_text("x", encoding="utf-8")
    pipeline.register(Step(name, run, lambda c: [src, "v1"], needs_blender, outputs=lambda c: [out]))
    return src, out

def stamps(ctx): return json.loads((ctx.build_dir / "stamps.json").read_text(encoding="utf-8"))

def test_context_paths(ctx, tmp_path):
    assert (ctx.work_dir, ctx.cache_dir, ctx.build_dir, ctx.output_dir) == (tmp_path, tmp_path / "cache", tmp_path / "cache" / "build", tmp_path / "out")
    assert ctx.in_blender is False and ctx.diags.codes() == []

def test_order_skip_rerun(ctx, monkeypatch):
    log = []; io = {n: fake(n, log, ctx) for n in ("urdf", "plan", "model")}  # 登记顺序是乱的
    assert pipeline.run_pipeline(ctx) and log == ["plan", "model", "urdf"]
    assert ctx.diags.codes() == ["I703"] * 10 and not (ctx.build_dir / "lock").exists()  # 其余 10 步没登记
    assert sorted(stamps(ctx)) == ["model", "plan", "urdf"] and len(stamps(ctx)["plan"]["inputs"]) == 40
    log.clear(); assert pipeline.run_pipeline(ctx) and log == []  # 输入没变：全部跳过
    io["model"][0].write_text("2", encoding="utf-8")
    assert pipeline.run_pipeline(ctx) and log == ["model"]  # 只重跑输入变了的那一步
    log.clear(); io["urdf"][1].unlink()  # Review Focus 4：成品被删了，输入没变
    assert pipeline.run_pipeline(ctx) and log == ["urdf"] and io["urdf"][1].exists()
    log.clear(); assert pipeline.run_pipeline(ctx, force=True) and log == ["plan", "model", "urdf"]
    log.clear(); assert pipeline.run_pipeline(ctx, until="plan", force=True) and log == ["plan"]
    log.clear(); assert pipeline.run_pipeline(ctx) and log == []  # 版本号进每一步的指纹：换版本后非 plan 的步骤也要重跑
    monkeypatch.setattr(furdf, "__version__", "0.0.0-other")
    assert pipeline.run_pipeline(ctx) and log == ["plan", "model", "urdf"]

def test_a_skipped_step_says_again_what_it_said_when_it_ran(ctx):
    log = []; fake("model", log, ctx); src = ctx.work_dir / "plan.in"; src.write_text("1", encoding="utf-8")
    def run(c):
        log.append("plan"); c.diags.warn("W201", "mass[#1].parts[0]", "没命中", "检查名字", ["舵机"]); c.diags.info("I704", "", "没有网格")
    pipeline.register(Step("plan", run, lambda c: [src])); mine = lambda: [i for i in ctx.diags.items if i.code != "I703"]
    assert pipeline.run_pipeline(ctx) and log == ["plan", "model"]; first = mine()
    for _ in range(2):                                                                             # 跳过一次、两次都一样
        ctx.diags = Diagnostics(); log.clear()
        assert pipeline.run_pipeline(ctx) and log == [] and mine() == first and [i.code for i in first] == ["W201", "I704"]
    ctx.diags = Diagnostics(); assert pipeline.run_pipeline(ctx, force=True) and mine() == first      # 真跑的步骤不会说两遍

@pytest.mark.parametrize("bad", [None, "x", [{"level": "warning"}], [{"level": "warning", "code": "W9999", "where": "", "message": ""}]])
def test_a_stamp_without_readable_diagnostics_reruns_the_step(ctx, bad):
    log = []; fake("plan", log, ctx); assert pipeline.run_pipeline(ctx)
    old = stamps(ctx); old["plan"].pop("diagnostics"); old["plan"].update({} if bad is None else {"diagnostics": bad})      # None：旧版 Furdf 留下的戳
    (ctx.build_dir / "stamps.json").write_text(json.dumps(old), encoding="utf-8")
    assert pipeline.run_pipeline(ctx) and log == ["plan", "plan"]

def test_until_and_blender_rules(ctx):
    log = []; fake("plan", log, ctx)
    assert not pipeline.run_pipeline(ctx, until="mesh") and ctx.diags.codes() == ["E705"] and log == []  # 没登记的 Blender 步骤：什么都不跑
    with pytest.raises(ValueError): pipeline.run_pipeline(ctx, until="nope")
    fake("mesh", log, ctx, needs_blender=True); fake("model", log, ctx); ctx.diags = Diagnostics()
    assert not pipeline.run_pipeline(ctx) and log == ["plan"] and "E705" in ctx.diags.codes()  # 登记了但不在 Blender 里

def test_failed_step_stops_and_is_not_stamped(ctx):
    log = []; fake("plan", log, ctx); fake("model", log, ctx, fail=True); fake("urdf", log, ctx)
    assert not pipeline.run_pipeline(ctx) and log == ["plan", "model"] and sorted(stamps(ctx)) == ["plan"]
    assert not (ctx.build_dir / "lock").exists()
    pipeline.reset(); log = []; fake("plan", log, ctx); fake("model", log, ctx)  # 先成功一遍，model 有了戳；再强制重跑并失败：旧戳必须清掉
    assert pipeline.run_pipeline(ctx) and "model" in stamps(ctx); ctx.diags = Diagnostics()
    fake("model", log, ctx, fail=True)
    assert not pipeline.run_pipeline(ctx, force=True) and "model" not in stamps(ctx) and "plan" in stamps(ctx)
    ctx.diags = Diagnostics(); fake("model", log, ctx)  # 输入改回来也不能当没变：失败的步骤下次一定重跑
    log.clear(); assert pipeline.run_pipeline(ctx) and log == ["model"]
    pipeline.reset(); ctx.diags = Diagnostics()  # 写文件出错（OSError）：和 FurdfError 一样算失败，报 E702，lock 照样清掉
    def boom(c): raise OSError(20, "Not a directory", "/x/meshes")
    pipeline.register(Step("plan", boom, lambda c: ["v1"])); pipeline.register(Step("model", lambda c: log.append("never"), lambda c: ["v1"]))
    log.clear(); assert not pipeline.run_pipeline(ctx) and log == [] and ctx.diags.codes() == ["E702"]
    assert "写不了 /x/meshes" in ctx.diags.items[0].message and "plan" not in stamps(ctx) and not (ctx.build_dir / "lock").exists()

def test_lock(ctx):
    log = []; fake("plan", log, ctx); lock = ctx.build_dir / "lock"; ctx.build_dir.mkdir(parents=True)
    lock.write_text('{"pid": 1, "started": 0}', encoding="utf-8")  # 新鲜的 lock：有构建在跑
    assert not pipeline.run_pipeline(ctx) and ctx.diags.codes() == ["E704"] and log == []
    assert lock.read_text(encoding="utf-8") == '{"pid": 1, "started": 0}'  # 不许动别人的 lock
    old = time.time() - 31; os.utime(lock, (old, old)); ctx.diags = Diagnostics()  # 上次崩溃留下的
    assert pipeline.run_pipeline(ctx) and log == ["plan"] and not lock.exists()

def test_core_steps_registered_once(ctx):
    pipeline.register_core_steps(); pipeline.register_core_steps()
    reg = pipeline.registered()
    assert {"plan", "model", "urdf"} <= set(reg) and not any(reg[n].needs_blender for n in ("plan", "model", "urdf"))
    assert all(reg[n].outputs is not None for n in ("plan", "model", "urdf")) and set(pipeline.BLENDER_STEPS) < set(pipeline.STEP_ORDER)
    p = ctx.work_dir / "mesh_stats.json"; body = '{"format": "furdf.mesh_stats", "version": 1, "ground_lowest_mm": %s}'  # mesh_stats.json 读取器此前没有专门用例，并在这里（不新增用例函数）
    for ok, want in (("null", None), ("-16.5", -16.5), ("3", 3.0)):
        p.write_text(body % ok, encoding="utf-8"); assert pipeline._read_ground_lowest(p) == want
    for bad in ("NaN", "Infinity", "-Infinity", "true", "false", '"1"'):
        p.write_text(body % bad, encoding="utf-8")
        with pytest.raises(pipeline.FurdfError) as e: pipeline._read_ground_lowest(p)
        assert e.value.diagnostics.codes() == ["E701"], bad

def test_progress_counts_steps(ctx):
    log, calls = [], []; ctx.progress = lambda *a: calls.append(a)
    for n in ("plan", "model", "urdf"): fake(n, log, ctx)
    assert pipeline.run_pipeline(ctx, until="urdf")  # plan、mesh、model、urdf 共 4 步
    assert calls[0] == ("plan", 0, 4, "开始") and ("mesh", 2, 4, "没有登记，跳过") in calls and calls[-1] == ("urdf", 4, 4, "完成")

def test_report_runs_after_a_failed_step(ctx):
    seen = []; pipeline.register_core_steps(); pipeline.register(Step("report", lambda c: seen.append(c.failed_step), lambda c: []))  # 同名后登记的替换先登记的（§9.17）：计划 5 的真 report 也被它替换
    ctx.config_path.write_text("[robot\n", encoding="utf-8")  # 配置写坏：plan 步骤出错
    assert not pipeline.run_pipeline(ctx) and seen == ["plan"]  # 出错后补跑 report，不看指纹
    seen.clear(); assert not pipeline.run_pipeline(ctx, until="plan", force=True) and seen == []  # report 不在范围内：不跑

def test_run_hooks_called_once_per_run(ctx):
    log, calls = [], []; fake("plan", log, ctx); hook = lambda: calls.append(1)
    pipeline.add_run_hook(hook); pipeline.add_run_hook(hook)  # 同一个函数只登记一次
    assert pipeline.run_pipeline(ctx) and pipeline.run_pipeline(ctx) and calls == [1, 1]  # 每次运行调一次（跳过步骤也调）
    pipeline.reset(); assert pipeline.run_pipeline(ctx) and calls == [1, 1]  # reset 也清空钩子


EXTRA_OK = '<!-- 我的插件 -->\n<gazebo reference="arm_link"><mu1>0.3</mu1></gazebo>\n<gazebo><plugin name="x" filename="x.so"/></gazebo>\n'

def test_extra_xml_several_elements_and_comments_pass(tmp_path):       # Review Focus 1
    p = tmp_path / "extra.xml"; p.write_text(EXTRA_OK, encoding="utf-8"); d = Diagnostics()
    assert pipeline.read_extra_xml(p, d) == EXTRA_OK and not d.has_errors

def test_extra_xml_with_declaration_is_e802_with_hint(tmp_path):
    p = tmp_path / "extra.xml"; p.write_text('<?xml version="1.0"?>\n' + EXTRA_OK, encoding="utf-8"); d = Diagnostics()
    assert pipeline.read_extra_xml(p, d) is None and d.codes() == ["E802"] and "<?xml" in d.items[0].hint

def test_extra_xml_declaration_hint_only_for_a_real_declaration(tmp_path):     # 注释里提到 <?xml 不算
    p = tmp_path / "extra.xml"; p.write_text('<!-- 不要写 <?xml 声明 -->\n<a><b></a>\n', encoding="utf-8"); d = Diagnostics()
    assert pipeline.read_extra_xml(p, d) is None and d.codes() == ["E802"] and "<?xml" not in d.items[0].hint
    p.write_text('\ufeff  \n<?xml version="1.0"?>\n<a/>', encoding="utf-8"); d = Diagnostics()
    assert pipeline.read_extra_xml(p, d) is None and "<?xml" in d.items[0].hint

def test_extra_xml_whole_robot_is_e802(tmp_path):
    p = tmp_path / "extra.xml"; p.write_text('<robot name="x"><link name="a"/></robot>', encoding="utf-8"); d = Diagnostics()
    assert pipeline.read_extra_xml(p, d) is None and d.codes() == ["E802"] and "不要再包一层 <robot>" in d.items[0].hint
    p.write_text('<link name="a"/>\n<joint name="j" type="fixed"><parent link="a"/><child link="b"/></joint>', encoding="utf-8"); d = Diagnostics()
    assert pipeline.read_extra_xml(p, d) is not None and not d.has_errors      # link / joint 照旧可以

def test_extra_xml_unclosed_element_line_is_clamped_to_the_last_line(tmp_path):
    p = tmp_path / "extra.xml"; p.write_text("<a>\n<b/>\n", encoding="utf-8"); d = Diagnostics()
    assert pipeline.read_extra_xml(p, d) is None and "第 2 行" in d.items[0].message
    p.write_text("<a>", encoding="utf-8"); d = Diagnostics()
    assert pipeline.read_extra_xml(p, d) is None and "第 1 行" in d.items[0].message

@pytest.mark.parametrize("content, code", [(None, "E702"), (b"\xff\xfe<a/>", "E802"), ("<a><b></a>", "E802")])
def test_extra_xml_errors(tmp_path, content, code):
    p = tmp_path / "extra.xml"
    if content is not None:
        p.write_bytes(content if isinstance(content, bytes) else content.encode("utf-8"))
    d = Diagnostics(); assert pipeline.read_extra_xml(p, d) is None and d.codes() == [code]

def test_editing_extra_xml_reruns_the_plan_step(tmp_path):             # Review Focus 2
    cfg_path = library.write_work("arm3", tmp_path)
    cfg_path.write_text(cfg_path.read_text(encoding="utf-8").replace("[robot]\n", '[robot]\nextra_xml = "extra.xml"\n', 1), encoding="utf-8")
    (tmp_path / "extra.xml").write_text("<gazebo/>", encoding="utf-8")
    def make_ctx(p):
        pipeline.reset(); pipeline.register_core_steps()
        return pipeline.make_context(p, TOOL, False)
    ctx = make_ctx(cfg_path)
    assert pipeline.run_pipeline(ctx, until="plan")
    assert model.load_plan(ctx.build_dir / "plan.json").extra_xml == "<gazebo/>"
    (tmp_path / "extra.xml").write_text('<gazebo reference="x"/>', encoding="utf-8")
    ctx = make_ctx(cfg_path); assert pipeline.run_pipeline(ctx, until="plan")
    assert model.load_plan(ctx.build_dir / "plan.json").extra_xml == '<gazebo reference="x"/>'
    (tmp_path / "extra.xml").write_text("<坏", encoding="utf-8")
    ctx = make_ctx(cfg_path); assert not pipeline.run_pipeline(ctx, until="plan") and "E802" in ctx.diags.codes()
    pipeline.reset()


def test_relative_extra_xml_resolves_against_the_config_folder_not_the_cwd(tmp_path, monkeypatch):
    work = tmp_path / "work"; work.mkdir(); elsewhere = tmp_path / "elsewhere"; elsewhere.mkdir()
    cfg_path = library.write_work("arm3", work)
    cfg_path.write_text(cfg_path.read_text(encoding="utf-8").replace("[robot]\n", '[robot]\nextra_xml = "extra.xml"\n', 1), encoding="utf-8")
    (work / "extra.xml").write_text("<gazebo/>", encoding="utf-8")
    monkeypatch.chdir(elsewhere)
    pipeline.reset(); pipeline.register_core_steps()
    ctx = pipeline.make_context(cfg_path, TOOL, False)
    assert pipeline.run_pipeline(ctx, until="plan") and model.load_plan(ctx.build_dir / "plan.json").extra_xml == "<gazebo/>"
    pipeline.reset()


def test_collision_off_still_pastes_extra_xml_without_gazebo_blocks(tmp_path):
    cfg_path = library.write_work("arm3", tmp_path)
    cfg_path.write_text(cfg_path.read_text(encoding="utf-8").replace("[robot]\n", '[robot]\ncollision = false\nextra_xml = "extra.xml"\n', 1), encoding="utf-8")
    (tmp_path / "extra.xml").write_text('<gazebo reference="mine"><mu1>0.3</mu1></gazebo>', encoding="utf-8")
    pipeline.reset(); pipeline.register_core_steps()
    ctx = pipeline.make_context(cfg_path, TOOL, False)
    assert pipeline.run_pipeline(ctx, until="urdf"), ctx.diags.format_text()
    text = next(ctx.output_dir.glob("*.urdf")).read_text(encoding="utf-8")
    assert text.count("<gazebo") == 1 and '<gazebo reference="mine">' in text and "<collision>" not in text
    pipeline.reset()


def test_overlap_is_a_blender_step_before_report():
    assert pipeline.STEP_ORDER.index("render") < pipeline.STEP_ORDER.index("overlap") < pipeline.STEP_ORDER.index("report")
    assert "overlap" in pipeline.BLENDER_STEPS
    from furdf.core import report
    assert report.STEP_ORDER == pipeline.STEP_ORDER          # 报告里有自己的一份，两处要一致


def test_step_order_lists_match():
    from furdf.core import report
    assert report.STEP_ORDER == pipeline.STEP_ORDER
    assert pipeline.STEP_ORDER == ("plan", "mesh", "model", "urdf", "preview", "fk_check", "render", "overlap", "decompose", "mjcf", "web_preview", "mujoco_check", "report")
    assert pipeline.STEP_ORDER.index("decompose") + 1 == pipeline.STEP_ORDER.index("mjcf") == pipeline.STEP_ORDER.index("web_preview") - 1 < pipeline.STEP_ORDER.index("report")
    assert "mjcf" not in pipeline.BLENDER_STEPS and "web_preview" not in pipeline.BLENDER_STEPS
    assert report.FILE_STEP["mjcf.json"] == "mjcf" and report.FILE_STEP["decompose.json"] == "decompose"
    pipeline.reset(); pipeline.register_core_steps()
    assert "mjcf" in pipeline.registered() and pipeline.registered()["mjcf"].outputs is not None
    assert "web_preview" in pipeline.registered() and pipeline.registered()["web_preview"].outputs is not None
    assert "decompose" in pipeline.registered() and pipeline.registered()["decompose"].outputs is not None
    pipeline.reset()


def test_decompose_after_every_blender_step():
    assert all(pipeline.STEP_ORDER.index("decompose") > pipeline.STEP_ORDER.index(b) for b in pipeline.BLENDER_STEPS)


def test_hull_step_gone():
    from furdf.core import report
    assert "hull" not in pipeline.STEP_ORDER and "hull" not in pipeline.BLENDER_STEPS and "hull" not in report.STEP_ORDER
    assert "hull.json" not in report.FILE_STEP
    from pathlib import Path
    assert not (Path(pipeline.__file__).parents[1] / "blender" / "hull.py").exists()


def motor_work(tmp_path):  # arm3 的 joint1 改用本地型号
    cfg_path = library.write_work("arm3", tmp_path)
    text = cfg_path.read_text(encoding="utf-8").replace('name = "joint1"\n', 'name = "joint1"\nmotor = "test_servo"\n')
    cfg_path.write_text(text.replace("upper_deg = 170, effort = 50, velocity_deg_s = 180", "upper_deg = 170"), encoding="utf-8")
    return cfg_path, write_motor(tmp_path)


def build_urdf(cfg_path):
    pipeline.reset(); pipeline.register_core_steps()
    ctx = pipeline.make_context(cfg_path, TOOL, False)
    return pipeline.run_pipeline(ctx, until="urdf"), ctx


def joint1_effort(ctx):
    root = ET.parse(ctx.output_dir / "arm3.urdf").getroot()
    return float(root.find("joint[@name='joint1']/limit").get("effort"))


def test_changing_the_motor_file_reruns_plan(tmp_path):
    cfg_path, _ = motor_work(tmp_path)
    ok, ctx = build_urdf(cfg_path)
    assert ok, ctx.diags.format_text()
    assert joint1_effort(ctx) == 2.94
    write_motor(tmp_path, effort=1.25)
    ok, ctx = build_urdf(cfg_path)
    assert ok and joint1_effort(ctx) == 1.25
    pipeline.reset()


def test_deleting_the_motor_file_reruns_plan_and_fails(tmp_path):  # Review Focus 3
    cfg_path, entry = motor_work(tmp_path)
    assert build_urdf(cfg_path)[0]
    entry.unlink()
    ok, ctx = build_urdf(cfg_path)
    assert not ok and "E606" in ctx.diags.codes()
    pipeline.reset()


def joints_check(text, links=("base_link", "arm_link")):
    d = Diagnostics()
    return pipeline.check_extra_joints(text, links, d), d


@pytest.mark.parametrize("parent, child, wrong", [("base_lnk", "arm_link", "base_lnk"), ("base_link", "arm_lnk", "arm_lnk")])
def test_extra_joint_with_wrong_parent_or_child_is_e802(parent, child, wrong):
    ok, d = joints_check(f'<joint name="cam_joint" type="fixed"><parent link="{parent}"/><child link="{child}"/></joint>')
    assert not ok and d.codes() == ["E802"]
    item = d.items[0]
    assert "cam_joint" in item.message and wrong in item.message and wrong.replace("lnk", "link") in item.hint


@pytest.mark.parametrize("child", ["", "<child/>"])
def test_extra_joint_without_child_is_e802(child):
    ok, d = joints_check(f'<joint name="cam_joint" type="fixed"><parent link="base_link"/>{child}</joint>')
    assert not ok and d.codes() == ["E802"]
    assert "cam_joint" in d.items[0].message and "child" in d.items[0].message and "base_link、arm_link" in d.items[0].hint


def test_extra_joint_may_use_its_own_links_and_footprint(tmp_path):
    text = ('<link name="cam_link"/><link name="cam2_link"/>'
            '<joint name="c" type="fixed"><parent link="arm_link"/><child link="cam_link"/></joint>'
            '<joint name="f" type="fixed"><parent link="base_footprint"/><child link="cam2_link"/></joint>')
    ok, d = joints_check(text, ("base_link", "arm_link", "base_footprint"))
    assert ok and not d.codes()
    # plan 步骤：有 footprint 时 base_footprint 可用，没有时写它是 E802
    for footprint in (True, False):
        work = tmp_path / str(footprint)
        work.mkdir()
        cfg_path = library.write_work("arm3", work)
        body = cfg_path.read_text(encoding="utf-8").replace("[robot]\n", '[robot]\nextra_xml = "extra.xml"\n', 1)
        body = body.replace("[base]\n", '[base]\nfootprint = true\nground = "lowest_point"\n' if footprint else "[base]\n", 1)
        cfg_path.write_text(body, encoding="utf-8")
        (work / "extra.xml").write_text('<link name="cam_link"/><joint name="f" type="fixed"><parent link="base_footprint"/><child link="cam_link"/></joint>',
                                        encoding="utf-8")
        pipeline.reset(); pipeline.register_core_steps()
        c = pipeline.make_context(cfg_path, TOOL, False)
        assert pipeline.run_pipeline(c, until="plan") is footprint, c.diags.format_text()
        assert ("E802" in c.diags.codes()) is not footprint
    pipeline.reset()


def test_extra_joints_allow_world_root_and_reject_duplicates_double_parent_and_cycles(tmp_path):
    from furdf.core import tree

    assert tree.find_cycle([("base_link", "arm_link"), ("arm_link", "base_link")]) == ["base_link", "arm_link", "base_link"]
    assert tree.find_cycle([("base_link", "arm_link"), ("arm_link", "tip_link")]) == []

    # 直接调用：world 挂到根 link 合法
    d = Diagnostics()
    assert pipeline.check_extra_joints(
        '<link name="world"/><joint name="world_joint" type="fixed"><parent link="world"/><child link="base_link"/></joint>',
        ("base_link", "arm_link"), d, joints=("arm_joint",), edges=[("base_link", "arm_link")],
    ) and not d.codes()

    bad_cases = [
        ('<link/>', "缺 name"),
        ('<link name="base_link"/>', "重名"),
        ('<link name="x"/><link name="x"/>', "重名"),
        ('<link name="cam"/><joint type="fixed"><parent link="base_link"/><child link="cam"/></joint>', "缺 name"),
        ('<link name="cam"/><joint name="arm_joint" type="fixed"><parent link="base_link"/><child link="cam"/></joint>', "重名"),
        ('<link name="c1"/><link name="c2"/>'
         '<joint name="j" type="fixed"><parent link="base_link"/><child link="c1"/></joint>'
         '<joint name="j" type="fixed"><parent link="base_link"/><child link="c2"/></joint>', "重名"),
        ('<joint name="self_j" type="fixed"><parent link="base_link"/><child link="base_link"/></joint>', "自环"),
        ('<link name="cam_link"/>'
         '<joint name="j1" type="fixed"><parent link="base_link"/><child link="cam_link"/></joint>'
         '<joint name="j2" type="fixed"><parent link="arm_link"/><child link="cam_link"/></joint>', "cam_link"),
        ('<joint name="dup_p" type="fixed"><parent link="base_link"/><child link="arm_link"/></joint>', "arm_link"),
        ('<joint name="cyc" type="fixed"><parent link="arm_link"/><child link="base_link"/></joint>', "环"),
        ('<link name="a"/><link name="b"/>'
         '<joint name="ab" type="fixed"><parent link="a"/><child link="b"/></joint>'
         '<joint name="ba" type="fixed"><parent link="b"/><child link="a"/></joint>', "环"),
    ]
    for xml_text, needle in bad_cases:
        d = Diagnostics()
        ok = pipeline.check_extra_joints(xml_text, ("base_link", "arm_link"), d, joints=("arm_joint",), edges=[("base_link", "arm_link")])
        assert not ok and d.codes() == ["E802"], (xml_text, d.format_text())
        assert needle in d.items[0].message, (xml_text, d.items[0].message)

    # plan 步骤：world -> base_link（无 footprint）可通过，与机器人树成环和重名关节被拒
    for name, extra_xml, want_ok in (
        ("world_ok", '<link name="world"/><joint name="world_joint" type="fixed"><parent link="world"/><child link="base_link"/></joint>', True),
        ("dup_joint", '<link name="cam"/><joint name="joint1" type="fixed"><parent link="base_link"/><child link="cam"/></joint>', False),
        ("robot_cycle", '<joint name="back" type="fixed"><parent link="link1"/><child link="base_link"/></joint>', False),
    ):
        work = tmp_path / name
        work.mkdir()
        cfg_path = library.write_work("arm3", work)
        body = cfg_path.read_text(encoding="utf-8").replace("[robot]\n", '[robot]\nextra_xml = "extra.xml"\n', 1)
        cfg_path.write_text(body, encoding="utf-8")
        (work / "extra.xml").write_text(extra_xml, encoding="utf-8")
        pipeline.reset(); pipeline.register_core_steps()
        c = pipeline.make_context(cfg_path, TOOL, False)
        assert pipeline.run_pipeline(c, until="plan") is want_ok, (name, c.diags.format_text())
        assert ("E802" in c.diags.codes()) is not want_ok, (name, c.diags.codes())

    # plan 步骤：footprint = true 时，world 只能挂到 base_footprint，且不能和 base_footprint_joint 重名
    for name, extra_xml, want_ok in (
        ("fp_world_ok", '<link name="world"/><joint name="wj" type="fixed"><parent link="world"/><child link="base_footprint"/></joint>', True),
        ("fp_double_parent", '<link name="world"/><joint name="wj" type="fixed"><parent link="world"/><child link="base_link"/></joint>', False),
        ("fp_dup_joint", '<link name="x"/><joint name="base_footprint_joint" type="fixed"><parent link="base_link"/><child link="x"/></joint>', False),
    ):
        work = tmp_path / name
        work.mkdir()
        cfg_path = library.write_work("arm3", work)
        body = cfg_path.read_text(encoding="utf-8").replace("[robot]\n", '[robot]\nextra_xml = "extra.xml"\n', 1)
        body = body.replace("[base]\n", '[base]\nfootprint = true\nground = "lowest_point"\n', 1)
        cfg_path.write_text(body, encoding="utf-8")
        (work / "extra.xml").write_text(extra_xml, encoding="utf-8")
        pipeline.reset(); pipeline.register_core_steps()
        c = pipeline.make_context(cfg_path, TOOL, False)
        assert pipeline.run_pipeline(c, until="plan") is want_ok, (name, c.diags.format_text())
        assert ("E802" in c.diags.codes()) is not want_ok, (name, c.diags.codes())
    pipeline.reset()


def test_nested_joint_tags_are_ignored():
    ok, d = joints_check('<gazebo><plugin name="p" filename="f"><joint name="x"/></plugin></gazebo>'
                         '<transmission name="t"><joint name="nowhere"/></transmission>')
    assert ok and not d.codes()


def test_broken_local_motor_gives_only_e605(tmp_path):
    cfg_path, _ = motor_work(tmp_path)
    text = cfg_path.read_text(encoding="utf-8").replace('name = "joint2"\n', 'name = "joint2"\nmotor = "test_servo"\n')
    cfg_path.write_text(text, encoding="utf-8")
    write_motor(tmp_path, effort=0)
    ok, ctx = build_urdf(cfg_path)
    codes = ctx.diags.codes()
    assert not ok and codes.count("E605") == 1 and "E606" not in codes, ctx.diags.format_text()
    pipeline.reset()

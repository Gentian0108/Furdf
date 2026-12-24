from fakes.scenes import library
import json

import pytest
import re
from pathlib import Path

import furdf
from furdf.core import cli, launcher, mjcf, model, pipeline, report
from furdf.core.meshfmt import REC, dae_triangles, read_stl
from helpers.build import cube_dae

TOOL = Path(furdf.__file__).resolve().parents[1]


def test_step_reruns_when_its_output_was_deleted(tmp_path, monkeypatch, capsys):
    cfg = library.write_work("arm3", tmp_path)
    assert cli.main(["build", "--config", str(cfg)]) == 0
    urdf_file, md = next(tmp_path.glob("*.urdf")), tmp_path / "report.md"
    stamp = urdf_file.stat().st_mtime_ns
    assert cli.main(["build", "--config", str(cfg)]) == 0
    assert urdf_file.stat().st_mtime_ns == stamp               # 什么都没变：跳过，文件没被重写
    status = launcher.read_status(tmp_path / "cache" / "build")
    want = report.summary_text(json.loads((tmp_path / "report.json").read_text(encoding="utf-8")), output_dir=tmp_path)
    assert want and status["summary"] == want                  # 报告步骤跳过时，摘要也要写进状态文件（弹窗显示它）
    urdf_file.unlink()
    md.unlink()
    assert cli.main(["build", "--config", str(cfg)]) == 0
    assert urdf_file.is_file() and md.is_file()                # 成品被删了：重新生成
    monkeypatch.setattr(report, "build_report", lambda *a, **k: 1 / 0)    # 报告自己出了意外：构建失败，但原因写在 E701 里，不是崩溃
    assert cli.main(["build", "--config", str(cfg), "--force"]) == 1
    assert "E701" in capsys.readouterr().out


def mj_work(tmp_path, enabled=True, name="arm3"):
    """建一次（核心层，没有 Blender），再替 Blender 给每个有网格的 link 写一个 DAE，返回配置路径和有网格的 link 名。"""
    cfg = library.write_work(name, tmp_path)
    if not enabled:
        cfg.write_text(cfg.read_text(encoding="utf-8") + "\n[mujoco]\nenabled = false\n", encoding="utf-8")
    assert cli.main(["build", "--config", str(cfg)]) == 0
    plan = model.load_plan(tmp_path / "cache" / "build" / "plan.json")
    links = [n for n, refs in plan.meshes.items() if refs]
    for n in links:
        cube_dae(tmp_path / "meshes" / f"{n}.dae", center=(3.0, 4.0, 5.0 + len(n)), size=10.0, solid=True)
    return cfg, links


def robot_of(tmp_path):
    return next(tmp_path.glob("*.urdf")).stem


def run_steps(cfg, until=None):
    pipeline.reset(); pipeline.register_core_steps()
    log = []
    ctx = pipeline.make_context(cfg, TOOL, False)
    ctx.progress = lambda name, i, n, msg: log.append((name, msg))
    ok = pipeline.run_pipeline(ctx, until=until)
    pipeline.reset()
    return ok, ctx, log


def test_mjcf_step_writes_files_and_json(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    assert links
    ok, ctx, _ = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    robot = robot_of(tmp_path)
    assert (tmp_path / f"{robot}.xml").is_file() and (tmp_path / "scene.xml").is_file()
    assert all((tmp_path / "meshes" / f"{n}.stl").is_file() for n in links)
    data = json.loads((tmp_path / "cache" / "build" / "mjcf.json").read_text(encoding="utf-8"))
    assert data["format"] == "furdf.mjcf" and data["version"] == 1 and data["enabled"] is True
    assert data["base"] == "fixed" and isinstance(data["base_reason"], str) and data["base_reason"]
    assert isinstance(data["floor_z_m"], float) and isinstance(data["floor_source"], str)
    assert [a["joint"] for a in data["actuators"]] and data["min_mass_links"] == []
    assert sorted(data["files"]) == sorted([f"{robot}.xml", "scene.xml", *(f"meshes/{n}.stl" for n in links), *(f"meshes/collision/{n}.c0.stl" for n in links)])
    assert data["diagnostics"] == [] or all(d["code"] in ("W902", "W904") for d in data["diagnostics"])
    doc = mjcf.read_mjcf(tmp_path / f"{robot}.xml")
    assert doc.name == robot and set(doc.links) == {k.name for k in model.load_model(tmp_path / "cache" / "build" / "model.json").links}


def test_diagnostics_are_reported_once_and_match_json(tmp_path, monkeypatch, fake_coacd):
    cfg, _ = mj_work(tmp_path)
    real = mjcf.actuator_table

    def noisy(m, diags):                                            # 每次调用都报一条 W904：步骤里调了几次执行器表，就会看到几条
        diags.warn("W904", "joint[joint1]", "测试用：惯量太小")
        return real(m, diags)
    monkeypatch.setattr(mjcf, "actuator_table", noisy)
    ok, ctx, _ = run_steps(cfg, until="mjcf")
    assert ok
    data = json.loads((tmp_path / "cache" / "build" / "mjcf.json").read_text(encoding="utf-8"))
    mine = [(i.level.value, i.code, i.where, i.message) for i in ctx.diags.items if i.code in ("W902", "W904", "E901")]
    assert len(mine) == 1 and mine[0][1] == "W904"
    assert [(d["level"], d["code"], d["where"], d["message"]) for d in data["diagnostics"]] == mine
    assert len(data["actuators"]) == len({a["joint"] for a in data["actuators"]})


def test_stl_matches_dae_triangles(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    ok, ctx, _ = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    for n in links:
        verts, tris = dae_triangles(tmp_path / "meshes" / f"{n}.dae")
        recs = read_stl(tmp_path / "meshes" / f"{n}.stl")
        assert len(recs) == REC.size * len(tris) and tris
        for k, tri in enumerate(tris):
            f = REC.unpack_from(recs, k * REC.size)
            for corner, vi in enumerate(tri):
                assert f[3 + 3 * corner: 6 + 3 * corner] == pytest.approx(verts[vi], abs=1e-7)


def test_structure_mismatch_is_e901(tmp_path, monkeypatch, capsys, fake_coacd):
    cfg, _ = mj_work(tmp_path)
    real = mjcf.mjcf_text
    monkeypatch.setattr(mjcf, "mjcf_text", lambda m, d, **k: re.sub(r' axis="[^"]*"', ' axis="0.6 0.8 0"', real(m, d, **k), count=1))
    assert cli.main(["build", "--config", str(cfg), "--force"]) == 1
    assert "E901" in capsys.readouterr().out
    data = json.loads((tmp_path / "cache" / "build" / "mjcf.json").read_text(encoding="utf-8"))     # 出错也写 json，报告靠它列出
    e = [d for d in data["diagnostics"] if d["code"] == "E901"]
    assert e and all(d["level"] == "error" and "轴" in d["message"] for d in e)
    assert "mjcf" not in json.loads((tmp_path / "cache" / "build" / "stamps.json").read_text(encoding="utf-8"))


def test_disabled_removes_stale_outputs_and_settles(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    ok, ctx, _ = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    robot, mjson = robot_of(tmp_path), tmp_path / "cache" / "build" / "mjcf.json"
    assert (tmp_path / f"{robot}.xml").is_file() and mjson.is_file()
    cfg.write_text(cfg.read_text(encoding="utf-8") + "\n[mujoco]\nenabled = false\n", encoding="utf-8")
    ok, ctx, log = run_steps(cfg)
    assert ok, ctx.diags.format_text() and ("mjcf", "完成") in log
    assert not (tmp_path / f"{robot}.xml").exists() and not (tmp_path / "scene.xml").exists() and not mjson.exists()
    assert not list((tmp_path / "meshes").glob("*.stl")) and all((tmp_path / "meshes" / f"{n}.dae").is_file() for n in links)
    ok, ctx, log = run_steps(cfg)                                   # 再跑一次：不会因为「缺输出文件」而重跑
    assert ok and ("mjcf", "跳过：输入没变") in log and ("mjcf", "完成") not in log


def test_urdf_bytes_same_enabled_or_disabled(tmp_path, fake_coacd):
    a, b = tmp_path / "on", tmp_path / "off"
    cfg_a, _ = mj_work(a)
    cfg_b, _ = mj_work(b, enabled=False)
    assert run_steps(cfg_a)[0] and run_steps(cfg_b)[0]
    ua, ub = next(a.glob("*.urdf")), next(b.glob("*.urdf"))
    assert ua.name == ub.name and ua.read_bytes() == ub.read_bytes()
    assert (a / "scene.xml").is_file() and not (b / "scene.xml").exists()


def test_big_meshes_are_written_as_obj_and_switch_back(tmp_path, monkeypatch, fake_coacd):
    cfg, links = mj_work(tmp_path)
    robot, mdir = robot_of(tmp_path), tmp_path / "meshes"
    big = links[0]
    orig = mjcf.STL_MAX_FACES
    monkeypatch.setattr(mjcf, "STL_MAX_FACES", 0)               # 0 才会让每个 link 都超限；先全部超限
    ok, ctx, _ = run_steps(cfg, until="mjcf")
    assert ok, ctx.diags.format_text()
    assert not list(mdir.glob("*.stl")) and all((mdir / f"{n}.obj").is_file() for n in links)
    data = json.loads((tmp_path / "cache" / "build" / "mjcf.json").read_text(encoding="utf-8"))
    assert data["obj_links"] == sorted(links)
    assert sorted(data["files"]) == sorted([f"{robot}.xml", "scene.xml", *(f"meshes/{n}.obj" for n in links), *(f"meshes/collision/{n}.c0.stl" for n in links)])
    xml = (tmp_path / f"{robot}.xml").read_text(encoding="utf-8")
    assert f'file="{big}.obj"' in xml and not any(f'file="{n}.stl"' in xml for n in links)      # 碰撞块永远是 STL，所以只看显示网格
    verts, tris = dae_triangles(mdir / f"{big}.dae")
    assert sum(1 for ln in (mdir / f"{big}.obj").read_text(encoding="utf-8").splitlines() if ln.startswith("f ")) == len(tris)
    monkeypatch.setattr(mjcf, "STL_MAX_FACES", orig)            # 阈值调回：.obj 清掉，换成 .stl（不能用 monkeypatch.undo()：它会把 fake_coacd 也撤掉）
    ok, ctx, _ = run_steps(cfg, until="mjcf")
    assert ok, ctx.diags.format_text()
    assert not list(mdir.glob("*.obj")) and all((mdir / f"{n}.stl").is_file() for n in links)
    data = json.loads((tmp_path / "cache" / "build" / "mjcf.json").read_text(encoding="utf-8"))
    assert data["obj_links"] == [] and all(f.endswith((".xml", ".stl")) for f in data["files"])


def test_mixed_stl_and_obj_by_face_count(tmp_path, monkeypatch, fake_coacd):
    cfg, links = mj_work(tmp_path)
    mdir = tmp_path / "meshes"
    first = mdir / f"{links[0]}.dae"
    real = pipeline.meshfmt.dae_triangles
    monkeypatch.setattr(pipeline.meshfmt, "dae_triangles", lambda p: (lambda v, t: (v, t * 3) if p == first else (v, t))(*real(p)))
    monkeypatch.setattr(mjcf, "STL_MAX_FACES", 12)              # 方块有 12 个三角形；只有被放大到 36 个的那个超限
    ok, ctx, _ = run_steps(cfg, until="mjcf")
    assert ok, ctx.diags.format_text()
    assert (mdir / f"{links[0]}.obj").is_file() and not (mdir / f"{links[0]}.stl").exists()
    assert all((mdir / f"{n}.stl").is_file() and not (mdir / f"{n}.obj").exists() for n in links[1:])
    assert json.loads((tmp_path / "cache" / "build" / "mjcf.json").read_text(encoding="utf-8"))["obj_links"] == [links[0]]


def test_mjcf_step_reruns_when_a_mesh_file_is_deleted(tmp_path, monkeypatch, fake_coacd):
    cfg, links = mj_work(tmp_path)
    monkeypatch.setattr(mjcf, "STL_MAX_FACES", 0)
    ok, ctx, _ = run_steps(cfg, until="mjcf")
    assert ok, ctx.diags.format_text()
    gone = tmp_path / "meshes" / f"{links[0]}.obj"
    gone.unlink()
    ok, ctx, log = run_steps(cfg, until="mjcf")
    assert ok and ("mjcf", "完成") in log and gone.is_file()
    ok, ctx, log = run_steps(cfg, until="mjcf")                 # 全齐了：跳过
    assert ("mjcf", "跳过：输入没变") in log


def test_mjcf_step_reruns_when_an_actuator_rule_constant_changes(tmp_path, monkeypatch, fake_coacd):
    cfg, _ = mj_work(tmp_path)
    ok, ctx, _ = run_steps(cfg, until="mjcf")
    assert ok, ctx.diags.format_text()
    for name in ("G", "SAG_ANGLE", "SAG_SLIDE"):
        monkeypatch.setattr(mjcf, name, getattr(mjcf, name) * 2)
        ok, ctx, log = run_steps(cfg, until="mjcf")
        assert ok and ("mjcf", "完成") in log, name
        ok, ctx, log = run_steps(cfg, until="mjcf")
        assert ("mjcf", "跳过：输入没变") in log, name


def test_extra_xml_with_link_and_joint_does_not_break_the_mjcf_comparison(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    (tmp_path / "extra.xml").write_text('<link name="my_extra_link"/>\n<joint name="my_extra_joint" type="fixed"><parent link="base_link"/><child link="my_extra_link"/></joint>\n',
                                        encoding="utf-8")
    cfg.write_text(cfg.read_text(encoding="utf-8").replace("[robot]\n", '[robot]\nextra_xml = "extra.xml"\n', 1), encoding="utf-8")
    ok, ctx, _ = run_steps(cfg)
    assert ok and "E901" not in ctx.diags.codes(), ctx.diags.format_text()
    robot = robot_of(tmp_path)
    assert 'name="my_extra_link"' in (tmp_path / f"{robot}.urdf").read_text(encoding="utf-8")        # URDF 里照旧有附加的 link
    assert "my_extra_link" not in (tmp_path / f"{robot}.xml").read_text(encoding="utf-8")            # MuJoCo 文件里没有


def test_mjcf_step_only_removes_its_own_meshes(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    ok, ctx, _ = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    mdir = tmp_path / "meshes"
    (mdir / "user.stl").write_bytes(b"mine")
    (mdir / "other.obj").write_text("mine", encoding="utf-8")
    mj = tmp_path / "cache" / "build" / "mjcf.json"
    data = json.loads(mj.read_text(encoding="utf-8"))
    data["files"] += ["meshes/old_renamed.stl", "../outside.stl", "/abs/path.stl"]            # 上次写过、现在已经不存在的 link；两个不合规的条目不能被用来越界删文件
    mj.write_text(json.dumps(data), encoding="utf-8")
    (mdir / "old_renamed.stl").write_bytes(b"stale")
    (tmp_path.parent / "outside.stl").write_bytes(b"keep")
    cfg.write_text(cfg.read_text(encoding="utf-8") + "\n[mujoco]\nenabled = false\n", encoding="utf-8")
    ok, ctx, _ = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    assert (mdir / "user.stl").read_bytes() == b"mine" and (mdir / "other.obj").is_file() and (tmp_path.parent / "outside.stl").is_file()
    assert not (mdir / "old_renamed.stl").exists() and not list(mdir.glob(f"{links[0]}.stl"))
    (tmp_path.parent / "outside.stl").unlink()


def test_mjcf_step_keeps_foreign_meshes_when_enabled_too(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    (tmp_path / "meshes").mkdir(exist_ok=True)
    (tmp_path / "meshes" / "user.stl").write_bytes(b"mine")
    ok, ctx, _ = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    assert (tmp_path / "meshes" / "user.stl").read_bytes() == b"mine" and all((tmp_path / "meshes" / f"{n}.stl").is_file() for n in links)


def test_mjcf_step_reports_progress_per_mesh(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    ok, ctx, log = run_steps(cfg, until="mjcf")
    assert ok, ctx.diags.format_text()
    writes = [m for n, m in log if n == "mjcf" and "网格" in m]
    assert len(writes) >= len(links) and len(links) >= 2


def test_mujoco_check_step_ticks_progress(tmp_path, monkeypatch, fake_coacd):
    from furdf.core import mjcheck
    cfg, _ = mj_work(tmp_path)
    real = mjcheck.run_check

    def slow_run(cmd, **kw):
        for _ in range(3):
            kw["tick"]()
        Path(cmd[-1]).write_text(json.dumps({"status": "ok", "mujoco_version": "9", "messages": []}), encoding="utf-8")
        return type("R", (), {"returncode": 0, "stdout": "", "stderr": ""})()
    monkeypatch.setattr(mjcheck, "find_python", lambda *a, **k: ["/fake/python3"])
    monkeypatch.setattr(mjcheck, "run_check", lambda *a, **k: real(*a, **{**k, "run": slow_run}))
    ok, ctx, log = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    assert len([1 for n, m in log if n == "mujoco_check" and "还在" in m]) >= 3



# ---- 计划 10 任务 4：decompose 步骤 ----

def codes_of(ctx):
    return ctx.diags.codes()


def test_mjcf_step_writes_piece_stl_and_lists_them(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    ok, ctx, _ = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    robot = robot_of(tmp_path)
    for n in links:
        p = tmp_path / "meshes" / "collision" / f"{n}.c0.stl"
        assert p.is_file() and len(read_stl(p)) > 0
    data = json.loads((tmp_path / "cache" / "build" / "mjcf.json").read_text(encoding="utf-8"))
    assert all(f"meshes/collision/{n}.c0.stl" in data["files"] for n in links)
    xml = (tmp_path / f"{robot}.xml").read_text(encoding="utf-8")
    assert all(f'<mesh name="{n}.c0" file="collision/{n}.c0.stl"/>' in xml for n in links) and 'group="3"' in xml
    assert "W901" not in codes_of(ctx)          # 方块的胖度是 1


def test_missing_coacd_keeps_urdf_and_report_and_removes_old_mujoco_files(tmp_path, monkeypatch, fake_coacd):
    from furdf.core import decomp
    cfg, links = mj_work(tmp_path)
    ok, ctx, _ = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    robot, build = robot_of(tmp_path), tmp_path / "cache" / "build"
    old = [tmp_path / f"{robot}.xml", tmp_path / "scene.xml", build / "mjcf.json", build / "mujoco_check.json", tmp_path / "meshes" / "collision",
           *(tmp_path / "meshes" / f"{n}.stl" for n in links)]
    assert all(p.exists() for p in old)
    monkeypatch.setattr(decomp, "find_coacd", lambda *a, **k: None)
    ok, ctx, _ = run_steps(cfg, until=None)
    assert ok is False and ctx.failed_step == "decompose" and "E904" in codes_of(ctx)
    assert (tmp_path / f"{robot}.urdf").is_file() and (tmp_path / "report.md").is_file()
    assert all((tmp_path / "meshes" / f"{n}.dae").is_file() for n in links)
    assert not any(p.exists() for p in old), [str(p) for p in old if p.exists()]
    assert not (build / "decompose.json").exists()


def test_installing_coacd_reruns_decompose(tmp_path, monkeypatch, fake_coacd):
    from furdf.core import decomp
    cfg, links = mj_work(tmp_path)
    monkeypatch.setattr(decomp, "find_coacd", lambda *a, **k: None)
    ok, ctx, _ = run_steps(cfg)
    assert ok is False and ctx.failed_step == "decompose"
    monkeypatch.setattr(decomp, "find_coacd", fake_coacd.fake_find)           # 「装上了」：什么都不改，再构建一次
    ok, ctx, log = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    assert ("decompose", "完成") in log and ("mjcf", "完成") in log
    assert (tmp_path / "scene.xml").is_file() and (tmp_path / "meshes" / "collision" / f"{links[0]}.c0.stl").is_file()


def test_deleted_cache_entry_reruns_decompose(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    ok, ctx, log = run_steps(cfg)
    assert ok and ("decompose", "跳过：输入没变") in log
    entries = list((tmp_path / "cache" / "coacd").glob("*.json"))
    assert entries
    for e in entries:
        e.unlink()
    fake_coacd.calls.clear()
    ok, ctx, log = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    assert ("decompose", "完成") in log and fake_coacd.calls and list((tmp_path / "cache" / "coacd").glob("*.json"))


def collision_off(cfg):
    cfg.write_text(cfg.read_text(encoding="utf-8").replace("[robot]\n", "[robot]\ncollision = false\n", 1), encoding="utf-8")


def test_collision_off_needs_no_coacd_and_removes_pieces(tmp_path, monkeypatch, fake_coacd):
    from furdf.core import decomp
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    robot = robot_of(tmp_path)
    assert (tmp_path / "meshes" / "collision").is_dir()
    collision_off(cfg)
    monkeypatch.setattr(decomp, "find_coacd", lambda *a, **k: None)           # 不需要 CoACD
    ok, ctx, log = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    assert not (tmp_path / "meshes" / "collision").exists() and not (tmp_path / "cache" / "build" / "decompose.json").exists()
    assert (tmp_path / "scene.xml").is_file()
    xml = (tmp_path / f"{robot}.xml").read_text(encoding="utf-8")
    assert 'group="3"' not in xml and "collision/" not in xml and 'group="2"' not in xml
    ok, ctx, log = run_steps(cfg)
    assert ok and not any(msg == "完成" for name, msg in log)          # 每一步都跳过


def test_disabled_removes_decompose_json_and_settles(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    dj = tmp_path / "cache" / "build" / "decompose.json"
    assert dj.is_file()
    cfg.write_text(cfg.read_text(encoding="utf-8") + "\n[mujoco]\nenabled = false\n", encoding="utf-8")
    ok, ctx, log = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    assert not dj.exists() and not (tmp_path / "meshes" / "collision").exists()
    ok, ctx, log = run_steps(cfg)
    assert ok and ("decompose", "跳过：输入没变") in log and ("decompose", "完成") not in log


def test_urdf_bytes_same_with_pieces_or_disabled(tmp_path, fake_coacd):
    a, b = tmp_path / "on", tmp_path / "off"
    cfg_a, _ = mj_work(a)
    cfg_b, _ = mj_work(b, enabled=False)
    assert run_steps(cfg_a)[0] and run_steps(cfg_b)[0]
    # 有碰撞块（decompose 成功）和关掉 MuJoCo 输出（没有碰撞块）两种情况下，URDF 逐字节相同
    assert next(a.glob("*.urdf")).read_bytes() == next(b.glob("*.urdf")).read_bytes()
    assert (a / "meshes" / "collision").is_dir() and not (b / "meshes" / "collision").exists()


def test_mjcf_step_reports_e901_when_a_link_has_no_pieces(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    dj = tmp_path / "cache" / "build" / "decompose.json"
    data = json.loads(dj.read_text(encoding="utf-8"))
    data["links"] = [r for r in data["links"] if r["link"] != links[0]]
    dj.write_text(json.dumps(data), encoding="utf-8")                   # decompose 的输入没变，不会重跑；mjcf 的输入变了
    ok, ctx, _ = run_steps(cfg)
    assert ok is False and ctx.failed_step == "mjcf"
    msgs = [i for i in ctx.diags.items if i.code == "E901"]
    assert any(links[0] in i.message and "没有碰撞块" in i.message and "decompose.json" in i.hint for i in msgs)


# ---- 计划 10 任务 4 修正：中间步骤失败、缺网格、坏缓存 ----

def mujoco_outputs(tmp_path, links):
    robot, build = robot_of(tmp_path), tmp_path / "cache" / "build"
    return [tmp_path / f"{robot}.xml", tmp_path / "scene.xml", build / "mjcf.json", build / "mujoco_check.json", tmp_path / "meshes" / "collision",
            *(tmp_path / "meshes" / f"{n}.stl" for n in links)]


def run_with_steps(cfg, extra=()):
    """核心步骤，再加几个替身步骤（替 Blender 的槽位）。"""
    pipeline.reset(); pipeline.register_core_steps()
    for s in extra:
        pipeline.register(s)
    ctx = pipeline.make_context(cfg, TOOL, False)
    ok = pipeline.run_pipeline(ctx)
    pipeline.reset()
    return ok, ctx


def failing_fk_step():
    def run(ctx):
        ctx.diags.error("E701", "", "替身步骤失败", "测试用")
    return pipeline.Step("fk_check", run, lambda c: ["always"], False, None)


def assert_failed_but_urdf_and_report_kept(tmp_path, ok, ctx, step, old):
    assert ok is False and ctx.failed_step == step
    assert (tmp_path / f"{robot_of(tmp_path)}.urdf").is_file() and (tmp_path / "report.md").is_file()
    assert not any(p.exists() for p in old), [str(p) for p in old if p.exists()]


def test_blender_step_failure_removes_old_mujoco_files(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    old = mujoco_outputs(tmp_path, links)
    assert all(p.exists() for p in old)
    next(tmp_path.glob("*.urdf")).unlink()                      # URDF 要重写
    ok, ctx = run_with_steps(cfg, [failing_fk_step()])
    assert_failed_but_urdf_and_report_kept(tmp_path, ok, ctx, "fk_check", old)


def test_oserror_in_decompose_removes_old_mujoco_files(tmp_path, monkeypatch, fake_coacd):
    from furdf.core import decomp
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    old = mujoco_outputs(tmp_path, links)
    next(tmp_path.glob("*.urdf")).unlink()
    (tmp_path / "meshes" / f"{links[0]}.dae").write_bytes((tmp_path / "meshes" / f"{links[0]}.dae").read_bytes() + b"\n")      # decompose 要重跑

    def boom(*a, **k):
        raise OSError(28, "No space left on device", "x")
    monkeypatch.setattr(decomp, "decompose", boom)
    ok, ctx = run_with_steps(cfg)
    assert_failed_but_urdf_and_report_kept(tmp_path, ok, ctx, "decompose", old)


def test_plan_failure_keeps_old_mujoco_files(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    old = mujoco_outputs(tmp_path, links)
    robot = robot_of(tmp_path)
    cfg.write_text("这不是 toml [[[", encoding="utf-8")
    ok, ctx, _ = run_steps(cfg)
    assert ok is False and ctx.failed_step == "plan"
    assert (tmp_path / f"{robot}.urdf").is_file() and all(p.exists() for p in old)


def test_core_only_build_without_dae_needs_no_coacd(tmp_path):
    cfg = library.write_work("arm3", tmp_path)
    ok, ctx, _ = run_steps(cfg)                                  # 没有任何 DAE；conftest 默认找不到 coacd
    assert ok, ctx.diags.format_text()
    assert "E904" not in codes_of(ctx) and not (tmp_path / "cache" / "build" / "decompose.json").exists()


def test_one_missing_dae_is_reported(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    (tmp_path / "meshes" / f"{links[0]}.dae").unlink()
    ok, ctx, _ = run_steps(cfg)
    assert ok is False and ctx.failed_step == "decompose"
    assert any(i.code == "E905" and links[0] in i.message for i in ctx.diags.items)


def test_corrupt_cache_entry_seen_by_mjcf_recovers_on_next_build(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    entries = sorted((tmp_path / "cache" / "coacd").glob("*.json"))
    entries[0].write_text("垃圾", encoding="utf-8")
    (tmp_path / "meshes" / f"{links[0]}.stl").unlink()           # mjcf 要重跑，decompose 不重跑（缓存文件还在）
    ok, ctx, _ = run_steps(cfg)
    assert ok is False and ctx.failed_step == "mjcf"
    assert "E701" in codes_of(ctx) and not any("没有碰撞块" in i.message for i in ctx.diags.items)
    assert not (tmp_path / f"{robot_of(tmp_path)}.xml").exists() and not (tmp_path / "scene.xml").exists()
    ok, ctx, log = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    assert ("decompose", "完成") in log


# ---- 总审查的修正：中断、关掉输出、缺块 ----

def interrupting_step(name):
    def run(ctx):
        raise KeyboardInterrupt
    return pipeline.Step(name, run, lambda c: ["always"], False, None)


def run_interrupted(cfg, extra=()):
    with pytest.raises(KeyboardInterrupt):
        run_with_steps(cfg, extra)
    pipeline.reset()


def test_interrupt_in_blender_step_after_urdf_rewrite_leaves_no_old_model(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    old = mujoco_outputs(tmp_path, links)
    assert all(p.exists() for p in old)
    next(tmp_path.glob("*.urdf")).unlink()                      # URDF 要重写
    run_interrupted(cfg, [interrupting_step("render")])
    assert (tmp_path / f"{robot_of(tmp_path)}.urdf").is_file()
    assert not any(p.exists() for p in old), [str(p) for p in old if p.exists()]


def test_interrupt_inside_decompose_leaves_no_old_model(tmp_path, monkeypatch, fake_coacd):
    from furdf.core import decomp
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    old = mujoco_outputs(tmp_path, links)
    dae = tmp_path / "meshes" / f"{links[0]}.dae"
    dae.write_bytes(dae.read_bytes() + b"\n")                   # URDF 没变，decompose 要重跑

    def boom(*a, **k):
        raise KeyboardInterrupt
    monkeypatch.setattr(decomp, "decompose", boom)
    run_interrupted(cfg)
    assert not any(p.exists() for p in old), [str(p) for p in old if p.exists()]


def test_unchanged_build_skips_every_step_and_removes_nothing(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    old = mujoco_outputs(tmp_path, links)
    ok, ctx, log = run_steps(cfg)
    assert ok and not [x for x in log if x[1] == "完成"], log
    assert all(p.exists() for p in old)


def test_deleting_only_the_urdf_ends_with_all_mujoco_files(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    old = mujoco_outputs(tmp_path, links)
    next(tmp_path.glob("*.urdf")).unlink()
    ok, ctx, _ = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    assert all(p.exists() for p in old), [str(p) for p in old if not p.exists()]


def user_mujoco_files(tmp_path, cfg, links):
    robot = robot_of(tmp_path)
    mine = {tmp_path / "scene.xml": b"<mujoco/>", tmp_path / f"{robot}.xml": b"<mujoco model='mine'/>", tmp_path / "meshes" / f"{links[0]}.stl": b"solid mine"}
    for p, b in mine.items():
        p.write_bytes(b)
    cfg.write_text(cfg.read_text(encoding="utf-8").replace("upper_deg = 90", "upper_deg = 80", 1), encoding="utf-8")        # 一个关节上限变了：URDF 要重写
    return mine


def test_disabled_never_deletes_user_files_with_furdf_names(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path, enabled=False)
    assert run_steps(cfg)[0]
    mine = user_mujoco_files(tmp_path, cfg, links)
    ok, ctx, log = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    assert ("urdf", "完成") in log
    assert all(p.read_bytes() == b for p, b in mine.items())


def test_disabled_with_failing_step_never_deletes_user_files(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path, enabled=False)
    assert run_steps(cfg)[0]
    mine = user_mujoco_files(tmp_path, cfg, links)
    ok, ctx = run_with_steps(cfg, [failing_fk_step()])
    assert ok is False and ctx.failed_step == "fk_check"
    assert all(p.read_bytes() == b for p, b in mine.items())


def test_disabled_deletes_what_the_last_mjcf_json_lists(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    old = mujoco_outputs(tmp_path, links)
    cfg.write_text(cfg.read_text(encoding="utf-8") + "\n[mujoco]\nenabled = false\n", encoding="utf-8")
    next(tmp_path.glob("*.urdf")).unlink()
    ok, ctx = run_with_steps(cfg, [failing_fk_step()])           # 失败路径也只删自己写过的
    assert ok is False
    assert not any(p.exists() for p in old), [str(p) for p in old if p.exists()]


def test_mjcf_step_writes_no_xml_when_a_link_has_no_pieces(tmp_path, fake_coacd):
    cfg, links = mj_work(tmp_path)
    assert run_steps(cfg)[0]
    dj = tmp_path / "cache" / "build" / "decompose.json"
    data = json.loads(dj.read_text(encoding="utf-8"))
    data["links"] = [r for r in data["links"] if r["link"] != links[0]]
    dj.write_text(json.dumps(data), encoding="utf-8")
    ok, ctx, _ = run_steps(cfg)
    assert ok is False and ctx.failed_step == "mjcf"
    assert not (tmp_path / f"{robot_of(tmp_path)}.xml").exists() and not (tmp_path / "scene.xml").exists()


# ---- 总审查的修正：进度写明在分哪个 link ----

def test_decompose_tick_keeps_the_link_name(tmp_path, monkeypatch, fake_coacd):
    from furdf.core import decomp
    cfg, links = mj_work(tmp_path)

    def run(cmd, *, tick=None, **kw):
        tick()
        return fake_coacd.fake_run(cmd, **kw)
    monkeypatch.setattr(decomp, "run_probe", run)
    ok, ctx, log = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    ticks = [m for s, m in log if s == "decompose" and m.endswith("还在跑")]
    assert len(ticks) == len(fake_coacd.calls) >= 1                                  # 内容相同的网格共用缓存，探针只跑一次
    assert all(re.fullmatch(rf"凸分解 ({'|'.join(links)})（\d+/{len(links)}），还在跑", m) for m in ticks), ticks


def test_terminal_build_prints_one_line_per_decomposed_link_and_none_when_cached(tmp_path, capsys, fake_coacd):
    cfg, links = mj_work(tmp_path)
    capsys.readouterr()
    assert cli.main(["build", "--config", str(cfg)]) == 0
    lines = [x for x in capsys.readouterr().out.splitlines() if x.startswith("凸分解")]
    assert len(lines) == len(fake_coacd.calls) >= 1 and all(re.fullmatch(rf"凸分解 \w+（\d+/{len(links)}）…", x) for x in lines), lines
    assert cli.main(["build", "--config", str(cfg), "--force"]) == 0         # 全部走缓存：不打印
    assert not [x for x in capsys.readouterr().out.splitlines() if x.startswith("凸分解")]

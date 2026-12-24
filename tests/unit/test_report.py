import dataclasses
import json
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

import furdf
from fakes.scenes import library
from helpers.build import write_motor
from furdf.core import cli, decomp, launcher, mjcheck, model, report
from furdf.core.diag import Diagnostics

HEADINGS = ["## 1. 问题汇总", "## 2. FK 自查", "## 3. 零件分配", "## 4. 关节", "## 5. 传感器", "## 6. 网格", "## 7. 地面",
            "## 8. 镜像与闭环", "## 9. 质量", "## 10. 碰撞", "## 11. MuJoCo", "## 12. 提醒"]
FK_OK = {"format": "furdf.fk_check", "version": 1, "threshold": 0.01, "mesh_max_mm": 0.0005, "cad_pose_mesh_max_mm": 0.0006,
         "cad_pose_links": ["base_link"], "ok": True,
         "poses": [{"name": "zero", "q": {}, "max_pos_mm": 0.0004, "max_ang_deg": 0.0001, "worst_link": "base_link"}]}
PART = {"tri_in": 5000, "tri_out": 800, "dev_p99_mm": 0.02, "tries": 8, "tol_mm": 0.08, "relative_only": False}


def put(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")


def codes(rep):
    return [d["code"] for d in rep["diagnostics"]]


def wheeled_with_stats(tmp_path):
    cfg = library.write_work("wheeled", tmp_path)
    build = tmp_path / "cache" / "build"
    assert cli.main(["build", "--config", str(cfg), "--until", "plan"]) == 0
    plan = model.load_plan(build / "plan.json")
    refs = [r for rs in plan.meshes.values() for r in rs]
    a = refs[0]
    b = next(r for r in refs if (r.key, r.body) != (a.key, a.body))
    put(build / "mesh_stats.json", {
        "format": "furdf.mesh_stats", "version": 1, "links": [{"name": "base_link", "tri": 1100, "dae": "meshes/base_link.dae"}],
        "parts": [dict(PART, key=a.key, body=a.body, dev_max_mm=0.093),
                  dict(PART, key=b.key, body=b.body, dev_max_mm=0.03, tri_in=300, tri_out=300)],
        "ground_lowest_mm": -30,
        "lowest_parts": [{"instance_path": list(a.instance_path), "body": a.body, "height_mm": -30},
                         {"instance_path": list(b.instance_path), "body": b.body, "height_mm": -27.5}]})
    assert cli.main(["build", "--config", str(cfg)]) == 0
    put(build / "fk_check.json", FK_OK)
    return build, a, b


def test_report_without_blender(tmp_path, fake_coacd):
    cfg = library.write_work("arm3", tmp_path)
    assert cli.main(["build", "--config", str(cfg)]) == 0
    rep = json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))
    md = (tmp_path / "report.md").read_text(encoding="utf-8")
    assert (rep["format"], rep["version"], rep["ok"]) == ("furdf.report", 1, True)
    assert rep["fk_check"] is None and rep["mesh"] is None and rep["ground"] is None and rep["failed_step"] is None
    assert rep["counts"]["error"] == 0
    assert "I702" in codes(rep)
    assert any(d["code"] == "I702" and d["hint"] == "运行时需要有程序给这些关节发送关节值" for d in rep["diagnostics"])
    assert all(j["positive"] == "从轴正方向看，逆时针为正" for j in rep["joints"] if j["type"] != "fixed")
    assert rep["steps"]["plan"] is not None and rep["steps"]["mesh"] is None
    assert rep["tool_version"] == furdf.__version__ and re.fullmatch(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d", rep["generated"])
    m = model.load_model(tmp_path / "cache" / "build" / "model.json")
    assert [(j["name"], j["anchor"]) for j in rep["joints"]] == [
        (j.name, {"axis": j.notes.get("axis_anchor"), "origin": j.notes.get("origin_anchor")}) for j in m.joints]
    pos = [md.index(h) for h in HEADINGS]
    assert pos == sorted(pos) and md.count("这次没有在 Blender 里运行") >= 2
    assert "report" in json.loads((tmp_path / "cache" / "build" / "stamps.json").read_text(encoding="utf-8"))


def test_mesh_ground_sections(tmp_path, fake_coacd):
    build, a, b = wheeled_with_stats(tmp_path)
    rep = report.build_report(build, tmp_path)
    report.write_report(rep, tmp_path)
    text = (tmp_path / "report.md").read_text(encoding="utf-8")
    sec8 = text[text.index("## 8. 镜像与闭环"):text.index("## 9. 质量")]
    stats = json.loads((build / "mesh_stats.json").read_text(encoding="utf-8"))
    stats["parts"] = []
    put(build / "mesh_stats.json", stats)
    rep2 = report.build_report(build, tmp_path)
    mesh, name_a = rep["mesh"], "/".join(a.instance_path)
    assert rep["ground"]["height_mm"] == -30.0
    assert [n["clearance_mm"] for n in rep["ground"]["nearest"]] == pytest.approx([0.0, 2.5])
    assert (mesh["tri_in"], mesh["tri_out"], mesh["relative_only"]) == (5300, 1100, False)
    assert [(o["dev_max_mm"], o["tol_mm"], o["name"]) for o in mesh["over"]] == [(0.093, 0.08, name_a)]
    assert mesh["worst"][0]["dev_max_mm"] == 0.093
    w701 = [d for d in rep["diagnostics"] if d["code"] == "W701"]
    assert len(w701) == 1 and name_a in w701[0]["candidates"][0]
    assert rep["fk_check"]["ok"] is True and rep["fk_check"]["stale"] is False and rep["ok"] is True
    assert rep["mirror"] == {"wheel_3": 3, "wheel_4": 3}
    assert rep["hints"] == ["URDF 只能表达树，闭环机构要自己断开一个关节"]
    assert "- wheel_3：3 个镜像零件" in sec8 and "- wheel_4：3 个镜像零件" in sec8 and rep["hints"][0] in sec8
    assert rep2["mesh"] is None and rep2["ground"]["height_mm"] == -30.0


def test_fk_failure_and_stale(tmp_path, fake_coacd):
    build, _a, _b = wheeled_with_stats(tmp_path)
    put(build / "fk_check.json", dict(FK_OK, ok=False, mesh_max_mm=0.05))
    bad = report.build_report(build, tmp_path)
    assert "E710" in codes(bad) and bad["ok"] is False and "自查没通过" in report.summary_text(bad)
    stamps = json.loads((build / "stamps.json").read_text(encoding="utf-8"))
    put(build / "stamps.json", dict(stamps, fk_check={"inputs": "x", "at": "2000-01-01T00:00:00"}))
    assert report.build_report(build, tmp_path)["fk_check"]["stale"] is True                             # 自查比 URDF 旧
    put(build / "fk_check.json", dict(FK_OK, poses=[1, "x", None], cad_pose_links=7))                    # 残缺、类型不对的中间文件：照样出报告
    for bad_stats in ({"parts": [{"tri_in": None, "tri_out": "x", "key": ["k"], "dev_max_mm": "a"}, "x", 3], "links": ["y", {"name": 1, "tri": None}],
                       "lowest_parts": ["z", {"height_mm": None}]}, {"parts": "x", "links": 5, "lowest_parts": {}}):
        put(build / "mesh_stats.json", dict(bad_stats, format="furdf.mesh_stats", version=1, ground_lowest_mm=None))
        report.write_report(report.build_report(build, tmp_path), tmp_path)
        assert "## 12. 提醒" in (tmp_path / "report.md").read_text(encoding="utf-8") and json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))["format"] == "furdf.report"


def test_placeholder_limits_sensor_shell_relative_only_and_summary(tmp_path, fake_coacd):
    cfg = library.write_work("gantry", tmp_path)                       # 三级滑动，限位都写全了
    build = tmp_path / "cache" / "build"
    assert cli.main(["build", "--config", str(cfg)]) == 0
    m = model.load_model(build / "model.json")
    limited = [x for x in m.joints if x.limit is not None]
    for x in limited:
        x.limit = dataclasses.replace(x.limit, placeholder=(x is limited[0]))
    where = f"joint[{limited[0].name}].limit"
    m.plan.diagnostics.warn("W702", where, "最大力用了占位值")            # 模拟 read_limit：W702 只由它记
    lidar = m.links[-1]
    lidar.sensor_type = "lidar"
    m.plan.sensor_checks = [{"sensor": lidar.name, "entry": "e", "status": "ok", "ok": True}]
    model.save_model(m, build / "model.json")
    ref = next(r for rs in m.plan.meshes.values() for r in rs)
    put(build / "mesh_stats.json", {"format": "furdf.mesh_stats", "version": 1, "links": [], "ground_lowest_mm": None, "lowest_parts": [],
        "parts": [dict(PART, key=ref.key, body=ref.body, dev_max_mm=0.0, tol_mm=0.1, relative_only=True)]})
    rep = report.build_report(build, tmp_path)
    assert [d["where"] for d in rep["diagnostics"] if d["code"] == "W702"] == [where]         # 恰好一条：只汇总，不另记
    entry = next(x for x in rep["joints"] if x["name"] == limited[0].name)
    assert entry["placeholder"] is True and entry["zero_unit"] == "mm" and entry["positive"] == "沿轴正方向为正"
    assert next(s for s in rep["sensors"] if s["name"] == lidar.name)["shell"] == m.plan.sensor_checks[0]
    assert rep["mesh"]["relative_only"] is True and rep["mesh"]["over"] == []
    report.write_report(rep, tmp_path)
    md = (tmp_path / "report.md").read_text(encoding="utf-8")
    assert "只相对原始网格" in md
    assert "None" not in md and "{'" not in md           # 不露 Python 的 None / dict
    assert "外壳核对，状态 ok，期望 无 mm，实际 无 mm，容差 无 mm，通过" in md
    assert "不通过" in report._shell_text({"status": "verified", "expected_mm": [65.0, 65.0, 60.0], "actual_mm": [64.87384, 60.0971, 64.87384], "tol_mm": 3.0, "ok": False})
    assert not re.search(r"\d\.\d{6,}", md)                                                    # 数字都按定点小数四舍五入
    from types import SimpleNamespace as NS
    two = NS(meshes={"l": [NS(key="k", body=0, instance_path=["a:1"]), NS(key="k", body=1, instance_path=["a:1"]), NS(key="j", body=0, instance_path=["b:1"])]})
    assert report._name_table(two) == {("k", 0): "a:1（实体 0）", ("k", 1): "a:1（实体 1）", ("j", 0): "b:1"}   # 同一实例的不同实体要分得开
    near = dict(rep, mesh=dict(rep["mesh"], max_dev_mm=0.0796, worst=[{"tol_mm": 0.08}]))
    assert "网格最大偏差 0.0796 / 上限 0.0800 mm" in report.summary_text(near)               # 没到上限就不能写成到了上限
    edge = dict(rep, mesh=dict(rep["mesh"], max_dev_mm=0.07999, worst=[{"tol_mm": 0.08}]))
    assert "网格最大偏差 0.07999 / 上限 0.08000 mm" in report.summary_text(edge)         # 四舍五入后会变成「0.0800 / 上限 0.0800」，看着像顶格
    text = report.summary_text(rep)
    assert m.plan.robot in text and "通过" in text and len(text.splitlines()) <= 12 and len(text) <= 600


def test_failed_build_still_writes_report(tmp_path, fake_coacd):
    cfg = library.write_work("arm3", tmp_path)
    assert cli.main(["build", "--config", str(cfg)]) == 0
    old = (tmp_path / "report.md").read_text(encoding="utf-8")
    cfg.write_text("[robot\n", encoding="utf-8")                        # TOML 语法错：plan 步骤报 E102
    assert cli.main(["build", "--config", str(cfg)]) == 1
    rep = json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))
    assert rep["ok"] is False and rep["failed_step"] == "plan" and "E102" in codes(rep)
    md = (tmp_path / "report.md").read_text(encoding="utf-8")
    assert md != old and "E102" in md and "这次没有跑到这一步" in md       # 上一次的 plan.json、model.json 不算数
    assert "E102" in json.loads((tmp_path / "cache" / "build" / "status.json").read_text(encoding="utf-8"))["summary"]


def test_claims_section(tmp_path, fake_coacd):
    cfg = library.write_work("wheeled", tmp_path); build = tmp_path / "cache" / "build"
    text = cfg.read_text(encoding="utf-8").replace("[robot]\n", '[robot]\nunclaimed = "nearest"\nexclude = ["轮组:4+滚子:2"]\n', 1)
    text = text.replace('parts = ["轮组:1"]', 'parts = ["轮组:1+轮毂"]')          # 轮组:1 的两个滚子没人认领，就近归并
    text += '\n[[link]]\nname = "roller_link"\nparts = ["轮组:2+滚子:1"]\n'        # 深度 2，盖过 wheel_2 的 "轮组:2"（深度 1）
    text += '[[joint]]\nname = "roller_joint"\ntype = "fixed"\nparent = "wheel_2"\nchild = "roller_link"\n'
    cfg.write_text(text, encoding="utf-8")
    assert cli.main(["build", "--config", str(cfg), "--until", "plan"]) == 0
    plan = model.load_plan(build / "plan.json")
    want = {"base_link": 1, "wheel_1": 3, "wheel_2": 2, "roller_link": 1, "wheel_3": 3, "wheel_4": 2}       # 12 = 底盘 + 4 × 3 − 被排除的 1 个
    assert plan.claims.per_link == want
    tri = {l: 12 * (k + 1) for k, l in enumerate(sorted(want))}
    put(build / "mesh_stats.json", {"format": "furdf.mesh_stats", "version": 1, "parts": [], "ground_lowest_mm": 2.0, "lowest_parts": [],
        "links": [{"name": l, "tri": t, "dae": f"meshes/{l}.dae"} for l, t in tri.items()]})
    assert cli.main(["build", "--config", str(cfg)]) == 0
    c = json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))["claims"]
    assert c["overridden"] == plan.claims.overridden == [{"path": ["轮组:2", "滚子:1"], "body": None, "winner": "roller_link", "loser": "wheel_2", "by": "rule"}]
    # 轮组:1 在 (170, −150, 60)：轮毂包围盒 x 155…185、z 10…110，上下两个滚子 z 102…118、2…18，都和轮毂重叠，间隙 0；离底盘（x ≤ 150、z 50…110）分别 12、34.2 mm
    assert c["spatial"] == plan.claims.spatial == [{"path": ["轮组:1", f"滚子:{k}"], "body": 0, "link": "wheel_1", "distance_mm": 0.0} for k in (1, 2)]
    assert c["excluded"] == plan.claims.excluded and [e["path"] for e in c["excluded"]] == [["轮组:4", "滚子:2"]]
    assert {p["link"]: (p["parts"], p["tri"]) for p in c["per_link"]} == {l: (n, tri[l]) for l, n in want.items()}
    md = (tmp_path / "report.md").read_text(encoding="utf-8")
    assert "轮组:4/滚子:2" in md[md.index("## 3. 零件分配"):md.index("## 4. 关节")]


def test_calib_section(tmp_path, fake_coacd):
    cfg = library.write_work("arm3", tmp_path)
    (tmp_path / "calib.toml").write_text('[[frame]]\nframe = "link1"\nrelative_to = "base_link"\nxyz_mm = [0, 0, 170.5]\nrpy_deg = [0, 0, 0]\n'
                                         'joint_positions = { joint1 = 0 }\n', encoding="utf-8")       # CAD 推算 (0, 0, 170)：joint1 的原点，读数 0
    assert cli.main(["build", "--config", str(cfg)]) == 0
    m = model.load_model(tmp_path / "cache" / "build" / "model.json")
    rep = json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))
    assert rep["calib"] == m.plan.calib_diffs and [(x["frame"], x["relative_to"], x["superseded"]) for x in rep["calib"]] == [("link1", "base_link", 0)]
    assert rep["calib"][0]["d_pos_mm"] == m.plan.calib_diffs[0]["d_pos_mm"] == pytest.approx(0.5, abs=1e-9)
    assert rep["calib"][0]["d_ang_deg"] == pytest.approx(0.0, abs=1e-9)
    assert [j["name"] for j in rep["joints"] if j["calibrated"] is True] == ["joint1"]
    md = (tmp_path / "report.md").read_text(encoding="utf-8")
    assert "- link1 相对 base_link：位置差 0.500 mm，角度差 0.000°" in md[md.index("## 5. 传感器"):md.index("## 6. 网格")]


def test_deviation_and_its_limit_never_round_to_the_same_text():
    assert report._dev_pair(0.0796, 0.08) == ("0.0796", "0.0800")                  # 分得开就保持 4 位
    assert report._dev_pair(0.07999, 0.08) == ("0.07999", "0.08000")               # 差得不到 0.00005：多写几位，直到分得开
    assert report._dev_pair(0.080004, 0.08) == ("0.080004", "0.080000")            # 超一点点也一样，不写成「0.0800 / 0.0800」
    assert report._dev_pair(0.08, 0.08) == ("0.0800", "0.0800")                    # 真的顶格才写成一样
    assert report._dev_pair(0.0, 0.1) == ("0.0000", "0.1000")


def test_report_text_writes_deviation_beside_limit_so_it_cannot_look_exact():
    near = {"name": "舵机", "dev_max_mm": 0.07999, "dev_p99_mm": 0.05, "tol_mm": 0.08}
    over = {"name": "外壳", "dev_max_mm": 0.080004, "dev_p99_mm": 0.07, "tol_mm": 0.08}
    mesh = {"max_dev_mm": 0.080004, "relative_only": False, "tri_in": 10, "tri_out": 5, "worst": [over, near], "over": [over]}
    text = "\n".join(report._mesh_lines({"mesh": mesh}))
    assert "- 舵机：最大 0.07999 mm，99% 分位 0.0500 mm，容差 0.08000 mm" in text
    assert "- 外壳：0.080004 / 0.080000 mm" in text
    diag = report._new_diags(None, mesh, None).items[0]
    assert diag.code == "W701" and diag.candidates == ("外壳（0.080004 / 0.080000 mm）",)



MASS = {"total_kg": 1.25, "target_kg": None, "balance": None, "fusion_total_kg": 1.3,
        "links": [{"link": "base_link", "mass_kg": 1.25, "com_mm": [1.0, 2.0, 3.0], "rule_kg": 0.11, "sensor_kg": 0.0, "material_kg": 1.14, "estimated": 0},
                  {"link": "shell", "mass_kg": 0.0, "com_mm": None, "rule_kg": 0.0, "sensor_kg": 0.0, "material_kg": 0.0, "estimated": 0}],
        "rules": [{"where": "mass[#1]", "source": "规格书", "hits": 2, "mass_kg": 0.11}],
        "default_material": {"name": "钢", "parts": [{"path": ["件:%d" % n], "body": "实体1", "link": "base_link", "volume_mm3": 1000.0 * (20 - n)} for n in range(20)]},
        "zero": [{"path": ["壳:1"], "body": "面", "link": "shell", "reason": "surface"}],
        "estimated": [], "self_check": {"ok": True, "d_mass_rel": 3e-6, "d_com_mm": 0.001, "d_inertia_rel": 1e-5, "mass_kg": 1.3, "fusion_mass_kg": 1.3}}


def report_with_mass(tmp_path, mass):
    cfg = library.write_work("arm3", tmp_path)
    build = tmp_path / "cache" / "build"
    assert cli.main(["build", "--config", str(cfg), "--until", "plan"]) == 0
    m = model.load_plan(build / "plan.json")
    m.mass_report = mass
    model.save_plan(m, build / "plan.json")
    return report.build_report(build, tmp_path)


def test_mass_section(tmp_path):
    rep = report_with_mass(tmp_path, MASS)
    assert rep["mass"] == MASS
    md = report._markdown(rep)
    assert md.index("## 9. 质量") < md.index("## 10. 碰撞")
    sec = md[md.index("## 9. 质量"):md.index("## 10. 碰撞")]
    for must in ("整机 1.25 kg", "Fusion 算的整机 1.3 kg", "| base_link |", "mass[#1]（规格书）：命中 2 个", "用默认材料「钢」", "件:0/实体1（base_link）：20.0 cm³",
                 "还有 5 个", "壳:1/面（shell）", "面实体", "自查：通过"):
        assert must in sec, must
    assert "件:15/" not in sec
    assert "| shell | 0" in sec and "—" in sec
    assert "质量 1.25 kg" in report.summary_text(rep)


def test_mass_section_variants(tmp_path):
    mass = dict(MASS, balance=0.9, target_kg=2.0, rules=[], zero=[], default_material={"name": "钢", "parts": []}, self_check=None,
                estimated=[{"path": ["管:1"], "body": "b", "link": "base_link", "rule": None}])
    md = report._markdown(report_with_mass(tmp_path, mass))
    sec = md[md.index("## 9. 质量"):md.index("## 10. 碰撞")]
    assert "按 total_mass_kg = 2 kg 配平，材料兜底部分乘了 0.9" in sec
    assert "没有写质量规则，全部按 Fusion 的材料算。" in sec and "用默认材料" not in sec and "质量为 0" not in sec
    assert "形状按包围盒估算的实体：" in sec and "管:1/b（base_link）" in sec
    assert "没有 Fusion 的整机数据，没查" in sec
    bad = dict(MASS, self_check=dict(MASS["self_check"], ok=False))
    assert "自查：没通过" in report._markdown(report_with_mass(tmp_path, bad))


def test_mass_section_when_not_reached(tmp_path):
    rep = report.build_report(tmp_path, tmp_path, failed_step="plan")
    md = report._markdown(rep)
    assert rep["mass"] is None and "## 9. 质量" in md
    assert "质量" not in report.summary_text(rep)
    assert report_with_mass(tmp_path / "w", {})["mass"] is None


def test_overlap_diagnostics():
    d = report.overlap_diagnostics({"pairs": [{"a": "arm_link", "b": "base_link", "adjacent": True, "tri_pairs": 12},
                                              {"a": "base_link", "b": "tool_link", "adjacent": False, "tri_pairs": 3}]})
    assert d.codes() == ["I803", "W806"] and "12 对三角形" in d.items[0].message and "base_link" in d.items[1].message



OVERLAP = {"format": "furdf.overlap", "version": 1, "pose": "cad", "links": 3, "seconds": 0.4,
           "pairs": [{"a": "arm_link", "b": "base_link", "adjacent": True, "tri_pairs": 12}, {"a": "base_link", "b": "tool_link", "adjacent": False, "tri_pairs": 3}]}


def report_with_collision(tmp_path, collision=True, overlap=None, raw=None):
    cfg = library.write_work("arm3", tmp_path)
    build = tmp_path / "cache" / "build"
    assert cli.main(["build", "--config", str(cfg), "--until", "plan"]) == 0
    m = model.load_plan(build / "plan.json")
    m.collision = collision
    model.save_plan(m, build / "plan.json")
    if overlap is not None:
        put(build / "overlap.json", overlap)
    if raw is not None:
        (build / "overlap.json").write_text(raw, encoding="utf-8")
    return report.build_report(build, tmp_path)


def test_collision_section(tmp_path):
    rep = report_with_collision(tmp_path, overlap=OVERLAP)
    assert rep["collision"]["enabled"] is True and rep["collision"]["pairs"] == OVERLAP["pairs"] and rep["collision"]["seconds"] == 0.4
    md = report._markdown(rep)
    sec = md[md.index("## 10. 碰撞"):md.index("## 11. MuJoCo")]
    for must in ("arm_link — base_link：12 对三角形", "base_link — tool_link：3 对三角形", "请核对", "MuJoCo", "运动规划软件"):
        assert must in sec, must
    assert {"I803", "W806"} <= {x["code"] for x in rep["diagnostics"]} and rep["ok"] is True
    assert codes(rep).count("I803") == 1 and "I803" not in [x["code"] for x in rep["_new"]]
    assert "不相邻 link 穿插 1 对" in report.summary_text(rep)


def test_collision_section_off_and_missing(tmp_path):
    rep = report_with_collision(tmp_path, collision=False, overlap=OVERLAP)
    assert rep["collision"] == {"enabled": False} and "collision = false" in report._markdown(rep)
    assert not {"I803", "W806"} & set(codes(rep))                 # 关了碰撞：旧的 overlap.json 不再进诊断
    rep = report_with_collision(tmp_path / "b")
    assert rep["collision"]["pairs"] is None and rep["collision"]["links"] >= 1
    assert report.NOT_BLENDER in report._markdown(rep)
    assert report.build_report(tmp_path / "none", tmp_path)["collision"] is None


def test_collision_section_no_overlaps_and_untrusted_file(tmp_path):
    rep = report_with_collision(tmp_path, overlap=dict(OVERLAP, pairs=[]))
    md = report._markdown(rep)
    assert md[md.index("## 10. 碰撞"):].count("没有。") >= 2 and "不相邻" not in report.summary_text(rep)
    rep = report_with_collision(tmp_path / "b", overlap=dict(OVERLAP, seconds="x", pairs=[3, {"a": "p", "b": "q", "tri_pairs": "z"}, "y"]))
    assert "p — q：0 对三角形" in report._markdown(rep)
    rep = report_with_collision(tmp_path / "c", overlap=dict(OVERLAP, pairs="x"))
    assert rep["collision"]["pairs"] == []


def test_malformed_pairs_are_skipped_everywhere(tmp_path):
    rep = report_with_collision(tmp_path, overlap=dict(OVERLAP, pairs=[{"a": "p", "tri_pairs": 4}, {"b": "q"}, {"a": 1, "b": "q"}] + OVERLAP["pairs"]))
    assert rep["collision"]["pairs"] == OVERLAP["pairs"]
    md = report._markdown(rep)
    assert "None" not in md[md.index("## 10. 碰撞"):md.index("## 11. MuJoCo")]
    assert "不相邻 link 穿插 1 对" in report.summary_text(rep) and codes(rep).count("W806") == 1


def test_corrupt_overlap_json_is_reported(tmp_path):
    rep = report_with_collision(tmp_path, raw="{not json")
    assert "E701" in codes(rep) and rep["collision"]["pairs"] is None and rep["ok"] is False
    assert "E701" in [x["code"] for x in report.new_diagnostics(rep).to_json()]


# ---------------------------------------------------------------- 11. MuJoCo

MJCF_JSON = {"format": "furdf.mjcf", "version": 1, "enabled": True, "base": "fixed", "base_reason": "没有 footprint，按机械臂当固定底座",
             "floor_z_m": -0.012, "floor_source": "构建时算出的地面高度",
             "actuators": [{"joint": "shoulder", "kind": "position", "kp": 0.5, "kv": 0.2, "source": "inertia", "ctrlrange": [-1.0, 1.0], "forcerange": None},
                           {"joint": "wheel", "kind": "velocity", "kp": None, "kv": 0.03, "source": "config", "ctrlrange": None, "forcerange": [-2.0, 2.0]},
                           {"joint": "slide", "kind": "position", "kp": 9.0, "kv": 1.5, "source": "floor", "ctrlrange": [0.0, 0.1], "forcerange": None}],
             "min_mass_links": ["empty_link"], "files": ["arm3.xml", "scene.xml", "meshes/base_link.stl"], "diagnostics": []}
DEC_JSON = {"format": "furdf.decompose", "version": 1, "python": ["/Users/someone/venv/bin/python"], "coacd_version": "1.0.14", "threshold": 0.05, "seed": 1,
            "fat_threshold": 2.0, "sliver_m3": 1e-9, "seconds": 12.5,
            "links": [{"link": "box_link", "key": "k1", "pieces": 1, "dropped": 0, "mesh_m3": 1.0e-5, "pieces_m3": 1.0e-5, "ratio": 1.0, "cached": True, "seconds": 0.0},
                      {"link": "jaw_link", "key": "k2", "pieces": 37, "dropped": 2, "mesh_m3": 1.0e-5, "pieces_m3": 3.0e-5, "ratio": 3.0, "cached": False, "seconds": 9.5},
                      {"link": "open_link", "key": "k3", "pieces": 4, "dropped": 0, "mesh_m3": None, "pieces_m3": 1.0e-5, "ratio": None, "cached": False, "seconds": 3.0},
                      {"link": "mid_link", "key": "k4", "pieces": 2, "dropped": 1, "mesh_m3": 1.0e-5, "pieces_m3": 1.5e-5, "ratio": 1.5, "cached": True, "seconds": 0.0}]}
CHECK_OK = {"format": "furdf.mujoco_check", "version": 1, "status": "ok", "python": ["python3"], "mujoco_version": "4.2.0", "messages": [],
            "box_diffs_mm": {}, "principal_inertia": {}, "mass_kg": {},
            "sim": {"seconds": 2.0, "max_linear_mps": 0.01, "max_angular_rps": 0.02, "root_start_z_m": 0.1, "root_z_m": 0.1, "root_speed_mps": 0.0},
            "diagnostics": []}


def report_with_mujoco(tmp_path, mj=None, mjcf=None, decompose=None, check=None, collision=True, run_diags=None, failed_step=None, extra=()):
    cfg = library.write_work("arm3", tmp_path)
    build = tmp_path / "cache" / "build"
    assert cli.main(["build", "--config", str(cfg), "--until", "plan"]) == 0
    p = model.load_plan(build / "plan.json")
    p.collision = collision
    p.mujoco = {**p.mujoco, **(mj or {})}
    model.save_plan(p, build / "plan.json")
    for name, data in (("mjcf.json", mjcf), ("decompose.json", decompose), ("mujoco_check.json", check)):
        if data is not None:
            put(build / name, data)
    for name, data in extra:
        put(build / name, data)
    return report.build_report(build, tmp_path, run_diags, failed_step)


def mj_section(rep):
    md = report._markdown(rep)
    return md[md.index("## 11. MuJoCo"):md.index("## 12. 提醒")]


def test_mujoco_section_full(tmp_path):
    rep = report_with_mujoco(tmp_path, mjcf=MJCF_JSON, decompose=DEC_JSON, check=CHECK_OK)
    sec = mj_section(rep)
    for must in ("arm3.xml", "scene.xml", "meshes/base_link.stl", "固定底座", "没有 footprint，按机械臂当固定底座", "-12", "构建时算出的地面高度",
                 "| shoulder |", "| wheel |", "empty_link", "MuJoCo 4.2.0", "python3", "通过"):
        assert must in sec, must
    assert "None" not in sec and rep["ok"] is True
    assert rep["mujoco"]["enabled"] is True and rep["mujoco"]["check"]["status"] == "ok"
    print(sec)          # pytest -s 可以看渲染出来的样子


def test_mujoco_section_gravity_source(tmp_path):
    acts = [dict(MJCF_JSON["actuators"][0], source="gravity")]
    assert "按重力算" in mj_section(report_with_mujoco(tmp_path, mjcf=dict(MJCF_JSON, actuators=acts)))


def test_mujoco_section_lists_armature(tmp_path):
    acts = [dict(MJCF_JSON["actuators"][0], armature={"shoulder": 0.00125, "middle": 0.0002})]
    assert "armature）：shoulder 0.00125、middle 0.0002" in mj_section(report_with_mujoco(tmp_path, mjcf=dict(MJCF_JSON, actuators=acts)))


def test_mujoco_section_disabled_one_line(tmp_path):
    rep = report_with_mujoco(tmp_path, mj={"enabled": False}, mjcf=MJCF_JSON, decompose=DEC_JSON, check=CHECK_OK)
    sec = mj_section(rep)
    assert [x for x in sec.splitlines() if x.strip()][1:] == ["已关闭（[mujoco] enabled = false）"]
    assert rep["mujoco"] == {"enabled": False}


def test_mujoco_section_no_actuators(tmp_path):
    rep = report_with_mujoco(tmp_path, mjcf=dict(MJCF_JSON, actuators=[]))
    assert "没有执行器" in mj_section(rep) and "配置里关掉了" not in mj_section(rep)
    rep = report_with_mujoco(tmp_path / "b", mj={"actuators": "none"}, mjcf=dict(MJCF_JSON, actuators=[]))
    assert "配置里关掉了" in mj_section(rep)
    rep = report_with_mujoco(tmp_path / "c", mjcf=dict(MJCF_JSON, min_mass_links=[]))
    assert "没有需要补最小质量的 link" in mj_section(rep)


def test_floor_height_none_has_no_mm_unit(tmp_path):
    sec = mj_section(report_with_mujoco(tmp_path, mjcf=dict(MJCF_JSON, floor_z_m=None)))
    assert "地面高度：无（来源：" in sec and "无 mm" not in sec


def test_check_skipped_shows_reason(tmp_path):
    from furdf.core import mjcheck
    skipped = dict(CHECK_OK, status="skipped", python=None, mujoco_version=None)
    sec = mj_section(report_with_mujoco(tmp_path, mjcf=MJCF_JSON, check=skipped))
    assert mjcheck.I901_MESSAGE in sec
    sec = mj_section(report_with_mujoco(tmp_path / "b", mjcf=MJCF_JSON, check=dict(CHECK_OK, status="unstable", messages=["出现 NaN"])))
    assert "不稳定" in sec and "出现 NaN" in sec and "MuJoCo 4.2.0" in sec
    sec = mj_section(report_with_mujoco(tmp_path / "c", mjcf=MJCF_JSON, check=dict(CHECK_OK, status="compile_error", messages=["bad xml"])))
    assert "编译失败" in sec and "bad xml" in sec
    sec = mj_section(report_with_mujoco(tmp_path / "d", mjcf=MJCF_JSON))
    assert report.NOT_REACHED in sec or report.NOT_BLENDER in sec


def test_section_numbers_and_remind_is_12(tmp_path):
    rep = report_with_mujoco(tmp_path, mjcf=MJCF_JSON)
    md = report._markdown(rep)
    pos = [md.index(h) for h in HEADINGS]
    assert pos == sorted(pos) and "## 11. MuJoCo" in md and "## 12. 提醒" in md and "## 11. 提醒" not in md


def test_collision_section_points_to_section_11(tmp_path):
    rep = report_with_collision(tmp_path, overlap=OVERLAP)
    sec = report._markdown(rep)
    sec = sec[sec.index("## 10. 碰撞"):sec.index("## 11. MuJoCo")]
    assert "MuJoCo 里的情况见第 11 节" in sec and "包成凸包" not in sec


W_MJCF = {"level": "warning", "code": "W902", "where": "", "message": "empty_link 下面质量为 0，补了最小质量", "hint": "h"}
E_CHECK = {"level": "error", "code": "E902", "where": "", "message": "MuJoCo 编译 scene.xml 失败：x", "hint": "h"}


def test_cached_step_diagnostics_still_counted(tmp_path):
    dec = dict(DEC_JSON)
    mjcf = dict(MJCF_JSON, diagnostics=[W_MJCF])
    check = dict(CHECK_OK, status="compile_error", messages=["x"], diagnostics=[E_CHECK])
    rep = report_with_mujoco(tmp_path, mjcf=mjcf, decompose=dec, check=check)           # run_diags 为空：步骤被缓存跳过
    got = codes(rep)
    assert {"W901", "W902", "E902"} <= set(got)          # W901 来自 decompose.json
    assert rep["counts"]["error"] >= 1 and rep["counts"]["warning"] >= 1 and rep["ok"] is False
    assert "[警告 W902]" in report._markdown(rep)


def test_diagnostics_from_run_and_json_counted_once(tmp_path):
    from furdf.core.diag import Diagnostics
    mjcf = dict(MJCF_JSON, diagnostics=[W_MJCF])
    check = dict(CHECK_OK, status="compile_error", messages=["x"], diagnostics=[E_CHECK])
    run = Diagnostics()
    run.extend(decomp.decompose_diagnostics(DEC_JSON))
    run.extend(Diagnostics.from_json([W_MJCF, E_CHECK]))
    rep = report_with_mujoco(tmp_path, mjcf=mjcf, decompose=DEC_JSON, check=check, run_diags=run)
    for c in ("W901", "W902", "E902"):
        assert codes(rep).count(c) == 1, c


def test_disabled_ignores_stale_json_diagnostics(tmp_path):
    mjcf = dict(MJCF_JSON, diagnostics=[W_MJCF])
    check = dict(CHECK_OK, status="compile_error", messages=["x"], diagnostics=[E_CHECK])
    rep = report_with_mujoco(tmp_path, mj={"enabled": False}, mjcf=mjcf, decompose=DEC_JSON, check=check)
    assert not {"W901", "W902", "E902", "I901"} & set(codes(rep)) and rep["ok"] is True


def test_check_diagnostics_recomputed_from_data(tmp_path):
    rep = report_with_mujoco(tmp_path, mjcf=MJCF_JSON, check=dict(CHECK_OK, status="skipped", python=None, mujoco_version=None, diagnostics=[]))
    assert "I901" in codes(rep)                                     # 措辞和判断只在 mjcheck 里一处
    rep = report_with_mujoco(tmp_path / "b", mjcf=MJCF_JSON, check=dict(CHECK_OK, box_diffs_mm={"base_link": 0.5}))
    assert "E901" in codes(rep)


def test_stale_json_after_failed_step_not_used(tmp_path):
    cfg = library.write_work("arm3", tmp_path)
    build = tmp_path / "cache" / "build"
    assert cli.main(["build", "--config", str(cfg), "--until", "plan"]) == 0
    put(build / "decompose.json", DEC_JSON)
    put(build / "mjcf.json", dict(MJCF_JSON, diagnostics=[W_MJCF]))
    rep = report.build_report(build, tmp_path, failed_step="decompose")
    assert "W901" not in codes(rep) and "W902" not in codes(rep)
    rep = report.build_report(build, tmp_path, failed_step="mjcf")          # decompose 在 mjcf 前面，它的文件还算数
    assert "W901" in codes(rep) and "W902" not in codes(rep)


def test_report_inputs_include_new_json(tmp_path):
    from types import SimpleNamespace
    from furdf.core import pipeline
    ctx = SimpleNamespace(build_dir=tmp_path / "b", output_dir=tmp_path / "o")
    names = [p.name for p in pipeline._report_inputs(ctx) if hasattr(p, "name")]
    for n in ("mjcf.json", "decompose.json", "mujoco_check.json"):
        assert n in names, n


def test_obj_links_line_only_when_non_empty(tmp_path):
    sec = mj_section(report_with_mujoco(tmp_path, mjcf=dict(MJCF_JSON, obj_links=["base_link", "arm_link"])))
    assert "超过 MuJoCo 读 STL 的上限（20 万个三角形），写成了 OBJ：base_link、arm_link" in sec
    assert "OBJ" not in mj_section(report_with_mujoco(tmp_path / "b", mjcf=dict(MJCF_JSON, obj_links=[])))
    assert "OBJ" not in mj_section(report_with_mujoco(tmp_path / "c", mjcf=MJCF_JSON))        # 旧的 mjcf.json 没有这个字段
    rep = report_with_mujoco(tmp_path / "d", mjcf=dict(MJCF_JSON, obj_links=["base_link", 3]))
    assert rep["mujoco"]["mjcf"]["obj_links"] == ["base_link"]


def test_python_path_shows_home_as_tilde(tmp_path, monkeypatch):
    home = tmp_path / "home" / "someone"
    monkeypatch.setattr(report.Path, "home", classmethod(lambda cls: home))
    py = [str(home / "venv" / "bin" / "python"), "-I"]
    sec = mj_section(report_with_mujoco(tmp_path / "w", mjcf=MJCF_JSON, check=dict(CHECK_OK, python=py)))
    assert str(home) not in sec and "~" in sec and "venv" in sec
    other = mj_section(report_with_mujoco(tmp_path / "x", mjcf=MJCF_JSON, check=dict(CHECK_OK, python=["/usr/bin/python3"])))
    assert "/usr/bin/python3" in other


def test_tilde_needs_a_path_boundary(monkeypatch):
    monkeypatch.setattr(report.Path, "home", classmethod(lambda cls: report.Path("/Users/a")))
    assert report._tilde("/Users/ab/py") == "/Users/ab/py"
    assert report._tilde("/Users/a/py") == "~/py" and report._tilde("/Users/a") == "~"
    monkeypatch.setattr(report.Path, "home", classmethod(lambda cls: (_ for _ in ()).throw(RuntimeError("no home"))))
    assert report._tilde("/Users/a/py") == "/Users/a/py"


def test_ok_line_says_both_runs_when_sim_load_present(tmp_path):
    load = {"seconds": 2.0, "max_linear_mps": 0.0, "max_angular_rps": 0.0, "root_start_z_m": 0.1, "root_z_m": 0.1, "root_speed_mps": 0.0}
    sec = mj_section(report_with_mujoco(tmp_path, mjcf=MJCF_JSON, check=dict(CHECK_OK, sim_load=load)))
    assert "2 秒仿真稳定（从 CAD 姿态和从加载状态各跑一次）" in sec
    old = mj_section(report_with_mujoco(tmp_path / "b", mjcf=MJCF_JSON, check=CHECK_OK))              # 旧 json 没有 sim_load
    assert "2 秒仿真稳定" in old and "加载状态" not in old
    bad = mj_section(report_with_mujoco(tmp_path / "c", mjcf=MJCF_JSON, check=dict(
        CHECK_OK, status="unstable", messages=["从加载状态（关节全 0）起跑：出现 NaN"], sim_load=load)))
    assert "从加载状态（关节全 0）起跑：出现 NaN" in bad


def test_skipped_line_lists_tried_pythons_and_command(tmp_path, monkeypatch):
    home = tmp_path / "home" / "someone"
    monkeypatch.setattr(report.Path, "home", classmethod(lambda cls: home))
    skipped = dict(CHECK_OK, status="skipped", python=None, mujoco_version=None, tried=[str(home / "py" / "bin" / "python"), "/opt/homebrew/bin/python3"])
    sec = mj_section(report_with_mujoco(tmp_path, mjcf=MJCF_JSON, check=skipped))
    assert "试过的 Python" in sec and "/opt/homebrew/bin/python3" in sec and "-m pip install mujoco" in sec and "--user" not in sec
    assert str(home) not in sec and str(Path("~") / "py" / "bin" / "python") in sec          # 本机写法：Windows 上是 ~\py\bin\python
    old = mj_section(report_with_mujoco(tmp_path / "b", mjcf=MJCF_JSON, check=dict(skipped, tried=None)))
    assert "-m pip install mujoco" in old and "--user" not in old


def test_obj_line_number_follows_the_constant(tmp_path, monkeypatch):
    from furdf.core import mjcf as mj
    monkeypatch.setattr(mj, "STL_MAX_FACES", 123456)
    sec = mj_section(report_with_mujoco(tmp_path, mjcf=dict(MJCF_JSON, obj_links=["base_link"])))
    assert "123456" in sec and "20 万" not in sec


def test_tilde_is_case_insensitive_and_accepts_both_separators_on_windows():
    home = "C:\\Users\\Someone"
    assert report._tilde("c:\\users\\someone\\py\\python.exe", platform="win32", home=home) == "~\\py\\python.exe"
    assert report._tilde("C:/Users/Someone/py/python.exe", platform="win32", home=home) == "~/py/python.exe"
    assert report._tilde("C:\\Users\\Someone", platform="win32", home=home) == "~"
    assert report._tilde("C:\\Users\\SomeoneElse\\py", platform="win32", home=home) == "C:\\Users\\SomeoneElse\\py"
    assert report._tilde("c:/users/someone/py", platform="linux", home="C:/Users/Someone") == "c:/users/someone/py"      # 非 Windows 区分大小写


# ---------------------------------------------------------------- 11. MuJoCo：碰撞块表

def table_rows(sec):
    rows = [[c.strip() for c in x.strip("|").split("|")] for x in sec.splitlines() if x.startswith("| ") and "---" not in x]
    return [r for r in rows if r[0] not in ("link", "关节")]


def piece_rows(sec):
    return [r for r in table_rows(sec) if len(r) == 6]


def test_piece_table_rows_sorted_flagged_and_sourced(tmp_path):
    sec = mj_section(report_with_mujoco(tmp_path, mjcf=MJCF_JSON, decompose=DEC_JSON, check=CHECK_OK))
    assert "| link | 块数 | 胖度 | | 丢掉的薄片 | 来源 |" in sec
    assert piece_rows(sec) == [["jaw_link", "37", "3.00", "⚠", "2", "重新算"],
                               ["mid_link", "2", "1.50", "", "1", "缓存"],
                               ["box_link", "1", "1.00", "", "0", "缓存"],
                               ["open_link", "4", "量不出", "", "0", "重新算"]]
    assert "CoACD 1.0.14" in sec and "coacd_threshold = 0.05" in sec and "凸包" not in sec and "None" not in sec
    assert sec.count("凸分解：") == 1 and "凸分解：CoACD 1.0.14" in sec          # 没有多余的标题行
    print(sec)


def test_piece_table_totals_line(tmp_path):
    rep = report_with_mujoco(tmp_path, mjcf=MJCF_JSON, decompose=DEC_JSON)
    assert "合计 44 块，凸分解用了 12.5 秒" in mj_section(rep)
    d = rep["mujoco"]["decompose"]
    assert d["pieces_total"] == 44 and d["seconds"] == 12.5 and d["coacd_version"] == "1.0.14" and d["threshold"] == 0.05
    assert "k1" not in json.dumps(rep["mujoco"]) and "key" not in d["links"][0]        # 缓存键不进 report.json


def test_python_path_in_decompose_line_shows_tilde(tmp_path, monkeypatch):
    home = tmp_path / "home"
    monkeypatch.setenv("HOME", str(home))
    monkeypatch.setenv("USERPROFILE", str(home))
    dec = dict(DEC_JSON, python=[str(home / "py" / "bin" / "python")])
    rep = report_with_mujoco(tmp_path / "w", mjcf=MJCF_JSON, decompose=dec)
    sec = mj_section(rep)
    assert "Python：~" in sec and str(home) not in sec and str(home) not in json.dumps(rep["mujoco"], ensure_ascii=False)


def test_decompose_failed_section_shows_reason_only(tmp_path):
    e904 = {"level": "error", "code": "E904", "where": "", "message": "没找到装了 coacd 的 Python，没有输出 MuJoCo 文件", "hint": "运行 python3 -m pip install coacd"}
    e905 = {"level": "error", "code": "E905", "where": "link[jaw_link]", "message": "CoACD 分解 jaw_link 失败：超时", "hint": "换小一点的零件"}
    from furdf.core.diag import Diagnostics
    run = Diagnostics.from_json([e904, e905, W_MJCF])
    rep = report_with_mujoco(tmp_path, mjcf=MJCF_JSON, decompose=DEC_JSON, check=CHECK_OK, run_diags=run, failed_step="decompose")
    lines = [x for x in mj_section(rep).splitlines() if x.strip()][1:]
    assert lines == ["凸分解失败，这次没有输出 MuJoCo 文件（上一次的也删掉了）：",
                     "- 没找到装了 coacd 的 Python，没有输出 MuJoCo 文件。运行 python3 -m pip install coacd",
                     "- CoACD 分解 jaw_link 失败：超时。换小一点的零件"]


def test_decompose_failed_without_e904_e905_lists_other_errors(tmp_path):
    from furdf.core.diag import Diagnostics
    run = Diagnostics()
    run.error("E702", "", "读不了文件：x（权限不够）")
    run.warn("W803", "", "不该出现")
    sec = mj_section(report_with_mujoco(tmp_path, mjcf=MJCF_JSON, run_diags=run, failed_step="decompose"))
    lines = [x for x in sec.splitlines() if x.strip()][1:]
    assert lines[0].startswith("凸分解失败") and lines[1:] == ["- 读不了文件：x（权限不够）"] and "不该出现" not in sec
    sec = mj_section(report_with_mujoco(tmp_path / "b", mjcf=MJCF_JSON, failed_step="decompose"))        # 一条诊断都没有
    assert [x for x in sec.splitlines() if x.strip()][1].startswith("凸分解失败") and sec.rstrip().splitlines()[-1].startswith("- ")        # 「：」后面不会是空的


def test_collision_off_says_no_decomposition(tmp_path):
    rep = report_with_mujoco(tmp_path, mjcf=MJCF_JSON, decompose=DEC_JSON, check=CHECK_OK, collision=False)
    sec = mj_section(rep)
    assert "碰撞关掉了，没有做凸分解。" in sec and "| link | 块数" not in sec and "合计" not in sec
    assert "凸分解：" not in sec
    assert "W901" not in codes(rep) and rep["mujoco"]["decompose"] is None


def test_w901_counted_when_decompose_step_skipped(tmp_path):
    rep = report_with_mujoco(tmp_path, mjcf=MJCF_JSON, decompose=DEC_JSON, check=CHECK_OK)          # run_diags 为空
    w = [x for x in rep["diagnostics"] if x["code"] == "W901"]
    assert len(w) == 1 and "jaw_link" in w[0]["message"] and rep["counts"]["warning"] >= 1
    assert "[警告 W901]" in report._markdown(rep)


def test_disabled_ignores_stale_decompose_json(tmp_path):
    rep = report_with_mujoco(tmp_path, mj={"enabled": False}, mjcf=MJCF_JSON, decompose=DEC_JSON, check=CHECK_OK)
    assert "W901" not in codes(rep) and rep["mujoco"] == {"enabled": False}


def test_report_inputs_include_decompose_json(tmp_path):
    from types import SimpleNamespace
    from furdf.core import pipeline
    ctx = SimpleNamespace(build_dir=tmp_path / "b", output_dir=tmp_path / "o")
    assert "decompose.json" in [p.name for p in pipeline._report_inputs(ctx) if hasattr(p, "name")]


def test_hull_json_ignored(tmp_path):
    old = {"format": "furdf.hull", "version": 1, "threshold": 2.0, "links": [{"link": "jaw_link", "hull_m3": 3.0e-5, "mesh_m3": 1.0e-5, "ratio": 3.0}]}
    rep = report_with_mujoco(tmp_path, mjcf=MJCF_JSON, extra=[("hull.json", old)])
    assert "W901" not in codes(rep) and "jaw_link" not in mj_section(rep) and "hull" not in rep["mujoco"]
    sec = mj_section(rep)
    assert "凸分解：\n这次没有在 Blender 里运行" in sec          # 缺文件时标题留着，不然那句看不出缺的是什么
    assert "没有在 Blender 里运行" in sec          # collision 开着、没有 decompose.json：沿用「没有 Blender」那句


def test_damaged_decompose_json_does_not_crash(tmp_path):
    dec = dict(DEC_JSON, python="x", seconds="a", links=[3, {"link": 5}, {"link": "ok_link", "pieces": "x", "dropped": None, "ratio": "y", "cached": 1},
                                                       {"link": "jaw_link", "pieces": 2, "dropped": 0, "ratio": 3.0, "cached": False}])
    rep = report_with_mujoco(tmp_path, mjcf=MJCF_JSON, decompose=dec)
    sec = mj_section(rep)
    assert "None" not in sec and "ok_link" in sec and "jaw_link" in sec and "合计 2 块" in sec
    rep = report_with_mujoco(tmp_path / "b", mjcf=MJCF_JSON, decompose={"links": "x"})
    assert "None" not in mj_section(rep)


def test_collision_piece_files_collapse_to_one_line(tmp_path):
    pieces = [f"meshes/collision/jaw_link.c{i}.stl" for i in range(40)]
    files = ["arm3.xml", "scene.xml", "meshes/base_link.stl", "meshes/jaw_link.stl", *pieces]
    rep = report_with_mujoco(tmp_path, mjcf=dict(MJCF_JSON, files=files))
    sec = mj_section(rep)
    assert sec.count("- meshes/collision/") == 1 and "- meshes/collision/（40 个碰撞块，每个 link 几块见下面的表）" in sec and ".c0.stl" not in sec
    assert all(x in sec for x in ("- arm3.xml", "- meshes/base_link.stl", "- meshes/jaw_link.stl"))
    lines = sec.splitlines()
    assert lines.index("- meshes/collision/（40 个碰撞块，每个 link 几块见下面的表）") == lines.index("- meshes/jaw_link.stl") + 1          # 排在别的文件后面
    assert rep["mujoco"]["mjcf"]["files"] == files          # report.json 里的清单是完整的


def test_no_collision_line_without_pieces(tmp_path):
    sec = mj_section(report_with_mujoco(tmp_path, mjcf=MJCF_JSON))
    assert "meshes/collision" not in sec and "个碰撞块" not in sec


def test_report_has_no_home_path_after_a_failed_decompose_and_a_crashed_check(tmp_path, monkeypatch):
    from furdf.core import decomp, mjcheck
    monkeypatch.setattr(Path, "home", classmethod(lambda cls: Path("/Users/ann")))
    d = Diagnostics()
    decomp._fail(d, "base_link", "子进程退出码 1：File \"/Users/ann/venv/p.py\", line 1", 0.05)
    rep = report_with_mujoco(tmp_path, run_diags=d, failed_step="decompose", mj={"enabled": True})
    crashed = mjcheck._crashed(["/usr/bin/python3"], ['File "/Users/ann/venv/x.py"'], [])
    rep2 = report_with_mujoco(tmp_path / "b", mjcf=MJCF_JSON, check={**CHECK_OK, **crashed, "diagnostics": mjcheck.mujoco_diagnostics(crashed).to_json()})
    for r in (rep, rep2):
        assert "/Users/ann" not in mj_section(r) and "/Users/ann" not in json.dumps(r["diagnostics"], ensure_ascii=False)
    assert "~/venv/p.py" in mj_section(rep)


def test_decompose_failure_line_has_no_double_full_stop(tmp_path):
    d = Diagnostics()
    d.error("E905", "link[a]", "CoACD 分解 a 失败：这个 link 的网格有问题。", "去看看")
    d.error("E905", "link[b]", "CoACD 分解 b 失败：超时", "调大")
    sec = mj_section(report_with_mujoco(tmp_path, run_diags=d, failed_step="decompose", mj={"enabled": True}))
    assert "。。" not in sec and "失败：超时。调大" in sec


# ---- 电机型号 ----
J1 = "effort = 50, velocity_deg_s = 180 }\n[[joint]]\nname = \"joint2\""   # joint1 的手写力矩和转速
J2 = "zero_offset_deg = 30\nlimit = { lower_deg = -90, upper_deg = 90, effort = 50, velocity_deg_s = 180 }"


def motored_arm(tmp_path, edits):
    """arm3 场景改几处配置后完整构建（不要 Blender），返回 (report.json, report.md)。edits：[(原文, 换成)]。"""
    cfg = library.write_work("arm3", tmp_path)
    write_motor(tmp_path)
    text = cfg.read_text(encoding="utf-8")
    for old, new in edits:
        assert text.count(old) == 1, old
        text = text.replace(old, new)
    cfg.write_text(text, encoding="utf-8")
    assert cli.main(["build", "--config", str(cfg)]) == 0
    return json.loads((tmp_path / "report.json").read_text(encoding="utf-8")), (tmp_path / "report.md").read_text(encoding="utf-8")


def joint_block(md, name):
    block = md[md.index(f"- {name}（"):]
    return block[:block.index("轴的依据")]


def test_joint_lines_show_motor_and_sources(tmp_path, fake_coacd):
    rep, md = motored_arm(tmp_path, [(J1, J1.replace("effort = 50, velocity_deg_s = 180 }", 'velocity_deg_s = 90 }\nmotor = "test_servo"')),
                                     (J2, J2.replace(", effort = 50, velocity_deg_s = 180 }", ' }\nmotor = "test_servo"'))])
    assert "  - 电机 test_servo：最大力矩 2.94 N·m（型号），最高转速 90 °/s（手写）" in joint_block(md, "joint1").splitlines()
    assert "  - 电机 test_servo：最大力矩 2.94 N·m（型号），最高转速 270 °/s（型号）" in joint_block(md, "joint2").splitlines()
    by = {j["name"]: j for j in rep["joints"]}
    assert by["joint1"]["motor"] == {"model": "test_servo", "effort": 2.94, "velocity_deg_s": pytest.approx(90.0),
                                     "effort_from": "motor", "velocity_from": "limit"}
    assert "motor" not in by["joint3"] and "电机" not in joint_block(md, "joint3")


def test_report_says_hand_written_effort_wins(tmp_path, fake_coacd):   # 旧的 limit 里还留着抄来的 effort = 10
    rep, md = motored_arm(tmp_path, [(J1, J1.replace("effort = 50, velocity_deg_s = 180 }", 'effort = 10 }\nmotor = "test_servo"'))])
    line, = [x for x in joint_block(md, "joint1").splitlines() if x.startswith("  - 电机")]
    assert "10 N·m（手写）" in line and "2.94" not in line and "270 °/s（型号）" in line
    assert rep["joints"][0]["motor"]["effort"] == 10 and rep["joints"][0]["motor"]["effort_from"] == "limit"


def test_wheel_has_motor_line_but_no_limit_line(tmp_path, fake_coacd):
    cfg = library.write_work("wheeled", tmp_path)
    write_motor(tmp_path)
    text = cfg.read_text(encoding="utf-8").replace('name = "wheel_1_joint"\n', 'name = "wheel_1_joint"\nmotor = "test_servo"\n')
    cfg.write_text(text, encoding="utf-8")
    build = tmp_path / "cache" / "build"
    build.mkdir(parents=True, exist_ok=True)
    put(build / "mesh_stats.json", {"format": "furdf.mesh_stats", "version": 1, "ground_lowest_mm": 2.0})
    assert cli.main(["build", "--config", str(cfg)]) == 0
    md = (tmp_path / "report.md").read_text(encoding="utf-8")
    block = joint_block(md, "wheel_1_joint")
    assert "  - 电机 test_servo：最大力矩 2.94 N·m（型号），最高转速 270 °/s（型号）" in block.splitlines() and "限位" not in block


def test_motors_listed_once_per_model(tmp_path, fake_coacd):
    small = write_motor(tmp_path, "small_servo", effort=1.5, status="unverified")
    small.write_text("".join(x for x in small.read_text(encoding="utf-8").splitlines(keepends=True) if not x.startswith("armature")), encoding="utf-8")
    j3 = "effort = 20, velocity_deg_s = 360 }"
    rep, md = motored_arm(tmp_path, [(J1, J1.replace("effort = 50, velocity_deg_s = 180 }", 'velocity_deg_s = 90 }\nmotor = "test_servo"')),
                                     (J2, J2 + '\nmotor = "test_servo"'), (j3, j3 + '\nmotor = "small_servo"')])
    assert rep["motors"] == [
        {"model": "test_servo", "status": "verified", "armature_kg_m2": 0.028, "source": "测试", "armature_source": "测试"},
        {"model": "small_servo", "status": "unverified", "armature_kg_m2": None, "source": "测试", "armature_source": None}]
    sec = md[md.index("## 4. 关节"):md.index("## 5. 传感器")].rstrip()
    assert sec.endswith("\n\n用到的电机型号：\n"
                        "- test_servo（已核实）：转子惯量 0.028 kg·m²；力矩和转速的出处：测试；转子惯量的出处：测试\n"
                        "- small_servo（没核实）：没有转子惯量；力矩和转速的出处：测试")


def test_no_motor_adds_nothing(tmp_path, fake_coacd):
    rep, md = motored_arm(tmp_path, [])
    assert "motors" not in rep and all("motor" not in j for j in rep["joints"])
    assert "电机" not in md


def test_report_files_hide_home(tmp_path, monkeypatch):
    home = tmp_path / "someone"
    monkeypatch.setattr(Path, "home", classmethod(lambda cls: home))
    work = home / "work"
    work.mkdir(parents=True)
    cfg = library.write_work("arm3", work)
    assert cli.main(["build", "--config", str(cfg)]) == 0
    rep = report.build_report(work / "cache" / "build", work)
    hint = mjcheck.install_hint([str(home / "py" / "bin" / "python3")])
    command = re.search(r'"(?:\$HOME|%USERPROFILE%)[^"]*"', hint).group()          # 要用户照抄的命令
    d = Diagnostics()
    d.warn("W903", "", f"读不了 {work / 'a.stl'}", hint)
    rep["diagnostics"] += d.to_json()
    before = json.dumps(rep, ensure_ascii=False)
    report.write_report(rep, work)
    assert json.dumps(rep, ensure_ascii=False) == before and rep["output_dir"] == str(work)    # 传进来的 dict 不改
    data = json.loads((work / "report.json").read_text(encoding="utf-8"))
    md = (work / "report.md").read_text(encoding="utf-8")
    short = str(Path("~") / "work")
    assert data["output_dir"] == short and data["diagnostics"][-1]["hint"] == hint
    for text in (json.dumps(data, ensure_ascii=False), md):
        assert json.dumps(str(home))[1:-1] not in text and str(home) not in text
    assert str(Path(short) / "a.stl") in md and command in md


def test_summary_shows_the_real_output_path(tmp_path, monkeypatch):
    home = tmp_path / "someone"
    monkeypatch.setattr(Path, "home", classmethod(lambda cls: home))
    work = home / "work"
    work.mkdir(parents=True)
    cfg = library.write_work("arm3", work)
    assert cli.main(["build", "--config", str(cfg)]) == 0
    on_disk = json.loads((work / "report.json").read_text(encoding="utf-8"))
    want = f"报告：{work / 'report.md'}"
    assert report.summary_text(on_disk, output_dir=work).endswith(want)
    status = lambda: launcher.read_status(work / "cache" / "build")["summary"]
    assert status().endswith(want)                                    # 第一次构建
    assert cli.main(["build", "--config", str(cfg)]) == 0
    assert status().endswith(want)                                    # 报告步骤跳过时从 report.json 读回来的也一样


def test_report_json_hides_the_real_path_of_a_symlinked_home(tmp_path, monkeypatch):
    real = tmp_path / "disk" / "someone"
    (real / "work").mkdir(parents=True)
    link = tmp_path / "someone"
    try:
        link.symlink_to(real, target_is_directory=True)
    except OSError:
        pytest.skip("这台机器建不了软链接")
    monkeypatch.setattr(Path, "home", classmethod(lambda cls: link))
    cfg = library.write_work("arm3", link / "work")
    assert cli.main(["build", "--config", str(cfg)]) == 0
    data = json.loads((link / "work" / "report.json").read_text(encoding="utf-8"))
    assert data["output_dir"].startswith("~"), data["output_dir"]


def test_mimic_leader_with_motor_shows_the_total_armature(tmp_path, fake_coacd):
    rep, md = motored_arm(tmp_path, [(J1, J1.replace("velocity_deg_s = 180 }", 'velocity_deg_s = 180 }\nmotor = "test_servo"')),
                                     ('name = "joint2"\n', 'name = "joint2"\nmimic = { joint = "joint1" }\n')])
    xml = ET.parse(tmp_path / "arm3.xml")
    total = float(next(e for e in xml.iter("joint") if e.get("name") == "joint1" and e.get("type")).get("armature"))
    comp = next(a for a in rep["mujoco"]["mjcf"]["actuators"] if a["joint"] == "joint1")["armature"]["joint1"]
    want = f"joint1 {comp:.4g}（再加转子惯量 0.028，MJCF 里写 {total:.6g}）"
    assert want in md, md[md.index("## 11. MuJoCo"):md.index("## 12. 提醒")]

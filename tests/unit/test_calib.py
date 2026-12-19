import math
import pytest
from furdf.core.calib import append_entry, apply_calib
from furdf.core.config import CalibEntry, load_calib
from furdf.core.diag import Diagnostics
from furdf.core.tree import fk
from helpers.build import jm, near

def chain():
    return [jm("yaw_joint", "continuous", "base", "yaw", (0, 0, 300), axis=(0, 0, 1)), jm("lidar_joint", "fixed", "yaw", "lidar", (100, 0, 50)),
            jm("imu_joint", "fixed", "lidar", "imu", (11.0, 23.29, -44.12))]
NAMES = ["base", "yaw", "lidar", "imu"]

def entry(frame="lidar", rel="base", xyz=(2, 103, 349), rpy_deg=(0, 0, 91), q={"yaw_joint": 90.0}, i=0):
    return CalibEntry(frame=frame, aliases=(), relative_to=rel, xyz=xyz, rpy=tuple(math.radians(v) for v in rpy_deg),
                      joint_positions=dict(q), source="t", where=f"calib.frame[{i}]")

def apply(entries, aliases=None):
    js = chain(); d = Diagnostics(); return js, apply_calib(js, "base", NAMES, entries, aliases or {}, d), d

def test_across_moving_joint():
    js, diffs, d = apply([entry(frame="livox_frame")], {"livox_frame": "lidar"}); o = js[1].origin
    assert near(o.origin, (103, -2, 49), 1e-9) and near(o.x, (math.cos(math.radians(1)), math.sin(math.radians(1)), 0), 1e-12)
    assert js[1].calibrated and not js[0].calibrated and js[2] == chain()[2]  # imu 自己的 origin 不变：跟着 lidar 一起走
    assert diffs[0]["frame"] == "lidar" and diffs[0]["superseded"] == 0 and d.codes() == ["I501"]
    assert diffs[0]["d_pos_mm"] == pytest.approx(math.sqrt(14), abs=1e-9) and diffs[0]["d_ang_deg"] == pytest.approx(1.0, abs=1e-9)
    assert near(fk(js, "base", {"yaw_joint": math.pi / 2})["lidar"].origin, (2, 103, 349), 1e-9)  # 量的时候什么样，现在还是什么样

def test_default_reference_is_parent():
    js, diffs, d = apply([entry(rel=None, xyz=(103, -2, 49), rpy_deg=(0, 0, 1), q={})])
    assert near(js[1].origin.origin, (103, -2, 49), 1e-12) and not d.has_errors
    assert diffs[0]["relative_to"] == "yaw"  # 没写参照：差值行写 lidar 的父 link 名，不写 None

@pytest.mark.parametrize("kw, code", [({"q": {}}, "E501"), ({"frame": "nope"}, "E502"), ({"rel": "nope"}, "E502"), ({"frame": "base"}, "E502"),
                                      ({"rel": "imu"}, "E502")])  # 最后一条：参照是 lidar 自己的下游，改 lidar_joint 不影响两者的相对位姿
def test_errors_leave_joints_untouched(kw, code):
    js, diffs, d = apply([entry(**kw)])
    assert diffs == [] and d.codes() == [code] and js == chain() and (code != "E501" or d.items[0].candidates == ("yaw_joint",))

def test_large_difference_warns_but_applies():
    js, _, d = apply([entry(xyz=(0, 125, 350), rpy_deg=(0, 0, 90))])  # 差 25 mm > 20 mm
    assert sorted(d.codes()) == ["I501", "W501"] and js[1].calibrated

def test_same_frame_twice_last_one_wins():  # Review Focus 2
    js, diffs, d = apply([entry(xyz=(900, 900, 900), i=0), entry(i=1)])
    assert near(js[1].origin.origin, (103, -2, 49), 1e-9) and len(diffs) == 1 and diffs[0]["superseded"] == 1
    assert d.codes() == ["I501"] and d.items[0].where == "calib.frame[1]"  # 被盖掉的那条不参与 W501

def test_contradicting_entries_report_e504():  # a 相对 b、b 相对 a 两条对不上 1 mm：后做的那条总把先做的破坏
    js = [jm("ja", "fixed", "base", "a", (100, 0, 0)), jm("jb", "fixed", "base", "b", (0, 100, 0))]; d = Diagnostics()
    es = [entry("a", "b", (101, -100, 0), (0, 0, 0), {}, 0), entry("b", "a", (-100, 100, 0), (0, 0, 0), {}, 1)]  # 对得上的话第二条应是 (-101, 100, 0)
    diffs = apply_calib(js, "base", ["base", "a", "b"], es, {}, d)  # 不抛异常
    assert sorted(d.codes()) == ["E504", "I501", "I501"] and len(diffs) == 2 and js[0].calibrated and js[1].calibrated  # 不回滚
    e = next(i for i in d.items if i.code == "E504"); assert e.where == "calib.frame[0]" and "relative_to" in e.hint  # 提示拆环
    # 依赖成环（jb 在 b→a 的路上、ja 在 a→b 的路上），都离根 1 个关节，按文件顺序先做 a：ja → (101, 0, 0)；再做 b：jb → (1, 100, 0)。
    # 复核：a 相对 b 变回 (100, −100, 0)，残差 1 mm → E504 在 frame[0]；b 相对 a 是 (−100, 100, 0)，对得上

def test_dependent_entries_follow_dependency_order():  # 计划 0 §9.13：jb 在 b→a 的路上，A 依赖 B，先做 B
    js = [jm("ja", "fixed", "base", "a", (100, 0, 0)), jm("jc", "fixed", "base", "c", (0, 100, 0)), jm("jb", "fixed", "c", "b")]; d = Diagnostics()
    es = [entry("a", "b", (101, -100, 0), (0, 0, 0), {}, 0), entry("b", "base", (0, 102, 0), (0, 0, 0), {}, 1)]  # 文件里 A 在前，a 离根也更近
    diffs = apply_calib(js, "base", ["base", "a", "c", "b"], es, {}, d)
    assert near(js[0].origin.origin, (101, 2, 0), 1e-9) and near(js[2].origin.origin, (0, 2, 0), 1e-9) and js[1] == jm("jc", "fixed", "base", "c", (0, 100, 0))
    assert d.codes() == ["I501", "I501"] and sorted(i.where for i in d.items) == ["calib.frame[0]", "calib.frame[1]"]  # 没有 E504
    assert {r["frame"]: r["d_pos_mm"] for r in diffs} == pytest.approx({"a": 1.0, "b": 2.0}, abs=1e-9)  # 对纯 CAD 算：a 相对 b 原本是 (100, −100, 0)
    # 按旧规则先做 A：ja → (101, 0, 0)，再做 B：jb → (0, 2, 0)，a 相对 b 成了 (101, −102, 0)，残差 2 mm

def test_orientation_only_contradiction_reports_e504():  # 位置残差 0、角度残差 1°：只比位置会漏掉
    js = [jm("ja", "fixed", "base", "a", (0, 0, 100)), jm("jb", "fixed", "base", "b")]; d = Diagnostics()
    es = [entry("a", "b", (0, 0, 100), (0, 0, 1), {}, 0), entry("b", "a", (0, 0, -100), (0, 0, 0), {}, 1)]  # 对得上的话第二条 rpy 应是 (0, 0, −1)
    diffs = apply_calib(js, "base", ["base", "a", "b"], es, {}, d)
    assert sorted(d.codes()) == ["E504", "I501", "I501"] and next(i for i in d.items if i.code == "E504").where == "calib.frame[0]"
    assert near(js[0].origin.origin, (0, 0, 100), 1e-9) and near(js[1].origin.origin, (0, 0, 0), 1e-9)  # 位置两条都对得上
    assert near(js[1].origin.x, (math.cos(math.radians(1)), math.sin(math.radians(1)), 0), 1e-12)
    assert {r["frame"]: r["d_ang_deg"] for r in diffs} == pytest.approx({"a": 1.0, "b": 0.0}, abs=1e-9)
    # 成环，按文件顺序先做 a：ja 转 1°；再做 b：jb 跟着 ja 转 1°。复核 a 相对 b：位置 (0, 0, 100) 残差 0，朝向 0° 而记录要 1°，残差 1°

def test_prismatic_joint_position_is_mm():  # 标定文件 joint_positions = { slide = 25 }：滑动关节按 25 mm 换算
    js = [jm("slide", "prismatic", "base", "carriage", (0, 0, 100), axis=(1, 0, 0)), jm("cam_joint", "fixed", "carriage", "cam", (10, 0, 20))]; d = Diagnostics()
    diffs = apply_calib(js, "base", ["base", "carriage", "cam"], [entry("cam", "base", (36, 1, 120), (0, 0, 0), {"slide": 25}, 0)], {}, d)
    assert near(js[1].origin.origin, (11, 1, 20), 1e-9) and js[0] == jm("slide", "prismatic", "base", "carriage", (0, 0, 100), axis=(1, 0, 0))
    assert d.codes() == ["I501"] and diffs[0]["d_pos_mm"] == pytest.approx(math.sqrt(2), abs=1e-9)  # CAD 推算 (35, 0, 120)，量到 (36, 1, 120)
    # 滑块在 (25, 0, 100)：新 origin = (36, 1, 120) − (25, 0, 100)。当成 m 会得 (−24964, 1, 20)，当成度（0.436 mm）会得 (35.564, 1, 20)

def test_append_keeps_every_existing_byte(tmp_path):
    p = tmp_path / "calib.toml"
    before = "\ufeff# 手写的注释\r\n[[frame]]\r\nframe = \"imu\"\r\nxyz_mm = [1, 2, 3]\r\nrpy_deg = [0, 0, 0]".encode("utf-8")  # BOM、CRLF、结尾没有换行
    p.write_bytes(before)
    append_entry(p, "lidar", "base", (0.123, -0.004, 0.456), "m", (0.01, -0.78, 0.0), "rad", {"yaw_joint": 90.0}, 'solve "v2" \\ 路径')
    after = p.read_bytes()
    assert after.startswith(before) and after[len(before):].startswith(b"\n\n[[frame]]\n") and after.endswith(b"\n")
    d = Diagnostics(); es = load_calib(p, d)
    assert not d.has_errors and len(es) == 2 and (es[1].frame, es[1].relative_to, es[1].source) == ("lidar", "base", 'solve "v2" \\ 路径')
    assert near(es[1].xyz, (123.0, -4.0, 456.0), 1e-9) and es[1].rpy == (0.01, -0.78, 0.0) and es[1].joint_positions == {"yaw_joint": 90.0}

def test_append_creates_file_and_rejects_unknown_unit(tmp_path):
    p = tmp_path / "c.toml"; append_entry(p, "lidar", None, (1, 2, 3), "mm", (0, 0, 90), "deg", {}, "")
    t = p.read_text(encoding="utf-8")
    assert "relative_to" not in t and "joint_positions" not in t and "xyz_mm = [1, 2, 3]" in t and "rpy_deg = [0, 0, 90]" in t
    with pytest.raises(ValueError): append_entry(p, "lidar", None, (1, 2, 3), "cm", (0, 0, 0), "deg", {}, "")
    assert p.read_text(encoding="utf-8") == t

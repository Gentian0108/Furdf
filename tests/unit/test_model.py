import json
import math

import pytest

from furdf.core import config, model, vec
from furdf.core.diag import Diagnostics, FurdfError
from furdf.core.kinds.grounds import GroundSpec
from furdf.core.kinds.joint_types import Limit, Mimic
from furdf.core.model import BuildPlan, Inertial, ClaimReport, JointModel, LinkModel, MeshRef, MotorUse, RobotModel
from furdf.core.names import PartPattern
from furdf.core.vec import Frame

PLAN_KEYS = {"format", "version", "robot", "front", "up", "mesh_max_dev_mm", "mesh_uri", "base_link", "footprint", "ground", "links", "joints",
             "meshes", "claims", "calib_diffs", "diagnostics", "deferred_calib", "sensor_checks",
             "inertials", "mass_report", "collision", "gazebo", "extra_xml", "mujoco", "visual_colors", "poses"}


def sample_plan():
    d = Diagnostics()
    d.info("I303", "joint[j1].axis", "按默认规则取 +z 一侧")
    ground = GroundSpec("lowest_of", (PartPattern("name", ("轮*",), None, "轮*"),), None)
    links = [LinkModel("base_link", Frame.identity(), (0.2, 0.4, 0.6, 1.0), False, None),
             LinkModel("tool_link", Frame.from_xyz_rpy((1.5, -2.25, 47.0), (0.1, 0.2, 0.3)), None, True, "demo_lidar")]
    joints = [JointModel("j1", "revolute", "base_link", "tool_link", Frame.from_xyz_rpy((0.0, 0.0, 100.0), (0.0, 0.0, 0.5)), (0.0, 0.0, 1.0),
                         Limit(-1.0, 1.0, 100.0, math.pi, True), Mimic("j0", -1.0, 0.25), 0.5, True,
                         {"direction": "explicit", "axis_anchor": "cylinder r=12.5 mm @ 轴承座:1"})]
    meshes = {"base_link": [MeshRef("K1", 0, "00001.stl", 1.0, vec.mat4_identity(), False, ("底盘:1", "轮组:2"), True)], "tool_link": []}
    claims = ClaimReport({"base_link": 3}, [{"path": ["底盘:1", "轮组:2"], "body": None, "winner": "tool_link", "loser": "base_link", "by": "rule"}], [],
                         [{"path": ["辅助:1"], "pattern": "辅助*"}], [], ["link[x].parts[0]"])
    diffs = [{"frame": "tool_link", "d_pos_mm": 0.5, "d_ang_deg": 0.1, "source": "x"}]
    plan = BuildPlan("bench_arm", (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.1, "relative", "base_link", True, ground, links, joints, meshes, claims, diffs, d)
    assert plan.deferred_calib == [] and plan.sensor_checks == []
    plan.deferred_calib.append({"frame": "tool_link", "relative_to": "base_footprint"})
    plan.sensor_checks.append({"sensor": "lidar_link", "ok": True})
    return plan


def test_plan_roundtrip(tmp_path):
    p = tmp_path / "中文" / "plan.json"
    p.parent.mkdir()
    plan = sample_plan()
    model.save_plan(plan, p)
    text = p.read_text(encoding="utf-8")
    raw = json.loads(text)
    assert list(raw)[:2] == ["format", "version"] and (raw["format"], raw["version"]) == ("furdf.plan", 2) and set(raw) == PLAN_KEYS
    assert "底盘:1" in text and not (tmp_path / "中文" / "plan.json.tmp").exists()
    assert raw["links"][0]["cad_frame"] == {"origin": [0, 0, 0], "x": [1, 0, 0], "y": [0, 1, 0], "z": [0, 0, 1]}
    back = model.load_plan(p)
    assert back == plan
    assert isinstance(back.joints[0].axis, tuple) and isinstance(back.meshes["base_link"][0].instance_path, tuple)
    assert isinstance(back.links[0].color, tuple) and back.links[1].color is None and isinstance(back.ground.patterns[0], PartPattern)


def test_model_roundtrip_and_version_check(tmp_path):
    plan = sample_plan()
    fp = LinkModel(model.FOOTPRINT_LINK, Frame.from_xyz_rpy((0.0, 0.0, -16.9), (0.0, 0.0, 0.0)), None, True, None)
    fj = JointModel(model.FOOTPRINT_JOINT, "fixed", model.FOOTPRINT_LINK, "base_link", Frame.from_xyz_rpy((0.0, 0.0, 16.9), (0.0, 0.0, 0.0)),
                    None, None, None, 0.0, False, {})
    m = RobotModel(plan, -16.9, [fp] + plan.links, [fj] + plan.joints, model.FOOTPRINT_LINK)
    p = tmp_path / "model.json"
    model.save_model(m, p)
    text = p.read_text(encoding="utf-8")
    assert model.load_model(p) == m and json.loads(text)["format"] == "furdf.model"
    assert (model.FOOTPRINT_LINK, model.FOOTPRINT_JOINT) == (config.FOOTPRINT_LINK, config.FOOTPRINT_JOINT) == ("base_footprint", "base_footprint_joint")
    bad = tmp_path / "bad.json"
    for loader, content in [(model.load_plan, text),
                            (model.load_model, text.replace('"version": 2', '"version": 1', 1)),
                            (model.load_model, "{不是 JSON"), (model.load_model, "[]"), (model.load_model, '{"format": "furdf.model", "version": 1}')]:
        bad.write_text(content, encoding="utf-8")
        with pytest.raises(FurdfError) as e:
            loader(bad)
        assert e.value.diagnostics.codes() == ["E701"] and "bad.json" in e.value.diagnostics.items[0].message
    with pytest.raises(FurdfError) as e:
        model.load_plan(tmp_path / "没有.json")
    assert e.value.diagnostics.codes() == ["E702"]
    bad.write_bytes(b"\xff\xfe\x00bad")  # 不是 UTF-8
    with pytest.raises(FurdfError) as e:
        model.load_model(bad)
    assert e.value.diagnostics.codes() == ["E701"]
    bad.write_text('{"format": "furdf.plan", "version": true}', encoding="utf-8")  # True 不当 1
    with pytest.raises(FurdfError) as e:
        model.load_plan(bad)
    assert e.value.diagnostics.codes() == ["E701"]
    (tmp_path / "dir.json").mkdir()
    with pytest.raises(FurdfError) as e:
        model.load_plan(tmp_path / "dir.json")
    assert e.value.diagnostics.codes() == ["E702"]


def test_plan_round_trip_keeps_inertials_and_new_fields(tmp_path):
    p = sample_plan()
    p.inertials = {"base_link": Inertial(0.5, (10.0, 0.0, -2.5), (1000.0, 2000.0, 3000.0, -10.0, 20.0, -30.0))}
    p.mass_report = {"total_kg": 0.5}; p.collision = False; p.gazebo = {"mu1": 0.8}; p.extra_xml = "<gazebo/>"
    model.save_plan(p, tmp_path / "plan.json"); q = model.load_plan(tmp_path / "plan.json")
    assert (q.inertials, q.mass_report, q.collision, q.gazebo, q.extra_xml) == (p.inertials, p.mass_report, False, {"mu1": 0.8}, "<gazebo/>")
    assert isinstance(q.inertials["base_link"].com, tuple)
    assert json.loads((tmp_path / "plan.json").read_text(encoding="utf-8"))["version"] == 2


def test_old_version_1_plan_and_missing_new_keys_are_e701(tmp_path):
    model.save_plan(sample_plan(), tmp_path / "plan.json")
    raw = json.loads((tmp_path / "plan.json").read_text(encoding="utf-8"))
    for mutate in (lambda d: d.update(version=1), lambda d: d.pop("inertials"), lambda d: d.pop("extra_xml")):
        d = dict(raw); mutate(d)
        (tmp_path / "bad.json").write_text(json.dumps(d), encoding="utf-8")
        with pytest.raises(FurdfError) as e:
            model.load_plan(tmp_path / "bad.json")
        assert e.value.diagnostics.codes() == ["E701"]


def test_plan_without_mujoco_field_reads_defaults(tmp_path):
    model.save_plan(sample_plan(), tmp_path / "plan.json")
    raw = json.loads((tmp_path / "plan.json").read_text(encoding="utf-8"))
    raw.pop("mujoco", None)
    (tmp_path / "old.json").write_text(json.dumps(raw), encoding="utf-8")
    q = model.load_plan(tmp_path / "old.json")
    assert q.mujoco == {"enabled": True, "base": "auto", "actuators": "auto", "response_hz": 5.0, "coacd_threshold": 0.05,
                        "mjx": False, "max_hulls_per_link": None, "overrides": {}, "exclude_contacts": [], "connects": [], "wheels": []}
    assert raw["version"] == model.VERSION


def test_plan_without_coacd_threshold_reads_default(tmp_path):
    p = sample_plan()
    p.mujoco = {"enabled": False, "base": "free", "actuators": "none", "response_hz": 7.5, "overrides": {}}
    model.save_plan(p, tmp_path / "plan.json")
    raw = json.loads((tmp_path / "plan.json").read_text(encoding="utf-8"))
    raw["mujoco"].pop("coacd_threshold", None)
    (tmp_path / "old.json").write_text(json.dumps(raw), encoding="utf-8")
    q = model.load_plan(tmp_path / "old.json")
    assert q.mujoco["coacd_threshold"] == 0.05 and q.mujoco["base"] == "free" and q.mujoco["response_hz"] == 7.5


def test_plan_mujoco_round_trips(tmp_path):
    p = sample_plan()
    p.mujoco = {"enabled": False, "base": "free", "actuators": "none", "response_hz": 7.5, "coacd_threshold": 0.2,
                "mjx": True, "max_hulls_per_link": 8,
                "overrides": {"j1": {"kp": 3.0}}, "exclude_contacts": [["base_link", "tool_link"]],
                "connects": [{"body1": "base_link", "body2": "tool_link", "anchor_mm": [1.0, 2.0, 3.0]}], "wheels": []}
    model.save_plan(p, tmp_path / "plan.json")
    assert model.load_plan(tmp_path / "plan.json").mujoco == p.mujoco


def test_motor_use_round_trips(tmp_path):
    p = sample_plan()
    p.joints[0].motor = MotorUse("test_servo", "unverified", 2.94, 4.71, "motor", "limit", None, "测试", None)
    model.save_plan(p, tmp_path / "plan.json")
    q = model.load_plan(tmp_path / "plan.json")
    assert q == p and q.joints[0].motor == p.joints[0].motor


def test_old_plan_without_motor_key_loads(tmp_path):
    model.save_plan(sample_plan(), tmp_path / "plan.json")
    raw = json.loads((tmp_path / "plan.json").read_text(encoding="utf-8"))
    for j in raw["joints"]:
        j.pop("motor", None)
    (tmp_path / "old.json").write_text(json.dumps(raw), encoding="utf-8")
    assert model.load_plan(tmp_path / "old.json").joints[0].motor is None and raw["version"] == model.VERSION

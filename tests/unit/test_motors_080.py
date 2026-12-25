import math
import re
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from fakes.scenes import library as L
from fakes.scenes.builder import SceneBuilder
from furdf.core import config, fill, mjcf, urdf
from furdf.core.diag import Diagnostics
from furdf.core.motor_lib import load_motors
from furdf.core.sensor_lib import load_library
from helpers.build import REPO, model_of, plan_of
from helpers.private import private_words, sensor_words

MOTORS_DIR = REPO / "Furdf" / "motors"
SENSORS_DIR = REPO / "Furdf" / "sensors"

# (型号名, 峰值/堵转力矩 N·m, 空载转速 rpm, 折算到输出轴的转子惯量 kg·m² 或 None, 出处关键词)
EXPECTED_080 = (
    ("dm_j4340_24v", 27.0, 52.5, 2.00e-5 * 40**2, "DM-J4340-2EC"),
    ("dm_j6006_24v", 11.0, 240.0, None, "DM-J6006-2EC"),
    ("dm_j8009p_24v", 40.0, 168.0, 1.95e-4 * 9**2, "DM-J8009P-2EC"),
    ("dm_j10010l_48v", 120.0, 200.0, 5.56e-4 * 10**2, "DM-J10010L-2EC"),
    ("xiaomi_cybergear_24v", 12.0, 296.0, None, "CyberGear"),
    ("robstride_01", 17.0, 315.0, 0.0042, "RS01"),
    ("robstride_02", 17.0, 410.0, 0.0042, "RS02"),
    ("robstride_03", 60.0, 195.0, 0.02, "RS03"),
    ("robstride_04", 120.0, 200.0, 0.04, "RS04"),
    ("xm430_w350_12v", 4.1, 46.0, None, "XM430-W350"),
    ("xm540_w270_12v", 10.6, 30.0, None, "XM540-W270"),
    ("sts3250_12v", 4.90, 75.0, None, "STS3250"),
)


def _load_builtin():
    d = Diagnostics()
    lib = load_motors(MOTORS_DIR, None, d)
    assert not d.codes(), d.format_text()
    return lib


def test_080_motors_values_units_and_primary_citations():
    lib = _load_builtin()
    for name, effort, rpm, armature, keyword in EXPECTED_080:
        assert name in lib, name
        e = lib[name]
        assert e.name == name and e.path == MOTORS_DIR / f"{name}.toml"
        assert e.status == "verified"
        assert e.effort == pytest.approx(effort, rel=1e-9)
        assert e.velocity == pytest.approx(math.radians(rpm * 6.0), rel=1e-9)
        assert keyword in e.source and "https://" in e.source
        assert re.search(r"第 \d+(?:–\d+)? 页|Specifications 表", e.source), (name, e.source)
        if armature is None:
            assert e.armature is None and e.armature_source is None
        else:
            assert e.armature == pytest.approx(armature, rel=1e-9)
            assert e.armature_source is not None and "https://" in e.armature_source
            assert re.search(r"第 \d+ 页", e.armature_source), (name, e.armature_source)

    # 飞特 50 kg·cm 换算核对（1 kgf·cm = 0.0980665 N·m）
    assert lib["sts3250_12v"].effort == pytest.approx(50.0 * 0.0980665, abs=0.005)


def test_080_motors_physical_bounds_and_clean_vocabulary():
    lib = _load_builtin()
    for name, *_ in EXPECTED_080:
        e = lib[name]
        assert 0.05 <= e.effort <= 500.0, name
        assert 1.0 <= e.velocity <= 200.0, name
        if e.armature is not None:
            assert 1e-4 <= e.armature <= 0.5, name
        raw = e.path.read_text(encoding="utf-8")
        assert private_words(raw) == [] and private_words(name) == []
        assert sensor_words(raw) == [] and sensor_words(name) == []


@pytest.mark.parametrize("name, effort, rpm, armature, _kw", EXPECTED_080)
def test_080_motors_resolve_on_revolute_joint_to_urdf_and_mjcf(tmp_path: Path, name, effort, rpm, armature, _kw):
    s, text, _ = L.arm3()
    head, tail = text.split('name = "joint1"\n', 1)
    tail = re.sub(r", effort = \d+, velocity_deg_s = \d+ }", " }", tail, count=1)
    cfg_text = f'{head}name = "joint1"\nmotor = "{name}"\n{tail}'

    d_cfg = Diagnostics()
    cfg_path = tmp_path / "robot.toml"
    cfg_path.write_text(cfg_text, encoding="utf-8")
    parsed = config.load_config(cfg_path, d_cfg)
    assert parsed is not None and not d_cfg.has_errors
    assert parsed.joints[0].motor == name

    res, d_res = plan_of(tmp_path, s, cfg_text)
    assert res is not None and not d_res.has_errors, d_res.format_text()
    assert "W602" not in d_res.codes() and "W702" not in d_res.codes()

    j1 = next(j for j in res.plan.joints if j.name == "joint1")
    want_vel = math.radians(rpm * 6.0)
    assert j1.motor is not None and j1.motor.model == name and j1.motor.status == "verified"
    assert j1.limit is not None and j1.limit.placeholder is False
    assert j1.limit.effort == pytest.approx(effort) and j1.limit.velocity == pytest.approx(want_vel)
    assert (j1.motor.effort_from, j1.motor.velocity_from) == ("motor", "motor")
    assert j1.motor.armature == (pytest.approx(armature) if armature is not None else None)

    model, d_mod = model_of(tmp_path, s, cfg_text)
    assert model is not None and not d_mod.has_errors, d_mod.format_text()

    u_root = ET.fromstring(urdf.urdf_text(model, tmp_path))
    u_lim = u_root.find("./joint[@name='joint1']/limit")
    assert u_lim is not None
    assert float(u_lim.attrib["effort"]) == pytest.approx(effort, rel=1e-5)
    assert float(u_lim.attrib["velocity"]) == pytest.approx(want_vel, rel=1e-5)

    m_root = ET.fromstring(mjcf.mjcf_text(model, Diagnostics()))
    mj_joint = m_root.find(".//joint[@name='joint1']")
    assert mj_joint is not None
    if armature is None:
        assert "armature" not in mj_joint.attrib
    else:
        assert float(mj_joint.attrib["armature"]) == pytest.approx(armature, rel=1e-5)
    mj_act = m_root.find("./actuator/position[@joint='joint1']")
    assert mj_act is not None
    lo_f, hi_f = (float(x) for x in mj_act.attrib["forcerange"].split())
    assert lo_f == pytest.approx(-effort, rel=1e-5) and hi_f == pytest.approx(effort, rel=1e-5)


@pytest.mark.parametrize("name, effort, rpm, armature", [
    ("xiaomi_cybergear_24v", 12.0, 296.0, None),
    ("robstride_02", 17.0, 410.0, 0.0042),
    ("dm_j8009p_24v", 40.0, 168.0, 0.015795),
])
def test_080_motors_resolve_on_continuous_wheel_joint(tmp_path: Path, name, effort, rpm, armature):
    s, text, _ = L.wheeled()
    cfg_text = text.replace('name = "wheel_1_joint"\n', f'name = "wheel_1_joint"\nmotor = "{name}"\n')
    model, d = model_of(tmp_path, s, cfg_text, ground_lowest_mm=0.0)
    assert model is not None and not d.has_errors, d.format_text()

    w1 = next(j for j in model.joints if j.name == "wheel_1_joint")
    want_vel = math.radians(rpm * 6.0)
    assert w1.limit is None and w1.motor is not None
    assert w1.motor.effort == pytest.approx(effort) and w1.motor.velocity == pytest.approx(want_vel)

    u_lim = ET.fromstring(urdf.urdf_text(model, tmp_path)).find("./joint[@name='wheel_1_joint']/limit")
    assert u_lim is not None and "lower" not in u_lim.attrib and "upper" not in u_lim.attrib
    assert float(u_lim.attrib["effort"]) == pytest.approx(effort, rel=1e-5)
    assert float(u_lim.attrib["velocity"]) == pytest.approx(want_vel, rel=1e-5)

    m_root = ET.fromstring(mjcf.mjcf_text(model, Diagnostics()))
    mj_vel = m_root.find("./actuator/velocity[@joint='wheel_1_joint']")
    assert mj_vel is not None
    lo_c, hi_c = (float(x) for x in mj_vel.attrib["ctrlrange"].split())
    lo_f, hi_f = (float(x) for x in mj_vel.attrib["forcerange"].split())
    assert (lo_c, hi_c) == pytest.approx((-want_vel, want_vel), rel=1e-5)
    assert (lo_f, hi_f) == pytest.approx((-effort, effort), rel=1e-5)
    mj_joint = m_root.find(".//joint[@name='wheel_1_joint']")
    assert mj_joint is not None
    if armature is None:
        assert "armature" not in mj_joint.attrib
    else:
        assert float(mj_joint.attrib["armature"]) == pytest.approx(armature, rel=1e-5)


def test_080_motors_hand_written_limit_overrides_separately(tmp_path: Path):
    s, text, _ = L.arm3()
    head, tail = text.split('name = "joint1"\n', 1)
    tail = re.sub(r", effort = \d+, velocity_deg_s = \d+ }", ", effort = 8.5 }", tail, count=1)
    cfg_text = f'{head}name = "joint1"\nmotor = "robstride_03"\n{tail}'

    res, d = plan_of(tmp_path, s, cfg_text)
    assert res is not None and not d.has_errors, d.format_text()
    j1 = next(j for j in res.plan.joints if j.name == "joint1")
    assert j1.motor is not None
    assert (j1.motor.effort, j1.motor.effort_from) == (8.5, "limit")
    assert j1.motor.velocity == pytest.approx(math.radians(195.0 * 6.0)) and j1.motor.velocity_from == "motor"
    assert j1.motor.armature == pytest.approx(0.02)


def test_080_motors_preserve_prompt_fixed_budget():
    empty = SceneBuilder("empty").build()
    sensors = load_library(SENSORS_DIR, None, Diagnostics())
    motors = _load_builtin()
    pack = fill.prompt_pack(empty, REPO / "Furdf", sensors, fill.PROMPT_MAX_CHARS, motors)
    assert len(pack) <= fill.PROMPT_MAX_CHARS // 2
    for name, *_ in EXPECTED_080:
        assert f"`{name}`" in pack

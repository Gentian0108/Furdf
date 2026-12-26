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
EXPECTED_095 = (
    ("dm_j4310p_24v", 12.5, 200.0, 1.90e-5 * 10**2, "DM-J4310P-2EC"),
    ("dm_j4340p_24v", 27.0, 52.5, 2.00e-5 * 40**2, "DM-J4340P-2EC"),
    ("xm430_w210_12v", 3.0, 77.0, None, "XM430-W210"),
)


def _load_builtin():
    d = Diagnostics()
    lib = load_motors(MOTORS_DIR, None, d)
    assert not d.codes(), d.format_text()
    return lib


def test_095_motors_values_units_and_primary_citations():
    lib = _load_builtin()
    for name, effort, rpm, armature, keyword in EXPECTED_095:
        assert name in lib, name
        e = lib[name]
        assert e.name == name and e.path == MOTORS_DIR / f"{name}.toml"
        assert e.status == "verified"
        assert e.effort == pytest.approx(effort, rel=1e-9)
        assert e.velocity == pytest.approx(rpm * math.tau / 60.0, rel=1e-9)
        assert e.velocity == pytest.approx(math.radians(rpm * 6.0), rel=1e-9)
        assert keyword in e.source and "https://" in e.source
        assert re.search(r"第 \d+(?:–\d+)? 页|Specifications 表", e.source), (name, e.source)
        if armature is None:
            assert e.armature is None and e.armature_source is None
        else:
            assert e.armature == pytest.approx(armature, rel=1e-9)
            assert e.armature_source is not None and "https://" in e.armature_source
            assert re.search(r"第 \d+ 页", e.armature_source), (name, e.armature_source)


def test_095_motors_sibling_variant_contrasts():
    lib = _load_builtin()
    # DM-J4310P-2EC（12.5 N·m 峰值）相对老款 DM-J4310-2EC V1.1（7 N·m 峰值）力矩更高，24 V 空载同为 200 rpm
    assert lib["dm_j4310p_24v"].effort > lib["dm_j4310_24v"].effort
    assert lib["dm_j4310p_24v"].velocity == pytest.approx(lib["dm_j4310_24v"].velocity, rel=1e-9)

    # DM-J4340P-2EC 为交叉滚子轴承版，电磁与减速比（40:1）同 DM-J4340-2EC（27 N·m、52.5 rpm、0.032 kg·m²）
    assert lib["dm_j4340p_24v"].effort == pytest.approx(lib["dm_j4340_24v"].effort, rel=1e-9)
    assert lib["dm_j4340p_24v"].velocity == pytest.approx(lib["dm_j4340_24v"].velocity, rel=1e-9)
    assert lib["dm_j4340p_24v"].armature == pytest.approx(lib["dm_j4340_24v"].armature, rel=1e-9)

    # XM430-W210（212.6:1，77 rpm，3.0 N·m）比 XM430-W350（353.5:1，46 rpm，4.1 N·m）转速更高、堵转力矩更低
    assert lib["xm430_w210_12v"].velocity > lib["xm430_w350_12v"].velocity
    assert lib["xm430_w210_12v"].effort < lib["xm430_w350_12v"].effort


def test_095_motors_physical_bounds_and_clean_vocabulary():
    lib = _load_builtin()
    for name, *_ in EXPECTED_095:
        e = lib[name]
        assert 0.05 <= e.effort <= 500.0, name
        assert 1.0 <= e.velocity <= 200.0, name
        if e.armature is not None:
            assert 1e-4 <= e.armature <= 0.5, name
        raw = e.path.read_text(encoding="utf-8")
        assert private_words(raw) == [] and private_words(name) == []
        assert sensor_words(raw) == [] and sensor_words(name) == []

    self_text = Path(__file__).read_text(encoding="utf-8")
    assert private_words(self_text) == [] and sensor_words(self_text) == []


@pytest.mark.parametrize("name, effort, rpm, armature, _kw", EXPECTED_095)
def test_095_motors_resolve_on_revolute_joint_to_urdf_and_mjcf(tmp_path: Path, name, effort, rpm, armature, _kw):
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
    want_vel = rpm * math.tau / 60.0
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


def test_095_motors_preserve_prompt_fixed_budget():
    empty = SceneBuilder("empty").build()
    sensors = load_library(SENSORS_DIR, None, Diagnostics())
    motors = _load_builtin()
    pack = fill.prompt_pack(empty, REPO / "Furdf", sensors, fill.PROMPT_MAX_CHARS, motors)
    assert len(pack) <= fill.PROMPT_MAX_CHARS // 2
    for name, *_ in EXPECTED_095:
        assert f"`{name}`" in pack

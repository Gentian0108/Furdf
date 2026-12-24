import math
import pytest
from furdf.core import schema
from furdf.core.diag import Diagnostics
from furdf.core.kinds import joint_types
from furdf.core.kinds.joint_types import Limit, Mimic
from furdf.core.vec import Frame
from helpers.geom import frames_near, near
W = "joint[j1]"
def jt(name):
    return schema.get_kind("joint_type", name)()
def limit(name, table):
    d = Diagnostics()
    return jt(name).read_limit(table, W + ".limit", d), d.codes()
def test_four_types_declare_their_needs():
    got = {n: (jt(n).urdf_type, jt(n).needs, jt(n).limit_required, jt(n).unit, jt(n).dof) for n in ("fixed", "revolute", "continuous", "prismatic")}
    assert got == {"fixed": ("fixed", "none", False, "", ""), "revolute": ("revolute", "line", True, "angle", "rot"),
                   "continuous": ("continuous", "line", False, "angle", "rot"), "prismatic": ("prismatic", "direction", True, "length", "trans")}
    assert (joint_types.PLACEHOLDER_EFFORT, joint_types.PLACEHOLDER_VELOCITY_ANGLE, joint_types.PLACEHOLDER_VELOCITY_LENGTH) == (100.0, math.pi, 1000.0)
def test_limit_full_and_placeholder():
    lim, codes = limit("revolute", {"lower_deg": -90, "upper_deg": 180, "effort": 20, "velocity_deg_s": 360})
    assert lim == Limit(pytest.approx(-math.pi / 2), pytest.approx(math.pi), 20.0, pytest.approx(2 * math.pi), False) and codes == []
    lim, codes = limit("revolute", {"lower_deg": -90, "upper_deg": 90})
    assert (lim.effort, lim.velocity, lim.placeholder) == (100.0, math.pi, True) and codes == ["W702"]
    lim, codes = limit("prismatic", {"lower_mm": 0, "upper_mm": 40, "effort": 50})
    assert lim == Limit(0.0, 40.0, 50.0, 1000.0, True) and codes == ["W702"]
def test_limit_errors():
    assert limit("revolute", None) == (None, ["E107"]) and limit("prismatic", None) == (None, ["E107"])
    assert limit("continuous", None) == (None, []) and limit("fixed", None) == (None, [])
    assert limit("continuous", {"effort": 5}) == (None, ["E111"]) and limit("fixed", {"lower_deg": 0, "upper_deg": 1}) == (None, ["E111"])
    assert limit("revolute", {"lower_deg": -90}) == (None, ["E110"])
    assert limit("revolute", {"lower_deg": 90, "upper_deg": -90}) == (None, ["E111"])
    assert limit("revolute", {"lower_mm": 0, "upper_mm": 40}) == (None, ["E106", "E106"])
    assert limit("prismatic", {"lower_mm": 0, "upper_mm": 40, "velocity_deg_s": 5}) == (None, ["E106"])
    assert limit("revolute", {"lower_deg": 0, "upper_deg": 1, "effort": -1}) == (None, ["E111"])
    assert limit("revolute", {"lower_deg": 0, "upper_deg": 1, "effort": 0}) == (None, ["E111"])
    assert limit("revolute", {"lower_deg": 0, "upper_deg": 1, "velocity_deg_s": 0}) == (None, ["E111"])
    assert limit("prismatic", {"lower_mm": 0, "upper_mm": 40, "velocity_mm_s": 0}) == (None, ["E111"])
    assert limit("revolute", {"lower_deg": 0, "upper_deg": 1, "effort": True}) == (None, ["E111"])
    assert limit("revolute", {"lower_deg": 0, "upper_deg": 1, "torque": 5}) == (None, ["E103"])
def test_zero_offset_and_mimic_units():
    d = Diagnostics()
    assert jt("revolute").read_zero_offset({"zero_offset_deg": 30}, W, d) == pytest.approx(math.pi / 6)
    assert jt("prismatic").read_zero_offset({"zero_offset_mm": 12.5}, W, d) == 12.5
    assert jt("continuous").read_zero_offset({}, W, d) == 0.0 and jt("fixed").read_zero_offset({}, W, d) == 0.0 and d.items == []
    assert jt("revolute").read_zero_offset({"zero_offset_mm": 5}, W, d) == 0.0 and jt("fixed").read_zero_offset({"zero_offset_deg": 5}, W, d) == 0.0
    assert d.codes() == ["E106", "E111"]; d, M = Diagnostics(), W + ".mimic"
    assert jt("revolute").read_mimic({"joint": "j0", "multiplier": -1, "offset_deg": 90}, M, d) == Mimic("j0", -1.0, pytest.approx(math.pi / 2))
    assert jt("prismatic").read_mimic({"joint": "j0"}, M, d) == Mimic("j0", 1.0, 0.0)
    assert jt("prismatic").read_mimic({"joint": "j0", "offset_mm": 5}, M, d) == Mimic("j0", 1.0, 5.0)
    assert jt("revolute").read_mimic(None, M, d) is None and d.items == []
    assert jt("revolute").read_mimic({"joint": "j0", "offset_mm": 5}, M, d) is None
    assert jt("revolute").read_mimic({"multiplier": 2}, M, d) is None and jt("fixed").read_mimic({"joint": "j0"}, M, d) is None
    assert d.codes() == ["E106", "E110", "E407"]
def test_mimic_multiplier_between_unit_kinds():
    rev, pri = jt("revolute"), jt("prismatic")
    assert rev.to_internal_multiplier(2.0, jt("continuous")) == 2.0 and pri.to_internal_multiplier(-1.0, pri) == -1.0
    assert rev.to_internal_multiplier(2.0, pri) == pytest.approx(2.0 * math.pi / 180)
    assert pri.to_internal_multiplier(0.5, rev) == pytest.approx(0.5 * 180 / math.pi)
def test_motion():
    J = Frame.from_xyz_rpy((10.0, 0.0, 0.0), (0.0, math.pi / 2, 0.0))
    r = jt("revolute").motion(J, (0.0, 0.0, 1.0), math.pi / 2)
    assert near(r.origin, (10, 0, 0)) and near(r.z, J.z) and near(r.x, J.y)
    p = jt("prismatic").motion(J, (0.0, 0.0, 1.0), 25.0); assert near(p.origin, (35, 0, 0)) and p.x == J.x
    assert frames_near(jt("continuous").motion(J, (0.0, 0.0, 1.0), 0.0), J) and jt("fixed").motion(J, (0.0, 0.0, 1.0), 1.0) == J


def test_motor_ok_kinds_and_no_placeholder_warning_with_motor():
    assert {n: jt(n).motor_ok for n in ("fixed", "revolute", "continuous", "prismatic")} == {"fixed": False, "revolute": True, "continuous": True, "prismatic": False}
    d = Diagnostics()
    got = jt("revolute").read_limit({"lower_deg": -10, "upper_deg": 10}, W + ".limit", d, motor=True)
    assert got.placeholder and d.codes() == []
    d = Diagnostics(); jt("continuous").read_limit({"effort": 1}, W + ".limit", d)
    assert d.codes() == ["E111"] and d.items[0].hint == "要限位请把 type 改成 revolute；要写最大力矩和转速，用 motor"
    d = Diagnostics(); jt("fixed").read_limit({"effort": 1}, W + ".limit", d)
    assert d.items[0].hint == "要限位请把 type 改成 revolute"

import math

import pytest

from furdf.core import schema
from furdf.core.diag import Diagnostics
from furdf.core.schema import Key, Kind

KEYS = (Key("part", "pattern"), Key("radius", "float", unit="length", doc="按半径选"), Key("at", "str", default="center"),
        Key("count", "int", required=True), Key("flip", "bool"), Key("xyz", "vec3", unit="length"))
W = "joint[j1].limit"


def check(table, extra=()):
    d = Diagnostics()
    return schema.check_keys(table, KEYS, "joint[j1].axis", d, extra), d


def rd(fn, table, **kw):
    d = Diagnostics()
    return fn(table, "lower", W, d, **kw), d


def test_check_keys_unknown_key_suggests_similar():
    ok, d = check({"count": 1, "raduis_mm": 5.0, "att": "center"})
    assert ok is False and d.codes() == ["E103", "E103"]
    assert d.items[0].where == "joint[j1].axis.raduis_mm" and d.items[0].candidates[0] == "radius_mm" and d.items[1].candidates[0] == "at"
    assert check({"count": 1, "feature": "cylinder"}, extra=("feature",)) [0] is True


def test_check_keys_required_and_types():
    ok, d = check({})
    assert ok is False and d.codes() == ["E110"] and d.items[0].where == "joint[j1].axis.count"
    assert check({"count": 2, "radius_mm": 5, "radius": 5, "radius_deg": 5})[0] is True      # 带单位的键只认名字，其余留给 read_*
    for bad in [{"count": True}, {"count": 1.5}, {"count": "1"}, {"count": 1, "flip": 1}, {"count": 1, "at": 3}, {"count": 1, "part": 3}]:
        ok, d = check(bad)
        assert ok is False and d.codes() == ["E111"], bad


def test_numbers_int_ok_but_bool_str_nan_inf_rejected():
    assert rd(schema.read_angle, {"lower_deg": -90})[0] == pytest.approx(-math.pi / 2)       # 整数当浮点收
    assert rd(schema.read_length, {"lower_mm": 5})[0] == 5.0 and type(rd(schema.read_length, {"lower_mm": 5})[0]) is float
    for bad in [True, "5", math.nan, math.inf, [5]]:
        v, d = rd(schema.read_length, {"lower_mm": bad})
        assert v is None and d.codes() == ["E111"] and d.items[0].where == W + ".lower_mm", bad
    d = Diagnostics()
    for bad in [[0, 0, True], [0, math.inf, 0], [0, 0], "0 0 0"]:
        assert schema.read_vec_length({"xyz_mm": bad}, "xyz", "w", d) is None
    assert d.codes() == ["E111"] * 4
    assert schema.read_vec_length({"xyz_m": [1, 2, 3]}, "xyz", "w", d) == (1000.0, 2000.0, 3000.0)
    assert schema.read_vec_angle({"rpy_deg": [0, 90, 180]}, "rpy", "w", d) == pytest.approx((0.0, math.pi / 2, math.pi))
    v, d = rd(schema.read_length, {"lower_mm": 10**400})  # tomllib 收超大整数；不能抛 OverflowError
    assert v is None and d.codes() == ["E111"] and not schema.is_number(10**400)


def test_unit_keys_missing_conflicting_or_wrong_dimension():
    assert rd(schema.read_length, {"lower_m": 0.25})[0] == 250.0 and rd(schema.read_angle, {"lower_rad": 1.5})[0] == 1.5
    v, d = rd(schema.read_angle, {}, default=0.0)
    assert v == 0.0 and d.items == []
    v, d = rd(schema.read_angle, {}, required=True)
    assert v is None and d.codes() == ["E110"] and "lower_deg" in d.items[0].hint
    for table in [{"lower": -90}, {"lower_deg": -90, "lower_rad": -1.57}, {"lower_mm": -90}, {"lower_mm_s": 1}]:
        v, d = rd(schema.read_angle, table)
        assert v is None and d.codes() == ["E106"] and "lower_deg" in d.items[0].hint, table
    v, d = rd(schema.read_length, {"lower_deg": 5})
    assert d.codes() == ["E106"] and d.items[0].where == W + ".lower_deg" and "lower_mm" in d.items[0].hint
    d = Diagnostics()
    assert schema.read_unit({"velocity_deg_s": 180}, "velocity", "speed_angle", "w", d) == pytest.approx(math.pi)
    assert schema.read_unit({"velocity_m_s": 1}, "velocity", "speed_length", "w", d) == 1000.0 and d.items == []


def test_register_lookup_and_reference():
    @schema.register
    class Demo(Kind):
        category = "anchor"
        name = "_demo"
        keys = KEYS
        doc = "测试用的写法"
        example = 'origin = { feature = "_demo" }'
        valid_on_mirrored = False
    try:
        assert schema.get_kind("anchor", "_demo") is Demo and schema.kinds("anchor")["_demo"] is Demo
        assert schema.get_kind("anchor", "nope") is None and schema.get_kind("nope", "_demo") is None and schema.kinds("nope") == {}
        assert schema.register(Demo) is Demo                       # 同一个类再登记一次不出错
        with pytest.raises(ValueError):
            schema.register(type("Other", (Kind,), {"category": "anchor", "name": "_demo"}))
        with pytest.raises(ValueError):
            schema.register(type("Odd", (Kind,), {"category": "nope", "name": "x"}))
        text = schema.render_reference()
        for piece in ["## 锚点（anchor）", "### `_demo`", "测试用的写法", "| `radius_mm` / `radius_m` | float | 否 |  | 按半径选 |",
                      "| `count` | int | 是 |", "镜像零件上：不可用", '示例：`origin = { feature = "_demo" }`']:
            assert piece in text, piece
        assert text == schema.render_reference()
    finally:
        schema.unregister("anchor", "_demo")
    assert schema.get_kind("anchor", "_demo") is None


def test_mass_and_density_units():
    d = Diagnostics()
    assert schema.read_unit({"mass_g": 55}, "mass", "mass", "m", d) == pytest.approx(0.055)
    assert schema.read_unit({"mass_kg": 1.5}, "mass", "mass", "m", d) == 1.5
    assert schema.read_unit({"density_kg_m3": 1240}, "density", "density", "m", d) == pytest.approx(1.24)
    assert schema.read_unit({"density_g_cm3": 7.85}, "density", "density", "m", d) == 7.85
    assert not d.has_errors
    schema.read_unit({"mass_g": 1, "mass_kg": 1}, "mass", "mass", "m", d)
    assert d.codes() == ["E106"]

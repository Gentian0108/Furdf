import math
import pathlib
import re
import pytest
from furdf.core.diag import Diagnostics
from furdf.core.motor_lib import load_motors

BUILTIN = pathlib.Path(__file__).parents[2] / "Furdf" / "motors"
GOOD = {"name": '"servo_a"', "status": '"verified"', "effort": "2.94", "velocity_deg_s": "270.0",
        "source": '"规格书 v1"', "armature_kg_m2": "0.028", "armature_source": '"仿真模型"'}


def write(folder, stem="servo_a", drop=(), **kw):
    folder.mkdir(exist_ok=True)
    keys = {**GOOD, "name": f'"{stem}"', **kw}
    p = folder / f"{stem}.toml"
    p.write_text("".join(f"{k} = {v}\n" for k, v in keys.items() if k not in drop), encoding="utf-8")
    return p


def test_entry_values_and_units(tmp_path):
    path = write(tmp_path / "motors")
    write(tmp_path / "motors", "servo_b", drop=("velocity_deg_s",), velocity_rad_s="4.7")
    d = Diagnostics(); lib = load_motors(tmp_path / "motors", None, d)
    assert not d.codes() and sorted(lib) == ["servo_a", "servo_b"]
    e = lib["servo_a"]
    assert (e.name, e.status, e.source, e.armature_source, e.path) == ("servo_a", "verified", "规格书 v1", "仿真模型", path)
    assert e.effort == 2.94 and e.velocity == pytest.approx(math.radians(270)) and e.armature == 0.028
    assert lib["servo_b"].velocity == 4.7


def test_armature_is_optional(tmp_path):
    write(tmp_path / "motors", drop=("armature_kg_m2", "armature_source"))
    write(tmp_path / "motors", "servo_b", drop=("armature_kg_m2",))     # 只写出处不算错
    d = Diagnostics(); lib = load_motors(tmp_path / "motors", None, d)
    assert not d.codes() and lib["servo_a"].armature is None and lib["servo_a"].armature_source is None
    assert lib["servo_b"].armature is None


@pytest.mark.parametrize("drop, kw", [
    (("effort",), {}),
    (("velocity_deg_s",), {}),
    (("source",), {}),
    ((), {"source": '""'}),
    ((), {"effort": "0"}),
    ((), {"effort": "true"}),
    ((), {"velocity_deg_s": "-1"}),
    ((), {"armature_kg_m2": "0"}),
    (("armature_source",), {}),
    ((), {"velocity_rad_s": "4.7"}),
    ((), {"name": '"other"'}),
    ((), {"status": '"maybe"'}),
    ((), {"velocity_rpm": "45"}),
    ((), {"effort": "= 1"}),
    ((), {"effort": "inf"}),
])
def test_bad_entries_are_e605(tmp_path, drop, kw):
    write(tmp_path / "motors", drop=drop, **kw)
    d = Diagnostics(); lib = load_motors(tmp_path / "motors", None, d)
    assert lib == {} and d.codes() == ["E605"] and d.items[0].where == "servo_a.toml"
    assert "servo_a.toml" in d.items[0].message and "velocity_deg_s" in d.items[0].hint


def test_non_utf8_entry_is_e605(tmp_path):
    loc = tmp_path / "motors"; loc.mkdir()
    (loc / "servo_a.toml").write_bytes(b'name = "servo_a"\nsource = "\xff\xfe\x80"\n')
    d = Diagnostics(); lib = load_motors(loc, None, d)
    assert lib == {} and d.codes() == ["E605"] and d.items[0].where == "servo_a.toml"


def test_local_entry_overrides_builtin(tmp_path):
    write(tmp_path / "builtin")
    local = write(tmp_path / "local", effort="1.86")
    d = Diagnostics(); lib = load_motors(tmp_path / "builtin", tmp_path / "local", d)
    assert not d.codes() and lib["servo_a"].effort == 1.86 and lib["servo_a"].path == local


def test_broken_local_entry_does_not_fall_back_to_builtin(tmp_path):
    write(tmp_path / "builtin")
    write(tmp_path / "builtin", "servo_b")
    write(tmp_path / "local", effort="0")
    d = Diagnostics(); lib = load_motors(tmp_path / "builtin", tmp_path / "local", d)
    assert d.codes() == ["E605"] and sorted(lib) == ["servo_b"]


def test_missing_folders_are_empty(tmp_path):
    d = Diagnostics()
    assert load_motors(tmp_path / "no_builtin", None, d) == {}
    assert load_motors(tmp_path / "no_builtin", tmp_path / "no_local", d) == {}
    assert not d.codes()


def builtin():
    d = Diagnostics(); lib = load_motors(BUILTIN, None, d)
    assert not d.codes()
    return lib


def test_builtin_motors_load_clean():
    lib = builtin()
    assert sorted(lib) == sorted(p.stem for p in BUILTIN.glob("*.toml")) and "sts3215_12v" in lib
    for name, e in lib.items():
        assert e.status == "verified", name
        assert "https://" in e.source or re.search(r"第 \d+ 页", e.source), name


def test_builtin_motor_ranges():
    """数量级守门：把 kg·cm 当 N·m、把 rpm 当 °/s 或 rad/s 写进去，多半落在外面。"""
    for name, e in builtin().items():
        assert 0.05 <= e.effort <= 500 and 1 <= e.velocity <= 200, name


def test_builtin_sts3215_values():
    """示例和使用说明都用这两个型号：30 kg·cm、45 rpm（12 V）；19.5 kg·cm、52 rpm（7.4 V）；减速比相同，转子惯量相同。"""
    lib = builtin()
    for name, kgcm, rpm in (("sts3215_12v", 30, 45), ("sts3215_7v4", 19.5, 52)):
        e = lib[name]
        assert e.effort == pytest.approx(kgcm * 0.0980665, abs=0.005) and e.velocity == pytest.approx(rpm * math.tau / 60)
        assert e.armature == 0.028 and "Menagerie" in e.armature_source

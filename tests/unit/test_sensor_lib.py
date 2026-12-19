import dataclasses
import math
import re
import pytest
from fakes.scenes.builder import SceneBuilder, box
from fakes.scenes.library import add_lidar
from furdf.core import sensor_lib
from furdf.core.diag import Diagnostics
from furdf.core.sensor_lib import ExtraFrame, check_entry_use, check_orientation, check_shell, expand_extra_frames, load_library
from furdf.core.structure import Target
from furdf.core.vec import Frame
from helpers.build import BUILTIN

def entry(): return load_library(BUILTIN, None, Diagnostics())["livox_mid360"]

def test_builtin_entry_matches_the_manual():
    d = Diagnostics(); e = load_library(BUILTIN, None, d)["livox_mid360"]
    assert not d.codes() and e.status == "verified" and e.shell_size_mm == (65.0, 65.0, 60.0) and e.shell_tol_mm == 3.0
    assert e.offset == ((0.0, 0.0, 47.0), (0.0, 0.0, 0.0)) and e.extra_frames == (ExtraFrame("imu", (11.0, 23.29, -44.12), (0.0, 0.0, 0.0)),)
    assert e.origin == {"feature": "bbox_center", "bbox_face": "-y", "bbox_about": "largest_cylinder"} and e.shell_about == "largest_cylinder" and e.axes["keep"] == "z" and "v1.2" in e.manual
    assert e.path == BUILTIN / "livox_mid360.toml" and e.part_hints[0] == "MID-360*" and e.z_along_origin_face is True
    assert sorted(p.name for p in BUILTIN.iterdir()) == ["livox_mid360.toml"], "内置库第一版只放 Mid-360；要加先问用户"

def test_local_overrides_builtin_and_bad_files_are_E604(tmp_path):
    loc = tmp_path / "sensors"; loc.mkdir(); src = (BUILTIN / "livox_mid360.toml").read_text(encoding="utf-8")
    (loc / "livox_mid360.toml").write_text(src.replace('"verified"', '"unverified"'), encoding="utf-8")
    (loc / "my_cam.toml").write_text(src.replace('name = "livox_mid360"', 'name = "my_cam"'), encoding="utf-8")
    (loc / "broken.toml").write_text('name = "broken"\nstatus = "verified"\n', encoding="utf-8")  # 缺 origin、axes
    (loc / "wrong_name.toml").write_text(src, encoding="utf-8")  # name 和文件名不一致
    d = Diagnostics(); lib = load_library(BUILTIN, loc, d)
    assert sorted(lib) == ["livox_mid360", "my_cam"] and lib["livox_mid360"].path.parent == loc and lib["livox_mid360"].status == "unverified"
    assert d.codes() == ["E604", "E604"] and all(".toml" in x.message for x in d.items)
    (loc / "gbk.toml").write_bytes(b'name = "gbk"\nmanual = "\xff\xfe\x80"\n')  # 非 UTF-8
    (loc / "syntax.toml").write_text("name = = 1", encoding="utf-8"); (loc / "dir.toml").mkdir()  # 语法错、读不了
    d = Diagnostics(); lib = load_library(BUILTIN, loc, d)
    assert sorted(lib) == ["livox_mid360", "my_cam"] and d.codes() == ["E604"] * 5
    assert {x.where for x in d.items} == {"broken.toml", "wrong_name.toml", "gbk.toml", "syntax.toml", "dir.toml"}
    (loc / "no_about.toml").write_text(src.replace('name = "livox_mid360"', 'name = "no_about"').replace('about = "largest_cylinder"', "", 1), encoding="utf-8")
    (loc / "bad_about.toml").write_text(src.replace('name = "livox_mid360"', 'name = "bad_about"').replace('about = "largest_cylinder"', 'about = "bbox"', 1), encoding="utf-8")
    d = Diagnostics(); lib = load_library(BUILTIN, loc, d)
    assert lib["no_about"].shell_about is None and lib["my_cam"].shell_about == "largest_cylinder" and "bad_about" not in lib   # 缺省 None；写错值 → E604
    assert d.codes() == ["E604"] * 6 and [x.message for x in d.items if x.where == "bad_about.toml"][0].count("largest_cylinder") == 1

def test_shell_check_and_extra_frames():
    d = Diagnostics(); e = entry()
    assert check_shell(e, (60.0, 65.0, 65.0), "w", d) and check_shell(e, (65.0, 63.0, 65.0), "w", d) and not d.codes()  # 顺序无关；差 3.0 不算超
    assert not check_shell(e, (65.0, 63.5, 65.0), "w", d) and not check_shell(e, (92.4, 101.3, 84.0), "sensor[lidar_link].part", d)
    assert d.codes() == ["E602", "E602"] and d.items[-1].where == "sensor[lidar_link].part" and "65" in d.items[-1].message
    assert expand_extra_frames("lidar_link", e) == [("lidar_imu_link", "lidar_imu_joint", Frame.from_xyz_rpy((11.0, 23.29, -44.12), (0.0, 0.0, 0.0)))]
    assert expand_extra_frames("top_lidar", e)[0][:2] == ("top_lidar_imu_link", "top_lidar_imu_joint")
    d2 = Diagnostics(); tilt = lambda deg: (0, -math.cos(math.radians(deg)), math.sin(math.radians(deg)))
    assert check_orientation(e, (0, 1, 0), tilt(0), "w", d2) and check_orientation(e, (0, 1, 0), tilt(4.9), "w", d2)  # 看直线：反向也算平行
    assert not check_orientation(e, (0, 1, 0), tilt(6), "w", d2) and d2.codes() == ["E602"] and "朝向" in d2.items[0].message

def test_use_checks():
    def use(e, **kw):
        b = SceneBuilder(); i = add_lidar(b, **kw); d = Diagnostics()
        return check_entry_use(e, b.build(), Target(i, None), "sensor[lidar_link]", d), d.codes()
    assert use(entry()) == (True, []) and use(entry(), xyz=(5, 6, 7), rpy_deg=(0, 0, 30)) == (True, [])
    assert use(dataclasses.replace(entry(), status="unverified")) == (True, ["W601"])
    assert use(entry(), mirror="x") == (False, ["E603"])
    # [shell] about：接插件伸出外壳 7.9 mm，整个包围盒 72.9 宽超差，按圆柱轴线对称量才 65
    b = SceneBuilder(); i = add_lidar(b); s = b.build(); d = Diagnostics()
    assert not check_entry_use(dataclasses.replace(entry(), shell_about=None), s, Target(i, None), "w", d) and d.codes() == ["E602"] and "72.9" in d.items[0].message
    assert use(entry()) == (True, [])
    bare = SceneBuilder(); j = bare.place(bare.component("裸壳", [box((65, 60, 65))])); d = Diagnostics()    # 没有圆柱：量不了
    assert not check_entry_use(entry(), bare.build(), Target(j, None), "w", d) and d.codes() == ["E602"] and "量不了" in d.items[0].message


def test_builtin_mid360_has_a_sourced_mass():
    e = sensor_lib.load_library(BUILTIN, None, Diagnostics())["livox_mid360"]
    assert e.mass_g == 265.0 and "印刷页 20" in e.mass_source and "265 g" in e.mass_source


@pytest.mark.parametrize("extra", ['mass_g = 0\nmass_source = "x"\n', 'mass_g = 10\n', 'mass_g = "重"\nmass_source = "x"\n', 'mass_g = 10\nmass_source = 3\n'])
def test_bad_mass_fields_skip_the_entry(tmp_path, extra):
    local = tmp_path / "sensors"; local.mkdir()
    base = re.sub(r"^mass_(g|source) = .*\n", "", (BUILTIN / "livox_mid360.toml").read_text(encoding="utf-8"), flags=re.M)
    (local / "livox_mid360.toml").write_text(extra + base, encoding="utf-8")
    d = Diagnostics(); lib = sensor_lib.load_library(BUILTIN, local, d)
    assert "E604" in d.codes() and lib["livox_mid360"].mass_g == 265.0     # 坏的本地条目被跳过，留下内置的

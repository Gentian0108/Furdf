import dataclasses
import math
import re
import pytest
from fakes.scenes.builder import SceneBuilder, box, cyl
from fakes.scenes.library import add_lidar
from furdf.core import fill, sensor_lib
from furdf.core.diag import Diagnostics
from furdf.core.sensor_lib import ExtraFrame, check_entry_use, check_orientation, check_shell, expand_extra_frames, load_library
from furdf.core.structure import Target
from furdf.core.vec import Frame
from helpers.build import BUILTIN, MINI, plan_of
from helpers.geom import near

def entry(): return load_library(BUILTIN, None, Diagnostics())["livox_mid360"]

def test_builtin_entry_matches_the_manual():
    d = Diagnostics(); e = load_library(BUILTIN, None, d)["livox_mid360"]
    assert not d.codes() and e.status == "verified" and e.shell_size_mm == (65.0, 65.0, 60.0) and e.shell_tol_mm == 3.0
    assert e.offset == ((0.0, 0.0, 47.0), (0.0, 0.0, 0.0)) and e.extra_frames == (ExtraFrame("imu", (11.0, 23.29, -44.12), (0.0, 0.0, 0.0), imu=True),)
    assert e.fovy_deg is None and e.imu is False
    assert e.origin == {"feature": "bbox_center", "bbox_face": "-y", "bbox_about": "largest_cylinder"} and e.shell_about == "largest_cylinder" and e.axes["keep"] == "z" and "v1.2" in e.manual
    assert e.path == BUILTIN / "livox_mid360.toml" and e.part_hints[0] == "MID-360*" and e.z_along_origin_face is True
    assert sorted(p.name for p in BUILTIN.iterdir()) == [
        "livox_avia.toml", "livox_mid360.toml", "livox_mid360s.toml",
        "orbbec_gemini_335.toml", "orbbec_gemini_335l.toml",
        "realsense_d405.toml", "realsense_d435.toml", "realsense_d435i.toml",
        "zed_2i.toml",
    ]

def test_local_overrides_builtin_and_bad_files_are_E604(tmp_path):
    loc = tmp_path / "sensors"; loc.mkdir(); src = (BUILTIN / "livox_mid360.toml").read_text(encoding="utf-8")
    (loc / "livox_mid360.toml").write_text(src.replace('"verified"', '"unverified"'), encoding="utf-8")
    (loc / "my_cam.toml").write_text(src.replace('name = "livox_mid360"', 'name = "my_cam"'), encoding="utf-8")
    (loc / "broken.toml").write_text('name = "broken"\nstatus = "verified"\n', encoding="utf-8")  # 缺 origin、axes
    (loc / "wrong_name.toml").write_text(src, encoding="utf-8")  # name 和文件名不一致
    d = Diagnostics(); lib = load_library(BUILTIN, loc, d)
    want_names = [
        "livox_avia", "livox_mid360", "livox_mid360s", "my_cam",
        "orbbec_gemini_335", "orbbec_gemini_335l",
        "realsense_d405", "realsense_d435", "realsense_d435i",
        "zed_2i",
    ]
    assert sorted(lib) == want_names and lib["livox_mid360"].path.parent == loc and lib["livox_mid360"].status == "unverified"
    assert d.codes() == ["E604", "E604"] and all(".toml" in x.message for x in d.items)
    (loc / "gbk.toml").write_bytes(b'name = "gbk"\nmanual = "\xff\xfe\x80"\n')  # 非 UTF-8
    (loc / "syntax.toml").write_text("name = = 1", encoding="utf-8"); (loc / "dir.toml").mkdir()  # 语法错、读不了
    d = Diagnostics(); lib = load_library(BUILTIN, loc, d)
    assert sorted(lib) == want_names and d.codes() == ["E604"] * 5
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


def test_builtin_mid360s_and_avia_resolve_to_manual_frames(tmp_path):
    lib = load_library(BUILTIN, None, Diagnostics())
    assert lib["livox_mid360s"].status == "verified" and lib["livox_mid360s"].mass_g == 265.0
    assert lib["livox_mid360s"].extra_frames[0].imu is True
    assert isinstance(lib["livox_mid360s"].mass_source, str) and "265 g" in lib["livox_mid360s"].mass_source
    assert lib["livox_avia"].status == "verified" and lib["livox_avia"].mass_g == 498.0
    assert lib["livox_avia"].extra_frames[0].imu is True
    assert isinstance(lib["livox_avia"].mass_source, str) and "498 g" in lib["livox_avia"].mass_source

    # 按官方 STEP 真实包围盒、最大圆柱与接插件子零件构造 MID-360S_ASM
    b_s = SceneBuilder("mid360s_scene")
    b_s.place(b_s.component("Deck", [box((300, 300, 10))]))
    asm_s = b_s.place(b_s.component("MID-360S_ASM"))
    b_s.place(b_s.component("OUT_SHELL", [
        box((64.886, 60.0, 64.886), center=(0.0, 4.083, 0.0), name="外壳"),
        cyl(25.5, 4.49, axis="y", center=(0.0, 10.341, 0.0), name="顶盖"),
    ]), parent=asm_s)
    b_s.place(b_s.component("HANGCHA_ASM_15_ASM", [
        box((11.8, 12.309, 20.0), center=(5.9, 0.0, 0.0), name="航插"),
    ]), parent=asm_s, xyz=(26.5, -8.667, 0.0))
    s_mid = b_s.build()
    assert near(s_mid.local_bbox(Target(asm_s, None))[0], (-32.443, -25.917, -32.443), 1e-6)
    assert near(s_mid.local_bbox(Target(asm_s, None))[1], (38.3, 34.083, 32.443), 1e-6)

    cfg_s = MINI + (
        '[base]\nlink = "base_link"\n[[link]]\nname = "base_link"\nparts = ["Deck"]\n'
        '[[sensor]]\nname = "lidar_link"\nparent = "base_link"\npart = "MID-360S_ASM"\ntype = "livox_mid360s"\n'
    )
    dir_s = tmp_path / "mid360s"; dir_s.mkdir()
    r_s, d_s = plan_of(dir_s, s_mid, cfg_s)
    assert r_s is not None and not [c for c in d_s.codes() if c[0] in "EW" and c != "W803"]
    links_s = {l.name: l for l in r_s.plan.links}
    f_s = links_s["lidar_link"].cad_frame
    assert near(f_s.origin, (0.0, 21.083, 0.0), 1e-6)
    assert near(f_s.x, (-1.0, 0.0, 0.0), 1e-12) and near(f_s.y, (0.0, 0.0, 1.0), 1e-12) and near(f_s.z, (0.0, 1.0, 0.0), 1e-12)
    assert near(links_s["lidar_imu_link"].cad_frame.origin, (-11.0, -23.037, 23.29), 1e-6)
    cands_s = fill.sensor_candidates(s_mid, lib)
    assert [(c["path"][-1], c["type"], c["size_ok"]) for c in cands_s] == [
        ("MID-360S_ASM:1", "livox_mid360", True),
        ("MID-360S_ASM:1", "livox_mid360s", True),
    ]

    # 按官方 STEP 真实包围盒、侧面圆柱与外层/FOV 结构构造 LIVOX_AVIA
    b_a = SceneBuilder("avia_scene")
    b_a.place(b_a.component("Deck", [box((300, 300, 10))]))
    asm_a = b_a.place(b_a.component("LIVOX_AVIA_ASM"))
    avia = b_a.place(b_a.component("LIVOX_AVIA", [
        box((91.0, 64.8, 75.55), center=(65.3, 48.3, -31.325), name="机身"),
        cyl(13.5, 2.1, axis="z", center=(97.3, 47.8, -5.10), name="接插件"),  # STEP 圆柱起点 -6.21、t=[0.06, 2.16] 的中点
    ]), parent=asm_a)
    b_a.place(b_a.component("LIVOX_AVIA_FOV", [
        box((1316.937, 0.001, 1123.13), center=(0.0005, 0.0, -555.235), name="视场"),
    ]), parent=asm_a)
    s_avia = b_a.build()
    assert near(s_avia.local_bbox(Target(avia, None))[0], (19.8, 15.9, -69.1), 1e-6)
    assert near(s_avia.local_bbox(Target(avia, None))[1], (110.8, 80.7, 6.45), 1e-6)

    cfg_a = MINI + (
        'exclude = ["LIVOX_AVIA_FOV"]\n'
        '[base]\nlink = "base_link"\n[[link]]\nname = "base_link"\nparts = ["Deck"]\n'
        '[[sensor]]\nname = "lidar_link"\nparent = "base_link"\npart = "LIVOX_AVIA"\ntype = "livox_avia"\n'
    )
    dir_a = tmp_path / "avia"; dir_a.mkdir()
    r_a, d_a = plan_of(dir_a, s_avia, cfg_a)
    assert r_a is not None and not [c for c in d_a.codes() if c[0] in "EW" and c != "W803"]
    links_a = {l.name: l for l in r_a.plan.links}
    f_a = links_a["lidar_link"].cad_frame
    assert near(f_a.origin, (19.8, 48.3, -38.5), 1e-6)
    assert near(f_a.x, (-1.0, 0.0, 0.0), 1e-12) and near(f_a.y, (0.0, 0.0, 1.0), 1e-12) and near(f_a.z, (0.0, 1.0, 0.0), 1e-12)
    assert near(links_a["lidar_imu_link"].cad_frame.origin, (61.45, 76.7, -61.76), 1e-6)
    cands_a = fill.sensor_candidates(s_avia, lib)
    assert [(c["path"][-1], c["type"], c["size_ok"]) for c in cands_a] == [("LIVOX_AVIA:1", "livox_avia", True)]
    assert {c["path"][-1] for c in cands_a}.isdisjoint({"LIVOX_AVIA_ASM:1", "LIVOX_AVIA_FOV:1"})


def test_fovy_deg_and_imu_fields_parse_and_validate(tmp_path):
    loc = tmp_path / "sensors"
    loc.mkdir()
    good = (
        'name = "cam_imu"\n'
        'status = "verified"\n'
        'fovy_deg = 58\n'
        'imu = true\n'
        '[origin]\n'
        'feature = "part_origin"\n'
        '[axes]\n'
        'z = "+Z"\n'
        'y = "-Y"\n'
        'keep = "z"\n'
        '[[extra_frame]]\n'
        'name = "rgb"\n'
        'xyz_mm = [-15.0, 0.0, 0.0]\n'
        'rpy_deg = [0.0, 0.0, 0.0]\n'
        'fovy_deg = 42.5\n'
        '[[extra_frame]]\n'
        'name = "motion"\n'
        'xyz_mm = [1.0, 2.0, 3.0]\n'
        'rpy_deg = [0.0, 0.0, 0.0]\n'
        'imu = true\n'
    )
    (loc / "cam_imu.toml").write_text(good, encoding="utf-8")
    d = Diagnostics()
    lib = load_library(BUILTIN, loc, d)
    assert not d.codes()
    e = lib["cam_imu"]
    assert e.fovy_deg == 58.0 and isinstance(e.fovy_deg, float) and e.imu is True
    assert e.extra_frames[0].fovy_deg == 42.5 and e.extra_frames[0].imu is False
    assert e.extra_frames[1].fovy_deg is None and e.extra_frames[1].imu is True


@pytest.mark.parametrize(
    "top_line",
    [
        "fovy_deg = 0\n",
        "fovy_deg = 0.0\n",
        "fovy_deg = -15.0\n",
        "fovy_deg = 180\n",
        "fovy_deg = 180.0\n",
        "fovy_deg = 210.5\n",
        "fovy_deg = nan\n",
        "fovy_deg = inf\n",
        "fovy_deg = -inf\n",
        "fovy_deg = true\n",
        'fovy_deg = "58"\n',
        "imu = 1\n",
        "imu = 0\n",
        'imu = "true"\n',
    ],
)
def test_bad_top_level_fovy_or_imu_is_E604(tmp_path, top_line):
    loc = tmp_path / "sensors"
    loc.mkdir()
    body = (
        'name = "bad_top"\n'
        'status = "unverified"\n'
        + top_line
        + '[origin]\nfeature = "part_origin"\n[axes]\nz = "+Z"\ny = "-Y"\nkeep = "z"\n'
    )
    (loc / "bad_top.toml").write_text(body, encoding="utf-8")
    d = Diagnostics()
    lib = load_library(BUILTIN, loc, d)
    assert "bad_top" not in lib and d.codes() == ["E604"]


@pytest.mark.parametrize(
    "ef_line",
    [
        "fovy_deg = 0.0\n",
        "fovy_deg = 180.0\n",
        "fovy_deg = -1.0\n",
        "fovy_deg = nan\n",
        "fovy_deg = inf\n",
        "fovy_deg = false\n",
        'fovy_deg = "42"\n',
        "imu = 1\n",
        'imu = "false"\n',
    ],
)
def test_bad_extra_frame_fovy_or_imu_is_E604(tmp_path, ef_line):
    loc = tmp_path / "sensors"
    loc.mkdir()
    body = (
        'name = "bad_ef"\n'
        'status = "unverified"\n'
        '[origin]\nfeature = "part_origin"\n[axes]\nz = "+Z"\ny = "-Y"\nkeep = "z"\n'
        '[[extra_frame]]\nname = "sub"\nxyz_mm = [0, 0, 0]\nrpy_deg = [0, 0, 0]\n'
        + ef_line
    )
    (loc / "bad_ef.toml").write_text(body, encoding="utf-8")
    d = Diagnostics()
    lib = load_library(BUILTIN, loc, d)
    assert "bad_ef" not in lib and d.codes() == ["E604"]

import math

import pytest

from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import fill, mjcf, vec
from furdf.core.diag import Diagnostics
from furdf.core.resolve import finish_model
from furdf.core.sensor_lib import check_entry_use, load_library
from furdf.core.structure import Target
from furdf.core.vec import Frame
from helpers.build import BUILTIN, MINI, plan_of
from helpers.geom import near


def _is_right_handed(fr: Frame, tol: float = 1e-12) -> bool:
    return (
        abs(vec.length(fr.x) - 1.0) < tol
        and abs(vec.length(fr.y) - 1.0) < tol
        and abs(vec.length(fr.z) - 1.0) < tol
        and near(vec.cross(fr.x, fr.y), fr.z, tol)
    )


def _inside_bbox(pt, lo, hi) -> bool:
    return all(lo[k] < pt[k] < hi[k] for k in range(3))


def _d435_bodies(cover_name: str, solid_name: str) -> list[dict]:
    """按官方 CAD（D435_Solid / D435i_Solid）实测 B-Rep 几何构造两个实体及安装螺孔圆柱。"""
    cover = box((83.1900, 15.3900, 0.0660), center=(1.4000, 0.0000, -0.0670), name=cover_name)
    solid = box((89.8296, 25.0000, 25.0500), center=(0.0104, 0.0000, -12.5250), name=solid_name)
    tripod = cyl(3.175, 9.0, axis="y", center=(0.0, -7.5, -14.9), name="1/4-20螺孔")
    m3_left = cyl(1.25, 3.5, axis="z", center=(-22.5, 0.0, -23.3), name="M3左")
    m3_right = cyl(1.25, 3.5, axis="z", center=(22.5, 0.0, -23.3), name="M3右")
    solid["cylinders"] = tripod["cylinders"] + m3_left["cylinders"] + m3_right["cylinders"]
    return [cover, solid]


def _d405_bodies(with_cover: bool = True) -> list[dict]:
    """按官方 CAD（D405_Solid）实测 B-Rep 几何构造裸机（及可选前盖保护膜撕手 d405 cover）。"""
    solid = box((42.0900, 42.0000, 23.0000), center=(-0.0450, 0.0000, -11.5000), name="D405 Solid")
    tripod = cyl(3.175, 4.5, axis="y", center=(0.0, -18.25, -14.65), name="1/4-20螺孔")
    m3_a = cyl(1.25, 5.5, axis="z", center=(-10.0, 0.0, -20.25), name="M3_A")
    m3_b = cyl(1.25, 5.5, axis="z", center=(10.0, 0.0, -20.25), name="M3_B")
    solid["cylinders"] = tripod["cylinders"] + m3_a["cylinders"] + m3_b["cylinders"]
    if not with_cover:
        return [solid]
    cover = box((45.5534, 39.6000, 0.1000), center=(2.9767, 0.0000, -0.0200), name="d405 cover")
    return [cover, solid]


def test_realsense_entries_metadata_and_citations():
    d = Diagnostics()
    lib = load_library(BUILTIN, None, d)
    assert not d.codes()
    for key, want_mass, table_ref in (
        ("realsense_d435", 75.0, "Table 3-52"),
        ("realsense_d435i", 75.0, "Table 3-52"),
        ("realsense_d405", 58.0, "Table 3-54"),
    ):
        e = lib[key]
        assert e.status == "verified"
        assert e.mass_g == want_mass
        assert e.mass_source is not None and "337029-017" in e.mass_source and table_ref in e.mass_source
        assert e.fovy_deg == 58.0
        assert e.imu is False

    assert len(lib["realsense_d435"].extra_frames) == 1
    c_435 = lib["realsense_d435"].extra_frames[0]
    assert c_435.name == "color" and c_435.xyz == (-15.0, 0.0, 0.0) and c_435.rpy == (0.0, 0.0, 0.0)
    assert c_435.fovy_deg == 42.0 and c_435.imu is False

    assert [f.name for f in lib["realsense_d435i"].extra_frames] == ["color", "imu"]
    c_435i, imu_435i = lib["realsense_d435i"].extra_frames
    assert c_435i.xyz == (-15.0, 0.0, 0.0) and c_435i.rpy == (0.0, 0.0, 0.0) and c_435i.fovy_deg == 42.0 and c_435i.imu is False
    assert imu_435i.xyz == (5.52, -5.1, -11.74) and imu_435i.rpy == (0.0, 0.0, 0.0) and imu_435i.fovy_deg is None and imu_435i.imu is True

    assert lib["realsense_d405"].extra_frames == ()


def test_realsense_d435_and_d435i_resolve_optical_color_and_imu_frames(tmp_path):
    lib = load_library(BUILTIN, None, Diagnostics())
    b = SceneBuilder("realsense_d43x_scene")
    b.place(b.component("Deck", [box((300, 300, 10))]))
    d435 = b.place(b.component("D435_Solid", _d435_bodies("d435 cover", "D435 Solid")))
    d435i = b.place(b.component("D435i_Solid", _d435_bodies("D435i cvr", "D435i Solid")), xyz=(0.0, 100.0, 50.0), rpy_deg=(0.0, 0.0, 90.0))
    st = b.build()

    bb_435 = st.local_bbox(Target(d435, None))
    assert near(bb_435[0], (-44.9044, -12.5, -25.05), 1e-6)
    assert near(bb_435[1], (44.9252, 12.5, 0.0), 1e-6)

    cands = fill.sensor_candidates(st, lib)
    assert [(c["path"][-1], c["type"], c["size_ok"]) for c in cands] == [
        ("D435_Solid:1", "realsense_d435", True),
        ("D435i_Solid:1", "realsense_d435i", True),
    ]

    cfg = MINI + (
        '[base]\nlink = "base_link"\n'
        '[[link]]\nname = "base_link"\nparts = ["Deck"]\n'
        '[[sensor]]\nname = "front_camera_link"\nparent = "base_link"\npart = "D435_Solid"\ntype = "realsense_d435"\n'
        '[[sensor]]\nname = "wrist_camera_link"\nparent = "base_link"\npart = "D435i_Solid"\ntype = "realsense_d435i"\n'
    )
    work = tmp_path / "d43x"
    work.mkdir()
    res, diags = plan_of(work, st, cfg)
    assert res is not None and not [c for c in diags.codes() if c[0] in "EW" and c != "W803"]
    links = {lk.name: lk for lk in res.plan.links}

    # 1. D435（单位位姿）：光学系 +Z=(0,0,1) 朝前、+X=(-1,0,0) 朝右、+Y=(0,-1,0) 朝下
    f_d435 = links["front_camera_link"].cad_frame
    assert _is_right_handed(f_d435)
    assert near(f_d435.x, (-1.0, 0.0, 0.0), 1e-12)
    assert near(f_d435.y, (0.0, -1.0, 0.0), 1e-12)
    assert near(f_d435.z, (0.0, 0.0, 1.0), 1e-12)
    assert near(f_d435.origin, (17.5104, 0.0, -4.3), 1e-6)

    f_d435_color = links["front_camera_color_link"].cad_frame
    assert _is_right_handed(f_d435_color)
    assert near(f_d435_color.origin, (32.5104, 0.0, -4.3), 1e-6)
    assert near(f_d435_color.x, f_d435.x, 1e-12) and near(f_d435_color.y, f_d435.y, 1e-12) and near(f_d435_color.z, f_d435.z, 1e-12)

    # 2. D435i（旋转安装位姿）：换回零件自身局部坐标核对深度、彩色与 IMU 原点及外壳包含关系
    inst_435i = st.frame(d435i)
    f_435i_local = links["wrist_camera_link"].cad_frame.express_in(inst_435i)
    f_435i_color_local = links["wrist_camera_color_link"].cad_frame.express_in(inst_435i)
    f_435i_imu_local = links["wrist_camera_imu_link"].cad_frame.express_in(inst_435i)
    for fr in (f_435i_local, f_435i_color_local, f_435i_imu_local):
        assert _is_right_handed(fr)
        assert near(fr.x, (-1.0, 0.0, 0.0), 1e-12)
        assert near(fr.y, (0.0, -1.0, 0.0), 1e-12)
        assert near(fr.z, (0.0, 0.0, 1.0), 1e-12)
    assert near(f_435i_local.origin, (17.5104, 0.0, -4.3), 1e-6)
    assert near(f_435i_color_local.origin, (32.5104, 0.0, -4.3), 1e-6)
    assert near(f_435i_imu_local.origin, (11.9904, 5.1, -16.04), 1e-6)
    assert _inside_bbox(f_435i_imu_local.origin, *st.local_bbox(Target(d435i, None)))

    # 3. 传感器库质量写入 link 惯量（各 75 g = 0.075 kg）
    assert math.isclose(res.plan.inertials["front_camera_link"].mass_kg, 0.075, rel_tol=1e-9)
    assert math.isclose(res.plan.inertials["wrist_camera_link"].mass_kg, 0.075, rel_tol=1e-9)

    # 4. MJCF 相机旋转约定核对：光学系绕 +X 转 π 后，MuJoCo 相机的 −Z 指向光学系 +Z（镜头前方），+Y 指向镜头上方
    mj_cam = f_d435.compose(Frame.from_xyz_rpy((0.0, 0.0, 0.0), (math.pi, 0.0, 0.0)))
    assert near(vec.mul(mj_cam.z, -1.0), (0.0, 0.0, 1.0), 1e-12)  # MuJoCo 相机看 −Z = CAD +Z（镜头前方）
    assert near(mj_cam.y, (0.0, 1.0, 0.0), 1e-12)                 # MuJoCo 相机上 +Y = CAD +Y（相机顶面）
    assert near(mj_cam.x, (-1.0, 0.0, 0.0), 1e-12)                # MuJoCo 相机右 +X = 光学系 +X
    model = finish_model(res.plan, None, Diagnostics())
    xml = mjcf.mjcf_text(model, Diagnostics())
    assert 'name="front_camera_link_cam"' in xml and 'name="wrist_camera_link_cam"' in xml


@pytest.mark.parametrize("with_cover", [True, False])
def test_realsense_d405_resolves_identically_with_or_without_peel_cover(tmp_path, with_cover):
    lib = load_library(BUILTIN, None, Diagnostics())
    b = SceneBuilder("realsense_d405_scene")
    b.place(b.component("Deck", [box((200, 200, 10))]))
    d405 = b.place(b.component("D405_Solid", _d405_bodies(with_cover=with_cover)), xyz=(15.0, -25.0, 80.0), rpy_deg=(10.0, -20.0, 35.0))
    st = b.build()

    cands = fill.sensor_candidates(st, lib)
    assert [(c["path"][-1], c["type"], c["size_ok"]) for c in cands] == [("D405_Solid:1", "realsense_d405", True)]

    cfg = MINI + (
        '[base]\nlink = "base_link"\n'
        '[[link]]\nname = "base_link"\nparts = ["Deck"]\n'
        '[[sensor]]\nname = "hand_camera_link"\nparent = "base_link"\npart = "D405_Solid"\ntype = "realsense_d405"\n'
    )
    work = tmp_path / f"d405_{with_cover}"
    work.mkdir()
    res, diags = plan_of(work, st, cfg)
    assert res is not None and not [c for c in diags.codes() if c[0] in "EW" and c != "W803"]
    links = {lk.name: lk for lk in res.plan.links}
    assert set(links) == {"base_link", "hand_camera_link"}

    f_local = links["hand_camera_link"].cad_frame.express_in(st.frame(d405))
    assert _is_right_handed(f_local)
    assert near(f_local.origin, (9.0, 0.0, -3.77), 1e-6)
    assert near(f_local.x, (-1.0, 0.0, 0.0), 1e-12)
    assert near(f_local.y, (0.0, -1.0, 0.0), 1e-12)
    assert near(f_local.z, (0.0, 0.0, 1.0), 1e-12)
    assert math.isclose(res.plan.inertials["hand_camera_link"].mass_kg, 0.058, rel_tol=1e-9)


def test_realsense_entries_reject_mirrored_and_wrong_shell_size():
    lib = load_library(BUILTIN, None, Diagnostics())
    for key, bodies in (
        ("realsense_d435", _d435_bodies("d435 cover", "D435 Solid")),
        ("realsense_d435i", _d435_bodies("D435i cvr", "D435i Solid")),
        ("realsense_d405", _d405_bodies(with_cover=True)),
    ):
        b = SceneBuilder()
        inst = b.place(b.component("Cam", bodies), mirror="x")
        d = Diagnostics()
        assert not check_entry_use(lib[key], b.build(), Target(inst, None), "sensor[cam]", d)
        assert d.codes() == ["E603"]

        b_wrong = SceneBuilder()
        wrong = b_wrong.place(b_wrong.component("Wrong", [box((124.0, 29.0, 26.0))]))  # D455 尺寸，必须拒掉
        d_wrong = Diagnostics()
        assert not check_entry_use(lib[key], b_wrong.build(), Target(wrong, None), "sensor[cam]", d_wrong)
        assert d_wrong.codes() == ["E602"]

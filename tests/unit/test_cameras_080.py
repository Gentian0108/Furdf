import math
import xml.etree.ElementTree as ET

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


def _zed_2i_bodies() -> list[dict]:
    """按 Stereolabs 官方 CAD（ZED 2i.step）实测 B-Rep 包围盒与安装螺孔圆柱构造实体。"""
    housing = box(
        (175.2482, 37.2980, 30.2505),
        center=(-36.6542, -14.1446, 6.38955),
        name="ZED 2i Housing",
    )
    usb_boss = box(
        (28.1981, 5.7040, 9.5000),
        center=(-36.65385, 7.3564, 1.7895),
        name="ZED 2i Connector Boss",
    )
    tripod = cyl(2.5578, 6.5, axis="z", center=(-36.6538, -17.2993, -4.9857), name="1/4-20螺孔")
    m3_bot_l = cyl(1.2645, 9.5, axis="z", center=(-18.6538, -17.2993, -3.4857), name="底部M3左")
    m3_bot_r = cyl(1.2645, 9.5, axis="z", center=(-54.6538, -17.2993, -3.4857), name="底部M3右")
    m3_rear_1 = cyl(1.2645, 7.7, axis="y", center=(40.0462, 0.2544, 13.3895), name="背面M3左上")
    m3_rear_2 = cyl(1.2645, 7.7, axis="y", center=(-113.3538, 0.2544, 13.3895), name="背面M3右上")
    housing["cylinders"] = (
        tripod["cylinders"]
        + m3_bot_l["cylinders"]
        + m3_bot_r["cylinders"]
        + m3_rear_1["cylinders"]
        + m3_rear_2["cylinders"]
    )
    return [housing, usb_boss]


def _gemini_335_bodies(with_fov: bool = True) -> list[dict]:
    """按 Orbbec 官方 CAD（Gemini 335 Asm with FOV V2.0）实测 B-Rep 几何构造机壳、前盖玻璃、螺孔与可选视场示意壳。"""
    housing = box(
        (89.4596, 25.0247, 30.0000),
        center=(0.0, -0.00005, -3.6500),
        name="前壳与后壳",
    )
    glass = box((83.4270, 18.7062, 0.7000), center=(0.0, 0.0, 10.6500), name="前盖玻璃")
    tripod = cyl(4.0, 7.399, axis="y", center=(0.0, -8.6004, -8.7500), name="1/4-20螺孔")
    m3_left = cyl(1.325, 3.8, axis="z", center=(22.5, 0.0, -16.5500), name="背面M3左")
    m3_right = cyl(1.325, 3.8, axis="z", center=(-22.5, 0.0, -16.5500), name="背面M3右")
    housing["cylinders"] = tripod["cylinders"] + m3_left["cylinders"] + m3_right["cylinders"]
    if not with_fov:
        return [housing, glass]
    fov_ir_l = box((21.8614, 21.8570, 8.5400), center=(25.0, 0.0, 10.4300), name="左红外视场壳")
    fov_ir_r = box((21.8614, 21.8570, 8.5400), center=(-25.0, 0.0, 10.4300), name="右红外视场壳")
    fov_ldm = box((17.0078, 17.0110, 6.0000), center=(0.0, 0.0, 11.7800), name="激光投射视场壳")
    return [housing, glass, fov_ir_l, fov_ir_r, fov_ldm]


def _gemini_335l_bodies(with_fov: bool = True) -> list[dict]:
    """按 Orbbec 官方 CAD（Gemini 335L Asm with FOV）实测 B-Rep 几何构造机壳、前盖玻璃、螺孔与可选前端视场件。"""
    housing = box(
        (124.0222, 29.0315, 27.0000),
        center=(0.0, -0.00435, -13.5000),
        name="1111机壳",
    )
    glass = box((113.4000, 18.4000, 0.7000), center=(0.0, 0.0, -0.4000), name="前盖玻璃")
    tripod = cyl(4.15, 10.778, axis="y", center=(0.0, -8.0609, -15.7950), name="1/4-20螺孔")
    housing["cylinders"] = tripod["cylinders"]
    if not with_fov:
        return [housing, glass]
    fov_lens = box((114.2926, 19.2888, 7.1379), center=(0.0, 0.0, -1.39105), name="LENS视场件")
    return [housing, glass, fov_lens]


def test_cameras_080_entries_metadata_and_citations():
    d = Diagnostics()
    lib = load_library(BUILTIN, None, d)
    assert not d.codes()

    zed = lib["zed_2i"]
    assert zed.status == "verified"
    assert zed.mass_g == 229.0
    assert zed.mass_source is not None and "Rev 1.6" in zed.mass_source and "229 g" in zed.mass_source
    assert zed.fovy_deg == 70.0
    assert zed.imu is False
    assert len(zed.extra_frames) == 1
    zed_r = zed.extra_frames[0]
    assert zed_r.name == "right"
    assert zed_r.xyz == (120.0, 0.0, 0.0) and zed_r.rpy == (0.0, 0.0, 0.0)
    assert zed_r.fovy_deg == 70.0 and zed_r.imu is False

    g335 = lib["orbbec_gemini_335"]
    assert g335.status == "verified"
    assert g335.mass_g == 97.0
    assert g335.mass_source is not None and "Version 2.0" in g335.mass_source and "Table 3-2-3" in g335.mass_source
    assert g335.fovy_deg == 65.0 and g335.imu is False
    assert [f.name for f in g335.extra_frames] == ["color", "imu"]
    c_335, imu_335 = g335.extra_frames
    assert c_335.xyz == (14.0, 0.0, 1.66) and c_335.rpy == (0.0, 0.0, 0.0)
    assert c_335.fovy_deg == 55.0 and c_335.imu is False
    assert imu_335.xyz == (0.25, 0.07, -16.95) and imu_335.rpy == (0.0, 0.0, 0.0)
    assert imu_335.fovy_deg is None and imu_335.imu is True

    g335l = lib["orbbec_gemini_335l"]
    assert g335l.status == "verified"
    assert g335l.mass_g == 133.0
    assert g335l.mass_source is not None and "Version 2.0" in g335l.mass_source and "Table 3-2-3" in g335l.mass_source
    assert g335l.fovy_deg == 65.0 and g335l.imu is False
    assert [f.name for f in g335l.extra_frames] == ["color", "imu"]
    c_335l, imu_335l = g335l.extra_frames
    assert c_335l.xyz == (23.75, 0.0, 0.0) and c_335l.rpy == (0.0, 0.0, 0.0)
    assert c_335l.fovy_deg == 68.0 and c_335l.imu is False
    assert imu_335l.xyz == (7.87, 1.07, -14.25) and imu_335l.rpy == (0.0, 0.0, 0.0)
    assert imu_335l.fovy_deg is None and imu_335l.imu is True


def test_zed_2i_resolves_3d_skew_pose_left_right_optical_frames_and_mjcf(tmp_path):
    lib = load_library(BUILTIN, None, Diagnostics())
    b = SceneBuilder("zed_2i_scene")
    b.place(b.component("Deck", [box((400, 400, 12))]))
    z_id = b.place(b.component("ZED 2i", _zed_2i_bodies()))
    z_skew = b.place(
        b.component("ZED_2i_Mast", _zed_2i_bodies()),
        xyz=(125.0, -80.0, 310.0),
        rpy_deg=(17.5, -23.0, 142.0),
    )
    st = b.build()

    bb = st.local_bbox(Target(z_id, None))
    assert near(bb[0], (-124.2783, -32.7936, -8.7357), 1e-6)
    assert near(bb[1], (50.9699, 10.2084, 21.5148), 1e-6)

    cands = fill.sensor_candidates(st, lib)
    assert [(c["path"][-1], c["type"], c["size_ok"]) for c in cands] == [
        ("ZED 2i:1", "zed_2i", True),
        ("ZED_2i_Mast:1", "zed_2i", True),
    ]

    cfg = MINI + (
        '[base]\nlink = "base_link"\n'
        '[[link]]\nname = "base_link"\nparts = ["Deck"]\n'
        '[[sensor]]\nname = "front_zed_link"\nparent = "base_link"\npart = "ZED 2i"\ntype = "zed_2i"\n'
        '[[sensor]]\nname = "mast_zed_link"\nparent = "base_link"\npart = "ZED_2i_Mast"\ntype = "zed_2i"\n'
    )
    work = tmp_path / "zed2i"
    work.mkdir()
    res, diags = plan_of(work, st, cfg)
    assert res is not None and not [c for c in diags.codes() if c[0] in "EW" and c != "W803"]
    links = {lk.name: lk for lk in res.plan.links}

    # 1. 单位位姿与三维斜置位姿下，换回零件局部坐标核对左右目光学坐标系与工程图基准面
    for inst_id, prefix in ((z_id, "front_zed"), (z_skew, "mast_zed")):
        inst_fr = st.frame(inst_id)
        f_world_l = links[f"{prefix}_link"].cad_frame
        f_world_r = links[f"{prefix}_right_link"].cad_frame
        assert _is_right_handed(f_world_l) and _is_right_handed(f_world_r)
        # 世界系下右目相对左目的位移严格等于左目 +X 轴方向 120.0 mm
        assert near(vec.sub(f_world_r.origin, f_world_l.origin), vec.mul(f_world_l.x, 120.0), 1e-9)

        fl = f_world_l.express_in(inst_fr)
        fr = f_world_r.express_in(inst_fr)
        for f_loc in (fl, fr):
            assert _is_right_handed(f_loc)
            assert near(f_loc.x, (-1.0, 0.0, 0.0), 1e-12)
            assert near(f_loc.y, (0.0, 0.0, -1.0), 1e-12)
            assert near(f_loc.z, (0.0, -1.0, 0.0), 1e-12)
        # 核对与 ZED 2i 工程图（第 7 页剖面 A-A）1/4-20 螺孔基准 (-36.6538, -17.2993, -8.7357) 的几何一致性（<= 0.01 mm）
        assert near(fl.origin, (-36.6538 + 60.0, -17.2993 - 7.48, -8.7357 + 15.12525), 0.01)
        assert near(fr.origin, (-36.6538 - 60.0, -17.2993 - 7.48, -8.7357 + 15.12525), 0.01)

    assert math.isclose(res.plan.inertials["front_zed_link"].mass_kg, 0.229, rel_tol=1e-9)
    assert math.isclose(res.plan.inertials["mast_zed_link"].mass_kg, 0.229, rel_tol=1e-9)

    # 2. MJCF 生成：左右目均生成 fovy="70" 的 <camera>，绕 +X 转 pi 后 MuJoCo -Z 看镜头前方（CAD -Y）、+Y 指顶面（CAD +Z）
    mj_cam = links["front_zed_link"].cad_frame.compose(Frame.from_xyz_rpy((0.0, 0.0, 0.0), (math.pi, 0.0, 0.0)))
    assert near(vec.mul(mj_cam.z, -1.0), (0.0, -1.0, 0.0), 1e-12)
    assert near(mj_cam.y, (0.0, 0.0, 1.0), 1e-12)
    assert near(mj_cam.x, (-1.0, 0.0, 0.0), 1e-12)

    model = finish_model(res.plan, None, Diagnostics())
    assert model is not None
    xml = mjcf.mjcf_text(model, Diagnostics())
    root = ET.fromstring(xml)
    cams = {c.attrib["name"]: c.attrib for c in root.iter("camera")}
    for cname in ("front_zed_link_cam", "front_zed_right_link_cam", "mast_zed_link_cam", "mast_zed_right_link_cam"):
        assert cname in cams
        assert cams[cname]["fovy"] == "70"
    assert root.find("sensor") is None


@pytest.mark.parametrize("with_fov", [True, False])
def test_orbbec_gemini_335_resolves_identically_with_or_without_fov_shells_in_3d_skew_pose(tmp_path, with_fov):
    lib = load_library(BUILTIN, None, Diagnostics())
    b = SceneBuilder("gemini_335_scene")
    b.place(b.component("Deck", [box((300, 300, 10))]))
    g_inst = b.place(
        b.component("00_GEMINI_335_3D_ALL_ASM_ASM_3", _gemini_335_bodies(with_fov=with_fov)),
        xyz=(-45.0, 210.0, 165.0),
        rpy_deg=(-12.0, 28.5, -67.0),
    )
    st = b.build()

    cands = fill.sensor_candidates(st, lib)
    assert [(c["path"][-1], c["type"], c["size_ok"]) for c in cands] == [
        ("00_GEMINI_335_3D_ALL_ASM_ASM_3:1", "orbbec_gemini_335", True),
    ]

    cfg = MINI + (
        '[base]\nlink = "base_link"\n'
        '[[link]]\nname = "base_link"\nparts = ["Deck"]\n'
        '[[sensor]]\nname = "head_rgbd_link"\nparent = "base_link"\n'
        'part = "00_GEMINI_335_3D_ALL_ASM_ASM_3"\ntype = "orbbec_gemini_335"\n'
    )
    work = tmp_path / f"g335_{with_fov}"
    work.mkdir()
    res, diags = plan_of(work, st, cfg)
    assert res is not None and not [c for c in diags.codes() if c[0] in "EW" and c != "W803"]
    links = {lk.name: lk for lk in res.plan.links}
    assert set(links) == {"base_link", "head_rgbd_link", "head_rgbd_color_link", "head_rgbd_imu_link"}

    inst_fr = st.frame(g_inst)
    f_depth_w = links["head_rgbd_link"].cad_frame
    f_color_w = links["head_rgbd_color_link"].cad_frame
    f_imu_w = links["head_rgbd_imu_link"].cad_frame
    assert _is_right_handed(f_depth_w) and _is_right_handed(f_color_w) and _is_right_handed(f_imu_w)

    # 世界系下核对彩色与 IMU 相对深度光学系的位移向量
    want_color_delta = vec.add(vec.mul(f_depth_w.x, 14.0), vec.mul(f_depth_w.z, 1.66))
    want_imu_delta = vec.add(
        vec.add(vec.mul(f_depth_w.x, 0.25), vec.mul(f_depth_w.y, 0.07)),
        vec.mul(f_depth_w.z, -16.95),
    )
    assert near(vec.sub(f_color_w.origin, f_depth_w.origin), want_color_delta, 1e-9)
    assert near(vec.sub(f_imu_w.origin, f_depth_w.origin), want_imu_delta, 1e-9)

    # 换回 STEP 局部坐标：与背面 M3 安装孔 (22.5, 0, -18.65) 及底部 1/4-20 螺孔 (0, -12.5, -8.75) 两套基准 0.0001 mm 一致
    f_depth_l = f_depth_w.express_in(inst_fr)
    f_color_l = f_color_w.express_in(inst_fr)
    f_imu_l = f_imu_w.express_in(inst_fr)
    for fr in (f_depth_l, f_color_l, f_imu_l):
        assert _is_right_handed(fr)
        assert near(fr.x, (-1.0, 0.0, 0.0), 1e-12)
        assert near(fr.y, (0.0, -1.0, 0.0), 1e-12)
        assert near(fr.z, (0.0, 0.0, 1.0), 1e-12)
    assert near(f_depth_l.origin, (25.0, 0.0, 7.12), 1e-3)
    assert near(f_color_l.origin, (11.0, 0.0, 8.78), 1e-3)
    assert near(f_imu_l.origin, (24.75, -0.07, -9.83), 1e-3)
    # IMU 必须严格位于裸机壳体包围盒内部（不依赖视场示意壳）
    assert _inside_bbox(f_imu_l.origin, (-44.7298, -12.5124, -18.65), (44.7298, 12.5123, 11.35))
    assert math.isclose(res.plan.inertials["head_rgbd_link"].mass_kg, 0.097, rel_tol=1e-9)

    # MJCF 生成核对：深度 65°、彩色 55°、IMU 生成三项惯导传感器且不误生成 <camera>
    model = finish_model(res.plan, None, Diagnostics())
    assert model is not None
    xml = mjcf.mjcf_text(model, Diagnostics())
    root = ET.fromstring(xml)
    cams = {c.attrib["name"]: c.attrib for c in root.iter("camera")}
    assert set(cams) == {"head_rgbd_link_cam", "head_rgbd_color_link_cam"}
    assert cams["head_rgbd_link_cam"]["fovy"] == "65"
    assert cams["head_rgbd_color_link_cam"]["fovy"] == "55"
    sens = root.find("sensor")
    assert sens is not None
    assert [(el.tag, el.attrib["name"], el.attrib.get("site") or el.attrib.get("objname")) for el in sens] == [
        ("accelerometer", "head_rgbd_imu_accel", "head_rgbd_imu_link_site"),
        ("gyro", "head_rgbd_imu_gyro", "head_rgbd_imu_link_site"),
        ("framequat", "head_rgbd_imu_quat", "head_rgbd_imu_link_site"),
    ]


@pytest.mark.parametrize("with_fov", [True, False])
def test_orbbec_gemini_335l_resolves_identically_with_or_without_fov_lens_in_3d_skew_pose(tmp_path, with_fov):
    lib = load_library(BUILTIN, None, Diagnostics())
    b = SceneBuilder("gemini_335l_scene")
    b.place(b.component("Deck", [box((300, 300, 10))]))
    gl_inst = b.place(
        b.component("00_GEMINI_335L_3D_ALL_ASM_2", _gemini_335l_bodies(with_fov=with_fov)),
        xyz=(85.0, 40.0, 420.0),
        rpy_deg=(33.0, -15.0, 52.0),
    )
    st = b.build()

    cands = fill.sensor_candidates(st, lib)
    assert [(c["path"][-1], c["type"], c["size_ok"]) for c in cands] == [
        ("00_GEMINI_335L_3D_ALL_ASM_2:1", "orbbec_gemini_335l", True),
    ]

    cfg = MINI + (
        '[base]\nlink = "base_link"\n'
        '[[link]]\nname = "base_link"\nparts = ["Deck"]\n'
        '[[sensor]]\nname = "chassis_camera_link"\nparent = "base_link"\n'
        'part = "00_GEMINI_335L_3D_ALL_ASM_2"\ntype = "orbbec_gemini_335l"\n'
    )
    work = tmp_path / f"g335l_{with_fov}"
    work.mkdir()
    res, diags = plan_of(work, st, cfg)
    assert res is not None and not [c for c in diags.codes() if c[0] in "EW" and c != "W803"]
    links = {lk.name: lk for lk in res.plan.links}
    assert set(links) == {"base_link", "chassis_camera_link", "chassis_camera_color_link", "chassis_camera_imu_link"}

    inst_fr = st.frame(gl_inst)
    f_depth_l = links["chassis_camera_link"].cad_frame.express_in(inst_fr)
    f_color_l = links["chassis_camera_color_link"].cad_frame.express_in(inst_fr)
    f_imu_l = links["chassis_camera_imu_link"].cad_frame.express_in(inst_fr)
    for fr in (f_depth_l, f_color_l, f_imu_l):
        assert _is_right_handed(fr)
        assert near(fr.x, (-1.0, 0.0, 0.0), 1e-12)
        assert near(fr.y, (0.0, -1.0, 0.0), 1e-12)
        assert near(fr.z, (0.0, 0.0, 1.0), 1e-12)
    # 与背面 Z=-27.0 前方 22.92 mm、前盖玻璃 Z=-0.05 后方 4.03 mm、底部 1/4-20 螺孔 Z=-15.795 前方 11.71 mm 三套基准均 <= 0.01 mm 一致
    assert near(f_depth_l.origin, (47.5, 0.0, -4.08), 0.01)
    assert near(f_color_l.origin, (23.75, 0.0, -4.08), 0.01)
    assert near(f_imu_l.origin, (39.63, -1.07, -18.33), 0.01)
    assert _inside_bbox(f_imu_l.origin, (-62.0111, -14.5201, -27.0), (62.0111, 14.5114, 0.0))
    assert math.isclose(res.plan.inertials["chassis_camera_link"].mass_kg, 0.133, rel_tol=1e-9)

    model = finish_model(res.plan, None, Diagnostics())
    assert model is not None
    xml = mjcf.mjcf_text(model, Diagnostics())
    root = ET.fromstring(xml)
    cams = {c.attrib["name"]: c.attrib for c in root.iter("camera")}
    assert set(cams) == {"chassis_camera_link_cam", "chassis_camera_color_link_cam"}
    assert cams["chassis_camera_link_cam"]["fovy"] == "65"
    assert cams["chassis_camera_color_link_cam"]["fovy"] == "68"
    sens = root.find("sensor")
    assert sens is not None
    assert [(el.tag, el.attrib["name"], el.attrib.get("site") or el.attrib.get("objname")) for el in sens] == [
        ("accelerometer", "chassis_camera_imu_accel", "chassis_camera_imu_link_site"),
        ("gyro", "chassis_camera_imu_gyro", "chassis_camera_imu_link_site"),
        ("framequat", "chassis_camera_imu_quat", "chassis_camera_imu_link_site"),
    ]


def test_cameras_080_reject_mirrored_wrong_shells_and_keep_part_hints_disjoint():
    lib = load_library(BUILTIN, None, Diagnostics())
    for key, bodies, wrong_box in (
        ("zed_2i", _zed_2i_bodies(), (125.2, 30.25, 26.62)),           # ZED Mini 尺寸，必须拒掉
        ("orbbec_gemini_335", _gemini_335_bodies(True), (89.83, 25.0, 25.05)),  # D435 厚度 25.05 mm，必须拒掉
        ("orbbec_gemini_335l", _gemini_335l_bodies(True), (89.46, 25.02, 30.0)),  # Gemini 335 尺寸，必须拒掉
    ):
        b_mir = SceneBuilder()
        mir = b_mir.place(b_mir.component("Cam", bodies), mirror="x")
        d_mir = Diagnostics()
        assert not check_entry_use(lib[key], b_mir.build(), Target(mir, None), "sensor[cam]", d_mir)
        assert d_mir.codes() == ["E603"]

        b_bad = SceneBuilder()
        bad = b_bad.place(b_bad.component("Wrong", [box(wrong_box)]))
        d_bad = Diagnostics()
        assert not check_entry_use(lib[key], b_bad.build(), Target(bad, None), "sensor[cam]", d_bad)
        assert d_bad.codes() == ["E602"]

    # 核对相似型号名不串台（如 Gemini 335 不误匹配 335L / 335Lg / 335Le，ZED 2i 不误匹配 ZED 2 / ZED Mini）
    b_names = SceneBuilder()
    b_names.place(b_names.component("ZED 2i", _zed_2i_bodies()))
    b_names.place(b_names.component("ZED 2", [box((175.2, 30.3, 33.0))]))
    b_names.place(b_names.component("ZED Mini", [box((125.2, 30.25, 26.62))]))
    b_names.place(b_names.component("Gemini 335", _gemini_335_bodies(False)))
    b_names.place(b_names.component("Gemini 335L", _gemini_335l_bodies(False)))
    b_names.place(b_names.component("Gemini 335Lg", [box((124.0, 29.0, 36.0))]))
    b_names.place(b_names.component("Gemini 335Le", [box((124.0, 29.0, 40.0))]))
    cands = fill.sensor_candidates(b_names.build(), lib)
    assert [(c["path"][-1], c["type"], c["size_ok"]) for c in cands] == [
        ("Gemini 335:1", "orbbec_gemini_335", True),
        ("Gemini 335L:1", "orbbec_gemini_335l", True),
        ("ZED 2i:1", "zed_2i", True),
    ]


def test_cameras_080_compile_and_verify_poses_in_real_mujoco(tmp_path):
    mujoco = pytest.importorskip("mujoco")
    b = SceneBuilder("all_cameras_080_mj")
    b.place(b.component("Deck", [box((500, 500, 15))]))
    b.place(b.component("ZED 2i", _zed_2i_bodies()), xyz=(100.0, 50.0, 120.0), rpy_deg=(15.0, -25.0, 40.0))
    b.place(b.component("Gemini 335", _gemini_335_bodies(True)), xyz=(-80.0, 110.0, 90.0), rpy_deg=(-20.0, 18.0, 130.0))
    b.place(b.component("Gemini 335L", _gemini_335l_bodies(True)), xyz=(30.0, -140.0, 200.0), rpy_deg=(12.0, 22.0, -75.0))
    st = b.build()

    cfg = MINI + (
        '[base]\nlink = "base_link"\n'
        '[[link]]\nname = "base_link"\nparts = ["Deck"]\n'
        '[[sensor]]\nname = "zed_link"\nparent = "base_link"\npart = "ZED 2i"\ntype = "zed_2i"\n'
        '[[sensor]]\nname = "g335_link"\nparent = "base_link"\npart = "Gemini 335"\ntype = "orbbec_gemini_335"\n'
        '[[sensor]]\nname = "g335l_link"\nparent = "base_link"\npart = "Gemini 335L"\ntype = "orbbec_gemini_335l"\n'
    )
    work = tmp_path / "mj_all"
    work.mkdir()
    res, diags = plan_of(work, st, cfg)
    assert res is not None and not diags.has_errors
    model = finish_model(res.plan, None, Diagnostics())
    assert model is not None
    xml = mjcf.mjcf_text(model, Diagnostics())

    m = mujoco.MjModel.from_xml_string(xml)
    d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)

    links = {lk.name: lk for lk in model.links}
    want_fovy = {
        "zed_link_cam": 70.0,
        "zed_right_link_cam": 70.0,
        "g335_link_cam": 65.0,
        "g335_color_link_cam": 55.0,
        "g335l_link_cam": 65.0,
        "g335l_color_link_cam": 68.0,
    }
    assert m.ncam == 6
    for cam_name, fovy in want_fovy.items():
        cid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, cam_name)
        assert cid >= 0
        assert math.isclose(float(m.cam_fovy[cid]), fovy, rel_tol=1e-6)
        link_name = cam_name[:-4]
        lk_fr = links[link_name].cad_frame
        # MuJoCo 世界坐标单位为 m（XML 格式化到 1e-6 m = 1e-3 mm）；相机光轴（-Z 列）必须和 Furdf 光学系 +Z 完全同向
        assert near(tuple(float(v) * 1000.0 for v in d.cam_xpos[cid]), lk_fr.origin, 2e-3)
        xmat = d.cam_xmat[cid]
        mj_look = (-float(xmat[2]), -float(xmat[5]), -float(xmat[8]))
        mj_right = (float(xmat[0]), float(xmat[3]), float(xmat[6]))
        mj_up = (float(xmat[1]), float(xmat[4]), float(xmat[7]))
        assert near(mj_look, lk_fr.z, 1e-5)
        assert near(mj_right, lk_fr.x, 1e-5)
        assert near(mj_up, vec.mul(lk_fr.y, -1.0), 1e-5)

    # 2 台带内置 IMU 的相机各生成 3 个惯导传感器（共 6 个），site 世界位姿与 IMU link 一致
    assert m.nsensor == 6
    for imu_link_name in ("g335_imu_link", "g335l_imu_link"):
        sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"{imu_link_name}_site")
        assert sid >= 0
        lk_fr = links[imu_link_name].cad_frame
        assert near(tuple(float(v) * 1000.0 for v in d.site_xpos[sid]), lk_fr.origin, 2e-3)


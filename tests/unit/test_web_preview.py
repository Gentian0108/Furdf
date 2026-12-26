"""0.9.0 单文件离线 3D 网页预览（<robot>_preview.html）单元测试。"""
from __future__ import annotations

import base64
import json
import math
import os
import random
import re
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET
import zlib
from pathlib import Path

import pytest

from furdf.core import cli, meshfmt, meshplan, mjcf, tree, urdf, web_preview
from furdf.core.diag import Diagnostics
from furdf.core.kinds.grounds import GroundSpec
from furdf.core.kinds.joint_types import Limit, Mimic
from furdf.core.meshfmt import DaeWriter, write_stl
from furdf.core.model import BuildPlan, ClaimReport, Inertial, JointModel, LinkModel, MeshRef, PoseModel, RobotModel, load_model
from furdf.core.vec import Frame, length, mat4_identity, norm, sub
from unit.test_guards import calls_without_encoding

REPO = Path(__file__).resolve().parents[2]
ARM = REPO / "examples" / "arm"
REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("Part:1",), True)
BOX_FACES = ((4, 6, 7, 5), (0, 1, 3, 2), (2, 3, 7, 6), (0, 4, 5, 1), (1, 5, 7, 3), (0, 2, 6, 4))
BOX_NORMS = ((1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (0.0, 0.0, -1.0))


def _node() -> str:
    exe = shutil.which("node")
    if exe is None:
        pytest.skip("本机未安装 node")
    return exe


def _extract_inline_scripts(html_text: str) -> tuple[dict, str]:
    m_json = re.search(r'<script\s+type="application/json"\s+id="furdf-payload">(.*?)</script>', html_text, re.S)
    assert m_json is not None, "找不到内联 furdf-payload JSON 脚本块"
    payload = json.loads(m_json.group(1))
    m_js = re.search(r"<script>\n(.*?)</script>\s*</body>", html_text, re.S)
    assert m_js is not None, "找不到内联查看器 JS 脚本块"
    return payload, m_js.group(1)


def _extract_js_section(js_text: str, marker: str) -> str:
    m = re.search(rf"// ==== {marker}-BEGIN ====\n(.*?)\n// ==== {marker}-END ====", js_text, re.S)
    assert m is not None, f"找不到 JS 片段标记 {marker}"
    return m.group(1)


def _add_box_to_dae(w: DaeWriter, size_mm: tuple[float, float, float], center_mm: tuple[float, float, float] = (0.0, 0.0, 0.0),
                    rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0),
                    rgba: tuple[float, float, float, float] | None = None) -> None:
    hx, hy, hz = size_mm[0] * 0.5, size_mm[1] * 0.5, size_mm[2] * 0.5
    fr = Frame.from_xyz_rpy(center_mm, tuple(math.radians(a) for a in rpy_deg))
    verts = [fr.point((sx, sy, sz)) for sx in (-hx, hx) for sy in (-hy, hy) for sz in (-hz, hz)]
    norms = [fr.direction(n) for n in BOX_NORMS]
    tris = []
    for ni, (a, b, c, d) in enumerate(BOX_FACES):
        tris.extend((((a, ni), (b, ni), (c, ni)), ((a, ni), (c, ni), (d, ni))))
    w.add(verts, norms, tris, rgba=rgba)


def _write_cyl_dae(path: Path, radius_mm: float, length_mm: float, center_mm: tuple[float, float, float] = (0.0, 0.0, 0.0),
                   rpy_deg: tuple[float, float, float] = (0.0, 0.0, 0.0),
                   rgba: tuple[float, float, float, float] = (0.2, 0.6, 0.85, 1.0), n_seg: int = 32) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fr = Frame.from_xyz_rpy(center_mm, tuple(math.radians(a) for a in rpy_deg))
    hl = length_mm * 0.5
    verts = [fr.point((0.0, 0.0, -hl)), fr.point((0.0, 0.0, hl))]
    norms = [fr.direction((0.0, 0.0, -1.0)), fr.direction((0.0, 0.0, 1.0))]
    for i in range(n_seg):
        ang = 2.0 * math.pi * i / n_seg
        cx, cy = math.cos(ang), math.sin(ang)
        verts.append(fr.point((radius_mm * cx, radius_mm * cy, -hl)))
        verts.append(fr.point((radius_mm * cx, radius_mm * cy, hl)))
        norms.append(fr.direction((cx, cy, 0.0)))
    tris = []
    for i in range(n_seg):
        j = (i + 1) % n_seg
        b0, t0 = 2 + 2 * i, 3 + 2 * i
        b1, t1 = 2 + 2 * j, 3 + 2 * j
        ni, nj = 2 + i, 2 + j
        tris.extend((((b0, ni), (b1, nj), (t1, nj)), ((b0, ni), (t1, nj), (t0, ni)),
                     ((0, 0), (b1, 0), (b0, 0)), ((1, 1), (t0, 1), (t1, 1))))
    with DaeWriter(path, rgba, 0.001) as w:
        w.add(verts, norms, tris, rgba=rgba)
        w.close()


def _synthetic_robot(out_dir: Path) -> RobotModel:
    """含多色 CAD 网格、4 种几何体碰撞、CoACD 凸块碰撞、转动/连续/滑动/mimic 关节、预设姿势与感应点的综合合成机器人。"""
    meshes_dir = out_dir / "meshes"
    coll_dir = meshes_dir / "collision"
    coll_dir.mkdir(parents=True, exist_ok=True)

    f_base = Frame.from_xyz_rpy((10.0, -20.0, 5.0), (0.0, 0.0, 0.0))
    f_turret = f_base.compose(Frame.from_xyz_rpy((0.0, 0.0, 80.0), (0.1, -0.2, 0.4)))
    f_arm = f_turret.compose(Frame.from_xyz_rpy((40.0, 15.0, 60.0), (0.35, 0.5, -0.25)))
    f_slide = f_arm.compose(Frame.from_xyz_rpy((120.0, 0.0, 10.0), (-0.4, 0.2, 0.7)))
    f_wheel = f_turret.compose(Frame.from_xyz_rpy((-35.0, 50.0, 20.0), (1.5707963, 0.0, 0.0)))
    f_jaw_l = f_slide.compose(Frame.from_xyz_rpy((50.0, 20.0, 0.0), (0.0, 0.25, 0.0)))
    f_jaw_r = f_slide.compose(Frame.from_xyz_rpy((50.0, -20.0, 0.0), (0.0, -0.25, 0.0)))
    f_prism_f = f_slide.compose(Frame.from_xyz_rpy((55.0, 0.0, -15.0), (0.2, -0.1, 0.3)))
    f_cam = f_slide.compose(Frame.from_xyz_rpy((60.0, 0.0, 25.0), (0.0, 0.0, 0.0)))
    f_touch = f_jaw_l.compose(Frame.from_xyz_rpy((30.0, 0.0, 0.0), (0.0, 0.0, 0.0)))
    f_force = f_slide.compose(Frame.from_xyz_rpy((45.0, 0.0, 0.0), (0.0, 0.0, 0.0)))

    # 1. base_link：多材质 DAE（深灰底板 + 银色螺钉 + 橙色护盖 + 第二块深灰支架归并）+ CoACD 凸块碰撞（.c0, .c2, .c10 验证数值序）
    c_dark = (0.16, 0.18, 0.22, 1.0)
    c_silver = (0.80, 0.82, 0.85, 1.0)
    c_glass = (0.20, 0.70, 0.95, 0.55)
    with DaeWriter(meshes_dir / "base_link.dae", c_dark, 0.001) as w:
        _add_box_to_dae(w, (160.0, 120.0, 40.0), center_mm=(10.0, -20.0, 25.0), rgba=c_dark)
        _add_box_to_dae(w, (12.0, 12.0, 20.0), center_mm=(60.0, 20.0, 48.0), rgba=c_silver)
        _add_box_to_dae(w, (60.0, 50.0, 16.0), center_mm=(-10.0, -20.0, 53.0), rgba=c_glass)
        _add_box_to_dae(w, (20.0, 20.0, 18.0), center_mm=(-40.0, 10.0, 48.0), rgba=c_dark)
        w.close()
    write_stl(coll_dir / "base_link.c0.stl", [((0.0, 0.0, 0.0), (0.08, 0.0, 0.0), (0.0, 0.06, 0.0)),
                                              ((0.0, 0.0, 0.0), (0.0, 0.06, 0.0), (0.0, 0.0, 0.04))])
    write_stl(coll_dir / "base_link.c2.stl", [((0.01, 0.01, 0.01), (0.05, 0.01, 0.01), (0.01, 0.05, 0.02))])
    (coll_dir / "base_link.c10.stl").write_text(
        "solid piece10\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0.05\nvertex 0.03 0 0.05\nvertex 0 0.03 0.05\nendloop\nendfacet\nendsolid piece10\n",
        encoding="utf-8",
    )

    # 2. 4 种几何体碰撞：box / cylinder / capsule / sphere
    with DaeWriter(meshes_dir / "turret_link.dae", (0.3, 0.5, 0.8, 1.0), 0.001) as w:
        _add_box_to_dae(w, (70.0, 70.0, 50.0), center_mm=f_turret.origin, rgba=(0.3, 0.5, 0.8, 1.0))
        w.close()
    _write_cyl_dae(meshes_dir / "arm_link.dae", 18.0, 140.0, center_mm=f_arm.point((60.0, 0.0, 0.0)), rpy_deg=(0.0, 90.0, 0.0))
    _write_cyl_dae(meshes_dir / "wheel_link.dae", 32.0, 22.0, center_mm=f_wheel.origin, rpy_deg=(0.0, 0.0, 0.0), rgba=(0.15, 0.15, 0.16, 1.0))
    with DaeWriter(meshes_dir / "slide_link.dae", (0.75, 0.45, 0.2, 1.0), 0.001) as w:
        _add_box_to_dae(w, (40.0, 40.0, 40.0), center_mm=f_slide.origin, rgba=(0.75, 0.45, 0.2, 1.0))
        w.close()
    with DaeWriter(meshes_dir / "jaw_l.dae", (0.85, 0.35, 0.3, 1.0), 0.001) as w:
        _add_box_to_dae(w, (36.0, 10.0, 16.0), center_mm=f_jaw_l.point((18.0, 0.0, 0.0)), rgba=(0.85, 0.35, 0.3, 1.0))
        w.close()
    with DaeWriter(meshes_dir / "jaw_r.dae", (0.85, 0.35, 0.3, 1.0), 0.001) as w:
        _add_box_to_dae(w, (36.0, 10.0, 16.0), center_mm=f_jaw_r.point((18.0, 0.0, 0.0)), rgba=(0.85, 0.35, 0.3, 1.0))
        w.close()

    lk_touch = LinkModel("tip_touch", f_touch, None, True, None, collision=False)
    object.__setattr__(lk_touch, "site_kind", "touch")
    object.__setattr__(lk_touch, "site_radius_mm", 12.0)

    lk_force = LinkModel("wrist_force", f_force, None, True, None, collision=False)
    object.__setattr__(lk_force, "site_kind", "force")
    object.__setattr__(lk_force, "site_radius_mm", None)

    links = [
        LinkModel("base_link", f_base, None, False, None, collision=True, collision_shape="mesh"),
        LinkModel("turret_link", f_turret, None, False, None, collision=True, collision_shape="box"),
        LinkModel("arm_link", f_arm, None, False, None, collision=True, collision_shape="capsule"),
        LinkModel("wheel_link", f_wheel, None, False, None, collision=True, collision_shape="cylinder"),
        LinkModel("slide_link", f_slide, None, False, None, collision=True, collision_shape="sphere"),
        LinkModel("jaw_l", f_jaw_l, None, False, None, collision=False, collision_shape="none"),
        LinkModel("jaw_r", f_jaw_r, None, False, None, collision=False, collision_shape="none"),
        LinkModel("pin_follower", f_prism_f, None, True, None, collision=False),
        LinkModel("cam_link", f_cam, None, True, "depth_camera", collision=False, is_imu=True),
        lk_touch,
        lk_force,
    ]
    meshplan.assign_colors(links)

    ax_oblique = norm((0.3, -0.7, 0.65))
    ax_diag = norm((1.0, 1.0, 0.5))
    joints = [
        JointModel("j_yaw", "revolute", "base_link", "turret_link", f_turret.express_in(f_base), ax_oblique,
                   Limit(-1.8, 1.8, 25.0, 3.0, False), None, 0.0, False, {}),
        JointModel("j_pitch", "revolute", "turret_link", "arm_link", f_arm.express_in(f_turret), (0.0, 1.0, 0.0),
                   Limit(-1.5, 1.6, 25.0, 3.0, False), None, 0.0, False, {}),
        JointModel("j_wheel", "continuous", "turret_link", "wheel_link", f_wheel.express_in(f_turret), (0.0, 0.0, 1.0),
                   None, None, 0.0, False, {}),
        JointModel("j_slide", "prismatic", "arm_link", "slide_link", f_slide.express_in(f_arm), ax_diag,
                   Limit(-40.0, 95.0, 80.0, 200.0, False), None, 0.0, False, {}),
        JointModel("j_jaw_l", "revolute", "slide_link", "jaw_l", f_jaw_l.express_in(f_slide), (0.0, 0.0, 1.0),
                   Limit(-0.2, 0.9, 10.0, 2.0, False), None, 0.0, False, {}),
        # mimic 1：转动跟随转动（反向 + 偏移）
        JointModel("j_jaw_r", "revolute", "slide_link", "jaw_r", f_jaw_r.express_in(f_slide), (0.0, 0.0, 1.0),
                   Limit(-0.9, 0.2, 10.0, 2.0, False), Mimic("j_jaw_l", -1.0, 0.05), 0.0, False, {}),
        # mimic 2：滑动链式跟随转动（to_internal_multiplier: mm/deg → URDF m/rad）
        JointModel("j_pin", "prismatic", "slide_link", "pin_follower", f_prism_f.express_in(f_slide), (1.0, 0.0, 0.0),
                   Limit(-50.0, 50.0, 10.0, 100.0, False), Mimic("j_jaw_r", 0.4, 3.0), 0.0, False, {}),
        JointModel("j_cam", "fixed", "slide_link", "cam_link", f_cam.express_in(f_slide), None, None, None, 0.0, False, {}),
        JointModel("j_touch", "fixed", "jaw_l", "tip_touch", f_touch.express_in(f_jaw_l), None, None, None, 0.0, False, {}),
        JointModel("j_force", "fixed", "slide_link", "wrist_force", f_force.express_in(f_slide), None, None, None, 0.0, False, {}),
    ]
    meshes = {n: [REF] for n in ("base_link", "turret_link", "arm_link", "wheel_link", "slide_link", "jaw_l", "jaw_r")}
    inertials = {
        "base_link": Inertial(1.25, (0.0, 0.0, 20.0), (1500.0, 1800.0, 2200.0, 0.0, 0.0, 0.0)),
        "turret_link": Inertial(0.45, (2.0, -3.0, 15.0), (400.0, 420.0, 380.0, 0.0, 0.0, 0.0)),
        "arm_link": Inertial(0.32, (60.0, 0.0, 0.0), (120.0, 650.0, 650.0, 0.0, 0.0, 0.0)),
        "slide_link": Inertial(0.18, (0.0, 0.0, 0.0), (50.0, 50.0, 50.0, 0.0, 0.0, 0.0)),
    }
    poses = [
        PoseModel("reach", default=False, joints={"j_yaw": 0.6, "j_pitch": -0.5, "j_slide": 45.0, "j_jaw_l": 0.4}),
        PoseModel("home", default=True, joints={"j_yaw": -0.25, "j_pitch": 0.3, "j_slide": 15.0, "j_jaw_l": 0.2}),
    ]
    claims = ClaimReport({n: 1 for n in meshes}, [], [], [], [], [])
    plan = BuildPlan("demo_bot", (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.1, "relative", "base_link", False,
                     GroundSpec("none", (), None), links, joints, meshes, claims, [], Diagnostics(),
                     inertials=inertials, collision=True, visual_colors="cad", poses=poses)
    return RobotModel(plan, -12.0, links, joints, "base_link")


def test_offline_single_file_zero_external_urls_and_node_check(tmp_path):
    model = _synthetic_robot(tmp_path)
    html_path = web_preview.write_web_preview(model, tmp_path)
    assert html_path == tmp_path / "demo_bot_preview.html"
    assert html_path.is_file()
    assert not list(tmp_path.glob("*.tmp")), "原子写入不应残留 .tmp 临时文件"

    text = html_path.read_text(encoding="utf-8")
    low = text.lower()
    assert "http://" not in low and "https://" not in low, "预览 HTML 必须 100% 离线，零外部 http/https 链接"
    assert "fetch(" not in text and "XMLHttpRequest" not in text, "file:// 双击下浏览器禁止 fetch，预览不得包含任何网络请求"
    assert re.search(r"<script[^>]+src=", low) is None
    assert re.search(r"<link[^>]+href=", low) is None

    for ui_word in ("重置视角", "真实外观", "分块检查", "外观网格", "碰撞形状",
                    "关节轴与正方向 (+)", "质心与感应点", "预设姿势", "归零 (0)", "关节滑块",
                    "DecompressionStream", "gl_Position"):
        assert ui_word in text, f"缺少关键界面控件或着色器文本：{ui_word}"

    payload, js_code = _extract_inline_scripts(text)
    assert payload["robot"]["name"] == "demo_bot"

    js_file = tmp_path / "viewer_check.js"
    js_file.write_text(js_code, encoding="utf-8")
    proc = subprocess.run([_node(), "--check", str(js_file)], capture_output=True, text=True, encoding="utf-8")
    assert proc.returncode == 0, f"node --check 语法检查失败：{proc.stderr}"

    # 含 </script> 与行分隔符的极端名字也不能破坏外层 HTML script 块
    tricky = dict(payload)
    tricky["warnings"] = ["bad </script><script>alert(1)</script> \u2028 \u2029"]
    safe_html = web_preview.render_html(tricky)
    parsed_back, _ = _extract_inline_scripts(safe_html)
    assert parsed_back["warnings"] == tricky["warnings"]


def test_payload_multi_material_palette_primitives_coacd_sites_and_poses(tmp_path):
    model = _synthetic_robot(tmp_path)
    payload = web_preview.build_payload(model, tmp_path)

    assert payload["robot"]["name"] == "demo_bot"
    assert payload["robot"]["visual_colors"] == "cad"
    assert payload["robot"]["total_mass_kg"] == pytest.approx(1.25 + 0.45 + 0.32 + 0.18)
    assert payload["warnings"] == []

    by_link = {lk["name"]: lk for lk in payload["links"]}

    # 1. 多材质 CAD 颜色保留 + 每块网格 link 拥有独立的 meshplan.PALETTE 检查色
    base = by_link["base_link"]
    assert len(base["visual_groups"]) == 3
    assert [g["triangles"] for g in base["visual_groups"]] == [24, 12, 12]
    assert base["visual_groups"][0]["rgba"] == pytest.approx([0.16, 0.18, 0.22, 1.0])
    assert base["visual_groups"][1]["rgba"] == pytest.approx([0.80, 0.82, 0.85, 1.0])
    assert base["visual_groups"][2]["rgba"] == pytest.approx([0.20, 0.70, 0.95, 0.55])

    meshed_names = ["base_link", "turret_link", "arm_link", "wheel_link", "slide_link", "jaw_l", "jaw_r"]
    for idx, name in enumerate(meshed_names):
        want_pal = list(meshplan.PALETTE[idx % len(meshplan.PALETTE)]) + [1.0]
        assert by_link[name]["palette_color"] == pytest.approx(want_pal)
    assert by_link["cam_link"]["palette_color"] is None

    # 2. CoACD 凸块（按 .c0, .c2, .c10 数值序）与 4 种几何体碰撞
    assert [c["file"] for c in base["collisions"]] == [
        "meshes/collision/base_link.c0.stl",
        "meshes/collision/base_link.c2.stl",
        "meshes/collision/base_link.c10.stl",
    ]
    assert [c["triangles"] for c in base["collisions"]] == [2, 1, 1]

    for lname, expected_kind in (("turret_link", "box"), ("arm_link", "capsule"),
                                 ("wheel_link", "cylinder"), ("slide_link", "sphere")):
        cols = by_link[lname]["collisions"]
        assert len(cols) == 1 and cols[0]["kind"] == expected_kind
        lk_obj = next(k for k in model.links if k.name == lname)
        prim = mjcf.fit_primitive(model, lk_obj, tmp_path)
        assert prim is not None
        assert cols[0]["center"] == pytest.approx(list(prim.center), abs=1e-8)
        assert cols[0]["axis"] == pytest.approx(list(prim.axis), abs=1e-8)
        assert cols[0]["size"] == pytest.approx(list(prim.size), abs=1e-8)

    assert by_link["jaw_l"]["collisions"] == []

    # 3. 质心（m）与传感器 / [[site]]（touch 显式 12mm → 0.012m，force 默认 → 0.005m）
    assert by_link["turret_link"]["inertial"] == {"mass_kg": 0.45, "com_m": [0.002, -0.003, 0.015]}
    assert by_link["tip_touch"]["site_kind"] == "touch" and by_link["tip_touch"]["site_radius_m"] == pytest.approx(0.012)
    assert by_link["wrist_force"]["site_kind"] == "force" and by_link["wrist_force"]["site_radius_m"] == pytest.approx(0.005)
    assert by_link["cam_link"]["sensor_type"] == "depth_camera" and by_link["cam_link"]["is_imu"] is True

    # 4. 预设姿势：default=True 排第一，滑动关节换算成米、转动关节弧度
    assert [p["name"] for p in payload["poses"]] == ["home", "reach"]
    assert payload["poses"][0]["default"] is True
    assert payload["poses"][0]["joints"]["j_slide"] == pytest.approx(0.015)
    assert payload["poses"][1]["joints"]["j_slide"] == pytest.approx(0.045)
    assert payload["poses"][1]["joints"]["j_yaw"] == pytest.approx(0.6)

    # 5. 整机关闭 collision 时不打包任何碰撞体
    model.plan.collision = False
    p_nocol = web_preview.build_payload(model, tmp_path)
    assert all(lk["collisions"] == [] for lk in p_nocol["links"])


def test_js_zlib_base64_decompression_matches_python_both_native_and_fallback(tmp_path):
    model = _synthetic_robot(tmp_path)
    html_text = web_preview.write_web_preview(model, tmp_path).read_text(encoding="utf-8")
    payload, js_code = _extract_inline_scripts(html_text)
    inflate_js = _extract_js_section(js_code, "INFLATE")
    py_raw = web_preview.decode_blob(payload)
    assert len(py_raw) > 0 and len(py_raw) == payload["blob"]["raw_bytes"]

    # 额外构造 3 类压缩流：空数据、不可压缩随机字节（type 0 stored 块）、小段固定霍夫曼（type 1）
    rng = random.Random(42)
    extra_blobs = [
        b"",
        bytes(rng.getrandbits(8) for _ in range(4096)),
        b"Furdf3D!" * 5,
    ]
    extra_b64 = [base64.b64encode(zlib.compress(b, level=lvl)).decode("ascii")
                 for b, lvl in ((extra_blobs[0], 6), (extra_blobs[1], 0), (extra_blobs[2], 6))]

    driver = tmp_path / "run_inflate.js"
    driver.write_text(
        inflate_js + "\n"
        "const fs = require('fs');\n"
        "const input = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "(async () => {\n"
        "  if (typeof DecompressionStream !== 'function') { throw new Error('Node 缺少 DecompressionStream'); }\n"
        "  const packed = Inflate.fromBase64(input.main_b64);\n"
        "  const nativeOut = await Inflate.inflateAsync(packed, false);\n"
        "  const pureJsOut = await Inflate.inflateAsync(packed, true);\n"
        "  if (Buffer.compare(Buffer.from(nativeOut), Buffer.from(pureJsOut)) !== 0) {\n"
        "    throw new Error('DecompressionStream 与纯 JS Inflate 解压结果不一致');\n"
        "  }\n"
        "  const extras = [];\n"
        "  for (const b64 of input.extra_b64) {\n"
        "    const u8 = Inflate.fromBase64(b64);\n"
        "    const a = await Inflate.inflateAsync(u8, false);\n"
        "    const b = Inflate.inflate(u8);\n"
        "    if (Buffer.compare(Buffer.from(a), Buffer.from(b)) !== 0) { throw new Error('附加块解压不一致'); }\n"
        "    extras.push(Buffer.from(b).toString('base64'));\n"
        "  }\n"
        "  let badCaught = false;\n"
        "  const corrupted = packed.slice();\n"
        "  corrupted[corrupted.length - 1] ^= 0xff;\n"
        "  try { Inflate.inflate(corrupted); } catch (e) { badCaught = true; }\n"
        "  if (!badCaught) { throw new Error('损坏的 Adler32 校验未报错'); }\n"
        "  process.stdout.write(JSON.stringify({ main: Buffer.from(nativeOut).toString('base64'), extras }));\n"
        "})().catch(err => { console.error(err); process.exit(1); });\n",
        encoding="utf-8",
    )
    in_json = tmp_path / "inflate_in.json"
    in_json.write_text(json.dumps({"main_b64": payload["blob"]["data"], "extra_b64": extra_b64}), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_json)], capture_output=True, text=True, encoding="utf-8", check=True)
    got = json.loads(proc.stdout)
    assert base64.b64decode(got["main"]) == py_raw
    for want_b, got_b64 in zip(extra_blobs, got["extras"]):
        assert base64.b64decode(got_b64) == want_b

    # 验证量化二进制（Uint16 顶点 + Int8 法向 + Uint16 索引）解包后数值合理（单位法向长度 = 1）
    base_lk = next(lk for lk in payload["links"] if lk["name"] == "base_link")
    vm = base_lk["visual_mesh"]
    pos_off, pos_cnt = vm["pos"]
    nrm_off, nrm_cnt = vm["nrm"]
    assert vm["pos_type"] == "u16" and vm["nrm_type"] == "i8" and vm["idx_type"] == "u16"
    assert pos_cnt == nrm_cnt and pos_cnt == vm["vertices"] * 3
    q_nrms = struct.unpack_from(f"<{nrm_cnt}b", py_raw, nrm_off)
    for i in range(0, nrm_cnt, 3):
        ln = math.sqrt(q_nrms[i] ** 2 + q_nrms[i + 1] ** 2 + q_nrms[i + 2] ** 2)
        assert ln > 100.0
    for g in base_lk["visual_groups"]:
        idx_off, idx_cnt = g["idx"]
        assert idx_cnt == g["triangles"] * 3
        idxs = struct.unpack_from(f"<{idx_cnt}H", py_raw, idx_off)
        assert min(idxs) >= 0 and max(idxs) < vm["vertices"]


def test_js_forward_kinematics_matches_python_urdf_and_tree_fk_with_mimic_3d_chains(tmp_path):
    model = _synthetic_robot(tmp_path)
    # 额外加一段接近万向节锁（pitch = ±89.95° 与 90°）的三维斜轴分支，严查 Rz(yaw)*Ry(pitch)*Rx(roll) 顺序
    f_parent = next(k for k in model.links if k.name == "arm_link").cad_frame
    f_gimbal1 = f_parent.compose(Frame.from_xyz_rpy((33.0, -27.0, 48.0), (0.7, math.radians(89.95), -1.1)))
    f_gimbal2 = f_gimbal1.compose(Frame.from_xyz_rpy((-19.0, 41.0, -12.0), (-0.8, math.pi / 2, 0.0)))
    model.links.extend([
        LinkModel("gimbal_1", f_gimbal1, None, True, None, collision=False),
        LinkModel("gimbal_2", f_gimbal2, None, True, None, collision=False),
    ])
    model.joints.extend([
        JointModel("j_gimbal_1", "revolute", "arm_link", "gimbal_1", f_gimbal1.express_in(f_parent), norm((-0.4, 0.6, 0.69282)),
                   Limit(-2.0, 2.0, 10.0, 2.0, False), None, 0.0, False, {}),
        JointModel("j_gimbal_2", "revolute", "gimbal_1", "gimbal_2", f_gimbal2.express_in(f_gimbal1), norm((0.5, -0.5, 0.7071)),
                   Limit(-2.0, 2.0, 10.0, 2.0, False), Mimic("j_gimbal_1", -0.75, -0.12), 0.0, False, {}),
    ])

    html_text = web_preview.write_web_preview(model, tmp_path).read_text(encoding="utf-8")
    payload, js_code = _extract_inline_scripts(html_text)
    fk_js = _extract_js_section(js_code, "FK")
    urdf_doc = urdf.read_urdf_text(urdf.urdf_text(model, tmp_path))

    rng = random.Random(20261225)
    samples_urdf: list[dict[str, float]] = [{}]
    for p in payload["poses"]:
        samples_urdf.append(dict(p["joints"]))
    for _ in range(25):
        samples_urdf.append({
            "j_yaw": rng.uniform(-1.8, 1.8),
            "j_pitch": rng.uniform(-1.5, 1.6),
            "j_wheel": rng.uniform(-5.0, 5.0),
            "j_slide": rng.uniform(-0.04, 0.095),  # URDF 单位：米
            "j_jaw_l": rng.uniform(-0.2, 0.9),
            "j_gimbal_1": rng.uniform(-2.0, 2.0),
        })

    driver = tmp_path / "run_fk.js"
    driver.write_text(
        fk_js + "\n"
        "const fs = require('fs');\n"
        "const input = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "const out = input.samples.map(q => FK.forward(input.payload, q));\n"
        "process.stdout.write(JSON.stringify(out));\n",
        encoding="utf-8",
    )
    in_json = tmp_path / "fk_in.json"
    in_json.write_text(json.dumps({"payload": payload, "samples": samples_urdf}), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_json)], capture_output=True, text=True, encoding="utf-8", check=True)
    js_results = json.loads(proc.stdout)

    by_jn = {j.name: j for j in model.joints}
    for q_urdf, js_st in zip(samples_urdf, js_results):
        # 1) 对照 urdf._urdf_fk（米 / 弧度）
        py_urdf_frames = urdf._urdf_fk(urdf_doc, q_urdf)
        # 2) 对照 tree.fk（内部单位：毫米 / 弧度）
        q_internal = {k: v * (1.0 if by_jn[k].type in ("revolute", "continuous") else 1000.0) for k, v in q_urdf.items()}
        py_tree_frames = tree.fk(model.joints, model.root, q_internal)

        # 验证 mimic 从动关节锁步值（含转动→转动、链式转动→滑动）
        vals = js_st["values"]
        jaw_l = q_urdf.get("j_jaw_l", 0.0)
        want_jaw_r = -1.0 * jaw_l + 0.05
        assert vals["j_jaw_r"] == pytest.approx(want_jaw_r, abs=1e-11)
        pin_j = by_jn["j_pin"]
        jaw_r_j = by_jn["j_jaw_r"]
        want_pin_m = (tree.mimic_gain(pin_j, jaw_r_j) * 0.001) * want_jaw_r + 0.003
        assert vals["j_pin"] == pytest.approx(want_pin_m, abs=1e-11)

        for lk in model.links:
            m_col = js_st["frames"][lk.name]  # 按列存储 4x4
            js_origin = (m_col[12], m_col[13], m_col[14])
            js_x = (m_col[0], m_col[1], m_col[2])
            js_y = (m_col[4], m_col[5], m_col[6])
            js_z = (m_col[8], m_col[9], m_col[10])

            fu = py_urdf_frames[lk.name]
            ft = py_tree_frames[lk.name]
            ft_origin_m = (ft.origin[0] * 0.001, ft.origin[1] * 0.001, ft.origin[2] * 0.001)

            assert length(sub(js_origin, fu.origin)) < 5e-6, f"{lk.name} 与 URDF FK 位置差过大"
            assert length(sub(js_origin, ft_origin_m)) < 1e-9, f"{lk.name} 与 tree.fk 位置差过大"
            for ja, ua, ta in ((js_x, fu.x, ft.x), (js_y, fu.y, ft.y), (js_z, fu.z, ft.z)):
                assert length(sub(ja, ua)) < 5e-6
                assert length(sub(ja, ta)) < 1e-9


def _populate_so101_daes_from_reference(model: RobotModel, work: Path) -> int:
    """用 examples/arm/reference.urdf 与 assets/*.stl 真实网格拼出 7 个多材质 DAE（黄 PLA 打印件 + 黑舵机），返回总三角形数。"""
    ref_root = ET.parse(ARM / "reference.urdf").getroot()
    mats: dict[str, tuple[float, float, float, float]] = {}
    for mat in ref_root.findall("material"):
        col = mat.find("color")
        if mat.get("name") and col is not None and col.get("rgba"):
            mats[mat.get("name") or ""] = tuple(float(x) for x in col.get("rgba", "").split())  # type: ignore[assignment]

    stl_cache: dict[str, tuple[list[tuple[float, float, float]], list[tuple[float, float, float]], list[tuple[tuple[int, int], ...]]]] = {}

    def load_stl(rel: str):
        if rel in stl_cache:
            return stl_cache[rel]
        recs = meshfmt.read_stl(ARM / rel)
        vmap: dict[tuple[float, float, float], int] = {}
        nmap: dict[tuple[int, int, int], int] = {}
        P: list[tuple[float, float, float]] = []
        N: list[tuple[float, float, float]] = []
        T: list[tuple[tuple[int, int], ...]] = []
        for rec in meshfmt.REC.iter_unpack(recs):
            nx, ny, nz = rec[0], rec[1], rec[2]
            nkey = (round(nx * 100000), round(ny * 100000), round(nz * 100000))
            ni = nmap.get(nkey)
            if ni is None:
                ni = len(N)
                nmap[nkey] = ni
                N.append((nx, ny, nz))
            tri = []
            for c in (3, 6, 9):
                pt = (rec[c], rec[c + 1], rec[c + 2])
                vi = vmap.get(pt)
                if vi is None:
                    vi = len(P)
                    vmap[pt] = vi
                    P.append(pt)
                tri.append((vi, ni))
            T.append(tuple(tri))
        stl_cache[rel] = (P, N, T)
        return P, N, T

    by_link = {k.name: k for k in model.links}
    meshes_dir = work / "meshes"
    meshes_dir.mkdir(parents=True, exist_ok=True)
    total_tris = 0
    for lk_el in ref_root.findall("link"):
        lname = lk_el.get("name") or ""
        k = by_link[lname]
        cad_m = Frame((k.cad_frame.origin[0] * 0.001, k.cad_frame.origin[1] * 0.001, k.cad_frame.origin[2] * 0.001),
                      k.cad_frame.x, k.cad_frame.y, k.cad_frame.z)
        with DaeWriter(meshes_dir / f"{lname}.dae", k.color or (0.7, 0.7, 0.7, 1.0), 1.0) as w:
            for vis in lk_el.findall("visual"):
                orig = vis.find("origin")
                xyz = tuple(float(x) for x in (orig.get("xyz", "0 0 0") if orig is not None else "0 0 0").split())
                rpy = tuple(float(x) for x in (orig.get("rpy", "0 0 0") if orig is not None else "0 0 0").split())
                tf = cad_m.compose(Frame.from_xyz_rpy(xyz, rpy))  # type: ignore[arg-type]
                mesh_el = vis.find("geometry/mesh")
                assert mesh_el is not None and mesh_el.get("filename")
                P, N, T = load_stl(mesh_el.get("filename") or "")
                mat_el = vis.find("material")
                rgba = mats.get((mat_el.get("name") or "") if mat_el is not None else "", (0.7, 0.7, 0.7, 1.0))
                w.add([tf.point(p) for p in P], [tf.direction(n) for n in N], T, rgba=rgba)  # type: ignore[arg-type]
            total_tris += w.close()
        model.plan.meshes[lname] = [REF]
    return total_tris


def test_real_so101_arm_meshes_preview_end_to_end(tmp_path):
    work = tmp_path / "so101_work"
    work.mkdir()
    shutil.copy2(ARM / "arm.toml", work / "arm.toml")
    (work / "cache").mkdir()
    shutil.copy2(ARM / "structure.json", work / "cache" / "structure.json")
    assert cli.main(["build", "--config", str(work / "arm.toml"), "--until", "urdf"]) == 0

    model = load_model(work / "cache" / "build" / "model.json")
    total_tris = _populate_so101_daes_from_reference(model, work)
    assert total_tris == 398884

    dae_hashes_before = {p.name: p.read_bytes() for p in sorted((work / "meshes").glob("*.dae"))}
    html_path = web_preview.write_web_preview(model, work)
    assert html_path == work / "so101_preview.html" and html_path.is_file()
    assert {p.name: p.read_bytes() for p in sorted((work / "meshes").glob("*.dae"))} == dae_hashes_before
    size_bytes = html_path.stat().st_size
    assert 200_000 < size_bytes <= 2_500_000, f"SO-101 预览 HTML 应缩减到 <= 2.5 MB，实际 {size_bytes:,} 字节"

    html_text = html_path.read_text(encoding="utf-8")
    assert "http://" not in html_text.lower() and "https://" not in html_text.lower() and "fetch(" not in html_text

    payload, js_code = _extract_inline_scripts(html_text)
    assert payload["robot"]["name"] == "so101"
    assert [lk["name"] for lk in payload["links"]] == ["base", "shoulder", "upper_arm", "lower_arm", "wrist", "gripper", "jaw"]
    preview_tris = sum(g["triangles"] for lk in payload["links"] for g in lk["visual_groups"])
    assert 50_000 <= preview_tris <= web_preview.MAX_PREVIEW_TRIS_TOTAL
    assert all(lk["visual_mesh"]["triangles"] <= web_preview.MAX_PREVIEW_TRIS_PER_LINK for lk in payload["links"])

    # base..gripper 同时含黄色打印件与黑色 ST3215 舵机两种材质；jaw 只有黄色打印件；7 个 link 各有独立检查色
    by_link = {lk["name"]: lk for lk in payload["links"]}
    for two_mat_link in ("base", "shoulder", "upper_arm", "lower_arm", "wrist", "gripper"):
        rgbas = [tuple(g["rgba"]) for g in by_link[two_mat_link]["visual_groups"]]
        assert len(rgbas) == 2
        assert (1.0, 0.82, 0.12, 1.0) in rgbas and (0.1, 0.1, 0.1, 1.0) in rgbas
    assert len(by_link["jaw"]["visual_groups"]) == 1
    assert len({tuple(lk["palette_color"]) for lk in payload["links"]}) == 7

    # Node 端到端校验：真实 SO-101 压缩流解压 + 6 自由度机械臂多姿态 FK 与 Python URDF FK 误差 < 1e-6 m
    js_file = tmp_path / "so101_script.js"
    js_file.write_text(js_code, encoding="utf-8")
    assert subprocess.run([_node(), "--check", str(js_file)], capture_output=True, text=True, encoding="utf-8").returncode == 0

    fk_js = _extract_js_section(js_code, "FK")
    inflate_js = _extract_js_section(js_code, "INFLATE")
    urdf_doc = urdf.read_urdf(work / "so101.urdf")
    arm_poses = [
        {},
        {"shoulder_pan": 0.7, "shoulder_lift": -1.2, "elbow_flex": 1.4, "wrist_flex": -0.6, "wrist_roll": 1.1, "gripper": 0.8},
        {"shoulder_pan": -1.5, "shoulder_lift": -2.4, "elbow_flex": 2.7, "wrist_flex": 1.2, "wrist_roll": -2.2, "gripper": -0.1},
    ]
    driver = tmp_path / "verify_so101.js"
    driver.write_text(
        fk_js + "\n" + inflate_js + "\n"
        "const fs = require('fs');\n"
        "const d = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "(async () => {\n"
        "  const packed = Inflate.fromBase64(d.payload.blob.data);\n"
        "  const a = await Inflate.inflateAsync(packed, false);\n"
        "  const b = Inflate.inflate(packed);\n"
        "  if (a.length !== d.payload.blob.raw_bytes || Buffer.compare(Buffer.from(a), Buffer.from(b)) !== 0) {\n"
        "    throw new Error('SO-101 网格解压校验失败');\n"
        "  }\n"
        "  const fk = d.poses.map(q => FK.forward(d.payload, q).frames);\n"
        "  process.stdout.write(JSON.stringify({ raw_len: a.length, fk }));\n"
        "})().catch(e => { console.error(e); process.exit(1); });\n",
        encoding="utf-8",
    )
    in_p = tmp_path / "so101_in.json"
    in_p.write_text(json.dumps({"payload": payload, "poses": arm_poses}), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_p)], capture_output=True, text=True, encoding="utf-8", check=True)
    res = json.loads(proc.stdout)
    assert res["raw_len"] == payload["blob"]["raw_bytes"]
    for q_pose, js_frames in zip(arm_poses, res["fk"]):
        py_urdf_frames = urdf._urdf_fk(urdf_doc, q_pose)
        py_tree_frames = tree.fk(model.joints, model.root, q_pose)
        for lname, py_fr in py_urdf_frames.items():
            m_col = js_frames[lname]
            js_o = (m_col[12], m_col[13], m_col[14])
            ft = py_tree_frames[lname]
            ft_o = (ft.origin[0] * 0.001, ft.origin[1] * 0.001, ft.origin[2] * 0.001)
            assert length(sub(js_o, ft_o)) < 1e-9
            assert length(sub(js_o, py_fr.origin)) < 5e-6


def test_corrupt_meshes_record_warnings_without_crashing(tmp_path):
    model = _synthetic_robot(tmp_path)
    (tmp_path / "meshes" / "turret_link.dae").write_text("<not-valid-dae>", encoding="utf-8")
    (tmp_path / "meshes" / "collision" / "base_link.c99.stl").write_bytes(b"broken stl")
    payload = web_preview.build_payload(model, tmp_path)
    assert any("turret_link" in w for w in payload["warnings"])
    assert any("base_link.c99.stl" in w for w in payload["warnings"])
    html_path = web_preview.write_web_preview(model, tmp_path)
    assert html_path.is_file()


def test_web_preview_files_use_explicit_utf8_encoding():
    for rel in ("Furdf/furdf/core/web_preview.py", "tests/unit/test_web_preview.py"):
        assert calls_without_encoding(REPO / rel) == [], rel

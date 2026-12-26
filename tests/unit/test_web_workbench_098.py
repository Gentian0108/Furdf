"""0.9.8 网页 3D 交互式检查工作台（<robot>_preview.html）单元测试：
1. 模块拆分与行数守卫：web_preview.py (<= 950)、web_preview_tpl.py (<= 900)、web_preview_js.py (纯标准库叶子模块, <= 900)；
2. Feature 1：build_payload 增强 link 元数据（mass / tris / parent_joint / parts 去重上限 24 / part_count）；
3. Feature 2：地面朝向罗盘（#chk-compass 朝向罗盘、z = floorZ + 0.0006、前方 +X / 左 +Y / 上 +Z 投影与相机背面隐藏）；
4. Feature 3：3D 点击射线拾取（< 5px 左键单击、相机反投影、刚体逆变换 [R^T, -R^T*p]、AABB + Möller–Trumbore、外观/碰撞切换、uHighlight 高亮与 #link-inspector 面板 + 滑块定位）；
5. Feature 4：一键复制 [[pose]] TOML 片段（#btn-copy-pose、rad->deg / m->mm 保留 2 位小数、排除 fixed/mimic、限位安全夹紧、剪贴板 + #pose-toml-box 回退，以及 Furdf check 零错误回读验证）。
"""
from __future__ import annotations

import json
import math
import re
import shutil
import subprocess
import tomllib
from pathlib import Path

import pytest

from fakes.scenes import library
from furdf.core import cli, meshplan, model, web_preview, web_preview_js, web_preview_tpl
from furdf.core.diag import Diagnostics
from furdf.core.kinds.grounds import GroundSpec
from furdf.core.kinds.joint_types import Limit, Mimic
from furdf.core.meshfmt import DaeWriter, write_stl
from furdf.core.model import BuildPlan, ClaimReport, Inertial, JointModel, LinkModel, MeshRef, PoseModel, RobotModel
from furdf.core.vec import Frame, mat4_identity, norm
from helpers.imports import imported_modules
from helpers.private import private_words, sensor_words
from unit.test_code_health import _check_formatting
from unit.test_guards import STDLIB, all_imports, calls_without_encoding, mac_paths
from unit.test_selfcontained import strings_pointing_outside

REPO = Path(__file__).resolve().parents[2]
BOX_FACES = ((4, 6, 7, 5), (0, 1, 3, 2), (2, 3, 7, 6), (0, 4, 5, 1), (1, 5, 7, 3), (0, 2, 6, 4))
BOX_NORMS = ((1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (0.0, 0.0, -1.0))

OWNED_MODULES = (
    ("Furdf/furdf/core/web_preview.py", 950),
    ("Furdf/furdf/core/web_preview_tpl.py", 900),
    ("Furdf/furdf/core/web_preview_js.py", 900),
)


def _node() -> str:
    exe = shutil.which("node")
    if exe is None:
        pytest.skip("本机未安装 node")
    return exe


def _extract_inline_scripts(html_text: str) -> tuple[dict, str]:
    m_json = re.search(r'<script\s+type="application/json"\s+id="furdf-payload">(.*?)</script>', html_text, re.S)
    assert m_json is not None
    payload = json.loads(m_json.group(1))
    m_js = re.search(r"<script>\n(.*?)</script>\s*</body>", html_text, re.S)
    assert m_js is not None
    return payload, m_js.group(1)


def _extract_js_section(js_text: str, marker: str) -> str:
    m = re.search(rf"// ==== {marker}-BEGIN ====\n(.*?)\n// ==== {marker}-END ====", js_text, re.S)
    assert m is not None, f"缺少 JS 标记段 {marker}"
    return m.group(1)


def _write_box_dae(path: Path, size_mm: tuple[float, float, float], center_mm: tuple[float, float, float],
                   rpy_rad: tuple[float, float, float] = (0.0, 0.0, 0.0),
                   rgba: tuple[float, float, float, float] = (0.3, 0.55, 0.85, 1.0)) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    hx, hy, hz = size_mm[0] * 0.5, size_mm[1] * 0.5, size_mm[2] * 0.5
    fr = Frame.from_xyz_rpy(center_mm, rpy_rad)
    verts = [fr.point((sx, sy, sz)) for sx in (-hx, hx) for sy in (-hy, hy) for sz in (-hz, hz)]
    norms = [fr.direction(n) for n in BOX_NORMS]
    tris = []
    for ni, (a, b, c, d) in enumerate(BOX_FACES):
        tris.extend((((a, ni), (b, ni), (c, ni)), ((a, ni), (c, ni), (d, ni))))
    with DaeWriter(path, rgba, 0.001) as w:
        w.add(verts, norms, tris, rgba=rgba)
        w.close()


def _workbench_robot(out_dir: Path) -> RobotModel:
    """构造覆盖根 link、多层旋转/平移/从动关节、超过 24 个认领零件、CoACD 碰撞块、几何体碰撞与传感器的测试机器人。"""
    meshes_dir = out_dir / "meshes"
    coll_dir = meshes_dir / "collision"
    coll_dir.mkdir(parents=True, exist_ok=True)

    f_base = Frame.from_xyz_rpy((0.0, 0.0, 20.0), (0.0, 0.0, 0.0))
    f_turret = Frame.from_xyz_rpy((0.0, 0.0, 120.0), (0.0, 0.0, 0.35))
    f_arm = f_turret.compose(Frame.from_xyz_rpy((160.0, 0.0, 60.0), (0.2, -0.15, 0.0)))
    f_jaw = f_arm.compose(Frame.from_xyz_rpy((120.0, 30.0, 0.0), (0.0, 0.0, 0.0)))
    f_col_only = Frame.from_xyz_rpy((-180.0, 0.0, 90.0), (0.0, 0.0, 0.0))
    f_cam = Frame.from_xyz_rpy((80.0, 0.0, 55.0), (0.0, 0.0, 0.0))
    f_site = Frame.from_xyz_rpy((90.0, 0.0, 20.0), (0.0, 0.0, 0.0))

    _write_box_dae(meshes_dir / "base_link.dae", (120.0, 120.0, 40.0), f_base.origin, rgba=(0.25, 0.28, 0.34, 1.0))
    _write_box_dae(meshes_dir / "turret_link.dae", (80.0, 80.0, 60.0), f_turret.origin, rpy_rad=(0.0, 0.0, 0.35), rgba=(0.2, 0.6, 0.88, 1.0))
    _write_box_dae(meshes_dir / "arm_link.dae", (110.0, 50.0, 50.0), f_arm.origin, rpy_rad=(0.2, -0.15, 0.35), rgba=(0.9, 0.55, 0.2, 1.0))
    _write_box_dae(meshes_dir / "jaw_link.dae", (40.0, 20.0, 24.0), f_jaw.origin, rgba=(0.85, 0.3, 0.3, 1.0))

    # base_link 用 CoACD 碰撞网格（设计坐标系，单位米）
    write_stl(
        coll_dir / "base_link.c0.stl",
        [
            ((-0.06, -0.06, 0.04), (0.06, -0.06, 0.04), (0.06, 0.06, 0.04)),
            ((-0.06, -0.06, 0.04), (0.06, 0.06, 0.04), (-0.06, 0.06, 0.04)),
        ],
    )

    lk_col_only = LinkModel(
        "bumper_link", f_col_only, None, False, None, collision=True, collision_shape="box",
        prim_points=((-35.0, -45.0, -25.0), (35.0, 45.0, 25.0)),
    )
    lk_cam = LinkModel("front_cam", f_cam, None, True, None, collision=False, is_sensor=True, sensor_part="USB_Cam_Module:1")
    lk_site = LinkModel("tcp_site", f_site, None, True, None, collision=False, site_kind="point", site_radius_mm=6.0)

    links = [
        LinkModel("base_link", f_base, None, False, None, collision=True, collision_shape="mesh"),
        LinkModel("turret_link", f_turret, None, False, None, collision=True, collision_shape="box"),
        LinkModel("arm_link", f_arm, None, False, None, collision=True, collision_shape="capsule"),
        LinkModel("jaw_link", f_jaw, None, False, None, collision=False, collision_shape="none"),
        lk_col_only,
        lk_cam,
        lk_site,
    ]
    meshplan.assign_colors(links)

    joints = [
        JointModel("j_yaw", "revolute", "base_link", "turret_link", f_turret.express_in(f_base), (0.0, 0.0, 1.0),
                   Limit(-1.0, 1.0, 20.0, 3.0, False), None, 0.0, False, {}),
        JointModel("j_slide", "prismatic", "turret_link", "arm_link", f_arm.express_in(f_turret), (1.0, 0.0, 0.0),
                   Limit(-30.0, 80.0, 60.0, 150.0, False), None, 0.0, False, {}),
        JointModel("j_jaw_mimic", "revolute", "arm_link", "jaw_link", f_jaw.express_in(f_arm), (0.0, 0.0, 1.0),
                   Limit(-0.8, 0.8, 8.0, 2.0, False), Mimic("j_yaw", -0.5, 0.0), 0.0, False, {}),
        JointModel("j_bumper", "fixed", "base_link", "bumper_link", f_col_only.express_in(f_base), None, None, None, 0.0, False, {}),
        JointModel("j_cam", "fixed", "base_link", "front_cam", f_cam.express_in(f_base), None, None, None, 0.0, False, {}),
        JointModel("j_tcp", "fixed", "base_link", "tcp_site", f_site.express_in(f_base), None, None, None, 0.0, False, {}),
    ]

    # base_link 认领 30 个 CAD 零件（含同路径多实体重复、跨子装配同名电机消歧、以及超出 24 上限截断）
    base_refs = [
        MeshRef("k0", 0, "00001.stl", 1.0, mat4_identity(), False, ("Chassis_Plate:1",), True),
        MeshRef("k0", 1, "00002.stl", 1.0, mat4_identity(), False, ("Chassis_Plate:1",), False),
        MeshRef("k1", 0, "00003.stl", 1.0, mat4_identity(), False, ("Left_Pod:1", "Drive_Motor:1"), False),
        MeshRef("k1", 0, "00003.stl", 1.0, mat4_identity(), False, ("Right_Pod:1", "Drive_Motor:1"), False),
    ] + [
        MeshRef(f"kb{i}", 0, "00004.stl", 1.0, mat4_identity(), False, (f"Rib_Bracket_{i:02d}:1",), False)
        for i in range(26)
    ]
    ref_t = MeshRef("kt", 0, "00005.stl", 1.0, mat4_identity(), False, ("Turret_Housing:1",), False)
    ref_a = MeshRef("ka", 0, "00006.stl", 1.0, mat4_identity(), False, ("Arm_Tube:1",), False)
    ref_j = MeshRef("kj", 0, "00007.stl", 1.0, mat4_identity(), False, ("Gripper_Jaw:1",), False)

    meshes = {
        "base_link": base_refs,
        "turret_link": [ref_t],
        "arm_link": [ref_a],
        "jaw_link": [ref_j],
        "bumper_link": [MeshRef("kbp", 0, "00008.stl", 1.0, mat4_identity(), False, ("Rear_Bumper:1",), False)],
    }
    inertials = {
        "base_link": Inertial(2.34567, (0.0, 0.0, 0.0), (1500.0, 1500.0, 2200.0, 0.0, 0.0, 0.0)),
        "turret_link": Inertial(0.67891, (0.0, 0.0, 5.0), (500.0, 500.0, 400.0, 0.0, 0.0, 0.0)),
        "arm_link": Inertial(0.41234, (10.0, 0.0, 0.0), (200.0, 450.0, 450.0, 0.0, 0.0, 0.0)),
    }
    claims = ClaimReport(
        per_link={"base_link": 31, "turret_link": 1, "arm_link": 2, "jaw_link": 1},
        overridden=[],
        spatial=[{"path": ["Turret_Asm:1", "Cable_Clip:1"], "body": 0, "link": "arm_link", "distance_mm": 2.4}],
        excluded=[],
        unclaimed=[],
        zero_hit=[],
    )
    poses = [PoseModel("custom_pose", default=True, joints={"j_yaw": 0.25, "j_slide": 15.0})]
    plan = BuildPlan(
        "wb_bot", (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.1, "relative", "base_link", False,
        GroundSpec("lowest_point", (), None), links, joints, meshes, claims, [], Diagnostics(),
        inertials=inertials, collision=True, visual_colors="cad", poses=poses,
    )
    return RobotModel(plan, 0.0, links, joints, "base_link")


def test_module_line_limits_reexports_stdlib_leaf_and_hygiene():
    for rel, limit in OWNED_MODULES:
        p = REPO / rel
        assert p.is_file(), rel
        n_lines = len(p.read_text(encoding="utf-8").splitlines())
        assert n_lines <= limit, f"{rel} 行数 {n_lines} 超过上限 {limit}"
        assert _check_formatting(p) == [], rel
        assert strings_pointing_outside(p) == [], rel
        assert mac_paths(p) == [], rel
        assert calls_without_encoding(p) == [], rel
        txt = p.read_text(encoding="utf-8")
        assert private_words(txt) == [], rel
        assert sensor_words(txt) == [], rel

    this_test = Path(__file__).resolve()
    assert _check_formatting(this_test) == []
    assert calls_without_encoding(this_test) == []
    assert private_words(this_test.read_text(encoding="utf-8")) == []
    assert sensor_words(this_test.read_text(encoding="utf-8")) == []

    # web_preview_js 必须是零 furdf 依赖的纯标准库叶子模块
    js_imports = all_imports(REPO / "Furdf/furdf/core/web_preview_js.py")
    assert all(m.split(".")[0] in STDLIB for m in js_imports), js_imports

    # web_preview_tpl 只依赖标准库和 web_preview_js
    tpl_imports = imported_modules(REPO / "Furdf/furdf/core/web_preview_tpl.py")
    for m in tpl_imports:
        top = m.split(".")[0]
        assert top in STDLIB or m in ("furdf.core", "furdf.core.web_preview_js"), m

    # 再导出兼容性与 4 个 JS 标记段
    assert web_preview._JS == web_preview_tpl._JS == web_preview_tpl.VIEWER_JS == web_preview_js._JS == web_preview_js.VIEWER_JS
    assert web_preview._CSS == web_preview_tpl._CSS == web_preview_tpl.VIEWER_CSS
    assert web_preview._BODY == web_preview_tpl._BODY == web_preview_tpl.VIEWER_BODY
    assert web_preview.render_html is web_preview_tpl.render_viewer_html
    assert web_preview._json_for_script is web_preview_tpl.json_for_script
    for marker in ("FK", "INFLATE", "MESHDEC", "WORKBENCH"):
        assert f"// ==== {marker}-BEGIN ====" in web_preview._JS
        assert f"// ==== {marker}-END ====" in web_preview._JS


def test_enriched_link_metadata_mass_tris_parent_joint_and_deduped_24_parts(tmp_path):
    m = _workbench_robot(tmp_path)
    payload = web_preview.build_payload(m, tmp_path)
    by_link = {lk["name"]: lk for lk in payload["links"]}

    base = by_link["base_link"]
    assert base["parent_joint"] is None
    assert base["mass"] == pytest.approx(2.3457)
    assert base["tris"] == 12
    assert base["part_count"] == 31
    assert len(base["parts"]) == 24
    # 同路径多实体去重为 1 项，跨子装配同名零件自动带路径消歧
    assert base["parts"][0] == "Chassis_Plate:1"
    assert "Left_Pod:1/Drive_Motor:1" in base["parts"]
    assert "Right_Pod:1/Drive_Motor:1" in base["parts"]
    assert len(set(base["parts"])) == 24

    turret = by_link["turret_link"]
    assert turret["parent_joint"] == "j_yaw"
    assert turret["mass"] == pytest.approx(0.6789)
    assert turret["tris"] == 12
    assert turret["parts"] == ["Turret_Housing:1"]
    assert turret["part_count"] == 1

    arm = by_link["arm_link"]
    assert arm["parent_joint"] == "j_slide"
    assert arm["mass"] == pytest.approx(0.4123)
    assert arm["tris"] == 12
    assert arm["parts"] == ["Arm_Tube:1", "Cable_Clip:1"]
    assert arm["part_count"] == 2

    jaw = by_link["jaw_link"]
    assert jaw["parent_joint"] == "j_jaw_mimic"
    assert jaw["mass"] == 0.0
    assert jaw["tris"] == 12
    assert jaw["parts"] == ["Gripper_Jaw:1"]
    assert jaw["part_count"] == 1

    cam = by_link["front_cam"]
    assert cam["parent_joint"] == "j_cam"
    assert cam["tris"] == 0
    assert cam["parts"] == ["USB_Cam_Module:1"]
    assert cam["part_count"] == 1

    site = by_link["tcp_site"]
    assert site["parent_joint"] == "j_tcp"
    assert site["tris"] == 0
    assert site["parts"] == []
    assert site["part_count"] == 0


def test_ground_compass_html_geometry_and_projection_in_node(tmp_path):
    m = _workbench_robot(tmp_path)
    html_text = web_preview.write_web_preview(m, tmp_path).read_text(encoding="utf-8")

    # 离线单文件约束与工作台 DOM 元素校验
    assert "http://" not in html_text.lower() and "https://" not in html_text.lower()
    assert "fetch(" not in html_text and "XMLHttpRequest" not in html_text
    assert 'id="chk-compass" checked' in html_text and "朝向罗盘" in html_text
    assert 'id="compass-labels"' in html_text
    for label in ("前方 +X", "左 +Y", "上 +Z", "#ff5a52", "#3ecf8e", "#4da3ff"):
        assert label in html_text, label
    for inspector_id in ("link-inspector", "inspector-close", "insp-name", "insp-joint", "insp-mass", "insp-tris", "insp-parts",
                         "btn-copy-pose", "pose-toml-box"):
        assert f'id="{inspector_id}"' in html_text, inspector_id

    _payload, js_code = _extract_inline_scripts(html_text)
    js_check = tmp_path / "wb_syntax.js"
    js_check.write_text(js_code, encoding="utf-8")
    proc_chk = subprocess.run([_node(), "--check", str(js_check)], capture_output=True, text=True, encoding="utf-8")
    assert proc_chk.returncode == 0, proc_chk.stderr

    fk_js = _extract_js_section(js_code, "FK")
    wb_js = _extract_js_section(js_code, "WORKBENCH")
    driver = tmp_path / "test_compass.js"
    driver.write_text(
        fk_js + "\n" + wb_js + "\n"
        "function sub3(a,b){return [a[0]-b[0],a[1]-b[1],a[2]-b[2]];}\n"
        "function dot3(a,b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}\n"
        "function cross3(a,b){return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];}\n"
        "function lookAt(e,t){const f=FK.unit(sub3(t,e)),s=FK.unit(cross3(f,[0,0,1])),u=cross3(s,f);"
        "return [s[0],u[0],-f[0],0,s[1],u[1],-f[1],0,s[2],u[2],-f[2],0,-dot3(s,e),-dot3(u,e),dot3(f,e),1];}\n"
        "function perspective(fov,asp,n,f){const t=1/Math.tan(fov/2);return [t/asp,0,0,0,0,t,0,0,0,0,(f+n)/(n-f),-1,0,0,2*f*n/(n-f),0];}\n"
        "const floorZ = -0.025, sceneR = 0.35;\n"
        "const cs = Workbench.compassSpec(sceneR, floorZ);\n"
        "const eye = [0.9, 0.7, 0.6], target = [0, 0, 0.05], fov = 40 * Math.PI / 180;\n"
        "const VP = FK.mul(perspective(fov, 800/600, 0.01, 20), lookAt(eye, target));\n"
        "const px = Workbench.projectPoint(VP, cs.tips.x, 800, 600);\n"
        "const py = Workbench.projectPoint(VP, cs.tips.y, 800, 600);\n"
        "const pz = Workbench.projectPoint(VP, cs.tips.z, 800, 600);\n"
        "const pOrigin = Workbench.projectPoint(VP, [0, 0, cs.z], 800, 600);\n"
        "const behind = Workbench.projectPoint(VP, [1.5, 1.2, 1.0], 800, 600);\n"
        "process.stdout.write(JSON.stringify({ z: cs.z, radius: cs.radius, tips: cs.tips, px, py, pz, pOrigin, behind }));\n",
        encoding="utf-8",
    )
    proc = subprocess.run([_node(), str(driver)], capture_output=True, text=True, encoding="utf-8", check=True)
    res = json.loads(proc.stdout)
    assert res["z"] == pytest.approx(-0.025 + 0.0006, abs=1e-9)
    assert res["radius"] == pytest.approx(0.35 * 1.15, rel=1e-6)
    assert res["tips"]["x"][0] > 0.35 and res["tips"]["x"][1] == 0.0
    assert res["tips"]["y"][1] > 0.30 and res["tips"]["y"][0] == 0.0
    assert res["tips"]["z"][2] > res["z"] + 0.20
    for key in ("px", "py", "pz", "pOrigin"):
        assert res[key]["visible"] is True
        assert 0.0 <= res[key]["x"] <= 800.0 and 0.0 <= res[key]["y"] <= 600.0
    # +Z 顶点在屏幕上必须位于地面原点上方（屏幕 y 更小）
    assert res["pz"]["y"] < res["pOrigin"]["y"]
    # 位于相机背后的点必须返回 visible = false
    assert res["behind"]["visible"] is False


def test_3d_ray_unproject_rigid_inverse_and_moller_trumbore_link_picking_in_node(tmp_path):
    m = _workbench_robot(tmp_path)
    html_text = web_preview.write_web_preview(m, tmp_path).read_text(encoding="utf-8")
    payload, js_code = _extract_inline_scripts(html_text)
    fk_js = _extract_js_section(js_code, "FK")
    inf_js = _extract_js_section(js_code, "INFLATE")
    dec_js = _extract_js_section(js_code, "MESHDEC")
    wb_js = _extract_js_section(js_code, "WORKBENCH")

    driver = tmp_path / "test_picking.js"
    driver.write_text(
        fk_js + "\n" + inf_js + "\n" + dec_js + "\n" + wb_js + "\n"
        "const fs = require('fs');\n"
        "const P = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "function sub3(a,b){return [a[0]-b[0],a[1]-b[1],a[2]-b[2]];}\n"
        "function add3(a,b){return [a[0]+b[0],a[1]+b[1],a[2]+b[2]];}\n"
        "function scale3(a,s){return [a[0]*s,a[1]*s,a[2]*s];}\n"
        "function dot3(a,b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}\n"
        "function cross3(a,b){return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];}\n"
        "function lookAt(e,t){const f=FK.unit(sub3(t,e)),s=FK.unit(cross3(f,[0,0,1])),u=cross3(s,f);"
        "return [s[0],u[0],-f[0],0,s[1],u[1],-f[1],0,s[2],u[2],-f[2],0,-dot3(s,e),-dot3(u,e),dot3(f,e),1];}\n"
        "function perspective(fov,asp,n,f){const t=1/Math.tan(fov/2);return [t/asp,0,0,0,0,t,0,0,0,0,(f+n)/(n-f),-1,0,0,2*f*n/(n-f),0];}\n"
        "function boxTris(C, S) {\n"
        "  const h=[S[0]/2,S[1]/2,S[2]/2], pos=[], ax=[[1,0,0],[0,1,0],[0,0,1]];\n"
        "  for(let a=0;a<3;a++){for(let sgn=-1;sgn<=1;sgn+=2){let uI=(a+1)%3,vI=(a+2)%3;if(sgn<0){const t=uI;uI=vI;vI=t;}"
        "    const ctr=add3(C,scale3(ax[a],sgn*h[a])),U=scale3(ax[uI],h[uI]),V=scale3(ax[vI],h[vI]);"
        "    const p0=sub3(sub3(ctr,U),V),p1=sub3(add3(ctr,U),V),p2=add3(add3(ctr,U),V),p3=add3(sub3(ctr,U),V);"
        "    pos.push(...p0,...p1,...p2,...p0,...p2,...p3);}}\n"
        "  return new Float32Array(pos);\n"
        "}\n"
        "const packed = Inflate.fromBase64(P.blob.data);\n"
        "const raw = Inflate.inflate(packed);\n"
        "const bin = raw.byteOffset % 4 ? raw.slice() : raw;\n"
        "for (const L of P.links) {\n"
        "  L.vo = FK.origin(L.visual_origin);\n"
        "  L.pickVis = null; L.pickColl = [];\n"
        "  if (L.visual_mesh) {\n"
        "    const pos = MeshDec.decodePos(bin, L.visual_mesh);\n"
        "    const idxs = L.visual_groups.map(g => MeshDec.decodeIdx(bin, g.idx, L.visual_mesh.idx_type));\n"
        "    L.pickVis = { pos, idxs, aabb: Workbench.computeAabb(pos) };\n"
        "  }\n"
        "  for (const c of (L.collisions || [])) {\n"
        "    if (c.kind === 'mesh') { const cp = MeshDec.decodePos(bin, c); L.pickColl.push({ pos: cp, aabb: Workbench.computeAabb(cp), design: true }); }\n"
        "    else if (c.kind === 'box') { const bp = boxTris(c.center, c.size); L.pickColl.push({ pos: bp, aabb: Workbench.computeAabb(bp), design: false }); }\n"
        "  }\n"
        "}\n"
        "const rect = { left: 0, top: 0, width: 800, height: 600 }, fov = 40 * Math.PI / 180, asp = 800 / 600;\n"
        "const eye = [0.45, -0.75, 0.42], target = [0.05, 0.0, 0.10];\n"
        "const VP = FK.mul(perspective(fov, asp, 0.01, 20), lookAt(eye, target));\n"
        "function clickWorldPoint(pt, frames, vis, col) {\n"
        "  const sc = Workbench.projectPoint(VP, pt, 800, 600);\n"
        "  if (!sc.visible) throw new Error('target point not visible');\n"
        "  const ray = Workbench.unprojectRay(sc.x, sc.y, rect, eye, target, [0, 0, 1], fov, asp);\n"
        "  return Workbench.pickLink(P.links, frames, ray.orig, ray.dir, vis, col);\n"
        "}\n"
        "const fA = FK.forward(P, { j_yaw: 0.0, j_slide: 0.0 }).frames;\n"
        "const hitBase = clickWorldPoint(FK.apply(fA.base_link, [0, 0, 0]), fA, true, false);\n"
        "const hitTurret = clickWorldPoint(FK.apply(fA.turret_link, [0, 0, 0]), fA, true, false);\n"
        "const armPtA = FK.apply(fA.arm_link, [0, 0, 0]);\n"
        "const hitArmA = clickWorldPoint(armPtA, fA, true, false);\n"
        "// 关节大幅运动到姿态 B：旧屏幕位置不再命中 arm_link，新屏幕位置精准命中 arm_link\n"
        "const fB = FK.forward(P, { j_yaw: -0.95, j_slide: 0.075 }).frames;\n"
        "const armPtB = FK.apply(fB.arm_link, [0, 0, 0]);\n"
        "const hitArmB = clickWorldPoint(armPtB, fB, true, false);\n"
        "const hitOldAtB = clickWorldPoint(armPtA, fB, true, false);\n"
        "// 遮挡深度测试：沿 z 轴正上方向下发射穿过 turret_link (z=0.12) 与 base_link (z=0.02) 的射线，必须优先命中更近的 turret_link\n"
        "const hitTopDown = Workbench.pickLink(P.links, fA, [0, 0, 1.0], [0, 0, -1], true, false);\n"
        "// 隐藏外观、开启碰撞时：既能拾取 CoACD 碰撞网格 (base_link)，也能拾取无外观的几何体碰撞 link (bumper_link)\n"
        "const hitBaseColl = clickWorldPoint([0, 0, 0.04], fA, false, true);\n"
        "const hitBumperColl = clickWorldPoint(FK.apply(fA.bumper_link, [0, 0, 0]), fA, false, true);\n"
        "const hitNone = Workbench.pickLink(P.links, fA, eye, [0, 0, 1], true, true);\n"
        "const hitHiddenAll = clickWorldPoint(FK.apply(fA.base_link, [0, 0, 0]), fA, false, false);\n"
        "process.stdout.write(JSON.stringify({\n"
        "  base: hitBase && hitBase.name, turret: hitTurret && hitTurret.name,\n"
        "  armA: hitArmA && hitArmA.name, armB: hitArmB && hitArmB.name,\n"
        "  oldAtB: hitOldAtB ? hitOldAtB.name : null,\n"
        "  topDown: hitTopDown && hitTopDown.name, topDownDist: hitTopDown && hitTopDown.distance,\n"
        "  baseColl: hitBaseColl && hitBaseColl.name, bumperColl: hitBumperColl && hitBumperColl.name,\n"
        "  sky: hitNone, hiddenAll: hitHiddenAll,\n"
        "}));\n",
        encoding="utf-8",
    )
    in_p = tmp_path / "payload_pick.json"
    in_p.write_text(json.dumps(payload), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_p)], capture_output=True, text=True, encoding="utf-8", check=True)
    got = json.loads(proc.stdout)
    assert got["base"] == "base_link"
    assert got["turret"] == "turret_link"
    assert got["armA"] == "arm_link"
    assert got["armB"] == "arm_link"
    assert got["oldAtB"] != "arm_link"
    assert got["topDown"] == "turret_link"
    # turret_link 在根 base_link 坐标系中 z = (120 - 20) mm = 0.10 m，高 60 mm (±0.03 m)，顶面 z = 0.13 m
    assert got["topDownDist"] == pytest.approx(1.0 - 0.13, abs=1e-3)
    assert got["baseColl"] == "base_link"
    assert got["bumperColl"] == "bumper_link"
    assert got["sky"] is None
    assert got["hiddenAll"] is None


def test_pose_toml_generation_units_limits_and_furdf_config_roundtrip(tmp_path):
    m = _workbench_robot(tmp_path)
    html_text = web_preview.write_web_preview(m, tmp_path).read_text(encoding="utf-8")
    payload, js_code = _extract_inline_scripts(html_text)
    wb_js = _extract_js_section(js_code, "WORKBENCH")

    driver = tmp_path / "test_pose_toml.js"
    driver.write_text(
        wb_js + "\n"
        "const fs = require('fs');\n"
        "const d = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "// 1) 正常角度(rad->deg)与位移(m->mm)换算 + 自动跳过已存在的 custom_pose 命名 + 排除 fixed/mimic\n"
        "const t1 = Workbench.formatPoseToml(d.joints, { j_yaw: Math.PI / 4, j_slide: 0.023456, j_jaw_mimic: 0.5 }, d.poses);\n"
        "// 2) 极值边界夹紧：j_yaw 上限 1.0 rad (57.2957795°)，四舍五入不得越过 57.2957795° 触发 E111\n"
        "const t2 = Workbench.formatPoseToml(d.joints, { j_yaw: 1.0, j_slide: -0.03 }, d.poses, 'max_reach');\n"
        "// 3) 真实 arm3 配置回读校验\n"
        "const tArm = Workbench.formatPoseToml(d.arm_joints, d.arm_q, []);\n"
        "process.stdout.write(JSON.stringify({ t1, t2, tArm }));\n",
        encoding="utf-8",
    )

    # 准备一份真实 arm3 工作目录用于回写 [[pose]] 并跑 furdf check 端到端校验
    arm_work = tmp_path / "arm3_work"
    cfg_path = library.write_work("arm3", arm_work)
    assert cli.main(["check", "--config", str(cfg_path)]) == 0
    arm_plan = model.load_plan(arm_work / "cache" / "build" / "plan.json")
    arm_model = RobotModel(arm_plan, None, arm_plan.links, arm_plan.joints, arm_plan.base_link)
    arm_payload = web_preview.build_payload(arm_model, arm_work)
    arm_q = {}
    for idx, j in enumerate(arm_payload["joints"]):
        if j["type"] != "fixed" and not j["mimic"]:
            if j["type"] in ("revolute", "continuous"):
                arm_q[j["name"]] = 0.35 * (1 if idx % 2 == 0 else -1)
            else:
                arm_q[j["name"]] = 0.0125

    in_p = tmp_path / "pose_in.json"
    in_p.write_text(
        json.dumps({"joints": payload["joints"], "poses": payload["poses"], "arm_joints": arm_payload["joints"], "arm_q": arm_q}),
        encoding="utf-8",
    )
    proc = subprocess.run([_node(), str(driver), str(in_p)], capture_output=True, text=True, encoding="utf-8", check=True)
    out = json.loads(proc.stdout)

    parsed1 = tomllib.loads(out["t1"])
    assert len(parsed1["pose"]) == 1
    p1 = parsed1["pose"][0]
    assert p1["name"] == "custom_pose_2"  # 避开已有的 custom_pose
    assert set(p1["joints"]) == {"j_yaw", "j_slide"}  # 严格排除 fixed 和 j_jaw_mimic
    assert p1["joints"]["j_yaw"] == pytest.approx(45.0, abs=1e-9)
    assert p1["joints"]["j_slide"] == pytest.approx(23.46, abs=1e-9)

    parsed2 = tomllib.loads(out["t2"])
    p2 = parsed2["pose"][0]
    assert p2["name"] == "max_reach"
    assert p2["joints"]["j_yaw"] == pytest.approx(57.29, abs=1e-9)
    assert math.radians(p2["joints"]["j_yaw"]) <= 1.0
    assert p2["joints"]["j_slide"] == pytest.approx(-30.0, abs=1e-9)

    # 把生成的 [[pose]] 原文直接追加进真实 arm3 配置，跑 cli check 必须 0 错误通过并精确还原角度/位移！
    cfg_path.write_text(cfg_path.read_text(encoding="utf-8") + "\n" + out["tArm"], encoding="utf-8")
    assert cli.main(["check", "--config", str(cfg_path)]) == 0
    reloaded = model.load_plan(arm_work / "cache" / "build" / "plan.json")
    added_pose = next(p for p in reloaded.poses if p.name == "custom_pose")
    for jn, q_urdf in arm_q.items():
        jm = next(j for j in reloaded.joints if j.name == jn)
        if jm.type in ("revolute", "continuous"):
            want_rad = math.radians(round(math.degrees(q_urdf), 2))
            assert added_pose.joints[jn] == pytest.approx(want_rad, abs=1e-9)
        else:
            want_mm = round(q_urdf * 1000.0, 2)
            assert added_pose.joints[jn] == pytest.approx(want_mm, abs=1e-9)


def test_full_workbench_dom_interactions_in_node_vm(tmp_path):
    """在 Node vm 中完整驱动查看器：测试罗盘开关、拖拽 vs 单击拾取、uHighlight 高亮、检查卡片定位滑块、关闭按钮与复制 [[pose]]。"""
    m = _workbench_robot(tmp_path)
    html_text = web_preview.write_web_preview(m, tmp_path).read_text(encoding="utf-8")
    payload, js_code = _extract_inline_scripts(html_text)
    fk_js = _extract_js_section(js_code, "FK")
    wb_js = _extract_js_section(js_code, "WORKBENCH")

    driver = tmp_path / "run_workbench_vm.js"
    driver.write_text(
        fk_js + "\n" + wb_js + "\n"
        "const fs = require('fs');\n"
        "const vm = require('vm');\n"
        "const d = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "(async () => {\n"
        "  const els = {}, highlightValues = [];\n"
        "  let clipboardWritten = null, scrolledEl = null;\n"
        "  function makeEl(tag) {\n"
        "    const listeners = {}, classes = new Set();\n"
        "    return {\n"
        "      tagName: tag, textContent: '', value: '', style: {}, children: [], disabled: false, checked: true,\n"
        "      clientWidth: 800, clientHeight: 600, width: 800, height: 600, offsetWidth: 90, offsetHeight: 32,\n"
        "      classList: {\n"
        "        add(c){ classes.add(c); },\n"
        "        remove(c){ classes.delete(c); },\n"
        "        toggle(c, on){ if (on === undefined) { classes.has(c) ? classes.delete(c) : classes.add(c); } else { on ? classes.add(c) : classes.delete(c); } },\n"
        "        has(c){ return classes.has(c); },\n"
        "      },\n"
        "      appendChild(c){ this.children.push(c); return c; },\n"
        "      addEventListener(ev, fn){ (listeners[ev] = listeners[ev] || []).push(fn); },\n"
        "      dispatch(ev, obj){ (listeners[ev] || []).forEach(fn => fn(Object.assign({ preventDefault(){} }, obj))); },\n"
        "      getBoundingClientRect(){ return { left: 0, top: 0, width: 800, height: 600 }; },\n"
        "      scrollIntoView(){ scrolledEl = this; },\n"
        "      focus(){}, select(){},\n"
        "      listeners, classes,\n"
        "    };\n"
        "  }\n"
        "  const gl = {\n"
        "    ARRAY_BUFFER: 1, ELEMENT_ARRAY_BUFFER: 2, STATIC_DRAW: 3, VERTEX_SHADER: 4, FRAGMENT_SHADER: 5,\n"
        "    COMPILE_STATUS: 6, LINK_STATUS: 7, FLOAT: 8, UNSIGNED_SHORT: 5123, UNSIGNED_INT: 5125,\n"
        "    TRIANGLES: 4, LINES: 1, COLOR_BUFFER_BIT: 16, DEPTH_BUFFER_BIT: 32, DEPTH_TEST: 64, LEQUAL: 128,\n"
        "    BLEND: 256, SRC_ALPHA: 512, ONE_MINUS_SRC_ALPHA: 1024, CULL_FACE: 2048, BACK: 4096,\n"
        "    getExtension(){ return {}; },\n"
        "    createShader(t){ return { t }; }, shaderSource(){}, compileShader(){}, getShaderParameter(){ return true; }, getShaderInfoLog(){ return ''; },\n"
        "    createProgram(){ return {}; }, attachShader(){}, linkProgram(){}, getProgramParameter(){ return true; }, getProgramInfoLog(){ return ''; },\n"
        "    getAttribLocation(p, n){ return n === 'aPos' ? 0 : 1; }, getUniformLocation(p, n){ return { n }; },\n"
        "    createBuffer(){ return {}; }, bindBuffer(){}, bufferData(){}, useProgram(){},\n"
        "    uniformMatrix4fv(){}, uniformMatrix3fv(){}, uniform3fv(){},\n"
        "    uniform4fv(loc, val){ if (loc && loc.n === 'uHighlight') { highlightValues.push(val[3]); } },\n"
        "    enableVertexAttribArray(){}, disableVertexAttribArray(){}, vertexAttribPointer(){}, vertexAttrib3f(){},\n"
        "    viewport(){}, clearColor(){}, clear(){}, enable(){}, disable(){}, depthFunc(){}, depthMask(){}, blendFunc(){}, cullFace(){},\n"
        "    drawElements(){}, drawArrays(){},\n"
        "  };\n"
        "  const canvas = makeEl('canvas');\n"
        "  canvas.getContext = kind => kind === 'webgl2' ? gl : null;\n"
        "  els['gl'] = canvas;\n"
        "  els['furdf-payload'] = { textContent: JSON.stringify(d.payload) };\n"
        "  els['show-coll'] = Object.assign(makeEl('input'), { checked: false });\n"
        "  els['show-marks'] = Object.assign(makeEl('input'), { checked: false });\n"
        "  els['chk-compass'] = Object.assign(makeEl('input'), { checked: true });\n"
        "  let rafCb = null;\n"
        "  const sandbox = {\n"
        "    document: { title: '', getElementById(id){ return els[id] || (els[id] = makeEl('div')); }, createElement: makeEl },\n"
        "    window: { devicePixelRatio: 1, addEventListener(){}, requestAnimationFrame(cb){ rafCb = cb; } },\n"
        "    navigator: { clipboard: { writeText(txt){ clipboardWritten = txt; return Promise.resolve(); } } },\n"
        "    DecompressionStream: globalThis.DecompressionStream, Response: globalThis.Response, Blob: globalThis.Blob, atob: globalThis.atob,\n"
        "    Float32Array, Uint16Array, Uint32Array, Uint8Array, Int8Array, Math, Promise, JSON, Error, Array, Object, Number, String,\n"
        "    parseFloat, isFinite,\n"
        "  };\n"
        "  vm.runInNewContext(d.js_code, sandbox);\n"
        "  await new Promise(r => setTimeout(r, 40));\n"
        "  if (rafCb) rafCb();\n"
        "  const compassVisibleInit = els['compass-labels'].style.display;\n"
        "  const cmpXDisplay = els['cmp-x'].style.display;\n"
        "  // 关闭朝向罗盘复选框后重绘，浮标必须隐藏\n"
        "  els['chk-compass'].checked = false;\n"
        "  els['chk-compass'].dispatch('change', {});\n"
        "  if (rafCb) rafCb();\n"
        "  const compassHiddenAfter = els['compass-labels'].style.display;\n"
        "  // 1) 左键拖拽 >= 5px（不应误触拾取）\n"
        "  canvas.dispatch('pointerdown', { clientX: 400, clientY: 300, button: 0, shiftKey: false, pointerId: 1 });\n"
        "  canvas.dispatch('pointermove', { clientX: 420, clientY: 305 });\n"
        "  canvas.dispatch('pointerup', { clientX: 400, clientY: 300, button: 0 });\n"
        "  const inspAfterDrag = (els['link-inspector'] && els['link-inspector'].style.display) || 'none';\n"
        "  // 重置视角使相机回到确定性位姿，然后精确投影 turret_link 中心并发送 < 5px 的左键单击\n"
        "  els['reset'].dispatch('click', {});\n"
        "  if (rafCb) rafCb();\n"
        "  // 扫描屏幕网格点找到命中 turret_link 的像素并执行真实单击\n"
        "  let pickedTurret = false;\n"
        "  for (let py = 120; py <= 480 && !pickedTurret; py += 20) {\n"
        "    for (let px = 200; px <= 600 && !pickedTurret; px += 20) {\n"
        "      canvas.dispatch('pointerdown', { clientX: px, clientY: py, button: 0, shiftKey: false, pointerId: 2 });\n"
        "      canvas.dispatch('pointerup', { clientX: px + 1, clientY: py + 1, button: 0 });\n"
        "      if (els['link-inspector'] && els['link-inspector'].style.display === 'block' && els['insp-name'].textContent === 'turret_link') {\n"
        "        pickedTurret = true;\n"
        "      }\n"
        "    }\n"
        "  }\n"
        "  highlightValues.length = 0;\n"
        "  if (rafCb) rafCb();\n"
        "  const hasHighlightDraw = highlightValues.some(v => v > 0.5);\n"
        "  const inspMass = els['insp-mass'].textContent;\n"
        "  const inspTris = els['insp-tris'].textContent;\n"
        "  const inspPcount = els['insp-parts'].children[0].textContent;\n"
        "  const jumpBtn = els['insp-joint'].children.find(c => c.tagName === 'button');\n"
        "  jumpBtn.dispatch('click', {});\n"
        "  const flashedOk = !!(scrolledEl && scrolledEl.classList.has('flash'));\n"
        "  // 点击关闭按钮清空选中与高亮\n"
        "  els['inspector-close'].dispatch('click', {});\n"
        "  highlightValues.length = 0;\n"
        "  if (rafCb) rafCb();\n"
        "  const noHighlightAfterClose = !highlightValues.some(v => v > 0.5);\n"
        "  const inspAfterClose = els['link-inspector'].style.display;\n"
        "  // 点击一键复制 [[pose]] 按钮\n"
        "  els['btn-copy-pose'].dispatch('click', {});\n"
        "  await new Promise(r => setTimeout(r, 10));\n"
        "  process.stdout.write(JSON.stringify({\n"
        "    compassVisibleInit, cmpXDisplay, compassHiddenAfter, inspAfterDrag,\n"
        "    pickedTurret, hasHighlightDraw, inspMass, inspTris, inspPcount, flashedOk,\n"
        "    noHighlightAfterClose, inspAfterClose,\n"
        "    poseBoxDisplay: els['pose-toml-box'].style.display,\n"
        "    poseText: els['pose-toml-text'].value,\n"
        "    clipboardWritten,\n"
        "    copyStatus: els['pose-copy-status'].textContent,\n"
        "  }));\n"
        "})().catch(e => { console.error(e); process.exit(1); });\n",
        encoding="utf-8",
    )
    in_p = tmp_path / "vm_in.json"
    in_p.write_text(json.dumps({"payload": payload, "js_code": js_code}), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_p)], capture_output=True, text=True, encoding="utf-8", check=True)
    res = json.loads(proc.stdout)

    assert res["compassVisibleInit"] == "block"
    assert res["cmpXDisplay"] == "block"
    assert res["compassHiddenAfter"] == "none"
    assert res["inspAfterDrag"] == "none"
    assert res["pickedTurret"] is True
    assert res["hasHighlightDraw"] is True
    assert res["inspMass"] == "0.6789 kg"
    assert res["inspTris"] == "12"
    assert res["inspPcount"] == "共 1 个零件"
    assert res["flashedOk"] is True
    assert res["noHighlightAfterClose"] is True
    assert res["inspAfterClose"] == "none"
    assert res["poseBoxDisplay"] == "block"
    assert "[[pose]]" in res["poseText"] and res["clipboardWritten"] == res["poseText"]
    assert "已复制" in res["copyStatus"]
    parsed_pose = tomllib.loads(res["poseText"])
    assert parsed_pose["pose"][0]["joints"]["j_yaw"] == pytest.approx(round(math.degrees(0.25), 2))
    assert parsed_pose["pose"][0]["joints"]["j_slide"] == pytest.approx(15.0)

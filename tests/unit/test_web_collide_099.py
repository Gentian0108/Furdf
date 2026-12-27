"""0.9.9 网页 3D 实时自碰撞检测与红色高亮（<robot>_preview.html）单元测试：
1. 模块行数守卫与零依赖叶子检查：web_preview.py (<= 940)、web_preview_tpl.py (<= 380)、web_preview_js.py (<= 900)、web_preview_col_js.py (零导入叶子 <= 480)；
2. build_payload 元数据：collision_excludes（合并 mjcf.contact_excludes、关节直接父子对与闭环 loops）与每 link 的 collidable 标记；
3. 3D GJK 精确凸窄相数学验证：世界 AABB 重叠但实际分离的斜置连杆/凸包零误报、球/胶囊/圆柱/盒/CoACD 凸包精确穿插与圆柱圆角无假阳性；
4. 整机多连杆自碰撞与视觉网格八叉树回退：折叠机械臂穿入底座、无 CoACD 时双指交叉碰撞、父子排除对与 frame_only/collision=false 忽略；
5. Node VM 全量 DOM + WebGL 交互：#chk-self-coll 默认关闭、开启后无碰撞绿条、拖动滑块实时红条报警 + WebGL [1.0, 0.2, 0.2, 0.78] 绯红高亮、移出恢复。
"""
from __future__ import annotations

import json
import re
import shutil
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest

from furdf.core import cli, meshplan, mjcf, web_preview, web_preview_col_js, web_preview_js, web_preview_tpl
from furdf.core.diag import Diagnostics
from furdf.core.kinds.grounds import GroundSpec
from furdf.core.kinds.joint_types import Limit
from furdf.core.meshfmt import DaeWriter, write_stl
from furdf.core.model import BuildPlan, ClaimReport, Inertial, JointModel, LinkModel, MeshRef, PoseModel, RobotModel, load_model
from furdf.core.vec import Frame, mat4_identity
from helpers.imports import imported_modules
from helpers.private import private_words, sensor_words
from unit.test_code_health import _check_formatting
from unit.test_guards import STDLIB, all_imports, calls_without_encoding, mac_paths
from unit.test_selfcontained import strings_pointing_outside

REPO = Path(__file__).resolve().parents[2]
REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("Part:1",), True)
BOX_FACES = ((4, 6, 7, 5), (0, 1, 3, 2), (2, 3, 7, 6), (0, 4, 5, 1), (1, 5, 7, 3), (0, 2, 6, 4))
BOX_NORMS = ((1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (0.0, 0.0, -1.0))

OWNED_LIMITS = (
    ("Furdf/furdf/core/web_preview.py", 940),
    ("Furdf/furdf/core/web_preview_tpl.py", 380),
    ("Furdf/furdf/core/web_preview_js.py", 900),
    ("Furdf/furdf/core/web_preview_col_js.py", 480),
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
                   rgba: tuple[float, float, float, float] = (0.32, 0.56, 0.86, 1.0)) -> None:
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


def _write_box_stl_m(path: Path, lo_m: tuple[float, float, float], hi_m: tuple[float, float, float]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    xs, ys, zs = (lo_m[0], hi_m[0]), (lo_m[1], hi_m[1]), (lo_m[2], hi_m[2])
    verts = [(x, y, z) for x in xs for y in ys for z in zs]
    tris = []
    for a, b, c, d in BOX_FACES:
        tris.append((verts[a], verts[b], verts[c]))
        tris.append((verts[a], verts[c], verts[d]))
    write_stl(path, tris)


def _collide_robot(out_dir: Path) -> RobotModel:
    """构造覆盖 CoACD 凸包、box/capsule/cylinder 几何体、视觉网格回退双指、frame_only 与 collision=false 的机械臂。"""
    meshes_dir = out_dir / "meshes"
    coll_dir = meshes_dir / "collision"
    coll_dir.mkdir(parents=True, exist_ok=True)

    f_base = Frame.from_xyz_rpy((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    f_shoulder = Frame.from_xyz_rpy((0.0, 0.0, 85.0), (0.0, 0.0, 0.0))
    f_arm = Frame.from_xyz_rpy((0.0, 0.0, 155.0), (0.0, 0.0, 0.0))
    f_wrist = Frame.from_xyz_rpy((195.0, 0.0, 155.0), (0.0, 0.0, 0.0))
    f_finger_l = Frame.from_xyz_rpy((222.0, 22.0, 155.0), (0.0, 0.0, 0.0))
    f_finger_r = Frame.from_xyz_rpy((222.0, -22.0, 155.0), (0.0, 0.0, 0.0))
    f_cover = Frame.from_xyz_rpy((70.0, 0.0, 155.0), (0.0, 0.0, 0.0))
    f_cam = Frame.from_xyz_rpy((20.0, 0.0, 20.0), (0.0, 0.0, 0.0))

    # base_link: 120x120x60 底座 DAE + 2 块 CoACD 凸包碰撞 STL（设计坐标系，米）
    _write_box_dae(meshes_dir / "base_link.dae", (120.0, 120.0, 60.0), (0.0, 0.0, 30.0), rgba=(0.24, 0.27, 0.33, 1.0))
    _write_box_stl_m(coll_dir / "base_link.c0.stl", (-0.06, -0.06, 0.0), (0.0, 0.06, 0.06))
    _write_box_stl_m(coll_dir / "base_link.c1.stl", (0.0, -0.06, 0.0), (0.06, 0.06, 0.06))

    # shoulder_link (box), arm_link (capsule: X 方向伸出 160 mm), wrist_link (cylinder)
    _write_box_dae(meshes_dir / "shoulder_link.dae", (50.0, 50.0, 50.0), (0.0, 0.0, 105.0), rgba=(0.25, 0.58, 0.86, 1.0))
    _write_box_dae(meshes_dir / "arm_link.dae", (160.0, 32.0, 32.0), (80.0, 0.0, 155.0), rgba=(0.90, 0.55, 0.20, 1.0))
    _write_box_dae(meshes_dir / "wrist_link.dae", (26.0, 48.0, 24.0), (208.0, 0.0, 155.0), rgba=(0.35, 0.72, 0.52, 1.0))

    # finger_l / finger_r: collision=True 且 collision_shape="mesh"，故意不放 .c*.stl 以测试视觉网格八叉树回退 (--until urdf)
    _write_box_dae(meshes_dir / "finger_l.dae", (64.0, 14.0, 22.0), (254.0, 22.0, 155.0), rgba=(0.86, 0.36, 0.34, 1.0))
    _write_box_dae(meshes_dir / "finger_r.dae", (64.0, 14.0, 22.0), (254.0, -22.0, 155.0), rgba=(0.86, 0.36, 0.34, 1.0))

    # cover_link: 有网格且与 arm_link 空间重合，但 collision=False，绝不能误报自碰撞
    _write_box_dae(meshes_dir / "cover_link.dae", (50.0, 50.0, 50.0), (70.0, 0.0, 155.0), rgba=(0.7, 0.7, 0.7, 0.5))

    links = [
        LinkModel("base_link", f_base, None, False, None, collision=True, collision_shape="mesh"),
        LinkModel("shoulder_link", f_shoulder, None, False, None, collision=True, collision_shape="box"),
        LinkModel("arm_link", f_arm, None, False, None, collision=True, collision_shape="capsule"),
        LinkModel("wrist_link", f_wrist, None, False, None, collision=True, collision_shape="cylinder"),
        LinkModel("finger_l", f_finger_l, None, False, None, collision=True, collision_shape="mesh"),
        LinkModel("finger_r", f_finger_r, None, False, None, collision=True, collision_shape="mesh"),
        LinkModel("cover_link", f_cover, None, False, None, collision=False, collision_shape="none"),
        LinkModel("cam_frame", f_cam, None, True, "camera", collision=False),
    ]
    meshplan.assign_colors(links)

    joints = [
        JointModel("j_shoulder", "revolute", "base_link", "shoulder_link", f_shoulder.express_in(f_base), (0.0, 0.0, 1.0),
                   Limit(-2.0, 2.0, 20.0, 3.0, False), None, 0.0, False, {}),
        # j_elbow 绕 +Y 顺时针（正角向下俯仰：R_y(q) 把 +X 旋向 -Z，q = +1.35 rad 时 arm_link 直接扎进 base_link！）
        JointModel("j_elbow", "revolute", "shoulder_link", "arm_link", f_arm.express_in(f_shoulder), (0.0, 1.0, 0.0),
                   Limit(-1.2, 1.6, 20.0, 3.0, False), None, 0.0, False, {}),
        JointModel("j_wrist", "revolute", "arm_link", "wrist_link", f_wrist.express_in(f_arm), (1.0, 0.0, 0.0),
                   Limit(-1.8, 1.8, 10.0, 3.0, False), None, 0.0, False, {}),
        # 双指绕 Z 轴相对夹拢：j_finger_l 取负角向 -Y 摆，j_finger_r 取正角向 +Y 摆
        JointModel("j_finger_l", "revolute", "wrist_link", "finger_l", f_finger_l.express_in(f_wrist), (0.0, 0.0, 1.0),
                   Limit(-0.9, 0.6, 8.0, 2.0, False), None, 0.0, False, {}),
        JointModel("j_finger_r", "revolute", "wrist_link", "finger_r", f_finger_r.express_in(f_wrist), (0.0, 0.0, 1.0),
                   Limit(-0.6, 0.9, 8.0, 2.0, False), None, 0.0, False, {}),
        JointModel("j_cover", "fixed", "base_link", "cover_link", f_cover.express_in(f_base), None, None, None, 0.0, False, {}),
        JointModel("j_cam", "fixed", "base_link", "cam_frame", f_cam.express_in(f_base), None, None, None, 0.0, False, {}),
    ]
    meshed = ["base_link", "shoulder_link", "arm_link", "wrist_link", "finger_l", "finger_r", "cover_link"]
    meshes = {n: [REF] for n in meshed}
    inertials = {n: Inertial(0.4, (0.0, 0.0, 0.0), (120.0, 120.0, 120.0, 0.0, 0.0, 0.0)) for n in meshed}
    claims = ClaimReport({n: 1 for n in meshed}, [], [], [], [], [])
    poses = [
        PoseModel("safe_home", default=True, joints={"j_shoulder": 0.0, "j_elbow": 0.0, "j_finger_l": 0.15, "j_finger_r": -0.15}),
        PoseModel("crash_fold", default=False, joints={"j_shoulder": 0.0, "j_elbow": 1.326, "j_finger_l": 0.0, "j_finger_r": 0.0}),
    ]
    plan = BuildPlan(
        "collide_bot", (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.1, "relative", "base_link", False,
        GroundSpec("lowest_point", (), None), links, joints, meshes, claims, [], Diagnostics(),
        inertials=inertials, collision=True, visual_colors="cad", poses=poses,
    )
    return RobotModel(plan, 0.0, links, joints, "base_link")


def test_module_ceilings_zero_import_leaf_reexports_and_hygiene():
    for rel, limit in OWNED_LIMITS:
        p = REPO / rel
        assert p.is_file(), rel
        txt = p.read_text(encoding="utf-8")
        n_lines = len(txt.splitlines())
        assert n_lines <= limit, f"{rel} 行数 {n_lines} 超过上限 {limit}"
        assert _check_formatting(p) == [], rel
        assert strings_pointing_outside(p) == [], rel
        assert mac_paths(p) == [], rel
        assert calls_without_encoding(p) == [], rel
        assert private_words(txt) == [], rel
        assert sensor_words(txt) == [], rel

    this_test = Path(__file__).resolve()
    assert _check_formatting(this_test) == []
    assert calls_without_encoding(this_test) == []
    assert private_words(this_test.read_text(encoding="utf-8")) == []
    assert sensor_words(this_test.read_text(encoding="utf-8")) == []

    # web_preview_col_js 必须是零导入纯标准库叶子模块
    assert all_imports(REPO / "Furdf/furdf/core/web_preview_col_js.py") == set()
    js_imports = all_imports(REPO / "Furdf/furdf/core/web_preview_js.py")
    assert all(m.split(".")[0] in STDLIB for m in js_imports), js_imports
    tpl_imports = imported_modules(REPO / "Furdf/furdf/core/web_preview_tpl.py")
    for m in tpl_imports:
        assert m.split(".")[0] in STDLIB or m in ("furdf.core", "furdf.core.web_preview_js"), m

    assert web_preview_col_js.VIEWER_JS_COLLIDE == web_preview_js.VIEWER_JS_COLLIDE == web_preview_tpl.VIEWER_JS_COLLIDE
    assert web_preview._JS == web_preview_tpl._JS == web_preview_tpl.VIEWER_JS == web_preview_js._JS == web_preview_js.VIEWER_JS
    for marker in ("FK", "INFLATE", "MESHDEC", "WORKBENCH", "COLLIDE"):
        assert f"// ==== {marker}-BEGIN ====" in web_preview._JS
        assert f"// ==== {marker}-END ====" in web_preview._JS


def test_payload_collision_excludes_and_collidable_flags(tmp_path):
    m = _collide_robot(tmp_path)
    m.plan.mujoco["exclude_contacts"] = [["wrist_link", "base_link"]]
    m.plan.mujoco["connects"] = [{"body1": "finger_l", "body2": "shoulder_link"}]
    # 模拟闭环连杆属性 model.plan.loops（同时覆盖对象属性与字典）
    object.__setattr__(
        m.plan,
        "loops",
        [
            SimpleNamespace(link1="wrist_link", link2="shoulder_link"),
            {"link1": "finger_r", "link2": "shoulder_link"},
        ],
    )
    payload = web_preview.build_payload(m, tmp_path)

    excludes = payload["collision_excludes"]
    assert excludes == sorted(excludes)
    for pair in excludes:
        assert len(pair) == 2 and pair[0] < pair[1]

    excl_set = {tuple(p) for p in excludes}
    # 1) 直接父子对全部排除
    for j in m.joints:
        a, b = (j.parent, j.child) if j.parent < j.child else (j.child, j.parent)
        assert (a, b) in excl_set
    # 2) mjcf.contact_excludes + exclude_contacts + connects + loops 均已合并且按字典序规范化
    for a, b in mjcf.contact_excludes(m):
        names = {k.name for k in m.links}
        if a in names and b in names and a != b:
            assert ((a, b) if a < b else (b, a)) in excl_set
    assert ("base_link", "wrist_link") in excl_set
    assert ("finger_l", "shoulder_link") in excl_set
    assert ("shoulder_link", "wrist_link") in excl_set
    assert ("finger_r", "shoulder_link") in excl_set
    # 3) 非相邻活动连杆对（arm_link vs base_link、finger_l vs finger_r）绝不能被误排除
    assert ("arm_link", "base_link") not in excl_set
    assert ("finger_l", "finger_r") not in excl_set

    by_link = {lk["name"]: lk for lk in payload["links"]}
    for col_name in ("base_link", "shoulder_link", "arm_link", "wrist_link", "finger_l", "finger_r"):
        assert by_link[col_name]["collidable"] is True
    assert by_link["cover_link"]["collidable"] is False
    assert by_link["cam_frame"]["collidable"] is False

    # 整机关闭 collision 时全部 collidable 为 False
    m.plan.collision = False
    payload_off = web_preview.build_payload(m, tmp_path)
    assert all(lk["collidable"] is False for lk in payload_off["links"])


def test_3d_gjk_narrowphase_vs_aabb_across_hulls_and_primitives_in_node(tmp_path):
    """直接验证 3D GJK 凸窄相数学：斜置连杆世界 AABB 重叠时必须 0 误报，各几何体与 CoACD 凸包穿插精准检出。"""
    fk_js = _extract_js_section(web_preview._JS, "FK")
    col_js = _extract_js_section(web_preview._JS, "COLLIDE")

    driver = tmp_path / "test_gjk_math.js"
    driver.write_text(
        fk_js + "\n" + col_js + "\n"
        "const ang = Math.PI / 4;\n"
        "// 1) 两根 45° 平行的细长方杆（长 240mm，宽 20mm），法向中心距 38mm（净间隙 18mm），世界 AABB 大面积重叠！\n"
        "const barA = SelfCollide.makeBox([0, 0, 0], [0.24, 0.02, 0.04]);\n"
        "const barB = SelfCollide.makeBox([0, 0, 0], [0.24, 0.02, 0.04]);\n"
        "const Fa = FK.rpy(0, 0, ang);\n"
        "// 法向单位向量 (-sin 45°, cos 45°, 0)，法向偏移 0.038m + 切向错位 0.03m\n"
        "const nx = -Math.sin(ang), ny = Math.cos(ang), tx = Math.cos(ang), ty = Math.sin(ang);\n"
        "const Fb = FK.mul(FK.trans(nx * 0.038 + tx * 0.03, ny * 0.038 + ty * 0.03, 0), FK.rpy(0, 0, ang));\n"
        "const wBoxA = SelfCollide.worldAabb(barA.lo, barA.hi, Fa);\n"
        "const wBoxB = SelfCollide.worldAabb(barB.lo, barB.hi, Fb);\n"
        "const angledAabbOverlaps = SelfCollide.aabbOverlap(wBoxA, wBoxB);\n"
        "const angledBarsCollide = SelfCollide.gjkIntersect(barA, Fa, barB, Fb);\n"
        "// 把法向中心距缩小到 12mm（< 20mm，实际穿插 8mm），必须检出碰撞\n"
        "const FbHit = FK.mul(FK.trans(nx * 0.012, ny * 0.012, 0), FK.rpy(0, 0, ang));\n"
        "const angledBarsHit = SelfCollide.gjkIntersect(barA, Fa, barB, FbHit);\n"
        "\n"
        "// 2) 两个斜置三棱柱 CoACD 凸包：世界 AABB 重叠但沿斜面分离 vs 穿插\n"
        "const hullA = SelfCollide.makeHull([[0,0,0],[0.12,0,0],[0,0.12,0],[0,0,0.08],[0.12,0,0.08],[0,0.12,0.08]]);\n"
        "const hullB = SelfCollide.makeHull([[0.08,0.08,0],[0.16,0.08,0],[0.08,0.16,0],[0.08,0.08,0.08],[0.16,0.08,0.08],[0.08,0.16,0.08]]);\n"
        "const idF = FK.ident();\n"
        "const hullAabbOverlap = SelfCollide.aabbOverlap(SelfCollide.worldAabb(hullA.lo, hullA.hi, idF), SelfCollide.worldAabb(hullB.lo, hullB.hi, idF));\n"
        "const hullSeparated = SelfCollide.gjkIntersect(hullA, idF, hullB, idF);\n"
        "const hullOverlapped = SelfCollide.gjkIntersect(hullA, idF, hullB, FK.trans(-0.035, -0.035, 0));\n"
        "\n"
        "// 3) 精确圆形圆柱 vs 球：球放在圆柱局部方盒对角线内侧但位于圆形截面外侧 (0.82R, 0.82R => 1.1597R > R + r_sph) 必须无碰撞！\n"
        "const cyl = SelfCollide.makeCylinder([0, 0, 0], [0, 0, 1], 0.05, 0.10);\n"
        "const sph = SelfCollide.makeSphere([0, 0, 0], 0.005);\n"
        "const FsphCornerMiss = FK.trans(0.05 * 0.82, 0.05 * 0.82, 0);\n"
        "const cylSphAabbOverlap = SelfCollide.aabbOverlap(SelfCollide.worldAabb(cyl.lo, cyl.hi, idF), SelfCollide.worldAabb(sph.lo, sph.hi, FsphCornerMiss));\n"
        "const cylSphCornerCollide = SelfCollide.gjkIntersect(cyl, idF, sph, FsphCornerMiss);\n"
        "const cylSphRadialHit = SelfCollide.gjkIntersect(cyl, idF, sph, FK.trans(0.05 * 0.72, 0.05 * 0.72, 0));\n"
        "\n"
        "// 4) 胶囊体 vs 盒体：斜交穿插 vs 2mm 间隙分离 vs 零穿插表面轻触\n"
        "const cap = SelfCollide.makeCapsule([0, 0, 0], [1, 1, 0], 0.018, 0.09);\n"
        "const blk = SelfCollide.makeBox([0, 0, 0], [0.06, 0.06, 0.06]);\n"
        "const capBoxHit = SelfCollide.gjkIntersect(cap, FK.trans(0, 0, 0.035), blk, idF);\n"
        "const capBoxClear = SelfCollide.gjkIntersect(cap, FK.trans(0, 0, 0.050), blk, idF);\n"
        "const kissBoxes = SelfCollide.gjkIntersect(blk, idF, blk, FK.trans(0.06, 0, 0));\n"
        "\n"
        "process.stdout.write(JSON.stringify({\n"
        "  angledAabbOverlaps, angledBarsCollide, angledBarsHit,\n"
        "  hullAabbOverlap, hullSeparated, hullOverlapped,\n"
        "  cylSphAabbOverlap, cylSphCornerCollide, cylSphRadialHit,\n"
        "  capBoxHit, capBoxClear, kissBoxes,\n"
        "}));\n",
        encoding="utf-8",
    )
    proc = subprocess.run([_node(), str(driver)], capture_output=True, text=True, encoding="utf-8", check=True)
    res = json.loads(proc.stdout)

    assert res["angledAabbOverlaps"] is True, "测试前提：两根 45° 斜杆的世界 AABB 必须重叠"
    assert res["angledBarsCollide"] is False, "世界 AABB 重叠但实际分离 18mm 的斜杆必须报 0 碰撞（非朴素 AABB）"
    assert res["angledBarsHit"] is True

    assert res["hullAabbOverlap"] is True, "测试前提：两个三棱柱凸包的 AABB 必须重叠"
    assert res["hullSeparated"] is False, "沿斜面分离的两个 CoACD 凸包必须报 0 碰撞"
    assert res["hullOverlapped"] is True

    assert res["cylSphAabbOverlap"] is True
    assert res["cylSphCornerCollide"] is False, "圆柱外接方盒角内、圆截面外的小球不得误判碰撞"
    assert res["cylSphRadialHit"] is True

    assert res["capBoxHit"] is True
    assert res["capBoxClear"] is False
    assert res["kissBoxes"] is False, "零穿插表面贴合不应振荡误报"


def test_robot_self_collision_folded_arm_fingers_excludes_and_visual_fallback_in_node(tmp_path):
    m = _collide_robot(tmp_path)
    html_text = web_preview.write_web_preview(m, tmp_path).read_text(encoding="utf-8")
    payload, js_code = _extract_inline_scripts(html_text)

    js_chk = tmp_path / "syntax_collide.js"
    js_chk.write_text(js_code, encoding="utf-8")
    proc_chk = subprocess.run([_node(), "--check", str(js_chk)], capture_output=True, text=True, encoding="utf-8")
    assert proc_chk.returncode == 0, proc_chk.stderr

    fk_js = _extract_js_section(js_code, "FK")
    inf_js = _extract_js_section(js_code, "INFLATE")
    dec_js = _extract_js_section(js_code, "MESHDEC")
    col_js = _extract_js_section(js_code, "COLLIDE")

    driver = tmp_path / "test_robot_collide.js"
    driver.write_text(
        fk_js + "\n" + inf_js + "\n" + dec_js + "\n" + col_js + "\n"
        "const fs = require('fs');\n"
        "const P = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "const raw = Inflate.inflate(Inflate.fromBase64(P.blob.data));\n"
        "const bin = raw.byteOffset % 4 ? raw.slice() : raw;\n"
        "SelfCollide.prepareLinks(P.links, bin);\n"
        "const excl = SelfCollide.buildExcludeSet(P.collision_excludes, P.joints);\n"
        "const f0 = FK.forward(P, {}).frames;\n"
        "const rest = SelfCollide.computeRestSet(P.links, f0, excl);\n"
        "\n"
        "// 1) 安全初始姿态：cover_link (collision=false) 与 cam_frame (frame_only) 均不触发碰撞，相邻父子亦排除\n"
        "const rSafe = SelfCollide.detect(P.links, FK.forward(P, { j_elbow: 0, j_finger_l: 0.15, j_finger_r: -0.15 }).frames, excl, rest);\n"
        "// 2) j_elbow = +1.326 rad (~76°)：arm_link (capsule) 向下折叠扎入 base_link (CoACD 凸包)\n"
        "const rFold = SelfCollide.detect(P.links, FK.forward(P, { j_elbow: 1.326 }).frames, excl, rest);\n"
        "// 3) 双指无 CoACD 碰撞块（走视觉网格八叉树回退）：过度闭合交叉时必须精准检出 [finger_l, finger_r]\n"
        "const rFingers = SelfCollide.detect(P.links, FK.forward(P, { j_finger_l: -0.65, j_finger_r: 0.65 }).frames, excl, rest);\n"
        "// 4) 斜向擦肩姿态 (j_elbow = 0.72 rad)：arm_link 与 base_link 的世界 AABB 重叠，但真实 3D 凸几何留有 ~10mm 净空，必须报 0 碰撞！\n"
        "const fNear = FK.forward(P, { j_elbow: 0.72 }).frames;\n"
        "const lBase = P.links.find(l => l.name === 'base_link'), lArm = P.links.find(l => l.name === 'arm_link');\n"
        "const nearAabbOverlaps = SelfCollide.aabbOverlap(SelfCollide.worldAabb(lBase.colProxy.lo, lBase.colProxy.hi, fNear.base_link), SelfCollide.worldAabb(lArm.colProxy.lo, lArm.colProxy.hi, fNear.arm_link));\n"
        "const rNearMiss = SelfCollide.detect(P.links, fNear, excl, rest);\n"
        "const proxyMap = {};\n"
        "P.links.forEach(L => { proxyMap[L.name] = L.colProxy ? L.colProxy.shapes.length : 0; });\n"
        "process.stdout.write(JSON.stringify({\n"
        "  proxyMap,\n"
        "  safePairs: rSafe.pairs, safeText: SelfCollide.formatStatus(rSafe),\n"
        "  foldPairs: rFold.pairs, foldLinks: Array.from(rFold.collidingLinks).sort(), foldText: SelfCollide.formatStatus(rFold),\n"
        "  fingerPairs: rFingers.pairs, fingerLinks: Array.from(rFingers.collidingLinks).sort(),\n"
        "  nearAabbOverlaps, nearMissPairs: rNearMiss.pairs,\n"
        "}));\n",
        encoding="utf-8",
    )
    in_p = tmp_path / "robot_payload.json"
    in_p.write_text(json.dumps(payload), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_p)], capture_output=True, text=True, encoding="utf-8", check=True)
    got = json.loads(proc.stdout)

    # CoACD 2 块、几何体各 1 块、视觉回退双指 >= 1 块、collision=false 与 frame_only 为 0 块
    assert got["proxyMap"]["base_link"] == 2
    assert got["proxyMap"]["shoulder_link"] == 1
    assert got["proxyMap"]["arm_link"] == 1
    assert got["proxyMap"]["wrist_link"] == 1
    assert got["proxyMap"]["finger_l"] >= 1
    assert got["proxyMap"]["finger_r"] >= 1
    assert got["proxyMap"]["cover_link"] == 0
    assert got["proxyMap"]["cam_frame"] == 0

    assert got["safePairs"] == []
    assert got["safeText"] == "✓ 当前姿态无自碰撞"

    assert got["foldPairs"] == [["arm_link", "base_link"]]
    assert got["foldLinks"] == ["arm_link", "base_link"]
    assert got["foldText"] == "⚠️ 自碰撞 (1 对): arm_link ↔ base_link"

    assert got["fingerPairs"] == [["finger_l", "finger_r"]]
    assert got["fingerLinks"] == ["finger_l", "finger_r"]
    assert got["nearAabbOverlaps"] is True
    assert got["nearMissPairs"] == []


def test_full_dom_vm_self_collision_slider_presets_and_crimson_highlights(tmp_path):
    """在 Node VM 中运行完整查看器：校验默认关闭、开启安全绿态、拖动滑块触发红态 + 绯红 uHighlight、归零恢复。"""
    m = _collide_robot(tmp_path)
    html_text = web_preview.write_web_preview(m, tmp_path).read_text(encoding="utf-8")

    # 校验离线单文件与新增自碰撞控件 HTML（#chk-self-coll 默认不带 checked，#self-coll-status 默认隐藏）
    assert "http://" not in html_text.lower() and "https://" not in html_text.lower()
    assert '<input type="checkbox" id="chk-self-coll">' in html_text
    assert "自碰撞检测" in html_text
    assert 'id="self-coll-status"' in html_text

    payload, js_code = _extract_inline_scripts(html_text)
    driver = tmp_path / "run_collide_vm.js"
    driver.write_text(
        "const fs = require('fs');\n"
        "const vm = require('vm');\n"
        "const d = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "(async () => {\n"
        "  const els = {}, drawRecords = [];\n"
        "  let curHi = [0, 0, 0, 0], curColor = [0, 0, 0, 0];\n"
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
        "      scrollIntoView(){}, focus(){}, select(){},\n"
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
        "    uniform4fv(loc, val){\n"
        "      if (loc && loc.n === 'uHighlight') curHi = [val[0], val[1], val[2], val[3]];\n"
        "      if (loc && loc.n === 'uColor') curColor = [val[0], val[1], val[2], val[3]];\n"
        "    },\n"
        "    enableVertexAttribArray(){}, disableVertexAttribArray(){}, vertexAttribPointer(){}, vertexAttrib3f(){},\n"
        "    viewport(){}, clearColor(){}, clear(){}, enable(){}, disable(){}, depthFunc(){}, depthMask(){}, blendFunc(){}, cullFace(){},\n"
        "    drawElements(mode){ if (mode === 4) drawRecords.push({ hi: curHi.slice(), col: curColor.slice() }); },\n"
        "    drawArrays(){},\n"
        "  };\n"
        "  const canvas = makeEl('canvas');\n"
        "  canvas.getContext = kind => kind === 'webgl2' ? gl : null;\n"
        "  els['gl'] = canvas;\n"
        "  els['furdf-payload'] = { textContent: JSON.stringify(d.payload) };\n"
        "  els['show-coll'] = Object.assign(makeEl('input'), { checked: false });\n"
        "  els['show-marks'] = Object.assign(makeEl('input'), { checked: false });\n"
        "  els['chk-compass'] = Object.assign(makeEl('input'), { checked: true });\n"
        "  els['chk-self-coll'] = Object.assign(makeEl('input'), { checked: false });\n"
        "  els['self-coll-status'] = Object.assign(makeEl('div'), { style: { display: 'none' } });\n"
        "  let rafCb = null;\n"
        "  const sandbox = {\n"
        "    document: { title: '', getElementById(id){ return els[id] || (els[id] = makeEl('div')); }, createElement: makeEl },\n"
        "    window: { devicePixelRatio: 1, addEventListener(){}, requestAnimationFrame(cb){ rafCb = cb; } },\n"
        "    DecompressionStream: globalThis.DecompressionStream, Response: globalThis.Response, Blob: globalThis.Blob, atob: globalThis.atob,\n"
        "    Float32Array, Uint16Array, Uint32Array, Uint8Array, Int8Array, Math, Promise, JSON, Error, Array, Object, Number, String,\n"
        "    parseFloat, isFinite,\n"
        "  };\n"
        "  vm.runInNewContext(d.js_code, sandbox);\n"
        "  await new Promise(r => setTimeout(r, 40));\n"
        "  drawRecords.length = 0;\n"
        "  if (rafCb) rafCb();\n"
        "  const initDisplay = els['self-coll-status'].style.display;\n"
        "  const initHighlights = drawRecords.filter(r => r.hi[3] > 0).length;\n"
        "\n"
        "  // 1) 勾选 #chk-self-coll（安全默认姿态 safe_home）\n"
        "  els['chk-self-coll'].checked = true;\n"
        "  els['chk-self-coll'].dispatch('change', {});\n"
        "  drawRecords.length = 0;\n"
        "  if (rafCb) rafCb();\n"
        "  const safeDisplay = els['self-coll-status'].style.display;\n"
        "  const safeText = els['self-coll-status'].textContent;\n"
        "  const safeOkClass = els['self-coll-status'].classList.has('ok');\n"
        "  const safeCrimsonCount = drawRecords.filter(r => r.hi[0] > 0.9 && r.hi[1] < 0.3 && r.hi[3] > 0.7).length;\n"
        "\n"
        "  // 2) 找到 j_elbow 滑块并拖动到 76° (~1.326 rad)，使 arm_link 穿入 base_link\n"
        "  const elbowRow = els['joints'].children.find(row => row.children[0].children[0].textContent === 'j_elbow');\n"
        "  const elbowRange = elbowRow.children[1].children[0];\n"
        "  elbowRange.value = '76';\n"
        "  elbowRange.dispatch('input', {});\n"
        "  drawRecords.length = 0;\n"
        "  if (rafCb) rafCb();\n"
        "  const hitText = els['self-coll-status'].textContent;\n"
        "  const hitClass = els['self-coll-status'].classList.has('hit');\n"
        "  const crimsonDraws = drawRecords.filter(r => Math.abs(r.hi[0] - 1.0) < 1e-5 && Math.abs(r.hi[1] - 0.2) < 1e-5 && Math.abs(r.hi[2] - 0.2) < 1e-5 && Math.abs(r.hi[3] - 0.78) < 1e-5);\n"
        "  const unlitDraws = drawRecords.filter(r => r.hi[3] === 0);\n"
        "\n"
        "  // 2b) 碰撞状态下单击选中非碰撞 link (shoulder_link) -> 同时出现琥珀色选中高亮与绯红碰撞高亮；\n"
        "  //     单击选中碰撞 link (base_link) -> 该 link 升级为高亮绯红 [1.0, 0.18, 0.18, 0.96]\n"
        "  els['reset'].dispatch('click', {});\n"
        "  if (rafCb) rafCb();\n"
        "  let pickedShoulder = false, pickedBase = false;\n"
        "  for (let py = 80; py <= 520 && (!pickedShoulder || !pickedBase); py += 18) {\n"
        "    for (let px = 180; px <= 620 && (!pickedShoulder || !pickedBase); px += 18) {\n"
        "      canvas.dispatch('pointerdown', { clientX: px, clientY: py, button: 0, shiftKey: false, pointerId: 3 });\n"
        "      canvas.dispatch('pointerup', { clientX: px, clientY: py, button: 0 });\n"
        "      const nm = (els['link-inspector'] && els['link-inspector'].style.display === 'block' && els['insp-name']) ? els['insp-name'].textContent : '';\n"
        "      if (!pickedShoulder && nm === 'shoulder_link') {\n"
        "        pickedShoulder = true;\n"
        "        drawRecords.length = 0; if (rafCb) rafCb();\n"
        "        var hasAmberWhenOtherCollides = drawRecords.some(r => Math.abs(r.hi[0] - 1.0) < 1e-5 && Math.abs(r.hi[1] - 0.72) < 1e-5 && Math.abs(r.hi[3] - 1.0) < 1e-5);\n"
        "        var stillHasCrimson = drawRecords.filter(r => Math.abs(r.hi[1] - 0.2) < 1e-5 && Math.abs(r.hi[3] - 0.78) < 1e-5).length === 2;\n"
        "      }\n"
        "      if (!pickedBase && (nm === 'base_link' || nm === 'arm_link')) {\n"
        "        pickedBase = true;\n"
        "        drawRecords.length = 0; if (rafCb) rafCb();\n"
        "        var hasBrightCrimsonSelected = drawRecords.some(r => Math.abs(r.hi[0] - 1.0) < 1e-5 && Math.abs(r.hi[1] - 0.18) < 1e-5 && Math.abs(r.hi[3] - 0.96) < 1e-5);\n"
        "      }\n"
        "    }\n"
        "  }\n"
        "  els['inspector-close'].dispatch('click', {});\n"
        "\n"
        "  // 3) 把滑块拖回 0° 安全位置 -> 立即恢复绿色无自碰撞且清除绯红高亮\n"
        "  elbowRange.value = '0';\n"
        "  elbowRange.dispatch('input', {});\n"
        "  drawRecords.length = 0;\n"
        "  if (rafCb) rafCb();\n"
        "  const clearedText = els['self-coll-status'].textContent;\n"
        "  const clearedOkClass = els['self-coll-status'].classList.has('ok');\n"
        "  const clearedCrimsonCount = drawRecords.filter(r => r.hi[3] > 0).length;\n"
        "\n"
        "  // 4) 点击预设碰撞姿势 crash_fold 亦应自动触发自碰撞报警，随后取消勾选 #chk-self-coll 隐藏状态条\n"
        "  const crashBtn = els['poses'].children.find(b => b.textContent.includes('crash_fold'));\n"
        "  crashBtn.dispatch('click', {});\n"
        "  const presetHitText = els['self-coll-status'].textContent;\n"
        "  els['chk-self-coll'].checked = false;\n"
        "  els['chk-self-coll'].dispatch('change', {});\n"
        "  drawRecords.length = 0;\n"
        "  if (rafCb) rafCb();\n"
        "  const offDisplay = els['self-coll-status'].style.display;\n"
        "  const offCrimsonCount = drawRecords.filter(r => r.hi[3] > 0).length;\n"
        "\n"
        "  process.stdout.write(JSON.stringify({\n"
        "    initDisplay, initHighlights,\n"
        "    safeDisplay, safeText, safeOkClass, safeCrimsonCount,\n"
        "    hitText, hitClass, crimsonDrawCount: crimsonDraws.length, unlitDrawCount: unlitDraws.length,\n"
        "    pickedShoulder, hasAmberWhenOtherCollides: !!hasAmberWhenOtherCollides, stillHasCrimson: !!stillHasCrimson,\n"
        "    pickedBase, hasBrightCrimsonSelected: !!hasBrightCrimsonSelected,\n"
        "    clearedText, clearedOkClass, clearedCrimsonCount,\n"
        "    presetHitText, offDisplay, offCrimsonCount,\n"
        "  }));\n"
        "})().catch(e => { console.error(e); process.exit(1); });\n",
        encoding="utf-8",
    )
    in_p = tmp_path / "collide_vm_in.json"
    in_p.write_text(json.dumps({"payload": payload, "js_code": js_code}), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_p)], capture_output=True, text=True, encoding="utf-8", check=True)
    res = json.loads(proc.stdout)

    assert res["initDisplay"] == "none"
    assert res["initHighlights"] == 0

    assert res["safeDisplay"] == "block"
    assert res["safeText"] == "✓ 当前姿态无自碰撞"
    assert res["safeOkClass"] is True
    assert res["safeCrimsonCount"] == 0

    assert res["hitClass"] is True
    assert res["hitText"] == "⚠️ 自碰撞 (1 对): arm_link ↔ base_link"
    # arm_link 和 base_link 两个碰撞连杆必须收到精确的绯红 uHighlight [1.0, 0.2, 0.2, 0.78]，其余连杆保持 [0,0,0,0]
    assert res["crimsonDrawCount"] == 2
    assert res["unlitDrawCount"] >= 4
    assert res["pickedShoulder"] is True and res["hasAmberWhenOtherCollides"] is True and res["stillHasCrimson"] is True
    assert res["pickedBase"] is True and res["hasBrightCrimsonSelected"] is True

    assert res["clearedText"] == "✓ 当前姿态无自碰撞"
    assert res["clearedOkClass"] is True
    assert res["clearedCrimsonCount"] == 0

    assert res["presetHitText"] == "⚠️ 自碰撞 (1 对): arm_link ↔ base_link"
    assert res["offDisplay"] == "none"
    assert res["offCrimsonCount"] == 0


def test_real_so101_arm_until_urdf_visual_fallback_self_collision_in_node(tmp_path):
    """在真实 SO-101 机械臂 (--until urdf, 39.8 万面简化预览且无 CoACD 碰撞块) 上验证自碰撞检测准确性与实时性能。"""
    from unit.test_web_preview import _populate_so101_daes_from_reference

    arm_dir = REPO / "examples" / "arm"
    work = tmp_path / "so101_col"
    work.mkdir()
    shutil.copy2(arm_dir / "arm.toml", work / "arm.toml")
    (work / "cache").mkdir()
    shutil.copy2(arm_dir / "structure.json", work / "cache" / "structure.json")
    assert cli.main(["build", "--config", str(work / "arm.toml"), "--until", "urdf"]) == 0

    m = load_model(work / "cache" / "build" / "model.json")
    _populate_so101_daes_from_reference(m, work)
    html_text = web_preview.write_web_preview(m, work).read_text(encoding="utf-8")
    payload, js_code = _extract_inline_scripts(html_text)

    fk_js = _extract_js_section(js_code, "FK")
    inf_js = _extract_js_section(js_code, "INFLATE")
    dec_js = _extract_js_section(js_code, "MESHDEC")
    col_js = _extract_js_section(js_code, "COLLIDE")

    driver = tmp_path / "so101_collide.js"
    driver.write_text(
        fk_js + "\n" + inf_js + "\n" + dec_js + "\n" + col_js + "\n"
        "const fs = require('fs');\n"
        "const P = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "const raw = Inflate.inflate(Inflate.fromBase64(P.blob.data));\n"
        "const bin = raw.byteOffset % 4 ? raw.slice() : raw;\n"
        "SelfCollide.prepareLinks(P.links, bin);\n"
        "const excl = SelfCollide.buildExcludeSet(P.collision_excludes, P.joints);\n"
        "const rest = SelfCollide.computeRestSet(P.links, FK.forward(P, {}).frames, excl);\n"
        "const safeRes = SelfCollide.detect(P.links, FK.forward(P, { shoulder_lift: -0.3, elbow_flex: 0.4 }).frames, excl, rest);\n"
        "// 机械臂大幅回折将腕部/夹爪压进底座或上臂\n"
        "const t0 = Date.now();\n"
        "let hitRes = null;\n"
        "for (const qTest of [\n"
        "  { shoulder_lift: 1.55, elbow_flex: 1.55, wrist_flex: 1.4 },\n"
        "  { shoulder_lift: -1.65, elbow_flex: 2.8, wrist_flex: 1.5 },\n"
        "  { shoulder_lift: 1.2, elbow_flex: -2.6, wrist_flex: -1.4 },\n"
        "  { elbow_flex: 2.95, wrist_flex: 1.65 },\n"
        "]) {\n"
        "  const r = SelfCollide.detect(P.links, FK.forward(P, qTest).frames, excl, rest);\n"
        "  if (r.pairs.length > 0) { hitRes = r; break; }\n"
        "}\n"
        "const elapsedMs = Date.now() - t0;\n"
        "process.stdout.write(JSON.stringify({\n"
        "  allProxied: P.links.every(L => L.colProxy && L.colProxy.shapes.length >= 1),\n"
        "  safePairs: safeRes.pairs,\n"
        "  hitPairs: hitRes ? hitRes.pairs : [],\n"
        "  elapsedMs,\n"
        "}));\n",
        encoding="utf-8",
    )
    in_p = tmp_path / "so101_col_in.json"
    in_p.write_text(json.dumps(payload), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_p)], capture_output=True, text=True, encoding="utf-8", check=True)
    res = json.loads(proc.stdout)

    assert res["allProxied"] is True
    assert res["safePairs"] == []
    assert len(res["hitPairs"]) >= 1
    assert res["elapsedMs"] < 200

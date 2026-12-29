"""1.0.0 网页 3D 检查工作台交互式关节限位锁定与 TOML 补丁导出（<robot>_preview.html）单元测试：
1. 模块行数守卫、纯标准库零导入叶子约束与代码卫生检查；
2. LimitTuner 纯 JS 数学与语法验证：revolute / prismatic / continuous 三类关节锁定、lower > upper 与 upper < lower 自动同步推拉、未修改时导出当前有限位关节、显式非占位 effort/velocity 保留；
3. Node.js VM 全量 DOM 交互：滑块拖动 -> 设为下限 / 设为上限 -> 实时范围徽标高亮 -> 滑块物理夹紧阻挡 -> 数值框越界触发自动上推提示 -> ↺ 一键恢复原范围 -> 复制限位 TOML 剪贴板与无剪贴板回退；
4. 真实 Furdf 配置端到端回写校验：Node VM 生成的 limit = { ... }（含 continuous 转 revolute）原样拼回 robot.toml 后通过 cli.main(["check", ...]) == 0 且 BuildPlan 限位精确生效。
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

from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import cli, meshplan, model, web_preview, web_preview_col_js, web_preview_js, web_preview_tpl
from furdf.core.diag import Diagnostics
from furdf.core.kinds.grounds import GroundSpec
from furdf.core.kinds.joint_types import Limit, Mimic
from furdf.core.meshfmt import DaeWriter
from furdf.core.model import BuildPlan, ClaimReport, Inertial, JointModel, LinkModel, MeshRef, MotorUse, PoseModel, RobotModel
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

OWNED_CEILINGS = (
    ("Furdf/furdf/core/web_preview.py", 930),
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
                   rgba: tuple[float, float, float, float] = (0.30, 0.56, 0.86, 1.0)) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    hx, hy, hz = size_mm[0] * 0.5, size_mm[1] * 0.5, size_mm[2] * 0.5
    fr = Frame.from_xyz_rpy(center_mm, (0.0, 0.0, 0.0))
    verts = [fr.point((sx, sy, sz)) for sx in (-hx, hx) for sy in (-hy, hy) for sz in (-hz, hz)]
    norms = [fr.direction(n) for n in BOX_NORMS]
    tris = []
    for ni, (a, b, c, d) in enumerate(BOX_FACES):
        tris.extend((((a, ni), (b, ni), (c, ni)), ((a, ni), (c, ni), (d, ni))))
    with DaeWriter(path, rgba, 0.001) as w:
        w.add(verts, norms, tris, rgba=rgba)
        w.close()


def _limits_robot(out_dir: Path) -> RobotModel:
    """构造同时包含 revolute（占位与显式 effort/velocity 与电机驱动）、prismatic、continuous、mimic 与 fixed 的测试机器人。"""
    meshes_dir = out_dir / "meshes"
    f_base = Frame.from_xyz_rpy((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    f_turret = Frame.from_xyz_rpy((0.0, 0.0, 80.0), (0.0, 0.0, 0.0))
    f_elbow = Frame.from_xyz_rpy((100.0, 0.0, 140.0), (0.0, 0.0, 0.0))
    f_wrist = Frame.from_xyz_rpy((200.0, 0.0, 140.0), (0.0, 0.0, 0.0))
    f_slide = Frame.from_xyz_rpy((240.0, 0.0, 140.0), (0.0, 0.0, 0.0))
    f_motor_arm = Frame.from_xyz_rpy((0.0, 90.0, 80.0), (0.0, 0.0, 0.0))
    f_jaw = Frame.from_xyz_rpy((260.0, 20.0, 140.0), (0.0, 0.0, 0.0))
    f_tip = Frame.from_xyz_rpy((280.0, 0.0, 140.0), (0.0, 0.0, 0.0))

    for name, ctr in (("base_link", f_base.origin), ("turret_link", f_turret.origin), ("elbow_link", f_elbow.origin),
                      ("wrist_link", f_wrist.origin), ("slide_link", f_slide.origin), ("motor_link", f_motor_arm.origin),
                      ("jaw_link", f_jaw.origin)):
        _write_box_dae(meshes_dir / f"{name}.dae", (50.0, 40.0, 30.0), ctr)

    links = [
        LinkModel("base_link", f_base, None, False, None),
        LinkModel("turret_link", f_turret, None, False, None),
        LinkModel("elbow_link", f_elbow, None, False, None),
        LinkModel("wrist_link", f_wrist, None, False, None),
        LinkModel("slide_link", f_slide, None, False, None),
        LinkModel("motor_link", f_motor_arm, None, False, None),
        LinkModel("jaw_link", f_jaw, None, False, None),
        LinkModel("tip_frame", f_tip, None, True, None, collision=False),
    ]
    meshplan.assign_colors(links)

    motor_use = MotorUse("sts3215", "verified", 2.94, 5.45, "motor", "motor", 0.001, "https://example.com", None)
    joints = [
        # 1) continuous 连续转动关节（初始无限位，滑块 -180°..+180°）
        JointModel("turret_yaw", "continuous", "base_link", "turret_link", f_turret.express_in(f_base), (0.0, 0.0, 1.0),
                   None, None, 0.0, False, {}),
        # 2) revolute 占位 effort/velocity 转动关节（导出简洁 lower_deg / upper_deg）
        JointModel("elbow", "revolute", "turret_link", "elbow_link", f_elbow.express_in(f_turret), (0.0, 1.0, 0.0),
                   Limit(math.radians(-90.0), math.radians(90.0), 100.0, math.pi, True), None, 0.0, False, {}),
        # 3) revolute 显式非占位 effort/velocity 转动关节（导出时保留 effort 与 velocity_deg_s）
        JointModel("wrist_pitch", "revolute", "elbow_link", "wrist_link", f_wrist.express_in(f_elbow), (0.0, 1.0, 0.0),
                   Limit(math.radians(-80.0), math.radians(80.0), 15.0, math.radians(180.0), False), None, 0.0, False, {}),
        # 4) prismatic 滑动关节（占位 effort/velocity，内部单位 mm -> payload 米 -> UI/TOML mm）
        JointModel("slide_z", "prismatic", "wrist_link", "slide_link", f_slide.express_in(f_wrist), (0.0, 0.0, 1.0),
                   Limit(-30.0, 60.0, 100.0, 1000.0, True), None, 0.0, False, {}),
        # 5) revolute 带 motor 的关节（effort/velocity 来自 motor，导出 limit 不冗余展开 effort/velocity）
        JointModel("servo_pan", "revolute", "base_link", "motor_link", f_motor_arm.express_in(f_base), (0.0, 0.0, 1.0),
                   Limit(math.radians(-100.0), math.radians(100.0), 2.94, 5.45, False), None, 0.0, False, {}, motor=motor_use),
        # 6) mimic 从动关节与 fixed 固定关节（不应出现独立限位调参按钮或出现在导出 TOML 中）
        JointModel("jaw_follow", "revolute", "slide_link", "jaw_link", f_jaw.express_in(f_slide), (0.0, 0.0, 1.0),
                   Limit(-0.8, 0.8, 5.0, 2.0, False), Mimic("elbow", -0.5, 0.0), 0.0, False, {}),
        JointModel("tip_fixed", "fixed", "slide_link", "tip_frame", f_tip.express_in(f_slide), None, None, None, 0.0, False, {}),
    ]
    meshed = [k.name for k in links if not k.frame_only]
    meshes = {n: [REF] for n in meshed}
    inertials = {n: Inertial(0.35, (0.0, 0.0, 0.0), (100.0, 100.0, 100.0, 0.0, 0.0, 0.0)) for n in meshed}
    claims = ClaimReport({n: 1 for n in meshed}, [], [], [], [], [])
    poses = [PoseModel("home", default=True, joints={"elbow": 0.0, "wrist_pitch": 0.0, "slide_z": 0.0, "servo_pan": 0.0})]
    plan = BuildPlan(
        "limit_bot", (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.1, "relative", "base_link", False,
        GroundSpec("lowest_point", (), None), links, joints, meshes, claims, [], Diagnostics(),
        inertials=inertials, collision=True, visual_colors="cad", poses=poses,
    )
    return RobotModel(plan, 0.0, links, joints, "base_link")


def _splice_limit_patches_into_toml(toml_text: str, patch_text: str) -> str:
    """按 # [[joint]] name = "<jname>" 补丁块把新 type / limit 行写回真实 robot.toml 对应 [[joint]] 段。"""
    pattern = re.compile(
        r'^#\s*\[\[joint\]\]\s*name\s*=\s*"([^"]+)"[^\n]*\n((?:^(?!#\s*\[\[joint\]\]).+\n?)+)',
        re.M,
    )
    matches = list(pattern.finditer(patch_text))
    assert matches, f"未在导出的限位补丁里解析到任何关节块：\n{patch_text}"

    blocks = re.split(r"(?=^\[\[joint\]\]\s*$)", toml_text, flags=re.M)
    for m in matches:
        jname = m.group(1)
        body_lines = [ln.strip() for ln in m.group(2).strip().splitlines() if ln.strip() and not ln.strip().startswith("#")]
        new_type = next((ln for ln in body_lines if ln.startswith("type ")), None)
        new_limit = next((ln for ln in body_lines if ln.startswith("limit ")), None)
        assert new_limit is not None, f"{jname} 缺少 limit = {{ ... }} 行"

        replaced = False
        for idx, blk in enumerate(blocks):
            if not blk.startswith("[[joint]]"):
                continue
            if re.search(rf'^name\s*=\s*"{re.escape(jname)}"\s*$', blk, re.M) is None:
                continue
            if new_type is not None:
                blk, n_t = re.subn(r'^type\s*=\s*"[^"]*"\s*$', new_type, blk, count=1, flags=re.M)
                assert n_t == 1
            if re.search(r"^limit\s*=", blk, re.M):
                blk, n_l = re.subn(r"^limit\s*=.*$", new_limit, blk, count=1, flags=re.M)
                assert n_l == 1
            else:
                blk = blk.rstrip("\n") + "\n" + new_limit + "\n"
            blocks[idx] = blk
            replaced = True
            break
        assert replaced, f"在 TOML 配置中找不到 [[joint]] name = {jname!r}"
    return "".join(blocks)


def test_module_ceilings_leaf_imports_offline_html_and_hygiene(tmp_path):
    for rel, ceiling in OWNED_CEILINGS:
        p = REPO / rel
        assert p.is_file(), rel
        txt = p.read_text(encoding="utf-8")
        n_lines = len(txt.splitlines())
        assert n_lines <= ceiling, f"{rel} 行数 {n_lines} 超过上限 {ceiling}"
        assert _check_formatting(p) == [], rel
        assert strings_pointing_outside(p) == [], rel
        assert mac_paths(p) == [], rel
        assert calls_without_encoding(p) == [], rel
        assert private_words(txt) == [], rel
        assert sensor_words(txt) == [], rel

    this_test = Path(__file__).resolve()
    this_txt = this_test.read_text(encoding="utf-8")
    assert _check_formatting(this_test) == []
    assert calls_without_encoding(this_test) == []
    assert private_words(this_txt) == []
    assert sensor_words(this_txt) == []

    assert all_imports(REPO / "Furdf/furdf/core/web_preview_col_js.py") == set()
    js_imports = all_imports(REPO / "Furdf/furdf/core/web_preview_js.py")
    assert all(m.split(".")[0] in STDLIB for m in js_imports), js_imports
    tpl_imports = imported_modules(REPO / "Furdf/furdf/core/web_preview_tpl.py")
    for m in tpl_imports:
        assert m.split(".")[0] in STDLIB or m in ("furdf.core", "furdf.core.web_preview_js"), m

    assert web_preview_col_js.VIEWER_JS_LIMITS == web_preview_js.VIEWER_JS_LIMITS == web_preview_tpl.VIEWER_JS_LIMITS
    for marker in ("FK", "INFLATE", "MESHDEC", "WORKBENCH", "COLLIDE", "LIMITS"):
        assert f"// ==== {marker}-BEGIN ====" in web_preview._JS
        assert f"// ==== {marker}-END ====" in web_preview._JS

    m = _limits_robot(tmp_path)
    html_text = web_preview.write_web_preview(m, tmp_path).read_text(encoding="utf-8")
    low = html_text.lower()
    assert "http://" not in low and "https://" not in low
    assert "fetch(" not in html_text and "XMLHttpRequest" not in html_text
    assert re.search(r"<script[^>]+src=", low) is None
    assert re.search(r"<link[^>]+href=", low) is None
    for dom_id in ("btn-copy-limits", "limit-toml-box", "limit-toml-preview", "limit-copy-status", "limit-toml-close", "limit-status"):
        assert f'id="{dom_id}"' in html_text, dom_id
    assert "复制限位 TOML" in html_text

    _payload, js_code = _extract_inline_scripts(html_text)
    js_chk = tmp_path / "limits_syntax.js"
    js_chk.write_text(js_code, encoding="utf-8")
    proc = subprocess.run([_node(), "--check", str(js_chk)], capture_output=True, text=True, encoding="utf-8")
    assert proc.returncode == 0, proc.stderr


def test_limit_tuner_pure_js_edge_cases_and_toml_formatting_in_node(tmp_path):
    m = _limits_robot(tmp_path)
    payload = web_preview.build_payload(m, tmp_path)
    lim_js = _extract_js_section(web_preview._JS, "LIMITS")

    driver = tmp_path / "test_limit_tuner.js"
    driver.write_text(
        lim_js + "\n"
        "const fs = require('fs');\n"
        "const P = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "const DEG = 180 / Math.PI;\n"
        "const st = LimitTuner.createState(P.joints);\n"
        "// 0) 初始未修改任何关节时，导出所有现有有限位主动关节（排除 continuous、mimic、fixed）\n"
        "const unmodifiedOut = LimitTuner.formatLimitToml(P.joints, st);\n"
        "const initBadges = {\n"
        "  turret_yaw: LimitTuner.formatBadge(st.turret_yaw),\n"
        "  elbow: LimitTuner.formatBadge(st.elbow),\n"
        "  slide_z: LimitTuner.formatBadge(st.slide_z),\n"
        "  hasMimic: !!st.jaw_follow,\n"
        "  hasFixed: !!st.tip_fixed,\n"
        "};\n"
        "\n"
        "// 1) lower > upper 自动同步上推上限；upper < lower 自动同步下推下限\n"
        "LimitTuner.applyAction(st, 'elbow', 'upper', 20 / DEG);\n"
        "const bumpUp = LimitTuner.applyAction(st, 'elbow', 'lower', 55 / DEG);\n"
        "const bumpUpSnap = { lo: st.elbow.lower * DEG, hi: st.elbow.upper * DEG, badge: LimitTuner.formatBadge(st.elbow), note: bumpUp.note, bumped: bumpUp.bumped };\n"
        "const pullDown = LimitTuner.applyAction(st, 'elbow', 'upper', -35 / DEG);\n"
        "const pullDownSnap = { lo: st.elbow.lower * DEG, hi: st.elbow.upper * DEG, badge: LimitTuner.formatBadge(st.elbow), note: pullDown.note, bumped: pullDown.bumped };\n"
        "LimitTuner.applyAction(st, 'elbow', 'reset', 0);\n"
        "const afterResetElbow = { mod: st.elbow.modified, badge: LimitTuner.formatBadge(st.elbow) };\n"
        "\n"
        "// 2) continuous 单边锁定上限（下限自动补 -180°）-> 重置恢复 continuous -> 双边锁定 [-120°, +120°]\n"
        "LimitTuner.applyAction(st, 'turret_yaw', 'upper', 95 / DEG);\n"
        "const contUpperOnly = { type: st.turret_yaw.type, conv: st.turret_yaw.converted, badge: LimitTuner.formatBadge(st.turret_yaw) };\n"
        "LimitTuner.applyAction(st, 'turret_yaw', 'reset', 0);\n"
        "const contReset = { type: st.turret_yaw.type, locked: st.turret_yaw.locked, conv: st.turret_yaw.converted, badge: LimitTuner.formatBadge(st.turret_yaw) };\n"
        "LimitTuner.applyAction(st, 'turret_yaw', 'lower', -120 / DEG);\n"
        "LimitTuner.applyAction(st, 'turret_yaw', 'upper', 120 / DEG);\n"
        "\n"
        "// 3) 同时锁定 revolute（占位 / 显式 effort+velocity / motor）与 prismatic（m -> mm）\n"
        "LimitTuner.applyAction(st, 'elbow', 'lower', -45 / DEG);\n"
        "LimitTuner.applyAction(st, 'elbow', 'upper', 90 / DEG);\n"
        "LimitTuner.applyAction(st, 'wrist_pitch', 'lower', -30 / DEG);\n"
        "LimitTuner.applyAction(st, 'wrist_pitch', 'upper', 60 / DEG);\n"
        "LimitTuner.applyAction(st, 'slide_z', 'lower', -0.010);\n"
        "LimitTuner.applyAction(st, 'slide_z', 'upper', 0.0355);\n"
        "LimitTuner.applyAction(st, 'servo_pan', 'lower', -50 / DEG);\n"
        "const modOut = LimitTuner.formatLimitToml(P.joints, st);\n"
        "process.stdout.write(JSON.stringify({ unmodifiedOut, initBadges, bumpUpSnap, pullDownSnap, afterResetElbow, contUpperOnly, contReset, modOut }));\n",
        encoding="utf-8",
    )
    in_p = tmp_path / "lt_in.json"
    in_p.write_text(json.dumps(payload), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_p)], capture_output=True, text=True, encoding="utf-8", check=True)
    res = json.loads(proc.stdout)

    assert res["initBadges"] == {
        "turret_yaw": "无上下限 (continuous)",
        "elbow": "[-90.0°, +90.0°]",
        "slide_z": "[-30.0 mm, 60.0 mm]",
        "hasMimic": False,
        "hasFixed": False,
    }
    assert res["unmodifiedOut"]["modifiedCount"] == 0
    assert res["unmodifiedOut"]["totalCount"] == 4
    assert "当前未修改限位" in res["unmodifiedOut"]["toml"]
    assert "turret_yaw" not in res["unmodifiedOut"]["toml"]

    assert res["bumpUpSnap"]["lo"] == pytest.approx(55.0)
    assert res["bumpUpSnap"]["hi"] == pytest.approx(55.0)
    assert res["bumpUpSnap"]["badge"] == "[+55.0°, +55.0°]"
    assert res["bumpUpSnap"]["bumped"] == "upper"
    assert "同步上推上限" in res["bumpUpSnap"]["note"]

    assert res["pullDownSnap"]["lo"] == pytest.approx(-35.0)
    assert res["pullDownSnap"]["hi"] == pytest.approx(-35.0)
    assert res["pullDownSnap"]["badge"] == "[-35.0°, -35.0°]"
    assert res["pullDownSnap"]["bumped"] == "lower"
    assert "同步下推下限" in res["pullDownSnap"]["note"]

    assert res["afterResetElbow"] == {"mod": False, "badge": "[-90.0°, +90.0°]"}
    assert res["contUpperOnly"] == {"type": "revolute", "conv": True, "badge": "[-180.0°, +95.0°]"}
    assert res["contReset"] == {"type": "continuous", "locked": False, "conv": False, "badge": "无上下限 (continuous)"}

    mod_toml = res["modOut"]["toml"]
    assert res["modOut"]["modifiedCount"] == 5
    assert '# [[joint]] name = "turret_yaw"（原 continuous 改为有限位 revolute）\ntype = "revolute"\nlimit = { lower_deg = -120.0, upper_deg = 120.0 }' in mod_toml
    assert '# [[joint]] name = "elbow"\nlimit = { lower_deg = -45.0, upper_deg = 90.0 }' in mod_toml
    assert '# [[joint]] name = "wrist_pitch"\nlimit = { lower_deg = -30.0, upper_deg = 60.0, effort = 15, velocity_deg_s = 180 }' in mod_toml
    assert '# [[joint]] name = "slide_z"\nlimit = { lower_mm = -10.0, upper_mm = 35.5 }' in mod_toml
    # motor 驱动的 servo_pan 不应冗余展开 effort/velocity
    assert '# [[joint]] name = "servo_pan"\nlimit = { lower_deg = -50.0, upper_deg = 100.0 }' in mod_toml


def test_full_node_vm_dom_slider_locking_clamping_reset_and_clipboard_fallback(tmp_path):
    """在 Node VM 中模拟真实浏览器 DOM 交互：三类关节拖动锁限位、滑块夹紧、越界上推、↺ 重置、剪贴板成功与 file:// 无剪贴板回退。"""
    m = _limits_robot(tmp_path)
    html_text = web_preview.write_web_preview(m, tmp_path).read_text(encoding="utf-8")
    payload, js_code = _extract_inline_scripts(html_text)

    driver = tmp_path / "run_limits_vm.js"
    driver.write_text(
        "const fs = require('fs');\n"
        "const vm = require('vm');\n"
        "const d = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "async function runViewer(withClipboard) {\n"
        "  const els = {};\n"
        "  let clipboardWritten = null;\n"
        "  function makeEl(tag) {\n"
        "    const listeners = {}, classes = new Set(), attrs = {};\n"
        "    return {\n"
        "      tagName: tag, id: '', textContent: '', value: '', style: {}, children: [], disabled: false, checked: true,\n"
        "      clientWidth: 800, clientHeight: 600, width: 800, height: 600, offsetWidth: 90, offsetHeight: 32,\n"
        "      setAttribute(k, v){ attrs[k] = String(v); if (k === 'id') this.id = String(v); },\n"
        "      getAttribute(k){ return attrs[k]; },\n"
        "      classList: {\n"
        "        add(c){ classes.add(c); },\n"
        "        remove(c){ classes.delete(c); },\n"
        "        toggle(c, on){ if (on === undefined) { classes.has(c) ? classes.delete(c) : classes.add(c); } else { on ? classes.add(c) : classes.delete(c); } },\n"
        "        has(c){ return classes.has(c); },\n"
        "      },\n"
        "      appendChild(c){ this.children.push(c); if (c && c.id) els[c.id] = c; return c; },\n"
        "      addEventListener(ev, fn){ (listeners[ev] = listeners[ev] || []).push(fn); },\n"
        "      dispatch(ev, obj){ (listeners[ev] || []).forEach(fn => fn(Object.assign({ preventDefault(){} }, obj))); },\n"
        "      getBoundingClientRect(){ return { left: 0, top: 0, width: 800, height: 600 }; },\n"
        "      scrollIntoView(){}, focus(){}, select(){},\n"
        "      attrs, classes,\n"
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
        "    uniformMatrix4fv(){}, uniformMatrix3fv(){}, uniform3fv(){}, uniform4fv(){},\n"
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
        "  els['chk-self-coll'] = Object.assign(makeEl('input'), { checked: false });\n"
        "  els['pose-toml-box'] = Object.assign(makeEl('div'), { style: { display: 'none' } });\n"
        "  els['limit-toml-box'] = Object.assign(makeEl('div'), { style: { display: 'none' } });\n"
        "  let rafCb = null;\n"
        "  const win = { devicePixelRatio: 1, addEventListener(){}, requestAnimationFrame(cb){ rafCb = cb; } };\n"
        "  const nav = withClipboard ? { clipboard: { writeText(txt){ clipboardWritten = txt; return Promise.resolve(); } } } : {};\n"
        "  const sandbox = {\n"
        "    document: { title: '', getElementById(id){ return els[id] || (els[id] = makeEl('div')); }, createElement: makeEl },\n"
        "    window: win, navigator: nav,\n"
        "    DecompressionStream: globalThis.DecompressionStream, Response: globalThis.Response, Blob: globalThis.Blob, atob: globalThis.atob,\n"
        "    Float32Array, Uint16Array, Uint32Array, Uint8Array, Int8Array, Math, Promise, JSON, Error, Array, Object, Number, String,\n"
        "    parseFloat, isFinite,\n"
        "  };\n"
        "  vm.runInNewContext(d.js_code, sandbox);\n"
        "  await new Promise(r => setTimeout(r, 35));\n"
        "  if (rafCb) rafCb();\n"
        "  function rowOf(jn) { return els['joints'].children.find(r => r.children[0].children[0].textContent === jn); }\n"
        "  return { els, win, rowOf, getClipboard: () => clipboardWritten };\n"
        "}\n"
        "(async () => {\n"
        "  const v = await runViewer(true);\n"
        "  const { els, win, rowOf } = v;\n"
        "\n"
        "  // 0) 未修改限位前点击 #btn-copy-limits：应正常弹出并复制现有有限位关节 TOML\n"
        "  els['btn-copy-limits'].dispatch('click', {});\n"
        "  await new Promise(r => setTimeout(r, 10));\n"
        "  const initCopyBox = els['limit-toml-box'].style.display;\n"
        "  const initCopyToml = els['limit-toml-preview'].value;\n"
        "  const initClipboard = v.getClipboard();\n"
        "\n"
        "  // 1) Revolute (elbow)：校验 DOM data-* 属性、初始隐藏重置按钮、锁定 [-45°, +60°]、滑块物理阻挡夹紧、越界上推与 ↺ 恢复\n"
        "  const rElbow = rowOf('elbow');\n"
        "  const slElbow = rElbow.children[1].children[0], numElbow = rElbow.children[1].children[1];\n"
        "  const [badgeElbow, btnLoElbow, btnHiElbow, btnRstElbow] = rElbow.children[2].children;\n"
        "  const domAttrsOk = badgeElbow.id === 'lim-badge-1' && badgeElbow.getAttribute('data-lim-badge') === 'elbow'\n"
        "    && btnLoElbow.getAttribute('data-lim-act') === 'lower' && btnLoElbow.getAttribute('data-joint') === 'elbow'\n"
        "    && btnHiElbow.getAttribute('data-lim-act') === 'upper' && btnRstElbow.getAttribute('data-lim-act') === 'reset';\n"
        "  const initRstHidden = btnRstElbow.disabled === true && btnRstElbow.style.display === 'none';\n"
        "\n"
        "  slElbow.value = '-45'; slElbow.dispatch('input', {}); btnLoElbow.dispatch('click', {});\n"
        "  slElbow.value = '60'; slElbow.dispatch('input', {}); btnHiElbow.dispatch('click', {});\n"
        "  const lockedElbowBadge = badgeElbow.textContent;\n"
        "  const lockedElbowMod = badgeElbow.classList.has('mod') && !btnRstElbow.disabled && btnRstElbow.style.display !== 'none';\n"
        "  // 尝试把滑块拖到 85°（超出已锁定上限 60°），必须被物理夹紧在 60.0°！\n"
        "  slElbow.value = '85'; slElbow.dispatch('input', {});\n"
        "  const clampedAtUpper = { rangeMin: slElbow.min, rangeMax: slElbow.max, rangeVal: slElbow.value, numVal: numElbow.value };\n"
        "  // 在数值框输入 75°（高于当前上限 60°）并点击「设为下限」-> 触发自动上推上限提示且绝不出现 lower > upper\n"
        "  numElbow.value = '75'; numElbow.dispatch('change', {}); btnLoElbow.dispatch('click', {});\n"
        "  const bumpedStatus = els['limit-status'].textContent;\n"
        "  const bumpedRange = { min: slElbow.min, max: slElbow.max, badge: badgeElbow.textContent };\n"
        "  // 点击 ↺ 重置：立即恢复原始 [-90, 90] 滑块范围，再次拖到 85° 可自由到达 85.0°！\n"
        "  btnRstElbow.dispatch('click', {});\n"
        "  slElbow.value = '85'; slElbow.dispatch('input', {});\n"
        "  const restoredAfterReset = { min: slElbow.min, max: slElbow.max, numVal: numElbow.value, badge: badgeElbow.textContent, mod: badgeElbow.classList.has('mod'), rstDisabled: btnRstElbow.disabled };\n"
        "  // 重新锁定 elbow 到 [-45.0°, +60.0°]\n"
        "  slElbow.value = '-45'; slElbow.dispatch('input', {}); btnLoElbow.dispatch('click', {});\n"
        "  slElbow.value = '60'; slElbow.dispatch('input', {}); btnHiElbow.dispatch('click', {});\n"
        "\n"
        "  // 2) Prismatic (slide_z)：拖动锁定 [-10.0 mm, 35.5 mm] 并验证夹紧\n"
        "  const rSlide = rowOf('slide_z');\n"
        "  const slSlide = rSlide.children[1].children[0], numSlide = rSlide.children[1].children[1];\n"
        "  const [badgeSlide, btnLoSlide, btnHiSlide] = rSlide.children[2].children;\n"
        "  slSlide.value = '-10'; slSlide.dispatch('input', {}); btnLoSlide.dispatch('click', {});\n"
        "  slSlide.value = '35.5'; slSlide.dispatch('input', {}); btnHiSlide.dispatch('click', {});\n"
        "  slSlide.value = '55'; slSlide.dispatch('input', {});\n"
        "  const slideSnap = { badge: badgeSlide.textContent, clampedNum: numSlide.value, min: slSlide.min, max: slSlide.max };\n"
        "\n"
        "  // 3) Continuous (turret_yaw)：锁定 [-120°, +120°] -> 转为 revolute；验证 ↺ 可恢复 continuous；再通过 window hook 锁定\n"
        "  const rCont = rowOf('turret_yaw');\n"
        "  const jtypeCont = rCont.children[0].children[1], slCont = rCont.children[1].children[0];\n"
        "  const [badgeCont, btnLoCont, btnHiCont, btnRstCont] = rCont.children[2].children;\n"
        "  const contInitBadge = badgeCont.textContent;\n"
        "  slCont.value = '-120'; slCont.dispatch('input', {}); btnLoCont.dispatch('click', {});\n"
        "  const contHalfLocked = { badge: badgeCont.textContent, jtype: jtypeCont.textContent };\n"
        "  btnRstCont.dispatch('click', {});\n"
        "  const contAfterReset = { badge: badgeCont.textContent, jtype: jtypeCont.textContent, min: slCont.min, max: slCont.max };\n"
        "  win.__furdfLockJointLimit('turret_yaw', 'lower', -120 * Math.PI / 180);\n"
        "  win.__furdfLockJointLimit('turret_yaw', 'upper', 120 * Math.PI / 180);\n"
        "\n"
        "  // 面板保持打开时应已实时刷新 #limit-toml-preview，再点击一次 #btn-copy-limits 复制最新补丁\n"
        "  const livePreviewToml = els['limit-toml-preview'].value;\n"
        "  els['btn-copy-limits'].dispatch('click', {});\n"
        "  await new Promise(r => setTimeout(r, 10));\n"
        "  const finalToml = els['limit-toml-preview'].value;\n"
        "  const hookToml = win.__furdfBuildLimitToml();\n"
        "  const finalClipboard = v.getClipboard();\n"
        "  const copyStatus = els['limit-copy-status'].textContent;\n"
        "  els['limit-toml-close'].dispatch('click', {});\n"
        "  const closedDisplay = els['limit-toml-box'].style.display;\n"
        "\n"
        "  // 4) 验证与 #btn-copy-pose 的单位与新限位夹紧 100% 一致\n"
        "  els['btn-copy-pose'].dispatch('click', {});\n"
        "  const poseToml = els['pose-toml-text'].value;\n"
        "\n"
        "  // 5) 无 navigator.clipboard 环境（file:// / 无头浏览器回退）\n"
        "  const vNoClip = await runViewer(false);\n"
        "  vNoClip.win.__furdfLockJointLimit('elbow', 'lower', -30 * Math.PI / 180);\n"
        "  vNoClip.els['btn-copy-limits'].dispatch('click', {});\n"
        "  const fallbackSnap = {\n"
        "    boxDisplay: vNoClip.els['limit-toml-box'].style.display,\n"
        "    status: vNoClip.els['limit-copy-status'].textContent,\n"
        "    preview: vNoClip.els['limit-toml-preview'].value,\n"
        "  };\n"
        "\n"
        "  process.stdout.write(JSON.stringify({\n"
        "    initCopyBox, initCopyToml, initClipboard, domAttrsOk, initRstHidden,\n"
        "    lockedElbowBadge, lockedElbowMod, clampedAtUpper, bumpedStatus, bumpedRange, restoredAfterReset,\n"
        "    slideSnap, contInitBadge, contHalfLocked, contAfterReset,\n"
        "    livePreviewToml, finalToml, hookToml, finalClipboard, copyStatus, closedDisplay, poseToml, fallbackSnap,\n"
        "  }));\n"
        "})().catch(e => { console.error(e); process.exit(1); });\n",
        encoding="utf-8",
    )
    in_p = tmp_path / "limits_vm_in.json"
    in_p.write_text(json.dumps({"payload": payload, "js_code": js_code}), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_p)], capture_output=True, text=True, encoding="utf-8", check=True)
    res = json.loads(proc.stdout)

    assert res["initCopyBox"] == "block"
    assert "当前未修改限位" in res["initCopyToml"] and res["initClipboard"] == res["initCopyToml"]
    assert res["domAttrsOk"] is True
    assert res["initRstHidden"] is True

    assert res["lockedElbowBadge"] == "[-45.0°, +60.0°]"
    assert res["lockedElbowMod"] is True
    assert res["clampedAtUpper"] == {"rangeMin": "-45", "rangeMax": "60", "rangeVal": "60", "numVal": "60.0"}
    assert "同步上推上限" in res["bumpedStatus"]
    assert res["bumpedRange"] == {"min": "75", "max": "75", "badge": "[+75.0°, +75.0°]"}
    assert res["restoredAfterReset"] == {
        "min": "-90",
        "max": "90",
        "numVal": "85.0",
        "badge": "[-90.0°, +90.0°]",
        "mod": False,
        "rstDisabled": True,
    }

    assert res["slideSnap"] == {"badge": "[-10.0 mm, 35.5 mm]", "clampedNum": "35.5", "min": "-10", "max": "35.5"}
    assert res["contInitBadge"] == "无上下限 (continuous)"
    assert res["contHalfLocked"] == {"badge": "[-120.0°, +180.0°]", "jtype": "连续→转动"}
    assert res["contAfterReset"] == {"badge": "无上下限 (continuous)", "jtype": "连续转动", "min": "-180", "max": "180"}

    assert res["finalToml"] == res["hookToml"] == res["finalClipboard"] == res["livePreviewToml"]
    assert "已复制" in res["copyStatus"] and "3 个已调关节" in res["copyStatus"]
    assert res["closedDisplay"] == "none"

    parsed_pose = tomllib.loads(res["poseToml"])
    assert parsed_pose["pose"][0]["joints"]["elbow"] == pytest.approx(60.0)
    assert parsed_pose["pose"][0]["joints"]["slide_z"] == pytest.approx(35.5)
    assert parsed_pose["pose"][0]["joints"]["turret_yaw"] == pytest.approx(120.0)

    assert res["fallbackSnap"]["boxDisplay"] == "block"
    assert "请复制下方文本" in res["fallbackSnap"]["status"]
    assert "lower_deg = -30.0" in res["fallbackSnap"]["preview"]


def test_end_to_end_node_vm_limit_patch_spliced_into_real_furdf_toml_passes_cli_check(tmp_path):
    """端到端闭环：真实 Furdf 配置 -> 构建预览 HTML -> Node VM 交互拖动锁定 4 个关节（含 revolute / 显式 effort+velocity / prismatic / continuous 转 revolute）-> 导出 TOML 补丁 -> 拼回 robot.toml -> furdf check 0 错误且 BuildPlan 新限位精确生效。"""
    work = tmp_path / "real_roundtrip"
    work.mkdir()
    sb = SceneBuilder("hybrid_arm")
    sb.place(sb.component("Base", [box((160, 160, 30), center=(0, 0, 15))]), xyz=(0, 0, 0), index=1)
    sb.place(sb.component("Turret", [cyl(30, 50, axis="z")]), xyz=(0, 0, 55), index=1)
    sb.place(sb.component("UpperArm", [cyl(18, 120, axis="y")]), xyz=(0, 0, 110), index=1)
    sb.place(sb.component("ForeArm", [cyl(14, 100, axis="y")]), xyz=(90, 0, 110), index=1)
    sb.place(sb.component("Slider", [box((30, 30, 80))]), xyz=(150, 0, 110), index=1)
    sb.write_cache(work / "cache")

    cfg_path = work / "robot.toml"
    cfg_path.write_text(
        '[robot]\nname = "hybrid_arm"\nfront = "+X"\nup = "+Z"\n\n'
        '[base]\nlink = "base_link"\nground = "lowest_point"\n\n'
        '[[link]]\nname = "base_link"\nparts = ["Base"]\n\n'
        '[[link]]\nname = "turret_link"\nparts = ["Turret"]\n\n'
        '[[link]]\nname = "upper_link"\nparts = ["UpperArm"]\n\n'
        '[[link]]\nname = "fore_link"\nparts = ["ForeArm"]\n\n'
        '[[link]]\nname = "slide_link"\nparts = ["Slider"]\n\n'
        '[[joint]]\nname = "turret_yaw"\ntype = "continuous"\nparent = "base_link"\nchild = "turret_link"\n'
        'axis = { feature = "cylinder", part = "Turret" }\n\n'
        '[[joint]]\nname = "elbow"\ntype = "revolute"\nparent = "turret_link"\nchild = "upper_link"\n'
        'axis = { feature = "cylinder", part = "UpperArm" }\nzero_offset_deg = 10.0\nlimit = { lower_deg = -90, upper_deg = 90 }\n\n'
        '[[joint]]\nname = "wrist_pitch"\ntype = "revolute"\nparent = "upper_link"\nchild = "fore_link"\n'
        'axis = { feature = "cylinder", part = "ForeArm" }\n'
        'limit = { lower_deg = -80, upper_deg = 80, effort = 15, velocity_deg_s = 180 }\n\n'
        '[[joint]]\nname = "slide_z"\ntype = "prismatic"\nparent = "fore_link"\nchild = "slide_link"\n'
        'axis = "+Z"\nlimit = { lower_mm = -40, upper_mm = 60 }\n',
        encoding="utf-8",
    )
    assert cli.main(["check", "--config", str(cfg_path)]) == 0

    plan0 = model.load_plan(work / "cache" / "build" / "plan.json")
    rm0 = RobotModel(plan0, 0.0, plan0.links, plan0.joints, plan0.base_link)
    html_text = web_preview.write_web_preview(rm0, work).read_text(encoding="utf-8")
    payload, js_code = _extract_inline_scripts(html_text)

    driver = tmp_path / "roundtrip_vm.js"
    driver.write_text(
        "const fs = require('fs');\n"
        "const vm = require('vm');\n"
        "const d = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "const els = {};\n"
        "function makeEl(tag) {\n"
        "  const listeners = {}, classes = new Set();\n"
        "  return {\n"
        "    tagName: tag, textContent: '', value: '', style: {}, children: [], disabled: false, checked: true,\n"
        "    clientWidth: 800, clientHeight: 600, width: 800, height: 600,\n"
        "    classList: { add(c){ classes.add(c); }, remove(c){ classes.delete(c); }, toggle(c, on){ on ? classes.add(c) : classes.delete(c); }, has(c){ return classes.has(c); } },\n"
        "    appendChild(c){ this.children.push(c); return c; },\n"
        "    addEventListener(ev, fn){ (listeners[ev] = listeners[ev] || []).push(fn); },\n"
        "    dispatch(ev, obj){ (listeners[ev] || []).forEach(fn => fn(Object.assign({ preventDefault(){} }, obj))); },\n"
        "    getBoundingClientRect(){ return { left: 0, top: 0, width: 800, height: 600 }; },\n"
        "    scrollIntoView(){}, focus(){}, select(){},\n"
        "  };\n"
        "}\n"
        "const canvas = makeEl('canvas'); canvas.getContext = () => null;\n"
        "els['gl'] = canvas;\n"
        "els['furdf-payload'] = { textContent: JSON.stringify(d.payload) };\n"
        "const win = { devicePixelRatio: 1, addEventListener(){}, requestAnimationFrame(){} };\n"
        "vm.runInNewContext(d.js_code, {\n"
        "  document: { title: '', getElementById(id){ return els[id] || (els[id] = makeEl('div')); }, createElement: makeEl },\n"
        "  window: win, navigator: {}, Float32Array, Uint16Array, Uint32Array, Uint8Array, Int8Array,\n"
        "  Math, Promise, JSON, Error, Array, Object, Number, String, parseFloat, isFinite,\n"
        "});\n"
        "function dragAndLock(jname, loVal, hiVal) {\n"
        "  const row = els['joints'].children.find(r => r.children[0].children[0].textContent === jname);\n"
        "  const rng = row.children[1].children[0], [, bLo, bHi] = row.children[2].children;\n"
        "  rng.value = String(loVal); rng.dispatch('input', {}); bLo.dispatch('click', {});\n"
        "  rng.value = String(hiVal); rng.dispatch('input', {}); bHi.dispatch('click', {});\n"
        "}\n"
        "dragAndLock('turret_yaw', -120, 120);\n"
        "dragAndLock('elbow', -45, 65);\n"
        "dragAndLock('wrist_pitch', -30, 50);\n"
        "dragAndLock('slide_z', -10, 35.5);\n"
        "els['btn-copy-limits'].dispatch('click', {});\n"
        "process.stdout.write(JSON.stringify({ patch: els['limit-toml-preview'].value }));\n",
        encoding="utf-8",
    )
    in_p = tmp_path / "rt_in.json"
    in_p.write_text(json.dumps({"payload": payload, "js_code": js_code}), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_p)], capture_output=True, text=True, encoding="utf-8", check=True)
    patch_toml = json.loads(proc.stdout)["patch"]

    patched_cfg = _splice_limit_patches_into_toml(cfg_path.read_text(encoding="utf-8"), patch_toml)
    cfg_path.write_text(patched_cfg, encoding="utf-8")
    assert cli.main(["check", "--config", str(cfg_path)]) == 0

    plan1 = model.load_plan(work / "cache" / "build" / "plan.json")
    assert not plan1.diagnostics.has_errors
    by_j = {j.name: j for j in plan1.joints}

    assert by_j["turret_yaw"].type == "revolute"
    assert by_j["turret_yaw"].limit is not None
    assert by_j["turret_yaw"].limit.lower == pytest.approx(math.radians(-120.0), abs=1e-9)
    assert by_j["turret_yaw"].limit.upper == pytest.approx(math.radians(120.0), abs=1e-9)

    assert by_j["elbow"].limit is not None
    assert by_j["elbow"].limit.lower == pytest.approx(math.radians(-45.0), abs=1e-9)
    assert by_j["elbow"].limit.upper == pytest.approx(math.radians(65.0), abs=1e-9)

    assert by_j["wrist_pitch"].limit is not None
    assert by_j["wrist_pitch"].limit.lower == pytest.approx(math.radians(-30.0), abs=1e-9)
    assert by_j["wrist_pitch"].limit.upper == pytest.approx(math.radians(50.0), abs=1e-9)
    assert by_j["wrist_pitch"].limit.effort == pytest.approx(15.0, abs=1e-9)
    assert by_j["wrist_pitch"].limit.velocity == pytest.approx(math.radians(180.0), abs=1e-9)
    assert by_j["wrist_pitch"].limit.placeholder is False
    assert not any(it.code == "W702" and "wrist_pitch" in it.where for it in plan1.diagnostics.items)

    assert by_j["slide_z"].limit is not None
    assert by_j["slide_z"].limit.lower == pytest.approx(-10.0, abs=1e-9)
    assert by_j["slide_z"].limit.upper == pytest.approx(35.5, abs=1e-9)

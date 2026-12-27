"""0.9.7 报告增强与 web_preview 模块化拆分单元测试：
1. web_preview.py 拆分为 web_preview_tpl.py（纯标准库）+ web_preview.py（各自 < 1,000 行，100% 兼容旧符号）；
2. WorkBuddy P0 #3：自定义 [[sensor]]（无 type）写入 report.json 与 report.md §5；
3. WorkBuddy P1 #5：STEP 导入默认材料在 report.md §9 的质量规则与自查措辞；
4. WorkBuddy P1 #6：report.md §1 与 §12 合并 >= 2 条重复 W702 占位值警告（report.json 保持原样）；
5. WorkBuddy P2 #10：report.md §11 解释「胖度 量不出」并在高碰撞块数时给出调优提示。
"""
from __future__ import annotations

import json
import shutil
import subprocess
from pathlib import Path

from fakes.scenes import library
from furdf.core import cli, model, report, web_preview, web_preview_tpl
from furdf.core.diag import Diagnostics
from furdf.core.kinds.grounds import GroundSpec
from furdf.core.meshfmt import DaeWriter
from furdf.core.model import BuildPlan, ClaimReport, Inertial, JointModel, LinkModel, MeshRef, RobotModel
from furdf.core.vec import Frame, mat4_identity
from helpers.imports import CORE_ORDER, imported_modules
from unit.test_guards import STDLIB, all_imports, calls_without_encoding, mac_paths, word_hits
from unit.test_selfcontained import strings_pointing_outside

REPO = Path(__file__).resolve().parents[2]
OWNED_FILES = (
    "Furdf/furdf/core/web_preview_tpl.py",
    "Furdf/furdf/core/web_preview.py",
    "Furdf/furdf/core/report.py",
    "tests/unit/test_report_modular_097.py",
)


def _put(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(data, ensure_ascii=False), encoding="utf-8")


def _section(md: str, heading: str, next_heading: str | None = None) -> str:
    start = md.index(heading)
    return md[start:md.index(next_heading, start)] if next_heading else md[start:]


# ================================================================ 1. 模块化与守卫检查

def test_modular_line_counts_stdlib_order_and_hygiene():
    tpl_path = REPO / "Furdf/furdf/core/web_preview_tpl.py"
    wp_path = REPO / "Furdf/furdf/core/web_preview.py"
    rep_path = REPO / "Furdf/furdf/core/report.py"

    assert len(tpl_path.read_text(encoding="utf-8").splitlines()) < 1000
    assert len(wp_path.read_text(encoding="utf-8").splitlines()) < 1000
    assert len(rep_path.read_text(encoding="utf-8").splitlines()) < 1100

    for rel in OWNED_FILES:
        p = REPO / rel
        raw = p.read_text(encoding="utf-8")
        assert raw.endswith("\n") and not raw.endswith("\n\n"), rel
        for lineno, ln in enumerate(raw.splitlines(), 1):
            assert "\t" not in ln, f"{rel}:{lineno} 含有 tab"
            assert ln == ln.rstrip(" "), f"{rel}:{lineno} 含有行尾空格"
        assert calls_without_encoding(p) == [], rel

    for rel in OWNED_FILES[:3]:
        p = REPO / rel
        assert mac_paths(p) == [], rel
        assert strings_pointing_outside(p) == [], rel

    bad_words, scanned = word_hits(REPO / "Furdf")
    assert scanned > 0 and bad_words == []

    # web_preview_col_js 为零包内导入的纯标准库叶子模块；web_preview_js / web_preview_tpl 仅依赖标准库与前置预览 JS 叶子
    col_js_path = REPO / "Furdf/furdf/core/web_preview_col_js.py"
    col_js_imports = all_imports(col_js_path)
    assert not any(m.startswith("furdf") for m in col_js_imports) and all(m.split(".")[0] in STDLIB for m in col_js_imports), col_js_imports

    js_path = REPO / "Furdf/furdf/core/web_preview_js.py"
    js_imports = all_imports(js_path)
    assert all(
        m.split(".")[0] in STDLIB or m in ("furdf.core", "furdf.core.web_preview_col_js", "furdf.core.web_preview_col_js.VIEWER_JS_COLLIDE")
        for m in js_imports
    ), js_imports

    tpl_imports = all_imports(tpl_path)
    assert "furdf.core.web_preview_js" in tpl_imports, tpl_imports
    assert all(
        m.split(".")[0] in STDLIB or m in ("furdf.core", "furdf.core.web_preview_col_js", "furdf.core.web_preview_js")
        for m in tpl_imports
    ), tpl_imports

    wp_idx = CORE_ORDER.index("web_preview")
    expanded_order = (*CORE_ORDER[:wp_idx], "web_preview_tpl", *CORE_ORDER[wp_idx:]) if "web_preview_tpl" not in CORE_ORDER else CORE_ORDER
    rank = {name: i for i, name in enumerate(expanded_order)}
    for mod in imported_modules(wp_path):
        if mod.startswith("furdf.core.") and mod != "furdf.core":
            dep = mod.split(".")[2]
            if dep != "web_preview":
                assert rank[dep] < rank["web_preview"], f"web_preview 反向依赖 {dep}"


def test_web_preview_reexports_and_build_web_preview_html(tmp_path):
    assert web_preview._CSS == web_preview_tpl.VIEWER_CSS
    assert web_preview._BODY == web_preview_tpl.VIEWER_BODY
    assert web_preview._JS == web_preview_tpl.VIEWER_JS
    assert web_preview.render_html is web_preview_tpl.render_viewer_html
    assert web_preview._json_for_script is web_preview_tpl.json_for_script
    for marker in ("FK", "INFLATE", "MESHDEC"):
        assert f"// ==== {marker}-BEGIN ====" in web_preview_tpl.VIEWER_JS
        assert f"// ==== {marker}-END ====" in web_preview_tpl.VIEWER_JS

    meshes_dir = tmp_path / "meshes"
    meshes_dir.mkdir(parents=True)
    with DaeWriter(meshes_dir / "base_link.dae", (0.3, 0.5, 0.8, 1.0), 1.0) as w:
        w.add(
            [(0.0, 0.0, 0.0), (0.1, 0.0, 0.0), (0.0, 0.1, 0.0)],
            [(0.0, 0.0, 1.0)],
            [(((0, 0), (1, 0), (2, 0)))],
        )
        w.close()
    lk = LinkModel("base_link", Frame.identity(), (0.3, 0.5, 0.8, 1.0), False, None, collision=False)
    ref = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("Part:1",), True)
    plan = BuildPlan(
        "tpl_bot", (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.1, "relative", "base_link", False,
        GroundSpec("none", (), None), [lk], [], {"base_link": [ref]},
        ClaimReport({"base_link": 1}, [], [], [], [], []), [], Diagnostics(),
        inertials={"base_link": Inertial(1.0, (0.0, 0.0, 0.0), (10.0, 10.0, 10.0, 0.0, 0.0, 0.0))},
        collision=False,
    )
    m = RobotModel(plan, None, [lk], [], "base_link")

    html_str = web_preview.build_web_preview_html(m, tmp_path)
    out_file = web_preview.write_web_preview(m, tmp_path)
    assert out_file.read_text(encoding="utf-8") == html_str

    node = shutil.which("node")
    if node is not None:
        js_file = tmp_path / "tpl_check.js"
        js_file.write_text(web_preview_tpl.VIEWER_JS, encoding="utf-8")
        proc = subprocess.run([node, "--check", str(js_file)], capture_output=True, text=True, encoding="utf-8")
        assert proc.returncode == 0, proc.stderr


# ================================================================ 2. WorkBuddy P0 #3：自定义 [[sensor]] 报告

def test_custom_sensors_with_and_without_part_in_report_json_and_markdown(tmp_path, monkeypatch):
    cfg = library.write_work("arm3", tmp_path)
    build = tmp_path / "cache" / "build"
    assert cli.main(["build", "--config", str(cfg), "--until", "urdf"]) == 0
    m = model.load_model(build / "model.json")

    f_parent = next(k for k in m.links if k.name == "link2").cad_frame
    f_builtin = f_parent.compose(Frame.from_xyz_rpy((10.0, 0.0, 30.0), (0.0, 0.0, 0.0)))
    f_extra = f_builtin.compose(Frame.from_xyz_rpy((0.0, 0.0, 5.0), (0.0, 0.0, 0.0)))
    f_cam_part = f_parent.compose(Frame.from_xyz_rpy((25.0, 10.0, 15.0), (0.0, 0.0, 0.0)))
    f_cam_frame = f_parent.compose(Frame.from_xyz_rpy((35.0, -10.0, 15.0), (0.0, 0.0, 0.0)))
    f_orphan = Frame.identity()

    lk_builtin = LinkModel("top_lidar", f_builtin, None, False, "demo_lidar", collision=True)
    setattr(lk_builtin, "is_sensor", True)
    setattr(lk_builtin, "sensor_part", "Lidar_Unit:1")

    # 内置传感器的自动 extra_frame（sensor_type=None 且 is_sensor=False）不应混入自定义传感器清单
    lk_extra = LinkModel("top_lidar_imu", f_extra, None, True, None, collision=False, is_imu=True)
    setattr(lk_extra, "is_sensor", False)

    lk_custom_part = LinkModel("wrist_cam", f_cam_part, None, False, None, collision=False)
    setattr(lk_custom_part, "is_sensor", True)
    setattr(lk_custom_part, "sensor_part", "相机:1")

    lk_custom_pure = LinkModel("tcp_cam_optical", f_cam_frame, None, True, None, collision=False)
    setattr(lk_custom_pure, "is_sensor", True)
    setattr(lk_custom_pure, "sensor_part", None)

    lk_custom_orphan = LinkModel("floating_probe", f_orphan, None, True, None, collision=False)
    setattr(lk_custom_orphan, "is_sensor", True)
    setattr(lk_custom_orphan, "sensor_part", None)

    m.links.extend([lk_builtin, lk_extra, lk_custom_part, lk_custom_pure, lk_custom_orphan])
    m.joints.extend([
        JointModel("top_lidar_joint", "fixed", "link2", "top_lidar", f_builtin.express_in(f_parent), None, None, None, 0.0, False, {}),
        JointModel("top_lidar_imu_joint", "fixed", "top_lidar", "top_lidar_imu", f_extra.express_in(f_builtin), None, None, None, 0.0, False, {}),
        JointModel("wrist_cam_joint", "fixed", "link2", "wrist_cam", f_cam_part.express_in(f_parent), None, None, None, 0.0, False, {}),
        JointModel("tcp_cam_optical_joint", "fixed", "link2", "tcp_cam_optical", f_cam_frame.express_in(f_parent), None, None, None, 0.0, False, {}),
    ])
    shell_chk = {
        "sensor": "top_lidar", "entry": "demo_lidar", "status": "verified",
        "expected_mm": [50.0, 50.0, 40.0], "actual_mm": [50.0, 50.0, 40.0], "tol_mm": 2.0, "ok": True,
    }
    m.plan.sensor_checks = [shell_chk]

    monkeypatch.setattr(model, "load_model", lambda _p: m)
    rep = report.build_report(build, tmp_path)
    report.write_report(rep, tmp_path)

    assert rep["sensors"] == [
        {"name": "top_lidar", "sensor_type": "demo_lidar", "parent": "link2", "part": "Lidar_Unit:1", "shell": shell_chk},
        {"name": "wrist_cam", "sensor_type": None, "parent": "link2", "part": "相机:1", "shell": None},
        {"name": "tcp_cam_optical", "sensor_type": None, "parent": "link2", "part": None, "shell": None},
        {"name": "floating_probe", "sensor_type": None, "parent": None, "part": None, "shell": None},
    ]

    md = (tmp_path / "report.md").read_text(encoding="utf-8")
    sec5 = _section(md, "## 5. 传感器", "## 6. 网格")
    assert "- top_lidar（demo_lidar）：外壳核对，状态 verified，" in sec5
    assert "- wrist_cam（自定义传感器，挂在 link2 上，零件 相机:1）：按配置 origin / axes 定位（无内置库外壳尺寸核对）" in sec5
    assert "- tcp_cam_optical（自定义传感器，挂在 link2 上）：按配置 origin / axes 定位（无内置库外壳尺寸核对）" in sec5
    assert "- floating_probe（自定义传感器，挂在 无 上）：按配置 origin / axes 定位（无内置库外壳尺寸核对）" in sec5
    assert "top_lidar_imu" not in sec5
    assert "None" not in md


# ================================================================ 3. WorkBuddy P1 #5：STEP 导入默认材料质量措辞

def _report_with_mass(tmp_path: Path, mass_dict: dict) -> tuple[dict, str]:
    cfg = library.write_work("arm3", tmp_path)
    build = tmp_path / "cache" / "build"
    assert cli.main(["build", "--config", str(cfg), "--until", "plan"]) == 0
    p = model.load_plan(build / "plan.json")
    p.mass_report = mass_dict
    model.save_plan(p, build / "plan.json")
    rep = report.build_report(build, tmp_path)
    return rep, report._markdown(rep)


def test_step_vs_fusion_mass_wording_in_section_9(tmp_path):
    step_mass = {
        "total_kg": 3.42,
        "target_kg": None,
        "balance": None,
        "fusion_total_kg": None,
        "links": [
            {"link": "base_link", "mass_kg": 3.42, "com_mm": [0.0, 0.0, 20.0],
             "rule_kg": 0.0, "sensor_kg": 0.0, "material_kg": 3.42, "estimated": 0},
        ],
        "rules": [],
        "default_material": {
            "name": "STEP 默认材料 (1.0 g/cm³)",
            "parts": [{"path": ["Arm_Base:1"], "body": "实体1", "link": "base_link", "volume_mm3": 3420000.0}],
        },
        "zero": [],
        "estimated": [],
        "self_check": None,
    }
    _rep_step, md_step = _report_with_mass(tmp_path / "step_no_rules", step_mass)
    sec_step = _section(md_step, "## 9. 质量", "## 10. 碰撞")
    assert "没有写质量规则，全部按 STEP 默认材料（1.0 g/cm³）算。" in sec_step
    assert "自查：STEP 导入无 CAD 整机质量基准，按体积 × 默认材料密度汇总。" in sec_step
    assert "按 Fusion 的材料算" not in sec_step
    assert "没有 Fusion 的整机数据" not in sec_step

    # STEP 导入但写了 [[mass]] 规则：规则正常列出，自查依然使用 STEP 说明
    step_with_rule = dict(
        step_mass,
        rules=[{"where": "mass[#1]", "source": "称重", "hits": 1, "mass_kg": 0.85}],
    )
    _, md_step_rule = _report_with_mass(tmp_path / "step_with_rule", step_with_rule)
    sec_step_rule = _section(md_step_rule, "## 9. 质量", "## 10. 碰撞")
    assert "- mass[#1]（称重）：命中 1 个，共 0.85 kg" in sec_step_rule
    assert "没有写质量规则" not in sec_step_rule
    assert "自查：STEP 导入无 CAD 整机质量基准，按体积 × 默认材料密度汇总。" in sec_step_rule

    # Fusion 模式（含 default_material 为钢或 None）：保持原有措辞不变
    fusion_mass = dict(step_mass, default_material={"name": "钢", "parts": []})
    _, md_fusion = _report_with_mass(tmp_path / "fusion", fusion_mass)
    sec_fusion = _section(md_fusion, "## 9. 质量", "## 10. 碰撞")
    assert "没有写质量规则，全部按 Fusion 的材料算。" in sec_fusion
    assert "自查：没有 Fusion 的整机数据，没查。" in sec_fusion


# ================================================================ 4. WorkBuddy P1 #6：W702 重复占位值警告合并

def _base_report_with_diags(tmp_path: Path, diags: Diagnostics) -> dict:
    cfg = library.write_work("gantry", tmp_path)
    build = tmp_path / "cache" / "build"
    assert cli.main(["build", "--config", str(cfg), "--until", "plan"]) == 0
    p = model.load_plan(build / "plan.json")
    p.diagnostics = Diagnostics()
    model.save_plan(p, build / "plan.json")
    return report.build_report(build, tmp_path, run_diags=diags)


def test_w702_single_item_renders_unchanged_and_multiple_items_collapse(tmp_path):
    msg = "最大力或最大速度没写，URDF 里用了占位值"
    hint = "需要真实值时写 effort 和 velocity"

    # 1) 仅 1 条 W702：与旧格式 100% 一致
    d1 = Diagnostics()
    d1.warn("W702", "joint[j1].limit", msg, hint)
    rep1 = _base_report_with_diags(tmp_path / "one", d1)
    assert len([x for x in rep1["diagnostics"] if x["code"] == "W702"]) == 1
    md1 = report._markdown(rep1)
    sec1_one = _section(md1, "## 1. 问题汇总", "## 2. FK 自查")
    sec12_one = _section(md1, "## 12. 提醒")
    assert "- [警告 W702] joint[j1].limit：最大力或最大速度没写，URDF 里用了占位值" in sec1_one
    assert "  - 改法：需要真实值时写 effort 和 velocity" in sec1_one
    assert "（共 " not in sec1_one
    assert "- 最大力或最大速度没写，URDF 里用了占位值（W702）" in sec12_one

    # 2) 4 条 W702（夹在其他警告之间）：在首条 W702 位置合并为 1 条，全部列出 4 个关节名，JSON 计数不变
    d4 = Diagnostics()
    d4.warn("W806", "", "CAD 姿态下 a 和 b 的网格互相穿插（5 对三角形）", "请核对")
    for jn in ("j1", "j2", "j3", "j4"):
        d4.warn("W702", f"joint[{jn}].limit", msg, hint)
    d4.warn("W701", "", "1 个零件的网格偏差超过自己的容差（最大 0.1200 mm）", "调大容差")

    rep4 = _base_report_with_diags(tmp_path / "four", d4)
    assert rep4["counts"]["warning"] == 6
    assert len([x for x in rep4["diagnostics"] if x["code"] == "W702"]) == 4

    md4 = report._markdown(rep4)
    sec1_four = _section(md4, "## 1. 问题汇总", "## 2. FK 自查")
    sec12_four = _section(md4, "## 12. 提醒")
    assert "共 0 个错误、6 个警告、" in sec1_four
    assert sec1_four.count("W702") == 1
    want_diag_4 = "- [警告 W702] j1、j2、j3、j4的 limit：最大力或最大速度没写，URDF 里用了占位值（共 4 条）"
    assert want_diag_4 in sec1_four
    assert sec1_four.index("[警告 W806]") < sec1_four.index(want_diag_4) < sec1_four.index("[警告 W701]")
    assert sec1_four.count("  - 改法：需要真实值时写 effort 和 velocity") == 1

    want_rem_4 = "- j1、j2、j3、j4的限位最大力或最大速度没写，URDF 里用了占位值（共 4 条，W702）"
    assert sec12_four.count("W702") == 1
    assert want_rem_4 in sec12_four

    # 3) 8 条 W702（> 4 个关节，含非标准 where 回退）：显示前 4 个名字 + "等 8 个关节"
    d8 = Diagnostics()
    for i in range(1, 8):
        d8.warn("W702", f"joint[j{i}].limit", msg, hint)
    d8.warn("W702", "custom_joint_limit", msg, hint)

    rep8 = _base_report_with_diags(tmp_path / "eight", d8)
    assert rep8["counts"]["warning"] == 8
    assert len([x for x in rep8["diagnostics"] if x["code"] == "W702"]) == 8

    md8 = report._markdown(rep8)
    sec1_eight = _section(md8, "## 1. 问题汇总", "## 2. FK 自查")
    sec12_eight = _section(md8, "## 12. 提醒")
    assert sec1_eight.count("W702") == 1
    assert "- [警告 W702] j1、j2、j3、j4 等 8 个关节的 limit：最大力或最大速度没写，URDF 里用了占位值（共 8 条）" in sec1_eight
    assert sec1_eight.count("  - 改法：需要真实值时写 effort 和 velocity") == 1
    assert sec12_eight.count("W702") == 1
    assert "- j1、j2、j3、j4 等 8 个关节的限位最大力或最大速度没写，URDF 里用了占位值（共 8 条，W702）" in sec12_eight


# ================================================================ 5. WorkBuddy P2 #10：胖度「量不出」与高碰撞块数说明

MJCF_BASE = {
    "format": "furdf.mjcf", "version": 1, "enabled": True,
    "base": "fixed", "base_reason": "固定底座",
    "floor_z_m": 0.0, "floor_source": "配置",
    "actuators": [], "min_mass_links": [],
    "files": ["arm3.xml", "scene.xml"], "diagnostics": [],
}


def _mj_sec_for_decompose(tmp_path: Path, dec_links: list[dict]) -> str:
    cfg = library.write_work("arm3", tmp_path)
    build = tmp_path / "cache" / "build"
    assert cli.main(["build", "--config", str(cfg), "--until", "plan"]) == 0
    _put(build / "mjcf.json", MJCF_BASE)
    _put(build / "decompose.json", {
        "format": "furdf.decompose", "version": 1, "python": ["python3"],
        "coacd_version": "1.0.14", "threshold": 0.05, "seed": 1,
        "fat_threshold": 2.0, "sliver_m3": 1e-9, "seconds": 4.2,
        "links": dec_links,
    })
    rep = report.build_report(build, tmp_path)
    return _section(report._markdown(rep), "## 11. MuJoCo", "## 12. 提醒")


def test_mujoco_section_open_mesh_note_and_high_piece_count_hint(tmp_path):
    note_open = "注：胖度显示「量不出」表示该 link 网格含开口薄面或非封闭壳体，算不出闭合网格体积，不影响碰撞块生成。"

    # 1) 封闭网格且块数适中：不附加注记与调优提示
    sec_clean = _mj_sec_for_decompose(tmp_path / "clean", [
        {"link": "base_link", "pieces": 12, "dropped": 0, "ratio": 1.15, "cached": True},
        {"link": "link1", "pieces": 18, "dropped": 0, "ratio": 1.32, "cached": False},
    ])
    assert "合计 30 块，凸分解用了 4.2 秒。" in sec_clean
    assert "注：胖度显示「量不出」" not in sec_clean
    assert "提示：碰撞块较多" not in sec_clean

    # 2) 含 ratio is None（「量不出」）且单 link >= 64 块：紧跟在「合计 ... 秒。」后面依次输出注记与提示
    sec_single_heavy = _mj_sec_for_decompose(tmp_path / "single_heavy", [
        {"link": "complex_housing", "pieces": 72, "dropped": 1, "ratio": 1.45, "cached": False},
        {"link": "thin_cover", "pieces": 6, "dropped": 0, "ratio": None, "cached": False},
    ])
    lines = sec_single_heavy.splitlines()
    tot_idx = lines.index("合计 78 块，凸分解用了 4.2 秒。")
    assert lines[tot_idx + 1] == note_open
    assert lines[tot_idx + 2] == (
        "提示：碰撞块较多（单 link 最多 72 块）；若仿真偏慢，可在该 [[link]] 或 [mujoco] "
        "调大 coacd_threshold（如 0.08～0.15），或给无需碰撞的 [[sensor]] 写 collision = false。"
    )
    assert "None" not in sec_single_heavy and "凸包" not in sec_single_heavy

    # 3) 单 link < 64 块但整机总块数 >= 250 块：同样触发高碰撞块数提示
    sec_total_heavy = _mj_sec_for_decompose(tmp_path / "total_heavy", [
        {"link": f"seg_{i}", "pieces": 52, "dropped": 0, "ratio": 1.2, "cached": True}
        for i in range(5)
    ])
    lines_tot = sec_total_heavy.splitlines()
    tot_idx2 = lines_tot.index("合计 260 块，凸分解用了 4.2 秒。")
    assert "注：胖度显示「量不出」" not in sec_total_heavy
    assert lines_tot[tot_idx2 + 1] == (
        "提示：碰撞块较多（单 link 最多 52 块）；若仿真偏慢，可在该 [[link]] 或 [mujoco] "
        "调大 coacd_threshold（如 0.08～0.15），或给无需碰撞的 [[sensor]] 写 collision = false。"
    )

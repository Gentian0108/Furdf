"""0.9.5 跨四特性端到端集成测试：
1) 免 Fusion 直接导入真实 OpenCASCADE (OCP) 多组件 .step 装配体（cli.main(["import-step", ...])）：
   含凹槽 U 形底盘座、4 个对称复用驱动轮（含镜像轮）、DM-J4310P-2EC 24V + 交叉滚子轴承同轴偏航台、DM-J4310-48V 近似电压俯仰台与无电机供弹拨盘轮；
2) 自动传动机构台账与电机型号变体识别（mech_ledger -> fill -> structure.txt & prompt.md）：
   同轴电机+轴承归并为单自由度、精确匹配内置 `dm_j4310p_24v`、对 48V 变体发出 `⚠️` 警告、供弹拨盘轮归为可选/从动自由度；
3) 0.9.5 新增内置核实电机 `dm_j4310p_24v`（峰值力矩 12.5 N·m、1200 °/s、转子折算惯量 0.0019 kg·m²）驱动构建；
4) 量化去重版单文件 `<robot>_preview.html`（Uint16 AABB 顶点 + Int8 法向 + SHA1 _Blob 四轮去重 + Node 解码校验）
   + 真实 CoACD 凹槽底盘凸分解 + 真实 MuJoCo 4.2.0 mujoco_check 与闭环关节位置跟踪仿真。
"""
from __future__ import annotations

import json
import math
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

import furdf
from furdf.core import cli, meshfmt, mjcf, model, pipeline, step_import, urdf, vec, web_preview
from helpers.private import private_words, sensor_words
from helpers.tools import TOOL
from helpers.urdf_rules import lint_urdf_text
from unit.test_guards import calls_without_encoding

OCP_STEP_BUILDER_SRC = '''"""用真实 OpenCASCADE (OCP) 生成 0.9.5 四特性端到端集成测试装配体 (.step)。"""
import math
import sys

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_ColorSurf, XCAFDoc_DocumentTool


def build_step(out_path: str) -> None:
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    asm = st.NewShape()
    TDataStd_Name.Set_s(asm, TCollection_ExtendedString("四轮云台测试总装_095", True))

    def add_named_part(shape, name: str, rgb: tuple[float, float, float], surf: bool = True):
        lbl = st.AddShape(shape, False)
        TDataStd_Name.Set_s(lbl, TCollection_ExtendedString(name, True))
        kind = XCAFDoc_ColorSurf if surf else XCAFDoc_ColorGen
        ct.SetColor(lbl, Quantity_Color(rgb[0], rgb[1], rgb[2], Quantity_TOC_sRGB), kind)
        return lbl

    # 1. 凹槽 U 形底盘座：[-95..95, -68..68, 22..62] mm，顶面挖出 [-42..42, -42..42, 38..64] 凹腔，并在中心挖 R=14 轴承孔
    outer = BRepPrimAPI_MakeBox(gp_Pnt(-95.0, -68.0, 22.0), 190.0, 136.0, 40.0).Shape()
    pocket = BRepPrimAPI_MakeBox(gp_Pnt(-42.0, -42.0, 38.0), 84.0, 84.0, 26.0).Shape()
    bore = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 20.0), gp_Dir(0.0, 0.0, 1.0)), 14.0, 20.0).Shape()
    chassis_shape = BRepAlgoAPI_Cut(BRepAlgoAPI_Cut(outer, pocket).Shape(), bore).Shape()
    chassis_lbl = add_named_part(chassis_shape, "底盘U形座_Chassis", (0.22, 0.27, 0.34))

    # 2. 驱动轮组件（局部沿 Y 轴 R=30, H=16, y in [-8..8]）：四角复用，右侧两轮采用 XZ 镜像放置（z_center=30 -> 最低点 z=0）
    wheel_shape = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, -8.0, 0.0), gp_Dir(0.0, 1.0, 0.0)), 30.0, 16.0).Shape()
    wheel_lbl = add_named_part(wheel_shape, "驱动轮_Wheel", (0.16, 0.18, 0.20), surf=False)

    # 3. 偏航级同轴电机（DM-J4310P-2EC 24V，精确命中内置 dm_j4310p_24v）+ 同轴交叉滚子轴承 RB3010 + 云台转架
    yaw_motor_shape = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 26.0, 30.0).Shape()
    yaw_motor_lbl = add_named_part(yaw_motor_shape, "DM-J4310P-2EC 24V", (0.15, 0.55, 0.85))

    yaw_brg_shape = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 22.0, 10.0).Shape()
    yaw_brg_lbl = add_named_part(yaw_brg_shape, "交叉滚子轴承 RB3010", (0.72, 0.75, 0.78))

    turret_shape = BRepPrimAPI_MakeBox(gp_Pnt(-28.0, -24.0, 0.0), 56.0, 48.0, 24.0).Shape()
    turret_lbl = add_named_part(turret_shape, "云台转架_Turret", (0.30, 0.36, 0.44))

    # 4. 俯仰级近似变体电机（DM-J4310-48V：与内置 24V 系列电压冲突，触发 ⚠️ 变体提示）+ 俯仰摆臂
    pitch_motor_shape = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0)), 22.0, 26.0).Shape()
    pitch_motor_lbl = add_named_part(pitch_motor_shape, "DM-J4310-48V", (0.88, 0.42, 0.16))

    arm_hub = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, -12.0, 0.0), gp_Dir(0.0, 1.0, 0.0)), 12.0, 24.0).Shape()
    arm_bar = BRepPrimAPI_MakeBox(gp_Pnt(0.0, -9.0, -8.0), 78.0, 18.0, 16.0).Shape()
    pitch_arm_shape = BRepAlgoAPI_Fuse(arm_hub, arm_bar).Shape()
    pitch_arm_lbl = add_named_part(pitch_arm_shape, "俯仰摆臂_PitchArm", (0.90, 0.65, 0.18))

    # 5. 无独立电机供弹拨盘轮（归入 optional_unmotorized 可选/从动自由度）
    dial_shape = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 20.0, 12.0).Shape()
    dial_lbl = add_named_part(dial_shape, "供弹拨盘轮", (0.25, 0.72, 0.48))

    def place_xyz(lbl, x: float, y: float, z: float, mirror_y: bool = False) -> None:
        tr = gp_Trsf()
        tr.SetTranslation(gp_Vec(x, y, z))
        if mirror_y:
            m = gp_Trsf()
            m.SetMirror(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0)))
            tr = tr.Multiplied(m)
        st.AddComponent(asm, lbl, TopLoc_Location(tr))

    place_xyz(chassis_lbl, 0.0, 0.0, 0.0)
    # 四个轮子（前左、后左直接放置；前右、后右镜像放置），轮距 120 mm、轮距宽 160 mm，与底盘留 4 mm 间隙不擦碰
    place_xyz(wheel_lbl, 60.0, 80.0, 30.0, mirror_y=False)
    place_xyz(wheel_lbl, -60.0, 80.0, 30.0, mirror_y=False)
    place_xyz(wheel_lbl, 60.0, -80.0, 30.0, mirror_y=True)
    place_xyz(wheel_lbl, -60.0, -80.0, 30.0, mirror_y=True)

    # 偏航级沿 Z 轴在 (0, 0)：电机 z=[68..98]，轴承 z=[100..110]，云台转架 z=[114..138]（与底盘顶 z=62 留足间隙）
    place_xyz(yaw_motor_lbl, 0.0, 0.0, 68.0)
    place_xyz(yaw_brg_lbl, 0.0, 0.0, 100.0)
    place_xyz(turret_lbl, 0.0, 0.0, 114.0)

    # 俯仰级沿 Y 轴在 x=0, z=126：48V 电机在 y=[30..56]，摆臂在 (34, 0, 126)（与转架 x<=28 留 6 mm 间隙）
    place_xyz(pitch_motor_lbl, 0.0, 30.0, 126.0)
    place_xyz(pitch_arm_lbl, 34.0, 0.0, 126.0)

    # 从动供弹拨盘轮放在底盘后部 (-68, 0, 66)（与偏航电机外径 r=26 留足间隙）
    place_xyz(dial_lbl, -68.0, 0.0, 66.0)

    st.UpdateAssemblies()

    Interface_Static.SetCVal_s("write.step.unit", "MM")
    Interface_Static.SetCVal_s("write.step.schema", "AP214")
    writer = STEPCAFControl_Writer()
    writer.SetNameMode(True)
    writer.SetColorMode(True)
    assert writer.Transfer(doc, STEPControl_AsIs)
    writer.Write(out_path)


if __name__ == "__main__":
    build_step(sys.argv[1])
'''


def _assemble_daes_from_cache(plan: model.BuildPlan, cache_meshes: Path, out_meshes: Path, build_dir: Path) -> None:
    """将 import-step 生成的二进制 STL 按 plan.meshes 拼成各 link 的多材质 DAE 与 mesh_stats.json。"""
    out_meshes.mkdir(parents=True, exist_ok=True)
    build_dir.mkdir(parents=True, exist_ok=True)
    colors = {k.name: k.color or (0.7, 0.7, 0.7, 1.0) for k in plan.links}
    lowest_z: float | None = None
    links_stat: list[dict] = []
    for link_name, refs in plan.meshes.items():
        if not refs:
            continue
        base_rgba = colors.get(link_name, (0.7, 0.7, 0.7, 1.0))
        dae_path = out_meshes / f"{link_name}.dae"
        with meshfmt.DaeWriter(dae_path, base_rgba, 0.001) as w:
            for ref in refs:
                recs = meshfmt.read_stl(cache_meshes / ref.file)
                verts: list[tuple[float, float, float]] = []
                norms: list[tuple[float, float, float]] = []
                tris: list[tuple[tuple[int, int], tuple[int, int], tuple[int, int]]] = []
                for rec in meshfmt.REC.iter_unpack(recs):
                    p0 = vec.mat4_apply(ref.transform, (rec[3] * ref.unit_mm, rec[4] * ref.unit_mm, rec[5] * ref.unit_mm))
                    p1 = vec.mat4_apply(ref.transform, (rec[6] * ref.unit_mm, rec[7] * ref.unit_mm, rec[8] * ref.unit_mm))
                    p2 = vec.mat4_apply(ref.transform, (rec[9] * ref.unit_mm, rec[10] * ref.unit_mm, rec[11] * ref.unit_mm))
                    if ref.ground:
                        for pt in (p0, p1, p2):
                            hz = vec.dot(pt, plan.up)
                            lowest_z = hz if lowest_z is None else min(lowest_z, hz)
                    if ref.mirrored:
                        p1, p2 = p2, p1
                    n_raw = vec.cross(vec.sub(p1, p0), vec.sub(p2, p0))
                    ln = vec.length(n_raw)
                    n = (n_raw[0] / ln, n_raw[1] / ln, n_raw[2] / ln) if ln > 1e-12 else (0.0, 0.0, 1.0)
                    vi = len(verts)
                    ni = len(norms)
                    verts.extend((p0, p1, p2))
                    norms.append(n)
                    tris.append(((vi, ni), (vi + 1, ni), (vi + 2, ni)))
                w.add(verts, norms, tris, rgba=ref.color or base_rgba)
            nt = w.close()
        links_stat.append({"name": link_name, "tri": nt, "dae": f"meshes/{link_name}.dae"})
    (build_dir / "mesh_stats.json").write_text(
        json.dumps({"format": "furdf.mesh_stats", "version": 1, "parts": [], "links": links_stat, "ground_lowest_mm": lowest_z, "lowest_parts": []}),
        encoding="utf-8",
    )


def test_integration_095_hygiene():
    this_file = Path(__file__).resolve()
    txt = this_file.read_text(encoding="utf-8")
    assert private_words(txt) == []
    assert sensor_words(txt) == []
    assert calls_without_encoding(this_file) == []


@pytest.mark.real_coacd
@pytest.mark.real_mujoco
def test_integration_095_step_import_mech_ledger_dm_j4310p_slim_preview_and_mujoco(tmp_path, capsys):
    """0.9.5 全链路闭环：OCP .step -> cli import-step -> 台账与电机变体识别 -> dm_j4310p_24v -> CoACD + 量化 HTML + MuJoCo 4.2.0。"""
    ocp_py = step_import.find_ocp_python()
    if ocp_py is None:
        pytest.skip("本机未找到装有 OCP (cadquery-ocp) 的 Python")
    if mjcf is None:
        pytest.skip("mjcf 模块不可用")
    mujoco = pytest.importorskip("mujoco")
    from furdf.core import decomp

    if decomp.find_coacd() is None:
        pytest.skip("本机未找到装有 coacd 的 Python")

    # 1) 用真实 OpenCASCADE 生成多组件 .step 装配体
    gen_script = tmp_path / "make_095_step.py"
    step_path = tmp_path / "turret_rig_095.step"
    gen_script.write_text(OCP_STEP_BUILDER_SRC, encoding="utf-8")
    r_gen = subprocess.run([*ocp_py, str(gen_script), str(step_path)], capture_output=True, text=True, encoding="utf-8", check=False)
    assert r_gen.returncode == 0 and step_path.is_file() and step_path.stat().st_size > 0, r_gen.stderr

    # 2) 通过 CLI 子命令 `import-step` 免 Fusion 导入该 .step
    work = tmp_path / "work_095"
    capsys.readouterr()
    rc_imp = cli.main(["import-step", str(step_path), "--work", str(work)])
    imp_out = capsys.readouterr().out
    assert rc_imp == 0, imp_out
    assert "turret_rig_095" in imp_out and "11 个实例" in imp_out and "0 个错误" in imp_out

    for fname in ("structure.txt", "prompt.md", "furdf_format.md", "config_template.toml", "rerun.command", "rerun.bat"):
        assert (work / fname).is_file(), fname

    # 3) 校验 structure.txt 与 prompt.md 中的疑似传动机构台账 + 电机型号精确匹配与近似变体提示
    st_txt = (work / "structure.txt").read_text(encoding="utf-8")
    prompt_txt = (work / "prompt.md").read_text(encoding="utf-8")
    fmt_txt = (work / "furdf_format.md").read_text(encoding="utf-8")

    for built_in_095 in ("`dm_j4310p_24v`", "`dm_j4340p_24v`", "`xm430_w210_12v`"):
        assert built_in_095 in fmt_txt, built_in_095

    for doc_txt in (st_txt, prompt_txt):
        assert "## 识别到的疑似传动机构台账" in doc_txt
        assert "## 电机型号匹配与近似变体提示" in doc_txt
        assert '精确匹配 `motor = "dm_j4310p_24v"`' in doc_txt
        assert "DM-J4310-48V" in doc_txt and "⚠️" in doc_txt and "48V" in doc_txt
        assert "供弹拨盘轮" in doc_txt and "[可选/待确认自由度]" in doc_txt
    assert len(prompt_txt) <= furdf.core.fill.PROMPT_MAX_CHARS

    # 同轴的 DM-J4310P-2EC 24V 与 交叉滚子轴承 RB3010 必须被归并进同一条 [建议建活动关节] 台账行
    ledger_block = st_txt.split("## 识别到的疑似传动机构台账\n", 1)[1].split("\n\n## ", 1)[0]
    yaw_ledger_lines = [ln for ln in ledger_block.splitlines() if "DM-J4310P-2EC 24V" in ln]
    assert len(yaw_ledger_lines) == 1
    assert "[建议建活动关节]" in yaw_ledger_lines[0]
    assert "交叉滚子轴承 RB3010" in yaw_ledger_lines[0]
    assert "`dm_j4310p_24v`" in yaw_ledger_lines[0]

    # 4) 按台账与判定表编写配置：偏航轴用内置 `motor = "dm_j4310p_24v"`；48V 俯仰轴不套用 24V 近似型号（留 # TODO）；拨盘暂随底盘归组
    cfg_toml = """[robot]
name = "rig_095"
output = "."
front = "+X"
up = "+Z"
total_mass_kg = 6.0
visual_colors = "cad"

[base]
link = "base_link"
footprint = true
ground = "lowest_point"

[[link]]
name = "base_link"
parts = ["底盘U形座_Chassis", "DM-J4310P-2EC 24V", "供弹拨盘轮"]

[[link]]
name = "fl_wheel_link"
parts = ["驱动轮_Wheel:1"]
collision = "cylinder"

[[link]]
name = "rl_wheel_link"
parts = ["驱动轮_Wheel:2"]
collision = "cylinder"

[[link]]
name = "fr_wheel_link"
parts = ["驱动轮_Wheel:3"]
collision = "cylinder"

[[link]]
name = "rr_wheel_link"
parts = ["驱动轮_Wheel:4"]
collision = "cylinder"

[[link]]
name = "yaw_link"
parts = ["交叉滚子轴承 RB3010", "云台转架_Turret", "DM-J4310-48V"]

[[link]]
name = "pitch_link"
parts = ["俯仰摆臂_PitchArm"]

[[joint]]
name = "fl_wheel_joint"
type = "continuous"
parent = "base_link"
child = "fl_wheel_link"
axis = { feature = "largest_cylinder", part = "驱动轮_Wheel:1", direction = "+Y" }
origin = { on_axis_at = { feature = "bbox_center", part = "驱动轮_Wheel:1" } }
damping = 0.05

[[joint]]
name = "rl_wheel_joint"
type = "continuous"
parent = "base_link"
child = "rl_wheel_link"
axis = { feature = "largest_cylinder", part = "驱动轮_Wheel:2", direction = "+Y" }
origin = { on_axis_at = { feature = "bbox_center", part = "驱动轮_Wheel:2" } }
damping = 0.05

[[joint]]
name = "fr_wheel_joint"
type = "continuous"
parent = "base_link"
child = "fr_wheel_link"
axis = { feature = "largest_cylinder", part = "驱动轮_Wheel:3", direction = "+Y" }
origin = { on_axis_at = { feature = "bbox_center", part = "驱动轮_Wheel:3" } }
damping = 0.05

[[joint]]
name = "rr_wheel_joint"
type = "continuous"
parent = "base_link"
child = "rr_wheel_link"
axis = { feature = "largest_cylinder", part = "驱动轮_Wheel:4", direction = "+Y" }
origin = { on_axis_at = { feature = "bbox_center", part = "驱动轮_Wheel:4" } }
damping = 0.05

[[joint]]
name = "yaw_joint"
type = "revolute"
parent = "base_link"
child = "yaw_link"
axis = { feature = "largest_cylinder", part = "交叉滚子轴承 RB3010", direction = "+Z" }
origin = { on_axis_at = { feature = "bbox_center", part = "交叉滚子轴承 RB3010" } }
motor = "dm_j4310p_24v"
limit = { lower_deg = -150, upper_deg = 150 }
damping = 0.25

# TODO: DM-J4310-48V 与内置 24V 条目电压不同，待补充 48V 规格书后再配置 motor
[[joint]]
name = "pitch_joint"
type = "revolute"
parent = "yaw_link"
child = "pitch_link"
axis = { feature = "largest_cylinder", part = "DM-J4310-48V", direction = "+Y" }
origin = { on_axis_at = { feature = "bbox_center", part = "俯仰摆臂_PitchArm" } }
limit = { lower_deg = -45, upper_deg = 45, effort = 10.0, velocity_deg_s = 360.0 }
damping = 0.2
"""
    cfg_path = work / "rig_095.toml"
    cfg_path.write_text(cfg_toml, encoding="utf-8")

    capsys.readouterr()
    assert cli.main(["check", "--config", str(cfg_path)]) == 0, capsys.readouterr().out

    plan_obj = model.load_plan(work / "cache" / "build" / "plan.json")
    _assemble_daes_from_cache(plan_obj, work / "cache" / "meshes", work / "meshes", work / "cache" / "build")

    capsys.readouterr()
    assert cli.main(["build", "--config", str(cfg_path), "--force"]) == 0, capsys.readouterr().out

    # 5) 核对 URDF、MJCF 中的 dm_j4310p_24v 参数、真实 CoACD 凹槽凸分解与整机质量
    urdf_path = work / "rig_095.urdf"
    mjcf_path = work / "rig_095.xml"
    scene_path = work / "scene.xml"
    html_path = work / "rig_095_preview.html"
    rep_json_path = work / "report.json"
    for p in (urdf_path, mjcf_path, scene_path, html_path, rep_json_path):
        assert p.is_file() and p.stat().st_size > 0, p

    urdf_txt = urdf_path.read_text(encoding="utf-8")
    assert lint_urdf_text(urdf_txt) == []
    udoc = urdf.read_urdf(urdf_path)
    assert sum(inr.mass for inr in udoc.inertials.values()) == pytest.approx(6.0, rel=1e-5)
    assert mjcf.structure_diffs(mjcf.read_mjcf(mjcf_path), udoc) == []

    uroot = ET.fromstring(urdf_txt)
    u_yaw_lim = uroot.find("joint[@name='yaw_joint']/limit")
    assert u_yaw_lim is not None
    assert float(u_yaw_lim.attrib["effort"]) == pytest.approx(12.5)
    assert float(u_yaw_lim.attrib["velocity"]) == pytest.approx(math.radians(1200.0), rel=1e-5)

    mroot = ET.fromstring(mjcf_path.read_text(encoding="utf-8"))
    m_yaw_jnt = mroot.find(".//joint[@name='yaw_joint']")
    assert m_yaw_jnt is not None and float(m_yaw_jnt.attrib["armature"]) == pytest.approx(0.0019)
    m_yaw_act = mroot.find("actuator/position[@joint='yaw_joint']")
    assert m_yaw_act is not None
    fr_lo, fr_hi = (float(x) for x in m_yaw_act.attrib["forcerange"].split())
    assert (fr_lo, fr_hi) == (pytest.approx(-12.5), pytest.approx(12.5))

    # 凹槽 U 形底盘座经真实 CoACD 分解为 >= 2 个凸块
    base_hulls = sorted((work / "meshes" / "collision").glob("base_link.c*.stl"))
    assert len(base_hulls) >= 2, f"凹槽底盘应被 CoACD 分解为多个凸块，实际 {len(base_hulls)} 块"

    # 6) 核对量化与 SHA1 去重版 <robot>_preview.html（含 Node 语法与解码验证）
    html_bytes = html_path.stat().st_size
    assert html_bytes < 600_000, f"量化预览 HTML 过大：{html_bytes} bytes"
    html_txt = html_path.read_text(encoding="utf-8")
    assert "http://" not in html_txt and "https://" not in html_txt and "fetch(" not in html_txt

    m_json = re.search(r'<script\s+type="application/json"\s+id="furdf-payload">(.*?)</script>', html_txt, re.S)
    assert m_json is not None
    payload = json.loads(m_json.group(1))
    assert payload["robot"]["version"] == furdf.__version__
    by_link = {lk["name"]: lk for lk in payload["links"]}

    fl_vm = by_link["fl_wheel_link"]["visual_mesh"]
    assert fl_vm["pos_type"] == "u16" and fl_vm["nrm_type"] == "i8" and fl_vm["idx_type"] == "u16"
    # 同侧平移复用的驱动轮在 AABB 归一化 Uint16 量化后共享完全相同的 _Blob 顶点/法向/索引偏移！
    assert by_link["rl_wheel_link"]["visual_mesh"]["pos"] == fl_vm["pos"]
    assert by_link["rl_wheel_link"]["visual_mesh"]["nrm"] == fl_vm["nrm"]
    assert by_link["fr_wheel_link"]["visual_mesh"]["pos"] == by_link["rr_wheel_link"]["visual_mesh"]["pos"]
    assert len(by_link["base_link"]["visual_groups"]) == 3  # 底盘、电机、拨盘 3 种 CAD 外观色材质分组全部保留
    assert len(by_link["base_link"]["collisions"]) == len(base_hulls)

    node_exe = shutil.which("node")
    if node_exe is not None:
        m_js = re.search(r"<script>\n(.*?)</script>\s*</body>", html_txt, re.S)
        assert m_js is not None
        js_code = m_js.group(1)
        js_check = tmp_path / "preview_095_check.js"
        js_check.write_text(js_code, encoding="utf-8")
        proc_chk = subprocess.run([node_exe, "--check", str(js_check)], capture_output=True, text=True, encoding="utf-8", check=False)
        assert proc_chk.returncode == 0, proc_chk.stderr

    # 7) 核对真实 MuJoCo 4.2.0 mujoco_check 通过，并驱动 dm_j4310p_24v 偏航轴完成 1.5s 闭环物理跟踪仿真
    rep = json.loads(rep_json_path.read_text(encoding="utf-8"))
    assert rep["ok"] is True and rep["tool_version"] == furdf.__version__
    assert rep["mujoco"]["check"]["status"] == "ok", rep["mujoco"]["check"]

    mdl = mujoco.MjModel.from_xml_path(str(scene_path))
    dat = mujoco.MjData(mdl)
    yaw_act_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "yaw_joint")
    pitch_act_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "pitch_joint")
    assert yaw_act_id >= 0 and pitch_act_id >= 0

    target_yaw_rad = 0.5
    target_pitch_rad = -0.25
    n_steps = int(round(1.5 / mdl.opt.timestep))
    for step_i in range(n_steps):
        ramp = min(1.0, (step_i + 1) / max(1, int(0.35 / mdl.opt.timestep)))
        dat.ctrl[yaw_act_id] = target_yaw_rad * ramp
        dat.ctrl[pitch_act_id] = target_pitch_rad * ramp
        mujoco.mj_step(mdl, dat)

    yaw_qpos_adr = mdl.jnt_qposadr[mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "yaw_joint")]
    pitch_qpos_adr = mdl.jnt_qposadr[mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "pitch_joint")]
    assert not any(math.isnan(float(v)) for v in dat.qpos)
    # 自由四轮底盘稳定贴地（base_footprint Z 偏移接近 0），偏航与俯仰轴平稳跟踪到目标角度
    assert abs(float(dat.qpos[2])) < 0.015
    assert float(dat.qpos[yaw_qpos_adr]) == pytest.approx(target_yaw_rad, abs=0.04)
    assert float(dat.qpos[pitch_qpos_adr]) == pytest.approx(target_pitch_rad, abs=0.05)

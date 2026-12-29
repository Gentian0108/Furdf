"""1.0.0 STEP 导入智能材料与密度提取（step_materials.py / step_probe_src.py / step_import.py / draft_gen.py）单元测试与真 OCP 端到端测试。"""
from __future__ import annotations

import ast
import json
import math
import re
import subprocess
import tomllib
from pathlib import Path

import pytest

from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import (
    cli,
    config,
    draft_gen,
    fill,
    mass,
    motor_lib,
    pipeline,
    resolve,
    sensor_lib,
    step_import,
    step_materials,
    step_probe_src,
    structure,
    urdf,
)
from furdf.core.diag import Diagnostics
from helpers.imports import CORE_ORDER, imported_modules
from helpers.private import private_words, sensor_words
from helpers.tools import TOOL
from unit.test_guards import PKG, calls_without_encoding, dynamic_imports, layer_violations, mac_paths
from unit.test_selfcontained import strings_pointing_outside

STREAM_LIMITS: tuple[tuple[str, int], ...] = (
    ("step_materials.py", 260),
    ("step_probe_src.py", 860),
    ("step_import.py", 540),
    ("draft_gen.py", 860),
)

OCP_XCAF_MAT_STEP_SRC = '''"""用真 OpenCASCADE (OCP) 生成含 XCAF 材料（2.70 g/cm³、7850 kg/m³、匿名密度、越界密度）与无材料关键词零件的装配体 STEP。"""
import json
import sys

from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.Interface import Interface_Static
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString, TCollection_HAsciiString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_DocumentTool


def build_xcaf_material_step(out_path: str, si_derived_path: str) -> None:
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    mt = XCAFDoc_DocumentTool.MaterialTool_s(doc.Main())

    asm = st.NewShape()
    TDataStd_Name.Set_s(asm, TCollection_ExtendedString("智能材质验证总装", True))

    def place(child_lbl, x: float = 0.0, y: float = 0.0, z: float = 0.0):
        tr = gp_Trsf()
        tr.SetTranslation(gp_Vec(x, y, z))
        return st.AddComponent(asm, child_lbl, TopLoc_Location(tr))

    # 1) 偏心铝合金基板：100 x 60 x 20 mm，局部中心在 (25, -15, 10)，XCAF 材料 2.70 g/cm³
    al_box = BRepPrimAPI_MakeBox(gp_Pnt(-25.0, -45.0, 0.0), 100.0, 60.0, 20.0).Shape()
    al_lbl = st.AddShape(al_box, False)
    TDataStd_Name.Set_s(al_lbl, TCollection_ExtendedString("底座基板", True))
    mt.SetMaterial(
        al_lbl,
        TCollection_HAsciiString("Aluminum 6061"),
        TCollection_HAsciiString("6061-T6"),
        2.70,
        TCollection_HAsciiString("gram per cubic centimetre"),
        TCollection_HAsciiString("POSITIVE_RATIO_MEASURE"),
    )
    place(al_lbl, 0.0, 0.0, 0.0)

    # 2) SI 单位 (7850 kg/m³) 不锈钢立柱：R=15, H=40 mm，局部质心在 (0, 0, 20)
    steel_cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 15.0, 40.0).Shape()
    steel_lbl = st.AddShape(steel_cyl, False)
    TDataStd_Name.Set_s(steel_lbl, TCollection_ExtendedString("立柱支座", True))
    mt.SetMaterial(
        steel_lbl,
        TCollection_HAsciiString("Stainless 304"),
        TCollection_HAsciiString("SI density"),
        7850.0,
        TCollection_HAsciiString("kilogram per cubic metre"),
        TCollection_HAsciiString("POSITIVE_RATIO_MEASURE"),
    )
    place(steel_lbl, 30.0, 0.0, 20.0)

    # 3) 匿名 XCAF 材质（空白名 " "，密度 4.43 g/cm³）+ 实例级材料覆盖测试
    ti_box = BRepPrimAPI_MakeBox(gp_Pnt(-10.0, -10.0, 0.0), 20.0, 20.0, 15.0).Shape()
    ti_lbl = st.AddShape(ti_box, False)
    TDataStd_Name.Set_s(ti_lbl, TCollection_ExtendedString("连接法兰", True))
    mt.SetMaterial(
        ti_lbl,
        TCollection_HAsciiString(" "),
        TCollection_HAsciiString(""),
        4.43,
        TCollection_HAsciiString("g/cm^3"),
        TCollection_HAsciiString("POSITIVE_RATIO_MEASURE"),
    )
    place(ti_lbl, 30.0, 0.0, 60.0)

    # 4) 越界非法密度（0.01 g/cm³ < 0.05）且零件名为误判陷阱 "Platform_Mount" -> 应回退到 STEP 默认 1.0 g/cm³ 且不误报 PLA
    bad_box = BRepPrimAPI_MakeBox(gp_Pnt(-12.0, -12.0, 0.0), 24.0, 24.0, 10.0).Shape()
    bad_lbl = st.AddShape(bad_box, False)
    TDataStd_Name.Set_s(bad_lbl, TCollection_ExtendedString("Platform_Mount", True))
    mt.SetMaterial(
        bad_lbl,
        TCollection_HAsciiString("InvalidFoam"),
        TCollection_HAsciiString(""),
        0.01,
        TCollection_HAsciiString("gram per cubic centimetre"),
        TCollection_HAsciiString("POSITIVE_RATIO_MEASURE"),
    )
    place(bad_lbl, -30.0, 0.0, 20.0)

    # 5) 无 XCAF 材料但带明确材质关键词 "护罩_PLA"：raw 结构保持 1.0 g/cm³，step_draft.toml 自动写入 [[mass]] 1.2 g/cm³
    pla_box = BRepPrimAPI_MakeBox(gp_Pnt(-20.0, -15.0, 0.0), 40.0, 30.0, 10.0).Shape()
    pla_lbl = st.AddShape(pla_box, False)
    TDataStd_Name.Set_s(pla_lbl, TCollection_ExtendedString("护罩_PLA", True))
    place(pla_lbl, 0.0, 40.0, 20.0)

    # 6) 复用两次的黄铜定位销（原型标签绑定 Brass H59, 8.50 g/cm³）：双实例共享同一组件与 STL，各自获得 8.50 g/cm³ 质量惯量！
    pin_cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 5.0, 20.0).Shape()
    pin_lbl = st.AddShape(pin_cyl, False)
    TDataStd_Name.Set_s(pin_lbl, TCollection_ExtendedString("定位销", True))
    mt.SetMaterial(
        pin_lbl,
        TCollection_HAsciiString("Brass H59"),
        TCollection_HAsciiString("shared prototype material"),
        8.50,
        TCollection_HAsciiString("g/cm^3"),
        TCollection_HAsciiString("POSITIVE_RATIO_MEASURE"),
    )
    place(pin_lbl, -30.0, 40.0, 20.0)
    place(pin_lbl, 30.0, 40.0, 20.0)

    st.UpdateAssemblies()

    Interface_Static.SetCVal_s("write.step.unit", "MM")
    Interface_Static.SetCVal_s("write.step.schema", "AP214")
    writer = STEPCAFControl_Writer()
    writer.SetNameMode(True)
    writer.SetColorMode(True)
    writer.SetMaterialMode(True)
    assert writer.Transfer(doc, STEPControl_AsIs)
    writer.Write(out_path)

    # 另造一份真实 SolidWorks/FreeCAD 风格的 ISO-10303 SI DERIVED_UNIT (kg * m^-3, 2700.) 单零件 STEP
    doc_si = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc_si)
    st_si = XCAFDoc_DocumentTool.ShapeTool_s(doc_si.Main())
    mt_si = XCAFDoc_DocumentTool.MaterialTool_s(doc_si.Main())
    b_si = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 50.0, 40.0, 10.0).Shape()
    l_si = st_si.AddShape(b_si, False)
    TDataStd_Name.Set_s(l_si, TCollection_ExtendedString("SW_Bracket", True))
    mt_si.SetMaterial(
        l_si,
        TCollection_HAsciiString("6061 Alloy"),
        TCollection_HAsciiString(""),
        2.70,
        TCollection_HAsciiString("density"),
        TCollection_HAsciiString("POSITIVE_RATIO_MEASURE"),
    )
    w_si = STEPCAFControl_Writer()
    w_si.SetNameMode(True)
    w_si.SetMaterialMode(True)
    assert w_si.Transfer(doc_si, STEPControl_AsIs)
    w_si.Write(si_derived_path)


if __name__ == "__main__":
    with open(sys.argv[1], encoding="utf-8") as fh:
        cfg = json.load(fh)
    build_xcaf_material_step(cfg["main"], cfg["si"])
'''


# ================================================================ 1. 架构守卫、行数上限与前向依赖

def test_step_mat_100_architecture_line_limits_and_guardrails():
    core_dir = PKG / "core"
    for fname, limit in STREAM_LIMITS:
        fpath = core_dir / fname
        assert fpath.is_file(), f"缺少核心模块 {fname}"
        raw = fpath.read_bytes()
        assert raw.endswith(b"\n") and not raw.endswith(b"\n\n"), f"{fname} 末尾换行不规范"
        text = raw.decode("utf-8")
        lines = text.splitlines()
        assert len(lines) <= limit, f"{fname} 行数 {len(lines)} 超过上限 {limit}"
        assert "\t" not in text
        assert [i for i, ln in enumerate(lines, 1) if ln != ln.rstrip(" \r")] == []
        assert calls_without_encoding(fpath) == []
        assert mac_paths(fpath) == []
        assert strings_pointing_outside(fpath) == []
        assert private_words(text) == [] and sensor_words(text) == []

        tree = ast.parse(text)
        for node in ast.walk(tree):
            if isinstance(node, ast.ExceptHandler):
                assert node.type is not None, f"{fname}:{node.lineno} 出现裸 except"
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                defaults = [*node.args.defaults, *(d for d in node.args.kw_defaults if d is not None)]
                assert not any(isinstance(d, (ast.List, ast.Dict, ast.Set)) for d in defaults)

    this_file = Path(__file__).resolve()
    this_txt = this_file.read_text(encoding="utf-8")
    assert len(this_txt.splitlines()) < 800
    assert calls_without_encoding(this_file) == []
    assert private_words(this_txt) == [] and sensor_words(this_txt) == []
    assert layer_violations(PKG, "core", set(), ("furdf.core",)) == []

    # 严格校验 step_materials 仅依赖 (vec, diag, names, structure, schema) 子集，且位于 draft_gen 之前
    allowed_for_step_mat = {"vec", "diag", "names", "structure", "schema", "step_materials"}
    sm_path = core_dir / "step_materials.py"
    for imp in imported_modules(sm_path) | dynamic_imports(sm_path):
        if imp.startswith("furdf.core.") and imp != "furdf.core":
            other = imp.split(".")[2]
            assert other in allowed_for_step_mat, f"step_materials 违规依赖了 {other}"

    order_list = list(CORE_ORDER)
    if "step_materials" not in order_list:
        order_list.insert(order_list.index("draft_gen"), "step_materials")
    rank = {name: i for i, name in enumerate(order_list)}
    for mod_name in ("step_materials", "draft_gen", "step_probe_src", "step_import"):
        mpath = core_dir / f"{mod_name}.py"
        me_rank = rank[mod_name]
        for imp in imported_modules(mpath) | dynamic_imports(mpath):
            if imp.startswith("furdf.core.") and imp != "furdf.core":
                other = imp.split(".")[2]
                assert other in rank and (other == mod_name or rank[other] < me_rank), f"{mod_name} -> {other}"


# ================================================================ 2. 六大材料族关键词识别与中英/驼峰边界测试

@pytest.mark.parametrize(
    ("part_name", "want_family", "want_density"),
    [
        # 铝合金 2.70
        ("底盘基板_6061", "aluminum", 2.70),
        ("立柱_7075-T6", "aluminum", 2.70),
        ("侧板_5052", "aluminum", 2.70),
        ("法兰_2A12", "aluminum", 2.70),
        ("Al6061Bracket", "aluminum", 2.70),
        ("al7075_arm", "aluminum", 2.70),
        ("铝合金连接座", "aluminum", 2.70),
        ("上层铝板", "aluminum", 2.70),
        ("加工铝件_02", "aluminum", 2.70),
        ("2020铝型材", "aluminum", 2.70),
        ("3040铝型材", "aluminum", 2.70),  # 绝不把 3040 误判为 304 钢
        ("AluminumMount", "aluminum", 2.70),
        ("chassis_aluminium", "aluminum", 2.70),
        # 钢 / 不锈钢 7.85
        ("主轴_SUS304", "steel", 7.85),
        ("销轴_sus316", "steel", 7.85),
        ("SS304_Pin", "steel", 7.85),
        ("shaft_304ss", "steel", 7.85),
        ("bolt_316ss", "steel", 7.85),
        ("304不锈钢轴", "steel", 7.85),
        ("316不锈钢挡圈", "steel", 7.85),
        ("不锈钢法兰盘", "steel", 7.85),
        ("传动轴_45钢", "steel", 7.85),
        ("齿轮轴_45#", "steel", 7.85),
        ("底座焊件_Q235", "steel", 7.85),
        ("复位弹簧钢片", "steel", 7.85),
        ("轴承钢衬圈", "steel", 7.85),
        ("StainlessShaft", "steel", 7.85),
        ("SteelPlate", "steel", 7.85),
        # 钛合金 4.43
        ("小臂连杆_TC4", "titanium", 4.43),
        ("TC4Arm", "titanium", 4.43),
        ("Ti6Al4VBracket", "titanium", 4.43),
        ("ti-6al-4v_pin", "titanium", 4.43),
        ("钛合金关节座", "titanium", 4.43),
        ("下层钛板", "titanium", 4.43),
        ("TitaniumClevis", "titanium", 4.43),
        # 铜 / 黄铜 8.50
        ("六角螺柱_H59", "copper", 8.50),
        ("h62_washer", "copper", 8.50),
        ("自润滑黄铜套", "copper", 8.50),
        ("导电紫铜排", "copper", 8.50),
        ("法兰铜套", "copper", 8.50),
        ("M3隔离铜柱", "copper", 8.50),
        ("BrassBushing", "copper", 8.50),
        ("copper_spacer", "copper", 8.50),
        # 碳纤维 1.60
        ("碳纤维机臂", "carbon_fiber", 1.60),
        ("碳纤加强板", "carbon_fiber", 1.60),
        ("上盖碳板_2mm", "carbon_fiber", 1.60),
        ("机臂碳管_D16", "carbon_fiber", 1.60),
        ("carbon_fiber_deck", "carbon_fiber", 1.60),
        ("carbon-fiber-tube", "carbon_fiber", 1.60),
        ("CarbonFiberArm", "carbon_fiber", 1.60),
        ("cfrp_rib", "carbon_fiber", 1.60),
        ("cf_plate", "carbon_fiber", 1.60),
        ("cf-arm", "carbon_fiber", 1.60),
        ("CFPlate", "carbon_fiber", 1.60),
        ("tube_cf", "carbon_fiber", 1.60),
        ("侧边CF板", "carbon_fiber", 1.60),
        ("CF", "carbon_fiber", 1.60),
        # 工程塑料 / 3D 打印 1.20
        ("外壳_PLA", "plastic", 1.20),
        ("PlaMount", "plastic", 1.20),
        ("PLA+护罩", "plastic", 1.20),
        ("PETG固定夹", "plastic", 1.20),
        ("ABS_Shell", "plastic", 1.20),
        ("ABSCover", "plastic", 1.20),
        ("上盖_ABS", "plastic", 1.20),
        ("PA12齿轮", "plastic", 1.20),
        ("PA66线夹", "plastic", 1.20),
        ("POM惰轮", "plastic", 1.20),
        ("DelrinRoller", "plastic", 1.20),
        ("NylonSpacer", "plastic", 1.20),
        ("PEEK隔热垫", "plastic", 1.20),
        ("尼龙滚轮", "plastic", 1.20),
        ("赛钢滑块", "plastic", 1.20),
        ("腕部壳_打印版", "plastic", 1.20),
        ("相机罩_打印件", "plastic", 1.20),
        ("3D打印支架", "plastic", 1.20),
        ("光敏树脂外壳", "plastic", 1.20),
    ],
)
def test_keyword_material_families_and_camel_bilingual_boundaries(part_name: str, want_family: str, want_density: float):
    got = step_materials.match_material_keyword(part_name)
    assert got is not None, f"{part_name!r} 未命中任何材料族"
    fam, _lbl, dens, kw = got
    assert fam == want_family
    assert dens == pytest.approx(want_density)
    assert kw


@pytest.mark.parametrize(
    "trap_name",
    [
        "platform",
        "Platform_Base",
        "TOP_PLATFORM",
        "display",
        "OLEDDisplay",
        "display_holder",
        "template",
        "drill_template",
        "planetary_gearbox",
        "planet_carrier",
        "backplane",
        "plate_bracket",
        "label",
        "cable_clip",
        "table_mount",
        "camera",
        "USB_Camera",
        "webcam_bracket",
        "abs_encoder",
        "ABS_Encoder_Ring",
        "encoder_abs",
        "AbsEncoder",
        "abs_pos_sensor",
        "磁编_abs",
        "absolute_encoder",
        "shock_absorber",
        "tabs",
        "slabs",
        "part_1304",
        "part_304",
        "node_316",
        "bearing_6304",
        "3040_profile",
        "part_16061",
        "id_70750",
        "a3cf91",
        "224f4883-cf-01",
        "0xcf",
        "cfg_board",
        "pommel",
    ],
)
def test_keyword_false_positive_traps_never_trigger(trap_name: str):
    assert step_materials.match_material_keyword(trap_name) is None, f"误判陷阱 {trap_name!r} 不应触发任何材质推断"


# ================================================================ 3. 跳过已有 XCAF/Fusion 密度 + 重名路径消歧 + step_draft.toml 校验

def test_infer_skips_fusion_and_xcaf_bodies_and_step_draft_passes_check(tmp_path):
    step_def_mat = step_import.DEFAULT_STEP_MATERIAL
    sb = SceneBuilder("hybrid_mat_rig.step")

    # 1) 已带真实 STEP XCAF 密度（Aluminum 7075, 2.81 g/cm³），即便名字含 "不锈钢" 也绝不能被关键词覆盖！
    sb.place(
        sb.component("已设XCAF密度_不锈钢名板", [box((100, 80, 10), density_g_cm3=2.81, material="Aluminum 7075")]),
        xyz=(0, 0, 5), index=1,
    )
    # 2) 已带 Fusion 材质（"钢", 7.85 g/cm³），即便名字含 "PLA" 也绝不能覆盖！
    sb.place(
        sb.component("Fusion钢件_PLA名", [box((40, 40, 10), density_g_cm3=7.85, material="钢")]),
        xyz=(80, 0, 5), index=1,
    )
    # 3) 跨两个子装配重名的 STEP 默认零件："侧板_6061:1" -> 必须自动用 { path = [...] } 消歧，且归入同一 2.7 g/cm³ [[mass]]
    sub_l = sb.place(sb.component("左模组"), xyz=(0, 60, 20), index=1)
    sub_r = sb.place(sb.component("右模组"), xyz=(0, -60, 20), index=1)
    plate_6061 = sb.component("侧板_6061", [box((60, 10, 30), density_g_cm3=1.0, material=step_def_mat)])
    sb.place(plate_6061, parent=sub_l, index=1)
    sb.place(plate_6061, parent=sub_r, index=1)

    # 4) 其余 5 类材质代表零件 + 3 个误判陷阱零件（全部处于 STEP 默认 1.0 g/cm³）
    sb.place(sb.component("主轴_SUS304", [cyl(8, 50, axis="z", density_g_cm3=1.0, material=step_def_mat)]), xyz=(20, 0, 30), index=1)
    sb.place(sb.component("连杆_TC4", [box((50, 12, 8), density_g_cm3=1.0, material=step_def_mat)]), xyz=(40, 20, 30), index=1)
    sb.place(sb.component("隔离铜柱_H59", [cyl(3, 20, axis="z", density_g_cm3=1.0, material=step_def_mat)]), xyz=(40, -20, 30), index=1)
    sb.place(sb.component("机臂_CF_Plate", [box((80, 20, 3), density_g_cm3=1.0, material=step_def_mat)]), xyz=(-40, 20, 30), index=1)
    sb.place(sb.component("护罩_PLA", [box((30, 30, 15), density_g_cm3=1.0, material=step_def_mat)]), xyz=(-40, -20, 30), index=1)

    # 多实体混合零件：实体 0 已有 XCAF 钢密度 7.85，实体 1 仍为 STEP 默认且名为 "铝衬套_7075"
    sb.place(
        sb.component(
            "复合轴承座",
            [
                box((20, 20, 10), name="钢芯", density_g_cm3=7.85, material="Steel XCAF"),
                box((30, 30, 10), center=(0, 0, 12), name="铝衬套_7075", density_g_cm3=1.0, material=step_def_mat),
            ],
        ),
        xyz=(0, 0, 50), index=1,
    )

    # 误判陷阱零件（保持 STEP 默认 1.0 g/cm³）
    sb.place(sb.component("Platform_Deck", [box((50, 50, 5), density_g_cm3=1.0, material=step_def_mat)]), xyz=(0, 0, -10), index=1)
    sb.place(sb.component("abs_encoder", [cyl(10, 6, axis="z", density_g_cm3=1.0, material=step_def_mat)]), xyz=(30, 30, -10), index=1)
    sb.place(sb.component("part_1304", [box((10, 10, 10), density_g_cm3=1.0, material=step_def_mat)]), xyz=(-30, 30, -10), index=1)

    raw_dict = sb.to_dict()
    raw_dict["document"]["data_id"] = "step:0123456789abcdef"
    raw_dict["document"]["default_material"] = step_def_mat
    st = structure.loads(raw_dict)

    hints = step_materials.infer_part_materials(st)
    hint_paths = {(" > ".join(h.path), h.body_name, h.family, h.density_g_cm3) for h in hints}
    assert hint_paths == {
        ("左模组:1 > 侧板_6061:1", None, "aluminum", 2.70),
        ("右模组:1 > 侧板_6061:1", None, "aluminum", 2.70),
        ("主轴_SUS304:1", None, "steel", 7.85),
        ("连杆_TC4:1", None, "titanium", 4.43),
        ("隔离铜柱_H59:1", None, "copper", 8.50),
        ("机臂_CF_Plate:1", None, "carbon_fiber", 1.60),
        ("护罩_PLA:1", None, "plastic", 1.20),
        ("复合轴承座:1", "铝衬套_7075", "aluminum", 2.70),
    }

    mat_summary = step_materials.summarize_step_materials(st, hints)
    assert mat_summary["xcaf_bodies"] == 3  # Aluminum 7075 + 钢 + Steel XCAF
    assert mat_summary["inferred_parts"] == 8
    assert "STEP 内嵌密度 3 个实体" in mat_summary["summary"]
    assert "按零件名推断 8 处材料" in mat_summary["summary"]

    # 生成 step_draft.toml 并校验 0 错误通过 check，且多实体/重名路径消歧精确计算质量！
    work = tmp_path / "hybrid_ws"
    (work / "cache").mkdir(parents=True, exist_ok=True)
    structure.save(st, work / "cache" / "structure.json")
    draft_path = fill.write_step_draft(work, st, TOOL)
    draft_txt = draft_path.read_text(encoding="utf-8")

    assert '{ path = ["左模组:1", "侧板_6061:1"] }' in draft_txt
    assert '{ path = ["右模组:1", "侧板_6061:1"] }' in draft_txt
    assert 'body = "铝衬套_7075"' in draft_txt
    for trap in ("Platform_Deck", "abs_encoder", "part_1304", "已设XCAF密度_不锈钢名板", "Fusion钢件_PLA名"):
        for m_blk in tomllib.loads(draft_txt).get("mass", []):
            assert trap not in json.dumps(m_blk, ensure_ascii=False)

    assert cli.main(["check", "--config", str(draft_path)]) == 0

    d_cfg, d_res = Diagnostics(), Diagnostics()
    cfg = config.load_config(draft_path, d_cfg)
    assert cfg is not None and not d_cfg.has_errors
    lib = sensor_lib.load_library(TOOL / "sensors", None, Diagnostics())
    motors = motor_lib.load_motors(TOOL / "motors", None, Diagnostics())
    res = resolve.resolve_plan(cfg, st, lib, (), d_res, motors=motors)
    assert res is not None and not d_res.has_errors

    # 校验复合轴承座的实体 0 保留 XCAF 7.85 g/cm³，实体 1 应用规则 2.70 g/cm³，绝未误覆盖实体 0！
    comp_inst = next(i.id for i in st.instances if i.name == "复合轴承座:1")
    want_b0_kg = (20.0 * 20.0 * 10.0) * 7.85 * 1e-6
    want_b1_kg = (30.0 * 30.0 * 10.0) * 2.70 * 1e-6
    rules = mass.rules_from_config(cfg, lib)
    finder = draft_gen.Finder(st, Diagnostics())
    owner = {(i.id, b.index): "base_link" for i in st.instances[1:] for b in st.component_of(i.id).bodies}
    bm_list = mass.body_masses(st, owner, rules, finder, Diagnostics())
    bm_by_leaf = {(b.inst, b.body): b for b in bm_list}
    assert bm_by_leaf[(comp_inst, 0)].layer == "material"
    assert bm_by_leaf[(comp_inst, 0)].mass_kg == pytest.approx(want_b0_kg, rel=1e-6)
    assert bm_by_leaf[(comp_inst, 1)].layer == "rule"
    assert bm_by_leaf[(comp_inst, 1)].mass_kg == pytest.approx(want_b1_kg, rel=1e-6)


# ================================================================ 4. PROBE_SRC 内置密度单位归一化与越界过滤单测

def test_probe_xcaf_density_unit_normalization_and_bounds():
    tree = ast.parse(step_probe_src.PROBE_SRC)
    picked: list[ast.stmt] = []
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "SYNTH_MAT_RE" for t in node.targets):
            picked.append(node)
        elif isinstance(node, ast.FunctionDef) and node.name in ("fnum", "clean_material_name", "normalize_xcaf_density"):
            picked.append(node)
    mod_ast = ast.Module(body=picked, type_ignores=[])
    ns: dict = {"math": math, "re": re}
    exec(compile(mod_ast, "step_probe_mat_unit", "exec"), ns)
    norm_fn = ns["normalize_xcaf_density"]
    clean_fn = ns["clean_material_name"]

    # g/cm³ 原生范围
    assert norm_fn(2.70, "gram per cubic centimetre") == pytest.approx(2.70)
    assert norm_fn(7.85, "g/cm^3") == pytest.approx(7.85)
    assert norm_fn(0.05, "") == pytest.approx(0.05)
    assert norm_fn(30.0, "") == pytest.approx(30.0)

    # SI kg/m³ (100 .. 30000) -> 自动除以 1000 转为 g/cm³
    assert norm_fn(2700.0, "kilogram per cubic metre") == pytest.approx(2.70)
    assert norm_fn(7850.0, "") == pytest.approx(7.85)
    assert norm_fn(100.0, "kg/m^3") == pytest.approx(0.10)
    assert norm_fn(30000.0, "kg/m^3") == pytest.approx(30.0)

    # OpenCASCADE 读取 SI_UNIT(.KILO.,.GRAM.) STEP 时的 1e-3 缩放值还原，且绝不把显式 g/cm³ 的 0.01 误放大
    assert norm_fn(0.0027, "density", "POSITIVE_RATIO_MEASURE", kilo_gram_step=True) == pytest.approx(2.70)
    assert norm_fn(0.00785, "kilogram per cubic metre", "", kilo_gram_step=False) == pytest.approx(7.85)
    assert norm_fn(2.7e-6, "kilogram per cubic millimetre", "") == pytest.approx(2.70)
    assert norm_fn(0.01, "gram per cubic centimetre", "", kilo_gram_step=True) is None
    assert norm_fn(0.01, "", "", kilo_gram_step=False) is None

    # 非法/越界值全部返回 None
    for bad in (0.0, -1.0, -2700.0, 0.04, 35.0, 99.0, 35000.0, math.nan, math.inf, -math.inf, "bad"):
        assert norm_fn(bad, "", "") is None

    assert clean_fn("  Aluminum 6061 ") == "Aluminum 6061"
    for empty_nm in ("", "   ", "NONE", "null", "Undefined", "UNKNOWN", "?", "-"):
        assert clean_fn(empty_nm) == ""


# ================================================================ 5. 真 OpenCASCADE (OCP) XCAF 材料 STEP 端到端往返测试

def test_real_ocp_xcaf_material_step_roundtrip_mass_inertia_and_draft_check(tmp_path, capsys):
    ocp_py = step_import.find_ocp_python()
    if ocp_py is None:
        pytest.skip("本机未找到装有 OpenCASCADE (OCP) 的 Python")

    gen_py = tmp_path / "gen_xcaf_mat.py"
    gen_args = tmp_path / "gen_xcaf_args.json"
    main_step = tmp_path / "xcaf_mat_robot.step"
    si_raw_step = tmp_path / "sw_si_raw.step"
    gen_py.write_text(OCP_XCAF_MAT_STEP_SRC, encoding="utf-8")
    gen_args.write_text(json.dumps({"main": str(main_step), "si": str(si_raw_step)}), encoding="utf-8")
    r = subprocess.run([*ocp_py, str(gen_py), str(gen_args)], capture_output=True, text=True, encoding="utf-8", timeout=120)
    assert r.returncode == 0 and main_step.is_file() and si_raw_step.is_file(), r.stdout + "\n" + r.stderr

    # 1) 导入含 XCAF 材料的装配体 STEP
    work = tmp_path / "xcaf_ws"
    diags = Diagnostics()
    summary = step_import.import_step(main_step, work, TOOL, diags)
    assert not diags.has_errors, diags.format_text()
    assert summary is not None
    assert summary["xcaf_materials"] == 4      # 底座基板 (2.70) + 立柱支座 (7850->7.85) + 连接法兰 (匿名 4.43) + 定位销 (实例级 8.50)
    assert summary["inferred_materials"] == 1  # 护罩_PLA -> 1.20（Platform_Mount 既被过滤 0.01 也不触发 PLA！）
    assert "STEP 内嵌密度 4 个实体" in summary["material_summary"]
    assert "按零件名推断 1 处材料" in summary["material_summary"]

    st = structure.load(work / "cache" / "structure.json")
    by_name = {i.name: st.component_of(i.id).bodies[0] for i in st.instances[1:]}

    # a. 偏心铝合金基板（100 x 60 x 20 mm，局部质心 (25, -15, 10)，2.70 g/cm³）：严格检验质量与全部 6 个惯量分量同步缩放！
    al_body = by_name["底座基板:1"]
    assert al_body.phys is not None
    assert al_body.phys.material == "Aluminum 6061"
    assert al_body.phys.density_g_cm3 == pytest.approx(2.70)
    want_al_vol = 100.0 * 60.0 * 20.0
    want_al_mass = want_al_vol * 2.70 * 1e-6
    assert al_body.phys.volume_mm3 == pytest.approx(want_al_vol, rel=1e-4)
    assert al_body.phys.props.mass_kg == pytest.approx(want_al_mass, rel=1e-4)
    assert al_body.phys.props.com == pytest.approx((25.0, -15.0, 10.0), abs=1e-3)
    want_al_i_origin = mass.parallel(mass.box_inertia(want_al_mass, (100.0, 60.0, 20.0)), want_al_mass, (25.0, -15.0, 10.0))
    assert al_body.phys.props.inertia == pytest.approx(want_al_i_origin, rel=1e-4, abs=1e-6)
    unit_al_i_origin = mass.parallel(mass.box_inertia(want_al_vol * 1e-6, (100.0, 60.0, 20.0)), want_al_vol * 1e-6, (25.0, -15.0, 10.0))
    assert al_body.phys.props.inertia == pytest.approx(tuple(v * 2.70 for v in unit_al_i_origin), rel=1e-4, abs=1e-6)

    # b. SI kg/m³ (7850.0) 不锈钢圆柱（R=15, H=40 mm，局部质心 (0, 0, 20)）-> 归一化为 7.85 g/cm³
    st_body = by_name["立柱支座:1"]
    assert st_body.phys is not None
    assert st_body.phys.material == "Stainless 304"
    assert st_body.phys.density_g_cm3 == pytest.approx(7.85)
    want_st_vol = math.pi * 15.0 ** 2 * 40.0
    want_st_mass = want_st_vol * 7.85 * 1e-6
    assert st_body.phys.props.mass_kg == pytest.approx(want_st_mass, rel=1e-4)
    i_perp = want_st_mass * (3.0 * 15.0 ** 2 + 40.0 ** 2) / 12.0
    i_zz = want_st_mass * (15.0 ** 2) / 2.0
    want_st_i_origin = mass.parallel((i_perp, i_perp, i_zz, 0.0, 0.0, 0.0), want_st_mass, (0.0, 0.0, 20.0))
    assert st_body.phys.props.inertia == pytest.approx(want_st_i_origin, rel=1e-3, abs=1e-6)

    # c. 匿名 XCAF 材质 -> "STEP (4.43 g/cm³)"；d. 越界 0.01 g/cm³ -> 回退默认 1.0 g/cm³；e. 无材质零件 -> 保持默认 1.0 g/cm³
    ti_body = by_name["连接法兰:1"]
    assert ti_body.phys is not None and ti_body.phys.material == "STEP (4.43 g/cm³)"
    assert ti_body.phys.density_g_cm3 == pytest.approx(4.43)
    assert ti_body.phys.props.mass_kg == pytest.approx((20.0 * 20.0 * 15.0) * 4.43 * 1e-6, rel=1e-4)

    bad_body = by_name["Platform_Mount:1"]
    assert bad_body.phys is not None and bad_body.phys.material == step_import.DEFAULT_STEP_MATERIAL
    assert bad_body.phys.density_g_cm3 == pytest.approx(1.0)

    pla_body = by_name["护罩_PLA:1"]
    assert pla_body.phys is not None and pla_body.phys.material == step_import.DEFAULT_STEP_MATERIAL
    assert pla_body.phys.density_g_cm3 == pytest.approx(1.0)

    pin_body = by_name["定位销:1"]
    assert by_name["定位销:2"] is pin_body
    assert pin_body.phys is not None and pin_body.phys.material == "Brass H59"
    assert pin_body.phys.density_g_cm3 == pytest.approx(8.50)
    want_pin_mass = (math.pi * 5.0 ** 2 * 20.0) * 8.50 * 1e-6
    assert pin_body.phys.props.mass_kg == pytest.approx(want_pin_mass, rel=1e-4)

    # f. 核对 step_draft.toml 仅为 "护罩_PLA:1" 生成 [[mass]] (1.2 g/cm³)，0 错误通过 furdf check，且构建出的 URDF 整机质量精确吻合！
    draft_path = work / "step_draft.toml"
    draft_txt = draft_path.read_text(encoding="utf-8")
    parsed_draft = tomllib.loads(draft_txt)
    assert parsed_draft["mass"] == [{"parts": ["护罩_PLA:1"], "density_g_cm3": 1.2}]

    capsys.readouterr()
    assert cli.main(["check", "--config", str(draft_path)]) == 0
    assert "0 个错误" in capsys.readouterr().out

    formal_path = work / "xcaf_mat_robot.toml"
    formal_path.write_text(draft_txt, encoding="utf-8")
    pipeline.reset()
    assert cli.main(["build", "--config", str(formal_path), "--until", "urdf"]) == 0
    doc = urdf.read_urdf(work / "xcaf_mat_robot.urdf")
    want_total_kg = (
        want_al_mass
        + want_st_mass
        + (20.0 * 20.0 * 15.0) * 4.43 * 1e-6
        + (24.0 * 24.0 * 10.0) * 1.0 * 1e-6
        + (40.0 * 30.0 * 10.0) * 1.20 * 1e-6
        + 2.0 * want_pin_mass
    )
    assert sum(inr.mass for inr in doc.inertials.values()) == pytest.approx(want_total_kg, rel=1e-4)

    # 2) 验证真实 SolidWorks/FreeCAD 风格 ISO-10303 SI DERIVED_UNIT (SI_UNIT(.KILO.,.GRAM.)^1 * SI_UNIT($,.METRE.)^-3, 2700.) STEP 文件
    sw_txt = si_raw_step.read_text(encoding="utf-8")
    sw_txt = re.sub(r"DERIVED_UNIT_ELEMENT\((#\d+),3\.\);", r"DERIVED_UNIT_ELEMENT(\1,1.);", sw_txt)
    sw_txt = re.sub(r"DERIVED_UNIT_ELEMENT\((#\d+),2\.\);", r"DERIVED_UNIT_ELEMENT(\1,-3.);", sw_txt)
    sw_txt = sw_txt.replace("SI_UNIT($,.GRAM.)", "SI_UNIT(.KILO.,.GRAM.)")
    sw_txt = sw_txt.replace("SI_UNIT(.CENTI.,.METRE.)", "SI_UNIT($,.METRE.)")
    sw_txt = sw_txt.replace("POSITIVE_RATIO_MEASURE(2.7)", "POSITIVE_RATIO_MEASURE(2700.)")
    sw_step = tmp_path / "solidworks_si_kgm3.step"
    sw_step.write_text(sw_txt, encoding="utf-8")

    sw_work = tmp_path / "sw_ws"
    d_sw = Diagnostics()
    sum_sw = step_import.import_step(sw_step, sw_work, TOOL, d_sw)
    assert not d_sw.has_errors and sum_sw is not None
    assert sum_sw["xcaf_materials"] == 1 and sum_sw["inferred_materials"] == 0
    st_sw = structure.load(sw_work / "cache" / "structure.json")
    b_sw = st_sw.component_of(1).bodies[0]
    assert b_sw.phys is not None
    assert b_sw.phys.material == "6061 Alloy"
    assert b_sw.phys.density_g_cm3 == pytest.approx(2.70)
    assert b_sw.phys.props.mass_kg == pytest.approx((50.0 * 40.0 * 10.0) * 2.70 * 1e-6, rel=1e-4)

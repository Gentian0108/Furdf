"""0.9.7 STEP 导入初始配置骨架（step_draft.toml）与 fill / draft_gen / step_probe_src / step_import 模块化测试。"""
from __future__ import annotations

import ast
import json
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
    motor_lib,
    pipeline,
    resolve,
    schema,
    sensor_lib,
    step_import,
    step_probe_src,
    structure,
    urdf,
)
from furdf.core.diag import Diagnostics
from furdf.core.schema import Key
from helpers.imports import CORE_ORDER, imported_modules
from helpers.private import private_words, sensor_words
from helpers.tools import TOOL
from unit.test_guards import PKG, calls_without_encoding, dynamic_imports, layer_violations, mac_paths
from unit.test_selfcontained import strings_pointing_outside

OWNED_CORE_FILES: tuple[tuple[str, int], ...] = (
    ("draft_gen.py", 860),
    ("fill.py", 600),
    ("step_probe_src.py", 860),
    ("step_import.py", 550),
    ("cli.py", 620),
)

OCP_DUP_SUBASM_STEP_SRC = '''"""用真 OpenCASCADE (OCP) 生成跨父级重名 "RS00" / "相机" + 内置 D435 + 变体电机 + 从动拨盘的多子装配机器人 STEP。"""
import sys

from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_ColorSurf, XCAFDoc_DocumentTool


def make_step(out_path: str) -> None:
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    def named_part(shape, name: str, rgb: tuple[float, float, float]):
        lbl = st.AddShape(shape, False)
        TDataStd_Name.Set_s(lbl, TCollection_ExtendedString(name, True))
        ct.SetColor(lbl, Quantity_Color(rgb[0], rgb[1], rgb[2], Quantity_TOC_sRGB), XCAFDoc_ColorSurf)
        return lbl

    def new_asm(name: str):
        lbl = st.NewShape()
        TDataStd_Name.Set_s(lbl, TCollection_ExtendedString(name, True))
        return lbl

    def place(parent, child, x: float = 0.0, y: float = 0.0, z: float = 0.0) -> None:
        tr = gp_Trsf()
        tr.SetTranslation(gp_Vec(x, y, z))
        st.AddComponent(parent, child, TopLoc_Location(tr))

    root = new_asm("双子装重名机械臂总装_097")
    sub_base = new_asm("MA01-01 (底座总成)")
    sub_upper = new_asm("MA01-02 (大臂总成)")
    sub_wrist = new_asm("MA01-03 (腕部总成)")

    # 共享复用组件：在不同子装配下均会产生短实例名 "RS00电机:1" 与 "相机:1"！
    rs00_shape = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 26.0, 28.0).Shape()
    rs00_lbl = named_part(rs00_shape, "RS00电机", (0.20, 0.22, 0.25))

    brg_shape = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 20.0, 8.0).Shape()
    brg_lbl = named_part(brg_shape, "交叉滚子轴承 RB3010", (0.72, 0.75, 0.78))

    cam_shape = BRepPrimAPI_MakeBox(gp_Pnt(-15.0, -15.0, 0.0), 30.0, 30.0, 22.0).Shape()
    cam_lbl = named_part(cam_shape, "相机", (0.15, 0.15, 0.18))

    # 精确匹配内置传感器 realsense_d435（90.0 x 25.0 x 25.05 mm）
    d435_shape = BRepPrimAPI_MakeBox(gp_Pnt(-45.0, -12.5, -25.05), 90.0, 25.0, 25.05).Shape()
    d435_lbl = named_part(d435_shape, "D435_Solid", (0.65, 0.68, 0.72))

    # 底座总成：底板 + DM-J4310P-2EC 24V（精确匹配内置电机）+ 轴承 + RS00电机:1 + 相机:1 + 供弹拨盘轮
    plate_lbl = named_part(BRepPrimAPI_MakeBox(gp_Pnt(-80.0, -80.0, 0.0), 160.0, 160.0, 18.0).Shape(), "底盘底板", (0.30, 0.34, 0.40))
    dm_exact_lbl = named_part(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 24.0, 30.0).Shape(),
        "DM-J4310P-2EC 24V",
        (0.18, 0.52, 0.84),
    )
    dial_lbl = named_part(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 18.0, 10.0).Shape(),
        "供弹拨盘轮",
        (0.25, 0.70, 0.45),
    )
    place(sub_base, plate_lbl, 0.0, 0.0, 0.0)
    place(sub_base, dm_exact_lbl, 0.0, 0.0, 20.0)
    place(sub_base, brg_lbl, 0.0, 0.0, 52.0)
    place(sub_base, rs00_lbl, 55.0, 0.0, 20.0)
    place(sub_base, brg_lbl, 55.0, 0.0, 50.0)
    place(sub_base, cam_lbl, 65.0, 50.0, 20.0)
    place(sub_base, dial_lbl, -55.0, -45.0, 20.0)

    # 大臂总成：大臂梁 + RS00电机:1（第二个父级下的同名实例！）+ 同轴轴承 + DM-J4310-48V（电压变体警告）
    upper_beam_lbl = named_part(BRepPrimAPI_MakeBox(gp_Pnt(-20.0, -18.0, 0.0), 120.0, 36.0, 28.0).Shape(), "大臂主梁", (0.82, 0.46, 0.16))
    dm_var_lbl = named_part(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 22.0, 26.0).Shape(),
        "DM-J4310-48V",
        (0.85, 0.35, 0.20),
    )
    place(sub_upper, upper_beam_lbl, 0.0, 0.0, 0.0)
    place(sub_upper, rs00_lbl, 0.0, 0.0, 30.0)
    place(sub_upper, brg_lbl, 0.0, 0.0, 60.0)
    place(sub_upper, dm_var_lbl, 90.0, 0.0, 30.0)
    place(sub_upper, brg_lbl, 90.0, 0.0, 58.0)

    # 腕部总成：腕架 + RS00电机:1（第三个父级下的同名实例！）+ 同轴轴承 + 相机:1（第二个父级下的同名相机！）+ D435_Solid:1
    wrist_body_lbl = named_part(BRepPrimAPI_MakeBox(gp_Pnt(-22.0, -22.0, 0.0), 44.0, 44.0, 20.0).Shape(), "腕部支架", (0.42, 0.48, 0.56))
    place(sub_wrist, wrist_body_lbl, 0.0, 0.0, 0.0)
    place(sub_wrist, rs00_lbl, 0.0, 0.0, 22.0)
    place(sub_wrist, brg_lbl, 0.0, 0.0, 52.0)
    place(sub_wrist, cam_lbl, 0.0, 36.0, 22.0)
    place(sub_wrist, d435_lbl, 35.0, -35.0, 50.0)

    place(root, sub_base, 0.0, 0.0, 0.0)
    place(root, sub_upper, 0.0, 0.0, 90.0)
    place(root, sub_wrist, 90.0, 0.0, 180.0)
    st.UpdateAssemblies()

    Interface_Static.SetCVal_s("write.step.unit", "MM")
    Interface_Static.SetCVal_s("write.step.schema", "AP214")
    writer = STEPCAFControl_Writer()
    writer.SetNameMode(True)
    writer.SetColorMode(True)
    assert writer.Transfer(doc, STEPControl_AsIs)
    writer.Write(out_path)


if __name__ == "__main__":
    make_step(sys.argv[1])
'''


def _assert_draft_resolves_zero_errors(draft_text: str, st: structure.Structure, work_dir: Path) -> tuple[config.Config, resolve.Resolved]:
    work_dir.mkdir(parents=True, exist_ok=True)
    (work_dir / "cache").mkdir(parents=True, exist_ok=True)
    structure.save(st, work_dir / "cache" / "structure.json")
    draft_path = work_dir / fill.STEP_DRAFT_TOML
    draft_path.write_text(draft_text, encoding="utf-8", newline="\n")

    d_cfg = Diagnostics()
    cfg = config.load_config(draft_path, d_cfg)
    assert cfg is not None and not d_cfg.has_errors, d_cfg.format_text()

    lib = sensor_lib.load_library(TOOL / "sensors", None, Diagnostics())
    motors = motor_lib.load_motors(TOOL / "motors", work_dir / "motors", Diagnostics())
    d_res = Diagnostics()
    res = resolve.resolve_plan(cfg, st, lib, (), d_res, motors=motors)
    assert res is not None and not d_res.has_errors, d_res.format_text()
    assert not any(c.startswith("E") for c in d_res.codes()), d_res.format_text()

    assert cli.main(["check", "--config", str(draft_path)]) == 0
    return cfg, res


# ---------------------------------------------------------------- 1. 模块化拆分、行宽行数、前向依赖与代码卫生守卫

def test_modular_line_counts_formatting_and_forward_core_order():
    core_dir = PKG / "core"
    for fname, max_lines in OWNED_CORE_FILES:
        fpath = core_dir / fname
        assert fpath.is_file(), f"缺少核心模块 {fname}"
        raw = fpath.read_bytes()
        assert raw.endswith(b"\n") and not raw.endswith(b"\n\n"), f"{fname} 末尾换行不规范"
        text = raw.decode("utf-8")
        lines = text.splitlines()
        assert len(lines) < max_lines, f"{fname} 行数 {len(lines)} 超过上限 {max_lines}"
        assert "\t" not in text, f"{fname} 含有制表符"
        bad_ws = [idx for idx, ln in enumerate(lines, 1) if ln != ln.rstrip(" \r")]
        assert bad_ws == [], f"{fname} 含行尾空白：{bad_ws}"
        assert calls_without_encoding(fpath) == []
        assert mac_paths(fpath) == []
        assert strings_pointing_outside(fpath) == []
        assert private_words(text) == []
        assert sensor_words(text) == []

        # 检查零可变默认参数
        tree = ast.parse(text)
        for node in ast.walk(tree):
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                defaults = [*node.args.defaults, *(d for d in node.args.kw_defaults if d is not None)]
                assert not any(isinstance(d, (ast.List, ast.Dict, ast.Set)) for d in defaults), f"{fname}:{node.name} 含可变默认参数"

    this_file = Path(__file__).resolve()
    this_txt = this_file.read_text(encoding="utf-8")
    assert len(this_txt.splitlines()) < 800
    assert calls_without_encoding(this_file) == []
    assert private_words(this_txt) == []
    assert sensor_words(this_txt) == []
    assert layer_violations(PKG, "core", set(), ("furdf.core",)) == []

    # 校验向后兼容重导出
    assert fill.DRAFT_TOML == draft_gen.DRAFT_TOML == "fusion_draft.toml"
    assert fill.STEP_DRAFT_TOML == draft_gen.STEP_DRAFT_TOML == cli.STEP_DRAFT_TOML == "step_draft.toml"
    assert fill.draft_toml is draft_gen.draft_toml
    assert fill.step_draft_toml is draft_gen.step_draft_toml
    assert step_import.PROBE_SRC == step_probe_src.PROBE_SRC
    assert "step_draft.toml" in fill._EXCLUDED_TOML
    assert "step_draft.toml" in cli.EXCLUDED_TOML

    # 校验 integrator 合并 CORE_ORDER（..., "step_materials", "draft_gen", "fill", ..., "step_probe_src", "step_import", "cli"）后的严格前向依赖
    order_list = list(CORE_ORDER)
    if "draft_gen" not in order_list:
        order_list.insert(order_list.index("fill"), "draft_gen")
    if "step_materials" not in order_list:
        order_list.insert(order_list.index("draft_gen"), "step_materials")
    if "step_probe_src" not in order_list:
        order_list.insert(order_list.index("step_import"), "step_probe_src")
    rank = {name: i for i, name in enumerate(order_list)}

    for mod_name in ("draft_gen", "fill", "step_probe_src", "step_import", "cli"):
        mpath = core_dir / f"{mod_name}.py"
        me_rank = rank[mod_name]
        for imp in imported_modules(mpath) | dynamic_imports(mpath):
            if imp.startswith("furdf.core."):
                other = imp.split(".")[2]
                assert other in rank, f"{mod_name} 引用了未知模块 {other}"
                assert other == mod_name or rank[other] < me_rank, f"{mod_name} 反向依赖了 {other}"


# ---------------------------------------------------------------- 2. 「不自动定稿」边界与 EXCLUDED_TOML 行为

def test_non_auto_locking_boundary_for_step_draft_toml(tmp_path, capsys):
    sb = SceneBuilder("rover_rig.step")
    sb.place(sb.component("底盘座_Base", [box((160, 120, 24))]))
    sb.place(sb.component("驱动轮_Wheel", [cyl(30, 14, axis="y")]), xyz=(50, 70, 15), index=1)
    sb.place(sb.component("驱动轮_Wheel", [cyl(30, 14, axis="y")]), xyz=(50, -70, 15), index=2)
    st = sb.build()

    work = tmp_path / "ws"
    sb.write_cache(work / "cache")
    structure.save(st, work / "cache" / "structure.json")

    # 1) write_materials 本身绝不在零关节设计上生成 fusion_draft.toml 或 step_draft.toml
    written = fill.write_materials(work, st, TOOL)
    assert not (work / "fusion_draft.toml").exists()
    assert not (work / "step_draft.toml").exists()
    assert all(p.name != "step_draft.toml" for p in written)

    # 2) STEP 导入写出 step_draft.toml 后：不传 --config 运行 check / build 绝不自动把 step_draft.toml 当作正式配置定稿
    draft_path = fill.write_step_draft(work, st, TOOL)
    assert draft_path == work / "step_draft.toml" and draft_path.is_file()

    d_auto = Diagnostics()
    assert cli.find_config(None, str(work), d_auto) is None
    assert d_auto.codes() == ["E702"]
    assert cli.main(["check", "--work", str(work)]) == 1
    assert "E702" in capsys.readouterr().out

    # 即使 rerun.json 里意外记录了 step_draft.toml，不传 --config 也不会悄悄锁定它
    (work / "cache" / "rerun.json").write_text(
        json.dumps({"tool_dir": str(TOOL), "config": "step_draft.toml", "blender": None}),
        encoding="utf-8",
    )
    d_rerun = Diagnostics()
    assert cli.find_config(None, str(work), d_rerun) is None
    assert d_rerun.codes() == ["E702"]
    (work / "cache" / "rerun.json").unlink()

    # 3) 显式传入 --config step_draft.toml 时：0 错误通过 check！
    assert cli.main(["check", "--config", str(draft_path)]) == 0
    assert "0 个错误" in capsys.readouterr().out

    # 4) _only_config_axes 在仅有 step_draft.toml 时不锁定临时 front/up；用户复制为 rover_rig.toml 后优先读正式配置且永不报 E702 多配置冲突
    draft_mod = draft_path.read_text(encoding="utf-8").replace('front = "+X"', 'front = "-Y"', 1)
    draft_path.write_text(draft_mod, encoding="utf-8")
    assert fill._only_config_axes(work) == (None, None)

    formal_path = work / "rover_rig.toml"
    formal_path.write_text(draft_mod.replace('front = "-Y"', 'front = "+Y"', 1), encoding="utf-8")
    assert fill._only_config_axes(work) == ((0.0, 1.0, 0.0), (0.0, 0.0, 1.0))

    d_formal = Diagnostics()
    assert cli.find_config(None, str(work), d_formal) == formal_path
    assert not d_formal.has_errors
    assert cli.main(["check", "--work", str(work)]) == 0
    assert "0 个错误" in capsys.readouterr().out


# ---------------------------------------------------------------- 3. 多子装配重名 "RS00:1" / "相机:1" 自动路径消歧与全机构类型覆盖

def test_duplicate_rs00_and_camera_across_subassemblies_disambiguated_zero_errors(tmp_path, monkeypatch):
    sb = SceneBuilder("scene.step")  # 同时检验 "scene" 文档名自动规避 E105

    sub_base = sb.component("MA01-01 (底座总成)")
    sub_arm = sb.component("MA01-02 (RS02 打印版)")
    sub_wrist = sb.component("MA01-03 (腕部总成)")

    rs00_comp = sb.component("RS00电机", [cyl(26, 28, axis="z")])
    brg_comp = sb.component("交叉滚子轴承 RB3010", [cyl(20, 8, axis="z")])
    cam_comp = sb.component("相机", [box((30, 30, 20))])

    i_base = sb.place(sub_base, xyz=(0, 0, 0), index=1)
    sb.place(sb.component("底板", [box((180, 180, 16))]), parent=i_base, index=1)
    sb.place(rs00_comp, parent=i_base, xyz=(0, 0, 20), index=1)      # MA01-01 (底座总成):1 > RS00电机:1
    sb.place(brg_comp, parent=i_base, xyz=(0, 0, 52), index=1)
    sb.place(cam_comp, parent=i_base, xyz=(70, 0, 25), index=1)      # MA01-01 (底座总成):1 > 相机:1
    sb.place(sb.component("相机固定支架", [box((20, 20, 8))]), parent=i_base, xyz=(70, 0, 16), index=1)  # 支架绝不误判为传感器

    i_arm = sb.place(sub_arm, xyz=(0, 0, 90), index=1)
    sb.place(sb.component("大臂主梁结构", [box((120, 32, 28))]), parent=i_arm, index=1)
    sb.place(rs00_comp, parent=i_arm, xyz=(0, 0, 32), index=1)       # MA01-02 (RS02 打印版):1 > RS00电机:1（同名！）
    sb.place(brg_comp, parent=i_arm, xyz=(0, 0, 64), index=1)

    i_wrist = sb.place(sub_wrist, xyz=(100, 0, 180), index=1)
    sb.place(sb.component("腕部壳体", [box((44, 44, 22))]), parent=i_wrist, index=1)
    sb.place(rs00_comp, parent=i_wrist, xyz=(0, 0, 26), index=1)     # MA01-03 (腕部总成):1 > RS00电机:1（同名！）
    sb.place(brg_comp, parent=i_wrist, xyz=(0, 0, 58), index=1)
    sb.place(cam_comp, parent=i_wrist, xyz=(0, 35, 24), index=1)     # MA01-03 (腕部总成):1 > 相机:1（同名！）

    # 内置库精确匹配传感器 D435 + 尺寸不符的 D405（应自动降级为自定义 origin/axes + # TODO，不报 E602）
    sb.place(sb.component("D435_Solid", [box((90.0, 25.0, 25.05))]), parent=i_wrist, xyz=(35, -35, 40), index=1)
    sb.place(sb.component("D405_简化块", [box((70.0, 70.0, 70.0))]), parent=i_base, xyz=(-70, 50, 35), index=1)

    # 直线导轨 + 丝杠 + 电机（prismatic 关节绝不写 motor = ... 触发 E111）
    i_lift = sb.place(sb.component("升降模组"), xyz=(-80, 0, 40), index=1)
    sb.place(sb.component("直线导轨 MGN12", [box((12, 12, 140))]), parent=i_lift, xyz=(0, 0, 0), index=1)
    sb.place(sb.component("滚珠丝杠 SFU1204", [cyl(6, 140, axis="z")]), parent=i_lift, xyz=(18, 0, 0), index=1)
    sb.place(sb.component("DM-J4310P-2EC 24V", [cyl(24, 30, axis="z")]), parent=i_lift, xyz=(18, 0, -90), index=1)

    # 闭环四连杆 + 从动拨盘轮 -> 落入底部 # TODO 注释，不污染单轴关节树
    sb.place(sb.component("四连杆摇臂", [box((80, 10, 10))]), xyz=(40, -60, 50), index=1)
    sb.place(sb.component("供弹拨盘轮", [cyl(22, 12, axis="z")]), xyz=(-40, -60, 30), index=1)

    st = sb.build()
    draft_txt = fill.step_draft_toml(st, TOOL)

    # 核对头部说明、robot/base 字段、重名路径消歧与底部 # TODO
    assert "# 由 STEP 装配体自动生成的初始配置骨架（含 # TODO，不会自动作为正式配置生效）。" in draft_txt
    assert 'name = "robot"' in draft_txt
    assert 'front = "+X"  # TODO: 核对前方' in draft_txt
    assert 'up = "+Z"     # TODO: 核对上方' in draft_txt
    assert 'footprint = false  # TODO: 轮式移动底盘改 true 并设 ground = "lowest_point"' in draft_txt

    assert '{ path = ["MA01-01 (底座总成):1", "RS00电机:1"] }' in draft_txt
    assert '{ path = ["MA01-02 (RS02 打印版):1", "RS00电机:1"] }' in draft_txt
    assert '{ path = ["MA01-03 (腕部总成):1", "RS00电机:1"] }' in draft_txt
    assert '{ path = ["MA01-01 (底座总成):1", "相机:1"] }' in draft_txt
    assert '{ path = ["MA01-03 (腕部总成):1", "相机:1"] }' in draft_txt
    assert "相机固定支架" not in draft_txt.split("# ── 以下疑似闭环")[0].split("# 传感器零件")[1]

    assert 'type = "realsense_d435"' in draft_txt
    assert "名字命中内置传感器 realsense_d405" in draft_txt
    assert "四连杆摇臂" in draft_txt and "疑似闭环/四连杆机构" in draft_txt
    assert "供弹拨盘轮" in draft_txt and "可选/待确认自由度" in draft_txt

    cfg, res = _assert_draft_resolves_zero_errors(draft_txt, st, tmp_path / "check_isolated")
    parsed = tomllib.loads(draft_txt)
    pris_joints = [j for j in parsed["joint"] if j["type"] == "prismatic"]
    assert len(pris_joints) == 1 and "motor" not in pris_joints[0]
    assert len(cfg.sensors) == 4  # 2 个重名相机 + 1 个精确 D435 + 1 个降级自定义 D405
    expected_instance_bodies = sum(
        sum(1 for b in st.component_of(inst.id).bodies if b.visible)
        for inst in st.instances
        if inst.effective_visible
    )
    assert sum(res.plan.claims.per_link.values()) == expected_instance_bodies
    assert res.plan.claims.unclaimed == [] and res.plan.claims.zero_hit == []

    # 验证与 claim-sensor-097 合入后的动态兼容：当 SENSOR_KEYS 包含 Key("collision", ...) 时直接输出 collision = false
    if not any(getattr(k, "name", None) == "collision" for k in (*getattr(schema, "SENSOR_KEYS", ()), *config.SENSOR_KEYS)):
        assert "# collision = false" in draft_txt
        monkeypatch.setattr(schema, "SENSOR_KEYS", (*config.SENSOR_KEYS, Key("collision", "any", default=True)), raising=False)
        merged_txt = fill.step_draft_toml(st, TOOL)
        assert "\ncollision = false" in merged_txt
        merged_parsed = tomllib.loads(merged_txt)
        assert all(s.get("collision") is False for s in merged_parsed["sensor"])


def test_step_draft_handles_static_single_part_and_base_shaft_pair(tmp_path):
    # 1) 零机构单零件静态 STEP：仅生成 base_link = ["*"]，0 错误通过 check
    sb_static = SceneBuilder("single_housing.stp")
    sb_static.place(sb_static.component("Part_1", [box((50, 40, 30))]))
    st_static = sb_static.build()
    txt_static = fill.step_draft_toml(st_static, TOOL)
    cfg_s, _ = _assert_draft_resolves_zero_errors(txt_static, st_static, tmp_path / "static_ws")
    assert [lk.name for lk in cfg_s.links] == ["base_link"]
    assert cfg_s.joints == []

    # 2) 全装配只有「底座轴承孔件 + 旋转电机件」两件且同轴归并：自动保留底座件在 base_link，绝不吞空 base_link
    sb_pair = SceneBuilder("two_part_turret.step")
    sb_pair.place(sb_pair.component("底盘轴承座_Base", [cyl(23.5, 14, axis="z")]), xyz=(0, 0, 0), index=1)
    sb_pair.place(sb_pair.component("DM-J4310P-2EC 24V", [cyl(24, 30, axis="z")]), xyz=(0, 0, 22), index=1)
    st_pair = sb_pair.build()
    txt_pair = fill.step_draft_toml(st_pair, TOOL)
    cfg_p, res_p = _assert_draft_resolves_zero_errors(txt_pair, st_pair, tmp_path / "pair_ws")
    assert len(cfg_p.links) == 2 and len(cfg_p.joints) == 1
    assert cfg_p.joints[0].motor == "dm_j4310p_24v"
    assert res_p.plan.claims.per_link["base_link"] == 1


# ---------------------------------------------------------------- 4. 真 OpenCASCADE (OCP) 多子装配 STEP 导入端到端验证

def test_real_ocp_import_step_writes_valid_step_draft_and_builds_urdf(tmp_path, capsys):
    ocp_py = step_import.find_ocp_python()
    if ocp_py is None:
        pytest.skip("本机未找到装有 OpenCASCADE (OCP) 的 Python")

    gen_py = tmp_path / "make_dup_step.py"
    step_file = tmp_path / "multi_subasm_097.step"
    gen_py.write_text(OCP_DUP_SUBASM_STEP_SRC, encoding="utf-8")
    r = subprocess.run([*ocp_py, str(gen_py), str(step_file)], capture_output=True, text=True, encoding="utf-8", timeout=120)
    assert r.returncode == 0 and step_file.is_file(), r.stdout + "\n" + r.stderr

    work = tmp_path / "ocp_ws"
    capsys.readouterr()
    rc_imp = cli.main(["import-step", str(step_file), "--work", str(work)])
    imp_out = capsys.readouterr().out
    assert rc_imp == 0, imp_out
    assert "step_draft.toml" in imp_out

    draft_path = work / "step_draft.toml"
    assert draft_path.is_file()
    draft_txt = draft_path.read_text(encoding="utf-8")

    # 3 个子装配下的同名 "RS00电机:1" 与 2 个子装配下的同名 "相机:1" 全部用 { path = [...] } 精确消歧
    assert draft_txt.count('"RS00电机:1"]') == 3
    assert draft_txt.count('"相机:1"]') == 2
    assert 'motor = "dm_j4310p_24v"' in draft_txt
    assert "DM-J4310-48V" in draft_txt and "# TODO: 电机" in draft_txt
    assert 'type = "realsense_d435"' in draft_txt
    assert "供弹拨盘轮" in draft_txt

    # 1) 不带 --config 运行 check：保持「不自动定稿」边界（报 E702）
    assert cli.main(["check", "--work", str(work)]) == 1
    assert "E702" in capsys.readouterr().out

    # 2) 显式指定 --config step_draft.toml：0 错误通过全套几何、认领与单根树校验！
    assert cli.main(["check", "--config", str(draft_path)]) == 0
    check_out = capsys.readouterr().out
    assert "0 个错误" in check_out

    # 3) 复制为正式配置后：无需 --config 自动选中正式配置，并一路跑通 URDF 生成！
    formal_cfg = work / "multi_subasm_097.toml"
    formal_cfg.write_text(draft_txt, encoding="utf-8")
    pipeline.reset()
    assert cli.main(["build", "--work", str(work), "--until", "urdf"]) == 0
    build_out = capsys.readouterr().out
    assert "0 个错误" in build_out

    urdf_path = work / "multi_subasm_097.urdf"
    assert urdf_path.is_file()
    doc = urdf.read_urdf(urdf_path)
    assert doc.name == "multi_subasm_097"
    assert len(doc.joints) >= 7  # >= 4 活动关节 + 2 自定义相机关节 + D435 及其 color 附带坐标系关节

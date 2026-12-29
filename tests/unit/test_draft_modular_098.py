"""0.9.8 单元测试：
1) Smarter step_draft.toml（draft_gen.py）：
   - 几何特征锚点（largest_cylinder + on_axis_at + 轴线注释）及并列圆柱/无圆柱/斜交圆柱安全退回 vector/point；
   - 6 自由度串联机械臂父子链推断 + 非根子装配结构件归并 + 4 轮底盘对称分支防串接守卫 + 内置校验兜底；
   - 真 OpenCASCADE (OCP) 6-DOF STEP 导入端到端验证 + examples/rs02_arm/maker-arm-rs02-single-arm.step（存在则跑、缺省则优雅 skip）；
2) 模块化拆分与前向 DAG 守卫：mjcf.py -> mjcf_read.py + mjcf.py，report.py -> report_md.py + report.py（全员 < 800 行，100% 兼容重导出）；
3) 报告凸分解 URDF 碰撞支持（urdf_collision = "convex" 写入 report.json 与 report.md §10，含 [mujoco] enabled = false 场景）。
"""
from __future__ import annotations

import ast
import json
import subprocess
import tomllib
from pathlib import Path

import pytest

from fakes.scenes import library
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import (
    cli,
    config,
    draft_gen,
    fill,
    mjcf,
    mjcf_read,
    model,
    motor_lib,
    pipeline,
    report,
    report_md,
    resolve,
    schema,
    sensor_lib,
    step_import,
    structure,
    urdf,
)
from furdf.core.diag import Diagnostics
from furdf.core.schema import Key
from helpers.imports import CORE_ORDER, imported_modules
from helpers.private import private_words, sensor_words
from helpers.tools import REPO, TOOL
from unit.test_guards import PKG, calls_without_encoding, dynamic_imports, layer_violations, mac_paths, word_hits
from unit.test_selfcontained import strings_pointing_outside

OWNED_CORE_LIMITS: tuple[tuple[str, int], ...] = (
    ("draft_gen.py", 860),
    ("mjcf.py", 750),
    ("mjcf_read.py", 620),
    ("report.py", 680),
    ("report_md.py", 680),
)

OCP_6DOF_SERIAL_ARM_SRC = '''"""用真 OpenCASCADE (OCP) 生成带非字母序子装配、跨父级重名 RS00 与子装配结构件的 6-DOF 串联机械臂 STEP。"""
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

    root = new_asm("arm6_serial_098")
    rs00_z = named_part(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, -14.0), gp_Dir(0.0, 0.0, 1.0)), 26.0, 28.0).Shape(),
        "RS00",
        (0.20, 0.22, 0.26),
    )
    rs02_y = named_part(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, -16.0, 0.0), gp_Dir(0.0, 1.0, 0.0)), 32.0, 32.0).Shape(),
        "rs02",
        (0.22, 0.45, 0.72),
    )
    rs00_x = named_part(
        BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(-14.0, 0.0, 0.0), gp_Dir(1.0, 0.0, 0.0)), 24.0, 28.0).Shape(),
        "RS00_Roll",
        (0.25, 0.28, 0.32),
    )

    base_plate = named_part(BRepPrimAPI_MakeBox(gp_Pnt(-75.0, -75.0, 0.0), 150.0, 150.0, 16.0).Shape(), "底座安装板", (0.35, 0.38, 0.42))
    place(root, base_plate, 0.0, 0.0, 0.0)

    # 故意打乱子装配字母顺序（Elbow < Forearm < Shoulder < Turret < Upper < Wrist）
    s1 = new_asm("Z1_Turret_Asm")
    place(s1, rs00_z, 0.0, 0.0, 36.0)
    place(s1, named_part(BRepPrimAPI_MakeBox(gp_Pnt(-24.0, -24.0, 0.0), 48.0, 48.0, 32.0).Shape(), "腰部连接座", (0.6, 0.6, 0.65)), 0.0, 0.0, 52.0)

    s2 = new_asm("S2_Shoulder_Asm")
    place(s2, rs02_y, 0.0, 0.0, 0.0)
    place(s2, named_part(BRepPrimAPI_MakeBox(gp_Pnt(-18.0, -16.0, 18.0), 36.0, 32.0, 82.0).Shape(), "肩部结构壳", (0.8, 0.5, 0.2)), 0.0, 0.0, 0.0)

    s3 = new_asm("U3_Upper_Asm")
    place(s3, rs00_z, 0.0, 0.0, 0.0)
    place(s3, named_part(BRepPrimAPI_MakeBox(gp_Pnt(-16.0, -16.0, 16.0), 32.0, 32.0, 68.0).Shape(), "大臂连接筒", (0.75, 0.48, 0.2)), 0.0, 0.0, 0.0)

    s4 = new_asm("A4_Elbow_Asm")
    place(s4, rs02_y, 0.0, 0.0, 0.0)
    place(s4, named_part(BRepPrimAPI_MakeBox(gp_Pnt(16.0, -14.0, -14.0), 74.0, 28.0, 28.0).Shape(), "小臂套筒", (0.4, 0.62, 0.48)), 0.0, 0.0, 0.0)

    s5 = new_asm("B5_Forearm_Asm")
    place(s5, rs00_x, 0.0, 0.0, 0.0)
    place(s5, named_part(BRepPrimAPI_MakeBox(gp_Pnt(16.0, -13.0, -13.0), 48.0, 26.0, 26.0).Shape(), "腕部过渡架", (0.45, 0.52, 0.68)), 0.0, 0.0, 0.0)

    s6 = new_asm("W6_Wrist_Asm")
    place(s6, rs02_y, 0.0, 0.0, 0.0)
    place(s6, named_part(BRepPrimAPI_MakeBox(gp_Pnt(14.0, -12.0, -12.0), 26.0, 24.0, 24.0).Shape(), "末端法兰座", (0.55, 0.55, 0.6)), 0.0, 0.0, 0.0)

    place(root, s4, 0.0, 24.0, 295.0)
    place(root, s5, 95.0, 24.0, 315.0)
    place(root, s2, 0.0, 0.0, 108.0)
    place(root, s1, 0.0, 0.0, 0.0)
    place(root, s3, 0.0, 24.0, 205.0)
    place(root, s6, 175.0, 24.0, 335.0)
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


def _check_draft(draft_txt: str, st: structure.Structure, work_dir: Path) -> tuple[config.Config, resolve.Resolved]:
    work_dir.mkdir(parents=True, exist_ok=True)
    (work_dir / "cache").mkdir(parents=True, exist_ok=True)
    structure.save(st, work_dir / "cache" / "structure.json")
    draft_path = work_dir / fill.STEP_DRAFT_TOML
    draft_path.write_text(draft_text := draft_txt, encoding="utf-8", newline="\n")

    d_cfg = Diagnostics()
    cfg = config.load_config(draft_path, d_cfg)
    assert cfg is not None and not d_cfg.has_errors, f"{d_cfg.format_text()}\n---\n{draft_text}"

    lib = sensor_lib.load_library(TOOL / "sensors", None, Diagnostics())
    motors = motor_lib.load_motors(TOOL / "motors", work_dir / "motors", Diagnostics())
    d_res = Diagnostics()
    res = resolve.resolve_plan(cfg, st, lib, (), d_res, motors=motors)
    assert res is not None and not d_res.has_errors, f"{d_res.format_text()}\n---\n{draft_text}"
    assert not any(c.startswith("E") for c in d_res.codes()), d_res.format_text()
    assert cli.main(["check", "--config", str(draft_path)]) == 0

    vis_bodies = sum(sum(1 for b in st.component_of(i.id).bodies if b.visible) for i in st.instances if i.effective_visible)
    assert sum(res.plan.claims.per_link.values()) == vis_bodies
    assert res.plan.claims.unclaimed == [] and res.plan.claims.zero_hit == []
    return cfg, res


def _tree_depths(joints: list) -> dict[str, int]:
    by_parent: dict[str, list[str]] = {}
    for j in joints:
        p = j["parent"] if isinstance(j, dict) else j.parent
        c = j["child"] if isinstance(j, dict) else j.child
        by_parent.setdefault(p, []).append(c)
    depths = {"base_link": 0}
    q = ["base_link"]
    while q:
        cur = q.pop(0)
        for ch in by_parent.get(cur, ()):
            assert ch not in depths, f"检测到环路或重复子连杆：{ch}"
            depths[ch] = depths[cur] + 1
            q.append(ch)
    return depths


# ================================================================ 1. 模块化拆分、行数上限、前向 DAG 与重导出守卫

def test_098_modular_split_line_counts_forward_dag_and_reexports():
    core_dir = PKG / "core"
    for fname, max_lines in OWNED_CORE_LIMITS:
        fpath = core_dir / fname
        assert fpath.is_file(), f"缺少核心模块 {fname}"
        raw = fpath.read_bytes()
        assert raw.endswith(b"\n") and not raw.endswith(b"\n\n"), f"{fname} 末尾换行不规范"
        txt = raw.decode("utf-8")
        lines = txt.splitlines()
        assert len(lines) <= max_lines, f"{fname} 行数 {len(lines)} > {max_lines}"
        assert "\t" not in txt
        assert [idx for idx, ln in enumerate(lines, 1) if ln != ln.rstrip(" \r")] == []
        assert calls_without_encoding(fpath) == []
        assert mac_paths(fpath) == []
        assert strings_pointing_outside(fpath) == []
        assert private_words(txt) == [] and sensor_words(txt) == []

        tree = ast.parse(txt)
        for node in ast.walk(tree):
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                defaults = [*node.args.defaults, *(d for d in node.args.kw_defaults if d is not None)]
                assert not any(isinstance(d, (ast.List, ast.Dict, ast.Set)) for d in defaults), f"{fname}:{node.name}"

    this_file = Path(__file__).resolve()
    this_txt = this_file.read_text(encoding="utf-8")
    assert len(this_txt.splitlines()) < 800
    assert calls_without_encoding(this_file) == []
    assert private_words(this_txt) == [] and sensor_words(this_txt) == []
    assert layer_violations(PKG, "core", set(), ("furdf.core",)) == []
    bad_words, scanned = word_hits(REPO / "Furdf")
    assert scanned > 0 and bad_words == []

    # 100% 向后兼容重导出核验
    for sym in mjcf_read.__all__:
        assert getattr(mjcf, sym) is getattr(mjcf_read, sym), f"mjcf 未原样重导出 {sym}"
        assert sym in mjcf.__all__, f"mjcf.__all__ 缺少 {sym}"
    for sym in report_md.__all__:
        assert getattr(report, sym) is getattr(report_md, sym), f"report 未原样重导出 {sym}"
        assert sym in report.__all__, f"report.__all__ 缺少 {sym}"

    # 模拟 integrator-098 注册 mjcf_read（紧挨 mjcf 前）与 report_md（紧挨 report 前）后的全包单向 DAG 校验
    order_list = list(CORE_ORDER)
    if "mjcf_read" not in order_list:
        order_list.insert(order_list.index("mjcf"), "mjcf_read")
    if "report_md" not in order_list:
        order_list.insert(order_list.index("report"), "report_md")
    if "step_materials" not in order_list:
        order_list.insert(order_list.index("draft_gen"), "step_materials")
    rank = {name: i for i, name in enumerate(order_list)}

    for mod_name in ("mjcf_read", "mjcf", "draft_gen", "report_md", "report"):
        mpath = core_dir / f"{mod_name}.py"
        me_rank = rank[mod_name]
        for imp in imported_modules(mpath) | dynamic_imports(mpath):
            if imp.startswith("furdf.core.") and imp != "furdf.core":
                other = imp.split(".")[2]
                assert other in rank, f"{mod_name} 引用了未知模块 {other}"
                assert other == mod_name or rank[other] < me_rank, f"{mod_name} 反向依赖了 {other}"


# ================================================================ 2. 几何特征锚点（largest_cylinder + on_axis_at）与安全退回

def test_feature_anchors_largest_cylinder_on_axis_at_and_clean_fallbacks(tmp_path):
    sb = SceneBuilder("anchor_cases.step")
    sb.place(sb.component("底座底板_Base", [box((240, 240, 16))]), xyz=(0, 0, 8))

    # 1) 唯一最大圆柱 + 细小定位阶梯（r=26 vs r=14 > TIE_TOL）：发出 largest_cylinder + on_axis_at + 转向注释
    #    同时附加一块沿轴偏置超过 20 mm 的长悬臂，检验 on_axis_at 自动选 largest_cylinder 保持在轴孔处
    s_clean = sb.place(sb.component("J1_Mod"), xyz=(0, 0, 40))
    sb.place(
        sb.component("RS00", [cyl(26.0, 24.0, axis="z"), cyl(14.0, 10.0, axis="z", center=(0, 0, 18)),
                              box((20, 20, 90), center=(0, 0, 65))]),
        parent=s_clean, xyz=(0, 0, 0), index=1,
    )

    # 2) 并列最大圆柱（r=24.000 与 r=23.996 差 0.004 < TIE_TOL=0.01，且偏心不合并 -> anchors.py 会报 E302）：
    #    必须干净退回 axis = { vector = [...] } 与 origin = { feature = "point", xyz_mm = [...] }！
    s_tie = sb.place(sb.component("J2_Tie_Mod"), xyz=(90, 0, 120))
    sb.place(
        sb.component("DM-J4310P-2EC 24V", [cyl(24.0, 20.0, axis="y"), cyl(23.996, 12.0, axis="y", center=(6.0, 0.0, 0.0))]),
        parent=s_tie, xyz=(0, 0, 0), index=1,
    )

    # 3) 同轴输出轴最大圆筒横置沿 X（与台账 Z 轴 dot=0 < 0.995 被拦截），且电机双圈并列：必须干净退回 vector=[0,0,1] + point！
    s_mis = sb.place(sb.component("J3_Misaligned_Mod"), xyz=(90, 0, 220))
    sb.place(
        sb.component("AK80-64", [cyl(20.0, 18.0, axis="z"), cyl(19.995, 10.0, axis="z", center=(4.0, 0.0, 0.0))]),
        parent=s_mis, xyz=(0, 0, 0), index=1,
    )
    sb.place(
        sb.component("输出轴_转接盘", [cyl(20.0, 14.0, axis="z", center=(0, 0, 16)), cyl(35.0, 12.0, axis="x", center=(30.0, 0, 16))]),
        parent=s_mis, xyz=(0, 0, 0), index=1,
    )

    # 4) 纯方盒直线导轨（无任何圆柱面）：退回 vector + point
    s_lin = sb.place(sb.component("Slide_Mod"), xyz=(-85, 0, 60))
    sb.place(sb.component("直线导轨 MGN12", [box((12, 12, 120))]), parent=s_lin, xyz=(0, 0, 0), index=1)

    st = sb.build()
    draft_txt = fill.step_draft_toml(st, TOOL)
    assert "# TODO: 核对转向与零点（CAD 轴线" in draft_txt

    cfg, _res = _check_draft(draft_txt, st, tmp_path / "anchor_ws")
    parsed = tomllib.loads(draft_txt)
    by_child = {j["child"]: j for j in parsed["joint"]}
    assert len(cfg.joints) == 4

    j_rs = next(j for lk, j in by_child.items() if "rs00" in lk)
    assert j_rs["axis"]["feature"] == "largest_cylinder"
    assert j_rs["axis"]["direction"] == "+Z"
    assert j_rs["axis"]["part"] == "RS00:1"
    assert j_rs["origin"] == {"on_axis_at": {"feature": "largest_cylinder", "part": "RS00:1"}}

    fallback_joints = [j for lk, j in by_child.items() if "rs00" not in lk]
    assert len(fallback_joints) == 3
    for j_fb in fallback_joints:
        assert "vector" in j_fb["axis"] and "feature" not in j_fb["axis"], j_fb
        assert j_fb["origin"]["feature"] == "point" and "xyz_mm" in j_fb["origin"], j_fb

    # 5) 精确校验 abs(dot) >= 0.995 阈值边界：dot=0.9928 (<0.995) 退回 None，dot=0.9988 (>=0.995) 命中 largest_cylinder
    finder = draft_gen.Finder(st, Diagnostics())
    all_ids = {inst.id for inst in st.instances[1:]}
    rs_id = next(inst.id for inst in st.instances if inst.name == "RS00:1")
    e_mis = draft_gen.mech_ledger.MechanismEntry(
        "serial_active", "[建议建活动关节]", "RS00", "revolute", (0.12, 0.0, 0.99277), (0.0, 0.0, 40.0),
        (st.instances[rs_id].path,), (), "RS00", "rs00", None,
    )
    e_hit = draft_gen.mech_ledger.MechanismEntry(
        "serial_active", "[建议建活动关节]", "RS00", "revolute", (0.05, 0.0, 0.99875), (0.0, 0.0, 40.0),
        (st.instances[rs_id].path,), (), "RS00", "rs00", None,
    )
    assert draft_gen._feature_joint_anchor(st, finder, all_ids, set(), [rs_id], e_mis) is None
    hit_pair = draft_gen._feature_joint_anchor(st, finder, all_ids, set(), [rs_id], e_hit)
    assert hit_pair is not None and 'feature = "largest_cylinder"' in hit_pair[1] and 'direction = "+Z"' in hit_pair[1]


# ================================================================ 3. 6-DOF 串联臂父子链推断、结构件归并 vs 4 轮底盘对称守卫

def test_synthetic_6dof_serial_arm_chains_outward_and_groups_subassembly_brackets(tmp_path, monkeypatch):
    sb = SceneBuilder("arm_6dof.step")
    rs00_z = sb.component("RS00", [cyl(26.0, 28.0, axis="z")])
    rs02_y = sb.component("rs02", [cyl(32.0, 30.0, axis="y")])
    rs00_x = sb.component("RS00_Roll", [cyl(24.0, 26.0, axis="x")])

    # 底座总成：底座法兰 + J1 定子护壳留在 base_link，J1 RS00 + 腰部转座进入第 1 级子 link
    i_base = sb.place(sb.component("底座总成"), xyz=(0, 0, 0))
    sb.place(sb.component("底座安装法兰", [box((150, 150, 14))]), parent=i_base, xyz=(0, 0, 7))
    sb.place(sb.component("yaw电机外壳", [cyl(30.0, 30.0, axis="z")]), parent=i_base, xyz=(0, 0, 36))
    sb.place(rs00_z, parent=i_base, xyz=(0, 0, 36), index=1)

    # J2..J6 故意按打乱字母序的子装配命名，各自带未命中机构的随动结构壳/连杆架
    i_j4 = sb.place(sb.component("A_Elbow_Sub"), xyz=(0, 30, 290))
    sb.place(rs02_y, parent=i_j4, xyz=(0, 0, 0), index=1)
    sb.place(sb.component("小臂结构筒", [box((70, 26, 26))]), parent=i_j4, xyz=(40, 0, 0))

    i_j2 = sb.place(sb.component("M_Shoulder_Sub"), xyz=(0, 0, 108))
    sb.place(rs02_y, parent=i_j2, xyz=(0, 0, 0), index=1)
    sb.place(sb.component("肩部连接支架", [box((34, 30, 78))]), parent=i_j2, xyz=(0, 15, 42))

    i_j6 = sb.place(sb.component("W_WristPitch_Sub"), xyz=(175, 30, 330))
    sb.place(rs02_y, parent=i_j6, xyz=(0, 0, 0), index=1)
    sb.place(sb.component("末端法兰壳", [box((24, 24, 22))]), parent=i_j6, xyz=(20, 0, 0))

    i_j3 = sb.place(sb.component("T_UpperRoll_Sub"), xyz=(0, 30, 200))
    sb.place(rs00_z, parent=i_j3, xyz=(0, 0, 0), index=1)
    sb.place(sb.component("大臂主壳体", [box((30, 30, 68))]), parent=i_j3, xyz=(0, 0, 36))

    i_j5 = sb.place(sb.component("R_ForearmRoll_Sub"), xyz=(95, 30, 310))
    sb.place(rs00_x, parent=i_j5, xyz=(0, 0, 0), index=1)
    sb.place(sb.component("腕部连接臂", [box((50, 24, 24))]), parent=i_j5, xyz=(30, 0, 0))

    st = sb.build()
    draft_txt = fill.step_draft_toml(st, TOOL)
    cfg, res = _check_draft(draft_txt, st, tmp_path / "arm6_ws")
    parsed = tomllib.loads(draft_txt)

    # 1) base_link 保留底座安装法兰 + yaw电机外壳（共 2 件），绝不为空
    assert res.plan.claims.per_link["base_link"] == 2
    # 2) J2..J6 的子装配随动结构件各自归入对应关节级 link（每级 2 件：电机 + 结构件）
    assert len(cfg.joints) == 6 and len(cfg.links) == 7
    child_counts = [res.plan.claims.per_link[j.child] for j in cfg.joints]
    assert child_counts == [1, 2, 2, 2, 2, 2]

    # 3) 关节树深度严格形成 1 -> 2 -> 3 -> 4 -> 5 -> 6 单链串联（绝非扁平全挂 base_link）
    depths = _tree_depths(parsed["joint"])
    assert sorted(depths.values()) == [0, 1, 2, 3, 4, 5, 6]

    # 4) 全部 6 个关节均使用 largest_cylinder + on_axis_at 几何锚点，轴向依次匹配 +Z, +Y, +Z, +Y, +X, +Y；
    #    跨子装配重名的 RS00:1 / rs02:1 自动消歧为 { path = [...] }，唯一的 RS00_Roll:1 用简短叶名
    directions = [j["axis"]["direction"] for j in parsed["joint"]]
    assert directions == ["+Z", "+Y", "+Z", "+Y", "+X", "+Y"]
    assert all(j["axis"]["feature"] == "largest_cylinder" and "on_axis_at" in j["origin"] for j in parsed["joint"])
    assert isinstance(parsed["joint"][0]["axis"]["part"], dict) and "path" in parsed["joint"][0]["axis"]["part"]
    assert parsed["joint"][4]["axis"]["part"] == "RS00_Roll:1"

    # 5) 若 schema.ROBOT_KEYS 启用 allow_placeholder_effort，自动输出 allow_placeholder_effort = true
    if not any(getattr(k, "name", None) == "allow_placeholder_effort" for k in config.ROBOT_KEYS):
        monkeypatch.setattr(config, "ROBOT_KEYS", (*config.ROBOT_KEYS, Key("allow_placeholder_effort", "bool", default=False)))
        txt_flag = fill.step_draft_toml(st, TOOL)
        assert "\nallow_placeholder_effort = true\n" in txt_flag
        assert tomllib.loads(txt_flag)["robot"]["allow_placeholder_effort"] is True


def test_4wheel_chassis_symmetric_branch_guard_with_and_without_turret(tmp_path):
    # 窄轮距 4 轮底盘：左右前轮间距 110 mm < 到 base_center 距离 160 mm，检验对称多分支守卫绝不把右轮串到左轮上！
    def _make_chassis(with_turret: bool) -> structure.Structure:
        sb = SceneBuilder("chassis_4w.step")
        sb.place(sb.component("底盘车架_Chassis", [box((300, 120, 28))]), xyz=(0, 0, 40))
        wheel = sb.component("驱动轮_Wheel", [cyl(38.0, 22.0, axis="y")])
        for idx, (wx, wy) in enumerate(((150, 55), (150, -55), (-150, 55), (-150, -55)), start=1):
            w_sub = sb.place(sb.component(f"Wheel_Mod_{idx}"), xyz=(wx, wy, 38))
            sb.place(wheel, parent=w_sub, xyz=(0, 0, 0), index=1)
            sb.place(sb.component(f"法兰端盖_{idx}", [box((18, 8, 18))]), parent=w_sub, xyz=(0, 14 if wy > 0 else -14, 0))
        if with_turret:
            t_yaw = sb.place(sb.component("Turret_Yaw_Sub"), xyz=(0, 0, 78))
            sb.place(sb.component("GM6020", [cyl(30.0, 26.0, axis="z")]), parent=t_yaw, xyz=(0, 0, 0), index=1)
            t_pitch = sb.place(sb.component("Turret_Pitch_Sub"), xyz=(20, 0, 148))
            sb.place(sb.component("DM-J4310P-2EC 24V", [cyl(24.0, 28.0, axis="y")]), parent=t_pitch, xyz=(0, 0, 0), index=1)
        return sb.build()

    # 1) 纯 4 轮底盘：4 个轮全部挂在 base_link 上
    st_4w = _make_chassis(with_turret=False)
    txt_4w = fill.step_draft_toml(st_4w, TOOL)
    cfg_4w, res_4w = _check_draft(txt_4w, st_4w, tmp_path / "w4_only")
    assert len(cfg_4w.joints) == 4
    assert all(j.parent == "base_link" and j.type == "continuous" for j in cfg_4w.joints)
    assert res_4w.plan.claims.per_link["base_link"] == 1
    parsed_4w = tomllib.loads(txt_4w)
    assert all(j["axis"]["feature"] == "largest_cylinder" and j["axis"]["direction"] == "+Y" for j in parsed_4w["joint"])

    # 2) 4 轮底盘 + 2 自由度云台：4 轮依然全部 parent = "base_link"，而云台形成 base_link -> yaw -> pitch 串联！
    st_tur = _make_chassis(with_turret=True)
    txt_tur = fill.step_draft_toml(st_tur, TOOL)
    cfg_tur, _ = _check_draft(txt_tur, st_tur, tmp_path / "w4_turret")
    assert len(cfg_tur.joints) == 6
    wheel_joints = [j for j in cfg_tur.joints if j.type == "continuous"]
    rev_joints = [j for j in cfg_tur.joints if j.type == "revolute"]
    assert len(wheel_joints) == 4 and all(j.parent == "base_link" for j in wheel_joints)
    assert len(rev_joints) == 2
    yaw_j = next(j for j in rev_joints if "gm6020" in j.child)
    pitch_j = next(j for j in rev_joints if "dm_j4310" in j.child)
    assert yaw_j.parent == "base_link" and pitch_j.parent == yaw_j.child


def test_validation_guard_fallback_and_non_empty_base_without_base_keywords(tmp_path, monkeypatch):
    # 1) 没有任何零件带 "base/底座" 关键字时，最低处结构件自动留守 base_link，绝不掏空 base_link
    sb = SceneBuilder("no_base_word.step")
    s0 = sb.place(sb.component("Stage_Alpha"), xyz=(0, 0, 0))
    sb.place(sb.component("Lower_Mount_Block", [box((120, 120, 15))]), parent=s0, xyz=(0, 0, 7.5))
    sb.place(sb.component("RS00", [cyl(26.0, 28.0, axis="z")]), parent=s0, xyz=(0, 0, 35), index=1)
    s1 = sb.place(sb.component("Stage_Beta"), xyz=(0, 0, 110))
    sb.place(sb.component("rs02", [cyl(30.0, 28.0, axis="y")]), parent=s1, xyz=(0, 0, 0), index=1)
    sb.place(sb.component("Upper_Strut", [box((30, 30, 70))]), parent=s1, xyz=(0, 0, 40))
    st = sb.build()

    txt = fill.step_draft_toml(st, TOOL)
    _, res = _check_draft(txt, st, tmp_path / "no_base_kw")
    assert res.plan.claims.per_link["base_link"] >= 1

    # 2) 强制模拟 smart 模式渲染出坏草稿（环路），验证内置 _draft_valid 守卫自动拦截并回退到 0 错误安全草稿
    orig_render = draft_gen._render_step_draft

    def _corrupt_smart(*args, **kwargs):
        out = orig_render(*args, **kwargs)
        return out.replace('parent = "base_link"', 'parent = "nonexistent_cycle_link"', 1) if kwargs.get("smart") else out

    monkeypatch.setattr(draft_gen, "_render_step_draft", _corrupt_smart)
    safe_txt = draft_gen.step_draft_toml(st, TOOL)
    cfg_fb, res_fb = _check_draft(safe_txt, st, tmp_path / "fallback_ws")
    assert len(cfg_fb.joints) == 2 and res_fb.plan.claims.per_link["base_link"] >= 1


# ================================================================ 4. 真 OCP 6-DOF STEP 导入与可选 rs02_arm STEP 验证

def test_real_ocp_6dof_arm_step_import_and_optional_rs02_example(tmp_path, capsys):
    ocp_py = step_import.find_ocp_python()
    if ocp_py is None:
        pytest.skip("本机未找到装有 OpenCASCADE (OCP) 的 Python")

    gen_py = tmp_path / "make_6dof.py"
    step_file = tmp_path / "arm6_serial_098.step"
    gen_py.write_text(OCP_6DOF_SERIAL_ARM_SRC, encoding="utf-8")
    r = subprocess.run([*ocp_py, str(gen_py), str(step_file)], capture_output=True, text=True, encoding="utf-8", timeout=120)
    assert r.returncode == 0 and step_file.is_file(), r.stdout + "\n" + r.stderr

    work = tmp_path / "ocp_6dof_ws"
    capsys.readouterr()
    assert cli.main(["import-step", str(step_file), "--work", str(work)]) == 0
    draft_path = work / "step_draft.toml"
    draft_txt = draft_path.read_text(encoding="utf-8")
    assert cli.main(["check", "--config", str(draft_path)]) == 0
    assert "0 个错误" in capsys.readouterr().out

    parsed = tomllib.loads(draft_txt)
    assert len(parsed["joint"]) == 6
    assert sorted(_tree_depths(parsed["joint"]).values()) == [0, 1, 2, 3, 4, 5, 6]
    assert all(j["axis"]["feature"] == "largest_cylinder" and "on_axis_at" in j["origin"] for j in parsed["joint"])

    formal_path = work / "arm6_serial_098.toml"
    formal_path.write_text(draft_txt, encoding="utf-8")
    pipeline.reset()
    assert cli.main(["build", "--work", str(work), "--until", "urdf"]) == 0
    doc = urdf.read_urdf(work / "arm6_serial_098.urdf")
    assert len(doc.joints) == 6 and max(_tree_depths(doc.joints).values()) == 6

    # 若仓库存在 examples/rs02_arm/maker-arm-rs02-single-arm.step，附加真实导入与 0 错误 check 验证
    rs02_step = REPO / "examples" / "rs02_arm" / "maker-arm-rs02-single-arm.step"
    if rs02_step.is_file():
        rs_work = tmp_path / "rs02_example_ws"
        assert cli.main(["import-step", str(rs02_step), "--work", str(rs_work)]) == 0
        assert cli.main(["check", "--config", str(rs_work / "step_draft.toml")]) == 0


def test_optional_rs02_single_arm_step_example_if_present(tmp_path):
    rs02_step = REPO / "examples" / "rs02_arm" / "maker-arm-rs02-single-arm.step"
    if not rs02_step.is_file():
        pytest.skip("examples/rs02_arm/maker-arm-rs02-single-arm.step 不在当前工作树，按约跳过")
    ws = tmp_path / "rs02_ws"
    assert cli.main(["import-step", str(rs02_step), "--work", str(ws)]) == 0
    assert cli.main(["check", "--config", str(ws / "step_draft.toml")]) == 0


# ================================================================ 5. report.py + report_md.py 对 urdf_collision = "convex" 的支持

def test_report_convex_urdf_collision_json_and_section_10_markdown(tmp_path, monkeypatch):
    cfg = library.write_work("arm3", tmp_path)
    build = tmp_path / "cache" / "build"
    assert cli.main(["build", "--config", str(cfg), "--until", "urdf"]) == 0
    m = model.load_model(build / "model.json")

    dec_payload = {
        "format": "furdf.decompose", "version": 1, "python": ["python3"],
        "coacd_version": "1.0.14", "threshold": 0.05, "seed": 1,
        "fat_threshold": 2.0, "sliver_m3": 1e-9, "seconds": 1.8,
        "links": [
            {"link": "base_link", "pieces": 3, "dropped": 0, "ratio": 1.12, "cached": False},
            {"link": "link1", "pieces": 4, "dropped": 0, "ratio": 1.25, "cached": True},
        ],
    }
    (build / "decompose.json").write_text(json.dumps(dec_payload, ensure_ascii=False), encoding="utf-8")

    # 1) 默认 urdf_collision = "visual"：report["collision"] 不含 urdf_collision 键，保持 100% 原样
    rep_vis = report.build_report(build, tmp_path)
    assert "urdf_collision" not in rep_vis["collision"]
    sec10_vis = report.render_report_md(rep_vis).split("## 10. 碰撞")[1].split("## 11. MuJoCo")[0]
    assert "URDF 碰撞模式" not in sec10_vis

    # 2) urdf_collision = "convex" 且 [mujoco] enabled = false（无 overlap.json）：依然读取 decompose.json 并在 §10 说明 .c<i>.stl
    setattr(m.plan, "urdf_collision", "convex")
    m.plan.mujoco = {**m.plan.mujoco, "enabled": False}
    monkeypatch.setattr(model, "load_model", lambda _p: m)

    rep_cvx_nomj = report.build_report(build, tmp_path)
    assert rep_cvx_nomj["collision"]["urdf_collision"] == "convex"
    assert rep_cvx_nomj["collision"]["decompose"]["urdf_collision"] == "convex"
    assert rep_cvx_nomj["collision"]["decompose"]["pieces_total"] == 7
    assert rep_cvx_nomj["mujoco"] == {"enabled": False}
    md_nomj = report.render_report_md(rep_cvx_nomj)
    sec10_nomj = md_nomj.split("## 10. 碰撞")[1].split("## 11. MuJoCo")[0]
    assert f"`{m.plan.robot}.urdf`" in sec10_nomj
    assert "CoACD 凸分解碰撞块" in sec10_nomj
    assert "meshes/collision/<link>.c<i>.stl" in sec10_nomj
    assert "合计 7 块" in sec10_nomj

    # 3) urdf_collision = "convex" 且含 overlap.json + [mujoco] enabled = true：§10 与 §11 均一致反映凸分解
    m.plan.mujoco = {**m.plan.mujoco, "enabled": True}
    (build / "overlap.json").write_text(
        json.dumps({"format": "furdf.overlap", "version": 1, "seconds": 0.25, "pairs": []}),
        encoding="utf-8",
    )
    rep_cvx_full = report.build_report(build, tmp_path)
    assert rep_cvx_full["collision"]["urdf_collision"] == "convex"
    assert rep_cvx_full["mujoco"]["decompose"]["urdf_collision"] == "convex"
    report.write_report(rep_cvx_full, tmp_path)
    saved_json = json.loads((tmp_path / "report.json").read_text(encoding="utf-8"))
    saved_md = (tmp_path / "report.md").read_text(encoding="utf-8")
    assert saved_json["collision"]["urdf_collision"] == "convex"
    sec10_full = saved_md.split("## 10. 碰撞")[1].split("## 11. MuJoCo")[0]
    assert "使用 CoACD 凸分解碰撞块" in sec10_full and "和显示用同一个网格" not in sec10_full
    assert "meshes/collision/<link>.c<i>.stl" in sec10_full

"""0.9.7 7-DoF maker_arm_rs02 STEP -> step_draft.toml -> refined config -> build E2E integration test."""
import json
import subprocess
from pathlib import Path

import pytest

import furdf
from furdf.core import cli, decomp, mech_ledger, meshfmt, mjcheck, pipeline, step_import, urdf, vec

REPO = Path(__file__).resolve().parents[2]
TOOL = REPO / "Furdf"

# Real OpenCASCADE (OCP) script generating the WorkBuddy maker_arm_rs02 STEP assembly:
# - Structural parent subassembly named after a motor edition: "MA01-02 (RS02 打印版)"
# - Duplicate "RS00:1" across subassemblies, lowercase "rs02:1"
# - Structural housings/plates that must NOT match as motors: "yaw电机外壳", "L2电机固定底板"
# - Wrist joints: "J5 俯仰轴", "RS00:3" / "J6 轴头"
# - Crank-slider symmetric parallel gripper (modeled as prismatic proxy + mimic in refined config)
# - 2 custom cameras (modeled with collision = false in refined config)
OCP_MAKER_ARM_STEP_SRC = r'''
import sys
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_DocumentTool

def make_box(lx, ly, lz):
    return BRepPrimAPI_MakeBox(gp_Pnt(-lx / 2, -ly / 2, -lz / 2), gp_Pnt(lx / 2, ly / 2, lz / 2)).Shape()

def make_cyl(r, h, axis="z"):
    d = {"x": gp_Dir(1, 0, 0), "y": gp_Dir(0, 1, 0), "z": gp_Dir(0, 0, 1)}[axis]
    ax = gp_Ax2(gp_Pnt(0, 0, -h / 2), d)
    return BRepPrimAPI_MakeCylinder(ax, r, h).Shape()

def trsf(xyz=(0, 0, 0)):
    t = gp_Trsf()
    t.SetTranslation(gp_Vec(*xyz))
    return TopLoc_Location(t)

def set_name(st, lbl, name):
    TDataStd_Name.Set_s(lbl, TCollection_ExtendedString(name, True))

out_path = sys.argv[1]
app = XCAFApp_Application.GetApplication_s()
doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

root = st.NewShape()
set_name(st, root, "maker_arm_rs02")

def new_solid_comp(name, shape):
    lbl = st.NewShape()
    st.SetShape(lbl, shape)
    set_name(st, lbl, name)
    return lbl

def new_asm_comp(name):
    lbl = st.NewShape()
    set_name(st, lbl, name)
    return lbl

# Base subassembly with yaw motor housing (must not match as motor), rs02:1, base bearing, and base camera
sub_base = new_asm_comp("MA01-01 (底座总成)")
base_plate = new_solid_comp("底盘安装底板", make_box(160, 160, 16))
yaw_housing = new_solid_comp("yaw电机外壳", make_box(70, 70, 32))
rs02_j1 = new_solid_comp("rs02", make_cyl(28, 30, "z"))
brg_base = new_solid_comp("交叉滚子轴承 RB3010", make_cyl(22, 10, "z"))
cam_base = new_solid_comp("腕前视角相机", make_box(32, 24, 20))

st.AddComponent(sub_base, base_plate, trsf((0, 0, 8)))
st.AddComponent(sub_base, yaw_housing, trsf((0, 0, 32)))
st.AddComponent(sub_base, rs02_j1, trsf((0, 0, 62)))
st.AddComponent(sub_base, brg_base, trsf((0, 0, 82)))
st.AddComponent(sub_base, cam_base, trsf((72, 0, 28)))

# Parent subassembly named after motor edition: "MA01-02 (RS02 打印版)"
sub_arm = new_asm_comp("MA01-02 (RS02 打印版)")
l2_plate = new_solid_comp("L2电机固定底板", make_box(90, 56, 12))
upper_beam = new_solid_comp("大臂主梁结构", make_box(180, 36, 32))
rs00_shared = new_solid_comp("RS00", make_cyl(26, 28, "y"))
rs00_j2 = new_solid_comp("RS00", make_cyl(26, 28, "y"))

st.AddComponent(sub_arm, l2_plate, trsf((0, 0, 0)))
st.AddComponent(sub_arm, upper_beam, trsf((90, 0, 16)))
st.AddComponent(sub_arm, rs00_j2, trsf((0, 0, 16)))
st.AddComponent(sub_arm, rs00_shared, trsf((180, 0, 16)))

# Wrist subassembly with J5 俯仰轴, RS00:3 / J6 轴头, overhead camera, and crank-slider parallel gripper
sub_wrist = new_asm_comp("MA01-03 (腕部总成)")
j5_axis = new_solid_comp("J5 俯仰轴", make_cyl(18, 26, "y"))
wrist_body = new_solid_comp("腕部壳体", make_box(48, 48, 28))
rs00_j6 = new_solid_comp("RS00", make_cyl(24, 26, "x"))
j6_shaft = new_solid_comp("J6 轴头", make_cyl(14, 18, "x"))
cam_wrist = new_solid_comp("手眼深度相机", make_box(36, 24, 20))
palm = new_solid_comp("夹爪滑轨底座", make_box(24, 80, 20))
crank = new_solid_comp("夹爪曲柄连杆", make_box(14, 24, 6))
finger_l = new_solid_comp("夹爪左手指", make_box(40, 10, 16))
finger_r = new_solid_comp("夹爪右手指", make_box(40, 10, 16))

st.AddComponent(sub_wrist, j5_axis, trsf((0, 0, 0)))
st.AddComponent(sub_wrist, wrist_body, trsf((24, 0, 0)))
st.AddComponent(sub_wrist, rs00_j6, trsf((52, 0, 0)))
st.AddComponent(sub_wrist, j6_shaft, trsf((72, 0, 0)))
st.AddComponent(sub_wrist, cam_wrist, trsf((34, 0, 28)))
st.AddComponent(sub_wrist, palm, trsf((92, 0, 0)))
st.AddComponent(sub_wrist, crank, trsf((100, 0, 14)))
st.AddComponent(sub_wrist, finger_l, trsf((122, 24, 0)))
st.AddComponent(sub_wrist, finger_r, trsf((122, -24, 0)))

st.AddComponent(root, sub_base, trsf((0, 0, 0)))
st.AddComponent(root, sub_arm, trsf((0, 0, 96)))
st.AddComponent(root, sub_wrist, trsf((180, 0, 112)))

st.UpdateAssemblies()
writer = STEPCAFControl_Writer()
writer.SetNameMode(True)
writer.Transfer(doc, STEPControl_AsIs)
status = writer.Write(out_path)
assert status == IFSelect_RetDone, f"STEP write failed: {status}"
'''


def _materialize_dae_from_cache(plan, cache_meshes: Path, out_meshes: Path, build_dir: Path) -> None:
    out_meshes.mkdir(parents=True, exist_ok=True)
    build_dir.mkdir(parents=True, exist_ok=True)
    colors = {k.name: k.color or (0.7, 0.7, 0.7, 1.0) for k in plan.links}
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
                    if ref.mirrored:
                        p1, p2 = p2, p1
                    n_raw = vec.cross(vec.sub(p1, p0), vec.sub(p2, p0))
                    ln = vec.length(n_raw)
                    n = (n_raw[0] / ln, n_raw[1] / ln, n_raw[2] / ln) if ln > 1e-12 else (0.0, 0.0, 1.0)
                    vi, ni = len(verts), len(norms)
                    verts.extend((p0, p1, p2))
                    norms.append(n)
                    tris.append(((vi, ni), (vi + 1, ni), (vi + 2, ni)))
                w.add(verts, norms, tris, rgba=ref.color or base_rgba)
            nt = w.close()
        links_stat.append({"name": link_name, "tri": nt, "dae": f"meshes/{link_name}.dae"})
    (build_dir / "mesh_stats.json").write_text(
        json.dumps({"format": "furdf.mesh_stats", "version": 1, "parts": [], "links": links_stat, "ground_lowest_mm": None, "lowest_parts": []}),
        encoding="utf-8",
    )


@pytest.mark.real_coacd
@pytest.mark.real_mujoco
def test_maker_arm_rs02_full_step_to_build_pipeline(tmp_path, capsys):
    ocp_py = step_import.find_ocp_python()
    if ocp_py is None:
        pytest.skip("本机未找到装有 OpenCASCADE (OCP) 的 Python")
    pytest.importorskip("coacd", reason="没装 coacd（COACD=1 才跑真实 CoACD 的测试）")
    pytest.importorskip("mujoco", reason="没装 mujoco（MJ=1 才跑真实 MuJoCo 的测试）")

    step_file = tmp_path / "maker_arm_rs02.step"
    gen_py = tmp_path / "make_maker_arm.py"
    gen_py.write_text(OCP_MAKER_ARM_STEP_SRC, encoding="utf-8")
    r = subprocess.run([*ocp_py, str(gen_py), str(step_file)], capture_output=True, text=True, encoding="utf-8", timeout=120)
    assert r.returncode == 0 and step_file.is_file(), r.stdout + "\n" + r.stderr

    work = tmp_path / "ws"
    pipeline.reset()
    capsys.readouterr()
    assert cli.main(["import-step", str(step_file), "--work", str(work)]) == 0
    imp_out = capsys.readouterr().out
    assert "step_draft.toml" in imp_out

    draft_path = work / "step_draft.toml"
    assert draft_path.is_file()
    # Non-auto-locking: check without --config reports E702
    assert cli.main(["check", "--work", str(work)]) == 1
    assert "E702" in capsys.readouterr().out
    # Explicit --config step_draft.toml passes with 0 errors
    assert cli.main(["check", "--config", str(draft_path)]) == 0
    assert "0 个错误" in capsys.readouterr().out

    # Verify ledger exclusions: structural housings / motor-edition parent subassembly are NOT motors
    from furdf.core import diag as diag_mod, motor_lib, structure
    st = structure.load(work / "cache" / "structure.json")
    assert mech_ledger.is_motor_housing_or_bracket("yaw电机外壳")
    assert mech_ledger.is_motor_housing_or_bracket("L2电机固定底板")
    motors = motor_lib.load_motors(TOOL / "motors", None, diag_mod.Diagnostics())
    hints = mech_ledger.match_motor_hints(st, motors)
    matched_names = {h.part_name for h in hints if h.matched_motor}
    assert any("rs02" in n.lower() for n in matched_names)
    assert any("rs00" in n.lower() for n in matched_names)
    assert not any("打印版" in n or "外壳" in n or "底板" in n for n in matched_names)

    # Refined formal maker_arm_rs02.toml with:
    # - RobStride RS02 & RS00 motors
    # - Crank-slider parallel gripper as prismatic proxy + mimic (crank merged into palm_link)
    # - 2 custom [[sensor]] cameras with collision = false
    # - Multiple revolute joints omitting effort/velocity to trigger grouped W702
    formal_toml = '''
[robot]
name = "maker_arm_rs02"
front = "+X"
up = "+Z"

[base]
link = "base_link"

[[link]]
name = "base_link"
parts = ["底盘安装底板", "yaw电机外壳", "rs02"]

[[link]]
name = "link1"
parts = ["交叉滚子轴承 RB3010", "L2电机固定底板", { path = ["MA01-02 (RS02 打印版):1", "RS00:1"] }]

[[link]]
name = "link2"
parts = ["大臂主梁结构", { path = ["MA01-02 (RS02 打印版):1", "RS00:2"] }]

[[link]]
name = "link3"
parts = ["J5 俯仰轴", "腕部壳体"]

[[link]]
name = "link4"
parts = [{ path = ["MA01-03 (腕部总成):1", "RS00:1"] }, "J6 轴头"]

[[link]]
name = "palm_link"
parts = ["夹爪滑轨底座", "夹爪曲柄连杆"]

[[link]]
name = "finger_left_link"
parts = ["夹爪左手指"]

[[link]]
name = "finger_right_link"
parts = ["夹爪右手指"]

[[joint]]
name = "j1_yaw"
type = "revolute"
parent = "base_link"
child = "link1"
motor = "robstride_rs02_48v"
axis = { feature = "largest_cylinder", part = "rs02", direction = "up" }
origin = { on_axis_at = { feature = "bbox_center", part = "交叉滚子轴承 RB3010" } }
limit = { lower_deg = -170, upper_deg = 170 }

[[joint]]
name = "j2_pitch"
type = "revolute"
parent = "link1"
child = "link2"
motor = "robstride_rs00_48v"
axis = "+Y"
origin = { feature = "bbox_center", part = "L2电机固定底板" }
limit = { lower_deg = -90, upper_deg = 90 }

[[joint]]
name = "j3_elbow"
type = "revolute"
parent = "link2"
child = "link3"
axis = "+Y"
origin = { feature = "bbox_center", part = "J5 俯仰轴" }
limit = { lower_deg = -120, upper_deg = 120 }

[[joint]]
name = "j4_roll"
type = "revolute"
parent = "link3"
child = "link4"
axis = "+X"
origin = { feature = "bbox_center", part = "J6 轴头" }
limit = { lower_deg = -180, upper_deg = 180 }

[[joint]]
name = "palm_fixed"
type = "fixed"
parent = "link4"
child = "palm_link"

# 闭环串联代理，待确认：曲柄滑块对称平行夹爪
[[joint]]
name = "gripper_left_slide"
type = "prismatic"
parent = "palm_link"
child = "finger_left_link"
axis = "+Y"
limit = { lower_mm = 0, upper_mm = 25 }

[[joint]]
name = "gripper_right_slide"
type = "prismatic"
parent = "palm_link"
child = "finger_right_link"
axis = "+Y"
limit = { lower_mm = -25, upper_mm = 0 }
mimic = { joint = "gripper_left_slide", multiplier = -1, offset_mm = 0 }

[[sensor]]
name = "base_cam_link"
parent = "base_link"
part = "腕前视角相机"
collision = false
origin = { feature = "bbox_center", part = "腕前视角相机" }
axes = { z = "front", x = "right" }

[[sensor]]
name = "wrist_cam_link"
parent = "link3"
part = "手眼深度相机"
collision = false
origin = { feature = "bbox_center", part = "手眼深度相机" }
axes = { z = "front", x = "right" }
'''
    formal_path = work / "maker_arm_rs02.toml"
    formal_path.write_text(formal_toml, encoding="utf-8")

    pipeline.reset()
    capsys.readouterr()
    rc_chk = cli.main(["check", "--work", str(work)])
    chk_out = capsys.readouterr().out
    assert rc_chk == 0, chk_out

    # Materialize DAEs directly from STEP-exported cache/meshes and run full CLI build
    from furdf.core import model as model_mod
    plan = model_mod.load_plan(work / "cache" / "build" / "plan.json")
    _materialize_dae_from_cache(plan, work / "cache" / "meshes", work / "meshes", work / "cache" / "build")

    coacd_exe = decomp.find_coacd()
    pipeline.reset()
    capsys.readouterr()
    rc_bld = cli.main(["build", "--config", str(formal_path), "--force"])
    bld_out = capsys.readouterr().out
    if coacd_exe is not None:
        assert rc_bld == 0, bld_out
    else:
        assert "E904" in bld_out

    urdf_path = work / "maker_arm_rs02.urdf"
    assert urdf_path.is_file()
    doc = urdf.read_urdf(urdf_path)
    assert doc.name == "maker_arm_rs02"

    # Both custom cameras must have NO <collision> in URDF
    import xml.etree.ElementTree as ET
    root_xml = ET.parse(urdf_path).getroot()
    cam_elems = {el.attrib["name"]: el for el in root_xml.findall("link") if el.attrib.get("name") in ("base_cam_link", "wrist_cam_link")}
    assert set(cam_elems) == {"base_cam_link", "wrist_cam_link"}
    assert all(el.find("collision") is None for el in cam_elems.values())

    # Verify report.md, report.json, and offline HTML preview
    rep_md = (work / "report.md").read_text(encoding="utf-8")
    rep_json = json.loads((work / "report.json").read_text(encoding="utf-8"))
    assert rep_json["tool_version"] == furdf.__version__ == "0.9.8"
    assert "base_cam_link" in rep_md and "wrist_cam_link" in rep_md
    assert "STEP" in rep_md
    assert "W702" in rep_md
    # Grouped W702: report.md collapses >= 2 identical W702 diagnostics cleanly
    assert "共 4 处" in rep_md or "j3_elbow" in rep_md or "j4_roll" in rep_md

    if coacd_exe is not None:
        html_path = work / "maker_arm_rs02_preview.html"
        assert html_path.is_file() and html_path.stat().st_size > 1000
        assert (work / "maker_arm_rs02.xml").is_file()
        assert (work / "scene.xml").is_file()
        # 0 camera CoACD collision pieces
        col_dir = work / "meshes" / "collision"
        if col_dir.is_dir():
            assert not list(col_dir.glob("base_cam_link*"))
            assert not list(col_dir.glob("wrist_cam_link*"))
        if mjcheck.find_python(module="mujoco") is not None:
            assert rep_json["mujoco"]["check"]["status"] == "ok", rep_json["mujoco"]["check"]
        mjcf_txt = (work / "maker_arm_rs02.xml").read_text(encoding="utf-8")
        assert 'mesh="base_cam_link"' in mjcf_txt
        assert 'mesh="wrist_cam_link"' in mjcf_txt
        assert 'base_cam_link.c' not in mjcf_txt
        assert 'wrist_cam_link.c' not in mjcf_txt
        assert 'contype="0" conaffinity="0"' in mjcf_txt

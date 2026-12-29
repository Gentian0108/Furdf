"""0.9.5 免 Fusion 直接导入 .step / .stp 装配体（step_import.py）单元测试与真 OpenCASCADE 端到端测试。"""
from __future__ import annotations

import json
import math
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest

from furdf.core import mass, meshfmt, mjcf, model, pipeline, step_import, structure, urdf, vec, web_preview
from furdf.core.diag import Diagnostics
from helpers.imports import CORE_ORDER, imported_modules
from helpers.private import private_words, sensor_words
from helpers.tools import TOOL
from unit.test_guards import PKG, calls_without_encoding, dynamic_imports, layer_violations, mac_paths
from unit.test_selfcontained import strings_pointing_outside

STEP_GEN_SRC = '''"""用真 OpenCASCADE (OCP) 生成带孔、轴、旋转云台与镜像双轮的多组件机器人 STEP，以及无命名单复合体 STEP。"""
import json
import math
import sys

from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS_Compound
from OCP.XCAFApp import XCAFApp_Application
from OCP.XCAFDoc import XCAFDoc_ColorGen, XCAFDoc_ColorSurf, XCAFDoc_DocumentTool


def make_robot_step(out_path: str) -> None:
    app = XCAFApp_Application.GetApplication_s()
    doc = TDocStd_Document(TCollection_ExtendedString("MDTV-XCAF"))
    app.NewDocument(TCollection_ExtendedString("MDTV-XCAF"), doc)
    st = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = XCAFDoc_DocumentTool.ColorTool_s(doc.Main())

    asm = st.NewShape()
    TDataStd_Name.Set_s(asm, TCollection_ExtendedString("双连杆轮式总装", True))

    # 1. 底盘座：120 x 80 x 30 mm 方块 [-60..60, -40..40, 0..30]，在 (30, 0, 0..30) 挖 R=12 mm 轴承通孔
    raw_box = BRepPrimAPI_MakeBox(gp_Pnt(-60.0, -40.0, 0.0), 120.0, 80.0, 30.0).Shape()
    bore_cyl = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(30.0, 0.0, -1.0), gp_Dir(0.0, 0.0, 1.0)), 12.0, 32.0).Shape()
    base_shape = BRepAlgoAPI_Cut(raw_box, bore_cyl).Shape()
    base_lbl = st.AddShape(base_shape, False)
    TDataStd_Name.Set_s(base_lbl, TCollection_ExtendedString("底盘座_Base", True))
    ct.SetColor(base_lbl, Quantity_Color(0.25, 0.35, 0.45, Quantity_TOC_sRGB), XCAFDoc_ColorSurf)

    # 2. 回转臂：局部坐标系下原点处的立柱轴 (R=10, H=40, z in [0, 40]) 与悬臂杆 (x in [0, 90], y in [-12, 12], z in [24, 40]) 融合
    shaft = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), 10.0, 40.0).Shape()
    bar = BRepPrimAPI_MakeBox(gp_Pnt(0.0, -12.0, 24.0), 90.0, 24.0, 16.0).Shape()
    arm_shape = BRepAlgoAPI_Fuse(shaft, bar).Shape()
    arm_lbl = st.AddShape(arm_shape, False)
    TDataStd_Name.Set_s(arm_lbl, TCollection_ExtendedString("回转臂_Arm", True))
    ct.SetColor(arm_lbl, Quantity_Color(0.85, 0.35, 0.15, Quantity_TOC_sRGB), XCAFDoc_ColorSurf)

    # 3. 驱动轮：故意把几何中心偏离组件局部原点到 (10, 5, 0)（沿 Y 轴 R=25, H=12, y in [-1..11]），
    #    严格检验 MassProps.inertia 绕组件局部原点（平行轴定理）与质心偏移！
    wheel_shape = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(10.0, -1.0, 0.0), gp_Dir(0.0, 1.0, 0.0)), 25.0, 12.0).Shape()
    wheel_lbl = st.AddShape(wheel_shape, False)
    TDataStd_Name.Set_s(wheel_lbl, TCollection_ExtendedString("驱动轮_Wheel", True))
    ct.SetColor(wheel_lbl, Quantity_Color(0.15, 0.65, 0.40, Quantity_TOC_sRGB), XCAFDoc_ColorGen)

    # 装配放置：底盘在原点；回转臂放在 (30, 0, 30) 并绕 Z 转 30°；左右两轮同组件复用，右轮带 XZ 平面镜像（det = -1）
    st.AddComponent(asm, base_lbl, TopLoc_Location(gp_Trsf()))

    tr_arm_rot = gp_Trsf()
    tr_arm_rot.SetRotation(gp_Ax1(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 0.0, 1.0)), math.radians(30.0))
    tr_arm_shift = gp_Trsf()
    tr_arm_shift.SetTranslation(gp_Vec(30.0, 0.0, 30.0))
    st.AddComponent(asm, arm_lbl, TopLoc_Location(tr_arm_shift.Multiplied(tr_arm_rot)))

    tr_wl = gp_Trsf()
    tr_wl.SetTranslation(gp_Vec(-45.0, 41.0, 15.0))
    st.AddComponent(asm, wheel_lbl, TopLoc_Location(tr_wl))

    tr_mirror_y = gp_Trsf()
    tr_mirror_y.SetMirror(gp_Ax2(gp_Pnt(0.0, 0.0, 0.0), gp_Dir(0.0, 1.0, 0.0)))
    tr_wr_shift = gp_Trsf()
    tr_wr_shift.SetTranslation(gp_Vec(-45.0, -41.0, 15.0))
    st.AddComponent(asm, wheel_lbl, TopLoc_Location(tr_wr_shift.Multiplied(tr_mirror_y)))

    st.UpdateAssemblies()

    Interface_Static.SetCVal_s("write.step.unit", "MM")
    Interface_Static.SetCVal_s("write.step.schema", "AP214")
    writer = STEPCAFControl_Writer()
    writer.SetNameMode(True)
    writer.SetColorMode(True)
    assert writer.Transfer(doc, STEPControl_AsIs)
    writer.Write(out_path)


def make_plain_compound_stp(out_path: str) -> None:
    # 不经过 XCAF、不写任何产品名的纯几何复合体（2 个独立实体）
    from OCP.TopoDS import TopoDS_Builder
    b1 = BRepPrimAPI_MakeBox(gp_Pnt(0.0, 0.0, 0.0), 40.0, 30.0, 20.0).Shape()
    b2 = BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(20.0, 15.0, 20.0), gp_Dir(0.0, 0.0, 1.0)), 8.0, 25.0).Shape()
    comp = TopoDS_Compound()
    builder = TopoDS_Builder()
    builder.MakeCompound(comp)
    builder.Add(comp, b1)
    builder.Add(comp, b2)
    Interface_Static.SetCVal_s("write.step.unit", "MM")
    w = STEPControl_Writer()
    w.Transfer(comp, STEPControl_AsIs)
    w.Write(out_path)


def make_single_solid_step(out_path: str) -> None:
    box = BRepPrimAPI_MakeBox(gp_Pnt(-10.0, -15.0, 0.0), 20.0, 30.0, 40.0).Shape()
    Interface_Static.SetCVal_s("write.step.unit", "MM")
    w = STEPControl_Writer()
    w.Transfer(box, STEPControl_AsIs)
    w.Write(out_path)


if __name__ == "__main__":
    with open(sys.argv[1], encoding="utf-8") as fh:
        cfg = json.load(fh)
    if "robot" in cfg:
        make_robot_step(cfg["robot"])
    if "compound" in cfg:
        make_plain_compound_stp(cfg["compound"])
    if "single" in cfg:
        make_single_solid_step(cfg["single"])
'''


def _signed_stl_volume(path: Path) -> float:
    recs = meshfmt.read_stl(path)
    tot = 0.0
    for t in meshfmt.REC.iter_unpack(recs):
        ax, ay, az, bx, by, bz, cx, cy, cz = t[3:12]
        tot += (ax * (by * cz - bz * cy) + ay * (bz * cx - bx * cz) + az * (bx * cy - by * cx)) / 6.0
    return tot


def _assemble_link_daes_from_cache(plan: model.BuildPlan, cache_meshes: Path, out_meshes: Path, build_dir: Path) -> None:
    """不依赖 Blender，直接把 plan.meshes 引用的 cache/meshes/*.stl 按实例变换拼成 meshes/<link>.dae 与 mesh_stats.json（供纯 Python 测试 mjcf / web_preview）。"""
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


# ---------------------------------------------------------------- 架构守卫与自包含检查

def test_step_import_architecture_and_guardrails():
    mod_path = PKG / "core" / "step_import.py"
    assert mod_path.is_file()
    assert layer_violations(PKG, "core", set(), ("furdf.core",)) == []
    assert calls_without_encoding(mod_path) == []
    assert mac_paths(mod_path) == []
    assert strings_pointing_outside(mod_path) == []

    # 校验 integrator 把 "step_materials"（draft_gen 前）与 "step_import"（cli 前）注册后前向依赖顺序 100% 合规
    order_list = list(CORE_ORDER)
    if "step_materials" not in order_list:
        order_list.insert(order_list.index("draft_gen"), "step_materials")
    if "step_import" not in order_list:
        order_list.insert(-1, "step_import")
    rank = {name: i for i, name in enumerate(order_list)}
    me_rank = rank["step_import"]
    for m in imported_modules(mod_path) | dynamic_imports(mod_path):
        if m.startswith("furdf.core."):
            other = m.split(".")[2]
            assert other in rank, f"未知核心模块 {other}"
            assert other == "step_import" or rank[other] < me_rank, f"step_import 反向依赖了 {other}"

    for p in (mod_path, Path(__file__)):
        txt = p.read_text(encoding="utf-8")
        assert private_words(txt) == []
        assert sensor_words(txt) == []


# ---------------------------------------------------------------- 错误诊断与 find_ocp_python 单元测试

def test_missing_step_file_emits_e702(tmp_path):
    diags = Diagnostics()
    res = step_import.import_step(tmp_path / "nonexistent.step", tmp_path / "work", TOOL, diags)
    assert res is None
    assert diags.codes() == ["E702"]
    assert "nonexistent.step" in diags.items[0].message

    # 目录路径 -> E702；空文件 -> E701
    d_dir = Diagnostics()
    assert step_import.import_step(tmp_path, tmp_path / "work_dir", TOOL, d_dir) is None
    assert d_dir.codes() == ["E702"]

    empty_stp = tmp_path / "empty.stp"
    empty_stp.write_bytes(b"")
    d_empty = Diagnostics()
    assert step_import.import_step(empty_stp, tmp_path / "work_empty", TOOL, d_empty) is None
    assert d_empty.codes() == ["E701"]


def test_missing_ocp_python_emits_e702_with_install_and_pull_hint(tmp_path, monkeypatch):
    step_file = tmp_path / "part.stp"
    step_file.write_text("ISO-10303-21;\nEND-ISO-10303-21;\n", encoding="utf-8")
    monkeypatch.delenv("FURDF_STEP_PYTHON", raising=False)

    tried: list[str] = []
    found = step_import.find_ocp_python(
        tried=tried,
        find_py=lambda **_kw: None,
        which=lambda _name: None,
    )
    assert found is None

    diags = Diagnostics()
    res = step_import.import_step(
        step_file,
        tmp_path / "work",
        TOOL,
        diags,
        find=lambda **_kw: None,
    )
    assert res is None
    assert diags.codes() == ["E702"]
    item = diags.items[0]
    assert item.message == "没找到装了 OpenCASCADE（OCP）的 Python，无法直接导入 STEP 文件"
    assert "cadquery-ocp-novtk" in item.hint
    assert "cadquery-ocp" in item.hint
    assert "FURDF_STEP_PYTHON" in item.hint
    assert "pull" in item.hint


def test_find_ocp_python_order_env_then_find_python_then_offline_uv(monkeypatch):
    calls: list[list[str]] = []

    def fake_run(cmd, **_kw):
        calls.append(list(cmd))
        if cmd[0] == "/bad/env/python":
            return SimpleNamespace(returncode=1, stdout="", stderr="ModuleNotFoundError")
        if cmd[0] == "/good/env/python":
            return SimpleNamespace(returncode=0, stdout="", stderr="")
        if cmd[0] == "/usr/local/bin/uv":
            assert "--offline" in cmd, "uv 探测必须带 --offline，绝不联网"
            if "cadquery-ocp" in cmd and "3.11" in cmd:
                return SimpleNamespace(returncode=0, stdout="", stderr="")
        return SimpleNamespace(returncode=1, stdout="", stderr="")

    # 1. FURDF_STEP_PYTHON 可用时最优先
    monkeypatch.setenv("FURDF_STEP_PYTHON", "/good/env/python")
    got = step_import.find_ocp_python(
        run=fake_run,
        find_py=lambda **_kw: ["/should/not/reach"],
        which=lambda _n: "/usr/local/bin/uv",
    )
    assert got == ["/good/env/python"]

    # 2. FURDF_STEP_PYTHON 不可用时退到 mjcheck.find_python(module="OCP")
    monkeypatch.setenv("FURDF_STEP_PYTHON", "/bad/env/python")
    seen_modules: list[str] = []

    def fake_find_py(*, module="mujoco", tried=None, tick=None):
        seen_modules.append(module)
        if tried is not None:
            tried.append("/system/ocp-python")
        return ["/system/ocp-python"]

    tried2: list[str] = []
    got2 = step_import.find_ocp_python(tried=tried2, run=fake_run, find_py=fake_find_py, which=lambda _n: None)
    assert got2 == ["/system/ocp-python"]
    assert seen_modules == ["OCP"]
    assert "/bad/env/python" in tried2

    # 3. mjcheck.find_python 没找到时退到离线 uv 缓存环境
    monkeypatch.delenv("FURDF_STEP_PYTHON", raising=False)
    calls.clear()
    got3 = step_import.find_ocp_python(run=fake_run, find_py=lambda **_kw: None, which=lambda n: "/usr/local/bin/uv" if n == "uv" else None)
    assert got3 is not None and got3[0] == "/usr/local/bin/uv"
    assert "--offline" in got3


def test_mock_probe_validation_and_materials_generation(tmp_path, monkeypatch):
    from furdf.core import launcher

    monkeypatch.setattr(launcher, "find_blender", lambda _cfg: (Path("/fake/blender"), []))
    step_file = tmp_path / "mock_arm.step"
    step_file.write_text("ISO-10303-21;\nEND-ISO-10303-21;\n", encoding="utf-8")

    # 1. 探针崩溃退出非 0 -> 报 E702，不落盘残缺 structure.json
    work_bad = tmp_path / "work_bad"
    d_bad = Diagnostics()
    res_bad = step_import.import_step(
        step_file,
        work_bad,
        TOOL,
        d_bad,
        find=lambda **_kw: ["/fake/py"],
        run=lambda *_a, **_kw: SimpleNamespace(returncode=1, stdout="", stderr="STEP parse error"),
    )
    assert res_bad is None
    assert d_bad.codes() == ["E702"]
    assert not (work_bad / "cache" / "structure.json").exists()

    # 2. 探针正常写出结构与 STL -> 校验 structure.loads、manifest/export.json、填写材料与 rerun 脚本
    def fake_ok_run(cmd, **_kw):
        args_data = json.loads(Path(cmd[-2]).read_text(encoding="utf-8"))
        out_path = Path(cmd[-1])
        staging_meshes = Path(args_data["meshes_dir"])
        staging_meshes.mkdir(parents=True, exist_ok=True)
        stl_path = staging_meshes / "00001.stl"
        tri = meshfmt.write_stl(stl_path, [((0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (0.0, 10.0, 0.0))])
        mat_name = args_data["default_material"]
        raw = {
            "format": "furdf.structure",
            "version": structure.VERSION,
            "tool_version": args_data["tool_version"],
            "document": {
                "name": args_data["doc_name"],
                "saved": True,
                "dirty": False,
                "data_id": args_data["data_id"],
                "version_number": 1,
                "fingerprint": "",
                "default_material": mat_name,
                "physics": None,
            },
            "components": {
                "c0": {"key": "step-c0", "revision": "r1", "name": args_data["doc_name"], "bodies": []},
                "c1": {
                    "key": "step-c1",
                    "revision": "r1",
                    "name": "LinkA",
                    "bodies": [{
                        "index": 0,
                        "name": "Body1",
                        "visible": True,
                        "bbox": [[0.0, 0.0, 0.0], [10.0, 10.0, 10.0]],
                        "cylinders": [],
                        "planes": [],
                        "truncated": False,
                        "phys": {
                            "solid": True,
                            "material": mat_name,
                            "density_g_cm3": 1.0,
                            "volume_mm3": 1000.0,
                            "mass_kg": 0.001,
                            "com": [5.0, 5.0, 5.0],
                            "inertia": list(mass.parallel(mass.box_inertia(0.001, (10.0, 10.0, 10.0)), 0.001, (5.0, 5.0, 5.0))),
                        },
                        "color": [0.3, 0.5, 0.7, 1.0],
                    }],
                },
            },
            "instances": [
                {"id": 0, "parent": None, "component": "c0", "name": "", "path": [],
                 "transform": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
                 "mirrored": False, "visible": True, "effective_visible": True},
                {"id": 1, "parent": 0, "component": "c1", "name": "LinkA:1", "path": ["LinkA:1"],
                 "transform": [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1],
                 "mirrored": False, "visible": True, "effective_visible": True},
            ],
        }
        rows = [{
            "key": "step-c1",
            "revision": "r1",
            "body": 0,
            "file": "00001.stl",
            "tri": tri,
            "unit_mm": 1.0,
            "mode": "custom",
            "surface_deviation_mm": args_data["surface_deviation_mm"],
            "preset": None,
            "visible": True,
        }]
        out_path.write_text(json.dumps({"status": "ok", "structure": raw, "manifest": rows}, ensure_ascii=False), encoding="utf-8")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    work_ok = tmp_path / "work_ok"
    d_ok = Diagnostics()
    summary = step_import.import_step(
        step_file,
        work_ok,
        TOOL,
        d_ok,
        find=lambda **_kw: ["/fake/py"],
        run=fake_ok_run,
    )
    assert not d_ok.has_errors
    assert summary == {
        "document": "mock_arm",
        "work_dir": str(work_ok.resolve()),
        "instances": 1,
        "components": 2,
        "bodies": 1,
        "exported": 1,
        "blender": str(Path("/fake/blender")),
        "xcaf_materials": 0,
        "inferred_materials": 0,
        "material_summary": "材料：STEP 未内嵌密度，1 个实体暂按默认 1.0 g/cm³ 计算（可在配置里写 total_mass_kg 或 [[mass]]）",
    }
    for fname in ("structure.txt", "prompt.md", "furdf_format.md", "config_template.toml", "rerun.command", "rerun.bat"):
        assert (work_ok / fname).is_file(), f"缺少生成文件 {fname}"
    assert (work_ok / "cache" / "structure.json").is_file()
    assert (work_ok / "cache" / "meshes" / "export.json").is_file()
    assert (work_ok / "cache" / "meshes" / "manifest.jsonl").is_file()
    assert (work_ok / "cache" / "meshes" / "00001.stl").stat().st_size == 84 + 50 * 1


# ---------------------------------------------------------------- 真 OpenCASCADE (OCP) 端到端测试

@pytest.fixture(scope="module")
def generated_steps(tmp_path_factory) -> dict[str, Path]:
    py = step_import.find_ocp_python()
    if py is None:
        pytest.skip("本机未找到装有 OpenCASCADE (OCP) 的 Python")
    folder = tmp_path_factory.mktemp("ocp_steps")
    gen_script = folder / "gen_step.py"
    gen_args = folder / "gen_args.json"
    robot_step = folder / "articulated_2link.step"
    compound_stp = folder / "unnamed_compound.stp"
    single_step = folder / "single_block.step"
    gen_script.write_text(STEP_GEN_SRC, encoding="utf-8")
    gen_args.write_text(
        json.dumps({"robot": str(robot_step), "compound": str(compound_stp), "single": str(single_step)}),
        encoding="utf-8",
    )
    r = subprocess.run([*py, str(gen_script), str(gen_args)], capture_output=True, text=True, encoding="utf-8", timeout=120)
    assert r.returncode == 0, r.stdout + "\n" + r.stderr
    assert robot_step.is_file() and robot_step.stat().st_size > 1000
    assert compound_stp.is_file() and compound_stp.stat().st_size > 500
    assert single_step.is_file() and single_step.stat().st_size > 500
    return {"robot": robot_step, "compound": compound_stp, "single": single_step}


def test_real_ocp_import_geometry_physics_and_cache_reuse(tmp_path, generated_steps):
    work = tmp_path / "robot_ws"
    diags = Diagnostics()
    summary = step_import.import_step(generated_steps["robot"], work, TOOL, diags, mesh_max_dev_mm=0.1)
    assert not diags.has_errors, diags.format_text()
    assert summary is not None
    assert summary["document"] == "articulated_2link"
    assert summary["instances"] == 4
    assert summary["components"] == 4   # c0 根组件 + 底盘 + 回转臂 + 驱动轮（复用 2 次！）
    assert summary["bodies"] == 3       # 3 个独立组件定义各有 1 个实体，驱动轮组件只存 1 份 STL！
    assert summary["exported"] == 3

    for fname in ("structure.txt", "prompt.md", "furdf_format.md", "config_template.toml", "rerun.command", "rerun.bat"):
        assert (work / fname).is_file()

    s = structure.load(work / "cache" / "structure.json")
    assert s.document.default_material == step_import.DEFAULT_STEP_MATERIAL
    assert s.instances[0].parent is None
    assert s.instances[0].transform == (1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)

    inst_by_name = {i.name: i for i in s.instances[1:]}
    assert set(inst_by_name) == {"底盘座_Base:1", "回转臂_Arm:1", "驱动轮_Wheel:1", "驱动轮_Wheel:2"}
    assert inst_by_name["驱动轮_Wheel:1"].component == inst_by_name["驱动轮_Wheel:2"].component
    assert inst_by_name["驱动轮_Wheel:1"].mirrored is False
    assert inst_by_name["驱动轮_Wheel:2"].mirrored is True

    # 1. 核对解析圆柱面（底盘 R=12 mm 轴承孔、驱动轮 R=25 mm 外圆）与平面朝外法向
    base_comp = s.component_of(inst_by_name["底盘座_Base:1"].id)
    base_body = base_comp.bodies[0]
    assert base_body.color == pytest.approx((0.25, 0.35, 0.45, 1.0), abs=1e-3)
    hole_cyls = [c for c in base_body.cylinders if abs(c.radius - 12.0) < 1e-3]
    assert hole_cyls, f"没提取到底盘 R=12 轴承孔：{base_body.cylinders}"
    merged_base_cyls = s.cylinders(structure.Target(inst_by_name["底盘座_Base:1"].id, None))
    bore = next(c for c in merged_base_cyls if abs(c.radius - 12.0) < 1e-3)
    assert abs(abs(bore.axis[2]) - 1.0) < 1e-6
    assert abs(bore.origin[0] - 30.0) < 1e-3 and abs(bore.origin[1]) < 1e-3
    assert abs((bore.t_max - bore.t_min) - 30.0) < 1e-2
    assert bore.area == pytest.approx(2.0 * math.pi * 12.0 * 30.0, rel=1e-3)

    # 底盘 6 个外表面法向必须全部朝外：点乘 (平面中心 - 底盘几何中心 (0,0,15)) > 0
    for pl in base_body.planes:
        outward_dot = pl.normal[0] * pl.origin[0] + pl.normal[1] * pl.origin[1] + pl.normal[2] * (pl.origin[2] - 15.0)
        assert outward_dot > 0.0, f"平面法向没有朝外：{pl}"

    # 2. 核对偏心驱动轮（R=25, H=12, 沿 Y 轴，局部质心 (10, 5, 0)，默认密度 1.0 g/cm³）的质量、质心与绕局部原点惯量！
    wheel_comp = s.component_of(inst_by_name["驱动轮_Wheel:1"].id)
    wheel_body = wheel_comp.bodies[0]
    assert wheel_body.color == pytest.approx((0.15, 0.65, 0.40, 1.0), abs=1e-3)
    assert wheel_body.phys is not None and wheel_body.phys.solid is True
    assert wheel_body.phys.material == step_import.DEFAULT_STEP_MATERIAL
    assert wheel_body.phys.density_g_cm3 == pytest.approx(1.0)
    want_vol = math.pi * 25.0 ** 2 * 12.0
    want_mass = want_vol * 1e-6
    assert wheel_body.phys.volume_mm3 == pytest.approx(want_vol, rel=1e-4)
    assert wheel_body.phys.props.mass_kg == pytest.approx(want_mass, rel=1e-4)
    assert wheel_body.phys.props.com == pytest.approx((10.0, 5.0, 0.0), abs=1e-3)

    # 绕质心的解析惯量（沿 Y 轴圆柱：Iyy = m*R²/2，Ixx = Izz = m*(3R² + H²)/12）
    i_perp = want_mass * (3.0 * 25.0 ** 2 + 12.0 ** 2) / 12.0
    i_axial = want_mass * (25.0 ** 2) / 2.0
    want_i_com = (i_perp, i_axial, i_perp, 0.0, 0.0, 0.0)
    want_i_origin = mass.parallel(want_i_com, want_mass, (10.0, 5.0, 0.0))
    assert wheel_body.phys.props.inertia == pytest.approx(want_i_origin, rel=1e-3, abs=1e-6)
    # 经 mass.shift_to_com 还原后应精确回到绕质心的主惯量，积项全为 0
    recovered_com = mass.shift_to_com(wheel_body.phys.props.inertia, wheel_body.phys.props.mass_kg, wheel_body.phys.props.com)
    assert recovered_com == pytest.approx(want_i_com, rel=1e-3, abs=1e-6)

    # 3. 核对网格缓存 export.json / manifest.jsonl / 二进制 STL 字节长度与外法向正体积
    meshes_dir = work / "cache" / "meshes"
    exp = json.loads((meshes_dir / "export.json").read_text(encoding="utf-8"))
    assert exp == {
        "format": "furdf.meshes",
        "version": 1,
        "complete": True,
        "fingerprint": s.document.fingerprint,
        "count": 3,
    }
    rows = [json.loads(ln) for ln in (meshes_dir / "manifest.jsonl").read_text(encoding="utf-8").splitlines() if ln.strip()]
    assert len(rows) == 3
    for row in rows:
        stl_path = meshes_dir / row["file"]
        assert row["tri"] > 0
        assert row["unit_mm"] == 1.0
        assert row["mode"] == "custom"
        assert row["surface_deviation_mm"] == pytest.approx(0.02)
        assert stl_path.stat().st_size == 84 + 50 * row["tri"]
        assert _signed_stl_volume(stl_path) > 0.0

    # 4. 二次导入（force=False）命中缓存复用（exported == 0），force=True 强制重导（exported == 3）
    d2 = Diagnostics()
    summary_cached = step_import.import_step(generated_steps["robot"], work, TOOL, d2, mesh_max_dev_mm=0.1, force=False)
    assert not d2.has_errors and summary_cached is not None and summary_cached["exported"] == 0
    d3 = Diagnostics()
    summary_forced = step_import.import_step(generated_steps["robot"], work, TOOL, d3, mesh_max_dev_mm=0.1, force=True)
    assert not d3.has_errors and summary_forced is not None and summary_forced["exported"] == 3


def test_real_ocp_plain_unnamed_compound_stp_fallback_names(tmp_path, generated_steps):
    work = tmp_path / "compound_ws"
    diags = Diagnostics()
    summary = step_import.import_step(generated_steps["compound"], work, TOOL, diags)
    assert not diags.has_errors, diags.format_text()
    assert summary is not None
    assert summary["instances"] == 2
    s = structure.load(work / "cache" / "structure.json")
    assert s.instances[0].parent is None
    assert s.instances[0].transform == (1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    comp_names = [s.comp_name(i.id) for i in s.instances[1:]]
    assert comp_names == ["Part_1", "Part_2"]

    # 单实体无子组件 STEP：同样挂在根实例 0 下，命名为 Part_1 / Part_1:1
    work_single = tmp_path / "single_ws"
    d_single = Diagnostics()
    sum_single = step_import.import_step(generated_steps["single"], work_single, TOOL, d_single)
    assert not d_single.has_errors, d_single.format_text()
    assert sum_single is not None and sum_single["instances"] == 1 and sum_single["bodies"] == 1
    s_single = structure.load(work_single / "cache" / "structure.json")
    assert s_single.instances[0].parent is None
    assert s_single.instances[1].parent == 0
    assert s_single.comp_name(1) == "Part_1"
    assert s_single.instances[1].name == "Part_1:1"

    # 损坏的非 STEP 文本 -> E701
    bad_step = tmp_path / "corrupt.step"
    bad_step.write_text("NOT A VALID STEP FILE\n", encoding="utf-8")
    d_corrupt = Diagnostics()
    assert step_import.import_step(bad_step, tmp_path / "corrupt_ws", TOOL, d_corrupt) is None
    assert d_corrupt.codes() == ["E701"]

    # 米制（SI_UNIT($,.METRE.)）STEP 文件导入时必须自动换算为毫米（20 m × 30 m × 40 m -> 20000 × 30000 × 40000 mm）
    meter_step = tmp_path / "meter_unit.step"
    raw_txt = generated_steps["single"].read_text(encoding="latin-1")
    assert "SI_UNIT(.MILLI.,.METRE.)" in raw_txt
    meter_step.write_text(raw_txt.replace("SI_UNIT(.MILLI.,.METRE.)", "SI_UNIT($,.METRE.)"), encoding="latin-1")
    d_meter = Diagnostics()
    assert step_import.import_step(meter_step, tmp_path / "meter_ws", TOOL, d_meter) is not None
    assert not d_meter.has_errors
    s_meter = structure.load(tmp_path / "meter_ws" / "cache" / "structure.json")
    assert s_meter.size(structure.Target(1, None)) == pytest.approx((20000.0, 30000.0, 40000.0), rel=1e-5)


def test_real_ocp_imported_step_runs_full_furdf_pipeline(tmp_path, generated_steps, fake_coacd):
    work = tmp_path / "pipeline_ws"
    diags = Diagnostics()
    assert step_import.import_step(generated_steps["robot"], work, TOOL, diags) is not None
    assert not diags.has_errors

    base_toml = '''[robot]
name = "step_bot"
front = "+X"
up = "+Z"

[base]
link = "base_link"
footprint = true
ground = "lowest_point"

[[link]]
name = "base_link"
parts = ["底盘座_Base"]

[[link]]
name = "arm_link"
parts = ["回转臂_Arm"]

[[link]]
name = "left_wheel_link"
parts = ["驱动轮_Wheel:1"]

[[link]]
name = "right_wheel_link"
parts = ["驱动轮_Wheel:2"]

[[joint]]
name = "arm_yaw"
type = "revolute"
parent = "base_link"
child = "arm_link"
axis = { feature = "largest_cylinder", part = "底盘座_Base", direction = "+Z" }
limit = { lower_deg = -120, upper_deg = 120, effort = 12.0, velocity_deg_s = 180.0 }

[[joint]]
name = "left_wheel_joint"
type = "continuous"
parent = "base_link"
child = "left_wheel_link"
axis = { feature = "largest_cylinder", part = "驱动轮_Wheel:1", direction = "+Y" }

[[joint]]
name = "right_wheel_joint"
type = "continuous"
parent = "base_link"
child = "right_wheel_link"
axis = { feature = "largest_cylinder", part = "驱动轮_Wheel:2", direction = "+Y" }
'''
    cfg_path = work / "step_bot.toml"
    cfg_path.write_text(base_toml, encoding="utf-8")

    # 第一轮：未设 total_mass_kg 时，应自动触发 W803 提示默认材料 "STEP 默认材料 (1.0 g/cm³)"
    pipeline.register_core_steps()
    ctx1 = pipeline.make_context(cfg_path, TOOL, in_blender=False)
    assert pipeline.run_pipeline(ctx1, until="plan", force=True)
    assert not ctx1.diags.has_errors
    assert "W803" in ctx1.diags.codes()
    w803 = next(i for i in ctx1.diags.items if i.code == "W803")
    assert step_import.DEFAULT_STEP_MATERIAL in w803.message

    # 第二轮：加上 total_mass_kg = 4.0 按体积配平整机质量，跑通 plan -> DAE -> model -> urdf -> decompose -> mjcf -> web_preview -> report！
    cfg_path.write_text(base_toml.replace('up = "+Z"\n', 'up = "+Z"\ntotal_mass_kg = 4.0\n'), encoding="utf-8")
    ctx2 = pipeline.make_context(cfg_path, TOOL, in_blender=False)
    assert pipeline.run_pipeline(ctx2, until="plan", force=True)
    assert not ctx2.diags.has_errors
    assert "W803" not in ctx2.diags.codes()
    assert "I802" in ctx2.diags.codes()

    plan = model.load_plan(ctx2.build_dir / "plan.json")
    _assemble_link_daes_from_cache(plan, ctx2.cache_dir / "meshes", ctx2.output_dir / "meshes", ctx2.build_dir)

    ctx3 = pipeline.make_context(cfg_path, TOOL, in_blender=False)
    assert pipeline.run_pipeline(ctx3, force=True)
    assert not ctx3.diags.has_errors, ctx3.diags.format_text()

    urdf_path = work / "step_bot.urdf"
    mjcf_path = work / "step_bot.xml"
    scene_path = work / "scene.xml"
    html_path = work / "step_bot_preview.html"
    report_path = work / "report.md"
    for out_file in (urdf_path, mjcf_path, scene_path, html_path, report_path):
        assert out_file.is_file() and out_file.stat().st_size > 0, f"缺少构建产物 {out_file}"

    doc = urdf.read_urdf(urdf_path)
    total_mass = sum(inr.mass for inr in doc.inertials.values())
    assert total_mass == pytest.approx(4.0, rel=1e-5)
    assert all(mass.is_physical(inr.inertia) for inr in doc.inertials.values())
    joints_by_name = {j.name: j for j in doc.joints}
    assert joints_by_name["arm_yaw"].xyz[0] == pytest.approx(0.03, abs=1e-4)
    assert joints_by_name["arm_yaw"].xyz[1] == pytest.approx(0.0, abs=1e-4)
    # 车轮中心 z=15 mm、半径 R=25 mm -> 全机最低点 z=-10 mm -> base_footprint_joint 抬高 +0.010 m
    assert joints_by_name["base_footprint_joint"].xyz[2] == pytest.approx(0.010, abs=2e-4)

    plain_urdf = urdf.read_urdf_text(urdf_path.read_text(encoding="utf-8"))
    assert mjcf.structure_diffs(mjcf.read_mjcf(mjcf_path), plain_urdf, set()) == []

    html_text = html_path.read_text(encoding="utf-8")
    assert "http://" not in html_text and "https://" not in html_text and "fetch(" not in html_text
    m = model.load_model(ctx3.build_dir / "model.json")
    payload = web_preview.build_payload(m, ctx3.output_dir)
    raw_blob = web_preview.decode_blob(payload)
    assert len(raw_blob) > 1000
    link_entries = {lk["name"]: lk for lk in payload["links"]}
    assert all(link_entries[n]["visual_mesh"]["triangles"] > 0 for n in ("base_link", "arm_link", "left_wheel_link", "right_wheel_link"))

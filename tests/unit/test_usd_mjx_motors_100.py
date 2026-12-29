"""1.0.0 Stream 3 单元测试：
1) [isaac] export_usd 与 [mujoco] mjx / max_hulls_per_link Schema、Config 校验与 plan.json / model.json 往返；
2) MuJoCo MJX 凸块预算模式（默认单 link 8 块 / 整机 64 块 / 默认阈值 >= 0.08）、CoACD max_convex_hull 参数传递、指纹与缓存失效及 W901 预算告警；
3) Blender OpenUSD 导出模块的纯 Python 契约、动态 RNA 参数兼容、Prim 名规范化与 E702 错误分支测试；
4) 4 款开源足式/人形准直驱关节电机（CubeMars AK60-6 V1.1 24V、AK70-10 V1.1 48V、MyActuator RMD-X6 V3、RMD-X8 Pro V2）官方规格核对与 URDF/MJCF 构建验证。
"""
from __future__ import annotations

import json
import math
import re
import subprocess
import sys
import types
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace

import pytest

from fakes.scenes import library as L
from fakes.scenes.builder import SceneBuilder
from furdf.core import config, decomp, fill, mjcf, model, motor_match, pipeline, report, schema, urdf
from furdf.core.diag import Diagnostics
from furdf.core.motor_lib import load_motors
from furdf.core.sensor_lib import load_library
from helpers.build import MINI, REPO, cfg, model_of, plan_of
from helpers.private import private_words, sensor_words
from helpers.voxel import CUBE_CELLS, U_CELLS, scene, write_mesh_dae

MOTORS_DIR = REPO / "Furdf" / "motors"
SENSORS_DIR = REPO / "Furdf" / "sensors"
TOOL_DIR = REPO / "Furdf"

EXPECTED_100_MOTORS = (
    ("cubemars_ak60_6_v11_24v", 9.0, 320.0, 2.435e-5 * 6**2, "AK60-6", "https://www.cubemars.com/"),
    ("cubemars_ak70_10_v11_48v", 24.8, 480.0, 4.14e-5 * 10**2, "AK70-10", "https://www.cubemars.com/"),
    ("myactuator_rmd_x6_v3", 8.0, 387.0, None, "RMD-X6", "https://www.myactuator.com/"),
    ("myactuator_rmd_x8_pro_v2", 25.0, 160.0, None, "RMD-X8", "https://www.myactuator.com/"),
)


def _sub(tmp_path: Path, name: str) -> Path:
    p = tmp_path / name
    p.mkdir(parents=True, exist_ok=True)
    return p


def _piece(m3: float = 1e-6, z: float = 0.0) -> dict:
    return {"verts": [[0.0, 0.0, z], [0.02, 0.0, z], [0.0, 0.02, z]], "faces": [[0, 1, 2]], "m3": m3}


# ================================================================ 1. Schema、Config 与行数上限守卫

def test_100_stream3_line_ceilings_and_schema_keys():
    ceilings = {
        REPO / "Furdf" / "furdf" / "core" / "schema.py": 300,
        REPO / "Furdf" / "furdf" / "core" / "config.py": 935,
        REPO / "Furdf" / "furdf" / "core" / "decomp.py": 720,
        REPO / "Furdf" / "furdf" / "blender" / "usd_export.py": 180,
        REPO / "Furdf" / "furdf" / "blender" / "preview.py": 600,
        REPO / "Furdf" / "furdf" / "blender" / "steps.py": 130,
    }
    for path, limit in ceilings.items():
        assert path.is_file(), path
        nlines = len(path.read_text(encoding="utf-8").splitlines())
        assert nlines <= limit, f"{path.name} 行数 {nlines} 超过上限 {limit}"

    assert any(k.name == "export_usd" and k.type == "bool" and k.default is False for k in schema.ISAAC_KEYS)
    assert any(k.name == "mjx" and k.type == "bool" and k.default is False for k in config.MUJOCO_KEYS)
    assert any(k.name == "max_hulls_per_link" and k.type == "int" and k.default is None for k in config.MUJOCO_KEYS)


def test_isaac_export_usd_and_mujoco_mjx_config_roundtrip(tmp_path: Path):
    s, base_toml, _ = L.arm3()

    # 1) 默认状态下 export_usd=False、mjx=False、max_hulls_per_link=None，且 plan.json 依然省略默认 isaac 键
    r_def, d_def = plan_of(_sub(tmp_path, "def"), s, base_toml)
    assert r_def is not None and not d_def.has_errors, d_def.format_text()
    assert r_def.plan.isaac["export_usd"] is False and r_def.plan.isaac["enabled"] is False
    assert "isaac" not in r_def.plan.to_json()
    assert r_def.plan.mujoco["mjx"] is False
    assert r_def.plan.mujoco["max_hulls_per_link"] is None

    # 2) 仅写 [isaac] export_usd = true（enabled 保持 false）与 [mujoco] mjx = true, max_hulls_per_link = 6
    custom = base_toml + "\n[isaac]\nexport_usd = true\n\n[mujoco]\nmjx = true\nmax_hulls_per_link = 6\n"
    m_cus, d_cus = model_of(_sub(tmp_path, "cus"), s, custom)
    assert m_cus is not None and not d_cus.has_errors, d_cus.format_text()
    assert m_cus.plan.isaac["enabled"] is False and m_cus.plan.isaac["export_usd"] is True
    assert m_cus.plan.mujoco["mjx"] is True and m_cus.plan.mujoco["max_hulls_per_link"] == 6

    pf = tmp_path / "plan.json"
    mf = tmp_path / "model.json"
    model.save_plan(m_cus.plan, pf)
    model.save_model(m_cus, mf)
    assert model.load_plan(pf).isaac["export_usd"] is True
    assert model.load_model(mf).plan.mujoco["mjx"] is True
    assert model.load_model(mf).plan.mujoco["max_hulls_per_link"] == 6

    # 3) [isaac] enabled = true 与 export_usd = true 同时启用
    both = base_toml + "\n[isaac]\nenabled = true\nexport_usd = true\n"
    m_both, d_both = model_of(_sub(tmp_path, "both"), s, both)
    assert m_both is not None and not d_both.has_errors
    assert m_both.plan.isaac["enabled"] is True and m_both.plan.isaac["export_usd"] is True


@pytest.mark.parametrize("extra_toml, want_where, want_msg_part", [
    ('[isaac]\nexport_usd = "yes"\n', "isaac.export_usd", "true / false"),
    ('[isaac]\nexport_usd = 1\n', "isaac.export_usd", "true / false"),
    ('[mujoco]\nmjx = "true"\n', "mujoco.mjx", "true / false"),
    ('[mujoco]\nmjx = 0\n', "mujoco.mjx", "true / false"),
    ('[mujoco]\nmax_hulls_per_link = 0\n', "mujoco.max_hulls_per_link", "max_hulls_per_link 必须是大于等于 1 的整数"),
    ('[mujoco]\nmax_hulls_per_link = -4\n', "mujoco.max_hulls_per_link", "max_hulls_per_link 必须是大于等于 1 的整数"),
    ('[mujoco]\nmax_hulls_per_link = true\n', "mujoco.max_hulls_per_link", "整数"),
    ('[mujoco]\nmax_hulls_per_link = 8.5\n', "mujoco.max_hulls_per_link", "整数"),
    ('[mujoco]\nmax_hulls_per_link = "8"\n', "mujoco.max_hulls_per_link", "整数"),
])
def test_export_usd_and_mjx_validation_errors(tmp_path: Path, extra_toml: str, want_where: str, want_msg_part: str):
    base = MINI + '[base]\nlink = "b"\n[[link]]\nname = "b"\nparts = ["*"]\n'
    c, d = cfg(_sub(tmp_path, re.sub(r"[^a-z0-9]+", "_", want_where + want_msg_part)), base + extra_toml)
    assert c is None
    hits = [i for i in d.items if i.code == "E111" and i.where == want_where]
    assert hits, d.format_text()
    assert want_msg_part in hits[0].message


# ================================================================ 2. MuJoCo MJX 凸块预算、指纹失效与 W901 诊断

def test_mjx_effective_budget_threshold_cache_invalidation_and_w901(tmp_path: Path):
    m = scene(tmp_path, {"base_link": CUBE_CELLS, "wheel_link": U_CELLS})
    for lk in m.links:
        if lk.name == "wheel_link":
            lk.coacd_threshold = 0.04  # 显式单 link 阈值不受 mjx 0.08 默认下限覆盖

    recorded_args: list[dict] = []

    def fake_find(tried=None, tick=None):
        return ["fake-py"], "1.0.14"

    def make_runner(n_pieces_by_link: dict[str, int]):
        def runner(cmd, **kw):
            args = json.loads(Path(cmd[-2]).read_text(encoding="utf-8"))
            recorded_args.append(args)
            obj_name = Path(args["obj"]).stem
            lk_name = re.sub(r"^coacd_\d+_", "", obj_name)
            cnt = n_pieces_by_link.get(lk_name, 1)
            res = {
                "coacd_version": "1.0.14",
                "mesh_m3": 1e-4,
                "seconds": 0.02,
                "pieces": [_piece(1e-6, float(i)) for i in range(cnt)],
            }
            Path(cmd[-1]).write_text(json.dumps(res), encoding="utf-8")
            return SimpleNamespace(returncode=0, stdout="", stderr="")
        return runner

    # 1) 默认模式（mjx=False, max_hulls_per_link=None）：无 max_convex_hull，base_link 用 0.05，wheel_link 用 0.04
    d0 = Diagnostics()
    data0 = decomp.decompose(m, tmp_path / "out", tmp_path / "cache", tmp_path / "build", d0,
                             find=fake_find, run=make_runner({"base_link": 10, "wheel_link": 2}))
    assert data0 is not None and d0.codes() == []
    assert data0["mjx"] is False and data0["max_hulls_per_link"] is None and data0["total_hulls"] == 12
    by_thr0 = {re.sub(r"^coacd_\d+_", "", Path(a["obj"]).stem): a for a in recorded_args}
    assert by_thr0["base_link"]["threshold"] == 0.05 and "max_convex_hull" not in by_thr0["base_link"]
    assert by_thr0["wheel_link"]["threshold"] == 0.04 and "max_convex_hull" not in by_thr0["wheel_link"]

    # 2) 开启 mjx = True（未设 max_hulls_per_link）：自动 cap = 8、未显式设阈值的 base_link 升至 0.08，缓存键改变触发重算！
    recorded_args.clear()
    m.plan.mujoco["mjx"] = True
    d1 = Diagnostics()
    data1 = decomp.decompose(m, tmp_path / "out", tmp_path / "cache", tmp_path / "build", d1,
                             find=fake_find, run=make_runner({"base_link": 10, "wheel_link": 3}))
    assert data1 is not None
    assert len(recorded_args) == 2  # 缓存未误命中无上限旧条目，全部重跑！
    by_thr1 = {re.sub(r"^coacd_\d+_", "", Path(a["obj"]).stem): a for a in recorded_args}
    assert by_thr1["base_link"]["threshold"] == 0.08 and by_thr1["base_link"]["max_convex_hull"] == 8
    assert by_thr1["wheel_link"]["threshold"] == 0.04 and by_thr1["wheel_link"]["max_convex_hull"] == 8
    assert data1["mjx"] is True and data1["max_hulls_per_link"] == 8 and data1["total_hulls"] == 13
    # base_link 生成了 10 块 > 8 块预算 -> W901 精确指向 link[base_link]
    assert d1.codes() == ["W901"]
    assert d1.items[0].where == "link[base_link]"
    assert "10" in d1.items[0].message and "8" in d1.items[0].message
    assert "max_hulls_per_link" in d1.items[0].hint and "coacd_threshold" in d1.items[0].hint

    # 再次以相同 mjx=True 运行：命中新缓存，无需起子进程，但告警通过 decompose_diagnostics 照常保留
    recorded_args.clear()
    d1_cached = Diagnostics()
    data1_cached = decomp.decompose(m, tmp_path / "out", tmp_path / "cache", tmp_path / "build", d1_cached,
                                    find=fake_find, run=make_runner({}))
    assert recorded_args == [] and all(r["cached"] for r in data1_cached["links"])
    assert d1_cached == d1

    # 3) 显式改 max_hulls_per_link = 4：缓存键再次失效并传入 max_convex_hull = 4
    recorded_args.clear()
    m.plan.mujoco["max_hulls_per_link"] = 4
    d2 = Diagnostics()
    data2 = decomp.decompose(m, tmp_path / "out", tmp_path / "cache", tmp_path / "build", d2,
                             find=fake_find, run=make_runner({"base_link": 4, "wheel_link": 4}))
    assert data2 is not None and len(recorded_args) == 2 and d2.codes() == []
    assert all(a["max_convex_hull"] == 4 for a in recorded_args)
    assert data2["max_hulls_per_link"] == 4 and data2["total_hulls"] == 8


def test_mjx_whole_robot_64_hull_budget_warning_and_report_integration(tmp_path: Path):
    # 单 link 均 <= 8 块（9 个 link × 8 块 = 72 块 > 64 块）：无单 link 超标，但触发整机 mujoco.mjx W901 预算告警
    dec_json = {
        "format": "furdf.decompose",
        "version": 1,
        "python": ["py"],
        "coacd_version": "1.0.14",
        "threshold": 0.08,
        "seed": 1,
        "fat_threshold": 2.0,
        "sliver_m3": 1e-9,
        "mjx": True,
        "max_hulls_per_link": 8,
        "total_hulls": 72,
        "seconds": 0.5,
        "links": [
            {"link": f"leg_link_{i}", "key": f"{i:064x}", "pieces": 8, "dropped": 0,
             "mesh_m3": 1e-4, "pieces_m3": 1.1e-4, "ratio": 1.1, "cached": False, "seconds": 0.05}
            for i in range(9)
        ],
    }
    d = decomp.decompose_diagnostics(dec_json)
    assert d.codes() == ["W901"]
    assert d.items[0].where == "mujoco.mjx"
    assert "72" in d.items[0].message and "64" in d.items[0].message

    # 验证 report.build_report 在步骤跳过时也能从 decompose.json 汇总该告警
    s, text, _ = L.arm3()
    work = _sub(tmp_path, "rep_work")
    m, d_m = model_of(work, s, text + "\n[mujoco]\nmjx = true\n")
    assert m is not None and not d_m.has_errors
    build_dir = _sub(work, "build")
    out_dir = _sub(work, "out")
    from furdf.core.model import MeshRef
    from furdf.core.vec import mat4_identity
    m.plan.meshes["base_link"] = [MeshRef("k", 0, "a.stl", 1.0, mat4_identity(), False, ("A:1",), True)]
    model.save_plan(m.plan, build_dir / "plan.json")
    model.save_model(m, build_dir / "model.json")
    (build_dir / "decompose.json").write_text(json.dumps(dec_json, ensure_ascii=False), encoding="utf-8")
    rep = report.build_report(build_dir, out_dir)
    assert any(x["code"] == "W901" and x["where"] == "mujoco.mjx" and "72" in x["message"] for x in rep["diagnostics"])


def test_pipeline_decompose_fingerprint_invalidates_when_mjx_or_max_hulls_changes(tmp_path: Path, monkeypatch):
    work = _sub(tmp_path, "pipe_mjx")
    cfg_path = L.write_work("arm3", work)
    probe_calls: list[dict] = []

    def fake_find(tried=None, tick=None):
        return ["fake-py"], "1.0.14"

    def fake_run(cmd, **kw):
        args = json.loads(Path(cmd[-2]).read_text(encoding="utf-8"))
        probe_calls.append(args)
        Path(cmd[-1]).write_text(json.dumps({
            "coacd_version": "1.0.14", "mesh_m3": 1e-4, "seconds": 0.01, "pieces": [_piece(1e-6)],
        }), encoding="utf-8")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(decomp, "find_coacd", fake_find)
    monkeypatch.setattr(decomp, "run_probe", fake_run)

    # 先跑 plan + model，再为每个有网格的 link 放入假 DAE（模拟 mesh 步骤输出）
    pipeline.reset()
    pipeline.register_core_steps()
    try:
        ctx1 = pipeline.make_context(cfg_path, TOOL_DIR, in_blender=False)
        assert pipeline.run_pipeline(ctx1, until="model"), ctx1.diags.format_text()
        m1 = model.load_model(ctx1.build_dir / "model.json")
        for lk in m1.links:
            m1.plan.meshes[lk.name] = m1.plan.meshes.get(lk.name) or []
        # 用 helpers.build / write_mesh_dae 给 base_link 和 link1 放网格并写进 cache/meshes 清单之外的直接测试：
        # 更真实：直接给 L.write_work 自带的网格缓存配出输出 DAE
        for name in ("base_link", "link1", "link2", "link3"):
            write_mesh_dae(ctx1.output_dir / "meshes" / f"{name}.dae", CUBE_CELLS, size=10.0 + len(name))

        ctx_run1 = pipeline.make_context(cfg_path, TOOL_DIR, in_blender=False)
        assert pipeline.run_pipeline(ctx_run1, until="decompose"), ctx_run1.diags.format_text()
        n_distinct = len(probe_calls)
        assert n_distinct >= 2

        # 配置未变重跑：decompose 步骤按指纹跳过，0 次子进程调用
        probe_calls.clear()
        ctx_skip = pipeline.make_context(cfg_path, TOOL_DIR, in_blender=False)
        assert pipeline.run_pipeline(ctx_skip, until="decompose"), ctx_skip.diags.format_text()
        assert probe_calls == []

        # 打开 [mujoco] mjx = true：model.json 与 cache_key 同步更新，decompose 自动重跑并传入 max_convex_hull = 8
        orig_toml = cfg_path.read_text(encoding="utf-8")
        cfg_path.write_text(orig_toml + "\n[mujoco]\nmjx = true\n", encoding="utf-8")
        ctx_mjx = pipeline.make_context(cfg_path, TOOL_DIR, in_blender=False)
        assert pipeline.run_pipeline(ctx_mjx, until="decompose"), ctx_mjx.diags.format_text()
        assert len(probe_calls) == n_distinct
        assert all(a.get("max_convex_hull") == 8 and a.get("threshold") == 0.08 for a in probe_calls)

        # 再改 max_hulls_per_link = 3：再次自动重跑并传入 max_convex_hull = 3
        probe_calls.clear()
        cfg_path.write_text(orig_toml + "\n[mujoco]\nmjx = true\nmax_hulls_per_link = 3\n", encoding="utf-8")
        ctx_cap = pipeline.make_context(cfg_path, TOOL_DIR, in_blender=False)
        assert pipeline.run_pipeline(ctx_cap, until="decompose"), ctx_cap.diags.format_text()
        assert len(probe_calls) == n_distinct
        assert all(a.get("max_convex_hull") == 3 for a in probe_calls)
    finally:
        pipeline.reset()


@pytest.mark.real_coacd
def test_probe_src_handles_both_modern_and_legacy_coacd_signatures(tmp_path: Path):
    if find_coacd := decomp.find_coacd():
        py_cmd = find_coacd[0]
    else:
        pytest.importorskip("numpy", reason="探针依赖 numpy")
        py_cmd = [sys.executable]
    tetra = ["v 0 0 0", "v 1 0 0", "v 0 1 0", "v 0 0 1", "f 1 3 2", "f 1 2 4", "f 1 4 3", "f 2 3 4"]
    obj = tmp_path / "in.obj"
    obj.write_text("\n".join(tetra) + "\n", encoding="utf-8")
    probe = tmp_path / "coacd_probe.py"
    probe.write_text(decomp.PROBE_SRC, encoding="utf-8")
    args_path, out_path = tmp_path / "args.json", tmp_path / "out.json"
    args_path.write_text(json.dumps({"obj": str(obj), "threshold": 0.08, "seed": 1, "max_convex_hull": 5}), encoding="utf-8")

    harness = tmp_path / "run_harness.py"
    harness.write_text("""import json, runpy, sys, types
probe, args_p, out_p, mode = sys.argv[1:5]
seen = []
stub = types.ModuleType("coacd")
stub.set_log_level = lambda level: None
stub.Mesh = lambda v, f: (v, f)
if mode == "modern":
    def run_coacd(mesh, threshold=0.05, max_convex_hull=-1, seed=0):
        seen.append([threshold, max_convex_hull, seed])
        return [(mesh[0], mesh[1])]
else:
    def run_coacd(mesh, threshold=0.05, seed=0):
        seen.append([threshold, seed])
        return [(mesh[0], mesh[1])]
stub.run_coacd = run_coacd
sys.modules["coacd"] = stub
sys.argv = [probe, args_p, out_p]
runpy.run_path(probe, run_name="probe_test")
print(json.dumps(seen))
""", encoding="utf-8")

    r_mod = subprocess.run([*py_cmd, str(harness), str(probe), str(args_path), str(out_path), "modern"],
                           capture_output=True, text=True, encoding="utf-8", check=True)
    assert json.loads(r_mod.stdout.strip()) == [[0.08, 5, 1]]
    assert len(json.loads(out_path.read_text(encoding="utf-8"))["pieces"]) == 1

    r_leg = subprocess.run([*py_cmd, str(harness), str(probe), str(args_path), str(out_path), "legacy"],
                           capture_output=True, text=True, encoding="utf-8", check=True)
    assert json.loads(r_leg.stdout.strip()) == [[0.08, 1]]


@pytest.mark.real_coacd
def test_real_coacd_respects_max_convex_hull_on_concave_mesh(tmp_path: Path):
    found = decomp.find_coacd()
    if found is None:
        pytest.skip("本机未找到装有 coacd 的 Python")
    m = scene(tmp_path, {"base_link": U_CELLS})
    m.plan.mujoco["mjx"] = True
    m.plan.mujoco["max_hulls_per_link"] = 2
    d = Diagnostics()
    data = decomp.decompose(m, tmp_path / "out", tmp_path / "cache", tmp_path / "build", d, find=lambda **_: found)
    assert data is not None and not d.has_errors, d.format_text()
    assert data["mjx"] is True and data["max_hulls_per_link"] == 2
    assert len(data["links"]) == 1 and 1 <= data["links"][0]["pieces"] <= 2


# ================================================================ 3. OpenUSD 导出模块纯 Python 契约与错误分支覆盖

def test_usd_export_pure_helpers_and_error_diagnostics(tmp_path: Path, monkeypatch):
    # 使用轻量 stub bpy 在无 Blender 环境下验证 usd_export 的参数过滤、Prim 规范化、状态恢复与 E702 错误分支
    stub_bpy = types.ModuleType("bpy")
    monkeypatch.setitem(sys.modules, "bpy", stub_bpy)
    sys.modules.pop("furdf.blender.usd_export", None)
    import importlib
    usd_export = importlib.import_module("furdf.blender.usd_export")
    try:
        assert usd_export.sanitize_prim_name("arm3") == "arm3"
        assert usd_export.sanitize_prim_name("100_bot") == "_100_bot"
        assert usd_export.sanitize_prim_name("my-robot.v1") == "my_robot_v1"
        assert usd_export.sanitize_prim_name("___") == "robot"
        assert usd_export.sanitize_prim_name("") == "robot"

        # 模拟 Blender 5.x 属性集合 vs 极简旧版属性集合
        kw5 = usd_export.build_export_kwargs(
            tmp_path / "bot.usdc", "100_bot",
            ("filepath", "selected_objects_only", "export_materials", "root_prim_path",
             "convert_orientation", "convert_scene_units", "meters_per_unit", "export_armatures"),
        )
        assert kw5["root_prim_path"] == "/_100_bot"
        assert kw5["selected_objects_only"] is True and kw5["export_materials"] is True
        assert kw5["convert_orientation"] is False and kw5["convert_scene_units"] == "METERS"
        assert "meters_per_unit" not in kw5 and kw5["export_armatures"] is False

        kw4 = usd_export.build_export_kwargs(tmp_path / "bot.usdc", "arm3", ("filepath", "selected_objects_only", "meters_per_unit"))
        assert kw4 == {"filepath": str(tmp_path / "bot.usdc"), "selected_objects_only": True, "meters_per_unit": 1.0}

        # 构造伪场景物体（含 link、mesh 与 joint_guide 辅助箭头），验证选中过滤、try/finally 完整恢复及 E702 校验
        class FakeObj:
            def __init__(self, name: str, kind: str | None, *, sel: bool = False, hide_sel: bool = False):
                self.name = name
                self._props = {"furdf_kind": kind} if kind else {}
                self._sel = sel
                self._hide = False
                self.hide_viewport = False
                self.hide_render = kind == "joint_guide"
                self.hide_select = hide_sel

            def get(self, k, default=None):
                return self._props.get(k, default)

            def select_get(self) -> bool:
                return self._sel

            def select_set(self, v: bool) -> None:
                self._sel = bool(v)

            def hide_get(self) -> bool:
                return self._hide

            def hide_set(self, v: bool) -> None:
                self._hide = bool(v)

        ob_link = FakeObj("base_link", "link", sel=False)
        ob_mesh = FakeObj("base_link.dae", "mesh", sel=False)
        ob_guide = FakeObj("j1_guide", "joint_guide", sel=True, hide_sel=True)
        objs = [ob_link, ob_mesh, ob_guide]

        class FakeVLObjs(list):
            def __init__(self, items):
                super().__init__(items)
                self.active = ob_guide

        vl_objs = FakeVLObjs(objs)
        stub_bpy.data = SimpleNamespace(objects=objs)
        stub_bpy.context = SimpleNamespace(view_layer=SimpleNamespace(objects=vl_objs, update=lambda: None))

        # 分支 A：缺少 wm.usd_export -> E702
        stub_bpy.ops = SimpleNamespace(wm=SimpleNamespace())
        d_miss = Diagnostics()
        assert usd_export.export_scene_usd(tmp_path / "a.usdc", "bot", d_miss) is False
        assert [(i.code, i.where) for i in d_miss.items] == [("E702", "isaac.export_usd")]

        # 分支 B：写出了非 PXR-USDC 幻数文件 -> E702、清理残余文件，且场景选中与 active 100% 恢复原状
        seen_sel_during_op: list[str] = []

        class FakeOp:
            @staticmethod
            def get_rna_type():
                return SimpleNamespace(properties={"filepath": None, "selected_objects_only": None})

            def __call__(self, **kw):
                seen_sel_during_op.extend(o.name for o in objs if o.select_get())
                Path(kw["filepath"]).write_bytes(b"BAD-HEAD-DATA")
                return {"FINISHED"}

        stub_bpy.ops = SimpleNamespace(wm=SimpleNamespace(usd_export=FakeOp()))
        d_bad = Diagnostics()
        bad_usdc = tmp_path / "bad.usdc"
        assert usd_export.export_scene_usd(bad_usdc, "bot", d_bad) is False
        assert seen_sel_during_op == ["base_link", "base_link.dae"]  # j1_guide 未被选中！
        assert not bad_usdc.exists()
        assert [(i.code, i.where) for i in d_bad.items] == [("E702", "isaac.export_usd")]
        assert (ob_link.select_get(), ob_mesh.select_get(), ob_guide.select_get()) == (False, False, True)
        assert vl_objs.active is ob_guide and ob_guide.hide_select is True

        # 分支 C：写出合法 PXR-USDC 文件头 -> 成功返回 True
        class GoodOp(FakeOp):
            def __call__(self, **kw):
                Path(kw["filepath"]).write_bytes(b"PXR-USDC\x00\x01\x02\x03\x04\x05\x06\x07")
                return {"FINISHED"}

        stub_bpy.ops = SimpleNamespace(wm=SimpleNamespace(usd_export=GoodOp()))
        d_ok = Diagnostics()
        ok_usdc = tmp_path / "ok.usdc"
        assert usd_export.export_scene_usd(ok_usdc, "bot", d_ok) is True
        assert not d_ok.has_errors and ok_usdc.is_file()
    finally:
        sys.modules.pop("furdf.blender.usd_export", None)


# ================================================================ 4. 4 款开源足式/人形关节电机规格核实与构建验证

def _load_builtin_motors():
    d = Diagnostics()
    lib = load_motors(MOTORS_DIR, None, d)
    assert not d.codes(), d.format_text()
    return lib


def test_100_four_legged_humanoid_motors_datasheet_values_and_matching():
    lib = _load_builtin_motors()
    for name, effort, rpm, armature, kw, url_prefix in EXPECTED_100_MOTORS:
        assert name in lib, name
        e = lib[name]
        assert e.name == name and e.path == MOTORS_DIR / f"{name}.toml"
        assert e.status == "verified"
        assert e.effort == pytest.approx(effort, rel=1e-9)
        assert e.velocity == pytest.approx(math.radians(rpm * 6.0), rel=1e-9)
        assert 0.05 <= e.effort <= 500.0 and 1.0 <= e.velocity <= 200.0
        assert kw in e.source and url_prefix in e.source
        if armature is None:
            assert e.armature is None and e.armature_source is None
        else:
            assert e.armature == pytest.approx(armature, rel=1e-9)
            assert e.armature_source is not None and url_prefix in e.armature_source
        raw = e.path.read_text(encoding="utf-8")
        assert private_words(raw) == [] and private_words(name) == []
        assert sensor_words(raw) == [] and sensor_words(name) == []

    # 物理层级对比：AK70-10（48V, 24.8 N·m, 480 rpm）> AK60-6（24V, 9 N·m, 320 rpm）；RMD-X8 Pro（25 N·m）> RMD-X6（8 N·m）
    assert lib["cubemars_ak70_10_v11_48v"].effort > lib["cubemars_ak60_6_v11_24v"].effort
    assert lib["cubemars_ak70_10_v11_48v"].armature > lib["cubemars_ak60_6_v11_24v"].armature
    assert lib["myactuator_rmd_x8_pro_v2"].effort > lib["myactuator_rmd_x6_v3"].effort
    assert lib["myactuator_rmd_x6_v3"].velocity > lib["myactuator_rmd_x8_pro_v2"].velocity

    # CAD 零件名型号自动识别与固定提示词预算核对
    for part_nm, expected_key in (
        ("AK60_6_V11_24V", "cubemars_ak60_6_v11_24v"),
        ("AK70_10_V11_48V", "cubemars_ak70_10_v11_48v"),
        ("RMD_X6_V3", "myactuator_rmd_x6_v3"),
        ("RMD_X8_Pro_V2", "myactuator_rmd_x8_pro_v2"),
    ):
        hint = motor_match.match_part_motor(part_nm, lib)
        assert hint is not None, part_nm
        assert hint.matched_motor == expected_key or expected_key in hint.related_builtins, (part_nm, hint)

    empty = SceneBuilder("empty").build()
    sensors = load_library(SENSORS_DIR, None, Diagnostics())
    pack = fill.prompt_pack(empty, TOOL_DIR, sensors, fill.PROMPT_MAX_CHARS, lib)
    assert len(pack) <= fill.PROMPT_MAX_CHARS // 2
    for name, *_ in EXPECTED_100_MOTORS:
        assert f"`{name}`" in pack


@pytest.mark.parametrize("name, effort, rpm, armature, _kw, _url", EXPECTED_100_MOTORS)
def test_100_motors_resolve_cleanly_to_urdf_and_mjcf(tmp_path: Path, name, effort, rpm, armature, _kw, _url):
    s, text, _ = L.arm3()
    head, tail = text.split('name = "joint1"\n', 1)
    tail = re.sub(r", effort = \d+, velocity_deg_s = \d+ }", " }", tail, count=1)
    cfg_text = f'{head}name = "joint1"\nmotor = "{name}"\n{tail}'

    work = _sub(tmp_path, name)
    m, d = model_of(work, s, cfg_text)
    assert m is not None and not d.has_errors, d.format_text()
    assert "W602" not in d.codes() and "W702" not in d.codes()

    want_vel = math.radians(rpm * 6.0)
    u_lim = ET.fromstring(urdf.urdf_text(m, work)).find("./joint[@name='joint1']/limit")
    assert u_lim is not None
    assert float(u_lim.attrib["effort"]) == pytest.approx(effort, rel=1e-5)
    assert float(u_lim.attrib["velocity"]) == pytest.approx(want_vel, rel=1e-5)

    m_root = ET.fromstring(mjcf.mjcf_text(m, Diagnostics()))
    mj_joint = m_root.find(".//joint[@name='joint1']")
    assert mj_joint is not None
    if armature is None:
        assert "armature" not in mj_joint.attrib
    else:
        assert float(mj_joint.attrib["armature"]) == pytest.approx(armature, rel=1e-5)
    mj_act = m_root.find("./actuator/position[@joint='joint1']")
    assert mj_act is not None
    lo_f, hi_f = (float(x) for x in mj_act.attrib["forcerange"].split())
    assert (lo_f, hi_f) == pytest.approx((-effort, effort), rel=1e-5)

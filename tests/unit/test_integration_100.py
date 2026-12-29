"""Furdf v1.0.0 跨流端到端集成测试：
1) 版本号 furdf.__version__ == "1.0.0" 与 _build_backend 真实 wheel 元数据 / _bundled 资源打包校验；
2) CLI `doctor --json` + `import-step` 提取 STEP XCAF 内嵌密度与零件名推断 [[mass]] 并在终端打印 material_summary；
3) 全链路构建：内置新电机（cubemars_ak60_6_v11_24v / myactuator_rmd_x6_v3）+ [isaac] enabled=true, export_usd=true
   + [mujoco] mjx=true, max_hulls_per_link=6 + report.json / report.md (<robot>.usdc & MJX 摘要)
   + <robot>_preview.html 交互限位锁定与 TOML 补丁回写重构建闭环。
"""
from __future__ import annotations

import importlib.util
import json
import math
import re
import shutil
import subprocess
import sys
import tomllib
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path
from types import SimpleNamespace

import pytest

from fakes.scenes.builder import SceneBuilder, _box_tris, box, cyl
import furdf
from furdf.core import cli, decomp, meshfmt, model, motor_lib, motor_match, pipeline, step_import, structure
from furdf.core.diag import Diagnostics
from helpers.private import private_words, sensor_words

REPO = Path(__file__).resolve().parents[2]


@pytest.fixture(autouse=True)
def _clean_pipeline():
    pipeline.reset()
    yield
    pipeline.reset()


def _load_build_backend():
    spec = importlib.util.spec_from_file_location("_build_backend", REPO / "_build_backend.py")
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _write_box_dae(path: Path, sx_m: float, sy_m: float, sz_m: float, rgba: tuple[float, float, float, float]) -> None:
    hx, hy, hz = sx_m * 0.5, sy_m * 0.5, sz_m * 0.5
    verts = [
        (-hx, -hy, -hz), (hx, -hy, -hz), (hx, hy, -hz), (-hx, hy, -hz),
        (-hx, -hy, hz), (hx, -hy, hz), (hx, hy, hz), (-hx, hy, hz),
    ]
    norms = [(0.0, 0.0, -1.0), (0.0, 0.0, 1.0), (0.0, -1.0, 0.0), (0.0, 1.0, 0.0), (-1.0, 0.0, 0.0), (1.0, 0.0, 0.0)]
    quads = ((0, 3, 2, 1), (4, 5, 6, 7), (0, 1, 5, 4), (2, 3, 7, 6), (0, 4, 7, 3), (1, 2, 6, 5))
    faces = []
    for ni, (a, b, c, d) in enumerate(quads):
        faces.append(((a, ni), (b, ni), (c, ni)))
        faces.append(((a, ni), (c, ni), (d, ni)))
    path.parent.mkdir(parents=True, exist_ok=True)
    with meshfmt.DaeWriter(path, rgba, 1.0) as w:
        w.add(verts, norms, faces)
        w.close()


def _hull_piece(offset_x: float, size_m: float = 0.03) -> dict:
    h = size_m * 0.5
    verts = [
        [offset_x - h, -h, -h], [offset_x + h, -h, -h], [offset_x + h, h, -h], [offset_x - h, h, -h],
        [offset_x - h, -h, h], [offset_x + h, -h, h], [offset_x + h, h, h], [offset_x - h, h, h],
    ]
    faces = [
        [0, 3, 2], [0, 2, 1], [4, 5, 6], [4, 6, 7],
        [0, 1, 5], [0, 5, 4], [2, 3, 7], [2, 7, 6],
        [0, 4, 7], [0, 7, 3], [1, 2, 6], [1, 6, 5],
    ]
    return {"verts": verts, "faces": faces, "m3": size_m ** 3}


def _splice_limit_patches(orig_toml: str, patch_toml: str) -> str:
    patches: dict[str, dict[str, str]] = {}
    cur_name: str | None = None
    cur_map: dict[str, str] = {}
    for ln in patch_toml.splitlines():
        s = ln.strip()
        if m_hdr := re.match(r'^#\s*\[\[joint\]\]\s*name\s*=\s*"([^"]+)"', s):
            if cur_name and cur_map:
                patches[cur_name] = dict(cur_map)
            cur_name, cur_map = m_hdr.group(1), {}
        elif s.startswith("type ="):
            cur_map["type"] = s
        elif s.startswith("limit ="):
            cur_map["limit"] = s
    if cur_name and cur_map:
        patches[cur_name] = dict(cur_map)
    assert patches, f"未解析到限位补丁：\n{patch_toml}"

    lines = orig_toml.splitlines()
    blocks: list[tuple[int, int]] = []
    start: int | None = None
    for idx, ln in enumerate(lines):
        st = ln.strip()
        if st == "[[joint]]":
            if start is not None:
                blocks.append((start, idx))
            start = idx
        elif start is not None and st.startswith("[") and st.endswith("]"):
            blocks.append((start, idx))
            start = None
    if start is not None:
        blocks.append((start, len(lines)))

    for b0, b1 in reversed(blocks):
        blk = lines[b0:b1]
        jname = None
        for ln in blk:
            if m_nm := re.match(r'^\s*name\s*=\s*"([^"]+)"', ln):
                jname = m_nm.group(1)
                break
        if jname not in patches:
            continue
        p = patches[jname]
        new_blk: list[str] = []
        saw_limit = False
        for ln in blk:
            st = ln.strip()
            if st.startswith("type") and "=" in st and "type" in p:
                new_blk.append(p["type"])
            elif st.startswith("limit") and "=" in st and "limit" in p:
                new_blk.append(p["limit"])
                saw_limit = True
            else:
                new_blk.append(ln)
        if "limit" in p and not saw_limit:
            insert_at = len(new_blk)
            while insert_at > 0 and not new_blk[insert_at - 1].strip():
                insert_at -= 1
            new_blk.insert(insert_at, p["limit"])
        lines[b0:b1] = new_blk
    return "\n".join(lines) + "\n"


def test_version_100_and_wheel_metadata(tmp_path: Path):
    assert furdf.__version__ == "1.0.0"
    pyproj = tomllib.loads((REPO / "pyproject.toml").read_text(encoding="utf-8"))
    assert pyproj["project"]["version"] == "1.0.0"

    backend = _load_build_backend()
    whl_name = backend.build_wheel(str(tmp_path))
    assert whl_name.startswith("furdf-1.0.0-") and whl_name.endswith(".whl")

    with zipfile.ZipFile(tmp_path / whl_name) as zf:
        names = set(zf.namelist())
        meta_txt = zf.read("furdf-1.0.0.dist-info/METADATA").decode("utf-8")
        assert "Name: furdf" in meta_txt
        assert "Version: 1.0.0" in meta_txt
        init_txt = zf.read("furdf/__init__.py").decode("utf-8")
        assert '__version__ = "1.0.0"' in init_txt
        for motor_nm in (
            "cubemars_ak60_6_v11_24v.toml",
            "cubemars_ak70_10_v11_48v.toml",
            "myactuator_rmd_x6_v3.toml",
            "myactuator_rmd_x8_pro_v2.toml",
        ):
            assert f"furdf/_bundled/motors/{motor_nm}" in names
        guide_bundled = zf.read("furdf/_bundled/spec/guide.md").decode("utf-8")
        for key in ("`export_usd`", "`mjx`", "`max_hulls_per_link`"):
            assert key in guide_bundled


def test_cli_doctor_json_and_import_step_prints_material_summary(tmp_path: Path, capsys, monkeypatch):
    capsys.readouterr()
    assert cli.main(["doctor", "--json", "--timeout", "0.05"]) == 0
    doc_payload = json.loads(capsys.readouterr().out)
    assert doc_payload["version"] == "1.0.0"
    assert doc_payload["tool_dir"]["ok"] is True
    assert doc_payload["tool_dir"]["motors"] >= 29
    assert doc_payload["tool_dir"]["sensors"] >= 9

    motors = motor_lib.load_motors(REPO / "Furdf" / "motors", None, Diagnostics())
    for screw_nm in ("Pan Head Screw DIN EN ISO 7045 - M3 x 6 - H Steel 4.6 Plain v1", "Socket Head Cap Screw M4 x 8"):
        assert motor_match.match_part_motor(screw_nm, motors) is None, screw_nm
    for rmd_nm, want_key in (("RMD_X6_V3", "myactuator_rmd_x6_v3"), ("MyActuator RMD-X8 Pro V2", "myactuator_rmd_x8_pro_v2")):
        rmd_hit = motor_match.match_part_motor(rmd_nm, motors)
        assert rmd_hit is not None and want_key in rmd_hit.related_builtins

    step_file = tmp_path / "arm_v100.step"
    step_file.write_text("ISO-10303-21;\nEND-ISO-10303-21;\n", encoding="utf-8")

    def fake_find_ocp(tried=None, tick=None):
        return ["fake-ocp-python"]

    def fake_run_probe(cmd, cwd=None, timeout=None, tick=None):
        args = json.loads(Path(cmd[-2]).read_text(encoding="utf-8"))
        out_path = Path(cmd[-1])
        meshes_dir = Path(args["meshes_dir"])
        rev = args["revision"]
        dev = args["surface_deviation_mm"]
        def_mat = args["default_material"]

        sb = SceneBuilder(args["doc_name"])
        c_base = sb.component("底座_6061铝合金", [box((80.0, 80.0, 20.0), density_g_cm3=1.0, material=def_mat)])
        c_yaw = sb.component("转塔_SUS304", [cyl(20.0, 30.0, axis="z", density_g_cm3=7.85, material="SUS304")])
        c_cover = sb.component("护罩_PLA", [box((50.0, 40.0, 15.0), density_g_cm3=1.0, material=def_mat)])
        sb.place(c_base, xyz=(0.0, 0.0, 10.0), index=1)
        sb.place(c_yaw, xyz=(0.0, 0.0, 35.0), index=1)
        sb.place(c_cover, xyz=(0.0, 0.0, 60.0), index=1)

        raw_struct = sb.to_dict()
        raw_struct["document"]["data_id"] = args["data_id"]
        raw_struct["document"]["default_material"] = def_mat
        for comp in raw_struct["components"].values():
            comp["revision"] = rev
        raw_struct["document"]["fingerprint"] = structure.fingerprint(raw_struct)

        manifest = []
        for comp in raw_struct["components"].values():
            for b in comp["bodies"]:
                tris = _box_tris(tuple(b["bbox"][0]), tuple(b["bbox"][1]))
                fname = f"{len(manifest) + 1:05d}.stl"
                meshfmt.write_stl(meshes_dir / fname, tris)
                manifest.append({
                    "key": comp["key"], "body": b["index"], "revision": rev,
                    "file": fname, "tri": len(tris), "unit_mm": 1.0, "mode": "custom",
                    "surface_deviation_mm": dev, "preset": None, "visible": True,
                })

        out_path.write_text(json.dumps({"status": "ok", "structure": raw_struct, "manifest": manifest}, ensure_ascii=False), encoding="utf-8")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    monkeypatch.setattr(step_import, "find_ocp_python", fake_find_ocp)
    monkeypatch.setattr(step_import, "run_probe", fake_run_probe)

    work = tmp_path / "step_ws"
    capsys.readouterr()
    assert cli.main(["import-step", str(step_file), "--work", str(work)]) == 0
    out1 = capsys.readouterr().out
    want_summary = "材料：已提取 STEP 内嵌密度 1 个实体；按零件名推断 2 处材料（铝合金 1 处、工程塑料 / 3D 打印 1 处，已写入 step_draft.toml）"
    assert want_summary in out1

    # 二次导入命中缓存时，CLI 仍打印同一条材料识别摘要
    capsys.readouterr()
    assert cli.main(["import-step", str(step_file), "--work", str(work)]) == 0
    out2 = capsys.readouterr().out
    assert "沿用已有缓存" in out2 and want_summary in out2

    draft_path = work / "step_draft.toml"
    parsed_draft = tomllib.loads(draft_path.read_text(encoding="utf-8"))
    assert parsed_draft["mass"] == [
        {"parts": ["底座_6061铝合金:1"], "density_g_cm3": 2.7},
        {"parts": ["护罩_PLA:1"], "density_g_cm3": 1.2},
    ]
    raw_saved = json.loads((work / "cache" / "structure.json").read_text(encoding="utf-8"))
    assert raw_saved["tool_version"] == "1.0.0"
    st = structure.load(work / "cache" / "structure.json")
    assert len(st.components) == 4
    assert cli.main(["check", "--config", str(draft_path)]) == 0


def test_e2e_isaac_usd_mjx_motors_report_and_web_limit_roundtrip(tmp_path: Path, monkeypatch):
    work = tmp_path / "e2e_100"
    meshes_out = work / "meshes"

    sb = SceneBuilder("v100_bot")
    link_defs = [
        ("Base_6061", "base_link", (0.12, 0.12, 0.04), (0.0, 0.0, 20.0), (0.35, 0.45, 0.65, 1.0)),
        ("Turret_Body", "turret_link", (0.08, 0.08, 0.06), (0.0, 0.0, 70.0), (0.75, 0.42, 0.25, 1.0)),
        ("Arm_Beam", "arm_link", (0.16, 0.05, 0.05), (80.0, 0.0, 110.0), (0.25, 0.68, 0.48, 1.0)),
        ("Slider_Head", "slider_link", (0.05, 0.05, 0.05), (160.0, 0.0, 110.0), (0.82, 0.72, 0.22, 1.0)),
    ]
    mesh_stats_links = []
    mesh_stats_parts = []
    for cname, lk_name, (sx_m, sy_m, sz_m), (cx, cy, cz), rgba in link_defs:
        cid = sb.component(cname, [box((sx_m * 1000.0, sy_m * 1000.0, sz_m * 1000.0), density_g_cm3=2.7, material="铝合金")])
        sb.place(cid, xyz=(cx, cy, cz), index=1)
        _write_box_dae(meshes_out / f"{lk_name}.dae", sx_m, sy_m, sz_m, rgba)
        mesh_stats_links.append({"name": lk_name, "tri": 12})
        mesh_stats_parts.append({"key": f"k-{cid}", "body": 0, "tri_in": 12, "tri_out": 12, "dev_max_mm": 0.001, "dev_p99_mm": 0.001, "tol_mm": 0.08})

    sb.write_cache(work / "cache")
    build_dir = work / "cache" / "build"
    build_dir.mkdir(parents=True, exist_ok=True)
    (build_dir / "mesh_stats.json").write_text(
        json.dumps({"format": "furdf.mesh_stats", "version": 1, "ground_lowest_mm": 0.0, "links": mesh_stats_links, "parts": mesh_stats_parts}),
        encoding="utf-8",
    )
    # 模拟 Blender 5 preview 步产出的二进制 OpenUSD (.usdc)
    usdc_path = work / "v100_bot.usdc"
    usdc_path.write_bytes(b"PXR-USDC\x00\x01\x02\x03\x04\x05\x06\x07")

    cfg_path = work / "v100_bot.toml"
    cfg_path.write_text(
        '[robot]\n'
        'name = "v100_bot"\n'
        'front = "+X"\n'
        'up = "+Z"\n\n'
        '[base]\n'
        'link = "base_link"\n\n'
        '[[link]]\nname = "base_link"\nparts = ["Base_6061:1"]\n\n'
        '[[link]]\nname = "turret_link"\nparts = ["Turret_Body:1"]\n\n'
        '[[link]]\nname = "arm_link"\nparts = ["Arm_Beam:1"]\n\n'
        '[[link]]\nname = "slider_link"\nparts = ["Slider_Head:1"]\n\n'
        '[[joint]]\n'
        'name = "turret_yaw"\n'
        'type = "continuous"\n'
        'parent = "base_link"\n'
        'child = "turret_link"\n'
        'axis = "+Z"\n'
        'origin = { feature = "point", xyz_mm = [0, 0, 40] }\n'
        'motor = "cubemars_ak60_6_v11_24v"\n\n'
        '[[joint]]\n'
        'name = "arm_pitch"\n'
        'type = "revolute"\n'
        'parent = "turret_link"\n'
        'child = "arm_link"\n'
        'axis = "+Y"\n'
        'origin = { feature = "point", xyz_mm = [0, 0, 100] }\n'
        'motor = "myactuator_rmd_x6_v3"\n'
        'limit = { lower_deg = -90, upper_deg = 90 }\n\n'
        '[[joint]]\n'
        'name = "slide_z"\n'
        'type = "prismatic"\n'
        'parent = "arm_link"\n'
        'child = "slider_link"\n'
        'axis = "+Z"\n'
        'origin = { feature = "point", xyz_mm = [160, 0, 110] }\n'
        'limit = { lower_mm = -30, upper_mm = 40, effort = 40, velocity_mm_s = 250 }\n\n'
        '[isaac]\n'
        'enabled = true\n'
        'export_usd = true\n'
        'visual_mesh = "obj"\n\n'
        '[mujoco]\n'
        'mjx = true\n'
        'max_hulls_per_link = 6\n',
        encoding="utf-8",
    )

    log_dir = tmp_path / "coacd_recorded"
    log_dir.mkdir()
    fake_coacd_script = tmp_path / "fake_coacd_runner.py"
    pieces_payload = [_hull_piece(-0.02), _hull_piece(0.02), _hull_piece(0.06)]
    fake_coacd_script.write_text(
        "import json, os, sys\nfrom pathlib import Path\n"
        f"log_d = Path({str(log_dir)!r})\n"
        f"pieces = {pieces_payload!r}\n"
        "arg_file = Path(sys.argv[2])\n"
        "args = json.loads(arg_file.read_text(encoding='utf-8'))\n"
        "(log_d / f'{os.getpid()}_{arg_file.stem}.json').write_text(json.dumps(args), encoding='utf-8')\n"
        "res = {'coacd_version': '1.0.14', 'mesh_m3': sum(p['m3'] for p in pieces), 'seconds': 0.01, 'pieces': pieces}\n"
        "Path(sys.argv[3]).write_text(json.dumps(res), encoding='utf-8')\n",
        encoding="utf-8",
    )

    def fake_find_coacd(tried=None, tick=None):
        return [sys.executable, str(fake_coacd_script)], "1.0.14"

    monkeypatch.setattr(decomp, "find_coacd", fake_find_coacd)

    assert cli.main(["build", "--config", str(cfg_path)]) == 0
    recorded_coacd = [json.loads(p.read_text(encoding="utf-8")) for p in sorted(log_dir.glob("*.json"))]
    assert len(recorded_coacd) == 4
    assert all(a.get("max_convex_hull") == 6 and a.get("threshold") == pytest.approx(0.08) for a in recorded_coacd)

    # 1) 验证 Isaac + OpenUSD + MJX 在 report.json 与 report.md 中的呈现
    rep_json = json.loads((work / "report.json").read_text(encoding="utf-8"))
    rep_md = (work / "report.md").read_text(encoding="utf-8")
    assert rep_json["ok"] is True
    assert rep_json["tool_version"] == furdf.__version__ == "1.0.0"
    assert rep_json["isaac"]["enabled"] is True
    assert rep_json["isaac"]["export_usd"] is True
    assert rep_json["isaac"]["usd_file"] == "v100_bot.usdc"
    assert "v100_bot.usdc" in rep_json["isaac"]["files"]
    assert (work / "v100_bot_isaac_lab.py").is_file()
    assert (work / "v100_bot_isaac.urdf").is_file()
    assert (work / "v100_bot_sim2sim.json").is_file()

    assert rep_json["mujoco"]["mjx"] is True
    assert rep_json["mujoco"]["max_hulls_per_link"] == 6
    assert rep_json["mujoco"]["total_hulls"] == 12
    assert rep_json["mujoco"]["decompose"]["mjx"] is True
    assert rep_json["mujoco"]["decompose"]["max_hulls_per_link"] == 6
    assert rep_json["mujoco"]["decompose"]["total_hulls"] == 12

    sec11 = rep_md.split("## 11. MuJoCo")[1].split("## 12. 提醒")[0]
    assert "MJX 模式：已开启（单 link 凸块上限 6，整机共 12 块）。" in sec11
    assert "`v100_bot.usdc`" in sec11
    assert private_words(rep_md) == [] and sensor_words(rep_md) == []

    # 2) 验证 <robot>_preview.html 限位锁定 UI 与 TOML 补丁回写重构建闭环
    html_path = work / "v100_bot_preview.html"
    html_txt = html_path.read_text(encoding="utf-8")
    for marker in ('id="btn-copy-limits"', "设为下限", "设为上限", 'id="limit-toml-preview"'):
        assert marker in html_txt
    m_payload = re.search(r'<script\s+type="application/json"\s+id="furdf-payload">(.*?)</script>', html_txt, re.S)
    m_js = re.search(r"<script>\n(.*?)</script>\s*</body>", html_txt, re.S)
    assert m_payload is not None and m_js is not None
    payload = json.loads(m_payload.group(1))
    assert payload["robot"]["version"] == "1.0.0"

    node = shutil.which("node")
    if node is None:
        pytest.skip("本机未安装 node")
    driver = tmp_path / "limit_rt_100.js"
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
        "dragAndLock('turret_yaw', -110, 110);\n"
        "dragAndLock('arm_pitch', -35, 55);\n"
        "dragAndLock('slide_z', -12, 28);\n"
        "els['btn-copy-limits'].dispatch('click', {});\n"
        "process.stdout.write(JSON.stringify({ patch: els['limit-toml-preview'].value }));\n",
        encoding="utf-8",
    )
    in_json = tmp_path / "vm_in_100.json"
    in_json.write_text(json.dumps({"payload": payload, "js_code": m_js.group(1)}), encoding="utf-8")
    proc = subprocess.run([node, str(driver), str(in_json)], capture_output=True, text=True, encoding="utf-8", check=True)
    patch_toml = json.loads(proc.stdout)["patch"]

    spliced = _splice_limit_patches(cfg_path.read_text(encoding="utf-8"), patch_toml)
    cfg_path.write_text(spliced, encoding="utf-8")
    pipeline.reset()
    assert cli.main(["check", "--config", str(cfg_path)]) == 0
    pipeline.reset()
    assert cli.main(["build", "--config", str(cfg_path)]) == 0

    plan_after = model.load_plan(build_dir / "plan.json")
    by_j = {j.name: j for j in plan_after.joints}
    assert by_j["turret_yaw"].type == "revolute"
    assert by_j["turret_yaw"].limit is not None
    assert by_j["turret_yaw"].limit.lower == pytest.approx(math.radians(-110.0), abs=1e-9)
    assert by_j["turret_yaw"].limit.upper == pytest.approx(math.radians(110.0), abs=1e-9)
    assert by_j["turret_yaw"].limit.effort == pytest.approx(9.0, rel=1e-5)  # cubemars_ak60_6_v11_24v 峰值扭矩 9 N·m

    assert by_j["arm_pitch"].limit is not None
    assert by_j["arm_pitch"].limit.lower == pytest.approx(math.radians(-35.0), abs=1e-9)
    assert by_j["arm_pitch"].limit.upper == pytest.approx(math.radians(55.0), abs=1e-9)
    assert by_j["arm_pitch"].limit.effort == pytest.approx(8.0, rel=1e-5)  # myactuator_rmd_x6_v3 峰值扭矩 8 N·m

    assert by_j["slide_z"].limit is not None
    assert by_j["slide_z"].limit.lower == pytest.approx(-12.0, abs=1e-9)
    assert by_j["slide_z"].limit.upper == pytest.approx(28.0, abs=1e-9)

    urdf_root = ET.parse(work / "v100_bot.urdf").getroot()
    u_yaw = urdf_root.find("./joint[@name='turret_yaw']")
    assert u_yaw is not None and u_yaw.attrib["type"] == "revolute"
    u_yaw_lim = u_yaw.find("limit")
    assert u_yaw_lim is not None
    assert float(u_yaw_lim.attrib["lower"]) == pytest.approx(math.radians(-110.0), rel=1e-5)
    assert float(u_yaw_lim.attrib["upper"]) == pytest.approx(math.radians(110.0), rel=1e-5)

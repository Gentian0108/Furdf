"""0.9.8 跨流端到端集成测试：
1. 免 PYTHONPATH 直接驱动 ./furdf-cli（含 FURDF_COACD_PYTHON 假探针与 @pytest.mark.real_coacd 真实 CoACD 两种路径）；
2. 多连杆串联机械臂开启 [robot] urdf_collision = "convex"，验证 <robot>.urdf 输出多块 meshes/collision/*.stl 碰撞体；
3. 验证 report.json 与 report.md §10 报告 urdf_collision == "convex"；
4. 验证 <robot>_preview.html 内嵌 3D 检查工作台特性（#chk-compass、前方 +X、#link-inspector、#btn-copy-pose 与 parts/mass/tris 元数据）；
5. 验证 Furdf/furdf/ 下所有 .py 模块行数均 <= 950 行。
"""
from __future__ import annotations

import json
import os
import re
import shutil
import stat
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

import furdf
from fakes.scenes import library
from furdf.core import model, urdf
from helpers.build import cube_dae
from helpers.urdf_rules import lint_urdf_file
from helpers.voxel import U_CELLS, write_mesh_dae

REPO = Path(__file__).resolve().parents[2]
PKG = REPO / "Furdf" / "furdf"
FURDF_CLI = REPO / "furdf-cli"
MAX_MODULE_LINES = 950

FAKE_COACD_PY_SRC = '''"""纯标准库假 CoACD Python 包装器：响应 import coacd / 版本查询与双凸盒切分探针。"""
import json
import sys
from pathlib import Path

BOX_FACES = [
    [0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6],
    [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7],
    [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5],
]


def _read_obj_verts(path: str) -> list[list[float]]:
    verts: list[list[float]] = []
    with open(path, encoding="utf-8") as fh:
        for ln in fh:
            parts = ln.split()
            if parts and parts[0] == "v":
                verts.append([float(parts[1]), float(parts[2]), float(parts[3])])
    return verts


def main() -> int:
    argv = sys.argv[1:]
    if len(argv) >= 2 and argv[0] == "-c":
        code = " ".join(argv[1:])
        if "importlib.metadata" in code:
            print("0.9.8-fake")
            return 0
        if "import coacd" in code:
            return 0
        if "import mujoco" in code:
            return 1
    if len(argv) >= 3 and argv[0].endswith("coacd_probe.py"):
        args = json.loads(Path(argv[1]).read_text(encoding="utf-8"))
        verts = _read_obj_verts(args["obj"])
        lo = [min(v[i] for v in verts) for i in range(3)]
        hi = [max(v[i] for v in verts) for i in range(3)]
        mid_x = 0.5 * (lo[0] + hi[0])
        pieces = []
        for x0, x1 in ((lo[0], mid_x), (mid_x, hi[0])):
            b_lo = [x0, lo[1], lo[2]]
            b_hi = [x1, hi[1], hi[2]]
            box = [[(b_hi, b_lo)[1 - ((n >> (2 - i)) & 1)][i] for i in range(3)] for n in range(8)]
            vol = max((b_hi[0] - b_lo[0]) * (b_hi[1] - b_lo[1]) * (b_hi[2] - b_lo[2]), 1e-6)
            pieces.append({"verts": box, "faces": BOX_FACES, "m3": vol})
        total_vol = pieces[0]["m3"] + pieces[1]["m3"]
        res = {"coacd_version": "0.9.8-fake", "mesh_m3": total_vol, "seconds": 0.01, "pieces": pieces}
        Path(argv[2]).write_text(json.dumps(res), encoding="utf-8")
        return 0
    return 1


raise SystemExit(main())
'''


def _clean_env(extra: dict[str, str] | None = None) -> dict[str, str]:
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    if extra:
        env.update(extra)
    return env


def _make_fake_coacd_python(tmp_path: Path) -> Path:
    script = tmp_path / "fake_coacd_runner.py"
    script.write_text(FAKE_COACD_PY_SRC, encoding="utf-8")
    if sys.platform == "win32":
        wrapper = tmp_path / "fake_coacd_py.cmd"
        wrapper.write_text(f'@"{sys.executable}" "{script}" %*\r\n', encoding="utf-8")
    else:
        wrapper = tmp_path / "fake_coacd_py"
        wrapper.write_text(f'#!/bin/sh\nexec "{sys.executable}" "{script}" "$@"\n', encoding="utf-8")
        wrapper.chmod(wrapper.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    return wrapper


def _prepare_serial_arm_work(work: Path, *, concave: bool = False) -> tuple[Path, list[str]]:
    cfg = library.write_work("arm3", work)
    txt = cfg.read_text(encoding="utf-8")
    txt = txt.replace("[robot]\n", '[robot]\nurdf_collision = "convex"\n', 1)
    txt += '\n[[pose]]\nname = "inspect_pose"\ndefault = true\njoints = { joint1 = 25, joint2 = -30, joint3 = 15 }\n'
    cfg.write_text(txt, encoding="utf-8")

    # 第一阶段：免 PYTHONPATH 用 ./furdf-cli 跑完 --until urdf 生成 plan.json 与 model.json
    r_pre = subprocess.run(
        [sys.executable, str(FURDF_CLI), "build", "--config", str(cfg), "--until", "urdf"],
        cwd=REPO,
        env=_clean_env(),
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )
    assert r_pre.returncode == 0, r_pre.stdout + "\n" + r_pre.stderr

    plan = model.load_plan(work / "cache" / "build" / "plan.json")
    mesh_links = [n for n, refs in plan.meshes.items() if refs]
    assert len(mesh_links) >= 3

    links_stat: list[dict] = []
    for idx, lk_name in enumerate(mesh_links):
        dae_p = work / "meshes" / f"{lk_name}.dae"
        if concave:
            write_mesh_dae(dae_p, U_CELLS, size=8.0)
            nt = len(U_CELLS) * 12
        else:
            cube_dae(dae_p, center=(80.0 + 20.0 * idx, -15.0 + 5.0 * idx, 160.0 + 30.0 * idx), size=24.0, solid=True)
            nt = 12
        links_stat.append({"name": lk_name, "tri": nt, "dae": f"meshes/{lk_name}.dae"})

    (work / "cache" / "build" / "mesh_stats.json").write_text(
        json.dumps({"format": "furdf.mesh_stats", "version": 1, "parts": [], "links": links_stat, "ground_lowest_mm": None, "lowest_parts": []}),
        encoding="utf-8",
    )
    return cfg, mesh_links


def _verify_convex_urdf_report_and_workbench(work: Path, mesh_links: list[str], tmp_path: Path) -> None:
    urdf_files = list(work.glob("*.urdf"))
    assert len(urdf_files) == 1
    urdf_path = urdf_files[0]
    assert lint_urdf_file(urdf_path) == []

    # 1) <robot>.urdf 包含指向 meshes/collision/*.stl 的多凸块 <collision>
    doc = urdf.read_urdf(urdf_path)
    root_xml = ET.parse(urdf_path).getroot()
    for lk_name in mesh_links:
        cols = doc.link_collisions(lk_name)
        assert len(cols) >= 2, (lk_name, cols)
        for i, col in enumerate(cols):
            assert col.name == f"{lk_name}_collision_{i}"
            assert col.filename is not None and col.filename.startswith(f"meshes/collision/{lk_name}.c") and col.filename.endswith(".stl")
            assert col.scale == (1.0, 1.0, 1.0)
            assert (work / col.filename).is_file()
        lk_el = next(el for el in root_xml.findall("link") if el.attrib.get("name") == lk_name)
        xml_meshes = [m.attrib["filename"] for m in lk_el.findall("collision/geometry/mesh")]
        assert len(xml_meshes) >= 2 and all(fn.startswith("meshes/collision/") and fn.endswith(".stl") for fn in xml_meshes)

    # 2) report.json 与 report.md §10 报告 urdf_collision == "convex"
    rep_json = json.loads((work / "report.json").read_text(encoding="utf-8"))
    rep_md = (work / "report.md").read_text(encoding="utf-8")
    assert rep_json["ok"] is True
    assert rep_json["tool_version"] == furdf.__version__ == "0.9.8"
    assert rep_json["collision"]["urdf_collision"] == "convex"
    assert rep_json["mujoco"]["decompose"]["urdf_collision"] == "convex"
    sec10 = rep_md.split("## 10. 碰撞")[1].split("## 11. MuJoCo")[0]
    assert "CoACD 凸分解碰撞块" in sec10
    assert "meshes/collision/<link>.c<i>.stl" in sec10

    # 3) <robot>_preview.html 内嵌工作台 UI 与丰富的 link 元数据（parts / mass / tris）
    html_files = list(work.glob("*_preview.html"))
    assert len(html_files) == 1
    html_txt = html_files[0].read_text(encoding="utf-8")
    for marker in ('id="chk-compass"', "前方 +X", 'id="link-inspector"', 'id="btn-copy-pose"'):
        assert marker in html_txt, marker

    m_payload = re.search(r'<script\s+type="application/json"\s+id="furdf-payload">(.*?)</script>', html_txt, re.S)
    assert m_payload is not None
    payload = json.loads(m_payload.group(1))
    assert payload["robot"]["version"] == furdf.__version__ == "0.9.8"
    by_link = {lk["name"]: lk for lk in payload["links"]}
    for lk_name in mesh_links:
        lk_info = by_link[lk_name]
        assert isinstance(lk_info["parts"], list) and len(lk_info["parts"]) >= 1
        assert lk_info["part_count"] >= len(lk_info["parts"])
        assert lk_info["mass"] is not None and lk_info["mass"] > 0.0
        assert isinstance(lk_info["tris"], int) and lk_info["tris"] > 0
        if lk_name == "base_link":
            assert lk_info["parent_joint"] is None
        else:
            assert isinstance(lk_info["parent_joint"], str) and lk_info["parent_joint"]

    node = shutil.which("node")
    if node is not None:
        m_js = re.search(r"<script>\n(.*?)</script>\s*</body>", html_txt, re.S)
        assert m_js is not None
        js_path = tmp_path / "preview_098_check.js"
        js_path.write_text(m_js.group(1), encoding="utf-8")
        chk = subprocess.run([node, "--check", str(js_path)], capture_output=True, text=True, encoding="utf-8")
        assert chk.returncode == 0, chk.stderr


def test_every_furdf_package_module_is_at_most_950_lines():
    py_files = sorted(p for p in PKG.rglob("*.py") if "__pycache__" not in p.parts)
    assert len(py_files) >= 40
    oversized = [
        (p.relative_to(REPO).as_posix(), len(p.read_text(encoding="utf-8").splitlines()))
        for p in py_files
        if len(p.read_text(encoding="utf-8").splitlines()) > MAX_MODULE_LINES
    ]
    assert oversized == [], f"Furdf modules exceeding {MAX_MODULE_LINES} lines: {oversized}"


def test_e2e_furdf_cli_without_pythonpath_fake_coacd_convex_urdf_and_workbench(tmp_path):
    fake_py = _make_fake_coacd_python(tmp_path)
    work = tmp_path / "arm_cvx_fake"
    cfg, mesh_links = _prepare_serial_arm_work(work, concave=False)

    # POSIX 下直接执行 ./furdf-cli 可执行入口；Windows 下由当前解释器执行 furdf-cli
    cmd = [str(FURDF_CLI)] if sys.platform != "win32" else [sys.executable, str(FURDF_CLI)]
    env = _clean_env({
        "FURDF_COACD_PYTHON": str(fake_py),
        "FURDF_MUJOCO_PYTHON": str(tmp_path / "no_such_mujoco_python"),
        "FURDF_HOME": str(tmp_path / "furdf_home"),
    })
    assert "PYTHONPATH" not in env

    r_bld = subprocess.run(
        [*cmd, "build", "--config", str(cfg)],
        cwd=REPO,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )
    assert r_bld.returncode == 0, r_bld.stdout + "\n" + r_bld.stderr
    _verify_convex_urdf_report_and_workbench(work, mesh_links, tmp_path)

    # 同时验证零安装目录入口 `python3 Furdf check`（免 PYTHONPATH）
    r_dir = subprocess.run(
        [sys.executable, "Furdf", "check", "--config", str(cfg)],
        cwd=REPO,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=30,
    )
    assert r_dir.returncode == 0 and "0 个错误" in r_dir.stdout, r_dir.stdout + "\n" + r_dir.stderr


@pytest.mark.real_coacd
def test_e2e_furdf_cli_without_pythonpath_real_coacd_concave_serial_arm(tmp_path):
    pytest.importorskip("coacd", reason="没装 coacd（COACD=1 才跑真实 CoACD 的测试）")
    work = tmp_path / "arm_cvx_real"
    cfg, mesh_links = _prepare_serial_arm_work(work, concave=True)

    cmd = [str(FURDF_CLI)] if sys.platform != "win32" else [sys.executable, str(FURDF_CLI)]
    env = _clean_env({"FURDF_HOME": str(tmp_path / "furdf_home_real")})
    assert "PYTHONPATH" not in env

    r_bld = subprocess.run(
        [*cmd, "build", "--config", str(cfg)],
        cwd=REPO,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=180,
    )
    assert r_bld.returncode == 0, r_bld.stdout + "\n" + r_bld.stderr
    _verify_convex_urdf_report_and_workbench(work, mesh_links, tmp_path)

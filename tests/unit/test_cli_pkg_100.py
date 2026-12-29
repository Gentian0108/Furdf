"""Stream 1 (v1.0.0) unit & real wheel packaging tests: _build_backend, furdf doctor, furdf install-fusion."""
from __future__ import annotations

import base64
import csv
import hashlib
import importlib.util
import io
import json
import os
import socket
import subprocess
import sys
import time
import zipfile
from pathlib import Path

import pytest

from fakes.scenes import library
from furdf.core import cli, decomp, doctor, launcher, mjcheck, step_import
from helpers.imports import CORE_ORDER
from helpers.private import private_words, sensor_words

REPO = Path(__file__).resolve().parents[2]
PKG = REPO / "Furdf" / "furdf"


def _load_build_backend():
    spec = importlib.util.spec_from_file_location("_build_backend", REPO / "_build_backend.py")
    assert spec is not None and spec.loader is not None
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


_build_backend = _load_build_backend()


def test_stream1_module_line_budgets_and_guards(monkeypatch):
    doctor_lines = len((PKG / "core" / "doctor.py").read_text(encoding="utf-8").splitlines())
    cli_lines = len((PKG / "core" / "cli.py").read_text(encoding="utf-8").splitlines())
    launcher_lines = len((PKG / "core" / "launcher.py").read_text(encoding="utf-8").splitlines())
    assert doctor_lines <= 320, f"doctor.py is {doctor_lines} lines (limit 320)"
    assert cli_lines <= 620, f"cli.py is {cli_lines} lines (limit 620)"
    assert launcher_lines <= 290, f"launcher.py is {launcher_lines} lines (limit 290)"

    import unit.test_guards as tg
    import unit.test_selfcontained as ts

    assert tg.core_violations(PKG) == []
    bad_words, scanned = tg.word_hits(REPO / "Furdf")
    assert scanned > 0 and bad_words == []
    assert tg.calls_without_encoding(PKG / "core" / "doctor.py") == []
    assert tg.calls_without_encoding(PKG / "core" / "cli.py") == []
    assert tg.calls_without_encoding(PKG / "core" / "launcher.py") == []
    assert tg.mac_paths(PKG / "core" / "doctor.py") == []
    assert ts.strings_pointing_outside(PKG / "core" / "doctor.py") == []
    assert ts.strings_pointing_outside(REPO / "Furdf" / "blender_main.py") == []

    # Pre-verify CORE_ORDER when integrator-100 inserts "doctor" right before "cli".
    idx = CORE_ORDER.index("cli")
    integrated_order = (*CORE_ORDER[:idx], "doctor", *CORE_ORDER[idx:])
    monkeypatch.setattr(tg, "CORE_ORDER", integrated_order)
    assert tg.order_violations(PKG) == []

    for extra_file in (REPO / "_build_backend.py", Path(__file__).resolve()):
        txt = extra_file.read_text(encoding="utf-8")
        assert private_words(txt) == []
        assert sensor_words(txt) == []


def test_resolve_tool_dir_and_default_fusion_scripts_dir(tmp_path, monkeypatch):
    monkeypatch.delenv(doctor.ENV_FUSION_SCRIPTS_DIR, raising=False)
    assert doctor.resolve_tool_dir() == REPO / "Furdf"
    assert doctor.tool_mode() == "source"

    # Simulated wheel layout: <site>/furdf/core/doctor.py with <site>/furdf/_bundled
    fake_pkg = tmp_path / "site" / "furdf"
    (fake_pkg / "core").mkdir(parents=True)
    (fake_pkg / "_bundled" / "motors").mkdir(parents=True)
    (fake_pkg / "_bundled" / "spec").mkdir(parents=True)
    monkeypatch.setattr(doctor, "_package_dir", lambda: fake_pkg)
    assert doctor.resolve_tool_dir() == fake_pkg / "_bundled"
    assert doctor.tool_mode() == "bundled"

    # Fallback when neither outer resources nor _bundled exist
    bare_pkg = tmp_path / "bare_site" / "furdf"
    bare_pkg.mkdir(parents=True)
    monkeypatch.setattr(doctor, "_package_dir", lambda: bare_pkg)
    assert doctor.resolve_tool_dir() == tmp_path / "bare_site"

    # Cross-platform Autodesk Fusion Scripts paths
    home = tmp_path / "home"
    assert doctor.default_fusion_scripts_dir("darwin", {}, home) == (
        home / "Library" / "Application Support" / "Autodesk" / "Autodesk Fusion 360" / "API" / "Scripts"
    )
    assert doctor.default_fusion_scripts_dir("win32", {"APPDATA": str(tmp_path / "RoamingCustom")}, home) == (
        tmp_path / "RoamingCustom" / "Autodesk" / "Autodesk Fusion 360" / "API" / "Scripts"
    )
    assert doctor.default_fusion_scripts_dir("win32", {}, home) == (
        home / "AppData" / "Roaming" / "Autodesk" / "Autodesk Fusion 360" / "API" / "Scripts"
    )
    assert doctor.default_fusion_scripts_dir("linux", {}, home) == (
        home / ".local" / "share" / "Autodesk" / "Fusion360" / "API" / "Scripts"
    )
    assert doctor.default_fusion_scripts_dir("darwin", {doctor.ENV_FUSION_SCRIPTS_DIR: str(tmp_path / "override")}, home) == (
        tmp_path / "override"
    )


def test_probe_fusion_mcp_fast_nonblocking_closed_open_and_invalid():
    # Closed port returns fast without hanging
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    closed_port = s.getsockname()[1]
    s.close()

    t0 = time.monotonic()
    closed = doctor.probe_fusion_mcp(f"http://127.0.0.1:{closed_port}/mcp", timeout_s=0.35)
    elapsed = time.monotonic() - t0
    assert closed["reachable"] is False and closed["ok"] is False
    assert elapsed < 15.0
    assert "未连通" in closed["status"]

    # Open TCP listener reports reachable
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.bind(("127.0.0.1", 0))
    srv.listen(1)
    open_port = srv.getsockname()[1]
    try:
        live = doctor.probe_fusion_mcp(f"http://127.0.0.1:{open_port}/mcp", timeout_s=0.35)
        assert live["reachable"] is True and live["ok"] is True
        assert live["port"] == open_port and live["status"] == "已连通"
    finally:
        srv.close()

    bad = doctor.probe_fusion_mcp("ftp://127.0.0.1:27182/mcp", timeout_s=0.2)
    assert bad["reachable"] is False and "无效" in bad["status"]


def test_cli_doctor_text_json_and_require_blender(tmp_path, monkeypatch, capsys):
    assert "doctor" in cli.SUBCOMMANDS and "install-fusion" in cli.SUBCOMMANDS
    assert cli.main(["doctor", "--help"]) == 0
    help_out = capsys.readouterr().out
    assert "--json" in help_out and "--timeout" in help_out and "--require-blender" in help_out
    assert cli.main(["doctor", "--timeout", "0"]) == 2
    capsys.readouterr()

    scripts_dir = tmp_path / "FusionScripts"
    monkeypatch.setenv(doctor.ENV_FUSION_SCRIPTS_DIR, str(scripts_dir))
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    dead_port = s.getsockname()[1]
    s.close()
    monkeypatch.setenv("FURDF_FUSION_MCP", f"http://127.0.0.1:{dead_port}/mcp")

    # Case 1: Everything optional missing (including Blender) -> default exit code is 0, --require-blender is 1
    monkeypatch.setattr(launcher, "find_blender", lambda _cfg: (None, ["/fake/Blender", "PATH: blender"]))
    monkeypatch.setattr(decomp, "find_coacd", lambda **_kw: None)
    monkeypatch.setattr(mjcheck, "find_python", lambda **_kw: None)
    monkeypatch.setattr(step_import, "find_ocp_python", lambda **_kw: None)

    assert cli.main(["doctor"]) == 0
    txt = capsys.readouterr().out
    assert "Furdf 环境诊断" in txt
    assert "源码目录 (source)" in txt
    assert "未安装（可运行 furdf install-fusion 一键安装）" in txt
    assert "未连通" in txt

    assert cli.main(["doctor", "--require-blender"]) == 1
    capsys.readouterr()

    # Case 2: Blender + CoACD + MuJoCo + OCP found -> --json & --require-blender exit 0
    fake_bl = tmp_path / "blender_stub"
    fake_bl.write_text("#!/bin/sh\necho 'Blender 5.2.0'\n", encoding="utf-8")
    fake_bl.chmod(0o755)
    monkeypatch.setattr(launcher, "find_blender", lambda _cfg: (fake_bl, []))
    monkeypatch.setattr(doctor, "_probe_blender_version", lambda _p, timeout_s=3.0: "Blender 5.2.0")
    monkeypatch.setattr(decomp, "find_coacd", lambda **_kw: (["/py/coacd"], "1.0.9"))
    monkeypatch.setattr(mjcheck, "find_python", lambda **_kw: ["/py/mujoco"])
    monkeypatch.setattr(step_import, "find_ocp_python", lambda **_kw: ["/py/ocp"])

    assert cli.main(["doctor", "--json", "--require-blender", "--timeout", "0.2"]) == 0
    rep = json.loads(capsys.readouterr().out)
    assert rep["ok"] is True
    assert rep["tool_dir"]["mode"] == "source"
    assert rep["tool_dir"]["motors"] >= 20 and rep["tool_dir"]["sensors"] >= 5
    assert rep["blender"]["ok"] is True and rep["blender"]["version"] == "Blender 5.2.0"
    assert rep["coacd"]["ok"] is True and rep["coacd"]["version"] == "1.0.9"
    assert rep["mujoco"]["ok"] is True and rep["mujoco"]["executable"] == "/py/mujoco"
    assert rep["ocp_step"]["ok"] is True and rep["ocp_step"]["executable"] == "/py/ocp"
    assert rep["fusion_mcp"]["reachable"] is False
    assert rep["fusion_addin"]["installed"] is False
    assert rep["fusion_addin"]["status"] == "未安装（可运行 furdf install-fusion 一键安装）"


def test_install_fusion_symlink_fallback_copy_dry_run_and_uninstall_safety(tmp_path, monkeypatch, capsys):
    scripts_dir = tmp_path / "Scripts"
    dest = scripts_dir / "Furdf"

    # 1. --dry-run does not touch disk
    assert cli.main(["install-fusion", "--target-dir", str(scripts_dir), "--dry-run", "--json"]) == 0
    dry_res = json.loads(capsys.readouterr().out)
    assert dry_res["ok"] is True and dry_res["dry_run"] is True and dry_res["would_install"] is True
    assert not scripts_dir.exists() and not dest.exists()

    # 2. Normal install in source mode (symlink where supported)
    assert cli.main(["install-fusion", "--target-dir", str(scripts_dir), "--json"]) == 0
    inst_res = json.loads(capsys.readouterr().out)
    assert inst_res["ok"] is True and inst_res["installed"] is True
    assert (dest / "Furdf.manifest").is_file() and (dest / "Furdf.py").is_file()
    addin = doctor.inspect_fusion_addin(scripts_dir)
    assert addin["installed"] is True and addin["kind"] in ("symlink", "copy")

    # 3. Symlink failure fallback (simulating Windows without Developer Mode)
    fb_dir = tmp_path / "FallbackScripts"
    monkeypatch.setattr(doctor.os, "symlink", lambda *_a, **_kw: (_ for _ in ()).throw(OSError("privilege not held")))
    fb_res = doctor.install_fusion(fb_dir)
    assert fb_res["ok"] is True and fb_res["method"] == "copy" and fb_res["fallback_from_symlink"] is True
    assert not (fb_dir / "Furdf").is_symlink()
    assert (fb_dir / "Furdf" / "Furdf.manifest").is_file()
    assert (fb_dir / "Furdf" / "furdf" / "__init__.py").is_file()
    assert list((fb_dir / "Furdf").rglob("__pycache__")) == []

    # 4. --copy upgrade over existing install
    assert cli.main(["install-fusion", "--target-dir", str(scripts_dir), "--copy", "--json"]) == 0
    copy_res = json.loads(capsys.readouterr().out)
    assert copy_res["ok"] is True and copy_res["method"] == "copy" and copy_res["replaced"] is True
    assert not dest.is_symlink() and (dest / "Furdf.manifest").is_file()
    assert doctor.inspect_fusion_addin(scripts_dir)["kind"] == "copy"

    # 5. --uninstall dry-run keeps files intact, real --uninstall removes Furdf copy, second --uninstall is safe noop
    assert cli.main(["install-fusion", "--target-dir", str(scripts_dir), "--uninstall", "--dry-run"]) == 0
    capsys.readouterr()
    assert dest.is_dir()

    assert cli.main(["install-fusion", "--target-dir", str(scripts_dir), "--uninstall"]) == 0
    capsys.readouterr()
    assert not dest.exists() and not dest.is_symlink()
    assert (REPO / "Furdf" / "Furdf.manifest").is_file()  # Repo source untouched!

    assert cli.main(["install-fusion", "--target-dir", str(scripts_dir), "--uninstall", "--json"]) == 0
    noop_res = json.loads(capsys.readouterr().out)
    assert noop_res["ok"] is True and noop_res["removed"] is False

    # 6. CRITICAL SAFETY: Refuse to overwrite or uninstall a non-Furdf directory or regular file!
    foreign_scripts = tmp_path / "ForeignScripts"
    foreign_dir = foreign_scripts / "Furdf"
    foreign_dir.mkdir(parents=True)
    precious = foreign_dir / "user_notes.txt"
    precious.write_text("do not delete", encoding="utf-8")

    assert cli.main(["install-fusion", "--target-dir", str(foreign_scripts), "--uninstall"]) == 1
    err_uninst = capsys.readouterr().err
    assert "拒绝删除" in err_uninst and precious.read_text(encoding="utf-8") == "do not delete"

    assert cli.main(["install-fusion", "--target-dir", str(foreign_scripts)]) == 1
    err_inst = capsys.readouterr().err
    assert "拒绝覆盖" in err_inst and precious.read_text(encoding="utf-8") == "do not delete"

    # 7. CRITICAL SELF-GUARD: Refuse to uninstall active source tool_dir itself (--target-dir REPO)
    assert cli.main(["install-fusion", "--target-dir", str(REPO), "--uninstall"]) == 1
    capsys.readouterr()
    assert (REPO / "Furdf" / "Furdf.manifest").is_file()


def _verify_wheel_record(whl_path: Path) -> None:
    with zipfile.ZipFile(whl_path, "r") as zf:
        names = set(zf.namelist())
        rec_names = [n for n in names if n.endswith(".dist-info/RECORD")]
        assert len(rec_names) == 1
        rec_name = rec_names[0]
        rec_text = zf.read(rec_name).decode("utf-8")
        recorded: dict[str, tuple[str, str]] = {}
        for row in csv.reader(io.StringIO(rec_text)):
            assert len(row) == 3
            recorded[row[0]] = (row[1], row[2])
        assert set(recorded) == names
        for name in names:
            if name == rec_name:
                assert recorded[name] == ("", "")
                continue
            data = zf.read(name)
            digest = "sha256=" + base64.urlsafe_b64encode(hashlib.sha256(data).digest()).rstrip(b"=").decode("ascii")
            assert recorded[name] == (digest, str(len(data))), f"RECORD mismatch for {name}"


def test_real_wheel_build_unpack_and_isolated_execution(tmp_path):
    wheel_dir = tmp_path / "dist"
    wheel_dir.mkdir()
    whl_name = _build_backend.build_wheel(str(wheel_dir))
    whl_path = wheel_dir / whl_name
    assert whl_path.is_file()

    # Source tree stayed clean after PEP 517 build_wheel
    assert not (REPO / "Furdf" / "furdf.egg-info").exists()
    assert not (REPO / "build").exists()

    # Every file in the wheel has a valid PEP 427 RECORD hash
    _verify_wheel_record(whl_path)

    site_dir = tmp_path / "site"
    with zipfile.ZipFile(whl_path, "r") as zf:
        zf.extractall(site_dir)

    assert (site_dir / "furdf" / "__init__.py").is_file()
    assert (site_dir / "furdf" / "_bundled" / "Furdf.manifest").is_file()
    assert (site_dir / "furdf" / "_bundled" / "Furdf.py").is_file()
    assert (site_dir / "furdf" / "_bundled" / "blender_main.py").is_file()
    assert any((site_dir / "furdf" / "_bundled" / "motors").glob("*.toml"))
    assert any((site_dir / "furdf" / "_bundled" / "sensors").glob("*.toml"))
    assert (site_dir / "furdf" / "_bundled" / "spec" / "guide.md").is_file()

    # Prepare workspace for isolated wheel `furdf check` and `install-fusion` verification
    work_check = tmp_path / "work_wheel_check"
    library.write_work("arm3", work_check)
    scripts_dir = tmp_path / "Scripts"

    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.bind(("127.0.0.1", 0))
    dead_port = s.getsockname()[1]
    s.close()

    base_env = {k: v for k, v in os.environ.items() if not k.startswith("FURDF_") and k != "PYTHONPATH"}
    iso_env = {
        **base_env,
        "HOME": str(tmp_path / "iso_home"),
        "USERPROFILE": str(tmp_path / "iso_home"),
        "PYTHONPATH": str(site_dir),
        "FURDF_HOME": str(tmp_path / "furdf_home"),
        "FURDF_FUSION_SCRIPTS_DIR": str(scripts_dir),
        "FURDF_FUSION_MCP": f"http://127.0.0.1:{dead_port}/mcp",
    }

    # Note: Python `-I` ignores PYTHONPATH by design, so we inject ONLY `site_dir` and assert zero REPO on sys.path.
    wheel_driver = """
import io
import json
import sys
from contextlib import redirect_stdout
from pathlib import Path

site_dir, repo_dir, scripts_dir, work_check = (Path(a) for a in sys.argv[1:5])
sys.path.insert(0, str(site_dir))
for entry in sys.path:
    if entry:
        assert not Path(entry).resolve().is_relative_to(repo_dir.resolve()), f"Repo leaked into sys.path: {entry}"

import furdf
assert Path(furdf.__file__).resolve() == (site_dir / "furdf" / "__init__.py").resolve(), furdf.__file__
from furdf.core import cli

# 1) furdf doctor --json in bundled mode
buf_doc = io.StringIO()
with redirect_stdout(buf_doc):
    rc_doc = cli.main(["doctor", "--json", "--timeout", "0.2"])
assert rc_doc == 0, buf_doc.getvalue()
doc = json.loads(buf_doc.getvalue())
assert doc["tool_dir"]["mode"] == "bundled", doc["tool_dir"]
assert doc["tool_dir"]["ok"] is True
assert doc["tool_dir"]["motors"] >= 20 and doc["tool_dir"]["sensors"] >= 5
assert Path(doc["tool_dir"]["path"]).resolve() == (site_dir / "furdf" / "_bundled").resolve()

# 2) furdf install-fusion --target-dir <tmp>/Scripts
buf_inst = io.StringIO()
with redirect_stdout(buf_inst):
    rc_inst = cli.main(["install-fusion", "--target-dir", str(scripts_dir), "--json"])
assert rc_inst == 0, buf_inst.getvalue()
inst = json.loads(buf_inst.getvalue())
assert inst["ok"] is True and inst["method"] == "copy" and inst["mode"] == "bundled"

# 3) furdf check works from unpacked wheel
buf_chk = io.StringIO()
with redirect_stdout(buf_chk):
    rc_chk = cli.main(["check", "--work", str(work_check)])
assert rc_chk == 0, buf_chk.getvalue()
assert "0 个错误" in buf_chk.getvalue(), buf_chk.getvalue()
"""
    r_wheel = subprocess.run(
        [sys.executable, "-I", "-S", "-c", wheel_driver, str(site_dir), str(REPO), str(scripts_dir), str(work_check)],
        cwd=tmp_path,
        env=iso_env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    assert r_wheel.returncode == 0, r_wheel.stdout + r_wheel.stderr

    # Verify the installed `<tmp>/Scripts/Furdf` folder is 100% self-contained (RUN_ALONE in `-I` mode, without site_dir!)
    installed_furdf = scripts_dir / "Furdf"
    assert (installed_furdf / "Furdf.py").is_file()
    assert (installed_furdf / "Furdf.manifest").is_file()
    assert (installed_furdf / "blender_main.py").is_file()
    assert (installed_furdf / "furdf" / "__init__.py").is_file()
    assert not (installed_furdf / "furdf" / "_bundled").exists()

    work_alone = tmp_path / "work_installed_addin"
    library.write_work("arm3", work_alone)
    run_alone = """
import sys
from pathlib import Path

tool, repo_dir, work = Path(sys.argv[1]), Path(sys.argv[2]), sys.argv[3]
sys.path.insert(0, str(tool))
for entry in sys.path:
    if entry:
        assert not Path(entry).resolve().is_relative_to(repo_dir.resolve()), entry

import furdf
assert Path(furdf.__file__).resolve().is_relative_to(tool.resolve()), furdf.__file__
from furdf.core import cli, doctor
assert doctor.tool_mode() == "source"
sys.exit(cli.main(["materials", "--work", work]) or cli.main(["build", "--work", work, "--until", "urdf"]))
"""
    r_alone = subprocess.run(
        [sys.executable, "-I", "-S", "-c", run_alone, str(installed_furdf), str(REPO), str(work_alone)],
        cwd=tmp_path,
        env={**iso_env, "PYTHONPATH": ""},
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    assert r_alone.returncode == 0, r_alone.stdout + r_alone.stderr
    for fname in ("structure.txt", "prompt.md", "furdf_format.md", "config_template.toml"):
        assert (work_alone / fname).is_file()
    assert list(work_alone.glob("*.urdf")) != []


def test_build_editable_and_prepare_metadata_pep517_hooks(tmp_path):
    assert _build_backend.get_requires_for_build_wheel() == []
    assert _build_backend.get_requires_for_build_editable() == []
    assert _build_backend.get_requires_for_build_sdist() == []

    meta_dir = tmp_path / "meta"
    meta_dir.mkdir()
    dname = _build_backend.prepare_metadata_for_build_wheel(str(meta_dir))
    assert (meta_dir / dname / "METADATA").is_file()
    assert (meta_dir / dname / "entry_points.txt").is_file()
    assert "furdf = furdf.core.cli:main" in (meta_dir / dname / "entry_points.txt").read_text(encoding="utf-8")

    edit_dir = tmp_path / "editable"
    edit_dir.mkdir()
    ewhl_name = _build_backend.build_editable(str(edit_dir))
    ewhl_path = edit_dir / ewhl_name
    assert ewhl_path.is_file()
    _verify_wheel_record(ewhl_path)
    with zipfile.ZipFile(ewhl_path, "r") as zf:
        pth_files = [n for n in zf.namelist() if n.endswith(".pth")]
        assert len(pth_files) == 1
        pth_txt = zf.read(pth_files[0]).decode("ascii")
        assert "Furdf" in pth_txt

    sdist_dir = tmp_path / "sdist"
    sdist_dir.mkdir()
    sdist_name = _build_backend.build_sdist(str(sdist_dir))
    assert (sdist_dir / sdist_name).is_file()


@pytest.mark.blender
def test_unpacked_wheel_blender_main_runs_inside_real_blender(tmp_path):
    blender, _searched = launcher.find_blender(None)
    if blender is None:
        pytest.skip("本机没有 Blender")
    wheel_dir = tmp_path / "dist_bl"
    wheel_dir.mkdir()
    whl_name = _build_backend.build_wheel(str(wheel_dir))
    site_dir = tmp_path / "site_bl"
    with zipfile.ZipFile(wheel_dir / whl_name, "r") as zf:
        zf.extractall(site_dir)

    bundled_main = site_dir / "furdf" / "_bundled" / "blender_main.py"
    clean_env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    clean_env["FURDF_HOME"] = str(tmp_path / "bl_home")
    r = subprocess.run(
        [str(blender), "-b", "--factory-startup", "-P", str(bundled_main), "--", "doctor", "--json", "--timeout", "0.2"],
        cwd=tmp_path,
        env=clean_env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    assert r.returncode == 0, r.stdout[-2000:] + r.stderr[-2000:]
    # Blender prints startup banner lines before/after script stdout; parse the JSON object block.
    start = r.stdout.find("{")
    end = r.stdout.rfind("}")
    assert start >= 0 and end > start, r.stdout
    rep = json.loads(r.stdout[start : end + 1])
    assert rep["tool_dir"]["mode"] == "bundled"
    assert Path(rep["tool_dir"]["path"]).resolve() == (site_dir / "furdf" / "_bundled").resolve()

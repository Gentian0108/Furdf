"""Unit and subprocess tests for v0.9.8 smart Python/uv discovery and zero-install CLI wrappers."""
from __future__ import annotations

import os
import shutil
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
from fakes.scenes import library
from furdf.core import decomp, mjcheck
from helpers.private import private_words, sensor_words

REPO = Path(__file__).resolve().parents[2]
CLI_SCRIPT = REPO / "furdf-cli"
BAT_SCRIPT = REPO / "furdf.bat"
TOOL_DIR = REPO / "Furdf"


@pytest.mark.real_mujoco
def test_env_override_mujoco_valid_wins_without_probing_candidates(monkeypatch):
    monkeypatch.setattr(Path, "home", classmethod(lambda cls: Path("/Users/alice")))
    seen: list[list[str]] = []

    def run(cmd, **_kw):
        seen.append(list(cmd))
        return SimpleNamespace(
            returncode=0 if cmd[0] in ("/custom/mj/python", "/Users/alice/venv/bin/python") else 1,
            stdout="",
            stderr="",
        )

    tried: list[str] = []
    got = mjcheck.find_python(
        which={"python3": "/usr/local/bin/python3", "uv": "/usr/local/bin/uv"}.get,
        run=run,
        platform="linux",
        tried=tried,
        env={"FURDF_MUJOCO_PYTHON": "  /custom/mj/python  "},
    )
    assert got == ["/custom/mj/python"]
    assert tried == ["/custom/mj/python"]
    assert seen == [["/custom/mj/python", "-c", "import mujoco"]]

    # Home tilde expansion in FURDF_MUJOCO_PYTHON works too
    monkeypatch.setenv("HOME", "/Users/alice")
    monkeypatch.setenv("USERPROFILE", "/Users/alice")
    tried_home: list[str] = []
    got_home = mjcheck.find_python(
        which={}.get,
        run=run,
        platform="linux",
        tried=tried_home,
        env={"FURDF_MUJOCO_PYTHON": "~/venv/bin/python"},
    )
    assert got_home == ["/Users/alice/venv/bin/python"]
    assert tried_home == ["/Users/alice/venv/bin/python"]


@pytest.mark.real_mujoco
def test_env_override_broken_records_in_tried_and_falls_through(monkeypatch):
    monkeypatch.setattr(sys, "executable", "/blender/python3.11")
    seen: list[list[str]] = []

    def run(cmd, **_kw):
        seen.append(list(cmd))
        if cmd[0] == "/missing/python":
            raise FileNotFoundError("no such python")
        if cmd[0] == "/opt/good/python3":
            return SimpleNamespace(returncode=0, stdout="", stderr="")
        return SimpleNamespace(returncode=1, stdout="", stderr="")

    # Broken override (FileNotFoundError) records in tried and falls through to candidates
    tried: list[str] = []
    got = mjcheck.find_python(
        which={"python3": "/opt/good/python3"}.get,
        run=run,
        platform="linux",
        tried=tried,
        env={"FURDF_MUJOCO_PYTHON": "/missing/python"},
    )
    assert got == ["/opt/good/python3"]
    assert tried == ["/missing/python", "/blender/python3.11", "/opt/good/python3"]

    # If override equals a candidate and fails, it is not duplicated in tried
    tried_dup: list[str] = []
    got_dup = mjcheck.find_python(
        which={"python3": "/opt/good/python3"}.get,
        run=run,
        platform="linux",
        tried=tried_dup,
        env={"FURDF_MUJOCO_PYTHON": "/blender/python3.11"},
    )
    assert got_dup == ["/opt/good/python3"]
    assert tried_dup == ["/blender/python3.11", "/opt/good/python3"]

    # Whitespace-only env override is ignored completely
    tried_blank: list[str] = []
    got_blank = mjcheck.find_python(
        which={"python3": "/opt/good/python3"}.get,
        run=run,
        platform="linux",
        tried=tried_blank,
        env={"FURDF_MUJOCO_PYTHON": "   "},
    )
    assert got_blank == ["/opt/good/python3"]
    assert tried_blank == ["/blender/python3.11", "/opt/good/python3"]


@pytest.mark.real_coacd
def test_env_override_coacd_via_os_environ_and_find_coacd(monkeypatch):
    monkeypatch.setattr(sys, "executable", "/blender/python3.11")
    seen: list[list[str]] = []

    def fake_polled(cmd, **_kw):
        seen.append(list(cmd))
        if cmd[0] == "/custom/coacd/python":
            out = "1.0.9\n" if "importlib.metadata" in cmd[-1] else ""
            return SimpleNamespace(returncode=0, stdout=out, stderr="")
        return SimpleNamespace(returncode=1, stdout="", stderr="")

    monkeypatch.setattr(mjcheck, "_run_polled", fake_polled)
    monkeypatch.setenv("FURDF_COACD_PYTHON", "/custom/coacd/python")
    tried: list[str] = []
    found = decomp.find_coacd(tried=tried)
    assert found == (["/custom/coacd/python"], "1.0.9")
    assert tried == ["/custom/coacd/python"]

    # Broken FURDF_COACD_PYTHON falls through to offline uv cache when candidates lack coacd
    def fake_uv_only(cmd, **_kw):
        seen.append(list(cmd))
        if cmd[0] == "/opt/bin/uv" and "3.12" in cmd:
            out = "1.0.14\n" if "importlib.metadata" in cmd[-1] else ""
            return SimpleNamespace(returncode=0, stdout=out, stderr="")
        return SimpleNamespace(returncode=1, stdout="", stderr="")

    monkeypatch.setenv("FURDF_COACD_PYTHON", "/broken/coacd/python")
    tried_fb: list[str] = []
    py_fb = mjcheck.find_python(
        which={"python3": "/sys/python3", "uv": "/opt/bin/uv"}.get,
        run=fake_uv_only,
        platform="linux",
        tried=tried_fb,
        module="coacd",
    )
    assert py_fb == ["/opt/bin/uv", "run", "--offline", "--no-project", "--python", "3.12", "--with", "coacd", "python"]
    assert tried_fb == ["/broken/coacd/python", "/blender/python3.11", "/sys/python3"]


@pytest.mark.real_mujoco
@pytest.mark.parametrize("hit_ver,expected_uv_probes", [("3.11", 1), ("3.12", 2), ("3.13", 3), ("3.14", 4), ("3.10", 5)])
def test_offline_uv_fallback_hits_expected_version_and_returns_full_cmd(monkeypatch, hit_ver, expected_uv_probes):
    monkeypatch.setattr(sys, "executable", "/blender/python3.11")
    seen: list[list[str]] = []

    def run(cmd, **_kw):
        seen.append(list(cmd))
        if cmd[0] == "/usr/local/bin/uv":
            assert "--offline" in cmd and "--no-project" in cmd
            if hit_ver in cmd:
                return SimpleNamespace(returncode=0, stdout="", stderr="")
        return SimpleNamespace(returncode=1, stdout="", stderr="")

    tried: list[str] = []
    got = mjcheck.find_python(
        which={"python3": "/usr/bin/python3", "uv": "/usr/local/bin/uv"}.get,
        run=run,
        platform="linux",
        tried=tried,
        env={},
    )
    expected = ["/usr/local/bin/uv", "run", "--offline", "--no-project", "--python", hit_ver, "--with", "mujoco", "python"]
    assert got == expected
    assert tried == ["/blender/python3.11", "/usr/bin/python3"]
    uv_calls = [c for c in seen if c[0] == "/usr/local/bin/uv"]
    assert len(uv_calls) == expected_uv_probes
    assert uv_calls[-1] == [*expected, "-c", "import mujoco"]


@pytest.mark.real_mujoco
def test_offline_uv_total_miss_keeps_tried_clean_for_install_hint(monkeypatch):
    monkeypatch.setattr(sys, "executable", "/Applications/Blender.app/python3.13")
    uv_versions_probed: list[str] = []

    def run(cmd, **_kw):
        if cmd[0] == "/opt/homebrew/bin/uv":
            idx = cmd.index("--python")
            uv_versions_probed.append(cmd[idx + 1])
            if cmd[idx + 1] == "3.13":
                raise subprocess.TimeoutExpired(cmd, 5.0)
        return SimpleNamespace(returncode=1, stdout="", stderr="")

    tried: list[str] = []
    got = mjcheck.find_python(
        which={"python3": "/opt/homebrew/bin/python3", "uv": "/opt/homebrew/bin/uv"}.get,
        exists=lambda _p: False,
        run=run,
        platform="darwin",
        tried=tried,
        env={},
    )
    assert got is None
    assert uv_versions_probed == ["3.11", "3.12", "3.13", "3.14", "3.10"]
    assert tried == ["/Applications/Blender.app/python3.13", "/opt/homebrew/bin/python3"]
    assert all("uv" not in x for x in tried)
    hint = mjcheck.install_hint(tried, platform="darwin", home="/Users/alice", module="mujoco")
    assert '"/opt/homebrew/bin/python3" -m pip install mujoco' in hint
    assert "uv" not in hint


@pytest.mark.real_mujoco
def test_real_mujoco_found_via_offline_uv_when_candidates_have_none(monkeypatch):
    pytest.importorskip("mujoco", reason="没装 mujoco（MJ=1 才跑真实 MuJoCo 的测试）")
    if shutil.which("uv") is None:
        pytest.skip("uv is not installed on this machine")
    monkeypatch.delenv("FURDF_MUJOCO_PYTHON", raising=False)
    monkeypatch.setattr(sys, "executable", "/nonexistent/bundled/python")
    tried: list[str] = []
    py = mjcheck.find_python(
        exists=lambda _p: False,
        which=lambda name: shutil.which("uv") if name == "uv" else None,
        registered=lambda: [],
        tried=tried,
    )
    assert py is not None, "expected offline uv cache to find mujoco on this machine"
    assert len(py) > 1 and "run" in py and "--offline" in py and "mujoco" in py
    assert tried == ["/nonexistent/bundled/python"]
    proc = subprocess.run([*py, "-c", "import mujoco; print(mujoco.__version__)"], capture_output=True, text=True, encoding="utf-8", check=False)
    assert proc.returncode == 0, proc.stderr
    assert proc.stdout.strip()


@pytest.mark.real_coacd
def test_real_coacd_found_via_offline_uv_when_candidates_empty(monkeypatch):
    pytest.importorskip("coacd", reason="没装 coacd（COACD=1 才跑真实 CoACD 的测试）")
    if shutil.which("uv") is None:
        pytest.skip("uv is not installed on this machine")
    monkeypatch.delenv("FURDF_COACD_PYTHON", raising=False)
    monkeypatch.setattr(mjcheck, "candidates", lambda *_a, **_kw: [])
    found = decomp.find_coacd()
    assert found is not None, "expected offline uv cache to find coacd on this machine"
    py, version = found
    assert len(py) > 1 and "run" in py and "--offline" in py and "coacd" in py
    assert version and version != "unknown"


def _env_without_pythonpath() -> dict[str, str]:
    env = dict(os.environ)
    env.pop("PYTHONPATH", None)
    return env


def test_furdf_cli_wrapper_help_and_materials_without_pythonpath(tmp_path):
    assert CLI_SCRIPT.is_file()
    if sys.platform != "win32":
        assert os.access(CLI_SCRIPT, os.X_OK), "furdf-cli must have executable bit set"
    clean_env = _env_without_pythonpath()

    # 1. ./furdf-cli --help works outside repo root without PYTHONPATH
    cmd_prefix = [sys.executable, str(CLI_SCRIPT)] if sys.platform == "win32" else [str(CLI_SCRIPT)]
    r_help = subprocess.run(
        [*cmd_prefix, "--help"],
        cwd=tmp_path,
        env=clean_env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    assert r_help.returncode == 0, r_help.stdout + r_help.stderr
    assert "--config" in r_help.stdout or "furdf" in r_help.stdout

    # 2. ./furdf-cli materials --work <tmp_work> generates filling materials without PYTHONPATH
    work = tmp_path / "work_cli"
    library.write_work("arm3", work)
    for name in ("structure.txt", "prompt.md", "furdf_format.md", "config_template.toml"):
        (work / name).unlink(missing_ok=True)
    r_mat = subprocess.run(
        [*cmd_prefix, "materials", "--work", str(work)],
        cwd=tmp_path,
        env=clean_env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    assert r_mat.returncode == 0, r_mat.stdout + r_mat.stderr
    for name in ("structure.txt", "prompt.md", "furdf_format.md", "config_template.toml"):
        assert (work / name).is_file(), f"expected {name} to be generated"


def test_python_furdf_directory_entrypoint_without_pythonpath(tmp_path):
    assert (TOOL_DIR / "__main__.py").is_file()
    clean_env = _env_without_pythonpath()

    # 1. python3 Furdf --help from outside repo root without PYTHONPATH
    r_help = subprocess.run(
        [sys.executable, str(TOOL_DIR), "--help"],
        cwd=tmp_path,
        env=clean_env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    assert r_help.returncode == 0, r_help.stdout + r_help.stderr
    assert "--config" in r_help.stdout or "furdf" in r_help.stdout

    # 2. Standalone copied Furdf/ directory also works with `python3 -I <copied_Furdf> materials --work ...`
    copied_tool = tmp_path / "isolated" / "Furdf"
    shutil.copytree(TOOL_DIR, copied_tool, ignore=shutil.ignore_patterns("__pycache__"))
    work = tmp_path / "work_dir_entry"
    library.write_work("arm3", work)
    r_mat = subprocess.run(
        [sys.executable, "-I", str(copied_tool), "materials", "--work", str(work)],
        cwd=tmp_path,
        env=clean_env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        errors="replace",
        check=False,
    )
    assert r_mat.returncode == 0, r_mat.stdout + r_mat.stderr
    for name in ("structure.txt", "prompt.md", "furdf_format.md", "config_template.toml"):
        assert (work / name).is_file(), f"expected {name} to be generated"


def test_wrappers_hygiene_and_bat_contract():
    assert BAT_SCRIPT.is_file()
    bat_text = BAT_SCRIPT.read_text(encoding="utf-8")
    assert "@echo off" in bat_text
    assert 'py -3 "%~dp0furdf-cli" %*' in bat_text
    assert 'python "%~dp0furdf-cli" %*' in bat_text
    assert "exit /b %ERRORLEVEL%" in bat_text

    for path in (CLI_SCRIPT, BAT_SCRIPT, TOOL_DIR / "__main__.py"):
        raw = path.read_bytes()
        assert b"\r" not in raw, f"{path.name} should use LF line endings"
        text = raw.decode("utf-8")
        assert text.endswith("\n") and not text.endswith("\n\n")
        assert all(line == line.rstrip(" \t") for line in text.splitlines())
        assert private_words(text) == []
        assert sensor_words(text) == []

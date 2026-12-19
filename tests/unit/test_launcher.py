import json, os, subprocess, sys, shutil
from pathlib import Path, PurePosixPath, PureWindowsPath
import pytest
from furdf.core import launcher


def touch(p: Path) -> Path:
    p.parent.mkdir(parents=True, exist_ok=True); p.write_bytes(b""); p.chmod(0o755); return p


def test_find_blender_order_and_searched_list(tmp_path, monkeypatch):
    cfg, env, dflt, onpath = (touch(tmp_path / n / "blender") for n in ("cfg", "env", "dflt", "path"))
    monkeypatch.setattr(launcher, "_default_candidates", lambda *a: [dflt])
    monkeypatch.setattr(launcher.shutil, "which", lambda name: str(onpath))
    monkeypatch.setenv("FURDF_BLENDER", str(env))
    assert launcher.find_blender(str(cfg)) == (cfg, [])
    gone = str(tmp_path / "没有" / "blender")
    assert launcher.find_blender(gone) == (env, [gone])
    monkeypatch.delenv("FURDF_BLENDER")
    assert launcher.find_blender("") == (dflt, [])
    dflt.unlink()
    assert launcher.find_blender(None) == (onpath, [str(dflt)])
    monkeypatch.setattr(launcher.shutil, "which", lambda name: None)
    assert launcher.find_blender(None) == (None, [str(dflt), "PATH: blender"])


def make(tmp_path, found, configured=""):
    work = tmp_path / "工作 目录"; tool = tmp_path / "工具" / "Furdf"; work.mkdir(); tool.mkdir(parents=True)
    (work / "robot.toml").write_text(f'[robot]\nblender = "{configured}"\n', encoding="utf-8")
    launcher.write_rerun_files(work, tool, work / "robot.toml", found)
    return work, tool


def boot(work, *args):
    env = {**os.environ, "PYTHONIOENCODING": "utf-8"}
    return subprocess.run([sys.executable, str(work / "cache" / "rerun_boot.py"), "--", *args], capture_output=True,
                          text=True, encoding="utf-8", env=env)


def test_rerun_scripts_are_ascii_and_portable(tmp_path):              # Review Focus 3
    blender = tmp_path / "软件" / "Blender 5.2" / "blender.exe"
    work, tool = make(tmp_path, blender, configured=blender.as_posix())
    bat = (work / "rerun.bat").read_bytes(); cmd = (work / "rerun.command").read_bytes()
    for raw in (bat, cmd):
        raw.decode("ascii")                                            # 配置里的和找到的中文 Blender 路径都没写进去
        assert b"FURDF_BLENDER" in raw and str(tmp_path).encode() not in raw       # 也没有写工作文件夹和工具文件夹
    assert bat.count(b"\r\n") == bat.count(b"\n") >= 18 and b"\r" not in cmd
    for piece in (b"%~dp0", b"cache\\rerun_boot.py", b"-- %*", b"pause", b"Blender Foundation\\Blender *", b"where blender"):
        assert piece in bat, piece
    assert cmd.startswith(b"#!/bin/sh\n") and b'"$DIR/cache/rerun_boot.py" -- "$@"' in cmd and os.access(work / "rerun.command", os.X_OK)
    assert json.loads((work / "cache" / "rerun.json").read_text(encoding="utf-8")) == {"tool_dir": tool.as_posix(), "config": "robot.toml", "blender": blender.as_posix()}
    assert "软件" in (work / "cache" / "rerun.json").read_text(encoding="utf-8")              # 中文原样存，不转义


def test_rerun_order_matches_find_blender(tmp_path):
    cfg, found = Path("/opt/cfg/blender"), Path("/opt/found/blender")     # 写进脚本的是本机写法：Windows 上是 \opt\cfg\blender
    work, _ = make(tmp_path, found, configured=cfg.as_posix())
    for name, dflt, path in (("rerun.command", b"/Applications/Blender.app", b"command -v blender"),
                             ("rerun.bat", b"Blender Foundation\\Blender *", b"where blender")):
        raw = (work / name).read_bytes()
        at = [raw.index(p) for p in (b'"%s"' % str(cfg).encode(), b"FURDF_BLENDER", b'"%s"' % str(found).encode(), dflt, path)]
        assert at == sorted(at), name                                  # ASCII 路径烘进去了，顺序和 find_blender 一致


def test_status_round_trip_and_defaults(tmp_path):
    assert launcher.read_status(tmp_path) is None
    launcher.write_status(tmp_path, step="mesh", done=2, total=8, message="减面 120/447", heartbeat=100.0)
    assert launcher.read_status(tmp_path) == {"pid": os.getpid(), "state": "running", "step": "mesh", "done": 2, "total": 8,
                                              "message": "减面 120/447", "heartbeat": 100.0, "summary": None, "error": None}
    launcher.write_status(tmp_path, message="x"); st = launcher.read_status(tmp_path)
    assert (st["step"], st["done"], st["message"]) == ("mesh", 2, "x")                  # 合并写：没给的字段不动
    launcher.reset_status(tmp_path, message="新的一轮"); st = launcher.read_status(tmp_path)
    assert (st["step"], st["done"], st["summary"], st["message"]) == ("", 0, None, "新的一轮")
    assert "新的一轮" in (tmp_path / "status.json").read_text(encoding="utf-8")       # 中文不转义
    (tmp_path / "status.json").write_text('{"pid": 1, "sta', encoding="utf-8")
    assert launcher.read_status(tmp_path) is None
    with pytest.raises(TypeError):
        launcher.write_status(tmp_path, stat="x")


TAIL = "Applications/Blender.app/Contents/MacOS/Blender"


@pytest.mark.parametrize("platform", ["win32", "darwin", "linux"])
def test_default_candidates(tmp_path, platform):
    env = {}
    if platform == "win32":
        env = {"ProgramFiles": str(tmp_path)}
        for v in ("4.2", "5.2", "4.10", "3.6"):
            touch(tmp_path / "Blender Foundation" / f"Blender {v}" / "blender.exe")
        want = [tmp_path / "Blender Foundation" / f"Blender {v}" / "blender.exe" for v in ("5.2", "4.10", "4.2", "3.6")]
    elif platform == "darwin":
        want = [Path("/") / TAIL, tmp_path / TAIL]
    else:
        want = []
    assert launcher._default_candidates(platform, env, tmp_path) == want


def test_mac_app_bundle_is_accepted(tmp_path, monkeypatch):
    monkeypatch.delenv("FURDF_BLENDER", raising=False)
    exe = touch(tmp_path / "Blender.app" / "Contents" / "MacOS" / "Blender")
    assert launcher.find_blender(str(tmp_path / "Blender.app")) == (exe, [])


def test_rel_or_abs_and_empty_fields(tmp_path):
    assert launcher._rel_or_abs(PureWindowsPath(r"C:\机器人\工作 1\Furdf"), PureWindowsPath(r"C:\机器人\工作 1")) == "Furdf"
    assert launcher._rel_or_abs(PureWindowsPath(r"D:\tools\Furdf"), PureWindowsPath(r"C:\机器人\工作 1")) == "D:/tools/Furdf"
    assert launcher._rel_or_abs(PurePosixPath("/home/u/w/a/robot.toml"), PurePosixPath("/home/u/w")) == "a/robot.toml"
    launcher.write_rerun_files(tmp_path, tmp_path / "Furdf", None, None)
    assert json.loads((tmp_path / "cache" / "rerun.json").read_text(encoding="utf-8")) == {"tool_dir": "Furdf", "config": None, "blender": None}


def test_boot_script_hands_over_to_blender_main(tmp_path):
    work, tool = make(tmp_path, None)
    (tool / "blender_main.py").write_text('import json, sys\nfrom pathlib import Path\n'
                                          'json.dump(sys.argv[1:], open(Path(__file__).with_name("argv.json"), "w"))\n', encoding="utf-8")
    r = boot(work, "check")
    assert r.returncode == 0, r.stdout + r.stderr
    argv = json.loads((tool / "argv.json").read_text(encoding="utf-8"))
    assert argv[:3] == ["--", "check", "--work"] and Path(argv[3]).resolve() == work.resolve()
    r = boot(work, "build", "--config", "x.toml")
    assert r.returncode == 0, r.stdout + r.stderr
    assert json.loads((tool / "argv.json").read_text(encoding="utf-8")) == ["--", "build", "--config", "x.toml"]


def test_boot_script_falls_back_to_cli_and_reports_missing_tool(tmp_path):
    work, tool = make(tmp_path, None)
    (tool / "furdf" / "core").mkdir(parents=True)
    (tool / "furdf" / "__init__.py").write_text("", encoding="utf-8")
    (tool / "furdf" / "core" / "__init__.py").write_text("", encoding="utf-8")
    (tool / "furdf" / "core" / "cli.py").write_text('def main(argv):\n    print("CLI", argv[:2])\n    return 3\n', encoding="utf-8")
    r = boot(work, "check")
    assert r.returncode == 3 and "CLI ['check', '--work']" in r.stdout, r.stdout + r.stderr
    shutil.rmtree(tool)
    r = boot(work, "check")
    assert r.returncode == 2 and "找不到工具文件夹" in r.stdout + r.stderr


def test_start_blender_command_and_detach(tmp_path, monkeypatch):
    seen = []

    class Proc:
        pid = 4321

    monkeypatch.setattr(launcher.subprocess, "Popen", lambda *a, **k: seen.append((a, k)) or Proc())
    work = tmp_path / "工作"
    assert launcher.start_blender(Path("/b/blender"), Path("/t/Furdf"), work, ["build", "--config", "r.toml"]) == 4321
    (args, kwargs), = seen
    assert args[0] == [str(Path("/b/blender")), "-b", "--factory-startup", "-P", str(Path("/t/Furdf") / "blender_main.py"),
                       "--", "build", "--config", "r.toml"]
    assert kwargs["cwd"] == work and kwargs["stdin"] is subprocess.DEVNULL and kwargs["stderr"] is subprocess.STDOUT
    assert kwargs["stdout"].name == str(work / "cache" / "build" / "blender.log")
    assert all(kwargs[k] == v for k, v in launcher._popen_kwargs(sys.platform).items())
    assert launcher._popen_kwargs("win32") == {"creationflags": 0x208}
    assert launcher._popen_kwargs("darwin") == launcher._popen_kwargs("linux") == {"start_new_session": True}
    kwargs["stdout"].close()


def test_is_alive_boundaries():
    st = {"state": "running", "heartbeat": 100.0}
    assert launcher.is_alive(st, 130.0) is True
    assert launcher.is_alive(st, 130.001) is False
    assert launcher.is_alive({**st, "state": "ok"}, 100.0) is False
    assert launcher.is_alive(None, 100.0) is False
    assert launcher.is_alive(st, 105.0, timeout_s=4.0) is False


def test_write_status_survives_a_locked_file(tmp_path, monkeypatch):
    real, calls = os.replace, []

    def flaky(a, b):
        calls.append(1)
        if len(calls) <= 2:
            raise PermissionError("locked")
        return real(a, b)

    monkeypatch.setattr(launcher.os, "replace", flaky)
    monkeypatch.setattr(launcher.time, "sleep", lambda s: None)
    launcher.write_status(tmp_path, message="x")
    assert launcher.read_status(tmp_path)["message"] == "x" and len(calls) == 3
    def always(a, b):
        raise PermissionError("locked")
    monkeypatch.setattr(launcher.os, "replace", always)
    assert launcher.write_status(tmp_path, message="y") is None
    assert launcher.read_status(tmp_path)["message"] == "x"

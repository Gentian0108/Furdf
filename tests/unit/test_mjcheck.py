import dataclasses
import json
import os
import re
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest
from fakes.scenes import extra, library
from furdf.core import cli, decomp, mjcf, mjcheck, model, pipeline
from furdf.core.diag import Diagnostics
from furdf.core.model import Inertial, MeshRef
from furdf.core.vec import mat4_identity
from helpers.build import cube_dae, model_of

TOOL = Path(__file__).resolve().parents[2] / "Furdf"
REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("底盘:1",), True)
PY = ["/fake/python3"]


def mix(tmp_path, zero=None):
    """mj_mix 模型，base_link 和 wheel_link 带网格（DAE 写进 tmp_path/out/meshes）；zero = {关节名: zero_offset}。"""
    b, text = extra._mj_mix()
    m, d = model_of(tmp_path, b.build(), text)
    assert m is not None, d.format_text()
    for n in ("base_link", "wheel_link"):
        m.plan.meshes[n] = [REF]
        cube_dae(tmp_path / "out" / "meshes" / f"{n}.dae", center=(3.0, 4.0, 5.0), size=10.0, solid=True)
    for name, v in (zero or {}).items():
        i = next(k for k, j in enumerate(m.joints) if j.name == name)
        m.joints[i] = dataclasses.replace(m.joints[i], zero_offset=v)
    return m


def fake_run(result=None, *, rc=0, stderr="", raises=None):
    calls = []

    def run(cmd, **kw):
        calls.append((cmd, kw))
        if raises is not None:
            raise raises
        if result is not None:
            Path(cmd[-1]).write_text(json.dumps(result), encoding="utf-8")
        return SimpleNamespace(returncode=rc, stdout="", stderr=stderr)
    run.calls = calls
    return run


def check(tmp_path, m, run, find=lambda tried=None, tick=None: PY, **kw):
    d = Diagnostics()
    data = mjcheck.run_check(m, tmp_path / "out", tmp_path / "build", d, find=find, run=run, **kw)
    return data, d


OK = {"status": "ok", "mujoco_version": "9.9.9", "messages": [], "box_diffs_mm": {"base_link": 0.0, "wheel_link": 0.001},
      "principal_inertia": {"base_link": [1.0, 2.0, 3.0]}}


def on_disk(tmp_path):
    return json.loads((tmp_path / "build" / "mujoco_check.json").read_text(encoding="utf-8"))


def test_no_mujoco_is_i901_and_build_ok(tmp_path):
    m = mix(tmp_path)
    run = fake_run(raises=AssertionError("没有 mujoco 时不该起子进程"))
    data, d = check(tmp_path, m, run, find=lambda tried=None, tick=None: None)
    assert data["status"] == "skipped" and data["python"] is None and data["mujoco_version"] is None
    assert d.codes() == ["I901"] and "pip install mujoco" in d.items[0].message and run.calls == []
    assert data["format"] == "furdf.mujoco_check" and data["version"] == 1 and on_disk(tmp_path) == data
    assert [x["code"] for x in data["diagnostics"]] == ["I901"]
    assert mjcheck.mujoco_diagnostics(data).codes() == ["I901"]               # 报告在步骤被跳过时从 json 重新算


def test_ok_result_is_kept_and_diagnostics_empty(tmp_path):
    m = mix(tmp_path)
    run = fake_run(OK)
    data, d = check(tmp_path, m, run)
    assert d.codes() == [] and data["status"] == "ok" and data["python"] == PY and data["mujoco_version"] == "9.9.9"
    assert data["box_diffs_mm"] == OK["box_diffs_mm"] and data["principal_inertia"] == OK["principal_inertia"] and data["diagnostics"] == []
    (cmd, kw), = run.calls
    assert cmd[:1] == PY and cmd[1] == str(tmp_path / "build" / "mujoco_probe.py") and Path(cmd[1]).is_file()
    assert "-I" not in cmd and "-s" not in cmd                                   # 不能藏掉用户 pip install --user 装的 mujoco
    assert kw["cwd"] == tmp_path / "out" and kw["timeout"] == 120.0 and kw["platform"] == sys.platform


def test_probe_args_use_cad_pose_not_qpos0(tmp_path):
    m = mix(tmp_path, zero={"shoulder_joint": 0.5, "slide_joint": 12.0, "wheel_joint": 0.25})
    run = fake_run(OK)
    check(tmp_path, m, run)
    args = json.loads(Path(run.calls[0][0][-2]).read_text(encoding="utf-8"))
    assert args["scene"] == "scene.xml" and args["seconds"] == 2.0
    q = args["qpos"]
    assert q["shoulder_joint"] == 0.5 and q["wheel_joint"] == 0.25 and q["slide_joint"] == pytest.approx(0.012)   # 滑动关节毫米换米，转动不变
    assert "tool_joint" not in q and "marker_joint" not in q and "mimic_ss_joint" in q                          # fixed 不进；mimic 从动关节也取自己的零位
    c = args["ctrl"]
    assert c["shoulder_joint"] == 0.5 and c["slide_joint"] == pytest.approx(0.012) and c["wheel_joint"] == 0.0    # 位置执行器取 CAD 值，速度执行器取 0
    assert "mimic_ss_joint" not in c
    assert args["boxes"] == mjcf.link_boxes(m, tmp_path / "out") and set(args["boxes"]) == {"base_link", "wheel_link"}
    assert args["free_base"] is False and args["floor_z"] == mjcf.floor_height_m(m, args["boxes"])[0]


def test_probe_crash_or_timeout_is_warning(tmp_path):
    m = mix(tmp_path)
    trace = "\n".join(f"line {i}" for i in range(30))
    data, d = check(tmp_path, m, fake_run(rc=1, stderr=trace))
    assert data["status"] == "crashed" and d.codes() == ["W903"] and not d.has_errors
    msg = d.items[0].message
    assert "line 29" in msg and "line 10" in msg and "line 9\n" not in msg + "\n"           # 只附末尾 20 行
    t = subprocess.TimeoutExpired(PY, 120.0, stderr=b"last words\n")
    data, d = check(tmp_path, m, fake_run(raises=t))
    assert data["status"] == "crashed" and d.codes() == ["W903"] and "超时" in d.items[0].message and "last words" in d.items[0].message
    data, d = check(tmp_path, m, fake_run(rc=0))                                          # 正常退出却没写结果
    assert data["status"] == "crashed" and d.codes() == ["W903"]
    data, d = check(tmp_path, m, fake_run(raises=FileNotFoundError("gone")))              # 解释器在两次之间没了
    assert data["status"] == "crashed" and d.codes() == ["W903"]
    assert on_disk(tmp_path)["status"] == "crashed" and mjcheck.mujoco_diagnostics(on_disk(tmp_path)).codes() == ["W903"]


def test_compile_error_is_e902_with_message(tmp_path):
    m = mix(tmp_path)
    data, d = check(tmp_path, m, fake_run({"status": "compile_error", "mujoco_version": "9.9.9", "messages": ["Error: mesh volume is too small"]}))
    assert data["status"] == "compile_error" and d.codes() == ["E902"] and d.has_errors
    assert "mesh volume is too small" in d.items[0].message and "scene.xml" in d.items[0].message
    assert [x["code"] for x in on_disk(tmp_path)["diagnostics"]] == ["E902"]


def test_unstable_is_w903(tmp_path):
    m = mix(tmp_path)
    data, d = check(tmp_path, m, fake_run({**OK, "status": "unstable", "messages": ["出现 NaN", "link wheel_link 线速度 12.5 m/s"]}))
    assert data["status"] == "unstable" and d.codes() == ["W903"] and not d.has_errors
    assert "不稳定" in d.items[0].message and "出现 NaN" in d.items[0].message and "12.5" in d.items[0].message


def test_box_diff_over_tol_is_e901(tmp_path):
    m = mix(tmp_path)
    data, d = check(tmp_path, m, fake_run({**OK, "box_diffs_mm": {"base_link": 0.02, "wheel_link": 0.01, "tool_link": 0.0}}))
    assert d.codes() == ["E901"] and data["status"] == "ok"                              # 恰好等于 0.01 不算超
    assert d.items[0].message == "MJCF 里 base_link 的网格位置和 URDF 差 0.02 mm"
    assert mjcheck.mujoco_diagnostics(data).codes() == ["E901"]


@pytest.mark.real_mujoco                                # 不套 conftest 的「默认找不到 mujoco」
def test_find_python_order_and_flags():
    seen = []

    def run(cmd, **kw):
        seen.append(cmd)
        return SimpleNamespace(returncode=0 if cmd[0] == "/b/python3" else 1)
    which = {"python3": "/b/python3", "python": "/c/python"}.get
    assert mjcheck.find_python(which=which, run=run, platform="linux") == ["/b/python3"]
    assert seen == [[sys.executable, "-c", "import mujoco"], ["/b/python3", "-c", "import mujoco"]]
    assert mjcheck.find_python(which={}.get, run=lambda c, **k: SimpleNamespace(returncode=1), platform="linux") is None
    assert mjcheck.find_python(which={"python3": sys.executable}.get, run=lambda c, **k: SimpleNamespace(returncode=1), platform="linux") is None
    for exc in (OSError("no"), subprocess.TimeoutExpired("x", 1)):
        def boom(c, _e=exc, **k):
            raise _e
        assert mjcheck.find_python(which={"python3": "/b/python3"}.get, run=boom, platform="linux") is None



def test_sim_load_is_kept_and_its_messages_make_w903(tmp_path):
    m = mix(tmp_path)
    load = {"seconds": 2.0, "max_linear_mps": 0.001, "max_angular_rps": 0.01, "root_start_z_m": 0.1, "root_z_m": 0.1, "root_speed_mps": 0.0}
    data, d = check(tmp_path, m, fake_run({**OK, "sim": {"seconds": 2.0}, "sim_load": load}))
    assert data["sim_load"] == load and data["sim"] == {"seconds": 2.0} and d.codes() == []
    bad = {**OK, "status": "unstable", "messages": ["从加载状态（关节全 0）起跑：shoulder_link 末尾速度太大：线速度 30 m/s、角速度 2 rad/s"], "sim_load": load}
    data, d = check(tmp_path, m, fake_run(bad))
    assert d.codes() == ["W903"] and not d.has_errors and "从加载状态" in d.items[0].message
    data, d = check(tmp_path, m, fake_run(OK))                                           # 旧结果没有 sim_load：照常
    assert data["sim_load"] == {} and d.codes() == []


def test_probe_source_has_two_runs_from_both_starts():
    src = mjcheck.PROBE_SRC
    assert '"sim_load"' in src and "从加载状态（关节全 0）起跑：" in src and src.count("mj_resetData") >= 2
    assert src.index("def simulate") < src.index("mj_resetData")


# ---- I2：用 Popen 轮询，长时间运行时周期性 tick ----

class FakePopen:
    """communicate(timeout) 先超时 n 次（每次让假时钟走 timeout 秒），再返回；kill 之后 communicate() 立刻返回。"""
    instances = []

    def __init__(self, cmd, polls=3, rc=0, out="", err="", clock=None, **kw):
        self.cmd, self.kw, self.polls, self.returncode, self.out, self.err, self.clock, self.killed = cmd, kw, polls, None, out, err, clock, False
        self.rc = rc
        FakePopen.instances.append(self)

    def communicate(self, timeout=None):
        if self.killed:
            self.returncode = -9
            return self.out, self.err
        if self.polls > 0:
            self.polls -= 1
            self.clock[0] += timeout
            raise subprocess.TimeoutExpired(self.cmd, timeout, output=self.out, stderr=self.err)
        self.returncode = self.rc
        return self.out, self.err

    def kill(self):
        self.killed = True


def polled(clock, polls=3, rc=0, err="", **kw):
    FakePopen.instances = []
    popen = lambda cmd, **k: FakePopen(cmd, polls=polls, rc=rc, err=err, clock=clock, **k)    # noqa: E731
    return mjcheck._run_polled(["py", "x"], popen=popen, clock=lambda: clock[0], **kw)


def test_run_polled_ticks_while_waiting():
    clock, ticks = [100.0], []
    r = polled(clock, polls=12, timeout=60, tick=lambda: ticks.append(clock[0]), platform="linux")
    assert r.returncode == 0 and len(ticks) >= 5 and all(b - a <= 5.0 for a, b in zip(ticks, ticks[1:]))     # 12 次轮询、每次 1 秒：至少每 5 秒一次
    assert "creationflags" not in FakePopen.instances[0].kw


def test_run_polled_timeout_kills_and_keeps_stderr_tail():
    clock = [0.0]
    with pytest.raises(subprocess.TimeoutExpired) as e:
        polled(clock, polls=10 ** 6, err="last words\n", timeout=7.5, platform="linux")
    assert FakePopen.instances[0].killed and "last words" in e.value.stderr and 7.5 <= clock[0] < 9.0


def test_timeout_still_takes_the_w903_timeout_path(tmp_path):
    m = mix(tmp_path)
    clock = [0.0]

    def run(cmd, **kw):
        return polled(clock, polls=10 ** 6, err="stuck\n", **{k: v for k, v in kw.items() if k in ("timeout", "tick", "platform", "cwd")})
    data, d = check(tmp_path, m, run, timeout_s=3.0)
    assert data["status"] == "crashed" and d.codes() == ["W903"] and "超时（3 秒）" in d.items[0].message and "stuck" in d.items[0].message


def test_run_check_passes_tick_to_the_runner_and_find(tmp_path):
    m = mix(tmp_path)
    seen = []
    run = fake_run(OK)
    mjcheck.run_check(m, tmp_path / "out", tmp_path / "build", Diagnostics(), find=lambda tried=None, tick=None: seen.append(tick) or PY, run=run,
                      tick=lambda: None)
    assert run.calls[0][1]["tick"] is not None and seen[0] is not None


# ---- I3：解释器的候选和 I901 的提示 ----

def which_of(table):
    return table.get


def found(table, ok, **kw):
    tried = []
    seen = []

    def run(cmd, **k):
        seen.append(cmd[0])
        return SimpleNamespace(returncode=0 if cmd[0] in ok else 1)
    py = mjcheck.find_python(which=which_of(table), run=run, tried=tried, **kw)
    return py, tried, seen


@pytest.mark.real_mujoco
def test_candidates_on_darwin_add_homebrew_and_skip_stub_without_clt(tmp_path, monkeypatch):
    monkeypatch.setattr(sys, "executable", "/Applications/Blender.app/python3.13")    # 跑测试的 Python 自己可能就是 /usr/bin/python3（Linux 上）
    exists = {"/opt/homebrew/bin/python3", "/usr/local/bin/python3"}.__contains__
    table = {"python3": "/usr/bin/python3", "python": None}
    py, tried, seen = found(table, ok={"/opt/homebrew/bin/python3"}, platform="darwin", xcode=lambda: False, exists=exists)
    assert py == ["/opt/homebrew/bin/python3"] and "/usr/bin/python3" not in seen and "/usr/bin/python3" not in tried
    assert tried == [sys.executable, "/opt/homebrew/bin/python3"]                    # 找到了就不再往后试
    py, tried, seen = found(table, ok=set(), platform="darwin", xcode=lambda: False, exists=exists)
    assert py is None and tried == [sys.executable, "/opt/homebrew/bin/python3", "/usr/local/bin/python3"]
    py, tried, seen = found(table, ok={"/usr/bin/python3"}, platform="darwin", xcode=lambda: True, exists=exists)       # 装了命令行工具：桩可以用
    assert py == ["/usr/bin/python3"] and tried[:2] == [sys.executable, "/usr/bin/python3"]


@pytest.mark.real_mujoco
def test_candidates_dedupe_by_resolved_path_and_other_platforms_skip_homebrew(tmp_path):
    real = tmp_path / "real" / "python3"
    real.parent.mkdir()
    real.write_text("")
    link = tmp_path / "bin" / "python3"
    link.parent.mkdir()
    try:
        link.symlink_to(real)
    except OSError:
        pytest.skip("不能建符号链接")
    py, tried, seen = found({"python3": str(link), "python": str(real)}, ok=set(), platform="linux", exists=lambda p: True)
    assert tried == [sys.executable, str(link)] and py is None               # python 和 python3 指向同一个文件：只试一次
    assert "/opt/homebrew/bin/python3" not in tried


@pytest.mark.real_mujoco
def test_a_venv_does_not_hide_the_python_it_was_made_from(tmp_path):
    """venv 里的 python3 是指向母体的符号链接：文件相同，装的包不同，两个都要试。"""
    real, venv = tmp_path / "opt" / "python3", tmp_path / "venv"
    real.parent.mkdir()
    real.write_text("")
    (venv / "bin").mkdir(parents=True)
    (venv / "pyvenv.cfg").write_text("")
    in_venv = [str(venv / "bin" / n) for n in ("python3", "python")]
    try:
        for x in in_venv:
            Path(x).symlink_to(real)
    except OSError:
        pytest.skip("不能建符号链接")
    py, tried, _ = found({"python3": in_venv[0], "python": str(real)}, ok={str(real)}, platform="linux")
    assert py == [str(real)] and tried == [sys.executable, in_venv[0], str(real)]
    _, tried, _ = found({"python3": in_venv[0], "python": in_venv[1]}, ok=set(), platform="linux")
    assert tried == [sys.executable, in_venv[0]]                             # 同一个 venv 里的两个名字：只试一次


def test_i901_hint_lists_tried_and_exact_command(tmp_path):
    m = mix(tmp_path)

    def find(tried=None, tick=None):
        tried += [sys.executable, "/opt/homebrew/bin/python3"]
        return None
    data, d = check(tmp_path, m, fake_run(raises=AssertionError("x")), find=find)
    assert data["status"] == "skipped" and data["tried"] == [sys.executable, "/opt/homebrew/bin/python3"]
    it = d.items[0]
    assert it.code == "I901" and it.message == mjcheck.I901_MESSAGE
    assert "/opt/homebrew/bin/python3" in it.hint and '"/opt/homebrew/bin/python3" -m pip install mujoco' in it.hint and "--user" not in it.hint
    assert mjcheck.tilde(sys.executable) in it.hint
    assert on_disk(tmp_path)["tried"] == data["tried"]
    assert mjcheck.mujoco_diagnostics(data).items[0].hint == it.hint
    none = mjcheck.mujoco_diagnostics({"status": "skipped"}).items[0]                   # 旧 json 没有 tried：命令用 sys.executable
    assert os.path.basename(sys.executable) in none.hint and "-m pip install mujoco" in none.hint and "--user" not in none.hint


def test_i901_hint_hides_home(tmp_path):
    home = str(Path.home())
    it = mjcheck.mujoco_diagnostics({"status": "skipped", "tried": [home + "/miniconda3/bin/python3"]}).items[0]
    assert home not in it.hint and "~/miniconda3/bin/python3" in it.hint


# ---- I4：Windows ----

def test_windows_flags_cwd_and_relative_scene(tmp_path):
    m = mix(tmp_path)
    run = fake_run(OK)
    mjcheck.run_check(m, tmp_path / "out", tmp_path / "build", Diagnostics(), find=lambda tried=None, tick=None: PY, run=run, platform="win32")
    (cmd, kw), = run.calls
    assert kw["platform"] == "win32" and kw["cwd"] == tmp_path / "out"
    args = json.loads(Path(cmd[-2]).read_text(encoding="utf-8"))
    assert args["scene"] == "scene.xml"
    clock = [0.0]
    polled(clock, polls=1, timeout=10, platform="win32")
    assert FakePopen.instances[0].kw["creationflags"] == getattr(subprocess, "CREATE_NO_WINDOW", 0x08000000)
    polled(clock, polls=1, timeout=10, platform="darwin")
    assert "creationflags" not in FakePopen.instances[0].kw


@pytest.mark.real_mujoco
def test_find_python_probe_and_xcode_use_windows_flags_too():
    kws = []

    def run(cmd, **k):
        kws.append(k)
        return SimpleNamespace(returncode=1)
    mjcheck.find_python(which={"python3": "/b/python3"}.get, run=run, platform="win32")
    assert kws and all(k["platform"] == "win32" for k in kws)


def test_probe_source_is_valid_python_and_only_string():
    compile(mjcheck.PROBE_SRC, "mujoco_probe.py", "exec")
    assert "import mujoco" in mjcheck.PROBE_SRC


# ---------------------------------------------------------------- 步骤

def work(tmp_path, enabled=True):
    cfg = library.write_work("arm3", tmp_path)
    if not enabled:
        cfg.write_text(cfg.read_text(encoding="utf-8") + "\n[mujoco]\nenabled = false\n", encoding="utf-8")
    assert cli.main(["build", "--config", str(cfg)]) == 0
    plan = model.load_plan(tmp_path / "cache" / "build" / "plan.json")
    for n in [n for n, refs in plan.meshes.items() if refs]:
        cube_dae(tmp_path / "meshes" / f"{n}.dae", center=(3.0, 4.0, 5.0 + len(n)), size=10.0, solid=True)
    return cfg


def run_steps(cfg):
    pipeline.reset(); pipeline.register_core_steps()
    log = []
    ctx = pipeline.make_context(cfg, TOOL, False)
    ctx.progress = lambda name, i, n, msg: log.append((name, msg))
    ok = pipeline.run_pipeline(ctx)
    pipeline.reset()
    return ok, ctx, log


def test_step_without_mujoco_builds_and_writes_i901(tmp_path, fake_coacd):
    cfg = work(tmp_path)
    ok, ctx, log = run_steps(cfg)                                     # conftest 默认让 find_python 找不到 mujoco
    assert ok, ctx.diags.format_text()
    assert ("mujoco_check", "完成") in log and "I901" in ctx.diags.codes()
    data = json.loads((tmp_path / "cache" / "build" / "mujoco_check.json").read_text(encoding="utf-8"))
    assert data["status"] == "skipped"
    assert next(tmp_path.glob("*.xml")).is_file() and (tmp_path / "scene.xml").is_file()      # 其余输出都在
    assert pipeline.STEP_ORDER.index("mjcf") < pipeline.STEP_ORDER.index("web_preview") < pipeline.STEP_ORDER.index("mujoco_check")


def test_python_choice_enters_fingerprint(tmp_path, monkeypatch, fake_coacd):
    cfg = work(tmp_path)
    assert run_steps(cfg)[0]
    ok, ctx, log = run_steps(cfg)
    assert ok and ("mujoco_check", "跳过：输入没变") in log                # 没找到 mujoco：再跑一次不重做
    real = mjcheck.run_check
    run = fake_run(OK)
    monkeypatch.setattr(mjcheck, "find_python", lambda *a, **k: PY)       # 装上 mujoco 后：自动重跑
    monkeypatch.setattr(mjcheck, "run_check", lambda *a, **k: real(*a, **{**k, "run": run}))
    ok, ctx, log = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    assert ("mujoco_check", "完成") in log and len(run.calls) == 1 and "I901" not in ctx.diags.codes()
    assert json.loads((tmp_path / "cache" / "build" / "mujoco_check.json").read_text(encoding="utf-8"))["status"] == "ok"
    ok, ctx, log = run_steps(cfg)
    assert ok and ("mujoco_check", "跳过：输入没变") in log and len(run.calls) == 1


def test_step_failure_is_reported_as_error(tmp_path, monkeypatch, fake_coacd):
    cfg = work(tmp_path)
    real = mjcheck.run_check
    run = fake_run({"status": "compile_error", "messages": ["boom"]})
    monkeypatch.setattr(mjcheck, "find_python", lambda *a, **k: PY)
    monkeypatch.setattr(mjcheck, "run_check", lambda *a, **k: real(*a, **{**k, "run": run}))
    ok, ctx, _ = run_steps(cfg)
    assert not ok and "E902" in ctx.diags.codes()
    assert "mujoco_check" not in json.loads((tmp_path / "cache" / "build" / "stamps.json").read_text(encoding="utf-8"))   # 失败的步骤不留旧戳
    assert (tmp_path / "cache" / "build" / "mujoco_check.json").is_file()                                             # 出错也写 json


def test_disabled_removes_stale_check_and_settles(tmp_path, monkeypatch, fake_coacd):
    cfg = work(tmp_path)
    ok, ctx, _ = run_steps(cfg)
    stale = tmp_path / "cache" / "build" / "mujoco_check.json"
    assert ok and stale.is_file()
    cfg.write_text(cfg.read_text(encoding="utf-8") + "\n[mujoco]\nenabled = false\n", encoding="utf-8")

    def boom(*a, **k):
        raise AssertionError("关掉 MuJoCo 输出后不该去找 Python")
    monkeypatch.setattr(mjcheck, "find_python", boom)
    ok, ctx, log = run_steps(cfg)
    assert ok, ctx.diags.format_text()
    assert ("mujoco_check", "完成") in log and not stale.exists() and "I901" not in ctx.diags.codes()
    ok, ctx, log = run_steps(cfg)                                          # 再跑一次：不会因为「缺输出文件」而重跑
    assert ok and ("mujoco_check", "跳过：输入没变") in log and ("mujoco_check", "完成") not in log


def test_disabled_from_the_start_writes_nothing(tmp_path, monkeypatch):
    cfg = work(tmp_path, enabled=False)
    monkeypatch.setattr(mjcheck, "find_python", lambda *a, **k: (_ for _ in ()).throw(AssertionError("不该调用")))
    ok, ctx, _ = run_steps(cfg)
    assert ok and not (tmp_path / "cache" / "build" / "mujoco_check.json").exists()


def _hint_ok(h):
    assert "--user" not in h and "externally-managed-environment" in h and "--break-system-packages" in h and not h.endswith("。")


def test_install_hint_posix_home_with_space():
    h = mjcheck.install_hint([sys.executable, "/Users/alice smith/my envs/bin/python3"], platform="darwin", home="/Users/alice smith")
    assert '"$HOME/my envs/bin/python3" -m pip install mujoco' in h and "在终端里运行" in h and "alice" not in h
    _hint_ok(h)


def test_install_hint_posix_escapes():
    h = mjcheck.install_hint(["/opt/we$ird \\ \"q\"`x`/python3"], platform="linux", home="/home/bob")
    assert r'"/opt/we\$ird \\ \"q\"\`x\`/python3" -m pip install mujoco' in h
    h2 = mjcheck.install_hint(["/home/bob/a$b/python3"], platform="linux", home="/home/bob")
    assert r'"$HOME/a\$b/python3" -m pip' in h2 and "bob" not in h2
    _hint_ok(h)
    _hint_ok(h2)


def test_install_hint_win32_home():
    py = r"C:\Users\Alice\AppData\Local\Programs\Python\Python312\python.exe"
    h = mjcheck.install_hint([sys.executable, py], platform="win32", home=r"C:\Users\Alice")
    assert r'"%USERPROFILE%\AppData\Local\Programs\Python\Python312\python.exe" -m pip install mujoco' in h
    assert "命令提示符" in h and "Alice" not in h and "在终端里运行" not in h
    _hint_ok(h)
    h2 = mjcheck.install_hint([sys.executable, r"c:\users\alice\Python312\python.exe"], platform="win32", home=r"C:\Users\Alice")
    assert r'"%USERPROFILE%\Python312\python.exe" -m pip install mujoco' in h2 and "alice" not in h2.lower()
    _hint_ok(h2)


def test_install_hint_non_home_and_fallback(monkeypatch):
    monkeypatch.setattr(sys, "executable", "/usr/local/fake/bin/python3.12")           # 固定一个假的 POSIX 路径，不依赖本机
    h = mjcheck.install_hint([sys.executable, "/opt/homebrew/bin/python3"], platform="darwin", home="/Users/alice")
    assert '"/opt/homebrew/bin/python3" -m pip install mujoco' in h
    _hint_ok(h)
    n = mjcheck.install_hint(None, platform="linux", home="/nonexistent-home")
    assert '在终端里运行 "/usr/local/fake/bin/python3.12" -m pip install mujoco' in n
    _hint_ok(n)


BLENDER_PY, CLT_PY, BREW_PY = "/Applications/Blender.app/python3.13", "/usr/bin/python3", "/opt/homebrew/bin/python3"


def test_install_hint_puts_the_macos_system_python_last(monkeypatch):
    """从 Fusion 启动时 PATH 里只有 Mac 自带的 /usr/bin/python3：有别的 Python 就不点名它；两个模块（E904、I901）都一样。"""
    monkeypatch.setattr(sys, "executable", BLENDER_PY)
    for module in ("coacd", "mujoco"):
        h = mjcheck.install_hint([BLENDER_PY, CLT_PY, BREW_PY], platform="darwin", home="/Users/alice", module=module)
        assert f'"{BREW_PY}" -m pip install {module}' in h and f'"{CLT_PY}" -m pip' not in h
        assert CLT_PY in h                                       # 试过的清单还是全的
        only = mjcheck.install_hint([BLENDER_PY, CLT_PY], platform="darwin", home="/Users/alice", module=module)
        assert f'"{CLT_PY}" -m pip install {module}' in only     # 只有它时照样点名它
    linux = mjcheck.install_hint([BLENDER_PY, CLT_PY, "/usr/local/bin/python"], platform="linux", home="/home/alice")
    assert f'"{CLT_PY}" -m pip install mujoco' in linux          # Linux 上 /usr/bin/python3 就是平时用的那个


def test_install_hint_prefers_the_python_that_has_coacd(monkeypatch):
    monkeypatch.setattr(sys, "executable", BLENDER_PY)
    tried = [BLENDER_PY, "/opt/conda/bin/python3", CLT_PY, BREW_PY]
    hint = lambda prefer: mjcheck.install_hint(tried, platform="darwin", home="/Users/alice", prefer=prefer)
    assert f'"{BREW_PY}" -m pip install mujoco' in hint(BREW_PY)
    assert f'"{BLENDER_PY}" -m pip install mujoco' in hint(BLENDER_PY)
    assert '"/opt/conda/bin/python3" -m pip install mujoco' in hint(None)
    assert '"/opt/conda/bin/python3" -m pip install mujoco' in hint("/gone/python3")        # 这次没试过的不点名：Furdf 看不到它


def test_i901_names_the_python_that_decompose_used(tmp_path, monkeypatch, fake_coacd):
    """完整走一遍：coacd 在第二个 Python 里，mujoco 哪都没有；诊断和报告都点名第二个。"""
    first, second = "/opt/conda/bin/python3", "/opt/tools/bin/python3"
    monkeypatch.setattr(decomp, "find_coacd", lambda tried=None, tick=None: ([second], fake_coacd.FAKE_VERSION))

    def find(tried=None, tick=None, **kw):
        if tried is not None:
            tried += [first, second]
        return None
    monkeypatch.setattr(mjcheck, "find_python", find)
    ok, ctx, _ = run_steps(work(tmp_path))
    assert ok, ctx.diags.format_text()
    hint = next(i.hint for i in ctx.diags.items if i.code == "I901")
    report = (tmp_path / "report.md").read_text(encoding="utf-8")
    for text in (hint, report):
        assert f'"{second}" -m pip install mujoco' in text and f'"{first}" -m pip' not in text


# ---- Windows：微软商店的占位程序，和没勾「加进 PATH」的 Python ----

STORE3 = "C:\\Users\\Ann\\AppData\\Local\\Microsoft\\WindowsApps\\python3.EXE"
STORE = "C:\\Users\\Ann\\AppData\\Local\\Microsoft\\WindowsApps\\python.EXE"
PY312 = "C:\\Users\\Ann\\AppData\\Local\\Programs\\Python\\Python312\\python.exe"
PY314 = "C:\\Users\\Ann\\AppData\\Local\\Programs\\Python\\Python314\\python.exe"


def win_find(codes, table, registered=()):
    """在假的 Windows 上找 coacd：codes 是 {路径: 退出码或异常}，没写的按 1（有 Python、没装 coacd）。返回 (结果, 试过的, 提示)。"""
    def run(cmd, **kw):
        got = codes.get(cmd[0], 1)
        if isinstance(got, Exception):
            raise got
        return SimpleNamespace(returncode=got)
    tried = []
    py = mjcheck.find_python(which=table.get, run=run, platform="win32", tried=tried, module="coacd", registered=lambda: list(registered))
    return py, tried, mjcheck.install_hint(tried, platform="win32", home="C:\\Users\\Ann", module="coacd")


@pytest.mark.real_mujoco
@pytest.mark.parametrize("stub", [9009, OSError(1920, "系统无法访问此文件")])
def test_windows_store_placeholder_is_never_named(stub):
    """python.org 的安装包默认不加进 PATH：PATH 上的两个都是占位程序，真的 Python 只登记在注册表里。提示要点名真的那个。"""
    py, tried, hint = win_find({STORE3: stub, STORE: stub}, {"python3": STORE3, "python": STORE}, [PY312])
    assert py is None and tried == [sys.executable, PY312]
    assert r'"%USERPROFILE%\AppData\Local\Programs\Python\Python312\python.exe" -m pip install coacd' in hint and "WindowsApps" not in hint
    py, tried, hint = win_find({STORE3: stub, STORE: stub}, {"python3": STORE3, "python": STORE})      # 一个 Python 都没装：只剩 Blender 自带的
    assert py is None and tried == [sys.executable] and "WindowsApps" not in hint


@pytest.mark.real_mujoco
def test_windows_store_python_that_is_really_installed_can_be_named():
    py, tried, hint = win_find({}, {"python3": STORE3})                   # 真的从商店装了 Python：能跑，只是没有 coacd
    assert py is None and tried == [sys.executable, STORE3]
    assert r'"%USERPROFILE%\AppData\Local\Microsoft\WindowsApps\python3.EXE" -m pip install coacd' in hint


@pytest.mark.real_mujoco
def test_windows_finds_coacd_in_a_python_that_is_not_on_path():
    py, tried, _ = win_find({STORE3: 9009, PY312: 0}, {"python3": STORE3}, [PY314, PY312])
    assert py == [PY312] and tried == [sys.executable, PY314, PY312]
    py, tried, _ = win_find({}, {"python": PY312}, [PY314, PY312])        # PATH 上的排在注册表里的前面，同一个只试一次
    assert tried == [sys.executable, PY312, PY314]


@pytest.mark.real_mujoco
@pytest.mark.parametrize("platform", ["darwin", "linux"])
def test_registry_is_only_read_on_windows(platform):
    def registered():
        raise AssertionError("只有 Windows 有注册表")
    run = lambda cmd, **kw: SimpleNamespace(returncode=9009)
    tried = []
    mjcheck.find_python(which={"python3": "/b/python3"}.get, run=run, platform=platform, xcode=lambda: True, exists=lambda p: False, tried=tried, registered=registered)
    assert tried == [sys.executable, "/b/python3"]                        # 别的系统上退出码不影响清单


class FakeWinreg:
    """假的 winreg：keys 是 {(根, 子键): {"values": {名字: 值}, "sub": [子键名]}}。"""
    HKEY_CURRENT_USER, HKEY_LOCAL_MACHINE = "HKCU", "HKLM"

    def __init__(self, keys):
        self.keys = keys

    def OpenKey(self, parent, sub):
        path = (parent, sub) if isinstance(parent, str) else (parent.path[0], parent.path[1] + "\\" + sub)
        if path not in self.keys:
            raise FileNotFoundError(2, sub)
        return FakeKey(path)

    def EnumKey(self, key, i):
        subs = self.keys[key.path].get("sub", [])
        if i >= len(subs):
            raise OSError(259, "没有更多数据")
        return subs[i]

    def QueryValueEx(self, key, name):
        values = self.keys[key.path].get("values", {})
        if name not in values:
            raise FileNotFoundError(2, name)
        return values[name], 1


class FakeKey:
    def __init__(self, path):
        self.path = path

    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False


def test_registered_pythons_newest_first_and_only_those_that_exist(monkeypatch):
    core = r"Software\Python\PythonCore"
    exe = lambda n: f"C:\\Py{n}\\python.exe"
    keys = {("HKCU", core): {"sub": ["3.9", "3.12", "3.15t", "3.14-32", "3.8"]},
            ("HKCU", core + r"\3.9\InstallPath"): {"values": {"ExecutablePath": exe("39")}},
            ("HKCU", core + r"\3.12\InstallPath"): {"values": {"": "C:\\Py312\\"}},                 # 没写 ExecutablePath：用文件夹拼
            ("HKCU", core + r"\3.15t\InstallPath"): {"values": {"ExecutablePath": exe("315t")}},
            ("HKCU", core + r"\3.14-32\InstallPath"): {"values": {"ExecutablePath": exe("314-32")}},
            ("HKLM", core): {"sub": ["3.13", "3.11", "3.12"]},                                          # 3.8 没有 InstallPath：跳过
            ("HKLM", core + r"\3.13\InstallPath"): {"values": {"ExecutablePath": exe("313")}},
            ("HKLM", core + r"\3.11\InstallPath"): {"values": {"ExecutablePath": exe("311-gone")}},     # 卸载后留下的登记
            ("HKLM", core + r"\3.12\InstallPath"): {"values": {"ExecutablePath": exe("312-all")}}}
    monkeypatch.setitem(sys.modules, "winreg", FakeWinreg(keys))
    got = mjcheck._registered_pythons(exists=lambda p: "gone" not in p)
    assert got == [exe("313"), exe("312"), exe("312-all"), exe("39"), exe("315t"), exe("314-32")]       # 32 位和无 GIL 版装不上 coacd，排最后
    monkeypatch.setitem(sys.modules, "winreg", FakeWinreg({}))
    assert mjcheck._registered_pythons() == []


@pytest.mark.skipif(sys.platform != "win32", reason="要真的 Windows 注册表")
def test_registered_pythons_on_real_windows():
    got = mjcheck._registered_pythons()
    assert all(Path(p).is_file() and p.lower().endswith(".exe") for p in got)        # 同一个登记两次也行：candidates() 会去重


def test_find_python_module_param(monkeypatch):
    seen = []

    def run(cmd, **kw):
        seen.append(cmd)
        return SimpleNamespace(returncode=0)
    monkeypatch.undo()
    assert mjcheck.find_python(which={"python3": "/b/python3"}.get, run=run, platform="linux", module="coacd") == [sys.executable]
    assert seen == [[sys.executable, "-c", "import coacd"]]


def test_install_hint_module_param():
    a = mjcheck.install_hint(["/opt/p/python3"], platform="linux", home="/home/bob")
    b = mjcheck.install_hint(["/opt/p/python3"], platform="linux", home="/home/bob", module="coacd")
    assert "-m pip install mujoco，然后重新构建；" in a and b == a.replace("pip install mujoco", "pip install coacd")


def test_run_polled_passes_env():
    seen = {}

    def popen(cmd, **kw):
        seen.update(kw)
        return SimpleNamespace(communicate=lambda timeout=None: ("", ""), returncode=0)
    mjcheck._run_polled(["py"], popen=popen, env={"A": "1"})
    assert seen["env"] == {"A": "1", "PYTHONIOENCODING": "utf-8:backslashreplace"}
    mjcheck._run_polled(["py"], popen=popen)
    assert seen["env"] == {**os.environ, "PYTHONIOENCODING": "utf-8:backslashreplace"}


def test_child_errors_are_utf8_even_on_a_gbk_machine(monkeypatch):
    monkeypatch.setenv("PYTHONIOENCODING", "gbk")
    r = mjcheck._run_polled([sys.executable, "-c", "import sys; sys.stderr.write('\\u5173\\u8282\\u8f74\\u7ebf')"], timeout=60)
    assert r.returncode == 0 and r.stderr == "关节轴线"


def test_unstable_hint_points_to_usage():
    title = "两个零件一加载就互相顶"
    hint = mjcheck.mujoco_diagnostics({"status": "unstable"}).items[0].hint
    assert hint.endswith(f"两个零件本来就嵌在一起的，见使用说明的「{title}」一节")
    assert f"\n### {title}\n" in (TOOL.parent / "docs" / "usage.md").read_text(encoding="utf-8")


# ---- 总审查的修正：家目录不进报错文字 ----

def test_hide_home_replaces_every_occurrence_at_a_path_boundary():
    h = lambda t, **k: mjcheck.hide_home(t, home="/Users/ann", platform="linux", **k)
    assert h('File "/Users/ann/venv/lib/x.py", line 3') == 'File "~/venv/lib/x.py", line 3'
    assert h("/Users/ann/a 和 /Users/ann/b") == "~/a 和 ~/b"                          # 两处
    assert h("读不了 /Users/ann。") == "读不了 ~。" and h("(/Users/ann)") == "(~)"
    assert h("在/Users/ann/a.py里和路径/Users/ann不存在") == "在~/a.py里和路径~不存在"
    assert h("file:///Users/ann/a.py") == "file://~/a.py"
    assert h("/Users/anna/x /Users/ann.bak/y") == "/Users/anna/x /Users/ann.bak/y"      # 没到路径边界
    assert h("/users/ann/x") == "/users/ann/x"                                          # 非 Windows 区分大小写
    assert mjcheck.hide_home("没有路径", home="/Users/ann") == "没有路径"


def test_hide_home_on_windows_ignores_case_and_separator():
    h = lambda t: mjcheck.hide_home(t, home="C:\\Users\\Ann", platform="win32")
    assert h("c:\\users\\ann\\py\\python.exe 和 C:/Users/Ann/x") == "~\\py\\python.exe 和 ~/x"
    assert h("打开C:\\Users\\Ann\\x失败，目录C:\\Users\\Ann不存在") == "打开~\\x失败，目录~不存在"
    assert h("C:\\Users\\Anna\\py") == "C:\\Users\\Anna\\py"


def test_probe_crash_texts_hide_home(tmp_path, monkeypatch):
    monkeypatch.setattr(Path, "home", classmethod(lambda cls: Path("/Users/ann")))
    m = mix(tmp_path)
    data, d = check(tmp_path, m, fake_run(rc=1, stderr='Traceback\n  File "/Users/ann/venv/x.py", line 1\nBoom'))
    assert "/Users/ann" not in d.items[0].message and "~/venv/x.py" in d.items[0].message
    data, d = check(tmp_path, m, fake_run(raises=FileNotFoundError("/Users/ann/venv/bin/python 没了")))
    assert "/Users/ann" not in d.items[0].message and "~/venv/bin/python" in d.items[0].message
    assert "/Users/ann" not in (tmp_path / "build" / "mujoco_check.json").read_text(encoding="utf-8").replace(json.dumps(data["python"]), "")


def linked_home(tmp_path, monkeypatch):
    """家目录是软链接：Path.home() 给链接那条路，resolve 过的路径走真实那条。"""
    real = tmp_path / "disk" / "someone"
    real.mkdir(parents=True)
    link = tmp_path / "someone"
    try:
        os.symlink(real, link, target_is_directory=True)
    except OSError:
        pytest.skip("这台机器建不了软链接")
    monkeypatch.setattr(Path, "home", classmethod(lambda cls: link))
    return link, real.resolve()


def test_symlinked_home_is_hidden_both_ways(tmp_path, monkeypatch):
    link, real = linked_home(tmp_path, monkeypatch)
    for home in (link, real):
        assert mjcheck.hide_home(f"读不了 {home / 'a.stl'}") == f"读不了 {Path('~') / 'a.stl'}"
        assert mjcheck.tilde(str(home / "a")) == str(Path("~") / "a")
    hint = mjcheck.install_hint([str(real / "py" / "bin" / "python3")])
    assert str(real) not in hint and str(link) not in hint
    assert re.search(r'"(\$HOME|%USERPROFILE%)[\\/]py[\\/]bin[\\/]python3"', hint), hint

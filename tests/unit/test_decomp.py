import json
import subprocess
from pathlib import Path
from types import SimpleNamespace

import pytest
from fakes import coacd_fake
from furdf.core import decomp
from furdf.core.diag import Diagnostics
from helpers.voxel import CUBE_CELLS, U_CELLS, scene, write_mesh_dae

def FIND(tried=None, tick=None):
    return ["fake-python"], "9.9"


def go(tmp_path, m, run, find=FIND, **kw):
    d = Diagnostics()
    data = decomp.decompose(m, tmp_path / "out", tmp_path / "cache", tmp_path / "build", d, find=find, run=run, **kw)
    return data, d


def piece(m3, n=0):
    return {"verts": [[0.0, 0.0, float(n)]] * 3, "faces": [[0, 1, 2]], "m3": m3}


class Probe:
    """脚本化的假探针：script = {第几次调用: (种类, 结果里要覆盖的键)}；没写的调用给一块体积 1e-6 的块。"""

    def __init__(self, script=None):
        self.script, self.calls, self.envs = script or {}, [], []

    def __call__(self, cmd, *, cwd=None, timeout=None, tick=None, platform=None, env=None):
        self.calls.append(cmd)
        self.envs.append(env)
        args = json.loads(Path(cmd[-2]).read_text(encoding="utf-8"))
        kind, payload = self.script.get(len(self.calls) - 1, ("ok", {"pieces": [piece(1e-6)]}))
        if kind == "timeout":
            raise subprocess.TimeoutExpired(cmd, timeout, stderr="慢")
        if kind == "crash":
            return SimpleNamespace(returncode=3, stdout="", stderr="a\nb\nboom")
        res = {"coacd_version": "9.9", "mesh_m3": 1e-6, "seconds": 0.5, **payload}
        Path(cmd[-1]).write_text(json.dumps(res), encoding="utf-8")
        assert args["threshold"] == 0.05 and args["seed"] == decomp.SEED and Path(args["obj"]).is_absolute()
        return SimpleNamespace(returncode=0, stdout="", stderr="")


def test_not_found_is_e904_with_install_command_and_disable_hint(tmp_path):
    m = scene(tmp_path)

    def find(tried=None, tick=None):
        tried.append("/x/python3")
    data, d = go(tmp_path, m, Probe(), find=find)
    assert data is None and d.codes() == ["E904"]
    e = d.items[0]
    assert e.message == "没找到装了 coacd 的 Python，没有输出 MuJoCo 文件"
    assert "-m pip install coacd" in e.hint and e.hint.endswith("；不需要 MuJoCo 文件的话，在配置里写 [mujoco] enabled = false")
    assert not (tmp_path / "build" / decomp.FILE_NAME).exists()


def test_not_found_removes_old_decompose_json(tmp_path):
    m = scene(tmp_path)
    (tmp_path / "build").mkdir()
    (tmp_path / "build" / decomp.FILE_NAME).write_text("{}", encoding="utf-8")
    data, d = go(tmp_path, m, Probe(), find=lambda tried=None, tick=None: None)
    assert data is None and not (tmp_path / "build" / decomp.FILE_NAME).exists()


def test_success_writes_decompose_json(tmp_path):
    m = scene(tmp_path)
    p = Probe()
    seen = []
    data, d = go(tmp_path, m, p, progress=lambda k, n, text: seen.append((k, n, text)))
    assert d.codes() == [] and data == json.loads((tmp_path / "build" / decomp.FILE_NAME).read_text(encoding="utf-8"))
    assert data["format"] == "furdf.decompose" and data["version"] == 1 and data["python"] == ["fake-python"]
    assert (data["coacd_version"], data["threshold"], data["seed"], data["fat_threshold"], data["sliver_m3"]) == ("9.9", 0.05, 1, 2.0, 1e-9)
    assert [r["link"] for r in data["links"]] == ["base_link", "wheel_link"]
    r = data["links"][0]
    assert (r["pieces"], r["dropped"], r["cached"], r["ratio"]) == (1, 0, False, 1.0) and len(r["key"]) == 64
    assert seen == [(1, 2, "凸分解 base_link（1/2）"), (2, 2, "凸分解 wheel_link（2/2）")]
    assert p.calls[0][0] == "fake-python" and p.calls[0][1].endswith(decomp.PROBE_NAME)
    assert (tmp_path / "build" / decomp.PROBE_NAME).read_text(encoding="utf-8") == decomp.PROBE_SRC


def test_second_run_uses_cache_and_skips_probe(tmp_path):
    m = scene(tmp_path)
    p = Probe()
    go(tmp_path, m, p)
    assert len(p.calls) == 2
    p2 = Probe()
    data, d = go(tmp_path, m, p2)
    assert p2.calls == [] and all(r["cached"] for r in data["links"]) and data["seconds"] == 0.0 and d.codes() == []
    assert decomp.load_pieces(tmp_path / "cache", data["links"][0]["key"]) == [([(0.0, 0.0, 0.0)] * 3, [(0, 1, 2)])]


def test_cache_key_changes_with_mesh_threshold_and_version(monkeypatch):
    base = decomp.cache_key(b"v 0 0 0\n", 0.05, "1.0")
    assert len(base) == 64 and base == decomp.cache_key(b"v 0 0 0\n", 0.05, "1.0")
    assert decomp.cache_key(b"v 0 0 1\n", 0.05, "1.0") != base
    assert decomp.cache_key(b"v 0 0 0\n", 0.06, "1.0") != base
    assert decomp.cache_key(b"v 0 0 0\n", 0.05, "1.1") != base
    monkeypatch.setattr("furdf.__version__", "9.9.9")
    assert decomp.cache_key(b"v 0 0 0\n", 0.05, "1.0") != base


@pytest.mark.parametrize("damage", [lambda t: t[: len(t) // 2],
                                    lambda t: json.dumps({k: v for k, v in json.loads(t).items() if k != "pieces"}),
                                    lambda t: json.dumps({**json.loads(t), "pieces": [{"verts": []}]}),
                                    lambda t: "[]"])
def test_corrupt_cache_entry_is_recomputed(tmp_path, damage):
    m = scene(tmp_path, {"base_link": CUBE_CELLS})
    go(tmp_path, m, Probe())
    f = next((tmp_path / "cache" / "coacd").glob("*.json"))
    f.write_text(damage(f.read_text(encoding="utf-8")), encoding="utf-8")
    p = Probe()
    data, d = go(tmp_path, m, p)
    assert len(p.calls) == 1 and data["links"][0]["cached"] is False and d.codes() == []
    assert json.loads(f.read_text(encoding="utf-8"))["format"] == "furdf.coacd_cache"


def test_timeout_crash_and_empty_are_e905_for_every_failing_link(tmp_path):
    m = scene(tmp_path, {"base_link": CUBE_CELLS, "wheel_link": CUBE_CELLS, "shoulder_link": CUBE_CELLS})
    p = Probe({0: ("timeout", None), 1: ("crash", None), 2: ("ok", {"pieces": []})})
    data, d = go(tmp_path, m, p)
    assert data is None and d.codes() == ["E905"] * 3 and len(p.calls) == 3
    msgs = [x.message for x in d.items]
    assert msgs[0].endswith("失败：超时（600 秒）") and msgs[0].startswith("CoACD 分解 ")
    assert "子进程退出码 3" in msgs[1] and "boom" in msgs[1]
    assert msgs[2].endswith("没有分出任何块")
    assert d.items[0].where.startswith("link[") and "现在是 0.05" in d.items[0].hint and "coacd_threshold 调大" in d.items[0].hint
    assert not (tmp_path / "build" / decomp.FILE_NAME).exists()


def test_slivers_dropped_and_counted(tmp_path):
    m = scene(tmp_path, {"base_link": CUBE_CELLS})
    big, tiny = piece(1e-6, 1), piece(1e-12, 2)
    data, d = go(tmp_path, m, Probe({0: ("ok", {"pieces": [tiny, big, piece(1e-9, 3)]})}))
    r = data["links"][0]
    assert (r["pieces"], r["dropped"]) == (2, 1) and r["pieces_m3"] == pytest.approx(1e-6 + 1e-9)
    kept = decomp.load_pieces(tmp_path / "cache", r["key"])
    assert [p[0][0][2] for p in kept] == [1.0, 3.0]                       # 薄片不见了，其余顺序不变
    assert [p["m3"] for p in decomp.kept_pieces({"pieces": [tiny, big]})] == [1e-6]


def test_only_slivers_is_e905(tmp_path):
    m = scene(tmp_path, {"base_link": CUBE_CELLS})
    data, d = go(tmp_path, m, Probe({0: ("ok", {"pieces": [piece(1e-12), piece(1e-13)]})}))
    assert data is None and d.items[0].message.endswith("分出的块都是体积小于 1 mm³ 的薄片")


def test_ratio_and_w901(tmp_path):
    m = scene(tmp_path, {"base_link": U_CELLS, "wheel_link": CUBE_CELLS})
    coacd_fake.calls.clear()
    data, d = go(tmp_path, m, coacd_fake.fake_run)
    u, c = data["links"]
    assert u["ratio"] > 2.0 and c["ratio"] == pytest.approx(1.0)
    assert d.codes() == ["W901"]
    w = d.items[0]
    assert w.where == "link[base_link]"
    assert w.message == f"base_link 凸分解以后还是太胖：碰撞块体积是网格的 {u['ratio']:.1f} 倍"
    assert w.hint == "块之间的重叠会被重复计入，胖度略偏大；还嫌粗可以把 [mujoco] coacd_threshold 调小"
    assert decomp.decompose_diagnostics(data) == d


def test_open_mesh_has_null_ratio_and_no_warning(tmp_path):
    m = scene(tmp_path, {"base_link": U_CELLS})
    write_mesh_dae(tmp_path / "out" / "meshes" / "base_link.dae", U_CELLS, open_hole=True)
    data, d = go(tmp_path, m, coacd_fake.fake_run)
    assert data["links"][0]["mesh_m3"] is None and data["links"][0]["ratio"] is None and d.codes() == []
    assert decomp.decompose_diagnostics({"links": "x"}).codes() == [] and decomp.decompose_diagnostics(None).codes() == []


def test_omp_env_only_when_set(tmp_path, monkeypatch):
    m = scene(tmp_path, {"base_link": CUBE_CELLS})
    p = Probe()
    go(tmp_path, m, p)
    assert p.envs == [None]
    monkeypatch.setattr(decomp, "OMP_THREADS", "1")
    for f in (tmp_path / "cache" / "coacd").glob("*.json"):
        f.unlink()
    p = Probe()
    go(tmp_path, m, p)
    assert p.envs[0]["OMP_NUM_THREADS"] == "1" and "PATH" in p.envs[0]


def test_unused_cache_entries_pruned_after_success(tmp_path):
    m = scene(tmp_path, {"base_link": CUBE_CELLS})
    cdir = tmp_path / "cache" / "coacd"
    cdir.mkdir(parents=True)
    (cdir / "old.json").write_text("{}", encoding="utf-8")
    data, _ = go(tmp_path, m, Probe())
    assert [f.name for f in cdir.iterdir()] == [data["links"][0]["key"] + ".json"]


def test_cache_kept_when_a_link_fails(tmp_path):
    m = scene(tmp_path, {"base_link": CUBE_CELLS, "wheel_link": CUBE_CELLS})
    cdir = tmp_path / "cache" / "coacd"
    cdir.mkdir(parents=True)
    (cdir / "old.json").write_text("{}", encoding="utf-8")
    data, d = go(tmp_path, m, Probe({1: ("crash", None)}))
    assert data is None and (cdir / "old.json").exists() and len(list(cdir.glob("*.json"))) == 2


def test_no_meshed_links_needs_no_python(tmp_path):
    m = scene(tmp_path, {})

    def boom(*a, **k):
        raise AssertionError("不该调用")
    data, d = go(tmp_path, m, boom, find=boom)
    assert data["links"] == [] and d.codes() == []
    assert json.loads((tmp_path / "build" / decomp.FILE_NAME).read_text(encoding="utf-8"))["links"] == []


def test_probe_src_compiles():
    compile(decomp.PROBE_SRC, decomp.PROBE_NAME, "exec")
    assert "import coacd" in decomp.PROBE_SRC


def test_fake_runner_follows_probe_protocol(tmp_path):
    from furdf.core.meshfmt import write_obj

    obj = tmp_path / "in.obj"
    write_obj(obj, [(x, y, z) for x in (0, 2) for y in (0, 3) for z in (0, 4)],
              [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)])
    args, out = tmp_path / "a.json", tmp_path / "r.json"
    args.write_text(json.dumps({"obj": str(obj), "threshold": 0.05, "seed": 1}), encoding="utf-8")
    coacd_fake.calls.clear()
    r = coacd_fake.fake_run(["py", "probe.py", str(args), str(out)], cwd=tmp_path, timeout=1, tick=None, platform=None, env=None)
    res = json.loads(out.read_text(encoding="utf-8"))
    assert r.returncode == 0 and len(coacd_fake.calls) == 1
    assert res["coacd_version"] == coacd_fake.FAKE_VERSION and res["mesh_m3"] == pytest.approx(24.0)
    assert len(res["pieces"]) == 1 and len(res["pieces"][0]["verts"]) == 8 and len(res["pieces"][0]["faces"]) == 12
    assert res["pieces"][0]["m3"] == pytest.approx(24.0)


def test_load_pieces_malformed_rows_raise_value_error(tmp_path):
    entry = {"coacd_version": "x", "seconds": 0.0, "mesh_m3": None, "pieces": [{"verts": [[0.0, 0.0]], "faces": [[0, 1, 2]], "m3": 1.0}]}
    decomp._write_cache(tmp_path / "cache", "k" * 8, entry)           # 顶点只有 2 个数
    with pytest.raises(ValueError, match="读不了"):
        decomp.load_pieces(tmp_path / "cache", "k" * 8)


# ---- 总审查的修正：E905 的原因不带家目录；提示和原因对得上 ----

def test_e905_reason_hides_home(tmp_path, monkeypatch):
    monkeypatch.setattr(Path, "home", classmethod(lambda cls: Path("/Users/ann")))
    m = scene(tmp_path, {"base_link": CUBE_CELLS, "wheel_link": CUBE_CELLS, "shoulder_link": CUBE_CELLS})

    def run(cmd, **kw):
        n = len(calls)
        calls.append(cmd)
        if n == 0:
            return SimpleNamespace(returncode=1, stdout="", stderr='Traceback\n  File "/Users/ann/venv/probe.py", line 9\nValueError')
        raise FileNotFoundError("/Users/ann/venv/bin/python")
    calls = []
    data, d = go(tmp_path, m, run)
    assert data is None
    texts = [x.message for x in d.items]
    assert len(texts) == 3 and "/Users/ann" not in "\n".join(texts) and "~/venv/probe.py" in texts[0] and "~/venv/bin/python" in texts[1]
    monkeypatch.setattr(decomp, "dae_triangles", lambda p: (_ for _ in ()).throw(OSError(f"打不开 /Users/ann/x/{p.name}")))
    data, d = go(tmp_path, m, Probe())
    assert d.items and "/Users/ann" not in "\n".join(x.message for x in d.items) and "~/x/" in d.items[0].message


def test_e905_hint_fits_the_reason(tmp_path):
    m = scene(tmp_path, {"base_link": CUBE_CELLS, "wheel_link": CUBE_CELLS, "shoulder_link": CUBE_CELLS})
    data, d = go(tmp_path, m, Probe({0: ("ok", {"pieces": [piece(1e-12)]}), 1: ("timeout", None)}))
    sliver = next(x.hint for x in d.items if "薄片" in x.message)
    other = next(x.hint for x in d.items if "超时" in x.message)
    assert "太小或太薄" in sliver and "并进别的 link" in sliver and "coacd_threshold" not in sliver
    assert "coacd_threshold 调大" in other
    (tmp_path / "out" / "meshes" / "base_link.dae").write_text("坏的", encoding="utf-8")
    data, d = go(tmp_path, m, Probe())
    bad = next(x.hint for x in d.items if "base_link" in x.where)
    assert "这个 link 的网格有问题" in bad and "重新运行 Furdf，选「是（导出并构建）」" in bad and "coacd_threshold" not in bad


def test_probe_writes_unknown_when_coacd_has_no_package_metadata(tmp_path, monkeypatch):
    import importlib.metadata
    import runpy
    import sys
    import types
    pytest.importorskip("numpy", reason="探针用 numpy；没装 numpy 的 Python 跑不了它")
    cube = ["v 0 0 0", "v 1 0 0", "v 0 1 0", "v 0 0 1", "f 1 3 2", "f 1 2 4", "f 1 4 3", "f 2 3 4"]
    (tmp_path / "in.obj").write_text("\n".join(cube) + "\n", encoding="utf-8")
    (tmp_path / "args.json").write_text(json.dumps({"obj": str(tmp_path / "in.obj"), "threshold": 0.05, "seed": 1}), encoding="utf-8")
    stub = types.ModuleType("coacd")
    stub.set_log_level = lambda level: None
    stub.Mesh = lambda v, f: (v, f)
    stub.run_coacd = lambda mesh, **kw: [(mesh[0], mesh[1])]
    monkeypatch.setitem(sys.modules, "coacd", stub)

    def no_metadata(name):
        raise importlib.metadata.PackageNotFoundError(name)
    monkeypatch.setattr(importlib.metadata, "version", no_metadata)
    probe = tmp_path / "probe.py"
    probe.write_text(decomp.PROBE_SRC, encoding="utf-8")
    monkeypatch.setattr(sys, "argv", [str(probe), str(tmp_path / "args.json"), str(tmp_path / "out.json")])
    runpy.run_path(str(probe), run_name="probe")
    res = json.loads((tmp_path / "out.json").read_text(encoding="utf-8"))
    assert res["coacd_version"] == "unknown" and len(res["pieces"]) == 1

import json
import shutil

import furdf

from fakes.scenes import library
from fakes.scenes.extra import write_extra
from furdf.core import urdf
from helpers.blender_run import run_furdf, run_in_blender
from helpers.build import REPO


def test_selftest_command_in_blender(tmp_path):
    r = run_furdf("selftest", home=tmp_path)
    assert r.returncode == 0 and "自检通过" in r.stdout, r.stdout[-3000:]
    ((key, run),) = json.loads((tmp_path / "selftest.json").read_text(encoding="utf-8"))["runs"].items()
    assert key.split("|")[0] == furdf.__version__ and key.split("|")[1][0] in "45" and run["ok"] is True and run["errors"] == []
    assert len(run["steps"]) == 13 and set(run["steps"].values()) == {"ok"}
    assert run["checks"] == {"urdf_numbers": True, "ground": True, "decimate": True, "fk_check": True, "files": True}


def test_first_build_runs_selftest_once_and_leaves_no_trace(tmp_path):
    home, cfg = tmp_path / "home", write_extra("brick", tmp_path / "w")
    assert run_furdf("build", "--config", str(cfg), home=home).returncode == 0
    first = (home / "selftest.json").read_bytes()
    assert run_furdf("build", "--config", str(cfg), "--force", home=home).returncode == 0
    assert (home / "selftest.json").read_bytes() == first                       # 第二次不再自检
    assert sorted(p.name for p in (tmp_path / "w" / "renders").iterdir()) == ["front.png", "left.png", "overview.png", "top.png"]
    assert sorted(p.name for p in (tmp_path / "w").glob("*.urdf")) == ["brick.urdf"]      # 自检的小模型没有混进用户的成品


def test_user_build_after_selftest_uses_its_own_scene(tmp_path):
    home, work = tmp_path / "home", tmp_path / "w"
    work.mkdir()
    cfg = library.write_work("arm3", work)
    assert run_furdf("build", "--config", str(cfg), home=home).returncode == 0
    shutil.rmtree(work / "renders")                                 # 下一次只有 render 要重跑，preview 被跳过
    out = run_in_blender(r'''
import os, bpy
from pathlib import Path
os.environ["FURDF_HOME"] = ARGS[1]
from furdf.blender import steps
from furdf.core import cli, selftest
selftest.set_environment(bpy.app.version_string)
steps.register_all()
ok = selftest.run_selftest(Path(ARGS[2]))["ok"]                     # 同一个进程：场景里留下自检小模型
rc = cli.main(["build", "--config", ARGS[0]])
emit({"ok": ok, "rc": rc, "scene": bpy.context.scene.get("furdf_name"),
      "links": sorted({o["furdf_name"] for o in bpy.data.objects if o.get("furdf_kind") == "link"})})
''', str(cfg), str(home), str(REPO / "Furdf"))
    doc = urdf.read_urdf(next(work.glob("*.urdf")))
    assert out["ok"] is True and out["rc"] == 0 and out["scene"] == doc.name and out["links"] and set(out["links"]) == set(doc.links)

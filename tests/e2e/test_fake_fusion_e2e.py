import math
import os

import pytest
from fakes.adsk import build, core
from fakes.scenes import library
from furdf.core import cli, config, structure, urdf
from furdf.core.diag import Diagnostics


def test_fake_fusion_to_urdf_matches_truth(fusion_env, monkeypatch):
    s, cfg_text, truth = library.arm3()
    cfg = fusion_env.work / "arm.toml"; cfg.write_text(cfg_text, encoding="utf-8")
    def start(blender, tool_dir, work_dir, args):            # 假启动器：就在本进程里把离线流程跑到 urdf
        assert cli.main([*args, "--until", "urdf"]) == 0
        return os.getpid()
    monkeypatch.setattr("furdf.core.launcher.start_blender", start)
    ui = core.UserInterface(answers=[core.DialogResults.DialogYes], files=[str(cfg)])
    shown = fusion_env.run(build.design_from_dict(structure.dumps(s)), ui)
    assert "完成，结果在" in shown                           # --until urdf 不跑 report，summary 是 None
    out = config.load_config(cfg, Diagnostics()).output_dir
    joints = {j.name: j for j in urdf.read_urdf(next(out.glob("*.urdf"))).joints}
    assert set(truth["joints"]) <= set(joints)
    for name, want in truth["joints"].items():
        j = joints[name]
        assert [v * 1000 for v in j.xyz] == pytest.approx(want["xyz_mm"], abs=1e-3)
        assert [math.degrees(v) for v in j.rpy] == pytest.approx(want["rpy_deg"], abs=1e-5)
        if want.get("axis") is not None:
            assert list(j.axis) == pytest.approx(want["axis"], abs=1e-6)

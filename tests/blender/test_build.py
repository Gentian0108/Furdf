import json
import math
import shutil

import pytest

from fakes.scenes import library
from fakes.scenes.extra import write_extra
from furdf.core import urdf, vec
from helpers.blender_run import run_furdf
from helpers.outputs import shift_urdf
from helpers.urdf_rules import lint_urdf_file


def full(cfg, *extra):
    return run_furdf("build", "--config", str(cfg), *extra)


def load(path):
    return json.loads(path.read_text(encoding="utf-8"))


@pytest.mark.parametrize("scene", library.SCENE_NAMES)                 # 六个，含 messy
def test_full_build_of_every_scene(tmp_path, scene):
    work = tmp_path / "机器人 一号#2"                           # 中文、空格、#
    work.mkdir()
    cfg, truth = library.write_work(scene, work), library.SCENES[scene]()[2]
    r = full(cfg)
    assert r.returncode == 0, r.stdout[-3000:]
    doc = urdf.read_urdf(next(work.glob("*.urdf")))
    stats = load(work / "cache" / "build" / "mesh_stats.json")
    wanted = ["report.md", "report.json", f"{doc.name}_preview.blend"] + ["renders/" + n for n in ("overview.png", "front.png", "left.png", "top.png")]
    wanted += [l["dae"] for l in stats["links"]]
    for f in wanted:
        assert (work / f).is_file() and (work / f).stat().st_size > 0, f
    assert sorted(v.link for v in doc.visuals) == sorted(l["name"] for l in stats["links"])
    assert lint_urdf_file(work / f"{doc.name}.urdf") == []
    rep = load(work / "report.json")
    assert rep["ok"] is True and rep["fk_check"]["ok"] is True and rep["fk_check"]["stale"] is False and rep["mesh"]["over"] == []
    assert all(rep["steps"][s] is not None for s in ("plan", "mesh", "model", "urdf", "preview", "fk_check", "render"))
    assert doc.name in load(work / "cache" / "build" / "status.json")["summary"]
    assert [l for l in doc.links if l not in {j.child for j in doc.joints}] == [truth["root"]]
    joints = {j.name: j for j in doc.joints}
    for name, t in truth["joints"].items():                    # 着地的场景里，footprint 关节的真值依赖量出来的最低点
        j = joints[name]
        assert vec.length(vec.sub(vec.mul(j.xyz, 1000.0), tuple(t["xyz_mm"]))) < 0.01, name
        got, want = vec.axes_from_rpy(j.rpy), vec.axes_from_rpy(tuple(math.radians(a) for a in t["rpy_deg"]))
        assert max(vec.angle_deg(g, w) for g, w in zip(got, want)) < 0.01, name
        if t.get("axis") is not None:
            assert vec.angle_deg(j.axis, tuple(t["axis"])) < 0.01, name


def test_rerun_skips_then_rebuilds_deleted_outputs(tmp_path):
    cfg = write_extra("hinge", tmp_path)
    assert full(cfg).returncode == 0
    blend, arm = tmp_path / "hinge_preview.blend", tmp_path / "meshes" / "arm_link.dae"
    npz = sorted((tmp_path / "cache" / "decimated").glob("*.npz"))
    before = {p: p.stat().st_mtime_ns for p in [blend, arm, *npz]}
    assert len(npz) == 4 and full(cfg).returncode == 0
    assert {p: p.stat().st_mtime_ns for p in before} == before                 # 输入没变：全部跳过
    shutil.rmtree(tmp_path / "meshes")
    shutil.rmtree(tmp_path / "renders")
    blend.unlink()
    assert full(cfg).returncode == 0
    assert arm.is_file() and blend.is_file() and (tmp_path / "renders" / "moved.png").is_file()
    assert all(p.stat().st_mtime_ns == before[p] for p in npz)                 # 减面缓存照用，没有重算
    assert full(cfg, "--force").returncode == 0                                 # 覆盖保存已有的 .blend：不留 .blend1 备份
    assert blend.is_file() and list(tmp_path.glob("*.blend1")) == []


def test_failed_self_check_fails_the_build_and_is_reported(tmp_path):
    cfg = write_extra("hinge", tmp_path)
    assert full(cfg).returncode == 0
    shift_urdf(tmp_path / "hinge.urdf", "joint[@name='arm_joint']/origin", 0.00005)
    r = full(cfg)
    assert r.returncode == 1 and "E710" in r.stdout
    rep = load(tmp_path / "report.json")
    assert rep["ok"] is False and "E710" in [d["code"] for d in rep["diagnostics"]]
    assert (tmp_path / "renders" / "overview.png").is_file()                   # 出了问题也照样出图和报告
    assert "自查没通过" in load(tmp_path / "cache" / "build" / "status.json")["summary"]


def test_calib_only_change_skips_mesh_step(tmp_path):                         # 大纲 §10 第 5 条：加标定只需要重写 URDF
    cfg = write_extra("hinge", tmp_path)
    assert full(cfg).returncode == 0
    out_urdf = tmp_path / "hinge.urdf"; urdf_before = out_urdf.read_bytes()
    kept = [*sorted((tmp_path / "meshes").glob("*.dae")), tmp_path / "cache" / "build" / "mesh_stats.json",
            *sorted((tmp_path / "cache" / "decimated").glob("*.npz"))]
    before = {p: p.stat().st_mtime_ns for p in kept}
    assert len(before) == 3 + 1 + 4                                            # 三个 link 的 DAE、mesh_stats、四个零件的减面缓存
    # arm_joint 读数 30°（= 零位，CAD 姿态）时量到 arm_link 相对 base_link 在 (60.5, 0, 65) mm、rpy (0, 0, 30)°；
    # CAD 推算是 (60, 0, 65)（pin 轴线 x = 60、y = 0 上离 arm 包围盒中心 (110, 0, 65) 最近的点），差 0.5 mm
    r = run_furdf("calib-add", "--config", str(cfg), "--frame", "arm_link", "--relative-to", "base_link",
                  "--xyz-mm", "60.5", "0", "65", "--rpy-deg", "0", "0", "30", "--joint", "arm_joint=30", "--source", "手量")
    assert r.returncode == 0, r.stdout[-3000:]
    assert full(cfg).returncode == 0
    assert {p: p.stat().st_mtime_ns for p in kept} == before                  # 网格、mesh_stats、减面缓存都没重写
    assert out_urdf.read_bytes() != urdf_before
    arm = {j.name: j for j in urdf.read_urdf(out_urdf).joints}["arm_joint"]
    assert list(arm.xyz) == pytest.approx([0.0605, 0.0, 0.065], abs=1e-9)    # 原点 = 量到的位姿再转回 −30°：平移不变，朝向回到单位阵
    assert list(arm.rpy) == pytest.approx([0.0, 0.0, 0.0], abs=1e-9)
    fk = load(tmp_path / "cache" / "build" / "fk_check.json")
    assert fk["ok"] is True and sorted(fk["cad_pose_links"]) == ["base_link"]  # arm_joint 标定过，它下游的 link 不再做 CAD 姿态比对

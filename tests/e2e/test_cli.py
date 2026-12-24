import json
import tomllib
import pytest
from fakes.scenes import library as L
from furdf.core import cli, config, model, pipeline
from furdf.core.diag import Diagnostics
from furdf.core.urdf import read_urdf
from furdf.core.vec import mul
from helpers.build import cube_dae, near
from helpers.fake_mesh import register_fake_mesh
from helpers.urdf_rules import lint_urdf_file

@pytest.fixture(autouse=True)
def fresh_registry():
    pipeline.reset(); yield; pipeline.reset()

@pytest.mark.parametrize("name", ["arm3", "gripper", "drone_yup", "gantry", "messy"])
def test_build_end_to_end(tmp_path, name, capsys):
    cfgp = L.write_work(name, tmp_path); truth = L.SCENES[name]()[2]
    assert cli.main(["build", "--config", str(cfgp)]) == 0, capsys.readouterr().out
    robot = tomllib.loads(cfgp.read_text(encoding="utf-8"))["robot"]["name"]; p = tmp_path / f"{robot}.urdf"; doc = read_urdf(p)
    assert lint_urdf_file(p) == [] and doc.name == robot and {j.name for j in doc.joints} == set(truth["joints"])
    for j in doc.joints:
        assert near(mul(j.xyz, 1000), truth["joints"][j.name]["xyz_mm"], 1e-3), j.name
    assert doc.visuals and all(v.filename == f"meshes/{v.link}.dae" for v in doc.visuals) and "tool0" not in {v.link for v in doc.visuals}
    assert "I703" in capsys.readouterr().out

def test_second_build_prints_the_same_problems_as_the_first(tmp_path, capsys):
    cfgp = L.write_work("arm3", tmp_path)
    cfgp.write_text(cfgp.read_text(encoding="utf-8") + '\n[[mass]]\nparts = ["没有这个零件"]\nmass_g = 5\n', encoding="utf-8")
    assert cli.main(["build", "--config", str(cfgp)]) == 0; first = capsys.readouterr().out
    assert cli.main(["build", "--config", str(cfgp)]) == 0; second = capsys.readouterr().out
    assert "W201" in first and "没有这个零件" in first and " 0 个警告" not in first.splitlines()[-1]
    assert sorted(second.splitlines()) == sorted(first.splitlines())

def test_grounded_robot_needs_the_mesh_step(tmp_path, capsys):
    cfgp = L.write_work("wheeled", tmp_path)
    assert cli.main(["check", "--config", str(cfgp)]) == 0 and "I701" in capsys.readouterr().out
    assert cli.main(["build", "--config", str(cfgp)]) == 1 and "E707" in capsys.readouterr().out and not (tmp_path / "wheeled.urdf").exists()
    register_fake_mesh()  # 替身：从原始 STL 量最低点
    assert cli.main(["build", "--config", str(cfgp)]) == 0
    fp = next(j for j in read_urdf(tmp_path / "wheeled.urdf").joints if j.name == "base_footprint_joint")
    assert near(mul(fp.xyz, 1000), (0, 0, 58), 1e-3)  # 地面 = 滚子底 2.0 mm（含两个镜像的轮组）

def test_build_never_touches_calib_and_check_writes_no_products(tmp_path, capsys):
    raw = "\ufeff# 标定\r\n[[frame]]\r\nframe = \"link3\"\r\nxyz_mm = [1, 2, 3]\r\nrpy_deg = [0, 0, 0]\r\njoint_positions = { joint3 = 0 }\r\n".encode("utf-8")
    cfgp = L.write_work("arm3", tmp_path); (tmp_path / "calib.toml").write_bytes(raw)
    listing = lambda: sorted(str(p.relative_to(tmp_path)) for p in tmp_path.rglob("*") if "cache" not in p.relative_to(tmp_path).parts)
    before = listing()
    assert cli.main(["check", "--config", str(cfgp)]) == 0
    out = capsys.readouterr().out
    assert listing() == before and "I303" in out and "I501" in out and "W501" in out and "I701" not in out  # check 不写成品
    assert cli.main(["--work", str(tmp_path)]) == 0 and (tmp_path / "arm3.urdf").is_file()  # 默认子命令 build；配置自己找
    assert (tmp_path / "calib.toml").read_bytes() == raw  # 构建前后一个字节都不变
    j3 = next(j for j in read_urdf(tmp_path / "arm3.urdf").joints if j.name == "joint3")
    assert near(mul(j3.xyz, 1000), (1, 2, 3), 1e-3)

def test_find_config_and_exit_codes(tmp_path, capsys):
    assert cli.main(["check", "--work", str(tmp_path)]) == 1 and "E702" in capsys.readouterr().out  # 一个配置都没有
    cfgp = L.write_work("gripper", tmp_path)
    (tmp_path / "calib.toml").write_text("", encoding="utf-8"); (tmp_path / "config_template.toml").write_text('[robot]\nname = "x"\n', encoding="utf-8")
    assert cli.main(["check", "--work", str(tmp_path)]) == 0  # 这两个文件不算候选
    (tmp_path / "other.toml").write_text(cfgp.read_text(encoding="utf-8"), encoding="utf-8"); capsys.readouterr()
    assert cli.main(["check", "--work", str(tmp_path)]) == 1 and "other.toml" in capsys.readouterr().out  # 两个候选
    (tmp_path / "cache" / "rerun.json").write_text(json.dumps({"tool_dir": "x", "config": "robot.toml", "blender": None}), encoding="utf-8")
    assert cli.main(["check", "--work", str(tmp_path)]) == 0  # rerun.json 里记的优先
    assert cli.main(["check", "--nope"]) == 2 and cli.main(["frobnicate"]) == 2 and cli.main(["build", "--until", "nope"]) == 2
    assert cli.main(["build", "--help"]) == 0
    ghost = tmp_path / "ghost"; capsys.readouterr()  # 配置路径写错：每个子命令都报 E702，且不建任何文件夹或文件
    for sub in (["build"], ["check"], ["compare", "x.urdf"], ["calib-add", "--frame", "a", "--xyz-mm", "0", "0", "0", "--rpy-deg", "0", "0", "0"]):
        assert cli.main(sub + ["--config", str(ghost / "x.toml")]) == 1 and "E702" in capsys.readouterr().out
    assert not ghost.exists()
    bad = tmp_path / "bad"; bad.mkdir(); cfgb = L.write_work("gripper", bad); text = cfgb.read_text(encoding="utf-8")  # 输出路径是个已有的普通文件：E702，不抛异常，退出码 1
    (bad / "occupied").write_text("x", encoding="utf-8"); capsys.readouterr()
    import re; cfgb.write_text(re.sub(r'(?m)^output\s*=.*$', 'output = "occupied"', text) if re.search(r'(?m)^output\s*=', text) else text.replace("[robot]", '[robot]\noutput = "occupied"', 1), encoding="utf-8")
    assert cli.main(["build", "--config", str(cfgb)]) == 1; out = capsys.readouterr().out; assert "E702" in out and "写不了" in out
    capsys.readouterr(); assert cli.main(["validate"]) == 2 and "可用：build" in capsys.readouterr().err

def test_calib_add_and_compare(tmp_path, capsys):
    c = ["--config", str(L.write_work("gantry", tmp_path))]; zero = ["--rpy-deg", "0", "0", "0"]
    assert cli.main(["build"] + c) == 0
    ref = tmp_path / "ref.urdf"; ref.write_bytes((tmp_path / "gantry.urdf").read_bytes())
    assert cli.main(["compare", str(ref)] + c) == 0 and cli.main(["compare", str(ref), "--mode", "axes"] + c) == 0
    assert cli.main(["compare", str(ref), "--anchor", "base_link"] + c) == 0
    assert cli.main(["calib-add", "--frame", "nope", "--xyz-mm", "1", "2", "3"] + zero + c) == 1 and not (tmp_path / "calib.toml").exists()
    assert cli.main(["calib-add", "--frame", "z_link", "--xyz-mm", "0", "0", "-60.5", "--joint", "z_joint=0", "--source", "手量"] + zero + c) == 0
    assert cli.main(["build"] + c) == 0  # 标定文件变了：plan 自动重跑
    assert cli.main(["compare", str(ref)] + c) == 1 and cli.main(["compare", str(ref), "--tol-mm", "1"] + c) == 0  # 差 0.5 mm
    assert cli.main(["calib-add", "--frame", "z_link", "--xyz-mm", "0", "0", "0", "--xyz-m", "0", "0", "0"] + zero + c) == 2

def test_compare_axes_mode_also_compares_meshes(tmp_path, capsys):
    c = ["--config", str(L.write_work("gantry", tmp_path))]; assert cli.main(["build"] + c) == 0
    text = (tmp_path / "gantry.urdf").read_text(encoding="utf-8"); ref = tmp_path / "ref.urdf"
    for v in read_urdf(tmp_path / "gantry.urdf").visuals: cube_dae(tmp_path / "meshes" / f"{v.link}.dae")  # 替 Blender 写网格：设计坐标里的 10 mm 方块
    ref.write_text(text.replace('"meshes/', '"nowhere/'), encoding="utf-8"); capsys.readouterr()
    assert cli.main(["compare", str(ref), "--mode", "axes"] + c) == 0  # 参考的网格全找不到：轴线都对，照样是 0
    out = capsys.readouterr().out; assert "W705" in out and "只比了关节轴线" in out
    assert cli.main(["compare", str(ref)] + c) == 0 and "W705" not in capsys.readouterr().out  # frames 模式不比网格
    cube_dae(tmp_path / "moved" / "z_link.dae", center=(2, 0, 0))
    ref.write_text(text.replace('"meshes/z_link.dae', '"moved/z_link.dae'), encoding="utf-8")
    assert cli.main(["compare", str(ref), "--mode", "axes"] + c) == 1  # z_link 的网格偏 2 mm，超默认的 1.0
    out = capsys.readouterr().out; assert "d_center_mm" in out and "W705" not in out
    assert "E712" in out and "z_link" in out and "没有问题" not in out  # 网格行超差也点名，不是「没有问题」
    assert cli.main(["compare", str(ref), "--mode", "axes", "--mesh-tol-mm", "3"] + c) == 0
    capsys.readouterr(); assert cli.main(["compare", str(tmp_path / "missing.urdf")] + c) == 1 and "E702" in capsys.readouterr().out  # R10：参考不在
    ref.write_text("<robot", encoding="utf-8"); assert cli.main(["compare", str(ref)] + c) == 1 and "E701" in capsys.readouterr().out  # 参考不是合法 XML


def _built_arm(tmp_path):
    cfg = L.write_work("arm3", tmp_path); truth = L.SCENES["arm3"]()[2]
    assert cli.main(["build", "--config", str(cfg), "--until", "urdf"]) == 0
    loaded = config.load_config(cfg, Diagnostics())
    return cfg, loaded.output_dir / f"{loaded.robot.name}.urdf", truth

def _compare(cfg, ref_text, tmp_path, capsys, mode="axes", *extra):
    ref = tmp_path / "ref.urdf"; ref.write_text(ref_text, encoding="utf-8"); capsys.readouterr()
    code = cli.main(["compare", str(ref), "--mode", mode, "--config", str(cfg), *extra]); cap = capsys.readouterr()
    return code, cap.out + cap.err

def test_compare_with_no_common_joint_is_an_error_not_a_pass(tmp_path, capsys):
    cfg, built, truth = _built_arm(tmp_path)
    text = built.read_text(encoding="utf-8")
    for name in truth["joints"]:
        text = text.replace(f'<joint name="{name}"', f'<joint name="ref_{name}"')
    code, out = _compare(cfg, text, tmp_path, capsys)
    assert code == 1 and "E711" in out
    code, out = _compare(cfg, built.read_text(encoding="utf-8"), tmp_path, capsys, "frames", "--anchor", "no_such_link")
    assert code == 1 and "E711" in out                                   # anchor 不在两边也是 E711，不是未捕获的 ValueError

def test_compare_names_the_reference_joints_it_could_not_match(tmp_path, capsys):
    cfg, built, _truth = _built_arm(tmp_path)
    first = next(j.name for j in read_urdf(built).joints if j.type != "fixed")
    text = built.read_text(encoding="utf-8").replace(f'<joint name="{first}"', '<joint name="renamed_in_ref"')
    code, out = _compare(cfg, text, tmp_path, capsys)
    assert code == 0 and "W703" in out and "renamed_in_ref" in out and "E711" not in out

def test_compare_identical_copy_passes_in_both_modes(tmp_path, capsys):
    cfg, built, _truth = _built_arm(tmp_path)
    text = built.read_text(encoding="utf-8")
    assert _compare(cfg, text, tmp_path, capsys, "axes")[0] == 0 and _compare(cfg, text, tmp_path, capsys, "frames")[0] == 0

def _e712(out):
    return next((line for line in out.splitlines() if "E712" in line), "")

def test_compare_over_tolerance_says_how_many_rows_and_which(tmp_path, capsys):
    cfg, built, _truth = _built_arm(tmp_path)
    text = built.read_text(encoding="utf-8")
    moved = text.replace('<origin xyz="0.025000 0.000000 0.130000"', '<origin xyz="0.025000 0.000000 0.131000"')  # 参考里 joint2 比我们高 1 mm
    assert moved != text
    code, out = _compare(cfg, moved, tmp_path, capsys, "frames")
    line = _e712(out)
    assert code == 1 and "3 行超出容差" in line and all(n in line for n in ("link2", "link3", "tool0")) and "link1" not in line and "base_link" not in line
    assert "没有问题" not in out and "0 个错误" not in out and "1 个错误，0 个警告" in out  # 文字和退出码一致
    code, out = _compare(cfg, moved, tmp_path, capsys, "axes")  # axes 模式：joint2 和它下面的 joint3 的轴线离开了，joint1 没动
    line = _e712(out)
    assert code == 1 and "2 行超出容差" in line and "关节 joint2" in line and "关节 joint3" in line and "joint1" not in line
    assert "没有问题" not in out and "1 个错误，1 个警告" in out  # 警告是没有网格可比的 W705
    code, out = _compare(cfg, moved, tmp_path, capsys, "frames", "--tol-mm", "1.5")  # 放宽容差：过了，文字也说没有问题
    assert code == 0 and "E712" not in out and "没有问题" in out and "0 个错误，0 个警告" in out

def test_check_warns_about_a_zero_offset_outside_the_limit(tmp_path, capsys):
    cfgp = L.write_work("arm3", tmp_path); text = cfgp.read_text(encoding="utf-8")
    cfgp.write_text(text.replace('child = "link1"\n', 'child = "link1"\nzero_offset_deg = 171\n', 1), encoding="utf-8")  # joint1 的限位是 ±170
    assert cli.main(["check", "--config", str(cfgp)]) == 0                    # 警告不是错误
    out = capsys.readouterr().out
    assert "W101" in out and "joint[joint1].zero_offset_deg" in out and "171" in out and "0 个错误，2 个警告" in out

def test_check_prints_how_many_bodies_each_link_claimed(tmp_path, capsys):
    cfgp = L.write_work("arm3", tmp_path)
    assert cli.main(["check", "--config", str(cfgp)]) == 0
    lines = capsys.readouterr().out.splitlines()
    plan = model.load_plan(tmp_path / "cache" / "build" / "plan.json")
    start = lines.index("每个 link 认领的实体数：")
    block = lines[start + 1:start + 1 + len(plan.links)]
    assert block == [f"  {k.name}：{plan.claims.per_link.get(k.name, 0)}" for k in plan.links]
    assert any(l == "  tool0：0" for l in block) and any(l == "  link1：2" for l in block)       # 没认领任何实体的 link 也列出来，写 0
    assert lines[-1] == "0 个错误，1 个警告"                                                       # 最后一行还是「N 个错误，M 个警告」
    assert start < next(k for k, l in enumerate(lines) if l.startswith("共 "))                   # 数量在诊断之前
    cfgp.write_text(cfgp.read_text(encoding="utf-8").replace('parts = ["Wrist"]', 'parts = ["不存在的零件"]'), encoding="utf-8")
    assert cli.main(["check", "--config", str(cfgp)]) == 1
    assert "认领的实体数" not in capsys.readouterr().out                                          # plan 没做成（E201），旧的 plan.json 不算数



def test_compare_inertia_mode(tmp_path, capsys):
    import re
    cfg, ours, _truth = _built_arm(tmp_path); c = ["--config", str(cfg), "--mode", "inertia"]
    text = ours.read_text(encoding="utf-8"); assert "<inertial>" in text
    capsys.readouterr(); assert cli.main(["compare", str(ours)] + c) == 0
    out = capsys.readouterr().out; assert "d_mass_rel" in out and "d_principal_rel" in out
    heavy = tmp_path / "heavy.urdf"
    heavy.write_text(re.sub(r'<mass value="([^"]+)"/>', lambda m: f'<mass value="{float(m.group(1)) * 2}"/>', text), encoding="utf-8")
    assert cli.main(["compare", str(heavy)] + c) == 1 and "E712" in capsys.readouterr().out
    assert cli.main(["compare", str(heavy), "--mass-tol", "2"] + c) == 0
    bare = tmp_path / "bare.urdf"
    bare.write_text(re.sub(r"<inertial>.*?</inertial>", "", text, flags=re.S), encoding="utf-8")
    capsys.readouterr(); assert cli.main(["compare", str(bare)] + c) == 1 and "E711" in capsys.readouterr().out

def test_compare_inertia_when_our_urdf_has_no_inertial_says_so(tmp_path, capsys):      # F7
    import re
    cfg, ours, _truth = _built_arm(tmp_path); c = ["--config", str(cfg), "--mode", "inertia"]
    ref = tmp_path / "ref.urdf"; ref.write_text(ours.read_text(encoding="utf-8"), encoding="utf-8")
    ours.write_text(re.sub(r"<inertial>.*?</inertial>", "", ours.read_text(encoding="utf-8"), flags=re.S), encoding="utf-8")
    capsys.readouterr(); assert cli.main(["compare", str(ref)] + c) == 1
    out = capsys.readouterr().out
    assert "E711" in out and "一个 <inertial> 都没有" in out and "否（只生成填写材料）" in out and "改成和参考" not in out

def test_compare_inertia_anchor_cancels_a_reference_offset(tmp_path, capsys):
    cfg, ours, _truth = _built_arm(tmp_path); c = ["--config", str(cfg), "--mode", "inertia"]
    text = ours.read_text(encoding="utf-8"); root = read_urdf(ours).links[0]
    shifted = text.replace(f'<link name="{root}"', f'<link name="base_footprint"/><joint name="fp" type="fixed"><parent link="base_footprint"/><child link="{root}"/>'
                           f'<origin xyz="0.1 0 0" rpy="0 0 0"/></joint><link name="{root}"', 1)
    ref = tmp_path / "ref.urdf"; ref.write_text(shifted, encoding="utf-8")
    capsys.readouterr()
    assert cli.main(["compare", str(ref)] + c) == 1 and "E712" in capsys.readouterr().out     # 不给锚点：各自的根不同，质心差 100 mm
    assert cli.main(["compare", str(ref), "--anchor", root] + c) == 0

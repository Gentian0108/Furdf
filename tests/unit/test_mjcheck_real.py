"""真的用 MuJoCo 加载 Furdf 写出的文件（`MJ=1 tools/t` 才会跑；没装 mujoco 就整个跳过）。"""
import dataclasses
import json
import math
import random
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

mujoco = pytest.importorskip("mujoco")
import numpy as np  # noqa: E402  mujoco 自带 numpy

from fakes.scenes import extra, library as L  # noqa: E402
from furdf.core import mjcf, mjcheck  # noqa: E402
from furdf.core.diag import Diagnostics  # noqa: E402
from furdf.core.meshfmt import DaeWriter, dae_triangles, write_obj, write_stl  # noqa: E402
from furdf.core.model import Inertial, MeshRef, Mimic, MotorUse  # noqa: E402
from furdf.core.urdf import _urdf_fk, read_urdf, urdf_text  # noqa: E402
from furdf.core.vec import Frame, mat4_identity  # noqa: E402
from helpers.build import model_of  # noqa: E402

REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("底盘:1",), True)
INERT = {"base_link": Inertial(1.0, (1.0, 2.0, 3.0), (200.0, 250.0, 300.0, 7.0, 11.0, 13.0)),
         "shoulder_link": Inertial(0.5, (0.0, 0.0, 10.0), (50.0, 60.0, 70.0, -3.0, 5.0, -2.0)),
         "slide_link": Inertial(0.2, (5.0, 0.0, 0.0), (20.0, 25.0, 30.0, 1.0, 2.0, 3.0)),
         "wheel_link": Inertial(0.3, (0.0, 0.0, 0.0), (40.0, 40.0, 60.0, 0.0, 0.0, 0.0)),
         "tool_link": Inertial(0.05, (0.0, 0.0, 0.0), (1.0, 1.0, 1.0, 0.0, 0.0, 0.0))}
MESHED = ("base_link", "shoulder_link", "slide_link", "wheel_link", "tool_link")


def mix(tmp_path, zero=None):
    b, text = extra._mj_mix()
    m, d = model_of(tmp_path, b.build(), text)
    assert m is not None, d.format_text()
    m.plan.inertials.clear()
    m.plan.inertials.update(INERT)
    for name, v in (zero or {}).items():
        i = next(k for k, j in enumerate(m.joints) if j.name == name)
        m.joints[i] = dataclasses.replace(m.joints[i], zero_offset=v)
    return m


FACES = ((4, 6, 7, 5), (0, 1, 3, 2), (2, 3, 7, 6), (0, 4, 5, 1), (1, 5, 7, 3), (0, 2, 6, 4))     # 方块 8 个顶点（x、y、z 依次变化）的 6 个面，朝外逆时针


def solid_dae(path, center=(0, 0, 0), size=10.0):
    """闭合的方块（12 个三角形）：MuJoCo 要的是真的封闭网格，tests/helpers 里的 cube_dae 只有一个三角形。"""
    path.parent.mkdir(parents=True, exist_ok=True)
    h, w = size / 2, DaeWriter(path, (1, 1, 1, 1), 0.001)
    tris = []
    for a, b, c, d in FACES:
        tris += [((a, 0), (b, 0), (c, 0)), ((a, 0), (c, 0), (d, 0))]
    w.add([(center[0] + x, center[1] + y, center[2] + z) for x in (-h, h) for y in (-h, h) for z in (-h, h)], [(0, 0, 1)], tris)
    w.close()


def emit_text(m, out, obj_links=()):
    """照 mjcf 步骤写 URDF、STL、MJCF、场景（DAE 已经在 out/meshes 里）。"""
    robot = m.plan.robot
    (out / "meshes").mkdir(parents=True, exist_ok=True)
    (out / f"{robot}.urdf").write_text(urdf_text(m, out), encoding="utf-8")
    for dae in sorted((out / "meshes").glob("*.dae")):
        verts, tris = dae_triangles(dae)
        if dae.stem in obj_links:
            write_obj(dae.with_suffix(".obj"), verts, tris)
        else:
            write_stl(dae.with_suffix(".stl"), ((verts[a], verts[b], verts[c]) for a, b, c in tris))
    (out / f"{robot}.xml").write_text(mjcf.mjcf_text(m, Diagnostics(), obj_links=obj_links), encoding="utf-8")
    boxes = mjcf.link_boxes(m, out)
    (out / "scene.xml").write_text(mjcf.scene_text(m, mjcf.floor_height_m(m, boxes)[0], boxes), encoding="utf-8")


def emit(m, tmp_path):
    """替 Blender 给每个有网格的 link 写一个偏心的方块 DAE（放在自己的坐标系原点旁边，互不嵌套），再写其余文件。返回输出文件夹。"""
    out = tmp_path / "out"
    at = {k.name: k.cad_frame.origin for k in m.links}
    for k, n in enumerate(n for n, refs in m.plan.meshes.items() if refs):
        solid_dae(out / "meshes" / f"{n}.dae", center=tuple(o + c for o, c in zip(at[n], (3.0 + k, 4.0 - k, 5.0 + 2 * k))), size=10.0 + 3 * k)
    emit_text(m, out)
    return out


def run(m, tmp_path):
    d = Diagnostics()
    data = mjcheck.run_check(m, tmp_path / "out", tmp_path / "build", d, find=lambda tried=None, tick=None: [sys.executable])
    return data, d


def arm(tmp_path, zero=None):
    m = mix(tmp_path, zero)
    for n in MESHED:
        m.plan.meshes[n] = [REF]
    emit(m, tmp_path)
    return m


def eig(sym6):
    xx, yy, zz, xy, yz, xz = sym6
    return sorted(np.linalg.eigvalsh(np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])).tolist())


@pytest.mark.real_mujoco
def test_find_python_really_spawns_a_probe():
    py = mjcheck.find_python()
    assert py is not None and py[0]


def test_compiled_inertia_matches_urdf(tmp_path):
    m = arm(tmp_path)
    data, d = run(m, tmp_path)
    assert data["status"] == "ok", (data["messages"], d.format_text())
    doc = read_urdf(tmp_path / "out" / f"{m.plan.robot}.urdf")
    skip = set(mjcf.min_mass_links(m))
    checked = 0
    for i in doc.inertials.values():
        if i.link in skip:
            continue
        want, got = eig(i.inertia), data["principal_inertia"][i.link]
        assert got == pytest.approx(want, rel=1e-6), i.link
        assert data["mass_kg"][i.link] == pytest.approx(i.mass, rel=1e-6)
        checked += 1
    assert checked == len(INERT)


def test_mesh_boxes_match_urdf(tmp_path):
    zero = {"shoulder_joint": 0.5, "slide_joint": 12.0, "wheel_joint": 0.25}       # CAD 姿态 ≠ URDF 零位：探针必须按 CAD 姿态比
    m = arm(tmp_path, zero)
    data, d = run(m, tmp_path)
    assert data["status"] == "ok" and "E901" not in d.codes(), (data, d.format_text())
    assert set(data["box_diffs_mm"]) == set(MESHED)
    assert max(data["box_diffs_mm"].values()) < 0.01


def test_box_compare_ignores_collision_pieces(tmp_path):
    m = arm(tmp_path)
    out = tmp_path / "out"
    (out / "meshes" / "collision").mkdir()
    big = tmp_path / "big.dae"
    solid_dae(big, center=(3.0, 4.0, 5.0), size=20.0)        # 比 base_link 的显示方块（10 mm）大 10 mm，同中心
    verts, tris = dae_triangles(big)
    write_stl(out / "meshes" / mjcf.piece_file("base_link", 0), ((verts[a], verts[b], verts[c]) for a, b, c in tris))
    (out / f"{m.plan.robot}.xml").write_text(mjcf.mjcf_text(m, Diagnostics(), pieces={"base_link": 1}), encoding="utf-8")
    assert 'group="3"' in (out / f"{m.plan.robot}.xml").read_text(encoding="utf-8")
    data, d = run(m, tmp_path)
    assert data["status"] == "ok", (data["messages"], d.format_text())
    assert max(data["box_diffs_mm"].values()) < 0.01


def test_nonzero_zero_offset_would_fail_if_qpos0_were_used(tmp_path):
    m = arm(tmp_path, {"shoulder_joint": 0.5})
    boxes = mjcf.link_boxes(m, tmp_path / "out")
    zero_boxes = mjcf.link_boxes(dataclasses.replace(m, joints=[dataclasses.replace(j, zero_offset=0.0) for j in m.joints]), tmp_path / "out")
    moved = max(abs(a - b) for n in boxes for a, b in zip(boxes[n], zero_boxes[n])) * 1000
    assert moved > 1.0                                                              # 这个场景里两种姿态确实差得多，上面的测试才有意义


def test_fixed_arm_scene_is_stable(tmp_path):
    m = arm(tmp_path)
    data, d = run(m, tmp_path)
    assert data["status"] == "ok" and data["mujoco_version"] == mujoco.__version__, (data, d.format_text())
    assert not [x for x in d.items if x.code in ("W903", "E901", "E902")], d.format_text()
    assert data["sim"]["seconds"] == 2.0 and data["sim"]["max_linear_mps"] < 10 and data["sim"]["max_angular_rps"] < 100


def test_scene_uses_implicitfast_and_settles_from_both_starts(tmp_path):
    m = arm(tmp_path)
    compiled = mujoco.MjModel.from_xml_path(str(tmp_path / "out" / "scene.xml"))
    assert compiled.opt.integrator == mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    data, d = run(m, tmp_path)
    assert data["status"] == "ok" and not [x for x in d.items if x.code == "W903"], (data["messages"], d.format_text())
    for key in ("sim", "sim_load"):                                                  # CAD 姿态起跑，和 viewer 打开时的加载状态（关节全 0、ctrl = 0）起跑
        assert data[key]["seconds"] == 2.0 and data[key]["max_linear_mps"] < 0.01 and data[key]["max_angular_rps"] < 0.1, (key, data[key])


def test_own_scene_can_include_the_robot_and_add_a_plain_box(tmp_path):
    m = arm(tmp_path)
    m.plan.inertials.pop("base_link")                                               # 固定在世界上的 link 没有质量：带网格、没有 <inertial>
    out = tmp_path / "out"
    emit_text(m, out)
    mine = ('<mujoco><include file="{}"/><worldbody><body name="box" pos="1 0 1"><freejoint/><geom type="box" size=".01 .01 .01"/></body></worldbody></mujoco>')
    robot = f"{m.plan.robot}.xml"
    for name in (robot, "scene.xml"):
        (out / "mine.xml").write_text(mine.format(name), encoding="utf-8")
        got = mujoco.MjModel.from_xml_path(str(out / "mine.xml"))
        assert got.body("box").mass[0] == pytest.approx(0.008)                      # 2 cm 方块，MuJoCo 默认密度 1000 kg/m³
        assert got.body("base_link").mass[0] == 0                                   # 没给质量的 link 不会被 MuJoCo 按网格体积补上质量
        assert got.opt.cone == mujoco.mjtCone.mjCONE_ELLIPTIC and got.opt.impratio == 10


def test_unstable_scene_is_flagged(tmp_path):
    m = mix(tmp_path)                                                               # 没有网格；场景换成一个必然发散的摆（步长大、刚度高、显式积分）
    out = tmp_path / "out"
    out.mkdir()
    (out / "scene.xml").write_text(
        '<mujoco><option timestep="0.05" integrator="Euler"/><worldbody><body name="base_link"><joint name="shoulder_joint" type="hinge" axis="0 1 0"/>'
        '<geom type="capsule" size="0.02" fromto="0 0 0 0.5 0 0" mass="1"/></body></worldbody>'
        '<actuator><position joint="shoulder_joint" kp="100000"/></actuator></mujoco>', encoding="utf-8")
    data, d = run(m, tmp_path)
    assert data["status"] == "unstable" and d.codes() == ["W903"], (data["messages"], d.format_text())


def test_compile_error_reports_mujoco_message(tmp_path):
    m = arm(tmp_path)
    (tmp_path / "out" / "scene.xml").write_text('<mujoco><worldbody><nosuchtag/></worldbody></mujoco>', encoding="utf-8")
    data, d = run(m, tmp_path)
    assert data["status"] == "compile_error" and d.codes() == ["E902"] and "nosuchtag" in d.items[0].message


def car(tmp_path):
    """四轮小车：footprint 根（无质量）+ 焊着的底盘 + 四个 continuous 轮子；网格是贴地的方块，碰撞开。"""
    s, text, _ = L.wheeled()
    m, d = model_of(tmp_path, s, text, ground_lowest_mm=2.0)
    assert m is not None, d.format_text()
    g = m.ground_height_mm
    m.plan.inertials.clear()
    m.plan.inertials["base_link"] = Inertial(2.0, (0.0, 0.0, 0.0), (5000.0, 5000.0, 8000.0, 0.0, 0.0, 0.0))
    for n in ("wheel_1", "wheel_2", "wheel_3", "wheel_4"):
        m.plan.inertials[n] = Inertial(0.3, (0.0, 0.0, 0.0), (400.0, 400.0, 400.0, 0.0, 0.0, 0.0))
    spots = {"base_link": (0, 0, g + 80, 100), "wheel_1": (170, -150, g + 20, 40), "wheel_2": (170, 150, g + 20, 40),
             "wheel_3": (-170, -150, g + 20, 40), "wheel_4": (-170, 150, g + 20, 40)}
    out = tmp_path / "out"
    for n, (x, y, z, size) in spots.items():
        m.plan.meshes[n] = [REF]
        solid_dae(out / "meshes" / f"{n}.dae", (x, y, z), size)
    emit_text(m, out)
    return m


def test_free_base_rests_on_floor(tmp_path):
    m = car(tmp_path)
    assert mjcf.base_kind(m)[0] == "free" and mjcf.min_mass_links(m) == []          # 焊着的底盘有质量：footprint 不用补最小质量
    data, d = run(m, tmp_path)
    assert data["status"] == "ok" and not [x for x in d.items if x.code in ("W903", "E901", "E902")], (data, d.format_text())
    sim = data["sim"]
    assert abs(sim["root_z_m"] - sim["root_start_z_m"]) < 0.005 and sim["root_speed_mps"] < 0.01


def test_all_fixed_robot_compiles(tmp_path):
    m = mix(tmp_path)
    m.joints = [dataclasses.replace(j, type="fixed", axis=None, limit=None, mimic=None) for j in m.joints]
    for n in MESHED:
        m.plan.meshes[n] = [REF]
    emit(m, tmp_path)
    assert "<actuator>" not in (tmp_path / "out" / f"{m.plan.robot}.xml").read_text(encoding="utf-8")
    data, d = run(m, tmp_path)
    assert data["status"] == "ok" and not [x for x in d.items if x.code in ("W903", "E901", "E902")], (data, d.format_text())


def test_euler_xyz_equals_urdf_rpy(tmp_path):
    m = mix(tmp_path)
    rpys = [(0.3, -0.5, 0.8), (-1.2, 0.4, 0.1), (0.7, 1.1, -0.9), (2.0, -0.3, 0.6), (0.1, 0.2, 0.3)]
    joints, k = [], 0
    for j in m.joints:
        j = dataclasses.replace(j, mimic=None)
        if j.type != "fixed" or j.name == "marker_joint":
            j = dataclasses.replace(j, origin=Frame.from_xyz_rpy((10.0 * (k + 1), -5.0, 20.0), rpys[k % len(rpys)]))
            k += 1
        joints.append(j)
    m.joints = joints
    out = emit(m, tmp_path)
    doc = read_urdf(out / f"{m.plan.robot}.urdf")
    q = {j.name: 0.3 * (n + 1) for n, j in enumerate(doc.joints) if j.type in ("revolute", "continuous")}
    q.update({j.name: 0.01 for j in doc.joints if j.type == "prismatic"})
    want = _urdf_fk(doc, q)
    mm = mujoco.MjModel.from_xml_path(str(out / "scene.xml"))
    dd = mujoco.MjData(mm)
    for name, v in q.items():
        dd.qpos[mm.jnt_qposadr[mujoco.mj_name2id(mm, mujoco.mjtObj.mjOBJ_JOINT, name)]] = v
    mujoco.mj_forward(mm, dd)
    assert len(want) >= 6
    for link, fr in want.items():
        b = mujoco.mj_name2id(mm, mujoco.mjtObj.mjOBJ_BODY, link)
        mat = fr.to_mat4()
        r = np.array([[mat[0], mat[1], mat[2]], [mat[4], mat[5], mat[6]], [mat[8], mat[9], mat[10]]])
        got = dd.xmat[b].reshape(3, 3)
        ang = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(r.T @ got) - 1.0) / 2.0))))
        assert ang < 0.001, (link, ang)
        assert np.allclose(dd.xpos[b], [mat[3], mat[7], mat[11]], atol=1e-6), link


def test_obj_meshes_load_with_right_units(tmp_path):
    zero = {"shoulder_joint": 0.5, "slide_joint": 12.0}
    m = arm(tmp_path, zero)
    out = tmp_path / "out"
    for p in (out / "meshes").glob("*.stl"):
        p.unlink()
    emit_text(m, out, obj_links={"base_link", "slide_link"})        # 模拟这两个 link 面数超限
    assert (out / "meshes" / "base_link.obj").is_file() and not (out / "meshes" / "base_link.stl").exists()
    data, d = run(m, tmp_path)
    assert data["status"] == "ok" and "E901" not in d.codes(), (data, d.format_text())
    assert max(data["box_diffs_mm"].values()) < 0.01


def test_fixed_base_excludes_compile_in_mujoco(tmp_path):
    m = arm(tmp_path)
    want = mjcf.contact_excludes(m)
    assert want
    mdl = mujoco.MjModel.from_xml_path(str(tmp_path / "out" / "scene.xml"))
    assert mdl.nexclude == len(want)
    got = {frozenset((mujoco.mj_id2name(mdl, mujoco.mjtObj.mjOBJ_BODY, int(s) >> 16), mujoco.mj_id2name(mdl, mujoco.mjtObj.mjOBJ_BODY, int(s) & 0xFFFF)))
           for s in mdl.exclude_signature}
    assert got == {frozenset(p) for p in want}              # MuJoCo 把每对存成 (小号 << 16 | 大号)，顺序不用管


PIECE_BOX_TOL_MM = 0.5          # 碰撞块的世界包围盒允许超出显示网格包围盒的量（计划 10 Global Constraints）


@pytest.mark.real_coacd
def test_real_pieces_inside_display_box(tmp_path):
    """U 形网格完整构建一次：mujoco_check 通过，每个 link 的碰撞块不超出显示网格的包围盒。"""
    import furdf
    from furdf.core import cli, model, pipeline
    from helpers.voxel import U_CELLS, write_mesh_dae
    from fakes.scenes import library
    pytest.importorskip("coacd")
    cfg = library.write_work("arm3", tmp_path)
    assert cli.main(["build", "--config", str(cfg), "--until", "plan"]) == 0
    plan = model.load_plan(tmp_path / "cache" / "build" / "plan.json")
    links = [n for n, refs in plan.meshes.items() if refs]
    for n in links:
        write_mesh_dae(tmp_path / "meshes" / f"{n}.dae", U_CELLS, size=10.0)
    pipeline.reset(); pipeline.register_core_steps()
    ctx = pipeline.make_context(cfg, Path(furdf.__file__).resolve().parents[1], False)
    ok = pipeline.run_pipeline(ctx)
    pipeline.reset()
    assert ok, ctx.diags.format_text()
    chk = json.loads((tmp_path / "cache" / "build" / "mujoco_check.json").read_text(encoding="utf-8"))
    assert chk["status"] == "ok", chk
    mdl = mujoco.MjModel.from_xml_path(str(tmp_path / "scene.xml"))
    data = mujoco.MjData(mdl)
    mujoco.mj_forward(mdl, data)
    lo, hi = {}, {}
    for g in range(mdl.ngeom):
        if mdl.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or int(mdl.geom_group[g]) not in (2, 3):
            continue
        mesh = int(mdl.geom_dataid[g])
        v = mdl.mesh_vert[mdl.mesh_vertadr[mesh]:mdl.mesh_vertadr[mesh] + mdl.mesh_vertnum[mesh]]
        w = v @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g]
        side = lo if mdl.geom_group[g] == 2 else hi
        body = int(mdl.geom_bodyid[g])
        cur = side.setdefault((body, "min"), w.min(axis=0)), side.setdefault((body, "max"), w.max(axis=0))
        side[(body, "min")], side[(body, "max")] = np.minimum(cur[0], w.min(axis=0)), np.maximum(cur[1], w.max(axis=0))
    pieces = {k[0] for k in hi}
    assert pieces and pieces == {k[0] for k in lo}
    tol = PIECE_BOX_TOL_MM * 1e-3
    for b in pieces:
        assert (hi[(b, "min")] >= lo[(b, "min")] - tol).all() and (hi[(b, "max")] <= lo[(b, "max")] + tol).all(), mujoco.mj_id2name(mdl, mujoco.mjtObj.mjOBJ_BODY, b)


def spun(rng):
    """随机的合法质量和惯量张量：几个质点（坐标取 10 mm 的整数倍，写进 MJCF 的 6 位有效数字装得下）。"""
    m = rng.randrange(1, 10) / 10
    pts = [[10 * rng.randrange(-5, 6) for _ in range(3)] for _ in range(3)]
    t = [sum(m * ((x * x + y * y + z * z) * (a == b) - (x, y, z)[a] * (x, y, z)[b]) for x, y, z in pts)
         for a, b in ((0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (0, 2))]
    com = tuple(float(rng.randrange(-60, 61)) for _ in range(3))
    return Inertial(m, com, tuple(float(round(v)) for v in t))


def load_scene(name, tmp_path, rng):
    if name in ("mj_mix", "mj_mix_tilted"):
        b, text = extra._mj_mix()
        m, d = model_of(tmp_path, b.build(), text)
    else:
        s, text, _ = getattr(L, name.removesuffix("_coupled"))()
        m, d = model_of(tmp_path, s, text, ground_lowest_mm=2.0)
    assert m is not None, d.format_text()
    if name == "mj_mix_tilted":                                       # 轴和关节原点都转歪
        axes = [(0.6, 0.8, 0.0), (0.0, 0.6, 0.8), (0.48, 0.6, 0.64), (-0.8, 0.0, 0.6)]
        for k, j in enumerate(m.joints):
            o = j.origin.rotated(axes[(k + 1) % 4], 0.4 + 0.3 * k).translated((10.0 * k, -20.0, 30.0))
            m.joints[k] = dataclasses.replace(j, origin=o, axis=None if j.type == "fixed" else axes[k % 4])
    if name.endswith("_coupled"):                                     # 后面的关节全跟第一个：从动在主动的子树里
        moving = [k for k, j in enumerate(m.joints) if j.type != "fixed"]
        for n, k in enumerate(moving[1:]):
            m.joints[k] = dataclasses.replace(m.joints[k], mimic=Mimic(m.joints[moving[0]].name, (-1.0) ** n, 0.0))
    m.plan.meshes.clear()                                             # 不要网格文件
    m.plan.inertials.clear()
    m.plan.inertials.update({k.name: spun(rng) for k in m.links})
    return m


@pytest.mark.parametrize("name", ["mj_mix", "mj_mix_tilted", "arm3", "gantry", "wheeled", "gripper", "messy", "arm3_coupled"])
def test_joint_load_bounds_every_pose_and_gravity_direction(name, tmp_path):
    rng = random.Random(name)
    m = load_scene(name, tmp_path, rng)
    mj = mujoco.MjModel.from_xml_string(mjcf.mjcf_text(m, Diagnostics()))
    d = mujoco.MjData(mj)
    joints = {j.name: j for j in m.joints if j.type != "fixed"}
    ids = {n: mujoco.mj_name2id(mj, mujoco.mjtObj.mjOBJ_JOINT, n) for n in joints}
    kids = mjcf._kids(m)

    def rigid(link):
        return all(c.type == "fixed" and rigid(c.child) for c in kids.get(link, ()))

    def followers(master):                                            # (从动关节, 倍数)，连着跟的也算
        for f in m.joints:
            if f.mimic is not None and f.mimic.joint == master:
                k = mjcf._mimic_coef(f, joints[master])
                yield f.name, k
                yield from ((n, k * q) for n, q in followers(f.name))

    roots = [n for n, j in joints.items() if j.mimic is None]
    load = {n: mjcf.joint_load(m, n) for n in roots}
    exact = [n for n in roots if rigid(joints[n].child) and not list(followers(n))]
    for _ in range(200):
        for n, j in joints.items():
            lo, hi = mj.jnt_range[ids[n]] if j.type != "continuous" else (-math.pi, math.pi)
            d.qpos[mj.jnt_qposadr[ids[n]]] = rng.uniform(lo, hi)
        g = np.array([rng.gauss(0, 1) for _ in range(3)])
        mj.opt.gravity[:] = 9.81 * g / np.linalg.norm(g)
        d.qvel[:] = 0
        mujoco.mj_forward(mj, d)
        for n in roots:
            t = np.zeros(mj.nv)                                       # 主动走 1，各关节走多少
            for name, k in [(n, 1.0), *followers(n)]:
                t[mj.jnt_dofadr[ids[name]]] = k
            out = np.zeros(mj.nv)
            mujoco.mj_mulM(mj, d, out, t)
            inertia = t @ out - (t * t) @ mj.dof_armature             # 执行器补的 armature 不算零件的惯量
            gravity = abs(t @ d.qfrc_bias)
            assert inertia <= load[n][0] * (1 + 1e-6), (n, inertia, load[n])
            assert gravity <= load[n][1] * (1 + 1e-6) + 1e-12, (n, gravity, load[n])
            if n in exact:
                assert inertia == pytest.approx(load[n][0], rel=1e-6), n


def pair(tmp_path, kind, nested, master_kg, follower_kg, mult, reach=60.0):
    """主动 + 从动两节杆（长 60 mm，绕 +Y，重力向下）；nested：从动装在主动上，否则两个并排装在底座上。kind：主动关节类型。"""
    m = mix(tmp_path)
    base = next(j for j in m.joints if j.name == "shoulder_joint")
    slide = kind == "prismatic"
    master = dataclasses.replace(base, name="m", type=kind, parent="base_link", child="shoulder_link", mimic=None, zero_offset=0.0,
                                 origin=Frame.identity(), axis=(1.0, 0.0, 0.0) if slide else (0.0, 1.0, 0.0),
                                 limit=dataclasses.replace(base.limit, lower=-30.0 if slide else -1.5, upper=30.0 if slide else 1.5, effort=1000.0))     # 力矩限幅放宽，只看稳不稳
    follower = dataclasses.replace(base, name="f", parent="shoulder_link" if nested else "base_link", child="wheel_link",
                                   mimic=Mimic("m", mult, 0.0), zero_offset=0.0, axis=(0.0, 1.0, 0.0),
                                   origin=Frame.identity().translated((60.0, 0.0, 0.0) if nested else (0.0, 100.0, 0.0)))
    m.joints[:] = [master, follower]
    m.links[:] = [k for k in m.links if k.name in ("base_link", "shoulder_link", "wheel_link")]
    m.plan.meshes.clear()
    m.plan.inertials.clear()
    for name, kg, length in (("shoulder_link", master_kg, 60.0), ("wheel_link", follower_kg, reach)):
        side, end = kg * 20.0 ** 2 / 6, kg * (length ** 2 + 20.0 ** 2) / 12
        m.plan.inertials[name] = Inertial(kg, (length / 2, 0.0, 0.0), (side, end, end, 0.0, 0.0, 0.0))
    return m


@pytest.mark.parametrize("case", [("revolute", False, 0.05, 0.3, 2.0), ("revolute", False, 0.03, 0.3, -1.0), ("revolute", False, 0.15, 0.3, 2.0),
                                  ("prismatic", False, 0.3, 0.5, -3.0, 200.0), ("revolute", True, 0.03, 0.25, -3.0),
                                  ("revolute", True, 0.02, 0.2, 5.0), ("revolute", True, 0.095, 0.02, 0.5)], ids=str)
@pytest.mark.parametrize("hz", [5.0, 20.0])
def test_mimic_actuator_settles(case, hz, tmp_path):
    """主动轻、从动重时默认执行器不能把场景震散：加载状态起跑 5 秒，最后 1 秒要停住。"""
    m = pair(tmp_path, *case)
    m.plan.mujoco["response_hz"] = hz
    settles(m)


def settles(m):
    mj = mujoco.MjModel.from_xml_string(mjcf.mjcf_text(m, Diagnostics()))
    for step in (0.002, 0.005):
        mj.opt.timestep = step
        d, peak = mujoco.MjData(mj), 0.0
        for n in range(round(5.0 / step)):
            mujoco.mj_step(mj, d)
            assert d.warning[mujoco.mjtWarning.mjWARN_BADQACC].number == 0, (step, n)
            if n * step >= 4.0:
                peak = max(peak, float(np.abs(d.qvel).max()))
        assert peak < 0.1, (step, peak)


def test_light_middle_joint_of_a_mimic_chain_settles(tmp_path):
    """m 带 f，f 再带 g：中间的 f 很轻、末端很重。f 自己也是主动，一样要补 armature。"""
    (tmp_path / "more").mkdir()
    m = pair(tmp_path, "revolute", False, 0.1, 0.01, 1.0)
    f = next(j for j in m.joints if j.name == "f")
    m.joints.append(dataclasses.replace(f, name="g", child="slide_link", mimic=Mimic("f", 2.0, 0.0), origin=f.origin.translated((0.0, 100.0, 0.0))))
    m.links.append(next(k for k in mix(tmp_path / "more").links if k.name == "slide_link"))
    m.plan.inertials["slide_link"] = Inertial(1.0, (60.0, 0.0, 0.0), (70.0, 1300.0, 1300.0, 0.0, 0.0, 0.0))
    arms = mjcf.joint_armature(m)
    g_load = 4 * mjcf._own_load(m, "g")[0]
    assert arms["f"] == pytest.approx(g_load) and arms["m"] == pytest.approx(mjcf._own_load(m, "f")[0] + g_load)
    row = next(r for r in mjcf.actuator_table(m, Diagnostics()) if r["joint"] == "m")
    assert row["armature"] == arms
    assert row["kv"] == pytest.approx(2 * (row["kp"] * (mjcf.joint_load(m, "m")[0] + arms["m"] + arms["f"])) ** 0.5)
    settles(m)


def test_coupled_inertia_needs_the_cross_terms(tmp_path):
    """从动装在主动上、同向转：执行器看到的惯量 TᵀMT 超过两个对角项之和，但不超过 joint_load 给的上界。"""
    m = pair(tmp_path, "revolute", True, 0.1, 0.1, 1.0)
    mj = mujoco.MjModel.from_xml_string(mjcf.mjcf_text(m, Diagnostics()))
    d, t, out = mujoco.MjData(mj), np.ones(mj.nv), np.zeros(mj.nv)
    mujoco.mj_forward(mj, d)                                          # 读数 0：两节伸直
    mujoco.mj_mulM(mj, d, out, t)
    true = t @ out - mj.dof_armature.sum()
    plain = sum(mjcf._own_load(m, n)[0] for n in ("m", "f"))
    assert plain * 1.2 < true <= mjcf.joint_load(m, "m")[0] * (1 + 1e-6), (plain, true)


# ---------------------------------------------------------------- 电机型号

SMALL = MotorUse("test_motor", "verified", 0.2, math.radians(600), "motor", "motor", 0.001, "测试", "测试")


def car_with_motors(tmp_path):
    m = car(tmp_path)
    for j in m.joints:
        if j.type == "continuous":
            j.motor = SMALL
    return m


def test_wheel_with_motor_reaches_speed_and_respects_limits(tmp_path):
    m = car_with_motors(tmp_path)
    emit_text(m, tmp_path / "out")
    mj = mujoco.MjModel.from_xml_path(str(tmp_path / "out" / "scene.xml"))
    mj.opt.gravity[:] = 0
    wheels = [mj.jnt_dofadr[mujoco.mj_name2id(mj, mujoco.mjtObj.mjOBJ_JOINT, j.name)] for j in m.joints if j.type == "continuous"]
    assert len(wheels) == 4 and mj.nu == 4
    for target in (5.0, 20.0):
        d, force, speed = mujoco.MjData(mj), 0.0, 0.0
        d.qpos[2] += 1.0                                          # 自由底座抬离地面
        d.ctrl[:] = target
        for _ in range(round(2.0 / mj.opt.timestep)):
            mujoco.mj_step(mj, d)
            force = max(force, float(np.abs(d.actuator_force).max()))
            speed = max(speed, float(np.abs(d.qvel[wheels]).max()))
        assert d.ncon == 0
        if target == 5.0:
            assert np.abs(d.qvel[wheels]).min() >= 4.75, d.qvel[wheels]
        else:
            assert speed <= 10.472 and np.abs(d.qvel[wheels]).min() > 9.9, (speed, d.qvel[wheels])     # 指令超过最高转速：按最高转速转
            assert 0.19 < force <= 0.2, force                      # 起步时顶到最大力矩


def test_mujoco_reads_wheel_urdf_as_unlimited(tmp_path):
    m = car_with_motors(tmp_path)
    m.plan.meshes.clear()                                          # MuJoCo 读不了 .dae
    text = urdf_text(m, tmp_path / "out")
    assert text.count("<limit effort=") == 4
    mj = mujoco.MjModel.from_xml_string(text)
    assert mj.njnt == 4 and not mj.jnt_limited.any()


@pytest.mark.parametrize("nested", [False, True])
def test_mimic_master_with_motor_settles(nested, tmp_path):
    m = pair(tmp_path, "revolute", nested, 0.03, 0.25, -3.0)
    next(j for j in m.joints if j.name == "m").motor = dataclasses.replace(SMALL, armature=0.028)
    assert float(ET.fromstring(mjcf.mjcf_text(m, Diagnostics())).find(".//joint[@name='m']").get("armature")) > 0.028
    settles(m)

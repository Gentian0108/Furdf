"""0.9.6 全向移动底盘端到端集成测试：
TOML 配置 -> [[mirror]] 左右+前后四轮展开 -> cli check/build 完整流水线 ->
干净 4 轮 .urdf（零被动滚子 / 零虚拟平面关节污染，与无 [mujoco] 基线逐字节一致）+
MJCF (<robot>.xml / scene.xml) + <robot>_preview.html（胶囊滚子碰撞网格 payload 与 JS 语法校验）+
report.md / report.json + 真实 MuJoCo 4.2.0 在 37° 世界航向角下的全向行驶（前进 / 横移 / 原地自转）：
1) [mujoco] base = "planar"（planar_x / planar_y / planar_yaw 速度执行器 + 地面碰撞排除 + 动态障碍物真实碰撞）；
2) [[mujoco.wheel]] kind = "omni"（45° X 形四轮全向底盘，16 胶囊滚子/轮）；
3) [[mujoco.wheel]] kind = "mecanum"（平行轴四角麦轮底盘，sense = "outward" 轴向，自动象限 ±45° 与显式偏角镜像翻号）；
4) 凹槽底盘真实 CoACD 凸分解与 [[mujoco.wheel]] 轮子自动跳过 CoACD 协同验证。
"""
from __future__ import annotations

import json
import math
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

import furdf
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import cli, decomp, meshfmt, mjcf, model, urdf, vec
from helpers.private import private_words, sensor_words
from helpers.urdf_rules import lint_urdf_text
from unit.test_guards import calls_without_encoding


def _write_work_scene(work: Path, *, layout: str = "parallel", concave_chassis: bool = False) -> None:
    """用 SceneBuilder.write_cache 在 work/cache/ 下写出 structure.json、manifest.jsonl、export.json 与原始 STL 网格。"""
    b = SceneBuilder("omni_rig_096")
    if concave_chassis:
        chassis_bodies = [
            box((220.0, 180.0, 16.0), center=(0.0, 0.0, -12.0), name="底板", density_g_cm3=5.5),
            box((220.0, 24.0, 28.0), center=(0.0, 78.0, 10.0), name="左立壁", density_g_cm3=5.5),
            box((220.0, 24.0, 28.0), center=(0.0, -78.0, 10.0), name="右立壁", density_g_cm3=5.5),
        ]
    else:
        chassis_bodies = [box((220.0, 180.0, 40.0), density_g_cm3=3.79)]
    c_chassis = b.component("Chassis_Base", chassis_bodies)
    c_turret = b.component("Turret_Head", [cyl(24.0, 40.0, axis="z", density_g_cm3=11.0)])

    b.place(c_chassis, xyz=(0.0, 0.0, 75.0), index=1)
    b.place(c_turret, xyz=(20.0, 0.0, 125.0), index=1)

    if layout == "x45":
        arm_r = 180.0
        for tag, az_deg in (("FL_Wheel", 45.0), ("FR_Wheel", -45.0), ("RL_Wheel", 135.0), ("RR_Wheel", -135.0)):
            cw = b.component(tag, [
                cyl(50.0, 26.0, axis="x", density_g_cm3=1.70),
                box((6.0, 14.0, 14.0), center=(-16.0, 0.0, 0.0), name="内轮毂", density_g_cm3=1.70),
            ])
            az = math.radians(az_deg)
            b.place(cw, xyz=(arm_r * math.cos(az), arm_r * math.sin(az), 50.0), rpy_deg=(0.0, 0.0, az_deg), index=1)
    else:
        lx, ly = 140.0, 130.0
        for tag, wx, wy in (("FL_Wheel", lx, ly), ("FR_Wheel", lx, -ly), ("RL_Wheel", -lx, ly), ("RR_Wheel", -lx, -ly)):
            cw = b.component(tag, [
                cyl(50.0, 36.0, axis="y", density_g_cm3=1.40),
                box((14.0, 6.0, 14.0), center=(0.0, -21.0, 0.0), name="内轮毂", density_g_cm3=1.40),
            ])
            b.place(cw, xyz=(wx, wy, 50.0), rpy_deg=(0.0, 0.0, 0.0 if wy > 0 else 180.0), index=1)

    b.write_cache(work / "cache", segments=32)


def _assemble_daes_from_cache(plan: model.BuildPlan, cache_meshes: Path, out_meshes: Path, build_dir: Path) -> None:
    """将 cache/meshes 下的原始 STL 按 plan.meshes 装配成各 link 的 DAE 与 mesh_stats.json。"""
    out_meshes.mkdir(parents=True, exist_ok=True)
    build_dir.mkdir(parents=True, exist_ok=True)
    colors = {k.name: k.color or (0.7, 0.7, 0.7, 1.0) for k in plan.links}
    lowest_z: float | None = None
    links_stat: list[dict] = []
    for link_name, refs in plan.meshes.items():
        if not refs:
            continue
        base_rgba = colors.get(link_name, (0.7, 0.7, 0.7, 1.0))
        dae_path = out_meshes / f"{link_name}.dae"
        with meshfmt.DaeWriter(dae_path, base_rgba, 0.001) as w:
            for ref in refs:
                recs = meshfmt.read_stl(cache_meshes / ref.file)
                verts: list[tuple[float, float, float]] = []
                norms: list[tuple[float, float, float]] = []
                tris: list[tuple[tuple[int, int], tuple[int, int], tuple[int, int]]] = []
                for rec in meshfmt.REC.iter_unpack(recs):
                    p0 = vec.mat4_apply(ref.transform, (rec[3] * ref.unit_mm, rec[4] * ref.unit_mm, rec[5] * ref.unit_mm))
                    p1 = vec.mat4_apply(ref.transform, (rec[6] * ref.unit_mm, rec[7] * ref.unit_mm, rec[8] * ref.unit_mm))
                    p2 = vec.mat4_apply(ref.transform, (rec[9] * ref.unit_mm, rec[10] * ref.unit_mm, rec[11] * ref.unit_mm))
                    if ref.ground:
                        for pt in (p0, p1, p2):
                            hz = vec.dot(pt, plan.up)
                            lowest_z = hz if lowest_z is None else min(lowest_z, hz)
                    if ref.mirrored:
                        p1, p2 = p2, p1
                    n_raw = vec.cross(vec.sub(p1, p0), vec.sub(p2, p0))
                    ln = vec.length(n_raw)
                    n = (n_raw[0] / ln, n_raw[1] / ln, n_raw[2] / ln) if ln > 1e-12 else (0.0, 0.0, 1.0)
                    vi = len(verts)
                    ni = len(norms)
                    verts.extend((p0, p1, p2))
                    norms.append(n)
                    tris.append(((vi, ni), (vi + 1, ni), (vi + 2, ni)))
                w.add(verts, norms, tris, rgba=ref.color or base_rgba)
            nt = w.close()
        links_stat.append({"name": link_name, "tri": nt, "dae": f"meshes/{link_name}.dae"})
    (build_dir / "mesh_stats.json").write_text(
        json.dumps({"format": "furdf.mesh_stats", "version": 1, "parts": [], "links": links_stat, "ground_lowest_mm": lowest_z, "lowest_parts": []}),
        encoding="utf-8",
    )


def _run_cli_pipeline(work: Path, toml_text: str, capsys) -> Path:
    cfg_path = work / "robot_096.toml"
    cfg_path.write_text(toml_text, encoding="utf-8")
    capsys.readouterr()
    rc_chk = cli.main(["check", "--config", str(cfg_path)])
    out_chk = capsys.readouterr().out
    assert rc_chk == 0, out_chk

    plan_obj = model.load_plan(work / "cache" / "build" / "plan.json")
    _assemble_daes_from_cache(plan_obj, work / "cache" / "meshes", work / "meshes", work / "cache" / "build")

    capsys.readouterr()
    rc_bld = cli.main(["build", "--config", str(cfg_path), "--force"])
    out_bld = capsys.readouterr().out
    assert rc_bld == 0, out_bld
    return cfg_path


def _extract_html_payload_and_check_js(html_path: Path, tmp_path: Path) -> dict:
    html_txt = html_path.read_text(encoding="utf-8")
    assert "http://" not in html_txt and "https://" not in html_txt and "fetch(" not in html_txt
    m_json = re.search(r'<script\s+type="application/json"\s+id="furdf-payload">(.*?)</script>', html_txt, re.S)
    assert m_json is not None
    payload = json.loads(m_json.group(1))
    assert payload["robot"]["version"] == furdf.__version__ == "0.9.8"

    node_exe = shutil.which("node")
    if node_exe is not None:
        m_js = re.search(r"<script>\n(.*?)</script>\s*</body>", html_txt, re.S)
        assert m_js is not None
        js_file = tmp_path / f"{html_path.stem}_check.js"
        js_file.write_text(m_js.group(1), encoding="utf-8")
        proc = subprocess.run([node_exe, "--check", str(js_file)], capture_output=True, text=True, encoding="utf-8", check=False)
        assert proc.returncode == 0, proc.stderr
    return payload


def _quat_z(yaw_rad: float) -> tuple[float, float, float, float]:
    return (math.cos(0.5 * yaw_rad), 0.0, 0.0, math.sin(0.5 * yaw_rad))


def _body_yaw(xmat_9) -> float:
    return math.atan2(float(xmat_9[3]), float(xmat_9[0]))


def _angle_diff(a: float, b: float) -> float:
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def _assert_no_mj_warnings(mujoco, data) -> None:
    warned = [(mujoco.mjtWarning(i).name, int(data.warning[i].number))
              for i in range(len(data.warning)) if data.warning[i].number > 0]
    assert warned == [], f"MuJoCo 仿真出现警告：{warned}"


def _base_mirrored_toml(robot_name: str, *, base_collision: str = '"box"', mujoco_extra: str = "") -> str:
    return f"""[robot]
name = "{robot_name}"
output = "."
front = "+X"
up = "+Z"

[base]
link = "base_link"
footprint = true
ground = "lowest_point"

[[link]]
name = "base_link"
parts = ["Chassis_Base"]
collision = {base_collision}

[[link]]
name = "turret_link"
parts = ["Turret_Head"]
collision = "cylinder"

[[link]]
name = "fl_wheel_link"
parts = ["FL_Wheel"]
collision = "cylinder"

[[joint]]
name = "turret_joint"
type = "revolute"
parent = "base_link"
child = "turret_link"
axis = {{ feature = "largest_cylinder", part = "Turret_Head", direction = "+Z" }}
origin = {{ on_axis_at = {{ feature = "bbox_center", part = "Turret_Head" }} }}
motor = "dm_j4310p_24v"
limit = {{ lower_deg = -120, upper_deg = 120 }}
damping = 0.2

[[joint]]
name = "fl_wheel_joint"
type = "continuous"
parent = "base_link"
child = "fl_wheel_link"
axis = {{ feature = "largest_cylinder", part = "FL_Wheel", sense = "outward" }}
origin = {{ on_axis_at = {{ feature = "bbox_center", part = "FL_Wheel" }} }}
motor = "robstride_rs02_48v"
damping = 0.01

[[pose]]
name = "turret_ready"
default = true
joints = {{ turret_joint = 20.0 }}

[[mirror]]
across = "left_right"
from = "fl_"
to = "fr_"
part_replace = [["FL_", "FR_"]]

[[mirror]]
across = "front_back"
pairs = [["fl_", "rl_"], ["fr_", "rr_"]]
part_replace = [["FL_", "RL_"], ["FR_", "RR_"]]

{mujoco_extra}
"""


def test_integration_096_hygiene():
    this_file = Path(__file__).resolve()
    txt = this_file.read_text(encoding="utf-8")
    assert private_words(txt) == []
    assert sensor_words(txt) == []
    assert calls_without_encoding(this_file) == []


@pytest.mark.real_mujoco
def test_integration_096_planar_base_e2e_pipeline_and_mujoco_37deg(tmp_path, capsys):
    """Mode 1 端到端：TOML + [[mirror]] + [mujoco] base="planar" -> URDF 零改动 + MJCF + HTML + report + 37° 全向行驶。"""
    mujoco = pytest.importorskip("mujoco")

    # 先构建不写 [mujoco] 的基线 URDF，确认 base="planar" 不改动 URDF 任何一个字节
    work_plain = tmp_path / "work_plain"
    _write_work_scene(work_plain, layout="parallel")
    _run_cli_pipeline(work_plain, _base_mirrored_toml("holo_planar"), capsys)
    baseline_urdf = (work_plain / "holo_planar.urdf").read_text(encoding="utf-8")

    work = tmp_path / "work_planar"
    _write_work_scene(work, layout="parallel")
    mj_block = """[mujoco]
base = "planar"

[[mujoco.actuator]]
joint = "planar_yaw"
kv = 6.0
"""
    _run_cli_pipeline(work, _base_mirrored_toml("holo_planar", mujoco_extra=mj_block), capsys)

    urdf_txt = (work / "holo_planar.urdf").read_text(encoding="utf-8")
    assert lint_urdf_text(urdf_txt) == []
    assert urdf_txt == baseline_urdf
    assert "planar_x" not in urdf_txt and "planar_y" not in urdf_txt and "planar_yaw" not in urdf_txt

    udoc = urdf.read_urdf(work / "holo_planar.urdf")
    assert sorted(j.name for j in udoc.joints) == [
        "base_footprint_joint", "fl_wheel_joint", "fr_wheel_joint", "rl_wheel_joint", "rr_wheel_joint", "turret_joint",
    ]
    assert mjcf.structure_diffs(mjcf.read_mjcf(work / "holo_planar.xml"), udoc) == []

    payload = _extract_html_payload_and_check_js(work / "holo_planar_preview.html", tmp_path)
    assert len(payload["links"]) == 7

    rep = json.loads((work / "report.json").read_text(encoding="utf-8"))
    rep_md = (work / "report.md").read_text(encoding="utf-8")
    assert rep["ok"] is True and rep["tool_version"] == "0.9.8"
    assert rep["mujoco"]["mjcf"]["base"] == "planar"
    assert rep["mujoco"]["check"]["status"] == "ok", rep["mujoco"]["check"]
    assert "planar" in rep_md and "planar_yaw" in rep_md

    # 真实 MuJoCo 4.2.0：37° 世界航向角下前进、横移、自转与动态障碍物碰撞
    mdl = mujoco.MjModel.from_xml_path(str(work / "scene.xml"))
    data = mujoco.MjData(mdl)
    assert mdl.nq == 8 and mdl.nkey == 1 and len(mdl.key_qpos[0]) == mdl.nq
    mujoco.mj_resetDataKeyframe(mdl, data, 0)
    mujoco.mj_forward(mdl, data)
    assert data.ncon == 0
    j_tur = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "turret_joint")
    assert float(data.qpos[mdl.jnt_qposadr[j_tur]]) == pytest.approx(math.radians(20.0), abs=1e-5)

    yaw0 = math.radians(37.0)
    x0, y0 = 0.25, -0.18
    jx = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "planar_x")
    jy = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "planar_y")
    jw = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "planar_yaw")
    ax_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "planar_x")
    ay_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "planar_y")
    aw_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "planar_yaw")
    at_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "turret_joint")
    b_base = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "base_link")

    def run_planar(vx_loc: float, vy_loc: float, wz_cmd: float, duration: float = 1.0):
        mujoco.mj_resetData(mdl, data)
        data.qpos[mdl.jnt_qposadr[jx]] = x0
        data.qpos[mdl.jnt_qposadr[jy]] = y0
        data.qpos[mdl.jnt_qposadr[jw]] = yaw0
        mujoco.mj_forward(mdl, data)
        p0 = (float(data.xpos[b_base][0]), float(data.xpos[b_base][1]))
        for _ in range(int(round(duration / mdl.opt.timestep))):
            cur_yaw = float(data.qpos[mdl.jnt_qposadr[jw]])
            cy, sy = math.cos(cur_yaw), math.sin(cur_yaw)
            data.ctrl[:] = 0.0
            data.ctrl[ax_id] = vx_loc * cy - vy_loc * sy
            data.ctrl[ay_id] = vx_loc * sy + vy_loc * cy
            data.ctrl[aw_id] = wz_cmd if wz_cmd != 0.0 else 4.0 * _angle_diff(yaw0, cur_yaw)
            data.ctrl[at_id] = 0.0
            mujoco.mj_step(mdl, data)
        _assert_no_mj_warnings(mujoco, data)
        dx_w = float(data.xpos[b_base][0]) - p0[0]
        dy_w = float(data.xpos[b_base][1]) - p0[1]
        c0, s0 = math.cos(yaw0), math.sin(yaw0)
        return (
            dx_w * c0 + dy_w * s0,
            -dx_w * s0 + dy_w * c0,
            _angle_diff(float(data.qpos[mdl.jnt_qposadr[jw]]), yaw0),
        )

    fx, fy, fyaw = run_planar(0.5, 0.0, 0.0)
    assert fx > 0.42 and abs(fy) < 0.002 and abs(fyaw) < 0.005
    lx, ly, lyaw = run_planar(0.0, 0.5, 0.0)
    assert ly > 0.42 and abs(lx) < 0.002 and abs(lyaw) < 0.005
    sx, sy, syaw = run_planar(0.0, 0.0, 1.2)
    assert syaw > 1.0 and math.hypot(sx, sy) < 0.002

    obs_xml = (
        '<mujoco model="planar_obs_e2e">\n'
        '  <include file="scene.xml"/>\n'
        '  <worldbody>\n'
        '    <body name="crate" pos="0.30 0.0 0.075">\n'
        '      <freejoint/>\n'
        '      <geom name="crate_g" type="box" size="0.04 0.04 0.04" mass="0.2"/>\n'
        '    </body>\n'
        '  </worldbody>\n'
        '</mujoco>\n'
    )
    (work / "obs_scene.xml").write_text(obs_xml, encoding="utf-8")
    m_obs = mujoco.MjModel.from_xml_path(str(work / "obs_scene.xml"))
    d_obs = mujoco.MjData(m_obs)
    b_crate = mujoco.mj_name2id(m_obs, mujoco.mjtObj.mjOBJ_BODY, "crate")
    ax_obs = mujoco.mj_name2id(m_obs, mujoco.mjtObj.mjOBJ_ACTUATOR, "planar_x")
    for _ in range(int(round(0.8 / m_obs.opt.timestep))):
        d_obs.ctrl[:] = 0.0
        d_obs.ctrl[ax_obs] = 0.5
        mujoco.mj_step(m_obs, d_obs)
    _assert_no_mj_warnings(mujoco, d_obs)
    assert float(d_obs.xpos[b_crate][0]) > 0.42


@pytest.mark.real_mujoco
def test_integration_096_omni_x45_mirror_e2e_pipeline_html_capsules_and_mujoco_37deg(tmp_path, capsys):
    """Mode 2a 端到端：45° X 形 omni 四轮由单轮 [[mirror]] 展开 -> URDF 零污染 + HTML 胶囊滚子 + 37° 全向行驶。"""
    mujoco = pytest.importorskip("mujoco")

    work_plain = tmp_path / "work_x45_plain"
    _write_work_scene(work_plain, layout="x45")
    _run_cli_pipeline(work_plain, _base_mirrored_toml("holo_omni"), capsys)
    baseline_urdf = (work_plain / "holo_omni.urdf").read_text(encoding="utf-8")

    work = tmp_path / "work_x45_omni"
    _write_work_scene(work, layout="x45")
    mj_block = """[[mujoco.wheel]]
link = "fl_wheel_link"
kind = "omni"
rollers = 16
roller_radius_mm = 9.0

[[mujoco.actuator]]
joint = "fl_wheel_joint"
kv = 2.0
"""
    _run_cli_pipeline(work, _base_mirrored_toml("holo_omni", mujoco_extra=mj_block), capsys)

    urdf_txt = (work / "holo_omni.urdf").read_text(encoding="utf-8")
    assert lint_urdf_text(urdf_txt) == []
    assert urdf_txt == baseline_urdf
    assert ".r0" not in urdf_txt and ".rj0" not in urdf_txt

    udoc = urdf.read_urdf(work / "holo_omni.urdf")
    assert mjcf.structure_diffs(mjcf.read_mjcf(work / "holo_omni.xml"), udoc) == []

    # 校验 <robot>_preview.html payload 中 4 个轮子各有 16 个被动胶囊滚子碰撞网格
    payload = _extract_html_payload_and_check_js(work / "holo_omni_preview.html", tmp_path)
    by_link = {lk["name"]: lk for lk in payload["links"]}
    for wlk in ("fl_wheel_link", "fr_wheel_link", "rl_wheel_link", "rr_wheel_link"):
        cols = by_link[wlk]["collisions"]
        assert len(cols) == 16, wlk
        assert all(c["kind"] == "capsule" and c["seg"] == 16 and c["hseg"] == 4 for c in cols)
        assert all(c["size"][0] == pytest.approx(0.009, rel=1e-4) for c in cols)

    rep = json.loads((work / "report.json").read_text(encoding="utf-8"))
    rep_md = (work / "report.md").read_text(encoding="utf-8")
    assert rep["ok"] is True and rep["tool_version"] == "0.9.8"
    assert rep["mujoco"]["check"]["status"] == "ok", rep["mujoco"]["check"]
    assert len(rep["mujoco"]["wheels"]) == 4
    assert {w["link"] for w in rep["mujoco"]["wheels"]} == {
        "fl_wheel_link", "fr_wheel_link", "rl_wheel_link", "rr_wheel_link",
    }
    assert all(w["kind"] == "omni" and w["rollers"] == 16 and w["roller_angle_deg"] == 0.0 for w in rep["mujoco"]["wheels"])
    assert "omni" in rep_md

    # 真实 MuJoCo 4.2.0：37° 世界航向角下前进、横移、原地自转
    mdl = mujoco.MjModel.from_xml_path(str(work / "scene.xml"))
    data = mujoco.MjData(mdl)
    assert mdl.nq == 7 + 5 + 4 * 16 == 76 and len(mdl.key_qpos[0]) == mdl.nq

    yaw0 = math.radians(37.0)
    b_base = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    at_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "turret_joint")
    act_specs = [
        (mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "fl_wheel_joint"), math.radians(45.0)),
        (mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "fr_wheel_joint"), math.radians(-45.0)),
        (mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "rl_wheel_joint"), math.radians(135.0)),
        (mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "rr_wheel_joint"), math.radians(-135.0)),
    ]
    R_m, L_m = 0.05, 0.18

    def run_omni(vx_cmd: float, vy_cmd: float, wz_cmd: float, duration: float = 1.4):
        mujoco.mj_resetData(mdl, data)
        qw, qx, qy, qz = _quat_z(yaw0)
        data.qpos[0:7] = [0.0, 0.0, 0.0, qw, qx, qy, qz]
        mujoco.mj_forward(mdl, data)
        for _ in range(int(round(0.15 / mdl.opt.timestep))):
            data.ctrl[:] = 0.0
            mujoco.mj_step(mdl, data)
        p0 = (float(data.xpos[b_base][0]), float(data.xpos[b_base][1]))
        psi_ref = _body_yaw(data.xmat[b_base])
        steps = int(round(duration / mdl.opt.timestep))
        for step in range(steps):
            ramp = min(1.0, (step + 1) / max(1, int(0.2 / mdl.opt.timestep)))
            cur_yaw = _body_yaw(data.xmat[b_base])
            if wz_cmd == 0.0:
                vx, vy = vx_cmd * ramp, vy_cmd * ramp
                wz = 3.5 * _angle_diff(psi_ref, cur_yaw)
            else:
                dx_w = float(data.xpos[b_base][0]) - p0[0]
                dy_w = float(data.xpos[b_base][1]) - p0[1]
                cy, sy = math.cos(cur_yaw), math.sin(cur_yaw)
                vx = -2.0 * (dx_w * cy + dy_w * sy)
                vy = -2.0 * (-dx_w * sy + dy_w * cy)
                wz = wz_cmd * ramp
            data.ctrl[:] = 0.0
            data.ctrl[at_id] = 0.0
            for aid, az in act_specs:
                data.ctrl[aid] = (vx * math.sin(az) - vy * math.cos(az) - wz * L_m) / R_m
            mujoco.mj_step(mdl, data)
        _assert_no_mj_warnings(mujoco, data)
        dx_w = float(data.xpos[b_base][0]) - p0[0]
        dy_w = float(data.xpos[b_base][1]) - p0[1]
        c0, s0 = math.cos(psi_ref), math.sin(psi_ref)
        return (
            dx_w * c0 + dy_w * s0,
            -dx_w * s0 + dy_w * c0,
            _angle_diff(_body_yaw(data.xmat[b_base]), psi_ref),
        )

    fx, fy, fyaw = run_omni(0.32, 0.0, 0.0)
    assert fx > 0.25 and abs(fy) < 0.02 and abs(fyaw) < math.radians(4.0)
    lx, ly, lyaw = run_omni(0.0, 0.32, 0.0)
    assert ly > 0.25 and abs(lx) < 0.02 and abs(lyaw) < math.radians(4.0)
    sx, sy, syaw = run_omni(0.0, 0.0, 1.1)
    assert syaw > 0.9 and math.hypot(sx, sy) < 0.02


@pytest.mark.real_mujoco
@pytest.mark.parametrize("explicit_angle", [False, True])
def test_integration_096_mecanum_mirror_e2e_pipeline_html_capsules_and_mujoco_37deg(tmp_path, capsys, explicit_angle):
    """Mode 2b 端到端：平行轴麦轮由单轮 [[mirror]] 展开（outward 轮轴 + 自动象限 ±45° / 显式偏角镜像翻号）-> 37° 全向行驶。"""
    mujoco = pytest.importorskip("mujoco")

    work = tmp_path / ("work_mec_exp" if explicit_angle else "work_mec_auto")
    _write_work_scene(work, layout="parallel")
    angle_line = "roller_angle_deg = 45.0\n" if explicit_angle else ""
    mj_block = f"""[[mujoco.wheel]]
link = "fl_wheel_link"
kind = "mecanum"
rollers = 16
roller_radius_mm = 9.0
{angle_line}
[[mujoco.actuator]]
joint = "fl_wheel_joint"
kv = 2.0
"""
    # 轮子故意用默认网格碰撞（不写 collision="cylinder"），验证 [[mujoco.wheel]] 自动接管胶囊滚子并跳过轮子 CoACD
    toml_txt = _base_mirrored_toml("holo_mec", mujoco_extra=mj_block).replace(
        'name = "fl_wheel_link"\nparts = ["FL_Wheel"]\ncollision = "cylinder"',
        'name = "fl_wheel_link"\nparts = ["FL_Wheel"]',
    )
    _run_cli_pipeline(work, toml_txt, capsys)

    urdf_txt = (work / "holo_mec.urdf").read_text(encoding="utf-8")
    assert lint_urdf_text(urdf_txt) == []
    assert ".r0" not in urdf_txt and ".rj0" not in urdf_txt
    udoc = urdf.read_urdf(work / "holo_mec.urdf")
    assert mjcf.structure_diffs(mjcf.read_mjcf(work / "holo_mec.xml"), udoc) == []

    payload = _extract_html_payload_and_check_js(work / "holo_mec_preview.html", tmp_path)
    by_link = {lk["name"]: lk for lk in payload["links"]}
    for wlk in ("fl_wheel_link", "fr_wheel_link", "rl_wheel_link", "rr_wheel_link"):
        cols = by_link[wlk]["collisions"]
        assert len(cols) == 16 and all(c["kind"] == "capsule" for c in cols)

    rep = json.loads((work / "report.json").read_text(encoding="utf-8"))
    rep_md = (work / "report.md").read_text(encoding="utf-8")
    assert rep["ok"] is True and rep["mujoco"]["check"]["status"] == "ok", rep["mujoco"]["check"]
    angles_by_link = {w["link"]: w["roller_angle_deg"] for w in rep["mujoco"]["wheels"]}
    assert angles_by_link == {
        "fl_wheel_link": pytest.approx(45.0),
        "fr_wheel_link": pytest.approx(-45.0),
        "rl_wheel_link": pytest.approx(-45.0),
        "rr_wheel_link": pytest.approx(45.0),
    }
    assert "mecanum" in rep_md

    # 真实 MuJoCo 4.2.0：37° 世界航向角 + sense="outward" 左右相反转轴（右轮正方向朝 -Y，sgn_r = -1）
    mdl = mujoco.MjModel.from_xml_path(str(work / "scene.xml"))
    data = mujoco.MjData(mdl)
    assert mdl.nq == 76 and len(mdl.key_qpos[0]) == mdl.nq

    yaw0 = math.radians(37.0)
    b_base = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "base_link")
    at_id = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "turret_joint")
    a_fl = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "fl_wheel_joint")
    a_fr = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "fr_wheel_joint")
    a_rl = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "rl_wheel_joint")
    a_rr = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "rr_wheel_joint")
    R_m, L_sum = 0.05, 0.14 + 0.13

    def run_mec(vx_cmd: float, vy_cmd: float, wz_cmd: float, duration: float = 1.4):
        mujoco.mj_resetData(mdl, data)
        qw, qx, qy, qz = _quat_z(yaw0)
        data.qpos[0:7] = [0.0, 0.0, 0.0, qw, qx, qy, qz]
        mujoco.mj_forward(mdl, data)
        for _ in range(int(round(0.15 / mdl.opt.timestep))):
            data.ctrl[:] = 0.0
            mujoco.mj_step(mdl, data)
        p0 = (float(data.xpos[b_base][0]), float(data.xpos[b_base][1]))
        psi_ref = _body_yaw(data.xmat[b_base])
        steps = int(round(duration / mdl.opt.timestep))
        for step in range(steps):
            ramp = min(1.0, (step + 1) / max(1, int(0.2 / mdl.opt.timestep)))
            cur_yaw = _body_yaw(data.xmat[b_base])
            if wz_cmd == 0.0:
                vx, vy = vx_cmd * ramp, vy_cmd * ramp
                wz = 3.5 * _angle_diff(psi_ref, cur_yaw)
            else:
                dx_w = float(data.xpos[b_base][0]) - p0[0]
                dy_w = float(data.xpos[b_base][1]) - p0[1]
                cy, sy = math.cos(cur_yaw), math.sin(cur_yaw)
                vx = -2.0 * (dx_w * cy + dy_w * sy)
                vy = -2.0 * (-dx_w * sy + dy_w * cy)
                wz = wz_cmd * ramp
            data.ctrl[:] = 0.0
            data.ctrl[at_id] = 0.0
            data.ctrl[a_fl] = (vx - vy - L_sum * wz) / R_m
            data.ctrl[a_fr] = -(vx + vy + L_sum * wz) / R_m
            data.ctrl[a_rl] = (vx + vy - L_sum * wz) / R_m
            data.ctrl[a_rr] = -(vx - vy + L_sum * wz) / R_m
            mujoco.mj_step(mdl, data)
        _assert_no_mj_warnings(mujoco, data)
        dx_w = float(data.xpos[b_base][0]) - p0[0]
        dy_w = float(data.xpos[b_base][1]) - p0[1]
        c0, s0 = math.cos(psi_ref), math.sin(psi_ref)
        return (
            dx_w * c0 + dy_w * s0,
            -dx_w * s0 + dy_w * c0,
            _angle_diff(_body_yaw(data.xmat[b_base]), psi_ref),
        )

    fx, fy, fyaw = run_mec(0.32, 0.0, 0.0)
    assert fx > 0.25 and abs(fy) < 0.02 and abs(fyaw) < math.radians(4.0)
    lx, ly, lyaw = run_mec(0.0, 0.30, 0.0)
    assert ly > 0.20 and abs(lx) < 0.02 and abs(lyaw) < math.radians(4.0)
    rx, ry, ryaw = run_mec(0.0, -0.30, 0.0)
    assert ry < -0.20 and abs(rx) < 0.02 and abs(ryaw) < math.radians(4.0)
    sx, sy, syaw = run_mec(0.0, 0.0, 1.1)
    assert syaw > 0.85 and math.hypot(sx, sy) < 0.02


@pytest.mark.real_coacd
@pytest.mark.real_mujoco
def test_integration_096_concave_chassis_runs_coacd_while_mecanum_wheels_skip_coacd(tmp_path, capsys):
    """凹槽底盘走真实 CoACD 分解为 >= 2 个凸块，同时 4 个 [[mujoco.wheel]] 轮子自动跳过 CoACD。"""
    pytest.importorskip("mujoco")
    if decomp.find_coacd() is None:
        pytest.skip("本机未找到装有 coacd 的 Python")

    work = tmp_path / "work_coacd_mec"
    _write_work_scene(work, layout="parallel", concave_chassis=True)
    mj_block = """[[mujoco.wheel]]
link = "fl_wheel_link"
kind = "mecanum"
rollers = 12
"""
    toml_txt = _base_mirrored_toml("holo_coacd", base_collision="true", mujoco_extra=mj_block).replace(
        'name = "fl_wheel_link"\nparts = ["FL_Wheel"]\ncollision = "cylinder"',
        'name = "fl_wheel_link"\nparts = ["FL_Wheel"]',
    )
    _run_cli_pipeline(work, toml_txt, capsys)

    col_dir = work / "meshes" / "collision"
    base_hulls = sorted(col_dir.glob("base_link.c*.stl"))
    wheel_hulls = sorted(col_dir.glob("*wheel*.c*.stl"))
    assert len(base_hulls) >= 2
    assert wheel_hulls == []

    rep = json.loads((work / "report.json").read_text(encoding="utf-8"))
    assert rep["ok"] is True and rep["mujoco"]["check"]["status"] == "ok"
    assert [r["link"] for r in rep["mujoco"]["decompose"]["links"]] == ["base_link"]

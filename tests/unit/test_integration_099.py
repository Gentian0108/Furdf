"""0.9.9 跨流端到端集成测试：
1. 免 PYTHONPATH 通过 ./furdf-cli 构建多分支 + 四连杆 [[loop]]（含非零 zero_offset_deg）+ mimic 平行夹爪 +
   无碰撞相机 [[sensor]] + 触觉 [[site]] 机器人，开启 [isaac] enabled = true 与 [robot] urdf_collision = "convex"；
2. 校验 <robot>_isaac.urdf、多材质 .obj + 裸名 mtllib .mtl 颜色保真、CoACD 凸分解碰撞块 meshes/collision/*.stl；
3. 校验 <robot>_isaac_lab.py 纯 Python 导入 + 假 Isaac Lab 2.x ArticulationCfg 实例化 + CLOSED_LOOPS +
   mimic_passive 零刚度隔离 + 合并 fixed 后的传感器/site 偏移 + ISAAC_TO_MUJOCO (PhysX BFS != MuJoCo DFS) 双向映射；
4. 校验 <robot>_sim2sim.json、report.json 与 report.md（含 [[loop]] 与 Isaac Lab / Sim2Sim 摘要），以及删除产物自动重跑、
   关闭 [mujoco] 保留 [isaac]、关闭 [isaac] 自动清理陈旧文件等完整流水线生命周期；
5. 校验真实 CoACD + 真实 MuJoCo 4.2.0 mujoco_check "status": "ok" 与四连杆 + mimic 物理闭环仿真；
6. 校验 <robot>_preview.html 内嵌 SelfCollide 3D GJK 实时检出姿态诱导自碰撞（及闭环/无碰撞传感器豁免）。
"""
from __future__ import annotations

import importlib.util
import json
import math
import os
import re
import shutil
import stat
import subprocess
import sys
from types import ModuleType
from typing import Any
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

import furdf
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import meshfmt, mjcf, model, urdf
from furdf.core.meshfmt import DaeWriter
from helpers.private import private_words, sensor_words
from helpers.urdf_rules import lint_urdf_file
from unit.test_selfcontained import strings_pointing_outside

REPO = Path(__file__).resolve().parents[2]
PKG = REPO / "Furdf" / "furdf"
FURDF_CLI = REPO / "furdf-cli"
MAX_MODULE_LINES = 950

BOX_QUADS = ((4, 6, 7, 5), (0, 1, 3, 2), (2, 3, 7, 6), (0, 4, 5, 1), (1, 5, 7, 3), (0, 2, 6, 4))
BOX_NORMS = ((1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0), (0, 0, -1))

FAKE_COACD_PY_SRC = '''"""纯标准库假 CoACD Python 包装器：把输入 OBJ 的包围盒切成 2 个凸盒。"""
import json
import sys
from pathlib import Path

FACES = [
    [0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6],
    [0, 1, 4], [1, 5, 4], [2, 6, 3], [3, 6, 7],
    [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5],
]


def _read_verts(path: str) -> list[list[float]]:
    out: list[list[float]] = []
    with open(path, encoding="utf-8") as fh:
        for ln in fh:
            ps = ln.split()
            if ps and ps[0] == "v":
                out.append([float(ps[1]), float(ps[2]), float(ps[3])])
    return out


def main() -> int:
    argv = sys.argv[1:]
    if len(argv) >= 2 and argv[0] == "-c":
        code = " ".join(argv[1:])
        if "importlib.metadata" in code:
            print("0.9.9-fake")
            return 0
        if "import coacd" in code:
            return 0
        if "import mujoco" in code:
            return 1
    if len(argv) >= 3 and argv[0].endswith("coacd_probe.py"):
        args = json.loads(Path(argv[1]).read_text(encoding="utf-8"))
        verts = _read_verts(args["obj"])
        lo = [min(v[i] for v in verts) for i in range(3)]
        hi = [max(v[i] for v in verts) for i in range(3)]
        mid_x = 0.5 * (lo[0] + hi[0])
        pieces = []
        for x0, x1 in ((lo[0], mid_x), (mid_x, hi[0])):
            blo = [x0, lo[1], lo[2]]
            bhi = [x1, hi[1], hi[2]]
            bverts = [[(bhi, blo)[1 - ((n >> (2 - i)) & 1)][i] for i in range(3)] for n in range(8)]
            vol = max((bhi[0] - blo[0]) * (bhi[1] - blo[1]) * (bhi[2] - blo[2]), 1e-7)
            pieces.append({"verts": bverts, "faces": FACES, "m3": vol})
        res = {"coacd_version": "0.9.9-fake", "mesh_m3": pieces[0]["m3"] + pieces[1]["m3"], "seconds": 0.01, "pieces": pieces}
        Path(argv[2]).write_text(json.dumps(res), encoding="utf-8")
        return 0
    return 1


raise SystemExit(main())
'''

ROBOT_TOML = '''[robot]
name = "dual_loop_bot"
front = "+X"
up = "+Z"
urdf_collision = "convex"

[base]
link = "base_link"

[isaac]
enabled = true
visual_mesh = "obj"
merge_fixed_joints = true
self_collisions = true

[[link]]
name = "base_link"
parts = ["BasePlate"]

[[link]]
name = "crank_link"
parts = ["CrankBar"]

[[link]]
name = "coupler_link"
parts = ["CouplerBar"]

[[link]]
name = "rocker_link"
parts = ["RockerBar"]

[[link]]
name = "turret_link"
parts = ["TurretCol"]

[[link]]
name = "palm_link"
parts = ["PalmBeam"]

[[link]]
name = "left_finger_link"
parts = ["FingerLeft"]

[[link]]
name = "right_finger_link"
parts = ["FingerRight"]

[[joint]]
name = "crank_joint"
type = "revolute"
parent = "base_link"
child = "crank_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0.0, 45.0, 20.0] }
zero_offset_deg = 15.0
limit = { lower_deg = -75.0, upper_deg = 75.0, effort = 12.0, velocity_deg_s = 180.0 }

[[joint]]
name = "coupler_joint"
type = "revolute"
parent = "crank_link"
child = "coupler_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [0.0, 45.0, 120.0] }
limit = { lower_deg = -90.0, upper_deg = 90.0, effort = 12.0, velocity_deg_s = 180.0 }

[[joint]]
name = "rocker_joint"
type = "revolute"
parent = "base_link"
child = "rocker_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [120.0, 45.0, 20.0] }
zero_offset_deg = 15.0
limit = { lower_deg = -75.0, upper_deg = 75.0, effort = 12.0, velocity_deg_s = 180.0 }

[[joint]]
name = "turret_yaw_joint"
type = "revolute"
parent = "base_link"
child = "turret_link"
axis = "+Z"
origin = { feature = "point", xyz_mm = [40.0, -35.0, 20.0] }
motor = "sts3215_12v"
limit = { lower_deg = -120.0, upper_deg = 120.0 }

[[joint]]
name = "arm_pitch_joint"
type = "revolute"
parent = "turret_link"
child = "palm_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [40.0, -35.0, 82.0] }
motor = "sts3215_12v"
limit = { lower_deg = -60.0, upper_deg = 110.0 }

[[joint]]
name = "left_finger_joint"
type = "prismatic"
parent = "palm_link"
child = "left_finger_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [166.0, -21.0, 95.0] }
limit = { lower_mm = -10.0, upper_mm = 10.0, effort = 18.0, velocity_mm_s = 120.0 }

[[joint]]
name = "right_finger_joint"
type = "prismatic"
parent = "palm_link"
child = "right_finger_link"
axis = "+Y"
origin = { feature = "point", xyz_mm = [166.0, -49.0, 95.0] }
limit = { lower_mm = -10.0, upper_mm = 10.0, effort = 18.0, velocity_mm_s = 120.0 }
mimic = { joint = "left_finger_joint", multiplier = -1.0, offset_mm = 0.0 }

[[sensor]]
name = "wrist_cam_link"
parent = "palm_link"
part = "WristCam"
collision = false
fovy_deg = 62.0
origin = { feature = "bbox_center", part = "WristCam" }
axes = { z = "front", x = "right" }

[[site]]
name = "tcp_touch"
parent = "palm_link"
kind = "touch"
radius_mm = 8.0
origin = { feature = "point", xyz_mm = [180.0, -35.0, 95.0] }

[[loop]]
name = "four_bar_pin"
kind = "hinge"
link1 = "coupler_link"
link2 = "rocker_link"
anchor = { feature = "largest_cylinder", part = "CouplerBar" }
axis = { feature = "largest_cylinder", part = "CouplerBar" }
solref = [0.004, 1.0]

[[mujoco.actuator]]
joint = "crank_joint"
kp = 240.0
'''

LINK_BOXES: dict[str, tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float, float]]] = {
    "base_link": ((240.0, 120.0, 20.0), (60.0, 0.0, 10.0), (0.22, 0.26, 0.32, 1.0)),
    "crank_link": ((16.0, 14.0, 100.0), (0.0, 45.0, 70.0), (0.85, 0.38, 0.18, 1.0)),
    "coupler_link": ((120.0, 14.0, 16.0), (60.0, 45.0, 120.0), (0.20, 0.62, 0.85, 1.0)),
    "rocker_link": ((16.0, 14.0, 100.0), (120.0, 45.0, 70.0), (0.30, 0.72, 0.42, 1.0)),
    "turret_link": ((32.0, 32.0, 56.0), (40.0, -35.0, 52.0), (0.55, 0.48, 0.78, 1.0)),
    "palm_link": ((110.0, 32.0, 20.0), (95.0, -35.0, 95.0), (0.88, 0.68, 0.20, 1.0)),
    "left_finger_link": ((28.0, 8.0, 14.0), (166.0, -21.0, 95.0), (0.75, 0.25, 0.32, 1.0)),
    "right_finger_link": ((28.0, 8.0, 14.0), (166.0, -49.0, 95.0), (0.25, 0.75, 0.68, 1.0)),
    "wrist_cam_link": ((14.0, 18.0, 12.0), (142.0, -35.0, 112.0), (0.15, 0.18, 0.22, 1.0)),
}


def _node() -> str:
    exe = shutil.which("node")
    if exe is None:
        pytest.skip("需要本机装有 Node.js")
    return exe


def _cli_cmd() -> list[str]:
    return [str(FURDF_CLI)] if sys.platform != "win32" else [sys.executable, str(FURDF_CLI)]


def _clean_env(extra: dict[str, str] | None = None) -> dict[str, str]:
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"}
    if extra:
        env.update(extra)
    return env


def _make_fake_coacd_python(tmp_path: Path) -> Path:
    script = tmp_path / "fake_coacd_099.py"
    script.write_text(FAKE_COACD_PY_SRC, encoding="utf-8")
    if sys.platform == "win32":
        wrapper = tmp_path / "fake_coacd_099.cmd"
        wrapper.write_text(f'@"{sys.executable}" "{script}" %*\r\n', encoding="utf-8")
    else:
        wrapper = tmp_path / "fake_coacd_099"
        wrapper.write_text(f'#!/bin/sh\nexec "{sys.executable}" "{script}" "$@"\n', encoding="utf-8")
        wrapper.chmod(wrapper.stat().st_mode | stat.S_IXUSR | stat.S_IXGRP | stat.S_IXOTH)
    return wrapper


def _box_geom(size_mm: tuple[float, float, float], center_mm: tuple[float, float, float]):
    hx, hy, hz = size_mm[0] * 0.5, size_mm[1] * 0.5, size_mm[2] * 0.5
    verts = [
        (center_mm[0] + sx, center_mm[1] + sy, center_mm[2] + sz)
        for sx in (-hx, hx)
        for sy in (-hy, hy)
        for sz in (-hz, hz)
    ]
    norms = [(float(n[0]), float(n[1]), float(n[2])) for n in BOX_NORMS]
    tris = []
    for ni, (a, b, c, d) in enumerate(BOX_QUADS):
        tris.extend((((a, ni), (b, ni), (c, ni)), ((a, ni), (c, ni), (d, ni))))
    return verts, norms, tris


def _write_link_dae(path: Path, size_mm: tuple[float, float, float], center_mm: tuple[float, float, float],
                    rgba: tuple[float, float, float, float], *, accent: tuple[float, float, float, float] | None = None) -> int:
    path.parent.mkdir(parents=True, exist_ok=True)
    tri_total = 0
    with DaeWriter(path, rgba, 0.001) as w:
        v0, n0, t0 = _box_geom(size_mm, center_mm)
        w.add(v0, n0, t0, rgba=rgba)
        tri_total += len(t0)
        if accent is not None:
            badge_sz = (size_mm[0] * 0.25, size_mm[1] * 0.25, 4.0)
            badge_ctr = (center_mm[0], center_mm[1], center_mm[2] + size_mm[2] * 0.5 + 2.0)
            v1, n1, t1 = _box_geom(badge_sz, badge_ctr)
            w.add(v1, n1, t1, rgba=accent)
            tri_total += len(t1)
        w.close()
    return tri_total


def _prepare_dual_loop_work(work: Path) -> Path:
    work.mkdir(parents=True, exist_ok=True)
    b = SceneBuilder("dual_loop_bot")
    b.place(b.component("BasePlate", [box((240.0, 120.0, 20.0))]), xyz=(60.0, 0.0, 10.0))
    b.place(b.component("CrankBar", [box((16.0, 14.0, 100.0))]), xyz=(0.0, 45.0, 70.0))
    b.place(
        b.component("CouplerBar", [box((120.0, 14.0, 16.0)), cyl(6.0, 20.0, axis="y", center=(60.0, 0.0, 0.0))]),
        xyz=(60.0, 45.0, 120.0),
    )
    b.place(b.component("RockerBar", [box((16.0, 14.0, 100.0))]), xyz=(120.0, 45.0, 70.0))
    b.place(b.component("TurretCol", [box((32.0, 32.0, 56.0))]), xyz=(40.0, -35.0, 52.0))
    b.place(b.component("PalmBeam", [box((110.0, 32.0, 20.0))]), xyz=(95.0, -35.0, 95.0))
    b.place(b.component("FingerLeft", [box((28.0, 8.0, 14.0))]), xyz=(166.0, -21.0, 95.0))
    b.place(b.component("FingerRight", [box((28.0, 8.0, 14.0))]), xyz=(166.0, -49.0, 95.0))
    b.place(b.component("WristCam", [box((14.0, 18.0, 12.0))]), xyz=(142.0, -35.0, 112.0))

    b.write_cache(work / "cache")
    cfg = work / "dual_loop_bot.toml"
    cfg.write_text(ROBOT_TOML, encoding="utf-8")

    r_pre = subprocess.run(
        [*_cli_cmd(), "build", "--config", str(cfg), "--until", "urdf"],
        cwd=REPO,
        env=_clean_env({"FURDF_HOME": str(work / "_home")}),
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=60,
    )
    assert r_pre.returncode == 0, r_pre.stdout + "\n" + r_pre.stderr

    plan = model.load_plan(work / "cache" / "build" / "plan.json")
    for lk in plan.links:
        if lk.name in LINK_BOXES and not plan.meshes.get(lk.name):
            raise AssertionError(f"expected claimed mesh ref on {lk.name}")

    links_stat: list[dict[str, Any]] = []
    for lk_name, (sz, ctr, rgba) in LINK_BOXES.items():
        accent = (0.94, 0.28, 0.22, 1.0) if lk_name in ("base_link", "palm_link") else None
        dae_p = work / "meshes" / f"{lk_name}.dae"
        nt = _write_link_dae(dae_p, sz, ctr, rgba, accent=accent)
        links_stat.append({"name": lk_name, "tri": nt, "dae": f"meshes/{lk_name}.dae"})

    (work / "cache" / "build" / "mesh_stats.json").write_text(
        json.dumps({"format": "furdf.mesh_stats", "version": 1, "parts": [], "links": links_stat, "ground_lowest_mm": 0.0, "lowest_parts": []}),
        encoding="utf-8",
    )
    return cfg


def _load_py_module(path: Path, mod_name: str, extra_sys_modules: dict[str, ModuleType] | None = None) -> ModuleType:
    saved: dict[str, ModuleType | None] = {}
    if extra_sys_modules:
        for k, v in extra_sys_modules.items():
            saved[k] = sys.modules.get(k)
            sys.modules[k] = v
    try:
        spec = importlib.util.spec_from_file_location(mod_name, path)
        assert spec is not None and spec.loader is not None
        mod = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(mod)
        return mod
    finally:
        for k, prev in saved.items():
            if prev is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = prev


def _fake_isaaclab_modules() -> dict[str, ModuleType]:
    class _KwObj:
        def __init__(self, **kw: Any) -> None:
            self.__dict__.update(kw)

    class _UrdfFileCfg(_KwObj):
        class JointDriveCfg(_KwObj):
            class PDGainsCfg(_KwObj):
                pass

    class _ArticulationCfg(_KwObj):
        class InitialStateCfg(_KwObj):
            pass

    pkg = ModuleType("isaaclab")
    sim_m = ModuleType("isaaclab.sim")
    sim_m.UrdfFileCfg = _UrdfFileCfg  # type: ignore[attr-defined]
    sim_m.RigidBodyPropertiesCfg = _KwObj  # type: ignore[attr-defined]
    sim_m.ArticulationRootPropertiesCfg = _KwObj  # type: ignore[attr-defined]
    assets_m = ModuleType("isaaclab.assets")
    assets_m.ArticulationCfg = _ArticulationCfg  # type: ignore[attr-defined]
    act_m = ModuleType("isaaclab.actuators")
    act_m.ImplicitActuatorCfg = _KwObj  # type: ignore[attr-defined]
    return {"isaaclab": pkg, "isaaclab.sim": sim_m, "isaaclab.assets": assets_m, "isaaclab.actuators": act_m}


def _verify_isaac_urdf_obj_sim2sim_and_report(work: Path) -> None:
    std_urdf = work / "dual_loop_bot.urdf"
    isaac_urdf = work / "dual_loop_bot_isaac.urdf"
    isaac_py = work / "dual_loop_bot_isaac_lab.py"
    sim2sim_p = work / "dual_loop_bot_sim2sim.json"
    mjcf_p = work / "dual_loop_bot.xml"
    assert std_urdf.is_file() and isaac_urdf.is_file() and isaac_py.is_file() and sim2sim_p.is_file()
    assert lint_urdf_file(std_urdf) == []
    assert lint_urdf_file(isaac_urdf) == []

    # 1) <robot>_isaac.urdf 视觉用 .obj（保留多材质 .mtl，不写单色 <material> 覆盖），碰撞用 CoACD 凸块 STL，camera 无碰撞
    isaac_root = ET.parse(isaac_urdf).getroot()
    for lk_name in LINK_BOXES:
        lk_el = next(el for el in isaac_root.findall("link") if el.attrib.get("name") == lk_name)
        vis_mesh = lk_el.find("visual/geometry/mesh")
        assert vis_mesh is not None and vis_mesh.attrib["filename"] == f"meshes/{lk_name}.obj"
        assert lk_el.find("visual/material") is None
        obj_p = work / "meshes" / f"{lk_name}.obj"
        mtl_p = work / "meshes" / f"{lk_name}.mtl"
        assert obj_p.is_file() and mtl_p.is_file()
        first_line = obj_p.read_text(encoding="utf-8").splitlines()[0]
        assert first_line == f"mtllib {lk_name}.mtl"
        _verts, norms, groups = meshfmt.read_obj_materials(obj_p)
        assert len(norms) >= 6
        if lk_name in ("base_link", "palm_link"):
            assert len(groups) == 2
        else:
            assert len(groups) == 1
        cols = lk_el.findall("collision/geometry/mesh")
        if lk_name == "wrist_cam_link":
            assert cols == []
        else:
            assert len(cols) >= 1 and all(c.attrib["filename"].startswith(f"meshes/collision/{lk_name}.c") and c.attrib["filename"].endswith(".stl") for c in cols)

    # 2) <robot>_isaac_lab.py 纯标准库导入 + 假 Isaac Lab 2.x ArticulationCfg 构建 + Sim2Sim BFS != DFS 校验
    mod_plain = _load_py_module(isaac_py, "dual_loop_bot_isaac_plain")
    assert mod_plain.ROBOT_CFG is None
    assert mod_plain.URDF_FILENAME == "dual_loop_bot_isaac.urdf"
    assert mod_plain.ARTICULATION_SPEC["collider_type"] == "convex_hull"
    assert mod_plain.ISAAC_JOINTS != mod_plain.MUJOCO_JOINTS
    assert mod_plain.ISAAC_JOINTS[:4] == ["crank_joint", "rocker_joint", "turret_yaw_joint", "coupler_joint"]
    assert mod_plain.MUJOCO_JOINTS[:4] == ["crank_joint", "coupler_joint", "rocker_joint", "turret_yaw_joint"]

    q_bfs = [float(i + 1) for i in range(len(mod_plain.ISAAC_JOINTS))]
    q_dfs = mod_plain.isaac_to_mujoco(q_bfs)
    assert q_dfs != q_bfs and mod_plain.mujoco_to_isaac(q_dfs) == q_bfs

    assert "mimic_passive" in mod_plain.ACTUATOR_GROUPS
    assert mod_plain.ACTUATOR_GROUPS["mimic_passive"]["joint_names_expr"] == ["right_finger_joint"]
    assert mod_plain.ACTUATOR_GROUPS["mimic_passive"]["stiffness"] == 0.0
    assert mod_plain.ACTUATOR_GROUPS["mimic_passive"]["damping"] == 0.0
    assert mod_plain.MIMIC_JOINTS["right_finger_joint"] == {"parent": "left_finger_joint", "multiplier": -1.0, "offset": 0.0}
    assert mod_plain.SENSOR_AND_SITE_FRAMES["wrist_cam_link"]["parent_body"] == "palm_link"
    assert mod_plain.SENSOR_AND_SITE_FRAMES["tcp_touch"]["parent_body"] == "palm_link"
    assert len(mod_plain.CLOSED_LOOPS) == 1 and mod_plain.CLOSED_LOOPS[0]["name"] == "four_bar_pin"
    assert mod_plain.CLOSED_LOOPS[0]["kind"] == "hinge"

    mod_lab = _load_py_module(isaac_py, "dual_loop_bot_isaac_2x", _fake_isaaclab_modules())
    assert mod_lab.ROBOT_CFG is not None
    assert mod_lab.ROBOT_CFG.spawn.collider_type == "convex_hull"
    assert mod_lab.ROBOT_CFG.spawn.self_collision is True
    assert Path(mod_lab.ROBOT_CFG.spawn.asset_path) == isaac_urdf.resolve()

    # 3) <robot>_sim2sim.json 与 MJCF <worldbody> 实际 <joint> 深度优先序严格一致
    s2s = json.loads(sim2sim_p.read_text(encoding="utf-8"))
    assert s2s["format"] == "furdf.sim2sim"
    if mjcf_p.is_file():
        mj_root = ET.parse(mjcf_p).getroot()
        wb = mj_root.find("worldbody")
        assert wb is not None
        wb_joints = [j.attrib["name"] for j in wb.iter("joint") if "name" in j.attrib]
        assert s2s["mujoco_joints"] == wb_joints

    # 4) report.json 与 report.md 包含 loops 与 Isaac Lab / Sim2Sim 摘要，且零禁用词 / 外部路径
    rep_json = json.loads((work / "report.json").read_text(encoding="utf-8"))
    rep_md = (work / "report.md").read_text(encoding="utf-8")
    assert rep_json["ok"] is True and rep_json["tool_version"] == furdf.__version__ == "1.0.0"
    assert rep_json["loops"] == [{"name": "four_bar_pin", "kind": "hinge", "link1": "coupler_link", "link2": "rocker_link"}]
    assert rep_json["isaac"]["enabled"] is True
    assert rep_json["isaac"]["bfs_differs_from_dfs"] is True
    assert rep_json["isaac"]["collider_type"] == "convex_hull"
    assert rep_json["isaac"]["urdf_filename"] == "dual_loop_bot_isaac.urdf"

    sec8 = rep_md.split("## 8. 镜像与闭环")[1].split("## 9. 质量")[0]
    assert "four_bar_pin" in sec8 and "coupler_link ↔ rocker_link" in sec8
    sec11 = rep_md.split("## 11. MuJoCo")[1].split("## 12. 提醒")[0]
    for marker in ("### Isaac Lab 与 Sim2Sim", "dual_loop_bot_isaac_lab.py", "dual_loop_bot_isaac.urdf", "dual_loop_bot_sim2sim.json", "convex_hull", "BFS != DFS"):
        assert marker in sec11, marker

    for gen_p in (isaac_py, sim2sim_p, isaac_urdf, work / "report.md"):
        txt = gen_p.read_text(encoding="utf-8")
        assert private_words(txt) == [] and sensor_words(txt) == [], gen_p.name
        assert not re.search(r"(?<![a-z0-9_])(ros2?|rviz|xacro|colcon|ament|moveit)(?![a-z0-9_])", txt.lower()), gen_p.name
    assert strings_pointing_outside(isaac_py) == []


def _verify_preview_self_collide_in_node(html_path: Path, tmp_path: Path) -> None:
    node = _node()
    html_txt = html_path.read_text(encoding="utf-8")
    assert 'id="chk-self-coll"' in html_txt and "自碰撞检测" in html_txt

    m_payload = re.search(r'<script\s+type="application/json"\s+id="furdf-payload">(.*?)</script>', html_txt, re.S)
    m_js = re.search(r"<script>\n(.*?)</script>\s*</body>", html_txt, re.S)
    assert m_payload is not None and m_js is not None
    payload = json.loads(m_payload.group(1))
    assert payload["robot"]["version"] == furdf.__version__ == "1.0.0"

    excl_pairs = {tuple(sorted(p)) for p in payload["collision_excludes"]}
    assert ("coupler_link", "rocker_link") in excl_pairs
    by_link = {lk["name"]: lk for lk in payload["links"]}
    assert by_link["wrist_cam_link"]["collidable"] is False
    assert by_link["tcp_touch"]["collidable"] is False
    assert by_link["palm_link"]["collidable"] is True

    js_all = m_js.group(1)
    sections = []
    for tag in ("FK", "INFLATE", "MESHDEC", "COLLIDE"):
        mm = re.search(rf"// ==== {tag}-BEGIN ====\n(.*?)\n// ==== {tag}-END ====", js_all, re.S)
        assert mm is not None, tag
        sections.append(mm.group(1))

    payload_file = tmp_path / "preview_099_payload.json"
    payload_file.write_text(json.dumps(payload), encoding="utf-8")
    driver = tmp_path / "preview_099_collide_driver.js"
    driver.write_text(
        "\n".join(sections)
        + "\nconst fs = require('fs');\n"
        "const P = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "const raw = Inflate.inflate(Inflate.fromBase64(P.blob.data));\n"
        "const bin = raw.byteOffset % 4 ? raw.slice() : raw;\n"
        "SelfCollide.prepareLinks(P.links, bin);\n"
        "const excl = SelfCollide.buildExcludeSet(P.collision_excludes, P.joints);\n"
        "const fRest = FK.forward(P, {}).frames;\n"
        "const restSet = SelfCollide.computeRestSet(P.links, fRest, excl);\n"
        "const rRest = SelfCollide.detect(P.links, fRest, excl, restSet);\n"
        "const rPitchHit = SelfCollide.detect(P.links, FK.forward(P, { arm_pitch_joint: 0.85 }).frames, excl, restSet);\n"
        "const rRecover = SelfCollide.detect(P.links, FK.forward(P, { arm_pitch_joint: -0.25 }).frames, excl, restSet);\n"
        "process.stdout.write(JSON.stringify({\n"
        "  restPairs: rRest.pairs,\n"
        "  hitPairs: rPitchHit.pairs,\n"
        "  hitLinks: Array.from(rPitchHit.collidingLinks).sort(),\n"
        "  hitStatus: SelfCollide.formatStatus(rPitchHit),\n"
        "  recoverPairs: rRecover.pairs,\n"
        "}));\n",
        encoding="utf-8",
    )
    proc = subprocess.run([node, str(driver), str(payload_file)], capture_output=True, text=True, encoding="utf-8", timeout=30)
    assert proc.returncode == 0, proc.stderr
    got = json.loads(proc.stdout)
    assert got["restPairs"] == []
    assert ["base_link", "palm_link"] in got["hitPairs"]
    assert "base_link" in got["hitLinks"] and "palm_link" in got["hitLinks"]
    assert "自碰撞" in got["hitStatus"]
    assert got["recoverPairs"] == []


def test_every_furdf_package_module_is_at_most_950_lines():
    py_files = sorted(p for p in PKG.rglob("*.py") if "__pycache__" not in p.parts)
    assert len(py_files) >= 44
    oversized = [
        (p.relative_to(REPO).as_posix(), len(p.read_text(encoding="utf-8").splitlines()))
        for p in py_files
        if len(p.read_text(encoding="utf-8").splitlines()) > MAX_MODULE_LINES
    ]
    assert oversized == [], f"Furdf modules exceeding {MAX_MODULE_LINES} lines: {oversized}"


def test_e2e_cli_fake_coacd_isaac_pipeline_lifecycle_report_and_self_collide(tmp_path):
    fake_py = _make_fake_coacd_python(tmp_path)
    work = tmp_path / "dual_loop_fake"
    cfg = _prepare_dual_loop_work(work)
    env = _clean_env({
        "FURDF_COACD_PYTHON": str(fake_py),
        "FURDF_MUJOCO_PYTHON": str(tmp_path / "missing_mujoco_py"),
        "FURDF_HOME": str(tmp_path / "furdf_home"),
    })

    # 1) 完整构建（fake CoACD）：产出 <robot>_isaac.urdf、.obj+.mtl、<robot>_isaac_lab.py、<robot>_sim2sim.json、报告与 3D 预览
    r1 = subprocess.run([*_cli_cmd(), "build", "--config", str(cfg)], cwd=REPO, env=env, capture_output=True, text=True, encoding="utf-8", timeout=60)
    assert r1.returncode == 0, r1.stdout + "\n" + r1.stderr
    _verify_isaac_urdf_obj_sim2sim_and_report(work)
    _verify_preview_self_collide_in_node(work / "dual_loop_bot_preview.html", tmp_path)

    # 2) 删除 <robot>_isaac_lab.py 或 <robot>_isaac.urdf 后重跑：_mjcf_outputs 自动检测缺失并重新生成
    (work / "dual_loop_bot_isaac_lab.py").unlink()
    (work / "dual_loop_bot_isaac.urdf").unlink()
    r2 = subprocess.run([*_cli_cmd(), "build", "--config", str(cfg)], cwd=REPO, env=env, capture_output=True, text=True, encoding="utf-8", timeout=60)
    assert r2.returncode == 0, r2.stdout + "\n" + r2.stderr
    assert (work / "dual_loop_bot_isaac_lab.py").is_file() and (work / "dual_loop_bot_isaac.urdf").is_file()

    # 3) 关闭 [mujoco] enabled = false 但保持 [isaac] enabled = true：清理 MJCF，保留凸块碰撞与全部 Isaac 产物
    cfg.write_text("[mujoco]\nenabled = false\n\n" + ROBOT_TOML, encoding="utf-8")
    r3 = subprocess.run([*_cli_cmd(), "build", "--config", str(cfg)], cwd=REPO, env=env, capture_output=True, text=True, encoding="utf-8", timeout=60)
    assert r3.returncode == 0, r3.stdout + "\n" + r3.stderr
    assert not (work / "dual_loop_bot.xml").exists() and not (work / "scene.xml").exists()
    _verify_isaac_urdf_obj_sim2sim_and_report(work)

    # 4) 再关闭 [isaac] enabled = false：自动清理陈旧 Isaac 文件与 cache/build/isaac.json，报告恢复不带 "isaac" 键
    cfg_off = ROBOT_TOML.replace("enabled = true", "enabled = false", 1)
    cfg.write_text(cfg_off, encoding="utf-8")
    r4 = subprocess.run([*_cli_cmd(), "build", "--config", str(cfg)], cwd=REPO, env=env, capture_output=True, text=True, encoding="utf-8", timeout=60)
    assert r4.returncode == 0, r4.stdout + "\n" + r4.stderr
    for gone in (
        work / "dual_loop_bot_isaac_lab.py",
        work / "dual_loop_bot_isaac.urdf",
        work / "dual_loop_bot_sim2sim.json",
        work / "meshes" / "base_link.obj",
        work / "meshes" / "base_link.mtl",
        work / "cache" / "build" / "isaac.json",
    ):
        assert not gone.exists(), gone
    rep_off = json.loads((work / "report.json").read_text(encoding="utf-8"))
    assert "isaac" not in rep_off
    assert "### Isaac Lab 与 Sim2Sim" not in (work / "report.md").read_text(encoding="utf-8")


@pytest.mark.real_coacd
@pytest.mark.real_mujoco
def test_e2e_real_coacd_and_mujoco_420_multibranch_loop_mimic_isaac(tmp_path):
    pytest.importorskip("coacd")
    mujoco = pytest.importorskip("mujoco")

    work = tmp_path / "dual_loop_real"
    cfg = _prepare_dual_loop_work(work)
    env = _clean_env({
        "FURDF_COACD_PYTHON": sys.executable,
        "FURDF_MUJOCO_PYTHON": sys.executable,
        "FURDF_HOME": str(tmp_path / "furdf_home_real"),
    })
    r_bld = subprocess.run(
        [*_cli_cmd(), "build", "--config", str(cfg)],
        cwd=REPO,
        env=env,
        capture_output=True,
        text=True,
        encoding="utf-8",
        timeout=120,
    )
    assert r_bld.returncode == 0, r_bld.stdout + "\n" + r_bld.stderr

    _verify_isaac_urdf_obj_sim2sim_and_report(work)
    _verify_preview_self_collide_in_node(work / "dual_loop_bot_preview.html", tmp_path)

    # 1) 真实 MuJoCo 4.2.0 mujoco_check 必须通过 ("status": "ok")，零 E901 / E902 / W903
    rep_json = json.loads((work / "report.json").read_text(encoding="utf-8"))
    assert rep_json["mujoco"]["check"]["status"] == "ok", rep_json["mujoco"]["check"]
    diag_codes = {d["code"] for d in rep_json["diagnostics"]}
    assert not (diag_codes & {"E901", "E902", "W903"}), rep_json["diagnostics"]

    m = model.load_model(work / "cache" / "build" / "model.json")
    assert m.plan.robot == "dual_loop_bot" and len(m.plan.loops) == 1
    assert mjcf.structure_diffs(mjcf.read_mjcf(work / "dual_loop_bot.xml"), urdf.read_urdf(work / "dual_loop_bot.urdf")) == []

    # 2) 直接加载 scene.xml，同时驱动四连杆曲柄 (0.45 rad) 与主动平行夹爪 (+0.006 m)，检验闭环平行四边形与 mimic 联动
    mdl = mujoco.MjModel.from_xml_path(str(work / "scene.xml"))
    dat = mujoco.MjData(mdl)
    a_crank = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "crank_joint")
    a_finger = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_ACTUATOR, "left_finger_joint")
    j_crank = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "crank_joint")
    j_coupler = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "coupler_joint")
    j_rocker = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "rocker_joint")
    j_lf = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "left_finger_joint")
    j_rf = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_JOINT, "right_finger_joint")
    b_coupler = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "coupler_link")
    assert min(a_crank, a_finger, j_crank, j_coupler, j_rocker, j_lf, j_rf, b_coupler) >= 0

    steps = int(round(2.0 / mdl.opt.timestep))
    for _ in range(steps):
        dat.ctrl[a_crank] = 0.45
        dat.ctrl[a_finger] = 0.006
        mujoco.mj_step(mdl, dat)

    q_crank = float(dat.qpos[mdl.jnt_qposadr[j_crank]])
    q_coupler = float(dat.qpos[mdl.jnt_qposadr[j_coupler]])
    q_rocker = float(dat.qpos[mdl.jnt_qposadr[j_rocker]])
    q_lf = float(dat.qpos[mdl.jnt_qposadr[j_lf]])
    q_rf = float(dat.qpos[mdl.jnt_qposadr[j_rf]])
    assert abs(q_crank - 0.45) < 0.05
    assert abs(q_rocker - q_crank) < 0.025
    assert abs(q_coupler + q_crank - math.radians(15.0)) < 0.015
    assert abs(float(dat.xmat[b_coupler].reshape(3, 3)[2, 0]) + math.sin(math.radians(15.0))) < 0.015
    assert abs(q_lf - 0.006) < 0.001
    assert abs(q_rf + q_lf) < 0.001

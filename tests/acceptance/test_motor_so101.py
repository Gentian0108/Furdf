"""电机型号在 SO-101 上的动作测试：6 个关节用同一个测试型号（2.94 N·m、270 °/s、转子惯量 0.028 kg·m²），
看配出来的数对不对、在 MuJoCo 里动得稳不稳。只构建到 mjcf 步：不要 Blender，也不要网格（加载时去掉网格 geom，惯量写在 body 上）。"""
import math
import random
import shutil
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from furdf.core import cli, mjcf
from furdf.core.model import load_model
from helpers.build import write_motor
from helpers.golden import ARM_05
from helpers.mjcf_fk import without_meshes

pytestmark = pytest.mark.acceptance
STRUCTURE = Path(__file__).resolve().parents[2] / "examples" / "arm" / "structure.json"
HAND = ", effort = 10, velocity_deg_s = 573"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
EFFORT, VELOCITY, ARMATURE = 2.94, math.radians(270), 0.028
START_DEG = (0.0, -60.0, 60.0, 20.0, 0.0, 30.0)


def _build(work: Path, text: str) -> Path:
    (work / "cache").mkdir()
    shutil.copy(STRUCTURE, work / "cache" / "structure.json")
    (work / "arm.toml").write_text(text, encoding="utf-8")
    assert cli.main(["build", "--config", str(work / "arm.toml"), "--until", "mjcf"]) == 0
    return work


@pytest.fixture(scope="module")
def built_motor(tmp_path_factory) -> Path:
    work = tmp_path_factory.mktemp("arm_motor")
    write_motor(work)
    text = ARM_05.read_text(encoding="utf-8")
    assert text.count(HAND) == 6 and text.count("[[joint]]\n") == 6
    return _build(work, text.replace(HAND, "").replace("[[joint]]\n", '[[joint]]\nmotor = "test_servo"\n'))


def _actuators(xml: Path) -> dict[str, ET.Element]:
    return {a.get("joint"): a for a in ET.parse(xml).getroot().find("actuator")}


def test_every_joint_gets_the_entry_values(built_motor):
    xml = ET.parse(built_motor / "so101.xml").getroot()
    armature = {j.get("name"): float(j.get("armature")) for j in xml.iter("joint") if j.get("name") in JOINTS}
    assert armature == {n: ARMATURE for n in JOINTS}
    acts = _actuators(built_motor / "so101.xml")
    assert sorted(acts) == sorted(JOINTS)
    for a in acts.values():
        assert [float(x) for x in a.get("forcerange").split()] == [-EFFORT, EFFORT]
    limits = {j.get("name"): j.find("limit") for j in ET.parse(built_motor / "so101.urdf").getroot().findall("joint") if j.get("name") in JOINTS}
    assert sorted(limits) == sorted(JOINTS)
    for lim in limits.values():
        assert float(lim.get("effort")) == EFFORT
        assert float(lim.get("velocity")) == pytest.approx(VELOCITY, abs=1e-4)


def test_gains_by_hand(built_motor):
    model = load_model(built_motor / "cache" / "build" / "model.json")
    acts = _actuators(built_motor / "so101.xml")
    omega = 2.0 * math.pi * 5.0
    for name in JOINTS:
        inertia, gravity = mjcf.joint_load(model, name)
        inertia += ARMATURE
        kp = max(inertia * omega * omega, gravity / math.radians(1.0))
        assert float(acts[name].get("kp")) == pytest.approx(kp, rel=1e-5), name
        assert float(acts[name].get("kv")) == pytest.approx(2.0 * math.sqrt(kp * inertia), rel=1e-5), name


# ---- 下面要真实 MuJoCo（MJ=1）----
def _load(xml: Path, gains: dict | None = None):
    """去掉网格后加载，关掉碰撞（免得手臂自己碰自己顶住）。gains：关节 → (kp, kv)，换掉执行器的增益。"""
    mujoco = pytest.importorskip("mujoco", reason="没装 mujoco（MJ=1 才跑真实 MuJoCo 的测试）")
    root = without_meshes(xml)
    for a in root.find("actuator"):
        if gains is not None:
            a.set("kp", gains[a.get("joint")][0])
            a.set("kv", gains[a.get("joint")][1])
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    m.geom_contype[:] = 0
    m.geom_conaffinity[:] = 0
    assert [m.joint(i).name for i in range(m.njnt)] == list(JOINTS) == [m.actuator(i).name for i in range(m.nu)]
    return mujoco, m


def _step_each_joint(mujoco, m, warned: list | None = None) -> dict[tuple, tuple[float, float, float]]:
    """每个关节单独走 0.5 rad：先静置 1 秒，目标 0.5 秒匀速走完，再等 3 秒。
    返回 (起点姿态, 关节, 方向) → (冲过头°, 到位误差°, 最后 1 秒晃动°)；目标超出限位的组合跳过。给了 warned，就把 MuJoCo 报过警告的组合记进去。"""
    import numpy as np  # mujoco 自带 numpy
    starts = {"start": np.radians(START_DEG), "zero": np.clip(np.zeros(6), m.jnt_range[:, 0] + 0.02, m.jnt_range[:, 1] - 0.02)}
    out = {}
    for pose, base in starts.items():
        for j, name in enumerate(JOINTS):
            for sign in (1, -1):
                q0, target = base[j], base[j] + sign * 0.5
                if not m.jnt_range[j, 0] < target < m.jnt_range[j, 1]:
                    continue
                d = mujoco.MjData(m)
                d.qpos[:] = d.ctrl[:] = base
                while d.time < 1.0:
                    mujoco.mj_step(m, d)
                over, tail = 0.0, []
                while d.time < 4.5:
                    d.ctrl[j] = q0 + min(1.0, (d.time - 1.0) / 0.5) * (target - q0)
                    mujoco.mj_step(m, d)
                    over = max(over, sign * (d.qpos[j] - target))
                    if d.time > 3.5:
                        tail.append(d.qpos[j])
                if warned is not None and any(w.number for w in d.warning):
                    warned.append((pose, name, sign))
                out[pose, name, sign] = tuple(math.degrees(v) for v in (over, abs(d.qpos[j] - target), max(tail) - min(tail)))
    return out


@pytest.mark.real_mujoco
def test_zero_command_is_stable(built_motor):
    mujoco, m = _load(built_motor / "so101.xml")
    d, tail = mujoco.MjData(m), 0.0
    while d.time < 5.0:
        mujoco.mj_step(m, d)
        if d.time > 4.0:
            tail = max(tail, float(abs(d.qvel).max()))
    assert [int(w.number) for w in d.warning] == [0] * len(d.warning)
    assert tail < 0.01


@pytest.mark.real_mujoco
def test_each_joint_moves_half_a_radian_cleanly(built_motor):
    warned: list = []
    rows = _step_each_joint(*_load(built_motor / "so101.xml"), warned)
    assert len(rows) >= 20, sorted(rows)
    assert warned == []
    bad = {k: tuple(round(x, 3) for x in v) for k, v in rows.items() if v[0] > 1.1 or v[1] > 1.1 or v[2] > 0.1}
    assert bad == {}, f"(冲过头°, 到位误差°, 晃动°) 超标：{bad}"


@pytest.mark.real_mujoco
def test_wrong_gains_would_fail_that_check(built_motor, tmp_path):   # 增益要是没算转子惯量，上一条能发现
    old = _build(tmp_path, ARM_05.read_text(encoding="utf-8"))
    gains = {n: (a.get("kp"), a.get("kv")) for n, a in _actuators(old / "so101.xml").items()}
    rows = _step_each_joint(*_load(built_motor / "so101.xml", gains))
    worst = {n: max(v[0] for k, v in rows.items() if k[1] == n) for n in ("wrist_roll", "gripper")}
    assert max(worst.values()) > 5.0, worst


@pytest.mark.real_mujoco
def test_holds_151_random_poses(built_motor):
    mujoco, m = _load(built_motor / "so101.xml")
    rng, worst = random.Random(0), [0.0] * m.njnt
    for _ in range(151):
        pose = [rng.uniform(*m.jnt_range[j]) for j in range(m.njnt)]
        d = mujoco.MjData(m)
        d.qpos[:] = d.ctrl[:] = pose
        while d.time < 2.0:
            mujoco.mj_step(m, d)
        assert [int(w.number) for w in d.warning] == [0] * len(d.warning), pose
        worst = [max(w, math.degrees(abs(d.qpos[j] - pose[j]))) for j, w in enumerate(worst)]
    assert max(worst) <= 1.1, dict(zip(JOINTS, worst))

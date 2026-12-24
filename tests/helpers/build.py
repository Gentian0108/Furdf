import math
from pathlib import Path

from furdf.core.config import load_config
from furdf.core.diag import Diagnostics
from furdf.core.meshfmt import REC, DaeWriter
from furdf.core.model import JointModel
from furdf.core.vec import Frame
from helpers.geom import near  # noqa: F401

REPO = Path(__file__).resolve().parents[2]
BUILTIN = REPO / "Furdf" / "sensors"
MINI = '[robot]\nname = "t"\nfront = "+X"\nup = "+Z"\n'


def cfg(tmp_path, text):
    d = Diagnostics(); p = tmp_path / "robot.toml"; p.write_text(text, encoding="utf-8")
    return load_config(p, d), d


def jm(name, type, parent, child, xyz=(0, 0, 0), rpy_deg=(0, 0, 0), axis=None, limit=None, mimic=None, zero=0.0):
    return JointModel(name=name, type=type, parent=parent, child=child, origin=Frame.from_xyz_rpy(xyz, tuple(math.radians(v) for v in rpy_deg)),
                      axis=axis, limit=limit, mimic=mimic, zero_offset=zero, calibrated=False, notes={})


def plan_of(tmp_path, s, text, calib_text=None):
    from furdf.core.config import load_calib
    from furdf.core.motor_lib import load_motors
    from furdf.core.resolve import resolve_plan
    from furdf.core.sensor_lib import load_library
    c, d = cfg(tmp_path, text)
    if c is None:
        return None, d
    local = tmp_path / "sensors"
    lib = load_library(BUILTIN, local if local.is_dir() else None, d)
    motors = load_motors(BUILTIN.parent / "motors", tmp_path / "motors", d)
    calib = []
    if calib_text is not None:
        (tmp_path / "calib.toml").write_text(calib_text, encoding="utf-8")
        calib = load_calib(tmp_path / "calib.toml", d)
    return resolve_plan(c, s, lib, calib, d, motors), d


def model_of(tmp_path, s, text, ground_lowest_mm=None, calib_text=None):
    from furdf.core.meshplan import assign_colors
    from furdf.core.resolve import finish_model
    r, d = plan_of(tmp_path, s, text, calib_text)
    if r is None:
        return None, d
    assign_colors(r.plan.links)
    return finish_model(r.plan, ground_lowest_mm, d), d


CUBE_TRIS = [(0, 2, 1), (1, 2, 3), (4, 5, 6), (5, 7, 6), (0, 1, 4), (1, 5, 4), (2, 6, 3), (3, 6, 7), (0, 4, 2), (2, 4, 6), (1, 3, 5), (3, 7, 5)]   # 顶点序号 = x*4 + y*2 + z


def cube_dae(path, center=(0, 0, 0), size=10.0, solid=False):  # 设计坐标里以 center 为中心、边长 size mm 的方块，写成 DAE（米）；比较只看顶点，三角形放一个就够；solid=True 写 12 个三角形的封闭方块（凸分解的假探针要量体积）
    path.parent.mkdir(parents=True, exist_ok=True); h = size / 2; w = DaeWriter(path, (1, 1, 1, 1), 0.001)
    w.add([(center[0] + x, center[1] + y, center[2] + z) for x in (-h, h) for y in (-h, h) for z in (-h, h)], [(0, 0, 1)], [tuple((v, 0) for v in t) for t in CUBE_TRIS] if solid else [((0, 0), (1, 0), (3, 0))])
    w.close(); return path


def signed_volume(recs):  # Σ v0·(v1×v2)/6；正 = 绕向朝外
    tot = 0.0
    for k in range(0, len(recs), REC.size):
        f = REC.unpack_from(recs, k)
        a, b, c = f[3:6], f[6:9], f[9:12]
        tot += (a[0] * (b[1] * c[2] - b[2] * c[1]) + a[1] * (b[2] * c[0] - b[0] * c[2]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6
    return tot


def write_motor(folder, name="test_servo", effort=2.94, velocity_deg_s=270, status="verified"):  # 本地电机条目（测试用的假型号）
    local = folder / "motors"; local.mkdir(exist_ok=True)
    path = local / f"{name}.toml"
    path.write_text(f'name = "{name}"\nstatus = "{status}"\neffort = {effort}\nvelocity_deg_s = {velocity_deg_s}\nsource = "测试"\n'
                    'armature_kg_m2 = 0.028\narmature_source = "测试"\n', encoding="utf-8")
    return path

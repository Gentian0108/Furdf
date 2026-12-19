"""FK 自查：写出来的 URDF + DAE 在 Blender 里的样子，对比核心层（model.json）的正运动学。在 Blender 里跑（要 bpy、numpy）。"""
import json
import math
from collections.abc import Sequence
from pathlib import Path

import numpy as np

from furdf.blender import preview
from furdf.core import model, tree, urdf
from furdf.core.model import JointModel, RobotModel
from furdf.core.pipeline import BuildContext
from furdf.core.urdf import UrdfDoc
from furdf.core.vec import Frame

THRESHOLD = 0.01                 # mm 和度共用
MESH_SAMPLES = 200               # 每个网格抽多少个顶点
_MISMATCH = 1e6                  # 网格顶点数对不上时记的偏差（mm），一定超阈值


def _independent(joints: Sequence[JointModel]) -> list[JointModel]:
    return [j for j in joints if j.type != "fixed" and j.mimic is None]


def sample_poses(joints: Sequence[JointModel]) -> list[tuple[str, dict[str, float]]]:
    """四组关节值（zero、cad、a、b）；没有独立活动关节时只有 zero。q 用模型的单位：弧度 / mm。"""
    free = _independent(joints)
    if not free:
        return [("zero", {})]
    a, b = {}, {}
    for i, j in enumerate(free):
        if j.limit is None:                                  # continuous
            a[j.name], b[j.name] = math.radians(37 + 10 * i), math.radians(-120 - 10 * i)
        else:
            span = j.limit.upper - j.limit.lower
            a[j.name], b[j.name] = j.limit.lower + 0.3 * span, j.limit.lower + 0.85 * span
    return [("zero", {j.name: 0.0 for j in free}), ("cad", {j.name: j.zero_offset for j in free}), ("a", a), ("b", b)]


def _rot(f: Frame) -> np.ndarray:
    return np.array([f.x, f.y, f.z], dtype=np.float64).T


def _angle_deg(ra: np.ndarray, rb: np.ndarray) -> float:
    """两个旋转之间的夹角。用反对称部分和迹一起算（atan2），小角度时比 acos 准得多。"""
    d = ra.T @ rb
    v = np.array([d[2, 1] - d[1, 2], d[0, 2] - d[2, 0], d[1, 0] - d[0, 1]]) / 2.0
    return math.degrees(math.atan2(float(np.linalg.norm(v)), (float(np.trace(d)) - 1.0) / 2.0))


def _to_urdf_units(robot: RobotModel, q: dict[str, float]) -> dict[str, float]:
    kind = {j.name: preview.dof_of(j.type) for j in robot.joints}
    return {n: (v / 1000.0 if kind.get(n) == "trans" else v) for n, v in q.items()}


def _cad_links(robot: RobotModel) -> list[str]:
    """从根到它一路上没有 calibrated 关节的 link（含根）。"""
    parent = {j.child: j for j in robot.joints}
    out = []
    for link in (k.name for k in robot.links):
        cur, clean = link, True
        while cur in parent:
            if parent[cur].calibrated:
                clean = False
                break
            cur = parent[cur].parent
        if clean:
            out.append(link)
    return out


def _mesh_name(ob) -> str:
    """DAE 文件名：预览把 link 名存在自定义属性里；Blender 的对象名最多 63 字节，会被截断，不能用。"""
    name = ob.get("furdf_name")
    return f"{name}.dae" if isinstance(name, str) and name else ob.name


def _vertices(ob) -> np.ndarray:
    n = len(ob.data.vertices)
    co = np.empty(n * 3, dtype=np.float32)
    ob.data.vertices.foreach_get("co", co)
    return co.reshape(-1, 3).astype(np.float64)


def check(robot: RobotModel, doc: UrdfDoc, info: preview.SceneInfo, meshes_dir: Path, progress=None) -> dict:
    """fk_check.json 的内容。progress(done, total, message) 可省。"""
    pv = preview
    tick = progress or (lambda done, total, msg: None)
    poses = sample_poses(robot.joints)
    cad_links = _cad_links(robot)
    cad_set = set(cad_links)
    cad_of = {k.name: k.cad_frame for k in robot.links}
    root_cad = cad_of[robot.root]
    total = len(poses) * (len(info.links) + len(info.meshes))
    done = 0
    daes: dict[str, np.ndarray] = {}

    def dae_mm(ob) -> np.ndarray:
        name = _mesh_name(ob)
        if name not in daes:
            P, _N, _T, _c, unit = pv.load_dae(Path(meshes_dir) / name)
            daes[name] = P * (unit * 1000.0)
        return daes[name]

    out_poses = []
    problems: list[str] = []

    def finite(v: float, what: str) -> float:
        """非有限值（NaN、无穷）记一条问题，返回一个一定超阈值的数；Python 的 max 会悄悄丢掉 NaN。"""
        if math.isfinite(v):
            return v
        problems.append(f"{what} 不是有限数字")
        return _MISMATCH

    mesh_max, cad_mesh_max = 0.0, 0.0
    for name, q in poses:
        tick(done, total, f"FK 自查：{name}")
        ref = tree.fk(robot.joints, robot.root, q)
        pv.set_joints(info, _to_urdf_units(robot, q))
        pos_max, ang_max, worst, worst_key = 0.0, 0.0, "", -1.0
        for link, ob in info.links.items():
            M = np.array(pv.world_matrix(ob), dtype=np.float64)
            f = ref[link]
            dp = finite(float(np.linalg.norm(M[:3, 3] * 1000.0 - np.array(f.origin))), f"姿态 {name} 的 {link} 位置差")
            da = finite(_angle_deg(_rot(f), M[:3, :3]), f"姿态 {name} 的 {link} 角度差")
            pos_max, ang_max = max(pos_max, dp), max(ang_max, da)
            if max(dp, da) > worst_key:
                worst, worst_key = link, max(dp, da)
            done += 1
            tick(done, total, f"FK 自查：{name} / {link}")
        for ob, link in info.meshes:
            ref_pts = dae_mm(ob)
            co = _vertices(ob)
            if len(co) != len(ref_pts):
                mesh_max = max(mesh_max, _MISMATCH)
                if name == "cad" and link in cad_set:
                    cad_mesh_max = max(cad_mesh_max, _MISMATCH)
            elif len(co):
                idx = np.unique(np.linspace(0, len(co) - 1, MESH_SAMPLES).round().astype(int))
                M = np.array(pv.world_matrix(ob), dtype=np.float64)
                world_mm = (co[idx] @ M[:3, :3].T + M[:3, 3]) * 1000.0
                inv = cad_of[link].inverse()
                f = ref[link]
                local = ref_pts[idx] @ _rot(inv).T + np.array(inv.origin)
                expect = local @ _rot(f).T + np.array(f.origin)
                mesh_max = max(mesh_max, finite(float(np.linalg.norm(world_mm - expect, axis=1).max()), f"姿态 {name} 的 {link} 网格位置差"))
                if name == "cad" and link in cad_set:
                    design = world_mm @ _rot(root_cad).T + np.array(root_cad.origin)
                    cad_mesh_max = max(cad_mesh_max, finite(float(np.linalg.norm(design - ref_pts[idx], axis=1).max()), f"CAD 姿态 {link} 网格位置差"))
            done += 1
            tick(done, total, f"FK 自查：{name} / 网格 {link}")
        out_poses.append({"name": name, "q": dict(q), "max_pos_mm": pos_max, "max_ang_deg": ang_max, "worst_link": worst})
    pv.set_joints(info, {})
    ok = (not problems and all(p["max_pos_mm"] < THRESHOLD and p["max_ang_deg"] < THRESHOLD for p in out_poses)
          and mesh_max < THRESHOLD and cad_mesh_max < THRESHOLD)
    return {"format": "furdf.fk_check", "version": 1, "poses": out_poses, "mesh_max_mm": mesh_max,
            "cad_pose_mesh_max_mm": cad_mesh_max, "cad_pose_links": cad_links, "threshold": THRESHOLD, "ok": bool(ok), "problems": problems}


def run(ctx: BuildContext) -> None:
    from furdf.blender import steps
    paths = steps.robot_paths(ctx)
    prog = lambda done, total, msg: ctx.progress("fk_check", done, total, msg)  # noqa: E731
    prog(0, 1, "FK 自查：读模型")
    try:
        robot = model.load_model(ctx.build_dir / "model.json")
        doc = urdf.read_urdf(paths["urdf"])
        info = preview.ensure_scene(ctx)
        result = check(robot, doc, info, paths["meshes"], prog)
    except (OSError, ValueError, KeyError, AttributeError) as e:
        ctx.diags.error("E702", "", f"FK 自查读不了输入：{e}", "先重跑前面的步骤")
        return
    (ctx.build_dir / "fk_check.json").write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    prog(1, 1, "FK 自查：完成")

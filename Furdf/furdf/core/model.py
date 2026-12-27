"""plan.json / model.json 的数据类和读写。只存取，不检查内容。"""
import json
import os
from collections.abc import Callable
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, TypeVar

from .config import FOOTPRINT_JOINT, FOOTPRINT_LINK, IsaacCfg, MujocoCfg  # noqa: F401  (FOOTPRINT_* 再导出)
from .diag import Diagnostics, fail
from .kinds.grounds import GroundSpec
from .kinds.joint_types import Limit, Mimic
from .names import PartPattern
from .vec import Frame, Mat4, Vec

Sym6 = tuple[float, float, float, float, float, float]  # xx yy zz xy yz xz，kg·mm²；积项是张量元素（已带负号）

VERSION = 2  # plan.json / model.json；版本 2 加了惯量等五个字段

T = TypeVar("T")
U = TypeVar("U")


@dataclass
class Inertial:
    """link 的 CAD 坐标系里的质量属性：质量 kg，质心 mm，惯量 kg·mm²（绕质心）。"""
    mass_kg: float
    com: Vec
    inertia: Sym6


@dataclass
class LinkModel:
    name: str
    cad_frame: Frame
    color: tuple[float, float, float, float] | None  # None 表示配置没写，由 meshplan.assign_colors 补
    frame_only: bool
    sensor_type: str | None
    collision: bool = True
    coacd_threshold: float | None = None
    fovy_deg: float | None = None
    is_imu: bool = False
    user_color: bool = False
    collision_shape: str = "mesh"
    prim_axis: Vec | None = None
    prim_points: tuple[Vec, ...] = ()
    site_kind: str | None = None
    site_radius_mm: float | None = None
    is_sensor: bool = False
    sensor_part: str | None = None


@dataclass
class MotorUse:
    """关节用的电机型号；要用的数全带在这里，后面的步骤不再读型号库。"""
    model: str
    status: str
    effort: float                   # 最终用的值，N·m
    velocity: float                 # 最终用的值，rad/s
    effort_from: str                # "motor" | "limit"（手写的优先）
    velocity_from: str
    armature: float | None          # kg·m²
    source: str
    armature_source: str | None


@dataclass
class JointModel:
    name: str
    type: str
    parent: str
    child: str
    origin: Frame  # J 相对父 link 的坐标系；长度 mm
    axis: Vec | None  # 在 J 里
    limit: Limit | None
    mimic: Mimic | None
    zero_offset: float
    calibrated: bool
    notes: dict  # 键：direction、origin、off_axis_mm、axis_anchor、origin_anchor（只给报告看）
    motor: MotorUse | None = None
    damping: float | None = None
    friction: float | None = None


@dataclass
class MeshRef:
    key: str
    body: int
    file: str
    unit_mm: float
    transform: Mat4
    mirrored: bool
    instance_path: tuple[str, ...]
    ground: bool
    color: tuple[float, float, float, float] | None = None


@dataclass
class PoseModel:
    name: str
    default: bool = False
    joints: dict[str, float] = field(default_factory=dict)  # 内部单位（转动 rad，滑动 mm）


@dataclass
class LoopModel:
    name: str
    kind: str
    link1: str
    link2: str
    anchor1_mm: Vec
    anchor2_mm: Vec
    local_anchor1_m: Vec
    local_anchor2_m: Vec
    axis_cad: Vec | None = None
    local_axis1: Vec | None = None
    local_axis2: Vec | None = None
    solref: tuple[float, float] | None = None


@dataclass
class ClaimReport:
    per_link: dict[str, int]
    overridden: list[dict]
    spatial: list[dict]
    excluded: list[dict]
    unclaimed: list[dict]
    zero_hit: list[str]


def _mujoco_default() -> dict:
    return asdict(MujocoCfg())


def _isaac_default() -> dict:
    return asdict(IsaacCfg())


@dataclass
class BuildPlan:
    robot: str
    front: Vec
    up: Vec
    mesh_max_dev_mm: float
    mesh_uri: str
    base_link: str
    footprint: bool
    ground: GroundSpec
    links: list[LinkModel]  # 不含 footprint
    joints: list[JointModel]
    meshes: dict[str, list[MeshRef]]  # link 名 → 网格；读的地方用 meshes.get(link, [])
    claims: ClaimReport
    calib_diffs: list[dict]
    diagnostics: Diagnostics
    deferred_calib: list[dict] = field(default_factory=list)
    sensor_checks: list[dict] = field(default_factory=list)
    inertials: dict[str, Inertial] = field(default_factory=dict)  # 只含有质量的 link；表达在 link 的 CAD 坐标系里
    mass_report: dict = field(default_factory=dict)  # 报告「质量」一节的数据
    collision: bool = True  # 计划 8：[robot].collision
    gazebo: dict = field(default_factory=dict)  # 计划 8：只含配置里写了的键
    extra_xml: str | None = None  # 计划 8：附加 XML 文件的原文
    mujoco: dict = field(default_factory=_mujoco_default)  # 计划 9：MujocoCfg 的 asdict
    visual_colors: str = "cad"
    poses: list[PoseModel] = field(default_factory=list)
    urdf_collision: str = "visual"
    isaac: dict = field(default_factory=_isaac_default)
    loops: list[LoopModel] = field(default_factory=list)

    def to_json(self) -> dict:
        return _plan(self)

    @classmethod
    def from_json(cls, d: dict) -> "BuildPlan":
        return _unplan(d)


@dataclass
class RobotModel:
    plan: BuildPlan
    ground_height_mm: float | None
    links: list[LinkModel]  # 含 footprint（如果有）
    joints: list[JointModel]
    root: str


def _frame(f: Frame) -> dict:
    return {"origin": list(f.origin), "x": list(f.x), "y": list(f.y), "z": list(f.z)}


def _unframe(d: dict) -> Frame:
    return Frame(tuple(d["origin"]), tuple(d["x"]), tuple(d["y"]), tuple(d["z"]))


def _opt(v: T | None, fn: Callable[[T], U]) -> U | None:
    return None if v is None else fn(v)


def _link(k: LinkModel) -> dict:
    out = {"name": k.name, "cad_frame": _frame(k.cad_frame), "color": _opt(k.color, list), "frame_only": k.frame_only,
           "sensor_type": k.sensor_type, "collision": k.collision, "coacd_threshold": k.coacd_threshold,
           "fovy_deg": k.fovy_deg, "is_imu": k.is_imu, "user_color": k.user_color, "collision_shape": k.collision_shape}
    if k.prim_axis is not None:
        out["prim_axis"] = list(k.prim_axis)
    if k.prim_points:
        out["prim_points"] = [list(p) for p in k.prim_points]
    if k.site_kind is not None:
        out["site_kind"] = k.site_kind
    if k.site_radius_mm is not None:
        out["site_radius_mm"] = k.site_radius_mm
    if k.is_sensor:
        out["is_sensor"] = True
    if k.sensor_part is not None:
        out["sensor_part"] = k.sensor_part
    return out


def _unlink(d: dict) -> LinkModel:
    col = d.get("collision", True)
    default_shape = "mesh" if col else "none"
    rad = d.get("site_radius_mm")
    return LinkModel(d["name"], _unframe(d["cad_frame"]), _opt(d["color"], tuple), d["frame_only"], d["sensor_type"],
                     col, d.get("coacd_threshold"), d.get("fovy_deg"), d.get("is_imu", False),
                     d.get("user_color", False), d.get("collision_shape", default_shape),
                     _opt(d.get("prim_axis"), tuple), tuple(tuple(p) for p in d.get("prim_points", ())),
                     d.get("site_kind"), None if rad is None else float(rad),
                     d.get("is_sensor", False), d.get("sensor_part"))


def _joint(j: JointModel) -> dict:
    return {"name": j.name, "type": j.type, "parent": j.parent, "child": j.child, "origin": _frame(j.origin), "axis": _opt(j.axis, list),
            "limit": _opt(j.limit, lambda m: {"lower": m.lower, "upper": m.upper, "effort": m.effort, "velocity": m.velocity,
                                              "placeholder": m.placeholder}),
            "mimic": _opt(j.mimic, lambda m: {"joint": m.joint, "multiplier": m.multiplier, "offset": m.offset}),
            "zero_offset": j.zero_offset, "calibrated": j.calibrated, "notes": j.notes,
            "motor": _opt(j.motor, asdict), "damping": j.damping, "friction": j.friction}


def _unjoint(d: dict) -> JointModel:
    return JointModel(d["name"], d["type"], d["parent"], d["child"], _unframe(d["origin"]), _opt(d["axis"], tuple),
                      _opt(d["limit"], lambda m: Limit(m["lower"], m["upper"], m["effort"], m["velocity"], m["placeholder"])),
                      _opt(d["mimic"], lambda m: Mimic(m["joint"], m["multiplier"], m["offset"])), d["zero_offset"], d["calibrated"], d["notes"],
                      _opt(d.get("motor"), lambda m: MotorUse(**m)), d.get("damping"), d.get("friction"))


def _loop(lp: LoopModel) -> dict:
    return {
        "name": lp.name, "kind": lp.kind, "link1": lp.link1, "link2": lp.link2,
        "anchor1_mm": list(lp.anchor1_mm), "anchor2_mm": list(lp.anchor2_mm),
        "local_anchor1_m": list(lp.local_anchor1_m), "local_anchor2_m": list(lp.local_anchor2_m),
        "axis_cad": _opt(lp.axis_cad, list),
        "local_axis1": _opt(lp.local_axis1, list), "local_axis2": _opt(lp.local_axis2, list),
        "solref": _opt(lp.solref, list),
    }


def _unloop(d: dict) -> LoopModel:
    sr = d.get("solref")
    return LoopModel(
        d["name"], d.get("kind", "connect"), d["link1"], d["link2"],
        tuple(d["anchor1_mm"]), tuple(d["anchor2_mm"]),
        tuple(d["local_anchor1_m"]), tuple(d["local_anchor2_m"]),
        _opt(d.get("axis_cad"), tuple),
        _opt(d.get("local_axis1"), tuple), _opt(d.get("local_axis2"), tuple),
        None if sr is None else (float(sr[0]), float(sr[1])),
    )


def _plan(p: BuildPlan) -> dict:
    g, c = p.ground, p.claims
    return {"robot": p.robot, "front": list(p.front), "up": list(p.up), "mesh_max_dev_mm": p.mesh_max_dev_mm, "mesh_uri": p.mesh_uri,
            "base_link": p.base_link, "footprint": p.footprint,
            "ground": {"kind": g.kind,
                       "patterns": [{"kind": q.kind, "segments": list(q.segments), "body": q.body, "raw": q.raw} for q in g.patterns],
                       "height_mm": g.height_mm},
            "links": [_link(k) for k in p.links], "joints": [_joint(j) for j in p.joints],
            "meshes": {name: [{"key": m.key, "body": m.body, "file": m.file, "unit_mm": m.unit_mm, "transform": list(m.transform),
                               "mirrored": m.mirrored, "instance_path": list(m.instance_path), "ground": m.ground,
                               "color": _opt(m.color, list)} for m in refs]
                       for name, refs in p.meshes.items()},
            "claims": {"per_link": c.per_link, "overridden": c.overridden, "spatial": c.spatial, "excluded": c.excluded,
                       "unclaimed": c.unclaimed, "zero_hit": c.zero_hit},
            "calib_diffs": p.calib_diffs, "diagnostics": p.diagnostics.to_json(), "deferred_calib": p.deferred_calib,
            "sensor_checks": p.sensor_checks,
            "inertials": {k: {"mass_kg": i.mass_kg, "com": list(i.com), "inertia": list(i.inertia)} for k, i in p.inertials.items()},
            "mass_report": p.mass_report, "collision": p.collision, "gazebo": p.gazebo, "extra_xml": p.extra_xml,
            "mujoco": p.mujoco, "visual_colors": p.visual_colors,
            "poses": [{"name": x.name, "default": x.default, "joints": dict(x.joints)} for x in p.poses],
            **({"urdf_collision": p.urdf_collision} if p.urdf_collision != "visual" else {}),
            **({"isaac": p.isaac} if p.isaac != _isaac_default() else {}),
            **({"loops": [_loop(lp) for lp in p.loops]} if p.loops else {})}


def _unplan(d: dict) -> BuildPlan:
    g, c = d["ground"], d["claims"]
    return BuildPlan(d["robot"], tuple(d["front"]), tuple(d["up"]), d["mesh_max_dev_mm"], d["mesh_uri"], d["base_link"], d["footprint"],
                     GroundSpec(g["kind"], tuple(PartPattern(q["kind"], tuple(q["segments"]), q["body"], q["raw"]) for q in g["patterns"]),
                                g["height_mm"]),
                     [_unlink(k) for k in d["links"]], [_unjoint(j) for j in d["joints"]],
                     {name: [MeshRef(m["key"], m["body"], m["file"], m["unit_mm"], tuple(m["transform"]), m["mirrored"],
                                     tuple(m["instance_path"]), m["ground"], _opt(m.get("color"), tuple)) for m in refs]
                      for name, refs in d["meshes"].items()},
                     ClaimReport(c["per_link"], c["overridden"], c["spatial"], c["excluded"], c["unclaimed"], c["zero_hit"]),
                     d["calib_diffs"], Diagnostics.from_json(d["diagnostics"]), d["deferred_calib"], d["sensor_checks"],
                     {k: Inertial(i["mass_kg"], tuple(i["com"]), tuple(i["inertia"])) for k, i in d["inertials"].items()},
                     d["mass_report"], d["collision"], d["gazebo"], d["extra_xml"],
                     {**_mujoco_default(), **d["mujoco"]} if "mujoco" in d else _mujoco_default(),
                     d.get("visual_colors", "cad"),
                     [PoseModel(x["name"], bool(x.get("default", False)), {k: float(v) for k, v in x.get("joints", {}).items()})
                      for x in d.get("poses", ())],
                     d.get("urdf_collision", "visual"),
                     {**_isaac_default(), **d["isaac"]} if "isaac" in d else _isaac_default(),
                     [_unloop(x) for x in d.get("loops", ())])


def _write(path: Path, fmt: str, body: dict) -> None:
    path = Path(path)
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps({"format": fmt, "version": VERSION, **body}, ensure_ascii=False, indent=1), encoding="utf-8")
    os.replace(tmp, path)


def _read(path: Path, fmt: str, build: Callable[[dict], Any]) -> Any:
    path = Path(path)
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        raise fail("E702", "", f"找不到文件：{path}", "先跑一遍构建") from None
    except UnicodeDecodeError:
        raise fail("E701", "", f"{path.name} 不是 UTF-8：{path}", "删掉 cache/build 后重新构建") from None
    except OSError as e:
        raise fail("E702", "", f"读不了文件：{path}（{e.strerror}）") from None
    try:
        data = json.loads(text)
        ver = data["version"]
        if data["format"] != fmt or type(ver) is not int or ver != VERSION:
            raise fail("E701", "", f"{path.name} 的格式或版本不符：要 {fmt} 版本 {VERSION}，实际是 {data['format']} 版本 {data['version']}",
                       "版本 2 起带质量和惯量；用同一版工具重新构建")
        return build(data)
    except (ValueError, KeyError, TypeError, IndexError, AttributeError) as e:
        raise fail("E701", "", f"{path.name} 不是完整的 {fmt} 文件：{e!r}", "删掉 cache/build 后重新构建") from None


def save_plan(plan: BuildPlan, path: Path) -> None:
    _write(path, "furdf.plan", _plan(plan))


def load_plan(path: Path) -> BuildPlan:
    return _read(path, "furdf.plan", _unplan)


def save_model(model: RobotModel, path: Path) -> None:
    _write(path, "furdf.model", {"plan": _plan(model.plan), "ground_height_mm": model.ground_height_mm,
                                 "links": [_link(k) for k in model.links], "joints": [_joint(j) for j in model.joints], "root": model.root})


def load_model(path: Path) -> RobotModel:
    return _read(path, "furdf.model",
                 lambda d: RobotModel(_unplan(d["plan"]), d["ground_height_mm"], [_unlink(k) for k in d["links"]],
                                      [_unjoint(j) for j in d["joints"]], d["root"]))

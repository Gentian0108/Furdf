from __future__ import annotations

import math
import re
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

from . import schema, symmetry
from .diag import Diagnostics
from .kinds.anchors import DESIGN_AXES
from .kinds.grounds import GroundSpec, parse_ground
from .kinds.joint_types import Limit, Mimic
from .names import PartPattern, parse_pattern
from .schema import (
    ISAAC_KEYS, ISAAC_VISUAL_MESHES, LOOP_KEYS, LOOP_KINDS, MUJOCO_WHEEL_KEYS, ROBOT_KEYS, SENSOR_KEYS, URDF_COLLISIONS,
    WHEEL_KINDS, Key,
)
from .vec import Vec

FOOTPRINT_LINK = "base_footprint"
FOOTPRINT_JOINT = "base_footprint_joint"
PLANAR_JOINTS = ("planar_x", "planar_y", "planar_yaw")
NAME_RE = re.compile(r"[A-Za-z0-9_]+")
VISUAL_COLOR_MODES = ("cad", "links")
COLLISION_SHAPES = ("mesh", "cylinder", "box", "capsule", "sphere")
PRIMITIVE_SHAPES = ("cylinder", "box", "capsule", "sphere")
SITE_KINDS = ("point", "touch", "force")


@dataclass
class RobotCfg:
    name: str
    output: str
    front: Vec
    up: Vec
    mesh_max_dev_mm: float
    mesh_uri: str
    include_hidden: bool
    unclaimed: str
    blender: str
    calib: str | None
    exclude: tuple[PartPattern, ...]
    total_mass_kg: float | None = None
    collision: bool = True
    extra_xml: str | None = None  # 绝对路径
    visual_colors: str = "cad"
    urdf_collision: str = "visual"


@dataclass
class BaseCfg:
    link: str
    origin: dict | None
    footprint: bool
    ground: GroundSpec


@dataclass
class LinkCfg:
    name: str
    parts: tuple[PartPattern, ...]
    color: tuple[float, float, float] | None
    where: str
    collision: bool = True
    coacd_threshold: float | None = None
    collision_shape: str = "mesh"


@dataclass
class JointCfg:
    name: str
    type: str
    parent: str
    child: str
    axis: str | dict | None
    origin: dict | None
    zero_offset: float
    limit: Limit | None
    mimic: Mimic | None
    child_axes: str
    axes: dict | None
    offset: tuple[Vec, Vec] | None  # (xyz mm, rpy 弧度)
    where: str
    motor: str | None = None
    limit_written: tuple[str, ...] = ()     # limit 里手写了 "effort"、"velocity" 中的哪几个
    damping: float | None = None
    friction: float | None = None


@dataclass
class SensorCfg:
    name: str
    parent: str
    part: PartPattern | None
    type: str | None
    origin: dict | None
    axes: dict | None
    offset: tuple[Vec, Vec] | None
    extra_frames: bool
    where: str
    fovy_deg: float | None = None
    imu: bool | None = None
    collision: bool = True
    collision_shape: str = "mesh"


@dataclass
class MassCfg:
    patterns: tuple[PartPattern, ...]
    mass_kg: float | None
    density_g_cm3: float | None
    source: str | None
    where: str


@dataclass
class MujocoCfg:
    enabled: bool = True
    base: str = "auto"  # "auto" | "fixed" | "free" | "planar"
    actuators: str = "auto"  # "auto" | "none"
    response_hz: float = 5.0  # > 0
    coacd_threshold: float = 0.05  # 0.01–1，CoACD 允许的凹陷程度，越小块越多
    mjx: bool = False
    max_hulls_per_link: int | None = None
    overrides: dict[str, dict] = field(default_factory=dict)  # 关节名 → {"kp": float} 或 {"kv": float}
    exclude_contacts: list[list[str]] = field(default_factory=list)  # [["link_a", "link_b"], ...]
    connects: list[dict] = field(default_factory=list)  # config 阶段存 {"body1", "body2", "anchor", "where"}；plan 阶段换成 {"body1", "body2", "anchor_mm"}
    wheels: list[dict] = field(default_factory=list)  # config 阶段存 {"link", "kind", "rollers", "radius_mm", "roller_radius_mm", "roller_angle_deg", "where"}；plan 阶段换成含 "joint" 的确定值


@dataclass
class PoseCfg:
    name: str
    default: bool
    joints: dict[str, float]  # 按配置单位：转动关节为度，滑动关节为 mm
    where: str


@dataclass
class SiteCfg:
    name: str
    parent: str
    origin: dict | None
    axes: dict | None = None
    offset: tuple[Vec, Vec] | None = None
    kind: str = "point"
    radius_mm: float = 5.0
    where: str = ""


@dataclass
class IsaacCfg:
    enabled: bool = False
    visual_mesh: str = "obj"
    fix_base: bool | None = None
    merge_fixed_joints: bool = True
    self_collisions: bool = False
    export_usd: bool = False


@dataclass
class LoopCfg:
    name: str
    kind: str
    link1: str
    link2: str
    anchor: dict
    anchor2: dict | None = None
    axis: str | dict | None = None
    solref: tuple[float, float] | None = None
    where: str = ""


@dataclass
class Config:
    robot: RobotCfg
    base: BaseCfg
    links: list[LinkCfg]
    joints: list[JointCfg]
    sensors: list[SensorCfg]
    path: Path
    work_dir: Path
    output_dir: Path
    masses: list[MassCfg] = field(default_factory=list)
    gazebo: dict = field(default_factory=dict)  # 只含写了的键：mu1、mu2（float）、self_collide（bool）
    mujoco: MujocoCfg = field(default_factory=MujocoCfg)  # 计划 9
    poses: list[PoseCfg] = field(default_factory=list)
    sites: list[SiteCfg] = field(default_factory=list)
    isaac: IsaacCfg = field(default_factory=IsaacCfg)
    loops: list[LoopCfg] = field(default_factory=list)


@dataclass
class CalibEntry:
    frame: str
    aliases: tuple[str, ...]
    relative_to: str | None
    xyz: Vec  # mm
    rpy: Vec  # 弧度
    joint_positions: dict[str, float]  # 按配置的单位（度 / mm）原样存
    source: str
    where: str


GAZEBO_KEYS = (Key("mu1", "float"), Key("mu2", "float"), Key("self_collide", "bool"))
MUJOCO_KEYS = (Key("enabled", "bool", default=True), Key("base", "str", default="auto"),
               Key("actuators", "str", default="auto"), Key("response_hz", "float", default=5.0),
               Key("coacd_threshold", "float", default=0.05), Key("mjx", "bool", default=False),
               Key("max_hulls_per_link", "int"), Key("exclude_contacts", "any"))
MUJOCO_ACTUATOR_KEYS = (Key("joint", "str", required=True), Key("kp", "float"), Key("kv", "float"))
MUJOCO_CONNECT_KEYS = (Key("body1", "str", required=True), Key("body2", "str", required=True), Key("anchor", "table", required=True))
BASE_KEYS = (Key("link", "str", required=True), Key("origin", "table"), Key("footprint", "bool", default=False), Key("ground", "any", default="none"))
LINK_KEYS = (Key("name", "str", required=True), Key("parts", "patterns"), Key("color", "vec3"),
             Key("collision", "any", default=True), Key("coacd_threshold", "float"))
POSE_KEYS = (Key("name", "str", required=True), Key("default", "bool", default=False), Key("joints", "table", required=True))
JOINT_KEYS = (Key("name", "str", required=True), Key("type", "str", required=True), Key("parent", "str", required=True), Key("child", "str", required=True),
              Key("axis", "any"), Key("origin", "table"), Key("zero_offset", "float", unit="angle", default=0.0), Key("limit", "table"), Key("mimic", "table"),
              Key("child_axes", "str", default="parent"), Key("axes", "table"), Key("offset", "table"), Key("motor", "str"),
              Key("damping", "float"), Key("friction", "float"))
SITE_KEYS = (Key("name", "str", required=True), Key("parent", "str", required=True), Key("origin", "table", required=True),
             Key("axes", "table"), Key("offset", "table"), Key("kind", "str", default="point"),
             Key("radius", "float", unit="length"))
MIRROR_KEYS = symmetry.MIRROR_KEYS
MASS_KEYS = (Key("parts", "patterns", required=True), Key("mass", "float", unit="mass"), Key("density", "float", unit="density"), Key("source", "str"))
OFFSET_KEYS = (Key("xyz", "vec3", unit="length"), Key("rpy", "vec3", unit="angle"))
AXES_KEYS = (Key("x", "any"), Key("y", "any"), Key("z", "any"), Key("keep", "str"))
CALIB_KEYS = (Key("frame", "str", required=True), Key("aliases", "strlist"), Key("relative_to", "str"), Key("xyz", "vec3", unit="length", required=True),
              Key("rpy", "vec3", unit="angle", required=True), Key("joint_positions", "table"), Key("source", "str"))


def sensor_prefix(link_name: str) -> str:
    return link_name[:-5] if link_name.endswith("_link") and len(link_name) > 5 else link_name


def sensor_joint_name(link_name: str) -> str:
    return sensor_prefix(link_name) + "_joint"


def site_joint_name(site_name: str) -> str:
    return sensor_joint_name(site_name)


def _read_toml(path: Path, diags: Diagnostics, code_enc: str = "E101", code_syntax: str = "E102", what: str = "配置文件") -> dict | None:
    try:
        text = Path(path).read_text(encoding="utf-8-sig")
    except FileNotFoundError:
        diags.error("E702", "", f"找不到{what}：{path}")
        return None
    except UnicodeDecodeError:
        diags.error(code_enc, "", f"{what}不是 UTF-8 编码：{path}", "用编辑器把它另存为 UTF-8（Windows 记事本：另存为 → 编码选 UTF-8）")
        return None
    except OSError as e:
        diags.error("E702", "", f"读不了{what}：{path}（{e.strerror}）")
        return None
    try:
        return tomllib.loads(text)
    except tomllib.TOMLDecodeError as e:
        hint = ""
        if code_syntax == "E102" and any(ln.strip().startswith("```") for ln in text.splitlines()):
            hint = "文件里有 Markdown 的代码围栏：只保留围栏里面的 TOML，把围栏那两行和围栏外面的说明文字删掉，再存一次。"
        diags.error(code_syntax, "", f"{what}的 TOML 语法有错：{e}", hint)
        return None


def _offset(table: dict | None, where: str, d: Diagnostics) -> tuple[Vec, Vec] | None:
    if table is None:
        return None
    n0 = len(d.items)
    schema.check_keys(table, OFFSET_KEYS, where, d)
    xyz = schema.read_vec_length(table, "xyz", where, d)
    rpy = schema.read_vec_angle(table, "rpy", where, d)
    if len(d.items) != n0:
        return None
    return (xyz or (0.0, 0.0, 0.0), rpy or (0.0, 0.0, 0.0))


def _axes(table: dict | None, where: str, d: Diagnostics) -> dict | None:
    if table is None:
        return None
    if schema.check_keys(table, AXES_KEYS, where, d) and "keep" in table and table["keep"] not in ("x", "y", "z"):
        d.error("E111", f"{where}.keep", "keep 只能写 x、y 或 z")
    return table


def _parse_collision(raw_col: object, where: str, d: Diagnostics) -> tuple[bool, str, bool]:
    if isinstance(raw_col, bool):
        return raw_col, ("mesh" if raw_col else "none"), True
    if isinstance(raw_col, str):
        if raw_col in COLLISION_SHAPES:
            return True, raw_col, True
        d.error("E108", f"{where}.collision", f"未知的碰撞形状 {raw_col!r}", candidates=list(COLLISION_SHAPES))
        return True, "mesh", False
    d.error("E111", f"{where}.collision", f"collision 要写 true / false 或碰撞形状名，现在是 {raw_col!r}")
    return True, "mesh", False


class _Names:
    def __init__(self, d: Diagnostics, mujoco_on: bool = False) -> None:
        self.d = d
        self.mujoco_on = mujoco_on      # MuJoCo 输出开着时，有两个名字不能用
        self.seen: dict[str, dict[str, str]] = {"link": {}, "joint": {}, "pose": {}}

    def reserve(self, space: str, name: str, owner: str) -> None:
        self.seen[space][name.lower()] = owner

    def check(self, value: str, where: str, space: str | None = None) -> bool:
        if not NAME_RE.fullmatch(value):
            self.d.error("E105", where, f"名字 {value!r} 里有不允许的字符", "只能用英文字母、数字和下划线")
            return False
        if self.mujoco_on and ((space == "link" and value == "world") or (space == "robot" and value.lower() == "scene")):
            what = "link 名 world 和 MuJoCo 的世界 body 重名" if space == "link" else "机器人名 scene 会让 MuJoCo 的 scene.xml 和 <机器人名>.xml 重名（文件名不分大小写）"
            self.d.error("E105", where, f"名字 {value!r} 不能用：{what}", "换一个名字，或在配置里写 [mujoco] enabled = false 关掉 MuJoCo 输出")
            return False
        return True

    def claim(self, space: str, name: str, where: str, owner: str, generated_from: str | None = None) -> None:
        old = self.seen[space].get(name.lower())
        if old is not None:
            what = f"自动生成的名字 {name}" if generated_from else f"名字 {name}"
            self.d.error("E104", where, f"{what} 和 {old} 重名（不区分大小写）", "换一个名字")
            return
        self.seen[space][name.lower()] = owner


def _tab(t: dict, key: str) -> dict | None:
    v = t.get(key)
    return v if isinstance(v, dict) else None


def _label(kind: str, n: int, table: dict) -> str:
    name = table.get("name")
    return f"{kind}[{name}]" if isinstance(name, str) and name else f"{kind}[#{n + 1}]"


def load_config(path: Path, diags: Diagnostics) -> Config | None:
    d = Diagnostics()
    cfg = _load(Path(path).expanduser().resolve(), d)
    diags.extend(d)
    return None if d.has_errors else cfg


def _read_mujoco(m: object, present: bool, d: Diagnostics) -> MujocoCfg:
    cfg = MujocoCfg()
    if not present:
        return cfg
    if not isinstance(m, dict):
        d.error("E111", "mujoco", "mujoco 要写成单个表 [mujoco]，不是 [[mujoco]] 数组")
        return cfg
    schema.check_keys(m, MUJOCO_KEYS, "mujoco", d, extra=("actuator", "connect", "wheel"))
    for bk in ("enabled", "mjx"):
        if isinstance(m.get(bk), bool):
            setattr(cfg, bk, m[bk])
    mh = m.get("max_hulls_per_link")
    if isinstance(mh, int) and not isinstance(mh, bool):
        if mh < 1:
            d.error("E111", "mujoco.max_hulls_per_link", "max_hulls_per_link 必须是大于等于 1 的整数")
        else:
            cfg.max_hulls_per_link = mh
    for k, choices in (("base", ("auto", "fixed", "free", "planar")), ("actuators", ("auto", "none"))):
        v = m.get(k)
        if isinstance(v, str):
            if v in choices:
                setattr(cfg, k, v)
            else:
                d.error("E111", f"mujoco.{k}", f"{k} 只能写 " + "、".join(f'"{c}"' for c in choices) + f"，现在是 {v!r}")
    hz = m.get("response_hz")
    if schema.is_number(hz):
        if hz <= 0:
            d.error("E111", "mujoco.response_hz", "response_hz 要大于 0")
        else:
            cfg.response_hz = float(hz)
    ct = m.get("coacd_threshold")
    if schema.is_number(ct):          # 类型不对的 check_keys 已经报过了
        if 0.01 <= ct <= 1:
            cfg.coacd_threshold = float(ct)
        else:
            d.error("E111", "mujoco.coacd_threshold", "coacd_threshold 要在 0.01 到 1 之间", "默认 0.05；越小分得越细、碰撞块越多")
    if "exclude_contacts" in m:
        exc = m["exclude_contacts"]
        if not isinstance(exc, list):
            d.error("E111", "mujoco.exclude_contacts", "exclude_contacts 要写成二元字符串列表，例如 [[\"link_a\", \"link_b\"]]")
        else:
            for i, pair in enumerate(exc):
                pw = f"mujoco.exclude_contacts[{i}]"
                if not (isinstance(pair, list) and len(pair) == 2 and all(isinstance(x, str) and x for x in pair)):
                    d.error("E111", pw, "每一项都要写成两个非空 link 名的列表 [\"link_a\", \"link_b\"]")
                    continue
                if pair[0] == pair[1]:
                    d.error("E111", pw, f"不能把同一个 link {pair[0]!r} 和自己排除碰撞")
                    continue
                cfg.exclude_contacts.append([pair[0], pair[1]])
    acts = m.get("actuator", [])
    if not (isinstance(acts, list) and all(isinstance(t, dict) for t in acts)):
        d.error("E111", "mujoco.actuator", "actuator 要写成 [[mujoco.actuator]] 表数组")
    else:
        for n, t in enumerate(acts):
            joint = t.get("joint")
            w = f"mujoco.actuator[{joint if isinstance(joint, str) else n}]"
            ok = schema.check_keys(t, MUJOCO_ACTUATOR_KEYS, w, d)
            if not ok:
                continue
            if joint in cfg.overrides:
                d.error("E111", w, f"关节 {joint} 的执行器写了两次")
                continue
            if ("kp" in t) == ("kv" in t):
                d.error("E111", w, "kp 和 kv 要写且只写一个", "位置执行器写 kp，速度执行器写 kv")
                continue
            k = "kp" if "kp" in t else "kv"
            v = float(t[k])
            if k == "kp" and v <= 0:
                d.error("E111", f"{w}.kp", "kp 要大于 0", "位置执行器的刚度必须是正数")
                continue
            if k == "kv" and v < 0:
                d.error("E111", f"{w}.kv", "kv 不能小于 0", "阻尼系数不能是负数（0 可以）")
                continue
            cfg.overrides[joint] = {k: v}
    conns = m.get("connect", [])
    if not (isinstance(conns, list) and all(isinstance(t, dict) for t in conns)):
        d.error("E111", "mujoco.connect", "connect 要写成 [[mujoco.connect]] 表数组")
    else:
        for n, t in enumerate(conns):
            w = f"mujoco.connect[{n}]"
            if not schema.check_keys(t, MUJOCO_CONNECT_KEYS, w, d):
                continue
            b1, b2 = t["body1"], t["body2"]
            if not b1 or not b2:
                if not b1:
                    d.error("E111", f"{w}.body1", "body1 不能为空字符串")
                if not b2:
                    d.error("E111", f"{w}.body2", "body2 不能为空字符串")
                continue
            if b1 == b2:
                d.error("E111", w, f"body1 和 body2 不能是同一个 link {b1!r}")
                continue
            cfg.connects.append({"body1": b1, "body2": b2, "anchor": t["anchor"], "where": w})
    wheels = m.get("wheel", [])
    if not (isinstance(wheels, list) and all(isinstance(t, dict) for t in wheels)):
        d.error("E111", "mujoco.wheel", "wheel 要写成 [[mujoco.wheel]] 表数组")
    else:
        seen_wheel_links: set[str] = set()
        for n, t in enumerate(wheels):
            raw_lk = t.get("link")
            w = f"mujoco.wheel[{raw_lk}]" if (isinstance(raw_lk, str) and raw_lk and "links" not in t) else f"mujoco.wheel[{n}]"
            err0 = len(d.items)
            schema.check_keys(t, MUJOCO_WHEEL_KEYS, w, d)

            has_link = "link" in t
            has_links = "links" in t
            targets: list[tuple[str, str]] = []
            if not has_link and not has_links:
                d.error("E110", w, "缺少目标 link：必须写 link 或 links", "单个轮子写 link = \"...\"；多个轮子写 links = [\"...\"]")
            elif has_link and has_links:
                d.error("E111", w, "link 和 links 互斥，不能同时写", "单个轮子写 link = \"...\"；多个轮子写 links = [\"...\"]")
            elif has_link:
                if isinstance(raw_lk, str):
                    if not raw_lk:
                        d.error("E111", f"{w}.link", "link 不能为空字符串")
                    else:
                        targets.append((raw_lk, f"{w}.link"))
            else:
                raw_lks = t.get("links")
                if isinstance(raw_lks, list) and all(isinstance(x, str) for x in raw_lks):
                    if not raw_lks:
                        d.error("E111", f"{w}.links", "links 不能为空列表，至少写一个 link 名")
                    else:
                        for idx, item in enumerate(raw_lks):
                            if not item:
                                d.error("E111", f"{w}.links[{idx}]", "links 里的 link 名不能为空字符串")
                            else:
                                targets.append((item, f"{w}.links[{idx}]"))

            raw_kind = t.get("kind")
            kind = ""
            if isinstance(raw_kind, str):
                if raw_kind in WHEEL_KINDS:
                    kind = raw_kind
                else:
                    d.error("E108", f"{w}.kind", f"未知的辊子轮类型 {raw_kind!r}", candidates=list(WHEEL_KINDS))

            rollers = 12
            if "rollers" in t and isinstance(t["rollers"], int) and not isinstance(t["rollers"], bool):
                if 6 <= t["rollers"] <= 32:
                    rollers = t["rollers"]
                else:
                    d.error("E111", f"{w}.rollers", f"rollers 要在 6 到 32 之间，现在是 {t['rollers']}")

            rad = schema.read_length(t, "radius", w, d)
            if rad is not None and rad <= 0:
                rkey = next((k for k in ("radius_mm", "radius_m") if k in t), "radius_mm")
                d.error("E111", f"{w}.{rkey}", f"{rkey} 要大于 0")
                rad = None

            rrad = schema.read_length(t, "roller_radius", w, d)
            if rrad is not None and rrad <= 0:
                rrkey = next((k for k in ("roller_radius_mm", "roller_radius_m") if k in t), "roller_radius_mm")
                d.error("E111", f"{w}.{rrkey}", f"{rrkey} 要大于 0")
                rrad = None

            if rad is not None and rrad is not None and rrad >= rad:
                rrkey = next((k for k in ("roller_radius_mm", "roller_radius_m") if k in t), "roller_radius_mm")
                d.error("E111", f"{w}.{rrkey}", f"辊子半径（{rrad:g} mm）必须小于轮子外半径（{rad:g} mm）")

            ang_rad = schema.read_angle(t, "roller_angle", w, d)
            ang_deg: float | None = None
            if ang_rad is not None:
                ang_deg = float(t["roller_angle_deg"]) if "roller_angle_deg" in t else math.degrees(ang_rad)
                if ang_deg == 0.0:
                    ang_deg = 0.0
                if not (-85.0 < ang_deg < 85.0):
                    akey = next((k for k in ("roller_angle_deg", "roller_angle_rad") if k in t), "roller_angle_deg")
                    d.error("E111", f"{w}.{akey}",
                            f"roller_angle 要在 -85° 到 85° 之间（不能达到 ±90°），现在折合 {ang_deg:g}°",
                            "±90° 时被动辊子转轴与主轮轴垂直，无法沿轮周排布；omni 轮常取 0°，mecanum 轮常取 ±45°")
                    ang_deg = None

            valid_targets: list[str] = []
            for lk_nm, lk_where in targets:
                if lk_nm in seen_wheel_links:
                    d.error("E111", lk_where, f"link {lk_nm!r} 在 [[mujoco.wheel]] 里重复配置了多次")
                else:
                    seen_wheel_links.add(lk_nm)
                    valid_targets.append(lk_nm)

            if len(d.items) == err0 and kind:
                for lk_nm in valid_targets:
                    cfg.wheels.append({
                        "link": lk_nm,
                        "kind": kind,
                        "rollers": rollers,
                        "radius_mm": rad,
                        "roller_radius_mm": rrad,
                        "roller_angle_deg": ang_deg,
                        "where": f"mujoco.wheel[{lk_nm}]",
                    })
    return cfg


def _read_isaac(raw: object, present: bool, d: Diagnostics) -> IsaacCfg:
    cfg = IsaacCfg()
    if not present:
        return cfg
    if not isinstance(raw, dict):
        d.error("E111", "isaac", "isaac 要写成单个表 [isaac]，不是 [[isaac]] 数组")
        return cfg
    schema.check_keys(raw, ISAAC_KEYS, "isaac", d)
    for k in ("enabled", "fix_base", "merge_fixed_joints", "self_collisions", "export_usd"):
        if isinstance(raw.get(k), bool):
            setattr(cfg, k, raw[k])
    vm = raw.get("visual_mesh")
    if isinstance(vm, str):
        if vm in ISAAC_VISUAL_MESHES:
            cfg.visual_mesh = vm
        else:
            d.error("E108", "isaac.visual_mesh", f"未知的 Isaac 显示网格格式 {vm!r}", '写 "obj" 或 "dae"', list(ISAAC_VISUAL_MESHES))
    return cfg


def _read_loops(items: list[dict], names: _Names, d: Diagnostics) -> list[LoopCfg]:
    out, seen = [], {}
    for n, t in enumerate(items):
        w, err0 = _label("loop", n, t), len(d.items)
        schema.check_keys(t, LOOP_KEYS, w, d)
        name = f"loop_{n + 1}" if "name" not in t else (t["name"] if isinstance(t["name"], str) and names.check(t["name"], f"{w}.name") else "")
        if name:
            if name.lower() in seen:
                d.error("E109", f"{w}.name" if "name" in t else w, f"闭合约束名字 {name} 和 {seen[name.lower()]} 重复（不区分大小写）", "给每条 [[loop]] 起不同的名字")
            else:
                seen[name.lower()] = w
        raw_kind = t.get("kind", "connect")
        kind = raw_kind if isinstance(raw_kind, str) and raw_kind in LOOP_KINDS else ""
        if isinstance(raw_kind, str) and raw_kind not in LOOP_KINDS:
            d.error("E108", f"{w}.kind", f"未知的闭合约束类型 {raw_kind!r}", candidates=list(LOOP_KINDS))
        lk1, lk2 = t.get("link1"), t.get("link2")
        for key, val in (("link1", lk1), ("link2", lk2)):
            if isinstance(val, str) and not val:
                d.error("E111", f"{w}.{key}", f"{key} 不能为空字符串")
        if isinstance(lk1, str) and lk1 and lk1 == lk2:
            d.error("E108", w, f"闭合约束的两端不能是同一个 link：{lk1!r}")
        axis = t.get("axis")
        if kind == "hinge" and "axis" not in t:
            d.error("E110", f"{w}.axis", 'kind = "hinge" 的闭合约束必须写 axis（铰链轴向）')
        elif kind and kind != "hinge" and "axis" in t:
            d.error("E108", f"{w}.axis", f"kind = {kind!r} 的闭合约束不能写 axis", '只有 kind = "hinge" 才能写 axis')
        elif "axis" in t and not isinstance(axis, (str, dict)):
            d.error("E111", f"{w}.axis", "axis 要写成方向词或内联表")
        solref: tuple[float, float] | None = None
        if "solref" in t:
            sr = t["solref"]
            if not (isinstance(sr, list) and len(sr) == 2 and all(schema.is_number(x) for x in sr)) or sr[0] <= 0 or sr[1] <= 0:
                d.error("E111", f"{w}.solref", f"solref 要写成两个正数的列表 [timeconst, dampratio]，现在是 {sr!r}")
            else:
                solref = (float(sr[0]), float(sr[1]))
        if len(d.items) == err0 and name and kind and isinstance(lk1, str) and isinstance(lk2, str) and isinstance(t.get("anchor"), dict):
            out.append(LoopCfg(name, kind, lk1, lk2, t["anchor"], _tab(t, "anchor2"), axis, solref, w))
    return out


def _load(path: Path, d: Diagnostics) -> Config | None:
    data = _read_toml(path, d)
    if data is None:
        return None
    data = symmetry.expand_mirrors(data, d)
    top_tables = ("robot", "base", "link", "joint", "sensor", "site", "mirror", "mass", "gazebo", "mujoco", "isaac", "loop", "pose")
    for k in data:
        if k not in top_tables:
            d.error("E103", k, f"未知的表 {k}", candidates=schema.similar(k, list(top_tables)))
    for k in ("robot", "base"):
        if not isinstance(data.get(k), dict):
            d.error("E110", k, f"缺少 [{k}] 表")
    for k in ("link", "joint", "sensor", "site", "mass", "pose", "loop"):
        if not (isinstance(data.get(k, []), list) and all(isinstance(t, dict) for t in data.get(k, []))):
            d.error("E111", k, f"{k} 要写成 [[{k}]] 表数组")
            data[k] = []
    gazebo = {}
    if "gazebo" in data:
        g = data["gazebo"]
        if not isinstance(g, dict):
            d.error("E111", "gazebo", "gazebo 要写成单个表 [gazebo]，不是 [[gazebo]] 数组")
        else:
            schema.check_keys(g, GAZEBO_KEYS, "gazebo", d)
            for k in ("mu1", "mu2"):
                v = g.get(k)
                if schema.is_number(v) and v < 0:
                    d.error("E111", f"gazebo.{k}", f"{k} 不能小于 0")
                    continue
                if schema.is_number(v):
                    gazebo[k] = float(v)
            if isinstance(g.get("self_collide"), bool):
                gazebo["self_collide"] = g["self_collide"]
    mujoco = _read_mujoco(data.get("mujoco"), "mujoco" in data, d)
    isaac = _read_isaac(data.get("isaac"), "isaac" in data, d)
    names = _Names(d, mujoco.enabled)
    if mujoco.enabled and mujoco.base == "planar":
        for jn in PLANAR_JOINTS:
            names.reserve("joint", jn, '虚拟平面底盘自动生成的关节（[mujoco] base = "planar"）')

    # robot
    r = data["robot"] if isinstance(data.get("robot"), dict) else {}
    robot = None
    if isinstance(data.get("robot"), dict):
        schema.check_keys(r, ROBOT_KEYS, "robot", d)
        if isinstance(r.get("name"), str):
            names.check(r["name"], "robot.name", "robot")
        axes: dict[str, Vec] = {}
        for k in ("front", "up"):
            v = r.get(k)
            if isinstance(v, str):
                if v in DESIGN_AXES:
                    axes[k] = DESIGN_AXES[v]
                else:
                    d.error("E109", f"robot.{k}", f"{k} 要写 +X -X +Y -Y +Z -Z 之一，现在是 {v!r}", candidates=list(DESIGN_AXES))
        if len(axes) == 2 and r["front"][1] == r["up"][1]:
            d.error("E109", "robot.up", "front 和 up 在同一根轴上")
        dev = schema.read_length(r, "mesh_max_dev", "robot", d, default=0.1)
        if dev is not None and dev <= 0:
            d.error("E111", "robot.mesh_max_dev_mm", "mesh_max_dev_mm 要大于 0")
        unclaimed = r.get("unclaimed", "error")
        if isinstance(unclaimed, str) and unclaimed not in ("error", "nearest"):
            d.error("E108", "robot.unclaimed", f"未知的取值 {unclaimed!r}", candidates=["error", "nearest"])
        visual_colors = r.get("visual_colors", "cad")
        if isinstance(visual_colors, str) and visual_colors not in VISUAL_COLOR_MODES:
            d.error("E108", "robot.visual_colors", f"未知的取值 {visual_colors!r}", candidates=list(VISUAL_COLOR_MODES))
        urdf_collision = r.get("urdf_collision", "visual")
        if isinstance(urdf_collision, str) and urdf_collision not in URDF_COLLISIONS:
            d.error("E108", "robot.urdf_collision", f"未知的 URDF 碰撞模式 {urdf_collision!r}",
                    '写 "visual"（默认，沿用显示网格）或 "convex"（多块凸包 STL）', list(URDF_COLLISIONS))
        exclude = [parse_pattern(v, f"robot.exclude[{n}]", d) for n, v in enumerate(r.get("exclude", []))] if isinstance(r.get("exclude", []), list) else []
        total = schema.read_unit(r, "total_mass", "mass", "robot", d)
        if total is not None and total <= 0:
            d.error("E111", "robot." + next(k for k in schema.spellings(Key("total_mass", "float", unit="mass")) if k in r), "整机总重要大于 0")
            total = None
        calib = r.get("calib")
        if isinstance(calib, str):  # 跟 output_dir 一样：先展开 ~，相对路径按配置所在文件夹算
            calib_path = Path(calib).expanduser()
            calib = str(calib_path if calib_path.is_absolute() else path.parent / calib_path)
        extra_xml = r.get("extra_xml")
        if isinstance(extra_xml, str):  # 和 calib 一样：先展开 ~，相对路径按配置所在文件夹算
            xp = Path(extra_xml).expanduser()
            extra_xml = str(xp if xp.is_absolute() else path.parent / xp)
        robot = RobotCfg(r.get("name"), r.get("output", "."), axes.get("front"), axes.get("up"), dev, r.get("mesh_uri", "relative"),
                         r.get("include_hidden", False), unclaimed, r.get("blender", ""), calib, tuple(exclude), total,
                         r.get("collision", True), extra_xml, visual_colors if isinstance(visual_colors, str) else "cad",
                         urdf_collision if isinstance(urdf_collision, str) and urdf_collision in URDF_COLLISIONS else "visual")

    # base
    b = data["base"] if isinstance(data.get("base"), dict) else {}
    base = None
    if isinstance(data.get("base"), dict):
        schema.check_keys(b, BASE_KEYS, "base", d)
        if isinstance(b.get("link"), str):
            names.check(b["link"], "base.link", "link")
        ground = parse_ground(b.get("ground", "none"), "base.ground", d)
        footprint = b.get("footprint", False)
        if footprint is True and ground is not None and ground.kind == "none":
            d.error("E112", "base.footprint", "footprint = true 需要地面，但 ground 是 none", "把 ground 写成 lowest_point 等，或关掉 footprint")
        if footprint is True:
            names.reserve("link", FOOTPRINT_LINK, "自动生成的 base_footprint（footprint = true）")
            names.reserve("joint", FOOTPRINT_JOINT, "自动生成的 base_footprint_joint（footprint = true）")
        base = BaseCfg(b.get("link"), b.get("origin"), footprint, ground)

    links = []
    for n, t in enumerate(data.get("link", [])):
        w = _label("link", n, t)
        schema.check_keys(t, LINK_KEYS, w, d)
        name = t.get("name")
        if isinstance(name, str) and names.check(name, f"{w}.name", "link"):
            names.claim("link", name, f"{w}.name", w)
        parts = [parse_pattern(v, f"{w}.parts[{k}]", d) for k, v in enumerate(t["parts"])] if isinstance(t.get("parts"), list) else []
        color = t.get("color")
        if isinstance(color, list) and len(color) == 3 and all(schema.is_number(c) for c in color):
            if not all(0.0 <= c <= 1.0 for c in color):
                d.error("E111", f"{w}.color", "颜色的三个数要在 0 到 1 之间")
            color = tuple(float(c) for c in color)
        raw_col = t.get("collision", True)
        col, col_shape, col_ok = _parse_collision(raw_col, w, d)
        link_ct: float | None = None
        ct = t.get("coacd_threshold")
        if schema.is_number(ct):
            if 0.01 <= ct <= 1:
                link_ct = float(ct)
            else:
                d.error("E111", f"{w}.coacd_threshold", "coacd_threshold 要在 0.01 到 1 之间", "默认沿用 [mujoco] coacd_threshold；越小分得越细、碰撞块越多")
        if "coacd_threshold" in t and col_ok and col_shape in PRIMITIVE_SHAPES and not any(i.where == f"{w}.coacd_threshold" for i in d.items):
            d.error("E111", f"{w}.coacd_threshold", f"collision = {raw_col!r} 的几何体碰撞形状不用凸分解，不能写 coacd_threshold",
                    "只有网格碰撞（collision = true 或 \"mesh\"）才用 coacd_threshold")
        links.append(LinkCfg(name, tuple(parts), color, w, col, link_ct, col_shape))

    joints = []
    for n, t in enumerate(data.get("joint", [])):
        w = _label("joint", n, t)
        schema.check_keys(t, JOINT_KEYS, w, d)
        name = t.get("name")
        if isinstance(name, str) and names.check(name, f"{w}.name"):
            names.claim("joint", name, f"{w}.name", w)
        zero, limit, mimic = 0.0, None, None
        damping: float | None = None
        friction: float | None = None
        motor = t["motor"] if isinstance(t.get("motor"), str) else None
        written: tuple[str, ...] = ()
        if isinstance(t.get("type"), str):
            cls = schema.get_kind("joint_type", t["type"])
            if cls is None:
                d.error("E108", f"{w}.type", f"未知的关节类型 {t['type']!r}", candidates=list(schema.kinds("joint_type")))
                for dk in ("damping", "friction"):
                    if schema.is_number(t.get(dk)) and t[dk] < 0:
                        d.error("E111", f"{w}.{dk}", f"{dk} 不能小于 0")
            else:
                jt = cls()
                n_err = sum(i.level.value == "error" for i in d.items)
                limit = jt.read_limit(_tab(t, "limit"), f"{w}.limit", d, motor=jt.motor_ok and motor is not None)
                got = _tab(t, "limit") or {}
                written = tuple(k for k in ("effort", "velocity") if any(x == k or x.startswith(k + "_") for x in got))
                zero = jt.read_zero_offset(t, w, d)
                if sum(i.level.value == "error" for i in d.items) == n_err:  # 限位或读数没读出来时，零位 0.0 是顶替值，不拿它去比
                    jt.check_zero_in_limit(t, zero, limit, w, d)
                mimic = jt.read_mimic(_tab(t, "mimic"), f"{w}.mimic", d)
                damping, friction = jt.read_dynamics(t, w, d)
        axis = t.get("axis")
        if axis is not None and not isinstance(axis, (str, dict)):
            d.error("E111", f"{w}.axis", "axis 要写成方向词或内联表")
        child_axes = t.get("child_axes", "parent")
        if isinstance(child_axes, str) and child_axes not in ("parent", "z_along_axis"):
            d.error("E108", f"{w}.child_axes", f"未知的取值 {child_axes!r}", candidates=["parent", "z_along_axis"])
        joints.append(JointCfg(name, t.get("type"), t.get("parent"), t.get("child"), axis, _tab(t, "origin"), zero, limit, mimic, child_axes,
                               _axes(_tab(t, "axes"), f"{w}.axes", d), _offset(_tab(t, "offset"), f"{w}.offset", d), w, motor, written,
                               damping, friction))

    sensors = []
    for n, t in enumerate(data.get("sensor", [])):
        w = _label("sensor", n, t)
        schema.check_keys(t, SENSOR_KEYS, w, d)
        name = t.get("name")
        if isinstance(name, str) and names.check(name, f"{w}.name", "link"):
            names.claim("link", name, f"{w}.name", w)
            names.claim("joint", sensor_joint_name(name), f"{w}.name", f"{w} 自动生成的关节", generated_from=name)
        part = parse_pattern(t["part"], f"{w}.part", d) if "part" in t and isinstance(t["part"], (str, dict)) else None
        if "type" not in t and not ("origin" in t and "axes" in t):
            d.error("E110", f"{w}.type", "要么写 type（传感器库里的条目），要么同时写 origin 和 axes")
        if "type" in t and "part" not in t:
            d.error("E110", f"{w}.part", "写了 type 就要写 part（传感器外壳是哪个零件）")
        fovy_deg: float | None = None
        fv = t.get("fovy_deg")
        if schema.is_number(fv):
            if 0 < fv < 180:
                fovy_deg = float(fv)
            else:
                d.error("E111", f"{w}.fovy_deg", "fovy_deg 要在 0 到 180 之间（不含 0 和 180）")
        imu = t["imu"] if isinstance(t.get("imu"), bool) else None
        if "collision" in t:
            raw_col = t["collision"]
            col, col_shape, col_ok = _parse_collision(raw_col, w, d)
            if "part" not in t and col_ok and raw_col is not False:
                d.error("E111", f"{w}.collision", "没写 part 的纯坐标系传感器没有几何实体，不能开启碰撞体",
                        "补上 part 指定传感器零件，或写 collision = false")
        elif part is not None:
            col, col_shape = True, "mesh"
        else:
            col, col_shape = False, "none"
        sensors.append(SensorCfg(name, t.get("parent"), part, t.get("type"), _tab(t, "origin"), _axes(_tab(t, "axes"), f"{w}.axes", d),
                                 _offset(_tab(t, "offset"), f"{w}.offset", d), t.get("extra_frames", True), w, fovy_deg, imu,
                                 col, col_shape))

    masses = []
    for n, t in enumerate(data.get("mass", [])):
        w = _label("mass", n, t)
        schema.check_keys(t, MASS_KEYS, w, d)
        mass = schema.read_unit(t, "mass", "mass", w, d)
        density = schema.read_unit(t, "density", "density", w, d)
        for base_name, v in (("mass", mass), ("density", density)):
            if v is not None and v <= 0:
                d.error("E111", f"{w}.{next(k for k in t if k.startswith(base_name + '_'))}", f"{base_name} 要大于 0")
                if base_name == "mass":
                    mass = None
                else:
                    density = None
        has_mass = any(k.startswith("mass_") for k in t)
        has_density = any(k.startswith("density_") for k in t)
        if has_mass and has_density:
            d.error("E111", w, "质量和密度只能写一种", "留 mass_g / mass_kg 或 density_g_cm3 / density_kg_m3 其中一类")
        elif not has_mass and not has_density:
            d.error("E110", f"{w}.mass", "质量和密度都没写", "写 mass_g、mass_kg、density_g_cm3 或 density_kg_m3 之一")
        pats = []
        if isinstance(t.get("parts"), list):
            if not t["parts"]:
                d.error("E110", f"{w}.parts", "parts 是空列表，至少写一个零件")
            for k, v in enumerate(t["parts"]):
                if v == "*":
                    d.error("E111", f"{w}.parts[{k}]", "规则的 parts 里不能写 \"*\"", "整机总重写 [robot] total_mass_kg")
                    continue
                p = parse_pattern(v, f"{w}.parts[{k}]", d)
                if p is not None:
                    pats.append(p)
        masses.append(MassCfg(tuple(pats), mass, density, t.get("source"), w))

    poses: list[PoseCfg] = []
    default_pose_where: str | None = None
    for n, t in enumerate(data.get("pose", [])):
        w = _label("pose", n, t)
        schema.check_keys(t, POSE_KEYS, w, d)
        name = t.get("name")
        if isinstance(name, str) and names.check(name, f"{w}.name", "pose"):
            names.claim("pose", name, f"{w}.name", w)
        is_default = t.get("default") is True
        if is_default:
            if default_pose_where is not None:
                d.error("E111", f"{w}.default", f"最多只能有一个 [[pose]] 写 default = true（{default_pose_where} 已经设了）",
                        "只保留一个默认姿态")
            else:
                default_pose_where = w
        jtab = t.get("joints")
        pjoints: dict[str, float] = {}
        if isinstance(jtab, dict):
            if not jtab:
                d.error("E111", f"{w}.joints", "joints 不能为空表，至少写一个关节的目标值")
            for jn, jv in jtab.items():
                if not schema.is_number(jv):
                    d.error("E111", f"{w}.joints.{jn}", f"关节 {jn} 的目标值要写有限数字（转动关节填度，滑动关节填 mm），现在是 {jv!r}")
                else:
                    pjoints[jn] = float(jv)
        poses.append(PoseCfg(name, is_default, pjoints, w))

    sites: list[SiteCfg] = []
    for n, t in enumerate(data.get("site", [])):
        w = _label("site", n, t)
        schema.check_keys(t, SITE_KEYS, w, d)
        name = t.get("name")
        if isinstance(name, str) and names.check(name, f"{w}.name", "link"):
            names.claim("link", name, f"{w}.name", w)
            names.claim("joint", site_joint_name(name), f"{w}.name", f"{w} 自动生成的关节", generated_from=name)
        raw_kind = t.get("kind", "point")
        kind = "point"
        if isinstance(raw_kind, str):
            if raw_kind in SITE_KINDS:
                kind = raw_kind
            else:
                d.error("E108", f"{w}.kind", f"未知的感应点类型 {raw_kind!r}", candidates=list(SITE_KINDS))
        default_radius = 15.0 if kind == "touch" else 5.0
        rad = schema.read_length(t, "radius", w, d)
        if rad is not None and rad <= 0:
            rkey = next((k for k in ("radius_mm", "radius_m") if k in t), "radius_mm")
            d.error("E111", f"{w}.{rkey}", f"{rkey} 要大于 0")
            rad = None
        sites.append(SiteCfg(name, t.get("parent"), _tab(t, "origin"),
                             _axes(_tab(t, "axes"), f"{w}.axes", d),
                             _offset(_tab(t, "offset"), f"{w}.offset", d),
                             kind, default_radius if rad is None else rad, w))

    loops = _read_loops(data.get("loop", []), names, d)
    if d.has_errors or robot is None or base is None:
        if not d.has_errors:
            d.error("E111", "config", "配置读取失败：[robot] 或 [base] 没有读出来")  # 兜底：返回 None 必须带错误
        return None
    out = Path(robot.output).expanduser()
    return Config(robot, base, links, joints, sensors, path, path.parent, out if out.is_absolute() else path.parent / out,
                  masses, gazebo, mujoco, poses, sites, isaac, loops)


def load_calib(path: Path, diags: Diagnostics) -> list[CalibEntry]:
    d = Diagnostics()
    entries = _calib(Path(path), d)
    diags.extend(d)
    return [] if d.has_errors else entries


def _calib(path: Path, d: Diagnostics) -> list[CalibEntry]:
    data = _read_toml(path, d, code_enc="E503", code_syntax="E503", what="标定文件")
    if data is None:
        return []
    if "frame" not in data and not data:
        return []  # 刚建好的空标定文件是合法的（calib-add 往里追加）
    frames = data.get("frame")
    if set(data) - {"frame"} or not isinstance(frames, list) or not all(isinstance(f, dict) for f in frames):
        d.error("E503", "calib", "标定文件里只能有 [[frame]] 表数组")
        return []
    out: list[CalibEntry] = []
    for n, t in enumerate(frames):
        name = t.get("frame")
        if not isinstance(name, str) or not name:
            d.error("E503", f"calib.frame[#{n + 1}].frame", "每条标定都要写 frame（坐标系名）")
            continue
        w = f"calib.frame[{name}]"
        before = len(d.items)
        schema.check_keys(t, CALIB_KEYS, w, d)
        xyz = schema.read_vec_length(t, "xyz", w, d, required=True)
        rpy = schema.read_vec_angle(t, "rpy", w, d, required=True)
        jp = t.get("joint_positions", {})
        if isinstance(jp, dict) and not all(schema.is_number(v) for v in jp.values()):
            d.error("E503", f"{w}.joint_positions", "joint_positions 的值要写数字（转动关节填度，滑动关节填 mm）")
            jp = {}
        if xyz is not None and rpy is not None and len(d.items) == before:
            out.append(CalibEntry(name, tuple(t.get("aliases", ())), t.get("relative_to"), xyz, rpy, {k: float(v) for k, v in jp.items()} if isinstance(jp, dict) else {}, t.get("source", ""), w))
    return out

from __future__ import annotations

import math
from collections.abc import Iterable
from dataclasses import dataclass

from .diag import Diagnostics
from .names import similar
from .vec import Vec

UNIT_SUFFIXES = {
    "length": {"_mm": 1.0, "_m": 1000.0},
    "angle": {"_deg": math.pi / 180.0, "_rad": 1.0},
    "speed_length": {"_mm_s": 1.0, "_m_s": 1000.0},
    "speed_angle": {"_deg_s": math.pi / 180.0, "_rad_s": 1.0},
    "mass": {"_g": 0.001, "_kg": 1.0},                    # 换成 kg
    "density": {"_g_cm3": 1.0, "_kg_m3": 0.001},          # 换成 g/cm³
}
_ALL_SUFFIXES = [s for table in UNIT_SUFFIXES.values() for s in table]
CATEGORIES = (("anchor", "锚点"), ("origin", "原点写法"), ("direction", "轴向写法"), ("joint_type", "关节类型"), ("ground", "地面取法"))


@dataclass(frozen=True)
class Key:
    name: str
    type: str
    unit: str = ""
    required: bool = False
    default: object = None
    doc: str = ""


PLANAR_JOINTS = ("planar_x", "planar_y", "planar_yaw")
WHEEL_KINDS = ("omni", "mecanum")
URDF_COLLISIONS = ("visual", "convex")
ROBOT_KEYS = (
    Key("name", "str", required=True),
    Key("output", "str", default="."),
    Key("front", "str", required=True),
    Key("up", "str", required=True),
    Key("mesh_max_dev", "float", unit="length", default=0.1),
    Key("mesh_uri", "str", default="relative"),
    Key("include_hidden", "bool", default=False),
    Key("unclaimed", "str", default="error"),
    Key("blender", "str", default=""),
    Key("calib", "str"),
    Key("exclude", "patterns", default=()),
    Key("total_mass", "float", unit="mass"),
    Key("collision", "bool", default=True),
    Key("extra_xml", "str"),
    Key("visual_colors", "str", default="cad"),
    Key("urdf_collision", "str", default="visual"),
)
MUJOCO_WHEEL_KEYS = (
    Key("link", "str"),
    Key("links", "strlist"),
    Key("kind", "str", required=True),
    Key("rollers", "int", default=12),
    Key("radius", "float", unit="length"),
    Key("roller_radius", "float", unit="length"),
    Key("roller_angle", "float", unit="angle"),
)
SENSOR_KEYS = (
    Key("name", "str", required=True),
    Key("parent", "str", required=True),
    Key("part", "pattern"),
    Key("type", "str"),
    Key("origin", "table"),
    Key("axes", "table"),
    Key("offset", "table"),
    Key("extra_frames", "bool", default=True),
    Key("fovy_deg", "float"),
    Key("imu", "bool"),
    Key("collision", "any", default=True),
)
ISAAC_VISUAL_MESHES = ("obj", "dae")
ISAAC_KEYS = (
    Key("enabled", "bool", default=False),
    Key("visual_mesh", "str", default="obj"),
    Key("fix_base", "bool"),
    Key("merge_fixed_joints", "bool", default=True),
    Key("self_collisions", "bool", default=False),
    Key("export_usd", "bool", default=False),
)
LOOP_KINDS = ("connect", "hinge", "weld")
LOOP_KEYS = (
    Key("name", "str"),
    Key("kind", "str", default="connect"),
    Key("link1", "str", required=True),
    Key("link2", "str", required=True),
    Key("anchor", "table", required=True),
    Key("anchor2", "table"),
    Key("axis", "any"),
    Key("solref", "any"),
)


class Kind:
    category: str = ""
    name: str = ""
    keys: tuple[Key, ...] = ()
    doc: str = ""
    example: str = ""
    valid_on_mirrored: bool = True


_registry: dict[str, dict[str, type[Kind]]] = {c: {} for c, _ in CATEGORIES}


def register(cls: type[Kind]) -> type[Kind]:
    if cls.category not in _registry:
        raise ValueError(f"未知的写法类别 {cls.category!r}")
    old = _registry[cls.category].get(cls.name)
    if old is not None and old is not cls:
        raise ValueError(f"{cls.category}.{cls.name} 已经登记过了")
    _registry[cls.category][cls.name] = cls
    return cls


def unregister(category: str, name: str) -> None:
    _registry[category].pop(name, None)


def kinds(category: str) -> dict[str, type[Kind]]:
    return dict(_registry.get(category, {}))


def get_kind(category: str, name: str) -> type[Kind] | None:
    return _registry.get(category, {}).get(name)


def is_number(v: object) -> bool:
    if not isinstance(v, (int, float)) or isinstance(v, bool):
        return False
    try:
        return math.isfinite(v)
    except OverflowError:  # tomllib 收超大整数，转不成浮点
        return False


def _type_ok(v: object, t: str) -> bool:
    if t == "any":
        return True
    if t == "str":
        return isinstance(v, str)
    if t == "bool":
        return isinstance(v, bool)
    if t == "int":
        return isinstance(v, int) and not isinstance(v, bool)
    if t == "float":
        return is_number(v)
    if t == "vec3":
        return isinstance(v, list) and len(v) == 3 and all(is_number(x) for x in v)
    if t == "strlist":
        return isinstance(v, list) and all(isinstance(x, str) for x in v)
    if t == "pattern":
        return isinstance(v, (str, dict))
    if t == "patterns":
        return isinstance(v, list) and all(isinstance(x, (str, dict)) for x in v)
    if t == "table":
        return isinstance(v, dict)
    raise ValueError(t)


_TYPE_CN = {"str": "字符串", "bool": "true / false", "int": "整数", "float": "数字", "vec3": "三个数字的列表", "strlist": "字符串列表",
            "pattern": "字符串或内联表", "patterns": "列表", "table": "表"}


def spellings(key: Key) -> list[str]:
    return [key.name + s for s in UNIT_SUFFIXES[key.unit]] if key.unit else [key.name]


def check_keys(table: dict, keys: Iterable[Key], where: str, diags: Diagnostics, extra: Iterable[str] = ()) -> bool:
    keys = tuple(keys)
    ok = True
    plain = {k.name: k for k in keys if not k.unit}
    unit_names = {k.name + s for k in keys if k.unit for s in [""] + _ALL_SUFFIXES}
    pool = [s for k in keys for s in spellings(k)] + list(extra)
    for name, value in table.items():
        if name in extra or name in unit_names:
            continue
        if name in plain:
            if not _type_ok(value, plain[name].type):
                diags.error("E111", f"{where}.{name}", f"{name} 要写{_TYPE_CN[plain[name].type]}，现在是 {value!r}")
                ok = False
            continue
        diags.error("E103", f"{where}.{name}", f"未知的键 {name}", "检查拼写；可用的键见格式说明", similar(name, pool))
        ok = False
    for k in keys:
        if k.required and not k.unit and k.name not in table:
            diags.error("E110", f"{where}.{k.name}", f"缺少必填的键 {k.name}")
            ok = False
    return ok


def read_unit(table: dict, base: str, unit: str, where: str, diags: Diagnostics, required: bool = False,
              default: float | None = None, vec: bool = False) -> float | Vec | None:
    mine = UNIT_SUFFIXES[unit]
    want = " 或 ".join(base + s for s in mine)
    found = [s for s in mine if base + s in table]
    wrong = [base + s for s in _ALL_SUFFIXES if s not in mine and base + s in table]
    if base in table:
        diags.error("E106", f"{where}.{base}", f"{base} 没写单位", f"写成 {want}")
        return None
    if wrong:
        for k in wrong:
            diags.error("E106", f"{where}.{k}", f"{k} 的单位不对", f"这里要写 {want}")
        return None
    if len(found) > 1:
        diags.error("E106", f"{where}.{base}", f"{base} 同时写了两种单位", f"{want} 只留一个")
        return None
    if not found:
        if required:
            diags.error("E110", f"{where}.{base}", f"缺少必填的键 {base}", f"写 {want}")
            return None
        return default
    key = base + found[0]
    v = table[key]
    f = mine[found[0]]
    if vec:
        if not (isinstance(v, list) and len(v) == 3 and all(is_number(x) for x in v)):
            diags.error("E111", f"{where}.{key}", f"{key} 要写三个数字，现在是 {v!r}")
            return None
        return tuple(float(x) * f for x in v)
    if not is_number(v):
        diags.error("E111", f"{where}.{key}", f"{key} 要写数字，现在是 {v!r}")
        return None
    return float(v) * f


def read_length(table: dict, base: str, where: str, diags: Diagnostics, required: bool = False,
                default: float | None = None) -> float | None:
    return read_unit(table, base, "length", where, diags, required, default)  # type: ignore[return-value]


def read_angle(table: dict, base: str, where: str, diags: Diagnostics, required: bool = False,
               default: float | None = None) -> float | None:
    return read_unit(table, base, "angle", where, diags, required, default)  # type: ignore[return-value]


def read_vec_length(table: dict, base: str, where: str, diags: Diagnostics, required: bool = False) -> Vec | None:
    return read_unit(table, base, "length", where, diags, required, None, vec=True)  # type: ignore[return-value]


def read_vec_angle(table: dict, base: str, where: str, diags: Diagnostics, required: bool = False) -> Vec | None:
    return read_unit(table, base, "angle", where, diags, required, None, vec=True)  # type: ignore[return-value]


def render_reference() -> str:
    out = ["# 配置写法一览", ""]
    for cat, title in CATEGORIES:
        out += [f"## {title}（{cat}）", ""]
        for name, k in _registry[cat].items():
            out += [f"### `{name}`", "", k.doc, ""]
            if k.keys:
                out += ["| 键 | 类型 | 必填 | 默认 | 说明 |", "|---|---|---|---|---|"]
                for key in k.keys:
                    sp = " / ".join(f"`{s}`" for s in spellings(key))
                    out.append(f"| {sp} | {key.type} | {'是' if key.required else '否'} | {'' if key.default is None else key.default} | {key.doc} |")
                out.append("")
            out += [f"镜像零件上：{'可用' if k.valid_on_mirrored else '不可用'}", "", f"示例：`{k.example}`", ""]
    return "\n".join(out)

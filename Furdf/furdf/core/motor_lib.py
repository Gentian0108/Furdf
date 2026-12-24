"""电机型号库：一个型号一个 TOML 条目文件（最大力矩、最高转速、转子惯量和它们的出处）。"""
import math
from dataclasses import dataclass
from pathlib import Path

from .diag import Diagnostics
from .schema import is_number
from .sensor_lib import BadEntry, read_entry

_TOP_KEYS = {"name", "status", "effort", "velocity_deg_s", "velocity_rad_s", "source", "armature_kg_m2", "armature_source"}
_REQUIRED = ("name", "status", "effort", "source")     # 转速两种写法里写一个，单独查
_HINT = "必填 name、status、effort（N·m）、velocity_deg_s（厂家写 rpm 的乘 6）、source；写了 armature_kg_m2 就要写 armature_source"


@dataclass(frozen=True)
class MotorEntry:
    name: str
    status: str
    effort: float                   # N·m
    velocity: float                 # rad/s
    source: str
    armature: float | None          # kg·m²
    armature_source: str | None
    path: Path


def _positive(data: dict, key: str) -> float:
    v = data[key]
    if not (is_number(v) and v > 0):
        raise BadEntry(f"{key} 必须是大于 0 的数，现在是 {v!r}")
    return float(v)


def _text(data: dict, key: str) -> str:
    v = data[key]
    if not isinstance(v, str) or not v.strip():
        raise BadEntry(f"{key} 必须是非空字符串（资料名、版本、页码或网址）")
    return v


def _parse_entry(path: Path) -> MotorEntry:
    data = read_entry(path, _TOP_KEYS, _REQUIRED)
    speeds = [k for k in ("velocity_deg_s", "velocity_rad_s") if k in data]
    if len(speeds) != 1:
        raise BadEntry("velocity_deg_s 和 velocity_rad_s 要写一个，且只写一个")
    effort, velocity, source = _positive(data, "effort"), _positive(data, speeds[0]), _text(data, "source")
    if speeds[0] == "velocity_deg_s":
        velocity = math.radians(velocity)
    armature = _positive(data, "armature_kg_m2") if "armature_kg_m2" in data else None
    if armature is not None and "armature_source" not in data:
        raise BadEntry("写了 armature_kg_m2 就要写 armature_source（转子惯量的出处）")
    armature_source = _text(data, "armature_source") if "armature_source" in data else None
    return MotorEntry(data["name"], data["status"], effort, velocity, source, armature, armature_source, path)


def load_motors(builtin_dir: Path, local_dir: Path | None, diags: Diagnostics) -> dict[str, MotorEntry]:
    """先读内置再读本地，同名用本地的。坏条目报 E605；本地的坏条目连同名的内置条目一起去掉，免得悄悄用了内置的数。"""
    lib: dict[str, MotorEntry] = {}
    for folder in (builtin_dir, local_dir):
        if folder is None or not folder.is_dir():
            continue
        for path in sorted(folder.glob("*.toml")):
            try:
                entry = _parse_entry(path)
            except BadEntry as e:
                diags.error("E605", path.name, f"电机条目文件 {path.name} 格式不对：{e}", _HINT)
                lib.pop(path.stem, None)
                continue
            lib[entry.name] = entry
    return lib

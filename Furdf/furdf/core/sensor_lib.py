"""传感器库：一个传感器一个 TOML 条目文件（外壳尺寸、原点和坐标轴的写法、附带坐标系）。"""
import tomllib
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

from .config import sensor_prefix
from .diag import Diagnostics
from .schema import is_number, read_length, read_vec_angle, read_vec_length
from .structure import Structure, Target
from .vec import Frame, Vec, angle_deg

ORIENT_TOL_DEG = 5.0
DEFAULT_SHELL_TOL_MM = 3.0
_TOP_KEYS = {"name", "status", "part_hints", "manual", "z_along_origin_face", "shell", "origin", "axes", "offset", "extra_frame", "mass_g", "mass_source",
             "fovy_deg", "imu"}
_REQUIRED = ("name", "status", "origin", "axes")


@dataclass(frozen=True)
class ExtraFrame:
    name: str
    xyz: Vec          # 相对传感器坐标系；mm
    rpy: Vec          # 弧度
    fovy_deg: float | None = None
    imu: bool = False


@dataclass(frozen=True)
class SensorEntry:
    name: str
    status: str
    part_hints: tuple[str, ...]
    shell_size_mm: Vec | None
    shell_tol_mm: float
    origin: dict
    axes: dict
    offset: tuple[Vec, Vec] | None
    extra_frames: tuple[ExtraFrame, ...]
    manual: str
    path: Path
    z_along_origin_face: bool = False
    shell_about: str | None = None
    mass_g: float | None = None
    mass_source: str | None = None
    fovy_deg: float | None = None
    imu: bool = False


class BadEntry(Exception):
    pass


def _check_unknown(table: dict, allowed: set[str], what: str) -> None:
    extra = sorted(k for k in table if k not in allowed)
    if extra:
        raise BadEntry(f"{what}有不认识的键：{'、'.join(extra)}")


def _vec_or_fail(sub: Diagnostics, v: Vec | None, what: str) -> Vec:
    if v is None or sub.has_errors:
        detail = "；".join(x.message for x in sub.items) or "缺失"
        raise BadEntry(f"{what}写得不对：{detail}")
    return v


def _read_fovy(table: dict, where: str) -> float | None:
    if "fovy_deg" not in table:
        return None
    v = table["fovy_deg"]
    if not (is_number(v) and 0.0 < v < 180.0):
        raise BadEntry(f"{where}fovy_deg 必须是 0 到 180 之间的数（单位度，不含端点），现在是 {v!r}")
    return float(v)


def _read_imu(table: dict, where: str) -> bool:
    v = table.get("imu", False)
    if not isinstance(v, bool):
        raise BadEntry(f"{where}imu 必须是 true 或 false，现在是 {v!r}")
    return v


def read_entry(path: Path, allowed: set[str], required: Sequence[str]) -> dict:
    """读一个条目文件，查各种库条目共有的几项（电机库也用）；格式不对抛 BadEntry。"""
    try:
        data = tomllib.loads(path.read_text(encoding="utf-8-sig"))
    except OSError as e:
        raise BadEntry(f"读不了文件：{e.strerror or e}")
    except UnicodeDecodeError:
        raise BadEntry("不是 UTF-8 编码")
    except tomllib.TOMLDecodeError as e:
        raise BadEntry(f"TOML 语法错误：{e}")
    _check_unknown(data, allowed, "顶层")
    missing = [k for k in required if k not in data]
    if missing:
        raise BadEntry(f"缺少键：{'、'.join(missing)}")
    name, status = data["name"], data["status"]
    if not isinstance(name, str) or name != path.stem:
        raise BadEntry(f"name 必须等于文件名（{path.stem}），现在是 {name!r}")
    if status not in ("verified", "unverified"):
        raise BadEntry(f"status 只能是 verified 或 unverified，现在是 {status!r}")
    return data


def _parse_entry(path: Path) -> SensorEntry:
    data = read_entry(path, _TOP_KEYS, _REQUIRED)
    name, status = data["name"], data["status"]
    hints = data.get("part_hints", [])
    if not isinstance(hints, list) or not all(isinstance(h, str) for h in hints):
        raise BadEntry("part_hints 必须是字符串列表")
    manual = data.get("manual", "")
    if not isinstance(manual, str):
        raise BadEntry("manual 必须是字符串")
    zflag = data.get("z_along_origin_face", False)
    if not isinstance(zflag, bool):
        raise BadEntry("z_along_origin_face 必须是 true 或 false")
    mass_g, mass_source = data.get("mass_g"), data.get("mass_source")
    if "mass_g" in data and not (is_number(mass_g) and mass_g > 0):
        raise BadEntry(f"mass_g 必须是大于 0 的数（单位 g），现在是 {mass_g!r}")
    if "mass_source" in data and not isinstance(mass_source, str):
        raise BadEntry("mass_source 必须是字符串")
    if mass_g is not None and mass_source is None:
        raise BadEntry("写了 mass_g 就要写 mass_source（质量的出处：手册名、版本、页码或网址）")
    fovy_deg = _read_fovy(data, "")
    imu = _read_imu(data, "")
    for k in ("origin", "axes", "shell", "offset"):
        if k in data and not isinstance(data[k], dict):
            raise BadEntry(f"{k} 必须是表")
    sub = Diagnostics()
    size, tol, about = None, DEFAULT_SHELL_TOL_MM, None
    if "shell" in data:
        shell = data["shell"]
        _check_unknown(shell, {"size_mm", "tol_mm", "about"}, "[shell] ")
        about = shell.get("about")
        if about is not None and about != "largest_cylinder":
            raise BadEntry(f"[shell].about 只能是 largest_cylinder，现在是 {about!r}")
        size = _vec_or_fail(sub, read_vec_length(shell, "size", "shell", sub, required=True), "[shell].size_mm")
        t = read_length(shell, "tol", "shell", sub, default=DEFAULT_SHELL_TOL_MM)
        if t is None or sub.has_errors:
            raise BadEntry("[shell].tol_mm 写得不对：" + "；".join(x.message for x in sub.items))
        tol = t
    offset = None
    if "offset" in data:
        off = data["offset"]
        _check_unknown(off, {"xyz_mm", "rpy_deg"}, "[offset] ")
        xyz = _vec_or_fail(sub, read_vec_length(off, "xyz", "offset", sub, required=True), "[offset].xyz_mm")
        rpy = _vec_or_fail(sub, read_vec_angle(off, "rpy", "offset", sub, required=True), "[offset].rpy_deg")
        offset = (xyz, rpy)
    frames_raw = data.get("extra_frame", [])
    if not isinstance(frames_raw, list) or not all(isinstance(f, dict) for f in frames_raw):
        raise BadEntry("extra_frame 必须是 [[extra_frame]] 表数组")
    frames = []
    for n, f in enumerate(frames_raw, 1):
        _check_unknown(f, {"name", "xyz_mm", "rpy_deg", "fovy_deg", "imu"}, f"[[extra_frame]] #{n} ")
        if not isinstance(f.get("name"), str) or not f["name"]:
            raise BadEntry(f"[[extra_frame]] #{n} 缺少 name")
        xyz = _vec_or_fail(sub, read_vec_length(f, "xyz", "extra_frame", sub, required=True), f"extra_frame[{f['name']}].xyz_mm")
        rpy = _vec_or_fail(sub, read_vec_angle(f, "rpy", "extra_frame", sub, required=True), f"extra_frame[{f['name']}].rpy_deg")
        ef_fovy = _read_fovy(f, f"extra_frame[{f['name']}].")
        ef_imu = _read_imu(f, f"extra_frame[{f['name']}].")
        frames.append(ExtraFrame(f["name"], xyz, rpy, fovy_deg=ef_fovy, imu=ef_imu))
    return SensorEntry(name=name, status=status, part_hints=tuple(hints), shell_size_mm=size, shell_tol_mm=tol,
                       origin=data["origin"], axes=data["axes"], offset=offset, extra_frames=tuple(frames),
                       manual=manual, path=path, z_along_origin_face=zflag, shell_about=about,
                       mass_g=float(mass_g) if mass_g is not None else None, mass_source=mass_source,
                       fovy_deg=fovy_deg, imu=imu)


def load_library(builtin_dir: Path, local_dir: Path | None, diags: Diagnostics) -> dict[str, SensorEntry]:
    lib: dict[str, SensorEntry] = {}
    for folder in (builtin_dir, local_dir):
        if folder is None or not folder.is_dir():
            continue
        for path in sorted(folder.glob("*.toml")):
            try:
                entry = _parse_entry(path)
            except BadEntry as e:
                diags.error("E604", path.name, f"传感器条目文件 {path.name} 格式不对：{e}", "条目文件格式见 spec 里的传感器库说明")
                continue
            lib[entry.name] = entry
    return lib


def _fmt(v: Vec) -> str:
    return " × ".join(f"{x:g}" for x in v)


def check_shell(entry: SensorEntry, size: Vec, where: str, diags: Diagnostics) -> bool:
    if entry.shell_size_mm is None:
        return True
    want, got = sorted(entry.shell_size_mm), sorted(size)
    if all(abs(w - g) <= entry.shell_tol_mm for w, g in zip(want, got)):
        return True
    diags.error("E602", where, f"外壳尺寸和传感器条目 {entry.name} 对不上：条目期望三边 {_fmt(tuple(want))} mm（容差 {entry.shell_tol_mm:g} mm），"
                f"实际 {_fmt(tuple(got))} mm", "确认选中的零件是整个传感器外壳，而不是其中一部分或别的零件")
    return False


def shell_size(entry: SensorEntry, structure: Structure, target: Target) -> tuple[Vec | None, str | None]:
    """条目实际用来比外壳的尺寸（写了 [shell].about 就按圆柱轴线对称量）；返回 (尺寸, 量不了的原因)。"""
    if entry.shell_about is None or structure.local_bbox(target) is None:
        return structure.size(target), None
    bb, problem = structure.bbox_about_cylinder(target)
    if bb is None:
        return None, problem[1]
    return tuple(bb[1][k] - bb[0][k] for k in range(3)), None


def check_entry_use(entry: SensorEntry, structure: Structure, target: Target, where: str, diags: Diagnostics) -> bool:
    if entry.status != "verified":
        diags.warn("W601", where, f"传感器条目 {entry.name} 还没核实过（status = unverified）", "对照厂商手册核实后改成 verified")
    if structure.instances[target.instance].mirrored:
        diags.error("E603", where, f"传感器条目 {entry.name} 落在镜像零件上：条目里的坐标轴假设不适用于镜像件", "换用未镜像的零件，或不用库条目、手写 origin 和 axes")
        return False
    size, problem = shell_size(entry, structure, target)
    if problem is not None:
        diags.error("E602", where, f"传感器条目 {entry.name} 要按最大圆柱的轴线对称量外壳，但量不了：{problem}", "确认选中的零件是整个传感器外壳；或换不带这个要求的条目")
        return False
    if size is None:
        return True
    return check_shell(entry, size, where, diags)


def check_orientation(entry: SensorEntry, z: Vec, face_normal: Vec, where: str, diags: Diagnostics) -> bool:
    if not entry.z_along_origin_face:
        return True
    a = angle_deg(z, face_normal)
    a = min(a, 180.0 - a)  # 看直线，不看正反
    if a <= ORIENT_TOL_DEG:
        return True
    face = entry.origin.get("bbox_face", "")
    diags.error("E602", where, f"这份 CAD 的朝向和条目假设的不一样：条目假设零件自身 {face} 面是底面，实际夹角 {a:.1f}°",
                "条目是按厂商 CAD 的朝向写的；换一份朝向一致的 CAD，或不用库条目、手写 origin 和 axes")
    return False


def expand_extra_frames(sensor_name: str, entry: SensorEntry) -> list[tuple[str, str, Frame]]:
    prefix = sensor_prefix(sensor_name)
    return [(f"{prefix}_{f.name}_link", f"{prefix}_{f.name}_joint", Frame.from_xyz_rpy(f.xyz, f.rpy)) for f in entry.extra_frames]

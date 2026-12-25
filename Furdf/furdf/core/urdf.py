"""写 URDF：模型 → 文本和文件。长度换成米、角度弧度；单位换算在这里（和读配置）发生。也读回 URDF 并做比较。"""
from __future__ import annotations

import math
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path, PurePath
from xml.sax.saxutils import quoteattr

import furdf

from .meshfmt import REC, read_dae_positions, read_stl
from .mass import principal_moments
from .model import Inertial, JointModel, LinkModel, RobotModel, Sym6
from .tree import mimic_gain
from .vec import Frame, Line, Vec, cross, dot, length, norm, sub

MM = 0.001


def _fmt(spec: str, v: float) -> str:
    s = spec % v
    return s[1:] if s.startswith("-") and not s.strip("-0.") else s  # 不写负零


def _len(v: float) -> str:
    return _fmt("%.6f", v * MM)


def _ang(v: float) -> str:
    return _fmt("%.8f", v)


def _xyz(v: Vec, f) -> str:
    return " ".join(f(c) for c in v)


def _origin(fr: Frame) -> str:
    xyz, rpy = fr.xyz_rpy()
    return f'<origin xyz="{_xyz(xyz, _len)}" rpy="{_xyz(rpy, _ang)}"/>'


def _is_rot(j: JointModel) -> bool:
    return j.type in ("revolute", "continuous")


def file_uri(p: PurePath) -> str:
    s = p.as_posix()
    return "file://" + s if s.startswith("/") else "file:///" + s


def mesh_uri(model: RobotModel, link: str, output_dir: Path) -> str:
    mode = model.plan.mesh_uri
    if mode == "relative":
        return f"meshes/{link}.dae"
    if mode == "file":
        return file_uri(Path(output_dir).resolve() / "meshes" / f"{link}.dae")
    return f"{mode.rstrip('/')}/{link}.dae"


def _mesh_geometry(model: RobotModel, k: LinkModel, output_dir: Path) -> str:
    """<visual> 和 <collision> 共用：origin 加 geometry，两处逐字相同。"""
    design = Frame.identity().express_in(k.cad_frame)
    return (f'{_origin(design)}<geometry><mesh filename={quoteattr(mesh_uri(model, k.name, output_dir))} '
            'scale="1 1 1"/></geometry>')


def _visual(model: RobotModel, k: LinkModel, output_dir: Path) -> str:
    mat = ""
    if k.color is not None:
        mat = f'<material name={quoteattr("furdf_" + k.name)}><color rgba="{" ".join("%g" % c for c in k.color)}"/></material>'
    return f'    <visual>{_mesh_geometry(model, k, output_dir)}{mat}</visual>\n'


def _collision(model: RobotModel, k: LinkModel, output_dir: Path) -> str:
    return f'    <collision>{_mesh_geometry(model, k, output_dir)}</collision>\n'


def _gazebo(name: str, gz: dict) -> str:
    rows = []
    for key, tag in (("mu1", "mu1"), ("mu2", "mu2"), ("self_collide", "selfCollide")):
        if key in gz:
            v = gz[key]
            rows.append(f'    <{tag}>{"true" if v else "false"}</{tag}>\n' if isinstance(v, bool) else f'    <{tag}>{"%g" % v}</{tag}>\n')
    return f'  <gazebo reference={quoteattr(name)}>\n{"".join(rows)}  </gazebo>\n' if rows else ""


def _inertial(i: Inertial) -> str:
    """kg·mm² ×1e-6 成 kg·m²；质心 mm ×0.001 成米。写在 link 的 CAD 坐标系里，所以 rpy 全零。"""
    ixx, iyy, izz, ixy, iyz, ixz = (_fmt("%.6g", c * 1e-6) for c in i.inertia)
    return ('    <inertial>\n'
            f'      <origin xyz="{_xyz(i.com, _len)}" rpy="0 0 0"/>\n'
            f'      <mass value="{_fmt("%.6g", i.mass_kg)}"/>\n'
            f'      <inertia ixx="{ixx}" ixy="{ixy}" ixz="{ixz}" iyy="{iyy}" iyz="{iyz}" izz="{izz}"/>\n'
            '    </inertial>\n')


def _joint(j: JointModel, by_name: dict[str, JointModel]) -> str:
    out = f'  <joint name={quoteattr(j.name)} type={quoteattr(j.type)}>\n'
    out += f'    <parent link={quoteattr(j.parent)}/><child link={quoteattr(j.child)}/>\n    {_origin(j.origin)}\n'
    rot = _is_rot(j)
    f = _ang if rot else _len
    if j.type != "fixed" and j.axis is not None:
        out += f'    <axis xyz="{_xyz(j.axis, _ang)}"/>\n'
    if j.type in ("revolute", "prismatic") and j.limit is not None:
        lim = j.limit
        out += (f'    <limit lower="{f(lim.lower)}" upper="{f(lim.upper)}" effort="{"%g" % lim.effort}" '
                f'velocity="{f(lim.velocity)}"/>\n')
    elif j.type == "continuous" and j.motor is not None:     # 没有上下限，只写型号给的最大力矩和转速
        out += f'    <limit effort="{"%g" % j.motor.effort}" velocity="{f(j.motor.velocity)}"/>\n'
    if j.damping is not None or j.friction is not None:
        dyn = []
        if j.damping is not None:
            dyn.append(f'damping="{_fmt("%.6g", j.damping)}"')
        if j.friction is not None:
            dyn.append(f'friction="{_fmt("%.6g", j.friction)}"')
        out += f'    <dynamics {" ".join(dyn)}/>\n'
    m = j.mimic
    if m is not None:
        master = by_name.get(m.joint)
        if master is not None:
            mult = mimic_gain(j, master) * (1.0 if rot else MM) / (1.0 if _is_rot(master) else MM)
            out += f'    <mimic joint={quoteattr(m.joint)} multiplier="{_fmt("%.8g", mult)}" offset="{f(m.offset)}"/>\n'
    return out + "  </joint>\n"


def urdf_text(model: RobotModel, output_dir: Path) -> str:
    by_name = {j.name: j for j in model.joints}
    out = ('<?xml version="1.0" encoding="utf-8"?>\n'
           f'<!-- 由 Furdf {furdf.__version__} 生成。不要手改：改配置后重跑 -->\n'
           f'<robot name={quoteattr(model.plan.robot)}>\n')
    for k in model.links:
        inertial = model.plan.inertials.get(k.name)
        has_mesh = bool(model.plan.meshes.get(k.name, []))
        if inertial is not None or has_mesh:
            body = (_inertial(inertial) if inertial is not None else "") + (_visual(model, k, output_dir) if has_mesh else "")
            if has_mesh and model.plan.collision and k.collision:
                body += _collision(model, k, output_dir)
            out += f'  <link name={quoteattr(k.name)}>\n{body}  </link>\n'
        else:
            out += f'  <link name={quoteattr(k.name)}/>\n'
    for j in model.joints:
        out += _joint(j, by_name)
    if model.plan.collision:
        for k in model.links:
            if k.collision and model.plan.meshes.get(k.name, []):
                out += _gazebo(k.name, model.plan.gazebo)
    if model.plan.extra_xml:
        lines = model.plan.extra_xml.splitlines()
        while lines and not lines[0].strip():       # 头尾的空行不贴，</robot> 前面不留空行
            lines.pop(0)
        while lines and not lines[-1].strip():
            lines.pop()
        out += "\n" + "\n".join(lines) + "\n"
    return out + "</robot>\n"


def write_urdf(model: RobotModel, output_dir: Path) -> Path:
    output_dir = Path(output_dir)
    (output_dir / "meshes").mkdir(parents=True, exist_ok=True)
    path = output_dir / f"{model.plan.robot}.urdf"
    path.write_text(urdf_text(model, output_dir), encoding="utf-8")
    return path


# ---------------------------------------------------------------- 读回和比较

ACTIVE = ("revolute", "continuous", "prismatic")


@dataclass
class UrdfJoint:
    name: str
    type: str
    parent: str
    child: str
    xyz: Vec  # 米
    rpy: Vec
    axis: Vec | None
    limit: dict | None
    mimic: dict | None
    damping: float | None = None
    friction: float | None = None


@dataclass
class UrdfVisual:
    link: str
    filename: str
    xyz: Vec
    rpy: Vec
    scale: Vec


@dataclass
class UrdfInertial:
    link: str
    mass: float  # kg
    xyz: Vec  # 米
    rpy: Vec
    inertia: Sym6  # kg·m²，顺序 xx yy zz xy yz xz


@dataclass
class UrdfDoc:
    name: str
    links: list[str]
    joints: list[UrdfJoint]
    visuals: list[UrdfVisual]
    inertials: dict[str, UrdfInertial] = field(default_factory=dict)


def _vec3(text: str | None, default: Vec) -> Vec:
    if text is None:
        return default
    v = tuple(float(c) for c in text.split())
    if len(v) != 3:
        raise ValueError(f"需要三个数：{text!r}")
    return v


def _xyz_rpy(o) -> tuple[Vec, Vec]:
    if o is None:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    return _vec3(o.get("xyz"), (0.0, 0.0, 0.0)), _vec3(o.get("rpy"), (0.0, 0.0, 0.0))


def read_urdf(path: Path) -> UrdfDoc:
    return _doc(ET.parse(Path(path)).getroot())


def read_urdf_text(text: str) -> UrdfDoc:
    """和 read_urdf 一样，但读的是内存里的文本（比如不带附加 XML 的那份 URDF）。"""
    return _doc(ET.fromstring(text.encode("utf-8")))


def _doc(root: ET.Element) -> UrdfDoc:
    links = [l.get("name") or "" for l in root.findall("link")]
    joints: list[UrdfJoint] = []
    for j in root.findall("joint"):
        typ = j.get("type") or ""
        xyz, rpy = _xyz_rpy(j.find("origin"))
        axis = None
        if typ in ACTIVE:
            ax = j.find("axis")
            axis = _vec3(ax.get("xyz") if ax is not None else None, (1.0, 0.0, 0.0))
        lim = j.find("limit")
        limit = {k: float(v) for k, v in lim.attrib.items()} if lim is not None else None
        mi = j.find("mimic")
        mimic = None
        if mi is not None:
            mimic = {"joint": mi.get("joint") or "", "multiplier": float(mi.get("multiplier", "1")),
                     "offset": float(mi.get("offset", "0"))}
        dyn = j.find("dynamics")
        damping = float(dyn.get("damping")) if dyn is not None and dyn.get("damping") is not None else None
        friction = float(dyn.get("friction")) if dyn is not None and dyn.get("friction") is not None else None
        joints.append(UrdfJoint(j.get("name") or "", typ, j.find("parent").get("link"), j.find("child").get("link"),
                                xyz, rpy, axis, limit, mimic, damping, friction))
    visuals: list[UrdfVisual] = []
    for l in root.findall("link"):
        for v in l.findall("visual"):
            m = v.find("geometry/mesh")
            if m is None:
                continue
            xyz, rpy = _xyz_rpy(v.find("origin"))
            visuals.append(UrdfVisual(l.get("name") or "", m.get("filename") or "", xyz, rpy,
                                      _vec3(m.get("scale"), (1.0, 1.0, 1.0))))
    inertials: dict[str, UrdfInertial] = {}
    for l in root.findall("link"):
        node = l.find("inertial")
        if node is None:
            continue
        mass, tensor = node.find("mass"), node.find("inertia")
        if mass is None or tensor is None:
            continue
        xyz, rpy = _xyz_rpy(node.find("origin"))
        name = l.get("name") or ""
        g = lambda k: float(tensor.get(k, "0"))  # noqa: E731
        inertials[name] = UrdfInertial(name, float(mass.get("value", "0")), xyz, rpy,
                                       (g("ixx"), g("iyy"), g("izz"), g("ixy"), g("iyz"), g("ixz")))
    return UrdfDoc(root.get("name") or "", links, joints, visuals, inertials)


def _root_link(doc: UrdfDoc) -> str | None:
    children = {j.child for j in doc.joints}
    return next((n for n in doc.links if n not in children), None)


def _urdf_fk(doc: UrdfDoc, q: dict[str, float]) -> dict[str, Frame]:
    """每个 link 在本方根 link 里的位姿（长度单位米）。mimic 关节的值按 URDF 的公式由主动关节算出；没给的关节取 0。"""
    by_name = {j.name: j for j in doc.joints}
    by_child = {j.child: j for j in doc.joints}

    def value(name: str, seen: tuple[str, ...] = ()) -> float:
        j = by_name.get(name)
        if j is not None and j.mimic is not None and j.mimic["joint"] in by_name and name not in seen:
            m = j.mimic
            return m["multiplier"] * value(m["joint"], seen + (name,)) + m["offset"]
        return q.get(name, 0.0)

    memo: dict[str, Frame] = {}

    def pose(link: str, seen: tuple[str, ...] = ()) -> Frame:
        if link in memo:
            return memo[link]
        j = by_child.get(link)
        if j is None or link in seen:
            fr = Frame.identity()
        else:
            fr = pose(j.parent, seen + (link,)).compose(Frame.from_xyz_rpy(j.xyz, j.rpy))
            if j.type in ACTIVE and j.axis is not None and length(j.axis) > 0:
                v = value(j.name)
                if j.type == "prismatic":
                    fr = fr.compose(Frame.identity().translated(tuple(c * v for c in norm(j.axis))))
                else:
                    fr = fr.compose(Frame.identity().rotated(j.axis, v))
        memo[link] = fr
        return fr

    return {n: pose(n) for n in doc.links}


def _angle_between(a: Frame, b: Frame) -> float:
    """两个坐标系朝向之间的转角（度，0–180）；用 atan2，小角度也准。"""
    ax, ay, az, bx, by, bz = a.x, a.y, a.z, b.x, b.y, b.z
    tr = dot(ax, bx) + dot(ay, by) + dot(az, bz)
    v = (dot(az, by) - dot(ay, bz), dot(ax, bz) - dot(az, bx), dot(ay, bx) - dot(ax, by))
    return math.degrees(math.atan2(length(v) / 2.0, (tr - 1.0) / 2.0))


def _angle_vec(a: Vec, b: Vec) -> float:
    return math.degrees(math.atan2(length(cross(a, b)), dot(a, b)))


def compare_frames(a: UrdfDoc, b: UrdfDoc, q: dict[str, float] | None = None, anchor: str | None = None) -> list[dict]:
    q = q or {}
    if anchor is None:
        anchor = _root_link(b)
    if anchor is None or anchor not in a.links or anchor not in b.links:
        raise ValueError(f"锚点 link {anchor!r} 在两边的 URDF 里不都存在")
    fa, fb = _urdf_fk(a, q), _urdf_fk(b, q)
    ia, ib = fa[anchor].inverse(), fb[anchor].inverse()
    rows = []
    for name in a.links:
        if name not in fb:
            continue
        pa = ia.compose(fa[name])
        pb = ib.compose(fb[name])
        rows.append({"link": name, "d_pos_mm": length(sub(pa.origin, pb.origin)) * 1000.0, "d_ang_deg": _angle_between(pa, pb)})
    return rows


def _rel(x: float, ref: float) -> float | None:
    return abs(x - ref) / abs(ref) if ref != 0 else None


def compare_inertia(a: UrdfDoc, b: UrdfDoc, anchor: str | None = None) -> list[dict]:
    """两边同名、且都有 <inertial> 的 link，按名字排序。质心换到锚点 link 里取（没给锚点：各自的根 link，姿态全零）；
    主惯量（升序三个）和坐标系无关。b 侧为 0 的量，相对差记 None。"""
    if anchor is not None and (anchor not in a.links or anchor not in b.links):
        raise ValueError(f"锚点 link {anchor!r} 在两边的 URDF 里不都存在")
    fa, fb = _urdf_fk(a, {}), _urdf_fk(b, {})
    ia = fa[anchor].inverse() if anchor is not None else Frame.identity()
    ib = fb[anchor].inverse() if anchor is not None else Frame.identity()
    rows = []
    for name in sorted(set(a.inertials) & set(b.inertials)):
        x, y = a.inertials[name], b.inertials[name]
        ca = ia.compose(fa[name]).compose(Frame.from_xyz_rpy(x.xyz, x.rpy)).origin
        cb = ib.compose(fb[name]).compose(Frame.from_xyz_rpy(y.xyz, y.rpy)).origin
        pa, pb = principal_moments(x.inertia), principal_moments(y.inertia)
        rels = [_rel(u, v) for u, v in zip(pa, pb)]
        rows.append({"link": name, "mass_a": x.mass, "mass_b": y.mass, "d_mass_rel": _rel(x.mass, y.mass),
                     "d_com_mm": length(sub(ca, cb)) * 1000.0,
                     "d_principal_rel": None if any(r is None for r in rels) else max(rels)})
    return rows


def compare_axes(a: UrdfDoc, b: UrdfDoc) -> list[dict]:
    fa, fb = _urdf_fk(a, {}), _urdf_fk(b, {})
    jb = {j.name: j for j in b.joints}
    rows = []
    for j in a.joints:
        k = jb.get(j.name)
        if j.type not in ACTIVE or k is None or k.type not in ACTIVE or j.axis is None or k.axis is None:
            continue
        pa, pb = fa[j.child], fb[k.child]
        da, db = norm(pa.direction(j.axis)), norm(pb.direction(k.axis))
        dist = 0.0
        if j.type != "prismatic":
            line = Line(pb.origin, db)
            dist = length(sub(pa.origin, line.closest_point(pa.origin))) * 1000.0
        rows.append({"joint": j.name, "d_dist_mm": dist, "d_ang_deg": _angle_vec(da, db)})
    return rows


def _mesh_path(filename: str, urdf_path: Path) -> Path:
    base = Path(urdf_path).resolve().parent
    if filename.startswith("package://"):
        pkg, _, rel = filename[len("package://"):].partition("/")
        for d in (base, *base.parents):
            if d.name == pkg:
                return d / rel
            if (d / pkg).is_dir():
                return d / pkg / rel
        raise FileNotFoundError(filename)
    if filename.startswith("file://"):
        return Path(urllib.request.url2pathname(urllib.parse.urlparse(filename).path))
    return base / filename


def _mesh_points_mm(v: UrdfVisual, urdf_path: Path) -> list[Vec]:
    f = _mesh_path(v.filename, urdf_path)
    suffix = f.suffix.lower()
    if suffix == ".stl":
        recs = read_stl(f)
        pts = []
        for k in range(0, len(recs), REC.size):
            u = REC.unpack_from(recs, k)
            pts += [tuple(c * 1000.0 for c in u[i:i + 3]) for i in (3, 6, 9)]
    elif suffix == ".dae":
        pts = read_dae_positions(f)
    else:
        raise ValueError(f"不支持的网格格式：{f.suffix}")
    origin = Frame.from_xyz_rpy(tuple(c * 1000.0 for c in v.xyz), v.rpy)
    return [origin.point((p[0] * v.scale[0], p[1] * v.scale[1], p[2] * v.scale[2])) for p in pts]


def _link_bbox(doc: UrdfDoc, path: Path, link: str, pose: Frame) -> tuple[Vec, Vec] | None:
    pose_mm = Frame(tuple(c * 1000.0 for c in pose.origin), pose.x, pose.y, pose.z)
    pts = [pose_mm.point(p) for v in doc.visuals if v.link == link for p in _mesh_points_mm(v, path)]
    if not pts:
        return None
    return (tuple(min(p[i] for p in pts) for i in range(3)), tuple(max(p[i] for p in pts) for i in range(3)))


def compare_meshes(a: UrdfDoc, b: UrdfDoc, a_path: Path, b_path: Path) -> tuple[list[dict], list[str]]:
    fa, fb = _urdf_fk(a, {}), _urdf_fk(b, {})
    both = sorted({v.link for v in a.visuals} & {v.link for v in b.visuals})
    rows, skipped = [], []
    for link in both:
        if link not in fa or link not in fb:
            skipped.append(link)
            continue
        try:
            ba = _link_bbox(a, a_path, link, fa[link])
            bb = _link_bbox(b, b_path, link, fb[link])
        except (OSError, ValueError):
            ba = bb = None
        if ba is None or bb is None:
            skipped.append(link)
            continue
        ca = tuple((ba[0][i] + ba[1][i]) / 2 for i in range(3))
        cb = tuple((bb[0][i] + bb[1][i]) / 2 for i in range(3))
        sa = tuple(ba[1][i] - ba[0][i] for i in range(3))
        sb = tuple(bb[1][i] - bb[0][i] for i in range(3))
        rows.append({"link": link, "d_center_mm": length(sub(ca, cb)), "d_size_mm": max(abs(sa[i] - sb[i]) for i in range(3))})
    return rows, sorted(skipped)

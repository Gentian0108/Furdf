"""验收用的 MJCF 小读取器（只用标准库）：qpos = 0 时每个关节的世界轴向、限位、总质量，
以及把两个模型的轴向对齐（Horn 四元数法）后的夹角。只认 euler（eulerseq="XYZ"）和 quat 两种朝向写法。"""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

IDENT = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
FORBIDDEN = ("axisangle", "xyaxes", "zaxis")


def mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)) for i in range(3))


def apply(r, v):
    return tuple(sum(r[i][k] * v[k] for k in range(3)) for i in range(3))


def unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


def quat_matrix(w, x, y, z):
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return ((1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)))


def euler_matrix(a, b, c):
    """eulerseq="XYZ"（大写，绕固定轴）：R = Rz(c)·Ry(b)·Rx(a)，和 URDF 的 rpy 一样。"""
    ca, sa, cb, sb, cc, sc = math.cos(a), math.sin(a), math.cos(b), math.sin(b), math.cos(c), math.sin(c)
    rx = ((1, 0, 0), (0, ca, -sa), (0, sa, ca))
    ry = ((cb, 0, sb), (0, 1, 0), (-sb, 0, cb))
    rz = ((cc, -sc, 0), (sc, cc, 0), (0, 0, 1))
    return mul(rz, mul(ry, rx))


def body_rotation(body, compiler):
    for attr in FORBIDDEN:
        assert body.get(attr) is None, f"body {body.get('name')} 用了不支持的朝向写法 {attr}"
    seq = compiler.get("eulerseq", "xyz") if compiler is not None else "xyz"
    if body.get("euler") is not None:
        assert seq == "XYZ", f"euler 只认 eulerseq=\"XYZ\"，这里是 {seq!r}"
        return euler_matrix(*(float(t) for t in body.get("euler").split()))
    if body.get("quat") is not None:
        return quat_matrix(*(float(t) for t in body.get("quat").split()))
    return IDENT


def read_joints(path: Path) -> dict:
    """返回 {"joints": {名字: {"axis": 世界轴(单位向量), "range_deg": (下, 上)}}, "mass_kg": 显式 inertial 质量之和}。"""
    root = ET.parse(path).getroot()
    compiler = root.find("compiler")
    joints: dict[str, dict] = {}
    mass = [0.0]

    def walk(body, rot_parent):
        rot = mul(rot_parent, body_rotation(body, compiler))
        for j in body.findall("joint"):
            assert j.get("type", "hinge") == "hinge", f"{j.get('name')}：只比转动关节"
            axis = tuple(float(t) for t in j.get("axis").split())     # 两边的关节都显式写了 axis
            lo, hi = (math.degrees(float(t)) for t in j.get("range").split())
            joints[j.get("name")] = {"axis": unit(apply(rot, axis)), "range_deg": (lo, hi)}
        for i in body.findall("inertial"):
            mass[0] += float(i.get("mass"))
        for child in body.findall("body"):
            walk(child, rot)

    for b in root.findall("worldbody/body"):
        walk(b, IDENT)
    return {"joints": joints, "mass_kg": mass[0]}


def _jacobi_max_eigvec(m):
    n = len(m)
    a = [list(r) for r in m]
    v = [[float(i == j) for j in range(n)] for i in range(n)]
    for _ in range(100):
        p, q = max(((i, j) for i in range(n) for j in range(i + 1, n)), key=lambda ij: abs(a[ij[0]][ij[1]]))
        if abs(a[p][q]) < 1e-15:
            break
        theta = (a[q][q] - a[p][p]) / (2 * a[p][q])
        t = math.copysign(1.0, theta) / (abs(theta) + math.sqrt(theta * theta + 1))
        c = 1 / math.sqrt(t * t + 1)
        s = t * c
        for k in range(n):
            a[k][p], a[k][q] = c * a[k][p] - s * a[k][q], s * a[k][p] + c * a[k][q]
        for k in range(n):
            a[p][k], a[q][k] = c * a[p][k] - s * a[q][k], s * a[p][k] + c * a[q][k]
        for k in range(n):
            v[k][p], v[k][q] = c * v[k][p] - s * v[k][q], s * v[k][p] + c * v[k][q]
    best = max(range(n), key=lambda i: a[i][i])
    return [v[k][best] for k in range(n)]


def best_rotation(src, dst):
    """最小二乘旋转 R，使 R·src[i] 尽量贴近 dst[i]（Horn 四元数法）。"""
    s = [[sum(a[i] * b[j] for a, b in zip(src, dst)) for j in range(3)] for i in range(3)]
    n = [[s[0][0] + s[1][1] + s[2][2], s[1][2] - s[2][1], s[2][0] - s[0][2], s[0][1] - s[1][0]],
         [s[1][2] - s[2][1], s[0][0] - s[1][1] - s[2][2], s[0][1] + s[1][0], s[2][0] + s[0][2]],
         [s[2][0] - s[0][2], s[0][1] + s[1][0], -s[0][0] + s[1][1] - s[2][2], s[1][2] + s[2][1]],
         [s[0][1] - s[1][0], s[2][0] + s[0][2], s[1][2] + s[2][1], -s[0][0] - s[1][1] + s[2][2]]]
    return quat_matrix(*_jacobi_max_eigvec(n))


def axis_angles_deg(ours: dict, theirs: dict) -> dict:
    """两个模型基座坐标系不同：先找最贴的整体旋转，再逐关节算夹角（度）。"""
    names = sorted(ours)
    r = best_rotation([ours[n] for n in names], [theirs[n] for n in names])
    out = {}
    for n in names:
        d = sum(x * y for x, y in zip(apply(r, ours[n]), theirs[n]))
        out[n] = math.degrees(math.acos(max(-1.0, min(1.0, d))))
    return out


def without_meshes(xml: Path) -> ET.Element:
    """读 MJCF，去掉 <asset> 和网格 geom：没有网格文件也能交给 MuJoCo 加载（惯量写在 body 上）。"""
    root = ET.parse(xml).getroot()
    for parent in root.iter():
        for e in list(parent):
            if e.tag == "asset" or (e.tag == "geom" and e.get("type") == "mesh"):
                parent.remove(e)
    return root

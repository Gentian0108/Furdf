"""读构建产物的纯 Python 小工具（只用 meshfmt、vec、xml.etree），测试里拿来核对 DAE 和 URDF。"""
import xml.etree.ElementTree as ET
from pathlib import Path

from furdf.core import meshfmt, vec


def dae(path) -> tuple[list, list, list, float]:
    """DaeWriter 写的 DAE → （顶点 [(x, y, z)]，法向 [(x, y, z)]，三角形 [((顶点号, 法向号) × 3)]，单位米）。"""
    pos, nrm, idx, _color, unit = meshfmt.dae_text_arrays(Path(path))
    p = [float(x) for x in pos.split()]
    n = [float(x) for x in nrm.split()]
    i = [int(x) for x in idx.split()]
    P = [tuple(p[k:k + 3]) for k in range(0, len(p), 3)]
    N = [tuple(n[k:k + 3]) for k in range(0, len(n), 3)]
    T = [tuple((i[k + 2 * c], i[k + 2 * c + 1]) for c in range(3)) for k in range(0, len(i), 6)]
    return P, N, T, unit


def bbox(P) -> tuple[tuple, tuple]:
    return tuple(min(p[a] for p in P) for a in range(3)), tuple(max(p[a] for p in P) for a in range(3))


def mesh_signed_volume(P, T) -> float:
    """Σ P[a]·(P[b] × P[c]) / 6；T 的每个三角形可以是顶点号三元组，也可以是 ((顶点号, 法向号) × 3)。封闭且绕向朝外时为正。"""
    total = 0.0
    for tri in T:
        a, b, c = (k[0] if isinstance(k, (tuple, list)) else k for k in tri)
        total += vec.dot(P[a], vec.cross(P[b], P[c]))
    return total / 6.0


def shift_urdf(path, xpath: str, dx_m: float) -> None:
    """xpath 找到的元素（或它下面的 <origin>）的 xyz 的 x 加 dx_m 米，按 %.6f 写回：模拟「URDF 写错了」。"""
    path = Path(path)
    tree = ET.parse(path)
    el = tree.getroot().find(xpath)
    if el is None:
        raise ValueError(f"URDF 里找不到 {xpath}")
    if el.tag != "origin":
        el = el.find("origin")
        if el is None:
            raise ValueError(f"{xpath} 下面没有 <origin>")
    x, y, z = (float(v) for v in el.get("xyz", "0 0 0").split())
    el.set("xyz", f"{x + dx_m:.6f} {y:.6f} {z:.6f}")
    tree.write(path, encoding="utf-8", xml_declaration=True)

"""读 STL、算包围盒和圆柱弦高。不依赖 adsk。"""
import math
import struct
from pathlib import Path


def read_stl(path):
    path = Path(path)
    data = path.read_bytes()
    if len(data) >= 84:
        count = struct.unpack_from("<I", data, 80)[0]
        if 84 + 50 * count == len(data):
            tris = []
            for i in range(count):
                v = struct.unpack_from("<12f", data, 84 + 50 * i)
                tris.append(((v[3], v[4], v[5]), (v[6], v[7], v[8]), (v[9], v[10], v[11])))
            return tris
    if data[:5].lower() == b"solid" and b"facet" in data:
        verts = []
        for line in data.decode("utf-8", errors="replace").splitlines():
            parts = line.split()
            if parts and parts[0] == "vertex":
                verts.append((float(parts[1]), float(parts[2]), float(parts[3])))
        if len(verts) % 3:
            raise ValueError(f"{path.name}: ASCII STL 顶点数 {len(verts)} 不是 3 的倍数（文件被截断？）")
        return [tuple(verts[i:i + 3]) for i in range(0, len(verts), 3)]
    raise ValueError(f"{path.name}: 读不了这个 STL（文件长 {len(data)} 字节，可能被截断）")


def bbox(tris):
    pts = [p for t in tris for p in t]
    return (tuple(min(p[i] for p in pts) for i in range(3)),
            tuple(max(p[i] for p in pts) for i in range(3)))


def _unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


def cylinder_sag(tris, axis, point, radius, tol=1e-3):
    a = _unit(axis)

    def split(p):
        d = tuple(p[i] - point[i] for i in range(3))
        along = sum(d[i] * a[i] for i in range(3))
        perp = tuple(d[i] - along * a[i] for i in range(3))
        return along, math.sqrt(sum(c * c for c in perp))

    sag = 0.0
    radius_err = 0.0
    for t in tris:
        sp = [split(p) for p in t]
        if any(abs(r - radius) > tol for _, r in sp):
            continue
        alongs = [s[0] for s in sp]
        if max(alongs) - min(alongs) <= tol:      # 端面三角形
            continue
        radius_err = max(radius_err, max(abs(r - radius) for _, r in sp))
        for i, j in ((0, 1), (1, 2), (2, 0)):
            if abs(sp[i][0] - sp[j][0]) < tol:    # 一条弦
                mid = tuple((t[i][k] + t[j][k]) / 2 for k in range(3))
                sag = max(sag, radius - split(mid)[1])
    segments = round(math.pi / math.acos(1 - sag / radius)) if sag > 0 else 0
    return {"sag": sag, "segments": segments, "radius_err": radius_err}


def prism_tris(radius, height, n):
    bot = [(radius * math.cos(2 * math.pi * i / n), radius * math.sin(2 * math.pi * i / n), 0.0) for i in range(n)]
    top = [(x, y, height) for x, y, _ in bot]
    tris = []
    for i in range(n):
        j = (i + 1) % n
        tris.append((bot[i], bot[j], top[j]))
        tris.append((bot[i], top[j], top[i]))
    for i in range(1, n - 1):
        tris.append((bot[0], bot[i + 1], bot[i]))   # 底面朝 -z
        tris.append((top[0], top[i], top[i + 1]))   # 顶面朝 +z
    return tris


def write_binary_stl(path, tris):
    out = bytearray(b"furdf binary stl".ljust(80, b" "))
    out += struct.pack("<I", len(tris))
    for a, b, c in tris:
        u = tuple(b[i] - a[i] for i in range(3))
        v = tuple(c[i] - a[i] for i in range(3))
        nrm = (u[1] * v[2] - u[2] * v[1], u[2] * v[0] - u[0] * v[2], u[0] * v[1] - u[1] * v[0])
        ln = math.sqrt(sum(x * x for x in nrm)) or 1.0
        out += struct.pack("<12fH", *(x / ln for x in nrm), *a, *b, *c, 0)
    Path(path).write_bytes(bytes(out))

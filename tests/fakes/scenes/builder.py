import json
import math
from pathlib import Path

import furdf
from furdf.core import mass, structure, vec
from furdf.core.meshfmt import write_stl
from furdf.core.vec import Frame

_AX = {"x": (1.0, 0.0, 0.0), "y": (0.0, 1.0, 0.0), "z": (0.0, 0.0, 1.0)}


def _phys(volume, inertia_com, center, density, material, solid):
    """解析式的 phys：inertia_com(m) 给绕自己中心的惯量；面实体体积质量全 0，零密度体积照算、质量全 0。"""
    if not solid:
        return {"solid": False, "material": material, "density_g_cm3": float(density), "volume_mm3": 0.0, "mass_kg": 0.0,
                "com": [0.0, 0.0, 0.0], "inertia": [0.0] * 6}
    m = volume * density * 1e-6
    if m == 0:
        return {"solid": True, "material": material, "density_g_cm3": float(density), "volume_mm3": float(volume), "mass_kg": 0.0,
                "com": [0.0, 0.0, 0.0], "inertia": [0.0] * 6}
    c = tuple(float(v) for v in center)
    return {"solid": True, "material": material, "density_g_cm3": float(density), "volume_mm3": float(volume), "mass_kg": m,
            "com": list(c), "inertia": list(mass.parallel(inertia_com(m), m, c))}


def box(size, center=(0, 0, 0), name="实体1", visible=True, density_g_cm3=7.85, material="钢", solid=True):
    h = [s / 2.0 for s in size]
    c = [float(v) for v in center]
    planes = []
    for k in range(3):
        a, b = (k + 1) % 3, (k + 2) % 3
        for sign in (1.0, -1.0):
            o = list(c)
            o[k] += sign * h[k]
            n = [0.0, 0.0, 0.0]
            n[k] = sign
            planes.append({"origin": o, "normal": n, "area": float(size[a] * size[b])})
    return {"name": name, "visible": visible, "bbox": [[c[k] - h[k] for k in range(3)], [c[k] + h[k] for k in range(3)]],
            "cylinders": [], "planes": planes, "truncated": False,
            "phys": _phys(size[0] * size[1] * size[2], lambda m: mass.box_inertia(m, tuple(float(v) for v in size)), c, density_g_cm3, material, solid)}


def cyl(radius, height, axis="z", center=(0, 0, 0), name="实体1", split=False, visible=True, density_g_cm3=7.85, material="钢", solid=True):
    r, h = float(radius), float(height)
    a = _AX[axis]
    c = [float(v) for v in center]
    half = [h / 2 if a[k] else r for k in range(3)]
    side = {"radius": r, "origin": list(c), "axis": list(a), "t_min": -h / 2, "t_max": h / 2, "area": 2 * math.pi * r * h}
    sides = [dict(side, area=math.pi * r * h), dict(side, area=math.pi * r * h)] if split else [side]
    planes = [{"origin": [c[k] + s * a[k] * h / 2 for k in range(3)], "normal": [s * a[k] for k in range(3)], "area": math.pi * r * r} for s in (1.0, -1.0)]
    return {"name": name, "visible": visible, "bbox": [[c[k] - half[k] for k in range(3)], [c[k] + half[k] for k in range(3)]],
            "cylinders": sides, "planes": planes, "truncated": False,
            "phys": _phys(math.pi * r * r * h, lambda m: mass.rotate(_cyl_about_z(m, r, h), _to_axis(axis)), c, density_g_cm3, material, solid)}


def _cyl_about_z(m, r, h):
    perp = m * (3 * r * r + h * h) / 12.0
    return (perp, perp, m * r * r / 2.0, 0.0, 0.0, 0.0)


def _to_axis(axis):
    # 把绕 z 轴的圆柱转到 axis 方向：x 轴 = 绕 y 转 90°，y 轴 = 绕 x 转 -90°
    return {"z": vec.mat4_identity(),
            "x": (0.0, 0.0, 1.0, 0.0, 0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0),
            "y": (1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, -1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0)}[axis]


def _box_tris(lo, hi):
    c = [(x, y, z) for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
    quads = [(0, 4, 5, 1), (2, 3, 7, 6), (0, 1, 3, 2), (4, 6, 7, 5), (0, 2, 6, 4), (1, 5, 7, 3)]  # -x +x -y +y -z +z 之外的顺序无所谓，绕向朝外
    out = []
    for a, b, d, e in quads:
        out += [(c[a], c[b], c[d]), (c[a], c[d], c[e])]
    return _orient_box(out, lo, hi)


def _orient_box(tris, lo, hi):
    mid = [(lo[k] + hi[k]) / 2 for k in range(3)]
    out = []
    for a, b, c in tris:
        n = vec.cross(vec.sub(b, a), vec.sub(c, a))
        ctr = tuple((a[k] + b[k] + c[k]) / 3 - mid[k] for k in range(3))
        out.append((a, b, c) if vec.dot(n, ctr) > 0 else (a, c, b))
    return out


def _prism_tris(radius, axis, center, height, n):
    a = tuple(float(v) for v in axis)
    k = [i for i in range(3) if not a[i]]
    u = tuple(1.0 if i == k[0] else 0.0 for i in range(3))
    v = tuple(1.0 if i == k[1] else 0.0 for i in range(3))
    if vec.dot(vec.cross(u, v), a) < 0:
        v = vec.mul(v, -1.0)
    ring = []
    for i in range(n):
        t = 2 * math.pi * i / n
        r = vec.add(vec.mul(u, radius * math.cos(t)), vec.mul(v, radius * math.sin(t)))
        ring.append((vec.add(vec.add(center, r), vec.mul(a, -height / 2)), vec.add(vec.add(center, r), vec.mul(a, height / 2))))
    out = []
    for i in range(n):
        j = (i + 1) % n
        out += [(ring[i][0], ring[j][0], ring[j][1]), (ring[i][0], ring[j][1], ring[i][1])]
    for i in range(1, n - 1):
        out.append((ring[0][1], ring[i][1], ring[i + 1][1]))
        out.append((ring[0][0], ring[i + 1][0], ring[i][0]))
    return out


class SceneBuilder:
    def __init__(self, name="scene"):
        self.name = name
        self._components = {"c0": {"key": "k-c0", "revision": "r1", "name": name, "bodies": []}}
        self._instances = [{"id": 0, "parent": None, "component": "c0", "name": "", "path": [], "transform": list(vec.mat4_identity()),
                            "mirrored": False, "visible": True, "effective_visible": True}]
        self._count = {}
        self._physics = None
        self._fusion_joints = []
        self._rigid_groups = []

    def set_physics(self, mass_kg, com, inertia):
        self._physics = {"mass_kg": float(mass_kg), "com": [float(v) for v in com], "inertia": [float(v) for v in inertia]}

    def component(self, name, bodies=()):
        cid = f"c{len(self._components)}"
        self._components[cid] = {"key": f"k-{cid}", "revision": "r1", "name": name, "bodies": [dict(b, index=n) for n, b in enumerate(bodies)]}
        return cid

    def place(self, component, parent=0, xyz=(0, 0, 0), rpy_deg=(0, 0, 0), mirror=None, visible=True, index=None):
        self._count[component] = self._count.get(component, 0) + 1
        idx = self._count[component] if index is None else index
        local = list(Frame.from_xyz_rpy(tuple(float(v) for v in xyz), tuple(math.radians(v) for v in rpy_deg)).to_mat4())
        if mirror:
            col = "xyz".index(mirror)
            for r in range(3):
                local[r * 4 + col] = -local[r * 4 + col]
        p = self._instances[parent]
        world = vec.mat4_mul(tuple(p["transform"]), tuple(local))
        name = f"{self._components[component]['name']}:{idx}"
        self._instances.append({"id": len(self._instances), "parent": parent, "component": component, "name": name, "path": p["path"] + [name],
                                "transform": list(world), "mirrored": vec.mat4_det3(world) < 0, "visible": visible,
                                "effective_visible": visible and p["effective_visible"]})
        return len(self._instances) - 1

    def _path_of(self, ref) -> list[str]:
        if isinstance(ref, int):
            return list(self._instances[ref]["path"])
        return [str(s) for s in ref]

    def add_joint(self, name, kind, occ_one, occ_two, origin_mm=None, axis=None, limits=None):
        lim = None
        if limits is not None:
            lo, hi = (limits["lower"], limits["upper"]) if isinstance(limits, dict) else limits
            lim = {"lower": float(lo), "upper": float(hi)}
        ax = None
        if axis is not None:
            ax = list(vec.norm(tuple(float(c) for c in axis)))
        orig = None if origin_mm is None else [float(c) for c in origin_mm]
        self._fusion_joints.append({
            "name": str(name),
            "kind": str(kind),
            "occurrence_one": self._path_of(occ_one),
            "occurrence_two": self._path_of(occ_two),
            "origin_mm": orig,
            "axis": ax,
            "limits": lim,
        })

    def add_rigid_group(self, name, occurrences, include_children=True):
        self._rigid_groups.append({
            "name": str(name),
            "include_children": bool(include_children),
            "occurrences": [self._path_of(o) for o in occurrences],
        })

    def to_dict(self):
        data = {"format": "furdf.structure", "version": 2, "tool_version": furdf.__version__,
                "document": {"name": self.name, "saved": True, "dirty": False, "data_id": f"urn:fake:{self.name}", "version_number": 1, "fingerprint": "",
                             "default_material": "钢", "physics": None if self._physics is None else dict(self._physics)},
                "components": {k: dict(v, bodies=[dict(b) for b in v["bodies"]]) for k, v in self._components.items()},
                "instances": [dict(i, path=list(i["path"]), transform=list(i["transform"])) for i in self._instances],
                "fusion_joints": [dict(j, occurrence_one=list(j["occurrence_one"]), occurrence_two=list(j["occurrence_two"]),
                                       origin_mm=None if j["origin_mm"] is None else list(j["origin_mm"]),
                                       axis=None if j["axis"] is None else list(j["axis"]),
                                       limits=None if j["limits"] is None else dict(j["limits"])) for j in self._fusion_joints],
                "rigid_groups": [dict(g, occurrences=[list(p) for p in g["occurrences"]]) for g in self._rigid_groups]}
        data["document"]["fingerprint"] = structure.fingerprint(data)
        return data

    def build(self):
        return structure.loads(self.to_dict())

    def to_fake_design(self):
        """计划 4 的假 Fusion 设计（用户的设计，只读）；= design_from_dict(self.to_dict())。"""
        from fakes.adsk.build import design_from_dict
        return design_from_dict(self.to_dict())

    def write_cache(self, cache_dir, segments=48):
        cache_dir = Path(cache_dir)
        meshes = cache_dir / "meshes"
        meshes.mkdir(parents=True, exist_ok=True)
        data = self.to_dict()
        (cache_dir / "structure.json").write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
        rows = []
        for comp in data["components"].values():
            for body in comp["bodies"]:
                if body["cylinders"] and body["visible"]:
                    c = body["cylinders"][0]
                    mid = (c["t_min"] + c["t_max"]) / 2
                    ctr = tuple(c["origin"][k] + c["axis"][k] * mid for k in range(3))
                    tris = _prism_tris(c["radius"], c["axis"], ctr, c["t_max"] - c["t_min"], segments)
                else:
                    tris = _box_tris(*[tuple(p) for p in body["bbox"]])
                name = f"{len(rows) + 1:05d}.stl"
                write_stl(meshes / name, tris)
                rows.append({"key": comp["key"], "revision": comp["revision"], "body": body["index"], "file": name, "tri": len(tris), "unit_mm": 1.0,
                             "mode": "custom", "surface_deviation_mm": 0.02, "preset": None, "visible": True})
        (meshes / "manifest.jsonl").write_text("".join(json.dumps(r, ensure_ascii=False) + "\n" for r in rows), encoding="utf-8")
        exp = {"format": "furdf.meshes", "version": 1, "complete": True, "fingerprint": data["document"]["fingerprint"], "count": len(rows)}
        (meshes / "export.json").write_text(json.dumps(exp), encoding="utf-8")

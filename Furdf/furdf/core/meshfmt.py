"""网格文件格式：STL（二进制 / ASCII）读写，OBJ（含多材质 MTL）读写，DAE（COLLADA 1.4.1）读写。只用标准库。"""
import math
import os
import re
import shutil
import struct
import xml.etree.ElementTree as ET
from collections.abc import Iterable, Sequence
from pathlib import Path

from .vec import Vec

REC = struct.Struct("<12fH")  # 法向 3 个、顶点 9 个、属性 2 字节，共 50 字节
_HEADER = b"Furdf mesh".ljust(80, b" ")
_TIME = "2026-01-01T00:00:00"


# ---------- STL ----------
def read_stl(path: Path) -> bytes:
    """返回 50 字节一条的三角形记录（不含文件头）；ASCII STL 也能读。读不了抛带文件名的 ValueError。"""
    bad = ValueError(f"{path.name}：STL 不完整或格式不对")
    try:
        data = Path(path).read_bytes()
    except OSError as e:
        raise ValueError(f"{path.name}：读不了文件（{e.strerror or e}）") from e
    if len(data) >= 84 and 84 + 50 * struct.unpack_from("<I", data, 80)[0] == len(data):
        return data[84:]
    text = data.decode("ascii", "ignore")
    if not text.lstrip().startswith("solid") or "endsolid" not in text:
        raise bad
    tok = text.split()
    vs = []
    try:
        for i, t in enumerate(tok):
            if t == "vertex":
                if i + 3 >= len(tok):
                    raise bad
                vs.append(tuple(float(x) for x in tok[i + 1:i + 4]))
    except ValueError as e:
        raise bad from e
    if not vs or len(vs) % 3:
        raise bad
    out = bytearray()
    for k in range(0, len(vs), 3):
        out += REC.pack(0, 0, 0, *vs[k], *vs[k + 1], *vs[k + 2], 0)
    return bytes(out)


def stl_tri_count(recs: bytes) -> int:
    return len(recs) // REC.size


def stl_bbox(recs: bytes) -> tuple[Vec, Vec]:
    """三角形记录的包围盒；没有三角形时返回两个原点。"""
    mn = [math.inf] * 3
    mx = [-math.inf] * 3
    for t in REC.iter_unpack(recs):
        for a in range(3):
            for v in (t[3 + a], t[6 + a], t[9 + a]):
                if v < mn[a]:
                    mn[a] = v
                if v > mx[a]:
                    mx[a] = v
    if mn[0] == math.inf:
        return (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)
    return (mn[0], mn[1], mn[2]), (mx[0], mx[1], mx[2])


def write_stl(path: Path, tris: Iterable[tuple[Vec, Vec, Vec]]) -> int:
    """写二进制 STL（法向写 0）；返回三角形数。"""
    recs = [REC.pack(0, 0, 0, *a, *b, *c, 0) for a, b, c in tris]
    with open(path, "wb") as fh:
        fh.write(_HEADER)
        fh.write(struct.pack("<I", len(recs)))
        fh.writelines(recs)
    return len(recs)


def write_obj(path: Path, verts: Sequence[Vec], tris: Iterable[tuple[int, int, int]]) -> int:
    """写 OBJ（只有 v 和 f 两种行，索引从 1 起，坐标原样不缩放）；返回三角形数。只写三角形用得到的顶点。"""
    tris = list(tris)
    used = sorted({i for t in tris for i in t})
    new = {old: k + 1 for k, old in enumerate(used)}
    with open(path, "w", encoding="utf-8", newline="\n") as fh:
        fh.writelines("v %.9g %.9g %.9g\n" % tuple(verts[i]) for i in used)
        fh.writelines(f"f {new[a]} {new[b]} {new[c]}\n" for a, b, c in tris)
    return len(tris)


# ---------- DAE 写 ----------
class DaeWriter:
    """边收边写到临时文件，最后拼成一个 COLLADA 1.4.1 文件（单位米，Z 轴朝上，自带颜色）。"""

    def __init__(self, path: Path, rgba: tuple[float, float, float, float], to_m: float):
        self.path, self.rgba, self.to_m = Path(path), rgba, to_m
        self._tmp = {k: self.path.with_name(self.path.name + "." + k + ".tmp") for k in ("pos", "nrm", "idx")}
        self._out_tmp = self.path.with_name(self.path.name + ".out.tmp")
        self._state = "open"  # open / closed / aborted
        self._f = {}
        try:
            for k, p in self._tmp.items():
                self._f[k] = open(p, "w", encoding="utf-8")
        except OSError:
            self._state = "aborted"
            self._cleanup()
            raise
        self.np = self.nn = self.nt = 0
        self._colors: list[str] = []
        self._color_id: dict[str, int] = {}
        self._counts: list[int] = []
        self._batches: list[int] = []

    def add(self, P: Sequence[Vec], N: Sequence[Vec], T: Sequence[tuple[tuple[int, int], tuple[int, int], tuple[int, int]]],
            rgba: tuple[float, float, float, float] | None = None) -> None:
        """追加一批；出错时先 abort（删临时文件）再抛，之后这个写入器不能再用。"""
        if self._state != "open":
            raise ValueError("DaeWriter 已经关闭或中止，不能再 add")
        try:
            col = tuple(float(c) for c in (self.rgba if rgba is None else rgba))
            if len(col) != 4 or not all(math.isfinite(c) for c in col):
                raise ValueError("rgba 必须是 4 个有限数字")
            s = self.to_m
            op, on = self.np, self.nn
            pos = (" ".join(f"{x * s:.6f} {y * s:.6f} {z * s:.6f}" for x, y, z in P) + " ") if len(P) else ""
            nrm = (" ".join(f"{x:g} {y:g} {z:g}" for x, y, z in N) + " ") if len(N) else ""
            idx = (" ".join(f"{v + op} {n + on}" for tri in T for v, n in tri) + " ") if len(T) else ""
            if pos:
                self._f["pos"].write(pos)
            if nrm:
                self._f["nrm"].write(nrm)
            if len(T):
                self._f["idx"].write(idx + "\n")
                rgba_str = " ".join(f"{c:g}" for c in col)
                cid = self._color_id.get(rgba_str)
                if cid is None:
                    cid = len(self._colors)
                    self._color_id[rgba_str] = cid
                    self._colors.append(rgba_str)
                    self._counts.append(0)
                self._counts[cid] += len(T)
                self._batches.append(cid)
        except BaseException:
            self.abort()
            raise
        self.np += len(P)
        self.nn += len(N)
        self.nt += len(T)

    def _cleanup(self) -> None:
        try:
            for fh in self._f.values():
                try:
                    fh.close()
                except OSError:
                    pass  # 刷盘失败也要继续关别的句柄、删临时文件
        finally:
            for p in (*self._tmp.values(), self._out_tmp):
                p.unlink(missing_ok=True)

    def abort(self) -> None:
        """放弃：删掉临时文件和没写完的成品。可重复调用；close 成功之后调用不会动已写好的成品。"""
        if self._state == "open":
            self._state = "aborted"
            self._cleanup()

    def __enter__(self) -> "DaeWriter":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        if exc_type is not None:
            self.abort()

    def close(self) -> int:
        """拼成成品并删掉临时文件；返回三角形数，为 0 时不留文件。
        成品先写到临时文件再 os.replace，拼装失败时临时文件和半成品都删掉，目标 .dae 不会是半个文件。
        可重复调用：成功后再调返回同一个数，不重写；abort 之后或失败之后调用抛 ValueError。"""
        if self._state == "closed":
            return self.nt
        if self._state == "aborted":
            raise ValueError("DaeWriter 已中止（abort 或出错），不能 close")
        try:
            for fh in self._f.values():
                fh.close()
            if self.nt:
                self._assemble(self._out_tmp)
                os.replace(self._out_tmp, self.path)
        except BaseException:
            self._state = "aborted"
            self._cleanup()
            raise
        self._state = "closed"
        self._cleanup()
        return self.nt

    def _assemble(self, dest: Path) -> None:
        xyz = '<param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>'
        tri_in = '<input semantic="VERTEX" source="#mesh-vtx" offset="0"/><input semantic="NORMAL" source="#mesh-nrm" offset="1"/>'
        single = len(self._colors) <= 1

        def copy(out, k):
            with open(self._tmp[k], encoding="utf-8") as src:
                shutil.copyfileobj(src, out)

        def copy_idx(out, want_cid: int | None):
            with open(self._tmp["idx"], encoding="utf-8") as src:
                for cid, line in zip(self._batches, src):
                    if want_cid is None or cid == want_cid:
                        out.write(line.rstrip("\n"))

        if single:
            rgba = self._colors[0] if self._colors else " ".join(f"{c:g}" for c in self.rgba)
            effects = ('<effect id="fx"><profile_COMMON><technique sid="common"><phong>'
                       f'<diffuse><color>{rgba}</color></diffuse><specular><color>0.2 0.2 0.2 1</color></specular>'
                       '<shininess><float>20</float></shininess></phong></technique></profile_COMMON></effect>')
            materials = '<material id="mat" name="mat"><instance_effect url="#fx"/></material>'
            binds = '<instance_material symbol="mat" target="#mat"/>'
        else:
            effects = "".join(
                f'<effect id="fx_{k}"><profile_COMMON><technique sid="common"><phong>'
                f'<diffuse><color>{c}</color></diffuse><specular><color>0.2 0.2 0.2 1</color></specular>'
                '<shininess><float>20</float></shininess></phong></technique></profile_COMMON></effect>'
                for k, c in enumerate(self._colors)
            )
            materials = "".join(
                f'<material id="mat_{k}" name="mat_{k}"><instance_effect url="#fx_{k}"/></material>'
                for k in range(len(self._colors))
            )
            binds = "".join(
                f'<instance_material symbol="mat_{k}" target="#mat_{k}"/>'
                for k in range(len(self._colors))
            )

        with open(dest, "w", encoding="utf-8") as out:
            out.write('<?xml version="1.0" encoding="utf-8"?>\n'
                      '<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">\n'
                      '<asset><contributor><authoring_tool>Furdf</authoring_tool></contributor>'
                      f'<created>{_TIME}</created><modified>{_TIME}</modified>'
                      '<unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>\n'
                      f'<library_effects>{effects}</library_effects>\n'
                      f'<library_materials>{materials}</library_materials>\n'
                      '<library_geometries><geometry id="mesh" name="mesh"><mesh>\n'
                      f'<source id="mesh-pos"><float_array id="mesh-pos-a" count="{3 * self.np}">')
            copy(out, "pos")
            out.write(f'</float_array><technique_common><accessor source="#mesh-pos-a" count="{self.np}" stride="3">{xyz}</accessor></technique_common></source>\n'
                      f'<source id="mesh-nrm"><float_array id="mesh-nrm-a" count="{3 * self.nn}">')
            copy(out, "nrm")
            out.write(f'</float_array><technique_common><accessor source="#mesh-nrm-a" count="{self.nn}" stride="3">{xyz}</accessor></technique_common></source>\n'
                      '<vertices id="mesh-vtx"><input semantic="POSITION" source="#mesh-pos"/></vertices>\n')
            if single:
                out.write(f'<triangles material="mat" count="{self.nt}">{tri_in}<p>')
                copy_idx(out, None)
                out.write('</p></triangles>\n')
            else:
                for k, cnt in enumerate(self._counts):
                    out.write(f'<triangles material="mat_{k}" count="{cnt}">{tri_in}<p>')
                    copy_idx(out, k)
                    out.write('</p></triangles>\n')
            out.write('</mesh></geometry></library_geometries>\n'
                      '<library_visual_scenes><visual_scene id="scene" name="scene"><node id="node" name="node">'
                      f'<instance_geometry url="#mesh"><bind_material><technique_common>{binds}'
                      '</technique_common></bind_material></instance_geometry></node></visual_scene></library_visual_scenes>\n'
                      '<scene><instance_visual_scene url="#scene"/></scene>\n</COLLADA>\n')


# ---------- DAE 读 ----------
class _Bad(Exception):
    """DAE 读不了或写法不支持；消息由外层补上文件名后转成 ValueError。"""


def _slice(t: str, tag: str) -> str:
    i = t.index(tag)
    a = t.index(">", i) + 1
    return t[a:t.index("</", a)]


def dae_text_arrays(path: Path) -> tuple[str, str, str, tuple[float, float, float, float], float]:
    """DaeWriter 写出的 DAE 的文本切片：顶点文本、法向文本、索引文本（多材质时按顺序拼接）、首个漫反射颜色、单位（米）。"""
    path = Path(path)
    try:
        t = path.read_text(encoding="utf-8")
        pos = _slice(t, '<float_array id="mesh-pos-a"')
        nrm = _slice(t, '<float_array id="mesh-nrm-a"')
        ps = re.findall(r"<p>([^<]*)</p>", t)
        if not ps:
            raise ValueError("找不到 <p>")
        idx = ps[0] if len(ps) == 1 else " ".join(p.strip() for p in ps if p.strip())
        m = re.search(r"<diffuse><color>([^<]+)</color>", t)
        col = tuple(float(x) for x in m.group(1).split()) if m else (0.7, 0.7, 0.7, 1.0)
        um = re.search(r'<unit[^>]*meter="([^"]+)"', t)
        unit = float(um.group(1)) if um else 1.0
        if len(col) != 4:
            raise ValueError("颜色不是四个数")
    except (OSError, ValueError) as e:
        raise ValueError(f"{path.name}：DAE 读不了或不是 Furdf 写的格式（{e}）") from e
    return pos, nrm, idx, col, unit  # type: ignore[return-value]


def _dae_colors(root: ET.Element, ns: str, *, allow_rgb: bool) -> tuple[dict[str, tuple[float, float, float, float]], dict[str, tuple[float, float, float, float]]]:
    fx_col: dict[str, tuple[float, float, float, float]] = {}
    for fx in root.iter(ns + "effect"):
        fid, col_el = fx.get("id"), fx.find(f".//{ns}diffuse/{ns}color")
        if fid and col_el is not None and col_el.text:
            vs = [float(x) for x in col_el.text.split()]
            if (len(vs) not in (3, 4) if allow_rgb else len(vs) != 4) or not all(math.isfinite(c) for c in vs):
                raise ValueError("颜色不是四个数")
            fx_col[fid] = (vs[0], vs[1], vs[2], 1.0 if len(vs) == 3 else vs[3])
    mat_col: dict[str, tuple[float, float, float, float]] = {}
    for mat in root.iter(ns + "material"):
        ie = mat.find(ns + "instance_effect")
        url = (ie.get("url") or "") if ie is not None else ""
        if url.startswith("#") and url[1:] in fx_col:
            if mat.get("id"):
                mat_col[mat.get("id") or ""] = fx_col[url[1:]]
            if allow_rgb and mat.get("name"):
                mat_col.setdefault(mat.get("name") or "", fx_col[url[1:]])
    sym_col = dict(mat_col)
    for im in root.iter(ns + "instance_material"):
        sym, tgt = im.get("symbol"), im.get("target") or ""
        if sym and tgt.startswith("#") and tgt[1:] in mat_col:
            sym_col[sym] = mat_col[tgt[1:]]
    return mat_col, sym_col


def dae_material_groups(path: Path) -> list[tuple[tuple[float, float, float, float], slice]]:
    """读出 DAE 里每个 <triangles> 块的 (rgba, tri_slice)；单材质与多材质都适用。"""
    path = Path(path)
    try:
        root = ET.fromstring(path.read_text(encoding="utf-8"))
        ns = root.tag[:root.tag.index("}") + 1] if root.tag.startswith("{") else ""
        _mat_colors, symbol_colors = _dae_colors(root, ns, allow_rgb=False)
        groups: list[tuple[tuple[float, float, float, float], slice]] = []
        offset = 0
        tri_els = list(root.iter(ns + "triangles"))
        if not tri_els:
            raise ValueError("找不到 <triangles>")
        for tri_el in tri_els:
            inputs = tri_el.findall(ns + "input")
            stride = max((int(inp.get("offset", "0")) for inp in inputs), default=0) + 1
            p_el = tri_el.find(ns + "p")
            if p_el is None:
                raise ValueError("找不到 <p>")
            tokens = [int(tok) for tok in (p_el.text or "").split()]
            if len(tokens) % (3 * stride):
                raise ValueError("<p> 里的索引个数不对")
            cnt = len(tokens) // (3 * stride)
            raw_cnt = tri_el.get("count")
            if raw_cnt is not None and int(raw_cnt) != cnt:
                raise ValueError("<triangles> 的 count 和 <p> 不一致")
            groups.append((symbol_colors.get(tri_el.get("material") or "", (0.7, 0.7, 0.7, 1.0)), slice(offset, offset + cnt)))
            offset += cnt
    except (OSError, ValueError, ET.ParseError) as e:
        raise ValueError(f"{path.name}：DAE 读不了或不是 Furdf 写的格式（{e}）") from e
    return groups


def dae_triangles(path: Path) -> tuple[list[Vec], list[tuple[int, int, int]]]:
    """DaeWriter 写出的 DAE 的顶点（米）和三角形（顶点序号）；索引文本是（顶点, 法向）成对的，只取顶点。"""
    pos, _nrm, idx, _col, unit = dae_text_arrays(Path(path))
    try:
        f = [float(x) * unit for x in pos.split()]
        pairs = [int(x) for x in idx.split()]
    except ValueError as e:
        raise ValueError(f"{Path(path).name}：DAE 里的数字读不了（{e}）") from e
    verts = [(f[i], f[i + 1], f[i + 2]) for i in range(0, len(f) - 2, 3)]
    vi = pairs[0::2]
    return verts, [(vi[i], vi[i + 1], vi[i + 2]) for i in range(0, len(vi) - 2, 3)]


_I4 = ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def _mul(a, b):
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)) for i in range(4))


def _nums(el, n: int) -> list[float]:
    v = [float(x) for x in (el.text or "").split()]
    if len(v) != n:
        raise _Bad(f"<{_local(el.tag)}> 应有 {n} 个数，实际 {len(v)} 个")
    return v


def _local(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def _node_matrix(node) -> tuple:
    m = _I4
    for el in node:
        name = _local(el.tag)
        if name == "matrix":
            v = _nums(el, 16)
            t = tuple(tuple(v[4 * i:4 * i + 4]) for i in range(4))
        elif name == "translate":
            x, y, z = _nums(el, 3)
            t = ((1.0, 0.0, 0.0, x), (0.0, 1.0, 0.0, y), (0.0, 0.0, 1.0, z), (0.0, 0.0, 0.0, 1.0))
        elif name == "scale":
            x, y, z = _nums(el, 3)
            t = ((x, 0.0, 0.0, 0.0), (0.0, y, 0.0, 0.0), (0.0, 0.0, z, 0.0), (0.0, 0.0, 0.0, 1.0))
        elif name == "rotate":
            x, y, z, deg = _nums(el, 4)
            n = math.sqrt(x * x + y * y + z * z)
            if n == 0:
                raise _Bad("<rotate> 的轴是零向量")
            x, y, z = x / n, y / n, z / n
            c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
            u = 1 - c
            t = ((c + x * x * u, x * y * u - z * s, x * z * u + y * s, 0.0),
                 (y * x * u + z * s, c + y * y * u, y * z * u - x * s, 0.0),
                 (z * x * u - y * s, z * y * u + x * s, c + z * z * u, 0.0),
                 (0.0, 0.0, 0.0, 1.0))
        elif name in ("lookat", "skew"):
            raise _Bad(f"不支持的变换 <{name}>")
        else:
            continue
        m = _mul(m, t)
    return m


def _geometry_points(geo, ns: str) -> list[Vec]:
    mesh = geo.find(ns + "mesh")
    if mesh is None:
        raise _Bad(f"geometry {geo.get('id')} 没有 <mesh>")
    src_id = None
    for vt in mesh.findall(ns + "vertices"):
        for inp in vt.findall(ns + "input"):
            if inp.get("semantic") == "POSITION":
                src_id = (inp.get("source") or "")[1:]
    if src_id is None:
        raise _Bad(f"geometry {geo.get('id')} 找不到 POSITION")
    for src in mesh.findall(ns + "source"):
        if src.get("id") == src_id:
            fa = src.find(ns + "float_array")
            if fa is None:
                break
            v = [float(x) for x in (fa.text or "").split()]
            cnt = fa.get("count")
            if len(v) % 3 or (cnt is not None and int(cnt) != len(v)):
                raise _Bad(f"geometry {geo.get('id')} 的顶点数据个数不对")
            return [(v[i], v[i + 1], v[i + 2]) for i in range(0, len(v), 3)]
    raise _Bad(f"geometry {geo.get('id')} 找不到顶点数据 {src_id}")


def _scene_instances(root: ET.Element, ns: str, *, require_scene: bool) -> list[tuple[ET.Element, tuple, ET.Element | None]]:
    geos = {g.get("id"): g for g in root.iter(ns + "geometry")}
    scenes = root.findall(f"{ns}library_visual_scenes/{ns}visual_scene")
    ivs = root.find(f"{ns}scene/{ns}instance_visual_scene")
    if ivs is not None:
        scenes = [x for x in scenes if x.get("id") == (ivs.get("url") or "")[1:]]
    if not scenes:
        if require_scene:
            raise _Bad("找不到 visual_scene")
        return [(g, _I4, None) for g in root.iter(ns + "geometry")]
    out: list[tuple[ET.Element, tuple, ET.Element | None]] = []

    def walk(parent: ET.Element, m: tuple) -> None:
        for el in parent:
            name = _local(el.tag)
            if name == "node":
                walk(el, _mul(m, _node_matrix(el)))
            elif name == "instance_geometry":
                url = el.get("url") or ""
                if not url.startswith("#"):
                    raise _Bad(f"外部引用 {url} 不支持")
                if url[1:] not in geos:
                    raise _Bad(f"找不到 geometry {url[1:]}")
                out.append((geos[url[1:]], m, el))
            elif name in ("instance_node", "instance_controller"):
                raise _Bad(f"不支持 <{name}>")

    walk(scenes[0], _I4)
    return out


def _read_dae_positions(path: Path) -> list[Vec]:
    root = ET.parse(path).getroot()
    ns = root.tag[:root.tag.index("}") + 1] if root.tag.startswith("{") else ""
    asset = root.find(ns + "asset")
    unit = asset.find(ns + "unit") if asset is not None else None
    meter = float(unit.get("meter")) if unit is not None and unit.get("meter") else 1.0
    up = asset.find(ns + "up_axis") if asset is not None else None
    up_axis = (up.text or "").strip() if up is not None else "Y_UP"
    if up_axis != "Z_UP":
        raise _Bad(f"朝上轴是 {up_axis}，只支持 Z_UP")
    s = meter * 1000.0
    return [tuple(s * (m[i][0] * x + m[i][1] * y + m[i][2] * z + m[i][3]) for i in range(3))  # type: ignore[misc]
            for geo, m, _el in _scene_instances(root, ns, require_scene=True) for x, y, z in _geometry_points(geo, ns)]


def read_dae_positions(path: Path) -> list[Vec]:
    """DAE 里所有被场景引用的顶点，单位 mm；写法不支持时抛带文件名的 ValueError。"""
    try:
        return _read_dae_positions(Path(path))
    except _Bad as e:
        raise ValueError(f"{path.name}：{e}") from e
    except (ValueError, ET.ParseError, IndexError, KeyError, AttributeError, TypeError, OSError) as e:
        raise ValueError(f"{path.name}：DAE 读不了（{e}）") from e


# ---------- 多材质 DAE → OBJ + MTL ----------
Rgba = tuple[float, float, float, float]
TriVN = tuple[tuple[int, int], tuple[int, int], tuple[int, int]]
_DEFAULT_RGBA: Rgba = (0.75, 0.75, 0.75, 1.0)


def _c0(x: float) -> float:
    return 0.0 if x == 0.0 else float(x)


def _cvec(v: Vec) -> Vec:
    return (0.0 if v[0] == 0.0 else float(v[0]), 0.0 if v[1] == 0.0 else float(v[1]), 0.0 if v[2] == 0.0 else float(v[2]))


def _nvec(v: Vec) -> Vec | None:
    ln = math.hypot(v[0], v[1], v[2])
    return None if ln <= 1e-30 else _cvec(v if abs(ln - 1.0) <= 1e-6 else (v[0] / ln, v[1] / ln, v[2] / ln))


def _fnorm(a: Vec, b: Vec, c: Vec) -> Vec:
    ux, uy, uz, vx, vy, vz = b[0] - a[0], b[1] - a[1], b[2] - a[2], c[0] - a[0], c[1] - a[1], c[2] - a[2]
    return _nvec((uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx)) or (0.0, 0.0, 1.0)


def _mat3_inv_t(m: tuple) -> tuple[tuple[tuple[float, float, float], ...], bool]:
    (a00, a01, a02), (a10, a11, a12), (a20, a21, a22) = m[0][:3], m[1][:3], m[2][:3]
    cs = ((a11 * a22 - a12 * a21, -(a10 * a22 - a12 * a20), a10 * a21 - a11 * a20),
          (-(a01 * a22 - a02 * a21), a00 * a22 - a02 * a20, -(a00 * a21 - a01 * a20)),
          (a01 * a12 - a02 * a11, -(a00 * a12 - a02 * a10), a00 * a11 - a01 * a10))
    det = a00 * cs[0][0] + a01 * cs[0][1] + a02 * cs[0][2]
    if abs(det) <= 1e-30:
        raise _Bad("变换矩阵奇异")
    return tuple(tuple(x / det for x in row) for row in cs), det < 0.0


def _parse_geo_prims(geo: ET.Element, ns: str) -> tuple[dict[str, list[Vec]], list[tuple[str, str, str | None, list[TriVN]]]]:
    mesh = geo.find(ns + "mesh")
    if mesh is None:
        raise _Bad(f"geometry {geo.get('id')} 没有 <mesh>")
    sources: dict[str, list[Vec]] = {}
    for src in mesh.findall(ns + "source"):
        sid, fa, acc = src.get("id"), src.find(ns + "float_array"), src.find(f"{ns}technique_common/{ns}accessor")
        st = int(acc.get("stride", "3")) if acc is not None else 3
        if sid and fa is not None:
            raw = [float(x) for x in (fa.text or "").split()]
            if fa.get("count") is not None and int(fa.get("count") or "0") != len(raw):
                raise _Bad(f"source {sid} 长度不一致")
            if st >= 3:
                sources[sid] = [(raw[i], raw[i + 1], raw[i + 2]) for i in range(0, len(raw) - st + 1, st)]
    vtx_map = {vt.get("id") or "": {i.get("semantic") or "": (i.get("source") or "")[1:] for i in vt.findall(ns + "input")
               if (i.get("source") or "").startswith("#")} for vt in mesh.findall(ns + "vertices") if vt.get("id")}
    prims: list[tuple[str, str, str | None, list[TriVN]]] = []
    for prim in mesh:
        ptag, inputs, rc = _local(prim.tag), prim.findall(ns + "input"), prim.get("count")
        if ptag not in ("triangles", "polylist", "polygons") or rc == "0":
            continue
        if not inputs:
            raise _Bad(f"<{ptag}> 缺少 <input>")
        stride, pos_sid, nrm_sid, pos_off, nrm_off = max(int(i.get("offset", "0")) for i in inputs) + 1, None, None, 0, 0
        for inp in inputs:
            sem, ref, off = inp.get("semantic"), inp.get("source") or "", int(inp.get("offset", "0"))
            vd = vtx_map.get(ref[1:], {}) if ref.startswith("#") and sem == "VERTEX" else {}
            if ref.startswith("#") and (sem == "POSITION" or "POSITION" in vd):
                pos_sid, pos_off = (vd["POSITION"] if sem == "VERTEX" else ref[1:]), off
            if ref.startswith("#") and (sem == "NORMAL" or ("NORMAL" in vd and nrm_sid is None)):
                nrm_sid, nrm_off = (vd["NORMAL"] if sem == "VERTEX" else ref[1:]), off
        if pos_sid not in sources or (nrm_sid is not None and nrm_sid not in sources):
            raise _Bad(f"<{ptag}> 数据源缺失")
        if ptag in ("triangles", "polylist"):
            p_el, vc_el = prim.find(ns + "p"), prim.find(ns + "vcount")
            if p_el is None or (ptag == "polylist" and vc_el is None):
                raise _Bad(f"<{ptag}> 缺少索引")
            toks = [int(x) for x in (p_el.text or "").split()]
            vcs = [int(x) for x in (vc_el.text or "").split()] if ptag == "polylist" and vc_el is not None else [3] * (len(toks) // (3 * stride))
            if sum(vcs) * stride != len(toks) or (rc is not None and int(rc) != len(vcs)):
                raise _Bad(f"<{ptag}> 索引数量不匹配")
        else:
            pts = [[int(x) for x in (p.text or "").split()] for p in prim.findall(ns + "p")]
            if any(len(pt) % stride for pt in pts):
                raise _Bad("<polygons> 面索引不对")
            vcs, toks = [len(pt) // stride for pt in pts], [x for pt in pts for x in pt]
        rtris, cur = [], 0
        for vc in vcs:
            if vc < 3:
                raise _Bad(f"<{ptag}> 面顶点数少于 3")
            cs = [(toks[cur + j * stride + pos_off], toks[cur + j * stride + nrm_off] if nrm_sid is not None else -1) for j in range(vc)]
            rtris.extend((cs[0], cs[k], cs[k + 1]) for k in range(1, vc - 1))
            cur += vc * stride
        prims.append((prim.get("material") or "", pos_sid, nrm_sid, rtris))
    return sources, prims


def dae_colored_meshes(path: Path) -> tuple[list[Vec], list[Vec], list[tuple[Rgba, list[TriVN]]]]:
    """读出 COLLADA .dae 的米制顶点、法向（缺法向时按面补算）和按材质颜色分组的三角形 [(rgba, tris), ...]。"""
    path = Path(path)
    try:
        root = ET.parse(path).getroot()
        ns = root.tag[:root.tag.index("}") + 1] if root.tag.startswith("{") else ""
        unit_el = root.find(f"{ns}asset/{ns}unit")
        meter = float(unit_el.get("meter")) if unit_el is not None and unit_el.get("meter") else 1.0
        if not math.isfinite(meter) or meter <= 0.0:
            raise _Bad("unit meter 必须是正有限数")
        mat_col, global_syms = _dae_colors(root, ns, allow_rgb=True)
        cache: dict[int, tuple[dict[str, list[Vec]], list[tuple[str, str, str | None, list[TriVN]]]]] = {}
        verts, norms, order = [], [], []
        by_rgba: dict[Rgba, list[TriVN]] = {}
        for geo, m, el in _scene_instances(root, ns, require_scene=False):
            syms = {**global_syms, **{im.get("symbol") or "": mat_col[(im.get("target") or "")[1:]]
                    for im in (el.iter(ns + "instance_material") if el is not None else ())
                    if im.get("symbol") and (im.get("target") or "").startswith("#") and (im.get("target") or "")[1:] in mat_col}}
            sources, prims = cache.setdefault(id(geo), _parse_geo_prims(geo, ns))
            inv_t, mirrored = _mat3_inv_t(m)
            poff, noff = {}, {}
            for _s, psid, nsid, _rt in prims:
                if psid not in poff:
                    poff[psid] = len(verts)
                    verts.extend(tuple(_c0(meter * (m[i][0] * x + m[i][1] * y + m[i][2] * z + m[i][3])) for i in range(3)) for x, y, z in sources[psid])
                if nsid is not None and nsid not in noff:
                    noff[nsid] = len(norms)
                    norms.extend(_nvec(tuple(inv_t[i][0] * x + inv_t[i][1] * y + inv_t[i][2] * z for i in range(3))) or (0.0, 0.0, 0.0) for x, y, z in sources[nsid])
            for sym, psid, nsid, rtris in prims:
                if not rtris:
                    continue
                rgba = tuple(_c0(c) for c in syms.get(sym, _DEFAULT_RGBA))
                if rgba not in by_rgba:
                    order.append(rgba)
                    by_rgba[rgba] = []
                dest, po, plen, (no, nlen) = by_rgba[rgba], poff[psid], len(sources[psid]), ((noff[nsid], len(sources[nsid])) if nsid is not None else (-1, 0))
                for c0, c1, c2 in rtris:
                    (v0, n0), (v1, n1), (v2, n2) = (c0, c2, c1) if mirrored else (c0, c1, c2)
                    if not (0 <= v0 < plen and 0 <= v1 < plen and 0 <= v2 < plen) or (nsid is not None and not (0 <= n0 < nlen and 0 <= n1 < nlen and 0 <= n2 < nlen)):
                        raise _Bad("顶点或法向索引越界")
                    gv0, gv1, gv2 = po + v0, po + v1, po + v2
                    gn0, gn1, gn2 = (-1, -1, -1) if nsid is None else (no + n0, no + n1, no + n2)
                    if nsid is None or (0.0, 0.0, 0.0) in (norms[gn0], norms[gn1], norms[gn2]):
                        norms.append(_fnorm(verts[gv0], verts[gv1], verts[gv2]))
                        fni = len(norms) - 1
                        gn0, gn1, gn2 = (fni if nsid is None or norms[g] == (0.0, 0.0, 0.0) else g for g in (gn0, gn1, gn2))
                    dest.append(((gv0, gn0), (gv1, gn1), (gv2, gn2)))
        groups = [(rgba, by_rgba[rgba]) for rgba in order if by_rgba[rgba]]
        if not groups:
            raise _Bad("找不到三角形网格")
        return verts, norms, groups  # type: ignore[return-value]
    except _Bad as e:
        raise ValueError(f"{path.name}：{e}") from e
    except (OSError, ValueError, ET.ParseError, IndexError, KeyError, TypeError) as e:
        raise ValueError(f"{path.name}：DAE 读不了（{e}）") from e


read_dae_colored = dae_colored_meshes


def write_colored_obj(obj_path: Path, verts: Sequence[Vec], norms: Sequence[Vec],
                      groups: Sequence[tuple[Rgba, Iterable]], *, mtl_path: Path | None = None) -> int:
    """写带同目录 .mtl 材质与法向的 Wavefront .obj（mtllib 只写裸文件名）；返回三角形总数。"""
    obj_path, mtl = Path(obj_path), (Path(obj_path).with_suffix(".mtl") if mtl_path is None else Path(mtl_path))
    v_list, n_list, blocks, total, v_map, n_map = [], [], [], 0, {}, {}
    for rgba, raw_tris in groups:
        col = tuple(_c0(float(c)) for c in rgba)
        if len(col) != 4 or not all(math.isfinite(c) for c in col):
            raise ValueError("rgba 必须是 4 个有限数字")
        faces = []
        for tri in raw_tris:
            t = tuple(tri)
            if len(t) != 3:
                raise ValueError("三角形必须有 3 个顶点")
            v_ids, n_ids = ((int(t[0]), int(t[1]), int(t[2])), (-1, -1, -1)) if isinstance(t[0], int) else ((int(t[0][0]), int(t[1][0]), int(t[2][0])), (int(t[0][1]), int(t[1][1]), int(t[2][1])))
            pts = (verts[v_ids[0]], verts[v_ids[1]], verts[v_ids[2]])
            ovs = [v_map[cp] if (cp := _cvec(p)) in v_map else (v_list.append(cp) or v_map.setdefault(cp, len(v_list))) for p in pts]
            fn: Vec | None = None
            ons = [n_map[nv] if (nv := ((_nvec(norms[ni]) if 0 <= ni < len(norms) else None) or fn or (fn := _fnorm(pts[0], pts[1], pts[2])))) in n_map
                   else (n_list.append(nv) or n_map.setdefault(nv, len(n_list))) for ni in n_ids]
            faces.append((ovs[0], ons[0], ovs[1], ons[1], ovs[2], ons[2]))
        if faces:
            blocks.append((col, faces))
            total += len(faces)
    obj_path.parent.mkdir(parents=True, exist_ok=True)
    mtl.parent.mkdir(parents=True, exist_ok=True)
    with open(mtl, "w", encoding="utf-8", newline="\n") as fh:
        fh.write("\n".join(f"newmtl mat_{i}\nKa 0.1 0.1 0.1\nKd {r:.6g} {g:.6g} {b:.6g}\nKs 0.15 0.15 0.15\nNs 32.0\nd {a:.6g}\nillum 2\n"
                           for i, ((r, g, b, a), _f) in enumerate(blocks)))
    with open(obj_path, "w", encoding="utf-8", newline="\n") as fh:
        fh.write(f"mtllib {mtl.name}\n")
        fh.writelines("v %.9g %.9g %.9g\n" % v for v in v_list)
        fh.writelines("vn %.9g %.9g %.9g\n" % n for n in n_list)
        for i, (_c, faces) in enumerate(blocks):
            fh.write(f"usemtl mat_{i}\n")
            fh.writelines(f"f {a}//{na} {b}//{nb} {c}//{nc}\n" for a, na, b, nb, c, nc in faces)
    return total


def dae_to_colored_obj(dae_path: Path, obj_path: Path | None = None) -> tuple[Path, Path, int]:
    """把 COLLADA .dae 转成带同目录 .mtl 的多材质 Wavefront .obj；返回 (obj_path, mtl_path, tri_count)。"""
    out_obj = Path(dae_path).with_suffix(".obj") if obj_path is None else Path(obj_path)
    out_mtl = out_obj.with_suffix(".mtl")
    return out_obj, out_mtl, write_colored_obj(out_obj, *dae_colored_meshes(Path(dae_path)), mtl_path=out_mtl)


def read_obj_materials(obj_path: Path) -> tuple[list[Vec], list[Vec], list[tuple[Rgba, list[TriVN]]]]:
    """读回 Wavefront .obj（及其同目录裸名 .mtl）的顶点、法向和按材质分组的三角形 [(rgba, tris), ...]。"""
    obj_path = Path(obj_path)
    try:
        verts, norms, groups, mtl_col, cur_rgba, cur_tris = [], [], [], {}, _DEFAULT_RGBA, None
        for raw in obj_path.read_text(encoding="utf-8").splitlines():
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            tok = line.split()
            if tok[0] == "mtllib":
                mtl_name = line.split(None, 1)[1].strip() if len(tok) >= 2 else ""
                if not mtl_name or "/" in mtl_name or "\\" in mtl_name:
                    raise ValueError(f"mtllib 必须是裸文件名：{mtl_name!r}")
                cur_m, rm = None, {}
                for mraw in (obj_path.parent / mtl_name).read_text(encoding="utf-8").splitlines():
                    ml = mraw.strip()
                    mt = ml.split() if ml and not ml.startswith("#") else []
                    if len(mt) >= 2 and mt[0] == "newmtl":
                        cur_m = ml.split(None, 1)[1].strip()
                        rm[cur_m] = [0.75, 0.75, 0.75, 1.0]
                    elif cur_m is not None and mt[0:1] == ["Kd"] and len(mt) >= 4:
                        rm[cur_m][:3] = [float(mt[1]), float(mt[2]), float(mt[3])]
                    elif cur_m is not None and mt[0:1] in (["d"], ["Tr"]) and len(mt) >= 2:
                        rm[cur_m][3] = float(mt[1]) if mt[0] == "d" else 1.0 - float(mt[1])
                mtl_col.update({k: (v[0], v[1], v[2], v[3]) for k, v in rm.items()})
            elif tok[0] == "v" and len(tok) >= 4:
                verts.append((float(tok[1]), float(tok[2]), float(tok[3])))
            elif tok[0] == "vn" and len(tok) >= 4:
                norms.append((float(tok[1]), float(tok[2]), float(tok[3])))
            elif tok[0] == "usemtl" and len(tok) >= 2:
                cur_rgba, cur_tris = mtl_col.get(line.split(None, 1)[1].strip(), _DEFAULT_RGBA), []
                groups.append((cur_rgba, cur_tris))
            elif tok[0] == "f":
                cs = []
                for ctok in tok[1:]:
                    ps = ctok.split("/")
                    vr, nr = int(ps[0]), (int(ps[2]) if len(ps) >= 3 and ps[2] else 0)
                    vi, ni = (vr - 1 if vr > 0 else len(verts) + vr), (-1 if nr == 0 else (nr - 1 if nr > 0 else len(norms) + nr))
                    if not (0 <= vi < len(verts)) or (ni != -1 and not (0 <= ni < len(norms))):
                        raise ValueError("OBJ 索引越界")
                    cs.append((vi, ni))
                if len(cs) < 3:
                    raise ValueError("OBJ 面顶点数少于 3")
                if cur_tris is None:
                    cur_tris = []
                    groups.append((cur_rgba, cur_tris))
                cur_tris.extend((cs[0], cs[k], cs[k + 1]) for k in range(1, len(cs) - 1))
        return verts, norms, [(rgba, ts) for rgba, ts in groups if ts]
    except (OSError, ValueError) as e:
        raise ValueError(f"{obj_path.name}：OBJ 读不了（{e}）") from e

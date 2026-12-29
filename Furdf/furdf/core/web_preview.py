"""网页预览：把模型、显示网格、碰撞体、关节和姿态打成一个自带一切的 <robot>_preview.html，双击就能在浏览器里转着看。只用标准库。

离线、file:// 双击可用：页面不引用任何外部文件或网址，也不用网络请求（浏览器在 file:// 下会拦）。样式、着色器、JS 查看器和机器人数据全在这一个文件里。
网格用紧包围盒 Uint16 顶点、Int8 单位法向（4 字节对齐）和 Uint16/Uint32 三角形序号二进制打包并按 SHA1 去重，zlib 压缩（level 6）、base64 编码嵌进页面；
页面里优先用浏览器自带的 DecompressionStream("deflate")（Web Streams 里的 "deflate" 就是 zlib 格式）解压，没有或失败时用页面里的纯 JS inflate。
坐标：全部在根 link 坐标系里，长度米、角度弧度（和 URDF 一样）；正运动学和 URDF 相同：T_父 · 平移(xyz) · Rz(yaw)·Ry(pitch)·Rx(roll) · 关节运动(axis, q)。
"""
from array import array
import base64
import hashlib
import math
import os
import re
import struct
import sys
import zlib
from pathlib import Path

import furdf

from . import meshfmt, meshplan, mjcf, tree, web_preview_js, web_preview_tpl
from .model import LinkModel, RobotModel
from .vec import Frame, length, norm

MM = 0.001
FORMAT = "furdf.preview"
FORMAT_VERSION = 1
ROT = ("revolute", "continuous")
DEFAULT_SITE_RADIUS_MM = 5.0
MAX_PART_LABELS = 24
MAX_PREVIEW_TRIS_TOTAL = 180_000
MAX_PREVIEW_TRIS_PER_LINK = 35_000
_LE = sys.byteorder == "little"
_U32_CODE = "I" if array("I").itemsize == 4 else "L"
_RE_FX = re.compile(r'<effect\s+id="([^"]+)"[^>]*>.*?<diffuse>\s*<color>([^<]+)</color>\s*</diffuse>.*?</effect>', re.S)
_RE_MAT = re.compile(r'<material\s+id="([^"]+)"[^>]*>\s*<instance_effect\s+url="#([^"]+)"\s*/>\s*</material>', re.S)
_RE_IMAT = re.compile(r'<instance_material\s+[^>]*symbol="([^"]+)"[^>]*target="#([^"]+)"', re.S)
_RE_TRIS = re.compile(r"<triangles\b([^>]*)>(.*?)</triangles>", re.S)


class _Blob:
    """所有网格数据拼成的一块二进制；每段按 4 字节补齐并按 SHA1 去重，页面里可以直接按偏移量建 TypedArray。"""

    def __init__(self) -> None:
        self._parts: list[bytes] = []
        self._seen: dict[tuple[int, bytes], int] = {}
        self.size = 0

    def _put(self, data: bytes, count: int) -> list[int]:
        rem = len(data) & 3
        if rem:
            data = data + (b"\x00" * (4 - rem))
        key = (len(data), hashlib.sha1(data).digest())
        off = self._seen.get(key)
        if off is None:
            off = self.size
            self._seen[key] = off
            self._parts.append(data)
            self.size += len(data)
        return [off, count]  # [字节偏移, 元素个数]

    def f32(self, values) -> list[int]:
        values = list(values)
        return self._put(struct.pack(f"<{len(values)}f", *values), len(values))

    def u32(self, values) -> list[int]:
        arr = array(_U32_CODE, values)
        if not _LE:
            arr.byteswap()
        return self._put(arr.tobytes(), len(arr))

    def u16(self, values) -> list[int]:
        arr = array("H", values)
        if not _LE:
            arr.byteswap()
        return self._put(arr.tobytes(), len(arr))

    def pos_u16(self, coords: list[float]) -> tuple[list[int], list[float], list[float]]:
        xs, ys, zs = coords[0::3], coords[1::3], coords[2::3]
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        min_z, max_z = min(zs), max(zs)
        mn0, mn1, mn2 = _r(min_x, 9), _r(min_y, 9), _r(min_z, 9)
        spx, spy, spz = _r(max_x - mn0, 9), _r(max_y - mn1, 9), _r(max_z - mn2, 9)
        sc0 = float(f"{spx / 65535.0:.10g}") if spx > 1e-15 else 0.0
        sc1 = float(f"{spy / 65535.0:.10g}") if spy > 1e-15 else 0.0
        sc2 = float(f"{spz / 65535.0:.10g}") if spz > 1e-15 else 0.0
        n3 = len(coords)
        q = [0] * n3
        if spx > 1e-15:
            ix = 65535.0 / spx
            q[0::3] = [0 if v <= mn0 else (65535 if v >= max_x else int(round(v - mn0, 9) * ix + 0.5)) for v in xs]
        if spy > 1e-15:
            iy = 65535.0 / spy
            q[1::3] = [0 if v <= mn1 else (65535 if v >= max_y else int(round(v - mn1, 9) * iy + 0.5)) for v in ys]
        if spz > 1e-15:
            iz = 65535.0 / spz
            q[2::3] = [0 if v <= mn2 else (65535 if v >= max_z else int(round(v - mn2, 9) * iz + 0.5)) for v in zs]
        arr = array("H", q)
        if not _LE:
            arr.byteswap()
        return self._put(arr.tobytes(), n3), [mn0, mn1, mn2], [sc0, sc1, sc2]

    def nrm_i8(self, norms: list[float]) -> list[int]:
        q = [-127 if v <= -1.0 else (127 if v >= 1.0 else (int(v * 127.0 + 0.5) if v >= 0.0 else int(v * 127.0 - 0.5))) for v in norms]
        arr = array("b", q)
        return self._put(arr.tobytes(), len(arr))

    def idx_auto(self, indices: list[int], n_verts: int) -> tuple[list[int], str]:
        if n_verts <= 65535:
            return self.u16(indices), "u16"
        return self.u32(indices), "u32"

    def raw(self) -> bytes:
        return b"".join(self._parts)


def _r(v: float, nd: int = 9) -> float:
    v = round(float(v), nd)
    return 0.0 if v == 0 else v  # 不写负零


def _vec(v, k: float = 1.0, nd: int = 9) -> list[float]:
    return [_r(c * k, nd) for c in v]


def _is_rot(type_: str) -> bool:
    return type_ in ROT


def _face_normal(ax: float, ay: float, az: float, bx: float, by: float, bz: float,
                 cx: float, cy: float, cz: float) -> tuple[float, float, float]:
    ux, uy, uz = bx - ax, by - ay, bz - az
    vx, vy, vz = cx - ax, cy - ay, cz - az
    nx, ny, nz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
    ln = math.sqrt(nx * nx + ny * ny + nz * nz)
    return (nx / ln, ny / ln, nz / ln) if ln > 1e-20 else (0.0, 0.0, 1.0)


def _read_dae_raw(path: Path) -> tuple[list[float], list[float], list[int], list[tuple[tuple[float, float, float, float], int, int]]]:
    """一次读取 DAE 原始数组与材质分段：(raw_p_m, raw_n, pairs, [(rgba, 起始三角形, 三角形数)])。"""
    path = Path(path)
    try:
        t = path.read_text(encoding="utf-8")
        i_pos = t.index('<float_array id="mesh-pos-a"')
        a_pos = t.index(">", i_pos) + 1
        pos_str = t[a_pos:t.index("</", a_pos)]
        i_nrm = t.index('<float_array id="mesh-nrm-a"')
        a_nrm = t.index(">", i_nrm) + 1
        nrm_str = t[a_nrm:t.index("</", a_nrm)]
        um = re.search(r'<unit[^>]*meter="([^"]+)"', t[:i_pos])
        unit = float(um.group(1)) if um else 1.0
        cm = re.search(r"<diffuse><color>([^<]+)</color>", t[:i_pos])
        first = tuple(float(x) for x in cm.group(1).split()) if cm else (0.7, 0.7, 0.7, 1.0)
        if len(first) != 4:
            raise ValueError("颜色不是四个数")
    except (OSError, ValueError) as e:
        raise ValueError(f"{path.name}：DAE 读不了或不是 Furdf 写的格式（{e}）") from e

    try:
        raw_p = list(map(float, pos_str.split())) if unit == 1.0 else [x * unit for x in map(float, pos_str.split())]
        raw_n = list(map(float, nrm_str.split()))
    except ValueError as e:
        raise ValueError(f"{path.name}：DAE 里的数字读不了（{e}）") from e

    head = t[:i_pos]
    tail_idx = t.find("</source>", a_nrm)
    tri_zone = t[tail_idx if tail_idx >= 0 else a_nrm:]
    fx_colors: dict[str, tuple[float, float, float, float]] = {}
    for fid, col_txt in _RE_FX.findall(head):
        vals = tuple(float(x) for x in col_txt.split())
        if len(vals) == 4:
            fx_colors[fid] = vals  # type: ignore[assignment]
    mat_colors = {mid: fx_colors[fx] for mid, fx in _RE_MAT.findall(head) if fx in fx_colors}
    sym_colors = dict(mat_colors)
    for sym, tgt in _RE_IMAT.findall(tri_zone):
        if tgt in mat_colors:
            sym_colors[sym] = mat_colors[tgt]

    pairs: list[int] = []
    groups: list[tuple[tuple[float, float, float, float], int, int]] = []
    tri_blocks = _RE_TRIS.findall(tri_zone)
    fast_ok = bool(tri_blocks)
    offset = 0
    if fast_ok:
        for attrs, body in tri_blocks:
            offs = [int(x) for x in re.findall(r'offset="(\d+)"', body)]
            if (max(offs, default=0) + 1) != 2:
                fast_ok = False
                break
            pm = re.search(r"<p>([^<]*)</p>", body)
            if pm is None:
                fast_ok = False
                break
            try:
                blk = list(map(int, pm.group(1).split()))
            except ValueError as e:
                raise ValueError(f"{path.name}：DAE 里的数字读不了（{e}）") from e
            if len(blk) % 6:
                raise ValueError(f"{path.name}：DAE 的顶点、法向或三角形数据长度不对")
            cnt = len(blk) // 6
            cm_cnt = re.search(r'count="(\d+)"', attrs)
            if cm_cnt is not None and int(cm_cnt.group(1)) != cnt:
                fast_ok = False
                break
            sm = re.search(r'material="([^"]+)"', attrs)
            rgba = sym_colors.get(sm.group(1) if sm else "", first)
            pairs.extend(blk)
            groups.append((tuple(float(c) for c in rgba), offset, cnt))  # type: ignore[arg-type]
            offset += cnt

    if not fast_ok:
        _pos, _nrm, idx_str, first_fb, _unit = meshfmt.dae_text_arrays(path)
        pairs = list(map(int, idx_str.split()))
        try:
            groups = [(tuple(float(c) for c in rgba), sl.start, sl.stop - sl.start) for rgba, sl in meshfmt.dae_material_groups(path)]  # type: ignore[misc]
        except ValueError:
            groups = []
        first = first_fb

    np_in, nn_in = len(raw_p) // 3, len(raw_n) // 3
    if len(raw_p) % 3 or len(raw_n) % 3 or len(pairs) % 6 or np_in == 0 or nn_in == 0:
        raise ValueError(f"{path.name}：DAE 的顶点、法向或三角形数据长度不对")
    nt = len(pairs) // 6
    v_idx, n_idx = pairs[0::2], pairs[1::2]
    if (v_idx and (min(v_idx) < 0 or max(v_idx) >= np_in)) or (n_idx and (min(n_idx) < 0 or max(n_idx) >= nn_in)):
        raise ValueError(f"{path.name}：DAE 的顶点或法向序号越界")
    if sum(n for _, _, n in groups) != nt:
        groups = [(tuple(float(c) for c in first), 0, nt)]  # type: ignore[list-item]
    return raw_p, raw_n, pairs, groups


def _build_full_visual(
    raw_p: list[float],
    raw_n: list[float],
    pairs: list[int],
    groups: list[tuple[tuple[float, float, float, float], int, int]],
) -> tuple[list[float], list[float], list[int], list[tuple[tuple[float, float, float, float], int, int]]]:
    """预算内的网格 100% 无损展开去重：(pos_out, nrm_out, tri_idx, groups)。"""
    nt = len(pairs) // 6
    nrm_canon: list[int] = []
    canon_vec: list[tuple[float, float, float]] = []
    canon_id: dict[tuple[int, int, int], int] = {}

    def canon_of(ux: float, uy: float, uz: float) -> int:
        qkey = (round(ux * 100000), round(uy * 100000), round(uz * 100000))
        cid = canon_id.get(qkey)
        if cid is None:
            cid = len(canon_vec)
            canon_id[qkey] = cid
            canon_vec.append((ux, uy, uz))
        return cid

    for k in range(0, len(raw_n), 3):
        nx, ny, nz = raw_n[k], raw_n[k + 1], raw_n[k + 2]
        ln = math.sqrt(nx * nx + ny * ny + nz * nz)
        nrm_canon.append(canon_of(nx / ln, ny / ln, nz / ln) if ln > 1e-12 else -1)

    seen: dict[tuple[int, int], int] = {}
    pos_out: list[float] = []
    nrm_out: list[float] = []
    tri_idx: list[int] = []
    for t in range(nt):
        base = t * 6
        v0, n0, v1, n1, v2, n2 = pairs[base], pairs[base + 1], pairs[base + 2], pairs[base + 3], pairs[base + 4], pairs[base + 5]
        p0, p1, p2 = v0 * 3, v1 * 3, v2 * 3
        fn = _face_normal(raw_p[p0], raw_p[p0 + 1], raw_p[p0 + 2],
                          raw_p[p1], raw_p[p1 + 1], raw_p[p1 + 2],
                          raw_p[p2], raw_p[p2 + 1], raw_p[p2 + 2])
        fn_cid: int | None = None
        for vi, ni in ((v0, n0), (v1, n1), (v2, n2)):
            cid = nrm_canon[ni]
            if cid >= 0:
                nu = canon_vec[cid]
                if (nu[0] * fn[0] + nu[1] * fn[1] + nu[2] * fn[2]) <= 0.05:
                    cid = -1
            if cid < 0:
                if fn_cid is None:
                    fn_cid = canon_of(fn[0], fn[1], fn[2])
                cid = fn_cid
            key = (vi, cid)
            out_i = seen.get(key)
            if out_i is None:
                out_i = len(pos_out) // 3
                seen[key] = out_i
                vp = vi * 3
                pos_out.extend((raw_p[vp], raw_p[vp + 1], raw_p[vp + 2]))
                nrm_out.extend(canon_vec[cid])
            tri_idx.append(out_i)
    return pos_out, nrm_out, tri_idx, groups


def _read_visual(path: Path) -> tuple[list[float], list[float], list[int], list[tuple[tuple[float, float, float, float], int, int]]]:
    """DaeWriter 写的 DAE → (去重后的顶点坐标平铺, 对应单位法向平铺, 三角形序号, [(rgba, 起始三角形, 三角形数)])。"""
    raw_p, raw_n, pairs, groups = _read_dae_raw(path)
    return _build_full_visual(raw_p, raw_n, pairs, groups)


def _allocate_link_budgets(counts: list[int], max_total: int = MAX_PREVIEW_TRIS_TOTAL, max_per_link: int = MAX_PREVIEW_TRIS_PER_LINK) -> list[int]:
    """为整机所有 link 分配预览三角形预算：未超预算的整机与小 link 100% 保持原面数；超预算时按比例压缩到 <= max_per_link 且总和 <= max_total。"""
    if sum(counts) <= max_total and all(c <= max_per_link for c in counts):
        return list(counts)
    capped = [min(c, max_per_link) for c in counts]
    if sum(capped) <= max_total:
        return capped
    targets = [0] * len(counts)
    active = [i for i, c in enumerate(counts) if c > 0]
    rem = max_total
    while active:
        fair = max(1, rem // len(active))
        small = [i for i in active if counts[i] <= fair and counts[i] <= max_per_link]
        if small:
            for i in small:
                targets[i] = counts[i]
                rem -= counts[i]
            small_set = set(small)
            active = [i for i in active if i not in small_set]
            continue
        sum_a = sum(counts[i] for i in active)
        over = [i for i in active if (rem * counts[i]) > (max_per_link * sum_a)]
        if over:
            for i in over:
                targets[i] = max_per_link
                rem -= max_per_link
            over_set = set(over)
            active = [i for i in active if i not in over_set]
            continue
        allocated = 0
        for idx, i in enumerate(active):
            if idx + 1 == len(active):
                share = max(1, min(max_per_link, counts[i], rem - allocated))
            else:
                share = max(1, min(max_per_link, counts[i], (rem * counts[i]) // sum_a))
            targets[i] = share
            allocated += share
        break
    return targets


def _simplify_visual_raw(
    raw_p: list[float],
    raw_n: list[float],
    pairs: list[int],
    groups: list[tuple[tuple[float, float, float, float], int, int]],
    target_tris: int,
) -> tuple[list[float], list[float], list[int], list[tuple[tuple[float, float, float, float], int, int]]]:
    """对超出预算的单个 link 做确定性分材质空间网格聚类简化：保留所有材质组 RGBA、外包围盒极值与折痕/曲面法向。"""
    nt = len(pairs) // 6
    if nt <= target_tris or target_tris <= 0:
        return _build_full_visual(raw_p, raw_n, pairs, groups)

    np_in = len(raw_p) // 3
    v0s, n0s = pairs[0::6], pairs[1::6]
    v1s, n1s = pairs[2::6], pairs[3::6]
    v2s, n2s = pairs[4::6], pairs[5::6]

    pt_map: dict[tuple[float, float, float], int] = {}
    u_xs: list[float] = []
    u_ys: list[float] = []
    u_zs: list[float] = []
    v_to_u = [0] * np_in
    for vi in range(np_in):
        b = vi * 3
        pt = (raw_p[b], raw_p[b + 1], raw_p[b + 2])
        ui = pt_map.get(pt)
        if ui is None:
            ui = len(u_xs)
            pt_map[pt] = ui
            u_xs.append(pt[0])
            u_ys.append(pt[1])
            u_zs.append(pt[2])
        v_to_u[vi] = ui

    nu = len(u_xs)
    u0 = [v_to_u[v] for v in v0s]
    u1 = [v_to_u[v] for v in v1s]
    u2 = [v_to_u[v] for v in v2s]
    min_x, max_x = min(u_xs), max(u_xs)
    min_y, max_y = min(u_ys), max(u_ys)
    min_z, max_z = min(u_zs), max(u_zs)
    dx, dy, dz = max_x - min_x, max_y - min_y, max_z - min_z
    diag = math.sqrt(dx * dx + dy * dy + dz * dz)
    if diag <= 1e-12:
        return _build_full_visual(raw_p, raw_n, pairs, groups)

    non_empty_groups = [(rgba, a, n) for rgba, a, n in groups if n > 0]
    step = max(1e-5, diag / max(24.0, math.sqrt(target_tris * 1.9)))
    prev_group_tris: list[list[tuple[int, int, int, int]]] | None = None
    prev_c_verts: list[tuple[float, float, float]] | None = None
    eps_x, eps_y, eps_z = max(1e-12, dx * 1e-9), max(1e-12, dy * 1e-9), max(1e-12, dz * 1e-9)
    lo_x, hi_x = min_x + eps_x, max_x - eps_x
    lo_y, hi_y = min_y + eps_y, max_y - eps_y
    lo_z, hi_z = min_z + eps_z, max_z - eps_z
    u_bx = [(1 if x <= lo_x else 0) | (2 if x >= hi_x else 0) for x in u_xs]
    u_by = [(1 if y <= lo_y else 0) | (2 if y >= hi_y else 0) for y in u_ys]
    u_bz = [(1 if z <= lo_z else 0) | (2 if z >= hi_z else 0) for z in u_zs]

    def cluster_at(cur_step: float) -> tuple[list[tuple[float, float, float]], list[list[tuple[int, int, int, int]]]]:
        inv = 1.0 / cur_step
        pack_int = int(max(dx, dy, dz) * inv) + 2 < (1 << 21)
        cell_map: dict[int | tuple[int, int, int], int] = {}
        cell_get = cell_map.get
        u_cell = [0] * nu
        sx_a: list[float] = []
        sy_a: list[float] = []
        sz_a: list[float] = []
        cnt_a: list[int] = []
        px_a: list[int] = []
        py_a: list[int] = []
        pz_a: list[int] = []
        if pack_int:
            for i, (x, y, z, bx, by, bz) in enumerate(zip(u_xs, u_ys, u_zs, u_bx, u_by, u_bz)):
                ckey = (int((x - min_x) * inv) << 42) | (int((y - min_y) * inv) << 21) | int((z - min_z) * inv)
                cid = cell_get(ckey)
                if cid is None:
                    cid = len(sx_a)
                    cell_map[ckey] = cid
                    sx_a.append(x); sy_a.append(y); sz_a.append(z); cnt_a.append(1)
                    px_a.append(bx); py_a.append(by); pz_a.append(bz)
                else:
                    sx_a[cid] += x; sy_a[cid] += y; sz_a[cid] += z; cnt_a[cid] += 1
                    px_a[cid] |= bx; py_a[cid] |= by; pz_a[cid] |= bz
                u_cell[i] = cid
        else:
            for i, (x, y, z, bx, by, bz) in enumerate(zip(u_xs, u_ys, u_zs, u_bx, u_by, u_bz)):
                ckey_t = (int((x - min_x) * inv), int((y - min_y) * inv), int((z - min_z) * inv))
                cid = cell_get(ckey_t)
                if cid is None:
                    cid = len(sx_a)
                    cell_map[ckey_t] = cid
                    sx_a.append(x); sy_a.append(y); sz_a.append(z); cnt_a.append(1)
                    px_a.append(bx); py_a.append(by); pz_a.append(bz)
                else:
                    sx_a[cid] += x; sy_a[cid] += y; sz_a[cid] += z; cnt_a[cid] += 1
                    px_a[cid] |= bx; py_a[cid] |= by; pz_a[cid] |= bz
                u_cell[i] = cid

        c_pts = [
            (
                min_x if bx == 1 else (max_x if bx == 2 else sx / cnt),
                min_y if by == 1 else (max_y if by == 2 else sy / cnt),
                min_z if bz == 1 else (max_z if bz == 2 else sz / cnt),
            )
            for sx, sy, sz, cnt, bx, by, bz in zip(sx_a, sy_a, sz_a, cnt_a, px_a, py_a, pz_a)
        ]

        nc = len(c_pts)
        pack_tri = nc < (1 << 21)
        g_kept: list[list[tuple[int, int, int, int]]] = []
        for _rgba, g_start, g_cnt in non_empty_groups:
            g_end = g_start + g_cnt
            kept: list[tuple[int, int, int, int]] = []
            kept_append = kept.append
            if pack_tri:
                seen_i: set[int] = set()
                seen_add_i = seen_i.add
                for t, (ia, ib, ic_u) in enumerate(zip(u0[g_start:g_end], u1[g_start:g_end], u2[g_start:g_end]), g_start):
                    ca, cb, cc = u_cell[ia], u_cell[ib], u_cell[ic_u]
                    if ca == cb or cb == cc or ca == cc:
                        continue
                    if ca < cb and ca < cc:
                        tkey_i = (ca << 42) | (cb << 21) | cc
                    elif cb < cc:
                        tkey_i = (cb << 42) | (cc << 21) | ca
                    else:
                        tkey_i = (cc << 42) | (ca << 21) | cb
                    if tkey_i not in seen_i:
                        seen_add_i(tkey_i)
                        kept_append((t, ca, cb, cc))
            else:
                seen_t: set[tuple[int, int, int]] = set()
                seen_add_t = seen_t.add
                for t, (ia, ib, ic_u) in enumerate(zip(u0[g_start:g_end], u1[g_start:g_end], u2[g_start:g_end]), g_start):
                    ca, cb, cc = u_cell[ia], u_cell[ib], u_cell[ic_u]
                    if ca == cb or cb == cc or ca == cc:
                        continue
                    tkey_t = (ca, cb, cc) if (ca < cb and ca < cc) else ((cb, cc, ca) if cb < cc else (cc, ca, cb))
                    if tkey_t not in seen_t:
                        seen_add_t(tkey_t)
                        kept_append((t, ca, cb, cc))
            g_kept.append(kept)
        return c_pts, g_kept

    c_verts, g_tris = cluster_at(step)
    tot = sum(len(k) for k in g_tris)
    if tot < int(target_tris * 0.42):
        finer_pts, finer_tris = cluster_at(step * 0.65)
        if sum(len(k) for k in finer_tris) <= target_tris:
            c_verts, g_tris = finer_pts, finer_tris
            tot = sum(len(k) for k in g_tris)

    for r in range(11):
        if tot <= target_tris:
            break
        prev_c_verts, prev_group_tris = c_verts, g_tris
        step *= 1.30 if r < 7 else 1.45
        c_verts, g_tris = cluster_at(step)
        # 若某个原本非空的小材质组在更粗网格下坍缩为空，用上一轮或原始小网格兜底，确保材质组绝不丢失
        for gi, (_rgba, g_start, g_cnt) in enumerate(non_empty_groups):
            if not g_tris[gi]:
                if prev_group_tris is not None and prev_group_tris[gi] and prev_c_verts is not None:
                    base_off = len(c_verts)
                    remap_prev: dict[int, int] = {}
                    rescued: list[tuple[int, int, int, int]] = []
                    for t_id, pa, pb, pc in prev_group_tris[gi]:
                        ra = remap_prev.setdefault(pa, base_off + len(remap_prev))
                        rb = remap_prev.setdefault(pb, base_off + len(remap_prev))
                        rc = remap_prev.setdefault(pc, base_off + len(remap_prev))
                        rescued.append((t_id, ra, rb, rc))
                    inv_prev = [0] * len(remap_prev)
                    for old_c, new_c in remap_prev.items():
                        inv_prev[new_c - base_off] = old_c
                    for old_c in inv_prev:
                        c_verts.append(prev_c_verts[old_c])
                    g_tris[gi] = rescued
        tot = sum(len(k) for k in g_tris)

    # 对极端细小而在首轮就坍缩为空的材质组，直接保留其原始顶点（至多小份额上限）
    for gi, (_rgba, g_start, g_cnt) in enumerate(non_empty_groups):
        if not g_tris[gi]:
            cap_small = min(g_cnt, max(4, target_tris // max(1, len(non_empty_groups) * 4)))
            base_off = len(c_verts)
            remap_u: dict[int, int] = {}
            rescued_orig: list[tuple[int, int, int, int]] = []
            for k_idx in range(cap_small):
                t = g_start + (k_idx * g_cnt) // cap_small
                ua, ub, uc = u0[t], u1[t], u2[t]
                if ua == ub or ub == uc or ua == uc:
                    continue
                ra = remap_u.setdefault(ua, base_off + len(remap_u))
                rb = remap_u.setdefault(ub, base_off + len(remap_u))
                rc = remap_u.setdefault(uc, base_off + len(remap_u))
                rescued_orig.append((t, ra, rb, rc))
            inv_u = [0] * len(remap_u)
            for old_u, new_c in remap_u.items():
                inv_u[new_c - base_off] = old_u
            for old_u in inv_u:
                c_verts.append((u_xs[old_u], u_ys[old_u], u_zs[old_u]))
            g_tris[gi] = rescued_orig
    tot = sum(len(k) for k in g_tris)

    # 绝对硬预算兜底：即使遇到病态几何也确保总面数 <= target_tris
    if tot > target_tris:
        g_budgets = _allocate_link_budgets([len(k) for k in g_tris], max_total=target_tris, max_per_link=target_tris)
        for gi, b_cnt in enumerate(g_budgets):
            cur = g_tris[gi]
            if len(cur) > b_cnt and b_cnt > 0:
                n_cur = len(cur)
                g_tris[gi] = [cur[(i * n_cur) // b_cnt] for i in range(b_cnt)]

    pos_out: list[float] = []
    nrm_acc_x: list[float] = []
    nrm_acc_y: list[float] = []
    nrm_acc_z: list[float] = []
    tri_idx: list[int] = []
    out_groups: list[tuple[tuple[float, float, float, float], int, int]] = []
    vert_seen: dict[int, int] = {}

    for (rgba, _g_start, _g_cnt), kept_list in zip(non_empty_groups, g_tris):
        start_tri = len(tri_idx) // 3
        kept_cnt = 0
        for gi_idx, (t, ca, cb, cc) in enumerate(kept_list):
            pa, pb, pc = c_verts[ca], c_verts[cb], c_verts[cc]
            ux, uy, uz = pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]
            vx, vy, vz = pc[0] - pa[0], pc[1] - pa[1], pc[2] - pa[2]
            fnx, fny, fnz = uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx
            fln = math.sqrt(fnx * fnx + fny * fny + fnz * fnz)
            if fln <= 1e-20:
                if kept_cnt > 0 or gi_idx + 1 < len(kept_list):
                    continue
                fnx, fny, fnz = 0.0, 0.0, 1.0
            else:
                inv_f = 1.0 / fln
                fnx, fny, fnz = fnx * inv_f, fny * inv_f, fnz * inv_f

            for cell_id, pt, ni in ((ca, pa, n0s[t]), (cb, pb, n1s[t]), (cc, pc, n2s[t])):
                nb3 = ni * 3
                onx, ony, onz = raw_n[nb3], raw_n[nb3 + 1], raw_n[nb3 + 2]
                oln = math.sqrt(onx * onx + ony * ony + onz * onz)
                if oln > 1e-12:
                    inv_o = 1.0 / oln
                    onx, ony, onz = onx * inv_o, ony * inv_o, onz * inv_o
                    if (onx * fnx + ony * fny + onz * fnz) > 0.25:
                        nx, ny, nz = onx, ony, onz
                    else:
                        nx, ny, nz = fnx, fny, fnz
                else:
                    nx, ny, nz = fnx, fny, fnz
                nb = (int(round(nx * 2.0)) + 2) * 25 + (int(round(ny * 2.0)) + 2) * 5 + (int(round(nz * 2.0)) + 2)
                vkey = (cell_id << 7) | nb
                vid = vert_seen.get(vkey)
                if vid is None:
                    vid = len(pos_out) // 3
                    vert_seen[vkey] = vid
                    pos_out.extend(pt)
                    nrm_acc_x.append(nx)
                    nrm_acc_y.append(ny)
                    nrm_acc_z.append(nz)
                else:
                    nrm_acc_x[vid] += nx
                    nrm_acc_y[vid] += ny
                    nrm_acc_z[vid] += nz
                tri_idx.append(vid)
            kept_cnt += 1
        if kept_cnt > 0:
            out_groups.append((rgba, start_tri, kept_cnt))

    nrm_out: list[float] = []
    for nx, ny, nz in zip(nrm_acc_x, nrm_acc_y, nrm_acc_z):
        ln = math.sqrt(nx * nx + ny * ny + nz * nz)
        if ln > 1e-12:
            inv_l = 1.0 / ln
            nrm_out.extend((nx * inv_l, ny * inv_l, nz * inv_l))
        else:
            nrm_out.extend((0.0, 0.0, 1.0))
    return pos_out, nrm_out, tri_idx, out_groups


def _piece_files(output_dir: Path, link: str) -> list[Path]:
    folder = Path(output_dir) / "meshes" / mjcf.PIECE_DIR
    if not folder.is_dir():
        return []
    out = []
    for p in folder.glob(f"{link}.c*.stl"):
        tail = p.name[len(link) + 2:-4]
        if p.name.startswith(link + ".c") and tail.isdigit():
            out.append((int(tail), p))
    return [p for _, p in sorted(out)]


def _stl_buffers(path: Path) -> tuple[list[float], list[float]]:
    recs = meshfmt.read_stl(path)
    coords: list[float] = []
    norms: list[float] = []
    for t in meshfmt.REC.iter_unpack(recs):
        nx, ny, nz = t[0], t[1], t[2]
        ax, ay, az, bx, by, bz, cx, cy, cz = t[3], t[4], t[5], t[6], t[7], t[8], t[9], t[10], t[11]
        fn = _face_normal(ax, ay, az, bx, by, bz, cx, cy, cz)
        ln = math.sqrt(nx * nx + ny * ny + nz * nz)
        if ln > 1e-12 and (nx * fn[0] + ny * fn[1] + nz * fn[2]) > 0.05 * ln:
            n = (nx / ln, ny / ln, nz / ln)
        else:
            n = fn
        coords.extend((ax, ay, az, bx, by, bz, cx, cy, cz))
        norms.extend((*n, *n, *n))
    return coords, norms


def _collisions(model: RobotModel, k: LinkModel, output_dir: Path, blob: _Blob, warnings: list[str]) -> list[dict]:
    if not (model.plan.collision and getattr(k, "collision", True)):
        return []
    if model.plan.mujoco.get("enabled", True):
        wcfg = next((w for w in model.plan.mujoco.get("wheels", ())
                     if isinstance(w, dict) and w.get("link") == k.name), None)
        in_joint = next((j for j in model.joints if j.child == k.name), None) if wcfg is not None else None
        if wcfg is not None and in_joint is not None:
            try:
                ring = mjcf.wheel_roller_ring(model, k, in_joint, wcfg, output_dir)
            except (OSError, ValueError) as e:
                warnings.append(f"{k.name} 的被动滚子轮预览算不出来：{e}")
                return []
            sz = _vec((ring["roller_radius_m"], ring["half_len_m"]))
            return [{"kind": "capsule", "center": _vec(r["pos_m"]), "axis": _vec(r["axis"]), "size": sz,
                     "seg": 16, "hseg": 4}
                    for r in ring["rollers"]]
    shape = getattr(k, "collision_shape", "mesh")
    if shape != "mesh":
        try:
            prim = mjcf.fit_primitive(model, k, output_dir)
        except (OSError, ValueError) as e:
            warnings.append(f"{k.name} 的碰撞几何体算不出来：{e}")
            return []
        if prim is None:
            return []
        return [{"kind": prim.kind, "center": _vec(prim.center), "axis": _vec(prim.axis), "size": _vec(prim.size)}]
    out = []
    for p in _piece_files(output_dir, k.name):
        try:
            coords, norms = _stl_buffers(p)
        except ValueError as e:
            warnings.append(str(e))
            continue
        if coords:
            pos_ref, pos_min, pos_scale = blob.pos_u16(coords)
            out.append({"kind": "mesh", "file": f"meshes/{mjcf.PIECE_DIR}/{p.name}",
                        "pos": pos_ref, "pos_type": "u16", "pos_min": pos_min, "pos_scale": pos_scale,
                        "nrm": blob.nrm_i8(norms), "nrm_type": "i8", "triangles": len(coords) // 9})
    return out


def _link_parts(model: RobotModel, k: LinkModel) -> tuple[list[str], int]:
    """提取 link 认领的去重可读 CAD 零件标签（至多 24 项）与总认领零件数。"""
    refs = model.plan.meshes.get(k.name, ())
    by_leaf: dict[str, set[tuple[str, ...]]] = {}
    for r in refs:
        if r.instance_path:
            by_leaf.setdefault(r.instance_path[-1], set()).add(tuple(r.instance_path))
    raw_labels: list[str] = []
    for r in refs:
        if r.instance_path:
            leaf = r.instance_path[-1]
            raw_labels.append("/".join(r.instance_path) if len(by_leaf.get(leaf, ())) > 1 else leaf)
        elif r.key or r.file:
            raw_labels.append(r.key or r.file)
    claims = getattr(model.plan, "claims", None)
    if claims is not None:
        for ov in getattr(claims, "overridden", ()):
            if isinstance(ov, dict) and ov.get("winner") == k.name and ov.get("path"):
                raw_labels.append(str(ov["path"][-1]))
        for sp in getattr(claims, "spatial", ()):
            if isinstance(sp, dict) and sp.get("link") == k.name and sp.get("path"):
                raw_labels.append(str(sp["path"][-1]))
    sensor_part = getattr(k, "sensor_part", None)
    if isinstance(sensor_part, str) and sensor_part:
        raw_labels.append(sensor_part)
    unique_labels = list(dict.fromkeys(lb for lb in raw_labels if lb))
    per_link_n = int(claims.per_link.get(k.name, 0)) if (claims is not None and getattr(claims, "per_link", None)) else 0
    return unique_labels[:MAX_PART_LABELS], max(per_link_n, len(refs), len(unique_labels))


def _link_entry(
    model: RobotModel,
    k: LinkModel,
    output_dir: Path,
    blob: _Blob,
    palette_n: list[int],
    warnings: list[str],
    raw_visual: tuple[list[float], list[float], list[int], list[tuple[tuple[float, float, float, float], int, int]]] | None = None,
    target_tris: int | None = None,
    parent_joint: str | None = None,
) -> dict:
    inertial = model.plan.inertials.get(k.name)
    raw_mass = inertial.mass_kg if inertial is not None else float(getattr(k, "mass", None) or 0.0)
    parts, part_count = _link_parts(model, k)
    design = Frame.identity().express_in(k.cad_frame)  # 设计坐标系在 link 坐标系里（mm）：和 URDF 的 <visual><origin> 相同
    xyz, rpy = design.xyz_rpy()
    radius_mm = getattr(k, "site_radius_mm", None) or DEFAULT_SITE_RADIUS_MM
    entry = {
        "name": k.name, "frame_only": bool(k.frame_only), "collidable": bool(model.plan.collision and getattr(k, "collision", True) and not k.frame_only),
        "sensor_type": k.sensor_type, "is_imu": bool(getattr(k, "is_imu", False)),
        "site_kind": getattr(k, "site_kind", None), "site_radius_m": _r(radius_mm * MM),
        "palette_color": None, "color": _vec(k.color, nd=6) if k.color is not None else None,
        "mass": _r(raw_mass, 4), "tris": 0, "parent_joint": parent_joint,
        "parts": parts, "part_count": part_count,
        "inertial": None if inertial is None else {"mass_kg": _r(inertial.mass_kg), "com_m": _vec(inertial.com, MM)},
        "visual_origin": {"xyz_m": _vec(xyz, MM, 12), "rpy_rad": _vec(rpy, nd=12)},
        "visual_mesh": None, "visual_groups": [], "collisions": [],
    }
    dae = Path(output_dir) / "meshes" / f"{k.name}.dae"
    meshed = bool(model.plan.meshes.get(k.name)) or dae.is_file()
    if meshed and not k.frame_only:
        entry["palette_color"] = list(meshplan.PALETTE[palette_n[0] % len(meshplan.PALETTE)]) + [1.0]
        palette_n[0] += 1
    if raw_visual is not None:
        raw_p, raw_n, pairs, groups = raw_visual
        nt = len(pairs) // 6
        if target_tris is not None and nt > target_tris:
            pos_out, nrm_out, tri_idx, out_groups = _simplify_visual_raw(raw_p, raw_n, pairs, groups, target_tris)
        else:
            pos_out, nrm_out, tri_idx, out_groups = _build_full_visual(raw_p, raw_n, pairs, groups)
        if tri_idx:
            n_verts = len(pos_out) // 3
            n_tris = len(tri_idx) // 3
            pos_ref, pos_min, pos_scale = blob.pos_u16(pos_out)
            nrm_ref = blob.nrm_i8(nrm_out)
            idx_type = "u16" if n_verts <= 65535 else "u32"
            entry["tris"] = n_tris
            entry["visual_mesh"] = {
                "file": f"meshes/{dae.name}",
                "pos": pos_ref, "pos_type": "u16", "pos_min": pos_min, "pos_scale": pos_scale,
                "nrm": nrm_ref, "nrm_type": "i8", "idx_type": idx_type,
                "vertices": n_verts, "triangles": n_tris,
            }
            vgroups = []
            for rgba, a, n in out_groups:
                if n > 0:
                    idx_ref, _ = blob.idx_auto(tri_idx[3 * a:3 * (a + n)], n_verts)
                    vgroups.append({"rgba": _vec(rgba, nd=6), "idx": idx_ref, "triangles": n})
            entry["visual_groups"] = vgroups
    entry["collisions"] = _collisions(model, k, output_dir, blob, warnings)
    return entry


def _joint_entry(j, by_name: dict) -> dict:
    xyz, rpy = j.origin.xyz_rpy()
    rot = _is_rot(j.type)
    k = 1.0 if rot else MM  # 内部单位（rad / mm）→ URDF 单位（rad / m）
    a = (j.axis or (0.0, 0.0, 1.0)) if j.type != "fixed" else None
    axis = None if a is None else _vec(norm(a) if length(a) > 0 else (0.0, 0.0, 1.0), nd=12)
    limit = None
    if j.limit is not None and j.type in ("revolute", "prismatic"):
        limit = {"lower": _r(j.limit.lower * k, 12), "upper": _r(j.limit.upper * k, 12)}
        mot = getattr(j, "motor", None)
        non_ph = not getattr(j.limit, "placeholder", True) and mot is None
        if non_ph or getattr(mot, "effort_from", None) == "limit":
            limit["effort"] = _r(j.limit.effort, 6)
        if non_ph or getattr(mot, "velocity_from", None) == "limit":
            if rot:
                vd = math.degrees(j.limit.velocity)
                if abs(vd - round(vd, 3)) <= 1e-3:
                    limit["vel_key"], limit["vel_val"] = "velocity_deg_s", _r(vd, 3)
                elif abs(j.limit.velocity - round(j.limit.velocity, 4)) <= 1e-6:
                    limit["vel_key"], limit["vel_val"] = "velocity_rad_s", _r(j.limit.velocity, 4)
                else:
                    limit["vel_key"], limit["vel_val"] = "velocity_deg_s", _r(vd, 2)
            else:
                limit["vel_key"], limit["vel_val"] = "velocity_mm_s", _r(j.limit.velocity, 4)
    mimic = None
    master = by_name.get(j.mimic.joint) if j.mimic is not None else None
    if master is not None and j.type != "fixed" and master.type != "fixed":
        gain = tree.mimic_gain(j, master) * (1.0 if rot else MM) / (1.0 if _is_rot(master.type) else MM)
        mimic = {"joint": master.name, "multiplier": _r(gain, 12), "offset": _r(j.mimic.offset * k, 12)}
    return {"name": j.name, "type": j.type, "parent": j.parent, "child": j.child, "xyz_m": _vec(xyz, MM, 12), "rpy_rad": _vec(rpy, nd=12),
            "axis": axis, "limit": limit, "mimic": mimic}


def _poses(model: RobotModel, by_name: dict) -> list[dict]:
    out = []
    for p in mjcf.ordered_poses(model):
        joints = {}
        for name, v in p.joints.items():
            j = by_name.get(name)
            if j is None or j.type == "fixed":
                continue
            joints[name] = _r(v * (1.0 if _is_rot(j.type) else MM), 12)
        out.append({"name": p.name, "default": bool(p.default), "joints": joints})
    return out


def _ground_z_m(model: RobotModel) -> float | None:
    if model.plan.footprint:
        return 0.0
    if model.ground_height_mm is not None:
        root = next((k for k in model.links if k.name == model.root), None)
        if root is not None:
            return _r((model.ground_height_mm - sum(a * b for a, b in zip(root.cad_frame.origin, model.plan.up))) * MM)
    return None  # 没有地面高度：页面按网格最低点放网格地面


def _collision_excludes(model: RobotModel) -> list[list[str]]:
    valid = {k.name for k in model.links}
    pairs: set[tuple[str, str]] = set()

    def add(a: object, b: object) -> None:
        if isinstance(a, str) and isinstance(b, str) and a != b and a in valid and b in valid:
            pairs.add((a, b) if a < b else (b, a))

    for a, b in mjcf.contact_excludes(model):
        add(a, b)
    for j in model.joints:
        add(j.parent, j.child)
    for lp in getattr(model.plan, "loops", ()) or ():
        if isinstance(lp, dict):
            add(lp.get("link1") or lp.get("body1"), lp.get("link2") or lp.get("body2"))
        else:
            add(getattr(lp, "link1", None) or getattr(lp, "body1", None), getattr(lp, "link2", None) or getattr(lp, "body2", None))
    return [[a, b] for a, b in sorted(pairs)]


def build_payload(model: RobotModel, output_dir: Path) -> dict:
    """页面要的全部数据（可 JSON 化）。网格放在 payload["blob"]：zlib 压缩后 base64 的一块二进制，各处用 [字节偏移, 元素个数] 引用。"""
    output_dir, blob, warnings, palette_n = Path(output_dir), _Blob(), [], [0]
    by_name = {j.name: j for j in model.joints}
    raw_visuals: list[tuple[list[float], list[float], list[int], list[tuple[tuple[float, float, float, float], int, int]]] | None] = []
    counts: list[int] = []
    for k in model.links:
        dae = output_dir / "meshes" / f"{k.name}.dae"
        if not dae.is_file():
            raw_visuals.append(None); counts.append(0); continue
        try:
            rv = _read_dae_raw(dae)
        except (OSError, ValueError) as e:
            warnings.append(f"{k.name} 的显示网格读不了：{e}"); raw_visuals.append(None); counts.append(0)
        else:
            raw_visuals.append(rv); counts.append(len(rv[2]) // 6)
    budgets = _allocate_link_budgets(counts)
    parent_by_child = {j.child: j.name for j in model.joints}
    links = [_link_entry(model, k, output_dir, blob, palette_n, warnings, rv, tgt,
                         None if k.name == model.root else parent_by_child.get(k.name))
             for k, rv, tgt in zip(model.links, raw_visuals, budgets)]
    raw = blob.raw()
    return {
        "format": FORMAT, "format_version": FORMAT_VERSION,
        "robot": {"name": model.plan.robot, "version": furdf.__version__, "generator": f"Furdf {furdf.__version__}",
                  "total_mass_kg": _r(sum(i.mass_kg for i in model.plan.inertials.values())),
                  "visual_colors": getattr(model.plan, "visual_colors", "cad"), "ground_z_m": _ground_z_m(model)},
        "root": model.root, "links": links, "joints": [_joint_entry(j, by_name) for j in model.joints],
        "collision_excludes": _collision_excludes(model), "poses": _poses(model, by_name), "warnings": warnings,
        "blob": {"encoding": "zlib+base64", "raw_bytes": len(raw), "data": base64.b64encode(zlib.compress(raw, level=6)).decode("ascii")},
    }


def decode_blob(payload: dict) -> bytes:
    """payload["blob"] → 原始二进制（测试和排查用；页面里由 JS 做同样的事）。"""
    b = payload["blob"]
    raw = zlib.decompress(base64.b64decode(b["data"]))
    if len(raw) != b["raw_bytes"]:
        raise ValueError("网格数据长度不对")
    return raw


_CSS = web_preview_tpl.VIEWER_CSS
_BODY = web_preview_tpl.VIEWER_BODY
_JS = web_preview_js._JS
_json_for_script = web_preview_tpl.json_for_script
render_html = web_preview_tpl.render_viewer_html


def build_web_preview_html(model: RobotModel, output_dir: Path) -> str:
    """把模型与输出目录中的网格打包并渲染成单文件离线 3D 预览 HTML 字符串。"""
    return render_html(build_payload(model, output_dir))


def write_web_preview(model: RobotModel, output_dir: Path, html_path: Path | None = None) -> Path:
    """写 <输出文件夹>/<robot>_preview.html（先写 .tmp 再改名，半个文件不会留在原处）。"""
    output_dir = Path(output_dir)
    path = Path(html_path) if html_path is not None else output_dir / f"{model.plan.robot}_preview.html"
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".tmp")
    try:
        tmp.write_text(build_web_preview_html(model, output_dir), encoding="utf-8", newline="\n")
        os.replace(tmp, path)
    except BaseException:
        tmp.unlink(missing_ok=True)
        raise
    return path

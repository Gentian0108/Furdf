"""0.9.5 slim-fast 单元测试：网页预览 5x-15x 瘦身（预算简化 + Uint16/Int8 量化 + SHA1 去重）与 CoACD 高模预粗化加速。"""
from __future__ import annotations

import hashlib
import json
import math
import os
import random
import re
import shutil
import subprocess
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from furdf.core import decomp, meshfmt, meshplan, tree, web_preview
from furdf.core.diag import Diagnostics
from furdf.core.kinds.grounds import GroundSpec
from furdf.core.kinds.joint_types import Limit, Mimic
from furdf.core.meshfmt import DaeWriter, write_obj, write_stl
from furdf.core.model import BuildPlan, ClaimReport, Inertial, JointModel, LinkModel, MeshRef, PoseModel, RobotModel
from furdf.core.vec import Frame, length, mat4_identity, norm, sub
from helpers.voxel import CUBE_CELLS, U_CELLS, scene
from unit.test_guards import calls_without_encoding

REPO = Path(__file__).resolve().parents[2]
REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("Part:1",), True)


def _node() -> str:
    exe = shutil.which("node")
    if exe is None:
        pytest.skip("本机未安装 node")
    return exe


def _extract_inline_scripts(html_text: str) -> tuple[dict, str]:
    m_json = re.search(r'<script\s+type="application/json"\s+id="furdf-payload">(.*?)</script>', html_text, re.S)
    assert m_json is not None
    payload = json.loads(m_json.group(1))
    m_js = re.search(r"<script>\n(.*?)</script>\s*</body>", html_text, re.S)
    assert m_js is not None
    return payload, m_js.group(1)


def _extract_js_section(js_text: str, marker: str) -> str:
    m = re.search(rf"// ==== {marker}-BEGIN ====\n(.*?)\n// ==== {marker}-END ====", js_text, re.S)
    assert m is not None, f"缺少 JS 片段标记 {marker}"
    return m.group(1)


def _make_grid_tube_batch(
    n_circ: int,
    n_len: int,
    radius_m: float,
    length_m: float,
    offset_m: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> tuple[list[tuple[float, float, float]], list[tuple[float, float, float]], list[tuple[tuple[int, int], tuple[int, int], tuple[int, int]]]]:
    """快速生成封闭圆柱管壁 + 端盖的高密度三角网（总面数 = 2 * n_circ * n_len + 2 * n_circ），单位米。"""
    ox, oy, oz = offset_m
    verts: list[tuple[float, float, float]] = [(ox, oy, oz - 0.5 * length_m), (ox, oy, oz + 0.5 * length_m)]
    norms: list[tuple[float, float, float]] = [(0.0, 0.0, -1.0), (0.0, 0.0, 1.0)]
    cs = [math.cos(2.0 * math.pi * i / n_circ) for i in range(n_circ)]
    sn = [math.sin(2.0 * math.pi * i / n_circ) for i in range(n_circ)]
    for i in range(n_circ):
        norms.append((cs[i], sn[i], 0.0))
    for k in range(n_len + 1):
        z = oz - 0.5 * length_m + length_m * (k / n_len)
        for i in range(n_circ):
            verts.append((ox + radius_m * cs[i], oy + radius_m * sn[i], z))
    tris: list[tuple[tuple[int, int], tuple[int, int], tuple[int, int]]] = []
    for k in range(n_len):
        r0 = 2 + k * n_circ
        r1 = r0 + n_circ
        for i in range(n_circ):
            j = (i + 1) % n_circ
            ni, nj = 2 + i, 2 + j
            a, b, c, d = r0 + i, r0 + j, r1 + j, r1 + i
            tris.append(((a, ni), (b, nj), (c, nj)))
            tris.append(((a, ni), (c, nj), (d, ni)))
    top_ring = 2 + n_len * n_circ
    for i in range(n_circ):
        j = (i + 1) % n_circ
        tris.append(((0, 0), (2 + j, 0), (2 + i, 0)))
        tris.append(((1, 1), (top_ring + i, 1), (top_ring + j, 1)))
    return verts, norms, tris


def _make_dense_u_bracket(n_div: int = 24) -> tuple[list[tuple[float, float, float]], list[tuple[int, int, int]]]:
    """构造带凹槽的封闭 U 形零件高密度网格（19 个体素共 78 个外露面 * 2 * n_div^2 个三角形），单位米。"""
    cells_3d = [(cx, cy, 0) for cx, cy in U_CELLS]
    cell_set = set(cells_3d)
    step = 0.02  # 每个体素 20 mm，7x7 U 形总长 140 mm
    vmap: dict[tuple[int, int, int], int] = {}
    verts: list[tuple[float, float, float]] = []
    tris: list[tuple[int, int, int]] = []

    def vid(gx: int, gy: int, gz: int) -> int:
        key = (gx, gy, gz)
        idx = vmap.get(key)
        if idx is None:
            idx = len(verts)
            vmap[key] = idx
            verts.append((gx * (step / n_div), gy * (step / n_div), gz * (step / n_div)))
        return idx

    faces = (
        ((1, 0, 0), lambda bx, by, bz, u, v: (bx + n_div, by + u, bz + v), False),
        ((-1, 0, 0), lambda bx, by, bz, u, v: (bx, by + u, bz + v), True),
        ((0, 1, 0), lambda bx, by, bz, u, v: (bx + u, by + n_div, bz + v), True),
        ((0, -1, 0), lambda bx, by, bz, u, v: (bx + u, by, bz + v), False),
        ((0, 0, 1), lambda bx, by, bz, u, v: (bx + u, by + v, bz + n_div), False),
        ((0, 0, -1), lambda bx, by, bz, u, v: (bx + u, by + v, bz), True),
    )
    for cx, cy, cz in cells_3d:
        bx, by, bz = cx * n_div, cy * n_div, cz * n_div
        for (dx, dy, dz), corner, flip in faces:
            if (cx + dx, cy + dy, cz + dz) in cell_set:
                continue
            for u in range(n_div):
                for v in range(n_div):
                    p00 = vid(*corner(bx, by, bz, u, v))
                    p10 = vid(*corner(bx, by, bz, u + 1, v))
                    p11 = vid(*corner(bx, by, bz, u + 1, v + 1))
                    p01 = vid(*corner(bx, by, bz, u, v + 1))
                    if flip:
                        tris.append((p00, p11, p10))
                        tris.append((p00, p01, p11))
                    else:
                        tris.append((p00, p10, p11))
                        tris.append((p00, p11, p01))
    return verts, tris


def _simple_model(name: str, links: list[LinkModel], joints: list[JointModel], meshed: list[str], poses: list[PoseModel] | None = None) -> RobotModel:
    meshplan.assign_colors(links)
    meshes = {n: [REF] for n in meshed}
    inertials = {n: Inertial(0.5, (0.0, 0.0, 0.0), (100.0, 100.0, 100.0, 0.0, 0.0, 0.0)) for n in meshed}
    claims = ClaimReport({n: 1 for n in meshed}, [], [], [], [], [])
    plan = BuildPlan(
        name, (1.0, 0.0, 0.0), (0.0, 0.0, 1.0), 0.1, "relative", links[0].name, False,
        GroundSpec("none", (), None), links, joints, meshes, claims, [], Diagnostics(),
        inertials=inertials, collision=True, visual_colors="cad", poses=poses or [],
    )
    return RobotModel(plan, None, links, joints, links[0].name)


def test_under_budget_links_keep_100_percent_triangles_and_single_over_budget_link_simplifies(tmp_path):
    assert web_preview.MAX_PREVIEW_TRIS_TOTAL == 180_000
    assert web_preview.MAX_PREVIEW_TRIS_PER_LINK == 35_000

    meshes_dir = tmp_path / "meshes"
    meshes_dir.mkdir(parents=True)

    c_body = (0.20, 0.25, 0.30, 1.0)
    c_accent = (0.95, 0.55, 0.15, 1.0)
    c_led = (0.15, 0.85, 0.35, 1.0)

    # big_link: 48,000 + 2,400 + 64 = 50,464 个三角形（超过单 link 35,000 上限，但整机总面数 < 180,000）
    v1, n1, t1 = _make_grid_tube_batch(120, 199, 0.06, 0.24, (0.0, 0.0, 0.12))  # 48,000 tris
    v2, n2, t2 = _make_grid_tube_batch(40, 29, 0.025, 0.08, (0.08, 0.0, 0.12))   # 2,400 tris
    v3, n3, t3 = _make_grid_tube_batch(16, 1, 0.004, 0.004, (0.0, 0.07, 0.22))   # 64 tris 小指示灯材质组
    with DaeWriter(meshes_dir / "big_link.dae", c_body, 1.0) as w:
        w.add(v1, n1, t1, rgba=c_body)
        w.add(v2, n2, t2, rgba=c_accent)
        w.add(v3, n3, t3, rgba=c_led)
        big_orig_tris = w.close()
    assert big_orig_tris == 50_464

    # 两个小 link：各 800 个三角形，必须在预算内 100% 保持原样！
    vs, ns, ts = _make_grid_tube_batch(20, 19, 0.02, 0.10, (0.0, 0.0, 0.05))
    assert len(ts) == 800
    for sname in ("small_a", "small_b"):
        with DaeWriter(meshes_dir / f"{sname}.dae", c_accent, 1.0) as w:
            w.add(vs, ns, ts, rgba=c_accent)
            w.close()

    dae_hashes_before = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(meshes_dir.glob("*.dae"))}

    f0 = Frame.identity()
    f1 = Frame.from_xyz_rpy((100.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    f2 = Frame.from_xyz_rpy((200.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    links = [
        LinkModel("big_link", f0, None, False, None, collision=False),
        LinkModel("small_a", f1, None, False, None, collision=False),
        LinkModel("small_b", f2, None, False, None, collision=False),
    ]
    joints = [
        JointModel("j1", "revolute", "big_link", "small_a", f1.express_in(f0), (0.0, 0.0, 1.0),
                   Limit(-1.5, 1.5, 10.0, 2.0, False), None, 0.0, False, {}),
        JointModel("j2", "revolute", "small_a", "small_b", f2.express_in(f1), (0.0, 1.0, 0.0),
                   Limit(-1.5, 1.5, 10.0, 2.0, False), None, 0.0, False, {}),
    ]
    model = _simple_model("budget_bot", links, joints, ["big_link", "small_a", "small_b"])
    payload = web_preview.build_payload(model, tmp_path)

    # 磁盘上的 meshes/*.dae 一字节都不许改
    dae_hashes_after = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(meshes_dir.glob("*.dae"))}
    assert dae_hashes_after == dae_hashes_before

    by_link = {lk["name"]: lk for lk in payload["links"]}
    assert by_link["small_a"]["visual_mesh"]["triangles"] == 800
    assert by_link["small_b"]["visual_mesh"]["triangles"] == 800
    big_tris = by_link["big_link"]["visual_mesh"]["triangles"]
    assert 4_000 <= big_tris <= web_preview.MAX_PREVIEW_TRIS_PER_LINK
    assert sum(g["triangles"] for g in by_link["big_link"]["visual_groups"]) == big_tris
    # 全部 3 个材质组（含 64 面迷你 LED 组）颜色与非空性完整保留
    assert [tuple(g["rgba"]) for g in by_link["big_link"]["visual_groups"]] == [
        pytest.approx(c_body),
        pytest.approx(c_accent),
        pytest.approx(c_led),
    ]
    assert all(g["triangles"] > 0 for g in by_link["big_link"]["visual_groups"])


def test_blob_sha1_deduplication_and_quantized_u16_i8_u32_decode_in_node(tmp_path):
    """4 个平移到不同位置的相同轮子网格 + 相同碰撞块在 _Blob 中共享同一偏移；Node 端覆盖 u16/u32 索引与 WebGL1/WebGL2。"""
    meshes_dir = tmp_path / "meshes"
    coll_dir = meshes_dir / "collision"
    coll_dir.mkdir(parents=True)

    vw_raw, nw, tw = _make_grid_tube_batch(48, 24, 0.045, 0.030, (0.0, 0.0, 0.0))
    vw = [(round(x, 6), round(y, 6), round(z, 6)) for x, y, z in vw_raw]
    wheel_offsets_m = [(0.18, 0.14, 0.0), (0.18, -0.14, 0.0), (-0.18, 0.14, 0.0), (-0.18, -0.14, 0.0)]
    f_base = Frame.identity()
    links = [LinkModel("base_link", f_base, None, False, None, collision=False)]
    joints: list[JointModel] = []
    meshed = ["base_link"]

    with DaeWriter(meshes_dir / "base_link.dae", (0.3, 0.3, 0.35, 1.0), 1.0) as w:
        vb, nb, tb = _make_grid_tube_batch(24, 8, 0.12, 0.05, (0.0, 0.0, 0.0))
        w.add(vb, nb, tb)
        w.close()

    hull_tris = [
        ((0.0, 0.0, 0.0), (0.04, 0.0, 0.0), (0.0, 0.04, 0.0)),
        ((0.0, 0.0, 0.0), (0.0, 0.04, 0.0), (0.0, 0.0, 0.03)),
    ]
    for idx, (ox, oy, oz) in enumerate(wheel_offsets_m):
        wname = f"wheel_{idx}"
        shifted_v = [(x + ox, y + oy, z + oz) for x, y, z in vw]
        with DaeWriter(meshes_dir / f"{wname}.dae", (0.15, 0.15, 0.18, 1.0), 1.0) as w:
            w.add(shifted_v, nw, tw)
            w.close()
        # 平移后的相同碰撞凸包也应经 AABB 量化后在 _Blob 中去重
        write_stl(
            coll_dir / f"{wname}.c0.stl",
            [((a[0] + ox, a[1] + oy, a[2] + oz), (b[0] + ox, b[1] + oy, b[2] + oz), (c[0] + ox, c[1] + oy, c[2] + oz))
             for a, b, c in hull_tris],
        )
        fw = Frame.from_xyz_rpy((ox * 1000.0, oy * 1000.0, oz * 1000.0), (0.0, 0.0, 0.0))
        links.append(LinkModel(wname, fw, None, False, None, collision=True, collision_shape="mesh"))
        joints.append(JointModel(f"j_{wname}", "continuous", "base_link", wname, fw.express_in(f_base), (0.0, 1.0, 0.0),
                                 None, None, 0.0, False, {}))
        meshed.append(wname)

    model = _simple_model("quad_wheels", links, joints, meshed)
    html_text = web_preview.write_web_preview(model, tmp_path).read_text(encoding="utf-8")
    payload, js_code = _extract_inline_scripts(html_text)
    by_link = {lk["name"]: lk for lk in payload["links"]}

    # 4 个平移轮子的 pos / nrm / idx 引用在 _Blob 中完全去重为同一 [offset, count]！
    w0_vm = by_link["wheel_0"]["visual_mesh"]
    assert w0_vm["pos_type"] == "u16" and w0_vm["nrm_type"] == "i8" and w0_vm["idx_type"] == "u16"
    for idx in (1, 2, 3):
        wi_vm = by_link[f"wheel_{idx}"]["visual_mesh"]
        assert wi_vm["pos"] == w0_vm["pos"]
        assert wi_vm["nrm"] == w0_vm["nrm"]
        assert by_link[f"wheel_{idx}"]["visual_groups"][0]["idx"] == by_link["wheel_0"]["visual_groups"][0]["idx"]
        assert by_link[f"wheel_{idx}"]["collisions"][0]["pos"] == by_link["wheel_0"]["collisions"][0]["pos"]
        assert by_link[f"wheel_{idx}"]["collisions"][0]["nrm"] == by_link["wheel_0"]["collisions"][0]["nrm"]

    # 同时测试 > 65535 顶点的 Uint32 索引打包与解码路径（直接用 _Blob 打包 66,000 个顶点）
    blob_big = web_preview._Blob()
    n_big_v = 66_000
    big_coords = [float((i % 300) * 0.003) for i in range(n_big_v * 3)]
    big_norms = [0.0, 0.0, 1.0] * n_big_v
    big_idx = [0, 33_000, 65_999]
    p_ref, p_min, p_scale = blob_big.pos_u16(big_coords)
    n_ref = blob_big.nrm_i8(big_norms)
    i_ref, i_type = blob_big.idx_auto(big_idx, n_big_v)
    assert i_type == "u32"

    inflate_js = _extract_js_section(js_code, "INFLATE")
    meshdec_js = _extract_js_section(js_code, "MESHDEC")
    driver = tmp_path / "verify_meshdec.js"
    driver.write_text(
        inflate_js + "\n" + meshdec_js + "\n"
        "const fs = require('fs');\n"
        "const d = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "(async () => {\n"
        "  const packed = Inflate.fromBase64(d.payload.blob.data);\n"
        "  const rawNative = await Inflate.inflateAsync(packed, false);\n"
        "  const rawJs = Inflate.inflate(packed);\n"
        "  if (Buffer.compare(Buffer.from(rawNative), Buffer.from(rawJs)) !== 0) { throw new Error('inflate mismatch'); }\n"
        "  const bin = rawNative.byteOffset % 4 ? rawNative.slice() : rawNative;\n"
        "  const wheels = [];\n"
        "  for (const L of d.payload.links) {\n"
        "    if (!L.name.startsWith('wheel_')) continue;\n"
        "    const pos = MeshDec.decodePos(bin, L.visual_mesh);\n"
        "    const nrm = MeshDec.decodeNrm(bin, L.visual_mesh);\n"
        "    const idx = MeshDec.decodeIdx(bin, L.visual_groups[0].idx, L.visual_mesh.idx_type);\n"
        "    if (!(pos instanceof Float32Array) || !(nrm instanceof Float32Array) || !(idx instanceof Uint16Array)) {\n"
        "      throw new Error('unexpected typed array types');\n"
        "    }\n"
        "    let cx = 0, cy = 0, cz = 0;\n"
        "    for (let i = 0; i < pos.length; i += 3) { cx += pos[i]; cy += pos[i+1]; cz += pos[i+2]; }\n"
        "    const nv = pos.length / 3;\n"
        "    for (let i = 0; i < nrm.length; i += 3) {\n"
        "      const ln = Math.hypot(nrm[i], nrm[i+1], nrm[i+2]);\n"
        "      if (Math.abs(ln - 1.0) > 1e-4) throw new Error('non-unit normal ' + ln);\n"
        "    }\n"
        "    wheels.push({ name: L.name, center: [cx / nv, cy / nv, cz / nv], maxIdx: Math.max(...idx), nv });\n"
        "  }\n"
        "  const bigBuf = Uint8Array.from(Buffer.from(d.big_b64, 'base64'));\n"
        "  const bigBin = bigBuf.byteOffset % 4 ? bigBuf.slice() : bigBuf;\n"
        "  const bigIdx = MeshDec.decodeIdx(bigBin, d.big_idx_ref, d.big_idx_type);\n"
        "  if (!(bigIdx instanceof Uint32Array) || bigIdx[2] !== 65999) { throw new Error('u32 idx decode failed'); }\n"
        "  process.stdout.write(JSON.stringify({ wheels, bigIdx: Array.from(bigIdx) }));\n"
        "})().catch(e => { console.error(e); process.exit(1); });\n",
        encoding="utf-8",
    )
    in_json = tmp_path / "meshdec_in.json"
    in_json.write_text(
        json.dumps({
            "payload": payload,
            "big_b64": __import__("base64").b64encode(blob_big.raw()).decode("ascii"),
            "big_idx_ref": i_ref,
            "big_idx_type": i_type,
        }),
        encoding="utf-8",
    )
    proc = subprocess.run([_node(), str(driver), str(in_json)], capture_output=True, text=True, encoding="utf-8", check=True)
    got = json.loads(proc.stdout)
    assert got["bigIdx"] == [0, 33_000, 65_999]
    for w_info, want_off in zip(got["wheels"], wheel_offsets_m):
        assert w_info["maxIdx"] < w_info["nv"]
        assert length(sub(tuple(w_info["center"]), want_off)) < 5e-5


def test_600k_triangle_multi_link_assembly_builds_under_3s_and_under_3mb(tmp_path):
    """合成 600,000 三角形 10-link 多材质总装：构建 < 3.0s，HTML <= 3.0 MB，JS 语法与多姿态 FK < 1e-9 m。"""
    meshes_dir = tmp_path / "meshes"
    meshes_dir.mkdir(parents=True)

    # 10 个 link，每个 link 2 个材质组（40,000 + 20,000 = 60,000 面），总计恰好 600,000 个三角形！
    # 前 6 个各不相同（不同半径/长度比例），后 4 个模拟四足/四轮对称重复高模组件
    v_hi, n_hi, t_hi = _make_grid_tube_batch(100, 199, 0.055, 0.22, (0.0, 0.0, 0.11))   # 40,000 tris
    v_lo, n_lo, t_lo = _make_grid_tube_batch(100, 99, 0.032, 0.09, (0.04, 0.0, 0.18))    # 20,000 tris
    assert len(t_hi) + len(t_lo) == 60_000

    c1 = (0.22, 0.26, 0.33, 1.0)
    c2 = (0.88, 0.62, 0.16, 1.0)
    links: list[LinkModel] = []
    joints: list[JointModel] = []
    meshed: list[str] = []
    total_input_tris = 0
    prev_frame = Frame.identity()

    for i in range(10):
        lname = f"link_{i}"
        meshed.append(lname)
        fr = Frame.identity() if i == 0 else prev_frame.compose(
            Frame.from_xyz_rpy((85.0, 15.0 * ((i % 3) - 1), 60.0), (0.12 * i, -0.08 * i, 0.15 * i))
        )
        links.append(LinkModel(lname, fr, None, False, None, collision=False))
        if i > 0:
            jtype = "prismatic" if i == 5 else "revolute"
            lim = Limit(-30.0, 45.0, 50.0, 100.0, False) if jtype == "prismatic" else Limit(-1.6, 1.6, 20.0, 3.0, False)
            mimic = Mimic("joint_2", -0.5, 0.05) if i == 9 else None
            joints.append(JointModel(
                f"joint_{i}", jtype, f"link_{i - 1}", lname, fr.express_in(prev_frame),
                norm((0.2 * i, 1.0, 0.3)), lim, mimic, 0.0, False, {},
            ))
        prev_frame = fr

        sx = 1.0 + 0.07 * (i if i < 6 else 6)
        sy = 1.0 - 0.04 * (i if i < 6 else 6)
        ox_m, oy_m, oz_m = fr.origin[0] * 0.001, fr.origin[1] * 0.001, fr.origin[2] * 0.001
        pv_hi = [(x * sx + ox_m, y * sy + oy_m, z + oz_m) for x, y, z in v_hi]
        pv_lo = [(x * sx + ox_m, y * sy + oy_m, z + oz_m) for x, y, z in v_lo]
        with DaeWriter(meshes_dir / f"{lname}.dae", c1, 1.0) as w:
            w.add(pv_hi, n_hi, t_hi, rgba=c1)
            w.add(pv_lo, n_lo, t_lo, rgba=c2)
            total_input_tris += w.close()

    assert total_input_tris == 600_000
    del pv_hi, pv_lo
    import gc
    gc.collect()
    poses = [PoseModel("ready", default=True, joints={"joint_1": 0.4, "joint_2": -0.6, "joint_5": 20.0})]
    model = _simple_model("heavy_600k", links, joints, meshed, poses=poses)

    t0 = time.perf_counter()
    html_path = web_preview.write_web_preview(model, tmp_path)
    elapsed = time.perf_counter() - t0

    size_bytes = html_path.stat().st_size
    assert elapsed < 3.0, f"600k 面总装预览生成耗时 {elapsed:.2f}s，超过 3.0s 上限"
    assert size_bytes <= 3_000_000, f"600k 面总装预览体积 {size_bytes:,} 字节，超过 3.0 MB 上限"

    html_text = html_path.read_text(encoding="utf-8")
    assert "http://" not in html_text.lower() and "https://" not in html_text.lower() and "fetch(" not in html_text

    payload, js_code = _extract_inline_scripts(html_text)
    out_total_tris = sum(g["triangles"] for lk in payload["links"] for g in lk["visual_groups"])
    assert 20_000 <= out_total_tris <= web_preview.MAX_PREVIEW_TRIS_TOTAL
    for lk in payload["links"]:
        assert lk["visual_mesh"]["triangles"] <= web_preview.MAX_PREVIEW_TRIS_PER_LINK
        assert len(lk["visual_groups"]) == 2

    # 校验第二次生成 100% 字节级确定性一致
    html_path_2 = tmp_path / "heavy_600k_second.html"
    web_preview.write_web_preview(model, tmp_path, html_path_2)
    assert html_path_2.read_bytes() == html_path.read_bytes()

    # Node 语法校验 + 解压校验 + 3D FK 精度校验 (< 1e-9 m)
    js_file = tmp_path / "heavy_viewer.js"
    js_file.write_text(js_code, encoding="utf-8")
    assert subprocess.run([_node(), "--check", str(js_file)], capture_output=True, text=True, encoding="utf-8").returncode == 0

    fk_js = _extract_js_section(js_code, "FK")
    inflate_js = _extract_js_section(js_code, "INFLATE")
    meshdec_js = _extract_js_section(js_code, "MESHDEC")
    rng = random.Random(95095)
    samples = [
        {},
        dict(payload["poses"][0]["joints"]),
        {f"joint_{i}": (rng.uniform(-0.03, 0.045) if i == 5 else rng.uniform(-1.6, 1.6)) for i in range(1, 9)},
    ]
    driver = tmp_path / "run_heavy_check.js"
    driver.write_text(
        fk_js + "\n" + inflate_js + "\n" + meshdec_js + "\n"
        "const fs = require('fs');\n"
        "const d = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "(async () => {\n"
        "  const packed = Inflate.fromBase64(d.payload.blob.data);\n"
        "  const raw = await Inflate.inflateAsync(packed, false);\n"
        "  if (raw.length !== d.payload.blob.raw_bytes) throw new Error('raw_bytes mismatch');\n"
        "  const bin = raw.byteOffset % 4 ? raw.slice() : raw;\n"
        "  let decodedVerts = 0;\n"
        "  for (const L of d.payload.links) {\n"
        "    const pos = MeshDec.decodePos(bin, L.visual_mesh);\n"
        "    const nrm = MeshDec.decodeNrm(bin, L.visual_mesh);\n"
        "    decodedVerts += pos.length / 3;\n"
        "    if (pos.length !== nrm.length) throw new Error('pos/nrm len mismatch');\n"
        "  }\n"
        "  const fk = d.samples.map(q => FK.forward(d.payload, q).frames);\n"
        "  process.stdout.write(JSON.stringify({ decodedVerts, fk }));\n"
        "})().catch(e => { console.error(e); process.exit(1); });\n",
        encoding="utf-8",
    )
    in_json = tmp_path / "heavy_in.json"
    in_json.write_text(json.dumps({"payload": payload, "samples": samples}), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_json)], capture_output=True, text=True, encoding="utf-8", check=True)
    res = json.loads(proc.stdout)
    assert res["decodedVerts"] == sum(lk["visual_mesh"]["vertices"] for lk in payload["links"])

    by_jn = {j.name: j for j in model.joints}
    for q_urdf, js_frames in zip(samples, res["fk"]):
        q_internal = {k: v * (1.0 if by_jn[k].type in ("revolute", "continuous") else 1000.0) for k, v in q_urdf.items()}
        py_frames = tree.fk(model.joints, model.root, q_internal)
        for lk in model.links:
            m_col = js_frames[lk.name]
            js_o = (m_col[12], m_col[13], m_col[14])
            ft = py_frames[lk.name]
            ft_o = (ft.origin[0] * 0.001, ft.origin[1] * 0.001, ft.origin[2] * 0.001)
            assert length(sub(js_o, ft_o)) < 1e-9


def test_coarsen_for_collision_bit_identical_under_12k_and_deterministic_above_12k(tmp_path):
    assert decomp.COLLISION_MAX_TRIS == 12_000
    assert decomp.COLLISION_MIN_CELL_M == pytest.approx(0.0008)

    # 1) <= 12,000 面：原样返回，OBJ 字节与 cache_key 100% 比特级不变
    v_small, t_small = _make_dense_u_bracket(n_div=8)  # 78 * 2 * 64 = 9,984 <= 12,000
    assert len(t_small) == 9_984
    ov_small, ot_small = decomp.coarsen_for_collision(v_small, t_small)
    assert ov_small is v_small and ot_small is t_small
    obj_a, obj_b = tmp_path / "a.obj", tmp_path / "b.obj"
    write_obj(obj_a, v_small, t_small)
    write_obj(obj_b, ov_small, ot_small)
    assert obj_a.read_bytes() == obj_b.read_bytes()
    assert decomp.cache_key(obj_a.read_bytes(), 0.05, "1.0") == decomp.cache_key(obj_b.read_bytes(), 0.05, "1.0")

    # 2) > 12,000 面（89,856 面高密度 U 形槽）：确定性降到 <= 12,000 面，外包围盒极值与凹槽特征完整保留
    v_hi, t_hi = _make_dense_u_bracket(n_div=24)
    assert len(t_hi) == 89_856
    t0 = time.perf_counter()
    ov1, ot1 = decomp.coarsen_for_collision(v_hi, t_hi)
    dt = time.perf_counter() - t0
    ov2, ot2 = decomp.coarsen_for_collision(v_hi, t_hi)
    assert dt < 0.8
    assert ov1 == ov2 and ot1 == ot2
    assert 400 <= len(ot1) <= decomp.COLLISION_MAX_TRIS
    for a, b, c in ot1:
        assert a != b and b != c and a != c
        assert 0 <= a < len(ov1) and 0 <= b < len(ov1) and 0 <= c < len(ov1)

    for axis in range(3):
        assert min(p[axis] for p in ov1) == pytest.approx(min(p[axis] for p in v_hi), abs=1e-9)
        assert max(p[axis] for p in ov1) == pytest.approx(max(p[axis] for p in v_hi), abs=1e-9)

    # 3) 极端退化网格（聚类后不足 4 个非退化三角形）自动回退原网格
    v_line = [(float(i) * 1e-6, 0.0, 0.0) for i in range(30)]
    t_line = [(i % 28, (i + 1) % 29, 29) for i in range(12_050)]
    ov_fb, ot_fb = decomp.coarsen_for_collision(v_line, t_line)
    assert ov_fb == v_line and ot_fb == t_line


def test_decompose_pre_coarsens_high_poly_obj_and_scales_workers_on_multi_link_batches(tmp_path):
    # 构造 4 个高模 link（每个 > 12,000 面）以触发预粗化与多 link 自适应并行
    v_hi, t_hi = _make_dense_u_bracket(n_div=12)  # 78 * 2 * 144 = 22,464 tris > 12,000
    assert len(t_hi) == 22_464
    n_hi = [(0.0, 0.0, 1.0)]
    dae_tris = [((a, 0), (b, 0), (c, 0)) for a, b, c in t_hi]

    out_meshes = tmp_path / "out" / "meshes"
    out_meshes.mkdir(parents=True)
    links: list[LinkModel] = []
    joints: list[JointModel] = []
    names = ["link_a", "link_b", "link_c", "link_d"]
    for idx, lname in enumerate(names):
        fr = Frame.from_xyz_rpy((idx * 100.0, 0.0, 0.0), (0.0, 0.0, 0.0))
        links.append(LinkModel(lname, fr, None, False, None, collision=True, collision_shape="mesh"))
        if idx > 0:
            joints.append(JointModel(f"j_{idx}", "fixed", names[0], lname, fr.express_in(links[0].cad_frame), None, None, None, 0.0, False, {}))
        # 每个 link 微调偏移确保不命中同批次 key 去重，真正并发跑 4 个子进程任务
        shifted = [(x + idx * 0.001, y, z) for x, y, z in v_hi]
        with DaeWriter(out_meshes / f"{lname}.dae", (0.5, 0.5, 0.5, 1.0), 1.0) as w:
            w.add(shifted, n_hi, dae_tris)
            w.close()

    model = _simple_model("four_hi", links, joints, names)
    dae_hashes_before = {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(out_meshes.glob("*.dae"))}

    lock = threading.Lock()
    seen_face_counts: list[int] = []
    seen_omp: list[str | None] = []
    active = 0
    peak_active = 0

    def fake_run(cmd, *, env=None, **kw):
        nonlocal active, peak_active
        args = json.loads(Path(cmd[-2]).read_text(encoding="utf-8"))
        obj_lines = Path(args["obj"]).read_text(encoding="utf-8").splitlines()
        n_faces = sum(1 for ln in obj_lines if ln.startswith("f "))
        with lock:
            active += 1
            peak_active = max(peak_active, active)
            seen_face_counts.append(n_faces)
            seen_omp.append(env.get("OMP_NUM_THREADS") if env else None)
        time.sleep(0.06)
        with lock:
            active -= 1
        res = {"coacd_version": "9.9", "mesh_m3": 1e-4, "seconds": 0.06,
               "pieces": [{"verts": [[0.0, 0.0, 0.0], [0.1, 0.0, 0.0], [0.0, 0.1, 0.0]], "faces": [[0, 1, 2]], "m3": 1e-4}]}
        Path(cmd[-1]).write_text(json.dumps(res), encoding="utf-8")
        return SimpleNamespace(returncode=0, stdout="", stderr="")

    diags = Diagnostics()
    data = decomp.decompose(
        model, tmp_path / "out", tmp_path / "cache", tmp_path / "build", diags,
        find=lambda tried=None, tick=None: (["fake-py"], "9.9"), run=fake_run,
    )
    assert data is not None and diags.codes() == []
    assert len(seen_face_counts) == 4
    assert all(100 <= nf <= decomp.COLLISION_MAX_TRIS for nf in seen_face_counts)
    expected_workers = min(4, max(2, (os.cpu_count() or 4) // 2))
    assert peak_active >= min(expected_workers, 4)
    assert all(omp == "2" for omp in seen_omp)
    assert {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(out_meshes.glob("*.dae"))} == dae_hashes_before


@pytest.mark.real_coacd
def test_real_coacd_high_poly_u_bracket_coarsened_speed_and_determinism(tmp_path):
    pytest.importorskip("coacd")
    found = decomp.find_coacd()
    assert found is not None

    v_hi, t_hi = _make_dense_u_bracket(n_div=16)  # 78 * 2 * 256 = 39,936 tris
    assert len(t_hi) == 39_936
    m = scene(tmp_path, {"base_link": U_CELLS})
    dae_path = tmp_path / "out" / "meshes" / "base_link.dae"
    with DaeWriter(dae_path, (0.6, 0.6, 0.6, 1.0), 1.0) as w:
        w.add(v_hi, [(0.0, 0.0, 1.0)], [((a, 0), (b, 0), (c, 0)) for a, b, c in t_hi])
        w.close()

    d1 = Diagnostics()
    t0 = time.perf_counter()
    first = decomp.decompose(m, tmp_path / "out", tmp_path / "cache", tmp_path / "build", d1, find=lambda tried=None, tick=None: found)
    elapsed = time.perf_counter() - t0
    assert first is not None and d1.codes() == []
    row = first["links"][0]
    assert row["pieces"] >= 2 and row["ratio"] <= 2.0
    assert elapsed < 15.0

    cache_file = tmp_path / "cache" / "coacd" / f"{row['key']}.json"
    pieces_a = json.dumps(json.loads(cache_file.read_text(encoding="utf-8"))["pieces"])
    cache_file.unlink()

    d2 = Diagnostics()
    second = decomp.decompose(m, tmp_path / "out", tmp_path / "cache", tmp_path / "build", d2, find=lambda tried=None, tick=None: found)
    assert second is not None and d2.codes() == []
    pieces_b = json.dumps(json.loads(cache_file.read_text(encoding="utf-8"))["pieces"])
    assert pieces_b == pieces_a


def test_viewer_full_iife_runs_in_node_across_webgl2_and_webgl1_modes(tmp_path):
    """在 Node vm 沙箱里完整执行内联查看器脚本（覆盖 WebGL2、WebGL1+OES_element_index_uint、WebGL1 无扩展 + >65535 顶点展开）。"""
    meshes_dir = tmp_path / "meshes"
    coll_dir = meshes_dir / "collision"
    coll_dir.mkdir(parents=True)

    v1, n1, t1 = _make_grid_tube_batch(24, 8, 0.04, 0.12, (0.0, 0.0, 0.06))
    with DaeWriter(meshes_dir / "base_link.dae", (0.25, 0.45, 0.75, 1.0), 1.0) as w:
        w.add(v1, n1, t1, rgba=(0.25, 0.45, 0.75, 1.0))
        w.add(v1, n1, t1[:24], rgba=(0.9, 0.7, 0.2, 0.6))
        w.close()
    write_stl(coll_dir / "base_link.c0.stl", [((0.0, 0.0, 0.0), (0.04, 0.0, 0.0), (0.0, 0.04, 0.03))])

    with DaeWriter(meshes_dir / "arm_link.dae", (0.7, 0.4, 0.2, 1.0), 1.0) as w:
        w.add(v1, n1, t1)
        w.close()

    f0 = Frame.identity()
    f1 = Frame.from_xyz_rpy((0.0, 0.0, 120.0), (0.1, 0.2, 0.3))
    links = [
        LinkModel("base_link", f0, None, False, None, collision=True, collision_shape="mesh"),
        LinkModel("arm_link", f1, None, False, None, collision=True, collision_shape="capsule"),
    ]
    joints = [
        JointModel("j_arm", "revolute", "base_link", "arm_link", f1.express_in(f0), (0.0, 1.0, 0.0),
                   Limit(-1.5, 1.5, 10.0, 2.0, False), None, 0.0, False, {}),
    ]
    model = _simple_model("gl_compat_bot", links, joints, ["base_link", "arm_link"],
                          poses=[PoseModel("p0", default=True, joints={"j_arm": 0.35})])
    html_text = web_preview.write_web_preview(model, tmp_path).read_text(encoding="utf-8")
    payload, js_code = _extract_inline_scripts(html_text)

    driver = tmp_path / "run_webgl_modes.js"
    driver.write_text(
        "const fs = require('fs');\n"
        "const vm = require('vm');\n"
        "const d = JSON.parse(fs.readFileSync(process.argv[2], 'utf8'));\n"
        "async function runMode(mode) {\n"
        "  const els = {};\n"
        "  function makeEl(tag) {\n"
        "    const listeners = {};\n"
        "    return {\n"
        "      tagName: tag, textContent: '', style: {}, children: [], disabled: false, checked: true,\n"
        "      clientWidth: 800, clientHeight: 600, width: 800, height: 600, offsetWidth: 80, offsetHeight: 30,\n"
        "      classList: { add(){}, remove(){}, toggle(){} },\n"
        "      appendChild(c){ this.children.push(c); return c; },\n"
        "      addEventListener(ev, fn){ (listeners[ev] = listeners[ev] || []).push(fn); },\n"
        "      getBoundingClientRect(){ return { left: 0, top: 0, width: 800, height: 600 }; },\n"
        "      listeners,\n"
        "    };\n"
        "  }\n"
        "  const shaders = [], drawElemCalls = [], drawArrCalls = [];\n"
        "  let curElemBuf = null;\n"
        "  const gl = {\n"
        "    ARRAY_BUFFER: 1, ELEMENT_ARRAY_BUFFER: 2, STATIC_DRAW: 3, VERTEX_SHADER: 4, FRAGMENT_SHADER: 5,\n"
        "    COMPILE_STATUS: 6, LINK_STATUS: 7, FLOAT: 8, UNSIGNED_SHORT: 5123, UNSIGNED_INT: 5125,\n"
        "    TRIANGLES: 4, LINES: 1, COLOR_BUFFER_BIT: 16, DEPTH_BUFFER_BIT: 32, DEPTH_TEST: 64, LEQUAL: 128,\n"
        "    BLEND: 256, SRC_ALPHA: 512, ONE_MINUS_SRC_ALPHA: 1024, CULL_FACE: 2048, BACK: 4096,\n"
        "    getExtension(name){ return (mode === 'webgl1_uint' && name === 'OES_element_index_uint') ? {} : null; },\n"
        "    createShader(t){ return { t, src: '' }; },\n"
        "    shaderSource(s, src){ s.src = src; shaders.push(src); },\n"
        "    compileShader(){},\n"
        "    getShaderParameter(){ return true; },\n"
        "    getShaderInfoLog(){ return ''; },\n"
        "    createProgram(){ return {}; },\n"
        "    attachShader(){},\n"
        "    linkProgram(){},\n"
        "    getProgramParameter(){ return true; },\n"
        "    getProgramInfoLog(){ return ''; },\n"
        "    getAttribLocation(p, n){ return n === 'aPos' ? 0 : 1; },\n"
        "    getUniformLocation(p, n){ return { n }; },\n"
        "    createBuffer(){ return { data: null }; },\n"
        "    bindBuffer(target, b){ if (target === 2) curElemBuf = b; },\n"
        "    bufferData(target, data){ if (target === 2 && curElemBuf) curElemBuf.data = data; },\n"
        "    useProgram(){}, uniformMatrix4fv(){}, uniformMatrix3fv(){}, uniform3fv(){}, uniform4fv(){},\n"
        "    enableVertexAttribArray(){}, disableVertexAttribArray(){}, vertexAttribPointer(){}, vertexAttrib3f(){},\n"
        "    viewport(){}, clearColor(){}, clear(){}, enable(){}, disable(){}, depthFunc(){}, depthMask(){}, blendFunc(){}, cullFace(){},\n"
        "    drawElements(m, n, type){ drawElemCalls.push({ n, type, bytesPerElem: curElemBuf && curElemBuf.data ? curElemBuf.data.BYTES_PER_ELEMENT : 0 }); },\n"
        "    drawArrays(m, first, n){ drawArrCalls.push({ n }); },\n"
        "  };\n"
        "  const canvas = makeEl('canvas');\n"
        "  canvas.getContext = function(kind) {\n"
        "    if (kind === 'webgl2') return mode === 'webgl2' ? gl : null;\n"
        "    if (kind === 'webgl') return mode !== 'webgl2' ? gl : null;\n"
        "    return null;\n"
        "  };\n"
        "  els['gl'] = canvas;\n"
        "  els['furdf-payload'] = { textContent: d.payload_json };\n"
        "  els['show-coll'] = Object.assign(makeEl('input'), { checked: true });\n"
        "  els['show-marks'] = Object.assign(makeEl('input'), { checked: true });\n"
        "  let rafCb = null;\n"
        "  const sandbox = {\n"
        "    document: { title: '', getElementById(id){ return els[id] || (els[id] = makeEl('div')); }, createElement: makeEl },\n"
        "    window: { devicePixelRatio: 1, addEventListener(){}, requestAnimationFrame(cb){ rafCb = cb; } },\n"
        "    DecompressionStream: mode === 'webgl1_no_uint' ? undefined : globalThis.DecompressionStream,\n"
        "    Response: globalThis.Response, Blob: globalThis.Blob, atob: globalThis.atob,\n"
        "    Float32Array, Uint16Array, Uint32Array, Uint8Array, Int8Array, Math, Promise, JSON, Error, Array, Object,\n"
        "    parseFloat, isFinite,\n"
        "  };\n"
        "  vm.runInNewContext(d.js_code, sandbox);\n"
        "  await new Promise(r => setTimeout(r, 40));\n"
        "  if (els['msg'].textContent) throw new Error(mode + ' viewer error: ' + els['msg'].textContent);\n"
        "  if (rafCb) rafCb();\n"
        "  for (const c of drawElemCalls) {\n"
        "    const wantBytes = c.type === 5123 ? 2 : 4;\n"
        "    if (c.bytesPerElem !== wantBytes) throw new Error(mode + ' IBO element size mismatch: ' + JSON.stringify(c));\n"
        "  }\n"
        "  const is300 = shaders.some(s => s.includes('#version 300 es'));\n"
        "  if ((mode === 'webgl2') !== is300) throw new Error(mode + ' shader version mismatch');\n"
        "  return { drawElems: drawElemCalls.length, drawArrs: drawArrCalls.length };\n"
        "}\n"
        "(async () => {\n"
        "  const out = {};\n"
        "  for (const m of ['webgl2', 'webgl1_uint', 'webgl1_no_uint']) { out[m] = await runMode(m); }\n"
        "  process.stdout.write(JSON.stringify(out));\n"
        "})().catch(e => { console.error(e); process.exit(1); });\n",
        encoding="utf-8",
    )
    in_json = tmp_path / "gl_modes_in.json"
    in_json.write_text(json.dumps({"payload_json": json.dumps(payload), "js_code": js_code}), encoding="utf-8")
    proc = subprocess.run([_node(), str(driver), str(in_json)], capture_output=True, text=True, encoding="utf-8", check=True)
    res = json.loads(proc.stdout)
    for m in ("webgl2", "webgl1_uint", "webgl1_no_uint"):
        assert res[m]["drawElems"] >= 3
        assert res[m]["drawArrs"] >= 3


def test_slim_fast_095_owned_files_use_explicit_utf8_encoding():
    for rel in (
        "Furdf/furdf/core/web_preview.py",
        "Furdf/furdf/core/decomp.py",
        "tests/unit/test_web_preview.py",
        "tests/unit/test_slim_fast_095.py",
    ):
        assert calls_without_encoding(REPO / rel) == [], rel

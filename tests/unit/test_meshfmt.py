import struct
import xml.etree.ElementTree as ET
import pytest
from furdf.core.meshfmt import DaeWriter, dae_text_arrays, read_dae_positions, read_stl, stl_bbox, stl_tri_count, write_obj, write_stl
from helpers.build import cube_dae

TET = [((0, 0, 0), (0, 1, 0), (1, 0, 0)), ((0, 0, 0), (1, 0, 0), (0, 0, 1)), ((0, 0, 0), (0, 0, 1), (0, 1, 0)), ((1, 0, 0), (0, 1, 0), (0, 0, 1))]
ASCII = "solid x\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 2 0 0\nvertex 0 3 0\nendloop\nendfacet\nendsolid x\n"

def test_binary_roundtrip(tmp_path):
    p = tmp_path / "中文 目录" / "a.stl"; p.parent.mkdir()
    assert write_stl(p, TET) == 4 and p.stat().st_size == 84 + 50 * 4
    recs = read_stl(p)
    assert len(recs) == 200 and stl_tri_count(recs) == 4 and stl_bbox(recs) == ((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    (tmp_path / "empty.stl").write_bytes(b"\0" * 80 + struct.pack("<I", 0)); assert read_stl(tmp_path / "empty.stl") == b""

def test_ascii_and_binary_with_solid_header(tmp_path):
    p = tmp_path / "a.stl"; p.write_text(ASCII, encoding="utf-8")
    assert stl_tri_count(read_stl(p)) == 1 and stl_bbox(read_stl(p)) == ((0.0, 0.0, 0.0), (2.0, 3.0, 0.0))
    q = tmp_path / "b.stl"; write_stl(q, TET); q.write_bytes(b"solid binary".ljust(80) + q.read_bytes()[80:])  # 二进制文件头也可能以 solid 开头
    assert stl_tri_count(read_stl(q)) == 4

@pytest.mark.parametrize("damage", ["cut30", "cut150", "ascii"])
def test_truncated_raises_with_file_name(tmp_path, damage):
    p = tmp_path / "t.stl"
    if damage == "ascii": p.write_text(ASCII[:ASCII.index("vertex 0 3 0")], encoding="utf-8")
    else: write_stl(p, TET); p.write_bytes(p.read_bytes()[:-int(damage[3:])])
    with pytest.raises(ValueError, match="t.stl"): read_stl(p)

def test_dae_roundtrip_shared_vertices(tmp_path):
    p = tmp_path / "网格" / "base_link.dae"; p.parent.mkdir()
    w = DaeWriter(p, (0.35, 0.35, 0.38, 1.0), 0.001)
    w.add([(0, 0, 0), (1000, 0, 0), (1000, 1000, 0), (0, 1000, 0)], [(0, 0, 1)], [((0, 0), (1, 0), (2, 0)), ((0, 0), (2, 0), (3, 0))])
    w.add([(0, 0, 500), (1000, 0, 500), (0, 1000, 500)], [(0, 0, -1)], [((0, 0), (2, 0), (1, 0))])
    assert w.close() == 3 and [q.name for q in p.parent.iterdir()] == ["base_link.dae"]  # 临时文件已清掉
    pos, nrm, idx, rgba, unit = dae_text_arrays(p)
    assert [float(v) for v in pos.split()] == [0, 0, 0, 1, 0, 0, 1, 1, 0, 0, 1, 0, 0, 0, 0.5, 1, 0, 0.5, 0, 1, 0.5]  # 两个三角形共用顶点：4 + 3 个
    assert [int(v) for v in idx.split()] == [0, 0, 1, 0, 2, 0, 0, 0, 2, 0, 3, 0, 4, 1, 6, 1, 5, 1]  # 第二批的下标接着第一批
    assert [float(v) for v in nrm.split()] == [0, 0, 1, 0, 0, -1] and rgba == (0.35, 0.35, 0.38, 1.0) and unit == 1.0
    root = ET.parse(p).getroot(); ns = {"c": "http://www.collada.org/2005/11/COLLADASchema"}
    assert root.find("c:asset/c:unit", ns).get("meter") == "1" and root.find(".//c:triangles", ns).get("count") == "3"
    assert "1.000000 0.000000 0.000000" in pos

def test_empty_dae_leaves_no_file(tmp_path):
    assert DaeWriter(tmp_path / "x.dae", (1, 1, 1, 1), 0.001).close() == 0 and list(tmp_path.iterdir()) == []
    good = ([(0, 0, 0), (1, 0, 0), (0, 1, 0)], [(0, 0, 1)], [((0, 0), (1, 0), (2, 0))])
    w = DaeWriter(tmp_path / "x.dae", (1, 1, 1, 1), 0.001)  # add 出错（顶点不是三个数）：abort 清掉临时文件，也不留 .dae
    w.add(*good)
    with pytest.raises(ValueError): w.add([(0, 0)], [(0, 0, 1)], [])
    w.abort(); w.abort(); assert list(tmp_path.iterdir()) == []  # abort 可重复调
    with pytest.raises(ValueError), DaeWriter(tmp_path / "x.dae", (1, 1, 1, 1), 0.001) as w:  # with 形式：出错时自动 abort
        w.add(*good); w.add([(0, 0)], [], [])
    assert list(tmp_path.iterdir()) == []
    w = DaeWriter(tmp_path / "x.dae", (1, 1, 1, 1), 0.001); w.add(*good)  # 拼装中途失败：既不留临时文件，也不留半个 .dae
    real = w._assemble
    def boom(dest):
        real(dest); assert dest.exists(); raise OSError(28, "No space left")  # 半成品已经写出来了
    w._assemble = boom
    with pytest.raises(OSError): w.close()
    assert list(tmp_path.iterdir()) == []
    with DaeWriter(tmp_path / "ok.dae", (1, 1, 1, 1), 0.001) as w: w.add(*good)  # 正常 with：退出时不 abort，close 照常
    assert w.close() == 1 and [q.name for q in tmp_path.iterdir()] == ["ok.dae"]  # 第二次 close 返回同一个数，不重写

    class FullDisk:  # 刷盘失败的文件句柄：真关掉，再报磁盘满
        def __init__(self, fh): self.fh = fh
        def write(self, text): return self.fh.write(text)
        def close(self): self.fh.close(); raise OSError(28, "No space left on device")
    w = DaeWriter(tmp_path / "x.dae", (1, 1, 1, 1), 0.001); w.add(*good); w._f["nrm"] = FullDisk(w._f["nrm"])  # close 时某个句柄刷盘失败
    with pytest.raises(OSError, match="No space left"): w.close()
    assert [q.name for q in tmp_path.iterdir()] == ["ok.dae"] and w._state == "aborted"  # 只剩前面写好的 ok.dae
    with pytest.raises(ValueError): w.close()
    with pytest.raises(ValueError, match="body failed"), DaeWriter(tmp_path / "x.dae", (1, 1, 1, 1), 0.001) as w:  # with 里出错 + 句柄关不掉
        w.add(*good); w._f["idx"] = FullDisk(w._f["idx"]); raise ValueError("body failed")
    assert [q.name for q in tmp_path.iterdir()] == ["ok.dae"]

DAE = ('<?xml version="1.0" encoding="utf-8"?>\n<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">'
       '<asset><unit name="u" meter="%s"/><up_axis>%s</up_axis></asset><library_geometries><geometry id="g"><mesh>'
       '<source id="g-pos"><float_array id="g-pos-a" count="6">10 0 0 0 20 0</float_array></source>'
       '<vertices id="g-vtx"><input semantic="POSITION" source="#g-pos"/></vertices></mesh></geometry></library_geometries>'
       '<library_visual_scenes><visual_scene id="s"><node id="outer"><translate>1 2 3</translate><node id="inner">%s<instance_geometry url="%s"/>'
       '</node></node></visual_scene></library_visual_scenes><scene><instance_visual_scene url="#s"/></scene></COLLADA>\n')  # 手写的小 DAE：两个顶点、两层 node

def test_read_dae_positions_units_and_node_chain(tmp_path):
    p = cube_dae(tmp_path / "cube.dae"); assert dae_text_arrays(p)[4] == 1.0  # DaeWriter 写的：<unit meter="1">，顶点是米
    assert [tuple(round(c, 9) for c in v) for v in read_dae_positions(p)] == [(x, y, z) for x in (-5, 5) for y in (-5, 5) for z in (-5, 5)]  # 读回 mm 的 8 个角点
    q = tmp_path / "mm.dae"; q.write_text(DAE % ("0.001", "Z_UP", "<rotate>0 0 1 90</rotate>", "#g"), encoding="utf-8")
    assert read_dae_positions(q) == [pytest.approx((1, 12, 3)), pytest.approx((-19, 2, 3))]  # 内层绕 z 转 90°，再外层平移 (1, 2, 3)；顺序反了会得 (−2, 11, 3)
    q.write_text(DAE % ("0.01", "Z_UP", "<rotate>0 0 1 90</rotate>", "#g"), encoding="utf-8")
    assert read_dae_positions(q) == [pytest.approx((10, 120, 30)), pytest.approx((-190, 20, 30))]  # 厘米：平移也按单位换，不能只换顶点

@pytest.mark.parametrize("up, xf, url", [("Z_UP", "<lookat>0 0 1 0 0 0 0 1 0</lookat>", "#g"), ("Y_UP", "", "#g"), ("Z_UP", "", "other.dae#g")])
def test_read_dae_rejects_what_it_cannot_place(tmp_path, up, xf, url):  # 不支持的变换、别的朝上轴、外部引用：抛 ValueError，compare_meshes 记成跳过
    p = tmp_path / "x.dae"; p.write_text(DAE % ("0.001", up, xf, url), encoding="utf-8")
    with pytest.raises(ValueError, match="x.dae"): read_dae_positions(p)


def test_dae_triangles_gives_metres_and_vertex_indices(tmp_path):
    from furdf.core.meshfmt import dae_triangles
    verts, tris = dae_triangles(cube_dae(tmp_path / "cube.dae", center=(10, 0, 0), size=10.0))
    assert len(verts) == 8 and tris == [(0, 1, 3)]                  # 索引文本里法向序号不混进来
    assert min(v[0] for v in verts) == pytest.approx(0.005) and max(v[0] for v in verts) == pytest.approx(0.015)
    with pytest.raises(ValueError, match="nope.dae"):
        dae_triangles(tmp_path / "nope.dae")


def test_write_obj_round_trips_vertices_and_triangles(tmp_path):
    verts = [(0.0, 0.0, 0.0), (0.123456789, 0.0, 0.0), (0.0, 1e-7, 0.0), (0.0, 0.0, -2.5), (9.0, 9.0, 9.0)]     # 最后一个顶点没人用
    tris = [(0, 1, 2), (0, 3, 1), (1, 3, 2)]
    p = tmp_path / "x.obj"
    assert write_obj(p, verts, tris) == 3
    vs, fs = [], []
    for line in p.read_text(encoding="utf-8").splitlines():
        t = line.split()
        if t and t[0] == "v":
            vs.append(tuple(float(x) for x in t[1:]))
        elif t and t[0] == "f":
            fs.append(tuple(int(x) - 1 for x in t[1:]))
        else:
            assert not t or t[0] == "#"
    assert [tuple(vs[i]) for tri in fs for i in tri] == [verts[i] for tri in tris for i in tri]    # 1 基索引，坐标不缩放、不丢精度

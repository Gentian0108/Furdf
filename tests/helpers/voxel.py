"""测试用的小网格：单位格子拼成的柱体（格子在 xy 平面，厚度 1），写成 DAE（毫米，单位 0.001）。"""
from fakes.scenes import extra
from furdf.core.meshfmt import DaeWriter
from furdf.core.model import MeshRef
from furdf.core.vec import mat4_identity
from helpers.build import model_of

U_CELLS = [(0, y) for y in range(7)] + [(6, y) for y in range(7)] + [(x, 0) for x in range(1, 6)]     # 7×7 的 U 形，开口朝 +y
CUBE_CELLS = [(0, 0)]


def voxel_mesh(cells, size=10.0):
    cells = set(cells)
    vid: dict = {}
    verts: list = []

    def v(x, y, z):
        k = (x, y, z)
        if k not in vid:
            vid[k] = len(verts)
            verts.append((x * size, y * size, z * size))
        return vid[k]

    tris = []
    for x, y in sorted(cells):
        tris += [(v(x, y, 1), v(x + 1, y, 1), v(x + 1, y + 1, 1)), (v(x, y, 1), v(x + 1, y + 1, 1), v(x, y + 1, 1)),
                 (v(x, y, 0), v(x + 1, y + 1, 0), v(x + 1, y, 0)), (v(x, y, 0), v(x, y + 1, 0), v(x + 1, y + 1, 0))]
        sides = [((x, y - 1), (x, y, 0), (x + 1, y, 0), (x + 1, y, 1), (x, y, 1)),
                 ((x + 1, y), (x + 1, y, 0), (x + 1, y + 1, 0), (x + 1, y + 1, 1), (x + 1, y, 1)),
                 ((x, y + 1), (x + 1, y + 1, 0), (x, y + 1, 0), (x, y + 1, 1), (x + 1, y + 1, 1)),
                 ((x - 1, y), (x, y + 1, 0), (x, y, 0), (x, y, 1), (x, y + 1, 1))]
        for nb, a, b, c, d in sides:
            if nb not in cells:
                a, b, c, d = v(*a), v(*b), v(*c), v(*d)
                tris += [(a, b, c), (a, c, d)]
    return verts, tris


def write_mesh_dae(path, cells=CUBE_CELLS, size=10.0, open_hole=False):
    """写 DAE；open_hole=True 去掉最后一个三角形（网格不封闭）。顶点是毫米，DAE 单位 0.001，所以读出来是米。"""
    verts, tris = voxel_mesh(cells, size)
    if open_hole:
        tris = tris[:-1]
    path.parent.mkdir(parents=True, exist_ok=True)
    w = DaeWriter(path, (1, 1, 1, 1), 0.001)
    w.add(verts, [(0, 0, 1)], [((a, 0), (b, 0), (c, 0)) for a, b, c in tris])
    w.close()
    return path


REF = MeshRef("k", 0, "00001.stl", 1.0, mat4_identity(), False, ("底盘:1",), True)


def scene(tmp_path, cells=None):
    """mj_mix 模型；cells = {link: 格子表}，每个 link 写一个 DAE 并登记网格，其余 link 没有碰撞体。"""
    b, text = extra._mj_mix()
    m, d = model_of(tmp_path, b.build(), text)
    assert m is not None, d.format_text()
    cells = {"base_link": CUBE_CELLS, "wheel_link": CUBE_CELLS} if cells is None else cells
    for n in list(m.plan.meshes):
        m.plan.meshes[n] = []
    for i, (n, c) in enumerate(cells.items()):
        m.plan.meshes[n] = [REF]
        write_mesh_dae(tmp_path / "out" / "meshes" / f"{n}.dae", c, size=10.0 + i)          # 大小各不同：内容一样的网格会共用一份缓存
    return m

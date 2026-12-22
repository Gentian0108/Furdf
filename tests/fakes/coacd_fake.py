"""假的 CoACD：把每个 link 的网格包围盒当成唯一一块，不冒充真的分解。按 decomp.PROBE_SRC 的约定读写（命令末尾两项是参数 json 和结果 json）。"""
import json
from pathlib import Path
from types import SimpleNamespace

FAKE_VERSION = "0.0-fake"
calls: list[list[str]] = []                                  # 每次 fake_run 的命令；fake_coacd 夹具每个测试开头清空


def fake_find(tried=None, tick=None):
    return ["fake-python"], FAKE_VERSION


def read_obj(path):
    verts, faces = [], []
    for line in Path(path).read_text(encoding="utf-8").splitlines():
        t = line.split()
        if t and t[0] == "v":
            verts.append([float(x) for x in t[1:4]])
        elif t and t[0] == "f":
            faces.append([int(x.split("/")[0]) - 1 for x in t[1:4]])
    return verts, faces


def volume_and_closed(verts, faces):
    vol, edges = 0.0, {}
    for a, b, c in faces:
        p, q, r = verts[a], verts[b], verts[c]
        vol += (p[0] * (q[1] * r[2] - q[2] * r[1]) + p[1] * (q[2] * r[0] - q[0] * r[2]) + p[2] * (q[0] * r[1] - q[1] * r[0])) / 6.0
        for e in ((a, b), (b, c), (c, a)):
            k = tuple(sorted(e))
            edges[k] = edges.get(k, 0) + 1
    return abs(vol), bool(edges) and all(n == 2 for n in edges.values())


_BOX = [[0, 2, 1], [1, 2, 3], [4, 5, 6], [5, 7, 6], [0, 1, 4], [1, 5, 4],
             [2, 6, 3], [3, 6, 7], [0, 4, 2], [2, 4, 6], [1, 3, 5], [3, 7, 5]]    # 顶点序号 = x*4 + y*2 + z（0 或 1 取 min / max）
BOX_FACES = [[a, c, b] for a, b, c in _BOX]                  # 反过来，法向朝外


def fake_run(cmd, *, cwd=None, timeout=None, tick=None, platform=None, env=None):
    calls.append(list(cmd))
    args = json.loads(Path(cmd[-2]).read_text(encoding="utf-8"))
    verts, faces = read_obj(args["obj"])
    lo = [min(v[i] for v in verts) for i in range(3)]
    hi = [max(v[i] for v in verts) for i in range(3)]
    box = [[(hi, lo)[1 - ((n >> (2 - i)) & 1)][i] for i in range(3)] for n in range(8)]
    mesh_m3, closed = volume_and_closed(verts, faces)
    m3 = (hi[0] - lo[0]) * (hi[1] - lo[1]) * (hi[2] - lo[2])
    res = {"coacd_version": FAKE_VERSION, "mesh_m3": mesh_m3 if closed else None, "seconds": 0.0,
           "pieces": [{"verts": box, "faces": BOX_FACES, "m3": m3}]}
    Path(cmd[-1]).write_text(json.dumps(res), encoding="utf-8")
    return SimpleNamespace(returncode=0, stdout="", stderr="")

"""结构清单（§8.1 的字典）的宽松比较：不看编号和顺序，只看内容。"""


PHYS_TOL = 1e-9


def _same(a, b, tol, where):
    if isinstance(b, bool) or not isinstance(b, (int, float)):
        if isinstance(b, (list, tuple)):
            assert isinstance(a, (list, tuple)) and len(a) == len(b), f"{where}：长度或类型不同：{a!r} ≠ {b!r}"
            for i, (x, y) in enumerate(zip(a, b)):
                _same(x, y, tol, f"{where}[{i}]")
        elif isinstance(b, dict):
            assert isinstance(a, dict) and set(a) == set(b), f"{where}：键不同：{sorted(a) if isinstance(a, dict) else a!r} ≠ {sorted(b)}"
            for k in b:
                _same(a[k], b[k], None if k in ("phys", "physics") else tol, f"{where}.{k}")
        else:
            assert a == b, f"{where}：{a!r} ≠ {b!r}"
    else:
        limit = PHYS_TOL * (1.0 + abs(b)) if tol is None else tol          # tol=None：物理属性，相对 1e-9、绝对 1e-9
        assert isinstance(a, (int, float)) and not isinstance(a, bool) and abs(a - b) <= limit, f"{where}：{a!r} ≠ {b!r}"


def _geo(items, size_key):
    return sorted(items, key=lambda c: (round(c[size_key], 6), [round(v, 6) for v in c["origin"]]))


def _norm(d):
    keys = {cid: c["key"] for cid, c in d["components"].items()}
    comps = {}
    for c in d["components"].values():
        bodies = {b["index"]: dict(b, cylinders=_geo(b["cylinders"], "radius"), planes=_geo(b["planes"], "area")) for b in c["bodies"]}
        comps[c["key"]] = {"revision": c["revision"], "name": c["name"], "bodies": bodies}
    by_id = {i["id"]: i for i in d["instances"]}
    insts = {}
    for i in d["instances"]:
        path = tuple(i["path"])
        assert path not in insts, f"实例路径重复：{list(path)}"
        parent = None if i["parent"] is None else list(by_id[i["parent"]]["path"])
        insts[path] = {k: v for k, v in i.items() if k not in ("id", "parent", "component")} | {"parent": parent, "component": keys[i["component"]]}
    doc = {k: v for k, v in d["document"].items() if k != "fingerprint"}
    rest = {k: v for k, v in d.items() if k not in ("components", "instances", "document", "tool_version")}
    return comps, insts, doc, rest


def assert_structure_close(got: dict, want: dict, tol: float = 1e-6) -> None:
    """组件按 key 对，实例按 path 对（parent 换成父实例的 path，component 换成组件的 key），实体按 index 对；
    圆柱、平面先按（半径或面积，origin）排序再逐个比；数字差 ≤ tol。不比 document.fingerprint 和 tool_version。"""
    gc, gi, gd, gr = _norm(got)
    wc, wi, wd, wr = _norm(want)
    assert set(gc) == set(wc), f"组件 key 不同：{sorted(gc)} ≠ {sorted(wc)}"
    for k in wc:
        _same(gc[k], wc[k], tol, f"组件 {k}")
    assert set(gi) == set(wi), f"实例路径不同：{sorted(gi)} ≠ {sorted(wi)}"
    for p in wi:
        _same(gi[p], wi[p], tol, f"实例 {list(p)}")
    _same(gd, wd, tol, "document")
    _same(gr, wr, tol, "顶层")

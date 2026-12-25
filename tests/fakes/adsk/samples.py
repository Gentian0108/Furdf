"""假 Fusion 的样例结构清单（§8.1 的字典，mm）。每次调用返回新的深拷贝。"""
import copy

_BRACKET = {"name": "实体1", "visible": True, "bbox": [[0, 0, 0], [10, 20, 30]],
            "cylinders": [{"radius": 5.0, "origin": [5, 10, 0], "axis": [0, 0, 1], "t_min": 0.0, "t_max": 30.0, "area": 942.4778}],
            "planes": [{"origin": [5, 10, 0], "normal": [0, 0, -1], "area": 200.0}], "truncated": False, "phys": None}
_ID = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]
_BRACKET_POSE = [0, -1, 0, 100, 1, 0, 0, 0, 0, 0, 1, 50, 0, 0, 0, 1]


def _inst(id, parent, component, name, path, transform):
    return {"id": id, "parent": parent, "component": component, "name": name, "path": path, "transform": transform,
            "mirrored": False, "visible": True, "effective_visible": True}


def _at(x, base=_ID):
    """base 的位姿，平移的 x 分量换成 x（mm）。"""
    return base[:3] + [x] + base[4:]


_DEMO = {
    "format": "furdf.structure", "version": 2, "tool_version": "0.2.0",
    "document": {"name": "demo", "saved": True, "dirty": False, "data_id": "urn:fake:1", "version_number": 12, "fingerprint": "fp1",
                 "default_material": None, "physics": None},
    "components": {
        "c0": {"key": "k0", "revision": "r0", "name": "demo", "bodies": []},
        "c1": {"key": "k1", "revision": "r1", "name": "支架", "bodies": [dict(_BRACKET, index=0)]},
    },
    "instances": [_inst(0, None, "c0", "", [], _ID), _inst(1, 0, "c1", "支架:1", ["支架:1"], _BRACKET_POSE)],
    "fusion_joints": [],
    "rigid_groups": [],
}


def demo() -> dict:
    return copy.deepcopy(_DEMO)


def _plain(name, bbox, visible=True):
    return {"name": name, "visible": visible, "bbox": bbox, "cylinders": [],
            "planes": [{"origin": [bbox[0][0], 0.0, 0.0], "normal": [-1, 0, 0], "area": 4.0}], "truncated": False, "phys": None}


def five() -> dict:
    """demo() 加：根组件一个实体；c1 的「实体2」；c2「螺钉」引用 4 次；c3「暗件」一个隐藏实体。
    5 个「组件 × 实体」：(k0,0) (k1,0) (k1,1) (k2,0) (k3,0)。"""
    d = copy.deepcopy(_DEMO)
    d["components"]["c0"]["bodies"] = [dict(_plain("底板", [[0, 0, 0], [100, 100, 5]]), index=0)]
    d["components"]["c1"]["bodies"].append(dict(_plain("实体2", [[0, 0, 0], [5, 5, 5]]), index=1))
    d["components"]["c2"] = {"key": "k2", "revision": "r2", "name": "螺钉", "bodies": [dict(_plain("实体1", [[0, 0, 0], [3, 3, 12]]), index=0)]}
    d["components"]["c3"] = {"key": "k3", "revision": "r3", "name": "暗件",
                             "bodies": [dict(_plain("实体1", [[0, 0, 0], [10, 10, 10]], visible=False), index=0)]}
    ins = d["instances"]
    ins.append(_inst(2, 0, "c2", "螺钉:1", ["螺钉:1"], _at(20)))
    ins.append(_inst(3, 0, "c2", "螺钉:2", ["螺钉:2"], _at(40)))
    ins.append(_inst(4, 1, "c2", "螺钉:3", ["支架:1", "螺钉:3"], _at(105, _BRACKET_POSE)))
    ins.append(_inst(5, 1, "c2", "螺钉:4", ["支架:1", "螺钉:4"], _at(110, _BRACKET_POSE)))
    ins.append(_inst(6, 0, "c3", "暗件:1", ["暗件:1"], _at(60)))
    return d

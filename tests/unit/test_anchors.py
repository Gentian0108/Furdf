import math

import pytest

from fakes.context import FakeContext
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core.diag import Diagnostics
from furdf.core.kinds.anchors import resolve_anchor
from furdf.core.names import parse_pattern
from furdf.core.structure import Target
from helpers.geom import near

W = "joint[j1].axis"
H1, H2 = "轴承座:1", "轴承座:2"


def make_ctx():
    sb = SceneBuilder("台架")
    housing = sb.component("轴承座", [box((60, 60, 20), center=(0, 0, 10)), cyl(12.5, 20, center=(0, 0, 10), name="孔", split=True),
                                    cyl(4, 20, center=(20, 20, 10), name="销孔"), cyl(10, 30, center=(0, 0, 35), name="凸台")])
    twin = sb.component("双孔板", [cyl(6, 10, center=(-15, 0, 0)), cyl(6.004, 10, center=(15, 0, 0), name="实体2")])
    sb.place(housing, xyz=(100, 0, 50))                            # 1 轴承座:1
    sb.place(housing, xyz=(-100, 0, 50), mirror="x")               # 2 轴承座:2，镜像
    sb.place(twin, xyz=(0, 200, 0))                                # 3 双孔板:1
    return FakeContext(sb.build())


def A(spec, default=None):
    ctx = make_ctx()
    return resolve_anchor(spec, ctx, W, default), ctx.diags


def test_part_origin_and_bbox():
    r, d = A({"feature": "part_origin", "part": H1})
    assert r.point == (100.0, 0.0, 50.0) and r.axis is None and r.frame.z == (0.0, 0.0, 1.0) and r.target == Target(1, None)
    assert r.mirrored is False and near(r.center, (100, 0, 75)) and d.items == []
    assert near(A({"feature": "bbox_center", "part": H1})[0].point, (100, 0, 75))
    r = A({"feature": "bbox_center", "part": H1, "bbox_face": "+z"})[0]
    assert near(r.point, (100, 0, 100)) and near(r.axis, (0, 0, 1))
    r = A({"feature": "bbox_center", "bbox_face": "-x"}, default=parse_pattern(H1, W, Diagnostics()))[0]     # 没写 part：用 default_part
    assert near(r.point, (70, 0, 75)) and near(r.axis, (-1, 0, 0))
    # bbox_about：外壳 + 只伸向 +x 的接插件 + 顶盖圆柱（轴线在 x = 0）
    sb = SceneBuilder("插件台")
    sb.place(sb.component("插接件", [box((60, 60, 20), center=(0, 0, 10), name="壳"), box((10, 10, 10), center=(35, 0, 10), name="插头"),
                                   cyl(20, 10, center=(0, 0, 25), name="顶盖")]), xyz=(100, 0, 50))
    tilted = cyl(20, 10, center=(0, 0, 25)); tilted["cylinders"][0]["axis"] = [math.sin(math.radians(5)), 0.0, math.cos(math.radians(5))]
    sb.place(sb.component("斜盖件", [box((60, 60, 20), center=(0, 0, 10)), tilted]), xyz=(0, 300, 0))
    sb.place(sb.component("无圆柱", [box((60, 60, 20), center=(0, 0, 10))]), xyz=(0, 600, 0))
    def B(spec):
        ctx = FakeContext(sb.build()); return resolve_anchor(spec, ctx, W, None), ctx.diags
    P = "插接件:1"
    assert near(B({"feature": "bbox_center", "part": P})[0].point, (105, 0, 65))                        # 不写 bbox_about：整个包围盒，旧结果不变
    r = B({"feature": "bbox_center", "part": P, "bbox_about": "largest_cylinder"})[0]
    assert near(r.point, (100, 0, 65)) and near(r.center, (100, 0, 65)) and r.axis is None
    r = B({"feature": "bbox_center", "part": P, "bbox_about": "largest_cylinder", "bbox_face": "-x"})[0]
    assert near(r.point, (70, 0, 65)) and near(r.axis, (-1, 0, 0))                                      # 只剩 ±30，不再被插头带到 ±35
    r = B({"feature": "bbox_center", "part": P, "bbox_about": "largest_cylinder", "bbox_face": "-z"})[0]
    assert near(r.point, (100, 0, 50)) and near(r.axis, (0, 0, -1))
    r, d = B({"feature": "bbox_center", "part": P, "bbox_about": "bottom"})
    assert r is None and d.codes() == ["E108"] and d.items[0].where == W + ".bbox_about"
    assert B({"feature": "bbox_center", "part": "无圆柱:1", "bbox_about": "largest_cylinder"})[1].codes() == ["E301"]
    assert B({"feature": "bbox_center", "part": "斜盖件:1", "bbox_about": "largest_cylinder"})[1].codes() == ["E304"]   # 轴线斜了 5°
    assert B({"feature": "plane", "part": P, "bbox_about": "largest_cylinder"})[1].codes() == ["E103"]     # 别的锚点不认这个键


def test_cylinder_selection():
    r, d = A({"feature": "cylinder", "part": H1, "radius_mm": 4})
    assert near(r.point, (120, 20, 60)) and near(r.axis, (0, 0, 1)) and d.items == []
    assert near(A({"feature": "cylinder", "part": H1, "radius_mm": 4, "at": "end_a"})[0].point, (120, 20, 50))
    assert near(A({"feature": "cylinder", "part": H1, "radius_mm": 4, "at": "end_b"})[0].point, (120, 20, 70))
    assert near(A({"feature": "cylinder", "part": H1, "radius_mm": 12.53})[0].point, (100, 0, 60))            # 半径容差 0.05 mm
    r, d = A({"feature": "largest_cylinder", "part": H1})                                                    # 拆成两半的孔先合并，不算歧义
    assert near(r.point, (100, 0, 60)) and d.items == []
    assert near(A({"feature": "cylinder", "part": H1, "pick": "largest", "at": "front"})[0].point, (100, 0, 50))   # 离包围盒中心远的那端
    r, d = A({"feature": "cylinder", "part": H1})
    assert r is None and d.codes() == ["E302"] and len(d.items[0].candidates) == 3
    r, d = A({"feature": "cylinder", "part": H1, "radius_mm": 13})
    assert r is None and d.codes() == ["E301"] and d.items[0].candidates[0] == "半径 12.50 mm，长 20.00 mm，中心 (100.00, 0.00, 60.00)"


def test_tied_largest_is_ambiguous_not_first_wins():               # Review Focus 2
    r, d = A({"feature": "largest_cylinder", "part": "双孔板"})                                              # 半径 6 和 6.004：并列
    assert r is None and d.codes() == ["E302"] and d.items[0].where == W and len(d.items[0].candidates) == 2
    r, d = A({"feature": "largest_cylinder", "part": {"name": "双孔板", "body": "实体2"}})                    # 指到实体就不歧义
    assert near(r.point, (15, 200, 0)) and r.target == Target(3, 1) and d.items == []
    assert A({"feature": "cylinder", "part": {"name": "双孔板", "body": "实体2"}, "at": "front"})[1].codes() == ["E302"]   # 两端一样远
    assert A({"feature": "largest_plane", "part": H1})[1].codes() == ["E302"]                                # 上下两个 60×60 的面并列


def test_planes_and_point():
    r, d = A({"feature": "largest_plane", "part": H1, "facing": "up"})
    assert near(r.point, (100, 0, 70)) and near(r.axis, (0, 0, 1)) and d.items == []
    r, d = A({"feature": "plane", "part": H1, "facing": "down"})
    assert r is None and d.codes() == ["E302"] and len(d.items[0].candidates) == 4
    r, d = A({"feature": "point", "xyz_mm": [1, 2, 3]})
    assert r.point == (1.0, 2.0, 3.0) and (r.axis, r.frame, r.target, r.center, r.mirrored) == (None, None, None, None, False)
    assert A({"feature": "point", "xyz_m": [0.001, 0.002, 0.003]})[0].point == pytest.approx((1.0, 2.0, 3.0))
    assert A({"feature": "point"})[1].codes() == ["E110"]


def test_mirrored_part_rules():
    r, d = A({"feature": "part_origin", "part": H2})
    assert r is None and d.codes() == ["E303"]
    r, d = A({"feature": "bbox_center", "part": H2})
    assert near(r.point, (-100, 0, 75)) and r.mirrored is True and d.codes() == ["I302"]
    r, d = A({"feature": "cylinder", "part": H2, "radius_mm": 4})
    assert near(r.point, (-120, 20, 60)) and near(r.axis, (0, 0, 1)) and d.codes() == ["I302"]


def test_spec_errors_are_located():
    r, d = A({"feature": "cylindr", "part": H1})
    assert r is None and d.codes() == ["E108"] and d.items[0].where == W + ".feature" and "cylinder" in d.items[0].candidates
    assert A({"part": H1})[1].codes() == ["E110"]
    r, d = A({"feature": "cylinder"})
    assert d.codes() == ["E110"] and d.items[0].where == W + ".part"
    assert A({"feature": "cylinder", "part": H1, "raduis_mm": 4})[1].codes() == ["E103"]
    assert A({"feature": "cylinder", "part": H1, "radius": 4})[1].codes() == ["E106"]
    assert A({"feature": "cylinder", "part": H1, "at": "middle"})[1].codes() == ["E108"]
    assert A({"feature": "bbox_center", "part": H1, "bbox_face": "top"})[1].codes() == ["E108"]
    assert A({"feature": "bbox_center", "part": H1, "parts": [H1]})[1].codes() == ["E103"]  # parts 只在 centroid 的 of 里
    assert A({"feature": "cylinder", "part": "不存在"})[1].codes() == ["E201"]          # 找零件的错由上下文报，这里不重复
    assert A({"feature": "cylinder", "part": "轴承座*"})[1].codes() == ["E202"]

import math
import pytest
from fakes.context import FakeContext
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core.diag import Diagnostics
from furdf.core.kinds.directions import has_explicit_sign, resolve_axis_line, resolve_direction
from furdf.core.kinds.origins import resolve_origin
from furdf.core.names import parse_pattern
from furdf.core.vec import Line
from helpers.geom import near
C30, S30 = math.cos(math.radians(30)), math.sin(math.radians(30))
BARREL = {"feature": "largest_cylinder", "part": "云台:1"}
def make_ctx(**kw):
    sb = SceneBuilder("小车"); wheel = sb.component("轮", [cyl(30, 20, axis="y")])
    for x, y in [(100, 80), (100, -80), (-100, 80), (-100, -80)]:
        sb.place(wheel, xyz=(x, y, 20))
    head = sb.component("云台", [box((40, 40, 40), center=(0, 0, 20)), cyl(10, 30, axis="x", center=(35, 0, 20), name="镜筒")])
    sb.place(head, xyz=(0, 0, 100), rpy_deg=(0, 0, 30))
    sb.place(sb.component("插头", [box((10, 10, 10))]), xyz=(0, -50, 120))
    sb.place(head, xyz=(0, 0, 300), mirror="y")
    return FakeContext(sb.build(), **kw)
def O(spec, **kw):
    ctx = make_ctx()
    return resolve_origin(spec, ctx, "joint[j1].origin", **kw), ctx.diags
def D(spec, ctx=None, **kw):
    ctx = ctx or make_ctx()
    return resolve_direction(spec, ctx, "sensor[cam_link].axes.x", **kw), ctx.diags
def X(spec):
    ctx = make_ctx()
    return resolve_axis_line(spec, ctx, "joint[j1].axis"), ctx.diags
def test_origin_three_forms():
    assert O({"feature": "part_origin", "part": "云台:1"})[0] == (0.0, 0.0, 100.0)
    p, d = O({"from": "centroid", "of": {"feature": "bbox_center", "parts": ["轮"]}})
    assert near(p, (0, 0, 20)) and d.items == []
    p, d = O({"from": "centroid", "of": {"feature": "largest_cylinder", "parts": ["轮"]}})  # 四个轮子圆柱中心 (±100, ±80, 20) 的平均
    assert near(p, (0, 0, 20)) and d.items == []; line = Line((5.0, 5.0, 0.0), (0.0, 0.0, 1.0))
    assert near(O({"on_axis_at": {"feature": "bbox_center", "part": "插头"}}, axis_line=line)[0], (5, 5, 120))
    assert O({"on_axis_at": {"feature": "bbox_center", "part": "插头"}})[1].codes() == ["E305"]
    assert O({"from": "centroid", "of": {"feature": "bbox_center", "parts": ["不存在"]}})[1].codes() == ["E201"]  # 由 find_all 报，不另报
    assert O({"from": "median", "of": {"feature": "point", "xyz_mm": [0, 0, 0]}})[1].codes() == ["E108"]
    assert O({})[1].codes() == ["E108"] and O({"feature": "point", "xyz_mm": [0, 0, 0], "on_axis_at": {}})[1].codes() == ["E111"]
    for bad in ([], "轮", 3):
        assert O({"from": "centroid", "of": {"feature": "bbox_center", "parts": bad}})[1].codes() == ["E111"]
def test_direction_words_follow_front_and_up():
    got = [D(w)[0] for w in ("up", "down", "front", "back", "left", "right", "+X", "-Y", "+Z")]
    assert got == [(0, 0, 1), (0, 0, -1), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (1, 0, 0), (0, -1, 0), (0, 0, 1)]
    yup = make_ctx(front=(1.0, 0.0, 0.0), up=(0.0, 1.0, 0.0))
    assert D("up", yup)[0] == (0, 1, 0) and D("left", yup)[0] == (0, 0, -1) and D("+Z", yup)[0] == (0, 0, 1)
    r, d = D("upp")
    assert r is None and d.codes() == ["E108"] and "up" in d.items[0].candidates
    assert D({"vector": [0, 3, 4]})[0] == pytest.approx((0.0, 0.6, 0.8))
    assert D({"vector": [0, 0, 0]})[1].codes() == ["E304"] and D({"vector": [math.nan, 0, 0]})[1].codes() == ["E111"]
def test_cylinder_axis_needs_a_sign():  # Review Focus 3
    r, d = D(BARREL)
    assert r is None and d.codes() == ["E304"] and "sense" in d.items[0].hint
    assert near(D(dict(BARREL, sense="outward"))[0], (C30, S30, 0))
    assert near(D(dict(BARREL, sense="inward"))[0], (-C30, -S30, 0))
    assert near(D(dict(BARREL, direction="back"))[0], (-C30, -S30, 0))
    assert D(dict(BARREL, sense="outward", direction="up"))[1].codes() == ["E111"]
    assert D(dict(BARREL, direction="up"))[1].codes() == ["E304"]
    assert D({"feature": "largest_cylinder", "part": "轮:1", "sense": "outward"})[1].codes() == ["E304"]
    r, d = D({"feature": "largest_plane", "part": "插头", "facing": "up"})
    assert near(r, (0, 0, 1)) and d.items == []
    assert D({"feature": "point", "xyz_mm": [0, 0, 0]})[1].codes() == ["E108"]
def test_toward_away_and_own_axis():
    at, n = (0.0, 0.0, 100.0), math.hypot(50, 20)
    assert near(D({"toward": {"part": "插头"}}, at=at)[0], (0, -50 / n, 20 / n))
    assert near(D({"away_from": {"part": "插头"}}, at=at)[0], (0, 50 / n, -20 / n))
    assert D({"toward": {"part": "插头"}})[1].codes() == ["E304"]
    head = parse_pattern("云台:1", "w", Diagnostics())
    assert near(D({"nearest_own_axis": "front"}, default_part=head)[0], (C30, S30, 0))
    assert near(D({"nearest_own_axis": "left"}, default_part=head)[0], (-S30, C30, 0))
    assert near(D({"nearest_own_axis": "down"}, default_part=head)[0], (0, 0, -1))
    tie = {"vector": [math.cos(math.radians(75)), math.sin(math.radians(75)), 0]}
    assert D({"nearest_own_axis": tie}, default_part=head)[1].codes() == ["E302"]
    assert D({"nearest_own_axis": "front", "part": "云台:2"})[1].codes() == ["E303"]
    assert D({"nearest_own_axis": "front"})[1].codes() == ["E110"] and D({"sideways": 1})[1].codes() == ["E108"]
    assert near(D({"nearest_own_axis": {"away_from": {"part": "插头"}}}, default_part=head, at=at)[0], (-S30, C30, 0))  # 嵌套的方向拿到 at
    assert near(D({"nearest_own_axis": {"feature": "largest_cylinder", "sense": "outward"}}, default_part=head)[0], (C30, S30, 0))
def test_axis_line():
    assert X("+X")[0] == ((1, 0, 0), None) and X({"vector": [0, 0, 2]})[0] == ((0, 0, 1), None) and X("up")[0] == ((0, 0, 1), None)
    (a, p), d = X({"feature": "largest_cylinder", "part": "轮:1"})  # 没写 direction：按面里存的方向原样返回，正负留给解析阶段的默认规则
    assert near(a, (0, 1, 0)) and near(p, (100, 80, 20)) and d.items == []
    assert near(X({"feature": "largest_cylinder", "part": "轮:1", "direction": "right"})[0][0], (0, -1, 0))
    assert X({"feature": "largest_cylinder", "part": "轮:1", "direction": "up"})[1].codes() == ["E304"]
    assert X({"toward": {"part": "插头"}})[1].codes() == ["E108"] and X({"feature": "point", "xyz_mm": [0, 0, 0]})[1].codes() == ["E108"]
    assert near(X(dict(BARREL, sense="inward"))[0][0], (-C30, -S30, 0))
    assert X({"nearest_own_axis": "front", "part": "云台:1"})[1].codes() == ["E108"]
    specs = ("+X", {"vector": [0, 0, 1]}, {"feature": "cylinder"}, {"feature": "cylinder", "direction": "up"}, {"feature": "cylinder", "sense": "outward"})
    assert [has_explicit_sign(s) for s in specs] == [True, True, False, True, True]

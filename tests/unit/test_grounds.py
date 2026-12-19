import tomllib
from furdf.core import kinds, schema
from furdf.core.diag import Diagnostics
from furdf.core.kinds.grounds import GroundSpec, ground_height, parse_ground
UP = (0.0, 0.0, 1.0)
def G(value):
    d = Diagnostics()
    return parse_ground(value, "base.ground", d), d
def test_four_ground_forms():
    assert G("lowest_point")[0] == GroundSpec("lowest_point", (), None) and G("none")[0] == GroundSpec("none", (), None)
    assert G({"height_mm": -16.9})[0] == GroundSpec("height", (), -16.9) and G({"height_m": 0.25})[0] == GroundSpec("height", (), 250.0)
    g = G({"lowest_of": ["轮*", {"name": "履带+托轮"}]})[0]
    assert g.kind == "lowest_of" and [p.segments for p in g.patterns] == [("轮*",), ("履带+托轮",)] and g.height_mm is None
def test_ground_errors():
    r, d = G("lowest")
    assert r is None and d.codes() == ["E108"] and d.items[0].where == "base.ground" and "lowest_point" in d.items[0].candidates
    assert G({"lowest_of": []})[1].codes() == ["E111"] and G({"lowest_of": "轮*"})[1].codes() == ["E111"] and G(3)[1].codes() == ["E111"]
    assert G({"height": -16.9})[1].codes() == ["E106"] and G({"height_mm": 1, "lowest_of": ["a"]})[1].codes() == ["E111"]
    assert G({"hight_mm": 1})[1].codes() == ["E103"] and G({})[1].codes() == ["E108"]
def test_ground_height():
    assert ground_height(G("none")[0], -16.9226, UP) is None
    assert ground_height(G("lowest_point")[0], -16.9226, UP) == -16.9226
    assert ground_height(G({"lowest_of": ["轮*"]})[0], -3.0, UP) == -3.0
    assert ground_height(G("lowest_point")[0], None, UP) is None
    assert ground_height(G({"height_mm": -16.9})[0], -99.0, UP) == -16.9
    assert ground_height(G({"height_mm": -16.9})[0], None, (0.0, 1.0, 0.0)) == -16.9
def test_every_kind_is_registered_documented_and_has_a_parsable_example():
    expected = {"anchor": ["part_origin", "bbox_center", "cylinder", "largest_cylinder", "plane", "largest_plane", "point"],
                "origin": ["anchor", "on_axis_at", "centroid"],
                "direction": ["design_axis", "vector", "anchor_axis", "toward", "away_from", "nearest_own_axis"],
                "joint_type": ["fixed", "revolute", "continuous", "prismatic"],
                "ground": ["lowest_point", "lowest_of", "height", "none"]}
    for cat, names_ in expected.items():
        assert list(schema.kinds(cat)) == names_
        for k in schema.kinds(cat).values():
            assert k.doc and tomllib.loads(k.example), (cat, k.name)
    off = [(c, n) for c in expected for n, k in schema.kinds(c).items() if not k.valid_on_mirrored]
    assert off == [("anchor", "part_origin"), ("direction", "nearest_own_axis")]
    ref = schema.render_reference()
    pos = [ref.index(h) for h in ("## 锚点（anchor）", "## 原点写法（origin）", "## 轴向写法（direction）", "## 关节类型（joint_type）", "## 地面取法（ground）")]
    assert pos == sorted(pos) and "### `largest_cylinder`" in ref and "`height_mm` / `height_m`" in ref

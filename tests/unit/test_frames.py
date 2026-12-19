import math

import pytest

from furdf.core.diag import Diagnostics
from furdf.core.frames import FrameNote, apply_offset, build_frame, frame_from_z
from furdf.core.vec import Frame
from helpers.geom import near

O = (10.0, 20.0, 30.0)
W = "sensor[cam_link].axes"
X, Y, Z = (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)


def B(axes, keep=None):
    d = Diagnostics()
    return build_frame(O, axes, keep, W, d), d


def tilt(deg):
    return (math.sin(math.radians(deg)), 0.0, math.cos(math.radians(deg)))


def test_two_orthogonal_axes_complete_the_third():
    (f, note), d = B({"x": (2.0, 0.0, 0.0), "z": (0.0, 0.0, 5.0)})
    assert (f.origin, f.x, f.y, f.z) == (O, X, Y, Z) and note == FrameNote("x", None, 0.0, "y") and d.items == []
    unit = {"x": Z, "y": X, "z": Y}
    for given, third in [(("x", "y"), "z"), (("y", "z"), "x"), (("z", "x"), "y"), (("y", "x"), "z")]:
        (f, note), _ = B({k: unit[k] for k in given})
        assert (f.x, f.y, f.z) == (Z, X, Y) and (note.kept, note.completed) == (given[0], third)


def test_keep_and_adjustment_notes():
    (f, note), d = B({"x": X, "z": tilt(0.5)})
    assert near(f.z, Z) and near(f.y, Y) and (note.kept, note.adjusted, note.completed) == ("x", "z", "y") and note.adjust_deg == pytest.approx(0.5)
    assert [(i.code, i.where) for i in d.items] == [("I301", W)] and d.items[0].message == "保 x，调 z 0.50°，补 y"
    (f, note), d = B({"x": X, "z": tilt(1.5)}, keep="z")
    assert near(f.z, tilt(1.5)) and near(f.x, (math.cos(math.radians(1.5)), 0, -math.sin(math.radians(1.5)))) and near(f.y, Y)
    assert (note.kept, note.adjusted) == ("z", "x") and note.adjust_deg == pytest.approx(1.5)
    assert d.codes() == ["W301", "I301"] and d.items[1].message == "保 z，调 x 1.50°，补 y"


def test_three_axes_and_errors():
    (f, note), d = B({"z": Z, "x": X, "y": Y})
    assert (f.x, f.y, f.z) == (X, Y, Z) and note == FrameNote("z", None, 0.0, None) and d.items == []
    (f, note), d = B({"z": Z, "x": tilt(88.0), "y": Y})
    assert near(f.x, X) and note.adjust_deg == pytest.approx(2.0) and d.codes() == ["W301", "I301"] and d.items[1].message == "保 z，调 x 2.00°"
    assert B({"z": Z, "x": X, "y": (0.0, -1.0, 0.0)})[1].codes() == ["E304"]
    assert B({"x": X})[1].codes() == ["E306"] and B({})[1].codes() == ["E306"]
    assert B({"x": X, "z": (1.0, 0.0, 0.0005)})[1].codes() == ["E304"]
    assert B({"x": X, "z": (-1.0, 0.0, 0.0)})[1].codes() == ["E304"] and B({"x": (0.0, 0.0, 0.0), "z": Z})[1].codes() == ["E304"]
    r, d = B({"x": X, "z": Z}, keep="y")
    assert r is None and d.codes() == ["E111"] and d.items[0].where == W + ".keep"


def test_frame_from_z_and_offset():
    f = frame_from_z(O, (0.0, 0.0, 2.0), X, Y)
    assert (f.origin, f.x, f.y, f.z) == (O, X, Y, Z)
    s = math.sqrt(0.5)
    f = frame_from_z(O, (s, 0.0, s), X, Y)
    assert near(f.x, (s, 0, -s)) and near(f.y, Y) and near(f.z, (s, 0, s))
    f = frame_from_z(O, X, X, Y)
    assert near(f.x, Y) and near(f.y, Z) and near(f.z, X)
    base = Frame(O, Y, Z, X)
    moved = apply_offset(base, ((0.0, 0.0, 47.0), (0.0, 0.0, 0.0)))
    assert near(moved.origin, (57, 20, 30)) and near(moved.x, base.x)
    turned = apply_offset(base, ((11.0, 23.29, -44.12), (0.0, 0.0, math.pi / 2)))
    assert near(turned.origin, (10 - 44.12, 20 + 11.0, 30 + 23.29)) and near(turned.x, base.y) and near(turned.z, base.z)
    assert apply_offset(base, None) == base

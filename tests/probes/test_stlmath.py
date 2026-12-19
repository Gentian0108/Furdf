import math
import pytest
from fprobe_lib import stlmath


@pytest.mark.parametrize("n", [16, 32, 111, 256])
def test_cylinder_sag_matches_analytic(n):
    tris = stlmath.prism_tris(50.0, 20.0, n)
    r = stlmath.cylinder_sag(tris, axis=(0, 0, 1), point=(0, 0, 0), radius=50.0)
    assert r["sag"] == pytest.approx(50.0 * (1 - math.cos(math.pi / n)), abs=1e-6)
    assert r["segments"] == n
    assert r["radius_err"] < 1e-9


def test_sag_of_111_segments_is_about_20_microns():
    r = stlmath.cylinder_sag(stlmath.prism_tris(50.0, 20.0, 111), (0, 0, 1), (0, 0, 0), 50.0)
    assert r["sag"] == pytest.approx(0.0200246, abs=1e-6)     # 50 × (1 − cos(π/111))；112 段才是 0.0196687


def test_binary_roundtrip_and_bbox(tmp_path):
    tris = stlmath.prism_tris(50.0, 20.0, 32)
    stlmath.write_binary_stl(tmp_path / "a.stl", tris)
    back = stlmath.read_stl(tmp_path / "a.stl")
    assert len(back) == len(tris)
    lo, hi = stlmath.bbox(back)
    assert lo == pytest.approx((-50.0, -50.0, 0.0), abs=1e-4) and hi == pytest.approx((50.0, 50.0, 20.0), abs=1e-4)


def test_ascii_stl(tmp_path):
    (tmp_path / "a.stl").write_text(
        "solid x\nfacet normal 0 0 1\nouter loop\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendloop\nendfacet\nendsolid x\n",
        encoding="utf-8")
    assert stlmath.read_stl(tmp_path / "a.stl") == [((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))]


def test_truncated_binary_raises_with_file_name(tmp_path):
    tris = stlmath.prism_tris(10.0, 5.0, 8)
    stlmath.write_binary_stl(tmp_path / "t.stl", tris)
    data = (tmp_path / "t.stl").read_bytes()
    (tmp_path / "t.stl").write_bytes(data[:-30])
    with pytest.raises(ValueError, match="t.stl"):
        stlmath.read_stl(tmp_path / "t.stl")

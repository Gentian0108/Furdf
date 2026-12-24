import pytest

from helpers import golden


@pytest.mark.parametrize("name", sorted(golden.CASES))
def test_outputs_without_motor_match_0_5(name, tmp_path):
    work = tmp_path / "work"
    work.mkdir()
    got, want = golden.build_texts(name, work), golden.saved_texts(name)
    assert set(got) == set(golden.FILES)
    for f in golden.FILES:
        assert got[f] == want[f], f"{name} 的 {f} 和 0.5.0 不同"


def test_every_saved_case_is_used():
    assert {p.name for p in golden.GOLDEN.iterdir() if p.is_dir()} == set(golden.CASES)


def test_only_rounding_noise_counts_as_zero():
    assert golden.NOISE.sub("0", 'a="7.69928e-34" b="-1e-15" c="2e-100"') == 'a="0" b="0" c="0"'
    for real in ("9.99e-14", "1.5e-06", "0.000000", "-0.5", "1e+16"):
        assert golden.NOISE.sub("0", real) == real

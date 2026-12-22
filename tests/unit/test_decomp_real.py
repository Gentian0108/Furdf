"""真的跑 CoACD（COACD=1 tools/t …）。没装 coacd 时整个文件跳过。"""
import importlib.metadata
import json

import pytest
from furdf.core import decomp
from furdf.core.diag import Diagnostics
from helpers.voxel import CUBE_CELLS, U_CELLS, scene

pytestmark = pytest.mark.real_coacd
pytest.importorskip("coacd")


def run_real(tmp_path, cells):
    m = scene(tmp_path, cells)
    d = Diagnostics()
    found = decomp.find_coacd()
    assert found is not None
    data = decomp.decompose(m, tmp_path / "out", tmp_path / "cache", tmp_path / "build", d, find=lambda tried=None, tick=None: found)
    assert data is not None, d.format_text()
    return data, d


def test_real_find_coacd_version_matches_metadata():
    py, version = decomp.find_coacd()
    assert version == importlib.metadata.version("coacd") and py[0]


def test_real_cube_is_one_piece(tmp_path):
    data, d = run_real(tmp_path, {"base_link": CUBE_CELLS})
    r = data["links"][0]
    assert r["pieces"] == 1 and r["ratio"] == pytest.approx(1.0, abs=0.05) and d.codes() == []


def test_real_u_shape_splits_and_ratio_at_most_two(tmp_path):
    data, d = run_real(tmp_path, {"base_link": U_CELLS})
    r = data["links"][0]
    assert r["pieces"] >= 2 and r["ratio"] <= 2.0 and d.codes() == []
    assert len(decomp.load_pieces(tmp_path / "cache", r["key"])) == r["pieces"]


def test_real_twice_byte_identical_after_cache_clear(tmp_path):
    first, _ = run_real(tmp_path, {"base_link": U_CELLS})
    entry = tmp_path / "cache" / "coacd" / (first["links"][0]["key"] + ".json")
    a = json.dumps(json.loads(entry.read_text(encoding="utf-8"))["pieces"])
    entry.unlink()
    run_real(tmp_path, {"base_link": U_CELLS})
    assert json.dumps(json.loads(entry.read_text(encoding="utf-8"))["pieces"]) == a

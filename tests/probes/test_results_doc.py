import json
import re
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
DOC = REPO / "docs" / "probes" / "results.md"
RAW = REPO / "docs" / "probes" / "raw"
if not DOC.is_file():
    pytest.skip("公开版已删 docs/probes/（开发早期在真实 Fusion 上的实测记录）", allow_module_level=True)
SOURCES = {1: ["p01", "p01b", "p01c"], 2: ["p02"], 3: ["p03", "p06c"], 4: ["p04"], 5: ["p05"], 6: ["p06", "p06b", "p06c"], 7: ["p07"], 8: ["p08"],
           9: ["p09", "p09_after"], 10: ["p10_run1", "p10_run2"], 11: ["p02"], 12: ["p05"], 13: ["p13"]}
VERDICTS = {"p02": ["native_is_local", "nested_transform_is_world"], "p03": ["can_export_hidden_without_toggle", "flag_helps"],
            "p05": ["param_axis"], "p07": ["data_file_unsaved"], "p01c": ["verdict"], "p06b": ["copy_matches_direct"],
            "p13": ["sum_vs_root_rel", "hidden_counted", "seconds_low"]}


def rows():
    text = DOC.read_text(encoding="utf-8")
    return [[c.strip() for c in line.strip().strip("|").split("|")] for line in text.splitlines() if re.match(r"^\|\s*\d+\s*\|", line)]


def data(name):
    return json.loads((RAW / f"{name}.json").read_text(encoding="utf-8"))["data"]


def test_thirteen_rows_each_with_a_verdict():
    r = rows()
    assert [row[0] for row in r] == [str(i) for i in sorted(SOURCES)]
    for row in r:
        assert len(row) == 5
        assert row[2] not in {"", "…"}
        assert row[3] in {"是", "否"}
        assert row[4] not in {"", "…"}


def test_every_row_has_raw_result():
    for row, names in SOURCES.items():
        for name in names:
            assert (RAW / f"{name}.json").is_file(), (row, name)


def test_verdict_fields_recorded():
    for name, keys in VERDICTS.items():
        assert [k for k in keys if k not in data(name)] == [], name
    assert data("p05")["param_axis"] in ("u", "v", None)
    assert data("p07")["data_file_unsaved"] in ("raises", "none", "object")


def test_real_design_was_never_touched():
    for name in ["p01b", "p03", "p04", "p05", "p06", "p06b", "p06c", "p07", "p13"]:
        assert data(name)["touched_real_design"] is False, name


def test_rows_marked_different_name_a_plan_file():
    for row in rows():
        if row[3] == "否":
            assert re.search(r"计划 [0-8]", row[4]), row

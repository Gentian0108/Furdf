import re
from pathlib import Path

import pytest

from furdf.core.diag import CODES, Diagnostic, Diagnostics, FurdfError, Level

PLAN0 = Path(__file__).resolve().parents[2] / "docs" / "superpowers" / "plans" / "2026-12-07-furdf-plan-0-overview.md"


def test_codes_match_plan0_table_one_by_one():
    if not PLAN0.exists():
        pytest.skip("仓库里没有计划 0（公开版已删 docs/superpowers/）")
    table = PLAN0.read_text(encoding="utf-8").split("## 11. 错误码")[1].split("## 12.")[0]
    expected = dict(re.findall(r"^\| ([EWI]\d{3}) \| (.+?) \|$", table, flags=re.M))
    rows = [line for line in table.splitlines() if re.match(r"^\| [EWI]\d", line)]
    assert len(expected) == len(rows) >= 72                       # 表里每一行都解析到了；计划 0 §11 是唯一来源
    assert CODES == expected                                       # 码和中文标题都逐个相同


def test_unregistered_code_and_wrong_level_are_programming_errors():
    d = Diagnostics()
    with pytest.raises(KeyError):
        d.error("E999", "", "x")
    with pytest.raises(ValueError):
        d.error("W201", "", "x")                                   # W 开头的码只能用 warn()
    with pytest.raises(ValueError):
        d.info("E201", "", "x")
    assert d.items == [] and d.has_errors is False


def test_collect_query_extend():
    d = Diagnostics()
    d.warn("W201", "link[arm_link].parts[0]", "没有零件匹配「臂*」", candidates=["大臂", "小臂"])
    d.info("I303", "joint[j1].axis", "按默认规则取 +z 一侧")
    assert d.has_errors is False
    d.error("E201", "joint[j1].axis.part", "没有零件匹配「轴承*」", hint="检查名字")
    assert d.has_errors is True and d.codes() == ["W201", "I303", "E201"]
    assert d.items[2] == Diagnostic(Level.ERROR, "E201", "joint[j1].axis.part", "没有零件匹配「轴承*」", "检查名字", ())
    assert d.items[0].candidates == ("大臂", "小臂")
    other = Diagnostics()
    other.error("E701", "", "版本不符")
    d.extend(other)
    assert d.codes()[-1] == "E701" and len(other.items) == 1


def test_json_roundtrip():
    d = Diagnostics()
    d.error("E202", "joint[j1].axis.part", "命中了 2 个零件", "写得更具体", ["轴承A", "轴承B"])
    d.info("I303", "joint[j1].axis", "按默认规则取 +z 一侧")
    data = d.to_json()
    assert data[0] == {"level": "error", "code": "E202", "where": "joint[j1].axis.part", "message": "命中了 2 个零件",
                       "hint": "写得更具体", "candidates": ["轴承A", "轴承B"]}
    assert Diagnostics.from_json(data) == d and Diagnostics.from_json(data).items == d.items and Diagnostics() != d


def test_format_text_exact():
    d = Diagnostics()
    d.info("I303", "joint[j1].axis", "按默认规则取 +z 一侧")
    d.error("E202", "joint[j1].axis.part", "命中了 12 个零件", "写得更具体", [f"件{i}" for i in range(12)])
    d.warn("W702", "joint[j1].limit", "最大力用了占位值 100", candidates=["effort"])
    d.error("E701", "", "版本不符")
    assert d.format_text(max_candidates=2) == (
        "[错误 E202] joint[j1].axis.part：命中了 12 个零件\n"
        "    改法：写得更具体\n"
        "    候选（共 12 个，只列前 2 个）：\n"
        "      - 件0\n"
        "      - 件1\n"
        "[错误 E701] 版本不符\n"
        "[警告 W702] joint[j1].limit：最大力用了占位值 100\n"
        "    候选：\n"
        "      - effort\n"
        "[提示 I303] joint[j1].axis：按默认规则取 +z 一侧\n"
        "共 2 个错误、1 个警告、1 个提示")
    assert d.format_text().count("      - 件") == 10              # 默认最多列 10 个
    assert Diagnostics().format_text() == "没有问题"


def test_furdf_error_carries_diagnostics():
    d = Diagnostics()
    d.error("E701", "", "版本不符")
    e = FurdfError(d)
    assert e.diagnostics is d and str(e) == d.format_text()


def test_05_codes():
    assert "E904" in CODES and "E905" in CODES
    assert "凸分解以后" in CODES["W901"]


def test_mujoco_codes_are_registered():
    for code in ("E901", "E902", "E903", "W901", "W902", "W903", "W904", "I901"):
        assert code in CODES, code
    assert "重新构建" in CODES["I901"] and "pip install mujoco" in CODES["I901"]


def test_06_codes():
    for code in ("E605", "E606", "W602"):
        assert code in CODES, code

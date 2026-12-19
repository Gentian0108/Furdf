from furdf.core import names
from furdf.core.diag import Diagnostics
from furdf.core.names import PartPattern, parse_pattern


def P(value):
    d = Diagnostics()
    return parse_pattern(value, "link[a].parts[0]", d), d


def test_normalize_strips_invisible_and_unifies_width():
    assert names.normalize("连接件-轴系\x7f") == "连接件-轴系"                 # Cc
    assert names.normalize("﻿轮​组‍ ") == "轮组"               # Cf：BOM、零宽空格、零宽连接符
    assert names.normalize("ＡＢＣ－１２３（左）") == "ABC-123(左)"            # NFKC：全角 → 半角
    assert names.normalize("a\tb\nc") == "abc"                               # 制表、换行也是 Cc：直接去掉
    assert names.normalize("Wheel") != names.normalize("wheel")              # 区分大小写


def test_wildcard_only_star_and_question():
    m = names.wildcard_match
    assert m("轮*", "轮组") and m("*", "") and m("轮?", "轮组") and not m("轮?", "轮") and not m("wheel", "Wheel")
    assert m("*轴承*", "深沟球轴承6204") and not m("轴承*", "深沟球轴承") and m("a*b*c", "a__b__b__c") and not m("a*b*c", "a__c")
    assert m("轴承[6204]", "轴承[6204]") and not m("轴承[6204]", "轴承6")      # 方括号是普通字符
    assert m("a[!b]*", "a[!b]c") and not m("a[!b]*", "axc")


def test_split_instance_and_similar():
    assert names.split_instance("轮组:2") == ("轮组", 2) and names.split_instance("轮组") == ("轮组", None)
    assert names.split_instance("GB/T 276:2013:12") == ("GB/T 276:2013", 12) and names.split_instance("件:x") == ("件:x", None)
    pool = ["深沟球轴承6204", "电机", "轴承座", "轴承盖"]
    assert names.similar("轴承", pool) == ["轴承座", "轴承盖", "深沟球轴承6204"]     # 包含关系排最前，短的在前，再按原顺序
    assert names.similar("轴承", pool, n=1) == ["轴承座"] and names.similar("zzz", pool) == []
    assert names.similar("lower_dge", ["effort", "upper_deg", "lower_deg"]) == ["lower_deg", "upper_deg"]


def test_parse_pattern_string_forms():
    assert P("轮组*")[0] == PartPattern("name", ("轮组*",), None, "轮组*")
    assert P("轮组:2")[0] == PartPattern("instance", ("轮组:2",), None, "轮组:2")
    assert P("轮组:*")[0].kind == "instance" and P("轮组:?")[0].kind == "instance"
    assert P("底盘:1+轮组:2")[0] == PartPattern("path", ("底盘:1", "轮组:2"), None, "底盘:1+轮组:2")
    assert (P("底盘 / 轮组*")[0].kind, P("底盘 / 轮组*")[0].segments) == ("path", ("底盘", "轮组*"))
    assert P(" 轮组\x7f ")[0] == PartPattern("name", ("轮组",), None, " 轮组\x7f ")      # 段是规范化后的；raw 留原样
    assert P("*")[0].is_fallback and not P("轮*")[0].is_fallback


def test_parse_pattern_explicit_forms_keep_special_chars():
    assert P({"name": "GB/T 276 轴承"})[0] == PartPattern("name", ("GB/T 276 轴承",), None, "GB/T 276 轴承")
    assert P({"name": "电机+减速器", "body": "实体12"})[0] == PartPattern("name", ("电机+减速器",), "实体12", "电机+减速器")
    assert P({"instance": "件:x:3"})[0].kind == "instance"
    assert P({"path": ["底盘:1", "电机+减速器"]})[0] == PartPattern("path", ("底盘:1", "电机+减速器"), None, "底盘:1 / 电机+减速器")
    assert P({"name": "*", "body": "实体1"})[0].is_fallback is False          # 带 body 就不是兜底


def test_fullwidth_symbols_are_text_not_syntax():
    p = P("电机＋减速器")[0]                                                  # 全角加号不是语法：按原文判定成 name
    assert (p.kind, p.segments) == ("name", ("电机+减速器",)) and P("件：3")[0].kind == "name"


def test_parse_pattern_errors():
    for bad in ["", " \x7f ", "a//b", {"name": "a", "path": ["b"]}, {}, {"name": 3}, {"path": []}, {"path": "a"}, {"name": "a", "body": ""}, 7]:
        p, d = P(bad)
        assert p is None and d.codes() == ["E111"] and d.items[0].where.startswith("link[a].parts[0]"), bad
    p, d = P({"name": "a", "bdy": "x"})
    assert p is None and d.codes() == ["E103"] and d.items[0].where == "link[a].parts[0].bdy" and d.items[0].candidates == ("body",)

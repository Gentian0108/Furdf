import math
import pytest
from furdf.core.diag import Diagnostics
from furdf.core.kinds.joint_types import Mimic
from furdf.core.tree import check_mimic, check_tree, fk, mimic_gain, path_between
from furdf.core.vec import Frame
from helpers.build import jm, near

A = [jm("j1", "revolute", "a", "b", (100, 0, 50), axis=(0, 0, 1)), jm("j2", "fixed", "b", "c", (10, 0, 0)),
     jm("j3", "prismatic", "a", "d", rpy_deg=(0, 0, 90), axis=(1, 0, 0)),
     jm("j4", "revolute", "a", "e", axis=(0, 0, 1), mimic=Mimic("j3", 2.0, math.radians(5)))]  # 2°/mm，偏移 5°
F = lambda n, p, c: jm(n, "fixed", p, c)

def run(fn, *a):
    d = Diagnostics(); return fn(*a, d), d.codes()

def test_check_tree():
    assert run(check_tree, list("abcde"), A) == ("a", []) and run(check_tree, ["a"], []) == ("a", [])
    assert run(check_tree, list("abcd"), [F("x", "a", "b"), F("y", "c", "d")]) == (None, ["E401"])
    assert run(check_tree, list("abc"), [F("x", "a", "b"), F("y", "b", "c"), F("z", "c", "a")]) == (None, ["E402"])
    assert run(check_tree, list("abc"), [F("x", "b", "c"), F("y", "c", "b")])[1] == ["E403"]  # a 不在任何关节里
    assert run(check_tree, ["a"], [F("x", "a", "zz")]) == (None, ["E404"])
    assert run(check_tree, list("abc"), [F("x", "a", "c"), F("y", "b", "c")]) == (None, ["E405"])
    d = Diagnostics(); check_tree(list("abc"), [F("x", "a", "c"), F("y", "b", "c")], d)
    assert d.items[0].candidates == ("x", "y") and "闭环" in d.items[0].message  # 两个父关节都列出来

def test_check_mimic():
    m = lambda n, target: jm(n, "revolute", "a", n + "_l", axis=(0, 0, 1), mimic=Mimic(target, 1.0, 0.0))
    assert run(check_mimic, A) == (True, [])
    assert run(check_mimic, [m("s", "nope")]) == (False, ["E406"]) and run(check_mimic, [m("s", "s")]) == (False, ["E406"])
    assert run(check_mimic, [m("s", "t"), m("t", "s")]) == (False, ["E406"])  # 成环只报一次
    assert run(check_mimic, [m("s", "f"), F("f", "a", "f_l")]) == (False, ["E407"])

def test_fk_revolute_prismatic_and_cross_unit_mimic():
    f = fk(A, "a", {"j1": math.pi / 2, "j3": 25.0, "j4": 9.9})  # 从动关节自己的值被忽略
    assert near(f["c"].origin, (100, 10, 50), 1e-9) and near(f["b"].x, (0, 1, 0), 1e-12) and near(f["d"].origin, (0, 25, 0), 1e-9)
    assert near(f["e"].x, (math.cos(math.radians(55)), math.sin(math.radians(55)), 0), 1e-12)  # 2°/mm × 25 mm + 5° = 55°
    assert mimic_gain(A[3], A[2]) == pytest.approx(2 * math.pi / 180)  # 0.0349066 rad/mm
    same = jm("s", "revolute", "a", "s_l", axis=(0, 0, 1), mimic=Mimic("j1", -1.0, 0.0))
    assert mimic_gain(same, A[0]) == -1.0
    zero = fk(A, "a", {})
    assert near(zero["c"].origin, (110, 0, 50), 1e-12) and zero["a"] == Frame.identity()

def test_path_between():
    assert [j.name for j in path_between(A, "c", "d")] == ["j2", "j1", "j3"] and path_between(A, "b", "b") == []


def test_adjacent_pairs():
    from furdf.core.tree import adjacent_pairs
    chain = [F("j1", "a", "f"), F("j2", "f", "b")]               # a 有网格 — f 只有坐标系 — b 有网格
    assert adjacent_pairs(chain, {"a", "b"}) == {("a", "b")}
    assert adjacent_pairs(chain, {"a", "f", "b"}) == {("a", "f"), ("b", "f")}       # f 有网格就把 a、b 隔开
    tree3 = [F("j1", "a", "b"), F("j2", "a", "c")]
    assert adjacent_pairs(tree3, {"a", "b", "c"}) == {("a", "b"), ("a", "c")}      # 兄弟 b、c 不相邻
    assert adjacent_pairs([F("j1", "z", "y"), F("j2", "y", "x")], {"x", "z"}) == {("x", "z")}      # 排成 (小, 大)
    assert adjacent_pairs(tree3, {"b", "c"}) == set()

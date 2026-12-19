from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core.claim import Finder, claim
from furdf.core.diag import Diagnostics
from furdf.core.names import parse_pattern
from furdf.core.structure import Target
from helpers.build import MINI, cfg

def link(name, parts): return f'[[link]]\nname = "{name}"\nparts = [{parts}]\n'

def frag():
    b = SceneBuilder(); i = {}
    asm, hub = b.component("轮组"), b.component("轮毂", [cyl(50, 30, axis="x")])
    motor = b.component("电机+减速器", [box((60, 60, 30), center=(0, 0, 15), name="定子"), cyl(20, 40, center=(0, 0, 50), name="转子")])
    i["plate"] = b.place(b.component("连接座\x7f", [box((200, 200, 20), center=(0, 0, 10))]))
    i["w1"] = b.place(asm, xyz=(300, 0, 0), index=1); i["w2"] = b.place(asm, xyz=(-300, 0, 0), index=2)
    i["h1"] = b.place(hub, parent=i["w1"], index=1); i["h2"] = b.place(hub, parent=i["w2"], index=1)
    i["motor"] = b.place(motor, xyz=(0, 0, 20)); i["pin"] = b.place(b.component("定位销", [cyl(3, 20)]), xyz=(0, 0, 150))
    i["wire"] = b.place(b.component("线束", [box((10, 10, 10))]), xyz=(0, 0, 60), visible=False)
    return b.build(), i

def run(tmp_path, body, robot="", sensors=None):
    s, i = frag(); c, d = cfg(tmp_path, MINI + robot + '[base]\nlink = "a"\n' + body)
    assert c is not None, d.format_text()
    return claim(s, c, {k: Target(i[v], None) for k, v in (sensors or {}).items()}, d), d, i

def test_deeper_rule_wins_body_rule_deepest_star_is_fallback(tmp_path):
    body = link("a", '"*"') + link("b", '"轮组:1", { name = "电机+减速器", body = "转子" }') + link("c", '"轮组:1+轮毂"')
    r, d, i = run(tmp_path, body, robot='exclude = ["定位销"]\n'); o = r.owner
    assert o[(i["plate"], 0)] == "a" and o[(i["h2"], 0)] == "a"  # 兜底（深度 −1）
    assert o[(i["h1"], 0)] == "c"  # 深度 2 胜过深度 1
    assert o[(i["motor"], 0)] == "a" and o[(i["motor"], 1)] == "b"  # 实体级 1.5
    assert (i["pin"], 0) not in o and (i["wire"], 0) not in o  # 被排除、隐藏
    assert r.report.per_link == {"a": 3, "b": 1, "c": 1} and not d.has_errors
    assert r.report.overridden == [{"path": ["轮组:1", "轮毂:1"], "body": None, "winner": "c", "loser": "b", "by": "rule"}]
    assert d.codes().count("I201") == 1 and d.codes().count("I203") == 1  # 盖掉兜底规则不算覆盖

def test_same_depth_conflict(tmp_path):
    e = [x for x in run(tmp_path, link("a", '"轮组"') + link("b", '"轮组:1"'))[1].items if x.code == "E203"]
    assert len(e) == 1 and e[0].where == "link[b].parts[0]" and any("轮组:1" in c for c in e[0].candidates)
    assert "E203" not in run(tmp_path, link("a", '"轮组", "轮组:1", "*"'))[1].codes()  # 同一个 link 的两条规则不算冲突

def test_sensor_takes_whole_subtree(tmp_path):
    r, d, i = run(tmp_path, link("a", '"*"') + link("b", '"轮组:1+轮毂"'), sensors={"s_link": "w1"})
    assert r.owner[(i["h1"], 0)] == "s_link" and d.codes().count("I201") == 1 and "W201" not in d.codes()
    assert r.report.overridden == [{"path": ["轮组:1", "轮毂:1"], "body": None, "winner": "s_link", "loser": "b", "by": "sensor"}]

def test_unclaimed(tmp_path):
    b = SceneBuilder(); blk = b.component("块", [box((20, 20, 20))]); b.place(b.component("座", [box((100, 100, 100))]))
    p, q, r = b.place(blk, xyz=(90, 0, 0), index=1), b.place(blk, xyz=(-110, 0, 0), index=2), b.place(blk, xyz=(0, 110.5, 0), index=3)
    s = b.build(); body = '[base]\nlink = "a"\n' + link("a", '"座"')
    c1, d1 = cfg(tmp_path, MINI + body); r1 = claim(s, c1, {}, d1)
    assert d1.codes() == ["E204"] and len(r1.report.unclaimed) == 3 and len(d1.items[0].candidates) == 3
    c2, d2 = cfg(tmp_path, MINI + 'unclaimed = "nearest"\n' + body); r2 = claim(s, c2, {}, d2)
    assert r2.owner[(p, 0)] == "a" and r2.owner[(q, 0)] == "a" and (r, 0) not in r2.owner  # 间隙 30、50.0（不算超）、50.5
    assert sorted(d2.codes()) == ["E205", "I202", "I202"]
    assert r2.report.spatial == [{"path": ["块:1"], "body": 0, "link": "a", "distance_mm": 30.0}, {"path": ["块:2"], "body": 0, "link": "a", "distance_mm": 50.0}]
    assert r1.report.per_link == {"a": 1} and r2.report.per_link == {"a": 3}  # 就近归并的也算进 per_link：座 + 块:1 + 块:2；块:3 报了 E205，不算

def test_zero_hit_and_hidden(tmp_path):
    r, d, i = run(tmp_path, link("a", '"*"') + link("b", '"轮祖"'))
    w = [x for x in d.items if x.code == "W201"]
    assert len(w) == 1 and w[0].where == "link[b].parts[0]" and "轮组" in w[0].candidates and r.report.zero_hit == ["link[b].parts[0]"]
    assert run(tmp_path, link("a", '"*"'), robot="include_hidden = true\n")[0].owner[(i["wire"], 0)] == "a"

def test_find_one():
    s, i = frag(); d = Diagnostics(); f = Finder(s, d); P = lambda v: parse_pattern(v, "x", d)
    assert f.find_one(P("连接座"), "w") == Target(i["plate"], None)  # 名字末尾的 \x7f 被规范化掉
    assert f.find_one(P("线束"), "w") == Target(i["wire"], None)  # 单值字段不管可见性
    assert f.find_one(P({"name": "电机+减速器", "body": "转子"}), "w") == Target(i["motor"], 1)
    assert f.scoped(i["w2"]).find_one(P("轮毂"), "w") == Target(i["h2"], None) and not d.codes()
    assert [t.instance for t in f.find_all([P("轮毂")], "w")] == [i["h1"], i["h2"]]
    assert f.find_one(P("轮*"), "w") is None and d.codes() == ["E202"]  # 两个轮组各算一个；里面的轮毂被祖先盖掉
    c = d.items[-1].candidates
    assert len(c) == 2 and "轮组:1" in c[0] and "mm" in c[0]
    assert f.find_one(P("不存在"), "joint[j].axis.part") is None and (d.items[-1].code, d.items[-1].where) == ("E201", "joint[j].axis.part")
    assert f.find_one(P("连接坐"), "w") is None and (d.items[-1].code, d.items[-1].candidates) == ("E201", ("连接座",))  # 候选是规范化后的组件名，不带路径和尺寸

def test_path_pattern_anchoring():  # 计划 0 §7：路径从顶层实例起逐段写全、段数相等，* 只占一段
    b = SceneBuilder(); top = b.place(b.component("底盘", [box((300, 400, 60))]), index=1)
    mid = b.place(b.component("轮组"), parent=top, index=1); h = b.place(b.component("轮毂", [cyl(50, 30, axis="x")]), parent=mid, index=1)
    d = Diagnostics(); f = Finder(b.build(), d); P = lambda v: parse_pattern(v, "x", d)
    assert f.find_one(P("底盘:1+轮组:1+轮毂"), "w") == Target(h, None) and f.find_one(P("*+轮组:1+轮毂"), "w") == Target(h, None) and not d.codes()
    assert f.matches(P("轮组:1+轮毂")) == [] and f.matches(P("*+轮毂")) == []  # 只写末尾两段不算；* 不跨层
    assert f.find_one(P("轮组:1+轮毂"), "joint[j].axis.part") is None and (d.items[-1].code, d.items[-1].where) == ("E201", "joint[j].axis.part")
    assert f.scoped(top).find_one(P("轮组:1+轮毂"), "w") == Target(h, None) and f.scoped(top).matches(P("底盘:1+轮组:1+轮毂")) == []  # scoped 从 root 的子实例那层算第一段

def test_root_component_bodies_are_claimed(tmp_path):
    b = SceneBuilder("总装"); b._components["c0"]["bodies"] = [dict(box((100, 10, 10), name="实体1"), index=0), dict(box((10, 10, 10), name="实体2", visible=False), index=1)]
    blk = b.place(b.component("块", [box((20, 20, 20))])); s = b.build()
    c, d = cfg(tmp_path, MINI + '[base]\nlink = "a"\n' + link("a", '"*"')); r = claim(s, c, {}, d)
    assert r.owner[(0, 0)] == "a" and (0, 1) not in r.owner and r.owner[(blk, 0)] == "a" and not d.has_errors   # 兜底认领根的实体，隐藏的跳过
    c, d = cfg(tmp_path, MINI + '[base]\nlink = "a"\n' + link("a", '"块"')); r = claim(s, c, {}, d)
    e = [x for x in d.items if x.code == "E204"]
    assert len(e) == 1 and e[0].candidates == ("总装[实体1]",) and r.report.unclaimed == [{"path": [], "body": 0}] and (0, 0) not in r.owner

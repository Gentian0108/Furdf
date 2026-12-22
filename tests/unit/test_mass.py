import math, pytest
from furdf.core import mass
from furdf.core.vec import Frame

Z6 = (0.0,) * 6
def close6(a, b, tol=1e-9):
    return all(abs(x - y) <= tol * max(1.0, abs(y)) for x, y in zip(a, b, strict=True))

def test_point_mass_sign_convention():          # 积项是张量元素 −m·x·y
    assert close6(mass.parallel(Z6, 2.0, (1.0, 2.0, 0.0)), (8.0, 2.0, 10.0, -4.0, 0.0, 0.0))

def test_box_inertia():
    assert close6(mass.box_inertia(12.0, (1.0, 2.0, 3.0)), (13.0, 10.0, 5.0, 0.0, 0.0, 0.0))

def test_shift_and_parallel_are_inverse():
    i, m, c = (5.0, 6.0, 7.0, -0.5, 0.25, 0.1), 3.0, (1.0, -2.0, 0.5)
    assert close6(mass.shift_to_com(mass.parallel(i, m, c), m, c), i)

def test_rotate_90_about_z_swaps_xx_and_yy():
    r = Frame.from_xyz_rpy((0, 0, 0), (0, 0, math.pi / 2)).to_mat4()
    assert close6(mass.rotate((1.0, 2.0, 3.0, 0.0, 0.0, 0.0), r), (2.0, 1.0, 3.0, 0.0, 0.0, 0.0), 1e-12)

def test_rotate_mirror_flips_products():        # Review Focus 2
    mx = (-1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1)
    assert close6(mass.rotate((1.0, 2.0, 3.0, 0.4, 0.5, 0.6), mx), (1.0, 2.0, 3.0, -0.4, 0.5, -0.6))

def test_principal_moments_ignore_orientation():
    r = Frame.from_xyz_rpy((0, 0, 0), (0.3, -0.7, 1.1)).to_mat4()
    assert mass.principal_moments(mass.rotate(mass.box_inertia(12.0, (1.0, 2.0, 3.0)), r)) == pytest.approx((5.0, 10.0, 13.0), rel=1e-9)

def test_is_physical():
    assert mass.is_physical(mass.box_inertia(1.0, (1.0, 2.0, 3.0)))
    assert mass.is_physical((1.0, 1.0, 2.0, 0.0, 0.0, 0.0))        # 薄板：正好取等号
    assert not mass.is_physical((1.0, 1.0, 3.0, 0.0, 0.0, 0.0))    # 违反三角不等式
    assert not mass.is_physical((-1.0, 2.0, 2.0, 0.0, 0.0, 0.0))
    assert not mass.is_physical((1.0, 1.0, 1.0, 2.0, 0.0, 0.0))    # 不正定（特征值有 −1）

def test_scale_and_add():
    assert mass.scale((1.0, 2.0, 3.0, 4.0, 5.0, 6.0), 0.5) == (0.5, 1.0, 1.5, 2.0, 2.5, 3.0)
    assert mass.add((1.0,) * 6, (2.0,) * 6) == (3.0,) * 6


# ---- 质量规则（任务 5） ----
from fakes.scenes.builder import SceneBuilder, box
from furdf.core import sensor_lib
from furdf.core.claim import Finder
from furdf.core.diag import Diagnostics
from furdf.core.names import parse_pattern
from helpers.build import BUILTIN, MINI, cfg

STEEL = 7.85e-6                                         # kg / mm³

def scene(group=False):
    b = SceneBuilder("t")
    servo = b.component("舵机", [box((20, 10, 10), center=(10, 0, 0))])                  # 2000 mm³ 钢 = 0.0157 kg
    shell = b.component("壳", [box((10, 10, 10)), box((10, 10, 10), solid=False, name="面")])
    head = b.component("云台", [box((40, 40, 4))])
    h = b.place(head)                                                    # 1
    b.place(servo, parent=h, xyz=(0, 0, 10))                            # 2 舵机:1
    b.place(servo, parent=h, xyz=(0, 0, 30), mirror="x")                # 3 舵机:2
    b.place(shell, xyz=(100, 0, 0))                                     # 4
    if group:
        g = b.place(b.component("组"))                                   # 5 没有自己的实体
        b.place(servo, parent=g, xyz=(0, 50, 0))                        # 6
    return b.build()

def own(s, link="a", drop=()):
    return {(i.id, bd.index): link for i in s.instances for bd in s.component_of(i.id).bodies if (i.id, bd.index) not in drop}

def rule(where, pats, mass_kg=None, density=None, sensor=False):
    d = Diagnostics()
    return mass.MassRule(where, tuple(parse_pattern(p, where, d) for p in pats), mass_kg, density, None, sensor)

def run(s, rules, owner=None):
    d = Diagnostics(); out = mass.body_masses(s, owner or own(s), rules, Finder(s, d), d)
    return out, d

def live(out):
    return [b for b in out if b.zero_reason is None]

def test_material_layer_uses_fusion_mass():
    s = scene(); out, d = run(s, [])
    assert sum(b.mass_kg for b in live(out)) == pytest.approx((1600 * 4 + 2000 * 2 + 1000) * STEEL)
    assert {b.layer for b in out} == {"material"} and d.codes() == ["W802"]

def test_mass_rule_counts_each_outermost_hit():
    s = scene(); out, d = run(s, [rule("mass[#1]", ["舵机*"], 0.055)])
    servos = [b for b in out if b.rule == "mass[#1]"]
    assert [b.mass_kg for b in servos] == pytest.approx([0.055, 0.055]) and len({b.target for b in servos}) == 2

def test_nested_outer_is_the_subtree_total():               # Review Focus 1
    s = scene(); out, d = run(s, [rule("mass[#1]", ["云台*"], 0.5), rule("mass[#2]", ["舵机*"], 0.055)])
    by = {b.rule: [] for b in out}
    for b in live(out):
        by[b.rule].append(b.mass_kg)
    assert by["mass[#2]"] == pytest.approx([0.055, 0.055]) and by["mass[#1]"] == pytest.approx([0.39])
    assert not d.has_errors

def test_nested_remainder_negative_is_e803():
    _out, d = run(scene(), [rule("mass[#1]", ["云台*"], 0.1), rule("mass[#2]", ["舵机*"], 0.055)])
    assert [(i.code, i.where) for i in d.items if i.code == "E803"] == [("E803", "mass[#1]")]

def test_remainder_without_free_body_is_e803():
    _out, d = run(scene(group=True), [rule("mass[#1]", ["组*"], 0.1), rule("mass[#2]", ["舵机*"], 0.055)])
    assert "E803" in d.codes()

def test_sensor_inside_outer_rule_counts_toward_the_total():
    out, d = run(scene(), [rule("mass[#1]", ["云台*"], 0.5), rule("sensor[s].mass", ["舵机:1"], 0.265, sensor=True)])
    assert sum(b.mass_kg for b in live(out) if b.inst in (1, 2, 3)) == pytest.approx(0.5)
    assert [b.layer for b in live(out) if b.inst == 2] == ["sensor"] and not d.has_errors

def test_each_part_that_matches_nothing_is_reported_even_when_others_match():
    out, d = run(scene(), [rule("mass[#1]", ["舵机*", "舵基:1"], 0.055)])
    w = [i for i in d.items if i.code == "W201"]
    assert [(i.where, "舵基:1" in i.message, "舵机" in i.candidates) for i in w] == [("mass[#1].parts[1]", True, True)]
    assert [b.mass_kg for b in out if b.rule == "mass[#1]"] == pytest.approx([0.055, 0.055])     # 写对的那条照样生效
    _out, d = run(scene(), [rule("mass[#1]", ["云台*", "舵机:1"], 0.5)])
    assert "W201" not in d.codes()                                                                 # 舵机在云台里面：命中了，只是归外层算

def test_same_target_two_rules_is_e206_but_config_beats_sensor():
    _out, d = run(scene(), [rule("mass[#1]", ["舵机:1"], 0.05), rule("mass[#2]", ["舵机:1"], 0.06)])
    assert ("E206", "mass[#2]") in [(i.code, i.where) for i in d.items]
    out, d = run(scene(), [rule("mass[#1]", ["舵机:1"], 0.05), rule("sensor[s].mass", ["舵机:1"], 0.265, sensor=True)])
    assert [b.mass_kg for b in live(out) if b.inst == 2] == pytest.approx([0.05]) and not d.has_errors

def test_same_part_twice_in_one_rule_counts_once():
    out, d = run(scene(), [rule("mass[#1]", ["舵机*", "舵机:1"], 0.055)])
    assert [b.mass_kg for b in out if b.rule == "mass[#1]"] == pytest.approx([0.055, 0.055]) and "E206" not in d.codes()

def test_density_rule_and_zero_mass_bodies_are_listed_not_counted():     # Review Focus 4
    out, d = run(scene(), [rule("mass[#1]", ["壳*"], density=1.24)])
    shell = sorted((b for b in out if b.inst == 4), key=lambda b: b.body)
    assert [(b.mass_kg, b.zero_reason) for b in shell] == [(pytest.approx(1000 * 1.24e-6), None), (0.0, "surface")]
    assert "W802" in d.codes()

def test_zero_density_solid_is_estimated_from_its_box():
    b = SceneBuilder("t"); c = b.component("件", [box((10, 20, 30), density_g_cm3=0), box((10, 10, 10), density_g_cm3=0, name="实体2")]); b.place(c); s = b.build()
    out, d = run(s, [rule("mass[#1]", ["件*"], density=2.0)]); out.sort(key=lambda x: x.body)
    assert [x.mass_kg for x in out] == pytest.approx([6000 * 2e-6, 1000 * 2e-6]) and all(x.estimated for x in out)
    assert out[0].inertia == pytest.approx(mass.box_inertia(0.012, (10, 20, 30))) and "I801" in d.codes()
    out, d = run(s, [rule("mass[#1]", ["件*"], 0.7)]); out.sort(key=lambda x: x.body)   # 质量规则：按包围盒体积 6:1 分
    assert [x.mass_kg for x in out] == pytest.approx([0.6, 0.1]) and "I801" in d.codes()

def test_rule_on_only_excluded_parts_is_w201_and_partly_hidden_gives_mass_to_the_rest():
    s = scene()
    _out, d = run(s, [rule("mass[#1]", ["壳*"], 0.01)], own(s, drop={(4, 0), (4, 1)}))
    assert ("W201", "mass[#1].parts[0]") in [(i.code, i.where) for i in d.items]
    out, _d = run(s, [rule("mass[#1]", ["壳*"], 0.01)], own(s, drop={(4, 0)}))     # 实心的那个被排除：总重全给剩下的面实体，按包围盒估形状
    assert [(b.body, b.mass_kg, b.estimated) for b in live(out) if b.inst == 4] == [(1, pytest.approx(0.01), True)]

def test_mirrored_instance_com():
    out, _d = run(scene(), [])
    a, m = next(b for b in out if b.inst == 2), next(b for b in out if b.inst == 3)
    assert a.com == pytest.approx((10.0, 0.0, 10.0)) and m.com == pytest.approx((-10.0, 0.0, 30.0))
    assert m.inertia == pytest.approx(mass.box_inertia(0.0157, (20, 10, 10)))

def test_balance():
    s = scene(); out, _d = run(s, [rule("mass[#1]", ["舵机*"], 0.055)])
    mat = sum(b.mass_kg for b in live(out) if b.layer == "material")
    d = Diagnostics(); k = mass.balance(out, 0.11 + 2 * mat, "robot.total_mass_kg", d)
    assert k == pytest.approx(2.0) and d.codes() == ["I802"]
    assert sum(b.mass_kg for b in live(out)) == pytest.approx(0.11 + 2 * mat)
    d = Diagnostics(); assert mass.balance(out, 0.1, "robot.total_mass_kg", d) is None and d.codes() == ["E801"]
    d = Diagnostics(); assert mass.balance([b for b in out if b.layer != "material"], 1.0, "robot.total_mass_kg", d) is None and d.codes() == ["E801"]
    assert mass.balance(out, None, "robot.total_mass_kg", Diagnostics()) is None

def test_rules_from_config(tmp_path):
    c, _d = cfg(tmp_path, MINI + '[base]\nlink = "b"\n[[link]]\nname = "b"\nparts = ["*"]\n[[sensor]]\nname = "lidar"\nparent = "b"\ntype = "livox_mid360"\npart = "MID-360*"\n'
                          '[[mass]]\nparts = ["舵机*"]\nmass_g = 55\n')
    lib = sensor_lib.load_library(BUILTIN, None, Diagnostics())
    rs = mass.rules_from_config(c, lib)
    assert [(r.where, r.sensor) for r in rs] == [("mass[#1]", False), ("sensor[lidar].mass", True)]
    assert rs[1].mass_kg == pytest.approx(0.265) and "印刷页 20" in rs[1].source

def test_float_residue_of_the_remainder_is_zero_share():
    # 0.7 + 0.4 = 1.0999999999999999，外层 1.1 的余量是 +2.2e-16：按 0 算，云台的实体不进结果
    out, d = run(scene(), [rule("mass[#1]", ["云台*"], 1.1), rule("mass[#2]", ["舵机:1"], 0.7), rule("mass[#3]", ["舵机:2"], 0.4)])
    assert not [b for b in out if b.inst == 1] and not d.has_errors   # W802 只来自壳的面实体
    assert sum(b.mass_kg for b in live(out) if b.inst in (2, 3)) == pytest.approx(1.1)


# ---- 合成到 link、自查（任务 6） ----
from furdf.core.model import LinkModel, Inertial

def lm(name, frame=None):
    return LinkModel(name, frame or Frame.identity(), None, False, None)

def bm(inst, link, m, c, i):
    return mass.BodyMass(inst, 0, link, m, c, i, "material", None, False)

def test_two_boxes_combine_and_express_in_link_frame():
    box1 = mass.box_inertia(1.0, (1.0, 1.0, 1.0))
    bodies = [bm(1, "a", 1.0, (0.0, 0.0, 0.0), box1), bm(2, "a", 1.0, (2.0, 0.0, 0.0), box1)]
    d = Diagnostics(); out = mass.link_inertials(bodies, [lm("a")], d)
    assert out["a"].mass_kg == 2.0 and out["a"].com == pytest.approx((1.0, 0.0, 0.0))
    assert out["a"].inertia == pytest.approx((1 / 3, 1 / 3 + 2, 1 / 3 + 2, 0.0, 0.0, 0.0))
    f = Frame.from_xyz_rpy((1.0, 0.0, 0.0), (0.0, 0.0, math.pi / 2))
    out = mass.link_inertials(bodies, [lm("a", f)], d)
    assert out["a"].com == pytest.approx((0.0, 0.0, 0.0), abs=1e-12) and out["a"].inertia == pytest.approx((1 / 3 + 2, 1 / 3, 1 / 3 + 2, 0.0, 0.0, 0.0), abs=1e-12)

def test_mirrored_pair_products_cancel():                      # Review Focus 2
    b = SceneBuilder("t"); c = b.component("轮", [box((10, 10, 10), center=(20, 10, 5)), box((10, 10, 10), name="实体2")])
    b.place(c, xyz=(50, 0, 0)); b.place(c, xyz=(-50, 0, 0), mirror="x"); s = b.build()
    out, _d = run(s, [])
    i = mass.link_inertials(out, [lm("a")], Diagnostics())["a"]
    # 单看一只，xy、xz 积项都不为 0；镜像的另一只正好相反，合起来抵消；yz 不受 x 镜像影响，保留
    assert i.com == pytest.approx((0.0, 5.0, 2.5)) and abs(i.inertia[3]) < 1e-9 and abs(i.inertia[5]) < 1e-9 and abs(i.inertia[4]) > 1e-3

def test_link_with_only_zero_mass_bodies_has_no_inertial():   # Review Focus 4
    b = SceneBuilder("t"); c = b.component("面", [box((10, 10, 10), solid=False)]); b.place(c); s = b.build()
    out, _d = run(s, [])
    d = Diagnostics()
    assert mass.link_inertials(out, [lm("a")], d) == {} and ("W801", "link[a]") in [(x.code, x.where) for x in d.items]

def test_unphysical_inertia_still_written_with_w805():
    d = Diagnostics(); out = mass.link_inertials([bm(1, "a", 1.0, (0, 0, 0), (1.0, 1.0, 3.0, 0.0, 0.0, 0.0))], [lm("a")], d)
    assert "a" in out and d.codes() == ["W805"]

def _placed_box():
    b = SceneBuilder("t"); c = b.component("块", [box((10, 20, 30), center=(5, 0, 0))]); b.place(c, xyz=(100, 0, 0), rpy_deg=(0, 0, 90))
    m = 6000 * STEEL
    r = Frame.from_xyz_rpy((0, 0, 0), (0, 0, math.pi / 2)).to_mat4()
    return b, m, mass.parallel(mass.rotate(mass.box_inertia(m, (10, 20, 30)), r), m, (100.0, 5.0, 0.0))

def test_self_check():
    b, m, i = _placed_box(); b.set_physics(m, (100.0, 5.0, 0.0), i)
    d = Diagnostics(); r = mass.self_check(b.build(), d)
    assert r["ok"] and r["d_mass_rel"] < 1e-12 and r["d_com_mm"] < 1e-9 and d.codes() == []
    b.set_physics(m * 1.01, (100.0, 5.0, 0.0), i)
    d = Diagnostics(); assert not mass.self_check(b.build(), d)["ok"] and d.codes() == ["W804"]
    assert mass.self_check(_placed_box()[0].build(), Diagnostics()) is None


# ---- 收尾评审的修补 ----
def test_mirrored_rotated_instance_inertia_is_r_i_rt():
    # 绕 z 转 30° 再 x 镜像：det = −1，惯量在设计坐标里应是 R·I·Rᵀ（I 绕质心）；积项不为 0，少一次旋转就会错
    b = SceneBuilder("t"); c = b.component("块", [box((10, 20, 30), center=(5, 0, 0))])
    b.place(c, xyz=(100, 0, 0), rpy_deg=(0, 0, 30), mirror="x"); s = b.build()
    out, _d = run(s, [])
    (bm1,) = out
    t = s.instances[1].transform
    assert t[0] * (t[5] * t[10] - t[6] * t[9]) - t[1] * (t[4] * t[10] - t[6] * t[8]) + t[2] * (t[4] * t[9] - t[5] * t[8]) < 0
    R = [[t[0], t[1], t[2]], [t[4], t[5], t[6]], [t[8], t[9], t[10]]]
    m = 6000 * STEEL
    xx, yy, zz = mass.box_inertia(m, (10, 20, 30))[:3]
    I = [[xx, 0, 0], [0, yy, 0], [0, 0, zz]]
    want = [[sum(R[i][k] * I[k][l] * R[j][l] for k in range(3) for l in range(3)) for j in range(3)] for i in range(3)]
    assert bm1.inertia == pytest.approx((want[0][0], want[1][1], want[2][2], want[0][1], want[1][2], want[0][2]), rel=1e-9, abs=1e-9)
    assert abs(bm1.inertia[3]) > 1e-3                               # 转 30° 之后 xy 积项确实不为 0
    unmirrored = mass.box_inertia(m, (10, 20, 30))
    assert bm1.inertia[3] != pytest.approx(0.0) and bm1.inertia[0] != pytest.approx(unmirrored[0])


def test_zero_mass_bodies_are_not_counted_as_default_material():      # F2
    import types
    s = scene()                                                     # 壳里有一个面实体（质量 0）；其余 5 个实体有质量；全是默认材料「钢」
    out, _d = run(s, [])
    n_live = len(live(out))
    assert len(out) > n_live                                        # 确有零质量的
    cfg_ = types.SimpleNamespace(robot=types.SimpleNamespace(total_mass_kg=None), masses=[], sensors=[])
    d = Diagnostics()
    _inertials, report = mass.compute(cfg_, s, own(s), [lm("a")], {}, Finder(s, d), d)
    assert len(report["default_material"]["parts"]) == n_live
    w = [x for x in d.items if x.code == "W803"]
    assert len(w) == 1 and f"{n_live} 个" in w[0].message and "按实例计" in w[0].message


def test_link_whose_bodies_are_all_used_up_by_inner_rules_gets_w801():     # F3
    s = scene()
    owner = own(s); owner[(1, 0)] = "head"                          # 云台只有一个实体，单独一个 link
    out, d = run(s, [rule("mass[#1]", ["云台*"], 0.11), rule("mass[#2]", ["舵机*"], 0.055)], owner)
    assert not [b for b in out if b.link == "head"]                 # 外层的总重被里面两个舵机用完，云台的实体分到 0 被丢掉
    d2 = Diagnostics(); res = mass.link_inertials(out, [lm("a"), lm("head")], d2, owner)
    assert "head" not in res and ("W801", "link[head]") in [(x.code, x.where) for x in d2.items]


def test_self_check_fails_when_fusion_total_is_zero_but_ours_is_not():     # F4
    b, m, i = _placed_box(); b.set_physics(0.0, (0.0, 0.0, 0.0), (0.0,) * 6)
    # 把块的物理属性保留，整机总量设成 0：Fusion 说没有质量，我们却有 → 不通过
    d = Diagnostics(); r = mass.self_check(b.build(), d)
    assert not r["ok"] and d.codes() == ["W804"] and "0" in d.items[0].message and "Fusion" in d.items[0].message

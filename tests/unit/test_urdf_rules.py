import pytest
from helpers.urdf_rules import lint_urdf_text

DOC = '<robot name="r"><link name="a"/><link name="b"/><joint name="j" type="%s"><parent link="a"/><child link="b"/>%s</joint></robot>'
FULL = '<limit lower="-1" upper="1" effort="1" velocity="1"/>'

@pytest.mark.parametrize("typ, inner, ok", [
    ("revolute", '<axis xyz="0 0 1"/>' + FULL, True), ("prismatic", FULL, True), ("continuous", '<axis xyz="0 0 1"/>', True), ("fixed", "", True),
    ("revolute", '<axis xyz="0 0 1"/>', False),  # 没有 limit
    ("prismatic", '<limit lower="0" upper="1" effort="1"/>', False),  # 缺 velocity
    ("revolute", '<limit lower="0" upper="x" effort="1" velocity="1"/>', False),  # 不是数字
    ("continuous", '<axis xyz="0 0 0"/>', False), ("hinge", "", False)])
def test_joint_rules(typ, inner, ok):
    assert (lint_urdf_text(DOC % (typ, inner)) == []) is ok

def test_structure_rules():
    assert lint_urdf_text('<robot name="r"><link name="a"/><link name="a"/></robot>') != []  # 重名
    assert lint_urdf_text('<robot name="r"><link name="a"/><link name="b"/></robot>') != []  # 两个根
    assert lint_urdf_text((DOC % ("fixed", "")).replace('child link="b"', 'child link="zz"')) != []  # 引用了不存在的 link
    assert lint_urdf_text((DOC % ("fixed", '<mimic joint="nope"/>'))) != [] and lint_urdf_text("<robot/>") != []

MASS1 = '<mass value="1"/>'
INERTIA1 = '<inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/>'
@pytest.mark.parametrize("inertial, bad", [
    ('<inertial><mass value="0"/>' + INERTIA1 + '</inertial>', True),
    ('<inertial>' + INERTIA1 + '</inertial>', True),
    ('<inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" izz="1"/></inertial>', True),
    ('<inertial><mass value="1"/><inertia ixx="1" ixy="0" ixz="0" iyy="1" iyz="0" izz="nan"/></inertial>', True),
    ('<inertial><mass value="1"/><inertia ixx="0" ixy="0" ixz="0" iyy="1" iyz="0" izz="1"/></inertial>', True),
    ('<inertial><mass value="inf"/>' + INERTIA1 + '</inertial>', True),
    ('<inertial><mass value="1"/>' + INERTIA1 + '</inertial>', False),
])
def test_inertial_rules(inertial, bad):
    text = '<robot name="r"><link name="a">%s</link></robot>' % inertial
    assert (lint_urdf_text(text) != []) == bad

def test_at_most_one_inertial_per_link():
    one = '<inertial>' + MASS1 + INERTIA1 + '</inertial>'
    assert lint_urdf_text('<robot name="r"><link name="a">%s%s</link></robot>' % (one, one)) != []


def test_collision_needs_geometry():
    bad = '<robot name="r"><link name="a"><collision><origin xyz="0 0 0" rpy="0 0 0"/></collision></link></robot>'
    assert lint_urdf_text(bad) != []
    ok = bad.replace("</collision>", '<geometry><mesh filename="m.dae"/></geometry></collision>')
    assert lint_urdf_text(ok) == []

import pytest
from fakes.scenes import library as L
from furdf.core.config import sensor_joint_name
from furdf.core.model import FOOTPRINT_JOINT, FOOTPRINT_LINK
from furdf.core.vec import mat4_apply
from helpers.build import cfg, near

COUNT = {"arm3": 7, "gripper": 4, "wheeled": 18, "drone_yup": 7, "gantry": 5, "messy": 7}  # 实例数，含根

@pytest.mark.parametrize("name", sorted(L.SCENES))
def test_scene_loads(name, tmp_path):
    b, text, truth = L.SCENES[name](); s = b.build(); c, d = cfg(tmp_path, text)
    assert c is not None and not [x for x in d.codes() if x[0] in "EW"], d.format_text()
    want = {j.name for j in c.joints} | {sensor_joint_name(x.name) for x in c.sensors} | ({FOOTPRINT_JOINT} if c.base.footprint else set())
    assert set(truth["joints"]) == want and (truth["root"] == FOOTPRINT_LINK) == c.base.footprint
    assert len(s.instances) == COUNT[name] and getattr(L, name)()[1] == text

def test_wheeled_scene_assumptions():
    inst = {i.path: i for i in L.wheeled()[0].instances}
    assert [inst[(f"轮组:{k}",)].mirrored for k in (1, 2, 3, 4)] == [False, False, True, True] and inst[("轮组:3", "滚子:2")].mirrored
    assert near(mat4_apply(inst[("轮组:3", "滚子:2")].transform, (5, 0, -8)), (-175, -150, 2), 1e-9)  # 镜像后 x 反向；滚子底 = 地面 2.0

def test_examples_listed():
    assert sorted(p.name for p in L.EX.glob("*.toml")) == ["arm_3dof.toml", "drone_y_up.toml", "gantry_3axis.toml", "gripper_mimic.toml", "wheeled_base.toml"]
    assert L.SCENE_NAMES == tuple(L.SCENES) and len(L.SCENE_NAMES) == 6

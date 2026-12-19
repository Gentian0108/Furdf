from fakes.scenes.builder import SceneBuilder, box, cyl

def add_lidar(b, parent=0, xyz=(0, 0, 0), rpy_deg=(0, 0, 0), mirror=None, cad_up="y"):
    asm = b.place(b.component("MID-360_4_ASM_2_ASM"), parent=parent, xyz=xyz, rpy_deg=rpy_deg, mirror=mirror)
    if cad_up == "z":  # Z 朝上的 CAD：外壳三边排序后仍是 65、65、60
        shell, plug = [box((65, 65, 28), center=(0, 0, 14), name="底座"), cyl(30, 32, axis="z", center=(0, 0, 44), name="视窗")], (25, 0, 8)
    else:  # 接插件往 +x 伸出外壳 7.9 mm（和厂商 CAD 一样），整体包围盒偏向一侧
        shell, plug = [box((65, 28, 65), center=(0, 14, 0), name="底座"), cyl(30, 32, axis="y", center=(0, 44, 0), name="视窗")], (35.4, 8, 0)
    b.place(b.component("MID-360_4_1_1", shell), parent=asm)
    b.place(b.component("MID-360_4_3_2", [box((10, 10, 10))]), parent=asm, xyz=plug)
    return asm


import math
from pathlib import Path

EX = Path(__file__).resolve().parents[3] / "Furdf" / "spec" / "examples"
C30, S30 = math.cos(math.radians(30)), math.sin(math.radians(30))
def _text(name): return (EX / name).read_text(encoding="utf-8")
def _j(xyz, rpy=(0, 0, 0), axis=None): return {"xyz_mm": xyz, "rpy_deg": rpy, "axis": axis}
def _truth(root, ground, joints): return {"root": root, "ground_mm": ground, "joints": joints}
def _rows(b, rows):
    for name, bodies, xyz in rows: b.place(b.component(name, bodies), xyz=xyz)

def _arm3():
    b = SceneBuilder("arm3")
    _rows(b, [("Base", [box((120, 120, 40), center=(0, 0, 20))], (0, 0, 0)), ("ShoulderMotor", [cyl(30, 60)], (0, 0, 70)),
              ("UpperArm", [box((40, 40, 200), center=(0, 0, 100))], (25, 0, 100)), ("ElbowMotor", [cyl(20, 50, axis="y")], (25, 0, 300)),
              ("Forearm", [box((150, 30, 30), center=(75, 0, 0))], (25, 0, 300)), ("Wrist", [box((40, 40, 40))], (195, 0, 300))])
    return b, _text("arm_3dof.toml"), _truth("base_link", None, {
        "joint1": _j((0, 0, 170), axis=(0, 0, 1)), "joint2": _j((25, 0, 130), axis=(0, 1, 0)),
        "joint3": _j((150 * C30, 0, 150 * S30), (0, 15, 0), (0, 0, 1)), "tool0_joint": _j((0, 0, 40 * math.sqrt(2)), (0, 0, 90))})

def _gripper():
    b = SceneBuilder("gripper")
    _rows(b, [("Palm", [box((80, 40, 20), center=(0, 0, 10))], (0, 0, 0))])
    finger = b.component("Finger", [box((10, 20, 60), center=(0, 0, 30))])
    b.place(finger, xyz=(25, 0, 20), index=1); b.place(finger, xyz=(-25, 0, 20), index=2)
    return b, _text("gripper_mimic.toml"), _truth("palm", None, {
        "finger_left_joint": _j((25, 0, 50), axis=(1, 0, 0)), "finger_right_joint": _j((-25, 0, 50), axis=(1, 0, 0))})

def _wheeled():
    b = SceneBuilder("wheeled"); b.place(b.component("底盘", [box((300, 400, 60))]), xyz=(0, 0, 80))
    unit, hub, roller = b.component("轮组"), b.component("轮毂", [cyl(50, 30, axis="x")]), b.component("滚子", [cyl(8, 20, axis="y")])
    for k, (x, y) in enumerate([(170, -150), (170, 150), (-170, -150), (-170, 150)], 1):
        u = b.place(unit, xyz=(x, y, 60), mirror="x" if x < 0 else None, index=k)
        b.place(hub, parent=u, index=1); b.place(roller, parent=u, xyz=(0, 0, 50), index=1); b.place(roller, parent=u, xyz=(0, 0, -50), index=2)
    w = lambda x, y: _j((x, y, 0), axis=(0, 1, 0))
    return b, _text("wheeled_base.toml"), _truth("base_footprint", 2.0, {
        "base_footprint_joint": _j((0, 0, 58)), "wheel_1_joint": w(150, 170), "wheel_2_joint": w(-150, 170),
        "wheel_3_joint": w(150, -170), "wheel_4_joint": w(-150, -170)})

def _drone_yup():
    b = SceneBuilder("drone")
    _rows(b, [("Body", [box((100, 30, 100))], (0, 50, 0))])
    rotor = b.component("Rotor", [cyl(40, 5, axis="y")])
    for k, (x, z) in enumerate([(80, -80), (-80, -80), (-80, 80), (80, 80)], 1):
        b.place(rotor, xyz=(x, 70, z), index=k)
    cam = b.component("Camera", [box((30, 30, 20), name="壳"), cyl(10, 10, center=(0, 0, 15), name="镜头")])
    b.place(cam, xyz=(0, 30, -60), rpy_deg=(160, 0, 0))
    ax = (0, 0, 1)
    return b, _text("drone_y_up.toml"), _truth("base_link", None, {
        "rotor_1_joint": _j((80, -80, 20), axis=ax), "rotor_2_joint": _j((80, 80, 20), axis=ax),
        "rotor_3_joint": _j((-80, 80, 20), axis=ax), "rotor_4_joint": _j((-80, -80, 20), axis=ax),
        "cam_joint": _j((60, 0, -20), (0, 20, 0), None)})

def _gantry():
    b = SceneBuilder("gantry")
    _rows(b, [("Frame", [box((600, 400, 20), center=(0, 0, 10))], (0, 0, 0)), ("Bridge", [box((40, 400, 40))], (100, 0, 200)),
              ("Carriage", [box((60, 60, 60))], (100, 50, 200)), ("Spindle", [cyl(10, 120)], (100, 50, 140))])
    return b, _text("gantry_3axis.toml"), _truth("base_link", None, {
        "x_joint": _j((100, 0, 200), axis=(1, 0, 0)), "y_joint": _j((-100, 50, 0), axis=(0, 1, 0)), "z_joint": _j((0, 0, -60), axis=(0, 0, -1))})

def _messy():
    b = SceneBuilder("messy")
    _rows(b, [("连接座\x7f", [box((200, 200, 20), center=(0, 0, 10))], (0, 0, 0)), ("GB/T 276 轴承", [cyl(25, 16, split=True)], (0, 0, 28)),
              ("电机+减速器", [box((60, 60, 30), center=(0, 0, 15), name="定子"), cyl(20, 40, center=(0, 0, 50), name="转子")], (0, 0, 36)),
              ("支架:左", [box((20, 80, 60))], (30, 0, 136)), ("定位销", [cyl(3, 20)], (0, 0, 200))])
    b.place(b.component("线束", [box((10, 10, 10))]), xyz=(150, 0, 30), visible=False)
    return b, MESSY_TOML, _truth("base_link", None, {"turret_joint": _j((0, 0, 116), axis=(0, 0, 1))})

MESSY_TOML = '''[robot]
name = "messy_bot"
front = "+X"
up = "+Z"
exclude = ["定位销"]
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["*"]
[[link]]
name = "turret_link"
parts = [{ name = "支架:左" }, { name = "电机+减速器", body = "转子" }]
[[joint]]
name = "turret_joint"
type = "revolute"
parent = "base_link"
child = "turret_link"
axis = { feature = "cylinder", part = { name = "GB/T 276 轴承" } }
limit = { lower_deg = -90, upper_deg = 90, effort = 10, velocity_deg_s = 90 }
'''

SCENES = {"arm3": _arm3, "gripper": _gripper, "wheeled": _wheeled, "drone_yup": _drone_yup, "gantry": _gantry, "messy": _messy}
SCENE_NAMES = tuple(SCENES)


def arm3(): b, text, truth = SCENES["arm3"](); return b.build(), text, truth
def gripper(): b, text, truth = SCENES["gripper"](); return b.build(), text, truth
def wheeled(): b, text, truth = SCENES["wheeled"](); return b.build(), text, truth
def drone_yup(): b, text, truth = SCENES["drone_yup"](); return b.build(), text, truth
def gantry(): b, text, truth = SCENES["gantry"](); return b.build(), text, truth
def messy(): b, text, truth = SCENES["messy"](); return b.build(), text, truth


def write_work(name, work_dir, segments=48):
    work_dir = Path(work_dir); work_dir.mkdir(parents=True, exist_ok=True)
    b, text, _ = SCENES[name]()
    cfg_path = work_dir / "robot.toml"; cfg_path.write_text(text, encoding="utf-8")
    b.write_cache(work_dir / "cache", segments)
    return cfg_path

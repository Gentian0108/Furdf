"""Blender 层测试用的三个小场景（blocks、hinge、brick）；尺寸见计划 5 任务 1，后面任务的期望值都从这里算。"""
from pathlib import Path

from fakes.scenes.builder import SceneBuilder, box, cyl


def _blocks(up="+Z"):
    b = SceneBuilder("blocks")
    b.place(b.component("slab", [box((40, 20, 10))]), xyz=(100, 0, 50), rpy_deg=(0, 0, 90), index=1)
    b.place(b.component("tilted", [box((40, 20, 10))]), xyz=(0, -40, 0), rpy_deg=(30, 0, 0), index=1)
    wedge = b.component("wedge", [box((30, 20, 10), center=(25, 0, 0))])   # 偏心：镜像后位置会变
    b.place(wedge, xyz=(0, 100, 0), index=1)
    b.place(wedge, xyz=(0, 100, 0), mirror="x", index=2)
    parts = {"slab": "slab", "tilt": "tilted", "wedge": "wedge:1", "mirror": "wedge:2"}
    text = f'[robot]\nname = "blocks"\nfront = "+X"\nup = "{up}"\n[base]\nlink = "base_link"\nfootprint = true\nground = "lowest_point"\n[[link]]\nname = "base_link"\n'
    for n, part in parts.items():
        text += (f'[[link]]\nname = "{n}_link"\nparts = ["{part}"]\n'
                 f'[[joint]]\nname = "{n}_joint"\ntype = "fixed"\nparent = "base_link"\nchild = "{n}_link"\n')
    return b, text


def _hinge():
    b = SceneBuilder("hinge")
    b.place(b.component("plate", [box((200, 120, 20))]), xyz=(0, 0, 10), index=1)
    b.place(b.component("pin", [cyl(10, 40, axis="z")]), xyz=(60, 0, 40), index=1)
    b.place(b.component("arm", [box((120, 30, 10))]), xyz=(110, 0, 65), index=1)
    b.place(b.component("block", [box((20, 20, 20))]), xyz=(150, 0, 80), index=1)
    text = '''[robot]
name = "hinge"
front = "+X"
up = "+Z"
[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["plate", "pin"]
color = [0.9, 0.2, 0.1]
[[link]]
name = "arm_link"
parts = ["arm"]
color = [0.1, 0.2, 0.9]
[[link]]
name = "slide_link"
parts = ["block"]
color = [0.2, 0.8, 0.2]
[[joint]]
name = "arm_joint"
type = "revolute"
parent = "base_link"
child = "arm_link"
axis = { feature = "largest_cylinder", part = "pin", direction = "up" }
zero_offset_deg = 30
limit = { lower_deg = -90, upper_deg = 90 }
[[joint]]
name = "slide_joint"
type = "prismatic"
parent = "arm_link"
child = "slide_link"
axis = "+X"
zero_offset_mm = 12
limit = { lower_mm = 0, upper_mm = 50 }
'''
    return b, text


def _brick():
    b = SceneBuilder("brick")
    b.place(b.component("brick", [box((400, 200, 100))]), xyz=(50, 0, 50), index=1)
    text = '[robot]\nname = "brick"\nfront = "+X"\nup = "+Z"\n[base]\nlink = "base_link"\n[[link]]\nname = "base_link"\nparts = ["*"]\ncolor = [0.9, 0.2, 0.1]\n'
    return b, text


def _clash(collision=True):
    b = SceneBuilder("clash")
    b.place(b.component("plate", [box((200, 100, 20))]), xyz=(0, 0, 10), index=1)
    b.place(b.component("arm", [box((100, 20, 20))]), xyz=(50, 0, 25), index=1)       # 伸进底板 5 mm：相邻
    b.place(b.component("tool", [box((20, 20, 20))]), xyz=(-80, 0, 15), index=1)      # 伸进底板 5 mm，和 arm 不碰：不相邻
    text = f'''[robot]
name = "clash"
front = "+X"
up = "+Z"
{"" if collision else "collision = false" + chr(10)}[base]
link = "base_link"
[[link]]
name = "base_link"
parts = ["plate"]
[[link]]
name = "arm_link"
parts = ["arm"]
[[link]]
name = "tool_link"
parts = ["tool"]
[[joint]]
name = "arm_joint"
type = "revolute"
parent = "base_link"
child = "arm_link"
axis = "+Z"
origin = {{ feature = "point", xyz_mm = [0, 0, 25] }}
limit = {{ lower_deg = -90, upper_deg = 90 }}
[[joint]]
name = "tool_joint"
type = "fixed"
parent = "arm_link"
child = "tool_link"
'''
    return b, text


_SCENES = {"blocks": _blocks, "hinge": _hinge, "brick": _brick, "clash": _clash}


def write_extra(name: str, work_dir, **kw) -> Path:
    """建文件夹、写网格缓存和 <name>.toml，返回配置路径。blocks 可给 up=。"""
    work_dir = Path(work_dir)
    work_dir.mkdir(parents=True, exist_ok=True)
    b, text = _SCENES[name](**kw)
    b.write_cache(work_dir / "cache")
    path = work_dir / f"{name}.toml"
    path.write_text(text, encoding="utf-8")
    return path

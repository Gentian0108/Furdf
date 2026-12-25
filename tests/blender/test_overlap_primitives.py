"""几何体碰撞形状（box / cylinder / capsule / sphere）在 Blender overlap 步骤中的端到端穿插检查测试。"""
import json

from fakes.scenes.extra import write_extra
from helpers.blender_run import run_furdf


def test_overlap_handles_primitive_collision_shapes(tmp_path):
    cfg = write_extra("clash", tmp_path)
    # clash 场景有 base_link、arm_link、tool_link 互相穿插；把三个 link 分别改成 box、capsule、sphere 几何体碰撞
    text = cfg.read_text(encoding="utf-8")
    text = text.replace('name = "base_link"\n', 'name = "base_link"\ncollision = "box"\n', 1)
    text = text.replace('name = "arm_link"\n', 'name = "arm_link"\ncollision = "capsule"\n', 1)
    text = text.replace('name = "tool_link"\n', 'name = "tool_link"\ncollision = "sphere"\n', 1)
    cfg.write_text(text, encoding="utf-8")

    r = run_furdf("build", "--config", str(cfg), "--until", "overlap")
    assert r.returncode == 0, r.stdout[-3000:]
    data = json.loads((tmp_path / "cache" / "build" / "overlap.json").read_text(encoding="utf-8"))
    assert (data["format"], data["version"], data["links"]) == ("furdf.overlap", 1, 3)
    assert [(p["a"], p["b"], p["adjacent"]) for p in data["pairs"]] == [
        ("arm_link", "base_link", True),
        ("base_link", "tool_link", False),
    ]
    urdf_xml = (tmp_path / "clash.urdf").read_text(encoding="utf-8")
    assert "<box " in urdf_xml and "<cylinder " in urdf_xml and "<sphere " in urdf_xml

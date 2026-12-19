import shutil

import pytest

from fakes.scenes.extra import write_extra
from helpers.blender_run import run_furdf, run_in_blender

PIXELS = r'''
import bpy
import numpy as np
out = {}
for path in ARGS:
    img = bpy.data.images.load(path)
    w, h = img.size
    px = np.empty(w * h * img.channels, dtype=np.float32)
    img.pixels.foreach_get(px)
    px = px.reshape(h, w, img.channels)[:, :, :3]
    bg = px[0, 0]
    fg = (np.abs(px - bg).max(axis=2) > 0.02)
    ys, xs = np.nonzero(fg)
    if len(xs):
        x0, x1, y0, y1 = int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max())
        wfrac, hfrac = (x1 - x0 + 1) / w, (y1 - y0 + 1) / h
        touch = bool(x0 == 0 or y0 == 0 or x1 == w - 1 or y1 == h - 1)
    else:
        wfrac = hfrac = 0.0
        touch = False
    r, b = px[:, :, 0], px[:, :, 2]
    out[path.replace("\\", "/").rsplit("/", 1)[-1]] = {
        "size": [w, h], "bg": [float(c) for c in bg], "wfrac": wfrac, "hfrac": hfrac, "touch": touch,
        "red": float((fg & (r > 1.5 * b)).sum()) / (w * h), "blue": float((fg & (b > 1.5 * r)).sum()) / (w * h)}
emit(out)
'''
FOUR = ["front.png", "left.png", "overview.png", "top.png"]


def render(cfg):
    r = run_furdf("build", "--config", str(cfg), "--until", "render")
    assert r.returncode == 0, r.stdout[-3000:]
    return sorted(p.name for p in (cfg.parent / "renders").glob("*")) if (cfg.parent / "renders").is_dir() else []


def test_auto_framing_matches_bounding_box(tmp_path):
    assert render(write_extra("brick", tmp_path)) == FOUR                # 一个 400 × 200 × 100 的方块；没有活动关节，不出 moved.png
    out = run_in_blender(PIXELS, *(str(tmp_path / "renders" / n) for n in FOUR))
    k = 1600 / 1200
    for name, w, h in (("top.png", 200, 400), ("front.png", 200, 100), ("left.png", 400, 100)):     # 画面里横向、纵向各多少 mm
        scale = 1.1 * max(w, h * k)                                      # 正交相机画面的宽度
        im = out[name]
        assert im["size"] == [1600, 1200] and im["touch"] is False
        assert im["wfrac"] == pytest.approx(w / scale, abs=0.01) and im["hfrac"] == pytest.approx(h / (scale / k), abs=0.01)
        assert im["bg"] == pytest.approx([1.0, 1.0, 1.0], abs=0.02)      # 白底
        assert im["red"] > 0.1 and im["blue"] == 0.0                     # link 的颜色是 [0.9, 0.2, 0.1]
    assert out["overview.png"]["wfrac"] == pytest.approx(1 / 1.1, abs=0.01) and out["overview.png"]["touch"] is False


def test_links_are_coloured_and_moved_pose_is_rendered(tmp_path):
    cfg = write_extra("hinge", tmp_path)                                 # base_link 红、arm_link 蓝；有活动关节
    assert render(cfg) == sorted(FOUR + ["moved.png"])
    out = run_in_blender(PIXELS, *(str(tmp_path / "renders" / n) for n in ("overview.png", "moved.png", "top.png")))
    assert all(im["touch"] is False and im["red"] > 0.01 and im["blue"] > 0.01 for im in out.values())
    assert out["overview.png"] != out["moved.png"]                       # 关节动了，画面不一样
    (tmp_path / "renders" / "stale.png").write_bytes(b"x")
    shutil.rmtree(tmp_path / "meshes")                                   # 任务 8 之前：强制重跑来验证旧图会被清掉
    assert run_furdf("build", "--config", str(cfg), "--until", "render", "--force").returncode == 0
    assert sorted(p.name for p in (tmp_path / "renders").iterdir()) == sorted(FOUR + ["moved.png"])


def _text_chunks(path):
    """PNG 里全部文字块（tEXt / zTXt / iTXt）的关键字。"""
    data = path.read_bytes()
    assert data[:8] == b"\x89PNG\r\n\x1a\n"
    keys, i = [], 8
    while i < len(data):
        n, kind = int.from_bytes(data[i:i + 4], "big"), data[i + 4:i + 8]
        if kind in (b"tEXt", b"zTXt", b"iTXt"):
            keys.append(data[i + 8:i + 8 + n].split(b"\0", 1)[0].decode("latin-1"))
        i += 12 + n
    return keys


def test_images_carry_no_metadata(tmp_path):
    cfg = write_extra("brick", tmp_path)       # Blender 默认把 .blend 的绝对路径、日期、相机名等写进 PNG 文字块，图一发出去就带上了本机用户名
    names = render(cfg)
    assert names == FOUR
    assert {n: _text_chunks(tmp_path / "renders" / n) for n in names} == {n: [] for n in names}


def test_no_meshes_no_images(tmp_path):
    cfg = write_extra("brick", tmp_path)
    shutil.rmtree(tmp_path / "cache" / "meshes")                         # 还没导网格（I704）
    assert render(cfg) == []

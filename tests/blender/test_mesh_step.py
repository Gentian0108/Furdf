import json
import math
import struct

import pytest

from fakes.scenes import library
from fakes.scenes.extra import write_extra
from furdf.core import meshfmt, model, structure, vec
from helpers.blender_run import run_furdf
from helpers.outputs import bbox, dae, mesh_signed_volume

S30, C30 = math.sin(math.radians(30)), math.cos(math.radians(30))


def build_until_mesh(cfg):
    r = run_furdf("build", "--config", str(cfg), "--until", "mesh")
    assert r.returncode == 0, r.stdout[-3000:]
    return json.loads((cfg.parent / "cache" / "build" / "mesh_stats.json").read_text(encoding="utf-8"))


def manifest_rows(work):
    text = (work / "cache" / "meshes" / "manifest.jsonl").read_text(encoding="utf-8")
    return [json.loads(line) for line in text.splitlines() if line.strip()]


def test_mirrored_part_is_flipped_back_to_outward(tmp_path):
    cfg = write_extra("blocks", tmp_path)
    build_until_mesh(cfg)
    (tmp_path / "meshes" / "slab_link.dae").unlink()                 # 产出被删了：下一次不能跳过 mesh 步骤
    build_until_mesh(cfg)
    assert (tmp_path / "meshes" / "slab_link.dae").exists()
    for link, x0, x1 in (("wedge_link", 0.010, 0.040), ("mirror_link", -0.040, -0.010)):
        P, N, T, _ = dae(tmp_path / "meshes" / f"{link}.dae")
        lo, hi = bbox(P)
        assert (lo[0], hi[0]) == pytest.approx((x0, x1), abs=1e-5)
        assert mesh_signed_volume(P, T) == pytest.approx(30 * 20 * 10 * 1e-9, rel=5e-3)      # 没翻回来的话是 -6e-6
        for a, b, c in T:
            face = vec.cross(vec.sub(P[b[0]], P[a[0]]), vec.sub(P[c[0]], P[a[0]]))
            assert all(vec.dot(face, N[k[1]]) > 0 for k in (a, b, c))                   # 存的法向和绕向同侧


@pytest.mark.parametrize("up, lowest, first", [
    ("+Z", -(10 * S30 + 5 * C30), "tilted:1"),             # -9.330127
    ("+Y", -40 - (10 * C30 + 5 * S30), "tilted:1"),        # -51.160254
    ("-Z", -55.0, "slab:1")])
def test_lowest_point_is_measured_along_up(tmp_path, up, lowest, first):
    stats = build_until_mesh(write_extra("blocks", tmp_path, up=up))
    assert stats["ground_lowest_mm"] == pytest.approx(lowest, abs=1e-4)
    lp = stats["lowest_parts"]
    assert len(lp) == 4 and lp[0]["instance_path"] == [first] and lp[0]["body"] == 0
    assert [p["height_mm"] for p in lp] == sorted(p["height_mm"] for p in lp) and lp[0]["height_mm"] == stats["ground_lowest_mm"]


def test_boxes_land_where_the_plan_says(tmp_path):
    cfg = write_extra("blocks", tmp_path)
    (tmp_path / "meshes").mkdir()
    (tmp_path / "meshes" / "ghost_link.dae").write_text("x", encoding="utf-8")
    stats = build_until_mesh(cfg)
    P, N, T, unit = dae(tmp_path / "meshes" / "slab_link.dae")
    assert unit == 1.0
    lo, hi = bbox(P)
    assert lo == pytest.approx((0.090, -0.020, 0.045), abs=1e-5) and hi == pytest.approx((0.110, 0.020, 0.055), abs=1e-5)
    assert (len(P), len(N), len(T)) == (8, 6, 12)
    assert (stats["format"], stats["version"]) == ("furdf.mesh_stats", 1)
    assert len(stats["parts"]) == 3
    assert sorted((l["name"], l["tri"], l["dae"]) for l in stats["links"]) == [(f"{n}_link", 12, f"meshes/{n}_link.dae") for n in ("mirror", "slab", "tilt", "wedge")]
    assert sorted(p.name for p in (tmp_path / "meshes").iterdir()) == ["mirror_link.dae", "slab_link.dae", "tilt_link.dae", "wedge_link.dae"]
    for p in stats["parts"]:
        assert p["tol_mm"] == pytest.approx(0.08) and p["relative_only"] is False and p["dev_max_mm"] <= p["tol_mm"]
    assert all(l["dae"] == f"meshes/{l['name']}.dae" and (tmp_path / l["dae"]).is_file() for l in stats["links"]) and ("package" + "://") not in json.dumps(stats)   # 路径是相对的


def test_wheeled_scene_lowest_point_and_mirrored_wheels(tmp_path):
    stats = build_until_mesh(library.write_work("wheeled", tmp_path))
    plan = model.load_plan(tmp_path / "cache" / "build" / "plan.json")
    files = {(e["key"], e["body"]): e for e in manifest_rows(tmp_path)}

    def tris(ref):
        recs = meshfmt.read_stl(tmp_path / "cache" / "meshes" / ref.file)
        s = files[(ref.key, ref.body)]["unit_mm"]
        return [[tuple(t[3 + 3 * c + a] * s for a in range(3)) for c in range(3)] for t in meshfmt.REC.iter_unpack(recs)]

    lowest = min(vec.dot(vec.mat4_apply(ref.transform, v), plan.up) for refs in plan.meshes.values() for ref in refs if ref.ground
                 for tri in tris(ref) for v in tri)
    assert stats["ground_lowest_mm"] == pytest.approx(lowest, abs=1e-6)
    assert len(stats["lowest_parts"]) == 5
    assert any(ref.mirrored for refs in plan.meshes.values() for ref in refs)
    for link, refs in plan.meshes.items():
        if not refs:
            continue
        want = 0.0
        for ref in refs:
            want += mesh_signed_volume([v for tri in tris(ref) for v in tri], [(3 * i, 3 * i + 1, 3 * i + 2) for i in range(len(tris(ref)))])
        P, _N, T, _ = dae(tmp_path / "meshes" / f"{link}.dae")
        assert mesh_signed_volume(P, T) * 1e9 == pytest.approx(want, rel=0.03)


def test_link_whose_meshes_are_all_empty_is_an_error(tmp_path):
    cfg = write_extra("blocks", tmp_path)
    st = structure.load(tmp_path / "cache" / "structure.json")
    key = next(c.key for c in st.components.values() if c.name == "slab")
    row = next(r for r in manifest_rows(tmp_path) if r["key"] == key)
    (tmp_path / "cache" / "meshes" / row["file"]).write_bytes(b"\0" * 80 + struct.pack("<I", 0))
    r = run_furdf("build", "--config", str(cfg), "--until", "mesh")
    assert r.returncode == 1
    assert "E707" in r.stdout and "slab_link" in r.stdout
    assert not (tmp_path / "meshes" / "slab_link.dae").exists()


def test_preset_mode_uses_whole_budget_and_says_relative_only(tmp_path):
    cfg = write_extra("blocks", tmp_path)
    path = tmp_path / "cache" / "meshes" / "manifest.jsonl"
    rows = manifest_rows(tmp_path)
    for r in rows:
        r.update(mode="preset", surface_deviation_mm=None, preset="high")
    path.write_text("".join(json.dumps(r) + "\n" for r in rows), encoding="utf-8")
    stats = build_until_mesh(cfg)
    assert stats["parts"]
    for p in stats["parts"]:
        assert p["tol_mm"] == pytest.approx(0.1) and p["relative_only"] is True

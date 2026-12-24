import hashlib, json, math, random, re, shutil, subprocess, sys, tomllib
import xml.etree.ElementTree as ET
from collections.abc import Iterable
from pathlib import Path
import pytest
from furdf.core import cli, mjcf, mjcheck
from furdf.core.diag import Diagnostics
from furdf.core.model import load_model
from furdf.core.urdf import compare_axes, compare_inertia, compare_meshes, read_urdf
from helpers.golden import ARM_05
from helpers.mjcf_fk import axis_angles_deg, read_joints, without_meshes
from helpers.tools import REPO

pytestmark = pytest.mark.acceptance
ARM = REPO / "examples" / "arm"
TOL_MM, TOL_DEG, MESH_TOL_MM = 1.0, 0.1, 1.0
needs_ref = pytest.mark.skipif(not (ARM / "reference.urdf").is_file(), reason="还没有参考 URDF")
needs_record = pytest.mark.skipif(not (ARM / "acceptance.json").is_file(), reason="验收 2 还没做")
SMALL = """<robot name="r"><link name="base"/><link name="l1"/><link name="l2"/><link name="l3"/><link name="tool"/>
<joint name="j1" type="revolute"><parent link="base"/><child link="l1"/><origin xyz="0 0 0.1" rpy="0 0 0"/></joint>
<joint name="j2" type="revolute"><parent link="l1"/><child link="l2"/><origin xyz="0 0.0823 0.2" rpy="1.5708 0 0"/></joint>
<joint name="j3" type="prismatic"><parent link="l2"/><child link="l3"/><origin xyz="0.30125 0 0"/></joint>
<joint name="jt" type="fixed"><parent link="l3"/><child link="tool"/></joint></robot>"""


def written_decimals(values: Iterable[str]) -> int:
    """各串按空白切成数，非零的里小数位数的最大值（科学计数法算 6，没有小数点算 0）；没有非零的数返回 99。"""
    best = None
    for text in values:
        for tok in text.split():
            if float(tok) == 0.0:
                continue
            if "e" in tok.lower():
                n = 6
            elif "." in tok:
                n = len(tok.split(".", 1)[1])
            else:
                n = 0
            best = n if best is None else max(best, n)
    return 99 if best is None else best


def ref_facts(root: ET.Element) -> dict:
    parent: dict[str, tuple[str, bool]] = {}
    movable, xyz, rpy = [], [], []
    for j in root.iter("joint"):
        is_movable = j.get("type") != "fixed"
        if is_movable:
            movable.append(j.get("name"))
        p, c = j.find("parent"), j.find("child")
        if p is not None and c is not None:
            parent[c.get("link")] = (p.get("link"), is_movable)
        o = j.find("origin")
        if o is not None:
            if o.get("xyz") is not None:
                xyz.append(o.get("xyz"))
            if o.get("rpy") is not None:
                rpy.append(o.get("rpy"))
    def depth(link: str) -> int:
        n = 0
        while link in parent:
            link, mv = parent[link]
            n += mv
        return n
    links = {l.get("name") for l in root.iter("link")} | set(parent)
    return {"movable": sorted(movable), "depth": max((depth(l) for l in links), default=0),
            "xyz_decimals": written_decimals(xyz), "rpy_decimals": written_decimals(rpy)}


def record():
    return json.loads((ARM / "acceptance.json").read_text(encoding="utf-8"))


def git_tree(commit: str) -> str:
    out = subprocess.run(["git", "rev-parse", f"{commit}:Furdf"], cwd=REPO, check=True, capture_output=True, text=True).stdout
    return re.sub(r"\s+", "", out)


def test_tolerance_budget_for_seven_joints_and_one_metre():
    xyz = 0.05 * math.sqrt(3) * 7              # xyz 写到 4 位小数：每个分量最多差 0.05 mm
    rpy = 0.5e-4 * 7                           # rpy 写到 4 位小数：每级最多差 0.00005 rad
    assert xyz + rpy * 1000.0 == pytest.approx(0.9562, abs=1e-4) and xyz + rpy * 1000.0 < TOL_MM
    assert math.degrees(rpy) == pytest.approx(0.02005, abs=1e-5) and math.degrees(rpy) < TOL_DEG


def test_ref_facts_on_a_small_urdf():
    assert ref_facts(ET.fromstring(SMALL)) == {"movable": ["j1", "j2", "j3"], "depth": 3, "xyz_decimals": 5, "rpy_decimals": 4}
    assert written_decimals(["0 0 0"]) == 99 and written_decimals(["1.57 0 0", "1e-3 0 0"]) == 6


@needs_ref
def test_reference_is_deep_enough_and_precise_enough():
    facts = ref_facts(ET.parse(ARM / "reference.urdf").getroot())
    assert 3 <= facts["depth"] <= 7 and facts["xyz_decimals"] >= 4 and facts["rpy_decimals"] >= 4


@pytest.fixture(scope="module")
def built(tmp_path_factory) -> Path:
    work = tmp_path_factory.mktemp("arm")
    shutil.copy2(ARM / "arm.toml", work / "arm.toml")
    (work / "cache").mkdir()
    shutil.copy2(ARM / "structure.json", work / "cache" / "structure.json")
    if (ARM / "sensors").is_dir():
        shutil.copytree(ARM / "sensors", work / "sensors")
    assert cli.main(["build", "--config", str(work / "arm.toml"), "--until", "urdf"]) == 0
    return work / f"{record()['robot']}.urdf"


@needs_record
def test_every_reference_axis_is_compared_and_within_tolerance(built):
    rows = compare_axes(read_urdf(built), read_urdf(ARM / "reference.urdf"))
    movable = set(ref_facts(ET.parse(ARM / "reference.urdf").getroot())["movable"])
    assert {r["joint"] for r in rows} == movable - set(record()["rounds"][-1]["skipped_joints"]) and len(rows) >= 3
    waived = {w["item"]: w for w in record()["rounds"][-1].get("accepted_axis_diffs", []) if w.get("confirmed")}
    bad = [(r["joint"], round(r["d_dist_mm"], 3), round(r["d_ang_deg"], 3)) for r in rows
           if (r["d_dist_mm"] >= TOL_MM or r["d_ang_deg"] >= TOL_DEG)
           and not ((w := waived.get(r["joint"])) and abs(w["d_dist_mm"] - r["d_dist_mm"]) <= 0.005
                    and abs(w["d_ang_deg"] - r["d_ang_deg"]) <= 0.005)]
    assert bad == [], f"超差 {bad}：逐项列给用户确认后才记进 acceptance.json 的 accepted_axis_diffs"


@needs_record
def test_every_reference_link_mesh_is_within_tolerance():
    ref_path, ours_path = ARM / "reference.urdf", ARM / f"{record()['robot']}.urdf"   # ours = 任务 6 Step 6 导出的成品（带 meshes/*.dae，不入库）
    ref = read_urdf(ref_path)
    ref_rows, _ = compare_meshes(ref, ref, ref_path, ref_path)                       # 参考自己和自己比：读得到网格的 link
    if not ref_rows:
        pytest.skip("参考 URDF 的网格没放进 examples/arm/（参考不带网格、没同意下载网格，或许可证不许入库）：只比了关节轴线")
    if not ours_path.is_file():
        pytest.skip("没有任务 6 在本机导出的带网格的成品 URDF（成品不入库；built 只到 urdf 步，没有网格）")
    ours = read_urdf(ours_path)
    rows, skipped = compare_meshes(ours, ref, ours_path, ref_path)
    assert skipped == [] and len(rows) >= 3
    assert {r["link"] for r in rows} == {r["link"] for r in ref_rows} & set(ours.links)    # 参考有网格、我们也有这个 link 的，都比上了
    waived = {w["item"]: w for w in record()["rounds"][-1].get("accepted_mesh_diffs", []) if w.get("confirmed")}
    bad = [(r["link"], round(r["d_center_mm"], 3), round(r["d_size_mm"], 3)) for r in rows
           if (r["d_center_mm"] > MESH_TOL_MM or r["d_size_mm"] > MESH_TOL_MM)
           and not ((w := waived.get(r["link"])) and abs(w["d_center_mm"] - r["d_center_mm"]) <= 0.005
                    and abs(w["d_size_mm"] - r["d_size_mm"]) <= 0.005)]
    assert bad == [], f"超差 {bad}：逐项列给用户（link、差值、原因），确认后才记进 acceptance.json 的 accepted_mesh_diffs"


@needs_record
def test_revolute_and_prismatic_limits_are_complete(built):
    for j in ET.parse(built).getroot().iter("joint"):
        if j.get("type") in {"revolute", "prismatic"}:
            assert set(j.find("limit").attrib) >= {"lower", "upper", "effort", "velocity"}, j.get("name")


@needs_record
def test_last_round_passed_with_the_tool_folder_untouched():
    last = record()["rounds"][-1]
    assert last["verdict"] == "pass" and last["code_changes"] == []
    # 这一轮不需要改工具时，commit_start == commit_end 是正常的（commit_end 是写记录那次提交之前的 HEAD）
    for sha in (last["commit_start"], last["commit_end"]):
        if subprocess.run(["git", "cat-file", "-e", f"{sha}^{{commit}}"], cwd=REPO, capture_output=True).returncode != 0:
            pytest.skip("验收 2 记录里的提交不在本仓库历史里（新历史、浅克隆或压缩合并）：只核对 verdict 和 code_changes")
    assert git_tree(last["commit_start"]) == git_tree(last["commit_end"])


MASS_TOL, COM_TOL_MM, INERTIA_TOL = 0.05, 2.0, 0.10


@needs_record
def test_tolerances_match_the_record():
    last = record()["rounds"][-1]
    assert (last["mass_tol"], last["com_tol_mm"], last["inertia_tol"]) == (MASS_TOL, COM_TOL_MM, INERTIA_TOL)


@needs_ref
@needs_record
def test_every_reference_link_inertia_is_within_tolerance_or_accepted(built):
    ours, ref = read_urdf(built), read_urdf(ARM / "reference.urdf")
    rows = compare_inertia(ours, ref)
    assert len(rows) == len(ref.inertials) and {r["link"] for r in rows} == set(ref.inertials)
    accepted = {d["item"]: d for d in record()["rounds"][-1]["accepted_inertia_diffs"] if d["confirmed"]}
    over = [r["link"] for r in rows if None in (r["d_mass_rel"], r["d_com_mm"], r["d_principal_rel"])
            or r["d_mass_rel"] > MASS_TOL or r["d_com_mm"] > COM_TOL_MM or r["d_principal_rel"] > INERTIA_TOL]
    assert [link for link in over if link not in accepted] == []
    # 豁免的数字也要和这次实测对得上（和轴线、网格的豁免同一个 0.005 余量），不能只按 link 名放行
    live = {r["link"]: r for r in rows}
    last = record()["rounds"][-1]
    stale = [(item, key, w[key], round(live[item][key], 4)) for item, w in accepted.items() for key in ("d_mass_rel", "d_com_mm", "d_principal_rel")
             if item not in live or live[item][key] is None or abs(w[key] - live[item][key]) > 0.005]
    assert stale == [], f"记录里的数字和实测对不上：{stale}"
    assert last["compared_inertia_links"] == len(rows)
    for key, rkey in (("max_d_mass_rel", "d_mass_rel"), ("max_d_com_mm", "d_com_mm"), ("max_d_principal_rel", "d_principal_rel")):
        assert abs(last[key] - max(r[rkey] for r in rows)) <= 0.005, key


@needs_record
def test_every_link_with_parts_has_an_inertial(built):
    doc = read_urdf(built)
    assert set(doc.inertials) == set(doc.links)


LOCAL = REPO / "examples" / "arm" / "so101.urdf"       # 本机构建的成品（未入库），计划 7 任务 10 复制进来


@needs_record
def test_non_adjacent_overlaps_are_confirmed():
    last = record()["rounds"][-1]
    other = {(p["a"], p["b"]) for p in last["overlap_pairs"] if not p["adjacent"]}
    ok = {(d["a"], d["b"]) for d in last["accepted_overlaps"] if d["confirmed"]}
    assert sorted(other - ok) == []


def test_every_visual_has_a_matching_collision():
    if not LOCAL.is_file():
        pytest.skip("缺本机构建的 so101.urdf：先做计划 7 任务 10 的 Step 5")
    root = ET.parse(LOCAL).getroot()
    assert any(link.findall("visual") for link in root.iter("link"))      # 0 == 0 不算数
    for link in root.iter("link"):
        assert len(link.findall("collision")) == len(link.findall("visual")), link.get("name")


# ---- MuJoCo 输出（0.4）：examples/arm/acceptance.json 的 "mujoco" 一节 ----
MENAGERIE = ARM / "reference_menagerie" / "so101.xml"
BUILD = ARM / "cache" / "build"


def mj_record() -> dict:
    return record()["mujoco"]


def need(path: Path, why: str):
    if not path.is_file():
        pytest.skip(f"没有{why}（本机构建的成品不入库）：{path.relative_to(REPO)}")


@pytest.fixture(scope="module")
def built_mjcf(tmp_path_factory) -> Path:
    """核心层单独构建到 mjcf 步（不要 Blender、没有网格）：CI 上也能比结构和关节。"""
    work = tmp_path_factory.mktemp("arm_mjcf")
    shutil.copy2(ARM / "arm.toml", work / "arm.toml")
    (work / "cache").mkdir()
    shutil.copy2(ARM / "structure.json", work / "cache" / "structure.json")
    if (ARM / "sensors").is_dir():
        shutil.copytree(ARM / "sensors", work / "sensors")
    assert cli.main(["build", "--config", str(work / "arm.toml"), "--until", "mjcf"]) == 0
    return work


def min_mass_links(build_dir: Path) -> list[str]:
    f = build_dir / "mjcf.json"
    return json.loads(f.read_text(encoding="utf-8")).get("min_mass_links", []) if f.is_file() else []


@needs_record
def test_so101_mjcf_structure_matches_urdf(built_mjcf):
    robot = record()["robot"]
    fresh = mjcf.structure_diffs(mjcf.read_mjcf(built_mjcf / f"{robot}.xml"), read_urdf(built_mjcf / f"{robot}.urdf"),
                                 min_mass_links(built_mjcf / "cache" / "build"))
    assert fresh == []
    if (ARM / f"{robot}.xml").is_file() and (ARM / f"{robot}.urdf").is_file():       # 本机完整构建（带网格）的成品也比一遍
        local = mjcf.structure_diffs(mjcf.read_mjcf(ARM / f"{robot}.xml"), read_urdf(ARM / f"{robot}.urdf"), min_mass_links(BUILD))
        assert local == []


def urdf_hash(path: Path) -> str:
    lines = path.read_bytes().split(b"\n")
    return hashlib.sha256(b"\n".join(l for l in lines if not l.startswith("<!-- 由 Furdf ".encode()))).hexdigest()


def build_arm_05(work: Path, until: str) -> Path:
    """换舵机之前的示例配置（手写 effort = 10, velocity_deg_s = 573），构建到 until 步；返回 work。"""
    (work / "cache").mkdir(parents=True, exist_ok=True)
    shutil.copy2(ARM_05, work / "arm.toml")
    shutil.copy2(ARM / "structure.json", work / "cache" / "structure.json")
    assert cli.main(["build", "--config", str(work / "arm.toml"), "--until", until]) == 0
    return work


@needs_record
def test_so101_urdf_unchanged(tmp_path):
    """旧配置加本机的网格缓存，URDF 除版本注释行外和 0.3.0 提交的那份逐字节相同。"""
    meshes = ARM / "cache" / "meshes"
    need(meshes / "manifest.jsonl", "本机的网格缓存")
    shutil.copytree(meshes, tmp_path / "cache" / "meshes")
    build_arm_05(tmp_path, "urdf")
    assert urdf_hash(tmp_path / "so101.urdf") == mj_record()["urdf_0_3_0_sha256"], "旧配置的 URDF 和 0.3.0 提交的那份不一样了"


@needs_record
def test_so101_uses_the_builtin_servo(built_mjcf):
    entry = tomllib.loads((REPO / "Furdf" / "motors" / "sts3215_12v.toml").read_text(encoding="utf-8"))
    robot = record()["robot"]
    xml = ET.parse(built_mjcf / f"{robot}.xml").getroot()
    armature = {j.get("name"): float(j.get("armature")) for j in xml.iter("joint") if j.get("armature")}
    forces = {a.get("joint"): [float(x) for x in a.get("forcerange", "").split()] for a in xml.find("actuator")}
    urdf = ET.parse(built_mjcf / f"{robot}.urdf").getroot()
    limits = {j.get("name"): j.find("limit") for j in urdf.findall("joint") if j.get("type") == "revolute"}
    assert len(limits) == 6 and set(armature) == set(forces) == set(limits)
    assert armature == {n: entry["armature_kg_m2"] for n in limits}
    assert forces == {n: [-entry["effort"], entry["effort"]] for n in limits}
    for name, lim in limits.items():
        assert float(lim.get("effort")) == entry["effort"], name
        assert float(lim.get("velocity")) == pytest.approx(math.radians(entry["velocity_deg_s"]), abs=1e-4), name


def decompose_check(data: dict, rec: dict, files: dict[str, int]) -> None:
    """decompose.json（和碰撞块 STL 的个数）对 acceptance.json 的 "mujoco" 一节。CoACD 版本不同时只查上限，不比块数和胖度。"""
    rows = {r["link"]: r for r in data["links"]}
    assert data["threshold"] == rec["coacd_threshold"] and data["fat_threshold"] == rec["fat_threshold"]
    assert set(rows) == set(rec["pieces"]) == set(rec["ratios"]) == set(files)
    assert rows["jaw"]["pieces"] > 1 and rec["pieces"]["jaw"] > 1
    fat = {l: r["ratio"] for l, r in rows.items() if r["ratio"] is not None}
    assert fat and all(v <= rec["fat_threshold"] for v in fat.values()), fat
    if data["coacd_version"] != rec["coacd_version"]:
        assert files == {l: r["pieces"] for l, r in rows.items()}
        pytest.skip(f"本机 CoACD {data['coacd_version']}，记录里是 {rec['coacd_version']}：另一个版本可能分得不一样，只核对了胖度上限和块数文件个数")
    assert {l: r["pieces"] for l, r in rows.items()} == rec["pieces"]
    assert {l: None if r["ratio"] is None else round(r["ratio"], 3) for l, r in rows.items()} == rec["ratios"]
    assert files == rec["pieces"]


@needs_record
def test_so101_decompose_record():
    need(BUILD / "decompose.json", "本机构建的 decompose.json")
    data = json.loads((BUILD / "decompose.json").read_text(encoding="utf-8"))
    files = {l: len(list((ARM / "meshes" / "collision").glob(f"{l}.c*.stl"))) for l in mj_record()["pieces"]}
    decompose_check(data, mj_record(), files)


def need_mj_build():
    mujoco = pytest.importorskip("mujoco", reason="没装 mujoco（MJ=1 才跑真实 MuJoCo 的测试）")
    need(ARM / "so101.xml", "本机构建的 so101.xml")
    need(ARM / "meshes" / "collision" / "jaw.c0.stl", "本机构建的碰撞块 STL")
    need(ARM / "meshes" / "jaw.stl", "本机构建的显示网格")
    return mujoco


def world_boxes(mujoco, mdl, data) -> tuple[dict, dict]:
    """link 名 -> 世界系包围盒 (min, max)：一份是显示网格（group 2），一份是每块碰撞块各自的（group 3）。"""
    import numpy as np
    shown, pieces = {}, {}
    for g in range(mdl.ngeom):
        if mdl.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or int(mdl.geom_group[g]) not in (2, 3):
            continue
        m = int(mdl.geom_dataid[g])
        v = mdl.mesh_vert[mdl.mesh_vertadr[m]:mdl.mesh_vertadr[m] + mdl.mesh_vertnum[m]]
        w = v @ data.geom_xmat[g].reshape(3, 3).T + data.geom_xpos[g]
        link = mujoco.mj_id2name(mdl, mujoco.mjtObj.mjOBJ_BODY, int(mdl.geom_bodyid[g]))
        box = (w.min(axis=0), w.max(axis=0))
        if mdl.geom_group[g] == 2:
            lo, hi = shown.get(link, box)
            shown[link] = (np.minimum(lo, box[0]), np.maximum(hi, box[1]))
        else:
            pieces.setdefault(link, []).append(box)
    return shown, pieces


def box_excess_mm(shown: dict, pieces: dict) -> dict[str, tuple[float, float]]:
    """每个 link：(碰撞块自己的盒超出显示网格盒的最大量（毫米，没超出为负或 0）, 显示网格盒的最长边（毫米）)。"""
    return {l: (1000.0 * max(max((lo - b[0]).max(), (b[1] - hi).max()) for b in boxes), 1000.0 * float((hi - lo).max()))
            for l, boxes in pieces.items() for lo, hi in [shown[l]]}


@pytest.mark.real_mujoco
@needs_record
def test_so101_pieces_inside_display_box():
    mujoco = need_mj_build()
    mdl = mujoco.MjModel.from_xml_path(str(ARM / "so101.xml"))
    data = mujoco.MjData(mdl)
    mujoco.mj_forward(mdl, data)
    shown, pieces = world_boxes(mujoco, mdl, data)
    rec = mj_record()
    assert set(pieces) == set(rec["pieces"]) == set(shown)
    # 容差按该 link 显示网格盒最长边的比例：多零件的 link 被 CoACD 重新包了一层，均匀胖出，和尺寸成正比
    over = {l: f"超出 {ex:.3f} mm = 最长边 {longest:.1f} mm 的 {100 * ex / longest:.3f}%（允许 {100 * rec['piece_box_tol_rel']:.2f}%）"
            for l, (ex, longest) in box_excess_mm(shown, pieces).items() if ex > rec["piece_box_tol_rel"] * longest}
    assert over == {}, f"碰撞块自己的盒超出显示网格的盒：{over}"


def ball_xml(source: Path, meshdir: Path, center_world, radius: float, old_way: bool) -> str:
    """复制一份 so101.xml：meshdir 改成绝对路径，世界里加一个小球（独立 body）；old_way 时改回 0.4 的写法。"""
    text = source.read_text(encoding="utf-8").replace('meshdir="meshes"', f'meshdir="{meshdir}"', 1)
    root = ET.fromstring(text)
    if old_way:
        jaw = next(b for b in root.iter("body") if b.get("name") == "jaw")
        for g in list(jaw.findall("geom")):
            if g.get("group") == "3":
                jaw.remove(g)
            elif g.get("group") == "2":
                g.set("contype", "1"); g.set("conaffinity", "1")
    ball = ET.SubElement(root.find("worldbody"), "body", name="gap_ball", pos=" ".join(f"{x:.9f}" for x in center_world))
    ET.SubElement(ball, "freejoint")
    ET.SubElement(ball, "geom", type="sphere", size=f"{radius}", mass="0.001")
    return ET.tostring(root, encoding="unicode")


def jaw_contacts(mujoco, mdl, data) -> list[tuple[str, float]]:
    ball = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "gap_ball")
    jaw = mujoco.mj_name2id(mdl, mujoco.mjtObj.mjOBJ_BODY, "jaw")
    out = []
    for i in range(data.ncon):
        c = data.contact[i]
        bodies = {int(mdl.geom_bodyid[c.geom1]), int(mdl.geom_bodyid[c.geom2])}
        if bodies == {ball, jaw}:
            out.append((f"{mujoco.mj_id2name(mdl, mujoco.mjtObj.mjOBJ_GEOM, c.geom1)}/{mujoco.mj_id2name(mdl, mujoco.mjtObj.mjOBJ_GEOM, c.geom2)}", float(c.dist)))
    return out


def run_gap_ball(mujoco, ball: dict, old_way: bool) -> tuple[list[tuple[str, float]], bool]:
    """ball 是 acceptance.json 的 gap_ball。返回 (球和 jaw 的接触列表 [(geom 名, 距离)], 球心在 jaw 显示网格设计系的盒里)。姿态：所有关节在零位（qpos0）；球跟着 jaw 的坐标系走，别的姿态结果相同。"""
    import numpy as np
    src = ARM / "so101.xml"
    radius = ball["radius_m"]
    c = np.array(ball["center_m"])
    base = mujoco.MjModel.from_xml_string(ball_xml(src, ARM / "meshes", [0, 0, 0], radius, False))
    d0 = mujoco.MjData(base)
    mujoco.mj_forward(base, d0)
    jaw_id = mujoco.mj_name2id(base, mujoco.mjtObj.mjOBJ_BODY, "jaw")
    disp = next(g for g in range(base.ngeom) if base.geom_bodyid[g] == jaw_id and base.geom_group[g] == 2)
    # 设计系 -> jaw 的 body 系：取 XML 里显示 geom 的 pos / euler（MuJoCo 编译时会把网格重新居中，geom_xpos 不是设计原点）
    jaw_xml = next(b for b in ET.fromstring(src.read_text(encoding="utf-8")).iter("body") if b.get("name") == "jaw")
    g_xml = next(g for g in jaw_xml.findall("geom") if g.get("group") == "2")
    pos = np.array([float(x) for x in g_xml.get("pos").split()])
    euler = np.array([float(x) for x in g_xml.get("euler").split()])
    quat = np.zeros(4)
    mujoco.mju_euler2Quat(quat, euler, "XYZ")
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, quat)
    in_body = pos + rot.reshape(3, 3) @ c
    center_world = d0.xpos[jaw_id] + d0.xmat[jaw_id].reshape(3, 3) @ in_body
    # 球心是否在显示网格的盒里（设计系）：mesh_pos / mesh_quat 把重新居中的顶点还原成设计系
    m = int(base.geom_dataid[disp])
    v = base.mesh_vert[base.mesh_vertadr[m]:base.mesh_vertadr[m] + base.mesh_vertnum[m]]
    mq = base.mesh_quat[m]
    mr = np.zeros(9)
    mujoco.mju_quat2Mat(mr, mq)
    design = v @ mr.reshape(3, 3).T + base.mesh_pos[m]
    inside = bool((design.min(axis=0) <= c).all() and (c <= design.max(axis=0)).all())
    mdl = mujoco.MjModel.from_xml_string(ball_xml(src, ARM / "meshes", center_world, radius, old_way))
    data = mujoco.MjData(mdl)
    mujoco.mj_forward(mdl, data)
    return jaw_contacts(mujoco, mdl, data), inside


def check_gap_ball(mujoco, ball: dict) -> tuple[list, list]:
    """球在 jaw 开口里：照原样没有接触；0.4 的写法有接触，而且球心在单个凸包里面（距离 < -半径），擦边的球不算数。"""
    shipped, inside = run_gap_ball(mujoco, ball, old_way=False)
    assert inside, "球心不在 jaw 显示网格的包围盒里：记录里的球不在开口内"
    assert shipped == [], f"现在的碰撞块碰到了开口里的球：{shipped}"
    old, _ = run_gap_ball(mujoco, ball, old_way=True)
    assert old, "0.4 的写法（jaw 的显示网格直接当碰撞体）下球应该碰到 jaw，没碰到说明这个球证明不了什么"
    assert min(d for _, d in old) < -ball["radius_m"], f"0.4 的写法只擦到了球（最深 {min(d for _, d in old):.5f} m），球心不在凸包里面：{old}"
    return shipped, old


@pytest.mark.real_mujoco
@needs_record
def test_so101_gap_ball():
    mujoco = need_mj_build()
    ball = mj_record()["gap_ball"]
    assert ball["link"] == "jaw"
    check_gap_ball(mujoco, ball)      # 姿态：所有关节在零位；球跟着 jaw 的坐标系走，别的姿态结果相同


def test_decompose_check_other_coacd_version():
    """另一个 CoACD 版本的分支：只查胖度上限和块文件个数，然后跳过；不用本机构建，CI 上也跑。"""
    rec = {"coacd_version": "1.0.14", "coacd_threshold": 0.05, "fat_threshold": 2.0, "pieces": {"base": 3, "jaw": 2},
           "ratios": {"base": None, "jaw": 1.1}}
    def data(version="1.0.15", jaw_pieces=3, jaw_ratio=1.2):
        return {"coacd_version": version, "threshold": 0.05, "fat_threshold": 2.0,
                "links": [{"link": "base", "pieces": 3, "ratio": None}, {"link": "jaw", "pieces": jaw_pieces, "ratio": jaw_ratio}]}
    with pytest.raises(pytest.skip.Exception):
        decompose_check(data(), rec, {"base": 3, "jaw": 3})
    with pytest.raises(AssertionError):
        decompose_check(data(), rec, {"base": 3, "jaw": 2})            # 文件个数和 decompose.json 对不上
    with pytest.raises(AssertionError):
        decompose_check(data(jaw_ratio=2.5), rec, {"base": 3, "jaw": 3})   # 胖度超限
    with pytest.raises(AssertionError):
        decompose_check(data(version="1.0.14"), rec, {"base": 3, "jaw": 3})   # 同版本就要和记录逐项相等


@needs_record
def test_so101_vs_menagerie(built_mjcf):
    rec = mj_record()
    ours_path = built_mjcf / f"{record()['robot']}.xml"
    mine, theirs = read_joints(ours_path), read_joints(MENAGERIE)
    assert sorted(mine["joints"]) == sorted(theirs["joints"]) and len(mine["joints"]) == 6
    accepted = {d["item"]: d for d in rec["accepted_menagerie_diffs"]}
    assert len(accepted) == len(rec["accepted_menagerie_diffs"]), "accepted_menagerie_diffs 里有重复的 item"
    assert all(d.get("confirmed") for d in accepted.values()), "没有用户确认的条目不能放行"
    used: set[str] = set()
    problems = []
    tol = rec["limit_tol_deg"]
    for name, j in mine["joints"].items():
        (lo, hi), (tlo, thi) = j["range_deg"], theirs["joints"][name]["range_deg"]
        if abs(lo - tlo) > tol or abs(hi - thi) > tol:
            w = accepted.get(f"limit_deg:{name}")
            if w and all(abs(a - b) <= tol for a, b in zip(w["ours"] + w["menagerie"], [lo, hi, tlo, thi])):
                used.add(f"limit_deg:{name}")
            else:
                problems.append((f"limit_deg:{name}", [round(lo, 2), round(hi, 2)], [round(tlo, 2), round(thi, 2)]))
    angles = axis_angles_deg({n: j["axis"] for n, j in mine["joints"].items()}, {n: j["axis"] for n, j in theirs["joints"].items()})
    for name, ang in angles.items():
        if ang > rec["axis_tol_deg"]:
            w = accepted.get(f"axis_deg:{name}")
            if w and abs(w["ours"] - ang) <= 0.05 and w["menagerie"] == 0.0:
                used.add(f"axis_deg:{name}")
            else:
                problems.append((f"axis_deg:{name}", round(ang, 3), 0.0))
    m_ours, m_theirs = mine["mass_kg"], theirs["mass_kg"]
    if abs(m_ours - m_theirs) / m_theirs > rec["mass_tol_rel"]:
        w = accepted.get("total_mass_kg")
        if w and abs(w["ours"] - m_ours) <= 0.001 and abs(w["menagerie"] - m_theirs) <= 0.001:
            used.add("total_mass_kg")
        else:
            problems.append(("total_mass_kg", round(m_ours, 4), round(m_theirs, 4)))
    assert problems == [], f"和 Menagerie 有没记录的差别 {problems}：逐项列给用户确认后才写进 acceptance.json 的 accepted_menagerie_diffs"
    assert used == set(accepted), f"acceptance.json 里有已经用不上的条目 {sorted(set(accepted) - used)}"


def hold_errors(mujoco, m, poses) -> list[float]:
    """每个位姿从静止起保持 1.5 秒；返回每个执行器的最大偏差（度）。"""
    d, worst = mujoco.MjData(m), [0.0] * m.nu
    joints = [int(m.actuator_trnid[a, 0]) for a in range(m.nu)]
    for pose in poses:
        mujoco.mj_resetData(m, d)
        for a, j in enumerate(joints):
            d.qpos[m.jnt_qposadr[j]] = d.ctrl[a] = pose[a]
        while d.time < 1.5:
            mujoco.mj_step(m, d)
        worst = [max(w, math.degrees(abs(d.qpos[m.jnt_qposadr[j]] - pose[a]))) for a, (w, j) in enumerate(zip(worst, joints))]
    return worst


@pytest.mark.real_mujoco
@needs_record
def test_so101_actuators_hold_any_pose(built_mjcf, tmp_path):
    mujoco = pytest.importorskip("mujoco", reason="没装 mujoco（MJ=1 才跑真实 MuJoCo 的测试）")
    import numpy as np  # mujoco 自带 numpy
    def load(work: Path):
        return mujoco.MjModel.from_xml_string(ET.tostring(without_meshes(work / f"{record()['robot']}.xml"), encoding="unicode"))

    m = load(built_mjcf)
    joints = [int(m.actuator_trnid[a, 0]) for a in range(m.nu)]
    assert m.nu == 6
    rng = random.Random(0)
    poses = [[rng.uniform(*m.jnt_range[j]) for j in joints] for _ in range(20)]
    errors = hold_errors(mujoco, m, poses)
    assert max(errors) < 1.05, errors
    # 旧规则（只按 CAD 姿态的惯量配刚度）在同样的位姿上撑不住。用换舵机之前的配置比：舵机的转子惯量会把旧规则的刚度抬高
    old_work = build_arm_05(tmp_path, "mjcf")
    m = load(old_work)
    model = load_model(old_work / "cache" / "build" / "model.json")
    zero = {j.name: j.zero_offset for j in model.joints}
    d = mujoco.MjData(m)
    for j in joints:
        d.qpos[m.jnt_qposadr[j]] = zero[mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j)]
    mujoco.mj_forward(m, d)
    omega = 2 * math.pi * 5.0
    for a, j in enumerate(joints):
        e, out = np.zeros(m.nv), np.zeros(m.nv)
        e[m.jnt_dofadr[j]] = 1.0
        mujoco.mj_mulM(m, d, out, e)
        inertia = out[m.jnt_dofadr[j]]
        m.actuator_gainprm[a, 0] = inertia * omega ** 2
        m.actuator_biasprm[a, 1:3] = -inertia * omega ** 2, -2 * inertia * omega
    old = hold_errors(mujoco, m, poses)
    assert max(old) > 5.0, old


GRIP_POSE_DEG = (0.0, -60.0, 60.0, 20.0, 0.0, 5.0)      # 6 个关节；最后一个是夹爪，张开 5° 时两指之间有 26.9 mm
CUBE_IN_GRIPPER = ((-0.001602, -0.045661, 0.0028), (0.703903, 0.026864, 0.709725, 0.009454))      # 边长 20 mm 的方块在 gripper 坐标系里的位置（m）和朝向（wxyz）


def cube_slip_mm(mujoco, mass_kg: float, seconds: float, mujoco_defaults: bool = False) -> list[float]:
    """合上夹爪夹住方块（先托住 1 秒），松手后每过一秒记一次方块在 gripper 坐标系里移动了多少毫米（手臂自己往下垂不算打滑）。"""
    import numpy as np
    meshes = ARM / "meshes"
    root = ET.fromstring((ARM / "so101.xml").read_text(encoding="utf-8").replace('meshdir="meshes"', f'meshdir="{meshes}"', 1))
    cube = ET.SubElement(root.find("worldbody"), "body", name="cube")
    ET.SubElement(cube, "freejoint")
    ET.SubElement(cube, "geom", type="box", size="0.01 0.01 0.01", mass=f"{mass_kg}", condim="4")
    m = mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
    if mujoco_defaults:
        m.opt.cone, m.opt.impratio = mujoco.mjtCone.mjCONE_PYRAMIDAL, 1
    d, arm = mujoco.MjData(m), np.radians(GRIP_POSE_DEG)
    grip, box = m.body("gripper").id, m.body("cube").id
    d.qpos[:6] = d.ctrl[:] = arm
    mujoco.mj_forward(m, d)
    d.qpos[6:9] = d.xpos[grip] + d.xmat[grip].reshape(3, 3) @ np.array(CUBE_IN_GRIPPER[0])
    mujoco.mju_mulQuat(d.qpos[9:13], d.xquat[grip], np.array(CUBE_IN_GRIPPER[1]))
    d.ctrl[5] = math.radians(-10)
    d.xfrc_applied[box, 2] = 9.81 * mass_kg
    while d.time < 1.0:
        mujoco.mj_step(m, d)
        d.qvel[6:] *= 0.98
    d.xfrc_applied[:] = 0

    def in_gripper():
        return d.xmat[grip].reshape(3, 3).T @ (d.xpos[box] - d.xpos[grip])

    start, out = in_gripper(), []
    for k in range(int(seconds)):
        while d.time < 2.0 + k:
            mujoco.mj_step(m, d)
        out.append(1000 * float(np.linalg.norm(in_gripper() - start)))
    return out


@pytest.mark.real_mujoco
@needs_record
def test_so101_holds_a_200_g_cube_for_ten_seconds():
    mujoco = need_mj_build()
    slip = cube_slip_mm(mujoco, 0.2, 10)
    assert slip[-1] < 2 and slip[-1] - slip[4] < 1, slip                  # 夹稳了：后 5 秒几乎不再动
    old = cube_slip_mm(mujoco, 0.2, 10, mujoco_defaults=True)
    assert old[7] - old[4] > 3, old                                              # MuJoCo 默认的摩擦设置下会慢慢滑出去：上面那条不是白测的


@pytest.mark.real_mujoco
@needs_record
def test_so101_scene_stable(tmp_path):
    pytest.importorskip("mujoco", reason="没装 mujoco（MJ=1 才跑真实 MuJoCo 的测试）")
    need(BUILD / "model.json", "本机构建的 model.json")
    need(ARM / "scene.xml", "本机构建的 scene.xml")
    rec = mj_record()["scene_settle"]
    diags = Diagnostics()
    got = mjcheck.run_check(load_model(BUILD / "model.json"), ARM, tmp_path, diags, find=lambda tried=None, tick=None: [sys.executable])
    assert got["status"] == "ok" and got["messages"] == []
    assert max(v for v in got["box_diffs_mm"].values() if v is not None) < 0.01
    assert got["sim"]["max_linear_mps"] < rec["limit_linear_mps"]
    assert got["sim"]["max_angular_rps"] < rec["limit_angular_rps"]
    assert "sim_load" in got, "mujoco_check 没有 sim_load：本机的构建早于 0.4.0 的积分器修正，重新构建后再跑"     # 本机成品还是旧 XML 时，这条（和下面两条）预期失败；控制者重建后重跑，不要放宽
    assert got["sim_load"]["max_linear_mps"] < rec["limit_linear_mps"]
    assert got["sim_load"]["max_angular_rps"] < rec["limit_angular_rps"]

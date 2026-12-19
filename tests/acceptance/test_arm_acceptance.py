import json, math, re, shutil, subprocess
import xml.etree.ElementTree as ET
from collections.abc import Iterable
from pathlib import Path
import pytest
from furdf.core import cli
from furdf.core.urdf import compare_axes, compare_inertia, compare_meshes, read_urdf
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

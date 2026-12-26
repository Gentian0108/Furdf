"""0.9.7 单元测试：
1) 模块化拆分与前向导入守卫：motor_match.py + mech_ledger.py（均 < 750 行，零尾随空白、零敏感词、零缺 encoding）；
2) 电机结构外壳/底板误判拦截：yaw电机外壳、L2电机固定底板、motor_housing、motor_cover 等绝不归为电机；
3) 工业 QDD / 关节模组型号代号识别 + 无中文『电机/轴承』关键字的几何优先大圆柱同轴链检测（含 7 自由度 maker-arm-rs02 全场景）；
4) 北京灵足时代（RobStride）官方规格书核实的 robstride_rs00_48v 与 robstride_rs02_48v 条目及 URDF/MJCF 构建验证。
"""
import ast
import math
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from fakes.scenes import library as L
from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import config, fill, mech_ledger, mjcf, motor_match, urdf
from furdf.core.diag import Diagnostics
from furdf.core.motor_lib import MotorEntry, load_motors
from furdf.core.sensor_lib import load_library
from helpers.build import model_of, plan_of
from helpers.imports import CORE_ORDER, imported_modules
from helpers.private import private_words, sensor_words
from helpers.tools import REPO, TOOL
from unit.test_guards import calls_without_encoding, dynamic_imports, mac_paths, word_hits
from unit.test_selfcontained import strings_pointing_outside

MOTOR_MATCH_PY = REPO / "Furdf" / "furdf" / "core" / "motor_match.py"
MECH_LEDGER_PY = REPO / "Furdf" / "furdf" / "core" / "mech_ledger.py"
MOTORS_DIR = REPO / "Furdf" / "motors"
SENSORS_DIR = REPO / "Furdf" / "sensors"
THIS_TEST_PY = Path(__file__).resolve()

EXPECTED_097_MOTORS = (
    ("robstride_rs00_48v", 14.0, 315.0, 0.001, "RS00"),
    ("robstride_rs02_48v", 17.0, 410.0, 0.0042, "RS02"),
)

STRUCTURAL_NON_MOTOR_NAMES = (
    "yaw电机外壳",
    "L2电机固定底板",
    "电机底板",
    "电机外壳",
    "电机上盖",
    "电机下盖",
    "电机端盖",
    "电机前盖",
    "电机后盖",
    "电机保护壳",
    "电机保护盖",
    "电机护罩",
    "电机散热片",
    "电机压板",
    "电机连接板",
    "电机侧板",
    "RS02电机外壳",
    "J4310电机固定底板",
    "motor_housing",
    "motor housing",
    "motor_cover",
    "motor cover",
    "motor_shell",
    "motor_plate",
    "motor_baseplate",
    "motor_cap",
    "rs00_motor_housing",
    "yaw_motor_baseplate",
)


def _builtin_motors() -> dict[str, MotorEntry]:
    d = Diagnostics()
    lib = load_motors(MOTORS_DIR, None, d)
    assert not d.codes(), d.format_text()
    return lib


# ── 1. 模块化拆分、代码格式与架构前向依赖守卫 ──


def test_097_modularity_line_counts_formatting_and_forward_imports():
    for py_path in (MOTOR_MATCH_PY, MECH_LEDGER_PY, THIS_TEST_PY):
        assert py_path.is_file(), py_path
        raw = py_path.read_text(encoding="utf-8")
        lines = raw.splitlines()
        if py_path in (MOTOR_MATCH_PY, MECH_LEDGER_PY):
            assert len(lines) < 750, f"{py_path.name} 行数 {len(lines)} >= 750"
            assert strings_pointing_outside(py_path) == []
            assert mac_paths(py_path) == []
        assert raw.endswith("\n") and not raw.endswith("\n\n"), f"{py_path.name} 结尾空行不规范"
        assert "\t" not in raw, f"{py_path.name} 含制表符"
        bad_ws = [idx + 1 for idx, ln in enumerate(lines) if ln.endswith((" ", "\t", "\r"))]
        assert bad_ws == [], f"{py_path.name} 存在尾随空白行: {bad_ws}"
        assert calls_without_encoding(py_path) == []
        assert private_words(raw) == []
        assert sensor_words(raw) == []

        # 检查零可变默认参数与零未使用导入
        tree = ast.parse(raw)
        imported_names: set[str] = set()
        for n in tree.body:
            if isinstance(n, ast.Import):
                imported_names.update(a.asname or a.name.split(".")[0] for a in n.names)
            elif isinstance(n, ast.ImportFrom):
                imported_names.update(a.asname or a.name for a in n.names)
        used_names: set[str] = set()
        for node in ast.walk(tree):
            if isinstance(node, ast.Name) and isinstance(node.ctx, ast.Load):
                used_names.add(node.id)
            elif isinstance(node, ast.Assign):
                for tgt in node.targets:
                    if isinstance(tgt, ast.Name) and tgt.id == "__all__" and isinstance(node.value, (ast.List, ast.Tuple)):
                        used_names.update(el.value for el in node.value.elts if isinstance(el, ast.Constant) and isinstance(el.value, str))
            elif isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                for dflt in [*node.args.defaults, *(d for d in node.args.kw_defaults if d is not None)]:
                    assert not isinstance(dflt, (ast.List, ast.Dict, ast.Set)), f"{py_path.name}:{node.lineno} 含可变默认参数"
        assert imported_names - used_names == set(), f"{py_path.name} 存在未使用的导入: {imported_names - used_names}"

    # 全包敏感词守卫依然 0 命中
    bad_words, scanned = word_hits(REPO / "Furdf")
    assert scanned > 0 and bad_words == []

    # motor_match 严格只允许导入标准库 + names + motor_lib（保证在 CORE_ORDER 中排在 mech_ledger 之前完全前向）
    mm_imports = imported_modules(MOTOR_MATCH_PY) | dynamic_imports(MOTOR_MATCH_PY)
    for mod in mm_imports:
        top = mod.split(".")[0]
        if top == "furdf":
            parts = mod.split(".")
            assert parts[:2] == ["furdf", "core"], mod
            if len(parts) >= 3:
                assert parts[2] in {"names", "motor_lib"}, f"motor_match 不允许导入 {mod}"
        else:
            assert top in sys.stdlib_module_names, f"motor_match 不允许导入非标准库 {mod}"

    # 模拟 integrator-097 将 "motor_match" 插在 "mech_ledger" 之前的 CORE_ORDER 前向依赖校验
    ml_idx = CORE_ORDER.index("mech_ledger")
    future_order = CORE_ORDER if "motor_match" in CORE_ORDER else (*CORE_ORDER[:ml_idx], "motor_match", *CORE_ORDER[ml_idx:])
    rank = {name: i for i, name in enumerate(future_order)}
    assert rank["names"] < rank["motor_match"] < rank["mech_ledger"] < rank["fill"]

    for py_path, me in ((MOTOR_MATCH_PY, "motor_match"), (MECH_LEDGER_PY, "mech_ledger")):
        for mod in imported_modules(py_path) | dynamic_imports(py_path):
            if mod.startswith("furdf.core."):
                other = mod.split(".")[2]
                assert other == me or rank[other] < rank[me], f"{me} 反向依赖了 {other}"

    # mech_ledger 对外兼容重导出检查
    assert mech_ledger.MotorHint is motor_match.MotorHint
    assert mech_ledger.match_motor_hints is motor_match.match_motor_hints
    assert mech_ledger.match_motors is motor_match.match_motors


# ── 2. 结构外壳 / 固定底板 / 端盖误判电机拦截测试 ──


@pytest.mark.parametrize("part_name", STRUCTURAL_NON_MOTOR_NAMES)
def test_structural_housings_and_baseplates_are_never_classified_as_motors(part_name: str):
    motors = _builtin_motors()
    assert motor_match.is_motor_housing_or_bracket(part_name) is True
    assert motor_match.detect_actuator_code(part_name) is None
    assert motor_match.is_actuator_code(part_name) is False
    assert motor_match.match_part_motor(part_name, motors) is None

    sb = SceneBuilder("housing_only")
    sb.place(sb.component(part_name, [cyl(28, 30, axis="z")]), xyz=(0, 0, 0))
    st = sb.build()
    clues = fill.load_clues(TOOL)
    cands = fill.joint_candidates(st, clues)
    coax = fill.coaxial_units(st, cands)

    assert motor_match.match_motor_hints(st, motors) == []
    ledger = mech_ledger.build_mechanism_ledger(st, cands, coax, motors)
    assert all(e.motor_part != part_name for e in ledger)
    assert ledger == []


# ── 3. 工业 QDD / 关节模组型号代号识别测试 ──


@pytest.mark.parametrize("code_name, should_match", [
    ("RS00", True),
    ("RS00:1", True),
    ("rs02:1", True),
    ("RS-03", True),
    ("RS06", True),
    ("RobStride04", True),
    ("AK70-10", True),
    ("AK80-64", True),
    ("RMD-X8", True),
    ("RMD_X6_Pro", True),
    ("HT-8108", True),
    ("HT8115", True),
    ("GM6020", True),
    ("M2006", True),
    ("AK80-9", True),
    ("GO-M8010-6", True),
    ("DM-J4310P", True),
    ("STS3215", True),
    ("XM430-W350", True),
    ("CyberGear", True),
    # 反例：轴承、螺钉、铝板、通信接口、电机外壳/底板绝不误判为关节模组代号
    ("6000-2RS", False),
    ("6804ZZ", False),
    ("深沟球轴承 6020", False),
    ("RS485转接模块", False),
    ("DIN EN ISO 7045 M3x8", False),
    ("6061 铝板", False),
    ("yaw电机外壳", False),
    ("L2电机固定底板", False),
    ("motor_housing", False),
])
def test_actuator_model_code_recognition(code_name: str, should_match: bool):
    assert motor_match.is_actuator_code(code_name) is should_match


def test_unlisted_qdd_actuator_codes_surface_as_active_motor_candidates_without_cn_keywords():
    """即使电机库为空且零件名完全不含『电机/motor/轴承』词，AK80-64、RMD-X8、HT-8108 等模组代号也能被识别为活动关节候选。"""
    sb = SceneBuilder("qdd_leg")
    sb.place(sb.component("Hip_Frame", [box((120, 80, 40))]), xyz=(0, 0, 0))
    sb.place(sb.component("AK80-64", [cyl(44, 38, axis="x")]), xyz=(40, 0, 0))
    sb.place(sb.component("Thigh_Link", [cyl(20, 18, axis="x"), box((24, 24, 180), center=(0, 0, -90))]), xyz=(72, 0, 0))
    sb.place(sb.component("RMD-X8", [cyl(40, 36, axis="y")]), xyz=(72, 20, -180))
    sb.place(sb.component("Calf_Link", [box((20, 20, 160))]), xyz=(72, 55, -260))
    st = sb.build()

    clues = fill.load_clues(TOOL)
    cands = fill.joint_candidates(st, clues)
    assert cands == []  # 传统关键字线索为 0

    ledger = mech_ledger.build_mechanism_ledger(st, cands, {}, {})
    active = [e for e in ledger if e.category == "serial_active"]
    assert len(active) == 2
    assert {e.motor_part for e in active} == {"AK80-64", "RMD-X8"}
    md = "\n".join(mech_ledger.render_mechanism_section(st, cands, {}, {}))
    assert "AK80-64（未命中电机库）" in md
    assert "RMD-X8（未命中电机库）" in md


# ── 4. 真实 7 自由度 maker-arm-rs02（含外壳干扰件 + 重复 RS00:1 + 无关键字同轴大圆柱链）──


def _build_maker_arm_rs02_7dof():
    """构造贴近真实 7-DoF maker-arm-rs02 的零关节装配体：
    - 结构外壳与固定底板干扰件：yaw电机外壳、L2电机固定底板、motor_cover + 大量 M3 螺钉（r=2.8 < 6 mm）
    - J1（底座偏航，Z 轴 @ (0, 0, 42)）：底座总成 > RS00:1 + 腰部转座（与 yaw电机外壳 同轴，外壳绝不抢当电机）
    - J2（肩部俯仰，Y 轴 @ (0, 0, 108)）：肩部总成 > rs02:1 + 大臂主梁（L2电机固定底板 在旁，底板绝不误判电机）
    - J3（大臂回转，Z 轴 @ (0, 0, 210)）：大臂总成 > RS00:1（与底座下的 RS00:1 同实例短名、不同父子装配！）
    - J4（肘部俯仰，Y 轴 @ (0, 0, 295)）：肘部总成 > rs02:2 + 小臂主壳
    - J5（腕部俯仰，Y 轴 @ (0, 0, 390)）：腕部总成 > J5 俯仰轴:1 + 腕部连接座:1（无任何电机/轴承词，纯靠同轴圆柱链 + J5/轴词检出！）
    - J6（腕部回转，Z 轴 @ (45, 0, 440)）：末端总成 > RS00:3 + J6 轴头:1（轴向间距 28 mm > 旧 20 mm 门槛，且 J6 轴头 r=10 < 0.5*51！）
    - J7（夹爪旋转接口，X 轴 @ (95, 0, 440)）：末端总成 > Flange_Housing:1 (r=18) + Gripper_Rotor:1 (r=11)（无任何关键字的阶梯轴孔同轴对 r>=8！）
    """
    sb = SceneBuilder("maker-arm-rs02")

    rs00_comp = sb.component("RS00", [cyl(28.5, 51.0, axis="z")])
    rs02_comp = sb.component("rs02", [cyl(39.25, 45.5, axis="y")])
    m3_screw = sb.component("ISO 7045 M3x10", [cyl(2.8, 2.4, axis="z"), cyl(1.5, 10.0, axis="z", center=(0, 0, -6))])

    # J1: 底座总成（含 yaw电机外壳 + RS00:1 + 腰部转座 + 同轴 M3 紧固螺钉）
    base_asm = sb.place(sb.component("底座总成"), xyz=(0, 0, 0))
    sb.place(sb.component("底座安装法兰", [box((120, 120, 12))]), parent=base_asm, xyz=(0, 0, 6))
    sb.place(sb.component("yaw电机外壳", [cyl(32.0, 54.0, axis="z")]), parent=base_asm, xyz=(0, 0, 42))
    sb.place(rs00_comp, parent=base_asm, xyz=(0, 0, 42), index=1)
    sb.place(sb.component("腰部转座", [cyl(24.0, 14.0, axis="z")]), parent=base_asm, xyz=(0, 0, 78))
    sb.place(m3_screw, parent=base_asm, xyz=(0, 0, 92), index=1)

    # J2: 肩部总成（含 L2电机固定底板 + motor_cover + rs02:1）
    shoulder_asm = sb.place(sb.component("肩部总成"), xyz=(0, 0, 108))
    sb.place(sb.component("L2电机固定底板", [box((86, 10, 86)), cyl(20.0, 10.0, axis="y")]), parent=shoulder_asm, xyz=(0, -32, 0))
    sb.place(sb.component("motor_cover", [cyl(41.0, 8.0, axis="y")]), parent=shoulder_asm, xyz=(0, -28, 0))
    sb.place(rs02_comp, parent=shoulder_asm, xyz=(0, 0, 0), index=1)
    sb.place(sb.component("大臂主梁", [cyl(22.0, 16.0, axis="y"), box((36, 32, 90), center=(0, 0, 48))]), parent=shoulder_asm, xyz=(0, 34, 0))

    # J3: 大臂总成（复用了同名 RS00:1！）
    upper_asm = sb.place(sb.component("大臂总成"), xyz=(0, 34, 210))
    sb.place(rs00_comp, parent=upper_asm, xyz=(0, 0, 0), index=1)
    sb.place(sb.component("肘部连接架", [cyl(20.0, 14.0, axis="z")]), parent=upper_asm, xyz=(0, 0, 36))

    # J4: 肘部总成（rs02:2）
    elbow_asm = sb.place(sb.component("肘部总成"), xyz=(0, 34, 295))
    sb.place(rs02_comp, parent=elbow_asm, xyz=(0, 0, 0), index=2)
    sb.place(sb.component("小臂主壳", [cyl(20.0, 14.0, axis="y")]), parent=elbow_asm, xyz=(0, -32, 0))

    # J5: 腕部总成（J5 俯仰轴 + 腕部连接座，零电机/轴承词！）
    wrist_asm = sb.place(sb.component("腕部总成"), xyz=(0, 2, 390))
    sb.place(sb.component("J5 俯仰轴", [cyl(9.0, 44.0, axis="y")]), parent=wrist_asm, xyz=(0, 0, 0), index=1)
    sb.place(sb.component("腕部连接座", [cyl(14.0, 26.0, axis="y"), box((48, 28, 30), center=(24, 0, 25))]), parent=wrist_asm, xyz=(0, 0, 0), index=1)

    # J6 & J7: 末端总成（RS00:3 + J6 轴头；以及纯阶梯轴孔同轴对 Flange_Housing + Gripper_Rotor）
    ee_asm = sb.place(sb.component("末端总成"), xyz=(45, 2, 440))
    sb.place(rs00_comp, parent=ee_asm, xyz=(0, 0, 0), index=3)
    sb.place(sb.component("J6 轴头", [cyl(10.0, 16.0, axis="z")]), parent=ee_asm, xyz=(0, 0, 61.5), index=1)

    sb.place(sb.component("Flange_Housing", [cyl(18.0, 18.0, axis="x")]), parent=ee_asm, xyz=(50, 0, 40), index=1)
    sb.place(sb.component("Gripper_Rotor", [cyl(11.0, 24.0, axis="x")]), parent=ee_asm, xyz=(68, 0, 40), index=1)

    # 纯同轴 M3 紧固件对（r=2.8 < 6 mm，绝不能单独聚成假关节）
    sb.place(m3_screw, xyz=(180, 90, 10), index=2)
    sb.place(m3_screw, xyz=(180, 90, 28), index=3)

    return sb.build()


def test_maker_arm_rs02_7dof_surfaces_all_seven_joints_and_excludes_housings():
    st = _build_maker_arm_rs02_7dof()
    motors = _builtin_motors()
    clues = fill.load_clues(TOOL)
    cands = fill.joint_candidates(st, clues)
    coax = fill.coaxial_units(st, cands)

    # 1) 电机型号匹配：只有 RS00 (×3) 与 rs02 (×2) 精确匹配，yaw电机外壳 / L2电机固定底板 / motor_cover 绝不在列
    hints = motor_match.match_motor_hints(st, motors)
    by_part = {h.part_name: h for h in hints}
    assert set(by_part) == {"RS00", "rs02"}
    assert by_part["RS00"].kind == "exact" and by_part["RS00"].matched_motor == "robstride_rs00_48v"
    assert by_part["RS00"].count == 3
    assert by_part["rs02"].kind == "exact" and by_part["rs02"].matched_motor == "robstride_rs02_48v"
    assert by_part["rs02"].count == 2

    # 2) 台账精确识别全部 7 个串联活动关节，且外壳/底板绝不充当任何条目的 motor_part
    ledger = mech_ledger.build_mechanism_ledger(st, cands, coax, motors)
    active = [e for e in ledger if e.category == "serial_active"]
    assert len(active) == 7
    for e in ledger:
        assert e.motor_part not in {"yaw电机外壳", "L2电机固定底板", "motor_cover"}

    # 核对底座与大臂两个不同父装配下的重复 RS00:1 均独立保留
    j1 = next(e for e in active if any(p == ("底座总成:1", "RS00:1") for p in e.parts))
    j3 = next(e for e in active if any(p == ("大臂总成:1", "RS00:1") for p in e.parts))
    assert j1.matched_motor == "robstride_rs00_48v" and j3.matched_motor == "robstride_rs00_48v"
    assert j1.on_axis_at != j3.on_axis_at

    # 核对 J2 与 J4 两个 rs02 关节
    j2 = next(e for e in active if any(p == ("肩部总成:1", "rs02:1") for p in e.parts))
    j4 = next(e for e in active if any(p == ("肘部总成:1", "rs02:2") for p in e.parts))
    assert j2.matched_motor == "robstride_rs02_48v" and j4.matched_motor == "robstride_rs02_48v"

    # 核对无电机/轴承关键字的 J5（J5 俯仰轴 + 腕部连接座）
    j5 = next(e for e in active if any("J5 俯仰轴:1" in p for p in e.parts))
    assert any("腕部连接座:1" in p for p in j5.parts)
    assert j5.motor_part is None and j5.matched_motor is None
    assert j5.axis == pytest.approx((0.0, 1.0, 0.0), abs=1e-4)
    assert j5.on_axis_at == pytest.approx((0.0, 2.0, 390.0), abs=1e-3)

    # 核对 RS00:3 + J6 轴头 归并，且 on_axis_at 优先落在 J6 轴头接口圆柱中点 (45, 2, 501.5)
    j6 = next(e for e in active if any("RS00:3" in p for p in e.parts))
    assert any("J6 轴头:1" in p for p in j6.parts)
    assert j6.matched_motor == "robstride_rs00_48v"
    assert j6.axis == pytest.approx((0.0, 0.0, 1.0), abs=1e-4)
    assert j6.on_axis_at == pytest.approx((45.0, 2.0, 501.5), abs=1e-3)

    # 核对纯几何阶梯轴孔同轴对 J7（Flange_Housing r=18 + Gripper_Rotor r=11）
    j7 = next(e for e in active if any("Flange_Housing:1" in p for p in e.parts))
    assert any("Gripper_Rotor:1" in p for p in j7.parts)
    assert j7.axis == pytest.approx((1.0, 0.0, 0.0), abs=1e-4)

    # 核对渲染文本
    md = "\n".join(mech_ledger.render_mechanism_section(st, cands, coax, motors))
    assert "`robstride_rs00_48v`" in md and "`robstride_rs02_48v`" in md
    assert "J5 俯仰轴:1、腕部连接座:1" in md or "腕部连接座:1、J5 俯仰轴:1" in md
    assert "RS00:3" in md and "J6 轴头:1" in md
    assert "电机：yaw电机外壳" not in md and "电机：L2电机固定底板" not in md


def test_subassembly_named_after_motor_edition_never_suppresses_child_motors_or_bearings():
    """父级子装配带型号名（如『MA01-02 (RS02 打印版)』或无实体容器『RS02臂段组件』）绝不能误当 COTS 电机吞掉其内部的 RS00 与交叉滚子轴承。"""
    sb = SceneBuilder("subasm_motor_edition")
    rs00_comp = sb.component("RS00电机", [cyl(26.0, 28.0, axis="z")])
    brg_comp = sb.component("交叉滚子轴承 RB3010", [cyl(20.0, 8.0, axis="z")])

    i_base = sb.place(sb.component("MA01-01 (底座总成)"), xyz=(0, 0, 0), index=1)
    sb.place(sb.component("底板", [box((180, 180, 16))]), parent=i_base, index=1)
    sb.place(rs00_comp, parent=i_base, xyz=(0, 0, 20), index=1)
    sb.place(brg_comp, parent=i_base, xyz=(0, 0, 52), index=1)

    i_arm = sb.place(sb.component("MA01-02 (RS02 打印版)"), xyz=(0, 0, 90), index=1)
    sb.place(sb.component("大臂主梁结构", [box((120, 32, 28))]), parent=i_arm, index=1)
    sb.place(rs00_comp, parent=i_arm, xyz=(0, 0, 32), index=1)
    sb.place(brg_comp, parent=i_arm, xyz=(0, 0, 64), index=1)

    i_fore = sb.place(sb.component("RS02小臂分总成"), xyz=(100, 0, 180), index=1)
    sb.place(sb.component("小臂主壳", [box((44, 44, 22))]), parent=i_fore, index=1)
    sb.place(sb.component("RS00", [cyl(26.0, 28.0, axis="z")]), parent=i_fore, xyz=(0, 0, 26), index=1)
    sb.place(brg_comp, parent=i_fore, xyz=(0, 0, 58), index=1)

    st = sb.build()
    motors = _builtin_motors()
    clues = fill.load_clues(TOOL)
    cands = fill.joint_candidates(st, clues)
    coax = fill.coaxial_units(st, cands)

    assert motor_match.is_motor_housing_or_bracket("MA01-02 (RS02 打印版)") is True
    assert motor_match.match_part_motor("MA01-02 (RS02 打印版)", motors) is None

    hints = motor_match.match_motor_hints(st, motors)
    by_part = {h.part_name: h for h in hints}
    assert "MA01-02 (RS02 打印版)" not in by_part
    assert "RS02小臂分总成" not in by_part
    assert by_part["RS00电机"].matched_motor == "robstride_rs00_48v" and by_part["RS00电机"].count == 2
    assert by_part["RS00"].matched_motor == "robstride_rs00_48v" and by_part["RS00"].count == 1

    ledger = mech_ledger.build_mechanism_ledger(st, cands, coax, motors)
    active = [e for e in ledger if e.category == "serial_active"]
    assert len(active) == 3
    all_parts = {p for e in active for p in e.parts}
    assert ("MA01-02 (RS02 打印版):1", "RS00电机:1") in all_parts
    assert ("MA01-02 (RS02 打印版):1", "交叉滚子轴承 RB3010:1") in all_parts
    assert ("RS02小臂分总成:1", "RS00:1") in all_parts
    assert ("RS02小臂分总成:1", "交叉滚子轴承 RB3010:1") in all_parts


def test_geometry_first_coaxial_passive_vs_active_and_thresholds():
    """纯几何同轴检测：等径无关节词的同轴套筒归入 [可选/待确认自由度]；偏角 > 2° 或偏心 > 1 mm 或间隙 > 150 mm 不合并。"""
    # 1) 等径无电机、无 J/轴 词的被动同轴对 -> optional_unmotorized
    sb_pas = SceneBuilder("passive_sleeves")
    sb_pas.place(sb_pas.component("Sleeve_Outer_A", [cyl(10.0, 20.0, axis="z")]), xyz=(0, 0, 0))
    sb_pas.place(sb_pas.component("Sleeve_Outer_B", [cyl(10.0, 20.0, axis="z")]), xyz=(0, 0, 25))
    st_pas = sb_pas.build()
    ledger_pas = mech_ledger.build_mechanism_ledger(st_pas, [], {}, {})
    assert len(ledger_pas) == 1
    assert ledger_pas[0].category == "optional_unmotorized"
    assert ledger_pas[0].tag == "[可选/待确认自由度]"

    # 2) 夹角 > 2.0°、轴偏 > 1.0 mm、轴向间隙 > 150 mm 均不误聚成同轴链
    for rpy, xyz, want_n in [
        ((1.8, 0.0, 0.0), (0.0, 0.0, 40.0), 1),
        ((2.5, 0.0, 0.0), (0.0, 0.0, 40.0), 0),
        ((0.0, 0.0, 0.0), (0.9, 0.0, 40.0), 1),
        ((0.0, 0.0, 0.0), (1.3, 0.0, 40.0), 0),
        ((0.0, 0.0, 0.0), (0.0, 0.0, 165.0), 1),   # gap = 165 - 10 - 10 = 145 <= 150
        ((0.0, 0.0, 0.0), (0.0, 0.0, 175.0), 0),   # gap = 175 - 10 - 10 = 155 > 150
    ]:
        sb = SceneBuilder("geo_thresh")
        sb.place(sb.component("Arm_Base", [cyl(18.0, 20.0, axis="z")]), xyz=(0, 0, 0))
        sb.place(sb.component("Joint1_Shaft", [cyl(12.0, 20.0, axis="z")]), xyz=xyz, rpy_deg=rpy)
        got = mech_ledger.build_mechanism_ledger(sb.build(), [], {}, {})
        assert len(got) == want_n, (rpy, xyz)
        if want_n == 1:
            assert got[0].category == "serial_active"


# ── 5. 灵足时代 RobStride RS00 / RS02 官方规格书核实与 URDF / MJCF 解析测试 ──


def test_097_robstride_motors_primary_datasheet_values_and_prompt_budget():
    lib = _builtin_motors()
    for name, effort, rpm, armature, kw in EXPECTED_097_MOTORS:
        assert name in lib, name
        e = lib[name]
        assert e.name == name and e.path == MOTORS_DIR / f"{name}.toml"
        assert e.status == "verified"
        assert e.effort == pytest.approx(effort, rel=1e-9)
        assert e.velocity == pytest.approx(math.radians(rpm * 6.0), rel=1e-9)
        assert kw in e.source and "https://github.com/RobStride/Product_Information" in e.source
        assert re.search(r"第 \d+(?:–\d+)? 页", e.source), (name, e.source)
        assert e.armature == pytest.approx(armature, rel=1e-9)
        assert e.armature_source is not None and "https://github.com/RobStride/Product_Information" in e.armature_source

    # 物理对照：RS00（14 N·m, 315 rpm, 0.001 kg·m²）比 RS02（17 N·m, 410 rpm, 0.0042 kg·m²）更轻量低惯量
    assert lib["robstride_rs00_48v"].effort < lib["robstride_rs02_48v"].effort
    assert lib["robstride_rs00_48v"].velocity < lib["robstride_rs02_48v"].velocity
    assert lib["robstride_rs00_48v"].armature < lib["robstride_rs02_48v"].armature
    # robstride_rs02_48v 与既有 robstride_02 同为 48V RS02，物理参数严格一致
    assert lib["robstride_rs02_48v"].effort == pytest.approx(lib["robstride_02"].effort)
    assert lib["robstride_rs02_48v"].velocity == pytest.approx(lib["robstride_02"].velocity)
    assert lib["robstride_rs02_48v"].armature == pytest.approx(lib["robstride_02"].armature)

    # 固定提示词预算（<= 30,000 字符）仍留有充足余量
    empty = SceneBuilder("empty").build()
    sensors = load_library(SENSORS_DIR, None, Diagnostics())
    pack = fill.prompt_pack(empty, REPO / "Furdf", sensors, fill.PROMPT_MAX_CHARS, lib)
    assert len(pack) <= fill.PROMPT_MAX_CHARS // 2
    for name, *_ in EXPECTED_097_MOTORS:
        assert f"`{name}`" in pack


@pytest.mark.parametrize("name, effort, rpm, armature, _kw", EXPECTED_097_MOTORS)
def test_097_robstride_motors_resolve_to_urdf_and_mjcf(tmp_path: Path, name, effort, rpm, armature, _kw):
    s, text, _ = L.arm3()
    head, tail = text.split('name = "joint1"\n', 1)
    tail = re.sub(r", effort = \d+, velocity_deg_s = \d+ }", " }", tail, count=1)
    cfg_text = f'{head}name = "joint1"\nmotor = "{name}"\n{tail}'

    d_cfg = Diagnostics()
    cfg_path = tmp_path / "robot.toml"
    cfg_path.write_text(cfg_text, encoding="utf-8")
    parsed = config.load_config(cfg_path, d_cfg)
    assert parsed is not None and not d_cfg.has_errors

    res, d_res = plan_of(tmp_path, s, cfg_text)
    assert res is not None and not d_res.has_errors, d_res.format_text()
    assert "W602" not in d_res.codes() and "W702" not in d_res.codes()

    model, d_mod = model_of(tmp_path, s, cfg_text)
    assert model is not None and not d_mod.has_errors, d_mod.format_text()

    want_vel = math.radians(rpm * 6.0)
    u_lim = ET.fromstring(urdf.urdf_text(model, tmp_path)).find("./joint[@name='joint1']/limit")
    assert u_lim is not None
    assert float(u_lim.attrib["effort"]) == pytest.approx(effort, rel=1e-5)
    assert float(u_lim.attrib["velocity"]) == pytest.approx(want_vel, rel=1e-5)

    m_root = ET.fromstring(mjcf.mjcf_text(model, Diagnostics()))
    mj_joint = m_root.find(".//joint[@name='joint1']")
    assert mj_joint is not None and float(mj_joint.attrib["armature"]) == pytest.approx(armature, rel=1e-5)
    mj_act = m_root.find("./actuator/position[@joint='joint1']")
    assert mj_act is not None
    lo_f, hi_f = (float(x) for x in mj_act.attrib["forcerange"].split())
    assert (lo_f, hi_f) == pytest.approx((-effort, effort), rel=1e-5)

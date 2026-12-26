from dataclasses import replace
from pathlib import Path
import sys

import pytest

from fakes.scenes.builder import SceneBuilder, box, cyl
from furdf.core import fill, mech_ledger, motor_lib, structure as structmod
from furdf.core.diag import Diagnostics
from furdf.core.motor_lib import MotorEntry
from helpers.imports import CORE_ORDER, imported_modules
from helpers.private import private_words, sensor_words
from helpers.tools import REPO, TOOL

MECH_LEDGER_PY = REPO / "Furdf" / "furdf" / "core" / "mech_ledger.py"
THIS_TEST_PY = Path(__file__).resolve()


def _builtin_motors() -> dict[str, MotorEntry]:
    diags = Diagnostics()
    motors = motor_lib.load_motors(TOOL / "motors", None, diags)
    assert not diags.has_errors
    return motors


def _entry(name: str, effort: float = 10.0, vel_rad_s: float = 20.0) -> MotorEntry:
    return MotorEntry(
        name=name,
        status="verified",
        effort=effort,
        velocity=vel_rad_s,
        source="官方规格书第 1 页",
        armature=0.01,
        armature_source="官方选型表第 1 页",
        path=Path(f"{name}.toml"),
    )


# ── 守卫与架构边界测试 ──


def test_mech_ledger_guardrails_and_allowed_imports():
    """严格只用 Python 标准库与排在 fill 之前的约定核心模块，且零敏感词、零越界路径。"""
    allowed_stdlib = {"collections", "dataclasses", "math", "re"}
    allowed_core = {"vec", "names", "structure", "motor_lib", "motor_match"}
    fill_rank = CORE_ORDER.index("fill")
    for c in allowed_core:
        if c in CORE_ORDER:
            assert CORE_ORDER.index(c) < fill_rank

    mods = imported_modules(MECH_LEDGER_PY)
    for mod in mods:
        top = mod.split(".")[0]
        if top == "furdf":
            parts = mod.split(".")
            assert parts[:2] == ["furdf", "core"], mod
            if len(parts) >= 3:
                assert parts[2] in allowed_core, f"不允许导入 {mod}"
        else:
            assert top in sys.stdlib_module_names and top in allowed_stdlib, f"不允许导入标准库外或未授权模块 {mod}"

    for p in (MECH_LEDGER_PY, THIS_TEST_PY):
        txt = p.read_text(encoding="utf-8")
        assert private_words(txt) == [], f"{p.name} 含禁用词"
        assert sensor_words(txt) == [], f"{p.name} 含传感器禁用词"


# ── 电机型号精确匹配与同系列近似变体提示 ──


def test_motor_exact_matches_and_near_miss_warnings():
    base_motors = _builtin_motors()
    # 确保测试集在 dm_j4310p_24v 尚未合入内置目录时模拟「无 P 版 vs 有 P 版」两种库状态
    motors_without_4310p = {k: v for k, v in base_motors.items() if k != "dm_j4310p_24v" and k != "xm430_w210_12v"}
    motors_with_4310p = {
        **motors_without_4310p,
        "dm_j4310p_24v": _entry("dm_j4310p_24v", effort=12.0, vel_rad_s=17.8),
        "xm430_w210_12v": _entry("xm430_w210_12v", effort=3.0, vel_rad_s=8.06),
    }

    sb = SceneBuilder("motor_variants_rig")
    sb.place(sb.component("DM-J4310-2EC-V1.1", [cyl(26, 36)]), xyz=(0, 0, 0))
    sb.place(sb.component("DM-J4310P-2EC-V1.1", [cyl(28, 38)]), xyz=(80, 0, 0))
    sb.place(sb.component("DM-J4310-2EC 48V", [cyl(26, 36)]), xyz=(160, 0, 0))
    sb.place(sb.component("STS3215", [cyl(12, 30)]), xyz=(240, 0, 0))
    sb.place(sb.component("STS3215 12V", [cyl(12, 30)]), xyz=(300, 0, 0))
    sb.place(sb.component("ST-3215 7.4V", [cyl(12, 30)]), xyz=(360, 0, 0))
    sb.place(sb.component("XM430-W350-T", [cyl(14, 34)]), xyz=(420, 0, 0))
    sb.place(sb.component("XM430-W210-R", [cyl(14, 34)]), xyz=(480, 0, 0))
    sb.place(sb.component("RobStride02", [cyl(38, 40)]), xyz=(540, 0, 0))
    sb.place(sb.component("RobStride 05", [cyl(45, 45)]), xyz=(600, 0, 0))
    sb.place(sb.component("Xiaomi CyberGear", [cyl(40, 35)]), xyz=(660, 0, 0))
    sb.place(sb.component("GO-M8010-6", [cyl(40, 38)]), xyz=(720, 0, 0))
    # 重复实例应按零件名去重，同时保留全部可见实例路径；隐藏实例不扫描
    rs00_dup = sb.component("RobStride RS00 48V", [cyl(18, 45)])
    sb.place(rs00_dup, xyz=(800, 50, 0))
    sb.place(rs00_dup, xyz=(800, -50, 0))
    sb.place(sb.component("DM-J4340-2EC", [cyl(28, 46)]), xyz=(900, 0, 0), visible=False)
    st = sb.build()

    # 1) 库中不含 dm_j4310p_24v 与 xm430_w210_12v 时：两者均必须给出 variant_warning
    hints_no_p = {h.part_name: h for h in mech_ledger.match_motors(st, motors_without_4310p)}
    assert "DM-J4340-2EC" not in hints_no_p

    h_4310 = hints_no_p["DM-J4310-2EC-V1.1"]
    assert h_4310.kind == "exact" and h_4310.matched_motor == "dm_j4310_24v"

    h_4310p = hints_no_p["DM-J4310P-2EC-V1.1"]
    assert h_4310p.kind == "variant_warning"
    assert h_4310p.matched_motor is None
    assert "dm_j4310_24v" in h_4310p.related_builtins
    assert "P" in h_4310p.reason and "TODO" in h_4310p.reason

    h_48v = hints_no_p["DM-J4310-2EC 48V"]
    assert h_48v.kind == "variant_warning"
    assert h_48v.matched_motor is None
    assert "dm_j4310_24v" in h_48v.related_builtins
    assert "48V" in h_48v.reason.upper()

    h_sts_ambig = hints_no_p["STS3215"]
    assert h_sts_ambig.kind == "variant_warning"
    assert h_sts_ambig.matched_motor is None
    assert set(h_sts_ambig.related_builtins) == {"sts3215_12v", "sts3215_7v4"}
    assert "电压" in h_sts_ambig.reason

    assert hints_no_p["STS3215 12V"].kind == "exact" and hints_no_p["STS3215 12V"].matched_motor == "sts3215_12v"
    assert hints_no_p["ST-3215 7.4V"].kind == "exact" and hints_no_p["ST-3215 7.4V"].matched_motor == "sts3215_7v4"
    assert hints_no_p["XM430-W350-T"].kind == "exact" and hints_no_p["XM430-W350-T"].matched_motor == "xm430_w350_12v"

    h_w210 = hints_no_p["XM430-W210-R"]
    assert h_w210.kind == "variant_warning"
    assert h_w210.matched_motor is None
    assert h_w210.related_builtins == ("xm430_w350_12v",)
    assert "W210" in h_w210.reason.upper()

    assert hints_no_p["RobStride02"].kind == "exact" and hints_no_p["RobStride02"].matched_motor == "robstride_02"
    assert hints_no_p["RobStride 05"].kind == "variant_warning" and hints_no_p["RobStride 05"].matched_motor is None
    assert hints_no_p["Xiaomi CyberGear"].kind == "exact" and hints_no_p["Xiaomi CyberGear"].matched_motor == "xiaomi_cybergear_24v"
    assert hints_no_p["GO-M8010-6"].kind == "exact" and hints_no_p["GO-M8010-6"].matched_motor == "go_m8010_6"

    h_rs00 = hints_no_p["RobStride RS00 48V"]
    assert h_rs00.kind == "exact" and h_rs00.matched_motor == "robstride_rs00_48v"
    assert len(h_rs00.paths) == 2

    # 2) 库中加入 dm_j4310p_24v 与 xm430_w210_12v 后：两者升级为精确匹配，且不干扰无后缀的 DM-J4310
    hints_with_p = {h.part_name: h for h in mech_ledger.match_motors(st, motors_with_4310p)}
    assert hints_with_p["DM-J4310-2EC-V1.1"].kind == "exact"
    assert hints_with_p["DM-J4310-2EC-V1.1"].matched_motor == "dm_j4310_24v"
    assert hints_with_p["DM-J4310P-2EC-V1.1"].kind == "exact"
    assert hints_with_p["DM-J4310P-2EC-V1.1"].matched_motor == "dm_j4310p_24v"
    assert hints_with_p["XM430-W210-R"].kind == "exact"
    assert hints_with_p["XM430-W210-R"].matched_motor == "xm430_w210_12v"


def test_bearing_6006_and_generic_parts_never_false_match_motors():
    motors = {
        **_builtin_motors(),
        "my_wheel_motor": _entry("my_wheel_motor"),
        "servo_a": _entry("servo_a"),
    }
    sb = SceneBuilder("bearing_vs_motor")
    # 各种 6006 轴承、螺钉、铝板、泛称电机/舵机词：绝不能误判成 dm_j6006_24v 或自定义条目
    for idx, name in enumerate([
        "6006",
        "6006ZZ",
        "6006-2RS",
        "深沟球轴承 6006",
        "SKF 6006",
        "电机轴承 6006",
        "7006C 角接触轴承",
        "6061 铝板",
        "DIN EN ISO 7045 M3x8",
        "普通步进电机",
        "标准舵机 Servo",
    ]):
        sb.place(sb.component(name, [cyl(27.5, 13)]), xyz=(idx * 60, 0, 0))
    # 真正带 DM / J6006 上下文的电机才应当匹配 dm_j6006_24v
    sb.place(sb.component("DM-J6006-2EC", [cyl(30, 32)]), xyz=(0, 100, 0))
    sb.place(sb.component("DM6006", [cyl(30, 32)]), xyz=(80, 100, 0))

    hints = mech_ledger.match_motors(sb.build(), motors)
    assert [(h.part_name, h.kind, h.matched_motor) for h in hints] == [
        ("DM-J6006-2EC", "exact", "dm_j6006_24v"),
        ("DM6006", "exact", "dm_j6006_24v"),
    ]


# ── 零 Fusion 关节多机构复杂机器人综合台账测试 ──


def _build_complex_zero_joint_robot() -> structmod.Structure:
    """构造零 Fusion 关节的多机构整机：
    1) 4 个底盘驱动轮（前左与前右共 Y 轴线、后左与后右共 Y 轴线，必须保持 4 个独立活动轮自由度）
    2) 主偏航（RB7013 交叉滚子轴承 + 同轴主偏航电机 -> 合并为 1 个 serial_active）
    3) 副偏航（DM-J4310P-2EC-V1.1 + 2 个同轴 6808 轴承 -> 3 件归并为 1 个 serial_active）
    4) 折叠俯仰（折叠电机 + 同轴轴承 -> 合并为 1 个 serial_active）
    5) 四连杆平行俯仰机构（上连杆 + 下连杆 + 并联轴承 -> closed_loop）
    6) 供弹拨盘 + 左右摩擦轮（3 个末端滚轮/拨盘 -> optional_unmotorized）
    7) 双导轨直线升降台（左 MGN12 + 右 MGN12 + 丝杠 SFU1204 -> 合并为 1 个 prismatic serial_active）
    8) 独立无电机 6006 从动轴承（不误报 dm_j6006_24v，且在台账列为 optional_unmotorized 不丢自由度）
    """
    sb = SceneBuilder("multi_mech_platform")
    sb.place(sb.component("底盘主车架", [box((460, 360, 50))]), xyz=(0, 0, 50))

    # 1) 4 个底盘驱动轮模块（每个轮含电机 + 轴承 + 驱动轮同轴，且左右轮共无限长 Y 直线！）
    wheel_unit = sb.component("驱动轮组")
    w_motor = sb.component("RobStride RS00 48V", [cyl(18, 44, axis="y")])
    w_bearing = sb.component("深沟球轴承 6203", [cyl(20, 12, axis="y")])
    w_tire = sb.component("麦克纳姆驱动轮", [cyl(75, 42, axis="y")])
    for idx, (wx, wy, sgn) in enumerate([
        (190, 175, 1),
        (190, -175, -1),
        (-190, 175, 1),
        (-190, -175, -1),
    ], start=1):
        u = sb.place(wheel_unit, xyz=(wx, wy, 40), index=idx)
        sb.place(w_motor, parent=u, xyz=(0, -sgn * 36, 0))
        sb.place(w_bearing, parent=u, xyz=(0, -sgn * 14, 0))
        sb.place(w_tire, parent=u, xyz=(0, sgn * 15, 0))

    # 7) 双导轨直线升降机构（左导轨 + 右导轨 + 滚珠丝杠，全部 Z 向平行，应合并为 1 个 prismatic）
    lift = sb.place(sb.component("升降立柱总成"), xyz=(-80, 0, 180))
    rail_comp = sb.component("直线导轨 MGN12", [cyl(6, 220, axis="z")])
    sb.place(rail_comp, parent=lift, xyz=(0, 55, 0), index=1)
    sb.place(rail_comp, parent=lift, xyz=(0, -55, 0), index=2)
    sb.place(sb.component("滚珠丝杠 SFU1204", [cyl(6, 220, axis="z")]), parent=lift, xyz=(0, 0, 0))
    sb.place(sb.component("升降滑台板", [box((60, 130, 20))]), parent=lift, xyz=(15, 0, 20))

    # 2) 主偏航（轴承 RB7013 + 同轴无刷电机 + 同轴主云台转盘，位于 x=40, y=0）
    main_yaw = sb.place(sb.component("主偏航总成"), xyz=(40, 0, 120))
    sb.place(sb.component("RB7013 交叉滚子轴承", [cyl(50, 13, axis="z")]), parent=main_yaw, xyz=(0, 0, 0))
    sb.place(sb.component("主偏航无刷电机", [cyl(32, 28, axis="z")]), parent=main_yaw, xyz=(0, 0, -24))
    sb.place(sb.component("主偏航转台座", [cyl(48, 16, axis="z")]), parent=main_yaw, xyz=(0, 0, 18))

    # 3) 副偏航（DM-J4310P-2EC-V1.1 + 内外 2 个同轴 6808 轴承 + 同轴副云台架，位于 x=40, y=0, z=270！）
    # 注意：故意与主偏航共 (x=40, y=0) 竖直轴线，验证上下两级各自带电机的独立云台不会被误合并成同一个轴！
    sec_yaw = sb.place(sb.component("副偏航总成"), xyz=(40, 0, 270))
    b6808 = sb.component("轴承 6808", [cyl(26, 9, axis="z")])
    sb.place(sb.component("DM-J4310P-2EC-V1.1", [cyl(28, 36, axis="z")]), parent=sec_yaw, xyz=(0, 0, -26))
    sb.place(b6808, parent=sec_yaw, xyz=(0, 0, 0), index=1)
    sb.place(b6808, parent=sec_yaw, xyz=(0, 0, 18), index=2)
    sb.place(sb.component("副偏航输出架", [cyl(26, 14, axis="z")]), parent=sec_yaw, xyz=(0, 0, 34))

    # 4) 折叠俯仰（Y 轴电机 + 同轴轴承 + 同轴折叠臂）
    fold = sb.place(sb.component("折叠俯仰关节组"), xyz=(95, 0, 320))
    sb.place(sb.component("RobStride02", [cyl(36, 38, axis="y")]), parent=fold, xyz=(0, -25, 0))
    sb.place(sb.component("折叠支撑轴承 6806", [cyl(21, 7, axis="y")]), parent=fold, xyz=(0, 15, 0))
    sb.place(sb.component("折叠摆臂", [cyl(20, 16, axis="y")]), parent=fold, xyz=(0, 30, 0))

    # 5) 四连杆平行俯仰机构（上连杆 + 下连杆 + 平行轴承轴 -> closed_loop）
    four_bar = sb.place(sb.component("平行四连杆俯仰组"), xyz=(170, 0, 360))
    pin_brg = sb.component("连杆销轴轴承 6200", [cyl(15, 9, axis="y")])
    sb.place(sb.component("四连杆驱动电机", [cyl(22, 30, axis="y")]), parent=four_bar, xyz=(0, -24, 0))
    sb.place(pin_brg, parent=four_bar, xyz=(0, 0, 0), index=1)
    sb.place(pin_brg, parent=four_bar, xyz=(0, 0, 45), index=2)
    sb.place(sb.component("俯仰上连杆", [box((110, 10, 12))]), parent=four_bar, xyz=(55, 0, 45))
    sb.place(sb.component("俯仰下连杆", [box((110, 10, 12))]), parent=four_bar, xyz=(55, 0, 0))

    # 6) 拨盘与左右摩擦轮（末端辅助机构 -> optional_unmotorized）
    feeder = sb.place(sb.component("供弹拨盘组件"), xyz=(40, 0, 205))
    sb.place(sb.component("八爪拨盘", [cyl(42, 24, axis="z")]), parent=feeder, xyz=(0, 0, 0))

    launcher = sb.place(sb.component("发射摩擦轮组"), xyz=(260, 0, 360))
    fw = sb.component("摩擦轮", [cyl(30, 20, axis="z")])
    sb.place(fw, parent=launcher, xyz=(0, 38, 0), index=1)
    sb.place(fw, parent=launcher, xyz=(0, -38, 0), index=2)

    # 8) 独立无电机 6006 轴承（不能误报 dm_j6006_24v，但要在台账里作为 optional_unmotorized 提示出来）
    sb.place(sb.component("深沟球轴承 6006", [cyl(27.5, 13, axis="x")]), xyz=(-140, 90, 130))

    st = sb.build()
    assert st.fusion_joints == () and st.rigid_groups == ()
    return st


def test_complex_zero_joint_robot_mechanism_ledger_and_rendering():
    st = _build_complex_zero_joint_robot()
    clues = fill.load_clues(TOOL)
    cands = fill.joint_candidates(st, clues)
    coax = fill.coaxial_units(st, cands)

    base_motors = {k: v for k, v in _builtin_motors().items() if k != "dm_j4310p_24v"}
    ledger = mech_ledger.build_mechanism_ledger(st, cands, coax, base_motors)

    active = [e for e in ledger if e.category == "serial_active"]
    closed = [e for e in ledger if e.category == "closed_loop"]
    optional = [e for e in ledger if e.category == "optional_unmotorized"]

    # 精确核对串联活动自由度：4 个底盘轮 + 1 个双导轨升降 prismatic + 1 主偏航 + 1 副偏航 + 1 折叠俯仰 = 8 个！
    prismatic = [e for e in active if e.suggest == "prismatic"]
    assert len(prismatic) == 1
    assert len(prismatic[0].parts) == 3  # 左右两根 MGN12 + 一根 SFU1204 合并成 1 个直线自由度
    assert prismatic[0].axis is not None and abs(prismatic[0].axis[2]) == pytest.approx(1.0, abs=1e-3)
    assert prismatic[0].on_axis_at is not None

    wheel_entries = [e for e in active if "驱动轮组" in e.label]
    assert len(wheel_entries) == 4
    for w in wheel_entries:
        assert w.suggest == "continuous"
        assert w.matched_motor == "robstride_rs00_48v"
        assert len(w.parts) == 3  # RS00 + 6203 轴承 + 驱动轮 三件同轴合并为 1 条

    main_yaw = [e for e in active if "主偏航" in e.label]
    assert len(main_yaw) == 1
    assert main_yaw[0].suggest == "revolute" and len(main_yaw[0].parts) == 2

    sec_yaw = [e for e in active if "副偏航" in e.label]
    assert len(sec_yaw) == 1
    assert sec_yaw[0].suggest == "revolute"
    assert len(sec_yaw[0].parts) == 3  # DM-J4310P + 2 个 6808 轴承去重合并成 1 条关节！
    assert sec_yaw[0].matched_motor is None and sec_yaw[0].motor_warning is not None
    assert "dm_j4310_24v" in sec_yaw[0].motor_warning

    fold_pitch = [e for e in active if "折叠俯仰" in e.label]
    assert len(fold_pitch) == 1
    assert fold_pitch[0].matched_motor == "robstride_02"
    assert len(fold_pitch[0].parts) == 2

    assert len(active) == 8

    # 闭环四连杆俯仰必须归入 closed_loop，绝不混进 serial_active
    assert len(closed) >= 1
    assert all("四连杆" in e.label or any("连杆" in " > ".join(p) for p in e.parts) for e in closed)
    assert all(e.tag == "[疑似闭环/四连杆，建议单轴串联代理或待确认]" for e in closed)

    # 拨盘、2 个摩擦轮、以及无电机的 6006 轴承都必须出现在 optional_unmotorized，不能漏掉
    opt_text = "\n".join(e.label + " " + " ".join("/".join(p) for p in e.parts) for e in optional)
    assert "八爪拨盘" in opt_text
    assert sum("摩擦轮" in e.label or any("摩擦轮" in s for p in e.parts for s in p) for e in optional) == 2
    assert "6006" in opt_text

    # 6006 轴承绝不能在电机匹配列表里误报 dm_j6006_24v
    hints = mech_ledger.match_motors(st, base_motors)
    assert all("6006" not in h.part_name for h in hints)

    # Markdown 渲染检查（无 dm_j4310p_24v 时带 ⚠️ 近似变体警告）
    md_no_p = "\n".join(mech_ledger.render_mechanism_section(st, cands, coax, base_motors))
    assert "## 识别到的疑似传动机构台账" in md_no_p
    assert "## 电机型号匹配与近似变体提示" in md_no_p
    assert "[建议建活动关节]" in md_no_p
    assert "[疑似闭环/四连杆，建议单轴串联代理或待确认]" in md_no_p
    assert "[可选/待确认自由度]" in md_no_p
    assert "on_axis_at" in md_no_p
    assert "⚠️" in md_no_p and "DM-J4310P-2EC-V1.1" in md_no_p and "dm_j4310_24v" in md_no_p

    # 当库中补入 dm_j4310p_24v 时，副偏航自动升级为精确匹配 dm_j4310p_24v
    motors_with_p = {**base_motors, "dm_j4310p_24v": _entry("dm_j4310p_24v")}
    ledger_with_p = mech_ledger.build_mechanism_ledger(st, cands, coax, motors_with_p)
    sec_with_p = [e for e in ledger_with_p if "副偏航" in e.label]
    assert len(sec_with_p) == 1
    assert sec_with_p[0].matched_motor == "dm_j4310p_24v" and sec_with_p[0].motor_warning is None
    md_with_p = "\n".join(mech_ledger.render_mechanism_section(st, cands, coax, motors_with_p))
    assert "`dm_j4310p_24v`" in md_with_p and "⚠️" not in md_with_p


def test_unnamed_geometric_parallel_bearing_loop_vs_serial_arm_joints():
    """不靠『连杆』关键字，仅凭 2 根平行非同轴轴承轴同时连接同一对活动组件，也能识别出闭环；而串联机械臂相邻平行关节不误判。"""
    clues = fill.load_clues(TOOL)

    # A) 几何平行闭环：轴承 1 与轴承 2 平行但不共线，且两端同轴零件都是 {基座耳板, 末端俯仰架}
    sb_loop = SceneBuilder("geo_parallelogram")
    sb_loop.place(sb_loop.component("基座耳板", [cyl(12, 10, axis="y", center=(0, -14, 0)), cyl(12, 10, axis="y", center=(0, -14, 50))]))
    sb_loop.place(sb_loop.component("末端俯仰架", [cyl(12, 10, axis="y", center=(0, 14, 0)), cyl(12, 10, axis="y", center=(0, 14, 50))]))
    brg = sb_loop.component("深沟球轴承 6000", [cyl(13, 8, axis="y")])
    sb_loop.place(brg, xyz=(0, 0, 0), index=1)
    sb_loop.place(brg, xyz=(0, 0, 50), index=2)
    st_loop = sb_loop.build()
    cands_loop = fill.joint_candidates(st_loop, clues)
    coax_loop = fill.coaxial_units(st_loop, cands_loop)
    ledger_loop = mech_ledger.build_mechanism_ledger(st_loop, cands_loop, coax_loop, {})
    assert len(ledger_loop) == 2 and all(e.category == "closed_loop" for e in ledger_loop)

    # B) 串联机械臂：肩俯仰连接 {底座, 大臂}，肘俯仰连接 {大臂, 小臂}，轴向平行但连接对象不同 -> 绝不误判为 closed_loop
    sb_serial = SceneBuilder("serial_two_pitch")
    sb_serial.place(sb_serial.component("底座法兰", [cyl(14, 10, axis="y")]), xyz=(0, -15, 0))
    sb_serial.place(sb_serial.component("大臂", [cyl(14, 10, axis="y", center=(0, 15, 0)), cyl(14, 10, axis="y", center=(0, -15, 120))]))
    sb_serial.place(sb_serial.component("小臂", [cyl(14, 10, axis="y")]), xyz=(0, 15, 120))
    for idx, z in ((1, 0), (2, 120)):
        sb_serial.place(sb_serial.component(f"关节电机{idx}", [cyl(14, 16, axis="y")]), xyz=(0, -30, z))
        sb_serial.place(brg, xyz=(0, 0, z), index=idx)
    st_serial = sb_serial.build()
    cands_serial = fill.joint_candidates(st_serial, clues)
    coax_serial = fill.coaxial_units(st_serial, cands_serial)
    ledger_serial = mech_ledger.build_mechanism_ledger(st_serial, cands_serial, coax_serial, {})
    assert len(ledger_serial) == 2 and all(e.category == "serial_active" for e in ledger_serial)


def test_tiny_clue_free_structure_emits_empty_lines():
    """没有任何关节线索且没有电机匹配的极简几何体返回 []，保证单盒测试的 structure.txt 干净紧凑。"""
    sb = SceneBuilder("single_box")
    sb.place(sb.component("底座", [box((100, 100, 20))]))
    sb.place(sb.component("Arm", [box((80, 20, 20))]), xyz=(0, 0, 30))
    st = sb.build()
    clues = fill.load_clues(TOOL)
    cands = fill.joint_candidates(st, clues)
    assert cands == []
    assert mech_ledger.render_mechanism_section(st, cands, {}, _builtin_motors()) == []


def test_real_so101_arm_structure_detects_six_servos_and_voltage_warning():
    """真实 SO-101 机械臂（6 个 ST3215 Servo v2，零 Fusion 关节）：6 个串联活动关节 + ST3215 双电压提示。"""
    st = structmod.load(REPO / "examples" / "arm" / "structure.json")
    clues = fill.load_clues(TOOL)
    cands = fill.joint_candidates(st, clues)
    coax = fill.coaxial_units(st, cands)
    motors = _builtin_motors()

    hints = mech_ledger.match_motors(st, motors)
    assert len(hints) == 6  # ST3215 Servo v2 及 (1)..(5) 六个不同组件名
    assert all(h.kind == "variant_warning" and set(h.related_builtins) == {"sts3215_12v", "sts3215_7v4"} for h in hints)

    ledger = mech_ledger.build_mechanism_ledger(st, cands, coax, motors)
    assert len(ledger) == 6
    assert all(e.category == "serial_active" and e.suggest == "revolute" for e in ledger)


@pytest.mark.parametrize("rpy_deg, offset_x, should_merge", [
    ((1.8, 0.0, 0.0), 0.0, True),
    ((2.4, 0.0, 0.0), 0.0, False),
    ((0.0, 0.0, 0.0), 0.8, True),
    ((0.0, 0.0, 0.0), 1.4, False),
])
def test_coaxial_clustering_angle_and_offset_thresholds(rpy_deg, offset_x, should_merge):
    """旋转轴归并严格遵循夹角 <= 2.0° 且轴线垂直距离 <= 1.0 mm。"""
    clues = fill.load_clues(TOOL)
    sb = SceneBuilder("threshold_check")
    sb.place(sb.component("关节驱动电机", [cyl(18, 24, axis="z")]), xyz=(0, 0, 0))
    sb.place(sb.component("深沟球轴承 6804", [cyl(16, 7, axis="z")]), xyz=(offset_x, 0, 35), rpy_deg=rpy_deg)
    st = sb.build()
    cands = fill.joint_candidates(st, clues)
    coax = fill.coaxial_units(st, cands)
    ledger = mech_ledger.build_mechanism_ledger(st, cands, coax, {})
    assert len(ledger) == (1 if should_merge else 2)


def test_passive_small_rollers_and_motorless_section_omits_motor_heading():
    """小滚子、从动轮归入 optional_unmotorized 而非驱动轮；无电机命中时不输出『电机型号匹配与近似变体提示』标题。"""
    clues = fill.load_clues(TOOL)
    motors = {**_builtin_motors(), "dm_j6020_24v": _entry("dm_j6020_24v")}

    sb = SceneBuilder("rollers_and_6020_bearing")
    sb.place(sb.component("主驱动车轮", [cyl(60, 30, axis="y")]), xyz=(0, 120, 0))
    sb.place(sb.component("斜向小滚子", [cyl(10, 22, axis="x")]), xyz=(50, 120, 0))
    sb.place(sb.component("张紧从动轮", [cyl(20, 14, axis="y")]), xyz=(-100, 50, 0))
    sb.place(sb.component("深沟球轴承 6020", [cyl(60, 16, axis="z")]), xyz=(0, 0, 80))
    st = sb.build()

    assert mech_ledger.match_motors(st, motors) == []
    cands = fill.joint_candidates(st, clues)
    coax = fill.coaxial_units(st, cands)
    ledger = mech_ledger.build_mechanism_ledger(st, cands, coax, motors)
    by_label = {e.label: e.category for e in ledger}
    assert by_label["主驱动车轮:1"] == "serial_active"
    assert by_label["斜向小滚子:1"] == "optional_unmotorized"
    assert by_label["张紧从动轮:1"] == "optional_unmotorized"
    assert by_label["深沟球轴承 6020:1"] == "optional_unmotorized"

    md = "\n".join(mech_ledger.render_mechanism_section(st, cands, coax, motors))
    assert "## 识别到的疑似传动机构台账" in md
    assert "## 电机型号匹配与近似变体提示" not in md


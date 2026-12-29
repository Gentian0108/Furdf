"""内置电机型号（含同系列近似变体）匹配、关节模组代号识别与零件角色语义分类。纯标准库。"""
from collections.abc import Mapping
from dataclasses import dataclass
import re
from typing import Any

from .motor_lib import MotorEntry
from .names import normalize

__all__ = [
    "MotorHint", "_NON_MOTOR_BRACKET_WORDS", "detect_actuator_code", "format_motor_hint_line",
    "is_actuator_code", "is_motor_housing_or_bracket", "match_motor_hints", "match_motors",
    "match_motors_detailed", "match_part_motor",
]

_UNNAMED_RE = re.compile(r"(零部件|Component|组件|实体)\s*\d+(:\d+)?( .*)?")
_VOLTAGE_KEY_RE = re.compile(r"^(\d+)v(\d+)?$")
_ALNUM_CORE_SUFFIX_RE = re.compile(r"^([a-z]+)(\d+)([a-z]+)$")
_ALNUM_CORE_RE = re.compile(r"^([a-z]+)(\d+)$")
_PART_V_MID_RE = re.compile(r"(?<![A-Za-z0-9.])(\d+)[vV](\d+)(?![A-Za-z0-9.])")
_PART_V_END_RE = re.compile(r"(?<![A-Za-z0-9.])(\d+(?:\.\d+)?)\s*[vV](?![A-Za-z0-9])")

_GENERIC_MOTOR_TAILS = frozenset({
    "motor", "motors", "servo", "servos", "actuator", "stepper", "driver", "gear", "wheel",
})
_MOTOR_CONTEXT_WORDS = ("电机", "马达", "motor", "舵机", "servo", "关节模组")
_BEARING_CONTEXT_WORDS = ("轴承", "bearing", "2rs")
_BEARING_ZZ_RE = re.compile(r"\d{4}zz(?![a-z])")

_NON_MOTOR_BRACKET_WORDS = (
    "motor_holder", "motor holder", "motor-holder",
    "motor_mount", "motor mount", "motor-mount",
    "motor_bracket", "motor bracket", "motor-bracket",
    "motor_adapter", "motor adapter", "motor-adapter",
    "motor_housing", "motor housing", "motor-housing",
    "motor_cover", "motor cover", "motor-cover",
    "motor_shell", "motor shell", "motor-shell",
    "motor_plate", "motor plate", "motor-plate",
    "motor_baseplate", "motor baseplate", "motor-baseplate", "motor base plate",
    "motor_cap", "motor cap", "motor-cap",
    "motor_shroud", "motor shroud", "motor-shroud",
    "motor_heatsink", "motor heatsink", "motor-heatsink",
    "motor_clamp", "motor clamp", "motor-clamp",
    "servo_holder", "servo holder", "servo-holder",
    "servo_mount", "servo mount", "servo-mount",
    "servo_bracket", "servo bracket", "servo-bracket",
    "servo_adapter", "servo adapter", "servo-adapter",
    "servo_housing", "servo housing", "servo-housing",
    "servo_cover", "servo cover", "servo-cover",
    "servo_plate", "servo plate", "servo-plate",
    "电机座", "电机支架", "电机固定座", "电机固定底板", "电机固定板", "电机固定架",
    "电机安装座", "电机安装板", "电机底板", "电机底座", "电机外壳", "电机壳体",
    "电机上盖", "电机下盖", "电机端盖", "电机前盖", "电机后盖", "电机顶盖", "电机盖板",
    "电机保护壳", "电机保护盖", "电机保护罩", "电机护罩", "电机防护罩",
    "电机散热片", "电机散热板", "电机散热器",
    "电机压板", "电机压盖", "电机连接板", "电机连接座", "电机侧板",
    "舵机座", "舵机支架", "舵机外壳", "舵机底板", "舵机固定板", "舵机安装板", "舵机保护壳",
    "打印版", "打印件", "3d打印", "3d_print", "3d print", "3d-print",
    "转接板", "驱动板", "电调",
)

_CN_STRUCTURAL_MOTOR_RE = re.compile(
    r"(?:电机|舵机|马达)[^/\n]{0,6}"
    r"(?:外壳|壳体|底板|底座|上盖|下盖|端盖|前盖|后盖|顶盖|盖板|保护壳|保护盖|保护罩|护罩|防护罩"
    r"|散热片|散热板|散热器|压板|压盖|连接板|连接座|侧板|安装板|安装座|固定板|固定底板|固定座|固定架|支架)"
)
_EN_STRUCTURAL_MOTOR_RE = re.compile(
    r"(?<![a-z])(?:motor|servo|actuator)\b[^/\n]{0,20}\b"
    r"(?:housing|cover|shell|plate|baseplate|cap|holder|mount|bracket|adapter|casing|shroud|heatsink|clamp)s?(?![a-z])"
)

_ACTUATOR_CODE_PATTERNS: tuple[re.Pattern[str], ...] = (
    re.compile(r"(?<![a-z0-9])rs[-_ ]?0[0-6](?![a-z0-9])", re.IGNORECASE),
    re.compile(r"(?<![a-z0-9])robstride(?:[-_ ]*\d{1,3})?(?![a-z0-9])", re.IGNORECASE),
    re.compile(r"(?<![a-z0-9])el[-_ ]?05(?![a-z0-9])", re.IGNORECASE),
    re.compile(r"(?<![a-z0-9])ak[-_ ]?\d{2,3}(?:[-_ ]\d{1,3})?(?![a-z0-9])", re.IGNORECASE),
    re.compile(r"(?<![a-z0-9])rmd[-_ ]?x\d{1,2}(?:[-_ ]?(?:p|pro|v\d+))?(?![a-z0-9])", re.IGNORECASE),
    re.compile(r"(?<![a-z0-9])ht[-_ ]?\d{4}(?![0-9])", re.IGNORECASE),
    re.compile(r"(?<![a-z0-9])gm[-_ ]?\d{4}(?![0-9])", re.IGNORECASE),
    re.compile(r"(?<![a-z0-9])m(?:2006|3508)(?![0-9])", re.IGNORECASE),
    re.compile(r"(?<![a-z0-9])go[-_ ]?m\d{3,5}(?:[-_ ]\d+)?(?![a-z0-9])", re.IGNORECASE),
    re.compile(r"(?<![a-z0-9])(?:dm[-_ ]?)?j\d{4,5}[a-z]?(?![0-9])", re.IGNORECASE),
    re.compile(r"(?<![a-z0-9])sts?[-_ ]?32\d{2}(?![0-9])", re.IGNORECASE),
    re.compile(r"(?<![a-z0-9])x[lm][-_ ]?\d{3}(?![0-9])", re.IGNORECASE),
    re.compile(r"(?<![a-z0-9])cybergear(?![a-z0-9])", re.IGNORECASE),
)
_RS_SHORTHAND_RE = re.compile(r"(?<![a-z0-9])rs[-_ ]?(0[0-6])(?![a-z0-9])")

_LINKAGE_WORDS = ("连杆", "拉杆", "摇臂", "四连杆", "五连杆", "并联杆")
_LINKAGE_EN_RE = re.compile(r"(?<![a-z])(linkage|coupler|four[-_ ]?bar|rocker)s?(?![a-z])")
_ALWAYS_AUX_ROLLER_WORDS = ("拨盘", "拨弹", "摩擦轮", "从动轮", "从动", "小滚子", "滚子", "惰轮", "张紧轮", "导向轮")
_ALWAYS_AUX_ROLLER_EN_RE = re.compile(r"(?<![a-z])(feeder|dial|friction|roller|idler)s?(?![a-z])")
_GEAR_PULLEY_WORDS = ("皮带轮", "同步轮", "齿轮")
_GEAR_PULLEY_EN_RE = re.compile(r"(?<![a-z])(pulley|gear)s?(?![a-z])")
_WHEEL_EXCLUDE_WORDS = ("轮廓", "涡轮", "蜗轮", "行星", "凸轮", "叶轮", "交叉滚子", "滚针", "舵盘")
_WHEEL_EN_RE = re.compile(r"(?<![a-z])wheels?(?![a-z])")
_SEMANTIC_ROLE_WORDS = ("云台", "偏航", "俯仰", "折叠", "腕", "臂", "夹爪", "转台", "升降")
_SEMANTIC_ROLE_EN_RE = re.compile(r"(?<![a-z])(yaw|pitch|fold|wrist|arm|gripper|turret|lift)(?![a-z])")
_JOINT_INDEX_RE = re.compile(r"(?<![a-z0-9])(?:j|joint[-_ ]?)([1-9])(?![a-z0-9])", re.IGNORECASE)
_JOINT_TOKEN_EN_RE = re.compile(r"(?<![a-z])(joint|shaft|spindle|hinge|pivot)(?:[-_ ]?\d+)?(?![a-z])", re.IGNORECASE)
_CN_SHAFT_RE = re.compile(r"轴(?!承)")
_LEFT_RE = re.compile(r"(左|(?<![a-z])(left|fl|lf|rl|lr)(?![a-z]))")
_RIGHT_RE = re.compile(r"(右|(?<![a-z])(right|fr|rf|rr)(?![a-z]))")


@dataclass(frozen=True)
class MotorHint:
    part_name: str
    paths: tuple[tuple[str, ...], ...]
    kind: str                           # "exact" | "variant_warning"
    matched_motor: str | None
    related_builtins: tuple[str, ...]
    reason: str

    @property
    def count(self) -> int:
        return len(self.paths)


@dataclass(frozen=True)
class _MotorSpec:
    key: str
    vendor: str
    core: str
    core_prefix: str
    core_digits: str
    suffix: str
    voltage_mv: int | None


def is_unnamed_part(name: str) -> bool:
    return _UNNAMED_RE.fullmatch(name) is not None


def is_motor_housing_or_bracket(part_name: str) -> bool:
    """判断零件名是否属于电机外壳、端盖、固定底板、安装座或电调板等非电机本体结构件。"""
    low = normalize(part_name).lower()
    if any(b in low for b in _NON_MOTOR_BRACKET_WORDS):
        return True
    if _CN_STRUCTURAL_MOTOR_RE.search(low) is not None:
        return True
    return _EN_STRUCTURAL_MOTOR_RE.search(re.sub(r"[-_]+", " ", low)) is not None


def detect_actuator_code(part_name: str) -> str | None:
    """识别工业准直驱关节模组或总线舵机的标准型号代号（结构外壳/底板除外）。"""
    norm_name = normalize(part_name)
    if is_motor_housing_or_bracket(norm_name):
        return None
    for pat in _ACTUATOR_CODE_PATTERNS:
        m = pat.search(norm_name)
        if m is not None:
            return m.group(0)
    return None


def is_actuator_code(part_name: str) -> bool:
    """判断零件名是否命中关节模组或舵机型号代号（且非电机外壳/支架）。"""
    return detect_actuator_code(part_name) is not None


def has_linkage_word(text: str) -> bool:
    low = text.lower()
    return any(w in low for w in _LINKAGE_WORDS) or _LINKAGE_EN_RE.search(low) is not None


def is_always_aux_roller(text: str) -> bool:
    low = text.lower()
    if "轴承" in low or "bearing" in low or "交叉滚子" in low or "crossed roller" in low:
        return False
    return any(w in low for w in _ALWAYS_AUX_ROLLER_WORDS) or _ALWAYS_AUX_ROLLER_EN_RE.search(low) is not None


def is_gear_or_pulley(text: str) -> bool:
    low = text.lower()
    if "gearbox" in low or "cybergear" in low:
        return False
    return any(w in low for w in _GEAR_PULLEY_WORDS) or _GEAR_PULLEY_EN_RE.search(low) is not None


def is_drive_wheel(text: str) -> bool:
    low = text.lower()
    if is_always_aux_roller(low) or is_gear_or_pulley(low) or has_linkage_word(low):
        return False
    if any(w in low for w in _WHEEL_EXCLUDE_WORDS):
        return False
    return "轮" in low or _WHEEL_EN_RE.search(low) is not None


def has_semantic_role(text: str) -> bool:
    low = text.lower()
    return any(w in low for w in _SEMANTIC_ROLE_WORDS) or _SEMANTIC_ROLE_EN_RE.search(low) is not None


def joint_index_tokens(text: str) -> set[int]:
    return {int(m.group(1)) for m in _JOINT_INDEX_RE.finditer(text)}


def has_joint_dof_token(text: str) -> bool:
    if is_motor_housing_or_bracket(text):
        return False
    if _JOINT_INDEX_RE.search(text) is not None or _JOINT_TOKEN_EN_RE.search(text) is not None:
        return True
    return "关节" in text or _CN_SHAFT_RE.search(text) is not None


def is_interface_shaft_name(comp_name: str) -> bool:
    if is_motor_housing_or_bracket(comp_name):
        return False
    if has_linkage_word(comp_name) or is_always_aux_roller(comp_name) or is_drive_wheel(comp_name):
        return False
    if _JOINT_INDEX_RE.search(comp_name) is not None and (
        _CN_SHAFT_RE.search(comp_name) is not None or _JOINT_TOKEN_EN_RE.search(comp_name) is not None
    ):
        return True
    if re.search(r"(?<![a-z])shaft(?![a-z])", comp_name, re.IGNORECASE) is not None:
        return True
    return any(w in comp_name for w in ("轴头", "俯仰轴", "偏航轴", "回转轴", "输出轴", "主轴", "转轴", "关节轴"))


def side_polarity(text: str) -> int:
    """左 = -1，右 = +1，未标或同时出现 = 0。"""
    low = text.lower()
    has_l = _LEFT_RE.search(low) is not None
    has_r = _RIGHT_RE.search(low) is not None
    if has_l and not has_r:
        return -1
    if has_r and not has_l:
        return 1
    return 0


def _fmt_mv(mv: int) -> str:
    if mv % 1000 == 0:
        return f"{mv // 1000}V"
    return f"{mv / 1000:.2f}".rstrip("0").rstrip(".") + "V"


def _parse_voltage_token(tok: str) -> int | None:
    m = _VOLTAGE_KEY_RE.fullmatch(tok)
    if m is None:
        return None
    whole, frac = int(m.group(1)), m.group(2)
    mv = whole * 1000 + (0 if not frac else round(int(frac) / (10 ** len(frac)) * 1000))
    return mv if 3000 <= mv <= 120000 else None


def _parse_motor_key(key: str) -> _MotorSpec:
    tokens = [t for t in key.lower().split("_") if t]
    if not tokens:
        return _MotorSpec(key, "", key.lower(), "", "", "", None)
    voltage_mv = _parse_voltage_token(tokens[-1]) if len(tokens) >= 2 else None
    rest = tokens[:-1] if voltage_mv is not None else tokens
    d_idx = next((idx for idx, t in enumerate(rest) if any(ch.isdigit() for ch in t)), None)
    if d_idx is None:
        if len(rest) >= 2 and len(rest[-1]) >= 5 and rest[-1] not in _GENERIC_MOTOR_TAILS:
            return _MotorSpec(key, "_".join(rest[:-1]), rest[-1], "", "", "", voltage_mv)
        return _MotorSpec(key, "", "_".join(rest), "", "", "", voltage_mv)
    tok = rest[d_idx]
    if tok.isdigit() and len(tok) <= 3 and d_idx >= 1:
        return _MotorSpec(key, "_".join(rest[:d_idx - 1]), rest[d_idx - 1], "", "", "_".join(rest[d_idx:]), voltage_mv)
    vendor = "_".join(rest[:d_idx])
    after = rest[d_idx + 1:]
    if not after:
        m_cs = _ALNUM_CORE_SUFFIX_RE.fullmatch(tok)
        if m_cs is not None:
            cp, cd, sfx = m_cs.group(1), m_cs.group(2), m_cs.group(3)
            return _MotorSpec(key, vendor, cp + cd, cp, cd, sfx, voltage_mv)
    m_c = _ALNUM_CORE_RE.fullmatch(tok)
    if m_c is not None:
        cp, cd = m_c.group(1), m_c.group(2)
        if len(cp) == 1 and len(cd) <= 2 and d_idx >= 1:
            series = f"{rest[d_idx - 1]}_{cp}"
            return _MotorSpec(key, "_".join(rest[:d_idx - 1]), f"{series}{cd}", series, cd, "_".join(after), voltage_mv)
        return _MotorSpec(key, vendor, tok, cp, cd, "_".join(after), voltage_mv)
    return _MotorSpec(key, vendor, tok, "", tok if tok.isdigit() else "", "_".join(after), voltage_mv)


def _extract_part_voltages_mv(text: str) -> list[int]:
    found: list[int] = []
    spans: list[tuple[int, int]] = []
    for m in _PART_V_MID_RE.finditer(text):
        whole, frac = int(m.group(1)), m.group(2)
        mv = whole * 1000 + round(int(frac) / (10 ** len(frac)) * 1000)
        if 3000 <= mv <= 120000:
            spans.append(m.span())
            if mv not in found:
                found.append(mv)
    for m in _PART_V_END_RE.finditer(text):
        if any(not (m.end() <= s or m.start() >= e) for s, e in spans):
            continue
        mv = round(float(m.group(1)) * 1000)
        if 3000 <= mv <= 120000 and mv not in found:
            found.append(mv)
    return found


def _index_motors(motors: Mapping[str, MotorEntry]) -> tuple[dict[str, list[_MotorSpec]], set[str]]:
    families: dict[str, list[_MotorSpec]] = {}
    for key in sorted(motors):
        spec = _parse_motor_key(motors[key].name)
        families.setdefault(spec.core, []).append(spec)
    return families, set(families)


def _normalize_num_suffix(raw_num: str, family_specs: list[_MotorSpec]) -> str:
    val = int(raw_num)
    for s in family_specs:
        if s.suffix.isdigit() and int(s.suffix) == val:
            return s.suffix
    return raw_num


def _detect_family_in_part(part_name: str, family_specs: list[_MotorSpec], all_cores: set[str]) -> tuple[int, str] | None:
    """若 part_name 命中该电机系列，返回 (匹配特异度分数, 观察到的后缀)；未命中返回 None。"""
    norm_name = normalize(part_name)
    if is_motor_housing_or_bracket(norm_name):
        return None
    low = norm_name.lower()
    rep = family_specs[0]
    vendors = sorted({s.vendor for s in family_specs if s.vendor}, key=len, reverse=True)
    has_alnum_sub = any(re.fullmatch(r"[a-z]\d{2,4}", s.suffix) is not None for s in family_specs)
    has_num_sub = any(s.suffix.isdigit() for s in family_specs)

    if rep.core_prefix and rep.core_digits:
        if rep.core_prefix == "sts" and ("st" + rep.core_digits) not in all_cores:
            pref_pat = r"(?:sts|st)"
        elif "_" in rep.core_prefix:
            pref_pat = r"[-_ ]?".join(re.escape(seg) for seg in rep.core_prefix.split("_") if seg)
        else:
            pref_pat = re.escape(rep.core_prefix)
        v_alt = "|".join(re.escape(v) for v in vendors)
        left_guard = rf"(?:(?<![a-z0-9])|(?<![a-z0-9])(?:{v_alt})[-_ ]*)" if v_alt else r"(?<![a-z0-9])"
        base_pat = rf"{left_guard}{pref_pat}[-_ ]?{re.escape(rep.core_digits)}"
        if has_alnum_sub:
            m = re.search(base_pat + r"(?![0-9])(?:[-_ ]*([a-z]\d{2,4})(?![a-z0-9]))?", low)
            if m is not None:
                return (len(rep.core) + 10, (m.group(1) or "").lower())
        elif has_num_sub:
            m = re.search(base_pat + r"(?![0-9])(?:[-_ ]+(\d{1,3})(?![a-z0-9.]))?", low)
            if m is not None:
                raw_s = m.group(1)
                return (len(rep.core) + 10, _normalize_num_suffix(raw_s, family_specs) if raw_s else "")
        else:
            m = re.search(base_pat + r"(?![0-9])(?:([a-uw-z])(?![a-z0-9]))?(?![a-z]{2})", low)
            if m is not None:
                return (len(rep.core) + 10, (m.group(1) or "").lower())

        if len(rep.core_digits) >= 4 and not has_alnum_sub and not has_num_sub:
            has_vendor = any(
                re.search(rf"(?<![a-z0-9]){re.escape(v)}(?:[-_ ]*(?={re.escape(rep.core_digits)})|(?![a-z0-9]))", low) is not None
                for v in vendors
            )
            has_motor_kw = any(w in low for w in _MOTOR_CONTEXT_WORDS)
            is_bearing_code = re.fullmatch(r"[67]\d{3}", rep.core_digits) is not None
            has_bearing_kw = any(w in low for w in _BEARING_CONTEXT_WORDS) or _BEARING_ZZ_RE.search(low) is not None
            if has_vendor or (has_motor_kw and not (is_bearing_code and has_bearing_kw)):
                d_left = rf"(?:(?<![a-z0-9])|(?<![a-z0-9])(?:{v_alt})[-_ ]*)" if v_alt else r"(?<![a-z0-9])"
                m2 = re.search(rf"{d_left}{re.escape(rep.core_digits)}(?![0-9])(?:([a-uw-z])(?![a-z0-9]))?(?![a-z]{{2}})", low)
                if m2 is not None:
                    return (len(rep.core_digits) + (5 if has_vendor else 1), (m2.group(1) or "").lower())
        return None

    core_pat = r"[-_ ]+".join(re.escape(seg) for seg in rep.core.split("_") if seg)
    if not core_pat:
        return None
    if has_num_sub:
        m = re.search(rf"(?<![a-z0-9]){core_pat}[-_ ]*(\d{{1,3}})(?![a-z0-9])", low)
        if m is not None:
            return (len(rep.core) + 10, _normalize_num_suffix(m.group(1), family_specs))
        if rep.core == "robstride":
            m_rs = _RS_SHORTHAND_RE.search(low)
            if m_rs is not None:
                return (12, _normalize_num_suffix(m_rs.group(1), family_specs))
        return None
    m = re.search(rf"(?<![a-z0-9]){core_pat}(?:([a-uw-z])(?![a-z0-9]))?(?![a-z0-9])", low)
    if m is not None:
        return (len(rep.core) + 8, (m.group(1) or "").lower())
    return None


def _evaluate_motor_match(
    part_name: str,
    paths: tuple[tuple[str, ...], ...],
    families: dict[str, list[_MotorSpec]],
    all_cores: set[str],
) -> MotorHint | None:
    best: tuple[int, str, list[_MotorSpec], str] | None = None
    for core, specs in families.items():
        hit = _detect_family_in_part(part_name, specs, all_cores)
        if hit is not None and (best is None or hit[0] > best[0]):
            best = (hit[0], core, specs, hit[1])
    if best is None:
        return None

    _, _, family_specs, obs_suffix = best
    all_keys = tuple(sorted(s.key for s in family_specs))
    same_variant = [s for s in family_specs if s.suffix == obs_suffix]
    if not same_variant:
        if obs_suffix:
            reason = f"同系列但后缀（{obs_suffix.upper()}）或版本与内置 {'、'.join(all_keys)} 不同，请核对规格书或留 # TODO，勿直接套用"
        else:
            reason = f"同系列但未标具体子型号后缀，与内置 {'、'.join(all_keys)} 不同，请核对规格书或留 # TODO，勿直接套用"
        return MotorHint(part_name, paths, "variant_warning", None, all_keys, reason)

    part_vs = _extract_part_voltages_mv(part_name)
    same_keys = tuple(sorted(s.key for s in same_variant))
    if part_vs:
        v_matched = [s for s in same_variant if s.voltage_mv in part_vs]
        if len(v_matched) == 1:
            chosen = v_matched[0].key
            return MotorHint(part_name, paths, "exact", chosen, all_keys, f"精确匹配内置电机 {chosen}")
        if len(same_variant) == 1 and same_variant[0].voltage_mv is None:
            chosen = same_variant[0].key
            return MotorHint(part_name, paths, "exact", chosen, all_keys, f"匹配内置电机 {chosen}")
        v_label = "/".join(_fmt_mv(v) for v in part_vs)
        reason = f"同型号但标称电压（{v_label}）与内置 {'、'.join(same_keys)} 不同，请核对规格书或留 # TODO，勿直接套用"
        return MotorHint(part_name, paths, "variant_warning", None, same_keys, reason)

    if len(same_variant) == 1:
        chosen = same_variant[0].key
        return MotorHint(part_name, paths, "exact", chosen, all_keys, f"匹配内置电机 {chosen}")

    reason = f"内置库含多种电压版本（{'、'.join(same_keys)}），零件名未标电压，请确认电压后再填"
    return MotorHint(part_name, paths, "variant_warning", None, same_keys, reason)


def match_part_motor(
    part_name: str,
    motors: Mapping[str, MotorEntry],
    paths: tuple[tuple[str, ...], ...] = (),
) -> MotorHint | None:
    """对单个零件名与电机库做型号、后缀、电压比对（电机外壳/底板直接返回 None）。"""
    if not motors:
        return None
    families, all_cores = _index_motors(motors)
    return _evaluate_motor_match(part_name, paths, families, all_cores)


def match_motors_detailed(structure: Any, motors: Mapping[str, MotorEntry]) -> tuple[list[MotorHint], dict[int, MotorHint]]:
    """扫描可见实例并与电机库比对，返回 (按组件名去重的提示列表, 实例编号->提示映射)。"""
    if not motors:
        return [], {}
    families, all_cores = _index_motors(motors)
    by_name: dict[str, list[int]] = {}
    for i in range(1, len(structure.instances)):
        if structure.instances[i].effective_visible:
            by_name.setdefault(structure.comp_name(i), []).append(i)
    cand_hints: dict[str, tuple[MotorHint, list[int]]] = {}
    raw_matched_ids: set[int] = set()
    for comp_name, inst_ids in by_name.items():
        paths = tuple(structure.instances[i].path for i in inst_ids)
        hint = _evaluate_motor_match(comp_name, paths, families, all_cores)
        if hint is not None:
            cand_hints[comp_name] = (hint, inst_ids)
            raw_matched_ids.update(inst_ids)

    hints: list[MotorHint] = []
    by_inst: dict[int, MotorHint] = {}
    for comp_name, (hint, inst_ids) in cand_hints.items():
        kept_ids = [
            i for i in inst_ids
            if structure.component_of(i).bodies
            or not any(
                d in raw_matched_ids or is_actuator_code(structure.comp_name(d))
                for d in structure.descendants(i, include_self=False)
                if structure.instances[d].effective_visible
            )
        ]
        if not kept_ids:
            continue
        final_hint = hint if len(kept_ids) == len(inst_ids) else MotorHint(
            hint.part_name, tuple(structure.instances[i].path for i in kept_ids),
            hint.kind, hint.matched_motor, hint.related_builtins, hint.reason,
        )
        hints.append(final_hint)
        for i in kept_ids:
            by_inst[i] = final_hint
    return hints, by_inst


def match_motor_hints(structure: Any, motors: Mapping[str, MotorEntry]) -> list[MotorHint]:
    """扫描可见零件并与电机库条目做型号、后缀与电压比对，返回精确匹配和同系列近似变体提示。"""
    hints, _ = match_motors_detailed(structure, motors)
    return hints


def match_motors(structure: Any, motors: Mapping[str, MotorEntry]) -> list[MotorHint]:
    """match_motor_hints 的兼容入口。"""
    return match_motor_hints(structure, motors)


def format_motor_hint_line(hint: MotorHint) -> str:
    p0 = " > ".join(hint.paths[0])
    loc = p0 if len(hint.paths) == 1 else f"{hint.part_name} ×{len(hint.paths)}（例：{p0}）"
    if hint.kind == "exact":
        return f'- {loc}：精确匹配 `motor = "{hint.matched_motor}"`（{hint.reason}）'
    related = "、".join(f"`{m}`" for m in hint.related_builtins)
    return f"- ⚠️ {loc}：{hint.reason}（同系列内置条目：{related}）"

"""STEP 导入智能材料与密度推断：零件名关键词材质识别、默认/XCAF 材料统计与 [[mass]] 草稿块渲染。纯标准库。"""
from __future__ import annotations

import json, math, re
from collections.abc import Sequence
from dataclasses import dataclass

from .names import normalize, split_instance
from .structure import Body, Structure

__all__ = [
    "FAMILY_SPECS", "MaterialHint", "infer_part_materials", "is_step_default_body",
    "is_xcaf_material_body", "match_material_keyword", "render_mass_toml_lines", "summarize_step_materials",
]

_GENERIC_BODY_RE = re.compile(r"^(?:实体|Body|Solid|零部件|Component)\s*\d*$", re.IGNORECASE)
_ABS_TOKEN_RE = re.compile(r"(?<![A-Za-z0-9])abs(?![A-Za-z0-9])", re.IGNORECASE)
_ABS_EXCLUDE_RE = re.compile(
    r"(?:编码器|绝对值|磁编|光编|位置|角度|传感器)"
    r"|(?<![A-Za-z0-9])(?:enc(?:oder)?|mag(?:netic)?|pos(?:ition)?|ang(?:le)?|sens(?:or)?"
    r"|multiturn|singleturn|turn|hall|resolver|val(?:ue)?)(?![A-Za-z0-9])",
    re.IGNORECASE,
)
_CF_STRUCT = (
    r"(?:plate|board|panel|sheet|tube|pipe|rod|bar|beam|arm|frame|chassis"
    r"|bracket|mount|holder|link|leg|deck|cover|guard|rib|spar|strut|wing)s?"
)
_CF_PAIRED_RE = re.compile(
    r"(?<![A-Za-z0-9])(?:cf[-_ ]+" + _CF_STRUCT + r"(?![A-Za-z0-9])|" + _CF_STRUCT + r"[-_ ]+cf(?![A-Za-z0-9])"
    r"|cf[-_ ]*(?:板|管|臂|架|杆|件|片|梁|棒)|(?:板|管|臂|架|杆|件|片|梁|棒)[-_ ]*cf(?![A-Za-z0-9]))",
    re.IGNORECASE,
)

# (family_key, 中文材料名, 典型密度 g/cm³, 中文子串元组, 严格边界 ASCII/牌号正则)
FAMILY_SPECS: tuple[tuple[str, str, float, tuple[str, ...], re.Pattern[str]], ...] = (
    ("aluminum", "铝合金", 2.70, ("铝合金", "铝型材", "铝板", "铝件", "铝块", "铝管", "铝座", "铝架", "硬铝", "航空铝"),
     re.compile(r"(?<![A-Za-z0-9])(?:(?:al[-_]?)?(?:6061|7075|5052|2a12)(?:[-_]?t\d{1,3})?"
                r"|al[-_]?(?:5083|6063)(?:[-_]?t\d{1,3})?|aluminum|aluminium)(?![A-Za-z0-9])", re.IGNORECASE)),
    ("steel", "钢 / 不锈钢", 7.85, ("304不锈钢", "316不锈钢", "不锈钢", "45号钢", "45#钢", "45钢", "弹簧钢", "轴承钢", "合金钢", "碳钢"),
     re.compile(r"(?<![A-Za-z0-9.#-])45#(?![0-9])|(?<![A-Za-z0-9])(?:sus[-_]?(?:304|316)|ss[-_]?(?:304|316)|(?:304|316)[-_]?ss"
                r"|q235[ab]?|s45c|40cr|gcr15|65mn|stainless|steel)(?![A-Za-z0-9])", re.IGNORECASE)),
    ("titanium", "钛合金", 4.43, ("钛合金", "钛板", "钛管", "钛件", "钛轴"),
     re.compile(r"(?<![A-Za-z0-9])(?:tc4|ti[-_]?6al[-_]?4v|titanium)(?![A-Za-z0-9])", re.IGNORECASE)),
    ("copper", "铜 / 黄铜", 8.50, ("黄铜", "紫铜", "青铜", "铜套", "铜柱", "铜螺柱", "铜垫", "铜板", "铜管"),
     re.compile(r"(?<![A-Za-z0-9])(?:h59|h62|brass|copper)(?![A-Za-z0-9])", re.IGNORECASE)),
    ("plastic", "工程塑料 / 3D 打印", 1.20, ("尼龙", "赛钢", "聚甲醛", "打印版", "打印件", "光敏树脂", "树脂"),
     re.compile(r"(?<![A-Za-z0-9])(?:pla(?:[-_]?cf|[-_]?plus|\+)?|petg(?:[-_]?cf)?|pa12(?:[-_]?cf)?|pa66(?:[-_]?cf)?"
                r"|pom|delrin|nylon|peek|3d[-_ ]?打印|3d[-_ ]?print(?:ed)?)(?![A-Za-z0-9])", re.IGNORECASE)),
    ("carbon_fiber", "碳纤维", 1.60, ("碳纤维", "碳纤", "碳板", "碳管", "碳棒", "碳片"),
     re.compile(r"(?<![A-Za-z0-9])(?:carbon[-_ ]?fib(?:er|re)|cfrp)(?![A-Za-z0-9])", re.IGNORECASE)),
)
_FAMILY_ORDER = {spec[0]: idx for idx, spec in enumerate(FAMILY_SPECS)}


@dataclass(frozen=True)
class MaterialHint:
    instance: int
    path: tuple[str, ...]
    body: int | None
    body_name: str | None
    family: str
    label: str
    density_g_cm3: float
    keyword: str


def _split_camel(s: str) -> str:
    s = re.sub(r"([a-z])([A-Z])", r"\1 \2", s)
    s = re.sub(r"([A-Z]+)(?=[A-Z][a-z]{2,})", r"\1 ", s)
    return re.sub(r"(\d)(?=[A-Z][a-z]{2,})", r"\1 ", s)


def is_step_default_body(body: Body, struct: Structure | None = None) -> bool:
    """实体仍处于 STEP 占位默认材料（1.0 g/cm³ / 'STEP 默认...'）时返回 True；已有 Fusion 或 XCAF 材料则返回 False。"""
    ph = body.phys
    if ph is None or not ph.solid or ph.volume_mm3 <= 0.0 or not math.isfinite(ph.density_g_cm3):
        return False
    if abs(ph.density_g_cm3 - 1.0) > 1e-4:
        return False
    mat = (ph.material or "").strip()
    if mat.startswith("STEP 默认"):
        return True
    return not mat and ((struct.document.default_material or "").strip() if struct is not None else "").startswith("STEP 默认")


def is_xcaf_material_body(body: Body, struct: Structure | None = None) -> bool:
    """STEP 文档中携带了真实内嵌 XCAF 密度/材质（非占位默认 1.0 g/cm³）的实体返回 True。"""
    ph = body.phys
    if ph is None or not ph.solid or ph.volume_mm3 <= 0.0 or is_step_default_body(body, struct):
        return False
    if struct is None:
        return True
    return (struct.document.data_id or "").startswith("step:") or (struct.document.default_material or "").strip().startswith("STEP 默认")


def match_material_keyword(raw_name: str) -> tuple[str, str, float, str] | None:
    """从零件/组件/实体名识别材料族，返回 (family, 中文名, density_g_cm3, 命中词) 或 None。"""
    norm = normalize(raw_name)
    if not norm:
        return None
    low, variants = norm.lower(), (norm, _split_camel(norm))
    for family, label, dens, cn_words, token_rx in FAMILY_SPECS:
        for w in cn_words:
            if w in low:
                return (family, label, dens, w)
        for cand in variants:
            if (m := token_rx.search(cand)) is not None:
                return (family, label, dens, m.group(0).strip())
        if family == "plastic":
            if any(_ABS_TOKEN_RE.search(c) is not None for c in variants) and not any(_ABS_EXCLUDE_RE.search(c) for c in variants):
                return (family, label, dens, "ABS")
        elif family == "carbon_fiber":
            for cand in variants:
                if (m_cf := _CF_PAIRED_RE.search(cand)) is not None:
                    return (family, label, dens, m_cf.group(0).strip())
            if low == "cf":
                return (family, label, dens, norm)
    return None


def infer_part_materials(struct: Structure) -> list[MaterialHint]:
    """扫描结构中仍为 STEP 默认材料（1.0 g/cm³）的可见实体实例，按高置信关键词推断材质建议。"""
    out: list[MaterialHint] = []
    for inst in struct.instances[1:]:
        if not inst.effective_visible:
            continue
        comp = struct.component_of(inst.id)
        vis_bodies = [b for b in comp.bodies if b.visible and b.phys is not None and b.phys.solid and b.phys.volume_mm3 > 0.0]
        default_bodies = [b for b in vis_bodies if is_step_default_body(b, struct)]
        if not default_bodies:
            continue
        comp_nm, inst_base = normalize(comp.name), split_instance(normalize(inst.name))[0]
        part_hit = match_material_keyword(comp_nm) or (match_material_keyword(inst_base) if inst_base != comp_nm else None)
        if len(vis_bodies) == 1:
            bnm = normalize(default_bodies[0].name)
            hit = part_hit or (None if _GENERIC_BODY_RE.fullmatch(bnm) else match_material_keyword(bnm))
            if hit is not None:
                out.append(MaterialHint(inst.id, inst.path, None, None, hit[0], hit[1], hit[2], hit[3]))
            continue
        body_hits = [(b, bh) for b in default_bodies
                     if (bh := ((None if _GENERIC_BODY_RE.fullmatch(bnm := normalize(b.name)) else match_material_keyword(bnm)) or part_hit)) is not None]
        if not body_hits:
            continue
        if len(default_bodies) == len(vis_bodies) == len(body_hits) and len({bh[0] for _b, bh in body_hits}) == 1:
            bh0 = body_hits[0][1]
            out.append(MaterialHint(inst.id, inst.path, None, None, bh0[0], bh0[1], bh0[2], bh0[3]))
        else:
            for b, bh in body_hits:
                out.append(MaterialHint(inst.id, inst.path, b.index, normalize(b.name), bh[0], bh[1], bh[2], bh[3]))
    return out


def render_mass_toml_lines(entries: Sequence[tuple[MaterialHint, str]]) -> list[str]:
    """把已消歧的 [(MaterialHint, pattern_toml), ...] 按材料族归并渲染为合法的 [[mass]] TOML 行。"""
    if not entries:
        return []
    grouped: dict[str, tuple[str, float, list[str], list[str]]] = {}
    for hint, pat_toml in entries:
        bucket = grouped.setdefault(hint.family, (hint.label, hint.density_g_cm3, [], []))
        if pat_toml not in bucket[2]:
            bucket[2].append(pat_toml)
        if (sample := f"{' > '.join(hint.path)}[{hint.keyword}]") not in bucket[3]:
            bucket[3].append(sample)
    lines: list[str] = ["", "# ── 由零件名自动推断的材料密度（仅作用于无 STEP 内嵌密度的零件）──"]
    for fam in sorted(grouped, key=lambda k: _FAMILY_ORDER.get(k, 99)):
        label, dens, pats, samples = grouped[fam]
        shown = "、".join(samples[:3]) + (f" 等 {len(samples)} 处" if len(samples) > 3 else "")
        dens_txt = f"{dens:g}" if "." in f"{dens:g}" else f"{dens:.1f}"
        lines.extend([
            f"# TODO: 由零件名推断材料（{label}，{dens:g} g/cm³：{shown}），请核对实际材质或改填称重 mass_g",
            "[[mass]]",
            "parts = [" + ", ".join(pats) + "]",
            f"density_g_cm3 = {dens_txt}",
        ])
    return lines


def summarize_step_materials(struct: Structure, hints: Sequence[MaterialHint] | None = None) -> dict:
    """汇总 STEP 导入实体的内嵌 XCAF 密度数与零件名推断材料数，生成简明中文摘要行。"""
    inferred = list(infer_part_materials(struct) if hints is None else hints)
    solid_bodies = [b for c in struct.components.values() for b in c.bodies if b.phys is not None and b.phys.solid and b.phys.volume_mm3 > 0.0]
    xcaf_cnt = sum(1 for b in solid_bodies if is_xcaf_material_body(b, struct))
    def_cnt = sum(1 for b in solid_bodies if is_step_default_body(b, struct))
    by_family: dict[str, int] = {}
    for h in inferred:
        by_family[h.label] = by_family.get(h.label, 0) + 1
    fam_desc = "、".join(f"{lbl} {cnt} 处" for lbl, cnt in by_family.items())
    if xcaf_cnt > 0 and inferred:
        summary = f"材料：已提取 STEP 内嵌密度 {xcaf_cnt} 个实体；按零件名推断 {len(inferred)} 处材料（{fam_desc}，已写入 step_draft.toml）"
    elif xcaf_cnt > 0:
        tail = f"（其余 {def_cnt} 个实体使用默认 1.0 g/cm³）" if def_cnt > 0 else ""
        summary = f"材料：已提取 STEP 内嵌密度 {xcaf_cnt} 个实体{tail}"
    elif inferred:
        summary = f"材料：STEP 未内嵌密度；已按零件名推断 {len(inferred)} 处材料（{fam_desc}，已写入 step_draft.toml）"
    else:
        summary = f"材料：STEP 未内嵌密度，{len(solid_bodies)} 个实体暂按默认 1.0 g/cm³ 计算（可在配置里写 total_mass_kg 或 [[mass]]）"
    return {
        "xcaf_bodies": xcaf_cnt, "default_bodies": def_cnt, "inferred_parts": len(inferred),
        "by_family": json.loads(json.dumps(by_family, ensure_ascii=False)), "summary": summary,
    }

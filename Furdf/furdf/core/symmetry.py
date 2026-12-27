"""对称肢体自动镜像展开（[[mirror]]）。纯标准库，在 config 解析前对原始 TOML 字典做确定性展开。"""
from __future__ import annotations

import copy
import re
from collections.abc import Sequence

from . import schema, vec
from .diag import Diagnostics
from .kinds.anchors import DESIGN_AXES
from .schema import Key
from .vec import Vec

ACROSS_CHOICES = ("left_right", "front_back")
JOINT_SIGN_CHOICES = ("auto", "mirror")
FOOTPRINT_LINK = "base_footprint"
FOOTPRINT_JOINT = "base_footprint_joint"
EPS = 1e-6

MIRROR_KEYS = (
    Key("across", "str", required=True),
    Key("from", "str"),
    Key("to", "str"),
    Key("pairs", "any"),
    Key("part_replace", "any"),
    Key("plane_origin", "vec3", unit="length"),
    Key("joint_sign", "str", default="auto"),
)


def _clean_zero(v: float) -> float:
    return 0.0 if v == 0.0 else v


def _neg_num(v: int | float) -> int | float:
    if isinstance(v, int) and not isinstance(v, bool):
        return -v
    return _clean_zero(-float(v))


def _auto_joint_name(link_name: str) -> str:
    prefix = link_name[:-5] if link_name.endswith("_link") and len(link_name) > 5 else link_name
    return prefix + "_joint"


def _compile_token_pattern(src: str) -> re.Pattern[str]:
    left = "" if src.startswith("_") else r"(?:^|(?<=_))"
    right = "" if src.endswith("_") else r"(?:$|(?=_))"
    return re.compile(left + re.escape(src) + right)


def _match_and_replace(name: str, pat: re.Pattern[str], dst: str) -> str | None:
    if not pat.search(name):
        return None
    return pat.sub(lambda _: dst, name)


def _map_any(name: str, compiled_pairs: Sequence[tuple[re.Pattern[str], str, str]]) -> str:
    for pat, _, dst in compiled_pairs:
        got = _match_and_replace(name, pat, dst)
        if got is not None:
            return got
    return name


def _apply_part_replace_str(text: str, rules: Sequence[tuple[str, str]]) -> str:
    out = text
    for old_s, new_s in rules:
        out = out.replace(old_s, new_s)
    return out


def _transform_pattern(pat: object, rules: Sequence[tuple[str, str]]) -> object:
    if not rules:
        return copy.deepcopy(pat)
    if isinstance(pat, str):
        return _apply_part_replace_str(pat, rules)
    if isinstance(pat, dict):
        out = copy.deepcopy(pat)
        for k in ("name", "instance", "body"):
            if isinstance(out.get(k), str):
                out[k] = _apply_part_replace_str(out[k], rules)
        if isinstance(out.get("path"), list):
            out["path"] = [_apply_part_replace_str(s, rules) if isinstance(s, str) else s for s in out["path"]]
        return out
    return copy.deepcopy(pat)


def _build_word_tables(front: Vec, up: Vec) -> tuple[dict[str, Vec], dict[str, Vec]]:
    left = vec.norm(vec.cross(up, front))
    semantic = {
        "up": up,
        "down": vec.mul(up, -1.0),
        "front": front,
        "back": vec.mul(front, -1.0),
        "left": left,
        "right": vec.mul(left, -1.0),
    }
    return semantic, dict(DESIGN_AXES)


def _vec_to_word(target: Vec, table: dict[str, Vec]) -> str | None:
    u = vec.norm(target)
    for word, wv in table.items():
        if vec.dot(u, wv) > 1.0 - 1e-6:
            return word
    return None


def _reflect_vec_polar(v: Vec, n: Vec) -> Vec:
    d = 2.0 * vec.dot(v, n)
    return (_clean_zero(v[0] - d * n[0]), _clean_zero(v[1] - d * n[1]), _clean_zero(v[2] - d * n[2]))


def _reflect_vec_pseudo(v: Vec, n: Vec) -> Vec:
    p = _reflect_vec_polar(v, n)
    return (_clean_zero(-p[0]), _clean_zero(-p[1]), _clean_zero(-p[2]))


def _reflect_point_mm(p: Vec, p0: Vec, n: Vec) -> Vec:
    d = 2.0 * vec.dot(vec.sub(p, p0), n)
    return (_clean_zero(p[0] - d * n[0]), _clean_zero(p[1] - d * n[1]), _clean_zero(p[2] - d * n[2]))


def _word_vec(word: str, semantic: dict[str, Vec], design: dict[str, Vec]) -> tuple[Vec | None, dict[str, Vec] | None]:
    if word in semantic:
        return semantic[word], semantic
    if word in design:
        return design[word], design
    return None, None


def _reflect_word(word: str, n: Vec, semantic: dict[str, Vec], design: dict[str, Vec], flip: bool = False) -> str:
    v, pool = _word_vec(word, semantic, design)
    if v is None or pool is None:
        return word
    rv = _reflect_vec_pseudo(v, n) if flip else _reflect_vec_polar(v, n)
    mapped = _vec_to_word(rv, pool)
    return mapped if mapped is not None else word


def _reflect_anchor(spec: object, n: Vec, semantic: dict[str, Vec], design: dict[str, Vec],
                    rules: Sequence[tuple[str, str]], p0: Vec) -> object:
    if not isinstance(spec, dict):
        return copy.deepcopy(spec)
    out = copy.deepcopy(spec)
    if "part" in out:
        out["part"] = _transform_pattern(out["part"], rules)
    if isinstance(out.get("parts"), list):
        out["parts"] = [_transform_pattern(p, rules) for p in out["parts"]]
    if isinstance(out.get("facing"), str):
        out["facing"] = _reflect_word(out["facing"], n, semantic, design, flip=False)
    if out.get("feature") == "point":
        for key, scale in (("xyz_mm", 1.0), ("xyz_m", 1000.0)):
            raw = out.get(key)
            if isinstance(raw, list) and len(raw) == 3 and all(schema.is_number(x) for x in raw):
                pt_mm = (float(raw[0]) * scale, float(raw[1]) * scale, float(raw[2]) * scale)
                refl_mm = _reflect_point_mm(pt_mm, p0, n)
                out[key] = [_clean_zero(refl_mm[0] / scale), _clean_zero(refl_mm[1] / scale), _clean_zero(refl_mm[2] / scale)]
    return out


def _reflect_origin(spec: object, n: Vec, semantic: dict[str, Vec], design: dict[str, Vec],
                    rules: Sequence[tuple[str, str]], p0: Vec) -> object:
    if not isinstance(spec, dict):
        return copy.deepcopy(spec)
    if "on_axis_at" in spec and isinstance(spec["on_axis_at"], dict):
        out = copy.deepcopy(spec)
        out["on_axis_at"] = _reflect_anchor(out["on_axis_at"], n, semantic, design, rules, p0)
        return out
    if "of" in spec and isinstance(spec["of"], dict):
        out = copy.deepcopy(spec)
        out["of"] = _reflect_anchor(out["of"], n, semantic, design, rules, p0)
        return out
    return _reflect_anchor(spec, n, semantic, design, rules, p0)


def _reflect_loop_anchor(spec: object, n: Vec, semantic: dict[str, Vec], design: dict[str, Vec],
                         rules: Sequence[tuple[str, str]], p0: Vec) -> object:
    if isinstance(spec, dict) and not any(k in spec for k in ("feature", "on_axis_at", "from")):
        out = copy.deepcopy(spec)
        hit = False
        for key, scale in (("point_mm", 1.0), ("point_m", 1000.0)):
            raw = out.get(key)
            if isinstance(raw, list) and len(raw) == 3 and all(schema.is_number(x) for x in raw):
                pt_mm = (float(raw[0]) * scale, float(raw[1]) * scale, float(raw[2]) * scale)
                refl_mm = _reflect_point_mm(pt_mm, p0, n)
                out[key] = [_clean_zero(refl_mm[0] / scale), _clean_zero(refl_mm[1] / scale), _clean_zero(refl_mm[2] / scale)]
                hit = True
        if hit:
            return out
    return _reflect_origin(spec, n, semantic, design, rules, p0)


def _reflect_direction(spec: object, n: Vec, semantic: dict[str, Vec], design: dict[str, Vec],
                       rules: Sequence[tuple[str, str]], p0: Vec, flip: bool = False) -> object:
    if isinstance(spec, str):
        return _reflect_word(spec, n, semantic, design, flip=flip)
    if not isinstance(spec, dict):
        return copy.deepcopy(spec)
    if "vector" in spec:
        out = copy.deepcopy(spec)
        raw = out["vector"]
        if isinstance(raw, list) and len(raw) == 3 and all(schema.is_number(x) for x in raw):
            v = (float(raw[0]), float(raw[1]), float(raw[2]))
            rv = _reflect_vec_pseudo(v, n) if flip else _reflect_vec_polar(v, n)
            out["vector"] = list(rv)
        return out
    if "feature" in spec:
        orig_facing = spec.get("facing") if isinstance(spec.get("facing"), str) else None
        out = _reflect_anchor(spec, n, semantic, design, rules, p0)
        assert isinstance(out, dict)
        if "direction" in out:
            out["direction"] = _reflect_direction(out["direction"], n, semantic, design, rules, p0, flip=flip)
        elif out.get("sense") in ("outward", "inward") and flip:
            out["sense"] = "inward" if out["sense"] == "outward" else "outward"
        elif flip and out.get("feature") in ("plane", "largest_plane") and orig_facing is not None:
            out["direction"] = _reflect_word(orig_facing, n, semantic, design, flip=True)
        return out
    if "toward" in spec or "away_from" in spec:
        out = copy.deepcopy(spec)
        key = "toward" if "toward" in out else "away_from"
        target = _reflect_anchor(out[key], n, semantic, design, rules, p0)
        if flip:
            other = "away_from" if key == "toward" else "toward"
            out.pop(key)
            out[other] = target
        else:
            out[key] = target
        return out
    if "nearest_own_axis" in spec:
        out = copy.deepcopy(spec)
        if "part" in out:
            out["part"] = _transform_pattern(out["part"], rules)
        out["nearest_own_axis"] = _reflect_direction(out["nearest_own_axis"], n, semantic, design, rules, p0, flip=flip)
        return out
    return copy.deepcopy(spec)


def _mirror_simple_rot_dir(spec: str | dict, n: Vec, semantic: dict[str, Vec], design: dict[str, Vec],
                           joint_sign: str) -> tuple[str | dict, float]:
    if isinstance(spec, str):
        u, _ = _word_vec(spec, semantic, design)
        if u is None:
            return spec, 1.0
        w_sym = _reflect_vec_pseudo(u, n)
        if joint_sign == "mirror":
            return _reflect_word(spec, n, semantic, design, flip=True), 1.0
        # auto: 保持标准机器人正轴词不变，当保住的轴与镜像伪向量相反时翻转关节角符号
        if vec.dot(u, w_sym) >= -EPS:
            return _reflect_word(spec, n, semantic, design, flip=True), 1.0
        return _reflect_word(spec, n, semantic, design, flip=False), -1.0

    out = copy.deepcopy(spec)
    raw = out.get("vector")
    if not (isinstance(raw, list) and len(raw) == 3 and all(schema.is_number(x) for x in raw)):
        return out, 1.0
    v = (float(raw[0]), float(raw[1]), float(raw[2]))
    if vec.length(v) < EPS:
        return out, 1.0
    w_sym = _reflect_vec_pseudo(v, n)
    if joint_sign == "mirror":
        out["vector"] = list(w_sym)
        return out, 1.0
    u_refl = _reflect_vec_polar(v, n)
    if vec.dot(v, w_sym) >= -EPS:
        out["vector"] = list(w_sym)
        return out, 1.0
    out["vector"] = list(u_refl)
    return out, -1.0


def _default_align(v: Vec, semantic: dict[str, Vec]) -> Vec:
    for ref in (semantic["up"], semantic["front"], semantic["left"]):
        d = vec.dot(v, ref)
        if abs(d) >= EPS:
            return vec.mul(v, -1.0) if d < 0.0 else v
    return v


def _mirror_rot_axis(spec: object, n: Vec, semantic: dict[str, Vec], design: dict[str, Vec],
                     joint_sign: str, rules: Sequence[tuple[str, str]], p0: Vec) -> tuple[object, float]:
    if isinstance(spec, str) or (isinstance(spec, dict) and "vector" in spec):
        return _mirror_simple_rot_dir(spec, n, semantic, design, joint_sign)
    if isinstance(spec, dict) and "feature" in spec:
        orig_facing = spec.get("facing") if isinstance(spec.get("facing"), str) else None
        out = _reflect_anchor(spec, n, semantic, design, rules, p0)
        assert isinstance(out, dict)
        if "direction" in out and (isinstance(out["direction"], str) or (isinstance(out["direction"], dict) and "vector" in out["direction"])):
            new_dir, sign = _mirror_simple_rot_dir(out["direction"], n, semantic, design, joint_sign)
            out["direction"] = new_dir
            return out, sign
        if out.get("sense") in ("outward", "inward"):
            if joint_sign == "mirror":
                out["sense"] = "inward" if out["sense"] == "outward" else "outward"
                return out, 1.0
            return out, -1.0
        if out.get("feature") in ("plane", "largest_plane") and orig_facing is not None:
            v_raw, pool = _word_vec(orig_facing, semantic, design)
            if v_raw is not None and pool is not None:
                u_src = _default_align(v_raw, semantic)
                w_sym = _reflect_vec_pseudo(u_src, n)
                if joint_sign == "mirror":
                    mapped = _vec_to_word(w_sym, pool)
                    out["direction"] = mapped if mapped is not None else {"vector": list(w_sym)}
                    return out, 1.0
                v_refl = _reflect_vec_polar(v_raw, n)
                u_dst = _default_align(v_refl, semantic)
                return out, (1.0 if vec.dot(u_dst, w_sym) >= -EPS else -1.0)
        return out, 1.0
    return copy.deepcopy(spec), 1.0


def _mirror_trans_axis(spec: object, n: Vec, semantic: dict[str, Vec], design: dict[str, Vec],
                       rules: Sequence[tuple[str, str]], p0: Vec) -> object:
    out = _reflect_direction(spec, n, semantic, design, rules, p0, flip=False)
    if (isinstance(spec, dict) and isinstance(out, dict)
            and out.get("feature") in ("plane", "largest_plane")
            and "direction" not in out and "sense" not in out
            and isinstance(spec.get("facing"), str)):
        v_raw, pool = _word_vec(spec["facing"], semantic, design)
        if v_raw is not None and pool is not None:
            u_src = _default_align(v_raw, semantic)
            u_refl = _reflect_vec_polar(u_src, n)
            u_dst = _default_align(_reflect_vec_polar(v_raw, n), semantic)
            if vec.dot(u_dst, u_refl) < -EPS:
                mapped = _vec_to_word(u_refl, pool)
                out["direction"] = mapped if mapped is not None else {"vector": list(u_refl)}
    return out


def _reflect_axes(table: dict, n: Vec, semantic: dict[str, Vec], design: dict[str, Vec],
                  rules: Sequence[tuple[str, str]], p0: Vec) -> dict:
    out = copy.deepcopy(table)
    for axis_key, flip in (("x", False), ("y", True), ("z", False)):
        if axis_key in out:
            out[axis_key] = _reflect_direction(out[axis_key], n, semantic, design, rules, p0, flip=flip)
    return out


def _reflect_offset(table: dict, across: str, has_axes: bool) -> dict:
    out = copy.deepcopy(table)
    use_my = has_axes or across == "left_right"
    xyz_signs = (1, -1, 1) if use_my else (-1, 1, 1)
    rpy_signs = (-1, 1, -1) if use_my else (1, -1, -1)
    for key in ("xyz_mm", "xyz_m"):
        raw = out.get(key)
        if isinstance(raw, list) and len(raw) == 3 and all(schema.is_number(x) for x in raw):
            out[key] = [raw[i] if xyz_signs[i] > 0 else _neg_num(raw[i]) for i in range(3)]
    for key in ("rpy_deg", "rpy_rad"):
        raw = out.get(key)
        if isinstance(raw, list) and len(raw) == 3 and all(schema.is_number(x) for x in raw):
            out[key] = [raw[i] if rpy_signs[i] > 0 else _neg_num(raw[i]) for i in range(3)]
    return out


def _negate_limit(limit: dict) -> dict:
    out: dict = {}
    for k, v in limit.items():
        if k.startswith("lower_") and schema.is_number(v):
            out["upper_" + k[6:]] = _neg_num(v)
        elif k.startswith("upper_") and schema.is_number(v):
            out["lower_" + k[6:]] = _neg_num(v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def _parse_pairs(block: dict, where: str, diags: Diagnostics) -> list[tuple[str, str, str]] | None:
    has_pairs = "pairs" in block
    has_from = "from" in block
    has_to = "to" in block
    if has_pairs and (has_from or has_to):
        diags.error("E111", where, "from / to 和 pairs 互斥，不能同时写", "单对镜像写 from 和 to；多对镜像只写 pairs")
        return None
    if not has_pairs and not has_from and not has_to:
        diags.error("E110", where, "缺少命名映射：必须写 from 和 to，或写 pairs")
        return None
    if not has_pairs:
        if not (has_from and has_to):
            missing = "to" if has_from else "from"
            diags.error("E110", f"{where}.{missing}", f"缺少必填的键 {missing}（from 和 to 要成对出现）")
            return None
        src, dst = block["from"], block["to"]
        if not isinstance(src, str) or not isinstance(dst, str):
            return None  # check_keys 已经报过 E111
        ok = True
        if not src:
            diags.error("E111", f"{where}.from", "from 不能为空字符串")
            ok = False
        if not dst:
            diags.error("E111", f"{where}.to", "to 不能为空字符串")
            ok = False
        if ok and src == dst:
            diags.error("E111", where, f"from 和 to 不能相同（都是 {src!r}）")
            return None
        return [(src, dst, where)] if ok else None

    raw_pairs = block["pairs"]
    if not isinstance(raw_pairs, list) or not raw_pairs:
        diags.error("E111", f"{where}.pairs", "pairs 要写成非空的二元字符串列表，例如 [[\"fl_\", \"rl_\"], [\"fr_\", \"rr_\"]]")
        return None
    parsed: list[tuple[str, str, str]] = []
    ok = True
    for i, item in enumerate(raw_pairs):
        pw = f"{where}.pairs[{i}]"
        if not (isinstance(item, list) and len(item) == 2 and all(isinstance(x, str) and bool(x) for x in item)):
            diags.error("E111", pw, "每一对都要写成两个非空字符串的列表 [\"from_\", \"to_\"]")
            ok = False
            continue
        if item[0] == item[1]:
            diags.error("E111", pw, f"镜像前后缀不能相同（都是 {item[0]!r}）")
            ok = False
            continue
        parsed.append((item[0], item[1], pw))
    return parsed if ok else None


def _parse_part_replace(block: dict, where: str, diags: Diagnostics) -> list[tuple[str, str]] | None:
    if "part_replace" not in block:
        return []
    raw = block["part_replace"]
    if not isinstance(raw, list):
        diags.error("E111", f"{where}.part_replace", "part_replace 要写成二元字符串列表，例如 [[\"FL_\", \"FR_\"]]")
        return None
    rules: list[tuple[str, str]] = []
    ok = True
    for i, item in enumerate(raw):
        rw = f"{where}.part_replace[{i}]"
        if not (isinstance(item, list) and len(item) == 2 and isinstance(item[0], str) and isinstance(item[1], str) and bool(item[0])):
            diags.error("E111", rw, "每一项都要写成 [\"原字符串\", \"新字符串\"]，且原字符串不能为空")
            ok = False
            continue
        rules.append((item[0], item[1]))
    return rules if ok else None


def _collect_namespaces(out: dict) -> tuple[dict[str, str], dict[str, str]]:
    link_seen: dict[str, str] = {}
    joint_seen: dict[str, str] = {}
    base = out.get("base")
    if isinstance(base, dict) and base.get("footprint") is True:
        link_seen[FOOTPRINT_LINK.lower()] = FOOTPRINT_LINK
        joint_seen[FOOTPRINT_JOINT.lower()] = FOOTPRINT_JOINT
    mj = out.get("mujoco")
    if isinstance(mj, dict) and mj.get("enabled", True) is not False and mj.get("base") == "planar":
        for jn in schema.PLANAR_JOINTS:
            joint_seen[jn.lower()] = '虚拟平面底盘自动生成的关节（[mujoco] base = "planar"）'
    for sec in ("link", "sensor", "site"):
        items = out.get(sec)
        if not isinstance(items, list):
            continue
        for item in items:
            if isinstance(item, dict) and isinstance(item.get("name"), str) and item["name"]:
                nm = item["name"]
                link_seen.setdefault(nm.lower(), f"{sec}[{nm}]")
                if sec in ("sensor", "site"):
                    jn = _auto_joint_name(nm)
                    joint_seen.setdefault(jn.lower(), f"{sec}[{nm}] 自动生成的关节 {jn}")
    joints = out.get("joint")
    if isinstance(joints, list):
        for item in joints:
            if isinstance(item, dict) and isinstance(item.get("name"), str) and item["name"]:
                nm = item["name"]
                joint_seen.setdefault(nm.lower(), f"joint[{nm}]")
    return link_seen, joint_seen


def _expand_one_block(out: dict, block: dict, where: str, front: Vec, up: Vec,
                      semantic: dict[str, Vec], design: dict[str, Vec], diags: Diagnostics) -> None:
    err_before = len(diags.items)
    schema.check_keys(block, MIRROR_KEYS, where, diags)

    across = block.get("across")
    if isinstance(across, str) and across not in ACROSS_CHOICES:
        diags.error("E108", f"{where}.across", f"未知的对称面 {across!r}", candidates=list(ACROSS_CHOICES))

    joint_sign = block.get("joint_sign", "auto")
    if isinstance(joint_sign, str) and joint_sign not in JOINT_SIGN_CHOICES:
        diags.error("E108", f"{where}.joint_sign", f"未知的 joint_sign {joint_sign!r}", candidates=list(JOINT_SIGN_CHOICES))

    p0 = schema.read_vec_length(block, "plane_origin", where, diags) or (0.0, 0.0, 0.0)
    pairs = _parse_pairs(block, where, diags)
    rules = _parse_part_replace(block, where, diags)

    if len(diags.items) > err_before or pairs is None or rules is None or not isinstance(across, str) or not isinstance(joint_sign, str):
        return

    n = vec.norm(vec.cross(up, front)) if across == "left_right" else vec.norm(front)
    compiled = [(_compile_token_pattern(src), src, dst) for src, dst, _ in pairs]
    pair_wheres = [pw for _, _, pw in pairs]
    match_counts = [0] * len(pairs)

    link_seen, joint_seen = _collect_namespaces(out)

    # 1. [[link]]
    if isinstance(out.get("link"), list):
        src_links = [x for x in out["link"] if isinstance(x, dict)]
        new_links: list[dict] = []
        for lk in src_links:
            nm = lk.get("name")
            if not isinstance(nm, str) or not nm:
                continue
            for idx, (pat, _, dst) in enumerate(compiled):
                dst_nm = _match_and_replace(nm, pat, dst)
                if dst_nm is None:
                    continue
                match_counts[idx] += 1
                old_owner = link_seen.get(dst_nm.lower())
                if old_owner is not None:
                    diags.error("E104", pair_wheres[idx], f"镜像生成的 link 名字 {dst_nm} 和已有的 {old_owner} 重名（不区分大小写）",
                                "删掉手写的重复条目，或修改镜像前后缀")
                    break
                link_seen[dst_nm.lower()] = f"link[{dst_nm}]"
                cloned = copy.deepcopy(lk)
                cloned["name"] = dst_nm
                if isinstance(cloned.get("parts"), list):
                    cloned["parts"] = [_transform_pattern(p, rules) for p in cloned["parts"]]
                new_links.append(cloned)
                break
        out["link"].extend(new_links)

    # 2. [[joint]]
    joint_signs: dict[str, float] = {}
    mirrored_joints: list[tuple[str, str, float]] = []
    if isinstance(out.get("joint"), list):
        src_joints = [x for x in out["joint"] if isinstance(x, dict)]
        new_joints: list[dict] = []
        for jt in src_joints:
            nm = jt.get("name")
            if not isinstance(nm, str) or not nm:
                continue
            for idx, (pat, _, dst) in enumerate(compiled):
                dst_nm = _match_and_replace(nm, pat, dst)
                if dst_nm is None:
                    continue
                match_counts[idx] += 1
                old_owner = joint_seen.get(dst_nm.lower())
                if old_owner is not None:
                    diags.error("E104", pair_wheres[idx], f"镜像生成的 joint 名字 {dst_nm} 和已有的 {old_owner} 重名（不区分大小写）",
                                "删掉手写的重复条目，或修改镜像前后缀")
                    break
                joint_seen[dst_nm.lower()] = f"joint[{dst_nm}]"
                cloned = copy.deepcopy(jt)
                cloned["name"] = dst_nm
                if isinstance(cloned.get("parent"), str):
                    cloned["parent"] = _map_any(cloned["parent"], compiled)
                if isinstance(cloned.get("child"), str):
                    cloned["child"] = _map_any(cloned["child"], compiled)
                jtype = cloned.get("type")
                sign = 1.0
                if "axis" in cloned:
                    if jtype in ("revolute", "continuous"):
                        cloned["axis"], sign = _mirror_rot_axis(cloned["axis"], n, semantic, design, joint_sign, rules, p0)
                    else:
                        cloned["axis"] = _mirror_trans_axis(cloned["axis"], n, semantic, design, rules, p0)
                if isinstance(cloned.get("origin"), dict):
                    cloned["origin"] = _reflect_origin(cloned["origin"], n, semantic, design, rules, p0)
                has_axes = isinstance(cloned.get("axes"), dict)
                if has_axes:
                    cloned["axes"] = _reflect_axes(cloned["axes"], n, semantic, design, rules, p0)
                if isinstance(cloned.get("offset"), dict):
                    cloned["offset"] = _reflect_offset(cloned["offset"], across, has_axes=has_axes)
                if sign < 0.0:
                    if isinstance(cloned.get("limit"), dict):
                        cloned["limit"] = _negate_limit(cloned["limit"])
                    for zk in ("zero_offset_deg", "zero_offset_rad"):
                        if zk in cloned and schema.is_number(cloned[zk]):
                            cloned[zk] = _neg_num(cloned[zk])
                joint_signs[dst_nm] = sign
                mirrored_joints.append((nm, dst_nm, sign))
                new_joints.append(cloned)
                break

        for cloned in new_joints:
            m_tab = cloned.get("mimic")
            if not isinstance(m_tab, dict) or not isinstance(m_tab.get("joint"), str):
                continue
            dst_master = _map_any(m_tab["joint"], compiled)
            m_tab["joint"] = dst_master
            sign_follower = joint_signs.get(cloned["name"], 1.0)
            sign_master = joint_signs.get(dst_master, 1.0)
            if sign_follower * sign_master < 0.0:
                if "multiplier" in m_tab and schema.is_number(m_tab["multiplier"]):
                    m_tab["multiplier"] = _neg_num(m_tab["multiplier"])
                elif "multiplier" not in m_tab:
                    m_tab["multiplier"] = -1.0
            if sign_follower < 0.0:
                for ok in [k for k in m_tab if k == "offset" or k.startswith("offset_")]:
                    if schema.is_number(m_tab[ok]):
                        m_tab[ok] = _neg_num(m_tab[ok])

        out["joint"].extend(new_joints)

    # 3. [[sensor]] 与 [[site]]
    for sec, always_own_axes in (("sensor", True), ("site", False)):
        if not isinstance(out.get(sec), list):
            continue
        src_items = [x for x in out[sec] if isinstance(x, dict)]
        new_items: list[dict] = []
        for item in src_items:
            nm = item.get("name")
            if not isinstance(nm, str) or not nm:
                continue
            for idx, (pat, _, dst) in enumerate(compiled):
                dst_nm = _match_and_replace(nm, pat, dst)
                if dst_nm is None:
                    continue
                match_counts[idx] += 1
                old_lk = link_seen.get(dst_nm.lower())
                auto_jn = _auto_joint_name(dst_nm)
                old_jt = joint_seen.get(auto_jn.lower())
                if old_lk is not None:
                    diags.error("E104", pair_wheres[idx], f"镜像生成的 {sec} 名字 {dst_nm} 和已有的 {old_lk} 重名（不区分大小写）",
                                "删掉手写的重复条目，或修改镜像前后缀")
                    break
                if old_jt is not None:
                    diags.error("E104", pair_wheres[idx], f"镜像生成的 {sec} {dst_nm} 自动关节名 {auto_jn} 和已有的 {old_jt} 重名（不区分大小写）",
                                "删掉手写的重复条目，或修改镜像前后缀")
                    break
                link_seen[dst_nm.lower()] = f"{sec}[{dst_nm}]"
                joint_seen[auto_jn.lower()] = f"{sec}[{dst_nm}] 自动生成的关节 {auto_jn}"
                cloned = copy.deepcopy(item)
                cloned["name"] = dst_nm
                if isinstance(cloned.get("parent"), str):
                    cloned["parent"] = _map_any(cloned["parent"], compiled)
                if "part" in cloned:
                    cloned["part"] = _transform_pattern(cloned["part"], rules)
                if isinstance(cloned.get("origin"), dict):
                    cloned["origin"] = _reflect_origin(cloned["origin"], n, semantic, design, rules, p0)
                has_axes = isinstance(cloned.get("axes"), dict)
                if has_axes:
                    cloned["axes"] = _reflect_axes(cloned["axes"], n, semantic, design, rules, p0)
                if isinstance(cloned.get("offset"), dict):
                    cloned["offset"] = _reflect_offset(cloned["offset"], across, has_axes=(always_own_axes or has_axes))
                new_items.append(cloned)
                break
        out[sec].extend(new_items)

    # 4. [[pose]].joints
    if mirrored_joints and isinstance(out.get("pose"), list):
        for pose in out["pose"]:
            if not isinstance(pose, dict) or not isinstance(pose.get("joints"), dict):
                continue
            jtab = pose["joints"]
            snapshot = dict(jtab)
            for src_jn, dst_jn, sign in mirrored_joints:
                if src_jn in snapshot and dst_jn not in jtab:
                    val = snapshot[src_jn]
                    jtab[dst_jn] = _neg_num(val) if (sign < 0.0 and schema.is_number(val)) else val

    # 5. [mujoco] (actuator, exclude_contacts, connect, wheel)
    mj = out.get("mujoco")
    if isinstance(mj, dict):
        if isinstance(mj.get("actuator"), list):
            src_acts = [a for a in mj["actuator"] if isinstance(a, dict)]
            seen_act = {a["joint"] for a in src_acts if isinstance(a.get("joint"), str)}
            new_acts: list[dict] = []
            for act in src_acts:
                jn = act.get("joint")
                if not isinstance(jn, str) or not jn:
                    continue
                dst_jn = _map_any(jn, compiled)
                if dst_jn != jn and dst_jn not in seen_act:
                    cloned = copy.deepcopy(act)
                    cloned["joint"] = dst_jn
                    new_acts.append(cloned)
                    seen_act.add(dst_jn)
            mj["actuator"].extend(new_acts)

        if isinstance(mj.get("exclude_contacts"), list):
            src_excs = list(mj["exclude_contacts"])
            seen_pairs = {
                frozenset((p[0], p[1]))
                for p in src_excs
                if isinstance(p, list) and len(p) == 2 and all(isinstance(x, str) for x in p)
            }
            new_excs: list[list[str]] = []
            for p in src_excs:
                if not (isinstance(p, list) and len(p) == 2 and all(isinstance(x, str) and bool(x) for x in p)):
                    continue
                a2, b2 = _map_any(p[0], compiled), _map_any(p[1], compiled)
                key = frozenset((a2, b2))
                if (a2, b2) != (p[0], p[1]) and a2 != b2 and key not in seen_pairs:
                    new_excs.append([a2, b2])
                    seen_pairs.add(key)
            mj["exclude_contacts"].extend(new_excs)

        if isinstance(mj.get("connect"), list):
            src_conns = [c for c in mj["connect"] if isinstance(c, dict)]
            new_conns: list[dict] = []
            for conn in src_conns:
                b1, b2 = conn.get("body1"), conn.get("body2")
                if not (isinstance(b1, str) and isinstance(b2, str) and b1 and b2):
                    continue
                nb1, nb2 = _map_any(b1, compiled), _map_any(b2, compiled)
                if (nb1, nb2) != (b1, b2) and nb1 != nb2:
                    cloned = copy.deepcopy(conn)
                    cloned["body1"] = nb1
                    cloned["body2"] = nb2
                    if isinstance(cloned.get("anchor"), dict):
                        cloned["anchor"] = _reflect_origin(cloned["anchor"], n, semantic, design, rules, p0)
                    new_conns.append(cloned)
            mj["connect"].extend(new_conns)

        if isinstance(mj.get("wheel"), list):
            src_wheels = [w for w in mj["wheel"] if isinstance(w, dict)]
            seen_wheels: set[str] = set()
            for w in src_wheels:
                if isinstance(w.get("link"), str) and w["link"]:
                    seen_wheels.add(w["link"])
                if isinstance(w.get("links"), list):
                    for x in w["links"]:
                        if isinstance(x, str) and x:
                            seen_wheels.add(x)
            new_wheels: list[dict] = []
            for w in src_wheels:
                has_link = isinstance(w.get("link"), str) and bool(w["link"])
                has_links = isinstance(w.get("links"), list)
                if has_link and not has_links:
                    lk = w["link"]
                    dst_lk = lk
                    for idx, (pat, _, dst) in enumerate(compiled):
                        got = _match_and_replace(lk, pat, dst)
                        if got is not None:
                            match_counts[idx] += 1
                            dst_lk = got
                            break
                    if dst_lk != lk and dst_lk not in seen_wheels:
                        cloned = copy.deepcopy(w)
                        cloned["link"] = dst_lk
                        for ak in ("roller_angle_deg", "roller_angle_rad"):
                            if ak in cloned and schema.is_number(cloned[ak]):
                                cloned[ak] = _neg_num(cloned[ak])
                        new_wheels.append(cloned)
                        seen_wheels.add(dst_lk)
                elif has_links and not has_link:
                    mapped_new: list[str] = []
                    for lk in w["links"]:
                        if not isinstance(lk, str) or not lk:
                            continue
                        dst_lk = lk
                        for idx, (pat, _, dst) in enumerate(compiled):
                            got = _match_and_replace(lk, pat, dst)
                            if got is not None:
                                match_counts[idx] += 1
                                dst_lk = got
                                break
                        if dst_lk != lk and dst_lk not in seen_wheels:
                            mapped_new.append(dst_lk)
                            seen_wheels.add(dst_lk)
                    if mapped_new:
                        cloned = copy.deepcopy(w)
                        cloned["links"] = mapped_new
                        for ak in ("roller_angle_deg", "roller_angle_rad"):
                            if ak in cloned and schema.is_number(cloned[ak]):
                                cloned[ak] = _neg_num(cloned[ak])
                        new_wheels.append(cloned)
            mj["wheel"].extend(new_wheels)

    # 5b. [[loop]]
    if isinstance(out.get("loop"), list):
        src_loops = [lp for lp in out["loop"] if isinstance(lp, dict)]
        loop_names_seen = {lp["name"].lower() for lp in src_loops if isinstance(lp.get("name"), str) and lp["name"]}
        loop_sigs_seen = {(lp.get("kind", "connect"), lp.get("link1"), lp.get("link2"), repr(lp.get("anchor"))) for lp in src_loops}
        new_loops: list[dict] = []
        for lp in src_loops:
            b1, b2 = lp.get("link1"), lp.get("link2")
            if not (isinstance(b1, str) and isinstance(b2, str) and b1 and b2):
                continue
            nb1, nb2 = b1, b2
            hit_dst: str | None = None
            for idx, (pat, _, dst) in enumerate(compiled):
                g1 = _match_and_replace(b1, pat, dst)
                if g1 is not None and nb1 == b1:
                    nb1 = g1
                    match_counts[idx] += 1
                    if hit_dst is None:
                        hit_dst = dst
                g2 = _match_and_replace(b2, pat, dst)
                if g2 is not None and nb2 == b2:
                    nb2 = g2
                    match_counts[idx] += 1
                    if hit_dst is None:
                        hit_dst = dst
            if (nb1, nb2) == (b1, b2) or nb1 == nb2:
                continue
            cloned = copy.deepcopy(lp)
            cloned["link1"], cloned["link2"] = nb1, nb2
            if isinstance(cloned.get("name"), str) and cloned["name"]:
                src_nm = cloned["name"]
                dst_nm = _map_any(src_nm, compiled)
                if dst_nm == src_nm and hit_dst:
                    dst_nm = f"{src_nm}_{hit_dst.strip('_') or 'mirrored'}"
                if dst_nm.lower() in loop_names_seen:
                    continue
                cloned["name"] = dst_nm
                loop_names_seen.add(dst_nm.lower())
            if isinstance(cloned.get("anchor"), dict):
                cloned["anchor"] = _reflect_loop_anchor(cloned["anchor"], n, semantic, design, rules, p0)
            if isinstance(cloned.get("anchor2"), dict):
                cloned["anchor2"] = _reflect_loop_anchor(cloned["anchor2"], n, semantic, design, rules, p0)
            if "axis" in cloned:
                ax = cloned["axis"]
                if isinstance(ax, str) or (isinstance(ax, dict) and ("vector" in ax or "feature" in ax)):
                    cloned["axis"], _ = _mirror_rot_axis(ax, n, semantic, design, joint_sign, rules, p0)
                else:
                    cloned["axis"] = _reflect_direction(ax, n, semantic, design, rules, p0, flip=False)
            sig = (cloned.get("kind", "connect"), nb1, nb2, repr(cloned.get("anchor")))
            if "name" not in cloned and sig in loop_sigs_seen:
                continue
            loop_sigs_seen.add(sig)
            new_loops.append(cloned)
        out["loop"].extend(new_loops)

    # 6. 零命中报错
    for idx, (src, dst, pw) in enumerate(pairs):
        if match_counts[idx] == 0:
            diags.error("E111", pw, f"镜像规则 {src!r} -> {dst!r} 没有匹配到任何 link、joint、sensor 或 site",
                        "检查前缀或词段是否和已写的条目名字一致")


def expand_mirrors(data: dict, diags: Diagnostics) -> dict:
    """把原始 TOML 字典里的 [[mirror]] 按顺序展开为具体的 link / joint / sensor / site / pose / mujoco 条目。"""
    if not isinstance(data, dict) or "mirror" not in data:
        return data

    out = copy.deepcopy(data)
    mirrors = out.pop("mirror", None)
    if not (isinstance(mirrors, list) and all(isinstance(t, dict) for t in mirrors)):
        diags.error("E111", "mirror", "mirror 要写成 [[mirror]] 表数组")
        return out
    if not mirrors:
        return out

    robot = out.get("robot")
    if not isinstance(robot, dict):
        return out
    front_key, up_key = robot.get("front"), robot.get("up")
    if not (isinstance(front_key, str) and isinstance(up_key, str)
            and front_key in DESIGN_AXES and up_key in DESIGN_AXES
            and front_key[1] != up_key[1]):
        return out

    front, up = DESIGN_AXES[front_key], DESIGN_AXES[up_key]
    semantic, design = _build_word_tables(front, up)

    for idx, block in enumerate(mirrors):
        _expand_one_block(out, block, f"mirror[#{idx + 1}]", front, up, semantic, design, diags)

    return out

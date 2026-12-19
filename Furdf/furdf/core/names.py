"""名字规范化、通配符匹配、相近名字提示和零件写法解析。纯标准库。"""
import difflib
import re
import unicodedata
from dataclasses import dataclass
from typing import Iterable

from .diag import Diagnostics


def _strip_invisible(s: str) -> str:
    return "".join(ch for ch in s if unicodedata.category(ch) not in ("Cc", "Cf"))


def normalize(s: str) -> str:
    """去掉控制和格式字符（Cc、Cf），NFKC 归一（全角变半角），去首尾空白。区分大小写。"""
    return unicodedata.normalize("NFKC", _strip_invisible(s)).strip()


def wildcard_match(pattern: str, text: str) -> bool:
    """只认 * 和 ?（回溯），其余字符（含方括号）都是普通字符。"""
    p = t = 0
    star = -1
    mark = 0
    while t < len(text):
        if p < len(pattern) and pattern[p] == "*":
            star, mark = p, t
            p += 1
        elif p < len(pattern) and (pattern[p] == "?" or pattern[p] == text[t]):
            p += 1
            t += 1
        elif star >= 0:
            p = star + 1
            mark += 1
            t = mark
        else:
            return False
    while p < len(pattern) and pattern[p] == "*":
        p += 1
    return p == len(pattern)


_INST = re.compile(r"^(.*):(\d+)$", re.S)


def split_instance(name: str) -> tuple[str, int | None]:
    """"轮组:2" -> ("轮组", 2)；没有序号返回 (name, None)。"""
    m = _INST.match(name)
    return (m.group(1), int(m.group(2))) if m else (name, None)


def similar(name: str, candidates: Iterable[str], n: int = 5) -> list[str]:
    """互相包含记 1.0 分，否则取 SequenceMatcher 的 ratio；只留 >= 0.5，按（分数降、长度升、原顺序）取前 n。"""
    q = normalize(name).lower()
    scored = []
    for idx, c in enumerate(candidates):
        k = normalize(c).lower()
        score = 1.0 if q and k and (q in k or k in q) else difflib.SequenceMatcher(None, q, k).ratio()
        if score >= 0.5:
            scored.append((-score, len(c), idx, c))
    return [c for *_, c in sorted(scored)[:n]]


@dataclass(frozen=True)
class PartPattern:
    kind: str  # "name" | "instance" | "path"
    segments: tuple[str, ...]  # name、instance 时只有一段
    body: str | None
    raw: str  # 用户原来写的样子，报错时显示

    @property
    def is_fallback(self) -> bool:
        return self.kind == "name" and self.segments == ("*",) and self.body is None


def parse_pattern(value: str | dict, where: str, diags: Diagnostics) -> PartPattern | None:
    """解析零件写法；写错时记到 diags 并返回 None。字符串写法在 NFKC 之前判定种类。"""
    body = None
    if isinstance(value, str):
        raw = value
        text = _strip_invisible(value).strip()
        if "+" in text or "/" in text:
            kind, segs = "path", re.split(r"[+/]", text)
        elif re.search(r":(\d+|\*|\?)$", text):
            kind, segs = "instance", [text]
        else:
            kind, segs = "name", [text]
    elif isinstance(value, dict):
        unknown = [k for k in value if k not in ("name", "instance", "path", "body")]
        if unknown:
            for k in unknown:
                diags.error("E103", f"{where}.{k}", f"未知的键 {k}", "零件写法只有 name / instance / path / body",
                            similar(k, ["name", "instance", "path", "body"]))
            return None
        forms = [k for k in ("name", "instance", "path") if k in value]
        if len(forms) != 1:
            diags.error("E111", where, "name / instance / path 要写且只写一个")
            return None
        kind = forms[0]
        v = value[kind]
        if kind == "path":
            if not isinstance(v, list) or not v or not all(isinstance(s, str) for s in v):
                diags.error("E111", f"{where}.path", "path 要写成非空的字符串列表")
                return None
            segs, raw = list(v), " / ".join(v)
        else:
            if not isinstance(v, str):
                diags.error("E111", f"{where}.{kind}", f"{kind} 要写字符串")
                return None
            segs, raw = [v], v
        if "body" in value:
            if not isinstance(value["body"], str) or not normalize(value["body"]):
                diags.error("E111", f"{where}.body", "body 要写非空字符串")
                return None
            body = normalize(value["body"])
    else:
        diags.error("E111", where, "零件要写成字符串或内联表")
        return None
    norm_segs = tuple(normalize(s) for s in segs)
    if not all(norm_segs):
        diags.error("E111", where, "零件名不能为空")
        return None
    return PartPattern(kind, norm_segs, body, raw)

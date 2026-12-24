"""提示词包长度实测的工具：算固定部分、按上限生成提示词包、评估模型的回复。

用法：python3 tools/prompt_trial.py fixed
      python3 tools/prompt_trial.py make --work <工作文件夹> --limit N --out <文件>
      python3 tools/prompt_trial.py eval <回复文件> --work <工作文件夹> [--rejected]
"""
import argparse
import json
import sys
import tempfile
from collections import Counter
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "Furdf"))

import furdf.core.kinds  # noqa: E402,F401  登记全部写法
from furdf.core import config, fill, motor_lib, resolve, sensor_lib, structure  # noqa: E402
from furdf.core.diag import Diagnostics  # noqa: E402
from furdf.core.structure import Component, Document, Instance, Structure  # noqa: E402

TOOL_DIR = REPO / "Furdf"
FORMAT_CODES = ("E102", "E103", "E106", "E108", "E110", "E111")      # 「没读懂格式」的错误
FENCE = "```"


def _fences(lines: list[str]) -> list[tuple[str, list[str], bool]]:
    """(围栏行的语言标记, 围栏里的行, 是否闭合)；最后一块没闭合就取到结尾。"""
    blocks, cur, lang = [], None, ""
    for ln in lines:
        s = ln.strip()
        if s.startswith(FENCE):
            if cur is None:
                cur, lang = [], s[len(FENCE):].strip().lower()
            else:
                blocks.append((lang, cur, True))
                cur = None
        elif cur is not None:
            cur.append(ln)
    if cur is not None:
        blocks.append((lang, cur, False))
    return blocks


def extract_toml(reply: str) -> str:
    text = reply.replace("\r\n", "\n")
    blocks = _fences(text.split("\n"))
    if not blocks:
        return text
    pool = [b for b in blocks if b[0] == "toml"] or blocks
    _lang, body, closed = max(pool, key=lambda b: len("\n".join(b[1])))
    joined = "\n".join(body)
    return joined + "\n" if closed and body else joined


def evaluate(reply: str, structure: Structure, tool_dir: Path, local_sensors: Path | None = None,
             local_motors: Path | None = None) -> dict:
    lines = reply.replace("\r\n", "\n").split("\n")
    truncated = sum(1 for ln in lines if ln.strip().startswith(FENCE)) % 2 == 1
    toml_text = extract_toml(reply)
    diags = Diagnostics()
    toml_ok = False
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp) / "robot.toml"
        path.write_text(toml_text, encoding="utf-8", newline="\n")
        cfg = config.load_config(path, diags)
        toml_ok = "E102" not in diags.codes()
        if cfg is not None and not diags.has_errors:
            library = sensor_lib.load_library(Path(tool_dir) / "sensors", local_sensors, diags)
            motors = motor_lib.load_motors(Path(tool_dir) / "motors", local_motors, diags)
            resolve.resolve_plan(cfg, structure, library, [], diags, motors)
    codes = dict(Counter(diags.codes()))
    errors = sum(1 for i in diags.items if i.level.name == "ERROR")
    return {"toml_ok": toml_ok, "truncated": truncated, "codes": codes,
            "format_errors": sum(codes.get(c, 0) for c in FORMAT_CODES), "errors": errors,
            "todo": toml_text.count("TODO")}


def verdict(accepted: bool, result: dict | None) -> str:
    if not accepted or result is None or result["truncated"]:
        return "too_long"
    if not result["toml_ok"] or result["format_errors"] > 0:
        return "format"
    return "pass"


def candidate_limits(fixed_len: int, start: int = 60000) -> list[int]:
    floor = -(-2 * fixed_len // 1000) * 1000
    out = [max(start, floor)]
    while len(out) < 3 and out[-1] > floor:
        out.append(max(out[-1] // 2, floor))
    return out


def final_limit(passed: dict[str, int | None]) -> tuple[int | None, list[str]]:
    ok = [v for v in passed.values() if v is not None]
    return (min(ok) if ok else None), [k for k, v in passed.items() if v is None]


def _load(work: Path) -> tuple[Structure, dict, dict]:
    s = structure.load(work / "cache" / "structure.json")
    local = work / "sensors"
    library = sensor_lib.load_library(TOOL_DIR / "sensors", local if local.is_dir() else None, Diagnostics())
    return s, library, motor_lib.load_motors(TOOL_DIR / "motors", work / "motors", Diagnostics())


def _fixed_len(library: dict, motors: dict) -> int:
    """零件清单为空时提示词包的长度。"""
    ident = (1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0)
    root = Instance(0, None, "root", "root", (), ident, False, True, True)
    empty = Structure(Document("", True, False, None, None, ""), {"root": Component("root", "root", "", "root", ())}, [root])
    return len(fill.prompt_pack(empty, TOOL_DIR, library, fill.PROMPT_MAX_CHARS, motors))


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    for name in ("fixed", "make", "eval"):
        sp = sub.add_parser(name)
        if name == "eval":
            sp.add_argument("reply")
            sp.add_argument("--rejected", action="store_true", help="模型没收下全文")
        if name != "fixed":
            sp.add_argument("--work", required=True)
        if name == "make":
            sp.add_argument("--limit", type=int, required=True)
            sp.add_argument("--out", required=True)
    args = p.parse_args(argv)
    work = Path(args.work).expanduser().resolve() if args.cmd != "fixed" else None
    if args.cmd == "fixed":
        f = _fixed_len(sensor_lib.load_library(TOOL_DIR / "sensors", None, Diagnostics()),
                       motor_lib.load_motors(TOOL_DIR / "motors", None, Diagnostics()))
        print(f"固定部分 {f} 字符；候选上限 {candidate_limits(f)}")
        return 0
    s, library, motors = _load(work)
    if args.cmd == "make":
        text = fill.prompt_pack(s, TOOL_DIR, library, args.limit, motors)
        Path(args.out).write_text(text, encoding="utf-8", newline="\n")
        print(f"提示词包 {len(text)} 字符（上限 {args.limit}）→ {args.out}")
    else:
        reply = Path(args.reply).read_text(encoding="utf-8")
        local = work / "sensors"
        result = evaluate(reply, s, TOOL_DIR, local if local.is_dir() else None, work / "motors")
        print(json.dumps(result, ensure_ascii=False, indent=2))
        print("verdict:", verdict(not args.rejected, result))
    return 0


if __name__ == "__main__":
    sys.exit(main())

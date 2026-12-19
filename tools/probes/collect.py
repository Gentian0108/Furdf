"""把 docs/probes/raw/p*.json 汇总成 Markdown 表。"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE / "FurdfProbe"))
from fprobe_lib import harness  # noqa: E402

# 每项挑哪些 data 字段写进表：{"p01": ["sag", ...]}，由各任务补充；查不到就留空
KEY_FIELDS = {}


def _cell(text):
    return str(text).replace("|", "\\|").replace("\n", " ")


def table(raw_dir, probe_dir):
    current = harness.source_hash(probe_dir)
    rows = ["| 编号 | ok | 耗时(s) | 关键字段 | 备注 |", "| --- | --- | --- | --- | --- |"]
    for f in sorted(Path(raw_dir).glob("p*.json")):
        name = f.name[:-len(".json")]
        try:
            r = json.loads(f.read_text(encoding="utf-8-sig"))
        except ValueError:
            rows.append(f"| {name} |  |  |  | 读不了（不是合法 JSON） |")
            continue
        if not isinstance(r, dict) or "probe" not in r:
            rows.append(f"| {name} |  |  |  | 不是调度结果 |")
            continue
        data = r.get("data") if isinstance(r.get("data"), dict) else {}
        key = ", ".join(f"{k}={data[k]}" for k in KEY_FIELDS.get(name, []) if k in data)
        remarks = []
        if (r.get("env") or {}).get("source_hash") != current:
            remarks.append("用的是旧脚本")
        if r.get("error"):
            remarks.append(str(r["error"]).strip().splitlines()[-1])
        rows.append(f"| {name} | {r.get('ok')} | {r.get('seconds', '')} | {_cell(key)} | {_cell('；'.join(remarks))} |")
    return "\n".join(rows) + "\n"


def main():
    repo = HERE.parents[1]
    print(table(repo / "docs" / "probes" / "raw", HERE / "FurdfProbe"))


if __name__ == "__main__":
    main()

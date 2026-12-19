"""把 FurdfProbe/ 和 FurdfCase/ 拷进 Fusion 脚本目录，并写请求文件。"""
import argparse
import json
import os
import re
import shutil
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
FOLDERS = ("FurdfProbe", "FurdfCase")
OUT_DIR = REPO / "docs" / "probes" / "raw"


def default_scripts_dir():
    if sys.platform == "win32":
        base = Path(os.environ.get("APPDATA") or (Path.home() / "AppData" / "Roaming"))
        return base / "Autodesk" / "Autodesk Fusion 360" / "API" / "Scripts"
    return Path.home() / "Library" / "Application Support" / "Autodesk" / "Autodesk Fusion 360" / "API" / "Scripts"


PROBE_NAME = re.compile(r"^p\d\d[a-z]?$")


def install(scripts_dir, probes, params, run_id, case_file: str = "p10_run1.json", create: bool = False,
            out_dir=OUT_DIR):
    scripts_dir = Path(scripts_dir)
    probes = list(probes)
    if not probes:
        raise SystemExit("没有指定要跑的实测编号（如 p01 p02）：什么都不会运行")
    bad = [name for name in probes if not PROBE_NAME.match(name)]
    if bad:
        raise SystemExit(f"实测编号要写成 p01、p06b 这样：{bad}")
    if not scripts_dir.is_dir():
        if not create:
            raise SystemExit(f"Fusion 脚本目录不存在：{scripts_dir}（路径写错了？确实要新建就加 --create）")
        scripts_dir.mkdir(parents=True)
    ignore = shutil.ignore_patterns("__pycache__", "*.pyc", "request.json")
    for name in FOLDERS:
        dest = scripts_dir / name
        if dest.exists():
            shutil.rmtree(dest)
        shutil.copytree(HERE / name, dest, ignore=ignore)
    out_dir = Path(out_dir)
    for stale in ("_done.json", "_crash.json"):   # 上一轮留下的完成/崩溃标记，不清掉会让人误以为这轮已跑完
        (out_dir / stale).unlink(missing_ok=True)
    request = {"run_id": run_id, "out_dir": str(out_dir),
               "probes": list(probes), "params": params}
    (scripts_dir / "FurdfProbe" / "request.json").write_text(
        json.dumps(request, ensure_ascii=False, indent=1), encoding="utf-8")
    case_request = {"out_dir": request["out_dir"], "p10_file": case_file}
    (scripts_dir / "FurdfCase" / "request.json").write_text(
        json.dumps(case_request, ensure_ascii=False, indent=1), encoding="utf-8")
    return request


def _parse_params(items):
    params = {}
    for item in items:
        key, eq, raw = item.partition("=")
        probe, dot, field = key.partition(".")
        if not (eq and dot and probe and field):
            raise SystemExit(f"--param 要写成 p01.名字=值，收到：{item}")
        try:
            value = json.loads(raw)
        except ValueError:
            value = raw
        params.setdefault(probe, {})[field] = value
    return params


def main(argv=None):
    ap = argparse.ArgumentParser(description="安装实测脚本到 Fusion 脚本目录")
    ap.add_argument("probes", nargs="*", help="要跑的实测编号，如 p01 p02")
    ap.add_argument("--param", action="append", default=[], help="p01.radius_mm=50，可重复")
    ap.add_argument("--case-file", default="p10_run1.json", help="FurdfCase 结果文件名")
    ap.add_argument("--scripts-dir", type=Path, default=None)
    ap.add_argument("--create", action="store_true", help="脚本目录不存在时新建")
    args = ap.parse_args(argv)
    run_id = time.strftime("%Y%m%d-%H%M%S")
    install(args.scripts_dir or default_scripts_dir(), args.probes, _parse_params(args.param), run_id,
            case_file=args.case_file, create=args.create)
    print(run_id)


if __name__ == "__main__":
    main()

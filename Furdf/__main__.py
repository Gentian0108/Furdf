"""Furdf 目录命令行入口：python3 Furdf <子命令和参数>。"""
from __future__ import annotations

import sys
from pathlib import Path


def _run() -> int:
    here = str(Path(__file__).resolve().parent)
    if sys.path[:1] != [here]:
        sys.path.insert(0, here)
    from furdf.core.cli import main

    return main()


if __name__ == "__main__":
    raise SystemExit(_run())

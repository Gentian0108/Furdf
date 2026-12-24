"""生成 docs/format.md：用户工作文件夹里的 furdf_format.md 的同一份文字，前面加一行「生成物」注释。

用法：python3 tools/gen_docs.py          写 docs/format.md
      python3 tools/gen_docs.py --check  只检查是否过期（过期返回 1，不写文件）
"""
import argparse
import sys
from collections.abc import Sequence
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "Furdf"))

import furdf.core.kinds  # noqa: E402,F401  登记全部写法
from furdf.core import fill, motor_lib, sensor_lib  # noqa: E402
from furdf.core.diag import Diagnostics  # noqa: E402

HEADER = "<!-- 本文件由 tools/gen_docs.py 生成，不要手改。要改内容：改 Furdf/spec/guide.md、核心层里各写法的说明或 Furdf/sensors/、Furdf/motors/ 的条目，再运行 python3 tools/gen_docs.py -->\n\n"
TARGET = REPO / "docs" / "format.md"
STALE_HINT = "docs/format.md 过期了：运行 python3 tools/gen_docs.py 后提交"


def render() -> str:
    tool_dir = REPO / "Furdf"
    library = sensor_lib.load_library(tool_dir / "sensors", None, Diagnostics())
    motors = motor_lib.load_motors(tool_dir / "motors", None, Diagnostics())
    return HEADER + fill.format_text(tool_dir, library, motors)


def is_stale(path: Path | None = None) -> bool:
    path = Path(path) if path is not None else TARGET
    if not path.is_file():
        return True
    return path.read_text(encoding="utf-8") != render()


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="生成 docs/format.md")
    parser.add_argument("--check", action="store_true", help="只检查是否过期，不写文件")
    args = parser.parse_args(argv)
    if args.check:
        if is_stale():
            print(STALE_HINT)
            return 1
        print("docs/format.md 是最新的")
        return 0
    TARGET.parent.mkdir(parents=True, exist_ok=True)
    with open(TARGET, "w", encoding="utf-8", newline="\n") as f:
        f.write(render())
    return 0


if __name__ == "__main__":
    sys.exit(main())

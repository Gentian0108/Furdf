"""Collect the full module names a .py file imports (relative imports made absolute)."""
import ast
from pathlib import Path

CORE_ORDER: tuple[str, ...] = (
    "vec", "diag", "names", "structure", "schema", "kinds", "config", "model", "frames", "claim",
    "sensor_lib", "motor_lib", "tree", "calib", "mass", "resolve", "meshfmt", "urdf", "mjcf", "mjcheck", "decomp", "meshplan", "fill", "report",
    "launcher", "pipeline", "selftest", "cli",
)


def _package_parts(path: Path) -> list[str]:
    folders = list(path.resolve().parent.parts)
    if "furdf" in folders:
        start = len(folders) - 1 - folders[::-1].index("furdf")
        return folders[start:]
    return folders[-1:]


def imported_modules(path: Path) -> set[str]:
    pkg = _package_parts(path)
    out: set[str] = set()
    for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
        if isinstance(node, ast.Import):
            out.update(a.name for a in node.names)
        elif isinstance(node, ast.ImportFrom):
            if node.level:
                base = pkg[: max(len(pkg) - (node.level - 1), 1)]
                parts = base + (node.module.split(".") if node.module else [])
                mod = ".".join(parts)
                relative = True
            else:
                mod = node.module or ""
                relative = False
            if not mod:
                continue
            out.add(mod)
            if relative or mod.split(".")[0] == "furdf":
                out.update(f"{mod}.{a.name}" for a in node.names if a.name != "*")
    return out

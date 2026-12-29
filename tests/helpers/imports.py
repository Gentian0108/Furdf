"""Collect the full module names a .py file imports (relative imports made absolute)."""
import ast
from pathlib import Path

CORE_ORDER: tuple[str, ...] = (
    "vec", "diag", "names", "structure", "schema", "kinds", "symmetry", "config", "model", "frames", "claim",
    "sensor_lib", "motor_lib", "tree", "calib", "mass", "loops", "resolve", "meshfmt", "urdf", "mjcf_read", "mjcf", "isaac", "mjcheck", "decomp", "meshplan", "web_preview_col_js", "web_preview_js", "web_preview_tpl", "web_preview", "motor_match", "mech_ledger", "step_materials", "draft_gen", "fill", "report_md", "report",
    "launcher", "pipeline_isaac", "pipeline", "selftest", "fusion_mcp", "step_probe_src", "step_import", "doctor", "cli",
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

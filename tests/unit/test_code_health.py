"""Codebase maintainability, formatting hygiene, and AST quality guards for Furdf."""
import ast
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
PKG = REPO / "Furdf" / "furdf"
TOOLS = REPO / "tools"

MODULE_MAX_LINES = 950

# Intentional public re-exports / side-effect registrations across module boundaries.
EXPLICIT_REEXPORTS: dict[str, set[str]] = {
    "Furdf/furdf/blender/preview.py": {"kinds"},  # registers joint_types on import
    "Furdf/furdf/core/fill.py": {
        "DRAFT_TOML", "STEP_DRAFT_TOML", "draft_toml", "step_draft_toml", "write_step_draft",
    },
    "Furdf/furdf/core/web_preview.py": {
        "_CSS", "_BODY", "_JS", "_json_for_script", "render_html",
    },
    "Furdf/furdf/core/mech_ledger.py": {
        "MotorHint", "match_motor_hints", "match_motors", "match_motors_detailed",
        "match_part_motor", "is_motor_housing_or_bracket", "detect_actuator_code", "is_actuator_code",
    },
    "Furdf/furdf/core/step_import.py": {"PROBE_SRC"},
    "Furdf/furdf/core/model.py": {"FOOTPRINT_JOINT", "FOOTPRINT_LINK"},
    "Furdf/furdf/core/kinds/__init__.py": {
        "Target", "anchors", "origins", "directions", "joint_types", "grounds",
    },
}


def _py_files(root: Path) -> list[Path]:
    return sorted(p for p in root.rglob("*.py") if "__pycache__" not in p.parts)


def _format_targets() -> list[Path]:
    out: list[Path] = []
    out.extend(_py_files(PKG))
    out.extend(sorted(p for p in TOOLS.glob("*.py")))
    out.extend(sorted((REPO / "Furdf" / "motors").glob("*.toml")))
    out.extend(sorted((REPO / "Furdf" / "sensors").glob("*.toml")))
    out.extend(sorted((REPO / "skill").rglob("*.md")))
    return out


def _check_formatting(path: Path) -> list[str]:
    raw = path.read_bytes()
    issues: list[str] = []
    is_py = path.suffix == ".py"
    if is_py and raw.startswith(b"\xef\xbb\xbf"):
        issues.append("UTF-8 BOM")
    if b"\r\n" in raw or b"\r" in raw:
        issues.append("CR/CRLF line ending")
    text = raw.decode("utf-8")
    if text:
        if not text.endswith("\n"):
            issues.append("missing trailing newline")
        elif text.endswith("\n\n"):
            issues.append("multiple trailing newlines")
    if is_py and "\t" in text:
        issues.append("tab character")
    for lineno, line in enumerate(text.splitlines(), 1):
        if line != line.rstrip(" \t"):
            issues.append(f"trailing whitespace at line {lineno}")
            break
    return issues


def _unused_imports(path: Path, rel: str) -> list[tuple[int, str]]:
    tree = ast.parse(path.read_text(encoding="utf-8"), filename=str(path))
    imports: list[tuple[str, int]] = []
    all_names: set[str] = set()
    used: set[str] = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Assign):
            for t in node.targets:
                if isinstance(t, ast.Name) and t.id == "__all__" and isinstance(node.value, (ast.List, ast.Tuple, ast.Set)):
                    for elt in node.value.elts:
                        if isinstance(elt, ast.Constant) and isinstance(elt.value, str):
                            all_names.add(elt.value)
        if isinstance(node, ast.Import):
            for alias in node.names:
                imports.append((alias.asname or alias.name.split(".")[0], node.lineno))
        elif isinstance(node, ast.ImportFrom):
            if node.module == "__future__":
                continue
            for alias in node.names:
                if alias.name != "*":
                    imports.append((alias.asname or alias.name, node.lineno))
        elif isinstance(node, ast.Name) and isinstance(node.ctx, ast.Load):
            used.add(node.id)
    allowed = all_names | EXPLICIT_REEXPORTS.get(rel, set())
    return [(lineno, name) for name, lineno in imports if name not in used and name not in allowed]


def test_core_and_package_module_size_ceiling():
    files = _py_files(PKG)
    assert files, "expected Python modules under Furdf/furdf/"
    oversized = []
    for f in files:
        nlines = len(f.read_text(encoding="utf-8").splitlines())
        if nlines > MODULE_MAX_LINES:
            oversized.append((f.relative_to(REPO).as_posix(), nlines))
    assert oversized == [], f"modules exceeding {MODULE_MAX_LINES} lines: {oversized}"


def test_repo_formatting_hygiene():
    targets = _format_targets()
    assert len(targets) >= 50
    bad = {}
    for p in targets:
        issues = _check_formatting(p)
        if issues:
            bad[p.relative_to(REPO).as_posix()] = issues
    assert bad == {}, f"formatting hygiene violations: {bad}"


def test_ast_no_bare_except_mutable_defaults_or_unused_imports():
    bad_except: list[str] = []
    bad_defaults: list[str] = []
    bad_imports: list[tuple[str, int, str]] = []
    for f in _py_files(PKG):
        rel = f.relative_to(REPO).as_posix()
        tree = ast.parse(f.read_text(encoding="utf-8"), filename=str(f))
        for node in ast.walk(tree):
            if isinstance(node, ast.ExceptHandler) and node.type is None:
                bad_except.append(f"{rel}:{node.lineno}")
            if isinstance(node, (ast.FunctionDef, ast.AsyncFunctionDef)):
                defaults = list(node.args.defaults) + [d for d in node.args.kw_defaults if d is not None]
                for d in defaults:
                    if isinstance(d, (ast.List, ast.Dict, ast.Set)):
                        bad_defaults.append(f"{rel}:{node.lineno} ({node.name})")
        for lineno, name in _unused_imports(f, rel):
            bad_imports.append((rel, lineno, name))
    assert bad_except == [], f"bare except handlers: {bad_except}"
    assert bad_defaults == [], f"mutable literal default arguments: {bad_defaults}"
    assert bad_imports == [], f"unused local imports: {bad_imports}"


def test_code_health_detectors_catch_violations(tmp_path):
    dirty = tmp_path / "dirty.py"
    dirty.write_bytes(b"\xef\xbb\xbfimport os\r\ndef f(x=[]):   \r\n\ttry:\r\n\t\tpass\r\n\texcept:\r\n\t\tpass")
    issues = _check_formatting(dirty)
    assert "UTF-8 BOM" in issues
    assert "CR/CRLF line ending" in issues
    assert "missing trailing newline" in issues
    assert "tab character" in issues
    assert any("trailing whitespace" in s for s in issues)

    clean_bad_ast = tmp_path / "bad_ast.py"
    clean_bad_ast.write_text("import json\ndef g(a={}, b=set()):\n    try:\n        return 1\n    except:\n        return 2\n", encoding="utf-8")
    assert _unused_imports(clean_bad_ast, "tmp/bad_ast.py") == [(1, "json")]

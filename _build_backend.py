"""零外部依赖的纯标准库 PEP 517 / PEP 660 构建后端：
- build_wheel：将 Furdf/furdf 打入包根，并将 motors / sensors / spec / blender_main.py / Furdf.py / Furdf.manifest 打入 furdf/_bundled/；
- build_editable：通过 .pth 直接指向源码树里的 Furdf/，不移动也不复制任何源码文件，完全离线可用。
"""
from __future__ import annotations

import base64
import csv
import hashlib
import io
import os
import re
import tarfile
import tomllib
import zipfile
from pathlib import Path

_ROOT = Path(__file__).resolve().parent
_TOOL = _ROOT / "Furdf"
_PKG = _TOOL / "furdf"
_BUNDLED_DIRS = ("motors", "sensors", "spec")
_BUNDLED_FILES = ("Furdf.manifest", "Furdf.py", "__main__.py", "blender_main.py")
_SKIP_NAMES = {"__pycache__", ".DS_Store", "_bundled"}
_SKIP_SUFFIXES = {".pyc", ".pyo", ".egg-info"}


def _project_meta() -> dict:
    data = tomllib.loads((_ROOT / "pyproject.toml").read_text(encoding="utf-8"))
    return dict(data["project"])


def _norm_dist(name: str) -> str:
    return re.sub(r"[-_.]+", "_", name).lower()


def _dist_info_name(meta: dict) -> str:
    return f"{_norm_dist(meta['name'])}-{meta['version']}.dist-info"


def _dist_info_files(meta: dict) -> dict[str, bytes]:
    lines = [
        "Metadata-Version: 2.1",
        f"Name: {meta['name']}",
        f"Version: {meta['version']}",
    ]
    if meta.get("description"):
        lines.append(f"Summary: {meta['description']}")
    if meta.get("requires-python"):
        lines.append(f"Requires-Python: {meta['requires-python']}")
    for dep in meta.get("dependencies") or ():
        lines.append(f"Requires-Dist: {dep}")
    readme_body = ""
    readme_rel = meta.get("readme")
    if isinstance(readme_rel, str) and (_ROOT / readme_rel).is_file():
        lines.append("Description-Content-Type: text/markdown")
        readme_body = (_ROOT / readme_rel).read_text(encoding="utf-8")
    metadata_txt = "\n".join(lines) + "\n\n" + readme_body
    wheel_txt = "\n".join([
        "Wheel-Version: 1.0",
        "Generator: furdf._build_backend",
        "Root-Is-Purelib: true",
        "Tag: py3-none-any",
        "",
    ])
    out: dict[str, bytes] = {
        "METADATA": metadata_txt.encode("utf-8"),
        "WHEEL": wheel_txt.encode("utf-8"),
        "top_level.txt": b"furdf\n",
    }
    scripts = meta.get("scripts") or {}
    if scripts:
        ep = ["[console_scripts]", *(f"{k} = {v}" for k, v in scripts.items()), ""]
        out["entry_points.txt"] = "\n".join(ep).encode("utf-8")
    return out


def _valid_file(path: Path, rel: Path) -> bool:
    return path.is_file() and not any(p in _SKIP_NAMES or p.endswith(".egg-info") for p in rel.parts) and path.suffix.lower() not in _SKIP_SUFFIXES


def _iter_package_files() -> list[tuple[str, Path]]:
    out: list[tuple[str, Path]] = []
    for src in sorted(_PKG.rglob("*")):
        rel = src.relative_to(_TOOL)
        if _valid_file(src, rel):
            out.append((rel.as_posix(), src))
    return out


def _iter_bundled_files() -> list[tuple[str, Path]]:
    out: list[tuple[str, Path]] = []
    for fname in _BUNDLED_FILES:
        src = _TOOL / fname
        if src.is_file():
            out.append((f"furdf/_bundled/{fname}", src))
    for dname in _BUNDLED_DIRS:
        folder = _TOOL / dname
        if not folder.is_dir():
            continue
        for src in sorted(folder.rglob("*")):
            rel = src.relative_to(_TOOL)
            if _valid_file(src, rel):
                out.append((f"furdf/_bundled/{rel.as_posix()}", src))
    return out


def _digest(data: bytes) -> str:
    b64 = base64.urlsafe_b64encode(hashlib.sha256(data).digest()).rstrip(b"=").decode("ascii")
    return f"sha256={b64}"


def _write_wheel(whl_path: Path, dist_info: str, payload: list[tuple[str, bytes]], meta_files: dict[str, bytes]) -> None:
    whl_path.parent.mkdir(parents=True, exist_ok=True)
    tmp_path = whl_path.with_name(f"{whl_path.name}.{os.getpid()}.tmp")
    rows: list[tuple[str, str, str]] = []
    try:
        with zipfile.ZipFile(tmp_path, "w", compression=zipfile.ZIP_DEFLATED) as zf:
            all_entries = [*payload, *((f"{dist_info}/{k}", v) for k, v in meta_files.items())]
            for arcname, data in all_entries:
                zinfo = zipfile.ZipInfo(arcname)
                zinfo.compress_type = zipfile.ZIP_DEFLATED
                zinfo.external_attr = 0o100644 << 16
                zf.writestr(zinfo, data)
                rows.append((arcname, _digest(data), str(len(data))))
            rec_arc = f"{dist_info}/RECORD"
            buf = io.StringIO()
            writer = csv.writer(buf, lineterminator="\n")
            for row in rows:
                writer.writerow(row)
            writer.writerow((rec_arc, "", ""))
            rinfo = zipfile.ZipInfo(rec_arc)
            rinfo.compress_type = zipfile.ZIP_DEFLATED
            rinfo.external_attr = 0o100644 << 16
            zf.writestr(rinfo, buf.getvalue().encode("utf-8"))
        os.replace(tmp_path, whl_path)
    finally:
        tmp_path.unlink(missing_ok=True)


def get_requires_for_build_wheel(config_settings=None) -> list[str]:
    return []


def get_requires_for_build_editable(config_settings=None) -> list[str]:
    return []


def get_requires_for_build_sdist(config_settings=None) -> list[str]:
    return []


def prepare_metadata_for_build_wheel(metadata_directory: str, config_settings=None) -> str:
    meta = _project_meta()
    dname = _dist_info_name(meta)
    dest = Path(metadata_directory) / dname
    dest.mkdir(parents=True, exist_ok=True)
    files = _dist_info_files(meta)
    rows: list[tuple[str, str, str]] = []
    for k, data in files.items():
        (dest / k).write_bytes(data)
        rows.append((f"{dname}/{k}", _digest(data), str(len(data))))
    buf = io.StringIO()
    writer = csv.writer(buf, lineterminator="\n")
    for row in rows:
        writer.writerow(row)
    writer.writerow((f"{dname}/RECORD", "", ""))
    (dest / "RECORD").write_text(buf.getvalue(), encoding="utf-8", newline="\n")
    return dname


prepare_metadata_for_build_editable = prepare_metadata_for_build_wheel


def build_wheel(wheel_directory: str, config_settings=None, metadata_directory=None) -> str:
    meta = _project_meta()
    dist_name = _norm_dist(meta["name"])
    whl_name = f"{dist_name}-{meta['version']}-py3-none-any.whl"
    payload = [(arc, src.read_bytes()) for arc, src in (*_iter_package_files(), *_iter_bundled_files())]
    _write_wheel(Path(wheel_directory) / whl_name, _dist_info_name(meta), payload, _dist_info_files(meta))
    return whl_name


def build_editable(wheel_directory: str, config_settings=None, metadata_directory=None) -> str:
    meta = _project_meta()
    dist_name = _norm_dist(meta["name"])
    whl_name = f"{dist_name}-{meta['version']}-0.editable-py3-none-any.whl"
    tool_str = str(_TOOL.resolve())
    pth_line = f"{tool_str}\n" if tool_str.isascii() else f"import sys; p = {tool_str!a}; p in sys.path or sys.path.append(p)\n"
    payload = [(f"__editable__.{dist_name}-{meta['version']}.pth", pth_line.encode("ascii"))]
    _write_wheel(Path(wheel_directory) / whl_name, _dist_info_name(meta), payload, _dist_info_files(meta))
    return whl_name


def build_sdist(sdist_directory: str, config_settings=None) -> str:
    meta = _project_meta()
    base = f"{_norm_dist(meta['name'])}-{meta['version']}"
    tar_name = f"{base}.tar.gz"
    out_path = Path(sdist_directory) / tar_name
    out_path.parent.mkdir(parents=True, exist_ok=True)
    with tarfile.open(out_path, "w:gz") as tf:
        for top in ("pyproject.toml", "_build_backend.py", "README.md"):
            p = _ROOT / top
            if p.is_file():
                tf.add(p, arcname=f"{base}/{top}")
        for src in sorted(_TOOL.rglob("*")):
            rel = src.relative_to(_ROOT)
            if _valid_file(src, rel):
                tf.add(src, arcname=f"{base}/{rel.as_posix()}")
    return tar_name

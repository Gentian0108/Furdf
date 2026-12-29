"""免 Fusion 直接导入 .step / .stp 装配体：通过外部装有 OpenCASCADE（OCP）的 Python 子进程提取装配树、解析圆柱面/平面、质量惯量与二进制 STL 网格缓存，并生成全套填写材料与初始配置骨架。纯标准库。"""
from __future__ import annotations

import hashlib
import json
import math
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

import furdf

from . import fill, launcher, mjcheck, step_materials, structure
from .diag import Diagnostics, FurdfError
from .step_probe_src import PROBE_SRC

__all__ = [
    "DEFAULT_STEP_DENSITY_G_CM3",
    "DEFAULT_STEP_MATERIAL",
    "DEFAULT_SURFACE_DEVIATION_MM",
    "E702_NO_OCP_HINT",
    "E702_NO_OCP_MSG",
    "ENV_STEP_PYTHON",
    "MAX_CYL_PER_BODY",
    "MAX_PLANE_PER_BODY",
    "PROBE_NAME",
    "PROBE_SRC",
    "TIMEOUT_S",
    "find_ocp_python",
    "import_step",
    "run_probe",
]

DEFAULT_STEP_DENSITY_G_CM3 = 1.0
DEFAULT_STEP_MATERIAL = "STEP 默认材料 (1.0 g/cm³)"
DEFAULT_SURFACE_DEVIATION_MM = 0.02
MAX_CYL_PER_BODY = 64
MAX_PLANE_PER_BODY = 32
TIMEOUT_S = 300.0
PROBE_NAME = "step_probe.py"
ENV_STEP_PYTHON = "FURDF_STEP_PYTHON"
_EMPTY_STL = 84

E702_NO_OCP_MSG = "没找到装了 OpenCASCADE（OCP）的 Python，无法直接导入 STEP 文件"
E702_NO_OCP_HINT = (
    "运行 pip install cadquery-ocp-novtk（或 cadquery-ocp），"
    "或设环境变量 FURDF_STEP_PYTHON 指向装有 OCP 的 Python；"
    "也可在 Fusion 里打开该 STEP 后运行 pull"
)

_UV_CANDIDATES: tuple[tuple[str, str], ...] = (
    ("cadquery-ocp", "3.11"),
    ("cadquery-ocp-novtk", "3.11"),
    ("cadquery-ocp", "3.12"),
    ("cadquery-ocp-novtk", "3.12"),
    ("cadquery-ocp", "3.13"),
    ("cadquery-ocp-novtk", "3.13"),
    ("cadquery-ocp", "3.10"),
    ("cadquery-ocp-novtk", "3.10"),
)

run_probe = mjcheck._run_polled


def _size_ok(path: Path, tri: int) -> bool:
    try:
        return path.is_file() and path.stat().st_size == _EMPTY_STL + 50 * tri
    except OSError:
        return False


def _write_json_atomic(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f"{path.name}.{os.getpid()}.tmp")
    try:
        with open(tmp, "w", encoding="utf-8") as fh:
            fh.write(json.dumps(data, ensure_ascii=False))
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def _write_manifest_atomic(path: Path, rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(f"{path.name}.{os.getpid()}.tmp")
    try:
        with open(tmp, "w", encoding="utf-8") as fh:
            for row in rows:
                fh.write(json.dumps(row, ensure_ascii=False) + "\n")
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def find_ocp_python(
    tried: list[str] | None = None,
    *,
    tick=None,
    run=None,
    find_py=None,
    which=shutil.which,
) -> list[str] | None:
    """查找装有 OpenCASCADE（OCP.STEPCAFControl）的 Python 命令前缀：
    1. 环境变量 FURDF_STEP_PYTHON
    2. mjcheck.find_python(module="OCP")
    3. 本机离线 uv 缓存环境（--offline 绝不访问网络）
    """
    run_fn = run_probe if run is None else run
    find_py_fn = mjcheck.find_python if find_py is None else find_py

    env_raw = (os.environ.get(ENV_STEP_PYTHON) or "").strip()
    if env_raw:
        exe = os.path.expanduser(env_raw)
        if tried is not None:
            tried.append(exe)
        try:
            r = run_fn([exe, "-c", "import OCP.STEPCAFControl"], timeout=mjcheck.FIND_TIMEOUT_S, tick=tick)
            code = r.returncode
        except (OSError, subprocess.SubprocessError):
            code = None
        if code == 0:
            return [exe]

    py = find_py_fn(module="OCP", tried=tried, tick=tick)
    if py is not None:
        return py

    uv_exe = which("uv")
    if uv_exe:
        for pkg, py_ver in _UV_CANDIDATES:
            cmd = [uv_exe, "run", "--offline", "--no-project", "--python", py_ver, "--with", pkg, "python"]
            try:
                r = run_fn([*cmd, "-c", "import OCP.STEPCAFControl"], timeout=mjcheck.FIND_TIMEOUT_S, tick=tick)
                code = r.returncode
            except (OSError, subprocess.SubprocessError):
                code = None
            if code == 0:
                return cmd

    return None


def _reusable_cached_structure(work: Path, data_id: str, surface_dev_mm: float) -> structure.Structure | None:
    struct_path = work / "cache" / "structure.json"
    meshes_dir = work / "cache" / "meshes"
    exp_path = meshes_dir / "export.json"
    manifest_path = meshes_dir / "manifest.jsonl"
    if not (struct_path.is_file() and exp_path.is_file() and manifest_path.is_file()):
        return None
    try:
        s = structure.load(struct_path)
        if s.document.data_id != data_id:
            return None
        exp = json.loads(exp_path.read_text(encoding="utf-8"))
        if (
            not isinstance(exp, dict)
            or exp.get("format") != "furdf.meshes"
            or exp.get("version") != 1
            or exp.get("complete") is not True
            or exp.get("fingerprint") != s.document.fingerprint
        ):
            return None
        by_key: dict[tuple[str, int], dict] = {}
        for line in manifest_path.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            row = json.loads(line)
            if not isinstance(row, dict):
                return None
            by_key[(str(row["key"]), int(row["body"]))] = row
    except (OSError, ValueError, KeyError, TypeError, FurdfError):
        return None

    for comp in s.components.values():
        for b in comp.bodies:
            row = by_key.get((comp.key, b.index))
            if row is None or row.get("revision") != comp.revision or row.get("mode") != "custom":
                return None
            dev = row.get("surface_deviation_mm")
            tri = row.get("tri")
            fname = row.get("file")
            if (
                not isinstance(dev, (int, float))
                or isinstance(dev, bool)
                or float(dev) > surface_dev_mm + 1e-12
                or not isinstance(tri, int)
                or isinstance(tri, bool)
                or (b.visible and tri <= 0)
                or not isinstance(fname, str)
                or not _size_ok(meshes_dir / fname, tri)
            ):
                return None
    return s


def _finalize_workspace(work: Path, tool: Path, s: structure.Structure, exported_count: int) -> dict:
    fill.write_materials(work, s, tool)
    fill.write_step_draft(work, s, tool)
    blender, _searched = launcher.find_blender(None)
    launcher.write_rerun_files(work, tool, None, blender)
    total_bodies = sum(len(c.bodies) for c in s.components.values())
    mat_info = step_materials.summarize_step_materials(s)
    return {
        "document": s.document.name,
        "work_dir": str(work),
        "instances": len(s.instances) - 1,
        "components": len(s.components),
        "bodies": total_bodies,
        "exported": exported_count,
        "blender": str(blender) if blender is not None else None,
        "xcaf_materials": mat_info["xcaf_bodies"],
        "inferred_materials": mat_info["inferred_parts"],
        "material_summary": mat_info["summary"],
    }


def import_step(
    step_path: str | Path,
    work_dir: str | Path,
    tool_dir: Path,
    diags: Diagnostics,
    *,
    mesh_max_dev_mm: float = 0.1,
    force: bool = False,
    find=None,
    run=None,
    tick=None,
    timeout_s: float = TIMEOUT_S,
) -> dict | None:
    """直接导入 .step / .stp 文件到 work_dir，生成与 Fusion 导出完全一致的 cache/structure.json、
    cache/meshes/*.stl + manifest.jsonl + export.json、全套填写材料、初始配置骨架 step_draft.toml 与 rerun 脚本。
    """
    if (
        isinstance(mesh_max_dev_mm, bool)
        or not isinstance(mesh_max_dev_mm, (int, float))
        or not math.isfinite(mesh_max_dev_mm)
        or mesh_max_dev_mm <= 0.0
    ):
        diags.error("E111", "", f"mesh_max_dev_mm 必须是大于 0 的有限数字，收到 {mesh_max_dev_mm!r}")
        return None

    raw_step = Path(step_path).expanduser()
    if not raw_step.exists():
        diags.error("E702", "", f"找不到 STEP 文件：{raw_step}", "检查 STEP 文件路径是否正确")
        return None
    if not raw_step.is_file():
        diags.error("E702", "", f"STEP 路径不是文件：{raw_step}", "传入 .step 或 .stp 文件的路径")
        return None

    step = raw_step.resolve()
    sha = hashlib.sha1()
    size_bytes = 0
    try:
        with open(step, "rb") as fh:
            while chunk := fh.read(1024 * 1024):
                sha.update(chunk)
                size_bytes += len(chunk)
    except OSError as e:
        diags.error("E702", "", f"读不了 STEP 文件：{step}（{e.strerror or e}）", "检查文件读取权限")
        return None
    if size_bytes == 0:
        diags.error("E701", "", f"STEP 文件是空的：{step}", "检查导出的 STEP 文件是否完整")
        return None

    step_sha1 = sha.hexdigest()
    data_id = f"step:{step_sha1}"
    revision = step_sha1[:12]
    surface_dev_mm = min(DEFAULT_SURFACE_DEVIATION_MM, 0.2 * float(mesh_max_dev_mm))
    work = Path(work_dir).expanduser().resolve()
    tool = Path(tool_dir).expanduser().resolve()
    doc_name = step.stem or step.name

    if not force:
        cached = _reusable_cached_structure(work, data_id, surface_dev_mm)
        if cached is not None:
            try:
                return _finalize_workspace(work, tool, cached, exported_count=0)
            except OSError as e:
                diags.error("E702", "", f"写不了工作文件夹：{e.filename or work}（{e.strerror or e}）", "检查工作文件夹权限")
                return None

    find_fn = find_ocp_python if find is None else find
    run_fn = run_probe if run is None else run
    tried: list[str] = []
    py = find_fn(tried=tried, tick=tick)
    if py is None:
        diags.error("E702", "", E702_NO_OCP_MSG, E702_NO_OCP_HINT)
        return None

    with tempfile.TemporaryDirectory(prefix="furdf_step_") as tmp_str:
        stage = Path(tmp_str)
        probe_path = stage / PROBE_NAME
        args_path = stage / "step_args.json"
        out_path = stage / "step_result.json"
        stage_meshes = stage / "meshes"
        stage_meshes.mkdir(parents=True, exist_ok=True)

        probe_args = {
            "step_path": str(step),
            "meshes_dir": str(stage_meshes),
            "doc_name": doc_name,
            "data_id": data_id,
            "revision": revision,
            "surface_deviation_mm": surface_dev_mm,
            "density_g_cm3": DEFAULT_STEP_DENSITY_G_CM3,
            "default_material": DEFAULT_STEP_MATERIAL,
            "max_cyl": MAX_CYL_PER_BODY,
            "max_plane": MAX_PLANE_PER_BODY,
            "structure_version": structure.VERSION,
            "tool_version": furdf.__version__,
        }
        probe_path.write_text(PROBE_SRC, encoding="utf-8")
        args_path.write_text(json.dumps(probe_args, ensure_ascii=False, indent=1), encoding="utf-8")

        try:
            r = run_fn([*py, str(probe_path), str(args_path), str(out_path)], cwd=stage, timeout=timeout_s, tick=tick)
        except subprocess.TimeoutExpired as e:
            tail = mjcheck._tail(e.stderr)
            detail = " | ".join(mjcheck.hide_home(x) for x in tail)
            diags.error(
                "E702",
                "",
                f"导入 STEP 超时（{timeout_s:g} 秒）" + (f"：{detail}" if detail else ""),
                "STEP 装配体过大或几何拓扑异常；可调大 mesh_max_dev_mm 或在 Fusion 里打开后运行 pull",
            )
            return None
        except (OSError, subprocess.SubprocessError) as e:
            diags.error("E702", "", f"启动 OpenCASCADE 导入子进程失败：{mjcheck.hide_home(str(e))}")
            return None

        if r.returncode != 0:
            tail = mjcheck._tail(r.stderr)
            detail = " | ".join(mjcheck.hide_home(x) for x in tail)
            diags.error(
                "E702",
                "",
                f"OpenCASCADE 导入脚本退出码 {r.returncode}" + (f"：{detail}" if detail else ""),
                "检查 STEP 文件是否损坏，或装有 OCP 的 Python 环境是否完整",
            )
            return None

        try:
            res = json.loads(out_path.read_text(encoding="utf-8"))
        except (OSError, ValueError) as e:
            diags.error("E702", "", f"OpenCASCADE 导入脚本没有写出合法结果：{mjcheck.hide_home(str(e))}")
            return None

        if not isinstance(res, dict):
            diags.error("E701", "", "OpenCASCADE 导入结果不是 JSON 对象")
            return None

        if res.get("status") != "ok":
            code = str(res.get("code") or "E701")
            if code not in ("E701", "E702"):
                code = "E701"
            msg = mjcheck.hide_home(str(res.get("message") or "解析 STEP 文件失败"))
            diags.error(code, "", msg, "确认文件是有效的 STEP（AP203 / AP214 / AP242）三维模型")
            return None

        raw_structure = res.get("structure")
        manifest_rows = res.get("manifest")
        if not isinstance(raw_structure, dict) or not isinstance(manifest_rows, list):
            diags.error("E701", "", "OpenCASCADE 导入返回的结构或网格清单缺失")
            return None

        try:
            raw_structure["tool_version"] = furdf.__version__
            raw_structure["document"]["fingerprint"] = structure.fingerprint(raw_structure)
            s = structure.loads(raw_structure)
        except FurdfError as e:
            diags.extend(e.diagnostics)
            return None
        except (KeyError, TypeError, ValueError) as e:
            diags.error("E701", "", f"STEP 导入生成的结构清单不合法：{e!r}")
            return None

        expected_bodies = [(c.key, b.index, b.visible) for c in s.components.values() for b in c.bodies]
        by_key: dict[tuple[str, int], dict] = {}
        for row in manifest_rows:
            if not isinstance(row, dict) or "key" not in row or "body" not in row or not isinstance(row.get("file"), str):
                diags.error("E707", "", "STEP 导入生成的网格清单条目不完整")
                return None
            tri = row.get("tri")
            if not isinstance(tri, int) or isinstance(tri, bool) or tri < 0:
                diags.error("E707", "", f"STEP 导入生成的网格三角形计数非法：{tri!r}")
                return None
            staged_stl = stage_meshes / row["file"]
            if not _size_ok(staged_stl, tri):
                diags.error("E707", "", f"STEP 导入生成的二进制 STL 大小异常：{row['file']}")
                return None
            by_key[(str(row["key"]), int(row["body"]))] = row

        for ckey, bidx, vis in expected_bodies:
            got_row = by_key.get((ckey, bidx))
            if got_row is None or (vis and got_row["tri"] <= 0):
                diags.error("E707", "", f"STEP 导入缺少实体 ({ckey}, {bidx}) 的有效三角形网格")
                return None

        try:
            cache_dir = work / "cache"
            meshes_dir = cache_dir / "meshes"
            meshes_dir.mkdir(parents=True, exist_ok=True)
            keep_files = {str(r["file"]) for r in manifest_rows}
            for old_stl in meshes_dir.glob("*.stl"):
                if old_stl.name not in keep_files:
                    old_stl.unlink(missing_ok=True)
            for row in manifest_rows:
                fname = str(row["file"])
                src_stl = stage_meshes / fname
                dst_tmp = meshes_dir / f"{fname}.{os.getpid()}.tmp"
                shutil.copyfile(src_stl, dst_tmp)
                os.replace(dst_tmp, meshes_dir / fname)

            _write_manifest_atomic(meshes_dir / "manifest.jsonl", manifest_rows)
            _write_json_atomic(
                meshes_dir / "export.json",
                {
                    "format": "furdf.meshes",
                    "version": 1,
                    "complete": True,
                    "fingerprint": s.document.fingerprint,
                    "count": len(manifest_rows),
                },
            )
            structure.save(s, cache_dir / "structure.json")
            return _finalize_workspace(work, tool, s, exported_count=len(manifest_rows))
        except OSError as e:
            diags.error(
                "E702",
                "",
                f"写入 STEP 导入缓存或填写材料失败：{e.filename or work}（{e.strerror or e}）",
                "检查目标工作文件夹权限与剩余空间",
            )
            return None

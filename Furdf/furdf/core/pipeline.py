"""离线流程：步骤登记、按顺序运行、指纹跳过、lock，以及核心层的 plan / model / urdf 三步。纯标准库。

规则见计划 0 §9.17；文件格式见 §8.4（mesh_stats.json）、§8.6（lock、stamps.json）。
"""
import hashlib
import json
import math
import os
import time
import tomllib
import xml.etree.ElementTree as ET
from collections.abc import Callable
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

import furdf
from . import config, launcher, meshplan, model, report, resolve, sensor_lib, structure, urdf
from .diag import Diagnostics, FurdfError, Level, fail

STEP_ORDER = ("plan", "mesh", "model", "urdf", "preview", "fk_check", "render", "overlap", "report")
BLENDER_STEPS = ("mesh", "preview", "fk_check", "render", "overlap")
LOCK_FRESH_S = 30.0


def _noop(*_args) -> None:
    pass


@dataclass
class BuildContext:
    config_path: Path
    work_dir: Path
    cache_dir: Path
    build_dir: Path
    output_dir: Path
    tool_dir: Path
    diags: Diagnostics
    in_blender: bool
    progress: Callable[[str, int, int, str], None] = field(default=_noop)
    failed_step: str | None = None


@dataclass
class Step:
    name: str
    run: Callable[[BuildContext], None]
    inputs: Callable[[BuildContext], list[Path | str]]
    needs_blender: bool = False
    outputs: Callable[[BuildContext], list[Path]] | None = None


_STEPS: dict[str, Step] = {}
_HOOKS: list[Callable[[], None]] = []


def register(step: Step) -> None:
    _STEPS[step.name] = step


def registered() -> dict[str, Step]:
    return dict(_STEPS)


def reset() -> None:
    _STEPS.clear()
    _HOOKS.clear()


def add_run_hook(fn: Callable[[], None]) -> None:
    if fn not in _HOOKS:
        _HOOKS.append(fn)


def _robot_table(config_path: Path) -> dict:
    """静默读配置里的 [robot] 表；读不了就当空表（报错留给 plan 步骤）。"""
    try:
        data = tomllib.loads(Path(config_path).read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return {}
    r = data.get("robot")
    return r if isinstance(r, dict) else {}


def make_context(config_path: Path, tool_dir: Path, in_blender: bool) -> BuildContext:
    config_path = Path(config_path)
    work_dir = config_path.parent
    out = _robot_table(config_path).get("output")
    output = Path(out).expanduser() if isinstance(out, str) and out else Path(".")
    cache_dir = work_dir / "cache"
    return BuildContext(config_path, work_dir, cache_dir, cache_dir / "build", work_dir / output, Path(tool_dir), Diagnostics(), in_blender)


# ---------------------------------------------------------------- 指纹、stamps、lock

def _fingerprint(items: list[Path | str]) -> str:
    h = hashlib.sha1()
    for it in items:
        if isinstance(it, Path):
            try:
                body = hashlib.sha1(it.read_bytes()).hexdigest()
            except OSError:
                body = "missing"
            h.update(f"{it}\n{body}\n".encode("utf-8"))
        else:
            h.update(f"{it}\n".encode("utf-8"))
    return h.hexdigest()


def _read_stamps(path: Path) -> dict:
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def _write_stamps(path: Path, stamps: dict) -> None:
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(stamps, ensure_ascii=False, indent=1), encoding="utf-8")
    os.replace(tmp, path)


def _touch(path: Path) -> None:
    try:
        os.utime(path, None)
    except OSError:
        pass


def _count_errors(diags: Diagnostics) -> int:
    return sum(1 for i in diags.items if i.level is Level.ERROR)


def _run_step(step: Step, ctx: BuildContext) -> None:
    try:
        step.run(ctx)
    except FurdfError as e:
        ctx.diags.extend(e.diagnostics)
    except OSError as e:
        _report_os_error(ctx, e)


def _report_os_error(ctx: BuildContext, e: OSError) -> None:
    path = e.filename if e.filename is not None else ""
    ctx.diags.error("E702", "", f"写不了 {path}（{e.strerror or str(e)}）", "检查输出文件夹路径和权限")


def run_pipeline(ctx: BuildContext, until: str | None = None, force: bool = False) -> bool:
    if until is not None and until not in STEP_ORDER:
        raise ValueError(f"until 必须是 {STEP_ORDER} 之一：{until}")
    names = STEP_ORDER if until is None else STEP_ORDER[:STEP_ORDER.index(until) + 1]
    n = len(names)
    if until in BLENDER_STEPS and until not in _STEPS:
        ctx.diags.error("E705", "", f"--until {until} 要在 Blender 里运行，这里没有这一步", "用 Blender 运行，或者换一个不需要 Blender 的步骤")
        return False
    lock = ctx.build_dir / "lock"
    try:
        ctx.build_dir.mkdir(parents=True, exist_ok=True)
    except OSError as e:
        _report_os_error(ctx, e)
        return False
    try:
        age = time.time() - lock.stat().st_mtime
    except OSError:
        age = None
    if age is not None and age < LOCK_FRESH_S:
        ctx.diags.error("E704", "", f"已有一个构建在跑（{lock} 的修改时间在 {LOCK_FRESH_S:.0f} 秒内）", "等它结束；如果确定没有在跑，30 秒后再试")
        return False
    mine = json.dumps({"pid": os.getpid(), "started": time.time()})
    try:
        lock.write_text(mine, encoding="utf-8")
    except OSError as e:
        _report_os_error(ctx, e)
        return False
    try:
        for hook in list(_HOOKS):
            hook()
        stamps_path = ctx.build_dir / "stamps.json"
        stamps = _read_stamps(stamps_path)
        outer = ctx.progress
        failed: str | None = None
        for i, name in enumerate(names, 1):
            outer(name, i - 1, n, "开始")
            _touch(lock)
            step = _STEPS.get(name)
            if step is None:
                ctx.diags.info("I703", "", f"步骤 {name} 没有登记，已跳过")
                outer(name, i, n, "没有登记，跳过")
                continue
            if step.needs_blender and not ctx.in_blender:
                ctx.diags.error("E705", "", f"步骤 {name} 需要在 Blender 里运行", "用 Blender 运行（blender -b -P blender_main.py）")
                failed = name
                break
            fp = _fingerprint([*step.inputs(ctx), furdf.__version__])  # 版本号进每一步的指纹：升级工具后全部重跑
            outs = step.outputs(ctx) if step.outputs is not None else []
            if not force and stamps.get(name, {}).get("inputs") == fp and all(Path(p).exists() for p in outs):
                outer(name, i, n, "跳过：输入没变")
                if name == "report":
                    _report_skipped(ctx)
                continue

            def wrapped(_name: str, _k: int, _total: int, msg: str, _i=i, _outer=outer) -> None:
                _outer(_name, _i - 1, n, msg)
                _touch(lock)

            before = _count_errors(ctx.diags)
            ctx.progress = wrapped
            try:
                _run_step(step, ctx)
            finally:
                ctx.progress = outer
            if _count_errors(ctx.diags) > before:
                failed = name
                stamps.pop(name, None)  # 失败的步骤不留旧戳，下次一定重跑
                _write_stamps(stamps_path, stamps)
                break
            stamps[name] = {"inputs": fp, "at": datetime.now().isoformat(timespec="seconds")}
            _write_stamps(stamps_path, stamps)
            outer(name, i, n, "完成")
        if failed is None:
            return True
        report = _STEPS.get("report")
        if report is not None and until in (None, "report") and failed != "report":
            ctx.failed_step = failed
            _run_step(report, ctx)
        return False
    finally:
        try:
            if lock.read_text(encoding="utf-8") == mine:
                lock.unlink()
        except OSError:
            pass


# ---------------------------------------------------------------- 核心层的三步

def _calib_files(ctx: BuildContext) -> list[Path]:
    files = [ctx.work_dir / "calib.toml"]
    c = _robot_table(ctx.config_path).get("calib")
    if isinstance(c, str) and c:
        p = Path(c).expanduser()
        files.append(p if p.is_absolute() else ctx.work_dir / p)
    return files


def _extra_xml_path(ctx: BuildContext) -> Path | None:
    x = _robot_table(ctx.config_path).get("extra_xml")
    if isinstance(x, str) and x:
        p = Path(x).expanduser()
        return p if p.is_absolute() else ctx.work_dir / p
    return None


EXTRA_ROOT = "furdf_extra"


def read_extra_xml(path: Path, diags: Diagnostics) -> str | None:
    """读附加 XML 并检查能解析（外面包一层根元素）；成功返回原文（去掉 BOM），出错报 E702 / E802 返回 None。"""
    try:
        text = Path(path).read_text(encoding="utf-8-sig")
    except UnicodeDecodeError:
        diags.error("E802", "robot.extra_xml", f"附加 XML 不是 UTF-8：{path}", "用 UTF-8 编码保存这个文件")
        return None
    except OSError as e:
        diags.error("E702", "robot.extra_xml", f"读不了附加 XML：{path}（{e.strerror or e}）", "检查 extra_xml 写的路径")
        return None
    try:
        root = ET.fromstring(f"<{EXTRA_ROOT}>\n{text}\n</{EXTRA_ROOT}>")
    except ET.ParseError as e:
        line, col = getattr(e, "position", (2, 0))
        line = min(max(line - 1, 1), max(len(text.splitlines()), 1))  # 外面包的那一行不算；没闭合的元素会报到外壳的结尾行，夹回文件最后一行
        hint = "去掉开头的 <?xml …?> 声明" if text.lstrip().startswith("<?xml") else "检查标签是否成对、属性是否加了引号"
        diags.error("E802", "robot.extra_xml", f"附加 XML 解析不了（第 {line} 行第 {col + 1} 列）：{e}", hint)
        return None
    if any(child.tag == "robot" for child in root):
        diags.error("E802", "robot.extra_xml", f"附加 XML 里有一整个 <robot>：{path}", "附加 XML 只放 <robot> 里面的元素，不要再包一层 <robot>")
        return None
    return text


def _plan_inputs(ctx: BuildContext) -> list[Path | str]:
    meshes = ctx.cache_dir / "meshes"
    items: list[Path | str] = [ctx.config_path, *_calib_files(ctx), ctx.cache_dir / "structure.json"]
    extra = _extra_xml_path(ctx)
    if extra is not None:
        items.append(extra)
    for d in (ctx.tool_dir / "sensors", ctx.work_dir / "sensors"):
        items.extend(sorted(d.glob("*.toml")) if d.is_dir() else [])
    items += [meshes / "export.json", meshes / "manifest.jsonl"]
    return items


def _plan_run(ctx: BuildContext) -> None:
    d = Diagnostics()
    try:
        _plan_body(ctx, d)
    finally:
        ctx.diags.extend(d)


def _plan_body(ctx: BuildContext, d: Diagnostics) -> None:
    cfg = config.load_config(ctx.config_path, d)
    if cfg is None:
        return
    st = structure.load(ctx.cache_dir / "structure.json")
    library = sensor_lib.load_library(ctx.tool_dir / "sensors", ctx.work_dir / "sensors", d)
    calib_path = Path(cfg.robot.calib) if cfg.robot.calib else ctx.work_dir / "calib.toml"
    calib = config.load_calib(calib_path, d) if (cfg.robot.calib or calib_path.exists()) else []
    res = resolve.resolve_plan(cfg, st, library, calib, d)
    if res is None:
        return
    plan = res.plan
    if cfg.robot.extra_xml is not None:
        plan.extra_xml = read_extra_xml(Path(cfg.robot.extra_xml), d)
        if plan.extra_xml is None:
            return
    meshes_dir = ctx.cache_dir / "meshes"
    if (meshes_dir / "manifest.jsonl").exists() or (meshes_dir / "export.json").exists():
        manifest = meshplan.load_manifest(meshes_dir, d)
        if manifest is None or not meshplan.check_cache(meshes_dir, manifest, st, plan.mesh_max_dev_mm, d):
            return
        plan.meshes = meshplan.plan_meshes(st, res.owner, manifest, res.ground_targets, d)
        if d.has_errors:
            return
    else:
        d.info("I704", "", "还没有网格缓存，这次不出网格", "在 Fusion 里导出网格缓存后再构建")
    for link in plan.links:
        plan.meshes.setdefault(link.name, [])
    meshplan.assign_colors(plan.links)
    plan.diagnostics = d
    ctx.build_dir.mkdir(parents=True, exist_ok=True)
    model.save_plan(plan, ctx.build_dir / "plan.json")


def _read_ground_lowest(path: Path) -> float | None:
    try:
        text = path.read_text(encoding="utf-8")
    except FileNotFoundError:
        return None
    except UnicodeDecodeError:
        raise fail("E701", "", f"{path.name} 不是 UTF-8：{path}", "删掉 cache/build 后重新构建") from None
    except OSError as e:
        raise fail("E702", "", f"读不了文件：{path}（{e.strerror}）") from None
    try:
        data = json.loads(text)
        ok = data["format"] == "furdf.mesh_stats" and type(data["version"]) is int and data["version"] == 1
        low = data["ground_lowest_mm"]
        ok = ok and (low is None or (isinstance(low, (int, float)) and not isinstance(low, bool) and math.isfinite(low)))
    except (ValueError, KeyError, TypeError):
        ok = False
    if not ok:
        raise fail("E701", "", f"{path.name} 的格式或版本不符：要 furdf.mesh_stats 版本 1，并带有限数字或 null 的 ground_lowest_mm", "删掉 cache/build 后重新构建")
    return None if low is None else float(low)


def _model_run(ctx: BuildContext) -> None:
    plan = model.load_plan(ctx.build_dir / "plan.json")
    lowest = _read_ground_lowest(ctx.build_dir / "mesh_stats.json")
    d = Diagnostics()
    m = resolve.finish_model(plan, lowest, d)
    ctx.diags.extend(d)
    if m is None:
        return
    m.plan.diagnostics.extend(d)
    model.save_model(m, ctx.build_dir / "model.json")


def _urdf_run(ctx: BuildContext) -> None:
    urdf.write_urdf(model.load_model(ctx.build_dir / "model.json"), ctx.output_dir)


def _urdf_outputs(ctx: BuildContext) -> list[Path]:
    try:
        robot = json.loads((ctx.build_dir / "model.json").read_text(encoding="utf-8"))["plan"]["robot"]
    except (OSError, ValueError, KeyError, TypeError):
        return []
    return [ctx.output_dir / f"{robot}.urdf"] if isinstance(robot, str) else []


def _report_inputs(ctx: BuildContext) -> list[Path | str]:
    renders = ctx.output_dir / "renders"
    names = sorted(p.name for p in renders.glob("*.png")) if renders.is_dir() else []
    return [ctx.build_dir / "model.json", ctx.build_dir / "mesh_stats.json", ctx.build_dir / "fk_check.json", ctx.build_dir / "overlap.json", "\n".join(names)]


def _report_run(ctx: BuildContext) -> None:
    try:
        r = report.build_report(ctx.build_dir, ctx.output_dir, ctx.diags if ctx.failed_step else None, ctx.failed_step)
        report.write_report(r, ctx.output_dir)
    except (FurdfError, OSError):
        raise
    except Exception as e:  # 报告自己出了意外：记一条问题，不让它盖掉原来的构建错误
        ctx.diags.error("E701", "", f"生成检查报告时出了意外：{type(e).__name__}：{e}", "把 cache/build 里的中间文件连同这条消息一起反馈")
        return
    ctx.diags.extend(report.new_diagnostics(r))
    if launcher.read_status(ctx.build_dir) is not None:
        launcher.write_status(ctx.build_dir, summary=report.summary_text(r))
    if ctx.failed_step:  # 出错补跑不走指纹：删掉旧戳，下次成功构建时一定重写报告，不留着这次的失败报告
        stamps = _read_stamps(ctx.build_dir / "stamps.json")
        if stamps.pop("report", None) is not None:
            _write_stamps(ctx.build_dir / "stamps.json", stamps)


def _report_skipped(ctx: BuildContext) -> None:
    """报告步骤因输入没变而跳过时，摘要仍要写进状态文件（弹窗显示的是它）；读不了就留空，不抛错。"""
    try:
        if launcher.read_status(ctx.build_dir) is not None:
            r = json.loads((ctx.output_dir / "report.json").read_text(encoding="utf-8"))
            launcher.write_status(ctx.build_dir, summary=report.summary_text(r))
    except Exception:
        pass


def register_core_steps() -> None:
    register(Step("plan", _plan_run, _plan_inputs, False, lambda c: [c.build_dir / "plan.json"]))
    register(Step("model", _model_run, lambda c: [c.build_dir / "plan.json", c.build_dir / "mesh_stats.json"], False,
                  lambda c: [c.build_dir / "model.json"]))
    register(Step("urdf", _urdf_run, lambda c: [c.build_dir / "model.json", str(c.output_dir)], False, _urdf_outputs))

    register(Step("report", _report_run, _report_inputs, False, lambda c: [c.output_dir / "report.md", c.output_dir / "report.json"]))

"""命令行：build、check、compare、calib-add。纯标准库。

分派、找配置、退出码见计划 0 §5、§9.17。运行方式：python -m furdf.core.cli <子命令> …
"""
import argparse
import json
import os
import sys
import time
import tomllib
import traceback
import xml.etree.ElementTree as ET
from collections.abc import Sequence
from pathlib import Path

from . import calib, config, doctor, fill, fusion_mcp, launcher, model, pipeline, selftest, step_import, structure, urdf
from .config import FOOTPRINT_LINK
from .diag import Diagnostics, FurdfError

SUBCOMMANDS = ("build", "check", "compare", "calib-add", "selftest", "materials", "pull", "import-step", "doctor", "install-fusion")
ALL_SUBCOMMANDS = ("build", "check", "compare", "calib-add", "selftest", "materials", "pull", "import-step", "doctor", "install-fusion")
EXCLUDED_TOML = ("calib.toml", "config_template.toml", fill.STEP_DRAFT_TOML)
DRAFT_TOML = fill.DRAFT_TOML
STEP_DRAFT_TOML = fill.STEP_DRAFT_TOML
ACTIVE_STEP = {"revolute": 0.5, "continuous": 0.5, "prismatic": 0.05}  # compare frames 的第二个姿态：转动弧度、滑动米


def tool_dir() -> Path:
    return doctor.resolve_tool_dir()


def in_blender() -> bool:
    return "bpy" in sys.modules


# ---------------------------------------------------------------- 找配置（计划 0 §5）

def _robot_table(path: Path) -> dict | None:
    """含 [robot] 表就返回它；读不了或 TOML 语法坏返回 None。"""
    try:
        data = tomllib.loads(Path(path).read_text(encoding="utf-8-sig"))
    except (OSError, ValueError):
        return None
    r = data.get("robot")
    return r if isinstance(r, dict) else None


def find_config(config_arg: str | None, work_arg: str | None, diags: Diagnostics) -> Path | None:
    if config_arg:
        return Path(config_arg).expanduser().resolve()
    work = Path(work_arg or ".").expanduser().resolve()
    try:
        rerun = json.loads((work / "cache" / "rerun.json").read_text(encoding="utf-8"))
        recorded = rerun.get("config") if isinstance(rerun, dict) else None
    except (OSError, ValueError):
        recorded = None
    if isinstance(recorded, str) and recorded:
        p = work / Path(recorded).expanduser()
        if p.is_file() and (p.name not in (DRAFT_TOML, STEP_DRAFT_TOML) or p.parent.resolve() != work):
            return p
    try:
        candidates = sorted(p for p in work.glob("*.toml") if p.is_file() and p.name not in EXCLUDED_TOML and _robot_table(p) is not None)
    except OSError:
        candidates = []
    real_configs = [p for p in candidates if p.name != DRAFT_TOML]
    drafts = [p for p in candidates if p.name == DRAFT_TOML]
    if len(real_configs) == 1:
        return real_configs[0]
    if len(real_configs) > 1:
        diags.error("E702", "", f"在 {work} 里有多个候选配置，不知道用哪个", "用 --config 指定其中一个", [p.name for p in real_configs])
        return None
    if len(drafts) == 1:
        return drafts[0]
    diags.error("E702", "", f"在 {work} 里找不到配置文件（含 [robot] 表的 .toml）", "用 --config 指定，或把配置放进这个文件夹")
    return None


# ---------------------------------------------------------------- 输出

def _finish(diags: Diagnostics) -> int:
    """打印诊断和「N 个错误，M 个警告」，返回退出码。"""
    items = diags.items
    errors = sum(1 for i in items if i.level.value == "error")
    warnings = sum(1 for i in items if i.level.value == "warning")
    print(diags.format_text())
    print(f"{errors} 个错误，{warnings} 个警告")
    return 1 if errors else 0


def _add_location(p: argparse.ArgumentParser) -> None:
    p.add_argument("--config", help="配置文件路径")
    p.add_argument("--work", help="工作文件夹（默认当前目录）")


def _context(args: argparse.Namespace, diags: Diagnostics) -> pipeline.BuildContext | None:
    cfg_path = find_config(args.config, args.work, diags)
    if cfg_path is None:
        return None
    if not cfg_path.is_file():
        diags.error("E702", "", f"找不到配置文件：{cfg_path}", "检查 --config 或 --work 的路径")
        return None
    ctx = pipeline.make_context(cfg_path, tool_dir(), in_blender())
    ctx.diags.extend(diags)
    return ctx


# ---------------------------------------------------------------- build / check

def _cmd_build(argv: Sequence[str]) -> int:
    p = argparse.ArgumentParser(prog="furdf build", description="跑整个离线流程")
    _add_location(p)
    p.add_argument("--force", action="store_true", help="忽略指纹，每一步都重跑")
    p.add_argument("--until", choices=pipeline.STEP_ORDER, help="跑到这一步为止（含）")
    args = p.parse_args(argv)
    diags = Diagnostics()
    ctx = _context(args, diags)
    if ctx is None:
        return _finish(diags)
    build_dir = ctx.build_dir
    try:
        launcher.reset_status(build_dir, pid=os.getpid(), state="running", message="开始构建")
        if ctx.in_blender and selftest.needed():
            launcher.write_status(build_dir, step="selftest", message="首次运行：环境自检")
            ok = selftest.ensure(tool_dir(), ctx.diags, progress=lambda s, k, n, m: launcher.write_status(
                build_dir, step="selftest", message=f"环境自检：{s} {m}", heartbeat=time.time()))
            if not ok:
                _finish(ctx.diags)
                launcher.write_status(build_dir, state="error", error=ctx.diags.format_text(), heartbeat=time.time())
                return 1
        inner = ctx.progress

        def report(step: str, done: int, total: int, message: str) -> None:
            inner(step, done, total, message)
            launcher.write_status(build_dir, step=step, done=done, total=total, message=message, heartbeat=time.time())

        ctx.progress = report
        ctx.say = lambda text: print(text, flush=True)
        ok = pipeline.run_pipeline(ctx, until=args.until, force=args.force)
        code = _finish(ctx.diags)
        code = code if ok else 1
        if code == 0:
            launcher.write_status(build_dir, state="ok", error=None, heartbeat=time.time())
        else:
            launcher.write_status(build_dir, state="error", error=ctx.diags.format_text(), heartbeat=time.time())
        return code
    except Exception:
        tb = traceback.format_exc()
        print(tb, file=sys.stderr)
        launcher.write_status(build_dir, state="error", error="\n".join(tb.splitlines()[-20:]), heartbeat=time.time())
        return 1


def _cmd_check(argv: Sequence[str]) -> int:
    p = argparse.ArgumentParser(prog="furdf check", description="强制重跑 plan，打印全部问题，不写成品")
    _add_location(p)
    args = p.parse_args(argv)
    diags = Diagnostics()
    ctx = _context(args, diags)
    if ctx is None:
        return _finish(diags)
    ok = pipeline.run_pipeline(ctx, until="plan", force=True)
    if ok and not ctx.diags.has_errors:  # plan 没做成时，plan.json 是上一次的，不能拿来数
        _print_claims(ctx)
    code = _finish(ctx.diags)
    return code if ok else 1


def _print_claims(ctx: pipeline.BuildContext) -> None:
    """每个 link 认领了几个实体；空 link（0）和认领得太多的 link 在这里一眼就看得出。放在诊断之前，最后一行仍是「N 个错误，M 个警告」。"""
    try:
        plan = model.load_plan(ctx.build_dir / "plan.json")
    except (OSError, ValueError, KeyError, FurdfError):
        return
    print("每个 link 认领的实体数：")
    for link in plan.links:
        print(f"  {link.name}：{plan.claims.per_link.get(link.name, 0)}")


# ---------------------------------------------------------------- compare

def _read_doc(path: Path, what: str, diags: Diagnostics) -> urdf.UrdfDoc | None:
    try:
        return urdf.read_urdf(path)
    except OSError as e:
        diags.error("E702", "", f"读不了{what}：{path}（{e.strerror or e}）", "检查路径" if what != "本次的 URDF" else "先构建一次")
    except (ET.ParseError, AttributeError, ValueError, KeyError) as e:
        diags.error("E701", "", f"{what} {path.name} 不是合法的 URDF：{e}", "检查文件内容")
    return None


def _print_table(header: Sequence[str], rows: Sequence[Sequence[str]]) -> None:
    widths = [max(len(h), *(len(r[k]) for r in rows)) if rows else len(h) for k, h in enumerate(header)]
    print("  ".join(h.ljust(w) for h, w in zip(header, widths)).rstrip())
    for r in rows:
        print("  ".join(c.ljust(w) for c, w in zip(r, widths)).rstrip())


def _names_match(ours: set[str], theirs: set[str], what: str, diags: Diagnostics) -> bool:
    """同名检查（计划 0 §9.17）：没有任何同名的 → E711 并返回 False；只对上一部分 → 照比，另记一条 W703。"""
    if not ours and what == "带质量的 link":
        diags.error("E711", "", "我们这份 URDF 里一个 <inertial> 都没有，没有质量可比",
                    "结构清单是旧版本生成的：在 Fusion 里重新运行 Furdf，选「否（只生成填写材料）」拿到版本 2 的结构清单再构建，或在配置里写质量规则（[[mass]]）")
        return False
    if not ours & theirs:
        diags.error("E711", "", f"两边没有任何同名的{what}，比不了（参考里有：{'、'.join(sorted(theirs)) or '无'}；我们有：{'、'.join(sorted(ours)) or '无'}）",
                    f"把配置里的{what}名改成和参考 URDF 一样，再构建、再比")
        return False
    extra_ref, extra_ours = sorted(theirs - ours), sorted(ours - theirs)
    if extra_ref or extra_ours:
        diags.warn("W703", "", f"有{what}对不上名字，没比：参考里多的：{'、'.join(extra_ref) or '无'}；我们多的：{'、'.join(extra_ours) or '无'}",
                   f"要比的话，把两边的{what}名改成一样")
    return True


def _over(kind: str, name: str, checks: Sequence[tuple[str, float, float, str]]) -> str | None:
    """一行里超过容差的几项写成一句；都在容差内返回 None。"""
    bad = [f"{what} {value:.4f} > {tol:g} {unit}" for what, value, tol, unit in checks if value > tol]
    return f"{kind} {name}（{'，'.join(bad)}）" if bad else None


def _report_over(over: Sequence[str | None], flags: str, diags: Diagnostics) -> bool:
    """有行超差就记一条 E712（几行、哪几行），让文字和退出码说的是同一件事；返回是否全部在容差内。"""
    rows = [o for o in over if o]
    if rows:
        diags.error("E712", "", f"{len(rows)} 行超出容差：{'、'.join(rows)}", f"看上面的表；要放宽容差，用 {flags}")
    return not rows


def _compare_frames(a: urdf.UrdfDoc, b: urdf.UrdfDoc, anchor: str | None, tol_mm: float, tol_deg: float, diags: Diagnostics) -> bool:
    if not _names_match(set(a.links), set(b.links), "link", diags):
        return False
    types = {j.name: j.type for j in a.joints}
    q = {j.name: ACTIVE_STEP[j.type] for j in b.joints if j.type in ACTIVE_STEP and types.get(j.name) == j.type}
    try:
        zero = urdf.compare_frames(a, b, None, anchor)
        moved = urdf.compare_frames(a, b, q, anchor) if q else zero
    except ValueError as e:
        diags.error("E711", "", f"比不了坐标系：{e}", "检查 --anchor 是否是两边都有的 link")
        return False
    worst: dict[str, tuple[float, float]] = {}
    for row in zero + moved:
        pos, ang = worst.get(row["link"], (0.0, 0.0))
        worst[row["link"]] = (max(pos, row["d_pos_mm"]), max(ang, row["d_ang_deg"]))
    _print_table(("link", "d_pos_mm", "d_ang_deg"), [(k, f"{v[0]:.4f}", f"{v[1]:.4f}") for k, v in worst.items()])
    over = [_over("link", k, (("位置", v[0], tol_mm, "mm"), ("角度", v[1], tol_deg, "°"))) for k, v in worst.items()]
    return _report_over(over, "--tol-mm / --tol-deg", diags)


def _compare_inertia(a: urdf.UrdfDoc, b: urdf.UrdfDoc, anchor: str | None, mass_tol: float, com_tol_mm: float,
                     inertia_tol: float, diags: Diagnostics) -> bool:
    if not _names_match(set(a.inertials), set(b.inertials), "带质量的 link", diags):
        return False
    try:
        rows = urdf.compare_inertia(a, b, anchor)
    except ValueError as e:
        diags.error("E711", "", f"比不了质量：{e}", "检查 --anchor 是否是两边都有的 link")
        return False

    def cell(v: float | None) -> str:
        return "无" if v is None else f"{v:.4f}"

    _print_table(("link", "mass_a", "mass_b", "d_mass_rel", "d_com_mm", "d_principal_rel"),
                 [(r["link"], f"{r['mass_a']:.6g}", f"{r['mass_b']:.6g}", cell(r["d_mass_rel"]), cell(r["d_com_mm"]), cell(r["d_principal_rel"])) for r in rows])
    over = []
    for r in rows:
        none = [what for what, key in (("质量", "d_mass_rel"), ("主惯量", "d_principal_rel")) if r[key] is None]
        bad = [f"{what} {r[key]:.4f} > {tol:g}{unit}" for what, key, tol, unit in
               (("质量相对差", "d_mass_rel", mass_tol, ""), ("质心", "d_com_mm", com_tol_mm, " mm"), ("主惯量相对差", "d_principal_rel", inertia_tol, ""))
               if r[key] is not None and r[key] > tol]
        bad += [f"参考的{what}为 0，算不出相对差" for what in none]
        over.append(f"link {r['link']}（{'，'.join(bad)}）" if bad else None)
    return _report_over(over, "--mass-tol / --com-tol-mm / --inertia-tol", diags)


def _compare_axes(a: urdf.UrdfDoc, b: urdf.UrdfDoc, a_path: Path, b_path: Path,
                  tol_mm: float, tol_deg: float, mesh_tol_mm: float, diags: Diagnostics) -> bool:
    if not _names_match({j.name for j in a.joints if j.type in urdf.ACTIVE}, {j.name for j in b.joints if j.type in urdf.ACTIVE}, "活动关节", diags):
        return False
    axes = urdf.compare_axes(a, b)
    _print_table(("joint", "d_dist_mm", "d_ang_deg"), [(r["joint"], f"{r['d_dist_mm']:.4f}", f"{r['d_ang_deg']:.4f}") for r in axes])
    meshes, skipped = urdf.compare_meshes(a, b, a_path, b_path)
    print()
    _print_table(("link", "d_center_mm", "d_size_mm"), [(r["link"], f"{r['d_center_mm']:.4f}", f"{r['d_size_mm']:.4f}") for r in meshes])
    if skipped:
        tail = "；一个网格都没比上，只比了关节轴线" if not meshes else ""
        diags.warn("W705", "", f"这些 link 的网格读不了，没比网格位置：{'、'.join(skipped)}{tail}", "参考 URDF 不带网格时这是正常的")
    over = [_over("关节", r["joint"], (("距离", r["d_dist_mm"], tol_mm, "mm"), ("夹角", r["d_ang_deg"], tol_deg, "°"))) for r in axes]
    over += [_over("link 网格", r["link"], (("中心", r["d_center_mm"], mesh_tol_mm, "mm"), ("尺寸", r["d_size_mm"], mesh_tol_mm, "mm"))) for r in meshes]
    return _report_over(over, "--tol-mm / --tol-deg / --mesh-tol-mm", diags)


def _cmd_compare(argv: Sequence[str]) -> int:
    p = argparse.ArgumentParser(prog="furdf compare", description="拿本次构建的 URDF 和参考 URDF 比")
    p.add_argument("reference", metavar="参考.urdf")
    _add_location(p)
    p.add_argument("--mode", choices=("frames", "axes", "inertia"), default="frames")
    p.add_argument("--anchor", help="frames 模式：把两边都换算到这个 link 里（默认参考的根 link）；inertia 模式：质心相对这个 link 取（默认各自的根 link）")
    p.add_argument("--tol-mm", type=float, default=0.01)
    p.add_argument("--tol-deg", type=float, default=0.01)
    p.add_argument("--mesh-tol-mm", type=float, default=1.0, help="只用于 axes 模式")
    p.add_argument("--mass-tol", type=float, default=0.05, help="只用于 inertia 模式：质量相对差")
    p.add_argument("--com-tol-mm", type=float, default=2.0, help="只用于 inertia 模式：质心距离（mm）")
    p.add_argument("--inertia-tol", type=float, default=0.10, help="只用于 inertia 模式：主惯量相对差")
    args = p.parse_args(argv)
    diags = Diagnostics()
    ctx = _context(args, diags)
    if ctx is None:
        return _finish(diags)
    robot = (_robot_table(ctx.config_path) or {}).get("name")
    ours = ctx.output_dir / f"{robot}.urdf" if isinstance(robot, str) else None
    if ours is None or not ours.is_file():
        ctx.diags.error("E702", "", f"找不到本次构建的 URDF：{ours or ctx.output_dir}", "先运行 build")
        return _finish(ctx.diags)
    ref = Path(args.reference).expanduser()
    a = _read_doc(ours, "本次的 URDF", ctx.diags)
    b = _read_doc(ref, "参考 URDF", ctx.diags)
    if a is None or b is None:
        return _finish(ctx.diags)
    if args.mode == "axes":
        ok = _compare_axes(a, b, ours, ref, args.tol_mm, args.tol_deg, args.mesh_tol_mm, ctx.diags)
    elif args.mode == "inertia":
        ok = _compare_inertia(a, b, args.anchor, args.mass_tol, args.com_tol_mm, args.inertia_tol, ctx.diags)
    else:
        ok = _compare_frames(a, b, args.anchor, args.tol_mm, args.tol_deg, ctx.diags)
    code = _finish(ctx.diags)
    return code if ok else 1


# ---------------------------------------------------------------- calib-add

def _joint_value(text: str) -> tuple[str, float]:
    name, sep, value = text.partition("=")
    try:
        if not sep or not name.strip():
            raise ValueError
        return name.strip(), float(value)
    except ValueError:
        raise argparse.ArgumentTypeError(f"要写成 名字=数值，收到 {text!r}") from None


def _calib_path(ctx: pipeline.BuildContext) -> Path:
    c = (_robot_table(ctx.config_path) or {}).get("calib")
    if isinstance(c, str) and c:
        p = Path(c).expanduser()
        return p if p.is_absolute() else ctx.work_dir / p
    return ctx.work_dir / "calib.toml"


def _check_names(ctx: pipeline.BuildContext, calib_path: Path, frame: str, relative_to: str | None,
                 joints: dict[str, float], diags: Diagnostics) -> bool:
    """有 plan.json 时核对名字；没有就不核对，返回 False。"""
    plan_path = ctx.build_dir / "plan.json"
    if not plan_path.is_file():
        return False
    plan = model.load_plan(plan_path)
    aliases: dict[str, str] = {}
    if calib_path.is_file():
        for e in config.load_calib(calib_path, Diagnostics()):
            aliases.update({al: e.frame for al in e.aliases})
    links = [k.name for k in plan.links] + ([FOOTPRINT_LINK] if plan.footprint else [])
    real = [k.name for k in plan.links]
    if aliases.get(frame, frame) not in real:
        diags.error("E502", "--frame", f"坐标系 {frame} 不是这台机器人的 link", "用 link 名（见配置里的 link）", real)
    if relative_to is not None and aliases.get(relative_to, relative_to) not in links:
        diags.error("E502", "--relative-to", f"{relative_to} 不是这台机器人的 link", "用 link 名；base_footprint 只在 footprint = true 时可用", links)
    names = [j.name for j in plan.joints]
    for name in joints:
        if name not in names:
            diags.error("E502", "--joint", f"关节 {name} 不存在", "用配置里的关节名", names)
    return True


def _cmd_calib_add(argv: Sequence[str]) -> int:
    p = argparse.ArgumentParser(prog="furdf calib-add", description="往标定文件末尾追加一条")
    _add_location(p)
    p.add_argument("--frame", required=True)
    p.add_argument("--relative-to")
    xyz = p.add_mutually_exclusive_group(required=True)
    xyz.add_argument("--xyz-mm", nargs=3, type=float, metavar=("X", "Y", "Z"))
    xyz.add_argument("--xyz-m", nargs=3, type=float, metavar=("X", "Y", "Z"))
    rpy = p.add_mutually_exclusive_group(required=True)
    rpy.add_argument("--rpy-deg", nargs=3, type=float, metavar=("R", "P", "Y"))
    rpy.add_argument("--rpy-rad", nargs=3, type=float, metavar=("R", "P", "Y"))
    p.add_argument("--joint", action="append", default=[], type=_joint_value, metavar="名字=值")
    p.add_argument("--source", default="calib-add")
    args = p.parse_args(argv)
    diags = Diagnostics()
    ctx = _context(args, diags)
    if ctx is None:
        return _finish(diags)
    path = _calib_path(ctx)
    joints = dict(args.joint)
    try:
        checked = _check_names(ctx, path, args.frame, args.relative_to, joints, ctx.diags)
    except FurdfError as e:
        ctx.diags.extend(e.diagnostics)
        return _finish(ctx.diags)
    if ctx.diags.has_errors:
        return _finish(ctx.diags)
    vec, unit = (tuple(args.xyz_mm), "mm") if args.xyz_mm is not None else (tuple(args.xyz_m), "m")
    ang, aunit = (tuple(args.rpy_deg), "deg") if args.rpy_deg is not None else (tuple(args.rpy_rad), "rad")
    calib.append_entry(path, args.frame, args.relative_to, vec, unit, ang, aunit, joints, args.source)
    print(f"已追加到 {path}")
    if not checked:
        print("还没检查过名字（没有 cache/build/plan.json）；建议先运行 check")
    return 0


# ---------------------------------------------------------------- selftest

def _cmd_selftest(argv: Sequence[str]) -> int:
    argparse.ArgumentParser(prog="furdf selftest", description="环境自检：现场生成一个小机器人，从头建一遍").parse_args(argv)
    result = selftest.run_selftest(tool_dir())
    print(f"Python {result['python']}；Blender {result['blender'] or '（没有，只做 plan）'}；工具 {result['tool_version']}")
    for name, state in result["steps"].items():
        print(f"  {name}: {state}")
    for name, ok in result["checks"].items():
        print(f"  核对 {name}: {'通过' if ok else '没通过'}")
    if result["ok"]:
        selftest.record(result)
        print(f"自检通过（{result['seconds']} 秒）")
        return 0
    print("自检没通过：" + "；".join(result["errors"] or ["原因不明"]) + (f"（现场留在 {result['work_dir']}）" if result["work_dir"] else ""))
    return 1


# ---------------------------------------------------------------- materials

def _cmd_materials(argv: Sequence[str]) -> int:
    p = argparse.ArgumentParser(prog="furdf materials", description="重新生成填写材料（structure.txt、prompt.md、furdf_format.md、config_template.toml）")
    p.add_argument("--work", help="工作文件夹（默认当前目录）")
    p.add_argument("--config", help="配置文件；只给它时，工作文件夹就是它所在的文件夹（materials 不读配置内容）")
    args = p.parse_args(argv)
    if args.work:
        work = Path(args.work).expanduser().resolve()
    elif args.config:
        work = Path(args.config).expanduser().resolve().parent
    else:
        work = Path(".").resolve()
    diags = Diagnostics()
    try:
        s = structure.load(work / "cache" / "structure.json")
    except FurdfError as e:
        diags.extend(e.diagnostics)
        return _finish(diags)
    try:
        written = fill.write_materials(work, s, tool_dir())
    except OSError as e:
        diags.error("E702", "", f"写不了填写材料：{e.filename or work}（{e.strerror or e}）", "检查工作文件夹的权限")
        return _finish(diags)
    for path in written:
        print(f"已写入 {path}")
    return 0


# ---------------------------------------------------------------- pull

def _cmd_pull(argv: Sequence[str]) -> int:
    p = argparse.ArgumentParser(prog="furdf pull", description="经 Fusion 官方本地 MCP 静默拉取填写材料与原始网格")
    p.add_argument("--work", help="工作文件夹（默认当前目录；只给 --config 时默认取配置所在文件夹）")
    p.add_argument("--config", help="配置文件路径")
    p.add_argument("--materials-only", action="store_true", help="只拉取结构清单和填写材料，不导出网格")
    p.add_argument("--force", action="store_true", help="忽略缓存，强制重新扫描 Fusion 设计")
    p.add_argument("--url", help=f"Fusion 本地 MCP 地址（默认读 ${fusion_mcp.ENV_URL} 或 {fusion_mcp.DEFAULT_URL}）")
    args = p.parse_args(argv)
    cfg_path = Path(args.config).expanduser().resolve() if args.config else None
    if args.work:
        work = Path(args.work).expanduser().resolve()
    elif cfg_path is not None:
        work = cfg_path.parent
    else:
        work = Path(".").resolve()
    mode = "materials" if args.materials_only else "export"
    diags = Diagnostics()
    res = fusion_mcp.pull_from_fusion(work, doctor.resolve_fusion_tool_dir(), diags, mode=mode, config_path=cfg_path,
                                      force_scan=args.force, url=args.url)
    if res is None or diags.has_errors:
        return _finish(diags)
    failed = res.get("failed") or []
    if mode == "export" and failed:
        bad_items = [f"{f.get('name', '?')}（{f.get('error', '?')}）" if isinstance(f, dict) else str(f) for f in failed]
        diags.warn("W704", "", f"有 {len(failed)} 个实体导出网格失败，已跳过", "在 Fusion 里检查这些实体后再重跑 pull", bad_items)
    print(f"设计：{res.get('document', '')}")
    print(f"工作文件夹：{res.get('work_dir', work)}")
    print(f"结构：{res.get('instances', 0)} 个实例、{res.get('components', 0)} 个组件、{res.get('bodies', 0)} 个实体")
    if mode == "export":
        print(f"网格：导出 {res.get('exported', 0)} 个、沿用 {res.get('skipped', 0)} 个、隐藏跳过 {res.get('hidden', 0)} 个")
    print(f"草稿配置（{DRAFT_TOML}）：{'已生成' if res.get('has_draft') else '未生成'}")
    return _finish(diags)


# ---------------------------------------------------------------- import-step

def _cmd_import_step(argv: Sequence[str]) -> int:
    p = argparse.ArgumentParser(prog="furdf import-step", description="免 Fusion 直接导入 .step / .stp 装配体，生成缓存网格与填写材料")
    p.add_argument("step_file", metavar="装配体.step", help="输入的 .step 或 .stp 文件路径")
    p.add_argument("--work", help="工作文件夹（默认当前目录）")
    p.add_argument("--mesh-max-dev-mm", type=float, default=0.1, help="网格减面总偏差上限 mm（默认 0.1）")
    p.add_argument("--force", action="store_true", help="忽略缓存，强制重新解析 STEP 并导出网格")
    args = p.parse_args(argv)
    work = Path(args.work).expanduser().resolve() if args.work else Path(".").resolve()
    diags = Diagnostics()
    res = step_import.import_step(args.step_file, work, tool_dir(), diags,
                                  mesh_max_dev_mm=args.mesh_max_dev_mm, force=args.force)
    if res is None or diags.has_errors:
        return _finish(diags)
    print(f"设计：{res.get('document', '')}")
    print(f"工作文件夹：{res.get('work_dir', work)}")
    print(f"结构：{res.get('instances', 0)} 个实例、{res.get('components', 0)} 个组件、{res.get('bodies', 0)} 个实体")
    exported = res.get("exported", 0)
    print(f"网格：{'导出 ' + str(exported) + ' 个' if exported else '沿用已有缓存'}")
    if isinstance(mat_sum := res.get("material_summary"), str) and mat_sum:
        print(mat_sum)
    draft_path = work / STEP_DRAFT_TOML
    if draft_path.is_file():
        print(f"初始配置骨架（{STEP_DRAFT_TOML}）：已生成 {draft_path}（含 # TODO，请核对后复制或改名为 <机器人名>.toml 再运行 check / build）")
    return _finish(diags)


# ---------------------------------------------------------------- doctor / install-fusion

def _positive_float(text: str) -> float:
    try:
        val = float(text)
    except ValueError:
        raise argparse.ArgumentTypeError(f"必须是正数，收到 {text!r}") from None
    if val <= 0:
        raise argparse.ArgumentTypeError(f"必须大于 0，收到 {text!r}")
    return val


def _cmd_doctor(argv: Sequence[str]) -> int:
    p = argparse.ArgumentParser(prog="furdf doctor", description="检查本机环境（工具目录、Python、Blender、CoACD、MuJoCo、OCP、Fusion MCP 与插件；默认返回 0）")
    p.add_argument("--json", action="store_true", help="输出结构化 JSON 诊断结果")
    p.add_argument("--timeout", type=_positive_float, default=doctor.DEFAULT_MCP_TIMEOUT_S, help="Fusion 本地 MCP 连通探测超时秒数（默认 0.35）")
    p.add_argument("--require-blender", action="store_true", help="要求本机必须装有 Blender（缺失时返回退出码 1；不加此项时诊断默认返回 0）")
    args = p.parse_args(argv)
    report = doctor.run_doctor(timeout_s=args.timeout)
    if args.json:
        print(json.dumps(report, ensure_ascii=False, indent=2))
    else:
        print(doctor.format_doctor_text(report))
    if args.require_blender and not report["blender"]["ok"]:
        return 1
    return 0


def _cmd_install_fusion(argv: Sequence[str]) -> int:
    p = argparse.ArgumentParser(prog="furdf install-fusion", description="一键安装或卸载 Autodesk Fusion 的 Furdf 脚本插件")
    p.add_argument("--target-dir", help="目标 Fusion Scripts 目录（默认取当前系统的标准目录）")
    p.add_argument("--copy", action="store_true", help="强制复制独立目录副本（源码模式下默认优先建符号链接）")
    p.add_argument("--uninstall", action="store_true", help="安全卸载已安装的 Furdf 插件（仅移除符号链接或含 Furdf.manifest 的目录）")
    p.add_argument("--dry-run", action="store_true", help="仅预览操作，不改动磁盘")
    p.add_argument("--json", action="store_true", help="输出结构化 JSON 结果")
    args = p.parse_args(argv)
    res = doctor.install_fusion(args.target_dir, copy=args.copy, uninstall=args.uninstall, dry_run=args.dry_run)
    if args.json:
        print(json.dumps(res, ensure_ascii=False, indent=2))
    elif res["ok"]:
        print(res["message"])
    else:
        print(res["error"], file=sys.stderr)
    return 0 if res["ok"] else 1


# ---------------------------------------------------------------- 分派

_HANDLERS = {"build": _cmd_build, "check": _cmd_check, "compare": _cmd_compare, "calib-add": _cmd_calib_add, "selftest": _cmd_selftest, "materials": _cmd_materials, "pull": _cmd_pull, "import-step": _cmd_import_step, "doctor": _cmd_doctor, "install-fusion": _cmd_install_fusion}


def _safe_stdio() -> None:
    """让打印中文不会因为输出流的编码而崩掉。输出被管道或重定向接走时，Windows 上的 Python 默认用系统代码页（英文系统是 cp1252），
    中文编不出来：这时改用 UTF-8；终端不改编码，只把编不出的字符换成转义。已经是 UTF-8 的流不动。"""
    for stream in (sys.stdout, sys.stderr):
        try:
            if (stream.encoding or "").lower().replace("-", "").replace("_", "") == "utf8":
                continue
            if stream.isatty():
                stream.reconfigure(errors="backslashreplace")
            else:
                stream.reconfigure(encoding="utf-8", errors="backslashreplace")
        except (AttributeError, OSError, ValueError):
            pass   # 没有这个流、不是标准的文本流、或者已经关了：保持原样


def main(argv: Sequence[str] | None = None) -> int:
    _safe_stdio()
    pipeline.register_core_steps()
    args = list(sys.argv[1:] if argv is None else argv)
    if not args or args[0].startswith("-"):
        name, rest = "build", args
    elif args[0] in SUBCOMMANDS:
        name, rest = args[0], args[1:]
    else:
        print(f"未知的子命令 {args[0]}；可用：{'、'.join(ALL_SUBCOMMANDS)}", file=sys.stderr)
        return 2
    try:
        return _HANDLERS[name](rest)
    except SystemExit as e:
        if e.code is None:
            return 0
        return e.code if isinstance(e.code, int) else 2


if __name__ == "__main__":
    sys.exit(main())

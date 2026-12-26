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
from collections.abc import Callable, Collection, Sequence
from dataclasses import dataclass, field, replace
from datetime import datetime
from pathlib import Path, PurePosixPath, PureWindowsPath

import furdf
from . import config, decomp, launcher, meshfmt, meshplan, mjcf, mjcheck, model, motor_lib, names, report, resolve, sensor_lib, structure, tree, urdf, web_preview
from .diag import Diagnostics, FurdfError, Level, fail

STEP_ORDER = ("plan", "mesh", "model", "urdf", "preview", "fk_check", "render", "overlap", "decompose", "mjcf", "web_preview", "mujoco_check", "report")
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
    say: Callable[[str], None] = field(default=_noop)      # 终端构建时由 cli 设成 print：只在 decompose 起一个新的子进程时说一句，别的步骤不打印
    failed_step: str | None = None
    convex_pieces: dict[str, int] = field(default_factory=dict)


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


def _said_before(stamp) -> Diagnostics | None:
    """这一步上次跑时报的提示和警告：跳过时照样再说一遍，不然第二次构建看着像没有问题。戳里没有（旧版留下的）或读不了就是 None，让这一步重跑。"""
    try:
        return Diagnostics.from_json(stamp["diagnostics"])
    except (KeyError, TypeError, ValueError, AttributeError):
        return None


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
            said = _said_before(stamps.get(name))
            if not force and said is not None and stamps[name].get("inputs") == fp and all(Path(p).exists() for p in outs):
                ctx.diags.extend(said)
                outer(name, i, n, "跳过：输入没变")
                if name == "decompose" and not _sync_convex_urdf(ctx):
                    failed = name
                    stamps.pop(name, None)
                    _write_stamps(stamps_path, stamps)
                    break
                if name == "report":
                    _report_skipped(ctx)
                continue

            def wrapped(_name: str, _k: int, _total: int, msg: str, _i=i, _outer=outer) -> None:
                _outer(_name, _i - 1, n, msg)
                _touch(lock)

            before, told = _count_errors(ctx.diags), len(ctx.diags.items)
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
            stamps[name] = {"inputs": fp, "at": datetime.now().isoformat(timespec="seconds"), "diagnostics": ctx.diags.to_json()[told:]}
            _write_stamps(stamps_path, stamps)
            outer(name, i, n, "完成")
        if failed is None:
            return True
        if STEP_ORDER.index("urdf") < STEP_ORDER.index(failed) < STEP_ORDER.index("mjcf"):
            _remove_stale_mujoco(ctx)      # 兜底：URDF 步骤被跳过、后面的 Blender 步骤失败时，旧模型也不能留（URDF 重写时和凸分解开跑时已经各删过一次）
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


def _wrap_extra(text: str) -> ET.Element:
    """附加 XML 可以有几个并排的元素，外面包一层根元素再解析；写错了抛 ET.ParseError。"""
    return ET.fromstring(f"<{EXTRA_ROOT}>\n{text}\n</{EXTRA_ROOT}>")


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
        root = _wrap_extra(text)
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


def check_extra_joints(text: str, links: Collection[str], diags: Diagnostics, *, joints: Collection[str] = (),
                       edges: Sequence[tuple[str, str]] = ()) -> bool:
    """检查附加 XML 最外层的 <link> 和 <joint>：名称缺失或重名、端点不存在、自环、双父关节或成环都报 E802 并返回 False。
    更里层的同名标签（插件参数之类）不是关节定义，不看。text 是 read_extra_xml 读过的原文。"""
    root = _wrap_extra(text)
    known = list(dict.fromkeys(links))
    seen_links = set(known)
    extra_links: set[str] = set()
    ok = True
    for link_el in root.findall("link"):
        name = link_el.get("name")
        if not name or not name.strip():
            diags.error("E802", "robot.extra_xml", "附加 XML 里的 <link> 缺 name 属性", "给这个 <link> 写一个唯一的 name")
            ok = False
        elif name in seen_links:
            who = "附加 XML 前面的 <link>" if name in extra_links else "机器人的 link"
            diags.error("E802", "robot.extra_xml", f"附加 XML 里的 <link name=\"{name}\"/> 与{who}重名", "换一个不重名的 link 名")
            ok = False
        else:
            seen_links.add(name)
            extra_links.add(name)
            known.append(name)
    seen_joints = set(joints)
    extra_joints: set[str] = set()
    robot_children = {child for _, child in edges}
    extra_parents: dict[str, str] = {}
    extra_edges: list[tuple[str, str]] = []
    for joint in root.findall("joint"):
        jname = joint.get("name")
        jlabel = jname or ""
        if not jname or not jname.strip():
            diags.error("E802", "robot.extra_xml", "附加 XML 里的 <joint> 缺 name 属性", "给这个 <joint> 写一个唯一的 name")
            ok = False
        elif jname in seen_joints:
            who = "附加 XML 前面的 <joint>" if jname in extra_joints else "机器人的关节"
            diags.error("E802", "robot.extra_xml", f"附加 XML 里的关节「{jname}」与{who}重名", "换一个不重名的关节名")
            ok = False
        else:
            seen_joints.add(jname)
            extra_joints.add(jname)
        ends: dict[str, str] = {}
        ends_ok = True
        for tag in ("parent", "child"):
            end = joint.find(tag)
            link = None if end is None else end.get("link")
            if link in seen_links:
                ends[tag] = link
                continue
            what = f"没写 <{tag} link=\"…\"/>" if link is None else f"的 <{tag}> 写的 link「{link}」不存在"
            near = names.similar(link, known) if link else []
            hint = f"是不是想写：{'、'.join(near)}" if near else f"可以用的 link：{'、'.join(known[:10])}" + (f" 等 {len(known)} 个" if len(known) > 10 else "")
            diags.error("E802", "robot.extra_xml", f"附加 XML 里的关节「{jlabel}」{what}", hint)
            ok = False
            ends_ok = False
        if not ends_ok:
            continue
        parent, child = ends["parent"], ends["child"]
        if parent == child:
            diags.error("E802", "robot.extra_xml", f"附加 XML 里的关节「{jlabel}」是自环：parent 和 child 都是「{parent}」", "把 parent 和 child 改成两个不同的 link")
            ok = False
        elif child in robot_children:
            diags.error("E802", "robot.extra_xml", f"附加 XML 里的关节「{jlabel}」把已有父关节的 link「{child}」又设为 child", "URDF 只能表达树：每个 link 只能有一个父关节")
            ok = False
        elif child in extra_parents:
            diags.error("E802", "robot.extra_xml", f"附加 XML 里的关节「{jlabel}」和「{extra_parents[child]}」的 child 都是「{child}」", "URDF 只能表达树：每个 link 只能有一个父关节")
            ok = False
        else:
            extra_parents[child] = jlabel
            extra_edges.append((parent, child))
    if extra_edges:
        cycle = tree.find_cycle([*edges, *extra_edges])
        if cycle:
            diags.error("E802", "robot.extra_xml", f"附加 XML 的关节形成了环：{' → '.join(cycle)}", "URDF 只能表达树：去掉成环的那个关节")
            ok = False
    return ok


def _plan_inputs(ctx: BuildContext) -> list[Path | str]:
    meshes = ctx.cache_dir / "meshes"
    items: list[Path | str] = [ctx.config_path, *_calib_files(ctx), ctx.cache_dir / "structure.json"]
    extra = _extra_xml_path(ctx)
    if extra is not None:
        items.append(extra)
    for d in (ctx.tool_dir / "sensors", ctx.work_dir / "sensors", ctx.tool_dir / "motors", ctx.work_dir / "motors"):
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
    motors = motor_lib.load_motors(ctx.tool_dir / "motors", ctx.work_dir / "motors", d)
    calib_path = Path(cfg.robot.calib) if cfg.robot.calib else ctx.work_dir / "calib.toml"
    calib = config.load_calib(calib_path, d) if (cfg.robot.calib or calib_path.exists()) else []
    res = resolve.resolve_plan(cfg, st, library, calib, d, motors)
    if res is None:
        return
    plan = res.plan
    if cfg.robot.extra_xml is not None:
        plan.extra_xml = read_extra_xml(Path(cfg.robot.extra_xml), d)
        if plan.extra_xml is None:
            return
        if not check_extra_joints(
            plan.extra_xml,
            [x.name for x in plan.links] + ([config.FOOTPRINT_LINK] if plan.footprint else []),
            d,
            joints=[j.name for j in plan.joints] + ([config.FOOTPRINT_JOINT] if plan.footprint else []),
            edges=([(config.FOOTPRINT_LINK, plan.base_link)] if plan.footprint else []) + [(j.parent, j.child) for j in plan.joints],
        ):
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
        d.info("I704", "", "还没有网格缓存，这次不出网格", "要带网格的话，在 Fusion 里重新运行 Furdf，选「是（导出并构建）」")
    for link in plan.links:
        plan.meshes.setdefault(link.name, [])
    if plan.visual_colors == "cad":
        for link in plan.links:
            if not link.frame_only and not link.user_color and link.color is None:
                cad_colors = [r.color for r in plan.meshes.get(link.name, ()) if r.color is not None]
                if cad_colors:
                    color_counts: dict[tuple[float, float, float, float], int] = {}
                    for c in cad_colors:
                        color_counts[c] = color_counts.get(c, 0) + 1
                    link.color = max(color_counts, key=lambda c: color_counts[c])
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
    _remove_stale_mujoco(ctx)      # URDF 刚变，MuJoCo 文件还没跟上：马上删旧的（之后被中断、被杀掉也不会留下和新 URDF 对不上的旧模型）


def _urdf_inputs(ctx: BuildContext) -> list[Path | str]:
    items: list[Path | str] = [ctx.build_dir / "model.json"]
    try:
        links = json.loads((ctx.build_dir / "model.json").read_text(encoding="utf-8"))["links"]
        for lk in links if isinstance(links, list) else ():
            if isinstance(lk, dict) and lk.get("collision", True) and lk.get("collision_shape", "mesh") not in ("mesh", "none"):
                name = lk.get("name")
                if isinstance(name, str) and name:
                    items.append(ctx.output_dir / "meshes" / f"{name}.dae")
    except (OSError, ValueError, KeyError, TypeError):
        pass
    items.append(str(ctx.output_dir))
    return items


def _urdf_outputs(ctx: BuildContext) -> list[Path]:
    try:
        robot = json.loads((ctx.build_dir / "model.json").read_text(encoding="utf-8"))["plan"]["robot"]
    except (OSError, ValueError, KeyError, TypeError):
        return []
    return [ctx.output_dir / f"{robot}.urdf"] if isinstance(robot, str) else []


def _model_mujoco(ctx: BuildContext) -> tuple[str, bool] | None:
    """从 model.json 里只读机器人名和 [mujoco] enabled；读不了就 None（输出表当空表，错误留给 mjcf 步骤自己报）。"""
    try:
        plan = json.loads((ctx.build_dir / "model.json").read_text(encoding="utf-8"))["plan"]
        robot, mj = plan["robot"], plan.get("mujoco", {})
        return (robot, mj.get("enabled", True) is not False) if isinstance(robot, str) and isinstance(mj, dict) else None
    except (OSError, ValueError, KeyError, TypeError):
        return None


def _mjcf_daes(ctx: BuildContext) -> list[Path]:
    d = ctx.output_dir / "meshes"
    return sorted(d.glob("*.dae")) if d.is_dir() else []


def _mjcf_inputs(ctx: BuildContext) -> list[Path | str]:
    return [ctx.build_dir / "model.json", ctx.build_dir / decomp.FILE_NAME, *_mjcf_daes(ctx), str(ctx.output_dir), f"stl_max_faces={mjcf.STL_MAX_FACES}",
            f"actuator_rule={mjcf.G},{mjcf.SAG_ANGLE},{mjcf.SAG_SLIDE}", mjcf.COMPILER, mjcf.OPTION]


def _wheel_links(m: model.RobotModel) -> set[str]:
    return {w["link"] for w in m.plan.mujoco.get("wheels", ()) if isinstance(w, dict) and isinstance(w.get("link"), str)}


def _urdf_convex_on(m: model.RobotModel) -> bool:
    return bool(m.plan.collision and getattr(m.plan, "urdf_collision", "visual") == "convex")


def _piece_links(ctx: BuildContext, m: model.RobotModel, *, include_wheels: bool = False) -> list[str]:
    """要做凸分解碰撞块的 link。一个 DAE 都没有（没有 Blender 的核心层构建）时是空表；只缺一部分，decompose 会对缺的那个报 E905。"""
    meshed = [k.name for k in m.links if m.plan.meshes.get(k.name)]
    if not any((ctx.output_dir / "meshes" / f"{n}.dae").is_file() for n in meshed):
        return []
    wheels = set() if include_wheels else _wheel_links(m)
    return [k.name for k in m.links if k.collision and k.collision_shape == "mesh" and k.name not in wheels and m.plan.meshes.get(k.name)]


def _decompose_links(ctx: BuildContext) -> list[str] | None:
    """要做凸分解的 link（带碰撞体的）；MuJoCo 关掉且 urdf_collision != "convex"、collision = false、或没有这样的 link 时返回 None；model.json 读不了也 None。"""
    try:
        m = model.load_model(ctx.build_dir / "model.json")
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return None
    mj_on = bool(m.plan.mujoco.get("enabled", True))
    urdf_convex = _urdf_convex_on(m)
    if not m.plan.collision or not (mj_on or urdf_convex):
        return None
    names = _piece_links(ctx, m, include_wheels=urdf_convex)
    return names or None


def _decompose_inputs(ctx: BuildContext) -> list[Path | str]:
    names = _decompose_links(ctx)
    base: list[Path | str] = [ctx.build_dir / "model.json"]
    if names is None:
        return [*base, "off"]      # 不需要凸分解：不去找 Python
    return [*base, *(ctx.output_dir / "meshes" / f"{n}.dae" for n in names), f"coacd={decomp.find_coacd()}",
            f"seed={decomp.SEED}", f"sliver={decomp.SLIVER_M3}", f"omp={decomp.OMP_THREADS}"]


def _decompose_outputs(ctx: BuildContext) -> list[Path]:
    if _decompose_links(ctx) is None:
        return []
    target = ctx.build_dir / decomp.FILE_NAME
    outs = [target]
    try:        # 缓存条目被删了就要重跑
        rows = json.loads(target.read_text(encoding="utf-8"))["links"]
        outs += [ctx.cache_dir / decomp.CACHE_SUBDIR / f"{r['key']}.json" for r in rows]
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return outs


def _remove_piece_stls(ctx: BuildContext, links: Sequence[str]) -> None:
    col = ctx.output_dir / "meshes" / mjcf.PIECE_DIR
    if not col.is_dir():
        return
    for name in links:
        for p in col.glob(f"{name}.c*.stl"):
            p.unlink(missing_ok=True)
    try:
        col.rmdir()
    except OSError:
        pass


def _remove_mujoco_outputs(ctx: BuildContext, m: model.RobotModel, *, keep_pieces: bool = False) -> None:
    """删上次的 MuJoCo 输出；关着时只删上次 mjcf.json 列出的 Furdf 文件，没有 mjcf.json 就不碰输出文件夹。"""
    robot, out = m.plan.robot, ctx.output_dir
    meshes, col_dir = out / "meshes", out / "meshes" / mjcf.PIECE_DIR
    stale = [*[p for p in _old_mjcf_files(ctx) if not (keep_pieces and p.parent == col_dir)],
             ctx.build_dir / "mjcf.json", ctx.build_dir / mjcheck.FILE_NAME]
    if m.plan.mujoco.get("enabled", True):
        stale += [out / f"{robot}.xml", out / "scene.xml",
                  *(meshes / f"{k.name}.{ext}" for k in m.links for ext in ("stl", "obj"))]
        if not keep_pieces and col_dir.is_dir():
            for k in m.links:
                stale += col_dir.glob(f"{k.name}.c*.stl")
    for p in stale:
        p.unlink(missing_ok=True)
    if not keep_pieces:
        try:
            col_dir.rmdir()      # 空了才删
        except OSError:
            pass


def _remove_stale_mujoco(ctx: BuildContext) -> None:
    try:
        m = model.load_model(ctx.build_dir / "model.json")
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return      # model.json 读不了：不知道删什么，什么都不动
    try:
        _remove_mujoco_outputs(ctx, m)
        if (ctx.build_dir / decomp.FILE_NAME).is_file() and not m.plan.mujoco.get("enabled", True):
            _remove_piece_stls(ctx, [k.name for k in m.links])
    except OSError as e:
        _report_os_error(ctx, e)


def _piece_counts(rows: object) -> dict[str, int]:
    return {r["link"]: int(r["pieces"]) for r in (rows if isinstance(rows, list) else ())
            if isinstance(r, dict) and isinstance(r.get("link"), str) and "pieces" in r}


def _apply_convex_urdf(ctx: BuildContext, m: model.RobotModel, *, skip_existing: bool = False) -> bool:
    if not _urdf_convex_on(m) or not _piece_links(ctx, m, include_wheels=True):
        return True
    d = Diagnostics()
    _files, counts = _write_pieces(ctx, m, d, include_wheels=True, skip_existing=skip_existing)
    if d.has_errors:
        _remove_piece_stls(ctx, [k.name for k in m.links])
        urdf.write_urdf(m, ctx.output_dir)
        ctx.diags.extend(d)
        return False
    ctx.convex_pieces = dict(counts)
    want = urdf.urdf_text(m, ctx.output_dir, pieces=counts)
    urdf_path = ctx.output_dir / f"{m.plan.robot}.urdf"
    if not (urdf_path.is_file() and urdf_path.read_text(encoding="utf-8") == want):
        (ctx.output_dir / "meshes").mkdir(parents=True, exist_ok=True)
        urdf_path.write_text(want, encoding="utf-8")
    return True


def _sync_convex_urdf(ctx: BuildContext) -> bool:
    try:
        m = model.load_model(ctx.build_dir / "model.json")
    except (OSError, ValueError, KeyError, TypeError, AttributeError):
        return True
    if _decompose_links(ctx) is None:
        ctx.convex_pieces = {}
        return True
    if _urdf_convex_on(m):
        return _apply_convex_urdf(ctx, m, skip_existing=True)
    try:
        ctx.convex_pieces = _piece_counts(json.loads((ctx.build_dir / decomp.FILE_NAME).read_text(encoding="utf-8"))["links"])
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return True


def _decompose_run(ctx: BuildContext) -> None:
    m = model.load_model(ctx.build_dir / "model.json")
    if _decompose_links(ctx) is None:
        if (ctx.build_dir / decomp.FILE_NAME).is_file():
            _remove_piece_stls(ctx, [k.name for k in m.links])
        (ctx.build_dir / decomp.FILE_NAME).unlink(missing_ok=True)
        ctx.convex_pieces = {}
        return
    _remove_stale_mujoco(ctx)      # 凸分解真要跑了（网格或阈值变了），mjcf 也跟着重跑：先删旧的 MuJoCo 文件，中断后不留
    if _urdf_convex_on(m):
        _remove_piece_stls(ctx, [k.name for k in m.links])
        urdf.write_urdf(m, ctx.output_dir)
    ctx.progress("decompose", 0, 1, "凸分解碰撞体")
    now = [""]      # 最近启动的 link，「还在跑」要带上它的名字；starting 和 tick 由 decomp 的锁串行调用

    def starting(k: int, total: int, link: str) -> None:
        now[0] = f"凸分解 {link}（{k}/{total}）"
        ctx.say(now[0] + "…")      # 一个 link 要跑几十秒到几分钟：终端上先说一句，不然像卡住了；走缓存的 link 不会来这里

    skip_wheels = set() if _urdf_convex_on(m) else _wheel_links(m)
    m_dec = replace(m, links=[replace(k, collision=False) if k.name in skip_wheels else k for k in m.links]) if skip_wheels else m
    res = decomp.decompose(m_dec, ctx.output_dir, ctx.cache_dir, ctx.build_dir, ctx.diags, find=decomp.find_coacd, run=decomp.run_probe,
                           tick=lambda: ctx.progress("decompose", 0, 1, f"{now[0]}，还在跑" if now[0] else "凸分解还在跑"),
                           progress=lambda k, total, msg: ctx.progress("decompose", k, total, msg), starting=starting)
    if res is None:
        ctx.convex_pieces = {}
    elif _urdf_convex_on(m):
        _apply_convex_urdf(ctx, m)
    else:
        ctx.convex_pieces = _piece_counts(res.get("links"))


def _mjcf_outputs(ctx: BuildContext) -> list[Path]:
    got = _model_mujoco(ctx)
    if got is None or not got[1]:
        return []
    robot = got[0]
    default = [ctx.output_dir / f"{robot}.xml", ctx.output_dir / "scene.xml", *(p.with_suffix(".stl") for p in _mjcf_daes(ctx)), ctx.build_dir / "mjcf.json"]
    try:        # 网格是 .stl 还是 .obj 由上次的结果决定：读 mjcf.json 里实际写出的文件；读不了就用默认清单（含 mjcf.json，于是步骤重跑）
        files = json.loads((ctx.build_dir / "mjcf.json").read_text(encoding="utf-8"))["files"]
        if isinstance(files, list) and files and all(isinstance(f, str) for f in files):
            return [*(ctx.output_dir / f for f in files), ctx.build_dir / "mjcf.json"]
    except (OSError, ValueError, KeyError, TypeError):
        pass
    return default


def _old_mjcf_files(ctx: BuildContext) -> list[Path]:
    """上次 mjcf 步骤写出的文件（读 mjcf.json 的 files）。只认输出文件夹里的相对路径：绝对路径和带 .. 的条目一律忽略。"""
    try:
        files = json.loads((ctx.build_dir / "mjcf.json").read_text(encoding="utf-8"))["files"]
    except (OSError, ValueError, KeyError, TypeError):
        return []
    out: list[Path] = []
    for f in files if isinstance(files, list) else []:
        if not isinstance(f, str) or not f or PurePosixPath(f).is_absolute() or PureWindowsPath(f).is_absolute() or ".." in PurePosixPath(f.replace("\\", "/")).parts:
            continue
        out.append(ctx.output_dir / f)
    return out


def _mjcf_run(ctx: BuildContext) -> None:
    m = model.load_model(ctx.build_dir / "model.json")
    robot, out = m.plan.robot, ctx.output_dir
    keep_urdf_pieces = _urdf_convex_on(m)
    _remove_mujoco_outputs(ctx, m, keep_pieces=keep_urdf_pieces)      # 先删旧输出（关掉 MuJoCo 输出后，旧文件不留；URDF 凸碰撞在用时留着碰撞块）
    if not m.plan.mujoco.get("enabled", True):
        return
    ctx.progress("mjcf", 0, 1, "写 MuJoCo 模型")
    d = Diagnostics()
    obj_set: set[str] = set()
    daes = _mjcf_daes(ctx)
    for k, p in enumerate(daes, 1):      # 一次只读一个网格（大网格有上百万个三角形）：读完立刻写，写完就丢
        ctx.progress("mjcf", k, len(daes), f"写网格 {p.stem}（{k}/{len(daes)}）")      # 每个网格一次：刷新构建锁和心跳
        verts, tris = meshfmt.dae_triangles(p)
        if len(tris) > mjcf.STL_MAX_FACES:      # MuJoCo 的 STL 读取器有面数上限，超过的写 OBJ
            obj_set.add(p.stem)
            meshfmt.write_obj(p.with_suffix(".obj"), verts, tris)
        else:
            meshfmt.write_stl(p.with_suffix(".stl"), ((verts[a], verts[b], verts[c]) for a, b, c in tris))
        del verts, tris
    obj_links = sorted(obj_set)
    piece_files, counts = _write_pieces(ctx, m, d, skip_existing=keep_urdf_pieces) if m.plan.collision else ([], None)
    if counts is not None and not keep_urdf_pieces:
        ctx.convex_pieces = dict(counts)
    if d.has_errors:      # 缺块（缓存条目读不了、link 没有块）：不写缺了碰撞体的模型
        _remove_mujoco_outputs(ctx, m, keep_pieces=keep_urdf_pieces)
        ctx.diags.extend(d)
        return
    text = mjcf.mjcf_text(m, d, obj_links=obj_links, pieces=counts, output_dir=out)       # W902 / W904 在这里报，只此一次
    rows = mjcf.actuator_table(m, Diagnostics())    # 同一张表再要一份，诊断丢掉
    mins = mjcf.min_mass_links(m)
    boxes = mjcf.link_boxes(m, out, progress=lambda name: ctx.progress("mjcf", 0, 1, f"量网格 {name}"))
    floor_z, floor_src = mjcf.floor_height_m(m, boxes)
    (out / f"{robot}.xml").write_text(text, encoding="utf-8")
    (out / "scene.xml").write_text(mjcf.scene_text(m, floor_z, boxes), encoding="utf-8")
    kind, why = mjcf.base_kind(m)
    # 和「不带附加 XML 的 URDF」比：用户的 extra_xml 里可能写了 <link> / <joint>，那些只进 URDF，不进 MuJoCo 文件；磁盘上的 URDF 不变
    plain = urdf.read_urdf_text(urdf.urdf_text(replace(m, plan=replace(m.plan, extra_xml=None)), out))
    for line in mjcf.structure_diffs(mjcf.read_mjcf(out / f"{robot}.xml"), plain, mins):
        d.error("E901", "", f"MuJoCo 模型和同次构建的 URDF 对不上：{line}", "这是 Furdf 自己的问题：把 cache/build/mjcf.json 连同这条消息一起反馈")
    wheels_summary = mjcf.wheel_table(m, out)
    files = [f"{robot}.xml", "scene.xml", *(f"meshes/{p.stem}.{'obj' if p.stem in obj_links else 'stl'}" for p in daes), *piece_files]
    data = {"format": "furdf.mjcf", "version": 1, "enabled": True, "base": kind, "base_reason": why, "floor_z_m": floor_z, "floor_source": floor_src,
            "actuators": rows, "min_mass_links": mins, "wheels": wheels_summary, "files": files, "obj_links": obj_links, "diagnostics": d.to_json()}
    ctx.build_dir.mkdir(parents=True, exist_ok=True)
    (ctx.build_dir / "mjcf.json").write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
    ctx.diags.extend(d)


def _write_pieces(ctx: BuildContext, m: model.RobotModel, d: Diagnostics, *,
                  include_wheels: bool = False, skip_existing: bool = False) -> tuple[list[str], dict[str, int]]:
    """按 decompose.json 把每个 link 的碰撞块写成 meshes/collision/<link>.c<i>.stl；返回 (文件清单（相对输出文件夹）, link -> 块数)。"""
    try:
        rows = {r["link"]: r["key"] for r in json.loads((ctx.build_dir / decomp.FILE_NAME).read_text(encoding="utf-8"))["links"]}
    except (OSError, ValueError, KeyError, TypeError):
        rows = {}
    files: list[str] = []
    counts: dict[str, int] = {}
    col_dir = ctx.output_dir / "meshes" / mjcf.PIECE_DIR
    for name in _piece_links(ctx, m, include_wheels=include_wheels):
        pieces = []
        if name in rows:
            try:
                pieces = decomp.load_pieces(ctx.cache_dir, rows[name])
            except ValueError as e:      # 缓存条目坏了：报出来，并删掉它，下次构建 decompose 会重算
                d.error("E701", "", str(e), "重新构建一次")
                (ctx.cache_dir / decomp.CACHE_SUBDIR / f"{rows[name]}.json").unlink(missing_ok=True)
                continue
        counts[name] = len(pieces)
        if not pieces:
            d.error("E901", "", f"MuJoCo 模型和同次构建的 URDF 对不上：{name} 没有碰撞块", "这是 Furdf 自己的问题：把 cache/build/decompose.json 连同这条消息一起反馈")
            continue
        want_rels = [mjcf.piece_file(name, i) for i in range(len(pieces))]
        if skip_existing and all((ctx.output_dir / "meshes" / rel).is_file() for rel in want_rels):
            if col_dir.is_dir():
                keep_names = {f"{name}.c{i}.stl" for i in range(len(pieces))}
                for p in col_dir.glob(f"{name}.c*.stl"):
                    if p.name not in keep_names:
                        p.unlink(missing_ok=True)
            files.extend(f"meshes/{rel}" for rel in want_rels)
            continue
        if col_dir.is_dir():
            for p in col_dir.glob(f"{name}.c*.stl"):
                p.unlink(missing_ok=True)
        for i, (verts, tris) in enumerate(pieces):
            rel = want_rels[i]
            path = ctx.output_dir / "meshes" / rel
            path.parent.mkdir(parents=True, exist_ok=True)
            meshfmt.write_stl(path, ((verts[a], verts[b], verts[c]) for a, b, c in tris))
            files.append(f"meshes/{rel}")
    return files, counts


def _web_preview_inputs(ctx: BuildContext) -> list[Path | str]:
    items: list[Path | str] = [ctx.build_dir / "model.json"]
    mj_json = ctx.build_dir / "mjcf.json"
    if mj_json.is_file():
        items.append(mj_json)
    meshes = ctx.output_dir / "meshes"
    if meshes.is_dir():
        items.extend(sorted(meshes.glob("*.dae")))
        items.extend(sorted(meshes.glob("*.stl")))
        items.extend(sorted(meshes.glob("*.obj")))
        col = meshes / mjcf.PIECE_DIR
        if col.is_dir():
            items.extend(sorted(col.glob("*.stl")))
    return items


def _web_preview_outputs(ctx: BuildContext) -> list[Path]:
    try:
        robot = json.loads((ctx.build_dir / "model.json").read_text(encoding="utf-8"))["plan"]["robot"]
    except (OSError, ValueError, KeyError, TypeError):
        return []
    return [ctx.output_dir / f"{robot}_preview.html"] if isinstance(robot, str) else []


def _web_preview_run(ctx: BuildContext) -> None:
    m = model.load_model(ctx.build_dir / "model.json")
    ctx.progress("web_preview", 0, 1, "生成网页 3D 预览")
    web_preview.write_web_preview(m, ctx.output_dir, ctx.output_dir / f"{m.plan.robot}_preview.html")


def _mc_inputs(ctx: BuildContext) -> list[Path | str]:
    got = _model_mujoco(ctx)
    base: list[Path | str] = [ctx.build_dir / "model.json"]
    if got is None or not got[1]:
        return [*base, "disabled"]      # 关掉 MuJoCo 输出：不去找 Python
    meshes = ctx.output_dir / "meshes"
    grids = sorted([*meshes.glob("*.stl"), *meshes.glob("*.obj"), *meshes.glob(f"{mjcf.PIECE_DIR}/*.stl")]) if meshes.is_dir() else []
    return [*base, ctx.output_dir / f"{got[0]}.xml", ctx.output_dir / "scene.xml", *grids, f"python={mjcheck.find_python()}"]   # 装上 mujoco 后指纹变，自动补做


def _mc_outputs(ctx: BuildContext) -> list[Path]:
    got = _model_mujoco(ctx)
    return [] if got is None or not got[1] else [ctx.build_dir / mjcheck.FILE_NAME]


def _mc_run(ctx: BuildContext) -> None:
    (ctx.build_dir / mjcheck.FILE_NAME).unlink(missing_ok=True)     # 先删旧结果：关掉 MuJoCo 输出后不留
    m = model.load_model(ctx.build_dir / "model.json")
    if not m.plan.mujoco.get("enabled", True):
        return
    try:      # 凸分解用的那个 Python：没找到 mujoco 时，安装命令点名它
        prefer = json.loads((ctx.build_dir / decomp.FILE_NAME).read_text(encoding="utf-8"))["python"][0]
    except (OSError, ValueError, KeyError, TypeError, IndexError):
        prefer = None      # collision = false 时没有这个文件
    ctx.progress("mujoco_check", 0, 1, "用 MuJoCo 加载检查")
    mjcheck.run_check(m, ctx.output_dir, ctx.build_dir, ctx.diags, find=mjcheck.find_python, prefer=prefer,
                      tick=lambda: ctx.progress("mujoco_check", 0, 1, "MuJoCo 检查还在跑"))      # 子进程跑几十秒时，靠它刷新构建锁和心跳


def _report_inputs(ctx: BuildContext) -> list[Path | str]:
    renders = ctx.output_dir / "renders"
    names = sorted(p.name for p in renders.glob("*.png")) if renders.is_dir() else []
    htmls = [p.name for p in _web_preview_outputs(ctx) if p.is_file()]
    return [ctx.build_dir / "model.json", ctx.build_dir / "mesh_stats.json", ctx.build_dir / "fk_check.json", ctx.build_dir / "overlap.json",
            ctx.build_dir / "mjcf.json", ctx.build_dir / decomp.FILE_NAME, ctx.build_dir / mjcheck.FILE_NAME, "\n".join([*names, *htmls])]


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
        launcher.write_status(ctx.build_dir, summary=report.summary_text(r, ctx.output_dir))
    if ctx.failed_step:  # 出错补跑不走指纹：删掉旧戳，下次成功构建时一定重写报告，不留着这次的失败报告
        stamps = _read_stamps(ctx.build_dir / "stamps.json")
        if stamps.pop("report", None) is not None:
            _write_stamps(ctx.build_dir / "stamps.json", stamps)


def _report_skipped(ctx: BuildContext) -> None:
    """报告步骤因输入没变而跳过时，摘要仍要写进状态文件（弹窗显示的是它）；读不了就留空，不抛错。"""
    try:
        if launcher.read_status(ctx.build_dir) is not None:
            r = json.loads((ctx.output_dir / "report.json").read_text(encoding="utf-8"))
            launcher.write_status(ctx.build_dir, summary=report.summary_text(r, ctx.output_dir))
    except Exception:
        pass


def register_core_steps() -> None:
    register(Step("plan", _plan_run, _plan_inputs, False, lambda c: [c.build_dir / "plan.json"]))
    register(Step("model", _model_run, lambda c: [c.build_dir / "plan.json", c.build_dir / "mesh_stats.json"], False,
                  lambda c: [c.build_dir / "model.json"]))
    register(Step("urdf", _urdf_run, _urdf_inputs, False, _urdf_outputs))
    register(Step("decompose", _decompose_run, _decompose_inputs, False, _decompose_outputs))
    register(Step("mjcf", _mjcf_run, _mjcf_inputs, False, _mjcf_outputs))
    register(Step("web_preview", _web_preview_run, _web_preview_inputs, False, _web_preview_outputs))
    register(Step("mujoco_check", _mc_run, _mc_inputs, False, _mc_outputs))

    register(Step("report", _report_run, _report_inputs, False, lambda c: [c.output_dir / "report.md", c.output_dir / "report.json"]))

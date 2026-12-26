"""Fusion 端的总流程（计划 0 §10）：两种模式——「只生成填写材料」和「导出」。
不改用户的设计、不保存文档、不开线程、不注册事件处理器；等 Blender 只靠轮询 status.json。"""
import json
import re
import time
import tomllib
import traceback
from pathlib import Path

import adsk
import adsk.core
import adsk.fusion

import furdf
from furdf.core import cli, config, fill, launcher, pipeline, structure
from furdf.core.diag import Diagnostics, FurdfError, Level
from . import export, scan, ui as fui

PRECHECK_IGNORED = frozenset({"E703", "E707"})
TITLE = "Furdf"
EXPORT_TITLE = "Furdf：导出网格"
WAIT_TITLE = "Furdf：等 Blender 构建"
_now = time.time
_sleep = time.sleep          # 这两个只为了让测试换掉


def _tool_dir() -> Path:
    return Path(furdf.__file__).resolve().parent.parent


def wait_for_build(build_dir: Path, progress, timeout_s: float = 30.0, poll_s: float = 0.5) -> tuple[str, dict | None]:
    start, last = _now(), None          # last：最近一次读成功的状态；某一次读不到（和写入方的替换撞上）不算失联
    while True:
        got = launcher.read_status(build_dir)
        if got:
            last = got
        if got and got.get("state") in ("ok", "error"):
            return got["state"], got
        now = _now()
        alive = now - start <= timeout_s if last is None else launcher.is_alive(last, now, timeout_s)
        if not alive:
            return "lost", last
        st = last or {}
        if not progress.update(int(st.get("done") or 0), int(st.get("total") or 0), str(st.get("message") or "")):
            return "cancelled", st
        _sleep(poll_s)


def _limited(items: list[str], limit: int = 10) -> str:
    return "、".join(items[:limit]) + ("等" if len(items) > limit else "")


def _export_notes(result: dict | None) -> str:
    if not result:
        return ""
    parts = []
    if result["failed"]:
        parts.append(f"导出失败 {len(result['failed'])} 个：" + _limited([f"{f['name']}（{f['error']}）" for f in result["failed"]]))
    if result["hidden"]:
        parts.append(f"隐藏实体 {len(result['hidden'])} 个未导出（按设定跳过）：" + _limited([h["name"] for h in result["hidden"]]))
    return "\n\n".join(parts)


def _meshes_bytes(work: Path) -> int:
    folder = work / "cache" / "meshes"
    return sum(p.stat().st_size for p in folder.glob("*.stl")) if folder.is_dir() else 0


class _Run:
    def __init__(self, ui, document, mode: str, work: Path):
        self.ui, self.document, self.mode, self.work = ui, document, mode, work
        self.last = work / "cache" / "fusion_last.txt"
        self.before = bool(document.isModified)
        self.rec = {"format": "furdf.fusion_run", "version": 1, "mode": mode, "outcome": None, "document": document.name,
                    "doc_modified_before": self.before, "doc_modified_after": None, "scanned": False, "scan_s": 0.0, "phys_s": 0.0,
                    "instances": None, "components": None, "bodies": None, "structure_bytes": None,
                    "export": None, "export_s": 0.0, "meshes_bytes": 0}
        self.extra = ""

    def set_structure(self, data: dict) -> None:
        self.rec["instances"] = len(data["instances"])
        self.rec["components"] = len(data["components"])
        self.rec["bodies"] = sum(len(c["bodies"]) for c in data["components"].values())
        path = self.work / "cache" / "structure.json"
        self.rec["structure_bytes"] = path.stat().st_size if path.exists() else None

    def show(self, text: str) -> None:
        fui.show_text(self.ui, TITLE, text, self.last)

    def record(self, outcome: str) -> bool:
        """写 cache/fusion_run.json；返回文档的修改状态现在是不是 True。"""
        after = bool(self.document.isModified)
        self.rec.update(outcome=outcome, doc_modified_after=after, meshes_bytes=_meshes_bytes(self.work))
        path = self.work / "cache" / "fusion_run.json"
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(self.rec, ensure_ascii=False, indent=1), encoding="utf-8")
        return after

    def finish(self, outcome: str, *texts: str) -> None:
        """记下结果，再弹窗。第一个弹窗最前面补「修改状态变了」，最后补导出的失败 / 隐藏清单。"""
        after = self.record(outcome)
        first = texts[0]
        if self.extra:
            first = first + "\n\n" + self.extra
        if after != self.before:
            first = "注意：文档的修改状态变了，请不要保存\n\n" + first
        for i, text in enumerate([first, *texts[1:]]):
            self.show(text)


def _scan_or_reuse(r: _Run, force: bool, *, write_materials: bool = True) -> dict:
    cache = r.work / "cache"
    cache.mkdir(parents=True, exist_ok=True)
    path = cache / "structure.json"
    if not force and path.exists():
        try:
            old = json.loads(path.read_text(encoding="utf-8"))
            if scan.same_saved_version(old.get("document"), r.document):
                structure.loads(old)
                r.set_structure(old)
                return old
        except (ValueError, OSError, AttributeError, FurdfError):
            pass
    app = adsk.core.Application.get()
    t0 = time.perf_counter()
    timings: dict = {}
    data = scan.scan_design(adsk.fusion.Design.cast(app.activeProduct), r.document, timings)
    r.rec["scan_s"] = round(time.perf_counter() - t0, 2)
    r.rec["phys_s"] = round(timings.get("phys_s", 0.0), 2)
    r.rec["scanned"] = True
    structure.write_json(data, path)
    r.set_structure(data)
    if write_materials:
        fill.write_materials(r.work, structure.loads(data), _tool_dir())
    return data


def _materials_mode(r: _Run) -> None:
    t0 = time.perf_counter()
    data = _scan_or_reuse(r, force=True, write_materials=False)
    written = fill.write_materials(r.work, structure.loads(data), _tool_dir())
    blender, _searched = launcher.find_blender(None)
    launcher.write_rerun_files(r.work, _tool_dir(), None, blender)
    seconds = time.perf_counter() - t0
    names = ["cache/structure.json"] + [p.name for p in written] + ["rerun.command", "rerun.bat"]
    r.finish("materials", f"填写材料已生成（用了 {seconds:.1f} 秒），在 {r.work}：\n" + "\n".join(f"  {n}" for n in names)
             + "\n\nBlender：" + (f"已找到 {blender}" if blender else "没找到（装好后双击 rerun 才能构建）")
             + f"\n\n下一步：看 structure.txt，把 prompt.md 交给 AI 写配置，再双击 rerun.command（Windows 用 rerun.bat）。")


def _broken_toml_files(work: Path) -> list[Path]:
    out = []
    try:
        paths = sorted(work.glob("*.toml"))
    except OSError:
        return out
    for p in paths:
        if not p.is_file() or p.name in (*cli.EXCLUDED_TOML, cli.DRAFT_TOML):
            continue
        try:
            tomllib.loads(p.read_text(encoding="utf-8-sig"))
        except (OSError, ValueError):
            out.append(p)
    return out


def _promote_draft(work: Path, draft_path: Path) -> tuple[Path | None, bool]:
    try:
        draft_text = draft_path.read_text(encoding="utf-8-sig")
        data = tomllib.loads(draft_text)
    except (OSError, ValueError):
        return None, False
    robot = data.get("robot")
    raw_name = robot.get("name") if isinstance(robot, dict) else None
    stem = re.sub(r"[^A-Za-z0-9_-]+", "_", raw_name.strip()).strip("_") if isinstance(raw_name, str) else ""
    if not stem:
        stem = "robot"
    reserved = {n.lower() for n in (*cli.EXCLUDED_TOML, cli.DRAFT_TOML)}
    promoted = work / f"{stem}.toml"
    if promoted.name.lower() in reserved:
        promoted = work / f"{stem}_robot.toml"
    if promoted.exists():
        return promoted, False
    with open(promoted, "w", encoding="utf-8", newline="\n") as f:
        f.write(draft_text)
    return promoted, True


def _export_mode(r: _Run, design, cfg_path: Path | None, cfg) -> None:
    data = _scan_or_reuse(r, force=False)
    if cfg_path is None:
        if not r.rec["scanned"] and (data.get("fusion_joints") or data.get("rigid_groups")) and not (r.work / cli.DRAFT_TOML).is_file():
            fill.write_materials(r.work, structure.loads(data), _tool_dir())
        found = cli.find_config(None, str(r.work), Diagnostics())
        if found is not None and found.name != cli.DRAFT_TOML:
            diags = Diagnostics()
            cfg = config.load_config(found, diags)
            if cfg is None or diags.has_errors:
                r.finish("config_error", diags.format_text())
                return
            cfg_path = found
        elif found is not None and found.name == cli.DRAFT_TOML:
            broken = _broken_toml_files(r.work)
            if len(broken) == 1:
                diags = Diagnostics()
                config.load_config(broken[0], diags)
                r.finish("config_error", diags.format_text())
                return
            if not broken:
                promoted, created = _promote_draft(r.work, found)
                if promoted is not None:
                    diags = Diagnostics()
                    loaded = config.load_config(promoted, diags)
                    if loaded is not None and not diags.has_errors:
                        cfg_path, cfg = promoted, loaded
                    elif created:
                        promoted.unlink(missing_ok=True)
                    else:
                        r.finish("config_error", diags.format_text())
                        return
    blender, searched = launcher.find_blender((cfg.robot.blender or None) if cfg else None)
    launcher.write_rerun_files(r.work, _tool_dir(), cfg_path, blender)
    if cfg:
        pipeline.register_core_steps()
        ctx = pipeline.make_context(cfg_path, _tool_dir(), in_blender=False)
        pipeline.run_pipeline(ctx, until="plan")
        if any(d.level is Level.ERROR and d.code not in PRECHECK_IGNORED for d in ctx.diags.items):
            r.finish("config_error", ctx.diags.format_text())
            return
    total = sum(len(c["bodies"]) for c in data["components"].values())
    progress = fui.Progress(r.ui, EXPORT_TITLE)
    progress.start(f"导出网格 0/{total}", total)
    t0 = time.perf_counter()
    try:
        result = export.export_meshes(design, data, r.work / "cache" / "meshes",
                                      lambda done, n: progress.update(done, n, f"导出网格 {done}/{n}"),
                                      export.export_settings(cfg.robot.mesh_max_dev_mm if cfg else 0.1))
    except export.PrecisionCheckFailed as e:
        r.finish("export_error", e.message)
        return
    finally:
        progress.close()
    r.rec["export_s"] = round(time.perf_counter() - t0, 2)
    r.rec["export"] = result
    r.extra = _export_notes(result)
    if not result["complete"]:
        r.finish("cancelled", f"已取消，已导出 {result['exported'] + result['skipped']} 个，下次接着导。")
        return
    if not cfg:
        r.finish("exported", f"网格已导好（导出 {result['exported']} 个、沿用 {result['skipped']} 个，用了 {r.rec['export_s']:.0f} 秒）；填好配置后双击 rerun。")
        return
    if blender is None:
        d = Diagnostics()
        d.error("E706", "robot.blender", "找不到 Blender", "装好 Blender，或在配置的 [robot] 里写 blender = 路径", candidates=tuple(searched))
        r.finish("no_blender", d.format_text() + "\n\n网格已导好，装好 Blender 后双击 rerun。")
        return
    build_dir = r.work / "cache" / "build"
    launcher.reset_status(build_dir, pid=0, message="正在启动 Blender", heartbeat=_now())
    launcher.start_blender(blender, _tool_dir(), r.work, ["build", "--config", str(cfg_path)])
    wait = fui.Progress(r.ui, WAIT_TITLE)
    wait.start("正在启动 Blender", 100)
    try:
        outcome, st = wait_for_build(build_dir, wait)
    finally:
        wait.close()
    st = st or {}
    if outcome == "ok":
        r.finish("ok", st.get("summary") or f"完成，结果在 {cfg.output_dir}")
    elif outcome == "error":
        texts = ([st["summary"]] if st.get("summary") else []) + [str(st.get("error") or "构建失败，没有留下错误信息")]
        r.finish("error", *texts)
    elif outcome == "cancelled":
        r.finish("wait_cancelled", f"已停止等待。Blender 会在后台继续跑完，结果看 {cfg.output_dir}/report.md")
    else:
        log = build_dir / "blender.log"
        tail = ""
        if log.exists():
            tail = "\n\n" + "\n".join(log.read_text(encoding="utf-8", errors="replace").splitlines()[-15:])
        r.finish("lost", f"Blender 超过 30 秒没有更新进度，可能已经退出。日志：{log}{tail}")


def pull_headless(work_dir: str | Path, *, mode: str = "export", config_path: str | Path | None = None,
                  force_scan: bool = False) -> dict:
    """后台静默取图入口：零弹窗、不启动 Blender、不改动也不保存用户的文档。"""
    if mode not in ("export", "materials"):
        raise ValueError(f"mode 必须是 'export' 或 'materials'，收到 {mode!r}")
    app = adsk.core.Application.get()
    design = adsk.fusion.Design.cast(app.activeProduct) if app is not None else None
    document = app.activeDocument if app is not None else None
    if design is None or document is None:
        return {"ok": False, "outcome": "no_design", "error": "Fusion 当前没有打开的三维设计文档"}
    work = Path(work_dir).expanduser().resolve()
    work.mkdir(parents=True, exist_ok=True)
    r = _Run(None, document, mode, work)
    cfg = None
    found = None
    cfg_resolved = Path(config_path).expanduser().resolve() if config_path is not None else None
    if cfg_resolved is not None:
        diags = Diagnostics()
        cfg = config.load_config(cfg_resolved, diags)
        if cfg is None or diags.has_errors:
            r.record("config_error")
            return {"ok": False, "outcome": "config_error", "error": diags.format_text()}
    else:
        found = cli.find_config(None, str(work), Diagnostics())
        if found is not None and found.is_file() and found.name != cli.DRAFT_TOML:
            diags = Diagnostics()
            loaded = config.load_config(found, diags)
            if loaded is not None and not diags.has_errors:
                cfg = loaded
    data = _scan_or_reuse(r, force=(force_scan or mode == "materials"), write_materials=False)
    if (r.rec["scanned"] or force_scan or mode == "materials" or not (work / "structure.txt").is_file()
            or ((data.get("fusion_joints") or data.get("rigid_groups")) and not (work / cli.DRAFT_TOML).is_file())):
        fill.write_materials(work, structure.loads(data), _tool_dir())
    blender, _ = launcher.find_blender((cfg.robot.blender or None) if cfg else None)
    rerun_cfg = cfg_resolved if cfg_resolved is not None else (found if found is not None and found.name != cli.DRAFT_TOML else None)
    launcher.write_rerun_files(work, _tool_dir(), rerun_cfg, blender)
    blender_str = str(blender) if blender is not None else None
    if mode == "materials":
        after = r.record("materials")
        return {
            "ok": True,
            "outcome": "materials",
            "document": document.name,
            "work_dir": str(work),
            "instances": r.rec["instances"],
            "components": r.rec["components"],
            "bodies": r.rec["bodies"],
            "has_draft": (work / cli.DRAFT_TOML).is_file(),
            "blender": blender_str,
            "doc_modified_changed": after != r.before,
        }
    t0 = time.perf_counter()
    try:
        result = export.export_meshes(design, data, work / "cache" / "meshes", lambda _done, _n: True,
                                      export.export_settings(cfg.robot.mesh_max_dev_mm if cfg else 0.1))
    except export.PrecisionCheckFailed as e:
        r.record("export_error")
        return {"ok": False, "outcome": "export_error", "error": e.message}
    r.rec["export_s"] = round(time.perf_counter() - t0, 2)
    r.rec["export"] = result
    after = r.record("exported")
    return {
        "ok": True,
        "outcome": "exported",
        "document": document.name,
        "work_dir": str(work),
        "instances": r.rec["instances"],
        "components": r.rec["components"],
        "bodies": r.rec["bodies"],
        "exported": result["exported"],
        "skipped": result["skipped"],
        "hidden": len(result["hidden"]),
        "failed": result["failed"],
        "has_draft": (work / cli.DRAFT_TOML).is_file(),
        "blender": blender_str,
        "doc_modified_changed": after != r.before,
    }


def run(context) -> None:
    app = adsk.core.Application.get()
    ui = app.userInterface
    work = r = None
    try:
        design = adsk.fusion.Design.cast(app.activeProduct)
        if design is None:
            ui.messageBox("当前没有打开的设计", TITLE)
            return
        document = app.activeDocument            # 导出期间活动文档会临时换成 Furdf 的临时文档，这里先留着原文档
        mode = fui.choose_mode(ui)
        if mode is None:
            return
        cfg_path = cfg = None
        if mode == "materials":
            work = fui.pick_work_dir(ui)
        else:
            cfg_path = fui.pick_config(ui)
            if cfg_path is not None:
                work = cfg_path.parent
            else:
                work = fui.pick_work_dir(ui)         # 还没有配置，先导网格
        if work is None:
            return
        fui.remember_folder(work)                    # 下次选配置、选工作文件夹的对话框从这里打开
        r = _Run(ui, document, mode, work)
        if cfg_path is not None:
            diags = Diagnostics()
            cfg = config.load_config(cfg_path, diags)
            if cfg is None or diags.has_errors:
                r.finish("config_error", diags.format_text())
                return
        if mode == "materials":
            _materials_mode(r)
        else:
            _export_mode(r, design, cfg_path, cfg)
    except Exception:
        text = "生成失败：\n" + traceback.format_exc()
        if r is not None:
            try:
                r.record("crash")
            except Exception:
                pass                                # 记录写不了也不能挡住调用栈弹窗
        if work is not None:
            fui.show_text(ui, TITLE, text, Path(work) / "cache" / "fusion_last.txt")
        else:
            ui.messageBox(text, TITLE)

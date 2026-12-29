"""Blender 入口：blender -b --factory-startup --python blender_main.py -- <子命令和参数>。"""
import sys
import time
from pathlib import Path


def _after_dashes() -> list[str]:
    argv = sys.argv
    return argv[argv.index("--") + 1:] if "--" in argv else []


def _work_dir(args: list[str]) -> Path:
    """--config 的上一级，或 --work；都没有就是当前目录。"""
    cfg = work = None
    k = 0
    while k < len(args):
        a = args[k]
        for flag in ("--config", "--work"):
            if a == flag and k + 1 < len(args):
                val, k = args[k + 1], k + 1
            elif a.startswith(flag + "="):
                val = a[len(flag) + 1:]
            else:
                continue
            if flag == "--config":
                cfg = val
            else:
                work = val
        k += 1
    if cfg:
        return Path(cfg).expanduser().resolve().parent
    return Path(work).expanduser() if work else Path.cwd()


def main(argv=None) -> int:
    here_dir = Path(__file__).resolve().parent
    if (here_dir / "furdf").is_dir():
        root = str(here_dir)
        if root not in sys.path:
            sys.path.insert(0, root)
    elif len(here_dir.parents) > 1 and (here_dir.parents[1] / "furdf").is_dir():
        site_dir = here_dir.parents[1]
        root = str(site_dir)
        if root not in sys.path:
            if (site_dir / "numpy").exists():
                sys.path.append(root)
            else:
                sys.path.insert(0, root)
    args = list(_after_dashes() if argv is None else argv)

    from furdf.blender import compat, steps
    from furdf.core import cli, launcher, selftest
    from furdf.core.diag import Diagnostics

    selftest.set_environment(compat.version_string())
    diags = Diagnostics()
    if not compat.check_version(diags):
        text = diags.format_text()
        print(text)
        if not args or args[0].startswith("-") or args[0] == "build":
            work = _work_dir(args[1:] if args and args[0] == "build" else args)
            if work.is_dir():
                launcher.reset_status(work / "cache" / "build", state="error", error=text, heartbeat=time.time())
        return 1
    steps.register_all()
    return cli.main(args)


if __name__ == "__main__":
    sys.exit(main())

import importlib.util
import subprocess
from types import ModuleType

from helpers.build import REPO

TOOL = REPO / "Furdf"


def load_tool(name: str) -> ModuleType:
    """按路径加载 tools/<name>.py。"""
    spec = importlib.util.spec_from_file_location(f"tools_{name}", REPO / "tools" / f"{name}.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def tracked_files() -> list[str]:
    """files a commit would contain: tracked plus untracked-but-not-ignored, relative to the repo root, forward slashes"""
    out = subprocess.run(["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"],
                         cwd=REPO, check=True, capture_output=True).stdout.decode("utf-8")
    return sorted({p for p in out.split("\0") if p})

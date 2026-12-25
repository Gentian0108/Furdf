"""Fusion 端的对话框：模态弹窗、文件 / 文件夹选择、长文字截断、进度框。
只用模态对话框，不注册事件处理器，不开线程。"""
import os
from pathlib import Path

import adsk
import adsk.core

MODE_TEXT = (
    "Furdf：请选择要做的事\n\n"
    "否：只生成「填写材料」——结构清单、提示词包、配置模板，几十秒，不导网格。\n\n"
    "是：除了填写材料，还导出原始网格（有配置文件，或设计里已有 Fusion 关节 / 刚性组，就接着自动启动 Blender 构建）。"
    "大型总装（5201 个零件×实体）实测约 1 分钟；导出时 Fusion 会临时多开一个未命名文档标签，导完自动关掉，你的总装不会被改。\n\n"
    "取消：什么也不做。"
)


def choose_mode(ui) -> str | None:
    result = ui.messageBox(MODE_TEXT, "Furdf", adsk.core.MessageBoxButtonTypes.YesNoCancelButtonType,
                           adsk.core.MessageBoxIconTypes.QuestionIconType)
    if result == adsk.core.DialogResults.DialogYes:
        return "export"
    if result == adsk.core.DialogResults.DialogNo:
        return "materials"
    return None


def _state_file() -> Path:
    home = os.environ.get("FURDF_HOME")             # 和自检记录 selftest.json 放在同一处：$FURDF_HOME，默认 ~/.furdf
    return (Path(home).expanduser() if home else Path.home() / ".furdf") / "last_folder.txt"


def remember_folder(folder: Path) -> None:
    """记下这次用的文件夹，下一次的选择对话框从这里打开。写不进去（主文件夹没权限等）不算错，只是下次回到主文件夹。"""
    try:
        path = _state_file()
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(str(folder), encoding="utf-8")
    except (OSError, RuntimeError):
        pass


def remembered_folder() -> str:
    """对话框的起始文件夹：上次用的；没记过或那个文件夹已经不在了，用用户的主文件夹；
    连主文件夹都找不到就返回空串（不设，交给 Fusion 的默认）。不写死任何项目文件夹。"""
    try:
        text = _state_file().read_text(encoding="utf-8").strip()
        if text and Path(text).is_dir():
            return text
    except (OSError, RuntimeError, ValueError):
        pass
    try:
        return str(Path.home())
    except RuntimeError:
        return ""


def pick_work_dir(ui) -> Path | None:
    dialog = ui.createFolderDialog()
    dialog.title = "Furdf：选工作文件夹（结构清单、网格缓存和配置都放这里）"
    start = remembered_folder()
    if start:
        dialog.initialDirectory = start
    if dialog.showDialog() != adsk.core.DialogResults.DialogOK:
        return None
    return Path(dialog.folder)


def pick_config(ui) -> Path | None:
    dialog = ui.createFileDialog()
    dialog.title = "Furdf：选配置文件（还没有，或想用设计关节一键构建 / 自动找已有配置，请点取消）"
    start = remembered_folder()
    if start:
        dialog.initialDirectory = start
    dialog.filter = "配置文件 (*.toml);;所有文件 (*.*)"
    dialog.isMultiSelectEnabled = False
    if dialog.showOpen() != adsk.core.DialogResults.DialogOK:
        return None
    return Path(dialog.filename)


def clip_text(text: str, full_path: Path, max_lines: int = 25, max_chars: int = 2000) -> tuple[str, bool]:
    clipped = False
    lines = text.splitlines()
    if len(lines) > max_lines:
        clipped = True
        text = "\n".join(lines[:max_lines - 1] + [f"……还有 {len(lines) - max_lines + 1} 行，完整内容见 {full_path}"])
    if len(text) > max_chars:
        clipped = True
        text = text[:max_chars] + f"\n……内容太长，完整内容见 {full_path}"
    return text, clipped


def show_text(ui, title: str, text: str, full_path: Path) -> None:
    full_path = Path(full_path)
    full_path.parent.mkdir(parents=True, exist_ok=True)
    with open(full_path, "w", encoding="utf-8", newline="\n") as f:
        f.write(text)
    shown, _ = clip_text(text, full_path)
    ui.messageBox(shown, title)


class Progress:
    """进度框。取消按钮开着：update 返回 False 就是用户点了取消。"""

    def __init__(self, ui, title: str):
        self._ui = ui
        self._title = title
        self._box = None
        self._max = 1

    def start(self, message: str, total: int) -> None:
        self._max = max(int(total), 1)
        self._box = self._ui.createProgressDialog()
        self._box.isCancelButtonShown = True      # Fusion 默认不显示取消按钮，不开就永远取消不了
        self._box.show(self._title, message, 0, self._max)

    def update(self, done: int, total: int, message: str = "") -> bool:
        box = self._box
        if box is None:
            return True
        if message:
            box.message = message
        value = done if total == self._max else (round(self._max * done / total) if total > 0 else 0)
        box.progressValue = max(0, min(int(value), self._max))
        adsk.doEvents()
        return not box.wasCancelled

    def close(self) -> None:
        if self._box is not None:
            self._box.hide()
            self._box = None

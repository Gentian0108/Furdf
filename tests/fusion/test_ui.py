import os
import shutil
from pathlib import Path

from fakes.adsk import core


def test_long_text_is_clipped_and_saved(fake_adsk, tmp_path):                 # Review Focus 4
    fake_adsk()
    from furdf.fusion import ui as fui
    long = "\n".join(f"E204 第 {i} 个零件没人认领" for i in range(1, 201))
    full = tmp_path / "cache" / "fusion_last.txt"
    shown, clipped = fui.clip_text(long, full)
    assert clipped is True and len(shown.splitlines()) == 25 and shown.splitlines()[:24] == long.splitlines()[:24]
    assert shown.splitlines()[-1] == f"……还有 176 行，完整内容见 {full}"
    assert fui.clip_text("短\n消息", full) == ("短\n消息", False)
    wide, _ = fui.clip_text("x" * 5000, full)
    assert wide == "x" * 2000 + f"\n……内容太长，完整内容见 {full}"
    box = core.UserInterface()
    fui.show_text(box, "Furdf", long, full)
    assert box.boxes[0]["text"] == shown and box.boxes[0]["title"] == "Furdf" and full.read_text(encoding="utf-8") == long
    pbox = core.UserInterface(cancel_when=lambda pd: True)
    prog = fui.Progress(pbox, "进度")
    prog.start("开始", 10)
    assert prog._box.isCancelButtonShown is True and prog.update(1, 10) is False   # 取消按钮开着，点了取消 update 才返回 False


def test_pickers_open_in_the_last_used_folder_or_the_home_folder(fake_adsk, tmp_path):
    fake_adsk()
    from furdf.fusion import ui as fui
    assert Path(os.environ["FURDF_HOME"]).is_dir() and not (Path(os.environ["FURDF_HOME"]) / "last_folder.txt").exists()    # fake_adsk 已把记录位置指进临时文件夹
    box = core.UserInterface(files=[None] * 3, folders=[None] * 3)
    fui.pick_config(box); fui.pick_work_dir(box)
    assert [d.initialDirectory for d in box.dialogs] == [str(Path.home())] * 2                 # 没记过：用户的主文件夹（不是 Fusion 自己上次停的地方）
    work = tmp_path / "上次的 工作文件夹"; work.mkdir()
    fui.remember_folder(work)
    fui.pick_config(box); fui.pick_work_dir(box)
    assert [d.initialDirectory for d in box.dialogs[2:]] == [str(work)] * 2                     # 记过：从上次的文件夹打开
    shutil.rmtree(work)
    fui.pick_config(box)
    assert box.dialogs[-1].initialDirectory == str(Path.home())                                 # 记的那个文件夹已经不在了：回主文件夹


def test_remembering_a_folder_never_raises(fake_adsk, tmp_path, monkeypatch):
    fake_adsk()
    from furdf.fusion import ui as fui
    blocker = tmp_path / "占位的文件"; blocker.write_text("不是文件夹", encoding="utf-8")
    monkeypatch.setenv("FURDF_HOME", str(blocker))                                              # 记录的位置被一个普通文件占了：写不进去，也不能让弹窗流程崩
    fui.remember_folder(tmp_path)
    monkeypatch.setattr(Path, "home", staticmethod(lambda: (_ for _ in ()).throw(RuntimeError("没有主文件夹"))))
    box = core.UserInterface(files=[None]); fui.pick_config(box)
    assert box.dialogs[0].initialDirectory == ""                                                # 连主文件夹都找不到：不设，交给 Fusion 的默认


def test_mode_and_config_dialogs_hint_oneclick_joint_export(fake_adsk):
    fake_adsk()
    from furdf.fusion import ui as fui
    assert "关节" in fui.MODE_TEXT and "刚性组" in fui.MODE_TEXT
    box = core.UserInterface(answers=[core.DialogResults.DialogYes, core.DialogResults.DialogNo, core.DialogResults.DialogCancel], files=[None])
    assert fui.choose_mode(box) == "export"
    assert fui.choose_mode(box) == "materials"
    assert fui.choose_mode(box) is None
    assert fui.pick_config(box) is None
    assert "取消" in box.dialogs[0].title and "关节" in box.dialogs[0].title



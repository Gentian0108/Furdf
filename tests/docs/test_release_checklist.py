import fnmatch
import re

import pytest

from helpers.private import ROBOT_WORDS, find_words, private_words   # 禁用词规则，定义在 tests/helpers/private.py
from helpers.tools import REPO, tracked_files

PUBLIC = not (REPO / "docs" / "superpowers").is_dir()   # 公开版已删 docs/superpowers/，也没有清单
ALLOW = {"tests/unit/test_guards.py", "tests/docs/test_release_checklist.py", "tests/helpers/private.py"} | (set() if PUBLIC else {"README.md"})
TEXT_SUFFIXES = {".py", ".toml", ".md", ".json", ".jsonl", ".txt", ".urdf", ".xml", ".dae", ".manifest", ".command", ".bat", ".sh", ".yml", ""}
ENTRY = re.compile(r"^- `([^`]+)`", re.M)


def checklist() -> tuple[str, list[str]]:
    """README 里「## 公开前要删或换的清单」到下一个「\\n## 」之间的文字，和其中每行 ^- `([^`]+)` 取出的路径或通配；公开版没有这一节，返回空"""
    if PUBLIC:
        return "", []
    text = (REPO / "README.md").read_text(encoding="utf-8")
    body = text.split("## 公开前要删或换的清单\n", 1)[1].split("\n## ", 1)[0]
    return body, ENTRY.findall(body)


def covered(path: str, entries: list[str]) -> bool:
    """任一条目命中：以 / 结尾的按前缀比，其余用 fnmatch.fnmatchcase"""
    return any(path.startswith(e) if e.endswith("/") else fnmatch.fnmatchcase(path, e) for e in entries)


def test_detectors():
    entries = ["examples/zorbot/", "tests/acceptance/test_zorbot*.py"]
    assert covered("examples/zorbot/ref/a.urdf", entries) and covered("tests/acceptance/test_zorbot_frames.py", entries)
    assert not covered("examples/zorbotx.toml", entries) and not covered("docs/usage.md", entries)
    words = ("zorbot", "ZX900", "Tern", "大Arm")   # 编出来的示例词，只用来测检测规则本身
    assert find_words('pattern = "internal"  # external', words) == []
    assert find_words('Tern1 的外壳，output = "~/zorbot_urdf"，zx900-12，大arm 关节', words) == ["zorbot", "ZX900", "Tern", "大Arm"]


def test_checklist_entries_are_real_and_it_also_says_what_to_add():
    if PUBLIC:
        pytest.skip("公开版没有「公开前要删或换的清单」")
    files = tracked_files()
    section, entries = checklist()
    assert entries and [e for e in entries if not any(covered(f, [e]) for f in files)] == []
    assert [m for m in ("LICENSE", "英文", "CI", "git 历史") if m not in section] == []


def test_every_file_with_private_robot_content_is_on_the_checklist():
    if not ROBOT_WORDS:
        pytest.skip("词表 ROBOT_WORDS 是空的：公开版不带具体机器人的词")
    _section, entries = checklist()
    bad = []
    for rel in tracked_files():
        p = REPO / rel
        if rel in ALLOW or p.suffix.lower() not in TEXT_SUFFIXES or covered(rel, entries):
            continue
        if private_words(p.read_text(encoding="utf-8", errors="ignore")):
            bad.append(rel)
    assert bad == []

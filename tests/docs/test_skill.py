import re
import pytest
from helpers.tools import REPO, tracked_files

SKILL = REPO / "skill" / "furdf" / "SKILL.md"
ASCII_WORDS = ("claude", "anthropic", "openai", "chatgpt", "gpt", "codex", "gemini", "google", "copilot", "github", "microsoft",
               "cursor", "windsurf", "cline", "aider", "deepseek", "qwen", "kimi", "moonshot", "doubao", "ernie", "baidu",
               "glm", "zhipu", "llama", "mistral", "grok", "hunyuan", "tencent", "alibaba", "trae", "kiro", "opencode", "goose",
               "todowrite", "apply_patch", "str_replace", "webfetch", "websearch", "web_search")
CJK_WORDS = ("通义", "千问", "豆包", "文心", "智谱", "混元", "元宝", "讯飞", "星火", "月之暗面", "百度", "阿里", "腾讯")
STEPS = ["### 1. 拿到填写材料", "### 2. 起草配置", "### 3. 只检查配置", "### 4. 构建", "### 5. 看渲染图和报告",
         "### 6. 核对质量", "### 7. 对照手册核对传感器", "### 8. 修改后再跑", "### 9. 交给用户确认"]


def split_frontmatter(text) -> tuple[dict[str, str], str]:
    """按 "\\n" 切行：第一行必须是 ---；到下一个 --- 之间只许「键: 值」单行。返回（键值, 正文）。"""
    lines = text.split("\n")
    assert lines[0] == "---"
    end = lines.index("---", 1)
    meta = {}
    for line in lines[1:end]:
        key, sep, value = line.partition(": ")
        assert sep and re.fullmatch(r"[a-z-]+", key), line
        meta[key] = value
    return meta, "\n".join(lines[end + 1:])


def yaml_plain_problems(v: str) -> list[str]:
    """严格 YAML 解析器可能当成非纯文本的写法，命中的各写一句原因。"""
    problems = []
    if not v or v != v.strip():
        problems.append("为空或首尾有空白")
    if ": " in v or v.endswith(":"):
        problems.append("含「: 」或以「:」结尾")
    if " #" in v:
        problems.append("含「 #」")
    if v and v[0] in "!&*-?|>'\"%@`[]{},#:":
        problems.append("首字符是 YAML 的特殊字符")
    if "\t" in v:
        problems.append("含制表符")
    if v.lower() in ("true", "false", "null", "yes", "no", "on", "off", "~") or re.fullmatch(r"[-+]?[0-9.]+", v):
        problems.append("会被解析成布尔、空值或数字")
    return problems


def vendor_words(text: str) -> list[str]:
    low = text.lower()
    found = [w for w in ASCII_WORDS if re.search(rf"(?<![a-z0-9_]){re.escape(w)}(?![a-z0-9_])", low)]
    return found + [w for w in CJK_WORDS if w in text]


def load():
    return split_frontmatter(SKILL.read_text(encoding="utf-8"))


def test_frontmatter_follows_the_open_format():
    meta, body = load()
    assert set(meta) == {"name", "description"} and meta["name"] == SKILL.parent.name == "furdf"
    assert re.fullmatch(r"[a-z0-9]+(-[a-z0-9]+)*", meta["name"]) and 1 <= len(meta["name"]) <= 64
    assert 1 <= len(meta["description"]) <= 1024 and len(body.splitlines()) < 500
    assert [f for f in tracked_files() if f.startswith("skill/furdf/")] == ["skill/furdf/SKILL.md"]


def test_frontmatter_survives_a_strict_yaml_parser():
    meta, _body = load()
    assert yaml_plain_problems(meta["name"]) == [] and yaml_plain_problems(meta["description"]) == []
    data = SKILL.read_bytes()
    assert data[:4] == b"---\n" and b"\r" not in data            # 没有 BOM，第一行就是分隔线，LF 换行


@pytest.mark.parametrize("value", ["用途: 导出 URDF", "导出 URDF #机器人", '"带引号"', "- 列表", "yes", "12.5", "结尾是冒号:", " 前面有空格"])
def test_strict_checker_catches(value):
    assert yaml_plain_problems(value) != []


def test_detectors_catch_and_do_not_cry_wolf():
    assert yaml_plain_problems("带全角冒号：没问题（TOML），能用") == []
    assert vendor_words("交给 Claude Code 或 GPT-4，也可以用通义千问，用 TodoWrite 记") == ["claude", "gpt", "todowrite", "通义", "千问"]
    assert vendor_words("example root metadata cursory rerun.command check 一个字节都不变") == []


def test_no_vendor_names_and_install_note():
    note = (REPO / "skill" / "README.md").read_text(encoding="utf-8")
    assert vendor_words(SKILL.read_text(encoding="utf-8")) == [] and vendor_words(note) == []
    assert "~/.agents/skills/furdf" in note and "skill 装在哪" in note and "prompt.md" in note


def test_body_uses_only_work_folder_materials_in_the_agreed_order():
    _meta, body = load()
    for must in ("structure.txt", "prompt.md", "furdf_format.md", "config_template.toml", "report.md", "renders/", "cache/rerun.json",
                 "rerun.command check", "rerun.bat check", "blender_main.py -- ", "calib-add", "TODO", "不许编造", "total_mass_kg", "[[mass]]", "一次只问一个", "出处"):
        assert must in body, must
    assert not re.search(r"\]\((?!https?://)[^)]*\)", body)                                # 没有相对链接：文件夹会被单独复制走
    assert not re.search(r"(?<![\w/])(Furdf|tools|tests|docs|examples|skill)/", body)      # 不指向仓库里的东西
    pos = [body.index(s + "\n") for s in STEPS]
    assert pos == sorted(pos)


def test_skill_tells_the_agent_about_coacd():
    _meta, body = load()
    assert "pip install coacd" in body and "coacd_threshold" in body and "enabled = false" in body


def test_skill_asks_for_the_motor():
    _meta, body = load()
    for must in ("`motor`", "motors/", "什么电压", "规格书", "不许凭记忆", " v*", "往哪边"):
        assert must in body, must

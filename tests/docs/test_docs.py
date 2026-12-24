import json
import posixpath
import re
import tomllib
from pathlib import Path
from urllib.parse import unquote

import pytest

from furdf.core import cli, config, fill, pipeline
from furdf.core.diag import Diagnostics
from helpers.tools import REPO, tracked_files

DOC_FILES = ("README.md", "README.en.md", "docs/usage.md", "docs/extending.md", "docs/format.md", "docs/prompt_trials.md", "skill/README.md", "skill/furdf/SKILL.md")
DOCS = [d for d in DOC_FILES if (REPO / d).is_file()]
LINK = re.compile(r"\[[^\]]*\]\(([^)\s]+)\)")
CMD = re.compile(r"(?:rerun\.command|rerun\.bat|blender_main\.py[ \t]+--|furdf\.core\.cli)((?:[ \t]+[A-Za-z0-9_.,=/\-]+)*)")
TOML_BLOCK = re.compile(r"^```toml\n(.*?)^```", re.S | re.M)
REPO_PATH = re.compile(r"`((?:Furdf|tools|tests|docs|examples|skill)/[^`\s*<>]+)`")
README_SECTIONS = ["## 是什么", "## 需要什么", "## 没有 Fusion，先试试", "## 装进 Fusion", "## 三步上手", "## 三种填配置的办法", "## skill 装在哪",
                   "## 改配置后重跑", "## 状态和已知限制", "## 公开前要删或换的清单", "## 开发"]
if not (REPO / "docs" / "superpowers").is_dir():                       # 公开版：没有清单，改有许可证一节
    README_SECTIONS = [h for h in README_SECTIONS if h != "## 公开前要删或换的清单"] + ["## 许可证"]
LAUNCHERS = ("rerun.command", "rerun.bat")


@pytest.fixture(autouse=True)
def fresh_registry():
    pipeline.reset()
    yield
    pipeline.reset()


def read(rel):
    return (REPO / rel).read_text(encoding="utf-8")


def heading(text, head) -> re.Match:
    """二级标题所在的行；标题前可以有一个 emoji（「## 📦 装进 Fusion」也算「## 装进 Fusion」）。找不到就报错"""
    m = re.search(r"^## (?:[^\w\s]+ )?" + re.escape(head.removeprefix("## ")) + r"$", text, re.M)
    assert m, f"README 里没有标题 {head}"
    return m


def section(text, head):
    return text[heading(text, head).end() + 1:].split("\n## ", 1)[0]


def in_repo(path, files) -> bool:
    """去掉末尾 /：是入库文件，或是某个入库文件的上级目录"""
    path = path.rstrip("/")
    return path in files or any(f.startswith(path + "/") for f in files)


def commands(text) -> list[tuple[str, tuple[str, ...]]]:
    out = []
    for m in CMD.finditer(text):
        words = m.group(1).split()
        if words and words[0] in LAUNCHERS:    # 「rerun.command  rerun.bat」是文件清单，不是命令
            continue
        sub = words[0] if words and not words[0].startswith("-") else "build"
        out.append((sub, tuple(w for w in words if w.startswith("--"))))
    return out


def cli_help(sub, capsys) -> str | None:
    """cli.main([sub, "--help"])：退出码 0 返回标准输出，否则 None（返回值和 SystemExit 两种都接）"""
    capsys.readouterr()
    try:
        code = cli.main([sub, "--help"])
    except SystemExit as e:
        code = e.code
    out = capsys.readouterr().out
    return out if code in (0, None) else None


@pytest.mark.parametrize("rel", DOCS)
def test_links_and_backticked_paths_point_to_tracked_files(rel):
    files, text = set(tracked_files()), read(rel)
    links = [unquote(t.split("#", 1)[0]) for t in LINK.findall(text) if not re.match(r"[a-z][a-z0-9+.-]*:|#", t)]
    paths = [posixpath.normpath(posixpath.join(posixpath.dirname(rel), t)) for t in links] + REPO_PATH.findall(text)
    assert [p for p in paths if not in_repo(p, files)] == []


@pytest.mark.parametrize("rel", DOCS)
def test_toml_blocks_parse_and_full_configs_pass_static_checks(rel, tmp_path):
    for i, block in enumerate(TOML_BLOCK.findall(read(rel))):
        data, diags, p = tomllib.loads(block), Diagnostics(), tmp_path / f"block{i}.toml"
        p.write_text(block, encoding="utf-8")
        if {"robot", "base", "link"} <= set(data):                   # 完整的配置
            config.load_config(p, diags)
        elif "frame" in data and "robot" not in data:                # 标定文件
            config.load_calib(p, diags)
        assert not diags.has_errors, (rel, i, diags.format_text())


@pytest.mark.parametrize("rel", DOCS)
def test_documented_commands_exist_in_cli(rel, capsys):
    for sub, flags in commands(read(rel)):
        text = cli_help(sub, capsys)
        assert text is not None, f"{rel}：cli 没有子命令 {sub}"
        assert [f for f in flags if f not in text] == [], (rel, sub)


def test_cli_probe_rejects_unknown_subcommand(capsys):
    assert cli_help("validate", capsys) is None and "--mode" in cli_help("compare", capsys)


def test_commands_skips_launcher_listings():
    assert commands("重跑入口 rerun.command  rerun.bat   说明") == []
    assert commands("rerun.command compare a.urdf --mode axes") == [("compare", ("--mode",))]
    assert commands("rerun.command --force") == [("build", ("--force",))]


def test_heading_allows_one_leading_emoji():
    text = "## 📦 装进 Fusion\n安装\n## 🛠️ 开发\n开发\n## 装进 Fusion 的补充\n"
    assert heading(text, "## 装进 Fusion").start() == 0 and section(text, "## 开发") == "开发"
    with pytest.raises(AssertionError):
        heading("## 安装 装进 Fusion\n", "## 装进 Fusion")          # 前面是文字不是 emoji：不算


def test_readme_has_the_agreed_sections_and_statements():
    text = read("README.md")
    pos = [heading(text, h).start() for h in README_SECTIONS]
    assert pos == sorted(pos)
    for must in ("git clone", "脚本和附加模块", "Furdf/", "Windows 未实测", "fusion2urdf", "docs/usage.md", "docs/format.md",
                 "skill/README.md", f"提示词包上限 {fill.PROMPT_MAX_CHARS} 字符"):
        assert must in text, must
    assert [m for m in ("structure.txt", "prompt.md", "SKILL.md") if m not in section(text, "## 三种填配置的办法")] == []
    assert {sub for sub, _ in commands(text + read("docs/usage.md"))} == {"build", "check", "compare", "calib-add", "selftest", "materials"}


def test_readme_says_where_each_agent_looks_for_skills():
    rows = [ln for ln in section(read("README.md"), "## skill 装在哪").splitlines() if ln.startswith("|")]
    assert rows[0].replace(" ", "") == "|智能体|skill目录|核对日期|出处链接|" and "`~/.agents/skills/`" in rows[2]
    assert all(r.count("|") == 5 for r in rows)


def test_extending_guide_names_the_file_for_each_extension_point():
    text = read("docs/extending.md")
    for needle in ("Furdf/furdf/core/kinds/anchors.py", "Furdf/furdf/fusion/scan.py", "Furdf/furdf/core/kinds/directions.py",
                   "Furdf/furdf/core/kinds/joint_types.py", "Furdf/furdf/blender/preview.py", "Furdf/furdf/core/kinds/grounds.py",
                   "Furdf/sensors/", "Furdf/furdf/core/pipeline.py", "Furdf/furdf/blender/steps.py", "Furdf/spec/joint_clues.toml",
                   "tools/gen_docs.py"):
        assert f"`{needle}`" in text, needle


def test_no_local_absolute_paths():
    pat = re.compile(r"/Users/|/home/[a-z]|[A-Za-z]:\\Users\\")
    assert [rel for rel in DOCS if pat.search(read(rel)) or str(Path.home()) in read(rel)] == []


def test_prompt_limit_statement_matches_the_trial_record():
    text, n = read("README.md"), fill.PROMPT_MAX_CHARS
    rows = [ln for ln in read("docs/prompt_trials.md").splitlines() if re.match(r"^\|\s*(国产|海外)\s*\|", ln)]
    if f"提示词包上限 {n} 字符：已在两个模型上实测" in text:
        assert {ln.split("|")[1].strip() for ln in rows} == {"国产", "海外"}
    else:
        assert f"提示词包上限 {n} 字符：默认值，还没有在真实模型上实测" in text and rows == []


def test_readme_final_status_matches_the_acceptance_record():
    text = read("README.md")
    assert "开发中" not in text and "Windows 未实测" in text and re.search(r"验收 1（[^）]+）：通过", text)
    record = REPO / "examples" / "arm" / "acceptance.json"
    passed = record.is_file() and json.loads(record.read_text(encoding="utf-8"))["rounds"][-1]["verdict"] == "pass"
    assert (re.search(r"验收 2（开源机械臂）：(通过|未通过|未做)", text).group(1) == "通过") == passed
    mass_passed = record.is_file() and json.loads(record.read_text(encoding="utf-8"))["rounds"][-1].get("mass_verdict") == "pass"
    assert (re.search(r"验收 4（开源机械臂的质量）：(通过|未通过|未做)", text).group(1) == "通过") == mass_passed
    collision_passed = record.is_file() and json.loads(record.read_text(encoding="utf-8"))["rounds"][-1].get("collision_verdict") == "pass"
    assert (re.search(r"验收 6（开源机械臂的碰撞）：(通过|未通过|未做)", text).group(1) == "通过") == collision_passed


def test_acceptance_numbers_are_unique():
    pairs = re.findall(r"验收 (\d+)（([^）]+)）", read("README.md"))
    numbers, names = [n for n, _ in pairs], [name for _, name in pairs]
    assert pairs and len(set(numbers)) == len(numbers) and len(set(names)) == len(names), pairs


def test_readme_example_commands():
    lines = [ln for ln in section(read("README.md"), "## 没有 Fusion，先试试").splitlines() if "blender_main.py" in ln]
    assert len(lines) == 3, lines
    assert [ln for ln in lines if "--factory-startup" not in ln or "--work so101-example" not in ln] == []


def test_usage_tells_how_to_open_the_model_in_mujoco():
    assert "python -m mujoco.viewer" in read("docs/usage.md")


def test_docs_tell_how_to_install_coacd_for_the_mujoco_files():
    readme, usage = read("README.md"), read("docs/usage.md")
    assert "pip install coacd" in readme and "pip install coacd" in usage
    assert "Intel" in readme and "enabled = false" in section(readme, "## 需要什么")
    assert "第 3 组" in usage
    assert "meshes/collision/" in readme and "E904" in usage


def test_docs_no_longer_describe_the_single_hull_collision():
    for rel in ("README.md", "docs/usage.md", "Furdf/spec/guide.md"):
        text = read(rel)
        assert [w for w in ("凸包胖度", "凸包体积", "不用另装 Python", "计划在 0.6", "等 0.6", "没装不影响构建") if w in text] == [], rel


def test_usage_covers_local_motors_and_parts_that_push_each_other():
    text = read("docs/usage.md")
    for must in ("## 本地电机库", "motors/", "### 两个零件一加载就互相顶", "<exclude body1=", "写了 `effort` 或 `motor`"):
        assert must in text, must


def test_facts_removed_from_guide_are_in_usage():
    guide, usage = read("Furdf/spec/guide.md"), read("docs/usage.md")
    removed = ("按真实路径去重", "命令行工具", "重新编号", "地面以下", "哪次起跑", "网格的位置和 URDF 在 CAD 姿态下的位置")
    assert [w for w in removed if w in guide] == [] and [w for w in removed if w not in usage] == []


def test_hints_only_name_real_buttons():
    """报错和提示里让用户「选」或「运行」的东西，必须是弹窗里真有的按钮（按 README、使用说明里的叫法）。"""
    buttons = {"是（导出并构建）", "否（只生成填写材料）"}
    wrong = []
    for path in sorted((REPO / "Furdf" / "furdf").rglob("*.py")):
        text = path.read_text(encoding="utf-8")
        wrong += [f"{path.name}: {name}" for name in re.findall(r"(?:选|运行)「([^」]*)」", text) if name not in buttons]
        wrong += [f"{path.name}: {old}" for old in ("生成结构清单", "重新运行「导出网格」", "重新导出网格") if old in text]
    assert not wrong, wrong

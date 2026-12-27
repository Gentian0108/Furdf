from pathlib import Path
import re
import pytest
from helpers.private import private_words, sensor_words
from helpers.tools import REPO, tracked_files

SKILL = REPO / "skill" / "furdf" / "SKILL.md"
AUTO_SKILL = REPO / "skill" / "furdf-auto" / "SKILL.md"
ASCII_WORDS = ("claude", "anthropic", "openai", "chatgpt", "gpt", "codex", "gemini", "google", "copilot", "github", "microsoft",
               "cursor", "windsurf", "cline", "aider", "deepseek", "qwen", "kimi", "moonshot", "doubao", "ernie", "baidu",
               "glm", "zhipu", "llama", "mistral", "grok", "hunyuan", "tencent", "alibaba", "trae", "kiro", "opencode", "goose",
               "todowrite", "apply_patch", "str_replace", "webfetch", "websearch", "web_search")
CJK_WORDS = ("通义", "千问", "豆包", "文心", "智谱", "混元", "元宝", "讯飞", "星火", "月之暗面", "百度", "阿里", "腾讯")
STEPS = ["### 1. 拿到填写材料", "### 2. 起草配置", "### 3. 只检查配置", "### 4. 构建", "### 5. 看渲染图和报告",
         "### 6. 核对质量", "### 7. 对照手册核对传感器", "### 8. 修改后再跑", "### 9. 交给用户确认"]
AUTO_STEPS = ["### 1. 定位工具、工作文件夹与前置参考检索", "### 2. 后台静默从 Fusion 取图与环境预检", "### 3. 免打扰自动起草配置",
              "### 4. 自动闭环检查与大规模构建节奏", "### 5. 自检渲染图、提炼关键警告与核验状态", "### 6. 产物清理策略与 5 项交付清单"]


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
                 "rerun.command check", "rerun.bat check", "blender_main.py -- ", "calib-add", "import-step", "TODO", "不许编造",
                 "total_mass_kg", "[[mass]]", "一次只问一个", "出处"):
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


def load_auto():
    return split_frontmatter(AUTO_SKILL.read_text(encoding="utf-8"))


def test_auto_skill_frontmatter_and_strict_yaml():
    meta, body = load_auto()
    assert set(meta) == {"name", "description"} and meta["name"] == AUTO_SKILL.parent.name == "furdf-auto"
    assert re.fullmatch(r"[a-z0-9]+(-[a-z0-9]+)*", meta["name"]) and 1 <= len(meta["name"]) <= 64
    assert 1 <= len(meta["description"]) <= 1024 and len(body.splitlines()) < 500
    assert yaml_plain_problems(meta["name"]) == [] and yaml_plain_problems(meta["description"]) == []
    for must in ("Fusion", "STEP", "URDF", "MuJoCo", "furdf"):
        assert must in meta["description"], must
    assert "rerun.command" not in meta["description"] and "furdf.core.cli" not in meta["description"]
    data = AUTO_SKILL.read_bytes()
    assert data[:4] == b"---\n" and b"\r" not in data
    assert [f for f in tracked_files() if f.startswith("skill/furdf-auto/")] == ["skill/furdf-auto/SKILL.md"]


def test_auto_skill_and_readme_have_zero_vendor_private_or_local_paths():
    local_pat = re.compile(r"/Users/|/home/[a-z]|[A-Za-z]:\\Users\\")
    for p in (SKILL, AUTO_SKILL, REPO / "skill" / "README.md"):
        text = p.read_text(encoding="utf-8")
        assert vendor_words(text) == [], (p.name, vendor_words(text))
        assert private_words(text) == [] and sensor_words(text) == [], p.name
        assert not re.search(r"(?<![a-z0-9_])ros2?(?![a-z0-9_])", text.lower()), p.name
        assert not local_pat.search(text) and str(Path.home()) not in text, p.name


def test_auto_skill_wraps_furdf_as_nested_subskill_in_agreed_order():
    _meta, body = load_auto()
    assert not re.search(r"\]\((?!https?://)[^)]*\)", body)
    assert not re.search(r"(?<![\w/])(Furdf|tools|tests|docs|examples|skill)/", body)
    pos = [body.index(s + "\n") for s in AUTO_STEPS]
    assert pos == sorted(pos)
    pre = body[:pos[0]]
    for must in ("前置子技能", "furdf", "SKILL.md", "furdf_format.md"):
        assert must in pre, must


def test_auto_skill_covers_pull_step_import_drafting_guardrails_and_delivery():
    _meta, body = load_auto()
    for must in ("blender_main.py", "cache/rerun.json", "tool_dir", "FURDF_HOME", "realpath", "cache/structure.json",
                 "python3 -m furdf.core.cli import-step <STEP文件> --work", ".step", ".stp", "cadquery-ocp-novtk",
                 "python3 -m furdf.core.cli pull --work", "rerun.command pull", "rerun.bat pull",
                 "127.0.0.1:27182/mcp", "FURDF_FUSION_MCP", "--url", "cache/meshes/manifest.jsonl",
                 "Fusion MCP Server", "Esc", "furdf_format.md", "structure.txt",
                 "## 识别到的疑似传动机构台账", "## 电机型号匹配与近似变体提示",
                 "fusion_draft.toml", "config_template.toml", "front", "up", "[[mirror]]", "[[site]]",
                 "motor", "damping", "friction", "total_mass_kg", "[[mass]]", "# TODO", "不许编造",
                 "rerun.command check", "rerun.bat check", "0 个错误", "E904", "pip install coacd",
                 "report.md", "renders/", "overview.png", "front.png", "left.png", "moved.png",
                 "appearance.png", "<机器人名>_preview.html", "<机器人名>.urdf", "scene.xml", "calib-add"):
        assert must in body, must


def test_auto_skill_enforces_eight_field_tested_rules():
    _meta, body = load_auto()
    # 1. 前置参考检索与底盘优先朝向推断
    for must in ("参考 URDF", "calib.toml", "exclude", "装甲板", "轮组", "底板法向", "炮塔", "发射"):
        assert must in body, must
    # 2. 关节判定表与未建模自由度显式台账
    for must in ("关节判定表", "on_axis_at", "暂定限位", "四连杆", "串联代理", "拨盘", "摩擦轮", "可选/待确认自由度"):
        assert must in body, must
    # 3. 移动底盘 base 默认规则
    for must in ("轮式移动底盘", "footprint = true", 'ground = "lowest_point"', "固定底座"):
        assert must in body, must
    # 4. 安装预检、耗时预期、后台执行与缓存复用
    for must in ("find_python", "coacd", "mujoco", "后台", "cache/coacd/"):
        assert must in body, must
    # 5. 产物体积与清理保留策略
    for must in ("20 MB", "report.json", "_preview.blend", "cache/", "可选留存", "可清理"):
        assert must in body, must
    # 6. 核心警告精炼与 MuJoCo 未验证显式标注
    for must in ("3–5 条", "W704", "W801", "W802", "W803", "I901", "MJCF 已生成但未做加载验证"):
        assert must in body, must
    # 7. 电机与传感器匹配判定表（0.9.5 已内置 dm_j4310p_24v 与 dm_j4310_24v，近似变体示例采用 48V / 不同后缀对比）
    for must in ("电机与传感器判定表", "DM-J4310P-2EC 48V", "dm_j4310p_24v", "dm_j4310_24v", "part_origin", "bbox_center", "由 CAD 推断"):
        assert must in body, must
    # 8. 5 项最终交付清单（不再是旧的 4 项）
    assert "4 项假设与待确认清单" not in body
    checklist_items = (
        "1. **朝向、`[base]` 基准与已建模活动关节**",
        "2. **已识别但未建模的传动自由度及原因**",
        "3. **质量、材料与 0 质量项**",
        "4. **留空的电机、传感器与参数 `# TODO`**",
        "5. **核心警告精炼、产物体积与环境验证状态**",
    )
    pos = [body.index(item) for item in checklist_items]
    assert pos == sorted(pos)


def test_shared_rules_stay_consistent_between_furdf_and_furdf_auto():
    _meta, base_body = load()
    assert "只能来自内置库或厂家手册" not in base_body
    for must in ("参考 URDF", "轮式移动底盘", "footprint = true", 'ground = "lowest_point"',
                 "## 识别到的疑似传动机构台账", "## 电机型号匹配与近似变体提示",
                 "python3 -m furdf.core.cli import-step <STEP文件> --work",
                 "on_axis_at", "暂定限位", "可选/待确认自由度",
                 "DM-J4310P-2EC 48V", "dm_j4310p_24v", "dm_j4310_24v", "由 CAD 推断", "MJCF 已生成但未做加载验证"):
        assert must in base_body, must


def test_skills_cover_clean_urdf_wheels_and_mujoco_omni_options():
    _m1, base_body = load()
    _m2, auto_body = load_auto()
    for body in (base_body, auto_body):
        for must in ("单旋转关节整轮", "[[mujoco.wheel]]", '"omni"', '"mecanum"', 'base = "planar"', "不改动 URDF"):
            assert must in body, must
    assert "`[mujoco]` 默认不写" in base_body
    assert "普通非全向机器人默认省略 `[mujoco]`" in auto_body


def test_skills_cover_097_step_draft_sensor_collision_gripper_and_coacd():
    _m1, base_body = load()
    _m2, auto_body = load_auto()
    for body in (base_body, auto_body):
        for must in (
            "find_ocp_python",
            "step_draft.toml",
            "STEP 导入无 Fusion 整机质量原值",
            "prismatic",
            "闭环串联代理，待确认",
            "collision = false",
            "胖度 量不出",
        ):
            assert must in body, must


def test_skills_cover_098_zero_install_cli_uv_env_urdf_convex_and_smart_step_draft():
    _m1, base_body = load()
    _m2, auto_body = load_auto()
    for body in (base_body, auto_body):
        for must in (
            "./furdf-cli",
            "python3 Furdf",
            "FURDF_COACD_PYTHON",
            "FURDF_MUJOCO_PYTHON",
            "uv",
            'urdf_collision = "convex"',
            "largest_cylinder",
        ):
            assert must in body, must


def test_skills_cover_099_isaac_loop_and_web_self_collision():
    _m1, base_body = load()
    _m2, auto_body = load_auto()
    for body in (base_body, auto_body):
        for must in (
            "[isaac]",
            "_isaac_lab.py",
            "_isaac.urdf",
            "_sim2sim.json",
            "BFS",
            "DFS",
            "[[loop]]",
            "#chk-self-coll",
        ):
            assert must in body, must


def test_skill_readme_explains_both_skills_concisely():
    note = (REPO / "skill" / "README.md").read_text(encoding="utf-8")
    lines = note.strip().splitlines()
    assert 6 <= len(lines) <= 15
    for must in ("furdf", "furdf-auto", "MCP", ".step", "~/.agents/skills/", "~/.agents/skills/furdf", "skill 装在哪", "prompt.md"):
        assert must in note, must

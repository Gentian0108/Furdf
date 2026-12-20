# Furdf

中文 | [English](README.en.md)

![Furdf 演示：一份配置点亮每个 link，导出的关节能动](docs/media/furdf-promo.zh.gif)

Furdf 把 Fusion 里的机器人总装变成 URDF（机器人描述文件），靠一份你写的 TOML 配置驱动，不改你的 CAD 设计。在 Fusion 里点一次，得到 URDF、减面后的网格、一个能拖动关节的 Blender 预览，以及一份检查报告。

它做外观、关节、质量和碰撞体：link（连杆）怎么划分、关节的轴和原点、传感器坐标系、视觉和碰撞网格、每个 link 的质量和惯量。它不推算摩擦、阻尼，也不写任何仿真插件；需要时手工补进 URDF，或用附加 XML（extra_xml）贴进去——这一点和 fusion2urdf 一类会生成 Gazebo 插件的工具不同。

## 🤖 是什么

- 配置驱动：你告诉它「哪些零件归哪个 link、link 之间用什么关节连」，它照着生成，同一份配置可以反复重跑。
- 不改 CAD：Fusion 里只读，导出在 Furdf 自己建的临时文档里做，导完自动关。
- 一次得到：`<机器人名>.urdf`、`meshes/`、`<机器人名>_preview.blend`、`report.md`（检查报告）和 `renders/`（渲染图）。
- 配置怎么写：见 [docs/format.md](docs/format.md)；日常用法和命令：见 [docs/usage.md](docs/usage.md)；想加新写法或新传感器：见 [docs/extending.md](docs/extending.md)。

## 🔍 效果对比

左边是 Fusion 里的原始总装，右边是 Furdf 导出后自动生成的 Blender 预览：它由导出的 URDF 和减面后的网格读回来建成，每个 link 的坐标系和名字都标在上面，关节可以拖动。这台轮式机器人的模型不在仓库里；仓库自带的示例是 SO-101 机械臂（`examples/arm/`）。

| Fusion 里的原始总装 | Furdf 生成的 Blender 预览 |
| --- | --- |
| ![Fusion 里的轮式机器人原始总装](docs/media/compare-fusion.jpg) | ![Furdf 导出后在 Blender 里的预览，标着每个 link 的坐标系和名字](docs/media/compare-blender.jpg) |

## ⚖️ 和现有开源工具比

现有的开源 Fusion 导出工具（fusion2urdf 及其分支、ACDC4Robot、ExportURDF、fusion360descriptor、FusionSDF）走的是同一条路：读设计里已经建好的 Fusion 关节。导出前要先把设计整理成工具要的样子：每个 link 做成一个零部件，关节在 Fusion 里一个个建好，底座改名或固定，几个零件算一个 link 就建刚性组。

Furdf 走另一条路：哪些零件是一个 link、关节在哪，都写在配置里，设计原样不动。由此带来的好处：

- **不用在 CAD 里建关节，也不用重排零件树。** 从 STEP 导入、一个关节都没有的总装可以直接用，`examples/arm/` 的 SO-101 就是这样做出来的。关节轴指到设计里已有的几何上，比如「这个舵机上最大的圆柱面」。
- **设计文件只读。** fusion2urdf 的说明要求先复制一份设计再运行，因为脚本会改模型；Furdf 只在自己建的临时文档里导出，导完自动关。
- **结果自带检查。** 每次构建都出检查报告、四个视角的渲染图和一个关节能拖动的 Blender 预览；手上有参考 URDF 时，`compare` 逐项比出坐标系、关节轴、网格和惯量差多少。
- **配置是一份文本。** 能进版本管理、能看差异；设计改了，同一份配置重跑一遍就行。也可以交给大模型起草（提示词包和智能体 skill）。
- **网格按偏差上限减面。** 默认最多偏 0.1 mm（`mesh_max_dev_mm`），不用自己再拿别的软件减面。
- **质量可以按规则写。** 外购件按规格书的质量、打印件按材料密度，连同出处一起记在配置里；没写规则的零件按 Fusion 的材料算，并在报告里列出来。
- **只出标准 URDF。** 不绑定某个仿真软件，不生成启动文件和插件。

这些情况用别的工具更合适：

- 设计里的关节已经建得很规整：直接读关节的工具不用写配置，更省事。
- 需要 SDF 或 MJCF：ACDC4Robot 和 FusionSDF 直接出，Furdf 只出 URDF。
- 想要现成的仿真启动文件：fusion2urdf 一类会一起生成，Furdf 不生成。
- 不想装 Blender：Furdf 的减面和预览都靠它。

各工具的做法按它们自己的说明核对，核对日期 2026-12-18：

| 工具 | 说明里写的做法 | 出处 |
|---|---|---|
| fusion2urdf | 提醒「This script will change your model」，要先复制设计；不支持嵌套零部件；底座要改名成 `base_link`；只支持刚性、滑动、旋转三种关节 | https://github.com/syuntoku14/fusion2urdf |
| ACDC4Robot | 出 URDF、SDF、MJCF；零部件之间用 Fusion 关节连成一棵树 | https://github.com/bionicdl-sustech/ACDC4Robot |
| ExportURDF | 每个 link 是一个顶层零部件，用 Fusion 关节连接；不改设计 | https://github.com/david-dorf/ExportURDF |
| fusion360descriptor | 读 Fusion 关节和刚性组；导出前能预览关节关系；导出设置可以存成 YAML | https://github.com/cadop/fusion360descriptor |
| FusionSDF | 出 SDF；每个 link 是一个零部件，一个刚性组算一个 link | https://github.com/andreasBihlmaier/FusionSDF |

## 🧰 需要什么

- Fusion（Windows 或 Mac 版）。
- Blender：生成预览和减面网格时在后台用，Furdf 自己找（找法见 `docs/usage.md` 的常见问题）。
- 不用另装 Python：Fusion 和 Blender 自带。

## 📦 装进 Fusion

1. 取得 Furdf，两种方式任选：
   - 不用 git：到 [Releases](https://github.com/Gentian0108/Furdf/releases/latest) 下载 `Furdf-<版本号>.zip` 并解压。
   - 用 git：`git clone https://github.com/Gentian0108/Furdf.git`。
2. 在 Fusion 里按 `Shift+S`，打开「脚本和附加模块」，点「+」，选「来自我的电脑的脚本」，选解压出来或克隆下来的 `Furdf/` 文件夹。
3. 以后更新：下载包方式就用新解压的文件夹替换原来那个（放在同一个位置）；git 方式在仓库文件夹里运行 `git pull`。两种都不用在 Fusion 里重新添加。

## 🚀 三步上手

1. 在 Fusion 里打开总装，运行 Furdf。弹窗里选「否（只生成填写材料）」，再选一个空文件夹当工作文件夹。几十秒后，文件夹里出现 `structure.txt`（零件树和候选关节轴）、`prompt.md`（提示词包）、`furdf_format.md`（格式说明）和 `config_template.toml`（配置模板）。
2. 把模板另存成 `<机器人名>.toml`，照 `structure.txt` 填好。然后在工作文件夹里运行 `./rerun.command check`（Windows 是 `rerun.bat check`），按报错改，直到没有错误。
3. 再次运行 Furdf，弹窗里选「是（导出并构建）」，选工作文件夹和这份配置，等摘要弹出。整机导出约 1 分钟；导出时 Fusion 会临时多一个未命名文档标签，导完自动关。

成品默认放在配置文件所在的文件夹（配置存在工作文件夹里，就是工作文件夹）：

- `<机器人名>.urdf` 和 `meshes/`：URDF 和每个 link 的网格。
- `<机器人名>_preview.blend`：能拖动关节的 Blender 预览。
- `report.md` 和 `report.json`：检查报告。
- `renders/`：渲染图，四个固定视角（overview、front、left、top）；有关节能动时再多一张 `moved.png`（关节动过之后的样子）。

完整的例子见 `examples/arm/`（配置、参考 URDF、验收记录、报告和渲染图；STEP 按其中的 SOURCE.md 自己下载，在 Fusion 里打开后再构建）。

## 📝 三种填配置的办法

1. 手填：对照 `structure.txt` 和 `furdf_format.md`（同一份内容也在 [docs/format.md](docs/format.md)）自己写，写完运行 `check`。
2. 提示词包：把工作文件夹里的 `prompt.md` 整个贴给任意大模型，只把回复里代码块内的 TOML 存成配置，再运行 `check`。
3. 智能体 skill：让能读写文件、能运行命令的智能体替你起草并调通。安装见 [skill/README.md](skill/README.md)，skill 本体是 `skill/furdf/SKILL.md`。

## 🧩 skill 装在哪

下表的目录是用户级（所有项目共用）的位置，按各家官方文档核对。第一行是多家都读的通用位置，优先用它。

| 智能体 | skill 目录 | 核对日期 | 出处链接 |
|---|---|---|---|
| 通用约定（Agent Skills 规范站） | `~/.agents/skills/` | 2026-12-09 | https://agentskills.io/client-implementation/adding-skills-support |
| Claude Code | `~/.claude/skills/` | 2026-12-09 | https://code.claude.com/docs/en/skills |
| Codex CLI | `~/.agents/skills/` | 2026-12-09 | https://learn.chatgpt.com/docs/build-skills |
| Gemini CLI | `~/.gemini/skills/` 或 `~/.agents/skills/` | 2026-12-09 | https://geminicli.com/docs/cli/skills/ |
| GitHub Copilot | `~/.copilot/skills/` 或 `~/.agents/skills/` | 2026-12-09 | https://docs.github.com/en/copilot/concepts/agents/about-agent-skills |
| Cursor | `~/.cursor/skills/` 或 `~/.agents/skills/` | 未核对 | 未核对 |
| OpenCode | `~/.config/opencode/skills`（也读 `~/.claude/skills`、`~/.agents/skills`） | 2026-12-09 | https://opencode.ai/docs/skills/ |
| Goose | `~/.agents/skills/` | 2026-12-09 | https://goose-docs.ai/docs/guides/context-engineering/using-skills/ |

各家的目录以它们自己的文档为准，表里的日期是核对当天。

## 🔁 改配置后重跑

在工作文件夹里双击 `rerun.command`（Windows 是 `rerun.bat`），或在终端里带上子命令运行，例如 `./rerun.command check`。六个子命令（`build`、`check`、`compare`、`calib-add`、`selftest`、`materials`）和每个参数见 [docs/usage.md](docs/usage.md) 的「命令一览」。改配置不用回 Fusion；设计本身改了才需要再运行 Furdf 导出网格。

## 📋 状态和已知限制

当前版本 0.3.0：在 0.2.0 的质量和惯量之上加了碰撞体（`<collision>` 和显示同一个网格、CAD 姿态下的穿插检查、报告「碰撞」一节、可选的 `[gazebo]` 和附加 XML）；0.3.0 之前的配置下次构建会自动带上 `<collision>`，写 `collision = false` 可关掉。

- Windows 未实测
- Blender：只在 5.2.3 上实测过（4.2 按接口文档兼容，未实测）
- 提示词包上限 60000 字符：默认值，还没有在真实模型上实测
- 验收 1（一台真实轮式机器人的坐标系回归，数据不公开）：通过（有一处 0.013 mm 的差别，人工核对后放行）
- 验收 2（开源机械臂）：通过（11 项差别经人工核对来自上游模型，见 `examples/arm/acceptance.json`）
- 验收 4（开源机械臂的质量）：通过（7 个 link 的惯量差别经人工核对来自质量假设不同：本工具按实心 PLA，上游按打印设置；见 `examples/arm/acceptance.json`）
- 验收 4（开源机械臂的碰撞）：通过（SO-101 每个有网格的 link 都带 `<collision>`；穿插检查 6 对全是相邻的 link，不相邻的 0 对；见 `examples/arm/acceptance.json`）
- 验收 5（同一台真实机器人的质量自查，数据不公开）：通过（读物理属性用了 0.16 秒，不超过 5 秒）

## 🛠️ 开发

- 跑测试：先装 [uv](https://docs.astral.sh/uv/)（Python 环境管理工具，`tools/t` 用它临时拉起对应版本的 Python 和 pytest），再运行 `tools/t`（默认 Python 3.11）；`PY=3.14 tools/t`（换 3.14）。没装 Blender 或没有本机验收数据的测试会带原因跳过。
- 自动测试：推到 GitHub 后，`.github/workflows/test.yml` 会在 Windows、Mac、Linux 上用 Python 3.11 和 3.14 各跑一遍。
- 改了配置写法的说明或传感器库后，运行 `python3 tools/gen_docs.py` 重新生成 `docs/format.md`，再提交它。
- 想加新的锚点、轴向、关节类型、地面取法、传感器或输出：见 [docs/extending.md](docs/extending.md)。

## 📄 许可证

[Apache-2.0](LICENSE)。`examples/arm/` 里的 SO-101 参考 URDF 和网格来自上游 SO-ARM100，同样是 Apache-2.0，来源和原许可证见 [examples/arm/SOURCE.md](examples/arm/SOURCE.md) 和 `examples/arm/UPSTREAM_LICENSE`。

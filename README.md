# Furdf

中文 | [English](README.en.md)

[![测试](https://github.com/Gentian0108/Furdf/actions/workflows/test.yml/badge.svg)](https://github.com/Gentian0108/Furdf/actions/workflows/test.yml)
[![最新版本](https://img.shields.io/github/v/release/Gentian0108/Furdf)](https://github.com/Gentian0108/Furdf/releases/latest)
[![许可证](https://img.shields.io/github/license/Gentian0108/Furdf)](LICENSE)

**在 Fusion 里一个关节都不用建：写一份 TOML 配置（或让 AI 智能体替你写），就能导出 URDF、MuJoCo 模型、减面网格、能拖动关节的 Blender 预览和检查报告。**

![Furdf 演示：一份配置点亮每个 link，导出的关节能动](docs/media/furdf-promo.zh.gif)

**最快 4 步**（每步的细节见后面各节）：

1. 到 [Releases](https://github.com/Gentian0108/Furdf/releases/latest) 下载 `Furdf-<版本号>.zip` 并解压；在 Fusion 里按 `Shift+S`，点「+」，选「来自我的电脑的脚本」，选包里的 `Furdf/` 文件夹。
2. 在 Fusion 里打开总装，运行 Furdf，弹窗选「否」，再选一个空文件夹。
3. 把包里的 `skill/furdf/SKILL.md` 放进 `~/.agents/skills/furdf/`（Claude Code 用 `~/.claude/skills/furdf/`），在那个空文件夹里打开智能体，说「用 furdf skill 给这台机器人写配置」，回答它的问题。
4. 再运行 Furdf，弹窗选「是」，选写好的配置，等摘要弹出：URDF、网格、预览和报告都在那个文件夹里。

手上没有 Fusion？也能[先用现成的示例跑一遍](#-没有-fusion先试试)。

想要 MuJoCo（物理仿真器）的模型，先在终端里敲一次 `pip install coacd`（CoACD 是把凹的网格拆成凸块的开源工具，MuJoCo 的碰撞体要靠它）；不装的话构建会报 E904，MuJoCo 文件不写，其余文件照常输出，见[需要什么](#-需要什么)。

[安装](#-装进-fusion) · [没有 Fusion 先试试](#-没有-fusion先试试) · [三步上手](#-三步上手) · [用 skill 写配置](#-三种填配置的办法) · [文档](docs/usage.md) · [常见问题](#-常见问题) · [反馈](#-反馈和参与)

## 🤖 是什么

Furdf 是 Fusion 的脚本，把机器人总装变成 URDF（机器人描述文件，仿真和运动规划软件都读它）和 MuJoCo 的 MJCF 模型。

- 配置驱动：你告诉它「哪些零件归哪个 link、link 之间用什么关节连」，它照着生成，同一份配置可以反复重跑。
- 不改 CAD：Fusion 里只读，导出在 Furdf 自己建的临时文档里做，导完自动关。
- 做哪些内容：link（连杆）怎么划分、关节的轴和原点、传感器坐标系、视觉和碰撞网格、每个 link 的质量和惯量。
- 一次得到：`<机器人名>.urdf`、`meshes/`、`<机器人名>_preview.blend`、`report.md`（检查报告）和 `renders/`（渲染图）。
- 同时输出 MuJoCo 的 MJCF 模型：`<机器人名>.xml` 和 `scene.xml`。能动的关节默认带执行器，刚度按关节带动的惯量和自重算；碰撞体用 CoACD 拆成若干凸块，夹爪的缝不会被填平；每次构建自动和 URDF 比对结构。用法见 [docs/usage.md](docs/usage.md) 的「在 MuJoCo 里打开」。
- 电机型号库：在关节上写一行 `motor = "sts3215_12v"`，最大力矩就按这个型号填进 URDF 和 MuJoCo 模型，最高转速填进 URDF（MuJoCo 里只有不限位的 continuous 关节会用到转速）。内置 8 个型号，力矩和转速都来自厂家资料，名单见 [docs/format.md](docs/format.md#电机库)；没有你的型号时，照[「本地电机库」](docs/usage.md#本地电机库)自己建一个小文件。
- 配置怎么写：见 [docs/format.md](docs/format.md)；日常用法和命令：见 [docs/usage.md](docs/usage.md)；想加新写法或新传感器：见 [docs/extending.md](docs/extending.md)。

下面左边是 Fusion 里的原始总装，右边是 Furdf 导出后自动生成的 Blender 预览：它由导出的 URDF 和减面后的网格读回来建成，每个 link 的坐标系和名字都标在上面，关节可以拖动。这台轮式机器人的模型不在仓库里；仓库自带的示例是 SO-101 机械臂（`examples/arm/`）。

| Fusion 里的原始总装 | Furdf 生成的 Blender 预览 |
| --- | --- |
| ![Fusion 里的轮式机器人原始总装](docs/media/compare-fusion.jpg) | ![Furdf 导出后在 Blender 里的预览，标着每个 link 的坐标系和名字](docs/media/compare-blender.jpg) |

## 🧰 需要什么

- Fusion（Windows 或 Mac 版）。
- Blender：生成预览和减面网格时在后台用，Furdf 自己找（找不到见[常见问题](#-常见问题)）。
- 只要 URDF 和预览：不需要额外的 Python，Fusion 和 Blender 自带的就够。
- 要 MuJoCo 文件（默认就会输出）：还需要一个装了 CoACD 的 Python，在终端里敲一次 `pip install coacd`。Furdf 依次找 Blender 自带的 Python、PATH 上的 `python3` 和 `python`，macOS 上再找 Homebrew 的，Windows 上再找从 python.org 安装的（没加进 PATH 也找得到），装在其中一个里就行；没找到时，屏幕和报告里会给一条点名某个 Python 的安装命令。

| 你的情况 | 会怎样、怎么做 |
|---|---|
| 没装 CoACD 就构建 | 停在「凸分解」这一步，报 E904。URDF、`meshes/`、Blender 预览、渲染图和报告照常输出，只是没有 MuJoCo 文件（上一次构建留下的 MuJoCo 文件也会删掉）。装好后什么都不用改，再构建一次 |
| 不要 MuJoCo 文件 | 配置里写 `[mujoco]` 的 `enabled = false`，不需要 CoACD |
| 要 MuJoCo 文件，不要碰撞体 | 配置里写 `[robot]` 的 `collision = false`，不需要 CoACD；URDF 里也不再有 `<collision>` |
| Intel 芯片的 Mac | CoACD 没有现成的安装包，`pip install coacd` 会退到从源码编译，大概率失败。用上面两种写法之一，或自己编译 CoACD |

- `mujoco`（`pip install mujoco`）可选，和 CoACD 是两个包：装了，构建最后会真的加载一遍模型并仿真 2 秒，也能用它的查看器打开；没装只在报告里给一条提示 I901。

## 🧪 没有 Fusion，先试试

不装 Fusion，也可以用现成的示例把构建跑一遍，看看会得到什么。示例是开源的 6 关节机械臂 SO-101，来源和许可证见示例包里的 `SOURCE.md`。

1. 装 Blender（在 5.2 上测过），再在终端里敲一次 `pip install coacd`（装在哪个 Python 里，见上面[需要什么](#-需要什么)）。Mac 上提示找不到 `pip` 就改敲 `python3 -m pip install coacd`；报 externally-managed-environment 见 [docs/usage.md](docs/usage.md#在-mujoco-里打开)。
2. 到 [Releases](https://github.com/Gentian0108/Furdf/releases/latest) 下载 `Furdf-<版本号>.zip` 和 `so101-example.zip`，都解压。用 git 克隆的，只下载 `so101-example.zip`。
3. 把 `so101-example/` 文件夹挪到 `Furdf/` 文件夹旁边，让两个文件夹并排。Windows 的「全部解压缩」会多套一层同名文件夹，要挪的是里面那层。
4. 在放着这两个文件夹的地方打开终端，按你的系统运行一条命令。

Mac（已实测）：

```
/Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup -P Furdf/blender_main.py -- build --work so101-example
```

Windows（PowerShell，没实测）：

```
& "C:\Program Files\Blender Foundation\Blender 5.2\blender.exe" -b --factory-startup -P Furdf\blender_main.py -- build --work so101-example
```

Linux（没实测）：

```
blender -b --factory-startup -P Furdf/blender_main.py -- build --work so101-example
```

第一次约 1 分钟，时间花在凸分解（把网格拆成若干凸块）上；以后几秒。成品都在 `so101-example/` 里：

- 用 Blender 打开 `so101_preview.blend`，拖动关节看看。
- 看 `report.md`，了解检查报告里有什么。
- 用 MuJoCo 打开：先 `pip install mujoco`，再运行 `python -m mujoco.viewer --mjcf so101-example/scene.xml`。Mac 上找不到 `pip` 或 `python` 时，换成 `python3 -m pip` 和 `python3`。

## 📦 装进 Fusion

1. 取得 Furdf，两种方式任选：
   - 不用 git：到 [Releases](https://github.com/Gentian0108/Furdf/releases/latest) 下载 `Furdf-<版本号>.zip` 并解压。
   - 用 git：`git clone https://github.com/Gentian0108/Furdf.git`。
2. 在 Fusion 里按 `Shift+S`，打开「脚本和附加模块」，点「+」，选「来自我的电脑的脚本」，选解压出来或克隆下来的 `Furdf/` 文件夹。
3. 以后更新：下载包方式就用新解压的文件夹替换原来那个（放在同一个位置）；git 方式在仓库文件夹里运行 `git pull`。两种都不用在 Fusion 里重新添加。

## 🚀 三步上手

```mermaid
flowchart TD
    A["① Fusion 里运行 Furdf<br>选「否」"] --> B["工作文件夹里<br>出现 4 份填写材料"]
    B --> C["② 填配置<br>推荐交给智能体 skill"]
    C --> D{"check<br>还有错误？"}
    D -- 有，按报错改 --> C
    D -- 没有 --> E["③ Fusion 里再运行<br>选「是」"]
    E --> F["URDF、MuJoCo 模型<br>网格、预览、报告、渲染图"]
```

1. **拿材料**：在 Fusion 里打开总装，运行 Furdf，弹窗里选「否（只生成填写材料）」，再选一个空文件夹当工作文件夹。几十秒后，文件夹里出现 `structure.txt`（零件树和候选关节轴）、`prompt.md`（提示词包）、`furdf_format.md`（格式说明）和 `config_template.toml`（配置模板）。
2. **填配置**：写一份 `<机器人名>.toml`，说清哪些零件归哪个 link、关节轴在哪。最省事的是交给智能体 skill：它自己读材料、跑检查、按报错改，你只用回答几个问题（分工见下一节）。自己填的话，写完在工作文件夹里运行 `./rerun.command check`（Windows 是 `rerun.bat check`），按报错改到没有错误。
3. **导出构建**：再次运行 Furdf，弹窗里选「是（导出并构建）」，接着弹出的是「选配置文件」，选这份配置（它所在的文件夹就是工作文件夹），等摘要弹出。整机导出约 1 分钟；导出时 Fusion 会临时多一个未命名文档标签，导完自动关。第一次做凸分解要多等一会儿：SO-101（7 个 link）约 1 分钟，结果有缓存，网格没变就不重算。

成品默认放在配置文件所在的文件夹（配置存在工作文件夹里，就是工作文件夹）：

- `<机器人名>.urdf` 和 `meshes/`：URDF 和每个 link 的网格。
- `<机器人名>_preview.blend`：能拖动关节的 Blender 预览。
- `report.md` 和 `report.json`：检查报告。
- `<机器人名>.xml` 和 `scene.xml`：MuJoCo 模型和带地面、光源的场景（`meshes/` 里每个 link 另有一份显示用的 STL，`meshes/collision/` 里是 CoACD 拆出的碰撞块）。
- `renders/`：渲染图，四个固定视角（overview、front、left、top）；有关节能动时再多一张 `moved.png`（关节动过之后的样子）。

完整的例子见 `examples/arm/`（配置、参考 URDF、验收记录、报告和渲染图；STEP 按其中的 SOURCE.md 自己下载，在 Fusion 里打开后再构建）。

## 📝 三种填配置的办法

| | 智能体 skill（推荐） | 提示词包 | 手填 |
|---|---|---|---|
| 要什么 | 能读写文件、能运行命令的编程智能体 | 任意大模型的聊天窗口 | 文本编辑器 |
| 你做什么 | 回答问题、看图确认 | 把工作文件夹里的 `prompt.md` 整个贴过去，只把回复里代码块内的 TOML 存成配置 | 对照 `structure.txt` 和 `furdf_format.md`（同一份内容也在 [docs/format.md](docs/format.md)）自己写 |
| 谁跑 `check`、改报错 | 智能体，改到没有错误为止 | 你 | 你 |
| 质量和传感器数据 | 一次问你一个问题；替你查手册时写明出处，查不到就留 TODO，不编数字 | 你自己核对 | 你自己核对 |

用 skill 时的分工（按 `skill/furdf/SKILL.md` 的九步）：

| 阶段 | 智能体做 | 你做 |
|---|---|---|
| 拿材料 | 没有 `structure.txt` 就请你去 Fusion 生成 | 在 Fusion 里运行 Furdf，选「否」 |
| 起草 | 读 `furdf_format.md` 和 `structure.txt`，零件名照清单抄 | 回答几个问题：哪边是前、哪边是上、哪些部分一起动、每个关节用什么电机（不知道就跳过） |
| 调通 | 运行 `check`，按报错改到没有错误；同一条错改三次还在，就停下来问你 | 不用管 |
| 构建 | 运行构建；缺网格缓存时提醒你 | 在 Fusion 里再运行一次，选「是」 |
| 核对 | 读报告；质量一次问一个问题 | 回答质量问题，看渲染图里每种颜色是不是一起动的零件 |
| 交付 | 列出改了什么、还剩哪些 TODO 和警告 | 在 Blender 预览里拖动关节，确认方向 |

**装 skill**：skill 只有一个文件 [`skill/furdf/SKILL.md`](skill/furdf/SKILL.md)，下载包里也有。新建文件夹 `~/.agents/skills/furdf/`（Claude Code 用 `~/.claude/skills/furdf/`；Windows 上 `~` 就是 `%USERPROFILE%`），把这个文件放进去；各家智能体的位置见下一节，更多说明见 [skill/README.md](skill/README.md)。装好后在工作文件夹里打开智能体，说「用 furdf skill 给这台机器人写配置」。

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

## ⚖️ 和现有开源工具比

现有的开源 Fusion 导出工具（fusion2urdf 及其分支、ACDC4Robot、ExportURDF、fusion360descriptor、FusionSDF）都读设计里已经建好的 Fusion 关节，导出前要先把设计整理成工具要的样子：每个 link 做成一个零部件，关节一个个建好，底座改名或固定。Furdf 把这些都写在配置里，设计原样不动：

- **不用在 CAD 里建关节，也不用重排零件树。** 从 STEP 导入、一个关节都没有的总装可以直接用，`examples/arm/` 的 SO-101 就是这样做出来的。关节轴指到设计里已有的几何上，比如「这个舵机上最大的圆柱面」。
- **设计文件只读。** fusion2urdf 的说明要求先复制一份设计再运行，因为脚本会改模型；Furdf 只在自己建的临时文档里导出，导完自动关。
- **结果自带检查。** 每次构建都出检查报告、四个视角的渲染图和一个关节能拖动的 Blender 预览；手上有参考 URDF 时，`compare` 逐项比出坐标系、关节轴、网格和惯量差多少。
- **配置是一份文本，AI 能替你写。** 能进版本管理、能看差异；设计改了，同一份配置重跑一遍就行。起草可以交给大模型（提示词包和智能体 skill）。

这些情况用别的工具更合适：

- 设计里的关节已经建得很规整：直接读关节的工具不用写配置，更省事。
- 需要 SDF：ACDC4Robot 和 FusionSDF 直接出；Furdf 只出 URDF 和 MJCF。
- 想要现成的仿真启动文件：fusion2urdf 一类会一起生成，Furdf 不生成。
- 不想装 Blender：Furdf 的减面和预览都靠它。

<details>
<summary>另外三点差别，以及各工具做法的核对表</summary>

- **网格按偏差上限减面。** 默认最多偏 0.1 mm（`mesh_max_dev_mm`），不用自己再拿别的软件减面。
- **质量可以按规则写。** 外购件按规格书的质量、打印件按材料密度，连同出处一起记在配置里；没写规则的零件按 Fusion 的材料算，并在报告里列出来。
- **输出格式：标准 URDF，加上 MuJoCo 的 MJCF。** MJCF 里的碰撞体已经拆成凸块；不生成启动文件和插件。

各工具的做法按它们自己的说明核对，核对日期 2026-12-18：

| 工具 | 说明里写的做法 | 出处 |
|---|---|---|
| fusion2urdf | 提醒「This script will change your model」，要先复制设计；不支持嵌套零部件；底座要改名成 `base_link`；只支持刚性、滑动、旋转三种关节 | https://github.com/syuntoku14/fusion2urdf |
| ACDC4Robot | 出 URDF、SDF、MJCF；零部件之间用 Fusion 关节连成一棵树 | https://github.com/bionicdl-sustech/ACDC4Robot |
| ExportURDF | 每个 link 是一个顶层零部件，用 Fusion 关节连接；不改设计 | https://github.com/david-dorf/ExportURDF |
| fusion360descriptor | 读 Fusion 关节和刚性组；导出前能预览关节关系；导出设置可以存成 YAML | https://github.com/cadop/fusion360descriptor |
| FusionSDF | 出 SDF；每个 link 是一个零部件，一个刚性组算一个 link | https://github.com/andreasBihlmaier/FusionSDF |

</details>

## 🔁 改配置后重跑

在工作文件夹里双击 `rerun.command`（Windows 是 `rerun.bat`），或在终端里带上子命令运行，例如 `./rerun.command check`。六个子命令（`build`、`check`、`compare`、`calib-add`、`selftest`、`materials`）和每个参数见 [docs/usage.md](docs/usage.md) 的「命令一览」。改配置不用回 Fusion；设计本身改了才需要再运行 Furdf 导出网格。

## ❓ 常见问题

**找不到 Blender（E706）怎么办？** Furdf 按这个顺序找：配置 `[robot]` 里的 `blender` → 环境变量 `FURDF_BLENDER` → 生成 rerun 文件时找到的路径 → 各系统的默认安装位置 → `PATH` 里的 `blender`。都没有就装 Blender，或把 `FURDF_BLENDER` 设成它的完整路径。

**构建报 E904，没有 MuJoCo 文件？** 没找到装了 CoACD 的 Python。照屏幕或报告里点名的那条命令装一次，再构建；不需要 MuJoCo 文件就在配置里写 `[mujoco]` 的 `enabled = false`。conda、pyenv、venv 里的 Python，从 macOS 的 Fusion 启动构建时找不到，在终端里运行 `./rerun.command` 时能找到。

**怎么在 MuJoCo 里打开？** `pip install mujoco`，再在输出文件夹里运行 `python -m mujoco.viewer --mjcf scene.xml`。想加桌子、要抓的方块，另建一个引用 `scene.xml` 的文件（`scene.xml` 每次构建都重写），例子见 [docs/usage.md](docs/usage.md) 的「在 MuJoCo 里打开」。

**Windows 能用吗？** 每次推送都会在 Windows 上跑自动测试，结果看页首的「测试」徽章；装了 Fusion 和 Blender 的 Windows 电脑上完整走一遍还没实测过。遇到问题请到 [Issues](https://github.com/Gentian0108/Furdf/issues) 说一声。

**怎么更新？** 下载包方式：用新解压的文件夹替换原来那个，放在同一个位置；git 方式：在仓库文件夹里运行 `git pull`。都不用在 Fusion 里重新添加。

**改了配置要回 Fusion 吗？** 不用，在工作文件夹里双击 `rerun.command`（Windows 是 `rerun.bat`）就行。设计本身改了，才要回 Fusion 再运行一次 Furdf、选「是」重新导网格；网格缓存和设计对不上时，构建会报 E703 提醒你。

**让大模型写的配置，存进去就报 E102？** 回复里的代码围栏（三个反引号那一行）被一起存进了文件，只存围栏里面的 TOML。

更多问题见 [docs/usage.md](docs/usage.md) 的「常见问题」。

## 📋 状态和已知限制

当前版本 0.6.1。各版本加了什么：

| 版本 | 新增 |
|---|---|
| 0.6.1 | 内置传感器库新增 `livox_mid360s` 和 `livox_avia`（静态坐标系、外壳尺寸与质量均按厂家手册和官方 STEP 核对）；凸分解改成双进程并行且同次相同网格自动去重（SO-101 首次从约 2 分钟缩短到约 1 分钟），缓存最多保留最近使用的 64 份且升级小版本不再失效；大装配体生成填写材料提速；修复限位零值、附加 XML 关节拓扑、家目录紧贴中文、无地面单位和相机判定等边界问题 |
| 0.6.0 | 电机型号库：关节上写 `motor`，力矩、转速和转子惯量按型号填；`structure.txt` 的候选关节轴后面写出同轴的零件，好猜它带动谁；没有 Fusion 也能试的示例包；附加 XML 的关节写错 link 名，构建前就报错；报告里不再出现你的家目录路径 |
| 0.5.0 | MuJoCo 碰撞体从「每个 link 一个凸包」改成用 CoACD 拆成凸块；默认执行器能撑住关节带动的自重；默认摩擦设置让夹爪夹得更稳；候选关节轴里把螺丝误当轴承的少了很多 |
| 0.4.0 | 在 URDF 旁边输出 MuJoCo 的 MJCF，构建时自动和 URDF 比对结构 |
| 0.3.0 | 碰撞体（和显示同一个网格）、CAD 姿态下的穿插检查、可选的 `[gazebo]` 和附加 XML |
| 0.2.0 | 质量和惯量 |

**从 0.5 升级要注意：** 配置不用改，不写 `motor` 时 URDF 和 MJCF 除了版本号那行都不变。第一次构建会重新做凸分解（SO-101 约 1 分钟，大网格更久；从 0.6.0 升到 0.6.1 也会重算最后一次，之后升级小版本不再重算）。要在旧的工作文件夹里用 `motor` 或看同轴提示，先在那里运行一次 `./rerun.command materials`（Windows 是 `rerun.bat materials`）重新生成填写材料，不用开 Fusion。

**从 0.3 升级要注意：** 配置一般不用改，但 MuJoCo 输出默认打开，没装 CoACD 时构建会以 E904 结束（URDF、网格、预览和报告照常输出）。装 CoACD，或写 `[mujoco]` 的 `enabled = false`，见[需要什么](#-需要什么)。

还没验证的：

- Windows 未实测：装了 Fusion 和 Blender 的 Windows 电脑上完整走一遍还没做过，只有自动测试。
- 从 Fusion 弹窗选「是」启动 0.5 和 0.6 的构建：还没实测。这两版的构建都是在 Mac 的终端里启动的。
- 按电机型号仿真的结果没有和真机比过。STS3215 两个条目的转子惯量来自第三方仿真模型，不是厂家数据；其余型号没有转子惯量。
- 凸分解的可复现性：同样的输入分解两次结果逐字节相同，只在 Mac（Apple 芯片）上实测过；Linux 和 Windows 上只有自动测试用一个小零件检查，不同系统之间的结果是否相同没有比较过。
- Blender：只在 5.2.3 上实测过（4.2 按接口文档兼容，未实测）。MuJoCo 只在 4.2.0 上、CoACD 只在 1.0.14 上实测过。
- 提示词包上限 60000 字符：默认值，还没有在真实模型上实测。

已经验收通过的：一台真实轮式机器人（坐标系、质量，数据不公开）和开源的 SO-101 机械臂（关节、质量、碰撞、MuJoCo 模型，见 `examples/arm/`）。

限制和不做的事：

- MuJoCo 的碰撞体是凸块拼出来的近似，由多个零件拼成的 link 会整体胖出最长边的 0.5% 左右；URDF 的碰撞网格仍是原网格。
- MJCF 里执行器的默认刚度只按惯量和自重算；写了 `motor` 才按型号限制最大力矩。力气小的电机，目标要慢慢给，不然会冲过头，见 [docs/usage.md](docs/usage.md#弱电机的目标要慢慢给)。腿式机器人、装得很重的轮式底盘和抓重物要在 `[[mujoco.actuator]]` 里自己写刚度 `kp` 或速度增益 `kv`，写法见 [docs/format.md](docs/format.md) 第 15 节。
- 不推算摩擦、阻尼，也不写任何仿真插件；需要时手工补进 URDF，或用附加 XML（extra_xml）贴进去。这一点和 fusion2urdf 一类会生成 Gazebo 插件的工具不同。

<details>
<summary>验收记录</summary>

- 验收 1（一台真实轮式机器人的坐标系回归，数据不公开）：通过（有一处 0.013 mm 的差别，人工核对后放行）
- 验收 2（开源机械臂）：通过（11 项差别经人工核对来自上游模型，见 `examples/arm/acceptance.json`）
- 验收 4（开源机械臂的质量）：通过（7 个 link 的惯量差别经人工核对来自质量假设不同：本工具按实心 PLA，上游按打印设置；见 `examples/arm/acceptance.json`）
- MuJoCo 模型（开源机械臂）：和 MuJoCo 官方模型库 Menagerie 里的 SO-101 比对关节个数、轴向、限位和总质量，10 项差别经人工核对来自零位约定、质量假设和 STEP 里的舵机轴线；7 个 link 共拆成 409 个碰撞块；见 `examples/arm/acceptance.json`
- 验收 5（同一台真实机器人的质量自查，数据不公开）：通过（读物理属性用了 0.16 秒，不超过 5 秒）
- 验收 6（开源机械臂的碰撞）：通过（SO-101 每个有网格的 link 都带 `<collision>`；穿插检查 6 对全是相邻的 link，不相邻的 0 对；见 `examples/arm/acceptance.json`）

</details>

## 💬 反馈和参与

- 遇到问题或想要新功能：到 [Issues](https://github.com/Gentian0108/Furdf/issues) 开一个。附上 `report.md` 和工作文件夹里的 `cache/build/blender.log` 会快很多；别带上不能公开的模型。
- 用 Furdf 导出了自己的机器人？欢迎在 Issues 里分享截图和遇到的坑。
- 想加新的写法、传感器或内置电机型号：先看 [docs/extending.md](docs/extending.md)。电机的数字要附上厂家资料的出处。

## 🛠️ 开发

- 跑测试：先装 [uv](https://docs.astral.sh/uv/)（Python 环境管理工具，`tools/t` 用它临时拉起对应版本的 Python 和 pytest），再运行 `tools/t`（默认 Python 3.11）；`PY=3.14 tools/t`（换 3.14）。没装 Blender 或没有本机验收数据的测试会带原因跳过。
- 真的跑 MuJoCo 和 CoACD 的测试要加 `MJ=1 COACD=1 tools/t`，第一次会通过 uv 下载这两个包；装了 Blender 的机器上，`tests/blender` 也要 `COACD=1`。
- 自动测试：推到 GitHub 后，`.github/workflows/test.yml` 会在 Windows、Mac、Linux 上用 Python 3.11 和 3.14 各跑两种：不装额外的包，以及装上真的 MuJoCo 和 CoACD。
- 示例包 `so101-example.zip` 里是 `examples/arm/` 的 `arm.toml`、`SOURCE.md`、`UPSTREAM_LICENSE`，加上 `cache/structure.json` 和 `cache/meshes/`（91 个 STL、`export.json`、`manifest.jsonl`），顶层文件夹叫 `so101-example`；不放 `report.json` 和 `cache/build`。结构清单的格式版本变了，要重新导出、重新打包。发版后把附件重新下载下来，照上面「没有 Fusion，先试试」跑一次。
- 改了配置写法的说明、传感器库或电机库后，运行 `python3 tools/gen_docs.py` 重新生成 `docs/format.md`，再提交它。
- 想加新的锚点、轴向、关节类型、地面取法、传感器或输出：见 [docs/extending.md](docs/extending.md)。

## 📄 许可证

[Apache-2.0](LICENSE)。`examples/arm/` 里的 SO-101 参考 URDF 和网格来自上游 SO-ARM100，同样是 Apache-2.0，来源和原许可证见 [examples/arm/SOURCE.md](examples/arm/SOURCE.md) 和 `examples/arm/UPSTREAM_LICENSE`。`examples/arm/reference_menagerie/` 里用来比对的 MuJoCo 模型来自 MuJoCo Menagerie，同样是 Apache-2.0，见 [SOURCE.md](examples/arm/reference_menagerie/SOURCE.md)。

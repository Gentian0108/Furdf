# Furdf

中文 | [English](README.en.md)

[![测试](https://github.com/Gentian0108/Furdf/actions/workflows/test.yml/badge.svg)](https://github.com/Gentian0108/Furdf/actions/workflows/test.yml)
[![最新版本](https://img.shields.io/github/v/release/Gentian0108/Furdf)](https://github.com/Gentian0108/Furdf/releases/latest)
[![许可证](https://img.shields.io/github/license/Gentian0108/Furdf)](LICENSE)

**不用在 Fusion 里建关节、也不用改零件树：写一份 TOML 配置（或交给 AI 智能体起草），一键导出 URDF、MuJoCo 模型、可选 Isaac Lab / Sim2Sim 配置、减面网格、浏览器即开的离线 3D 网页预览、Blender 预览和检查报告。**

![Furdf 演示：一句话交给 AI Skill，CAD 免建关节直出 URDF、MuJoCo、Isaac Lab 与带自碰检测的 3D 核对台](docs/media/furdf-promo.zh.gif)

[是什么](#-是什么) · [没有 Fusion，先试试](#-没有-fusion先试试) · [装进 Fusion](#-装进-fusion) · [三步上手](#-三步上手) · [怎么填配置](#-三种填配置的办法) · [使用说明](docs/usage.md) · [格式手册](docs/format.md)

## 🤖 是什么

- **配置驱动、CAD 只读**：哪些零件归哪个 link、关节轴在哪、闭环连杆（`[[loop]]`）与质量怎么算都写在 TOML 里（双臂、四足等对称肢体支持 `[[mirror]]` 由单侧自动镜像展开）；网格在临时文档里导出后自动关闭，原设计不动，同一份配置可随时重跑。
- **一次出齐 URDF 与检查件**：输出 `<机器人名>.urdf`（网格碰撞默认复用视觉 DAE，也可设 `urdf_collision = "convex"` 输出多块 CoACD 凸块 STL）、按偏差上限减面的 `meshes/`、量化压缩后双击秒开的零安装离线 3D 检查工作台 `<机器人名>_preview.html`（带地面朝向罗盘、点选 link 查零件/质量/面数、`#chk-self-coll` 3D GJK 实时自碰撞检测与绯红高亮、滑块 `设为下限`/`设为上限` 交互锁限位与一键 `复制限位 TOML` / 复制 `[[pose]]` TOML）、关节可拖动且带 `+` 正向指示箭头的 `<机器人名>_preview.blend`、检查报告 `report.md` 和四视角渲染图 `renders/`（默认保留 CAD 零件外观色，检查图仍按 link 分色核对分组）。
- **同步输出 MuJoCo 模型**：输出 `<机器人名>.xml` 和 `scene.xml`，碰撞体默认用 CoACD 拆成凸块（写入 `meshes/collision/`，保留夹爪等凹缝，支持 `[mujoco] mjx = true` / `max_hulls_per_link` 控制 MJX GPU 凸块预算；轮子、连杆也可指定圆柱、胶囊体等基础几何体碰撞），全向移动轮（`omni`）与麦轮（`mecanum`）可选配 `[[mujoco.wheel]]` 被动胶囊滚子环或 `base = "planar"` 虚拟平面底盘（不改动 URDF），支持 `[[loop]]` 零位偏移安全的闭环铰接/球铰/固连、`[[pose]]` 预设关键帧与 `[[site]]` 触觉/六维力/夹爪功能点位，可动关节默认按所带惯量与自重配执行器，并自动与 URDF 核对结构。
- **可选 Isaac Lab、OpenUSD 与 Sim2Sim 导出**：开启 `[isaac] enabled = true` 后同步写出 `<机器人名>_isaac_lab.py`（自动构建 `ArticulationCfg`、隔离 `mimic` 从动零刚度组、保留合并 fixed 后的传感器/`[[site]]` 刚体偏移与 `CLOSED_LOOPS`）、保留多材质 CAD 配色的 `.obj` + `.mtl` 网格与 `<机器人名>_isaac.urdf`，以及自动对齐多分支机器人 PhysX 广度优先（BFS）与 MuJoCo 深度优先（DFS）关节序的 `<机器人名>_sim2sim.json`；设 `export_usd = true` 时还在 Blender 预览步原生导出干净 Z-up 米制 `<机器人名>.usdc` OpenUSD 二进制场景。
- **内置电机与传感器库**：内置 29 款电机（含 `sts3215_12v`、`dm_j4340_24v`、`robstride_rs00_48v`、`robstride_rs02_48v`、`cubemars_ak60_6_v11_24v`、`myactuator_rmd_x6_v3` 等）与 9 款传感器（如 `livox_mid360`、`realsense_d435i`、`zed_2i`），传感器支持 `collision = false` 免多余凸分解。配置语法与内置清单见 [docs/format.md](docs/format.md)，命令与排错见 [docs/usage.md](docs/usage.md)，扩展开发见 [docs/extending.md](docs/extending.md)。

```toml
[isaac]                                  # 可选：同步产出 <robot>_isaac_lab.py、彩色 OBJ+MTL、Sim2Sim 映射与 <robot>.usdc
enabled = true
export_usd = true

[[loop]]                                 # 可选：四连杆 / 并联闭环（URDF 保持树结构，MuJoCo 与 Isaac 扣合）
name = "four_bar_pin"
kind = "hinge"
link1 = "coupler_link"
link2 = "rocker_link"
axis = "+Y"
anchor = { feature = "largest_cylinder", part = "铰销:1" }
```

| Fusion 原始总装 | Furdf 生成的 Blender 预览（标出各 link 坐标系，关节可拖动） |
| --- | --- |
| ![Fusion 里的轮式机器人原始总装](docs/media/compare-fusion.jpg) | ![Furdf 导出后在 Blender 里的预览，标着每个 link 的坐标系和名字](docs/media/compare-blender.jpg) |

## 🧰 需要什么

- **Blender**（后台做减面和预览，自动查找；自定义路径设环境变量 `FURDF_BLENDER`），以及 **Fusion**（Windows 或 Mac）或装有 `cadquery-ocp-novtk` 的 Python（免 Fusion 直接运行 `import-step` 导入 `.step` / `.stp`）。
- **CoACD**（生成 MuJoCo 网格碰撞体或 `urdf_collision = "convex"` 需要，默认开启）：在终端运行一次 `pip install coacd`（自动探测系统、Homebrew 与本地 `uv` 缓存环境，也可设 `FURDF_COACD_PYTHON` 指定）。不需要 MuJoCo 模型可在配置写 `[mujoco]` 的 `enabled = false`；不要碰撞体写 `[robot]` 的 `collision = false`，或全机碰撞改用基础几何体（Intel 芯片 Mac 无预编译包，用这些写法或自行编译）。未装时会报 E904 并给出安装命令，URDF、预览和报告仍照常输出。
- **`mujoco`**（可选，`pip install mujoco`，也可设 `FURDF_MUJOCO_PYTHON`）：装了会在构建末尾试跑 2 秒仿真，也能直接用查看器打开模型。

## 🧪 没有 Fusion，先试试

不用装 Fusion，也能用开源 6 关节机械臂 SO-101 的示例包直接跑通构建：

1. 装好 Blender 和 CoACD（`pip install coacd`；Mac 找不到 `pip` 用 `python3 -m pip install coacd`）。
2. 到 [Releases](https://github.com/Gentian0108/Furdf/releases/latest) 下载 `Furdf-<版本号>.zip` 和 `so101-example.zip` 并解压（已 `git clone` 的只需下 `so101-example.zip`），让 `Furdf/` 和 `so101-example/` 并排放在同一目录下。
3. 在该目录打开终端，按系统运行：

Mac：

```
/Applications/Blender.app/Contents/MacOS/Blender -b --factory-startup -P Furdf/blender_main.py -- build --work so101-example
```

Windows（PowerShell）：

```
& "C:\Program Files\Blender Foundation\Blender 5.2\blender.exe" -b --factory-startup -P Furdf\blender_main.py -- build --work so101-example
```

Linux：

```
blender -b --factory-startup -P Furdf/blender_main.py -- build --work so101-example
```

首次运行约 1 分钟（主要花在凸分解，有缓存后几秒）。成品都在 `so101-example/` 里：直接双击 `so101_preview.html` 在浏览器拖动关节（或用 Blender 打开 `so101_preview.blend`），看 `report.md` 检查报告，或运行 `python -m mujoco.viewer --mjcf so101-example/scene.xml` 在 MuJoCo 里查看。

## 📦 装进 Fusion

1. 到 [Releases](https://github.com/Gentian0108/Furdf/releases/latest) 下载 `Furdf-<版本号>.zip` 解压，或 `git clone https://github.com/Gentian0108/Furdf.git`。推荐在仓库根目录运行 `uv tool install .` 安装全局 `furdf` 命令，再跑 `furdf doctor` 体检本机环境、`furdf install-fusion` 一键注册 Fusion 插件。
2. 也可手动添加：在 Fusion 按 `Shift+S` 打开「脚本和附加模块」，点「+」→「来自我的电脑的脚本」，选 `Furdf/` 文件夹。
3. 更新时替换原文件夹或 `git pull`（若用 `uv tool install .` 装了独立副本，再运行一次 `uv tool install --force . && furdf install-fusion`）。

## 🚀 三步上手

```mermaid
flowchart LR
    A["① Fusion 运行 Furdf<br>选「否」拿材料"] --> B["② 填配置 + check<br>推荐交给智能体 skill"] --> C["③ Fusion 再运行<br>选「是」导出构建"]
```

设计里已有 Fusion 关节或刚性组时，直接运行 Furdf 选「是（导出并构建）」，先弹选配置文件时点取消、再选空文件夹当工作文件夹，即可一步完成导出与构建（自动将草稿存为 `<机器人名>.toml`，后续按需细化再重跑）。零关节或先写配置的总装按下面三步走：

1. **拿材料**：在 Fusion 打开总装运行 Furdf，选「否（只生成填写材料）」，选一个空文件夹当工作文件夹，生成 `structure.txt`（自动归纳疑似传动机构台账与电机近似变体提示）、`prompt.md`、`furdf_format.md` 和 `config_template.toml`（已有 Fusion 关节或刚性组时还会生成 `fusion_draft.toml`）。
2. **填配置**：编写 `<机器人名>.toml`，在工作文件夹运行 `./rerun.command check`（Windows 用 `rerun.bat check`）改到无错误。推荐直接交给下一节的智能体 skill。
3. **导出构建**：回 Fusion 再运行 Furdf，选「是（导出并构建）」并选中配置文件，等摘要弹出（完整示例见 `examples/arm/`）。

之后只改配置不用回 Fusion，双击 `rerun.command` / `rerun.bat` 即可重跑；已运行 `uv tool install .` 时在任意目录直接用 `furdf <子命令>`，在仓库根目录也可免安装直接用 `./furdf-cli`（Windows 用 `furdf.bat`，或跨平台 `python3 Furdf`）运行任意 CLI 子命令。设计本身改了才需回 Fusion 重新导出（或在 Fusion 开启官方内置本地 MCP 后运行 `./furdf-cli pull --work 工作文件夹` / `./rerun.command pull` 后台静默拉取；直接拿 `.step` / `.stp` 文件起步时无需打开 Fusion，运行 `./furdf-cli import-step 装配体.step --work 工作文件夹` 即可一键提取 STEP 内嵌 XCAF 材料密度、按零件名推断 `[[mass]]` 材质规则并生成填写材料、带几何圆柱锚点与串联链骨架的起步草稿 `step_draft.toml` 与网格缓存）。全部十个子命令与常见报错见 [docs/usage.md](docs/usage.md)。

## 📝 三种填配置的办法

- **智能体 skill（推荐）**：把 [`skill/furdf/SKILL.md`](skill/furdf/SKILL.md) 放进 `~/.agents/skills/furdf/`（Claude Code 放 `~/.claude/skills/furdf/`，其余见下方或 [skill/README.md](skill/README.md)），在工作文件夹里让智能体「用 furdf skill 给这台机器人写配置」。它会读 `structure.txt`、向你确认朝向与质量、自动跑 `check` 改到无错。
  - 想免点弹窗、免中途问答一口气出成品：把配套的 [`skill/furdf-auto/SKILL.md`](skill/furdf-auto/SKILL.md) 一并放进 `~/.agents/skills/furdf-auto/`，开启 Fusion 本地 MCP（或直接拿 `.step` 文件走 `import-step`）后让智能体用 `furdf-auto` 静默取图、自动构建并一次性列出待确认项。
- **提示词包**：把工作文件夹里的 `prompt.md` 贴给任意大模型，将回复代码块里的 TOML 存成配置（别把反引号围栏存进去），再跑 `check`。
- **手填**：对照 `structure.txt` 和 `furdf_format.md`（同 [docs/format.md](docs/format.md)）编写，跑 `check` 校验。

<details>
<summary>各家智能体的 skill 装在哪</summary>

| 智能体 | 用户级 skill 目录 |
|---|---|
| 通用约定（Codex CLI、Goose 等） | `~/.agents/skills/` |
| Claude Code | `~/.claude/skills/` |
| Gemini CLI | `~/.gemini/skills/` 或 `~/.agents/skills/` |
| GitHub Copilot | `~/.copilot/skills/` 或 `~/.agents/skills/` |
| Cursor | `~/.cursor/skills/` 或 `~/.agents/skills/` |
| OpenCode | `~/.config/opencode/skills`（也读 `~/.claude/skills`、`~/.agents/skills`） |

</details>

## ⚖️ 和现有开源工具比

现有的 Fusion 导出脚本（`fusion2urdf`、ACDC4Robot、ExportURDF、fusion360descriptor、FusionSDF 等）都读取设计里预先建好的 Fusion 关节，导出前常要按工具要求重排零部件、补建关节。Furdf 把拓扑和关节定义放进外部配置：

- **不用在 CAD 里建关节或重排零件树**：从 STEP 导入、一个关节都没有的总装可直接用，关节轴直接指向现成几何（如舵机外壳上最大的圆柱面）。
- **设计文件只读**：不在原总装上改名或拆合，临时文档导完即关。
- **自带核对与比对**：每次构建生成零安装离线网页预览、可拖动 Blender 预览、检查报告与四视角渲染图；有参考模型时可用 `compare` 逐项比对坐标系、关节轴、网格和惯量。

设计里已建好 Fusion 关节的总装也能直接点「是（导出并构建）」跳过选配置一步出齐模型，之后再用 TOML 细化质量、电机与传感器；若需要 SDF 格式（ACDC4Robot、FusionSDF）、需要现成仿真启动文件（`fusion2urdf`），或不想装 Blender，则建议选对应工具。

## 📋 已知限制

- **不推算摩擦阻尼，也不生成仿真插件**：需要 Gazebo 插件或额外标签时，手工写入或通过 `extra_xml` 贴入。
- **MuJoCo 碰撞与默认执行器**：MJCF 碰撞体由 CoACD 凸块近似（URDF 默认仍用原网格，设 `urdf_collision = "convex"` 时共用这套凸块）；默认执行器刚度只按所带惯量与自重计算，重载、足式或弱电机慢速跟踪需在 `[[mujoco.actuator]]` 里自定 `kp`/`kv`（见 [docs/usage.md](docs/usage.md#弱电机的目标要慢慢给)）。
- **平台实测范围**：日常在 macOS 上配合 Fusion 与 Blender 开发验收；Windows 和 Linux 每次提交跑自动测试，Windows 上连接 Fusion 的完整桌面流程尚未人工实测（Windows 未实测）。

## 🛠️ 开发

- 跑测试：装好 [uv](https://docs.astral.sh/uv/) 后运行 `tools/t`（默认 Python 3.11，`PY=3.14` 切版本；加 `MJ=1 COACD=1` 跑真实 MuJoCo 与 CoACD 测试）。
- 更新文档与扩展：修改配置说明、传感器库或电机库后运行 `python3 tools/gen_docs.py` 更新 `docs/format.md`；新增语法或传感器见 [docs/extending.md](docs/extending.md)。
- 问题反馈：提 [Issue](https://github.com/Gentian0108/Furdf/issues) 时附上 `report.md` 和工作文件夹里的 `cache/build/blender.log`（勿附涉密模型）会快很多。

## 📄 许可证

[Apache-2.0](LICENSE)。`examples/arm/` 中的 SO-101 参考模型来自 SO-ARM100，`examples/arm/reference_menagerie/` 中的比对模型来自 MuJoCo Menagerie，均为 Apache-2.0（详见各自的 [SOURCE.md](examples/arm/SOURCE.md) 与 [reference_menagerie/SOURCE.md](examples/arm/reference_menagerie/SOURCE.md)）。

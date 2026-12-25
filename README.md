# Furdf

中文 | [English](README.en.md)

[![测试](https://github.com/Gentian0108/Furdf/actions/workflows/test.yml/badge.svg)](https://github.com/Gentian0108/Furdf/actions/workflows/test.yml)
[![最新版本](https://img.shields.io/github/v/release/Gentian0108/Furdf)](https://github.com/Gentian0108/Furdf/releases/latest)
[![许可证](https://img.shields.io/github/license/Gentian0108/Furdf)](LICENSE)

**不用在 Fusion 里建关节、也不用改零件树：写一份 TOML 配置（或交给 AI 智能体起草），一键导出 URDF、MuJoCo 模型、减面网格、可拖动关节的 Blender 预览和检查报告。**

![Furdf 演示：一份配置点亮每个 link，导出的关节能动](docs/media/furdf-promo.zh.gif)

[是什么](#-是什么) · [没有 Fusion，先试试](#-没有-fusion先试试) · [装进 Fusion](#-装进-fusion) · [三步上手](#-三步上手) · [怎么填配置](#-三种填配置的办法) · [使用说明](docs/usage.md) · [格式手册](docs/format.md)

## 🤖 是什么

- **配置驱动、CAD 只读**：哪些零件归哪个 link、关节轴在哪、质量怎么算都写在 TOML 里；网格在临时文档里导出后自动关闭，原设计不动，同一份配置可随时重跑。
- **一次出齐 URDF 与检查件**：输出 `<机器人名>.urdf`、按偏差上限减面的 `meshes/`、关节可拖动且带 `+` 正向指示箭头的 `<机器人名>_preview.blend`、检查报告 `report.md` 和四视角渲染图 `renders/`（默认保留 CAD 零件外观色，检查图仍按 link 分色核对分组）。
- **同步输出 MuJoCo 模型**：输出 `<机器人名>.xml` 和 `scene.xml`，碰撞体默认用 CoACD 拆成凸块（写入 `meshes/collision/`，保留夹爪等凹缝；轮子、连杆也可指定圆柱、胶囊体等基础几何体碰撞），支持 `[[pose]]` 预设关键帧，可动关节默认按所带惯量与自重配执行器，并自动与 URDF 核对结构。
- **内置电机与传感器库**：关节写 `motor = "sts3215_12v"` 或 `"dm_j4340_24v"`、传感器写 `type = "livox_mid360"`、`"realsense_d435i"` 或 `"zed_2i"` 即可带入厂家参数（含力矩转速、转子惯量、视场角与内置 IMU）。配置语法与内置清单见 [docs/format.md](docs/format.md)，命令与排错见 [docs/usage.md](docs/usage.md)，扩展开发见 [docs/extending.md](docs/extending.md)。

| Fusion 原始总装 | Furdf 生成的 Blender 预览（标出各 link 坐标系，关节可拖动） |
| --- | --- |
| ![Fusion 里的轮式机器人原始总装](docs/media/compare-fusion.jpg) | ![Furdf 导出后在 Blender 里的预览，标着每个 link 的坐标系和名字](docs/media/compare-blender.jpg) |

## 🧰 需要什么

- **Fusion**（Windows 或 Mac）与 **Blender**（后台做减面和预览，自动查找；自定义路径设环境变量 `FURDF_BLENDER`）。
- **CoACD**（生成 MuJoCo 网格碰撞体需要，默认开启）：在终端运行一次 `pip install coacd`。不需要 MuJoCo 模型可在配置写 `[mujoco]` 的 `enabled = false`；不要碰撞体写 `[robot]` 的 `collision = false`，或全机碰撞改用基础几何体（Intel 芯片 Mac 无预编译包，用这些写法或自行编译）。未装时会报 E904 并给出安装命令，URDF、预览和报告仍照常输出。
- **`mujoco`**（可选，`pip install mujoco`）：装了会在构建末尾试跑 2 秒仿真，也能直接用查看器打开模型。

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

首次运行约 1 分钟（主要花在凸分解，有缓存后几秒）。成品都在 `so101-example/` 里：用 Blender 打开 `so101_preview.blend` 拖动关节，看 `report.md` 检查报告，或运行 `python -m mujoco.viewer --mjcf so101-example/scene.xml` 在 MuJoCo 里查看。

## 📦 装进 Fusion

1. 到 [Releases](https://github.com/Gentian0108/Furdf/releases/latest) 下载 `Furdf-<版本号>.zip` 解压，或 `git clone https://github.com/Gentian0108/Furdf.git`。
2. 在 Fusion 按 `Shift+S` 打开「脚本和附加模块」，点「+」→「来自我的电脑的脚本」，选 `Furdf/` 文件夹。
3. 更新时直接替换原文件夹或 `git pull`，不用在 Fusion 里重新添加。

## 🚀 三步上手

```mermaid
flowchart LR
    A["① Fusion 运行 Furdf<br>选「否」拿材料"] --> B["② 填配置 + check<br>推荐交给智能体 skill"] --> C["③ Fusion 再运行<br>选「是」导出构建"]
```

设计里已有 Fusion 关节或刚性组时，直接运行 Furdf 选「是（导出并构建）」，先弹选配置文件时点取消、再选空文件夹当工作文件夹，即可一步完成导出与构建（自动将草稿存为 `<机器人名>.toml`，后续按需细化再重跑）。零关节或先写配置的总装按下面三步走：

1. **拿材料**：在 Fusion 打开总装运行 Furdf，选「否（只生成填写材料）」，选一个空文件夹当工作文件夹，生成 `structure.txt`、`prompt.md`、`furdf_format.md` 和 `config_template.toml`（已有 Fusion 关节或刚性组时还会生成 `fusion_draft.toml`）。
2. **填配置**：编写 `<机器人名>.toml`，在工作文件夹运行 `./rerun.command check`（Windows 用 `rerun.bat check`）改到无错误。推荐直接交给下一节的智能体 skill。
3. **导出构建**：回 Fusion 再运行 Furdf，选「是（导出并构建）」并选中配置文件，等摘要弹出（完整示例见 `examples/arm/`）。

之后只改配置不用回 Fusion，双击 `rerun.command` / `rerun.bat` 即可重跑；设计本身改了才需回 Fusion 重新导出。全部六个子命令与常见报错见 [docs/usage.md](docs/usage.md)。

## 📝 三种填配置的办法

- **智能体 skill（推荐）**：把 [`skill/furdf/SKILL.md`](skill/furdf/SKILL.md) 放进 `~/.agents/skills/furdf/`（Claude Code 放 `~/.claude/skills/furdf/`，其余见下方或 [skill/README.md](skill/README.md)），在工作文件夹里让智能体「用 furdf skill 给这台机器人写配置」。它会读 `structure.txt`、向你确认朝向与质量、自动跑 `check` 改到无错。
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
- **自带核对与比对**：每次构建生成检查报告、四视角渲染图与可拖动 Blender 预览；有参考模型时可用 `compare` 逐项比对坐标系、关节轴、网格和惯量。

设计里已建好 Fusion 关节的总装也能直接点「是（导出并构建）」跳过选配置一步出齐模型，之后再用 TOML 细化质量、电机与传感器；若需要 SDF 格式（ACDC4Robot、FusionSDF）、需要现成仿真启动文件（`fusion2urdf`），或不想装 Blender，则建议选对应工具。

## 📋 已知限制

- **不推算摩擦阻尼，也不生成仿真插件**：需要 Gazebo 插件或额外标签时，手工写入或通过 `extra_xml` 贴入。
- **MuJoCo 碰撞与默认执行器**：MJCF 碰撞体由 CoACD 凸块近似（URDF 仍用原网格）；默认执行器刚度只按所带惯量与自重计算，重载、足式或弱电机慢速跟踪需在 `[[mujoco.actuator]]` 里自定 `kp`/`kv`（见 [docs/usage.md](docs/usage.md#弱电机的目标要慢慢给)）。
- **平台实测范围**：日常在 macOS 上配合 Fusion 与 Blender 开发验收；Windows 和 Linux 每次提交跑自动测试，Windows 上连接 Fusion 的完整桌面流程尚未人工实测（Windows 未实测）。

## 🛠️ 开发

- 跑测试：装好 [uv](https://docs.astral.sh/uv/) 后运行 `tools/t`（默认 Python 3.11，`PY=3.14` 切版本；加 `MJ=1 COACD=1` 跑真实 MuJoCo 与 CoACD 测试）。
- 更新文档与扩展：修改配置说明、传感器库或电机库后运行 `python3 tools/gen_docs.py` 更新 `docs/format.md`；新增语法或传感器见 [docs/extending.md](docs/extending.md)。
- 问题反馈：提 [Issue](https://github.com/Gentian0108/Furdf/issues) 时附上 `report.md` 和工作文件夹里的 `cache/build/blender.log`（勿附涉密模型）会快很多。

## 📄 许可证

[Apache-2.0](LICENSE)。`examples/arm/` 中的 SO-101 参考模型来自 SO-ARM100，`examples/arm/reference_menagerie/` 中的比对模型来自 MuJoCo Menagerie，均为 Apache-2.0（详见各自的 [SOURCE.md](examples/arm/SOURCE.md) 与 [reference_menagerie/SOURCE.md](examples/arm/reference_menagerie/SOURCE.md)）。

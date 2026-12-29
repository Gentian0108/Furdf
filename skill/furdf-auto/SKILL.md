---
name: furdf-auto
description: 用户想从当前打开的 Fusion 机器人总装或直接给定的 STEP（.step / .stp）装配体免点击、免中途问答、一口气无人值守导出并生成 URDF、MuJoCo 模型（MJCF）与 3D 网页预览时使用；若用户要求逐项互动问答、精细核对或手调配置则改用 furdf。
---

# 免打扰一键从 Fusion 或 STEP 生成 URDF 与 MuJoCo 成品

## 前置子技能（必须先读）

执行本技能前，**必须先读取同级技能 `furdf` 的 `SKILL.md`**（如相邻目录 `../furdf/SKILL.md`），完整复用其中的工作文件夹材料说明、配置语法唯一依据（`furdf_format.md`）、命名与单位规则、碰撞与质量核对标准。

本技能在 `furdf` 外层增加「后台静默从 Fusion 取图或免 Fusion 直接导入 STEP」与「免打扰一口气跑通」两层自动化；执行本技能时，用下面的连续 6 步流程、判定表与 5 项交付清单替代 `furdf` 中的手动点 Fusion 弹窗与逐步停顿提问，跑出成品后再一次性把假设与待确认项交给用户。若当前环境无法读写工作文件夹或无法运行命令行，请提示用户改用工作文件夹里的 `prompt.md`。

## 连续执行步骤

### 1. 定位工具、工作文件夹与前置参考检索

1. **查找 `<工具文件夹>`**（内含 `blender_main.py` 的目录，按优先级）：
   - 目标工作文件夹已有 `cache/rerun.json` 时，直接读取其中的 `tool_dir`。
   - 环境变量 `FURDF_HOME`（检查该路径或其下名为 `Furdf` 的子文件夹是否含 `blender_main.py`）。
   - 当前目录或逐级父目录中名为 `Furdf` 且内含 `blender_main.py` 的文件夹。
   - 对当前这份 `SKILL.md` 解析真实路径（`realpath`，穿透软链接），从所在技能目录往上退两级，检查该目录及其下名为 `Furdf` 的子文件夹是否含 `blender_main.py`（软链接安装到 `~/.agents/skills/furdf-auto` 等目录时，在任意空文件夹都能直接定位）。
2. **确定 `<工作文件夹>`**：
   - 用户指定了工作文件夹时，直接用该目录；用户未指定但当前目录已有 `cache/structure.json` 时，直接用当前目录。
   - 用户未指定且当前目录无 `cache/structure.json` 时，不要把生成文件散落在无关根目录，在当前目录下新建干净子文件夹（如 `./furdf_work/` 或以机器人命名的子文件夹）作为 `<工作文件夹>`。
3. **前置参考检索（起草配置前必做）**：
   - 在 `<工作文件夹>`、当前项目及相邻工程目录中优先检索并核对同结构或同型号已有的 `<机器人名>.toml`、参考 URDF（`.urdf`）、验收记录或标定文件（`calib.toml`）。
   - 若找到同型号既有参考，优先复用其中已验证的 `front`、`up`、`[base]` 基准、`exclude` 排除列表、传感器坐标系和关节命名与轴向约定，并在最终交付清单中写明所复用的参考来源。

### 2. 后台静默从 Fusion 取图与环境预检

1. **先判定输入源（`.step`/`.stp` 走 `import-step`，当前打开的 Fusion 走 `pull`）**：
   - **用户直接提供了 `.step` / `.stp` 文件时（免打开 Fusion）**：直接走 `import-step` 分支，已安装全局命令时可直接运行 `furdf import-step <STEP文件> --work <工作文件夹>`，在仓库根目录可直接免 `PYTHONPATH` 运行 `./furdf-cli import-step <STEP文件> --work <工作文件夹>`（Windows 用 `furdf.bat`，或跨平台 `python3 Furdf import-step <STEP文件> --work <工作文件夹>`、`python3 <工具文件夹> import-step <STEP文件> --work <工作文件夹>`、`PYTHONPATH=<工具文件夹> python3 -m furdf.core.cli import-step <STEP文件> --work <工作文件夹>`；强制重导加 `--force`，调网格精度加 `--mesh-max-dev-mm`）。若报 `E702` 提示未找到 OpenCASCADE（`OCP`），绝不擅自装包，停下告知用户安装 `cadquery-ocp-novtk`（或设 `FURDF_STEP_PYTHON`），或在 Fusion 打开该 STEP 后改走下面的 `pull`。导入会自动提取 STEP 内嵌 XCAF 材料密度，并同步写出起步骨架 `step_draft.toml`（轴线与唯一最大圆柱对齐时自动生成 `largest_cylinder` + `on_axis_at` 几何锚点、推断串联父子链骨架，并为无内嵌密度的零件按零件名材质关键词自动生成带 `# TODO` 的 `[[mass]]` 密度规则；不被自动配置发现选中）。
   - **未提供 STEP 文件、需从当前打开的 Fusion 取图时**：走 `pull` 分支。当 `<工作文件夹>` 缺少 `cache/structure.json` 或 `cache/meshes/manifest.jsonl`，或用户表示 CAD 刚做过修改时，通过本机 Fusion 内置的官方本地 MCP 服务（默认 `http://127.0.0.1:27182/mcp`，可用环境变量 `FURDF_FUSION_MCP` 或 `--url` 覆盖）静默扫描当前打开的设计并导出全部原始网格，全程零弹窗：
     - 尚未生成重跑脚本时：在仓库根目录运行 `./furdf-cli pull --work <工作文件夹>`（或 `python3 <工具文件夹> pull --work <工作文件夹>`、`PYTHONPATH=<工具文件夹> python3 -m furdf.core.cli pull --work <工作文件夹>`；强制重扫加 `--force`）。
     - 已有重跑脚本时：Mac 运行 `./rerun.command pull`，Windows 运行 `rerun.bat pull`。
     - 仅当 `pull` 报错阻塞时停下告知一句话修复动作：连不上服务请打开 Fusion 并在 `偏好设置 → 常规 → API → Fusion MCP Server` 勾选启用；无打开设计请先在 Fusion 打开机器人总装；有未关闭编辑弹窗阻塞请切回 Fusion 按 `Esc` 关闭弹窗再重跑。
2. **安装预检（开始耗时操作前必做）**：
   - 若已安装 `furdf` CLI（或通过 `./furdf-cli` / `python3 <工具文件夹>`），优先运行 `furdf doctor --json`（或 `python3 <工具文件夹> doctor --json`）一次性体检工具目录、Blender、CoACD、MuJoCo、OCP 与 Fusion 本地 MCP 状态；也可直接运行 `PYTHONPATH=<工具文件夹> python3 -c "from furdf.core.mjcheck import find_python; print('coacd=', find_python(module='coacd'), 'mujoco=', find_python(module='mujoco'))"`，按工具自身的发现顺序（优先读取 `FURDF_COACD_PYTHON` / `FURDF_MUJOCO_PYTHON`，其次系统与默认路径 Python，最后自动回退探测本机 `uv` 缓存环境）探测 `coacd` 和 `mujoco` 分别位于哪个 Python。
   - **输入为 `.step` / `.stp` 时**，同步探测 OpenCASCADE 环境：`PYTHONPATH=<工具文件夹> python3 -c "from furdf.core.step_import import find_ocp_python; print('ocp=', find_ocp_python())"`，缺失时立即停下提醒，不要等到导入报错。
   - **缺失时先记录状态并在最终汇总显著告知用户，绝不自动安装**。特别注意：缺少 `mujoco` 包时，构建仍会写出 MJCF（`scene.xml` 等），但会跳过物理加载检查（`I901`），必须记录并在第 6 步显著标注**「MJCF 已生成但未做加载验证」**。

### 3. 免打扰自动起草配置

先完整阅读 `<工作文件夹>` 里的 `furdf_format.md` 和 `structure.txt`（重点对照其中自动归纳的 `## 识别到的疑似传动机构台账` 与 `## 电机型号匹配与近似变体提示` 两节）。起草期间不要停下来提问：

- **选定配置起点**：已有正式 `<机器人名>.toml`（排除 `fusion_draft.toml`、`step_draft.toml`、`config_template.toml`、`calib.toml`）直接在其上完善；否则若有 `fusion_draft.toml` 或 `import-step` 生成的起步骨架 `step_draft.toml`（含 `# TODO`，自动配置发现会忽略 `step_draft.toml`），将其复制并细化为正式 `<机器人名>.toml`（保留原草稿不删，绝不只留 `step_draft.toml` 或两份正式配置），核对保留其中按零件名自动推断的 `[[mass]]` 材料密度规则（保留 `# TODO` 供用户核实）并逐条消解其余 `TODO`；都没有则由 `config_template.toml` 结合 `structure.txt` 起草。零件名一律照清单原样抄写。
- **整机朝向（`front` / `up`）推断规则**：有第 1 步检索到的既有参考时沿用参考。**无参考时，只能根据底盘自身结构线索推断**（底盘装甲板/护板对称面、驱动轮组排布、底板法向等）；**严禁把上部云台、炮塔、相机或发射口指向直接当作底盘前方 `front`**（CAD 装配态里发射机构常停在侧向或斜向，例如底盘实际约定 `front = "-Y"` 而发射口朝侧向）。底盘中心对称或朝向置信度较低时，选定一组自洽轴向并将该低置信度判断记入待确认清单第 1 项。
- **移动底盘与固定基座 `[base]` 默认规则**（有既有参考时优先沿用参考，最终必须列出 `[base]` 基准假设；轮式移动底盘默认设 `footprint = true`、`ground = "lowest_point"`）：

| 机型类别 | `origin` 默认策略 | `footprint` | `ground` |
|---|---|---|---|
| 轮式移动底盘 | 从驱动轮组/轮圈中心求中心（`{ from = "centroid", of = { feature = "bbox_center", parts = [...] } }`） | `footprint = true` | `ground = "lowest_point"`（或轮组 `lowest_of`） |
| 足式移动机器人 | 底盘主体中心（`bbox_center`）或设计原点 | `footprint = true` | `ground = "lowest_point"` |
| 固定底座机械臂/台架 | 保留设计原点（不写 `origin` 或取底座安装面中心） | `footprint = false` | `"none"`（默认不写） |

- **自由度处理策略（关节判定表）**：当总装没有 Fusion 关节与刚性组（或仅建了部分关节）时，必须直接对照 `structure.txt` 的 `## 识别到的疑似传动机构台账` 及候选关节轴，逐一核对电机、轴承、滑轨、丝杠与同轴圆柱线索，按以下**关节判定表**分类建账，**严禁只建底盘轮子而把其余传动机构静默并入父 link**：

| 机构特征类型 | 配置处理规则 | 限位、零位与台账要求 |
|---|---|---|
| **有明确独立电机、轴承与同轴输出的主运动链串联机构（如主/次级偏航、折叠俯仰、直驱/同轴发射俯仰、串联关节臂）及底盘驱动主轮** | **自动建模为活动关节**（底盘驱动主轮默认用 `continuous`）：轴承圆柱面取 `axis`，原点用 `on_axis_at`（`{ on_axis_at = ... }`），电机和关节命名照现有小写英文加下划线规则 | 限位、零位缺厂家数据时，**允许使用保守暂定限位/零位并写 `# TODO`（注明由 CAD 推断）**；**严禁为了通过 `check` 把整个可动机构并成刚体** |
| **四连杆、并联或闭合运动回路** | URDF 保持树结构：优先沿主输出轴承建单根**简化串联代理关节**（闭环辅助连杆暂并入相邻主连杆，或仅在轴线清晰时配 `mimic`；默认不自动写 `[[loop]]` 或 `[[mujoco.connect]]`，仅用户明确要求闭合回路且本机 `mujoco` 可验证时才在断开处配顶层 `[[loop]]` 的 `"hinge"` / `"connect"` / `"weld"`）；若闭环末端输出是沿滑轨的直线开合（如曲柄滑块对称平行夹爪），优先沿滑轨方向建 `prismatic` 直线代理关节 + 对侧手指 `mimic`（曲柄/连杆并入父 link），同样标注「闭环串联代理，待确认」；无法确定唯一输出轴拆树时才暂保刚性 | 必须在配置注释与交付清单第 1、2 项同时标注「闭环串联代理 / 暂保刚性，待确认」 |
| **有传动证据但无明确独立驱动电机的机构（含无标号电机筒），或供弹拨盘、发射摩擦轮、从动皮带轮、麦轮周边从动小滚子等非姿态定位末端旋转件** | 默认不建为主运动链活动关节（暂随所属安装座归组，仅在用户确认需要时单建 `continuous`） | **必须列入交付清单第 2 项「可选/待确认自由度」并写明原因，严禁静默忽略** |
| **纯结构件、护板、支架与对称肢体** | 归入对应父 `[[link]]`；对称双臂/多足优先用 `[[mirror]]`，足底触地、腕部测力与夹爪中心按需写 `[[site]]` | 正常归组，无需单列自由度 |

- **全向底盘、MuJoCo 轮与 Isaac 导出规则**：驱动轮在 URDF 中始终建模为单旋转关节整轮（周边被动小滚子并入该轮 link，绝不在 URDF 中拆出小滚子关节）。普通非全向机器人默认省略 `[mujoco]`；仅当识别出 `omni` 轮或麦克纳姆轮（`mecanum`）全向底盘需 MuJoCo 全向驱动（或用户明确要求）时，才在 `[mujoco]` 配 `[[mujoco.wheel]]`（`kind = "omni" | "mecanum"`，支持 `[[mirror]]`，仅在 MJCF 生成被动胶囊滚子并跳过该轮 CoACD）或按用户指定写 `base = "planar"`（平面三自由度速度底盘，不改动 URDF），并在交付清单第 1 项注明。`[isaac]` 默认不写；仅在用户明确要求导出 Isaac Lab 或 Sim2Sim 时设 `[isaac] enabled = true`（同步生成 `<机器人名>_isaac_lab.py`、多材质 `.obj` + `.mtl` `<机器人名>_isaac.urdf` 与 PhysX BFS ↔ MuJoCo DFS 关节序映射 `<机器人名>_sim2sim.json`），仅在用户明确要求导出 OpenUSD 时加 `export_usd = true`（生成 `<机器人名>.usdc`）；仅在用户明确要求 MJX GPU 凸块预算控制时在 `[mujoco]` 设 `mjx = true` 或 `max_hulls_per_link`。URDF 网格碰撞默认保持 `urdf_collision = "visual"`，仅在用户明确要求轻量凸块 URDF 碰撞体时才在 `[robot]` 设 `urdf_collision = "convex"`。

- **电机与传感器判定表**（直接对照 `structure.txt` 的 `## 电机型号匹配与近似变体提示`，严守精确匹配与「由 CAD 推断」边界）：

| 匹配对象与情形 | 配置写法 | 标注与禁止事项 |
|---|---|---|
| **电机型号字符串与内置库完全一致**（系列、后缀、版本与电压均一致，如 24 V 的 `dm_j4310p_24v` 或 `dm_j4310_24v`） | 直接写 `motor = "<内置型号>"` | 正常带入内置力矩、转速与转子惯量 |
| **电机仅系列相同，但后缀、版本或电压不同**（如 CAD 标 `DM-J4310P-2EC 48V` 或未标电压的多电压系列，对比内置 24 V 的 `dm_j4310p_24v` / `dm_j4310_24v`） | **不写 `motor`，留 `# TODO`**（不得按近似型号填写，也不无出处自编 `motors/` 条目） | 在交付清单第 4 项列出 CAD 原始型号与待补规格书 |
| **传感器尺寸/型号与内置库匹配** | 使用内置 `type` 与 `part`（由工具核对外壳尺寸） | 若报 `E602` 尺寸不符则退回下一行按 CAD 推断或留 `# TODO` |
| **无内置传感器条目，但 CAD 有明确安装件或外壳实体** | 默认自动建 `[[sensor]]`：允许用 `part_origin` 或 `bbox_center` 加最大圆柱轴/平面法向/零件名义轴建立坐标系（镜像件避开 `E303`）；无需物理碰撞的相机/支架默认写 `collision = false`（免去多余 CoACD 凸块与穿插告警） | 必须在注释与交付清单标注**「由 CAD 推断」**并附 `# TODO` 待手册或标定复核，不许伪装成厂家光学中心 |
| **传感器既无手册也无明确 CAD 安装依据** | **不建** `[[sensor]]` | 若用户提过，在交付清单第 4 项说明缺依据未建 |

- **不许编造边界**：不得编造电机型号（`motor`）、阻尼（`damping`）、摩擦（`friction`）、实测总重（`total_mass_kg`）与单件质量（`[[mass]]`）；但**保守暂定限位**与明确标注**「由 CAD 推断」**的几何轴系必须允许。

### 4. 自动闭环检查与大规模构建节奏

1. **配置检查闭环**：在 `<工作文件夹>` 运行 `./rerun.command check`（Windows 用 `rerun.bat check`，Linux 用 `blender -b --factory-startup -P <工具文件夹>/blender_main.py -- check --work <工作文件夹>`）。按报错与候选自动修 `<机器人名>.toml` 最多 5 轮直至 `0 个错误`（修错时不得靠删掉已识别的串联活动关节过关；5 轮仍卡同一错误再向用户求助）。
2. **构建耗时提示、后台执行与缓存复用**：
   - 带网格碰撞的 `[[link]]` 较多（如 5 个以上）或网格面数较大时，首次 CoACD 凸分解耗时会明显增加。**开跑前应提示预计耗时明显增加，并优先采用后台执行 / 长超时等待**，避免短超时中途掐断 `./rerun.command`（Windows 为 `rerun.bat`）。
   - 缓存可复用：凸分解按网格内容哈希缓存在 `cache/coacd/`，步骤指纹缓存在 `cache/build/`；后续改限位、零位、电机、质量、传感器或姿态重跑时直接命中缓存，通常只需数秒。
3. **缺 CoACD（`E904`）免打扰处理**：未装 `coacd` 报 `E904` 时不擅自装包；此时 `<机器人名>.urdf`、`<机器人名>_preview.html`、`renders/` 与 `report.md` 已正常产出，仅在纯圆柱轮/直杆几何精确吻合时才改基础几何体碰撞，否则保留现有产出并在第 6 步附上精确的 `pip install coacd` 命令（以及无需 MuJoCo 时设 `enabled = false` 的说明）。

### 5. 自检渲染图、提炼关键警告与核验状态

1. **视觉与自由度复核**：读取 `report.md`、`report.json` 并查看 `renders/`（`overview.png`、`front.png`、`left.png`、`moved.png` 及真彩 `appearance.png`），确认各串联可动机构均已独立分色运动、未被误并入父 link，轴向与 `moved.png` 合理、无严重非相邻穿模；发现漏分或轴向选错时自动修正重跑一次。
2. **面向用户精炼 3–5 条有实际影响的核心警告与验证结论**（不把长报告原文一股脑照搬，按影响提炼以下重点）：
   - **缺失网格的零件总成及影响（`W704`）**：点名未导出网格或隐藏跳过的零件/总成，说明其未计入外观、碰撞包络或检查图的影响。
   - **默认材料中体积最大的零件（`W803`）**：从 `report.md` 按体积降序点名仍用文档或 STEP 默认材料的大件，提示其会显著拉偏质量与惯量。
   - **质量为 0 的传感器或关键 link（`W801` / `W802`）**：点名无有效质量的关键 link 或面实体/零密度件（含 MuJoCo 补最小质量的会动 link）。
   - **整机质量与 CAD 原值的差异**：对比 `structure.txt` / `cache/structure.json` 中的原始总质量与 `report.md` 最终 URDF 总质量，交代差值原因（`exclude`、隐藏件、未认领件或零密度件）。若为 STEP 导入，须明确说明：**STEP 导入无 Fusion 整机质量原值，对照 STEP 体积 × 默认材料 1.0 g/cm³ 汇总与质量规则**。
   - **CoACD 凸块统计与「胖度 量不出」说明**：点名全机 CoACD 总块数及单 link 最大块数（过大提示可调大 `coacd_threshold` 或对相机/装饰设 `collision = false`）；若报告出现 `"胖度 量不出"`，说明对应 link 网格不封闭（无闭合体积），仅提示无法计算比例，非错误。
   - **MuJoCo 实际加载检查状态**：核对 `report.json` 的 `mujoco.check.status`（或 `I901`）；未完成加载检查时必须醒目写出**「MJCF 已生成但未做加载验证」**。

### 6. 产物清理策略与 5 项交付清单

1. **实测产物体积与保留/清理说明**：
   - 检查输出文件与 `cache/` 实际体积。当单文件预览或调试工程较大（例如 **`<机器人名>_preview.html` 或 `_preview.blend` 超过 20 MB**，或百 MB 级 `cache/`）时，必须在汇总里**提示具体体积与首次打开等待时间**（嫌大可调大 `mesh_max_dev_mm` 重跑），并按下列规则交代留存与清理边界：

| 产物 / 目录 | 作用与保留策略 | 清理建议 |
|---|---|---|
| `<机器人名>.urdf`、`meshes/`、`<机器人名>.xml`、`scene.xml` | 正式模型与网格交付物 | **必留** |
| `<机器人名>.toml`（及 `calib.toml`、`motors/`、`sensors/`） | 配置源文件与标定数据 | **必留**（纳入版本控制） |
| `report.md`、`renders/`、`<机器人名>_preview.html` | 检查报告、分色核对图与双击即看的 3D 网页预览 | 审阅期保留；最终轻量化分发时可不随包携带 |
| `report.json`、`<机器人名>_preview.blend` | 机器可读报告与 Blender 调试工程（体积常较大） | **可选留存**；不进 Blender 深度查看或无脚本读取需求时**可清理** |
| `cache/`（含 `cache/meshes/`、`cache/coacd/`、`cache/build/`） | 原始网格与 CoACD 凸分解缓存（免回 CAD 秒级重跑依赖它） | 调参期保留；定版归档或腾空间时**可清理**（删后重跑只需重新 `pull` / `import-step` 与分解） |

2. **5 项最终交付清单**（向用户列出 `<机器人名>_preview.html`、`<机器人名>.urdf`、`scene.xml`、`report.md` 路径，提示双击 `<机器人名>_preview.html` 拖动滑块、勾选 `#chk-self-coll`（自碰撞检测）核查行程内自碰撞并对照关节 `+` 正向箭头核对方向后，严格按以下 5 项逐条输出，无内容写「无」）：
   1. **朝向、`[base]` 基准与已建模活动关节**：说明 `front` / `up`（来自参考还是底盘线索及置信度）、`[base]`（`origin` / `footprint` / `ground`）基准假设，以及全部已建模活动关节（标明哪些用了保守暂定限位/零位或闭环串联代理）。
   2. **已识别但未建模的传动自由度及原因**：逐项列出已识别出轴承/传动特征但未建为活动关节的机构（如无独立电机的拨盘、摩擦轮、从动轮或暂保刚性的闭环支路）及原因，供用户决定是否补建。
   3. **质量、材料与 0 质量项**：给出 URDF 整机总重及与 CAD 原值的差异说明、体积最大的默认材料零件（`W803`）、质量为 0 的传感器或关键 link（`W801` / `W802`）。
   4. **留空的电机、传感器与参数 `# TODO`**：汇总因型号后缀/版本/电压不一致而留空的 `motor`、标注「由 CAD 推断」的传感器坐标系、暂定限位/零位及其他待查手册参数。
   5. **核心警告精炼、产物体积与环境验证状态**：列出提炼的 3–5 条关键警告（含 `W704` 缺网格影响等）、大体积产物体积与打开等待提示及可清理项，并明确写出 `coacd` 与 `mujoco` 验证状态（未跑加载检查时必须写**「MJCF 已生成但未做加载验证」**）。

用户给出修正意见后，严格遵循 `furdf` 规则修订重跑（实测标定值一律用 `calib-add` 追加，不手改已有标定行）。

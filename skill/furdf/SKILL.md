---
name: furdf
description: 为 Fusion 或 STEP 里的机器人总装起草并调通 Furdf 配置文件（TOML），最终得到 URDF、MuJoCo 模型（MJCF）、网格和能转动关节的预览。用户要把 Fusion 或 STEP 总装导出成 URDF 或 MuJoCo 模型、要填写或修改 Furdf 配置、或 Furdf 的检查报错需要修正时使用。
---

# 起草并调通 Furdf 配置

## 你需要

能读写用户的工作文件夹，并能运行命令行。做不到就请用户改用工作文件夹里的 `prompt.md`（把它贴给任意大模型）。（若用户希望免点击从开着的 Fusion 或直接给定的 `.step` / `.stp` 文件全自动一口气出成品、中途不逐项停顿问答，改用同级技能 `furdf-auto`。）

## 材料（都在工作文件夹里）

- `structure.txt`：零件树、尺寸、已有的 Fusion 关节与刚性组、候选关节轴、`## 识别到的疑似传动机构台账`、`## 电机型号匹配与近似变体提示` 和候选传感器。
- `furdf_format.md`：配置格式的唯一依据，不要凭记忆写键名。
- `config_template.toml`：空配置模板。
- `fusion_draft.toml` / `step_draft.toml`（可选）：Fusion 含关节或 `import-step` 导入时生成的起步草稿（`step_draft.toml` 在轴线与零件唯一最大圆柱对齐时自动写出 `largest_cylinder` + `on_axis_at` 几何锚点、推断串联父子链骨架，并为无 STEP 内嵌 XCAF 密度的零件按零件名材质关键词自动生成带 `# TODO` 的 `[[mass]]` 密度规则；不被自动配置发现选中，须复制并细化为 `<机器人名>.toml`）。
- `prompt.md`：给不能用 skill 的大模型的提示词包。
- 构建后产出：`report.md`（报告）、`renders/`（渲染图）和 `<机器人名>_preview.html`（离线单文件 3D 检查工作台：含地面朝向罗盘、点选 link 查零件/质量/面数、`#chk-self-coll` 实时自碰撞检测、`设为下限`/`设为上限` 交互锁限位并一键 `复制限位 TOML` 与复制 `[[pose]]`）。

## 命令

在工作文件夹里运行；不带子命令就是构建。

- Mac：`./rerun.command <子命令>`
- Windows：`rerun.bat <子命令>`
- Linux：`blender -b --factory-startup -P <工具文件夹>/blender_main.py -- <子命令> --work <工作文件夹>`，工具文件夹见 `cache/rerun.json` 里的 `tool_dir`。
- 已通过 `uv tool install` 安装全局命令时：`furdf <子命令>`（首次可先跑 `furdf doctor` 体检本机环境，需装 Fusion 插件可跑 `furdf install-fusion`）。
- 仓库根目录免安装直跑（无需设置 `PYTHONPATH`）：`./furdf-cli <子命令>`（Windows 用 `furdf.bat <子命令>`）或 `python3 Furdf <子命令>`（任意目录也可跑 `python3 <工具文件夹> <子命令>` 或 `PYTHONPATH=<工具文件夹> python3 -m furdf.core.cli <子命令>`）。

子命令：`build`、`check`（只检查配置，不构建）、`compare`、`calib-add`、`materials`（重新生成填写材料）、`pull`（从开启本地 MCP 的 Fusion 后台静默拉取材料与网格）、`import-step`（免 Fusion 直接从 `.step` / `.stp` 提取内嵌材料并生成缓存网格与填写材料）、`doctor`（环境体检）、`install-fusion`（安装或卸载 Fusion 插件）。退出码：0 成功，1 有错误，2 用法错。

## 步骤

### 1. 拿到填写材料

工作文件夹里没有 `structure.txt` 时：可先运行 `furdf doctor`（或 `./furdf-cli doctor`）体检本机 Blender、CoACD、MuJoCo、OCP 与 Fusion MCP 状态，再明确输入源——若用户直接提供了 `.step` / `.stp` 文件，无需打开 Fusion，先用 `PYTHONPATH=<工具文件夹> python3 -c "from furdf.core.step_import import find_ocp_python; print(find_ocp_python())"`（或 `furdf doctor --json`）检查 OCP 环境，再运行 `./furdf-cli import-step <STEP文件> --work <工作文件夹>`（或 `furdf import-step <STEP文件> --work <工作文件夹>`、`python3 Furdf import-step <STEP文件> --work <工作文件夹>`、`PYTHONPATH=<工具文件夹> python3 -m furdf.core.cli import-step <STEP文件> --work <工作文件夹>`）提取 STEP 内嵌 XCAF 材料密度并生成填写材料、起步草稿 `step_draft.toml`（含按零件名自动推断的 `[[mass]]` 材质规则）、原始网格缓存与重跑脚本；若从 Fusion 导出，请用户在 Fusion 里运行 Furdf，选这个文件夹，弹窗里选「否」（只生成填写材料），或已开启官方本地 MCP 时运行 `pull`。默认交互流程里你自己不改 Fusion 设计。

### 2. 起草配置

动手前先在工作文件夹及当前项目中检索是否已有同结构或同型号的 `<机器人名>.toml`、参考 URDF、验收记录或 `calib.toml`；若有，优先复用其中已验证的 `front`、`up`、`[base]`、`exclude`、传感器和关节约定。再读完 `furdf_format.md` 和 `structure.txt`（重点核对其中自动生成的 `## 识别到的疑似传动机构台账` 与 `## 电机型号匹配与近似变体提示`）：工作文件夹里若已有正式 `<机器人名>.toml`（如一键导出生成的配置）就直接改它；否则若有 `fusion_draft.toml` 或 `step_draft.toml`（`step_draft.toml` 会被自动配置发现忽略，切勿只留它），把它复制成 `<机器人名>.toml` 当起点（原草稿留在原地不影响命令选中正式配置，但不要留两份正式配置），逐条核对里面的 `TODO`（朝向、兜底零件、断开的闭环、未设限位的滑块，以及 `.step` 导入自动推断的 `[[mass]]` 零件材质密度规则）；没有草稿就把模板复制成 `<机器人名>.toml`。

无既有参考时，先和用户确认：哪边是前、哪边是上、哪些部分一起动。推断朝向供用户确认时要看底盘自身线索（装甲板/护板对称面、轮组布局、底板法向），不要把云台/炮塔、相机或发射口指向直接当底盘前方；**轮式移动底盘**默认从轮组/轮圈中心求 `[base]` 的 `origin`，并设 `footprint = true`、`ground = "lowest_point"`，固定底座机械臂则保留设计原点。零件名一律照清单抄，不要改写。

全面排查 `structure.txt` 里的 `## 识别到的疑似传动机构台账` 与候选关节轴，区分三类机构：有明确独立电机、轴承与同轴输出的主运动链串联机构及底盘驱动主轮应建模为活动关节（轴承取轴，原点用 `on_axis_at`；缺厂家限位或零位且用户暂不清楚时，允许先填保守暂定限位并写 `# TODO`，不要为了过 `check` 把可动机构静默并成刚体）；四连杆、并联或闭合回路在 URDF 中保持树结构（沿主输出轴承建简化串联代理关节；若用户明确要在仿真里闭合四连杆/并联回路，可在断开处配顶层 `[[loop]]`——支持 `kind = "connect" | "hinge" | "weld"`、`zero_offset_deg` 与 `[[mirror]]`，URDF 仍保纯树；若闭环末端输出是沿滑轨的直线开合，如曲柄滑块对称平行夹爪，优先沿滑轨方向建 `prismatic` 直线代理关节 + 对侧手指 `mimic`，曲柄/连杆并入父 link；无法拆树时暂保刚性，未确认前默认不写 `[[loop]]` 或 `[[mujoco.connect]]`，并标明「闭环串联代理，待确认」）；有传动证据但无明确独立电机的机构（含无标号电机筒），或拨盘、摩擦轮、从动轮、麦轮从动小滚子等非定位旋转件，必须向用户列为「可选/待确认自由度」，不得静默忽略。驱动轮在 URDF 中始终建模为单旋转关节整轮（绝不给周边从动小滚子建 URDF 关节）；若为 `omni` 轮或麦克纳姆轮（`mecanum`）全向底盘且需在 MuJoCo 全向行驶，可在 `[mujoco]` 按需选配 `[[mujoco.wheel]]`（`kind = "omni" | "mecanum"`，仅在 MJCF 生成被动胶囊滚子并跳过该轮 CoACD，支持 `[[mirror]]`）或 `base = "planar"`（平面三自由度速度底盘），两者均不改动 URDF。

结合 `structure.txt` 的 `## 电机型号匹配与近似变体提示`，问每个关节用什么电机、什么电压。只有型号字符串（含后缀、版本与电压）与 `furdf_format.md`「电机库」完全一致时（如 24 V 的 `dm_j4310p_24v` 或 `dm_j4310_24v`；没有这一节就先运行 `materials`），才在这个关节上写 `motor`；若仅系列相同但后缀、版本或电压不同（如 CAD 标 `DM-J4310P-2EC 48V` 或未标电压的多电压系列，对比内置 24 V 的 `dm_j4310p_24v` / `dm_j4310_24v`），严禁按近似型号填写，应留 `# TODO` 或向用户要对应规格书，在工作文件夹的 `motors/` 里新建条目并写出处；用户不知道就不写。关节的 `damping`、`friction` 只有用户或规格书明确给出才填；自写相机或 IMU 按手册可填 `fovy_deg`、`imu = true`。左右或前后对称的双臂、多足机构优先只写一侧再用 `[[mirror]]` 镜像展开；脚底触觉、腕部六维力或夹爪中心点位按需写 `[[site]]`（`kind = "touch"` / `"force"` / `"point"`）。不许凭记忆填数字。

- 零件名末尾的 `v12` 是版本号，可以写成 `名字 v*`；但如果还有 `名字 v2 (1)` 这种兄弟件，会一起匹配进来，改完要跑 check。
- 零位和限位一次只问一个关节，问法是「CAD 里画的姿态相对你想要的零位转了多少度、往哪边」。

### 3. 只检查配置

运行 `./rerun.command check`（Windows 用 `rerun.bat check`）。按报错指出的键逐条修改，有候选就优先选候选，改到退出码 0。同一条错误改了三次还在，就停下来问用户。

要和参考 URDF 比、而 STEP 的姿态不是参考的零位时，关节的 `zero_offset_deg` 写这个姿态在参考里的读数；离第一个关节越远横向偏得越多时，是整条臂偏了，调第一个关节的读数。

### 4. 构建

第一次构建前先探测哪个 Python 装有 `coacd` 与 `mujoco`（Furdf 会依次读取 `FURDF_COACD_PYTHON` / `FURDF_MUJOCO_PYTHON` 环境变量、系统与 Homebrew / 注册表 Python，以及本机 `uv` 缓存虚拟环境自动发现），并问用户要不要 MuJoCo 文件（默认会输出）。要的话，默认网格碰撞需要一个装了 CoACD 的 Python（若各碰撞 link 全改用 `"cylinder"`、`"box"`、`"capsule"`、`"sphere"` 基础几何体或 `collision = false`，则无需 CoACD）：先问用户，同意了再运行 `pip install coacd`（不要自己决定安装）；不确定装在哪个 Python 上，就先构建一次，报错 E904 时照它给的那条命令装。用户不想装，或在 Intel 芯片的 Mac 上（没有现成的安装包），就改用基础几何体碰撞，或在配置里写 `[mujoco]` 的 `enabled = false`。带网格碰撞的 link 较多时首次凸分解可能耗时数分钟，可提前提醒并在后台等待；凸分解结果缓存在 `cache/coacd/`，后续只改配置参数重跑可秒级复用。

运行 `./rerun.command`。提示没有网格缓存时，若输入是 `.step` / `.stp` 可直接跑 `import-step`，否则请用户在 Fusion 里再运行 Furdf 选「是」（导出网格）或通过 `pull` 拉取。没装 CoACD 时构建在「凸分解」这一步报 E904，URDF 和报告照常输出，只是没有 MuJoCo 文件；装好后直接再构建一次。没装 `mujoco` 包时虽会生成 MJCF，但会跳过加载与 2 秒仿真检查（`I901`），必须在交付时向用户明确标注「MJCF 已生成但未做加载验证」。

### 5. 看渲染图和报告

读 `report.md`：自查结果、每个 link 含哪些零件、关节正方向、警告。再看 `renders/` 里的图（你看不了图就请用户看）：`overview.png` 等检查图里每种颜色应该正好是一起动的那些零件（有 CAD 外观色时还会多一张真彩 `appearance.png`）。

### 6. 核对质量

读 `report.md` 的「质量」一节，并核对与 CAD 原始总质量的差异（**STEP 导入无 Fusion 整机质量原值，对照 STEP 体积 × 默认材料 1.0 g/cm³ 汇总与质量规则**）。**一次只问一个问题**，按这个顺序：

1. 整机称过多重吗？（得到 `[robot]` 的 `total_mass_kg`）
2. 按报告里体积从大到小的顺序，问用默认材料的零件（`W803`）是什么材料、多重。（得到 `[[mass]]`：知道重量写 `mass_g`，知道材料写 `density_g_cm3`）
3. 质量为 0 的零件或 link（`W801` / `W802`）多重。

可以替用户查手册（舵机、传感器、电机），但要给出处（手册名、版本、页码或网址）、写进 `source`，并请用户确认。查不到就写 `# TODO`，不许编造。写法见 `furdf_format.md` 的「质量和惯量」一节。

### 7. 对照手册核对传感器

外形尺寸与内置库匹配的传感器直接用内置条目；无内置条目但有厂家手册时按手册填写原点和轴向并写明出处；无内置条目也无厂家手册、但 CAD 里有明确的传感器实体或安装件时，允许用 `part_origin` / `bbox_center` 加最大圆柱轴或零件名义轴建立坐标系，无需物理碰撞的相机/支架默认写 `collision = false`（避免多余 CoACD 凸块与穿插告警），并在配置注释与交付说明中明确标注「由 CAD 推断」（附 `# TODO` 待手册或标定复核，不许伪装成厂家光学中心）；既无手册也无明确 CAD 安装依据的不建。不许编造数字。

### 8. 修改后再跑

改完配置回到第 3 步。标定值用 `calib-add` 追加，不要手改已有的行。

### 9. 交给用户确认

向用户列出：已建模关节（含暂定限位）与已识别但未建模的可选/待确认自由度、改了什么、还剩哪些 `# TODO`、从报告提炼出的核心警告（含 `W704` 缺失网格影响、`W801`–`W803` 质量材料问题、CoACD 总块数/单 link 最大块数与 `"胖度 量不出"` 说明，及 MuJoCo 是否完成加载检查，未跑检查必须注明「MJCF 已生成但未做加载验证」）。若 `<机器人名>_preview.html` 或 `_preview.blend` 体积较大（如超过 20 MB），一并提示体积、首次打开等待时间以及 `report.json`、`_preview.blend`、`cache/` 等可选留存与清理策略。请用户直接双击 `<机器人名>_preview.html` 在浏览器（或打开 Blender 预览）拖动关节、勾选 `#chk-self-coll`（自碰撞检测）排查行程内穿模，并对照关节上的 `+` 正向箭头确认方向对。

## 常见情况

- 命令说找不到配置：工作文件夹里要有且只有一个含 `[robot]` 表的正式 `.toml`（`calib.toml`、`config_template.toml` 和 `step_draft.toml` 不算；`fusion_draft.toml` 仅在无正式配置时兜底）。多于一个正式配置时，用 `--config <文件>` 指定。
- 命令说找不到 Blender：请用户设置环境变量 `FURDF_BLENDER` 指向 Blender 可执行文件。
- 退出码 1：先读命令打印的报错，再看 `report.md` 里的警告；改完重跑，不要跳过检查。
- 退出码 2：命令写错了，对照上面的「命令」一节。
- 报告里提示运行时需要有程序给某些关节发送关节值：这是正常提示，转告用户即可，不需要改配置。

## 规则

- 不改 CAD，不写 `cache/` 下的任何文件。
- link 和关节的名字只用英文字母、数字、下划线。
- 长度单位毫米，角度单位度。
- `[mujoco]` 默认不写；只有全向底盘需在 MuJoCo 全向驱动（写 `[[mujoco.wheel]]` 或 `base = "planar"`），或用户明确要改底座、执行器、碰撞块的粗细（`coacd_threshold`，默认不写，用户嫌碰撞块太粗或太多时才在 `[mujoco]` 或单个 `[[link]]` 上写；轮子、连杆等可按需在 `[[link]]` 写 `collision = "cylinder" | "box" | "capsule" | "sphere"`，不需碰撞的写 `collision = false`）、排除碰撞对（`exclude_contacts`）、闭环铰接（优先用顶层 `[[loop]]` 支持 `"connect"` / `"hinge"` / `"weld"` 与非零 `zero_offset_deg`；旧 `[[mujoco.connect]]` 要求回路零位保持 CAD 姿态）或关掉 MuJoCo 输出（`enabled = false`）时才写。`[isaac]` 默认不写；仅在用户明确需要 Isaac Lab 或 Sim2Sim 迁移时写 `[isaac] enabled = true`（自动输出 `<机器人名>_isaac_lab.py`、多材质 `.obj` + `.mtl` `<机器人名>_isaac.urdf` 与 PhysX BFS ↔ MuJoCo DFS 关节序映射 `<机器人名>_sim2sim.json`），仅在用户明确需要 OpenUSD 二进制文件时加 `export_usd = true`（输出 `<机器人名>.usdc`）；仅在用户明确需要 MJX GPU 凸块预算控制时在 `[mujoco]` 写 `mjx = true` 或 `max_hulls_per_link`。外观默认保留 CAD 配色，只有用户明确要求按 link 分色时才在 `[robot]` 写 `visual_colors = "links"`；URDF 网格碰撞默认复用视觉 DAE（`urdf_collision = "visual"`），仅在用户明确需要轻量凸块 URDF 碰撞体时才在 `[robot]` 写 `urdf_collision = "convex"`（输出 `meshes/collision/<link>.c<i>.stl`）；预设关键帧姿态按用户需求写顶层 `[[pose]]`。

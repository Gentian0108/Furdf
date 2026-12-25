---
name: furdf
description: 为 Fusion 里的机器人总装起草并调通 Furdf 配置文件（TOML），最终得到 URDF、MuJoCo 模型（MJCF）、网格和能转动关节的预览。用户要把 Fusion 或 STEP 总装导出成 URDF 或 MuJoCo 模型、要填写或修改 Furdf 配置、或 Furdf 的检查报错需要修正时使用。
---

# 起草并调通 Furdf 配置

## 你需要

能读写用户的工作文件夹，并能运行命令行。做不到就请用户改用工作文件夹里的 `prompt.md`（把它贴给任意大模型）。

## 材料（都在工作文件夹里）

- `structure.txt`：零件树、尺寸、已有的 Fusion 关节与刚性组、候选关节轴和传感器。
- `furdf_format.md`：配置格式的唯一依据，不要凭记忆写键名。
- `config_template.toml`：空配置模板。
- `fusion_draft.toml`（可选）：设计里已有 Fusion 关节或刚性组时自动生成的预填草稿。
- `prompt.md`：给不能用 skill 的大模型的提示词包。
- 构建后产出：`report.md`（报告）和 `renders/`（渲染图）。

## 命令

在工作文件夹里运行；不带子命令就是构建。

- Mac：`./rerun.command <子命令>`
- Windows：`rerun.bat <子命令>`
- Linux：`blender -b --factory-startup -P <工具文件夹>/blender_main.py -- <子命令> --work <工作文件夹>`，工具文件夹见 `cache/rerun.json` 里的 `tool_dir`。

子命令：`build`、`check`（只检查配置，不构建）、`compare`、`calib-add`、`materials`（重新生成填写材料）。退出码：0 成功，1 有错误，2 用法错。

## 步骤

### 1. 拿到填写材料

工作文件夹里没有 `structure.txt` 时，请用户在 Fusion 里运行 Furdf，选这个文件夹，弹窗里选「否」（只生成填写材料）。你自己不操作 Fusion。

### 2. 起草配置

先读完 `furdf_format.md` 和 `structure.txt`。工作文件夹里若已有 `<机器人名>.toml`（如一键导出生成的配置）就直接改它；否则若有 `fusion_draft.toml`，把它复制成 `<机器人名>.toml` 当起点（`fusion_draft.toml` 留在原地不影响命令选中正式配置，但不要留两份正式配置），逐条核对里面的 `TODO`（朝向、兜底零件、断开的闭环或未设限位的滑块）；没有草稿就把模板复制成 `<机器人名>.toml`。动手前先问用户：哪边是前、哪边是上、哪些部分一起动。零件名一律照清单抄，不要改写。

问每个关节用什么电机、什么电压。`furdf_format.md` 的「电机库」里有（没有这一节就先运行 `materials`），就在这个关节上写 `motor`；库里没有就向用户要规格书，在工作文件夹的 `motors/` 里新建条目并写出处；用户不知道就不写。关节的 `damping`、`friction` 只有用户或规格书明确给出才填；自写相机或 IMU 按手册可填 `fovy_deg`、`imu = true`。不许凭记忆填数字。

- 零件名末尾的 `v12` 是版本号，可以写成 `名字 v*`；但如果还有 `名字 v2 (1)` 这种兄弟件，会一起匹配进来，改完要跑 check。
- 零位和限位一次只问一个关节，问法是「CAD 里画的姿态相对你想要的零位转了多少度、往哪边」。

### 3. 只检查配置

运行 `./rerun.command check`（Windows 用 `rerun.bat check`）。按报错指出的键逐条修改，有候选就优先选候选，改到退出码 0。同一条错误改了三次还在，就停下来问用户。

要和参考 URDF 比、而 STEP 的姿态不是参考的零位时，关节的 `zero_offset_deg` 写这个姿态在参考里的读数；离第一个关节越远横向偏得越多时，是整条臂偏了，调第一个关节的读数。

### 4. 构建

第一次构建前先问用户要不要 MuJoCo 文件（默认会输出）。要的话，默认网格碰撞需要一个装了 CoACD 的 Python（若各碰撞 link 全改用 `"cylinder"`、`"box"`、`"capsule"`、`"sphere"` 基础几何体或 `collision = false`，则无需 CoACD）：先问用户，同意了再运行 `pip install coacd`（不要自己决定安装）；不确定装在哪个 Python 上，就先构建一次，报错 E904 时照它给的那条命令装。用户不想装，或在 Intel 芯片的 Mac 上（没有现成的安装包），就改用基础几何体碰撞，或在配置里写 `[mujoco]` 的 `enabled = false`。

运行 `./rerun.command`。提示没有网格缓存时，请用户在 Fusion 里再运行 Furdf，弹窗选「是」（导出网格）。没装 CoACD 时构建在「凸分解」这一步报 E904，URDF 和报告照常输出，只是没有 MuJoCo 文件；装好后直接再构建一次。

### 5. 看渲染图和报告

读 `report.md`：自查结果、每个 link 含哪些零件、关节正方向、警告。再看 `renders/` 里的图（你看不了图就请用户看）：`overview.png` 等检查图里每种颜色应该正好是一起动的那些零件（有 CAD 外观色时还会多一张真彩 `appearance.png`）。

### 6. 核对质量

读 `report.md` 的「质量」一节。**一次只问一个问题**，按这个顺序：

1. 整机称过多重吗？（得到 `[robot]` 的 `total_mass_kg`）
2. 按报告里体积从大到小的顺序，问用默认材料的零件是什么材料、多重。（得到 `[[mass]]`：知道重量写 `mass_g`，知道材料写 `density_g_cm3`）
3. 质量为 0 的零件多重。

可以替用户查手册（舵机、传感器、电机），但要给出处（手册名、版本、页码或网址）、写进 `source`，并请用户确认。查不到就写 `# TODO`，不许编造。写法见 `furdf_format.md` 的「质量和惯量」一节。

### 7. 对照手册核对传感器

传感器的原点和轴向只能来自内置库或厂家手册。查不到就在配置里写 `# TODO`，并告诉用户缺哪个数。不许编造数字。

### 8. 修改后再跑

改完配置回到第 3 步。标定值用 `calib-add` 追加，不要手改已有的行。

### 9. 交给用户确认

向用户列出：改了什么、还剩哪些 TODO、有哪些警告。请用户在预览里拖动关节、对照关节上的 `+` 正向箭头确认方向对。

## 常见情况

- 命令说找不到配置：工作文件夹里要有且只有一个含 `[robot]` 表的正式 `.toml`（`calib.toml` 和 `config_template.toml` 不算；`fusion_draft.toml` 仅在无正式配置时兜底）。多于一个正式配置时，用 `--config <文件>` 指定。
- 命令说找不到 Blender：请用户设置环境变量 `FURDF_BLENDER` 指向 Blender 可执行文件。
- 退出码 1：先读命令打印的报错，再看 `report.md` 里的警告；改完重跑，不要跳过检查。
- 退出码 2：命令写错了，对照上面的「命令」一节。
- 报告里提示运行时需要有程序给某些关节发送关节值：这是正常提示，转告用户即可，不需要改配置。

## 规则

- 不改 CAD，不写 `cache/` 下的任何文件。
- link 和关节的名字只用英文字母、数字、下划线。
- 长度单位毫米，角度单位度。
- `[mujoco]` 默认不写；只有用户明确要改底座、执行器、碰撞块的粗细（`coacd_threshold`，默认不写，用户嫌碰撞块太粗或太多时才在 `[mujoco]` 或单个 `[[link]]` 上写；轮子、连杆等可按需在 `[[link]]` 写 `collision = "cylinder" | "box" | "capsule" | "sphere"`，不需碰撞的写 `collision = false`）、排除碰撞对（`exclude_contacts`）、闭环铰接（`[[mujoco.connect]]`，回路关节零位须保持 CAD 姿态）或关掉 MuJoCo 输出（`enabled = false`）时才写。外观默认保留 CAD 配色，只有用户明确要求按 link 分色时才在 `[robot]` 写 `visual_colors = "links"`；预设关键帧姿态按用户需求写顶层 `[[pose]]`。

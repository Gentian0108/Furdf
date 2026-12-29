# Furdf 使用说明

装好以后的日常操作都在这里。配置里每个键怎么写，见 [format.md](format.md)；想加新写法，见 [extending.md](extending.md)。

## 工作文件夹里有什么

第一次在 Fusion 里运行 Furdf 时选的那个文件夹就是工作文件夹，之后所有命令都在它里面运行：

```
<工作文件夹>/
  <机器人名>.toml        你写的配置（必须含 [robot] 表）
  calib.toml             标定（可选）
  sensors/*.toml         本地传感器条目（可选）
  motors/*.toml          本地电机条目（可选）
  structure.txt  prompt.md  furdf_format.md  config_template.toml    填写材料
  fusion_draft.toml  step_draft.toml                                 预填草稿（Fusion 含关节或 `import-step` 时生成；`step_draft.toml` 不自动选中）
  rerun.command  rerun.bat                                          重跑入口
  cache/                 结构清单、网格缓存、构建中间文件，不用手动改
  <机器人名>.urdf  meshes/  <机器人名>_preview.html  <机器人名>_preview.blend  report.md  report.json  renders/    成品
  <机器人名>.xml  scene.xml                                         成品：MuJoCo 模型（要装 CoACD，见「在 MuJoCo 里打开」）
  <机器人名>_isaac_lab.py  <机器人名>_isaac.urdf  <机器人名>_sim2sim.json  <机器人名>.usdc    可选成品：Isaac Lab 配置、Sim2Sim 关节序映射与 OpenUSD 二进制场景（[isaac]）
```

成品放哪里由配置里的 `output` 决定，相对配置文件所在的文件夹，默认 `"."`，也就是配置文件所在的文件夹。配置放在工作文件夹里时，成品就和工作文件夹放在一起。

## 在 Fusion 里运行 Furdf

运行后弹出一个窗口，三个按钮：

- 否（只生成填写材料）：生成 `structure.txt`、`prompt.md`、`furdf_format.md` 和 `config_template.toml`（若设计里已建有 Fusion 关节或刚性组，还会多生成一份预填好 link 与关节的 `fusion_draft.toml`，复制为 `<机器人名>.toml` 后逐条核对 `# TODO` 即可作为配置起点），几十秒，不导网格。接着选工作文件夹。
- 是（导出并构建）：除了填写材料，还导出原始网格；先弹选配置文件（其所在目录即工作文件夹），选中后直接在后台启动 Blender 构建；还没有配置时点取消再选工作文件夹——若工作文件夹里已有唯一正式配置，或设计里已有 Fusion 关节 / 刚性组（自动将 `fusion_draft.toml` 提升为 `<机器人名>.toml`，已有正式配置不会覆盖），也会直接完成构建；两者都没有时只导网格。
- 取消：什么也不做。

选工作文件夹和选配置文件的对话框，都从上次用过的文件夹打开（记在 `~/.furdf/last_folder.txt`）；第一次用，或者记的那个文件夹已经不在了，就从你的主文件夹打开。

整机导出（几千个零件的总装）约 1 分钟。导出时 Fusion 会临时多一个未命名文档标签，导完自动关掉，你的总装不会被改。导完弹出摘要；摘要和 `cache/fusion_run.json` 里都会列出没导出的实体。

## 命令一览

在工作文件夹里运行。已通过 `uv tool install .` 全局安装时，在任意目录直接运行 `furdf <子命令>`（内置电机库、传感器库、格式规范与 Fusion 脚本均随 wheel 自包含打包）；Mac 双击或用终端运行 `rerun.command`，Windows 用 `rerun.bat`，后面接子命令；不接子命令就是 `build`。在仓库根目录无需设置 `PYTHONPATH` 也能直接运行零安装入口 `./furdf-cli <子命令>`（Windows 用 `furdf.bat <子命令>`）或 `python3 Furdf <子命令>`（把 `Furdf` 文件夹单独拷走后同样可用 `python3 <工具文件夹> <子命令>`）。Linux 没有双击文件，也可直接敲命令（`<工具文件夹>` 见 `cache/rerun.json` 里的 `tool_dir`）：

```
blender -b --factory-startup -P <工具文件夹>/blender_main.py -- check --work <工作文件夹>
```

退出码：0 成功，1 有错误，2 命令写错了。每个子命令都能加 `--help` 看全部参数，下面是常用的。

| 子命令 | 做什么 | 参数 |
|---|---|---|
| `build` | 跑整个流程（没变的步骤会跳过） | `--config`、`--work`、`--force`（每一步都重跑）、`--until <步骤>` |
| `check` | 只检查配置，打印每个 link 认领的实体数和全部问题，不写成品 | `--config`、`--work` |
| `compare` | 拿本次的 URDF 和参考 URDF 比 | `参考.urdf`、`--mode`、`--anchor`、`--tol-mm`、`--tol-deg`、`--mesh-tol-mm` |
| `calib-add` | 往标定文件末尾追加一条 | `--frame`、`--relative-to`、`--xyz-mm` 或 `--xyz-m`、`--rpy-deg` 或 `--rpy-rad`、`--joint`、`--source` |
| `selftest` | 检查 Blender 环境能不能跑完整流程 | 无 |
| `materials` | 用已有的 `cache/structure.json` 重新生成填写材料（含可选的 `fusion_draft.toml`） | `--work`、`--config` |
| `pull` | 经 Fusion 官方内置本地 MCP 后台静默拉取填写材料与原始网格（零弹窗） | `--work`、`--config`、`--materials-only`、`--force`、`--url` |
| `import-step` | 免 Fusion 直接导入 `.step` / `.stp` 装配体，提取材料密度并生成填写材料、原始网格缓存与重跑脚本 | `装配体.step`、`--work`、`--mesh-max-dev-mm`、`--force` |
| `doctor` | 体检本机环境（工具目录模式、Python、Blender、CoACD、MuJoCo、OCP、Fusion 本地 MCP 与插件状态） | `--json`、`--timeout`、`--require-blender` |
| `install-fusion` | 一键安装或安全卸载 Autodesk Fusion 的 Furdf 脚本插件 | `--target-dir`、`--copy`、`--uninstall`、`--dry-run`、`--json` |

例子：

```
uv tool install .
furdf doctor
furdf install-fusion
rerun.command check
rerun.command build --force
rerun.command materials --work .
./rerun.command pull
./furdf-cli import-step robot.step --work . --mesh-max-dev-mm 0.1
python3 Furdf check --work .
PYTHONPATH=<工具文件夹> python3 -m furdf.core.cli import-step robot.step --work . --mesh-max-dev-mm 0.1
rerun.command selftest
rerun.bat check
rerun.bat compare reference.urdf --mode frames
```

`pull` 后台免弹窗取图：先在 Fusion 里一次性打开 `偏好设置 → 常规 → API → Fusion MCP Server` 勾选启用内置本地 MCP 服务（默认地址 `http://127.0.0.1:27182/mcp`，可用环境变量 `FURDF_FUSION_MCP` 或 `--url` 覆盖），保持目标三维设计处于打开状态且没有未关闭的编辑命令弹窗，即可不弹任何 Fusion 对话框直接在后台拉取填写材料与原始网格（同时写入 `rerun.command` / `rerun.bat`）。空工作文件夹首次还没有重跑脚本时，可直接运行：

```
PYTHONPATH=<工具文件夹> python -m furdf.core.cli pull --work <工作文件夹> [--materials-only] [--force] [--url http://127.0.0.1:27182/mcp]
```

`import-step` 免 Fusion 直接导入 STEP 与材料提取：手头直接是 `.step` / `.stp` 装配体时，无需打开 Fusion，只要本机任一 Python 环境装有 `cadquery-ocp-novtk`（或 `cadquery-ocp`，也可用环境变量 `FURDF_STEP_PYTHON` 指定该 Python），运行 `PYTHONPATH=<工具文件夹> python3 -m furdf.core.cli import-step 装配体.step --work <工作文件夹>`（或 `furdf import-step 装配体.step --work <工作文件夹>`）即可直接解析零件树、位姿、颜色、圆柱面/平面与几何惯量（自动统一换算为毫米）。若 STEP 内嵌了 XCAF 材料密度（自动识别 `g/cm³` 与国际单位制 `kg/m³` `DERIVED_UNIT`），会直接按真实密度缩放各实体质量与 6 项惯量张量；未内嵌密度的实体默认记为 `STEP 默认材料 (1.0 g/cm³)`（构建时触发 `W803` 提醒核对），同时按零件名中的高置信材质关键词（如 `6061`/铝合金、`304`/不锈钢、`TC4`/钛合金、黄铜、`PLA`/`PA12`/尼龙、碳纤维等）在 `step_draft.toml` 末尾自动生成带 `# TODO` 的 `[[mass]]` 密度规则并在终端打印材料识别摘要，一并产出 `cache/meshes/`、`structure.txt`（含「识别到的疑似传动机构台账」与「电机型号匹配与近似变体提示」）、起步骨架 `step_draft.toml`（含 `largest_cylinder` + `on_axis_at` 几何锚点与串联父子链，不被自动配置发现选中，复制细化为 `<机器人名>.toml`）、`prompt.md` 与 `rerun.command` / `rerun.bat`。

找配置的顺序：`--config` → `cache/rerun.json` 里记的正式配置 → 工作文件夹里唯一一个含 `[robot]` 表的正式 `.toml`（`calib.toml`、`config_template.toml` 和 `step_draft.toml` 不算；`fusion_draft.toml` 可与正式配置并存，仅在没有正式配置时才退回用它）。零个或多个正式配置都会报 E702。

`selftest` 第一次构建时会自动跑一次，通过后记在用户目录下，之后不再重复。

## 填配置

写法的完整说明是 [format.md](format.md)（工作文件夹里的 `furdf_format.md` 是同一份）。照 `structure.txt` 里的零件名逐字抄，拿不准的地方先写 `# TODO: 原因`，运行 `check` 看报错再改。
`structure.txt` 里每个零件都带位置 `@(x, y, z)`（设计坐标，mm）；同一零件出现多次的，位置后面再写一个方位词（前左、后右……），用来分辨。`check` 做完 plan 后会列出每个 link 认领了几个实体：0 个，或者明显比你预期的多，就先回头看那个 link 的 `parts`。下面是最小的完整配置：

```toml
[robot]
name = "demo"
front = "+X"
up = "+Z"

[base]
link = "base_link"

[[link]]
name = "base_link"
parts = ["*"]
```

`Furdf/spec/examples/` 里有五个能直接参考的完整例子：`arm_3dof.toml`（三级转动机械臂）、`gripper_mimic.toml`（带联动的夹爪）、`wheeled_base.toml`（带轮底盘）、`gantry_3axis.toml`（三轴滑台）、`drone_y_up.toml`（Y 轴朝上的无人机）。双臂或四足等对称肢体可只写一侧再用 `[[mirror]]` 自动镜像展开（多块串联可由 1 条腿展开为 4 条腿），脚底触觉垫、腕部六维力或夹爪功能点位可写 `[[site]]`，详见 [format.md](format.md) 第 7、9 节。

不想自己写时，见 README 的「三种填配置的办法」。

## 报告怎么看

构建结束后读输出文件夹里的 `report.md`（机器可读的是 `report.json`），重点看这几节：

- 第 1 节「问题汇总」：全部错误、警告和提示，每条带改法和候选。
- 第 2 节「FK 自查」：用 URDF 重新算一遍各 link 的位置，和 CAD 对，不通过就别信这份 URDF。
- 第 3 节「零件分配」：每个 link 含哪些零件，确认没有漏的、错的。
- 第 4 节「关节」：每个关节的类型、轴、正方向、限位。
- 第 10 节「碰撞」：碰撞体是否输出，以及 CAD 姿态下互相穿插的 link 对。
- 第 11 节「MuJoCo」：底座、执行器表、补了最小质量的 link、每个 link 的碰撞块数和胖度、加载检查的结果。
- 第 12 节「提醒」：需要你知道但不算错的事。

再打开 `renders/` 里的图：`overview.png` 等检查图始终按每个 link 一种颜色渲染，每种颜色应该正好是一起动的那些零件；若设计里带有零件外观色（默认 `visual_colors = "cad"`），还会多出一张保留真实 CAD 配色的 `appearance.png`，`.dae`、`<机器人名>_preview.html` 和 `<机器人名>_preview.blend` 也保留逐零件外观色（想一律按 link 上调色板色可在 `[robot]` 写 `visual_colors = "links"`）。最后直接在浏览器里双击打开 `<机器人名>_preview.html`（零安装离线单文件 3D 检查工作台，含地面朝向罗盘 `前方 +X` / `左 +Y` / `上 +Z`、单击 3D 模型点选任意 link 查看父关节 / 质量 / 外观面数 / 认领零件清单、勾选「自碰撞检测」（`#chk-self-coll`）在拖动滑块时基于 3D GJK 实时绯红高亮穿模碰撞对、在滑块旁点「`设为下限`」/「`设为上限`」（`↺` 恢复全行程）交互锁定无穿模关节行程并点「`复制限位 TOML`」（`#btn-copy-limits`）一键生成 `[[joint]]` 的 `limit = { ... }` 补丁（支持将 `continuous` 关节锁定转为 `revolute`）、一键复制当前滑块姿态为 `[[pose]]` TOML，并可切换真实外观 / 分块检查、碰撞体、质心与传感器 / `[[site]]` 标记及拖动关节滑块；也可在 Blender 打开 `<机器人名>_preview.blend`），对照每个活动关节上的 3D `+` 正向指示箭头（转动关节为橙金色右手定则圆弧箭头，滑动关节为青蓝色直箭头）确认正方向与限位无误。

## 标定

传感器或某个坐标系装得和 CAD 有出入时，用标定文件改它相对父 link 的位置，网格跟着一起刚性移动。`calib.toml` 的写法：

```toml
[[frame]]
frame = "lidar_link"
relative_to = "base_link"
xyz_m = [0.123, -0.004, 0.456]
rpy_deg = [0.0, -45.0, 0.0]
source = "手工标定"
```

不想手写时追加一条：

```
rerun.command calib-add --frame lidar_link --relative-to base_link --xyz-m 0.123 -0.004 0.456 --rpy-deg 0 -45 0
```

`calib-add` 在有构建缓存（`cache/build/plan.json`）时，会先核对 `--frame`、`--relative-to` 是不是 link、`--joint` 的关节名是否存在（不核对读数）；没有缓存就提示「还没检查过名字」后照样追加，建议先运行 `check`。`relative_to` 跨过活动关节时必须用 `--joint 关节名=读数` 给出读数（转动关节填度，滑动关节填 mm）。

只要有一条 `relative_to = "base_footprint"`，全部记录就推迟到 `build` 才应用：`check` 只校验名字和关节值（E501、E502），位置差值和 E504（几条标定互相牵连、做完后对不上）要看 `build` 的报告。

## 质量和惯量

每个有零件的 link 在 URDF 里带 `<inertial>`。质量按「配置里的 `[[mass]]` 规则、传感器库、Fusion 材料」的顺序取，写法见 [docs/format.md](format.md) 第 13 节；整机称重写 `[robot]` 的 `total_mass_kg`。STEP 导入的零件多半是默认材料（常是钢），质量会偏大，建议至少写整机总重，再给大件写规则。

读报告第 9 节「质量」：

- 开头一行是整机质量；有 `total_mass_kg` 时，还写材料兜底部分乘了多少。
- 表里每个 link 一行：质量、质心（link 坐标系，mm），以及来自规则、传感器库、材料各多少 kg。
- 下面依次列出每条规则命中几个零件（出处照抄 `source`）、用默认材料的零件（体积从大到小，先问大件）、质量为 0 的实体、形状按包围盒估算的实体。
- 最后一行是自查：把所有实体按 Fusion 原值合成，和 Fusion 的整机总量比；没通过时给 W804。

和参考 URDF 逐个 link 比质量、质心、主惯量：

```
rerun.command compare 参考.urdf --mode inertia --mass-tol 0.05 --com-tol-mm 2.0 --inertia-tol 0.10
```

三个容差：`--mass-tol` 质量相对差（默认 0.05），`--com-tol-mm` 质心距离，mm（默认 2.0），`--inertia-tol` 主惯量相对差（默认 0.10）。`--anchor` 指定质心取在哪个 link 里，默认各自的根 link。

## 在 MuJoCo 里打开

MuJoCo 文件默认每次构建都输出，但碰撞体要靠 CoACD（把凹的网格分成若干凸块的开源工具）拆开，所以第一次构建前先在终端里装一次：

```
pip install coacd
```

装的是哪个 Python 要紧。从 macOS 上的 Fusion 启动时，Blender 看不到你终端里的 PATH，所以 conda、pyenv、venv 里的 Python 在那里找不到，尽管在终端里运行 `rerun.command` 找得到；这时把 coacd 装进 E904 点名的那个 Python（通常是 Homebrew 的 `/opt/homebrew/bin/python3`）。Furdf 先看显式环境变量 `FURDF_COACD_PYTHON`（找 `coacd`）与 `FURDF_MUJOCO_PYTHON`（找 `mujoco`），再依次找 Blender 自带的 Python、PATH 上的 `python3` 和 `python`，macOS 上再找 Homebrew 的 `/opt/homebrew/bin/python3`、`/usr/local/bin/python3`，Windows 上再找从 python.org 安装的（装的时候没勾「Add python.exe to PATH」也找得到），最后还会离线扫描本机 `uv` 缓存环境（`~/.cache/uv`、`~/Library/Caches/uv` 或 `%LOCALAPPDATA%\uv\cache`），用第一个装了目标模块的 Python。不确定时先构建一次：没找到的话报告和屏幕上的 E904 会列出试过的 Python，并给一条点名其中一个的安装命令（Mac 自带的 `/usr/bin/python3` 排在最后，有别的就不点名它；Windows 上微软商店的占位程序不会列出来；`"<路径>" -m pip install coacd`，路径在你的家目录下时写成 `$HOME`，Windows 上是 `%USERPROFILE%` 且要在命令提示符里运行），照着敲就装在 Furdf 会去找的那个 Python 上。Homebrew 之类系统管着的 Python 会报 `externally-managed-environment`，那就在命令末尾加 `--break-system-packages`，或换一个自己装的 Python。

### 没装 CoACD 会怎样

构建在「凸分解」这一步停下，报 E904。URDF、`meshes/`、Blender 预览、`renders/` 和 `report.md` 照常输出；MuJoCo 文件不写，上一次构建留下的 MuJoCo 文件（`<机器人名>.xml`、`scene.xml`、显示用的网格、`meshes/collision/`）也会被删掉，免得你拿着旧模型当新的用。装好以后什么都不用改，再构建一次，凸分解会自动重跑。

不想装的三条路：

- 改用基础几何体碰撞：给各 `[[link]]` 写 `collision = "cylinder"`、`"box"`、`"capsule"` 或 `"sphere"`（不碰撞的件写 `false`）；只要没有 link 用默认的网格碰撞（`true` / `"mesh"`），输出 MuJoCo 文件不需要 CoACD。
- 不要 MuJoCo 文件：`[mujoco]` 里写 `enabled = false`。关掉以后，Furdf 只删上一次自己写出的 MuJoCo 文件；输出文件夹里你自己放的同名文件不会被动。
- 要 MuJoCo 文件但不要碰撞体（只看或只做运动学）：`[robot]` 里写 `collision = false`。这也会去掉 URDF 里的 `<collision>`，这时不需要 CoACD。

Intel 芯片的 Mac：CoACD 没有现成的安装包，`pip install coacd` 会退到从源码编译，大概率失败。用上面三条路之一，或自己编译 CoACD。

### 输出什么、怎么打开

输出文件夹里除了 URDF，还有：

- `<机器人名>.xml`（MuJoCo 的 MJCF，只描述机器人）和 `scene.xml`（加了地面和光源）；
- `meshes/*.stl`：每个 link 一份显示用的网格（三角形超过 20 万个的 link 写成 `.obj`，因为 MuJoCo 读 STL 有每个文件 20 万个面的上限）；
- `meshes/collision/<link>.c0.stl`、`.c1.stl`……：CoACD 分出的碰撞块，每块都是凸的。

MJCF 里每个 link 是一个只显示、不参与碰撞的网格 geom（第 2 组），加上这些碰撞块（第 3 组）。在终端里：

```
pip install mujoco
python -m mujoco.viewer --mjcf scene.xml
```

屏幕上会弹出 MuJoCo 的查看窗口，机器人放在地面上；用鼠标拖动关节滑块（Control 面板里每个执行器一条）就能让关节动。碰撞块默认是隐藏的：在左侧面板的「Group enable」里勾上「Geom 3」（第 3 组），就能看到每个 link 被拆成了哪些块。`scene.xml` 每次构建都重写，想加自己的东西，另建一个文件，见下面。

想加桌子、要抓的方块：在同一个文件夹里新建 `my_scene.xml`，打开的时候把命令里的 `scene.xml` 换成它：

```xml
<mujoco>
  <include file="scene.xml"/>
  <worldbody>
    <body name="cube" pos="0.3 0 0.1">
      <freejoint/>
      <geom type="box" size="0.01 0.01 0.01"/>
    </body>
  </worldbody>
</mujoco>
```

- include 就是把那份文件的内容贴进来，机器人文件开头的设置对你加的东西也生效：角度用弧度，`euler` 依次绕固定不动的 X、Y、Z 轴转（和 URDF 的 `rpy` 一样，不是跟着物体转的轴），自己的网格文件从 `meshes/` 里找。这几项（`<compiler>`）不要在自己的文件里改，机器人也靠它们；比如 include 后面写 `<compiler angle="degree"/>`，机器人的关节范围会跟着变错。
- `<option>` 可以改，写在 include 后面，写了哪一项就改哪一项，例如 `<option timestep="0.001"/>`。
- 用 `<attach>` 或 Python 的 MjSpec 把机器人拼进别的模型时，MuJoCo 不会带上机器人的 `<option>`（会提示 `Attach conflict`）：要在自己的模型里写上 `<option integrator="implicitfast" cone="elliptic" impratio="10"/>`，不然执行器可能振荡，夹住的东西会慢慢滑出去。

- `mujoco` 是可选的，和 `coacd` 分开：它只用来加载检查和打开查看器，没装只在报告里给一条提示 I901，不影响其他输出；`coacd` 没装则 MuJoCo 文件出不来（见上）。
- 测过的 MuJoCo 版本：4.2.0（Python 3.11 和 3.14）。最低要 3.1.0：Furdf 给位置执行器写的 `kv` 属性是 3.1.0 才有的。
- 能动的关节默认带执行器，底座、执行器、`response_hz`、`coacd_threshold`、关节阻尼 `damping` 与静摩擦 `friction`、闭环铰接 `[[mujoco.connect]]` 怎么写见 [docs/format.md](format.md) 第 6、15 节；不想要这项输出就写 `[mujoco]` 的 `enabled = false`。
- 并联或四杆等闭环机构：URDF 只能表达树，先断开回路里的一处关节，再在顶层写 `[[loop]]`（支持 `kind = "connect"` 球铰、`"hinge"` 单轴铰链、`"weld"` 刚性固连，回路带 `zero_offset_deg` / `zero_offset_mm` 或开环装配 `anchor2` 均可在 MuJoCo 里精确闭合，并同步导出到 Isaac 的 `CLOSED_LOOPS` 与 3D 预览碰撞豁免；旧式 `[mujoco]` 下的 `[[mujoco.connect]]` 仍兼容但要求回路在 `qpos0` 下保持 CAD 姿态），详见 [docs/format.md](format.md) 第 15、16 节。
- 相机、IMU 与感应点（`[[site]]`）：库条目或 `[[sensor]]` 带 `fovy_deg` 时，MJCF 的 `<camera>` 自动写入垂直视场角 `fovy`；带 `imu = true`（如内置 `livox_*`、`realsense_d435i` 和 `orbbec_gemini_335*` 的 `imu` 附加坐标系，或手写 `imu = true`）时，自动在 `<sensor>` 下生成三轴加速度计、陀螺仪和四元数传感器；顶层 `[[site]]` 在父 body 上生成第 4 组球形 `<site>`，`kind = "touch"` 自动绑定 `<touch>` 触觉传感器，`kind = "force"` 自动绑定 `<force>` 与 `<torque>` 六维力/力矩传感器。
- 预设姿态：需要站立、下蹲或收拢等关键帧时，在顶层写 `[[pose]]`（给 `name`、`joints = { 关节名 = 度或mm }`，可选 `default = true` 排到 keyframe 0；mimic 从动值与自由底座贴地高度自动推算）。
- 默认的位置执行器能撑住关节带动的那些零件的自重（机械臂、云台）；腿式机器人站着时腿还要扛机身，默认值不够，要写 `kp`。`continuous` 关节用速度执行器，不算重力，偏心的会被自重带着慢慢转，要更有劲就写 `kv`。默认值也不知道真实电机多大力：写了 `effort` 或 `motor` 才会限制最大力，都不写的话目标离得越远推得越狠，可能压进别的东西里；要像真电机，在关节上写 `motor`（见下面「本地电机库」）；只想让关节更硬或更软，用 `[[mujoco.actuator]]` 写 `kp`。
- 夹东西：MJCF 里的 `cone="elliptic" impratio="10"` 是给夹爪写的。MuJoCo 默认的摩擦算法会让夹住的东西慢慢滑出去：SO-101（`sts3215_12v`）夹一个边长 20 mm 的方块 10 秒，量方块相对夹爪移动了多少：这样写，10 g、200 g、500 g 的分别约 1.8、0.7、1.9 mm；换回默认算法，10 g 的滑约 14 mm，200 g 的约 9 秒、500 g 的约 5 秒就滑脱掉下去。代价是有接触时仿真一般慢一成左右，轮子持续打滑时最多慢三分之一；几个零件一开始就深深嵌在一起时也更容易发散（报 W903，先按报告里的穿插表 W806 处理）。不夹东西、想用回默认的，在自己的场景里 include 后面写 `<option cone="pyramidal" impratio="1"/>`。
- 轮子的默认值只按轮子自己的惯量算，不知道整车多重，起步偏慢、停在坡上会往下溜（车越重、轮子越轻溜得越快）；要更有劲就给轮子写 `kv`。
- 装了 `mujoco` 的 Python 时，构建最后会真的加载 `scene.xml`：编译失败报 E902，附 MuJoCo 的原话；把网格的位置和 URDF 在 CAD 姿态下的位置对一遍（对不上报 E901）；再不给控制量仿真两次、每次 2.0 秒，一次从 CAD 姿态起，一次从加载状态（关节全 0，也就是 `python -m mujoco.viewer --mjcf scene.xml` 打开时的样子）起（若设了 `default = true` 的 `[[pose]]`，还会从 keyframe 0 再跑一次 2.0 秒）。任何一次出现 NaN、MuJoCo 自己的不稳定警告、body 速度大得离谱，或自由底座掉到地面以下，报 W903，消息里说明是哪次起跑。没装就跳过这项检查，报告里给一条提示 I901，列出试过的 Python。找 Python 的顺序同上（按真实路径去重；Mac 没装命令行工具时，`/usr/bin` 里的 python3 是个会弹安装窗口的桩，跳过它；Windows 上注册表里登记的也算）；点名的安装命令是 `"<路径>" -m pip install mujoco`，写法和 coacd 那条一样，优先点名已经装了 coacd 的那个 Python。
- 凸分解的结果按网格内容缓存在工作文件夹的 `cache/coacd/` 里，网格和 `coacd_threshold` 都没变时再构建不会重新分解；SO-101（7 个零件）第一次约 1 分钟，之后用缓存几秒；大网格更久，请耐心等（终端里每个 link 开始分解时会打印一行「凸分解 <link>（第几个/共几个）…」）。升级了 `coacd` 会重算；升级 Furdf 小版本不再无故重算（只有缓存格式或参数含义变了才会重算）。缓存默认保留最近使用的 64 份，删掉 `cache/coacd/` 只是让下次重算，不会出错。
- 看碰撞体分得好不好：读报告第 11 节的碰撞块表（体积小于 1 mm³ 的薄片丢掉后，碰撞块重新编号）。「胖度」是碰撞块体积之和 ÷ 网格体积，越接近 1 越贴合；块之间有重叠时重叠部分算两遍，所以会略偏高；超过 2.0 报 W901。网格不封闭时没有体积，胖度写「量不出」，不报错。例如 SO-101 的活动夹爪（jaw）在默认的 `coacd_threshold` 下分成 37 块，胖度 1.06；同一个网格整个包成一个凸包是 2.33，夹爪的缝就被填平了。块太粗或太多时调 `coacd_threshold`（整机在 `[mujoco]` 调，个别 link 可在对应 `[[link]]` 里单独写 `coacd_threshold`），越小块越多、越贴合。
- 碰撞块是凸的，所以 MuJoCo 里的碰撞只是原网格的近似，凹处是用若干凸块拼出来的，仍会比原网格略粗。URDF 默认不受影响，它的碰撞网格仍是原网格（在 `[robot]` 设 `urdf_collision = "convex"` 时则共用这套凸块）。网格不是单个干净封闭实体的 link（多个零件拼成的一般都是），碰撞块还会整体向外胖出最长边的 0.5% 左右（150 mm 长的 link 约 0.8 mm），因为 CoACD 会先把网格重新包一层；单个封闭的零件（比如 SO-101 的活动夹爪）没有这个偏差。做很小间隙的配合或夹取时要留意。
- 凸分解出错：某个 link 分解失败就报 E905，消息里点名是哪个 link 和原因；这时同样不写 MuJoCo 文件，其余输出照常。原因是超时或 CoACD 自己出错时，把 `[mujoco]`（或该 `[[link]]`）的 `coacd_threshold` 调大一些再试；原因是「读不了 meshes/<link>.dae」或「没有三角形」时，是这个 link 的网格有问题，先在 Fusion 里检查它的零件，再在 Fusion 里重新运行 Furdf，选「是（导出并构建）」；原因是「分出的块都是体积小于 1 mm³ 的薄片」时，这个 link 太小或太薄，不需要它碰撞的话，可以在该 `[[link]]` 写 `collision = false`，或把它的零件并进别的 link。

### MJX 凸块预算控制

在 MuJoCo MJX（GPU 大规模并行仿真）里运行模型时，碰撞凸块总数过多会显著拖慢宽相与窄相接触计算。可在 `[mujoco]` 中开启 `mjx = true` 或显式限制 `max_hulls_per_link`：

```toml
[mujoco]
mjx = true
max_hulls_per_link = 8
```

- `mjx = true`：将未显式指定 `coacd_threshold` 的 link 阈值从默认 `0.05` 提升到至少 `0.08`，默认将单 link 碰撞凸块上限设为 `8`（向支持 `max_convex_hull` 的 CoACD 传入该上限并自动刷新分解缓存），并在单 link 超限或整机总凸块数超过 `64` 块时记 `W901` 提醒进一步精简。
- `max_hulls_per_link`（`>= 1` 的整数）：可单独使用，也可与 `mjx = true` 同用以覆盖默认的 `8` 块上限。

### 全向底盘与麦轮（omni / mecanum）

全向移动底盘在 URDF 里始终将每个驱动轮保持为干净的单关节整轮（不把周边几十个被动小滚子写进 URDF）。需要在 MuJoCo 里做横移、斜移与原地自转时，在 `[mujoco]` 下二选一（语法见 [docs/format.md](format.md) 第 15 节）：

- **真实滚子接触 `[[mujoco.wheel]]`**：适用于 45° X 形 `omni` 轮或四角平行轴麦克纳姆轮（`mecanum`，麦轮），支持起伏地面、摩擦滑移与整车载荷耦合。指定 `links = [...]`（或单轮 `link = "..."`，可配合 `[[mirror]]` 由单轮自动展开）与 `kind = "omni" | "mecanum"`（可选 `rollers`、`radius_mm`、`roller_radius_mm`、`roller_angle_deg`）：MJCF 自动为每轮生成一圈自由转动的被动胶囊滚子并跳过该轮的 CoACD 凸分解（`kind = "mecanum"` 默认按底盘前左/后右 `+45°`、前右/后左 `-45°` 自动配好 X 形螺旋角，无论左右轮关节轴同向还是 `sense = "outward"` 均一致），`<机器人名>_preview.html` 碰撞层同步显示胶囊滚子。
- **虚拟平面底盘 `base = "planar"`**：只调上层导航或云台/机械臂控制、无需仿真轮地接触时，在 `[mujoco]` 写 `base = "planar"`。根 body 直接由 `planar_x`、`planar_y`、`planar_yaw` 三个速度执行器驱动平面三自由度运动（可在 `[[mujoco.actuator]]` 覆写 `kv`），自动排除底盘与直连轮子对世界地面的碰撞，同时保留与场景中动态障碍物的碰撞。

### 弱电机的目标要慢慢给

写了 `motor`，执行器的最大力就是这个电机的力矩。力气小的电机打满以后刹不住车，目标一下跳很远会冲过头，所以目标要连续地给。真机有阻尼，应该冲得少一些（没有和真机比过）。下面是 SO-101 在 MuJoCo 里量的，后两列用的是两个内置型号；「0.5 版」是没有转子惯量、力矩限 10 N·m。超调含自重造成的 1° 以内偏移。

| 情形 | 0.5 版（10 N·m） | `sts3215_12v`（2.94 N·m） | `sts3215_7v4`（1.91 N·m） |
|---|---|---|---|
| 目标突然跳 0.5 rad，肩抬超调 | 3% | 31% | 116% |
| 同样 0.5 rad，目标用 0.25 s 匀速走完 | 3% | 3% | 14% |
| 同样 0.5 rad，目标用 0.5 s 匀速走完 | 3% | 3% | 3% |
| 151 个姿态撑自重，最大偏差 | 0.99° | 0.94° | 0.94° |
| 夹 200 g 方块 10 s | 滑 2.4 mm | 滑 0.7 mm | 滑 0.8 mm，肩部力矩已经用到 97% |
| 夹 500 g 方块 10 s | 滑 3.5 mm | 滑 1.9 mm，刚放手时肩膀先垂约 26° 再抬回来 | 手臂垂下，方块掉落 |

表里的「垂下」是肩部力矩不够，不是夹爪打滑。`sts3215_7v4` 夹 200 g 是刚好撑得住，夹 250 g 手臂就开始往下垂。

### 两个零件一加载就互相顶

CAD 里本来就叠在一起的两个零件，在 MuJoCo 里一加载就会互相推开。确认它们之间不需要碰撞时，可以直接在配置的 `[mujoco]` 表里写 `exclude_contacts = [["upper_arm_link", "wrist_link"]]`；也可以在自己的场景文件（上面的 `my_scene.xml`）里 include 机器人，再写一条 `<exclude>`：

```xml
<mujoco>
  <include file="scene.xml"/>
  <contact>
    <exclude body1="upper_arm_link" body2="wrist_link"/>
  </contact>
</mujoco>
```

这样会关掉这两个 link 之间的全部碰撞，不只是叠着的那一小块：夹爪两指之间、手臂和底座之间不要用，否则两指会互相穿过，手臂会穿过底座。

## 在 Isaac Lab 里打开与 Sim2Sim

需要在 NVIDIA Isaac Lab（`isaaclab` 2.x 或 `omni.isaac.lab` 1.x）中导入机器人或与 MuJoCo 做策略迁移（Sim2Sim）时，在配置里加一段 `[isaac]`（详见 [docs/format.md](format.md) 第 16 节）：

```toml
[isaac]
enabled = true
export_usd = true
visual_mesh = "obj"
merge_fixed_joints = true
self_collisions = false
```

开启 `enabled = true` 后构建会额外产出三类 Isaac Lab / Sim2Sim 文件（改回 `enabled = false` 后重跑会自动清理），设 `export_usd = true` 时还会在 Blender 预览步原生导出 OpenUSD 二进制场景（`export_usd = true` 也可在 `enabled = false` 时单独开启）：

- `<机器人名>.usdc`（当 `export_usd = true` 且在 Blender 4.2+ / 5.x 中构建时生成）：在保存 `<机器人名>_preview.blend` 后，仅选中干净的 link / joint / 视觉网格层级原生导出 Z-up、米制（`METERS`）OpenUSD 二进制文件（自动排除关节正向指示箭头与 `[[site]]` 辅助球体，且完全不改动 `<机器人名>_preview.blend`；改回 `export_usd = false` 后自动清理旧 `.usdc`）。

- `<机器人名>_isaac.urdf` 与 `meshes/<link>.obj` + `meshes/<link>.mtl`（默认 `visual_mesh = "obj"` 时生成）：把多零件多颜色的 `.dae` 转为同目录裸名 `mtllib` 的 Wavefront `.obj` + `.mtl`，解决 USD URDF Importer 读 COLLADA 时常见的单色丢失问题；若同时设了 `[robot] urdf_collision = "convex"`，碰撞网格直接复用 CoACD 凸块 STL 并将 `collider_type` 设为 `"convex_hull"`。
- `<机器人名>_isaac_lab.py`：零外部依赖纯 Python 模块（未装 Isaac Lab 也能直接 `import` 读取常量和转换函数，装有 Isaac Lab 时自动实例化 `ROBOT_CFG` / `make_articulation_cfg()`），自动按电机与负载分组生成 `ImplicitActuatorCfg`、把 `mimic` 从动关节隔离到 0 刚度 0 阻尼的 `mimic_passive` 组、在 `SENSOR_AND_SITE_FRAMES` 保留被 `merge_fixed_joints = true` 合并的传感器与 `[[site]]` 刚体偏移，并在 `CLOSED_LOOPS` 导出 `[[loop]]` 局部锚点与铰轴元数据。
- `<机器人名>_sim2sim.json`：记录 PhysX 广度优先（BFS）与 MuJoCo 深度优先（DFS）在多分支机身（如四足、双臂、带夹爪机械臂）上的双向关节序置换索引（也可直接调用 `<机器人名>_isaac_lab.py` 里的 `isaac_to_mujoco(q)` / `mujoco_to_isaac(q)` 对一维列表或二维批量张量重排）。

## 碰撞体

默认每个有网格的 link 都带 `<collision>`，用的网格和显示是同一个（`collision = true` 或 `"mesh"`，按 `mesh_max_dev_mm` 减过面，默认 0.1 mm）；下游规划器或仿真器希望 URDF 里也用轻量多凸块碰撞体时，可在 `[robot]` 写 `urdf_collision = "convex"`（默认 `"visual"`），使网格碰撞 link 在 `.urdf` 中输出多条指向 `meshes/collision/<link>.c<i>.stl` 的 `<collision>`（即使 `[mujoco]` 设了 `enabled = false` 或配了 `[[mujoco.wheel]]` 也会对这些 link 运行 CoACD，基础几何体碰撞则保持不变）。轮子、连杆等也可在对应 `[[link]]` 写 `collision = "cylinder"`、`"box"`、`"capsule"` 或 `"sphere"` 拟合成基础几何体（MuJoCo 里直接用原生几何体，省去该 link 的凸分解），装饰件或护罩写 `collision = false`。整机不要碰撞就在 `[robot]` 里写 `collision = false`，这时不做穿插检查，也不写 `<gazebo>` 块（`[gazebo]` 表被忽略），附加 XML 照旧贴进去。`[gazebo]` 的摩擦系数和 `extra_xml` 的写法见 [docs/format.md](format.md) 第 14 节。

已知限制：

- 碰撞检测库 FCL 和 Gazebo 直接用原网格（凹的也行）。MuJoCo 只认凸的碰撞体，所以 MuJoCo 输出里用 CoACD 把每个 link 拆成若干凸块，见上面「在 MuJoCo 里打开」；拆出来的块是近似，不是原网格。
- 穿插检查只查面和面相交；一个网格整个包在另一个里面时查不出来。

读报告第 10 节「碰撞」：

- 开头一行：几个 link 带碰撞体，穿插检查用了多少秒；`collision = false` 时只有一句「没有输出碰撞体」。
- 穿插检查这次没跑时，这一节只有一句：「这次没有在 Blender 里运行」（不在 Blender 里构建），或「这次没有跑到这一步」（前面的步骤已经停了）。
- 相邻的对（I803）：两个 link 由关节直接连着（中间隔着只有坐标系的 link 也算；兄弟 link 不算），贴着或略微穿插多半是装配本来就这样。机械臂运动规划软件里可以把这一对设成不查碰撞。
- 不相邻的对（W806）：多半是零件认领错了，或模型本身有干涉；三角形对数很少时多是擦边，可以不管。

## 和参考 URDF 比对

手上有一份参考 URDF（别的工具导出的，或手工做的）时，用 `compare` 看两边差多少。`frames` 模式按 link 名配对，`axes` 模式按活动（可动）关节名配对，网格按 link 名配对；只有一部分同名也照比，没有任何同名才报错。

- `--mode frames`（默认）：逐个 link 的坐标系比位置和角度，另外在一个转动了的姿态下再比一遍。`--anchor` 把两边都换算到某个 link 里（默认参考的根 link），容差 `--tol-mm`（默认 0.01）和 `--tol-deg`（默认 0.01）。
- `--mode axes`：比关节轴线（距离和夹角），再比网格位置。网格位置指每个同名 link 在全零姿态下全部 visual 的包围盒中心和尺寸，容差 `--mesh-tol-mm`，默认 1.0。

```
rerun.command compare reference.urdf --mode axes --tol-mm 1.0 --tol-deg 0.1 --mesh-tol-mm 1.0
```

参考 URDF 的网格文件要按它里面写的路径一起放好：

- 写成 `<前缀>://<包名>/<相对路径>` 的网格路径，从参考所在目录往上找名叫 `<包名>` 的文件夹。例如参考里写的是 `<前缀>://<包名>/meshes/x.dae`，就把文件放在 `examples/arm/<包名>/meshes/x.dae`（参考文件就放在 examples/arm 文件夹 的话）。
- 其余写法按相对参考所在目录处理。

找不到或读不了网格的 link 记 W705，只比轴线，这不是错误。

有行超出容差时，`compare` 退出码是 1，并记一条 E712：写明几行超了、哪几行（`frames` 模式是 link 名，`axes` 模式是关节名和网格的 link 名）、各超了哪一项。表格先打印，诊断在表后面；全部在容差内才写「没有问题」。

另外两个相关的代码：E711 是两边没有任何同名的项（或 `--anchor` 不在两边），比不了；W703 是只对上一部分名字：只出一条诊断，分「参考里多的」和「我们多的」两组，名字用「、」连起来，对得上的项照常比，不影响退出码。`axes` 模式比的是活动关节名，`frames` 模式比的是 link 名。

### STEP 里的姿态不是参考的零位时

`zero_offset_deg`（滑动关节是 `zero_offset_mm`）写 STEP 里这个姿态在参考里的读数。办法：用参考的关节原点和轴算出全零姿态下各关节的位置，再和 `structure.txt` 里「候选关节轴」的「过点」比，转了多少角度就是读数。

整条臂绕第一个关节转了一个小角度时，现象是：离第一个关节越远，横向偏得越多（`compare` 里越靠末端的 link `d_center_mm` 越大），而且各个俯仰轴一起歪向同一边。办法是在第一个关节上写 `zero_offset_deg`，扫几个值，取末端关节位置差最小的。

`compare` 的网格表里，`d_center_mm` 是中心点的距离（只有一个数），`d_size_mm` 是三个方向里差得最多的那个；要知道是哪个方向、哪一侧，得自己看两边的包围盒。

## 本地传感器库

传感器的原点和轴向只能来自内置库或厂家手册。内置库是 `Furdf/sensors/` 里的 TOML 条目（目前有 `livox_mid360`、`livox_mid360s`、`livox_avia`、`realsense_d435`、`realsense_d435i`、`realsense_d405`、`zed_2i`、`orbbec_gemini_335`、`orbbec_gemini_335l`）；你自己的传感器可以在工作文件夹的 `sensors/` 里放一份同格式的 `<名字>.toml`，配置里 `[[sensor]]` 的 `type` 写它的 `name`。条目的字段（`part_hints`、`manual`、`[shell]`、`[origin]`、`[axes]`、`[offset]`，以及可选的 `fovy_deg`、`imu`、`[[extra_frame]]`）照 `Furdf/sensors/` 里已有的条目写；`status` 写 `unverified` 表示还没对过手册，报告里会提醒。内置传感器列表见 [format.md](format.md) 的「传感器库」一节。

## 本地电机库

`[[joint]]` 写 `motor = "型号"`，最大力矩、最高转速和转子惯量就从电机条目里来。库里没有你的电机时，在工作文件夹里建 `motors/<型号>.toml`（和内置的同名时用你的）：

```toml
name = "my_servo_12v"     # 示意，换成你的型号；等于文件名
status = "unverified"     # 对照厂家资料核实过才写 verified
effort = 2.5              # N·m，输出轴，短时最大（不是额定）
velocity_deg_s = 300      # 输出轴空载最高转速
source = "资料名、版本、页码或网址"
armature_kg_m2 = 0.02     # 可选：转子惯量 × 减速比²
armature_source = "出处"  # 写了上一行就必填
```

- `effort` 填短时最大力矩（堵转或峰值），不是额定力矩。堵转力矩不能长时间输出，仿真里撑得住不等于真机能一直撑着。
- 转速写 `velocity_deg_s` 或 `velocity_rad_s`，只写一个。厂家写 rpm 的乘 6 就是 `velocity_deg_s`。
- 厂家给的转子惯量一般是减速前的，要乘减速比²换到输出轴。查不到就两行都不写。
- 有限位的关节（revolute），转速只进 URDF，MuJoCo 的位置执行器不限速；continuous 关节的转速还决定 MuJoCo 里速度指令的范围。
- 配置的 `limit` 里手写了 `effort` 或 `velocity_deg_s` 的，手写的优先；报告第 4 节写明每个数来自哪里。

## mesh_uri 三种写法

`[robot]` 里的 `mesh_uri` 决定网格路径怎么写进 URDF：

- `"relative"`（默认）：`meshes/<link>.dae`，相对 URDF 所在目录。URDF 和 `meshes/` 一起搬走就行。
- `"file"`：输出文件夹里 `meshes/<link>.dae` 的绝对 `file://` 路径。不能搬家，但别的程序不管从哪个目录打开都找得到。
- 自定义前缀：任何其他字符串，写成 `<前缀>/<link>.dae`。要放进别的系统规定的路径约定里时用。

## 网格精度

总预算是 `mesh_max_dev_mm`（默认 0.1 mm），由两段组成：Fusion 导出时 0.02 mm，Blender 减面时 0.08 mm，加起来 0.1 mm。

- Fusion 端在 Furdf 自己建的临时文档里按 mm 设精度，你不用在 Fusion 里调任何设置。
- 每次导出前，先用一个参考圆柱自检精度。不达标就停下并报中文错误，不会静默按错的精度导整机。
- 整机导出（几千个零件）约 1 分钟；导出时 Fusion 会临时多一个未命名文档标签，导完自动关。
- 自己灯泡关着的实体不导出网格：清单里它们的 `tri` 是 0、`visible` 是假；Fusion 端导完弹出的摘要和 `cache/fusion_run.json` 的 `export.hidden` 总是列出名字。

## 常见问题

**为什么有的实体没有网格，报告里也没有 W704？** 默认 `include_hidden = false`，灯泡关着的实体在被认领之前就已经去掉了，所以报告里没有提示；它们只出现在 Fusion 端的摘要和 `export.hidden` 里。实例（或它的上级）灯泡关着、实体自己亮着的，照常导出。

**`include_hidden = true` 时的 W704 是什么意思？** 这时隐藏的实体会进入规划，报告第 1 节和摘要里出一条 W704，消息写「隐藏 N 个、失败 M 个」：N 是实体自己灯泡关着、按设定没导出的，M 是 Fusion 里导不出网格的；候选里列的是实例路径。`include_hidden = true` 只影响实例的隐藏，拿不回隐藏实体的网格；要它们的网格，先在 Fusion 里把灯泡打开，再重新运行 Furdf，选「是（导出并构建）」。

**导出前的自检失败了。** Fusion 弹出的报错是：「Fusion 没按要求的精度出网格（参考圆柱弦高 … mm，要求 ≤ … mm），已停止导出，请重启 Fusion 后重试」。意思是 Fusion 这一端的精度设置没生效。按提示重启 Fusion 再运行一次；还是不行就停下来，不要强行导出。

**零件名里有 `/`、`+`、`:` 怎么办？** 这些符号原样保留。配置里按名字匹配时，用 `{ name = "…" }` 的写法。

**找不到 Blender（E706）。** 按这个顺序找：`[robot]` 里的 `blender` → 环境变量 `FURDF_BLENDER` → 生成 rerun 文件时找到的路径 → 各系统的默认安装位置 → `PATH` 里的 `blender`。都没有就装 Blender，或设 `FURDF_BLENDER` 指向它。

**让大模型起草配置，保存后报 E102。** 回复里带了 Markdown 的代码围栏（三个反引号那一行）被一起存进了文件。只存围栏里面的 TOML。

**缓存和设计不符（E703）。** 设计改过了，网格缓存是旧的。回 Fusion 再运行一次 Furdf，选「是（导出并构建）」。

**已有构建在跑（E704）。** 上一次构建还没结束。等它结束；确定没有在跑的话，30 秒后再试。

**没有 MuJoCo 文件，报告里写 E904。** 没找到装了 `coacd` 的 Python，照报告里的命令装一次再构建，或写 `enabled = false`，见「在 MuJoCo 里打开」。

**凸分解某个 link 失败（E905）。** 消息里写了是哪个 link 和原因。超时或 CoACD 出错：把 `[mujoco]` 的 `coacd_threshold` 调大一些再试；「读不了 meshes/<link>.dae」或「没有三角形」：先修这个 link 的网格，再重新构建。

**提示有活动关节需要发送关节值（I702）。** 这是正常提示：活动关节在运行时需要有程序给它们发送关节值。不用改配置。

## 不做什么

Furdf 不改 CAD，不自动推算摩擦、阻尼（已知数值可在 `[[joint]]` 手填 `damping`、`friction`），也不写任何仿真插件。质量、惯量和碰撞体它会做，见上面的「质量和惯量」「碰撞体」；MuJoCo 的碰撞体是 CoACD 拆出的凸块近似，不会为你手工调每一块。需要别的仿真设置时，手工补进 URDF，或用附加 XML（`extra_xml`）贴进去——这一点和 fusion2urdf 一类会生成 Gazebo 插件的工具不同。

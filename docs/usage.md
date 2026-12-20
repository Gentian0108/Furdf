# Furdf 使用说明

装好以后的日常操作都在这里。配置里每个键怎么写，见 [format.md](format.md)；想加新写法，见 [extending.md](extending.md)。

## 工作文件夹里有什么

第一次在 Fusion 里运行 Furdf 时选的那个文件夹就是工作文件夹，之后所有命令都在它里面运行：

```
<工作文件夹>/
  <机器人名>.toml        你写的配置（必须含 [robot] 表）
  calib.toml             标定（可选）
  sensors/*.toml         本地传感器条目（可选）
  structure.txt  prompt.md  furdf_format.md  config_template.toml    填写材料
  rerun.command  rerun.bat                                          重跑入口
  cache/                 结构清单、网格缓存、构建中间文件，不用手动改
  <机器人名>.urdf  meshes/  <机器人名>_preview.blend  report.md  report.json  renders/    成品
```

成品放哪里由配置里的 `output` 决定，相对配置文件所在的文件夹，默认 `"."`，也就是配置文件所在的文件夹。配置放在工作文件夹里时，成品就和工作文件夹放在一起。

## 在 Fusion 里运行 Furdf

运行后弹出一个窗口，三个按钮：

- 否（只生成填写材料）：生成 `structure.txt`、`prompt.md`、`furdf_format.md` 和 `config_template.toml`，几十秒，不导网格。接着选工作文件夹。
- 是（导出并构建）：除了填写材料，还导出原始网格；选了配置文件就接着在后台启动 Blender 构建。接着先选配置文件，它所在的文件夹就是工作文件夹；还没有配置就点取消，再选工作文件夹，只导网格。
- 取消：什么也不做。

选工作文件夹和选配置文件的对话框，都从上次用过的文件夹打开（记在 `~/.furdf/last_folder.txt`）；第一次用，或者记的那个文件夹已经不在了，就从你的主文件夹打开。

整机导出（几千个零件的总装）约 1 分钟。导出时 Fusion 会临时多一个未命名文档标签，导完自动关掉，你的总装不会被改。导完弹出摘要；摘要和 `cache/fusion_run.json` 里都会列出没导出的实体。

## 命令一览

在工作文件夹里运行。Mac 双击或用终端运行 `rerun.command`，Windows 用 `rerun.bat`，后面接子命令；不接子命令就是 `build`。Linux 没有双击文件，直接敲命令（`<工具文件夹>` 见 `cache/rerun.json` 里的 `tool_dir`）：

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
| `materials` | 用已有的 `cache/structure.json` 重新生成四份填写材料 | `--work`、`--config` |

例子：

```
rerun.command check
rerun.command build --force
rerun.command materials --work .
rerun.command selftest
rerun.bat check
rerun.bat compare reference.urdf --mode frames
```

找配置的顺序：`--config` → `cache/rerun.json` 里记的 → 工作文件夹里唯一一个含 `[robot]` 表的 `.toml`（`calib.toml` 和 `config_template.toml` 不算）。零个或多个都会报 E702。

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

`Furdf/spec/examples/` 里有五个能直接参考的完整例子：`arm_3dof.toml`（三级转动机械臂）、`gripper_mimic.toml`（带联动的夹爪）、`wheeled_base.toml`（带轮底盘）、`gantry_3axis.toml`（三轴滑台）、`drone_y_up.toml`（Y 轴朝上的无人机）。

不想自己写时，见 README 的「三种填配置的办法」。

## 报告怎么看

构建结束后读输出文件夹里的 `report.md`（机器可读的是 `report.json`），重点看这几节：

- 第 1 节「问题汇总」：全部错误、警告和提示，每条带改法和候选。
- 第 2 节「FK 自查」：用 URDF 重新算一遍各 link 的位置，和 CAD 对，不通过就别信这份 URDF。
- 第 3 节「零件分配」：每个 link 含哪些零件，确认没有漏的、错的。
- 第 4 节「关节」：每个关节的类型、轴、正方向、限位。
- 第 10 节「碰撞」：碰撞体是否输出，以及 CAD 姿态下互相穿插的 link 对。
- 第 11 节「提醒」：需要你知道但不算错的事。

再打开 `renders/` 里的图：每种颜色应该正好是一起动的那些零件。最后打开 `<机器人名>_preview.blend` 拖动关节，确认方向对。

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

## 碰撞体

默认每个有网格的 link 都带 `<collision>`，用的网格和显示是同一个（按 `mesh_max_dev_mm` 减过面，默认 0.1 mm）。不想要就在 `[robot]` 里写 `collision = false`，这时不做穿插检查，也不写 `<gazebo>` 块（`[gazebo]` 表被忽略），附加 XML 照旧贴进去。`[gazebo]` 的摩擦系数和 `extra_xml` 的写法见 [docs/format.md](format.md) 第 14 节。

已知限制：

- 碰撞检测库 FCL 和 Gazebo 直接用原网格（凹的也行）。MuJoCo 会把每个网格自动包成凸包，夹缝被填平；要在 MuJoCo 里夹东西，得另外把夹爪的碰撞体拆开，本工具不做。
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

传感器的原点和轴向只能来自内置库或厂家手册。内置库是 `Furdf/sensors/` 里的 TOML 条目；你自己的传感器可以在工作文件夹的 `sensors/` 里放一份同格式的 `<名字>.toml`，配置里 `[[sensor]]` 的 `type` 写它的 `name`。条目的字段（`part_hints`、`manual`、`[shell]`、`[origin]`、`[axes]`、`[offset]`）照 `Furdf/sensors/` 里已有的那个写；`status` 写 `unverified` 表示还没对过手册，报告里会提醒。内置传感器列表见 [format.md](format.md) 最后一节。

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

**`include_hidden = true` 时的 W704 是什么意思？** 这时隐藏的实体会进入规划，报告第 1 节和摘要里出一条 W704，消息写「隐藏 N 个、失败 M 个」：N 是实体自己灯泡关着、按设定没导出的，M 是 Fusion 里导不出网格的；候选里列的是实例路径。`include_hidden = true` 只影响实例的隐藏，拿不回隐藏实体的网格；要它们的网格，先在 Fusion 里把灯泡打开再重新导出。

**导出前的自检失败了。** Fusion 弹出的报错是：「Fusion 没按要求的精度出网格（参考圆柱弦高 … mm，要求 ≤ … mm），已停止导出，请重启 Fusion 后重试」。意思是 Fusion 这一端的精度设置没生效。按提示重启 Fusion 再运行一次；还是不行就停下来，不要强行导出。

**零件名里有 `/`、`+`、`:` 怎么办？** 这些符号原样保留。配置里按名字匹配时，用 `{ name = "…" }` 的写法。

**找不到 Blender（E706）。** 按这个顺序找：`[robot]` 里的 `blender` → 环境变量 `FURDF_BLENDER` → 生成 rerun 文件时找到的路径 → 各系统的默认安装位置 → `PATH` 里的 `blender`。都没有就装 Blender，或设 `FURDF_BLENDER` 指向它。

**让大模型起草配置，保存后报 E102。** 回复里带了 Markdown 的代码围栏（三个反引号那一行）被一起存进了文件。只存围栏里面的 TOML。

**缓存和设计不符（E703）。** 设计改过了，网格缓存是旧的。回 Fusion 再运行一次 Furdf，选「是（导出并构建）」。

**已有构建在跑（E704）。** 上一次构建还没结束。等它结束；确定没有在跑的话，30 秒后再试。

**提示有活动关节需要发送关节值（I702）。** 这是正常提示：活动关节在运行时需要有程序给它们发送关节值。不用改配置。

## 不做什么

Furdf 不改 CAD，不推算摩擦、阻尼，也不写任何仿真插件。质量、惯量和碰撞体它会做，见上面的「质量和惯量」「碰撞体」。需要别的仿真设置时，手工补进 URDF，或用附加 XML（`extra_xml`）贴进去——这一点和 fusion2urdf 一类会生成 Gazebo 插件的工具不同。

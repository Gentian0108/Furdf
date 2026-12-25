<!-- 本文件由 tools/gen_docs.py 生成，不要手改。要改内容：改 Furdf/spec/guide.md、核心层里各写法的说明或 Furdf/sensors/、Furdf/motors/ 的条目，再运行 python3 tools/gen_docs.py -->

# Furdf 配置格式说明

这份说明是写给「要填配置的人」和「帮人填配置的 AI」看的。配置是一个 TOML 文件，所有长度写 mm、角度写度，单位写在键名里。

## 1 这是什么

Furdf 读 Fusion 360 设计导出的「结构清单」（每个零件的名字、尺寸、位置、圆柱面和平面），再读你写的配置，生成 URDF（机器人描述文件）、网格和一份报告。配置只回答三件事：哪些零件归哪个 link（连杆）、link 之间用什么关节连、传感器装在哪。下面是一份最小完整配置（仅一个底座 link）：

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

填的时候先写 `[robot]` 和 `[base]`，再按零件树划分 `[[link]]`，然后一个个写 `[[joint]]` 和 `[[sensor]]`。拿不准的地方先写 `# TODO: 原因`，跑一遍 `check`，看报错再改。

## 2 工作文件夹

工作文件夹就是配置文件所在的文件夹，里面的东西大致是：

```
<工作文件夹>/
  <任意名字>.toml       配置（必须含 [robot] 表）
  calib.toml            标定（可选；也可以在 [robot] 里用 calib 指到别处）
  sensors/*.toml        本地传感器条目（可选）
  motors/*.toml         本地电机条目（可选）
  structure.txt  prompt.md  furdf_format.md  config_template.toml    填写材料
  fusion_draft.toml     预填配置草稿（设计含 Fusion 关节或刚性组时生成；可与正式配置并存）
  rerun.command  rerun.bat                                          重跑入口
  cache/                结构清单、网格缓存、构建中间文件
<输出目录>/             `output` 相对配置所在目录，默认 "."（与工作文件夹同目录）
  <robot>.urdf  meshes/<link>.dae  <robot>_preview.blend  report.md  report.json  renders/*.png
```

找配置的顺序：命令行 `--config` → `cache/rerun.json` 里记的正式配置 → 工作文件夹里唯一一个含 `[robot]` 表的正式 `.toml`（`calib.toml`、`config_template.toml` 不算；无正式配置时才退回 `fusion_draft.toml`）。零个或多个正式配置都报 E702。

改完配置后重跑（Windows 用 `rerun.bat`，Mac 用 `rerun.command`）：

- 不带子命令：`rerun.command`，跑完整流程（没变的步骤跳过）。
- `check`：`rerun.command check`，只做解析并打印全部问题，不写成品。
- `compare`：`rerun.command compare 参考.urdf`，和参考 URDF 比各 link 坐标系，`--mode axes` 比关节轴线。
- `calib-add`：`rerun.command calib-add --frame 名字 --xyz-mm 1 2 3 --rpy-deg 0 0 0`，向标定文件追加一条。

Linux 上没有双击文件，直接敲命令：

```
blender -b --factory-startup -P cache/rerun_boot.py -- check
```

找 Blender 的顺序（Fusion 端和 rerun 一样）：配置里的 `blender` → 环境变量 `FURDF_BLENDER` → 生成 rerun 时找到的那个 → 各系统默认安装位置 → `PATH` 里的 `blender`。找不到报 E706。

## 3 [robot]

| 键 | 含义 | 默认 | 例子 |
|---|---|---|---|
| `name` | 机器人名字，URDF 文件叫 `<name>.urdf`；必填 | 无 | `name = "demo"` |
| `output` | 成品输出文件夹，相对配置文件所在的文件夹 | `"."` | `output = "out"` |
| `front` | 车头（前方）朝设计坐标哪个方向；必填 | 无 | `front = "+X"` |
| `up` | 上方朝哪个方向；必填，不能和 `front` 平行（E109） | 无 | `up = "+Z"` |
| `mesh_max_dev_mm` | 网格减面允许的最大偏差，mm | 0.1 | `mesh_max_dev_mm = 0.05` |
| `mesh_uri` | 网格路径怎么写进 URDF | `"relative"` | `mesh_uri = "file"` |
| `include_hidden` | 是否也认领 Fusion 里隐藏（灯泡关着）的零件 | false | `include_hidden = true` |
| `unclaimed` | 没人认领的零件怎么办 | `"error"` | `unclaimed = "nearest"` |
| `blender` | Blender 可执行文件路径；空串表示自动找 | `""` | `blender = "/opt/blender/blender"` |
| `calib` | 标定文件路径；不写就找工作文件夹里的 `calib.toml` | 不写 | `calib = "my_calib.toml"` |
| `exclude` | 全局排除的零件（模式列表，可写通配符） | `[]` | `exclude = ["辅助线*"]` |
| `total_mass_kg` | 整机称重，kg（也可写 `total_mass_g`）；只缩放没写质量规则的那部分，见第 13 节 | 不写 | `total_mass_kg = 1.05` |
| `collision` | 是否给有网格的 link 写 `<collision>` 并做穿插检查，见第 14 节 | true | `collision = false` |
| `extra_xml` | 附加 XML 文件的路径，相对配置所在的文件夹，见第 14 节 | 不写 | `extra_xml = "extra.xml"` |
| `visual_colors` | 外观配色：`\"cad\"` 保留 CAD 零件外观色，`\"links\"` 按 link 分色 | `"cad"` | `visual_colors = "links"` |

`front` / `up` 的六个取值：`"+X"`、`"-X"`、`"+Y"`、`"-Y"`、`"+Z"`、`"-Z"`，都是设计坐标轴。base 的三轴：x = front，z = up，y = z × x。

`unclaimed` 两种：`"error"`（有零件没人认领就报一条 E204，列出全部路径）和 `"nearest"`（归到距离 ≤ 50 mm 的最近已认领零件所在 link，超过报 E205）。

`mesh_uri` 三种：`"relative"`（`meshes/<link>.dae`，相对 URDF 目录）、`"file"`（输出目录里 `meshes/<link>.dae` 的绝对 `file://` 路径）、其他字符串（写成 `<前缀>/<link>.dae`）。

`visual_colors` 两种：`"cad"`（默认，保留 CAD 零件/实例色写入多材质 `.dae`、`<robot>_preview.blend` 与 URDF/MJCF；`[[link]]` 写了 `color` 优先，无 CAD 色用调色板兜底；有 CAD 色时多拍真彩 `renders/appearance.png`，`renders/{overview,front,left,top,moved}.png` 仍按每 link 一色核对分组）和 `"links"`（全按 link 分色，无 `appearance.png`）。

```toml
[robot]
name = "demo"
output = "."
front = "+X"
up = "+Z"
mesh_max_dev_mm = 0.1
mesh_uri = "relative"
include_hidden = false
unclaimed = "nearest"
blender = ""
exclude = ["辅助线*"]

[base]
link = "base_link"

[[link]]
name = "base_link"
parts = ["*"]
```

## 4 [base]

| 键 | 含义 | 默认 |
|---|---|---|
| `link` | 根 link 的名字；必填，必须是关节树的根（E408） | 无 |
| `origin` | base 坐标系原点，写法见第 8 节；不写就用设计坐标原点，并提示 I304 | 设计坐标原点 |
| `footprint` | 是否额外生成 `base_footprint` link 和 `base_footprint_joint` | false |
| `ground` | 地面怎么取 | `"none"` |

`footprint = true` 时要求有地面，`ground = "none"` 同时开 footprint 报 E112。`ground` 有四种写法。

不着地（默认）：

```toml
[base]
link = "base_link"
ground = "none"
```

全机最低点（构建时从网格量）：

```toml
[base]
link = "base_link"
footprint = true
ground = "lowest_point"
```

指定零件的最低点：

```toml
[base]
link = "base_link"
footprint = true
ground = { lowest_of = ["轮*"] }
```

直接给地面高度（up 方向上，设计坐标原点为 0）：

```toml
[base]
link = "base_link"
footprint = true
ground = { height_mm = -16.9 }
```

## 5 [[link]] 和零件匹配

每个 `[[link]]` 有 `name`（必填）、`parts`（认领零件的模式列表）、`color`（`[r, g, b]`，0 到 1，优先于 CAD 外观色）、`collision`（默认 `true` 即 `"mesh"`；可写 `false` 跳过碰撞，或写基础几何体 `"cylinder"`、`"box"`、`"capsule"`、`"sphere"`，见第 14、15 节）、`coacd_threshold`（0.01 到 1，仅网格碰撞可用，几何体写了报 E111）。零件匹配的模式有三种对象：

- `name`：匹配组件名（实例名去掉结尾的 `:N`），例如 `"大臂"`。
- `instance`：匹配实例名（带 `:N`），例如 `"轴承座:2"`。
- `path`：匹配完整路径，例如 `"底座+大臂+轴承座"`。

字符串写法怎么判定：含 `+` 或 `/` 的，按这两个符号切成段，当 `path`；否则结尾是 `:数字`、`:*` 或 `:?` 的，当 `instance`；其余当 `name`。

显式写法：`{ name = "…" }`、`{ instance = "…" }`、`{ path = ["…", "…"] }`，三种都可加 `body = "实体名"` 只认领单个实体（字符串写法加 `body` 也改写内联表）。

规范化：匹配前先去掉控制字符、做 NFKC（统一全角半角）并去首尾空白；区分大小写，通配符仅 `*`（任意多字符）和 `?`（单字符）。

路径写法：从顶层实例起逐段写全，段数须与实例路径相等；`*` 只占一段（中间不关心的层用 `*` 占位），段末带 `:N` 匹配实例名，否则匹配组件名。如三层装配「底座 → 大臂 → 轴承座」，下面三种等价：

```toml
[[link]]
name = "arm_link"
parts = [
  "底座+大臂+轴承座",
  { path = ["底座", "*", "轴承座"] },
  { path = ["底座:1", "大臂:1", "轴承座:1"], body = "外圈" },
]
```

认领的六步：

1. 先去掉被 `exclude` 命中的零件和它们的整棵子树（记 I203）；`include_hidden = false` 时再去掉实际不可见的零件和实体。
2. 每条规则命中的零件认领它的整棵子树。规则的深度 = 命中零件的路径长度；认领到实体的规则再加 0.5；单独一个 `"*"` 的深度是 -1，只做兜底。
3. 每个零件（实体）归给命中它的规则里最深的那一条；最深的有两条且属于不同 link，报 E203。
4. 传感器 `part` 的子树里的东西全归传感器的 link。
5. 没人认领的零件：`unclaimed = "error"` 报 E204；`"nearest"` 归到最近的 link（≤ 50 mm 才行，超过报 E205）。
6. 一条规则一个零件都没命中，只警告 W201，并列出相近的名字。

`[[link]]` 不写 `parts` 就是无零件的纯坐标系（如工具或光学坐标系），用 `fixed` 关节接到父 link 上：

```toml
[[link]]
name = "tool0"
color = [0.2, 0.2, 0.2]

[[joint]]
name = "tool0_joint"
type = "fixed"
parent = "arm_link"
child = "tool0"
origin = { feature = "point", xyz_mm = [0, 0, 300] }
```

## 6 [[joint]]

通用的键：`name`、`type`、`parent`、`child`（都必填）、`axis`、`origin`、`zero_offset_deg` / `zero_offset_mm`、`limit`、`mimic`、`child_axes`、`axes`、`offset`、`motor`、`damping`、`friction`。

四种类型各一个例子。`fixed`（固定连接，不需要轴）：

```toml
[[joint]]
name = "cover_joint"
type = "fixed"
parent = "base_link"
child = "cover_link"
```

`revolute`（有限位的转动，需要一条轴线，限位必填，单位度）：

```toml
[[joint]]
name = "shoulder_joint"
type = "revolute"
parent = "base_link"
child = "arm_link"
axis = { feature = "largest_cylinder", part = "轴承座", direction = "up" }
limit = { lower_deg = -90, upper_deg = 90, effort = 20, velocity_deg_s = 180 }
```

`continuous`（不限圈数的转动，没有限位）：

```toml
[[joint]]
name = "wheel_joint"
type = "continuous"
parent = "base_link"
child = "wheel_link"
axis = { feature = "largest_cylinder", part = "轮子:1", sense = "outward" }
```

`prismatic`（滑动，只需要方向，限位必填，单位 mm）：

```toml
[[joint]]
name = "slide_joint"
type = "prismatic"
parent = "base_link"
child = "slider_link"
axis = "+X"
limit = { lower_mm = 0, upper_mm = 40, effort = 50, velocity_mm_s = 200 }
```

轴 `axis` 的三种来源：锚点（零件上的圆柱轴线或平面法向，用 `feature` 选）、设计轴（方向词，如 `"up"`、`"+X"`）、`vector`（直接给设计坐标里的方向，自动归一化）。

原点 `origin` 默认值：转动和 continuous 取轴线上离「子 link 认领零件包围盒中心」最近的点；滑动取该包围盒中心；fixed 取父 link 原点。子 link 无零件又非 fixed 且未写 `origin`，或转动轴只有方向（无线上点）且未写 `origin`，均报 E305。转动关节写了 `origin` 但离轴太远会投影到轴上，报 W302。

候选关节轴行尾的「同轴：…」只说明可能一起转，不等于刚性相连。

正方向默认规则：轴用锚点且未写 `direction` 或 `sense` 时，取与父 link 的 +z 点积为正（接近 0 依次看 +x、+y），提示 I303；要确定正方向就写 `direction` 或 `sense`。

`zero_offset_deg` / `zero_offset_mm`（默认 0）：CAD 里该关节所处的读数（度或 mm）。手写读数落在限位外只警告 W101，不阻断；默认 0 不查。

`limit` 必填（revolute、prismatic；缺了报 E107）。转动写 `lower_deg`、`upper_deg`、`effort`、`velocity_deg_s`，滑动写 `lower_mm`、`upper_mm`、`effort`、`velocity_mm_s`。`effort` 和速度可省，缺省填占位值（力 100.0、转速 180 °/s、滑速 1000 mm/s）并报 W702。

`damping`（粘性阻尼）和 `friction`（静摩擦，均 ≥ 0，仅可动关节可写，`fixed` 写了报 E111）：按国际单位填（转动 N·m·s/rad 与 N·m，滑动 N·s/m 与 N），同时写入 URDF `<dynamics>` 与 MJCF 关节的 `damping` / `frictionloss`。

**电机型号** `motor`：给出最大力矩、最高转速、转子惯量；只用于 revolute 和 continuous，mimic 写在主动关节上。填内置（`Furdf/motors/`）或工作文件夹 `motors/<型号>.toml` 的型号名（同名时本地优先）。写了它可省掉 `limit` 里的 `effort` 和速度（手写了则手写优先）；continuous 关节只能靠它给力矩和转速。电压不同就是不同型号，别猜；新建条目数字必须有出处：

```toml
name = "my_servo_12v"     # 示意；等于文件名
status = "unverified"     # 对照厂家资料核实过才写 verified
effort = 2.5              # N·m，输出轴，短时最大（不是额定）
velocity_deg_s = 300      # 输出轴空载最高转速；1 rpm = 6 °/s
source = "资料名、页码或网址"
armature_kg_m2 = 0.02     # 可选：转子惯量 × 减速比²
armature_source = "……"    # 写了上一行就必填
```

`mimic`（让这个关节跟着另一个走）：`joint` 是主动关节名，`multiplier` 是倍数，转动写 `offset_deg`、滑动写 `offset_mm`。主动和从动都不能是 fixed。

```toml
[[joint]]
name = "finger_right_joint"
type = "prismatic"
parent = "palm_link"
child = "finger_right_link"
axis = "+X"
limit = { lower_mm = -40, upper_mm = 0, effort = 20, velocity_mm_s = 50 }
mimic = { joint = "finger_left_joint", multiplier = -1, offset_mm = 0 }
```

关节坐标系的朝向：默认和父 link 一致。`child_axes = "z_along_axis"` 让关节坐标系的 z 沿关节轴；也可以用 `axes`（给 `x`、`y`、`z` 里两到三根方向）和 `offset`（`xyz_mm`、`rpy_deg`，缺的按 0）自己定：

```toml
[[joint]]
name = "elbow_joint"
type = "revolute"
parent = "arm_link"
child = "forearm_link"
axis = { vector = [1, 0, 1] }
origin = { feature = "point", xyz_mm = [175, 0, 300] }
child_axes = "z_along_axis"
limit = { lower_deg = -180, upper_deg = 180, effort = 20, velocity_deg_s = 360 }

[[joint]]
name = "tool_mount_joint"
type = "fixed"
parent = "forearm_link"
child = "tool_link"
origin = { feature = "point", xyz_mm = [215, 0, 340] }
axes = { z = { vector = [1, 0, 1] }, x = { vector = [0, 1, 0] } }
offset = { xyz_mm = [0, 0, 5], rpy_deg = [0, 0, 90] }
```

## 7 [[sensor]]

每个传感器生成一个 link 和一个 fixed 关节。键：`name`、`parent`（必填）、`part`、`type`、`origin`、`axes`、`offset`、`extra_frames`、`fovy_deg`、`imu`。`type` 和（`origin` + `axes`）至少给一样；写了 `type` 时 `part` 必填（缺了报 E110）。

用库条目：只写型号和传感器零件，原点、朝向、附加坐标系都从条目里来，工具还会核对外壳尺寸（对不上报 E602）：

```toml
[[sensor]]
name = "lidar_link"
parent = "base_link"
type = "livox_mid360"
part = "LIDAR-X*"
```

自己写 `origin` + `axes`（库里没有这个型号时）：

```toml
[[sensor]]
name = "camera_link"
parent = "base_link"
part = "相机"
origin = { feature = "bbox_center", part = "相机" }
axes = { z = "front", x = "right" }
offset = { xyz_mm = [0, 0, 2.5] }
```

库条目里的 `origin` / `axes` 会被配置里写的同名项替换；`offset` 先用条目的、再用配置的。库条目带附加坐标系（`extra_frames`）时，每个生成 `<前缀>_<附加名>_link`（前缀是 `name` 去掉结尾 `_link`），写 `extra_frames = false` 可关掉。`fovy_deg`（相机垂直视场角，0 到 180 度不含端点）和 `imu`（布尔值，是否在 MJCF 生成三轴加速度计、陀螺仪和四元数传感器）：内置条目及其附加坐标系自带，自写传感器或覆盖条目默认值时可手填。

本地覆盖：工作文件夹 `sensors/` 下的同名条目覆盖内置条目，新名字则新增。关节名把 `name` 结尾的 `_link` 换成 `_joint`（否则加 `_joint`）。内置传感器见文末「传感器库」。

## 8 锚点、原点、方向

锚点是「零件上的一个几何特征」。用 `feature` 选类型，七种如下：

| `feature` | 要哪些键 | 例子 |
|---|---|---|
| `part_origin` | `part` | `{ feature = "part_origin", part = "法兰*" }` |
| `bbox_center` | `part`，可选 `bbox_face`、`bbox_about` | `{ feature = "bbox_center", part = "底板", bbox_face = "-z" }` |
| `cylinder` | `part`，可选 `radius_mm`、`pick`、`at` | `{ feature = "cylinder", part = "轴承*", radius_mm = 12.5 }` |
| `largest_cylinder` | `part`，可选 `radius_mm`、`at` | `{ feature = "largest_cylinder", part = "轴承*" }` |
| `plane` | `part`，可选 `facing` | `{ feature = "plane", part = "安装板", facing = "up" }` |
| `largest_plane` | `part`，可选 `facing` | `{ feature = "largest_plane", part = "安装板", facing = "up" }` |
| `point` | `xyz_mm`（或 `xyz_m`） | `{ feature = "point", xyz_mm = [0, 120.5, 300] }` |

锚点表里的键：

- `part`：零件模式；不写取上下文默认零件（传感器里即其 `part`）。
- `radius_mm`（或 `radius_m`）：圆柱按半径选，容差 ±0.05 mm。
- `pick`：只能取 `"largest"`，用于 `cylinder`，等价于 `largest_cylinder`。
- `at`：圆柱取点：`center`（中点）、`end_a`、`end_b`、`front`（离包围盒中心更远端；等距报 E302）。
- `bbox_face`：`+x`、`-x`、`+y`、`-y`、`+z`、`-z`，取包围盒这个面的中心，面按零件自身的轴。
- `bbox_about`：仅用于 `bbox_center`，取 `"largest_cylinder"`：按最大圆柱轴线对称量包围盒（轴须平行于零件自身轴），排除单侧凸出接插件；无圆柱报 E301，并列最大报 E302，不平行或在盒外报 E304。
- `facing`：平面法向要朝哪个方向（方向词），夹角 5° 内。
- `xyz_mm`：`point` 的坐标，设计坐标里的 mm。

锚点当方向用时，圆柱轴线不分正负，要再写 `direction`（方向词）或 `sense`（`outward` 从零件中心指向锚点，`inward` 相反），这两个只能写一个，都不写就用第 6 节的默认规则。`parts` 只在 `centroid` 的 `of` 里用，列多个零件。

原点 `origin` 有三种写法：锚点表（直接取锚点的点）；`on_axis_at`（写成 `{ on_axis_at = 锚点 }`，取关节轴线上离这个锚点最近的点）；`from` + `of`（写成 `{ from = "centroid", of = 锚点 }`，取多个零件上同一种锚点的平均）。

```toml
[[joint]]
name = "wheel_joint"
type = "continuous"
parent = "base_link"
child = "wheel_link"
axis = { feature = "largest_cylinder", part = "轮子:1", sense = "outward" }
origin = { on_axis_at = { feature = "bbox_center", part = "轮子:1" } }

[[joint]]
name = "wheel_pair_joint"
type = "continuous"
parent = "base_link"
child = "wheel_pair_link"
axis = "+Y"
origin = { from = "centroid", of = { feature = "bbox_center", parts = ["轮子:1", "轮子:2"] } }
```

方向有六种写法：方向词（`up`、`down`、`front`、`back`、`left`、`right` 按 `[robot]` 的 `front` / `up` 解释，`+X` 到 `-Z` 是设计坐标轴）、`vector`、锚点表、`toward`、`away_from`、`nearest_own_axis`。关节的 `axis` 只接受前三种（方向词、`vector`、锚点表）。

- `{ toward = { part = "镜头" } }`：从正在定的坐标系原点指向另一个零件；`away_from` 相反。不写 `feature` 就是 `bbox_center`。
- `{ nearest_own_axis = 方向, part = "…" }`：取零件自身的 ±x、±y、±z 里最接近给定方向的那根；`part` 可省。

```toml
[[sensor]]
name = "camera_link"
parent = "base_link"
part = "相机"
origin = { feature = "bbox_center", part = "相机" }
axes = { z = { toward = { part = "镜头" } }, x = { nearest_own_axis = "right" }, keep = "z" }
```

`axes` 表的 `keep`：给了两根或三根轴时，工具会把它们正交化，`keep` 指定保哪一根不动（其余的会调整，调整超过 1° 报 W301）。

`ground` 的 `lowest_of`（模式列表）和 `height_mm` 见第 4 节。

## 9 镜像零件

Fusion 镜像零件自身是左手系。方向词、`vector`、`point`、`bbox_center`、圆柱与平面锚点及 `toward` / `away_from` 均可照常用（用锚点时提示 I302，非错误）。仅两种报错：

- E303：`part_origin` 和 `nearest_own_axis` 依赖零件自身三轴，不能用于镜像零件；改用 `bbox_center`、圆柱/平面锚点、`point` / `vector` 或 `toward` / `away_from`。
- E603：传感器库条目落在镜像零件上。改成自己写 `origin` + `axes`，或把传感器的 `part` 指到未镜像的那一个。

## 10 标定文件

标定文件 `calib.toml` 放在工作文件夹里（或用 `calib` 指到别处）。每条 `[[frame]]` 改一个坐标系相对父 link 的位置，网格跟着一起刚性移动：

```toml
[[frame]]
frame = "lidar_link"                      # URDF 坐标系名
aliases = ["lidar_frame"]                 # 别名（可选）
relative_to = "base_link"                 # 默认是它在 URDF 里的父 link
xyz_m = [0.123, -0.004, 0.456]            # 或 xyz_mm
rpy_rad = [0.01, -0.78, 0.0]              # 或 rpy_deg
joint_positions = { shoulder_joint = 0.0 }   # relative_to 跨过活动关节时必填
source = "手工标定 2026-12-01"
```

`joint_positions` 转动填度、滑动填 mm。`frame` 必填，`xyz_mm` / `xyz_m` 与 `rpy_deg` / `rpy_rad` 各必填其一；`aliases` 为别名列表，`relative_to` 默认 URDF 父 link，`source` 仅记入报告。

不想手写时用 `calib-add`，它会核对名字再往文件末尾追加一条：

```
rerun.command calib-add --frame lidar_link --relative-to base_link --xyz-m 0.123 -0.004 0.456 --rpy-rad 0.01 -0.78 0 --joint shoulder_joint=0
```

## 11 常见报错怎么改

- E107 转动或滑动关节没写限位：给这个关节加 `limit = { lower_deg = …, upper_deg = … }`（滑动用 `lower_mm`、`upper_mm`）。
- E201 写的零件一个都没命中：看报错里列出的相近名字，从 `structure.txt` 里逐字照抄；`:N` 要写对。
- E202 单值字段命中了多个零件：报错里列了每一个候选的路径；改成 `名字:N` 或完整路径写法，指到具体那一个。
- E203 同一深度被两条规则认领：两条规则深度相同，把其中一条写得更具体（用路径写法），或删掉一条。
- E204 有零件没人认领：给它加一条规则，或在最后一个 link 的 `parts` 里加 `"*"` 兜底，或把 `unclaimed` 改成 `"nearest"`。
- E303 这种写法不能用在镜像零件上：见第 9 节：`part_origin` 和 `nearest_own_axis` 不能用在镜像零件上，换成 `bbox_center`、圆柱或平面锚点、`point`、`vector`。
- E305 关节需要轴线上的点或原点：给 `origin`（例如 `origin = { on_axis_at = … }`），或让子 link 带上零件。
- E706 找不到 Blender：装 Blender，再设环境变量 `FURDF_BLENDER` 指到它，或在 `[robot]` 里写 `blender`。
- E707 网格缓存缺失、不完整或精度不够：在 Fusion 里重新运行 Furdf，选「是（导出并构建）」。
- E605 电机条目文件格式不对；E606 没有这个电机型号；W602 电机条目还没核实过。

## 12 这个工具不做什么

Furdf 做外观、关节、质量和碰撞体：link 的划分、关节的轴和原点、传感器坐标系、视觉和碰撞网格、每个 link 的质量和惯量。它不推算摩擦、阻尼（已知数值可在 `[[joint]]` 手填 `damping`、`friction`），也不写任何仿真插件；需要时手工补进 URDF，或用附加 XML（`extra_xml`）贴进去——这一点和 fusion2urdf 一类会生成 Gazebo 插件的工具不同。

闭环机构（并联、连杆回路）：URDF 是一棵树，要自己断开回路里的一个关节；MuJoCo 里可在断开处写 `[[mujoco.connect]]` 闭合（见第 15 节）。

## 13 质量和惯量

每个有零件的 link 在 URDF 里带 `<inertial>`：质量、质心、惯量。每个实体的质量按下面三层取第一个有的，报告第 9 节「质量」写明每个 link 的质量各来自哪一层：

1. 配置里的 `[[mass]]` 规则；
2. 传感器库条目里的质量（`mass_g`，出处写在 `mass_source`），用在这个传感器 `part` 认领的实体上；
3. Fusion 里的材料。STEP 导入的零件多半是文档默认材料（常是钢），质量可能差很多，所以报告会按体积从大到小列出用默认材料的零件（W803）。

`[[mass]]` 的写法：

| 键 | 含义 |
|---|---|
| `parts` | 命中哪些零件，写法同 `[[link]]`；不能写 `"*"` |
| `mass_g` / `mass_kg` | 每个命中的零件的质量 |
| `density_g_cm3` / `density_kg_m3` | 密度；质量 = Fusion 量的体积 × 密度 |
| `source` | 数从哪来（称重、手册名、版本、页码），报告照抄；可选 |

质量和密度必须写且只能写一种（E110、E111）。同一深度被两条质量规则命中报 E206；`parts` 里哪一条一个零件都没命中，就对哪一条报 W201。

- 按每个命中的零件计：`mass_g = 55` 命中 6 个舵机就是每个 55 g、共 330 g。同条规则同时命中父零件和子零件时只算最外层。
- 嵌套时外层写的是整棵子树总重：里面另有规则或传感器库质量的零件先扣掉，剩余按其余实体的 Fusion 质量比例分（全为 0 时按包围盒体积比例分）；剩余为负或无实体可分报 E803。
- 密度规则没有总重：嵌套时只管没被里面规则管到的实体。
- `total_mass_kg` 只缩放第 3 层（Fusion 材料）部分使整机等于它；配不平报 E801，缩放系数记在 I802。
- 质量规则正好命中带质量的传感器零件时以配置为准，不算 E206。

形状：Fusion 质量 > 0 的实体按新质量等比缩放 Fusion 质心和惯量。面实体和零密度材料的 Fusion 质量为 0，无规则时不计质量（W802）；写了 `mass_g` 或对有体积零密度实体写密度时，按包围盒均匀方块估算惯量（I801）；真面实体（零体积）写密度仍为 0（W802）。

不写 `<inertial>` 的 link：纯坐标系、`base_footprint`、有零件但总质量为 0 的 link（W801）。fixed 连接的 link 不合并。惯量不正定或不满足三角不等式时照写并报 W805；按 Fusion 原值合成与整机总量不符报 W804。

```toml
[robot]
name = "arm"
front = "+X"
up = "+Z"
total_mass_kg = 1.05                    # 整机称重；只缩放没写规则的那部分

[base]
link = "base_link"

[[link]]
name = "base_link"
parts = ["*"]

[[mass]]
parts = ["STS3215*"]
mass_g = 55                             # 每个命中的舵机 55 g
source = "飞特 STS3215 规格书"

[[mass]]
parts = ["*_so101_*"]
density_g_cm3 = 1.24                    # 体积 × 这个密度
source = "PLA 实心"
```

不知道的质量不要猜：查不到就在配置里写 `# TODO: 某零件多重`，问用户。

和参考 URDF 逐个 link 比质量：`rerun.command compare 参考.urdf --mode inertia`，比质量、质心和三个主惯量（惯量矩阵的特征值，和坐标轴朝向无关）。

相关的码：E206 同深度两条质量规则；E801 整机总重配不平；E803 嵌套的外层总重对不上；W801 有零件的 link 质量为 0；W802 有实体质量为 0；W803 用了默认材料；W804 自查没通过；W805 惯量不合理；I801 形状按包围盒估算；I802 总重配平的缩放系数。

## 14 碰撞体和附加内容

`[robot]` 的 `collision`（默认 `true`）：整机碰撞总开关；写 `false` 则整机不写碰撞体与 `<gazebo>`（忽略 `[gazebo]`），也不做穿插检查。开启时，每个有网格的 `[[link]]` 按自身 `collision` 生成碰撞体：`true` / `"mesh"`（默认，URDF 用同份 DAE，MJCF 用 CoACD 凸块）、`false`（跳过该 link 的碰撞、穿插检查与凸分解），或基础几何体 `"cylinder"`（优先对齐轮轴或主圆柱轴并包裹截面）、`"box"`、`"capsule"`（MJCF 为原生胶囊体，URDF 拆为同位姿 1 圆柱 + 2 球帽；过短自动退化为球）、`"sphere"`。

穿插检查按 CAD 姿态（各关节取零位偏移）两两查碰撞体（网格或几何体）相交：关节直接相连（隔着无网格纯坐标系也算，兄弟不算）提示 I803；不相邻警告 W806，见报告第 10 节。

`[gazebo]` 只写给了的键：`mu1`、`mu2`（摩擦系数，≥ 0）、`self_collide`（布尔值，写成 `selfCollide`），值不对报 E111。它给每个带碰撞体的 link 写 `<gazebo reference="…">`；个别 link 要不同值时别用 `[gazebo]`，改写在 `extra_xml` 里（否则同一 link 会出现两个块）。

`extra_xml`：相对配置目录的 XML 文件路径，原样贴在 URDF `</robot>` 前（不含首尾空行，不进 MJCF，结构比对也不看它）。读不了报 E702；解析失败、含 `<?xml …?>` 声明或外层包了 `<robot>` 报 E802。

```toml
[robot]
name = "demo"
front = "+X"
up = "+Z"
collision = true
extra_xml = "extra.xml"

[base]
link = "base_link"

[gazebo]
mu1 = 0.8
mu2 = 0.8
self_collide = false
```

```xml
<!-- extra.xml：按需贴进 URDF 的内容；这里没有 [gazebo] 已经写过的 link -->
<gazebo>
  <static>false</static>
</gazebo>
```

## 15 MuJoCo 输出

每次构建默认同时输出 MuJoCo 模型：`<name>.xml`（机器人 MJCF）、`scene.xml`（引用机器人并加地面、光源、视角；每次重写，要加物体请另建文件 include 它）和 `meshes/<link>.stl`（超过 20 万面的 link 写 `.obj`）。MJCF 开头带 `<option integrator="implicitfast" cone="elliptic" impratio="10"/>`（防位置执行器初态振荡与夹持滑脱）；固定底座时自动用 `<contact><exclude>` 跳过底座焊接组与首层活动子焊接组的互碰；构建时自动与 URDF 核对结构（不符报 E901）。

`[mujoco]` 表可省略，需改底座、执行器、碰撞或关闭输出时才写：

| 键 | 含义 | 默认 | 例子 |
|---|---|---|---|
| `enabled` | 是否输出 MuJoCo 文件并做凸分解、加载检查；`false` 时只清理上次 Furdf 生成的 MuJoCo 文件 | true | `enabled = false` |
| `base` | 底座：`"auto"`（开了 `footprint` 用 `"free"`，否则 `"fixed"`）、`"fixed"`、`"free"` | `"auto"` | `base = "fixed"` |
| `actuators` | `"auto"` 给可动关节配执行器；`"none"` 不配 | `"auto"` | `actuators = "none"` |
| `response_hz` | 目标响应频率 Hz（> 0）；刚度不低于撑住自重 | 5.0 | `response_hz = 8.0` |
| `coacd_threshold` | 凸分解凹陷阈值，0.01 到 1（越小块越多；单个 `[[link]]` 可写同名键覆盖） | 0.05 | `coacd_threshold = 0.03` |
| `exclude_contacts` | 额外跳过碰撞的 link 对列表（不能写 `base_footprint` 或自身） | `[]` | `exclude_contacts = [["a", "b"]]` |

根 body 即 URDF 根 link（有 footprint 时为空 body `base_footprint`），世界系与根 link 在 CAD 姿态下重合；`scene.xml` 地面按 `ground` 高度放（`"none"` 时取 CAD 姿态全体网格最低点）。

**执行器**：revolute / prismatic 配位置执行器，continuous 配速度执行器，fixed 与 mimic 从动关节不配。按该关节所带负载上界（含 mimic 从动部分）计算：转动惯量 I（含 `motor` 转子惯量；滑动用质量 m），自重力矩 G（滑动用重力），ω = 2π × `response_hz`。位置刚度取 `kp = I·ω²` 与撑住自重（压偏 ≤ 1° 或 1 mm；足式扛机身需手写 `kp`）较大者，阻尼 `kv = 2·sqrt(kp·I)`；速度执行器 `kv = I·ω`。带 mimic 从动或转子惯量的关节写 `armature`；I < 1e-6 kg·m² 或 m < 0.001 kg 时取下限并报 W904。`ctrlrange` 取关节限位（continuous 带 `motor` 时取 ±最高转速）；写了 `effort` 或 `motor` 写 `forcerange = ±最大力矩`（占位 effort 不算）。

逐关节覆盖写 `[[mujoco.actuator]]`（必填 `joint`，且 `kp` > 0 与 `kv` ≥ 0 二选一，否则 E111；类型不匹配、指到 fixed / mimic 从动或未知关节报 E903）。

**闭环连接** `[[mujoco.connect]]`：用于并联或四杆等闭环机构（在 URDF 树断开处闭合）。必填 `body1`、`body2`（两个不同 link 名，不能写 `base_footprint`，不存在报 E404）和 `anchor`（锚点表，写法见第 8 节，定球铰点）。MJCF 在 `<equality>` 写 `<connect>`，并自动把两端加入 `<contact><exclude>`。MuJoCo 在零位（全零读数 `qpos0`）锁定该约束，闭环回路上的关节不能用零位偏移或标定偏离 CAD 姿态（错开 > 0.01 mm 报 E111）。

**预设姿态** `[[pose]]`：顶层表数组，写入 MJCF `<keyframe>`。键：`name`（必填）、`default`（默认 `false`；最多一个设 `true`，排在 keyframe 0）、`joints`（`{ 关节名 = 目标值 }` 非空表，转动填度、滑动填 mm，未列出的按 0；禁写未知、fixed、mimic 从动或超限关节，否则 E111；mimic 从动值自动推算，自由底座自动调整根 Z 使最低点贴地，位置执行器同步写入 `ctrl`）。

```toml
[mujoco]
enabled = true
base = "auto"
actuators = "auto"
response_hz = 5.0
exclude_contacts = [["upper_arm", "wrist"]]

[[mujoco.actuator]]
joint = "shoulder_pan"
kp = 12.0

[[mujoco.connect]]
body1 = "coupler"
body2 = "rocker"
anchor = { feature = "cylinder", part = "销轴:1" }

[[pose]]
name = "crouch"
default = true
joints = { shoulder_pan = 0, elbow = -45 }
```

其余对应关系：

- link 嵌套为 `<body>`；revolute / continuous 写 hinge，prismatic 写 slide，fixed 直接焊在父 body 上；`mimic` 写成 `<equality>` 关节约束；关节的 `damping` / `friction` 写成 `damping` / `frictionloss`。
- `<inertial>` 与 URDF 一致；可动分支上质量为 0 的焊接组自动补 0.001 kg 并报 W902。
- 整机或该 link `collision = false` 时，geom 只显示不碰撞（`contype="0" conaffinity="0"`），不做凸分解；开启碰撞的 link 由 `group="2"` 显示网格加 `group="3"` 碰撞体（网格碰撞为 CoACD 凸块，几何体碰撞为原生 `cylinder` / `box` / `capsule` / `sphere`）组成。
- 传感器、纯坐标系、相机及 IMU link 均生成 `<site name="<link>_site">`。带 `fovy_deg`（或名字、类型含 `camera` 且非 IMU）的 link 生成 `<camera name="<link>_cam">`（按光学系 +Z 前、+X 右、+Y 下，带 `fovy_deg` 时写 `fovy`）；`imu = true` 的 link（含内置雷达与带 IMU 相机的 `imu` 附加坐标系）在 `<sensor>` 下生成 `<accelerometer>`、`<gyro>`、`<framequat>`（`<前缀>_accel` / `_gyro` / `_quat`）。

**凸分解和检查**：网格碰撞（`collision = true` / `"mesh"`）用 CoACD（PyPI 包 `coacd`）拆成凸块；全机碰撞均为几何体或关闭碰撞时无需安装 `coacd`。需凸分解但未安装报 E904（URDF 与报告照常输出，不装可改用几何体碰撞、设 `[mujoco] enabled = false` 或 `[robot] collision = false`；Intel Mac 无预编译包）。胖度 = 凸块体积和 ÷ 网格体积，> 2.0 报 W901；单 link 分解失败报 E905。装了 `mujoco` 时构建末尾自动编译 `scene.xml`，并从 CAD 姿态、加载状态及 `default = true` 的默认姿态（keyframe 0）各试跑 2 秒仿真（E901、E902、W903；未装提示 I901）。MuJoCo 开启时 link 禁叫 `world`、机器人禁叫 `scene`（E105）。

# 配置写法一览

## 锚点（anchor）

### `part_origin`

零件的 CAD 原点和它自身的三根轴。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `part` | pattern | 否 |  | 哪个零件；传感器里可以不写，默认是传感器的 part |

镜像零件上：不可用

示例：`origin = { feature = "part_origin", part = "法兰*" }`

### `bbox_center`

零件（含子树）全部实体在零件自身坐标里的包围盒中心。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `part` | pattern | 否 |  | 哪个零件；传感器里可以不写，默认是传感器的 part |
| `bbox_face` | str | 否 |  | +x -x +y -y +z -z：取包围盒这个面的中心，面按零件自身的轴 |
| `bbox_about` | str | 否 |  | largest_cylinder：包围盒按最大圆柱的轴线对称量（沿轴方向不变，另两根轴取轴线到两侧较近的一边），用来排除只伸向一侧的接插件 |

镜像零件上：可用

示例：`origin = { feature = "bbox_center", part = "底板" }`

### `cylinder`

零件上的一个圆柱面（同轴同半径的先合并）：给出轴线方向和轴线上的一点。条件筛完必须只剩一个。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `part` | pattern | 否 |  | 哪个零件；传感器里可以不写，默认是传感器的 part |
| `radius_mm` / `radius_m` | float | 否 |  | 只留半径在 ±0.05 mm 内的 |
| `pick` | str | 否 |  | largest：取半径最大的 |
| `at` | str | 否 | center | center / end_a / end_b / front |

镜像零件上：可用

示例：`axis = { feature = "cylinder", part = "轴承*", radius_mm = 12.5, direction = "up" }`

### `largest_cylinder`

符合条件的圆柱面里半径最大的那个；并列最大（半径差不到 0.01 mm）算歧义。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `part` | pattern | 否 |  | 哪个零件；传感器里可以不写，默认是传感器的 part |
| `radius_mm` / `radius_m` | float | 否 |  | 只留半径在 ±0.05 mm 内的 |
| `pick` | str | 否 |  | largest：取半径最大的 |
| `at` | str | 否 | center | center / end_a / end_b / front |

镜像零件上：可用

示例：`axis = { feature = "largest_cylinder", part = "轴承*" }`

### `plane`

零件上的一个平面：给出面心和朝外的法向。条件筛完必须只剩一个。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `part` | pattern | 否 |  | 哪个零件；传感器里可以不写，默认是传感器的 part |
| `facing` | str | 否 |  | 只留法向和这个方向夹角在 5° 内的面：up / front / +X 等 |

镜像零件上：可用

示例：`origin = { feature = "plane", part = "安装板", facing = "up" }`

### `largest_plane`

符合条件的平面里面积最大的那个；并列最大算歧义。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `part` | pattern | 否 |  | 哪个零件；传感器里可以不写，默认是传感器的 part |
| `facing` | str | 否 |  | 只留法向和这个方向夹角在 5° 内的面：up / front / +X 等 |

镜像零件上：可用

示例：`z = { feature = "largest_plane", part = "安装板", facing = "up" }`

### `point`

直接给设计坐标里的一个点。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `xyz_mm` / `xyz_m` | vec3 | 是 |  | 设计坐标里的一个点 |

镜像零件上：可用

示例：`origin = { feature = "point", xyz_mm = [0, 120.5, 300] }`

## 原点写法（origin）

### `anchor`

直接用一个锚点的点。

镜像零件上：可用

示例：`origin = { feature = "bbox_center", part = "底板" }`

### `on_axis_at`

关节轴线上离这个锚点最近的点。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `on_axis_at` | table | 是 |  | 一个锚点 |

镜像零件上：可用

示例：`origin = { on_axis_at = { feature = "part_origin", part = "轴承*" } }`

### `centroid`

多个零件上同一种锚点的平均。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `from` | str | 是 |  |  |
| `of` | table | 是 |  | 一个锚点；用 parts 列多个零件 |

镜像零件上：可用

示例：`origin = { from = "centroid", of = { feature = "bbox_center", parts = ["轮*"] } }`

## 轴向写法（direction）

### `design_axis`

一个词：up / down / front / back / left / right 按 [robot] 的 front、up 解释；+X -X +Y -Y +Z -Z 是设计坐标轴。

镜像零件上：可用

示例：`z = "up"`

### `vector`

直接给设计坐标里的方向。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `vector` | vec3 | 是 |  | 设计坐标里的方向，自动归一化 |

镜像零件上：可用

示例：`axis = { vector = [0, 0.5, 0.866] }`

### `anchor_axis`

锚点的轴：圆柱轴线、平面法向、包围盒某个面的法向。圆柱轴线不分正负，当坐标轴用时必须写 sense 或 direction。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `sense` | str | 否 |  | outward：从零件包围盒中心指向锚点那一侧；inward 相反 |
| `direction` | any | 否 |  | 和这个方向同侧为正 |

镜像零件上：可用

示例：`x = { feature = "largest_cylinder", sense = "outward" }`

### `toward`

从正在定的坐标系原点指向另一个零件。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `toward` | table | 是 |  | 一个锚点；不写 feature 就是 bbox_center |

镜像零件上：可用

示例：`x = { toward = { part = "镜头" } }`

### `away_from`

从正在定的坐标系原点背离另一个零件。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `away_from` | table | 是 |  | 一个锚点；不写 feature 就是 bbox_center |

镜像零件上：可用

示例：`x = { away_from = { part = "接插件" } }`

### `nearest_own_axis`

零件自身的 ±x ±y ±z 里最接近给定方向的那根。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `nearest_own_axis` | any | 是 |  | 一个方向写法 |
| `part` | pattern | 否 |  |  |

镜像零件上：不可用

示例：`z = { nearest_own_axis = "up" }`

## 关节类型（joint_type）

### `fixed`

固定连接。

镜像零件上：可用

示例：`type = "fixed"`

### `revolute`

有限位的转动关节：需要一条轴线，限位必填（度）。

镜像零件上：可用

示例：`limit = { lower_deg = -90, upper_deg = 90, effort = 20, velocity_deg_s = 180 }`

### `continuous`

不限圈数的转动关节（轮子、云台）：需要一条轴线，没有限位。

镜像零件上：可用

示例：`type = "continuous"`

### `prismatic`

滑动关节：只需要方向，限位必填（mm）。

镜像零件上：可用

示例：`limit = { lower_mm = 0, upper_mm = 40, effort = 50, velocity_mm_s = 200 }`

## 地面取法（ground）

### `lowest_point`

全机最低点（构建时从网格量）。

镜像零件上：可用

示例：`ground = "lowest_point"`

### `lowest_of`

指定零件的最低点。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `lowest_of` | patterns | 是 |  | 只看这些零件的最低点 |

镜像零件上：可用

示例：`ground = { lowest_of = ["轮*"] }`

### `height`

直接给地面高度。

| 键 | 类型 | 必填 | 默认 | 说明 |
|---|---|---|---|---|
| `height_mm` / `height_m` | float | 是 |  | 地面在 up 方向上的高度（设计坐标原点为 0） |

镜像零件上：可用

示例：`ground = { height_mm = -16.9 }`

### `none`

不着地：没有地面，也不能开 footprint。

镜像零件上：可用

示例：`ground = "none"`

## 传感器库

`[[sensor]]` 的 `type` 可以写（本地 `sensors/` 里的条目也算；写了 `type` 必填 `part`）：`livox_avia`、`livox_mid360`、`livox_mid360s`、`orbbec_gemini_335`、`orbbec_gemini_335l`、`realsense_d405`、`realsense_d435`、`realsense_d435i`、`zed_2i`

## 电机库

`[[joint]]` 的 `motor` 可以写：`dm_j10010l_48v`、`dm_j4310_24v`、`dm_j4340_24v`、`dm_j6006_24v`、`dm_j8009p_24v`、`go_m8010_6`、`robstride_01`、`robstride_02`、`robstride_03`、`robstride_04`、`sts3215_12v`、`sts3215_7v4`、`sts3250_12v`、`xiaomi_cybergear_24v`、`xl330_m077_5v`、`xl330_m288_5v`、`xl430_w250_11v1`、`xl430_w250_12v`、`xm430_w350_12v`、`xm540_w270_12v`

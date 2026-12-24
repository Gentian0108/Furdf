<!-- 本文件由 tools/gen_docs.py 生成，不要手改。要改内容：改 Furdf/spec/guide.md、核心层里各写法的说明或 Furdf/sensors/、Furdf/motors/ 的条目，再运行 python3 tools/gen_docs.py -->

# Furdf 配置格式说明

这份说明是写给「要填配置的人」和「帮人填配置的 AI」看的。配置是一个 TOML 文件，所有长度写 mm、角度写度，单位写在键名里。

## 1 这是什么

Furdf 读 Fusion 360 设计导出的「结构清单」（每个零件的名字、尺寸、位置、圆柱面和平面），再读你写的配置，生成 URDF（机器人描述文件）、网格和一份报告。配置只回答三件事：哪些零件归哪个 link（连杆）、link 之间用什么关节连、传感器装在哪。下面是一份最小可用的完整配置：一个底座 link，不带任何关节。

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
  rerun.command  rerun.bat                                          重跑入口
  cache/                结构清单、网格缓存、构建中间文件
<输出目录>/             `output` 相对配置文件所在的文件夹；默认 "."，就是配置文件所在的文件夹（配置放在工作文件夹里时，成品和工作文件夹放在一起）
  <robot>.urdf  meshes/<link>.dae  <robot>_preview.blend  report.md  report.json  renders/*.png
```

找配置的顺序：命令行 `--config` → `cache/rerun.json` 里记的 → 工作文件夹里唯一一个含 `[robot]` 表的 `.toml`（`calib.toml` 和 `config_template.toml` 不算）。零个或多个都报 E702。

改完配置后重跑，有四种用法（Windows 用 `rerun.bat`，Mac 用 `rerun.command`，命令后面接子命令）：

- 什么都不加：`rerun.command`，整个流程重跑（没变的步骤会跳过）。
- `check`：`rerun.command check`，只做解析，打印全部问题，不写成品。
- `compare`：`rerun.command compare 参考.urdf`，拿本次的 URDF 和参考 URDF 比，默认比各 link 的坐标系，`--mode axes` 比关节轴线。
- `calib-add`：`rerun.command calib-add --frame 名字 --xyz-mm 1 2 3 --rpy-deg 0 0 0`，往标定文件末尾追加一条。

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

`front` / `up` 的六个取值：`"+X"`、`"-X"`、`"+Y"`、`"-Y"`、`"+Z"`、`"-Z"`，都是设计坐标轴。base 的三轴：x = front，z = up，y = z × x。

`unclaimed` 两种：`"error"`（有零件没人认领就只报一条 E204，列出全部没人认领的路径）和 `"nearest"`（归到距离最近的、已被认领的零件所在的 link，距离 ≤ 50 mm 才归并，超过报 E205）。

`mesh_uri` 三种：`"relative"`（`meshes/<link>.dae`，相对 URDF 所在目录）、`"file"`（写成输出文件夹里 `meshes/<link>.dae` 的绝对 `file://` 路径）、自定义前缀（任何其他字符串，写成 `<前缀>/<link>.dae`）。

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

每个 `[[link]]` 有 `name`（必填）、`parts`（认领哪些零件的模式列表）、`color`（`[r, g, b]`，每个数 0 到 1）。零件匹配的模式有三种对象：

- `name`：匹配组件名（实例名去掉结尾的 `:N`），例如 `"大臂"`。
- `instance`：匹配实例名（带 `:N`），例如 `"轴承座:2"`。
- `path`：匹配完整路径，例如 `"底座+大臂+轴承座"`。

字符串写法怎么判定：含 `+` 或 `/` 的，按这两个符号切成段，当 `path`；否则结尾是 `:数字`、`:*` 或 `:?` 的，当 `instance`；其余当 `name`。

显式写法：`{ name = "…" }`、`{ instance = "…" }`、`{ path = ["…", "…"] }`，三种都可以再加 `body = "实体名"`，只认领零件里的某一个实体。字符串写法后面要加 `body` 时，也写成内联表。

规范化：匹配前，模式和名字都先去掉不可见的控制字符，再做 NFKC（把全角半角等写法统一），再去掉首尾空白。区分大小写。通配符只有两个：`*`（任意多个字符）和 `?`（一个字符）。

路径写法的规则：从顶层实例起逐段写全，段数必须和实例路径的段数相等；`*` 只占一段（不能只写末尾几段）；中间不关心的层用 `*` 占位。某一段带 `:N` 就匹配实例名，否则匹配组件名。下面是一个三层装配：顶层「底座」、中间层「大臂」、最里层「轴承座」，三种写法都指到最里层那个轴承座。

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

`[[link]]` 可以不写 `parts`，这就是一个纯坐标系：不带零件，只当坐标系用（例如机械臂的工具坐标系、相机的光学坐标系），用一个 `fixed` 关节接到父 link 上。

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

通用的键：`name`、`type`、`parent`、`child`（都必填）、`axis`、`origin`、`zero_offset_deg` / `zero_offset_mm`、`limit`、`mimic`、`child_axes`、`axes`、`offset`、`motor`。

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

原点 `origin` 的默认值：转动和 continuous 取关节轴线上离「子 link 认领零件的包围盒中心」最近的点；滑动取子 link 认领零件的包围盒中心；fixed 取父 link 的原点。子 link 不带零件又不是 fixed 且没写 `origin`，报 E305；转动的轴只有方向（没有线上一点）又没写 `origin`，也报 E305。写了 `origin` 的转动关节，原点离轴线太远会被投影到轴线上，报 W302。

候选关节轴行尾的「同轴：…」只说明这些零件可能一起转，不等于连在一起。

正方向的默认规则：轴是锚点写法、又没写 `direction` 或 `sense` 时，让轴和父 link 的 +z 点积为正（接近 0 时依次看 +x、+y），并提示 I303。想要确定的正方向，就写 `direction` 或 `sense`。

`zero_offset_deg` / `zero_offset_mm`（默认 0）：CAD 里这个关节画在什么读数的位置；转动用度，滑动用 mm。写了读数、读数又落在这个关节的限位之外时，`check` 和 `build` 只警告（W101），不拦；读数本来有测量误差、略超一点的可以保留。没写读数（默认 0）不查。

`limit` 必填（revolute、prismatic；缺了报 E107）。转动写 `lower_deg`、`upper_deg`、`effort`、`velocity_deg_s`，滑动写 `lower_mm`、`upper_mm`、`effort`、`velocity_mm_s`。`effort`（最大力）和速度不知道时可以不写，工具用占位值并提示 W702：最大力 100.0，转动速度 180 度/秒，滑动速度 1000 mm/秒。

**电机型号** `motor`：给出最大力矩、最高转速、转子惯量；只用于 revolute 和 continuous，mimic 从动关节写在主动关节上。写电机库里的名字（内置的在 `Furdf/motors/`，自己的放工作文件夹 `motors/<型号>.toml`，同名时用自己的）。写了它，`limit` 里就不用写 `effort` 和 `velocity`；写了的优先。continuous 关节没有 `limit`，最大力矩和转速只能靠它。电压不同就是不同型号，别猜。库里没有就新建条目，数字必须有出处：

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

每个传感器生成一个 link 和一个 fixed 关节。键：`name`、`parent`（必填）、`part`、`type`、`origin`、`axes`、`offset`、`extra_frames`。`type` 和（`origin` + `axes`）至少给一样；写了 `type` 时 `part` 必填（缺了报 E110）。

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

库条目里的 `origin` / `axes` 会被配置里写的同名项替换；`offset` 先用条目的、再用配置的。库条目带附加坐标系（`extra_frames`）时，每个生成 `<前缀>_<附加名>_link`，前缀是 `name` 去掉结尾的 `_link`；写 `extra_frames = false` 可以关掉，默认开。

本地覆盖：在工作文件夹的 `sensors/` 里放同名的条目文件，就会盖掉内置的同名条目；放新名字的就是新增。

关节名怎么来：`name` 以 `_link` 结尾就把结尾换成 `_joint`，否则直接加 `_joint`。例如 `lidar_link` 的关节叫 `lidar_joint`。

内置传感器条目有哪些，见文末「传感器库」一节（生成这份文件时现拼的）。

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

- `part`：模式（字符串或带 `body` 的显式表）。不写就用上下文给的默认零件（传感器里就是传感器的 `part`）。
- `radius_mm`（或 `radius_m`）：圆柱按半径选，容差 ±0.05 mm。
- `pick`：只能取 `"largest"`，用于 `cylinder`，等价于 `largest_cylinder`。
- `at`：圆柱取哪一点，四个取值：`center`（两端中点）、`end_a`、`end_b`、`front`（离零件包围盒中心更远的那一端；两端一样远报 E302）。
- `bbox_face`：`+x`、`-x`、`+y`、`-y`、`+z`、`-z`，取包围盒这个面的中心，面按零件自身的轴。
- `bbox_about`：只用于 `bbox_center`，只能取 `"largest_cylinder"`：包围盒按最大圆柱的轴线对称量（圆柱轴线要和零件自身某根轴平行），用来排除只伸向一侧的接插件。没有圆柱报 E301，并列最大报 E302，轴线不平行或在盒外报 E304。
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

Fusion 里镜像出来的零件，坐标系是左手系，下面这几种写法在镜像零件上能照常用：方向词、`vector`、`point`、`bbox_center`、圆柱类和平面类锚点（`toward` / `away_from` 也行）。用锚点时会提示 I302，只是告诉你这里是镜像零件，不是错误。

两种会报错：

- E303：这种写法不能用在镜像零件上，只有 `part_origin` 和 `nearest_own_axis`（它们依赖零件自身的三根轴，镜像后是左手系）。改用 `bbox_center`、圆柱或平面锚点，或 `point` / `vector`、`toward` / `away_from`。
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

`joint_positions` 的单位：转动关节填度，滑动关节填 mm。`frame` 必填，`xyz_mm` 或 `xyz_m`、`rpy_deg` 或 `rpy_rad` 各必须给一种。`aliases` 是别名列表（标定工具习惯用的坐标系名）；`relative_to` 不写就是它在 URDF 里的父 link；`source` 记录这个值是怎么来的，只用于报告。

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

Furdf 做外观、关节、质量和碰撞体：link 的划分、关节的轴和原点、传感器坐标系、视觉和碰撞网格、每个 link 的质量和惯量。它不推算摩擦、阻尼，也不写任何仿真插件；需要时手工补进 URDF，或用附加 XML（`extra_xml`）贴进去——这一点和 fusion2urdf 一类会生成 Gazebo 插件的工具不同。

闭环机构（并联、连杆回路）不能直接表达：URDF 是一棵树，要自己断开回路里的一个关节，并在配置注释里写明断在哪。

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

- 按每个命中的零件计：`mass_g = 55` 命中 6 个舵机，就是每个 55 g、共 330 g。同一条规则同时命中一个零件和它里面的子零件时，只算最外层。
- 嵌套时外层写的是总重：它是整棵子树的总质量，里面另有规则或传感器库质量的零件先各自算好，剩下的分给其余实体。例：整个云台写 1500 g，里面的 Mid-360 是 265 g，则雷达 265 g，其余零件分 1235 g，云台合计 1500 g。外层剩下的质量按其余实体的 Fusion 质量比例分（它们的 Fusion 质量都是 0 时按包围盒体积比例分）。剩下的是负数，或有剩余却没有实体可分，报 E803。
- 密度规则没有总重：嵌套时只管没被里面规则管到的实体。
- `total_mass_kg` 只缩放第 3 层（Fusion 材料）的部分，让整机等于它；配不平报 E801，缩放系数记在 I802。
- 配置里的规则正好命中带质量的传感器零件时，以配置为准，不算 E206。

形状：Fusion 质量大于 0 的实体用 Fusion 的质心和惯量，按新质量等比缩放（相当于内部密度均匀）。面实体和密度为 0 的材料，Fusion 给的质量是 0，没写规则时不计质量，列进 W802。写了质量规则（`mass_g`）或密度规则落在有体积的零密度实体上时，形状按填满包围盒的均匀方块估算（I801）；密度规则落在真正的面实体（没有体积）上，质量仍是 0，仍列进 W802。

不写 `<inertial>` 的 link：纯坐标系（没有零件）、`base_footprint`，以及有零件但质量合计为 0 的 link（W801）。fixed 关节连着的 link 不合并。惯量不合理（不正定、不满足三角不等式）时 `<inertial>` 照写，给 W805。工具还会把所有实体按 Fusion 原值合成一遍，和 Fusion 的整机总量比，对不上给 W804。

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

`[robot]` 的 `collision`（默认 `true`）：每个有网格的 link 写 `<collision>`，用和显示相同的 DAE 网格。写 `false` 就不写碰撞体，也不做穿插检查，同时不写 `<gazebo>` 块（`[gazebo]` 表这时被忽略）；附加 XML 照旧贴进去。

穿插检查在构建时按 CAD 姿态（各关节取零位偏移）两两查 link 的三角面是否相交，只查面和面相交，不设容差。有关节直接相连的一对给 I803（中间隔着只有坐标系、没有网格的 link 也算直接相连；兄弟 link 不算）（提示，多半是装配本来就贴着）；不相邻的一对给 W806（警告，多半是认领错了或模型有干涉）。结果在报告第 10 节「碰撞」。

`[gazebo]` 只写给了的键：`mu1`、`mu2`（摩擦系数，不小于 0）、`self_collide`（true 或 false，写成 `selfCollide`）；值不对报 E111。它给每个带碰撞体的 link 各写一个 `<gazebo reference="…">` 块；附加 XML 里再写同一个 link 的 `<gazebo reference="X">`，会紧挨着贴在后面，URDF 里就有两个 X 的块。某个 link 要不同的值时，别用 `[gazebo]`，把每个 link 的值都写在附加 XML 里。

`extra_xml`：一个文件的路径，相对配置所在的文件夹。里面写一段或几段 XML 元素，可以有注释，不能带开头的 `<?xml …?>` 声明。Furdf 只检查能解析，内容不管，原样贴在 `</robot>` 前（头尾的空行不贴）。文件读不了给 E702；解析不了、带 `<?xml …?>` 声明、或整个包在一层 `<robot>` 里（只放 `<robot>` 里面的元素）都给 E802。`<link>`、`<joint>` 可以写。附加 XML 只进 URDF，不会进 MuJoCo 的文件（`<name>.xml`、`scene.xml`），构建时 MJCF 和 URDF 的结构比对也不看它。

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

每次构建，除了 URDF，还会在输出文件夹里多写 MuJoCo（物理仿真器）的模型：`<name>.xml`（MJCF，只描述机器人）、`scene.xml`（引用上面那份，再加地面、光源和默认视角）和 `meshes/<link>.stl`（每个有网格的 link 一份，内容和同名 DAE 的三角形完全相同；三角形超过 20 万个的 link 写成 `meshes/<link>.obj`，因为 MuJoCo 读 STL 有每个文件 20 万个面的上限，OBJ 没有）。`scene.xml` 每次构建都重写，开头第一行注释就是这么说的；想加东西，另建一个文件 include 它。MJCF 就是同一次构建的 URDF 换一种写法：固定底座时，直接挂在底座（或焊在底座上的 link）上的那几节，MJCF 里用 `<contact><exclude>` 让它们不和底座互碰，因为 MuJoCo 只对不挂在世界上的父子 body 自动这样做；MJCF 开头写 `<option integrator="implicitfast" cone="elliptic" impratio="10"/>`（前一项：默认的 Euler 积分会让位置执行器从加载状态——关节全 0、控制量 0——起振荡；后两项：默认的摩擦算法会让夹住的东西慢慢滑出去）；每个 body 的坐标系等于同名 link 的坐标系，构建时会自动把两边的结构比一遍（对不上报 E901）。

`[mujoco]` 表可以整个不写，默认就是开着、按下面的规则配。只有想改底座、执行器，或者关掉这项输出时才写：

| 键 | 含义 | 默认 | 例子 |
|---|---|---|---|
| `enabled` | 是否输出 MuJoCo 文件并做凸分解、加载检查；写 `false` 时只删 Furdf 上次自己写出的 MuJoCo 文件（你放的同名文件不动），报告第 11 节只写「已关闭」 | true | `enabled = false` |
| `base` | 底座：`"auto"`、`"fixed"`（根 body 固定在世界里）、`"free"`（根 body 带自由关节，会受重力落下） | `"auto"` | `base = "fixed"` |
| `actuators` | `"auto"` 按下面的规则给能动的关节配执行器；`"none"` 一个都不配 | `"auto"` | `actuators = "none"` |
| `response_hz` | 想让关节多快跟上目标，Hz，要大于 0；刚度最低是撑住自重（来源「按重力算」的要调得够大才有变化） | 5.0 | `response_hz = 8.0` |
| `coacd_threshold` | 碰撞体凸分解允许的凹陷程度，0.01 到 1；越小分得越细、块越多 | 0.05 | `coacd_threshold = 0.03` |

`base = "auto"` 时，`[base]` 里写了 `footprint = true`（带轮底盘）就当自由底座，否则固定（机械臂）。根 body 就是 URDF 的根 link：有 footprint 时是 footprint（保留成不带 geom 的空 body），否则是 base link。MJCF 的世界坐标系和 URDF 根 link 在 CAD 姿态下的坐标系重合；`scene.xml` 里的地面放在算出来的地面高度，`ground = "none"` 时放在 CAD 姿态下全部网格的最低点，报告里会注明。

**执行器**：revolute 和 prismatic 配位置执行器（给目标位置），continuous 配速度执行器（给目标转速）；fixed 和 mimic 的从动关节不配（mimic 用等式约束跟着主动关节走）。默认参数按这个关节带动的东西在最不利姿态下算（含 mimic 从动关节）：I = 绕轴转动惯量（含 `motor` 给的转子惯量；滑动关节用质量 m），G = 自重力矩（滑动关节是重力），都取上界；ω = 2π × `response_hz`。刚度取两个里大的那个：跟得上（`kp = I·ω²`）和撑得住（关节带动的零件的自重压偏不超过 1° 或 1 mm；腿还要扛机身，要写 `kp`）；阻尼 `kv = 2·sqrt(kp·I)`；目标一下跳很远、或几个关节一起大动时会冲过头，要平顺就让目标慢慢变；`response_hz` 调小不会比撑得住更软，想更软就写 `kp`。速度执行器 `kv = I·ω`，不算重力（偏心的会慢慢转）。带 mimic 从动的关节补 `armature`（和从动部分的惯量一样大），免得仿真发散；转子惯量也写进关节的 `armature`。I 低于 1e-6 kg·m² 或 m 低于 0.001 kg 时用下限并报 W904。控制量范围 `ctrlrange` 是关节限位，continuous 写了 `motor` 时是 ±最高转速；写了 `effort` 或 `motor` 都会写 `forcerange = ±最大力矩`，都没写就不限（URDF 里那个占位的 effort 不算写了）。

要逐个关节改，写 `[[mujoco.actuator]]`：

| 键 | 含义 | 默认 | 例子 |
|---|---|---|---|
| `joint` | 关节名；必填 | 无 | `joint = "shoulder_pan"` |
| `kp` | 位置执行器的刚度；写了就用它（可比撑住自重软），阻尼 `kv = 2·sqrt(kp·I)` | 不写 | `kp = 12.0` |
| `kv` | 速度执行器的阻尼系数 | 不写 | `kv = 0.5` |

`kp` 和 `kv` 要写且只写一个（否则 E111）。给 continuous 关节写 `kp`、给 revolute 或 prismatic 关节写 `kv`、给 fixed 关节或 mimic 的从动关节写执行器、关节名不存在，都报 E903。

```toml
[mujoco]
enabled = true
base = "auto"
actuators = "auto"
response_hz = 5.0

[[mujoco.actuator]]
joint = "shoulder_pan"
kp = 12.0
```

其余的对应关系：

- link 变成按父子关系嵌套的 `<body>`；revolute 写成 hinge 关节、prismatic 写成 slide 关节、continuous 是不带范围的 hinge；fixed 关节不写 joint 元素（子 body 焊在父 body 上，名字和坐标系照样保留）。
- 质量、质心、惯量写成 `<inertial>`，和 URDF 同一套换算。会动的 body（自己带关节，或在会动的关节下面）质量为零时 MuJoCo 会拒绝编译，所以补 0.001 kg 的最小质量并报 W902；焊在带关节的 body 下面的 link 一起算。
- `[[joint]]` 的 `mimic` 写成等式约束，倍数和偏移的换算和 URDF 的 mimic 相同。
- `[robot]` 的 `collision = false` 时，geom 只显示不碰撞（`contype="0" conaffinity="0"`），也不做凸分解（不需要 coacd）；这时 `meshes/collision/` 里旧的碰撞块会被删掉。有碰撞时，每个 link 的 geom 是一个只显示的网格（`group="2"`）加若干碰撞块（`group="3"`，每块一个 `<geom>`）。
- 传感器坐标系、没有零件的纯坐标系 link，以及名字里带 `camera` 的 link，各写一个 `<site name="<link>_site">`。名字或传感器类型里带 `camera` 的再写一个 `<camera name="<link>_cam">`，按 link 的坐标轴就是相机光学约定（z 向前、x 向右、y 向下）来写，和第 7 节相机例子的写法一致；你的 link 轴不是这样时，相机方向会不对。

**凸分解和胖度**：MuJoCo 只认凸的碰撞体，所以每个有网格的 link 的网格用 CoACD（把凹网格拆成凸块的开源工具，PyPI 包名 `coacd`）拆开。`coacd_threshold` 越小，块越多、越贴合；URDF 不受影响。

- CoACD 是必需的：找不到装了它的 Python 报 E904，URDF、预览和报告照常输出，MuJoCo 文件不写；照提示里的命令装好再构建。
- 不装的两条路：`[mujoco]` 的 `enabled = false`（不要 MuJoCo 文件），或 `[robot]` 的 `collision = false`（要文件、不要碰撞体）。Intel 芯片的 Mac 没有现成安装包，只能用这两条之一。
- 胖度 = 碰撞块体积之和 ÷ 网格体积，超过 2.0 报 W901。

**加载检查**：构建最后找装了 `mujoco` 的 Python 加载 `scene.xml` 并试仿真（E901、E902、W903）。找不到报 I901 并跳过，不影响别的输出。

**名字**：MuJoCo 输出开着时，link 不能叫 `world`（和 MuJoCo 的世界 body 重名），机器人不能叫 `scene`（`scene.xml` 会和 `<机器人名>.xml` 重名）；都报 E105，改名字，或写 `[mujoco]` 的 `enabled = false`。

相关的码：E901 MJCF 和 URDF 结构对不上；E902 MuJoCo 编译 `scene.xml` 失败；E903 执行器配置和关节不配；E904 没找到装了 coacd 的 Python（MuJoCo 输出需要它）；E905 CoACD 凸分解某个 link 失败；W901 凸分解以后胖度仍超过阈值；W902 会动的 link 没质量，补了最小质量；W903 2 秒仿真不稳定（检查脚本崩溃或超时也报它）；W904 执行器带动的惯量太小，用了下限；I901 没找到 mujoco。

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

`[[sensor]]` 里 `type` 可以写下面这些名字（工作文件夹的 `sensors/` 里的本地条目也算）。写了 `type` 就必须写 `part`，指到传感器零件。

- `livox_mid360`（verified）：零件名形如 MID-360*、Mid-360*、mid-360*，外壳 65.0 × 65.0 × 60.0 mm（±3.0）
  - 依据：Livox Mid-360 用户手册 v1.0 / v1.2：印刷页 9、19（点云原点 O 在底面上方 47.0 mm），第 15 页（IMU 在 O 系的位置）

## 电机库

`[[joint]]` 的 `motor` 可以写：`dm_j4310_24v`、`go_m8010_6`、`sts3215_12v`、`sts3215_7v4`、`xl330_m077_5v`、`xl330_m288_5v`、`xl430_w250_11v1`、`xl430_w250_12v`

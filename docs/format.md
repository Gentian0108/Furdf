<!-- 本文件由 tools/gen_docs.py 生成，不要手改。要改内容：改 Furdf/spec/guide.md、核心层里各写法的说明或 Furdf/sensors/、Furdf/motors/ 的条目，再运行 python3 tools/gen_docs.py -->

# Furdf 配置格式说明

配置为 TOML 文件，所有长度写 mm、角度写度，单位写在键名里。

## 1 这是什么

Furdf 读取结构清单（零件名、尺寸、位置、圆柱面与平面）和配置，生成 URDF、MuJoCo 模型、网格与报告。配置只定三件事：零件归哪个 link、link 间怎么连、传感器装在哪。最小配置：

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

先写 `[robot]` 和 `[base]`，再按零件树划分 `[[link]]`，接着写 `[[joint]]` 和 `[[sensor]]`。拿不准处写 `# TODO: 原因`，跑 `check` 看报错再改。

## 2 工作文件夹

工作文件夹即配置文件所在目录：

```
<工作文件夹>/
  <任意名字>.toml       配置（含 [robot] 表）
  calib.toml  sensors/*.toml  motors/*.toml                         可选：标定、本地传感器与电机
  structure.txt  prompt.md  furdf_format.md  config_template.toml   填写材料
  fusion_draft.toml  step_draft.toml    草稿（Fusion 含关节或 STEP 导入时生成；step_draft 不自动选中）
  rerun.command  rerun.bat  cache/                                  重跑入口与构建缓存
<输出目录>/             `output` 相对配置目录，默认 "."
  <robot>.urdf  meshes/<link>.dae  <robot>_preview.html  <robot>_preview.blend  report.md  report.json  renders/*.png
```

`<机器人名>_preview.html` 为离线 3D 工作台，可拖关节、点选 link、开实时自碰撞检测（`#chk-self-coll`）、锁限位并复制姿态或限位 TOML。

找配置顺序：`--config` → `cache/rerun.json` 正式配置 → 唯一含 `[robot]` 的正式 `.toml`（忽略 `calib.toml`、`config_template.toml`、`step_draft.toml`；无正式配置才退回 `fusion_draft.toml`）。零或多份报 E702。

重跑（Win `rerun.bat` / Mac `rerun.command`）：无子命令完整构建；`check` 查错；`compare 参考.urdf` 比坐标系（`--mode axes` 比轴线）；`calib-add --frame 名 --xyz-mm 1 2 3 --rpy-deg 0 0 0` 追加标定。Linux：

```
blender -b --factory-startup -P cache/rerun_boot.py -- check
```

找 Blender 顺序：配置 `blender` → 环境变量 `FURDF_BLENDER` → 生成 rerun 时记录的路径 → 系统默认位置 → `PATH` 里的 `blender`（找不到报 E706）。

## 3 [robot]

| 键 | 含义 | 默认 | 例子 |
|---|---|---|---|
| `name` | 机器人名，URDF 为 `<name>.urdf`；必填 | 无 | `name = "demo"` |
| `output` | 输出目录，相对配置所在目录 | `"."` | `output = "out"` |
| `front` | 前方朝设计坐标哪个方向；必填 | 无 | `front = "+X"` |
| `up` | 上方朝向；必填，禁与 `front` 平行（E109） | 无 | `up = "+Z"` |
| `mesh_max_dev_mm` | 网格减面允许的最大偏差，mm | 0.1 | `mesh_max_dev_mm = 0.05` |
| `mesh_uri` | 网格路径怎么写进 URDF | `"relative"` | `mesh_uri = "file"` |
| `include_hidden` | 是否认领隐藏（灯泡关着）的零件 | false | `include_hidden = true` |
| `unclaimed` | 未认领零件处理方式 | `"error"` | `unclaimed = "nearest"` |
| `blender` | Blender 路径；空串自动找 | `""` | `blender = "/opt/blender/blender"` |
| `calib` | 标定文件路径；缺省找同目录 `calib.toml` | 不写 | `calib = "my_calib.toml"` |
| `exclude` | 全局排除的零件（模式列表，可写通配符） | `[]` | `exclude = ["辅助线*"]` |
| `total_mass_kg` | 整机称重，kg（或 `total_mass_g`）；只缩放未写规则部分，见第 13 节 | 不写 | `total_mass_kg = 1.05` |
| `collision` | 是否生成碰撞体并做穿插检查，见第 14 节 | true | `collision = false` |
| `urdf_collision` | URDF 网格碰撞体：`\"visual\"` 用原 DAE，`\"convex\"` 用 CoACD 凸块 STL，见第 14 节 | `"visual"` | `urdf_collision = "convex"` |
| `extra_xml` | 附加 XML 路径，相对配置目录，见第 14 节 | 不写 | `extra_xml = "extra.xml"` |
| `visual_colors` | 外观配色：`\"cad\"` 保留 CAD 零件外观色，`\"links\"` 按 link 分色 | `"cad"` | `visual_colors = "links"` |

`front` / `up` 取设计轴 `"+X"`、`"-X"`、`"+Y"`、`"-Y"`、`"+Z"`、`"-Z"`；base 三轴：x = front，z = up，y = z × x。

`unclaimed`：`"error"`（有未认领件报 E204 并列路径）或 `"nearest"`（归 ≤ 50 mm 最近已认领 link，超距报 E205）。

`mesh_uri`：`"relative"`（`meshes/<link>.dae`，相对 URDF 目录）、`"file"`（绝对 `file://` 路径）或其他字符串（`<前缀>/<link>.dae`）。

`visual_colors`：`"cad"`（默认，保留 CAD 色写入 `.dae`、预览与 URDF/MJCF；`[[link]]` 的 `color` 优先，无色用调色板兜底；有 CAD 色时多拍 `renders/appearance.png`，其余检查图按每 link 一色）或 `"links"`（全按 link 分色）。

## 4 [base]

| 键 | 含义 | 默认 |
|---|---|---|
| `link` | 根 link 的名字；必填，必须是关节树的根（E408） | 无 |
| `origin` | base 坐标系原点，写法见第 8 节；不写就用设计坐标原点，并提示 I304 | 设计坐标原点 |
| `footprint` | 是否额外生成 `base_footprint` link 和 `base_footprint_joint` | false |
| `ground` | 地面怎么取 | `"none"` |

`footprint = true` 要求有地面，与 `ground = "none"` 同用报 E112。`ground` 四种写法：`"none"`（默认）、`"lowest_point"`（从全机网格量最低点）、`{ lowest_of = ["轮*"] }`（指定件最低点）、`{ height_mm = -16.9 }`（直接给 up 向高度，设计原点为 0）：

```toml
[base]
link = "base_link"
footprint = true
ground = { lowest_of = ["轮*"] }
```

## 5 [[link]] 和零件匹配

每个 `[[link]]` 有 `name`（必填）、`parts`（认领零件模式列表）、`color`（`[r, g, b]`，0–1，优先于 CAD 外观色）、`collision`（默认 `true` 即 `"mesh"`；`false` 跳过碰撞，或写 `"cylinder"`、`"box"`、`"capsule"`、`"sphere"`，见第 14、15 节）、`coacd_threshold`（0.01–1，仅网格碰撞可用，几何体写了报 E111）。模式分三类：

- `name`：组件名（去结尾 `:N`），如 `"大臂"`。
- `instance`：实例名（带 `:N`），如 `"轴承座:2"`。
- `path`：完整路径，如 `"底座+大臂+轴承座"`。

字符串判定：含 `+` 或 `/` 分段当 `path`；结尾为 `:数字`、`:*`、`:?` 当 `instance`；其余当 `name`。`{ name = "…" }`、`{ instance = "…" }`、`{ path = ["…", "…"] }` 均可加 `body = "实体名"` 认领单实体。匹配前去控制字符、做 NFKC 并去首尾空白；区分大小写，通配符仅 `*` 和 `?`。路径从顶层逐段写全（`*` 占一段，段末带 `:N` 配实例名，否则配组件名）：

```toml
[[link]]
name = "arm_link"
parts = [
  "底座+大臂+轴承座",
  { path = ["底座", "*", "轴承座"] },
  { path = ["底座:1", "大臂:1", "轴承座:1"], body = "外圈" },
]
```

认领六步：

1. 先去掉 `exclude` 命中的零件及其子树（记 I203）；`include_hidden = false` 时再去掉不可见的零件和实体。
2. 规则命中某零件即认领其整棵子树。深度 = 命中零件路径长度；带 `body` 加 0.5；单独 `"*"` 深度为 -1（兜底）。
3. 每个实体归命中它的最深规则；同深度有两条属于不同 link 报 E203。
4. 传感器 `part` 子树全归该传感器 link。
5. 未认领零件：`"error"` 报 E204；`"nearest"` 归最近 link（≤ 50 mm，否则 E205）。
6. 规则零命中只警告 W201，列出相近名字。

`[[link]]` 不写 `parts` 即纯坐标系（如工具或光学系），用 `fixed` 关节接父 link：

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

四种类型示例。`fixed`（固定连接，无轴）：

```toml
[[joint]]
name = "cover_joint"
type = "fixed"
parent = "base_link"
child = "cover_link"
```

`revolute`（有限位转动，需轴线与限位，单位度）：

```toml
[[joint]]
name = "shoulder_joint"
type = "revolute"
parent = "base_link"
child = "arm_link"
axis = { feature = "largest_cylinder", part = "轴承座", direction = "up" }
limit = { lower_deg = -90, upper_deg = 90, effort = 20, velocity_deg_s = 180 }
```

`continuous`（连续转动，无限位）：

```toml
[[joint]]
name = "wheel_joint"
type = "continuous"
parent = "base_link"
child = "wheel_link"
axis = { feature = "largest_cylinder", part = "轮子:1", sense = "outward" }
```

`prismatic`（滑动，需方向与限位，单位 mm）：

```toml
[[joint]]
name = "slide_joint"
type = "prismatic"
parent = "base_link"
child = "slider_link"
axis = "+X"
limit = { lower_mm = 0, upper_mm = 40, effort = 50, velocity_mm_s = 200 }
```

`axis` 三种来源：锚点（圆柱轴或平面法向，用 `feature` 选）、方向词（如 `"up"`、`"+X"`）、`vector`（设计坐标向量，自动归一化）。

原点 `origin` 默认：转动和 continuous 取轴上离子 link 包围盒中心最近点；滑动取该中心；fixed 取父 link 原点。子 link 无零件且非 fixed 未写 `origin`，或转动轴无线上点且未写 `origin`，均报 E305；转动 `origin` 离轴过远将投影到轴上并报 W302。

候选关节轴行尾「同轴：…」仅提示可能同转，非刚连。轴用锚点且未写 `direction` 或 `sense` 时，取与父 link +z 点积为正（近 0 依次看 +x、+y，记 I303）。

`zero_offset_deg` / `zero_offset_mm`（默认 0）：CAD 姿态所处读数；手写超限仅警告 W101。

`limit` 必填（revolute、prismatic；缺报 E107）。转动写 `lower_deg`、`upper_deg`、`effort`、`velocity_deg_s`，滑动写 `lower_mm`、`upper_mm`、`effort`、`velocity_mm_s`；力与速度缺省填占位值（100.0、180 °/s、1000 mm/s，记 W702）。

`damping`（粘性阻尼）与 `friction`（静摩擦，≥ 0，fixed 禁写否则 E111）：国际单位（转动 N·m·s/rad、N·m；滑动 N·s/m、N），写入 URDF `<dynamics>` 与 MJCF。

**电机型号** `motor`（仅 revolute / continuous，mimic 填主动关节）：取内置或工作目录 `motors/<型号>.toml`（同名本地优先），提供力矩、转速与转子惯量；可省 `limit` 的 `effort` 与速度（手写优先），continuous 仅靠它给力矩转速。不同电压算不同型号，禁猜，自建须写出处：

```toml
name = "my_servo_12v"     # 等于文件名
status = "unverified"     # 核实后写 verified
effort = 2.5              # N·m，输出轴峰值
velocity_deg_s = 300      # 空载转速；1 rpm = 6 °/s
source = "资料名与页码或网址"
armature_kg_m2 = 0.02     # 可选：转子惯量 × 减速比²
armature_source = "出处"  # 写上行时必填
```

`mimic`（从动跟随）：`joint` 为主动关节名，`multiplier` 为倍数，偏移转动写 `offset_deg`、滑动写 `offset_mm`；主从均禁为 fixed。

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

关节系朝向默认同父 link；`child_axes = "z_along_axis"` 令 z 沿关节轴，或用 `axes`（`x`/`y`/`z` 给 2–3 根）加 `offset`（`xyz_mm`、`rpy_deg`）自定：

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

每个传感器生成一个 link 和一个 fixed 关节。键：`name`、`parent`（必填）、`part`、`type`、`origin`、`axes`、`offset`、`extra_frames`、`fovy_deg`、`imu`、`collision`（默认 `true` / `"mesh"`；相机或装饰可设 `false` 免凸分解与穿插，支持基础几何体，无 `part` 禁非 `false` 否则 E111）。`type` 和（`origin` + `axes`）至少给一样；写了 `type` 时 `part` 必填（缺了报 E110）。

用库条目：写 `type` 与 `part`，自动带入原点、轴向、附加系并核外壳尺寸（不符报 E602）：

```toml
[[sensor]]
name = "lidar_link"
parent = "base_link"
type = "livox_mid360"
part = "LIDAR-X*"
```

自写 `origin` + `axes`（无库条目时）：

```toml
[[sensor]]
name = "camera_link"
parent = "base_link"
part = "相机"
origin = { feature = "bbox_center", part = "相机" }
axes = { z = "front", x = "right" }
offset = { xyz_mm = [0, 0, 2.5] }
```

配置可覆写库条目的 `origin` / `axes`，`offset` 先库后配置。`extra_frames` 生成 `<前缀>_<附加名>_link`（`extra_frames = false` 关闭）。`fovy_deg`（相机垂直视场角，0–180° 开区间）与 `imu`（MJCF 三轴加计/陀螺/四元数）内置自带，也可手填。工作目录 `sensors/` 同名覆盖内置，新名新增；关节名将 `_link` 换 `_joint`（无则加 `_joint`）。内置清单见文末。

**感应点与功能点位** `[[site]]`：在父 link 定纯坐标点位（生无零件 link 与 `<前缀>_joint` fixed 关节；`parent` 须为真实 link，禁 `base_footprint` 或别的 site，否则 E109 / E404）。键：`name`、`parent`、`origin`（必填）、`axes`（同父 link）、`offset`、`kind`（`"point"` 默认、`"touch"` 触觉、`"force"` 六维力/力矩，其他报 E108）、`radius_mm`（或 `radius_m`，> 0，`"touch"` 15 mm，其余 5 mm）。MJCF 生 group 4 球形 `<site>` 及对应传感器。

```toml
[[site]]
name = "fl_foot"
parent = "fl_calf"
kind = "touch"
radius_mm = 18
origin = { feature = "bbox_center", part = "FL_Foot*", bbox_face = "-z" }
```

## 8 锚点、原点、方向

锚点是零件上的几何特征，用 `feature` 选七种之一：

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

锚点作方向时，圆柱轴需配 `direction` 或 `sense`（`outward` 由零件中心指向锚点，`inward` 相反；二选一，缺省按第 6 节规则）。`parts` 仅用于 `centroid` 的 `of`。

`origin` 三种写法：锚点表；`on_axis_at`（`{ on_axis_at = 锚点 }`，轴上距锚点最近点）；`from` + `of`（`{ from = "centroid", of = 锚点 }`，多零件同类锚点均值）。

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

方向六种写法：方向词（`up`、`down`、`front`、`back`、`left`、`right` 按 `front` / `up`，`+X` 到 `-Z` 为设计轴）、`vector`、锚点表、`toward`、`away_from`、`nearest_own_axis`；关节 `axis` 仅收前三种。

- `{ toward = { part = "镜头" } }`：由当前原点指向另一零件；`away_from` 相反，缺省 `feature` 为 `bbox_center`。
- `{ nearest_own_axis = 方向, part = "…" }`：取零件自身 ±x/±y/±z 中最接近该方向的轴；`part` 可省。

```toml
[[sensor]]
name = "camera_link"
parent = "base_link"
part = "相机"
origin = { feature = "bbox_center", part = "相机" }
axes = { z = { toward = { part = "镜头" } }, x = { nearest_own_axis = "right" }, keep = "z" }
```

`axes` 的 `keep`：正交化多轴时保哪根不动（其余调整超 1° 报 W301）。

`ground` 的 `lowest_of`（模式列表）和 `height_mm` 见第 4 节。

## 9 镜像零件

Fusion 镜像零件自身是左手系。方向词、`vector`、`point`、`bbox_center`、圆柱与平面锚点及 `toward` / `away_from` 均可照常用（用锚点时提示 I302，非错误）。仅两种报错：

- E303：`part_origin` 和 `nearest_own_axis` 依赖零件自身三轴，不能用于镜像零件；改用 `bbox_center`、圆柱/平面锚点、`point` / `vector` 或 `toward` / `away_from`。
- E603：传感器库条目落在镜像零件上。改成自己写 `origin` + `axes`，或把传感器的 `part` 指到未镜像的那一个。

**对称镜像** `[[mirror]]`：解析前按对称面将单侧 `[[link]]`、`[[joint]]`（含 `limit`、`zero_offset_*`、`mimic`）、`[[sensor]]`、`[[site]]`、`[[loop]]`、`[[pose]].joints` 及 `[mujoco]` 子表展开到对侧；多块可串联（1 腿展 4 腿）。键：`across`（`"left_right"` 或 `"front_back"`，必填）、`from` 与 `to`（或 `pairs`，按 `_` 词段换；零命中 E111，重名 E104）、`part_replace`（子串替换 `[["FL_", "FR_"]]`）、`plane_origin_mm`（或 `plane_origin_m`，默认 `[0, 0, 0]`）、`joint_sign`（`"auto"` 默认：跨对称面轴同号，其余翻号且 `limit` 换 `[-upper, -lower]`；`"mirror"` 不翻号）。

```toml
[[mirror]]
across = "left_right"
from = "fl_"
to = "fr_"
part_replace = [["FL_", "FR_"]]

[[mirror]]
across = "front_back"
pairs = [["fl_", "rl_"], ["fr_", "rr_"]]
part_replace = [["FL_", "RL_"], ["FR_", "RR_"]]
```

## 10 标定文件

标定文件 `calib.toml` 放工作目录（或 `calib` 指定）。每条 `[[frame]]` 改坐标系相对父 link 的位姿，网格随动：

```toml
[[frame]]
frame = "lidar_link"
aliases = ["lidar_frame"]
relative_to = "base_link"
xyz_m = [0.123, -0.004, 0.456]
rpy_rad = [0.01, -0.78, 0.0]
joint_positions = { shoulder_joint = 0.0 }
source = "手工标定 2026-12-01"
```

`joint_positions` 转动填度、滑动填 mm（跨活动关节时必填）。`frame` 必填，`xyz_mm` / `xyz_m` 与 `rpy_deg` / `rpy_rad` 各必填其一；`aliases` 可选，`relative_to` 默认 URDF 父 link，`source` 记入报告。用 `calib-add` 核名追加：

```
rerun.command calib-add --frame lidar_link --relative-to base_link --xyz-m 0.123 -0.004 0.456 --rpy-rad 0.01 -0.78 0 --joint shoulder_joint=0
```

## 11 常见报错怎么改

- E107 转动或滑动关节缺限位：补 `limit = { lower_deg = …, upper_deg = … }`（滑动用 `lower_mm`、`upper_mm`）。
- E201 零件零命中：对照报错候选，从 `structure.txt` 逐字照抄（注意 `:N`）。
- E202 单值字段命中多个零件：改写 `名字:N` 或完整路径指到具体一个。
- E203 同深度冲突：用报错给出的 `{ path = [...] }` 或 `{ instance = "...", body = "..." }` 消歧，或删掉一条。
- E204 有零件未认领：补规则、在末个 link 的 `parts` 加 `"*"` 兜底，或设 `unclaimed = "nearest"`。
- E303 镜像零件禁用写法：见第 9 节，换用 `bbox_center`、圆柱/平面锚点、`point` 或 `vector`。
- E305 关节缺轴上点或原点：补 `origin`（如 `{ on_axis_at = … }`），或让子 link 带零件。
- E706 找不到 Blender：装 Blender，设 `FURDF_BLENDER` 或 `[robot]` 的 `blender`。
- E707 网格缓存缺失或精度不够：回 Fusion 运行 Furdf，选「是（导出并构建）」。
- E605 电机条目格式不对；E606 无此电机型号；W602 电机条目未核实。

## 12 这个工具不做什么

Furdf 做 link 划分、关节轴与原点、传感器坐标系、视觉与碰撞体、各 link 质量与惯量。它不推算摩擦阻尼（已知值可在 `[[joint]]` 填 `damping`、`friction`），也不生成仿真插件（按需手补或用 `extra_xml` 贴入，有别于生成 Gazebo 插件的 fusion2urdf）。

闭环机构（并联、四连杆）：URDF 为纯树，需断开回路一处关节，用顶层 `[[loop]]`（或旧 `[[mujoco.connect]]`）在仿真器闭合（见第 15、16 节）。

## 13 质量和惯量

带零件的 link 在 URDF 写 `<inertial>`（质量、质心、惯量）。实体质量按三层取首个命中，报告第 9 节列各 link 来源：

1. 配置 `[[mass]]` 规则；
2. 传感器库质量（`mass_g`，出处 `mass_source`），用于该传感器 `part` 实体；
3. CAD 材料（STEP 导入多用默认材料，报告按体积降序提示 W803）。

`[[mass]]` 写法：

| 键 | 含义 |
|---|---|
| `parts` | 命中零件，写法同 `[[link]]`；禁 `"*"` |
| `mass_g` / `mass_kg` | 每个命中零件的质量 |
| `density_g_cm3` / `density_kg_m3` | 密度；质量 = 体积 × 密度 |
| `source` | 出处（称重、手册与页码），报告照抄；可选 |

质量与密度必填其一（E110、E111）；同深度冲突报 E206；零命中报 W201。

- **规则与称重**：`mass_g` 逐件计（嵌套扣内部规则后按原质量或包围盒体积分，负或无实体报 E803）；密度仅管未覆盖实体；`total_mass_kg` 只缩放第 3 层（配不平报 E801，系数记 I802）。
- 零质量/面实体无规则不计（W802），有体积配规则按包围盒估惯量（I801）。纯坐标系、`base_footprint` 与 0 质量 link 不写 `<inertial>`（W801）；惯量异常报 W805，合成不符报 W804。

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

未知质量别猜，写 `# TODO` 问用户。比质量：`rerun.command compare 参考.urdf --mode inertia`（质量、质心与主惯量）。

## 14 碰撞体和附加内容

`[robot]` 的 `collision`（默认 `true`）：整机碰撞开关；`false` 不写碰撞体与 `<gazebo>`（忽略 `[gazebo]`）且免穿插检查。开启时各网格 `[[link]]` 按 `collision` 生成：`true` / `"mesh"`（`urdf_collision = "visual"` 用原 DAE，`"convex"` 写 `meshes/collision/<link>.c<i>.stl` 凸块，关 `[mujoco]` 或配滚子轮也跑 CoACD；MJCF 恒用凸块）、`false`（免碰撞、穿插与凸分解），或几何体 `"cylinder"`（对齐轮轴或主圆柱）、`"box"`、`"capsule"`（MJCF 原生，URDF 拆 1 柱 + 2 球，过短退为球）、`"sphere"`（不受 `urdf_collision` 影响）。

穿插检查按 CAD 姿态查碰撞体相交：关节直连（含隔纯坐标系，兄弟不算）记 I803；不相邻警告 W806，见报告第 10 节。

`[gazebo]` 只写所给键：`mu1`、`mu2`（≥ 0）、`self_collide`（布尔，输出 `selfCollide`），值错报 E111，写入碰撞 link 的 `<gazebo reference="…">`。`extra_xml`（相对配置目录）原样贴入 URDF `</robot>` 前（不进 MJCF）；读不了报 E702，解析失败、含 `<?xml …?>` 或外包 `<robot>` 报 E802。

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

构建默认同时输出 MuJoCo 模型：`<name>.xml`、`scene.xml`（每次重写，加物体请另建文件 include）与 `meshes/<link>.stl`（超 20 万面写 `.obj`）。MJCF 带 `<option integrator="implicitfast" cone="elliptic" impratio="10"/>`，固定底座自动 `<exclude>` 底座与首层活动子焊接组互碰，并与 URDF 核对结构（不符报 E901）。

`[mujoco]` 可省，需改底座、执行器、碰撞或关闭时才写：

| 键 | 含义 | 默认 | 例子 |
|---|---|---|---|
| `enabled` | 是否输出 MuJoCo 文件并做凸分解与检查；`false` 清理旧文件 | true | `enabled = false` |
| `base` | `"auto"`（开 `footprint` 用 `"free"`，否则 `"fixed"`）、`"fixed"`、`"free"`、`"planar"` | `"auto"` | `base = "planar"` |
| `actuators` | `"auto"` 给可动关节配执行器；`"none"` 不配 | `"auto"` | `actuators = "none"` |
| `response_hz` | 目标响应频率 Hz（> 0）；刚度不低于撑自重 | 5.0 | `response_hz = 8.0` |
| `coacd_threshold` | 凸分解阈值 0.01–1（越小块越多；`[[link]]` 可单写覆盖） | 0.05 | `coacd_threshold = 0.03` |
| `mjx` | MJX GPU 模式：未单设阈值升至 ≥ 0.08、单 link 默认 ≤ 8 凸块（整机 > 64 块报 W901） | false | `mjx = true` |
| `max_hulls_per_link` | 单 link 碰撞凸块上限（≥ 1 整数，超限报 W901；覆盖 `mjx` 默认 8） | 不限 | `max_hulls_per_link = 8` |
| `exclude_contacts` | 额外跳过碰撞的 link 对（禁 `base_footprint` 或自身） | `[]` | `exclude_contacts = [["a", "b"]]` |

根 body 即 URDF 根 link，`scene.xml` 地面按 `ground` 高度放（`"none"` 取 CAD 姿态网格最低点）。`base = "planar"` 生成 `planar_x`、`planar_y`、`planar_yaw` 三自由度速度底盘（重名报 E104，可在 `[[mujoco.actuator]]` 覆写 `kv`），免除底盘及直连轮对地碰撞，不改 URDF。

**执行器**：revolute / prismatic 配位置执行器，continuous 配速度执行器，fixed 与 mimic 从动不配。按负载上界（含 mimic 从动）算惯量 I（含 `motor` 转子惯量；滑动用质量 m）、自重力矩 G，ω = 2π·`response_hz`；位置 `kp` 取 `I·ω²` 与撑自重（压偏 ≤ 1° 或 1 mm）较大者，`kv = 2·sqrt(kp·I)`，速度 `kv = I·ω`。带 mimic 或转子惯量写 `armature`；过小取下限报 W904。`ctrlrange` 取限位（continuous 带 `motor` 取 ±最高转速）；写了真实 `effort` 或 `motor` 写 `forcerange`。逐关节覆写用 `[[mujoco.actuator]]`（必填 `joint`，`kp` > 0 与 `kv` ≥ 0 二选一，否则 E111 / E903）。

**闭环连接** `[[mujoco.connect]]`：必填 `body1`、`body2`（禁 `base_footprint`，未知报 E404）与球铰 `anchor`；回路 `qpos0` 偏离 CAD > 0.01 mm 报 E111。有 `zero_offset_*`、铰链或导出 Isaac 时改用顶层 `[[loop]]`。

**被动滚子轮** `[[mujoco.wheel]]`：在 MJCF 生成被动胶囊滚子环（跳过该轮 CoACD，支持 `[[mirror]]`，URDF 仍为单关节整轮）。键：`link` 或 `links`、`kind`（`"omni"` `0°` 或 `"mecanum"` 自动 `±45°`，必填）、`rollers`（6–32，默认 12）、`radius_mm`、`roller_radius_mm`、`roller_angle_deg`（`-85° < deg < 85°`）。

**预设姿态** `[[pose]]`：写入 `<keyframe>`。键：`name`（必填）、`default`（最多一个 `true` 排 keyframe 0）、`joints`（`{ 关节名 = 度或mm }`，禁未知/fixed/mimic 从动/超限否则 E111；自动推算从动值与自由底座贴地 Z）。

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

[[mujoco.wheel]]
links = ["fl_wheel", "fr_wheel", "rl_wheel", "rr_wheel"]
kind = "mecanum"
rollers = 12

[[pose]]
name = "crouch"
default = true
joints = { shoulder_pan = 0, elbow = -45 }
```

其余对应关系：

- link 嵌套为 `<body>`；revolute / continuous 写 hinge，prismatic 写 slide，fixed 焊入父 body；`mimic` 写 `<equality>`；`damping` / `friction` 写 `damping` / `frictionloss`；`<inertial>` 同 URDF（可动 0 质量组补 0.001 kg 报 W902）。
- `collision = false` 时 geom 仅显示；开启碰撞时由 `group="2"` 显示网格加 `group="3"` 碰撞体组成。
- 传感器、纯坐标系、相机与 IMU 生成 `<site>`；带 `fovy_deg`（或名字/类型含 `camera` 且非 IMU）生成 `<camera>`；`imu = true` 生成 `<accelerometer>`、`<gyro>`、`<framequat>`。

**凸分解和检查**：网格碰撞用 CoACD（PyPI `coacd`）；全用几何体或关碰撞免装。未装报 E904（URDF 照出；Intel Mac 无预编译包）。胖度 = 凸块总和 ÷ 网格体积，> 2.0 报 W901；失败报 E905。装 `mujoco` 时编译 `scene.xml` 并从 CAD、加载及 keyframe 0 各试跑 2 秒（E901/E902/W903；未装 I901）。MuJoCo 开启禁 link 叫 `world`、机器人叫 `scene`（E105）。

## 16 闭环机构与 Isaac 输出

**闭环约束** `[[loop]]`：在 URDF 纯树断开处声明跨仿真器闭环（支持 `[[mirror]]`，回路带 `zero_offset_*` 亦可精确闭合，MJCF 与 3D 预览自动豁免两端互碰）。键：`name`（重名报 E109）、`kind`（`"connect"` 球铰默认、`"hinge"` 单轴铰链、`"weld"` 固连，其他报 E108）、`link1`、`link2`（必填不同实体 link，禁 `base_footprint` 或 `[[site]]`，未知报 E301）、`anchor`（必填：第 8 节 `origin` / 锚点 / `on_axis_at` 或 `{ point_mm = [x, y, z] }`）、`anchor2`（开环装配时 `link2` 侧闭合点，缺省同 `anchor`）、`axis`（仅 `"hinge"` 必填，其他禁写，否则 E110 / E108）、`solref`（可选 `[timeconst, dampratio]`，均 > 0）。MJCF 用 group 4 `<site>` 闭合（`"hinge"` 用轴向 `±0.020 m` 双 `<connect>`）；Isaac 导出到 `CLOSED_LOOPS`。

**Isaac Lab 与 OpenUSD** `[isaac]`：默认 `enabled = false`（关闭时清理旧 Isaac 文件）。键：`enabled`、`export_usd`（默认 `false`；`true` 时在 Blender 预览步导出 Z-up 米制 `<name>.usdc` OpenUSD 二进制场景，不含辅助箭头与感应球，可单独开）、`visual_mesh`（`"obj"` 默认：将 `.dae` 转为同目录裸名 `.mtl` 的多材质 `meshes/<link>.obj` 并写 `<name>_isaac.urdf`；或 `"dae"` 复用 `<name>.urdf`）、`fix_base`（缺省跟底座自动定）、`merge_fixed_joints`（默认 `true`）、`self_collisions`（默认 `false`）。`enabled = true` 额外写出：
- `<name>_isaac_lab.py`：纯 Python 可导入，装有 `isaaclab` 或 `omni.isaac.lab` 时构建 `ArticulationCfg`（`urdf_collision = "convex"` 用 `"convex_hull"`，否则 `"convex_decomposition"`；`mimic` 从动隔离到 0 刚度 `mimic_passive`；保留被合并 fixed 传感器与 `[[site]]` 偏移 `SENSOR_AND_SITE_FRAMES`）。
- `<name>_sim2sim.json`：PhysX（BFS）与 MuJoCo（DFS）双向关节序置换（`isaac_to_mujoco` / `mujoco_to_isaac`）及 SI 参数表。

```toml
[isaac]
enabled = true
export_usd = true
visual_mesh = "obj"
fix_base = true
merge_fixed_joints = true
self_collisions = false

[[loop]]
name = "four_bar_pin"
kind = "hinge"
link1 = "coupler_link"
link2 = "rocker_link"
anchor = { feature = "largest_cylinder", part = "铰销:1" }
axis = "+Y"
solref = [0.004, 1.0]
```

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

`[[joint]]` 的 `motor` 可以写：`cubemars_ak60_6_v11_24v`、`cubemars_ak70_10_v11_48v`、`dm_j10010l_48v`、`dm_j4310_24v`、`dm_j4310p_24v`、`dm_j4340_24v`、`dm_j4340p_24v`、`dm_j6006_24v`、`dm_j8009p_24v`、`go_m8010_6`、`myactuator_rmd_x6_v3`、`myactuator_rmd_x8_pro_v2`、`robstride_01`、`robstride_02`、`robstride_03`、`robstride_04`、`robstride_rs00_48v`、`robstride_rs02_48v`、`sts3215_12v`、`sts3215_7v4`、`sts3250_12v`、`xiaomi_cybergear_24v`、`xl330_m077_5v`、`xl330_m288_5v`、`xl430_w250_11v1`、`xl430_w250_12v`、`xm430_w210_12v`、`xm430_w350_12v`、`xm540_w270_12v`
